//! Straight form-knurl motion and unchanged-stock replay with bounded contact.

use std::sync::OnceLock;

use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_round, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{
    declared, finite, finite_f64, FeedContract, MotionEvent, MotionStream, ToolContract,
};
use crate::cutting_data::parameters;
use crate::knurl_features::wheel_pitch;
use crate::milling_sweep::boolean;
use crate::procurable_tools::tool_rows;
use crate::thread_cycle::machine_spindle_max_rpm;
use crate::turning_solid_replay::{replay, SolidReplayResult};
use crate::turning_strategies::{_stream, cutting_polygon, TurningMove};

pub const DWELL_REVOLUTIONS: i64 = 3;

pub type KnurlAttachExchangeFn = fn(
    &mut [JsonMap<String, Value>],
    &JsonMap<String, Value>,
    &JsonMap<String, Value>,
) -> ScResult<()>;
pub type KnurlMaterialsMatchFn = fn(&JsonMap<String, Value>, &Value) -> bool;
pub type KnurlQuantityFn = fn(&JsonMap<String, Value>, &str) -> Option<Value>;

#[derive(Clone, Copy)]
pub struct UploadedTurningKnurlHooks {
    pub attach_exchange: KnurlAttachExchangeFn,
    pub materials_match: KnurlMaterialsMatchFn,
    pub quantity: KnurlQuantityFn,
}

static UPLOADED_TURNING_KNURL_HOOKS: OnceLock<UploadedTurningKnurlHooks> = OnceLock::new();

pub fn register_uploaded_turning_knurl_hooks(hooks: UploadedTurningKnurlHooks) {
    let _ = UPLOADED_TURNING_KNURL_HOOKS.set(hooks);
}

fn default_quantity(configured: &JsonMap<String, Value>, name: &str) -> Option<Value> {
    let raw = configured.get(name)?;
    if let Some(obj) = raw.as_object() {
        let state = obj.get("state").and_then(Value::as_str).unwrap_or("");
        if state == "unknown" || state == "unset" {
            return None;
        }
        return obj.get("value").filter(|v| !v.is_null()).cloned();
    }
    if raw.is_null() {
        None
    } else {
        Some(raw.clone())
    }
}

fn default_materials_match(row: &JsonMap<String, Value>, material: &Value) -> bool {
    let Some(mats) = row.get("materials").and_then(Value::as_array) else {
        return true;
    };
    if mats.is_empty() {
        return true;
    }
    mats.iter().any(|m| m == material)
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn req_f64(map: &JsonMap<String, Value>, key: &str) -> ScResult<f64> {
    val_f64(map.get(key)).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn req_str<'a>(map: &'a JsonMap<String, Value>, key: &str) -> ScResult<&'a str> {
    map.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError(key.to_string()))
}

// py: lathe_cam/knurl_strategy.py::add_knurl_operations @ 4ff7a3475b20
#[allow(clippy::too_many_arguments)]
pub fn add_knurl_operations(
    planned: &mut JsonMap<String, Value>,
    knurls: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    stock: &JsonMap<String, Value>,
    cutting_material: Option<&Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let hooks = UPLOADED_TURNING_KNURL_HOOKS.get().copied();
    let get_qty = |configured: &JsonMap<String, Value>, name: &str| -> Option<Value> {
        match hooks {
            Some(h) => (h.quantity)(configured, name),
            None => default_quantity(configured, name),
        }
    };
    let mats_match = |row: &JsonMap<String, Value>, mat: &Value| -> bool {
        match hooks {
            Some(h) => (h.materials_match)(row, mat),
            None => default_materials_match(row, mat),
        }
    };

    let cut_mat = cutting_material.unwrap_or(material);
    let mut tasks: Vec<JsonMap<String, Value>> = Vec::new();
    let mut selected: Vec<JsonMap<String, Value>> = Vec::new();
    let all_rows = tool_rows(machine)?;
    let empty_map = JsonMap::new();
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let max_spindle_rpm = machine_spindle_max_rpm(machine)?;

    for k in knurls {
        let std_pitch = val_f64(k.get("standard_pitch_mm"));
        let pitch_mm = req_f64(k, "pitch_mm")?;
        let feat_id = req_str(k, "feature_id")?;

        let mut rows: Vec<&JsonMap<String, Value>> = all_rows
            .iter()
            .filter(|r| {
                r.get("role").and_then(Value::as_str) == Some("form_knurl")
                    && std_pitch.is_some()
                    && val_f64(r.get("pitch_mm")) == std_pitch
                    && mats_match(r, material)
            })
            .collect();

        let mut made_to_order: Option<JsonMap<String, Value>> = None;
        if rows.is_empty() && std_pitch.is_none() && wheel_pitch(k).is_some() {
            // step-classifier#291: no standard wheel has the part pitch; the supplier makes one to the part pitch.
            rows = all_rows
                .iter()
                .filter(|r| {
                    if r.get("role").and_then(Value::as_str) != Some("form_knurl") {
                        return false;
                    }
                    let mto = r
                        .get("made_to_order")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    if !mto {
                        return false;
                    }
                    let Some(pr) = r.get("pitch_range_mm").and_then(Value::as_array) else {
                        return false;
                    };
                    let (Some(lo), Some(hi)) = (val_f64(pr.first()), val_f64(pr.get(1))) else {
                        return false;
                    };
                    lo <= pitch_mm && pitch_mm <= hi && mats_match(r, material)
                })
                .collect();
            let tip_d = req_f64(k, "tip_diameter_mm")?;
            let root_d = req_f64(k, "root_diameter_mm")?;
            let mut m = JsonMap::new();
            m.insert("pitch_mm".to_string(), Value::from(py_round(pitch_mm, 6)));
            m.insert(
                "teeth".to_string(),
                k.get("teeth").cloned().unwrap_or(Value::Null),
            );
            m.insert(
                "tooth_depth_mm".to_string(),
                Value::from(py_round((tip_d - root_d) / 2.0, 6)),
            );
            m.insert(
                "tip_diameter_mm".to_string(),
                Value::from(py_round(tip_d, 6)),
            );
            m.insert(
                "wheel_designation".to_string(),
                Value::String(format!("RAA {pitch_mm:.3} mm (made to order)")),
            );
            made_to_order = Some(m);
        }

        if rows.is_empty() {
            let mut vals = JsonMap::new();
            vals.insert("pitch_mm".to_string(), Value::from(pitch_mm));
            let mut blocker = JsonMap::new();
            blocker.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            blocker.insert("feature_id".to_string(), Value::String(feat_id.to_string()));
            blocker.insert(
                "detail".to_string(),
                Value::String("knurl_wheel_unavailable".to_string()),
            );
            blocker.insert(
                "tool_role".to_string(),
                Value::String("form_knurl".to_string()),
            );
            blocker.insert("values".to_string(), Value::Object(vals));
            blocker.insert(
                "reason".to_string(),
                Value::String(format!(
                    "DIN 82 RAA pitch {pitch_mm:.6} mm requires a sourced wheel and forming data."
                )),
            );
            return Ok(vec![blocker]);
        }

        let row = rows[0];
        let aid = req_str(row, "assembly_id")?;
        let cutting_for = |tool_row: &JsonMap<String, Value>,
                           role: &str,
                           diameter: f64|
         -> ScResult<JsonMap<String, Value>> {
            let row_aid = req_str(tool_row, "assembly_id")?;
            let configured = config_tools
                .get(row_aid)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(row_aid.to_string()))?;
            let mut limits = JsonMap::new();
            for name in ["maximum_doc", "maximum_feed", "max_rpm"] {
                if let Some(q) = get_qty(configured, name) {
                    limits.insert(name.to_string(), q);
                }
            }
            parameters(
                cut_mat,
                role,
                tool_row,
                diameter,
                max_spindle_rpm,
                // cutting_data.parameters default ra_um=3.2 (cutting_for passes no ra_um).
                3.2,
                Some(&limits),
                None,
                None,
            )
        };

        let tip_d = req_f64(k, "tip_diameter_mm")?;
        let blank_d = req_f64(k, "blank_diameter_mm")?;
        let root_d = req_f64(k, "root_diameter_mm")?;
        let mut cutting = match cutting_for(row, "knurl", tip_d) {
            Ok(c) => c,
            Err(exc) => {
                let mut blocker = JsonMap::new();
                blocker.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                blocker.insert("feature_id".to_string(), Value::String(feat_id.to_string()));
                blocker.insert(
                    "reason".to_string(),
                    Value::String(exc.message().to_string()),
                );
                return Ok(vec![blocker]);
            }
        };
        cutting.insert(
            "radial_step_mm".to_string(),
            Value::from((blank_d - root_d) / 2.0),
        );

        let wheel_width = req_f64(row, "wheel_width_mm")?;
        let z0 = req_f64(k, "z0_mm")?;
        let z1 = req_f64(k, "z1_mm")?;
        let stock_z_max = req_f64(stock, "z_max_mm")?;
        let stock_r = req_f64(stock, "radius_mm")?;
        let overhang = ((wheel_width - (z1 - z0)) / 2.0).max(0.0);
        if overhang > 0.0 {
            let rear = features
                .iter()
                .filter_map(|f| f.get("points_zr").and_then(Value::as_array))
                .flatten()
                .filter_map(|p| p.as_array().and_then(|a| val_f64(a.first())))
                .fold(f64::INFINITY, f64::min);
            if (z0 - rear).abs() <= 1e-6 {
                let blade = all_rows.iter().find(|r| {
                    if r.get("role").and_then(Value::as_str) != Some("partoff") {
                        return false;
                    }
                    let Some(r_aid) = r.get("assembly_id").and_then(Value::as_str) else {
                        return false;
                    };
                    let Some(cfg) = config_tools.get(r_aid).and_then(Value::as_object) else {
                        return false;
                    };
                    let gw = get_qty(cfg, "groove_width_mm")
                        .as_ref()
                        .and_then(|v| val_f64(Some(v)))
                        .unwrap_or(0.0);
                    gw >= overhang && mats_match(r, material)
                });
                let Some(blade_row) = blade else {
                    let mut vals = JsonMap::new();
                    vals.insert("required_clearance_mm".to_string(), Value::from(overhang));
                    let mut blocker = JsonMap::new();
                    blocker.insert(
                        "code".to_string(),
                        Value::String("tool_missing_for_feature".to_string()),
                    );
                    blocker.insert("feature_id".to_string(), Value::String(feat_id.to_string()));
                    blocker.insert(
                        "detail".to_string(),
                        Value::String("knurl_rear_clearance_unavailable".to_string()),
                    );
                    blocker.insert(
                        "tool_role".to_string(),
                        Value::String("partoff".to_string()),
                    );
                    blocker.insert("values".to_string(), Value::Object(vals));
                    blocker.insert(
                        "reason".to_string(),
                        Value::String(format!(
                            "The knurl wheel needs {overhang:.3} mm of rear clearance before parting."
                        )),
                    );
                    return Ok(vec![blocker]);
                };
                let blade_aid = req_str(blade_row, "assembly_id")?;
                let blade_cfg = config_tools
                    .get(blade_aid)
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError(blade_aid.to_string()))?;
                let width = get_qty(blade_cfg, "groove_width_mm")
                    .as_ref()
                    .and_then(|v| val_f64(Some(v)))
                    .ok_or_else(|| ScError::ValueError("groove_width_mm required".to_string()))?;
                let mut clearance_cutting = match cutting_for(blade_row, "part_off", stock_r * 2.0)
                {
                    Ok(c) => c,
                    Err(exc) => {
                        let mut blocker = JsonMap::new();
                        blocker.insert(
                            "code".to_string(),
                            Value::String("tool_missing_for_feature".to_string()),
                        );
                        blocker
                            .insert("feature_id".to_string(), Value::String(feat_id.to_string()));
                        blocker.insert(
                            "reason".to_string(),
                            Value::String(exc.message().to_string()),
                        );
                        return Ok(vec![blocker]);
                    }
                };
                // Keep the existing clearance pass spacing within the blade limits.
                let cur_step = val_f64(clearance_cutting.get("radial_step_mm")).unwrap_or(1.0);
                clearance_cutting.insert(
                    "radial_step_mm".to_string(),
                    Value::from(1.0_f64.min(cur_step)),
                );
                clearance_cutting.insert("finish_allowance_mm".to_string(), Value::from(0.0));

                let mut prep_task = JsonMap::new();
                prep_task.insert("feature_id".to_string(), Value::String(feat_id.to_string()));
                prep_task.insert(
                    "strategy".to_string(),
                    Value::String("knurl_prepare".to_string()),
                );
                prep_task.insert(
                    "operation_kind".to_string(),
                    Value::String("od_finish".to_string()),
                );
                prep_task.insert(
                    "cutting_role".to_string(),
                    Value::String("part_off".to_string()),
                );
                prep_task.insert("tool_id".to_string(), Value::String(blade_aid.to_string()));
                prep_task.insert("tool_code".to_string(), Value::from(707));
                prep_task.insert("setup_id".to_string(), Value::String("turning".to_string()));
                prep_task.insert("knurl".to_string(), Value::Object(k.clone()));
                prep_task.insert("clearance_z_mm".to_string(), Value::from(z0 - width));
                prep_task.insert(
                    "initial_position_zr".to_string(),
                    serde_json::json!([stock_z_max + 12.0, stock_r + 6.0]),
                );
                prep_task.insert(
                    "clearance_radius_mm".to_string(),
                    Value::from(stock_r + 6.0),
                );
                prep_task.insert("cutting".to_string(), Value::Object(clearance_cutting));
                prep_task.insert(
                    "notes".to_string(),
                    serde_json::json!([
                        "Clear the rear wheel overhang in the parting allowance before knurling."
                    ]),
                );
                tasks.push(prep_task);

                let mut sel = JsonMap::new();
                sel.insert(
                    "assembly_id".to_string(),
                    Value::String(blade_aid.to_string()),
                );
                sel.insert("role".to_string(), Value::String("partoff".to_string()));
                selected.push(sel);
            }
        }

        let shank_width = req_f64(row, "shank_width_mm")?;
        let mut knurl_task = JsonMap::new();
        knurl_task.insert("feature_id".to_string(), Value::String(feat_id.to_string()));
        knurl_task.insert(
            "strategy".to_string(),
            Value::String("form_knurl".to_string()),
        );
        knurl_task.insert(
            "operation_kind".to_string(),
            Value::String("form_knurl".to_string()),
        );
        knurl_task.insert("tool_id".to_string(), Value::String(aid.to_string()));
        knurl_task.insert("tool_code".to_string(), Value::from(808));
        knurl_task.insert("setup_id".to_string(), Value::String("turning".to_string()));
        knurl_task.insert("knurl".to_string(), Value::Object(k.clone()));
        knurl_task.insert(
            "initial_position_zr".to_string(),
            serde_json::json!([stock_z_max + 12.0 + shank_width / 2.0, stock_r + 6.0]),
        );
        knurl_task.insert(
            "clearance_radius_mm".to_string(),
            Value::from(stock_r + 6.0),
        );
        knurl_task.insert("cutting".to_string(), Value::Object(cutting));
        knurl_task.insert(
            "pitch_mm".to_string(),
            wheel_pitch(k).map(Value::from).unwrap_or(Value::Null),
        );
        if let Some(mto) = made_to_order {
            knurl_task.insert("made_to_order".to_string(), Value::Object(mto));
        }
        knurl_task.insert(
            "notes".to_string(),
            serde_json::json!([
                "The single wheel applies a radial forming force.",
                "The forming force and thin-wall deformation are not verified.",
                "Complete the final bore finish after knurling.",
                "Adjust the provisional blank diameter after the first-part check."
            ]),
        );
        tasks.push(knurl_task);

        let mut sel = JsonMap::new();
        sel.insert("assembly_id".to_string(), Value::String(aid.to_string()));
        sel.insert("role".to_string(), Value::String("form_knurl".to_string()));
        selected.push(sel);
    }

    // Keep OD finishing before forming. Move the ID sequence after forming,
    // including its pilot and final reamer, without changing its internal order.
    let mut by_id: IndexMap<&str, &JsonMap<String, Value>> = IndexMap::new();
    for f in features {
        if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
            by_id.insert(fid, f);
        }
    }
    let existing_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut external: Vec<JsonMap<String, Value>> = Vec::new();
    let mut internal: Vec<JsonMap<String, Value>> = Vec::new();
    let mut separation: Vec<JsonMap<String, Value>> = Vec::new();
    for task in existing_ops {
        let fid = task.get("feature_id").and_then(Value::as_str).unwrap_or("");
        let f = by_id
            .get(fid)
            .copied()
            .ok_or_else(|| ScError::KeyError(fid.to_string()))?;
        let strat = task.get("strategy").and_then(Value::as_str).unwrap_or("");
        if strat == "parting" {
            separation.push(task);
        } else if f.get("side").and_then(Value::as_str) == Some("id")
            || matches!(strat, "drilling" | "pilot_drilling" | "boring")
        {
            internal.push(task);
        } else {
            external.push(task);
        }
    }
    let mut combined =
        Vec::with_capacity(external.len() + tasks.len() + internal.len() + separation.len());
    combined.extend(external);
    combined.extend(tasks);
    combined.extend(internal);
    combined.extend(separation);
    for task in &mut combined {
        task.shift_remove("transition");
    }
    if let Some(h) = hooks {
        (h.attach_exchange)(&mut combined, stock, config)?;
    }
    planned.insert(
        "operations".to_string(),
        Value::Array(combined.into_iter().map(Value::Object).collect()),
    );
    let mut sel_tools = planned
        .get("selected_tools")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    sel_tools.extend(selected.into_iter().map(Value::Object));
    planned.insert("selected_tools".to_string(), Value::Array(sel_tools));
    Ok(Vec::new())
}

// py: lathe_cam/knurl_strategy.py::plan_knurl_clearance @ eddfd3619ffc
#[allow(clippy::too_many_arguments)]
pub fn plan_knurl_clearance(
    task: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    feed: f64,
    rpm: f64,
    radial_step: f64,
    frame_id: &str,
) -> ScResult<MotionStream> {
    let k = task
        .get("knurl")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("knurl".to_string()))?;
    if !finite_f64(radial_step) || radial_step <= 0.0 {
        return Err(ScError::ValueError(
            "The knurl clearance pass requires a positive radial step".to_string(),
        ));
    }
    let poly = cutting_polygon(tool)?;
    let z = req_f64(task, "clearance_z_mm")?;
    let max_poly_z = poly.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let z0 = req_f64(k, "z0_mm")?;
    if tool.role.as_deref() != Some("partoff") || z + max_poly_z > z0 + 1e-7 {
        return Err(ScError::ValueError(
            "The knurl clearance blade enters the retained part".to_string(),
        ));
    }
    let mut points: Vec<TurningMove> = vec![
        ("rapid".to_string(), (initial.0, clearance_radius), None),
        ("rapid".to_string(), (z, clearance_radius), None),
    ];
    let mut radius = initial.1;
    let root = req_f64(k, "root_diameter_mm")? / 2.0;
    while radius > root {
        radius = root.max(radius - radial_step);
        points.push(("linear".to_string(), (z, radius), None));
    }
    points.push(("linear".to_string(), (z, clearance_radius), None));
    points.push(("rapid".to_string(), initial, None));
    _stream(
        &points, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )
}

// py: lathe_cam/knurl_strategy.py::plan_form_knurl @ a8886e9b3209
#[allow(clippy::too_many_arguments)]
pub fn plan_form_knurl(
    k: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    initial: (f64, f64),
    clearance_radius: f64,
    feed: f64,
    rpm: f64,
    axial_feed_mm_rev: f64,
    frame_id: &str,
    _radial_step: Option<f64>,
) -> ScResult<MotionStream> {
    if tool.role.as_deref() != Some("form_knurl")
        || k.get("pattern").and_then(Value::as_str) != Some("straight")
    {
        return Err(ScError::ValueError(
            "form knurl requires a straight knurl and forming wheel".to_string(),
        ));
    }
    let polygon = cutting_polygon(tool)?;
    let max_z = polygon
        .iter()
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let width = max_z - min_z;
    let blank_d = req_f64(k, "blank_diameter_mm")?;
    let root_d = req_f64(k, "root_diameter_mm")?;
    let depth = (blank_d - root_d) / 2.0;
    if width <= 0.0 || depth <= 0.0 || !finite_f64(axial_feed_mm_rev) || axial_feed_mm_rev <= 0.0 {
        return Err(ScError::ValueError(
            "knurl width, depth, and feed must be positive".to_string(),
        ));
    }
    let z0 = req_f64(k, "z0_mm")?;
    let z1 = req_f64(k, "z1_mm")?;
    let length = z1 - z0;
    let start = if length <= width {
        (z0 + z1) / 2.0
    } else {
        z1 - width / 2.0
    };
    let end = if length <= width {
        start
    } else {
        z0 + width / 2.0
    };
    let root = root_d / 2.0;
    let mut points: Vec<TurningMove> = vec![
        ("rapid".to_string(), (initial.0, clearance_radius), None),
        ("rapid".to_string(), (start, clearance_radius), None),
        ("linear".to_string(), (start, root), None),
    ];
    if end != start {
        points.push(("linear".to_string(), (end, root), None));
    }
    points.push(("linear".to_string(), (end, clearance_radius), None));
    points.push(("rapid".to_string(), initial, None));

    let mut stream = _stream(
        &points, operation, tool, setup_id, frame_id, feed, rpm, initial,
    )?;
    let mut events: Vec<MotionEvent> = Vec::with_capacity(stream.events.len() + 1);
    for mut e in stream.events {
        if e.kind == "linear" {
            let sr = e
                .start
                .as_ref()
                .and_then(|p| p.linear_mm.get("R").copied().flatten());
            let er = e
                .end
                .as_ref()
                .and_then(|p| p.linear_mm.get("R").copied().flatten());
            if sr.is_some() && sr == er {
                e.feed.value = Some(axial_feed_mm_rev);
            }
            // Dwell after the full-depth plunge/traverse, before radial withdrawal.
            if sr == Some(root) && er.is_some_and(|r| r > root) {
                let mut params = IndexMap::new();
                let dwell_s = ((60000.0 * (DWELL_REVOLUTIONS as f64) / rpm).ceil()) / 1000.0;
                params.insert(
                    "seconds".to_string(),
                    declared(Some(Value::from(dwell_s)), Some("s"), None, None, None),
                );
                events.push(MotionEvent {
                    event_id: format!("{operation}:dwell"),
                    kind: "dwell".to_string(),
                    operation_id: Some(operation.to_string()),
                    tool_id: Some(tool.tool_id.clone()),
                    setup_id: Some(setup_id.to_string()),
                    start: None,
                    end: None,
                    feed: FeedContract::default(),
                    spindle_rpm: Some(rpm),
                    synchronization: None,
                    reference_point: "unresolved".to_string(),
                    compensation: declared(None, None, None, None, None),
                    arc_center_offset_mm: IndexMap::new(),
                    plane: None,
                    requirement_ids: Vec::new(),
                    source_path: String::new(),
                    native_kind: None,
                    parameters: params,
                });
            }
        }
        events.push(e);
    }
    stream.events = events;
    stream.content_sha256 = String::new();
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/knurl_strategy.py::replay_form_knurl @ d0c9f96a18ab
#[allow(clippy::too_many_arguments)]
pub fn replay_form_knurl(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    knurl: &JsonMap<String, Value>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<SolidReplayResult> {
    // Check actual holder, wheel, rapids and off-band contact. Do not cut stock.
    if origin != (0.0, 0.0, 0.0) || axis != (0.0, 0.0, 1.0) {
        return Err(ScError::ValueError(
            "knurl replay requires canonical spindle geometry".to_string(),
        ));
    }
    let root_r = req_f64(knurl, "root_diameter_mm")? / 2.0;
    let tip_r = req_f64(knurl, "tip_diameter_mm")? / 2.0;
    let z0 = req_f64(knurl, "z0_mm")?;
    let z1 = req_f64(knurl, "z1_mm")?;
    for e in &stream.events {
        let tid = e
            .tool_id
            .as_deref()
            .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
        let tool = tools
            .get(tid)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        if tool.role.as_deref() != Some("form_knurl") {
            // The production block includes the previous tool's G28 return.
            // Keep its complete stock/holder rapid checks in the common replay.
            if e.kind == "rapid" {
                continue;
            }
            return Err(ScError::ValueError(
                "knurl replay contains feed motion with a cutting tool".to_string(),
            ));
        }
        if e.kind == "linear" {
            let poly = cutting_polygon(tool)?;
            let max_pz = poly.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
            let min_pz = poly.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
            for pt_opt in [&e.start, &e.end] {
                let pt = pt_opt.as_ref().ok_or_else(|| {
                    ScError::ValueError("linear move missing endpoint".to_string())
                })?;
                let pr = pt
                    .linear_mm
                    .get("R")
                    .copied()
                    .flatten()
                    .ok_or_else(|| ScError::KeyError("R".to_string()))?;
                let pz = pt
                    .linear_mm
                    .get("Z")
                    .copied()
                    .flatten()
                    .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
                if pr < root_r - 1e-7 {
                    return Err(ScError::ValueError(
                        "knurl wheel exceeds the declared root depth".to_string(),
                    ));
                }
                if pr < tip_r && (pz + max_pz < z0 || pz + min_pz > z1) {
                    return Err(ScError::ValueError(
                        "knurl wheel does not contact the declared band".to_string(),
                    ));
                }
            }
        }
    }
    let ax_dir =
        gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let ax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, z0), &ax_dir)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let length = z1 - z0;
    let outer = BRepPrimAPI_MakeCylinder::new(&ax, tip_r + 1e-5, length)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let core = BRepPrimAPI_MakeCylinder::new(&ax, root_r, length)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let band = boolean("cut", &outer, &core)?;
    // Guard actual stock outside the permitted OD annulus, including residual
    // stock and the bore. The wheel may contact only the declared forming zone.
    let mut guard = boolean("cut", stock, &band)?;
    if let Some(prot) = protected {
        let prot_outside = boolean("cut", prot, &band)?;
        guard = boolean("fuse", &guard, &prot_outside)?;
    }
    let _ = finite;
    Ok(replay(
        stream,
        stock,
        tools,
        Some(&guard),
        fixtures,
        origin,
        axis,
        radial,
    ))
}
