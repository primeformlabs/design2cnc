//! Part 02 of `lathe_cam/uploaded_turning.py` (12 functions).

use std::collections::BTreeSet;
use std::f64::consts::PI;

use sc_py::{IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::finite;
use crate::cutting_data::{load_cutting_data, parameters, spindle_power_limit_kw};
use crate::groove_fit::{
    blade_fits, groove_mouth_feature, minimum_free_gap, radial_bounds, width_deviation,
};
use crate::iso_tooling::nominal_tool_geometry;
use crate::procurable_tools::{tool_rows_arc, tool_rows_by_id_arc};
use crate::tapping::plan_tapping;
use crate::thread_cycle::{machine_spindle_max_rpm, ToolOrRow};
use crate::tool_availability::{purchase_cost, tier_rank};
use crate::turning_arcs::angle_splits;
use crate::turning_strategies::WINDOW_GAP_MM;

use super::part_01::{
    _axis_pin_radius, _candidates, _open_axial_limits, _quantity, external_station_fits,
    face_groove_collars, parting_depth,
};
use super::part_03::{_cutting_polygon, _holder_polygon, tool_from_configuration};
use super::{dist2, f_id, fmt_g, poly_from_val, pts_zr, val_f64, CLEANUP_WINDOW_MARGIN_MM, _BASIS};

// py: lathe_cam/uploaded_turning.py::_parting_operation @ a943915d1e1d
pub fn _parting_operation(
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    _selection: &JsonMap<String, Value>,
    assignment: &JsonMap<String, Value>,
    material: &Value,
    machine: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    if matches!(
        stock.get("blank").and_then(Value::as_str),
        Some("sawn_slice" | "plate_blank")
    ) {
        return Ok(JsonMap::new());
    }
    let Some((wall, depth, inner)) = parting_depth(features, stock) else {
        return Ok(JsonMap::new());
    };
    let stock_r = val_f64(stock.get("radius_mm"))
        .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?;
    let stop = stock_r - depth;
    let blades: Vec<JsonMap<String, Value>> = _candidates(config, machine, "partoff", material)?
        .into_iter()
        .filter(|item| {
            item.get("role").and_then(Value::as_str) == Some("partoff")
                && val_f64(_quantity(item, "groove_width_mm").as_ref()).is_some_and(|w| w != 0.0)
        })
        .collect();
    if blades.is_empty() {
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("no_compatible_parting_tool".to_string()),
        );
        blocker.insert(
            "tool_role".to_string(),
            Value::String("partoff".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String("No parting tool is available for this material.".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("blocker".to_string(), Value::Object(blocker));
        return Ok(out);
    }
    let part = blades
        .iter()
        .find(|item| val_f64(_quantity(item, "reach_mm").as_ref()).unwrap_or(0.0) + 1e-9 >= depth);
    let Some(part) = part else {
        let reach = blades
            .iter()
            .map(|item| val_f64(_quantity(item, "reach_mm").as_ref()).unwrap_or(0.0))
            .fold(f64::NEG_INFINITY, f64::max);
        let mut values = JsonMap::new();
        values.insert("bar_diameter_mm".to_string(), Value::from(2.0 * stock_r));
        values.insert("required_depth_mm".to_string(), Value::from(depth));
        values.insert("tool_depth_mm".to_string(), Value::from(reach));
        if inner > 1e-6 {
            values.insert("bore_diameter_mm".to_string(), Value::from(2.0 * inner));
        }
        let station = machine
            .get("turret")
            .and_then(Value::as_object)
            .and_then(|t| t.get("external_shank_mm"))
            .and_then(Value::as_array);
        let mut no_pool_machine = machine.clone();
        no_pool_machine.insert("tool_pool".to_string(), Value::Null);
        let mut turret = reach;
        for row in tool_rows_arc(&no_pool_machine)?.iter() {
            if row.get("role").and_then(Value::as_str) == Some("partoff")
                && row.get("reach_mm").is_some_and(finite)
                && external_station_fits(row, Some(machine), Some(&["partoff"]))
            {
                if let Some(rr) = val_f64(row.get("reach_mm")) {
                    turret = turret.max(rr);
                }
            }
        }
        let where_str = if let Some(st) = station.filter(|s| s.len() >= 2) {
            format!(
                "the {} x {} mm turret station",
                fmt_g(val_f64(st.first()).unwrap_or(0.0)),
                fmt_g(val_f64(st.get(1)).unwrap_or(0.0)),
            )
        } else {
            "the turret".to_string()
        };
        let longest = if turret + 1e-9 < depth {
            values.insert("tool_depth_mm".to_string(), Value::from(turret));
            values.insert("material_tool_depth_mm".to_string(), Value::from(reach));
            format!(
                "The longest parting blade for {where_str} cuts {} mm deep.",
                fmt_g(turret)
            )
        } else {
            values.insert("turret_blade_depth_mm".to_string(), Value::from(turret));
            format!(
                "The longest parting tool for this material cuts {} mm deep.",
                fmt_g(reach)
            )
        };
        if let Some(st) = station.filter(|s| !s.is_empty()) {
            if let Some(sh) = val_f64(st.first()) {
                values.insert("external_shank_mm".to_string(), Value::from(sh));
            }
        }
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("parting_reach_insufficient".to_string()),
        );
        blocker.insert(
            "tool_role".to_string(),
            Value::String("partoff".to_string()),
        );
        blocker.insert("values".to_string(), Value::Object(values));
        blocker.insert(
            "feature_ids".to_string(),
            Value::Array(vec![Value::String(f_id(&wall).to_string())]),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(format!(
                "The parting tool must cut {} mm deep to separate the part from the {} mm bar. {longest}",
                fmt_g(depth),
                fmt_g(2.0 * stock_r),
            )),
        );
        let mut out = JsonMap::new();
        out.insert("blocker".to_string(), Value::Object(blocker));
        return Ok(out);
    };
    let width = val_f64(_quantity(part, "groove_width_mm").as_ref()).unwrap_or(0.0);
    let boundary = pts_zr(&wall)[0].0;
    let stock_z_min = val_f64(stock.get("z_min_mm")).unwrap_or(0.0);
    let stock_z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
    if boundary - width <= stock_z_min + 1e-9 {
        return Ok(JsonMap::new());
    }
    let rad_clr = val_f64(assignment.get("radial_clearance_mm")).unwrap_or(0.0);
    let ax_clr = val_f64(assignment.get("axial_clearance_mm")).unwrap_or(0.0);
    let clearance = stock_r + rad_clr;
    let retained_z = (boundary + 1.0).min(stock_z_max - 1e-4);
    let mut id_radii: Vec<f64> = Vec::new();
    let mut od_radii: Vec<f64> = Vec::new();
    for feature in features {
        let fside = feature.get("side").and_then(Value::as_str).unwrap_or("");
        if !matches!(fside, "id" | "od") || !f_id(feature).starts_with("profile:") {
            continue;
        }
        let points = pts_zr(feature);
        for w in points.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.0.min(b.0) <= retained_z && retained_z <= a.0.max(b.0) && (a.0 - b.0).abs() > 1e-9
            {
                let r = a.1 + (b.1 - a.1) * (retained_z - a.0) / (b.0 - a.0);
                if fside == "id" {
                    id_radii.push(r);
                } else {
                    od_radii.push(r);
                }
            }
        }
    }
    let ret_inner = id_radii.into_iter().reduce(f64::max).unwrap_or(0.0);
    let ret_outer = od_radii.into_iter().reduce(f64::min).unwrap_or(stock_r);
    let assign_cut = assignment.get("cutting").and_then(Value::as_object);
    let mut cut = JsonMap::new();
    cut.insert(
        "feed".to_string(),
        assign_cut
            .and_then(|c| c.get("feed"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    cut.insert(
        "rpm".to_string(),
        assign_cut
            .and_then(|c| c.get("rpm"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    let mut op = JsonMap::new();
    op.insert(
        "feature_id".to_string(),
        Value::String(f_id(&wall).to_string()),
    );
    op.insert("strategy".to_string(), Value::String("parting".to_string()));
    op.insert(
        "tool_id".to_string(),
        part.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert("tool_code".to_string(), Value::from(105));
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert("retained_z_sign".to_string(), Value::from(1));
    op.insert(
        "retained_point_mm".to_string(),
        Value::Array(vec![
            Value::from(0.0),
            Value::from((ret_inner + ret_outer) / 2.0),
            Value::from(retained_z),
        ]),
    );
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![
            Value::from(stock_z_max + ax_clr),
            Value::from(clearance),
        ]),
    );
    op.insert("clearance_radius_mm".to_string(), Value::from(clearance));
    op.insert("stop_radius_mm".to_string(), Value::from(stop));
    op.insert("cutting".to_string(), Value::Object(cut));
    let mut out = JsonMap::new();
    out.insert("operation".to_string(), Value::Object(op));
    Ok(out)
}

// py: lathe_cam/uploaded_turning.py::_park @ cb822d4fc189
pub fn _park(position: (f64, f64)) -> JsonMap<String, Value> {
    let mut lin = JsonMap::new();
    lin.insert("Z".to_string(), Value::from(position.0));
    lin.insert("R".to_string(), Value::from(position.1));
    let mut out = JsonMap::new();
    out.insert(
        "frame_id".to_string(),
        Value::String("original_spindle".to_string()),
    );
    out.insert("linear_mm".to_string(), Value::Object(lin));
    out.insert("rotary_deg".to_string(), Value::Object(JsonMap::new()));
    out.insert("spindle_phase_deg".to_string(), Value::Null);
    out
}

// py: lathe_cam/uploaded_turning.py::_attach_exchange @ 0861b1024bb8
pub fn _attach_exchange(
    operations: &mut [JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
) -> ScResult<()> {
    let prov = config
        .get("provisional")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("provisional".to_string()))?;
    let p_val = |k: &str| -> f64 {
        prov.get(k)
            .and_then(Value::as_object)
            .and_then(|m| val_f64(m.get("value")))
            .unwrap_or(0.0)
    };
    let tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let stock_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
    let stock_z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
    let rad_clr = p_val("radial_clearance_mm");
    let ax_clr = p_val("axial_clearance_mm");
    let ex_rad = p_val("exchange_radius_mm");
    let ex_len = p_val("exchange_length_mm");

    let radius = ex_rad + stock_r + rad_clr + 40.0;
    let mut length = ex_len;
    for task in operations.iter() {
        let tid = task.get("tool_id").and_then(Value::as_str).unwrap_or("");
        if let Some(tool) = tools.get(tid).and_then(Value::as_object) {
            let r = val_f64(_quantity(tool, "reach_mm").as_ref()).unwrap_or(0.0);
            length = length.max(r + 40.0);
            if let Some(body) = poly_from_val(_quantity(tool, "holder_clearance_envelope").as_ref())
            {
                if let Some(max_z) = body.iter().map(|p| p.0).reduce(f64::max) {
                    length = length.max(max_z + 1.0);
                }
            }
        }
    }
    let park_z = stock_z_max + ax_clr;
    let home_z = ex_len;
    let margin = 10.0_f64.min(ax_clr - 1.0);
    let mut enclosure = JsonMap::new();
    enclosure.insert("kind".to_string(), Value::String("cylinder".to_string()));
    enclosure.insert("radius_mm".to_string(), Value::from(radius));
    let base_z_min = park_z.min(home_z) - margin;
    enclosure.insert("z_min_mm".to_string(), Value::from(base_z_min));
    enclosure.insert(
        "z_max_mm".to_string(),
        Value::from(park_z.max(home_z) + length),
    );

    let mut lower_z = base_z_min;
    let mut inner_radius = stock_r + rad_clr;

    for task in operations.iter() {
        let tid = task.get("tool_id").and_then(Value::as_str).unwrap_or("");
        let Some(tool) = tools.get(tid).and_then(Value::as_object) else {
            continue;
        };
        if _quantity(tool, "hand").and_then(|v| v.as_str().map(ToString::to_string))
            != Some("left_hand".to_string())
        {
            continue;
        }
        let nom_row = tool
            .get("procurement")
            .and_then(Value::as_object)
            .unwrap_or(tool);
        let polygon = poly_from_val(nominal_tool_geometry(nom_row).get("cutting_polygon_zr_mm"));
        let holder = poly_from_val(
            _holder_polygon(tool, tool.get("role").and_then(Value::as_str))?.as_ref(),
        );
        let init_r = task
            .get("initial_position_zr")
            .and_then(Value::as_array)
            .and_then(|a| val_f64(a.get(1)))
            .unwrap_or(0.0);
        for body in [polygon, holder].into_iter().flatten() {
            if body.is_empty() {
                continue;
            }
            let min_z = body.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let min_r = body.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let extent = park_z.min(home_z) + min_z - 0.1;
            if extent < lower_z {
                lower_z = extent;
            }
            if extent < base_z_min {
                inner_radius = inner_radius.min(init_r + min_r - 0.1);
            }
        }
    }

    for task in operations.iter() {
        let Some(start) = task.get("initial_position_zr").and_then(Value::as_array) else {
            continue;
        };
        let (Some(sz), Some(sr)) = (val_f64(start.first()), val_f64(start.get(1))) else {
            continue;
        };
        if sz >= park_z - 1e-9 {
            continue;
        }
        let tid = task.get("tool_id").and_then(Value::as_str).unwrap_or("");
        let Some(tool) = tools.get(tid).and_then(Value::as_object) else {
            continue;
        };
        let nom_row = tool
            .get("procurement")
            .and_then(Value::as_object)
            .unwrap_or(tool);
        let mut bodies: Vec<(f64, f64)> =
            poly_from_val(nominal_tool_geometry(nom_row).get("cutting_polygon_zr_mm"))
                .unwrap_or_default();
        if let Some(hp) =
            poly_from_val(_holder_polygon(tool, tool.get("role").and_then(Value::as_str))?.as_ref())
        {
            bodies.extend(hp);
        }
        let min_z = bodies.iter().map(|p| p.0).reduce(f64::min).unwrap_or(0.0);
        let min_r = bodies.iter().map(|p| p.1).reduce(f64::min).unwrap_or(0.0);
        lower_z = lower_z.min(sz - margin).min(sz + min_z - 0.1);
        inner_radius = inner_radius.min(sr + min_r - 0.1);
    }

    if lower_z < base_z_min {
        enclosure.insert(
            "kind".to_string(),
            Value::String("stepped_cylinder".to_string()),
        );
        enclosure.insert("z_step_mm".to_string(), Value::from(base_z_min));
        enclosure.insert("z_min_mm".to_string(), Value::from(lower_z));
        enclosure.insert("inner_radius_mm".to_string(), Value::from(inner_radius));
    }
    if home_z < park_z {
        enclosure.insert(
            "kind".to_string(),
            Value::String("stepped_cylinder".to_string()),
        );
        enclosure.insert("z_step_mm".to_string(), Value::from(park_z - margin));
        enclosure.insert("inner_radius_mm".to_string(), Value::from(inner_radius));
    }

    for i in 1..operations.len() {
        let prev_tool = operations[i - 1].get("tool_id").cloned();
        let prev_setup = operations[i - 1].get("setup_id").cloned();
        let prev_init = operations[i - 1]
            .get("initial_position_zr")
            .and_then(Value::as_array)
            .and_then(|a| Some((val_f64(a.first())?, val_f64(a.get(1))?)));
        let task = &mut operations[i];
        let stop = task.get("measurement_stop_before") == Some(&Value::Bool(true))
            || matches!(
                task.get("tailstock_before").and_then(Value::as_str),
                Some("engage" | "retract")
            );
        let task_init = task
            .get("initial_position_zr")
            .and_then(Value::as_array)
            .and_then(|a| Some((val_f64(a.first())?, val_f64(a.get(1))?)));
        let same_tool_setup = prev_tool == task.get("tool_id").cloned()
            && prev_setup == task.get("setup_id").cloned();
        if (same_tool_setup && !stop) || prev_init.is_none() || task_init.is_none() {
            continue;
        }
        let manual = prev_setup != task.get("setup_id").cloned() || stop;
        let mut trans = JsonMap::new();
        trans.insert(
            "kind".to_string(),
            Value::String(
                (if manual {
                    "manual_stage_boundary"
                } else {
                    "automatic_tool_change"
                })
                .to_string(),
            ),
        );
        trans.insert("manual_stage_boundary".to_string(), Value::Bool(manual));
        trans.insert("spindles_stopped".to_string(), Value::Bool(true));
        trans.insert(
            "enclosure_basis".to_string(),
            Value::String("declared_complete_tool_exchange_sweep".to_string()),
        );
        trans.insert(
            "evidence_status".to_string(),
            Value::String("assumed".to_string()),
        );
        trans.insert("basis".to_string(), Value::String(_BASIS.to_string()));
        trans.insert(
            "from_position".to_string(),
            Value::Object(_park(prev_init.unwrap())),
        );
        trans.insert(
            "to_position".to_string(),
            Value::Object(_park(task_init.unwrap())),
        );
        trans.insert(
            "tool_exchange_enclosure".to_string(),
            Value::Object(enclosure.clone()),
        );
        task.insert("transition".to_string(), Value::Object(trans));
    }
    Ok(())
}

// py: lathe_cam/uploaded_turning.py::apply_cutting_data @ c076b510f9a0
pub fn apply_cutting_data(
    operations: &mut [JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    ra_um: f64,
    selection: Option<&JsonMap<String, Value>>,
) -> ScResult<()> {
    let power_limit = spindle_power_limit_kw(Some(machine));
    let rows = tool_rows_by_id_arc(machine)?;
    let by_id: IndexMap<String, &JsonMap<String, Value>> =
        features.iter().map(|f| (f_id(f).to_string(), f)).collect();
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;

    for task in operations.iter_mut() {
        let strategy = task
            .get("strategy")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let tid = task
            .get("tool_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?
            .to_string();
        if strategy == "tapping" {
            let row = rows
                .get(&tid)
                .ok_or_else(|| ScError::KeyError(tid.clone()))?;
            let tool_cfg = config_tools
                .get(&tid)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(tid.clone()))?;
            let tap_mat = task.get("tapping_material").unwrap_or(material);
            let contract = tool_from_configuration(tool_cfg, row, tap_mat, false)?;
            let holder_id = row
                .get("holder_id")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("holder_id".to_string()))?;
            let holder_row = rows
                .get(holder_id)
                .ok_or_else(|| ScError::KeyError(holder_id.to_string()))?;
            let thread = task
                .get("thread")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("thread".to_string()))?;
            let tap_hole = task
                .get("tapping_hole")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("tapping_hole".to_string()))?;
            let plan = plan_tapping(
                thread,
                tap_hole,
                &ToolOrRow::Contract(&contract),
                holder_row,
                machine,
                material,
            )
            .map_err(ScError::from)?;
            let mut cd = JsonMap::new();
            cd.insert(
                "source".to_string(),
                plan.get("cutting_data_source")
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            let mut cut = JsonMap::new();
            cut.insert(
                "feed".to_string(),
                plan.get("pitch_mm").cloned().unwrap_or(Value::Null),
            );
            cut.insert(
                "rpm".to_string(),
                plan.get("rpm").cloned().unwrap_or(Value::Null),
            );
            cut.insert(
                "max_rpm".to_string(),
                plan.get("max_rpm").cloned().unwrap_or(Value::Null),
            );
            cut.insert(
                "vc_m_min".to_string(),
                plan.get("vc_m_min").cloned().unwrap_or(Value::Null),
            );
            cut.insert("cutting_data".to_string(), Value::Object(cd));
            task.insert("tapping_plan".to_string(), Value::Object(plan));
            task.insert("cutting".to_string(), Value::Object(cut));
            continue;
        }
        let row = rows
            .get(&tid)
            .ok_or_else(|| ScError::KeyError(tid.clone()))?;
        let fid = task
            .get("feature_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("feature_id".to_string()))?;
        let feature = by_id
            .get(fid)
            .copied()
            .ok_or_else(|| ScError::KeyError(fid.to_string()))?;
        let old = task
            .get("cutting")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let kind = task.get("operation_kind").and_then(Value::as_str);
        let row_role = row.get("role").and_then(Value::as_str).unwrap_or("");
        let mut role = if strategy == "g76" {
            "thread".to_string()
        } else if matches!(strategy.as_str(), "drilling" | "pilot_drilling") {
            if kind == Some("ream") {
                "ream".to_string()
            } else {
                "drill".to_string()
            }
        } else if strategy == "groove" || matches!(row_role, "groove_external" | "groove_internal")
        {
            "groove".to_string()
        } else if strategy == "parting" {
            "part_off".to_string()
        } else if matches!(kind, Some("od_finish" | "id_finish")) {
            kind.unwrap().to_string()
        } else if feature.get("side").and_then(Value::as_str) == Some("radial_wall") {
            "face".to_string()
        } else if feature.get("side").and_then(Value::as_str) == Some("id") {
            "id_rough".to_string()
        } else {
            "od_rough".to_string()
        };
        if let Some(cr) = task.get("cutting_role").and_then(Value::as_str) {
            role = cr.to_string();
        }
        let tool = config_tools
            .get(&tid)
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError(tid.clone()))?;
        let mut limits = JsonMap::new();
        for name in ["maximum_doc", "maximum_feed", "max_rpm"] {
            if let Some(v) = _quantity(tool, name) {
                limits.insert(name.to_string(), v);
            }
        }
        let mut diameter = if matches!(role.as_str(), "drill" | "ream") {
            val_f64(_quantity(tool, "drill_dia_mm").as_ref())
        } else if role == "thread" {
            val_f64(task.get("entry_diameter_mm"))
        } else {
            None
        };
        if diameter.is_none_or(|d| d == 0.0) {
            diameter = Some(
                pts_zr(feature)
                    .into_iter()
                    .map(|p| 2.0 * p.1)
                    .reduce(f64::max)
                    .unwrap_or(1.0),
            );
        }
        let diameter = diameter.unwrap_or(1.0).max(1.0);
        let mut cutting_row = row.clone();
        if row_role == "od_finish" && !cutting_row.contains_key("chipbreaker") {
            cutting_row.insert(
                "chipbreaker".to_string(),
                Value::String("finish".to_string()),
            );
        }
        if let Some(nr) = _quantity(tool, "nose_radius_mm") {
            cutting_row.insert("nose_radius_mm".to_string(), nr);
        }
        let sel_role = selection
            .and_then(|s| s.get(&role))
            .and_then(Value::as_object);
        let mut data = parameters(
            material,
            &role,
            &cutting_row,
            diameter,
            machine_spindle_max_rpm(machine)?,
            ra_um,
            Some(&limits),
            sel_role,
            power_limit,
        )?;
        data.insert(
            "finish_allowance_mm".to_string(),
            old.get("finish_allowance_mm")
                .cloned()
                .unwrap_or_else(|| Value::from(0.0)),
        );
        let rad_step = val_f64(data.get("radial_step_mm")).unwrap_or(0.0);
        for (name, value) in &old {
            if !matches!(
                name.as_str(),
                "feed"
                    | "rpm"
                    | "vc_m_min"
                    | "max_rpm"
                    | "radial_step_mm"
                    | "cutting_data"
                    | "finish_allowance_mm"
            ) {
                if name == "peck_mm" {
                    if let Some(pv) = val_f64(Some(value)) {
                        data.insert(name.clone(), Value::from(pv.min(rad_step)));
                        continue;
                    }
                }
                data.insert(name.clone(), value.clone());
            }
        }
        if matches!(
            row_role,
            "groove_external" | "groove_internal" | "partoff" | "bore"
        ) {
            let polygon = _cutting_polygon(tool, row_role)?;
            let max_r = polygon
                .iter()
                .map(|p| p[1])
                .fold(f64::NEG_INFINITY, f64::max);
            let min_r = polygon.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
            let span = max_r - min_r;
            let nominal = nominal_tool_geometry(row);
            let has_nom = nominal
                .get("cutting_polygon_zr_mm")
                .is_some_and(|v| !v.is_null());
            if !has_nom && (row_role == "bore" || strategy == "profile") {
                let cur_rs = val_f64(data.get("radial_step_mm")).unwrap_or(0.0);
                data.insert(
                    "radial_step_mm".to_string(),
                    Value::from(cur_rs.min(span * 0.95)),
                );
            }
        }
        if role == "thread" {
            data.insert(
                "feed".to_string(),
                task.get("pitch_mm").cloned().unwrap_or(Value::Null),
            );
            data.insert(
                "rpm".to_string(),
                old.get("rpm").cloned().unwrap_or(Value::Null),
            );
            if let Some(old_rs) = old.get("radial_step_mm") {
                data.insert("radial_step_mm".to_string(), old_rs.clone());
            }
        }
        task.insert("cutting".to_string(), Value::Object(data));
    }
    Ok(())
}

/// Check whether a rounded insert's cutting core angularly reaches every normal along an arc
/// (independent of nose-radius fit or adjacent-wall clearance).
fn _arc_core_reaches(
    feature: &JsonMap<String, Value>,
    nominal: &JsonMap<String, Value>,
) -> ScResult<bool> {
    let Some(core) = poly_from_val(nominal.get("rounded_insert_core_zr_mm")) else {
        return Ok(false);
    };
    let center = feature
        .get("center_zr_mm")
        .and_then(Value::as_array)
        .and_then(|a| Some((val_f64(a.first())?, val_f64(a.get(1))?)))
        .ok_or_else(|| ScError::KeyError("center_zr_mm".to_string()))?;
    let pts = pts_zr(feature);
    let first = pts[0];
    let start = (first.1 - center.1).atan2(first.0 - center.0);
    let sweep = val_f64(feature.get("sweep_rad"))
        .ok_or_else(|| ScError::KeyError("sweep_rad".to_string()))?;
    let sign = if sweep > 0.0 { 1.0 } else { -1.0 };
    let mut extrema: Vec<f64> = Vec::with_capacity(core.len() * 2);
    for &(z, r) in &core {
        let a = r.atan2(z);
        extrema.push(a);
        extrema.push(a + PI);
    }
    for t in angle_splits(start, sweep, &extrema)? {
        let normal = (
            sign * (start + sweep * t).cos(),
            sign * (start + sweep * t).sin(),
        );
        let min_dot = core
            .iter()
            .map(|&(z, r)| normal.0 * z + normal.1 * r)
            .fold(f64::INFINITY, f64::min);
        if min_dot < -1e-9 {
            return Ok(false);
        }
    }
    Ok(true)
}

// py: lathe_cam/uploaded_turning.py::_arc_finisher_fits @ 951ebc6b60c5
pub fn _arc_finisher_fits(
    feature: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    nominal: &JsonMap<String, Value>,
) -> ScResult<bool> {
    let Some(core) = poly_from_val(nominal.get("rounded_insert_core_zr_mm")) else {
        return Ok(false);
    };
    let Some(nose) = val_f64(nominal.get("nose_radius_mm")) else {
        return Ok(false);
    };
    if nose <= 0.0 {
        return Ok(false);
    }
    let center = feature
        .get("center_zr_mm")
        .and_then(Value::as_array)
        .and_then(|a| Some((val_f64(a.first())?, val_f64(a.get(1))?)))
        .ok_or_else(|| ScError::KeyError("center_zr_mm".to_string()))?;
    let pts = pts_zr(feature);
    let first = pts[0];
    let start = (first.1 - center.1).atan2(first.0 - center.0);
    let sweep = val_f64(feature.get("sweep_rad"))
        .ok_or_else(|| ScError::KeyError("sweep_rad".to_string()))?;
    let sign = if sweep > 0.0 { 1.0 } else { -1.0 };
    let feat_r = val_f64(feature.get("radius_mm"))
        .ok_or_else(|| ScError::KeyError("radius_mm".to_string()))?;
    let radius = feat_r + sign * nose;
    if radius < -1e-9 {
        return Ok(false);
    }
    let radius = radius.max(0.0);
    let mut extrema: Vec<f64> = Vec::with_capacity(core.len() * 2);
    for &(z, r) in &core {
        let a = r.atan2(z);
        extrema.push(a);
        extrema.push(a + PI);
    }
    for t in angle_splits(start, sweep, &extrema)? {
        let normal = (
            sign * (start + sweep * t).cos(),
            sign * (start + sweep * t).sin(),
        );
        let min_dot = core
            .iter()
            .map(|&(z, r)| normal.0 * z + normal.1 * r)
            .fold(f64::INFINITY, f64::min);
        if min_dot < -1e-9 {
            return Ok(false);
        }
    }
    let tau = 2.0 * PI;
    let on_arc = |angle: f64| -> bool {
        let rem = (sign * (angle - start)).rem_euclid(tau);
        rem <= sweep.abs() + 1e-9
    };
    let at = |angle: f64| -> (f64, f64) {
        (
            center.0 + radius * angle.cos(),
            center.1 + radius * angle.sin(),
        )
    };
    for other in features {
        if other.get("profile_kind").and_then(Value::as_str) != Some("line") {
            continue;
        }
        let points = pts_zr(other);
        for w in points.windows(2) {
            let (a, b) = (w[0], w[1]);
            let dz = b.0 - a.0;
            let dr = b.1 - a.1;
            let length2 = dz * dz + dr * dr;
            if length2 < 1e-18 {
                continue;
            }
            let len = length2.sqrt();
            let normal = (dr / len, -dz / len);
            let phase = normal.1.atan2(normal.0);
            let mut candidates = vec![start, start + sweep];
            let mut angles = vec![
                (a.1 - center.1).atan2(a.0 - center.0),
                (b.1 - center.1).atan2(b.0 - center.0),
                phase,
                phase + PI,
            ];
            let distance = normal.0 * (a.0 - center.0) + normal.1 * (a.1 - center.1);
            if radius > 1e-12 && distance.abs() <= radius {
                let ang = (distance / radius).clamp(-1.0, 1.0).acos();
                angles.push(phase - ang);
                angles.push(phase + ang);
            }
            for ang in angles {
                if on_arc(ang) {
                    candidates.push(ang);
                }
            }
            for angle in candidates {
                let q = at(angle);
                let t = (((q.0 - a.0) * dz + (q.1 - a.1) * dr) / length2).clamp(0.0, 1.0);
                let nearest = (a.0 + t * dz, a.1 + t * dr);
                if dist2(q, nearest) < nose - 1e-5 {
                    return Ok(false);
                }
            }
        }
    }
    Ok(true)
}

// py: lathe_cam/uploaded_turning.py::_concave_neighbours @ 92c3f99fdea6
pub fn _concave_neighbours(
    feature: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    lines: bool,
    arcs: bool,
) -> [Option<[f64; 2]>; 2] {
    let points = pts_zr(feature);
    if points.len() < 2 {
        return [None, None];
    }
    let sloped = |a: (f64, f64), b: (f64, f64)| -> bool {
        (b.0 - a.0).abs() > 1e-9 && (b.1 - a.1).abs() > 1e-9
    };
    let right_turn = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> bool {
        (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0) < -1e-9
    };
    let tangent_point = |other: &JsonMap<String, Value>,
                         corner: (f64, f64),
                         inner: (f64, f64)|
     -> Option<(f64, f64)> {
        if other.get("curvature").and_then(Value::as_str) != Some("convex") {
            return None;
        }
        let centre = other
            .get("center_zr_mm")
            .and_then(Value::as_array)
            .and_then(|a| Some((val_f64(a.first())?, val_f64(a.get(1))?)))?;
        let rz = corner.0 - centre.0;
        let rr = corner.1 - centre.1;
        let length = sc_py::py_hypot(rz, rr);
        if length < 1e-9 {
            return None;
        }
        let mut t = (-rr / length, rz / length);
        if t.0 * (inner.0 - corner.0) + t.1 * (inner.1 - corner.1) < 0.0 {
            t = (-t.0, -t.1);
        }
        Some((corner.0 + t.0, corner.1 + t.1))
    };

    let my_id = f_id(feature);
    let mut before: Option<[f64; 2]> = None;
    let mut after: Option<[f64; 2]> = None;
    for other in features {
        if f_id(other) == my_id && other == feature {
            continue;
        }
        let q = pts_zr(other);
        let is_arc = other.get("profile_kind").and_then(Value::as_str) == Some("arc");
        let allow = if is_arc { arcs } else { lines };
        if other.get("side").and_then(Value::as_str) != Some("od") || q.len() < 2 || !allow {
            continue;
        }
        if dist2(q[q.len() - 1], points[0]) < 1e-7 {
            let far = if is_arc {
                tangent_point(other, q[q.len() - 1], q[q.len() - 2])
            } else {
                Some(q[q.len() - 2])
            };
            if let Some(fp) = far {
                if sloped(fp, q[q.len() - 1]) && right_turn(fp, points[0], points[1]) {
                    before = Some([fp.0, fp.1]);
                }
            }
        }
        if dist2(q[0], points[points.len() - 1]) < 1e-7 {
            let far = if is_arc {
                tangent_point(other, q[0], q[1])
            } else {
                Some(q[1])
            };
            if let Some(fp) = far {
                if sloped(q[0], fp)
                    && right_turn(points[points.len() - 2], points[points.len() - 1], fp)
                {
                    after = Some([fp.0, fp.1]);
                }
            }
        }
    }
    [before, after]
}

// py: lathe_cam/uploaded_turning.py::_stepped_bands @ 47cd06883095
pub fn _stepped_bands(
    tasks: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    rough: &str,
    front_z: f64,
    leave: f64,
    polygon: &[(f64, f64)],
) -> IndexMap<String, JsonMap<String, Value>> {
    let by_id: IndexMap<String, &JsonMap<String, Value>> =
        features.iter().map(|f| (f_id(f).to_string(), f)).collect();
    let collars = face_groove_collars(features);
    let stock_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);

    let level = |f: &JsonMap<String, Value>| -> bool {
        let p = pts_zr(f);
        f.get("side").and_then(Value::as_str) == Some("od")
            && f.get("kind").and_then(Value::as_str) != Some("groove")
            && f.get("profile_kind").and_then(Value::as_str) != Some("arc")
            && !collars.contains_key(f_id(f))
            && p.len() == 2
            && (p[0].1 - p[1].1).abs() < 1e-9
            && p[0].0 > p[1].0
            && stock_r - p[0].1 > leave + 1e-9
            && _open_axial_limits(f, features)[1] > p[0].0 + 999.0
    };

    let mut cylinders: IndexMap<String, &JsonMap<String, Value>> = IndexMap::new();
    for t in tasks {
        if t.get("strategy").and_then(Value::as_str) == Some("profile")
            && t.get("tool_id").and_then(Value::as_str) == Some(rough)
        {
            if let Some(fid) = t.get("feature_id").and_then(Value::as_str) {
                if let Some(&feat) = by_id.get(fid) {
                    if level(feat) {
                        cylinders.insert(fid.to_string(), feat);
                    }
                }
            }
        }
    }

    let mut items: Vec<(String, &JsonMap<String, Value>)> = cylinders.into_iter().collect();
    items.sort_by_key(|(_, f)| {
        let p = pts_zr(f);
        (PyFloat(-p[0].1), PyFloat(p[1].0))
    });

    let mut bands: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut top = stock_r;
    let lead = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);

    for (fid, f) in items {
        let p = pts_zr(f);
        let radius = p[0].1;
        let z_lo = p[1].0;
        let lo = _open_axial_limits(f, features)[0];
        let wall = features.iter().any(|other| {
            let op = pts_zr(other);
            other.get("side").and_then(Value::as_str) == Some("radial_wall")
                && !op.is_empty()
                && dist2(p[1], op[0]) < 1e-7
                && op[op.len() - 1].1 > radius + 1e-9
        });
        let back = if wall || lo <= z_lo - 999.0 { z_lo } else { lo };
        let end = if wall || lo > z_lo - 999.0 {
            leave
        } else {
            0.0
        };
        let floor = radius + leave;
        let mut band = JsonMap::new();
        if floor >= top - 1e-9 {
            band.insert("top".to_string(), Value::Null);
            band.insert("floor".to_string(), Value::from(floor));
            bands.insert(fid, band);
            continue;
        }
        band.insert("top".to_string(), Value::from(top));
        band.insert("floor".to_string(), Value::from(floor));
        band.insert(
            "z_mm".to_string(),
            Value::Array(vec![
                Value::from(back),
                Value::from(front_z - lead + WINDOW_GAP_MM),
            ]),
        );
        band.insert("end_leave_mm".to_string(), Value::from(end));
        band.insert(
            "cover_from_z_mm".to_string(),
            Value::from(back + end - lead),
        );
        bands.insert(fid, band);
        top = floor;
    }
    bands
}

// py: lathe_cam/uploaded_turning.py::_band_top @ 9e95c7b65e0a
pub fn _band_top(
    bands: &IndexMap<String, JsonMap<String, Value>>,
    z: f64,
    stock_radius: f64,
) -> f64 {
    bands
        .values()
        .filter(|b| {
            b.get("top").is_some_and(|v| !v.is_null())
                && val_f64(b.get("cover_from_z_mm")).is_some_and(|c| c <= z)
        })
        .filter_map(|b| val_f64(b.get("floor")))
        .reduce(f64::min)
        .unwrap_or(stock_radius)
}

// py: lathe_cam/uploaded_turning.py::_external_passes @ 35b39dd4dc42
#[allow(clippy::too_many_arguments)]
pub fn _external_passes(
    tasks: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    stock: &JsonMap<String, Value>,
    selection: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    front_face_first: bool,
    live_centre: bool,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let by_id: IndexMap<String, &JsonMap<String, Value>> =
        features.iter().map(|f| (f_id(f).to_string(), f)).collect();
    let sel_tools = selection
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let rough = sel_tools
        .get("external")
        .and_then(Value::as_object)
        .and_then(|t| t.get("assembly_id"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("external".to_string()))?
        .to_string();
    let finish = sel_tools
        .get("external_finish")
        .and_then(Value::as_object)
        .and_then(|t| t.get("assembly_id"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("external_finish".to_string()))?
        .to_string();
    let finish_by_feature: IndexMap<String, String> = selection
        .get("finish_by_feature")
        .and_then(Value::as_object)
        .map(|m| {
            m.iter()
                .filter_map(|(k, v)| v.as_str().map(|s| (k.clone(), s.to_string())))
                .collect()
        })
        .unwrap_or_default();
    let arc_tool = sel_tools
        .get("partoff")
        .and_then(Value::as_object)
        .and_then(|t| t.get("assembly_id"))
        .and_then(Value::as_str)
        .unwrap_or(&finish)
        .to_string();

    let mut arc_endpoints: Vec<(f64, f64)> = Vec::new();
    for f in features {
        if f.get("profile_kind").and_then(Value::as_str) == Some("arc")
            && val_f64(f.get("sweep_rad")).is_some_and(|s| s > 0.0)
        {
            let pts = pts_zr(f);
            if !pts.is_empty() {
                arc_endpoints.push(pts[0]);
                arc_endpoints.push(pts[pts.len() - 1]);
            }
        }
    }
    let corner_features: BTreeSet<String> = selection
        .get("corner_specs")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|s| s.as_object()?.get("source_feature_ids")?.as_array())
        .flatten()
        .filter_map(|v| v.as_str().map(ToString::to_string))
        .collect();
    let arc_adjacent = |feature: &JsonMap<String, Value>| -> bool {
        let pts = pts_zr(feature);
        if pts.is_empty() {
            return false;
        }
        [pts[0], pts[pts.len() - 1]]
            .iter()
            .any(|&p| arc_endpoints.iter().any(|&q| dist2(p, q) < 1e-7))
    };

    let front = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let leave = val_f64(load_cutting_data()?.get("finish_allowance_mm")).unwrap_or(0.0);
    let rows = tool_rows_by_id_arc(machine)?;
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;

    fn needs_arc_blade_inner(
        feature: &JsonMap<String, Value>,
        assembly_id: &str,
        rough_mode: bool,
        features: &[JsonMap<String, Value>],
        rows: &IndexMap<String, JsonMap<String, Value>>,
        config_tools: &JsonMap<String, Value>,
    ) -> ScResult<bool> {
        let row = rows
            .get(assembly_id)
            .ok_or_else(|| ScError::KeyError(assembly_id.to_string()))?;
        let nominal = nominal_tool_geometry(row);
        let radius = val_f64(nominal.get("nose_radius_mm"));
        let has_core = nominal
            .get("rounded_insert_core_zr_mm")
            .is_some_and(|v| !v.is_null());
        let cfg_tool = config_tools
            .get(assembly_id)
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError(assembly_id.to_string()))?;
        let q_nose = val_f64(_quantity(cfg_tool, "nose_radius_mm").as_ref());
        let exact = has_core && radius.is_some() && radius == q_nose;
        if !exact {
            return Ok(true);
        }
        if feature.get("profile_kind").and_then(Value::as_str) != Some("arc") {
            let fpts = pts_zr(feature);
            for other in features {
                if other.get("profile_kind").and_then(Value::as_str) == Some("arc")
                    && val_f64(other.get("sweep_rad")).is_some_and(|s| s > 0.0)
                {
                    let opts = pts_zr(other);
                    if !opts.is_empty()
                        && fpts.iter().any(|&p| {
                            dist2(p, opts[0]) < 1e-7 || dist2(p, opts[opts.len() - 1]) < 1e-7
                        })
                        && needs_arc_blade_inner(
                            other,
                            assembly_id,
                            false,
                            features,
                            rows,
                            config_tools,
                        )?
                    {
                        return Ok(true);
                    }
                }
            }
            return Ok(false);
        }
        if rough_mode && val_f64(feature.get("sweep_rad")).is_some_and(|s| s > 0.0) {
            return Ok(true);
        }
        if val_f64(feature.get("sweep_rad")).is_some_and(|s| s < 0.0) {
            // Never hijack front-facing concave shoulder fillets onto the part-off blade when
            // `od_finish` is too big (`feat_r < nose`): leave them on `od_finish` so
            // `upgrade_or_accept_concave_fillets` can upgrade to R0.2 or cleanly accept R0.4
            // (d2o#2332). Only fall back to the blade if the insert core cannot angularly reach
            // the arc (e.g. back-facing concave necks behind spheres).
            return Ok(!_arc_core_reaches(feature, &nominal)?);
        }
        Ok(!_arc_finisher_fits(feature, features, &nominal)?)
    }

    let arc_leave = |feature: &JsonMap<String, Value>, assembly_id: &str| -> ScResult<f64> {
        if feature.get("profile_kind").and_then(Value::as_str) == Some("arc")
            && val_f64(feature.get("sweep_rad")).is_some_and(|s| s < 0.0)
        {
            let nose = if !needs_arc_blade_inner(
                feature,
                assembly_id,
                false,
                features,
                &rows,
                config_tools,
            )? {
                val_f64(nominal_tool_geometry(&rows[assembly_id]).get("nose_radius_mm"))
                    .unwrap_or(0.0)
            } else {
                0.0
            };
            let fr = val_f64(feature.get("radius_mm")).unwrap_or(0.0);
            let margin = fr - nose;
            if margin <= leave + 1e-9 {
                return Ok(0.0);
            }
            return Ok(leave.min(margin / 2.0));
        }
        Ok(leave)
    };

    let rough_row = rows
        .get(&rough)
        .ok_or_else(|| ScError::KeyError(rough.clone()))?;
    let polygon = poly_from_val(nominal_tool_geometry(rough_row).get("cutting_polygon_zr_mm"));
    let span = polygon
        .as_ref()
        .filter(|p| !p.is_empty())
        .map(|p| {
            let max_z = p.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
            let min_z = p.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
            max_z - min_z
        })
        .unwrap_or(f64::INFINITY);
    let height = polygon
        .as_ref()
        .filter(|p| !p.is_empty())
        .map(|p| {
            let max_r = p.iter().map(|q| q.1).fold(f64::NEG_INFINITY, f64::max);
            let min_r = p.iter().map(|q| q.1).fold(f64::INFINITY, f64::min);
            max_r - min_r
        })
        .unwrap_or(f64::INFINITY);
    let stock_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
    let stock_z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
    let finish_only_stock = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("od")
                && f.get("kind").and_then(Value::as_str) != Some("groove")
        })
        .all(|f| {
            let min_r = pts_zr(f)
                .into_iter()
                .map(|p| p.1)
                .fold(f64::INFINITY, f64::min);
            stock_r - min_r <= 0.5 + 1e-9
        });
    let face_stock = stock_z_max - front;
    let faced = face_stock > leave
        && tasks.iter().any(|t| {
            t.get("strategy").and_then(Value::as_str) == Some("profile")
                && t.get("tool_id").and_then(Value::as_str) == Some(rough.as_str())
                && t.get("feature_id")
                    .and_then(Value::as_str)
                    .and_then(|fid| by_id.get(fid))
                    .is_some_and(|f| {
                        f.get("side").and_then(Value::as_str) == Some("radial_wall")
                            && pts_zr(f)
                                .first()
                                .is_some_and(|p| (p.0 - front).abs() < 1e-7)
                    })
        });
    let bands = if finish_only_stock || live_centre || polygon.as_ref().is_none_or(Vec::is_empty) {
        IndexMap::new()
    } else {
        _stepped_bands(
            tasks,
            features,
            stock,
            &rough,
            if faced { front + leave } else { stock_z_max },
            leave,
            polygon.as_ref().unwrap(),
        )
    };

    let top_of = |f: &JsonMap<String, Value>, assembly_id: &str| -> ScResult<f64> {
        if bands.is_empty() {
            return Ok(stock_r);
        }
        let outline: Vec<(f64, f64)> = if let Some(r) = rows.get(assembly_id) {
            poly_from_val(nominal_tool_geometry(r).get("cutting_polygon_zr_mm")).unwrap_or_default()
        } else {
            let cfg_t = config_tools
                .get(assembly_id)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(assembly_id.to_string()))?;
            _cutting_polygon(cfg_t, "od_finish")?
                .into_iter()
                .map(|p| (p[0], p[1]))
                .collect()
        };
        let lead = outline.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let min_z = pts_zr(f)
            .into_iter()
            .map(|p| p.0)
            .fold(f64::INFINITY, f64::min);
        Ok(_band_top(&bands, min_z + lead - WINDOW_GAP_MM, stock_r))
    };

    let mut front_tasks: Vec<JsonMap<String, Value>> = Vec::new();
    let mut rough_tasks: Vec<JsonMap<String, Value>> = Vec::new();
    let mut cleanup: Vec<JsonMap<String, Value>> = Vec::new();
    let mut remainder: Vec<JsonMap<String, Value>> = Vec::new();
    let mut boundaries: Vec<(&JsonMap<String, Value>, JsonMap<String, Value>)> = Vec::new();

    let mut band_tasks: Vec<&JsonMap<String, Value>> = tasks
        .iter()
        .filter(|t| {
            t.get("feature_id")
                .and_then(Value::as_str)
                .and_then(|fid| bands.get(fid))
                .and_then(|b| b.get("top"))
                .is_some_and(|v| !v.is_null())
        })
        .collect();
    band_tasks.sort_by_key(|t| {
        let fid = t.get("feature_id").and_then(Value::as_str).unwrap_or("");
        PyFloat(-val_f64(bands[fid].get("top")).unwrap_or(0.0))
    });
    for task in band_tasks {
        let fid = task.get("feature_id").and_then(Value::as_str).unwrap_or("");
        let band = &bands[fid];
        let mut rt = task.clone();
        rt.insert(
            "operation_kind".to_string(),
            Value::String("od_rough".to_string()),
        );
        rt.insert(
            "start_radius_mm".to_string(),
            band.get("top").cloned().unwrap_or(Value::Null),
        );
        rt.insert(
            "stepped_rough_z_mm".to_string(),
            band.get("z_mm").cloned().unwrap_or(Value::Null),
        );
        rt.insert(
            "end_wall_stock_leave_mm".to_string(),
            band.get("end_leave_mm").cloned().unwrap_or(Value::Null),
        );
        let mut cut = task
            .get("cutting")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        cut.insert("finish_allowance_mm".to_string(), Value::from(leave));
        rt.insert("cutting".to_string(), Value::Object(cut));
        rough_tasks.push(rt);
    }

    let has_parting = tasks
        .iter()
        .any(|t| t.get("strategy").and_then(Value::as_str) == Some("parting"));

    for task in tasks {
        let fid = task
            .get("feature_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("feature_id".to_string()))?;
        let f = *by_id
            .get(fid)
            .ok_or_else(|| ScError::KeyError(fid.to_string()))?;
        let band = bands
            .get(fid)
            .filter(|b| b.get("top").is_some_and(|v| !v.is_null()));
        if task.get("strategy").and_then(Value::as_str) != Some("profile")
            || task.get("tool_id").and_then(Value::as_str) != Some(rough.as_str())
        {
            remainder.push(task.clone());
            continue;
        }
        let fpts = pts_zr(f);
        if f.get("side").and_then(Value::as_str) == Some("radial_wall")
            && fpts[0].1 > fpts[fpts.len() - 1].1
            && !finish_by_feature.contains_key(fid)
        {
            if has_parting {
                continue;
            }
            remainder.push(task.clone());
            continue;
        }
        boundaries.push((f, task.clone()));
        if f.get("side").and_then(Value::as_str) == Some("radial_wall") {
            if (fpts[0].0 - front).abs() < 1e-7 {
                let lead = polygon
                    .as_ref()
                    .and_then(|p| p.iter().copied().min_by(|a, b| a.0.total_cmp(&b.0)))
                    .unwrap_or((0.0, 0.0));
                let task_rs = task
                    .get("cutting")
                    .and_then(Value::as_object)
                    .and_then(|c| val_f64(c.get("radial_step_mm")))
                    .unwrap_or(0.0);
                let light = (finish_only_stock && face_stock <= task_rs + 1e-9)
                    || (front_face_first && lead.1 <= 0.0);
                let mut face_cut = task
                    .get("cutting")
                    .and_then(Value::as_object)
                    .cloned()
                    .unwrap_or_default();
                face_cut.insert("axial_finish_allowance_mm".to_string(), Value::from(leave));
                let mut face_task = task.clone();
                face_task.insert(
                    "operation_kind".to_string(),
                    Value::String("face".to_string()),
                );
                face_task.insert(
                    "tool_id".to_string(),
                    Value::String(if light { finish.clone() } else { rough.clone() }),
                );
                if light {
                    face_task.insert("tool_code".to_string(), Value::from(107));
                }
                face_task.insert(
                    "cutting_role".to_string(),
                    Value::String((if light { "od_finish" } else { "face" }).to_string()),
                );
                face_task.insert("cutting".to_string(), Value::Object(face_cut.clone()));
                if front_face_first && !light {
                    face_task.insert("face_to_axis".to_string(), Value::Bool(true));
                    front_tasks.push(face_task);
                    let mut core_task = task.clone();
                    core_task.insert(
                        "operation_kind".to_string(),
                        Value::String("face".to_string()),
                    );
                    core_task.insert("tool_id".to_string(), Value::String(finish.clone()));
                    core_task.insert("tool_code".to_string(), Value::from(107));
                    core_task.insert(
                        "cutting_role".to_string(),
                        Value::String("od_finish".to_string()),
                    );
                    core_task.insert(
                        "start_radius_mm".to_string(),
                        Value::from(lead.1.max(_axis_pin_radius(polygon.as_deref(), face_stock))),
                    );
                    core_task.insert("cutting".to_string(), Value::Object(face_cut));
                    front_tasks.push(core_task);
                } else {
                    front_tasks.push(face_task);
                }
            }
            continue;
        }

        let lowest = fpts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let local_finish = finish_by_feature
            .get(fid)
            .map(String::as_str)
            .unwrap_or(&finish);
        let z_lo = fpts[fpts.len() - 1].0;
        let z_hi = fpts[0].0;
        let mut upper = 0.0_f64;
        let stock_top = if let Some(b) = band {
            upper = val_f64(b.get("cover_from_z_mm")).unwrap_or(0.0) + CLEANUP_WINDOW_MARGIN_MM;
            if upper > z_lo + 1e-9 {
                val_f64(b.get("top"))
                    .unwrap_or(0.0)
                    .max(top_of(f, local_finish)?)
            } else {
                lowest
            }
        } else {
            top_of(f, local_finish)?
        };
        let depth = top_of(f, &rough)? - lowest;
        if stock_top - lowest > leave + 1e-9 {
            let mut roughed = false;
            if fpts[0].0 > fpts[fpts.len() - 1].0 && band.is_none() {
                if !finish_only_stock
                    && fpts.len() == 2
                    && depth > leave + 1e-9
                    && (fpts[0].0 - fpts[1].0).abs() > span + 1e-6
                {
                    let mut rcut = task
                        .get("cutting")
                        .and_then(Value::as_object)
                        .cloned()
                        .unwrap_or_default();
                    rcut.insert("finish_allowance_mm".to_string(), Value::from(leave));
                    let mut rtask = task.clone();
                    rtask.insert(
                        "operation_kind".to_string(),
                        Value::String("od_rough".to_string()),
                    );
                    rtask.insert("conservative_open_ends".to_string(), Value::Bool(true));
                    rtask.insert(
                        "start_radius_mm".to_string(),
                        Value::from(top_of(f, &rough)?),
                    );
                    rtask.insert("cutting".to_string(), Value::Object(rcut));
                    if depth > height + 1e-9 {
                        let lims = _open_axial_limits(f, features);
                        rtask.insert(
                            "conservative_axial_limits_mm".to_string(),
                            Value::Array(vec![Value::from(lims[0]), Value::from(lims[1])]),
                        );
                    }
                    rough_tasks.push(rtask);
                    roughed = true;
                }
            }
            let is_concave_arc = f.get("profile_kind").and_then(Value::as_str) == Some("arc")
                && val_f64(f.get("sweep_rad")).is_some_and(|s| s < 0.0);
            let eff_leave = arc_leave(f, local_finish)?;
            if is_concave_arc && eff_leave <= 1e-9 {
                // Skip separate chordal arc roughing when `margin = feat_r - nose <= leave`
                // (d2o#2332): adjacent rough/cleanup passes clear bulk stock and the exact
                // finish pass cuts the concave fillet cleanly without tiny chordal offsets.
                continue;
            }
            let mut ccut = task
                .get("cutting")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            ccut.insert("finish_allowance_mm".to_string(), Value::from(leave));
            let mut cleanup_task = task.clone();
            cleanup_task.insert("tool_id".to_string(), Value::String(finish.clone()));
            cleanup_task.insert("tool_code".to_string(), Value::from(107));
            cleanup_task.insert(
                "operation_kind".to_string(),
                Value::String("od_rough".to_string()),
            );
            if roughed {
                let reach = span + CLEANUP_WINDOW_MARGIN_MM;
                if z_hi - z_lo > 2.0 * reach {
                    cleanup_task.insert(
                        "axial_windows_mm".to_string(),
                        Value::Array(vec![
                            Value::Array(vec![
                                Value::from(z_lo - 1000.0),
                                Value::from(z_lo + reach),
                            ]),
                            Value::Array(vec![
                                Value::from(z_hi - reach),
                                Value::from(z_hi + 1000.0),
                            ]),
                        ]),
                    );
                }
            }
            if band.is_some() && upper < z_hi - 1e-9 {
                cleanup_task.insert(
                    "axial_windows_mm".to_string(),
                    Value::Array(vec![Value::Array(vec![
                        Value::from(z_lo - 1000.0),
                        Value::from(upper),
                    ])]),
                );
            }
            cleanup_task.insert(
                "tool_id".to_string(),
                Value::String(local_finish.to_string()),
            );
            cleanup_task.insert("start_radius_mm".to_string(), Value::from(stock_top));
            ccut.insert("finish_allowance_mm".to_string(), Value::from(eff_leave));
            cleanup_task.insert("cutting".to_string(), Value::Object(ccut));
            let local_tool_cfg = config_tools
                .get(local_finish)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(local_finish.to_string()))?;
            if _quantity(local_tool_cfg, "hand").and_then(|v| v.as_str().map(ToString::to_string))
                == Some("left_hand".to_string())
                && local_tool_cfg.get("tip_direction").and_then(Value::as_i64) != Some(3)
                && _quantity(local_tool_cfg, "tip_direction").and_then(|v| v.as_i64()) != Some(3)
            {
                let wall = features.iter().find(|other| {
                    let op = pts_zr(other);
                    other.get("side").and_then(Value::as_str) == Some("radial_wall")
                        && finish_by_feature.get(f_id(other)).map(String::as_str)
                            == Some(local_finish)
                        && !op.is_empty()
                        && dist2(op[op.len() - 1], fpts[0]) < 1e-7
                });
                if let Some(w) = wall {
                    cleanup_task.insert(
                        "profile_feature_ids".to_string(),
                        Value::Array(vec![
                            Value::String(f_id(w).to_string()),
                            Value::String(fid.to_string()),
                        ]),
                    );
                }
            }
            if (f.get("profile_kind").and_then(Value::as_str) == Some("arc")
                || (arc_adjacent(f) && !corner_features.contains(fid)))
                && arc_tool != finish
                && needs_arc_blade_inner(f, local_finish, true, features, &rows, config_tools)?
            {
                cleanup_task.insert("tool_id".to_string(), Value::String(arc_tool.clone()));
                cleanup_task.insert("tool_code".to_string(), Value::from(105));
                cleanup_task.insert(
                    "cutting_role".to_string(),
                    Value::String("part_off".to_string()),
                );
            }
            let endpoint = fpts[fpts.len() - 1];
            let ends_at_wall = features.iter().any(|other| {
                let op = pts_zr(other);
                other.get("side").and_then(Value::as_str) == Some("radial_wall")
                    && !op.is_empty()
                    && dist2(endpoint, op[0]) < 1e-7
                    && op[op.len() - 1].1 > endpoint.1 + 1e-9
            });
            let ends_at_rising_concave_arc = f.get("side").and_then(Value::as_str) == Some("od")
                && fpts.len() == 2
                && fpts[0].0 > fpts[1].0 + leave + 0.5
                && features.iter().any(|other| {
                    let op = pts_zr(other);
                    other.get("profile_kind").and_then(Value::as_str) == Some("arc")
                        && val_f64(other.get("sweep_rad")).is_some_and(|s| s < 0.0)
                        && !op.is_empty()
                        && dist2(endpoint, op[0]) < 1e-7
                        && op[op.len() - 1].1 > endpoint.1 + 1e-9
                });
            if ends_at_wall || ends_at_rising_concave_arc {
                cleanup_task.insert("end_wall_stock_leave_mm".to_string(), Value::from(leave));
            }
            let neighbours = _concave_neighbours(f, features, true, true);
            if (neighbours[0].is_some() || neighbours[1].is_some())
                && cleanup_task.get("tool_id").and_then(Value::as_str) == Some(local_finish)
                && f.get("profile_kind").and_then(Value::as_str) != Some("arc")
            {
                cleanup_task.insert(
                    "concave_neighbours_zr".to_string(),
                    Value::Array(
                        neighbours
                            .iter()
                            .map(|opt| match opt {
                                Some(p) => Value::Array(vec![Value::from(p[0]), Value::from(p[1])]),
                                None => Value::Null,
                            })
                            .collect(),
                    ),
                );
                if neighbours[1].is_some()
                    && f.get("kind").and_then(Value::as_str) == Some("cylinder")
                    && fpts[0].0 > fpts[fpts.len() - 1].0
                {
                    cleanup_task.insert("exit_forward".to_string(), Value::Bool(true));
                }
            }
            cleanup.push(cleanup_task);
        }
    }

    // Join source boundaries only when their directed endpoints coincide.
    let mut chains: Vec<Vec<(&JsonMap<String, Value>, JsonMap<String, Value>)>> = Vec::new();
    let mut pending = boundaries;
    if front_face_first {
        let mut keep = Vec::new();
        for item in pending {
            let pts = pts_zr(item.0);
            if item.0.get("side").and_then(Value::as_str) == Some("radial_wall")
                && pts.iter().all(|p| (p.0 - front).abs() < 1e-7)
            {
                chains.push(vec![item]);
            } else {
                keep.push(item);
            }
        }
        pending = keep;
    }
    while !pending.is_empty() {
        let start_indices: Vec<usize> = (0..pending.len())
            .filter(|&i| {
                let p_start = pts_zr(pending[i].0)[0];
                !(0..pending.len()).any(|j| {
                    if i == j {
                        return false;
                    }
                    let o_pts = pts_zr(pending[j].0);
                    dist2(o_pts[o_pts.len() - 1], p_start) < 1e-7
                })
            })
            .collect();
        let pool_idx = if start_indices.is_empty() {
            (0..pending.len()).collect::<Vec<_>>()
        } else {
            start_indices
        };
        let best_idx = sc_py::py_max_by_key(pool_idx, |&a| {
            PyFloat(
                pts_zr(pending[a].0)
                    .into_iter()
                    .map(|p| p.0)
                    .fold(f64::NEG_INFINITY, f64::max),
            )
        })
        .unwrap();
        let first_item = pending.remove(best_idx);
        let mut chain = vec![first_item];
        loop {
            let last_pts = pts_zr(chain.last().unwrap().0);
            let last_end = last_pts[last_pts.len() - 1];
            let next_idx = pending
                .iter()
                .position(|other| dist2(last_end, pts_zr(other.0)[0]) < 1e-7);
            match next_idx {
                Some(idx) => chain.push(pending.remove(idx)),
                None => break,
            }
        }
        chains.push(chain);
    }

    let mut split_chains: Vec<Vec<(&JsonMap<String, Value>, JsonMap<String, Value>)>> = Vec::new();
    for chain in chains {
        let mut straight: Vec<(&JsonMap<String, Value>, JsonMap<String, Value>)> = Vec::new();
        for item in chain {
            if !straight.is_empty() {
                let cur_f = finish_by_feature
                    .get(f_id(item.0))
                    .map(String::as_str)
                    .unwrap_or(&finish);
                let prev_f = finish_by_feature
                    .get(f_id(straight.last().unwrap().0))
                    .map(String::as_str)
                    .unwrap_or(&finish);
                if cur_f != prev_f {
                    split_chains.push(std::mem::take(&mut straight));
                }
            }
            if item.0.get("profile_kind").and_then(Value::as_str) == Some("arc") {
                if !straight.is_empty() {
                    split_chains.push(std::mem::take(&mut straight));
                }
                split_chains.push(vec![item]);
            } else {
                straight.push(item);
            }
        }
        if !straight.is_empty() {
            split_chains.push(straight);
        }
    }

    let mut finish_tasks: Vec<JsonMap<String, Value>> = Vec::new();
    for chain in split_chains {
        let owner = chain
            .iter()
            .find(|item| item.0.get("side").and_then(Value::as_str) == Some("od"))
            .unwrap_or(&chain[0]);
        let ids: Vec<String> = chain.iter().map(|item| f_id(item.0).to_string()).collect();
        let local_finish = finish_by_feature
            .get(f_id(owner.0))
            .map(String::as_str)
            .unwrap_or(&finish);
        let mut fcut = owner
            .1
            .get("cutting")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        fcut.insert("finish_allowance_mm".to_string(), Value::from(0.0));
        fcut.insert(
            "finish_stock_allowance_mm".to_string(),
            Value::from(arc_leave(owner.0, local_finish)?),
        );
        let mut task = owner.1.clone();
        task.insert(
            "tool_id".to_string(),
            Value::String(local_finish.to_string()),
        );
        task.insert("tool_code".to_string(), Value::from(107));
        task.insert(
            "operation_kind".to_string(),
            Value::String("od_finish".to_string()),
        );
        task.insert(
            "covered_feature_ids".to_string(),
            Value::Array(ids.iter().cloned().map(Value::String).collect()),
        );
        task.insert("finish_only".to_string(), Value::Bool(true));
        task.insert("cutting".to_string(), Value::Object(fcut));

        let front_face = front_face_first
            && chain.len() == 1
            && owner.0.get("side").and_then(Value::as_str) == Some("radial_wall")
            && pts_zr(owner.0).iter().all(|p| (p.0 - front).abs() < 1e-7);
        if (owner.0.get("profile_kind").and_then(Value::as_str) != Some("arc")
            && !(chain.len() == 1
                && owner.0.get("side").and_then(Value::as_str) == Some("radial_wall")))
            || front_face
        {
            task.insert(
                "profile_feature_ids".to_string(),
                Value::Array(ids.iter().cloned().map(Value::String).collect()),
            );
            if !front_face && task.get("tool_id").and_then(Value::as_str) == Some(local_finish) {
                let ends = [
                    _concave_neighbours(chain[0].0, features, false, true)[0],
                    _concave_neighbours(chain[chain.len() - 1].0, features, false, true)[1],
                ];
                if ends[0].is_some() || ends[1].is_some() {
                    task.insert(
                        "concave_neighbours_zr".to_string(),
                        Value::Array(
                            ends.iter()
                                .map(|opt| match opt {
                                    Some(p) => {
                                        Value::Array(vec![Value::from(p[0]), Value::from(p[1])])
                                    }
                                    None => Value::Null,
                                })
                                .collect(),
                        ),
                    );
                }
            }
        }
        if front_face {
            task.insert("start_radius_mm".to_string(), Value::from(stock_r));
            task.insert("face_to_axis".to_string(), Value::Bool(true));
        }
        let has_corner_id = ids.iter().any(|id| corner_features.contains(id));
        if (owner.0.get("profile_kind").and_then(Value::as_str) == Some("arc")
            || (chain.iter().any(|(f, _)| arc_adjacent(f)) && !has_corner_id))
            && arc_tool != finish
        {
            let mut any_needs = false;
            for (f, _) in &chain {
                if needs_arc_blade_inner(f, local_finish, false, features, &rows, config_tools)? {
                    any_needs = true;
                    break;
                }
            }
            if any_needs {
                task.insert("tool_id".to_string(), Value::String(arc_tool.clone()));
                task.insert("tool_code".to_string(), Value::from(105));
                task.insert(
                    "cutting_role".to_string(),
                    Value::String("part_off".to_string()),
                );
            }
        }
        finish_tasks.push(task);
    }

    for task in &mut remainder {
        if let Some(fid) = task.get("feature_id").and_then(Value::as_str) {
            if let Some(&f) = by_id.get(fid) {
                if !bands.is_empty()
                    && task.get("strategy").and_then(Value::as_str) == Some("groove")
                    && f.get("side").and_then(Value::as_str) == Some("od")
                {
                    if let Some(gz0) = val_f64(f.get("z0_mm")) {
                        let start = _band_top(&bands, gz0 - WINDOW_GAP_MM, stock_r);
                        if start < stock_r - 1e-9 {
                            task.insert("plunge_start_radius_mm".to_string(), Value::from(start));
                        }
                    }
                }
            }
        }
    }

    let mut result = Vec::with_capacity(
        front_tasks.len()
            + rough_tasks.len()
            + cleanup.len()
            + finish_tasks.len()
            + remainder.len(),
    );
    result.extend(front_tasks);
    result.extend(rough_tasks);
    result.extend(cleanup);
    result.extend(finish_tasks);
    result.extend(remainder);
    for task in &mut result {
        task.shift_remove("transition");
    }
    Ok(result)
}

// py: lathe_cam/uploaded_turning.py::_needs_purchase @ 536940fa50a8
pub fn _needs_purchase(tool: &JsonMap<String, Value>) -> bool {
    let rank = tier_rank(Some(tool));
    matches!(rank, 2 | 3) || (rank == 0 && tool.get("procurement").is_some_and(|p| !p.is_null()))
}

// py: lathe_cam/uploaded_turning.py::_fewest_procured_blades @ 39708400899e
pub fn _fewest_procured_blades(
    tasks: &mut [JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    selection: &mut JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    stock: &JsonMap<String, Value>,
) -> ScResult<()> {
    let rows = tool_rows_by_id_arc(machine)?;
    let by_id: IndexMap<String, &JsonMap<String, Value>> =
        features.iter().map(|f| (f_id(f).to_string(), f)).collect();
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;

    let blade_indices: Vec<usize> = tasks
        .iter()
        .enumerate()
        .filter(|(_, t)| {
            matches!(
                t.get("strategy").and_then(Value::as_str),
                Some("groove" | "groove_mouth" | "profile")
            ) && t
                .get("tool_id")
                .and_then(Value::as_str)
                .and_then(|tid| rows.get(tid))
                .and_then(|r| r.get("role"))
                .and_then(Value::as_str)
                == Some("groove_external")
        })
        .map(|(i, _)| i)
        .collect();

    let bought_indices: Vec<usize> = blade_indices
        .iter()
        .copied()
        .filter(|&i| {
            tasks[i]
                .get("tool_id")
                .and_then(Value::as_str)
                .and_then(|tid| config_tools.get(tid))
                .and_then(Value::as_object)
                .is_some_and(_needs_purchase)
        })
        .collect();
    let bought_ids: BTreeSet<String> = bought_indices
        .iter()
        .filter_map(|&i| {
            tasks[i]
                .get("tool_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    if bought_ids.len() < 2 {
        return Ok(());
    }

    let stock_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
    let can = |task: &JsonMap<String, Value>, blade: &JsonMap<String, Value>| -> bool {
        let gw_v = _quantity(blade, "groove_width_mm");
        let Some(width) = val_f64(gw_v.as_ref()) else {
            return false;
        };
        let Some(depth_limit) = val_f64(_quantity(blade, "max_groove_depth_mm").as_ref()) else {
            return false;
        };
        let fid = task.get("feature_id").and_then(Value::as_str).unwrap_or("");
        let Some(&feature) = by_id.get(fid) else {
            return false;
        };
        let strat = task.get("strategy").and_then(Value::as_str).unwrap_or("");
        if strat == "groove" {
            let gap = minimum_free_gap(features, feature);
            let fw = val_f64(feature.get("width_mm")).unwrap_or(0.0);
            let tol_hi = feature
                .get("width_tolerance_mm")
                .and_then(Value::as_array)
                .and_then(|a| val_f64(a.get(1)))
                .unwrap_or(0.0);
            let maximum = fw + tol_hi;
            let clearance = if (gap - maximum).abs() <= 1e-8 {
                0.0
            } else {
                0.01
            };
            let orig_w = task
                .get("tool_id")
                .and_then(Value::as_str)
                .and_then(|tid| config_tools.get(tid))
                .and_then(Value::as_object)
                .and_then(|t| val_f64(_quantity(t, "groove_width_mm").as_ref()))
                .unwrap_or(0.0);
            return width <= maximum + 1e-9
                && blade_fits(gw_v.as_ref().unwrap(), gap, clearance)
                && depth_limit + 1e-9 >= val_f64(feature.get("depth_mm")).unwrap_or(0.0)
                && width_deviation(feature, width).is_none()
                && width_deviation(feature, orig_w).is_none();
        }
        if strat == "groove_mouth" {
            let Some(mouth) = groove_mouth_feature(features, feature) else {
                return false;
            };
            let mw = val_f64(mouth.get("width_mm")).unwrap_or(0.0);
            let mr = val_f64(mouth.get("radius_mm")).unwrap_or(0.0);
            return blade_fits(gw_v.as_ref().unwrap(), mw, 0.01) && depth_limit >= stock_r - mr;
        }
        let pfids: Vec<String> = task
            .get("profile_feature_ids")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(ToString::to_string))
                    .collect()
            })
            .unwrap_or_else(|| vec![fid.to_string()]);
        let source: Vec<&JsonMap<String, Value>> = pfids
            .iter()
            .filter_map(|id| by_id.get(id).copied())
            .collect();
        let gap = source
            .iter()
            .map(|f| minimum_free_gap(features, f))
            .fold(f64::INFINITY, f64::min);
        let cut = task.get("cutting").and_then(Value::as_object);
        let allowance = cut
            .and_then(|c| val_f64(c.get("finish_allowance_mm")))
            .unwrap_or(0.0)
            .max(
                cut.and_then(|c| val_f64(c.get("finish_stock_allowance_mm")))
                    .unwrap_or(0.0),
            );
        let min_r = source
            .iter()
            .map(|f| radial_bounds(f).0)
            .fold(f64::INFINITY, f64::min);
        let depth = stock_r - min_r;
        blade_fits(&Value::from(width + allowance), gap, 0.01) && depth_limit >= depth
    };

    let pool: Vec<JsonMap<String, Value>> =
        _candidates(config, machine, "groove_external", material)?
            .into_iter()
            .filter(|t| bought_indices.iter().all(|&i| can(&tasks[i], t)))
            .collect();
    if pool.is_empty() {
        return Ok(());
    }
    let used: BTreeSet<String> = blade_indices
        .iter()
        .filter_map(|&i| {
            tasks[i]
                .get("tool_id")
                .and_then(Value::as_str)
                .map(ToString::to_string)
        })
        .collect();
    let chosen = pool
        .into_iter()
        .min_by_key(|t| {
            let aid = t
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            (
                tier_rank(Some(t)) != 1 && _needs_purchase(t),
                !used.contains(&aid),
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                t.get("procurement").is_some_and(|p| !p.is_null()),
                aid,
            )
        })
        .unwrap();
    let chosen_aid = chosen
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let chosen_w = val_f64(_quantity(&chosen, "groove_width_mm").as_ref()).unwrap_or(0.0);

    for i in bought_indices {
        let old_tid = tasks[i]
            .get("tool_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if old_tid == chosen_aid {
            continue;
        }
        let task_fid = tasks[i]
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if let Some(Value::Object(sel_tools)) = selection.get_mut("tools") {
            let duties: Vec<String> = sel_tools.keys().cloned().collect();
            for duty in duties {
                let matches = sel_tools
                    .get(&duty)
                    .and_then(Value::as_object)
                    .and_then(|t| t.get("assembly_id"))
                    .and_then(Value::as_str)
                    == Some(old_tid.as_str())
                    && duty.split_once(':').map(|(_, rhs)| rhs).unwrap_or(&duty) == task_fid;
                if matches {
                    sel_tools.insert(duty, Value::Object(chosen.clone()));
                }
            }
        }
        tasks[i].insert("tool_id".to_string(), Value::String(chosen_aid.clone()));
        let note = Value::String(format!(
            "One {} mm groove blade does all the blade work, so the plan buys fewer tools.",
            fmt_g(chosen_w)
        ));
        match tasks[i].get_mut("notes") {
            Some(Value::Array(arr)) => arr.push(note),
            _ => {
                tasks[i].insert("notes".to_string(), Value::Array(vec![note]));
            }
        }
    }
    Ok(())
}

// py: lathe_cam/uploaded_turning.py::_fit_profile_blades @ 8349d445fee1
pub fn _fit_profile_blades(
    tasks: &mut [JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    selection: &mut JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    stock_radius_mm: Option<f64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let rows = tool_rows_by_id_arc(machine)?;
    let by_id: IndexMap<String, &JsonMap<String, Value>> =
        features.iter().map(|f| (f_id(f).to_string(), f)).collect();
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();

    for task in tasks.iter_mut() {
        let tid = task.get("tool_id").and_then(Value::as_str).unwrap_or("");
        let role = rows
            .get(tid)
            .and_then(|r| r.get("role"))
            .and_then(Value::as_str)
            .unwrap_or("");
        if task.get("strategy").and_then(Value::as_str) != Some("profile")
            || !matches!(role, "partoff" | "groove_external")
        {
            continue;
        }
        let fid = task
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let pfids: Vec<String> = task
            .get("profile_feature_ids")
            .and_then(Value::as_array)
            .map(|a| {
                a.iter()
                    .filter_map(|v| v.as_str().map(ToString::to_string))
                    .collect()
            })
            .unwrap_or_else(|| vec![fid.clone()]);
        let source: Vec<&JsonMap<String, Value>> = pfids
            .iter()
            .filter_map(|id| by_id.get(id).copied())
            .collect();
        let gap = source
            .iter()
            .map(|f| minimum_free_gap(features, f))
            .fold(f64::INFINITY, f64::min);
        let tool_cfg = config_tools
            .get(tid)
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        let width = val_f64(_quantity(tool_cfg, "groove_width_mm").as_ref());
        let cut = task.get("cutting").and_then(Value::as_object);
        let allowance = cut
            .and_then(|c| val_f64(c.get("finish_allowance_mm")))
            .unwrap_or(0.0)
            .max(
                cut.and_then(|c| val_f64(c.get("finish_stock_allowance_mm")))
                    .unwrap_or(0.0),
            );
        let width_plus = width
            .map(|w| Value::from(w + allowance))
            .unwrap_or(Value::Null);
        if blade_fits(&width_plus, gap, 0.01) {
            continue;
        }
        let top_r = stock_radius_mm.unwrap_or_else(|| {
            features
                .iter()
                .filter(|f| !pts_zr(f).is_empty())
                .map(|f| radial_bounds(f).1)
                .fold(f64::NEG_INFINITY, f64::max)
        });
        let min_src_r = source
            .iter()
            .map(|f| radial_bounds(f).0)
            .fold(f64::INFINITY, f64::min);
        let depth = top_r - min_src_r;
        let pool: Vec<JsonMap<String, Value>> =
            _candidates(config, machine, "groove_external", material)?
                .into_iter()
                .filter(|t| {
                    let gw_v = _quantity(t, "groove_width_mm");
                    let Some(gw) = val_f64(gw_v.as_ref()) else {
                        return false;
                    };
                    let Some(md) = val_f64(_quantity(t, "max_groove_depth_mm").as_ref()) else {
                        return false;
                    };
                    blade_fits(gw_v.as_ref().unwrap(), f64::INFINITY, 0.01)
                        && blade_fits(&Value::from(gw + allowance), gap, 0.01)
                        && md >= depth
                })
                .collect();

        let pick_pool = |pool: &[JsonMap<String, Value>]| -> JsonMap<String, Value> {
            pool.iter()
                .min_by_key(|t| {
                    let gw = val_f64(_quantity(t, "groove_width_mm").as_ref()).unwrap_or(0.0);
                    (
                        tier_rank(Some(t)),
                        PyFloat(purchase_cost(Some(t))),
                        t.get("procurement").is_some_and(|p| !p.is_null()),
                        PyFloat(-gw),
                    )
                })
                .unwrap()
                .clone()
        };
        let push_note = |task: &mut JsonMap<String, Value>, msg: String| {
            let v = Value::String(msg);
            match task.get_mut("notes") {
                Some(Value::Array(arr)) => arr.push(v),
                _ => {
                    task.insert("notes".to_string(), Value::Array(vec![v]));
                }
            }
        };
        let w_fmt = width.map(fmt_g).unwrap_or_else(|| "None".to_string());

        if source
            .iter()
            .any(|f| f.get("profile_kind").and_then(Value::as_str) == Some("arc"))
            && !pool.is_empty()
        {
            let chosen = pick_pool(&pool);
            let caid = chosen
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            if let Some(Value::Object(st)) = selection.get_mut("tools") {
                st.insert(format!("profile_gap:{fid}"), Value::Object(chosen));
            }
            task.insert("tool_id".to_string(), Value::String(caid));
            task.insert("tool_code".to_string(), Value::from(102));
            task.insert(
                "cutting_role".to_string(),
                Value::String("groove".to_string()),
            );
            push_note(
                task,
                format!(
                    "The {w_fmt} mm blade exceeds the {} mm free gap. A narrower groove tool finishes this arc.",
                    fmt_g(gap)
                ),
            );
            continue;
        }

        let finish = selection
            .get("tools")
            .and_then(Value::as_object)
            .and_then(|t| t.get("external_finish"))
            .and_then(Value::as_object)
            .cloned();
        let nose = finish
            .as_ref()
            .and_then(|f| f.get("assembly_id").and_then(Value::as_str))
            .and_then(|aid| rows.get(aid))
            .and_then(|r| val_f64(nominal_tool_geometry(r).get("nose_radius_mm")));
        let descent = if source.is_empty() {
            0.0
        } else {
            source
                .iter()
                .map(|f| radial_bounds(f).1)
                .fold(f64::NEG_INFINITY, f64::max)
                - min_src_r
        };
        if let (Some(fin), Some(n)) = (finish, nose) {
            if 2.0 * n + 0.01 <= gap
                && descent <= n + 1e-9
                && source.iter().all(|f| {
                    f.get("profile_kind").and_then(Value::as_str) != Some("arc")
                        || val_f64(f.get("radius_mm")).is_some_and(|r| r >= n)
                })
            {
                let faid = fin
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                task.insert("tool_id".to_string(), Value::String(faid));
                task.insert("tool_code".to_string(), Value::from(107));
                task.insert(
                    "cutting_role".to_string(),
                    Value::String("od_finish".to_string()),
                );
                push_note(
                    task,
                    format!(
                        "The {w_fmt} mm blade exceeds the {} mm free gap. The ISO insert with R{} finishes this contour.",
                        fmt_g(gap),
                        fmt_g(n),
                    ),
                );
                continue;
            }
        }
        if !pool.is_empty() {
            let chosen = pick_pool(&pool);
            let caid = chosen
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            if let Some(Value::Object(st)) = selection.get_mut("tools") {
                st.insert(format!("profile_gap:{fid}"), Value::Object(chosen));
            }
            task.insert("tool_id".to_string(), Value::String(caid));
            task.insert("tool_code".to_string(), Value::from(102));
            task.insert(
                "cutting_role".to_string(),
                Value::String("groove".to_string()),
            );
            push_note(
                task,
                format!(
                    "The {w_fmt} mm blade exceeds the {} mm free gap. A narrower groove tool finishes this contour.",
                    fmt_g(gap)
                ),
            );
        } else {
            let mut vals = JsonMap::new();
            vals.insert(
                "blade_width_mm".to_string(),
                width.map(Value::from).unwrap_or(Value::Null),
            );
            vals.insert("free_gap_mm".to_string(), Value::from(gap));
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert("feature_id".to_string(), Value::String(fid));
            b.insert(
                "detail".to_string(),
                Value::String("profile_gap_tool_unavailable".to_string()),
            );
            b.insert(
                "tool_role".to_string(),
                Value::String("groove_external".to_string()),
            );
            b.insert("values".to_string(), Value::Object(vals));
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "The {w_fmt} mm blade cannot enter the {} mm free gap with 0.01 mm clearance. No contour tool fits.",
                    fmt_g(gap)
                )),
            );
            blockers.push(b);
        }
    }
    Ok(blockers)
}
