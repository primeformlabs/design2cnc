//! Phase 3: pass planning + controller-agnostic toolpath IR (v1 + additive fields).
//! Ported 1:1 from `lathe_cam/toolpath.py`.

use std::collections::BTreeSet;

use sc_py::{py_ceil, py_round, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::compensation::{compensate_profile_points, compensation_metadata};
use crate::feeds::{cutting_params, load_feeds};
use crate::machine::load_machine;
use crate::models::{MachiningFeature, ToolpathMove, TurningProfile};
use crate::offsets::{resolve_offsets, verify_machine_placement};
use crate::planning::FACE_STOCK_ALLOWANCE_MM;
use crate::stock_model::replay_toolpath_stock;
use crate::tool_conventions::{blade_cutting_width, blade_edges};
use crate::tooling::parse_production_tcode;

fn py_str_opt(v: Option<&Value>) -> String {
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
        Some(other) => other.to_string(),
    }
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    match v {
        Some(Value::Number(n)) => n
            .as_f64()
            .ok_or_else(|| ScError::ValueError("invalid float".to_string())),
        Some(Value::String(s)) => s
            .trim()
            .parse::<f64>()
            .map_err(|_| ScError::ValueError(format!("could not convert string to float: '{s}'"))),
        _ => Err(ScError::TypeError(
            "float() argument must be numeric".to_string(),
        )),
    }
}

fn val_f64_or(v: Option<&Value>, default: f64) -> f64 {
    match v {
        None | Some(Value::Null) => default,
        Some(Value::Bool(false)) => default,
        Some(Value::Number(n)) => n.as_f64().filter(|&f| f != 0.0).unwrap_or(default),
        Some(Value::String(s)) if s.is_empty() => default,
        Some(other) => val_f64(Some(other)).unwrap_or(default),
    }
}

fn make_move(
    move_type: &str,
    x_mm: f64,
    z_mm: f64,
    feed_mm_rev: Option<f64>,
    tool_id: Option<&str>,
    spindle_rpm: Option<f64>,
    comment: Option<&str>,
    phase: Option<&str>,
    coordinate_frame: &str,
) -> ToolpathMove {
    ToolpathMove {
        move_type: move_type.to_string(),
        x_mm,
        z_mm,
        feed_mm_rev,
        i_mm: None,
        k_mm: None,
        tool_id: tool_id.map(ToString::to_string),
        spindle_rpm,
        comment: comment.map(ToString::to_string),
        phase: phase.map(ToString::to_string),
        coordinate_frame: coordinate_frame.to_string(),
    }
}

fn params_f64(params: &JsonMap<String, Value>, key: &str) -> f64 {
    params.get(key).and_then(Value::as_f64).unwrap_or(0.0)
}

// py: lathe_cam/toolpath.py::plan_passes_and_toolpath @ f8b3c7152017
pub fn plan_passes_and_toolpath(
    profile: &TurningProfile,
    process_plan: &mut JsonMap<String, Value>,
    features: Option<&[MachiningFeature]>,
    max_spindle_rpm: f64,
) -> ScResult<JsonMap<String, Value>> {
    // Phase 3: pass planning + controller-agnostic toolpath IR (v1 + additive fields).
    let stock = process_plan
        .get("stock")
        .and_then(Value::as_object)
        .cloned()
        .ok_or_else(|| ScError::KeyError("stock".to_string()))?;
    let material = process_plan
        .get("material_type")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("material_type".to_string()))?
        .to_string();
    let stock_dia = val_f64(stock.get("diameter_mm"))?;
    let finish_od = profile.max_od_mm;
    let length = py_round(profile.overall_length_mm, 4);
    let z0 = profile.z_min_mm;
    let z1 = profile.z_max_mm;
    let z_stock_face = val_f64_or(stock.get("z_blank_max_mm"), z1 + FACE_STOCK_ALLOWANCE_MM);
    let mut feature_by_id: IndexMap<&str, &MachiningFeature> = IndexMap::new();
    if let Some(feats) = features {
        for f in feats {
            feature_by_id.insert(f.feature_id.as_str(), f);
        }
    }
    // Use the same compensated contour/ordered replay contract for cylinders.
    let use_g71 = !profile.od_polyline.is_empty();

    let feeds_meta = load_feeds()?;
    let finish_allow = val_f64_or(feeds_meta.get("finish_allowance_mm"), 0.3);
    let clearance_x = val_f64_or(feeds_meta.get("clearance_x_mm"), 2.0);
    let clearance_z = val_f64_or(feeds_meta.get("clearance_z_mm"), 2.0);
    let rough_leave_dia = finish_od + 2.0 * finish_allow;
    let (g71_p, g71_q) = (10_i64, 20_i64);

    let mut pass_groups: Vec<JsonMap<String, Value>> = Vec::new();
    let mut moves: Vec<JsonMap<String, Value>> = Vec::new();
    let mut tool_index: i64 = 1;
    let mut tool_by_physical: IndexMap<String, String> = IndexMap::new();
    let mut station_owner: IndexMap<i64, String> = IndexMap::new();
    let mut contour_profile = if use_g71 {
        _finished_od_profile_xz(profile)
    } else {
        Vec::new()
    };
    // Leave rectangular groove / wide-recess regions intact for dedicated blade plunges.
    // Profiling the recess with the OD nose first gouges adjacent large-OD shoulders.
    if let Some(feats) = features {
        for feature in feats {
            if !matches!(feature.kind.as_str(), "groove" | "undercut") {
                continue;
            }
            let (lo, hi) = if feature.z0_mm <= feature.z1_mm {
                (feature.z0_mm, feature.z1_mm)
            } else {
                (feature.z1_mm, feature.z0_mm)
            };
            let lips: Vec<f64> = contour_profile
                .iter()
                .filter(|p| {
                    let pz = p["z_mm"].as_f64().unwrap();
                    (pz - lo).abs() < 1e-7 || (pz - hi).abs() < 1e-7
                })
                .map(|p| p["x_mm"].as_f64().unwrap())
                .collect();
            if !lips.is_empty() {
                let max_lip = lips.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                for point in &mut contour_profile {
                    let pz = point["z_mm"].as_f64().unwrap();
                    if lo - 1e-7 <= pz && pz <= hi + 1e-7 {
                        point.insert("x_mm".to_string(), Value::from(max_lip));
                    }
                }
            }
        }
    }
    contour_profile = _collapse_collinear_xz(&contour_profile);

    let empty_map = JsonMap::new();
    let operations_list: Vec<JsonMap<String, Value>> = process_plan
        .get("operations")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    for op in &operations_list {
        let op_status = op.get("status").and_then(Value::as_str).unwrap_or("");
        if op_status == "data_incomplete" {
            let mut pg = JsonMap::new();
            pg.insert(
                "op_id".to_string(),
                op.get("op_id").cloned().unwrap_or(Value::Null),
            );
            pg.insert(
                "role".to_string(),
                op.get("assembly")
                    .and_then(Value::as_object)
                    .and_then(|a| a.get("role"))
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            pg.insert("passes".to_string(), Value::Array(Vec::new()));
            pg.insert("placeholder".to_string(), Value::Bool(true));
            pg.insert("path_emitted".to_string(), Value::Bool(false));
            pg.insert("machining_complete".to_string(), Value::Bool(false));
            pg.insert(
                "notes".to_string(),
                Value::String("tool data incomplete".to_string()),
            );
            pass_groups.push(pg);
            continue;
        }
        if matches!(
            op_status,
            "no_compatible_tool" | "conditional" | "blocked_precondition"
        ) && op.get("assembly").is_none_or(Value::is_null)
        {
            continue;
        }
        let assembly = op
            .get("assembly")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let role = _role_for_operation(
            op.get("operation").and_then(Value::as_str).unwrap_or(""),
            assembly.get("role").and_then(Value::as_str),
        );
        if matches!(role.as_str(), "partoff" | "groove_external") {
            let z_ref = assembly
                .get("z_program_reference")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| {
                    assembly
                        .get("ir_reference")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                })
                .unwrap_or("");
            let check = blade_cutting_width(assembly).and_then(|w| blade_edges(0.0, w, z_ref));
            if let Err(exc) = check {
                let msg = match &exc {
                    ScError::TypeError(m) | ScError::ValueError(m) => m.clone(),
                    other => other.to_string(),
                };
                let mut pg = JsonMap::new();
                pg.insert("op_id".to_string(), op["op_id"].clone());
                pg.insert("role".to_string(), Value::String(role));
                pg.insert("passes".to_string(), Value::Array(Vec::new()));
                pg.insert("placeholder".to_string(), Value::Bool(true));
                pg.insert("path_emitted".to_string(), Value::Bool(false));
                pg.insert("machining_complete".to_string(), Value::Bool(false));
                pg.insert("notes".to_string(), Value::String(msg));
                pass_groups.push(pg);
                continue;
            }
        }
        if matches!(role.as_str(), "thread_external" | "thread_internal") {
            let params = cutting_params(&material, &role, finish_od, max_spindle_rpm)?;
            let mut pg = JsonMap::new();
            pg.insert("op_id".to_string(), op["op_id"].clone());
            pg.insert("role".to_string(), Value::String(role));
            pg.insert("passes".to_string(), Value::Array(Vec::new()));
            pg.insert("params".to_string(), Value::Object(params));
            pg.insert(
                "assembly_id".to_string(),
                assembly.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            pg.insert(
                "notes".to_string(),
                Value::String(
                    "Thread moves are evaluated in the separate synchronized thread execution branch; no legacy placeholder passes are emitted"
                        .to_string(),
                ),
            );
            pg.insert("placeholder".to_string(), Value::Bool(true));
            pg.insert("machining_complete".to_string(), Value::Bool(false));
            pass_groups.push(pg);
            continue;
        }

        let params = cutting_params(
            &material,
            &role,
            if role != "bore" {
                finish_od
            } else {
                profile.max_id_mm.max(1.0)
            },
            max_spindle_rpm,
        )?;
        let physical_key = format!(
            "{}|{}|{}|{}",
            py_str_opt(assembly.get("holder_id")),
            py_str_opt(assembly.get("insert_id")),
            py_str_opt(assembly.get("holder_sku")),
            py_str_opt(assembly.get("insert_code"))
        );
        let tool_id = if let Some(tid) = tool_by_physical.get(&physical_key) {
            tid.clone()
        } else {
            let configured = assembly.get("turret_station").filter(|v| !v.is_null());
            let tid = if let Some(cfg_val) = configured {
                let cfg_i = cfg_val
                    .as_i64()
                    .or_else(|| cfg_val.as_f64().map(|f| f as i64))
                    .or_else(|| cfg_val.as_str().and_then(|s| s.parse::<i64>().ok()))
                    .unwrap_or(0);
                let token = Value::String(format!("{cfg_i:02}"));
                let parsed = parse_production_tcode(Some(&token), 8);
                let st_opt = parsed.get("station").and_then(Value::as_i64);
                let owner = st_opt.and_then(|s| station_owner.get(&s));
                let ok = parsed.get("ok").and_then(Value::as_bool).unwrap_or(false);
                if !ok || owner.is_some_and(|o| o != &physical_key) {
                    let issue = parsed
                        .get("issue")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                        .map(ToString::to_string)
                        .unwrap_or_else(|| {
                            format!(
                                "station {} is already assigned",
                                py_str_opt(parsed.get("station"))
                            )
                        });
                    let mut sa = JsonMap::new();
                    sa.insert(
                        "status".to_string(),
                        Value::String("incompatible".to_string()),
                    );
                    let mut pg = JsonMap::new();
                    pg.insert(
                        "op_id".to_string(),
                        op.get("op_id").cloned().unwrap_or(Value::Null),
                    );
                    pg.insert("role".to_string(), Value::String(role));
                    pg.insert("passes".to_string(), Value::Array(Vec::new()));
                    pg.insert("placeholder".to_string(), Value::Bool(true));
                    pg.insert("path_emitted".to_string(), Value::Bool(false));
                    pg.insert("machining_complete".to_string(), Value::Bool(false));
                    pg.insert("notes".to_string(), Value::String(issue));
                    pg.insert("station_assignment".to_string(), Value::Object(sa));
                    pass_groups.push(pg);
                    continue;
                }
                let st = st_opt.unwrap();
                station_owner.insert(st, physical_key.clone());
                format!("T{st:02}")
            } else if tool_index > 8 {
                let mut sa = JsonMap::new();
                sa.insert(
                    "status".to_string(),
                    Value::String("missing_configuration".to_string()),
                );
                let mut pg = JsonMap::new();
                pg.insert(
                    "op_id".to_string(),
                    op.get("op_id").cloned().unwrap_or(Value::Null),
                );
                pg.insert("role".to_string(), Value::String(role));
                pg.insert("passes".to_string(), Value::Array(Vec::new()));
                pg.insert("placeholder".to_string(), Value::Bool(true));
                pg.insert("path_emitted".to_string(), Value::Bool(false));
                pg.insert("machining_complete".to_string(), Value::Bool(false));
                pg.insert(
                    "notes".to_string(),
                    Value::String(
                        "turret station is not configured and the next proposal would exceed station 8"
                            .to_string(),
                    ),
                );
                pg.insert("station_assignment".to_string(), Value::Object(sa));
                pass_groups.push(pg);
                continue;
            } else {
                let tid = format!("T{tool_index:02}");
                station_owner.insert(tool_index, physical_key.clone());
                tool_index += 1;
                tid
            };
            tool_by_physical.insert(physical_key, tid.clone());
            tid
        };

        let stated_nose = assembly.get("nose_radius_mm").filter(|v| !v.is_null());
        let orientation = assembly.get("orientation").and_then(Value::as_str);
        if matches!(
            role.as_str(),
            "face" | "od_rough" | "od_profile" | "od_finish"
        ) && (stated_nose.is_none()
            || !matches!(
                orientation,
                Some("right_hand" | "left_hand" | "straight" | "axial")
            ))
        {
            let mut pg = JsonMap::new();
            pg.insert(
                "op_id".to_string(),
                op.get("op_id").cloned().unwrap_or(Value::Null),
            );
            pg.insert("role".to_string(), Value::String(role));
            pg.insert("passes".to_string(), Value::Array(Vec::new()));
            pg.insert("placeholder".to_string(), Value::Bool(true));
            pg.insert("path_emitted".to_string(), Value::Bool(false));
            pg.insert("machining_complete".to_string(), Value::Bool(false));
            pg.insert(
                "notes".to_string(),
                Value::String("nose radius or orientation unresolved".to_string()),
            );
            pass_groups.push(pg);
            continue;
        }
        let nose_r = match stated_nose {
            Some(v) => Some(val_f64(Some(v))?),
            None => None,
        };
        let mut coord_frame = "contour";
        let orient_str = orientation
            .filter(|s| !s.is_empty())
            .unwrap_or("unresolved");
        let mut comp_meta =
            compensation_metadata(nose_r.unwrap_or(0.0), "contour", orient_str, "contour");
        if nose_r.is_none() {
            comp_meta.insert("nose_radius_mm".to_string(), Value::Null);
        }

        let mut group_moves: Vec<JsonMap<String, Value>>;
        let mut passes_info: Vec<JsonMap<String, Value>>;

        if role == "face" {
            let (typed, pi) = _face_passes(
                stock_dia,
                z_stock_face,
                z1,
                &params,
                &tool_id,
                clearance_x,
                clearance_z,
            );
            group_moves = typed.iter().map(ToolpathMove::to_dict).collect();
            passes_info = pi;
        } else if role == "od_rough" && use_g71 && !contour_profile.is_empty() {
            let (gm, pi) = _g71_rough_moves(
                stock_dia,
                z1,
                &params,
                &tool_id,
                clearance_x,
                clearance_z,
                finish_allow,
                &contour_profile,
                g71_p,
                g71_q,
            );
            group_moves = gm;
            passes_info = pi;
        } else if matches!(role.as_str(), "od_profile" | "od_finish")
            && use_g71
            && !contour_profile.is_empty()
        {
            let nr = nose_r.unwrap();
            let compensated = compensate_profile_points(&contour_profile, nr, "od", "nose_centre");
            coord_frame = "compensated_tool_reference";
            comp_meta = compensation_metadata(nr, coord_frame, orient_str, "nose_centre");
            let (gm, pi) = _explicit_finish_moves(
                stock_dia,
                z1,
                &params,
                &tool_id,
                clearance_x,
                clearance_z,
                &compensated,
                coord_frame,
                Some(&contour_profile),
                nr,
            );
            group_moves = gm;
            passes_info = pi;
        } else if matches!(role.as_str(), "od_rough" | "od_profile" | "od_finish") {
            let mut target = if role != "od_rough" {
                finish_od
            } else {
                rough_leave_dia
            };
            if role != "od_rough" {
                let nr = nose_r.unwrap();
                target = finish_od + 2.0 * nr; // compensated tool reference on diameter
                coord_frame = "compensated_tool_reference";
                comp_meta = compensation_metadata(nr, coord_frame, orient_str, "contour");
            }
            let start_dia = if role == "od_rough" {
                stock_dia
            } else {
                rough_leave_dia
            };
            let (typed, pi) = _od_passes(
                start_dia,
                target,
                z0,
                z1,
                &params,
                &tool_id,
                clearance_x,
                clearance_z,
                role == "od_rough",
                coord_frame,
            );
            group_moves = typed.iter().map(ToolpathMove::to_dict).collect();
            passes_info = pi;
        } else if role == "drill" {
            let drill_dia = val_f64_or(assembly.get("drill_dia_mm"), 20.0);
            let max_depth = _opt_float(assembly.get("max_depth_mm"))?;
            let peck_factor = val_f64_or(feeds_meta.get("drill_peck_depth_factor"), 1.0);
            let (typed, pi) = _drill_passes(
                z0,
                z1,
                &params,
                &tool_id,
                clearance_z,
                drill_dia,
                max_depth,
                peck_factor,
            );
            group_moves = typed.iter().map(ToolpathMove::to_dict).collect();
            passes_info = pi;
            for m in &mut group_moves {
                if m.get("move_type").and_then(Value::as_str) == Some("linear") {
                    m.insert("phase".to_string(), Value::String("cutting".to_string()));
                    m.insert("removal_diameter_mm".to_string(), Value::from(drill_dia));
                }
            }
        } else if role == "bore" {
            let entry_dia = _drill_entry_dia(process_plan, profile.max_id_mm);
            let bar_od = val_f64_or(assembly.get("bar_od_mm"), 12.0);
            let (typed, pi) = _bore_passes(
                profile.max_id_mm,
                entry_dia,
                z0,
                z1,
                &params,
                &tool_id,
                clearance_z,
                bar_od,
                val_f64_or(feeds_meta.get("bore_entry_clearance_mm"), 0.4),
                val_f64_or(feeds_meta.get("bore_max_ld_ratio"), 4.0),
                val_f64_or(feeds_meta.get("bore_segment_length_mm"), 20.0),
            );
            group_moves = typed.iter().map(ToolpathMove::to_dict).collect();
            passes_info = pi;
        } else if role == "partoff" {
            let insert_w = blade_cutting_width(assembly)?;
            let z_ref = assembly
                .get("z_program_reference")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| {
                    assembly
                        .get("ir_reference")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                })
                .unwrap_or("");
            // Kerf: free-side edge at finished rear face (z_min) so width does not shorten the part.
            // With insert-centerline programming: center = z_min - width/2; free_edge = center + width/2.
            let (z_part, kerf_free_z, kerf_chuck_z) = if z_ref == "insert_centerline" {
                (z0 - insert_w / 2.0, z0, z0 - insert_w)
            } else if z_ref == "free_side_edge" {
                (z0, z0, z0 - insert_w)
            } else {
                return Err(ScError::ValueError(
                    "Unsupported parting reference".to_string(),
                ));
            };

            let crosses = match assembly.get("crosses_centerline") {
                None | Some(Value::Null) => true, // MGMN-style parting default when assembly declares parting capability
                Some(Value::Bool(b)) => *b,
                Some(other) => other.as_f64().is_some_and(|v| v != 0.0),
            };
            let past_center = match assembly.get("past_center_x_mm") {
                Some(v) if !v.is_null() => val_f64(Some(v))?,
                _ => {
                    // Tip must pass the axis for complete separation when crosses_centerline.
                    // Prefer tool tip geometry over a feeds.json constant.
                    let tip_r = val_f64_or(assembly.get("tip_radius_mm"), 0.0);
                    if tip_r > 1e-6 {
                        tip_r
                    } else {
                        0.5
                    }
                }
            };
            let partoff_stop = if !crosses {
                // Tooling cannot establish separation — leave a tooling blocker via stop at axis.
                0.0
            } else {
                // Diameter-mode X: negative = past center by |X| on diameter scale of tip path.
                -past_center.abs()
            };

            let (typed, pi) = _groove_passes(
                finish_od,
                partoff_stop,
                z_part,
                z_part,
                &params,
                &tool_id,
                clearance_x,
                true,
                insert_w,
                0.15,
                0.8,
                0,
                None,
            );
            // Keep the width-derived reference exact in IR; rounding belongs to
            // the NC serializer, whose agreement is checked by the existing gate.
            group_moves = typed
                .iter()
                .map(|m| {
                    let mut d = m.to_dict();
                    d.insert("z_mm".to_string(), Value::from(z_part));
                    d
                })
                .collect();
            passes_info = pi;
            for m in &mut group_moves {
                let comment_has_partoff = m
                    .get("comment")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_lowercase()
                    .contains("partoff");
                let is_linear = m.get("move_type").and_then(Value::as_str) == Some("linear");
                if (comment_has_partoff || is_linear)
                    && m.get("feed_mm_rev").is_some_and(|v| !v.is_null())
                {
                    m.insert("partoff_separation".to_string(), Value::Bool(true));
                    m.insert("insert_width_mm".to_string(), Value::from(insert_w));
                    m.insert("finished_z_min_mm".to_string(), Value::from(z0));
                    m.insert("partoff_plane_z_mm".to_string(), Value::from(z_part));
                    m.insert("kerf_free_edge_z_mm".to_string(), Value::from(kerf_free_z));
                    m.insert(
                        "kerf_chuck_edge_z_mm".to_string(),
                        Value::from(kerf_chuck_z),
                    );
                    m.insert(
                        "z_program_reference".to_string(),
                        Value::String(z_ref.to_string()),
                    );
                    m.insert("crosses_centerline".to_string(), Value::Bool(crosses));
                    m.insert("past_center_x_mm".to_string(), Value::from(past_center));
                }
            }
            if !crosses && !passes_info.is_empty() {
                passes_info[0].insert(
                    "tooling_blocker".to_string(),
                    Value::String("partoff_cannot_cross_centerline".to_string()),
                );
            }
        } else if role == "groove_external" {
            let kinds: BTreeSet<&str> = ["groove", "undercut"].into_iter().collect();
            let feat = _feature_for_op(op, &feature_by_id, &kinds);
            let insert_w = blade_cutting_width(assembly)?;
            let (gz0, gz1, target) = match feat.and_then(|f| f.diameter_mm.map(|d| (f, d))) {
                Some((f, d)) => {
                    let (a, b) = if f.z0_mm <= f.z1_mm {
                        (f.z0_mm, f.z1_mm)
                    } else {
                        (f.z1_mm, f.z0_mm)
                    };
                    (a, b, d)
                }
                None => (
                    (z0 + z1) / 2.0,
                    (z0 + z1) / 2.0,
                    (finish_od - 2.0 * params_f64(&params, "doc_mm")).max(0.0),
                ),
            };
            let max_doc = _opt_float(assembly.get("max_doc_mm"))?;
            let full_retract_n = feeds_meta
                .get("groove_full_retract_every_n_pecks")
                .and_then(Value::as_i64)
                .unwrap_or(0);
            let (typed, pi) = _groove_passes(
                finish_od,
                target,
                gz0,
                gz1,
                &params,
                &tool_id,
                clearance_x,
                false,
                insert_w,
                val_f64_or(feeds_meta.get("groove_axial_overlap_fraction"), 0.15),
                val_f64_or(feeds_meta.get("groove_peck_retract_mm"), 0.8),
                full_retract_n,
                max_doc,
            );
            group_moves = typed.iter().map(ToolpathMove::to_dict).collect();
            passes_info = pi;
        } else {
            continue;
        }

        // Clear the bore radially at the free face before travelling to parting Z.
        if role == "bore" && !group_moves.is_empty() {
            let mut m = JsonMap::new();
            m.insert("move_type".to_string(), Value::String("rapid".to_string()));
            m.insert(
                "x_mm".to_string(),
                Value::from(stock_dia + 2.0 * clearance_x),
            );
            m.insert("z_mm".to_string(), Value::from(z1 + clearance_z));
            m.insert("tool_id".to_string(), Value::String(tool_id.clone()));
            m.insert("phase".to_string(), Value::String("retract".to_string()));
            m.insert(
                "comment".to_string(),
                Value::String("bore exit to radial clearance".to_string()),
            );
            group_moves.push(m);
        }
        // Persistent operation identity; physical tool IDs may be reused by roles.
        for move_item in &mut group_moves {
            let phase = move_item
                .get("phase")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .map(ToString::to_string)
                .unwrap_or_else(|| _infer_phase(move_item));
            move_item.insert("phase".to_string(), Value::String(phase));
            move_item.insert("op_id".to_string(), op["op_id"].clone());
            move_item
                .entry("coordinate_frame".to_string())
                .or_insert_with(|| Value::String(coord_frame.to_string()));
        }

        let strategy = passes_info
            .first()
            .and_then(|p| p.get("kind"))
            .cloned()
            .unwrap_or(Value::Null);
        let path_emitted = !group_moves.is_empty();
        let mut pg = JsonMap::new();
        pg.insert("op_id".to_string(), op["op_id"].clone());
        pg.insert("role".to_string(), Value::String(role));
        pg.insert(
            "passes".to_string(),
            Value::Array(passes_info.into_iter().map(Value::Object).collect()),
        );
        pg.insert("params".to_string(), Value::Object(params));
        pg.insert(
            "assembly_id".to_string(),
            assembly.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        pg.insert("tool_id".to_string(), Value::String(tool_id));
        pg.insert("strategy".to_string(), strategy);
        pg.insert("compensation".to_string(), Value::Object(comp_meta));
        pg.insert("placeholder".to_string(), Value::Bool(false));
        pg.insert("path_emitted".to_string(), Value::Bool(path_emitted));
        pg.insert("machining_complete".to_string(), Value::Bool(false));
        pass_groups.push(pg);
        moves.extend(group_moves);
    }

    let moves = _optimize_toolpath_moves(&moves);
    let path_metrics = compute_path_metrics(
        &moves,
        val_f64_or(feeds_meta.get("rapid_feed_mm_min_estimate"), 5000.0),
    );

    let mut proposed_tools: Vec<JsonMap<String, Value>> = Vec::new();
    let mut seen_tools: BTreeSet<String> = BTreeSet::new();
    for group in &pass_groups {
        let Some(tid) = group
            .get("tool_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        if seen_tools.contains(tid) {
            continue;
        }
        seen_tools.insert(tid.to_string());
        let digits: String = tid.chars().filter(char::is_ascii_digit).collect();
        let num = if digits.is_empty() {
            "01".to_string()
        } else {
            digits
        };
        let station: i64 = num.parse().unwrap_or(1);
        let padded = if num.len() < 2 {
            format!("0{num}")
        } else {
            num
        };
        let mut pt = JsonMap::new();
        pt.insert("tool_id".to_string(), Value::String(tid.to_string()));
        pt.insert("proposed_turret_station".to_string(), Value::from(station));
        pt.insert("proposed_offset".to_string(), Value::from(station));
        pt.insert(
            "posted_t_code".to_string(),
            Value::String(format!("T{padded}{padded}")),
        );
        pt.insert(
            "assembly_id".to_string(),
            group.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        pt.insert(
            "status".to_string(),
            Value::String("proposed_teaching_assignment".to_string()),
        );
        pt.insert(
            "note".to_string(),
            Value::String(
                "Teaching proposal only \u{2014} not confirmed installed tooling.".to_string(),
            ),
        );
        proposed_tools.push(pt);
    }

    let mut init_pos = JsonMap::new();
    init_pos.insert("x_mm".to_string(), Value::from(200.0));
    init_pos.insert("z_mm".to_string(), Value::from(50.0));
    init_pos.insert(
        "basis".to_string(),
        Value::String("declared_teaching_park_assumption".to_string()),
    );

    let mut result = JsonMap::new();
    result.insert(
        "schema_version".to_string(),
        Value::String("lathe-toolpath-ir/v1".to_string()),
    );
    result.insert("initial_position".to_string(), Value::Object(init_pos));
    result.insert("units".to_string(), Value::String("mm".to_string()));
    result.insert("x_mode".to_string(), Value::String("diameter".to_string()));
    result.insert("diameter_mode_assumed".to_string(), Value::Bool(true));
    result.insert(
        "pass_groups".to_string(),
        Value::Array(pass_groups.into_iter().map(Value::Object).collect()),
    );
    result.insert(
        "moves".to_string(),
        Value::Array(moves.into_iter().map(Value::Object).collect()),
    );
    result.insert("path_metrics".to_string(), Value::Object(path_metrics));
    result.insert("stock_diameter_mm".to_string(), Value::from(stock_dia));
    result.insert(
        "stock_length_mm".to_string(),
        Value::from(val_f64_or(stock.get("length_mm"), length)),
    );
    result.insert("part_length_mm".to_string(), Value::from(length));
    result.insert(
        "finished_length_mm".to_string(),
        Value::from(val_f64_or(stock.get("finished_length_mm"), length)),
    );
    result.insert("z_stock_face_mm".to_string(), Value::from(z_stock_face));
    result.insert(
        "proposed_tool_assignments".to_string(),
        Value::Array(proposed_tools.into_iter().map(Value::Object).collect()),
    );

    // Resolve the shared offline frame before replay so direct plan→verify→post
    // callers use the same transform as the full pipeline.
    let default_slug = crate::machine::default_machine_id();
    let slug = process_plan
        .get("machine_slug")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(&default_slug);
    let machine = load_machine(slug)?;
    let offsets = match process_plan
        .get("resolved_offsets")
        .and_then(Value::as_object)
        .filter(|m| !m.is_empty())
    {
        Some(existing) => existing.clone(),
        None => {
            let setup = process_plan
                .get("setup")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let ops_vals: Vec<Value> = process_plan
                .get("operations")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default();
            resolve_offsets(&machine, &setup, &ops_vals, None)
        }
    };
    process_plan.insert(
        "resolved_offsets".to_string(),
        Value::Object(offsets.clone()),
    );
    result.insert(
        "resolved_offsets".to_string(),
        Value::Object(offsets.clone()),
    );
    let placement = verify_machine_placement(&result, &machine, &offsets)?;
    result.insert("machine_placement".to_string(), Value::Object(placement));
    replay_toolpath_stock(&mut result, process_plan);
    Ok(result)
}

// py: lathe_cam/toolpath.py::_needs_profile_stock_removal @ 6e43ea6e6137
pub fn _needs_profile_stock_removal(
    profile: &TurningProfile,
    _features: Option<&[MachiningFeature]>,
) -> bool {
    // True when OD cannot be finished with a single straight cylinder pass.
    //
    // Wide recesses are removed by multi-plunge blades with contour lips raised, but
    // stepped / tapered OD outside those recesses still needs profile stock removal.
    // Any measurable OD change needs profile stock removal (no shallow-feature bypass).
    if profile.max_od_mm - profile.min_od_mm > 0.05 {
        return true;
    }
    if profile
        .segments
        .iter()
        .any(|seg| matches!(seg.kind.as_str(), "chamfer" | "fillet" | "taper"))
    {
        return true;
    }
    false
}

// py: lathe_cam/toolpath.py::_finished_od_profile_xz @ 47dc3d2d3634
pub fn _finished_od_profile_xz(profile: &TurningProfile) -> Vec<JsonMap<String, Value>> {
    // Finished OD contour as diameter/Z points, free-end → chuck (G71 order).
    let raw: Vec<(f64, f64)> = if !profile.od_polyline.is_empty() {
        let mut pts = profile.od_polyline.clone();
        // Polyline is often chuck→free; G71 wants free-end first, preserving connectivity.
        if pts.len() >= 2 && pts[0].z_mm < pts[pts.len() - 1].z_mm {
            pts.reverse();
        }
        pts.into_iter()
            .map(|p| (p.z_mm, p.radius_mm * 2.0))
            .collect()
    } else {
        let mut raw_v = Vec::new();
        let mut segs: Vec<&_> = profile.segments.iter().filter(|s| s.side == "od").collect();
        segs.sort_by(|a, b| b.z0_mm.max(b.z1_mm).total_cmp(&a.z0_mm.max(a.z1_mm)));
        for seg in segs {
            let (z_hi, z_lo) = (seg.z0_mm.max(seg.z1_mm), seg.z0_mm.min(seg.z1_mm));
            if seg.z1_mm >= seg.z0_mm {
                raw_v.push((z_hi, seg.r1_mm * 2.0));
                raw_v.push((z_lo, seg.r0_mm * 2.0));
            } else {
                raw_v.push((z_hi, seg.r0_mm * 2.0));
                raw_v.push((z_lo, seg.r1_mm * 2.0));
            }
        }
        raw_v
    };

    let mut cleaned: Vec<JsonMap<String, Value>> = Vec::new();
    for (z, x) in raw {
        if let Some(last) = cleaned.last() {
            let lz = last["z_mm"].as_f64().unwrap();
            let lx = last["x_mm"].as_f64().unwrap();
            if (lz - z).abs() < 1e-6 && (lx - x).abs() < 1e-6 {
                continue;
            }
        }
        let mut pt = JsonMap::new();
        pt.insert("x_mm".to_string(), Value::from(py_round(x, 4)));
        pt.insert("z_mm".to_string(), Value::from(py_round(z, 4)));
        cleaned.push(pt);
    }
    cleaned
}

// py: lathe_cam/toolpath.py::_infer_phase @ 78c7a4a1f56d
pub fn _infer_phase(move_item: &JsonMap<String, Value>) -> String {
    let comment = move_item
        .get("comment")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_lowercase();
    let mtype = move_item
        .get("move_type")
        .and_then(Value::as_str)
        .unwrap_or("");
    if matches!(mtype, "g71" | "g70") {
        return "cutting".to_string();
    }
    if comment.contains("approach") {
        return "approach".to_string();
    }
    if comment.contains("retract") || comment.contains("peck retract") {
        return "retract".to_string();
    }
    if mtype == "rapid" {
        return if !comment.contains("pass") {
            "link"
        } else {
            "retract"
        }
        .to_string();
    }
    if matches!(mtype, "linear" | "arc_cw" | "arc_ccw") {
        return "cutting".to_string();
    }
    "link".to_string()
}

// py: lathe_cam/toolpath.py::_g71_rough_moves @ bb5975347875
#[allow(clippy::too_many_arguments)]
pub fn _g71_rough_moves(
    stock_dia: f64,
    z_face: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_x: f64,
    clearance_z: f64,
    finish_allow_mm: f64,
    profile_points: &[JsonMap<String, Value>],
    p_block: i64,
    q_block: i64,
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    // G71 Type II: cycle start X from stock+clearance, independent of profile first point.
    let feed = params_f64(params, "feed_mm_rev");
    let rpm = params_f64(params, "spindle_rpm");
    let doc = params_f64(params, "doc_mm");
    let approach_x = stock_dia + 2.0 * clearance_x;
    let cycle_start_x = stock_dia;
    let approach_z = z_face + clearance_z;
    let first = &profile_points[0];
    let max_profile_x = profile_points
        .iter()
        .map(|p| p["x_mm"].as_f64().unwrap())
        .fold(f64::NEG_INFINITY, f64::max);
    let min_profile_x = profile_points
        .iter()
        .map(|p| p["x_mm"].as_f64().unwrap())
        .fold(f64::INFINITY, f64::min);

    let mut m1 = JsonMap::new();
    m1.insert("move_type".to_string(), Value::String("rapid".to_string()));
    m1.insert("x_mm".to_string(), Value::from(approach_x));
    m1.insert("z_mm".to_string(), Value::from(approach_z));
    m1.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    m1.insert("spindle_rpm".to_string(), Value::from(rpm));
    m1.insert(
        "comment".to_string(),
        Value::String("od g71 approach".to_string()),
    );
    m1.insert("phase".to_string(), Value::String("approach".to_string()));
    m1.insert(
        "coordinate_frame".to_string(),
        Value::String("contour".to_string()),
    );

    let mut m2 = JsonMap::new();
    m2.insert("move_type".to_string(), Value::String("rapid".to_string()));
    m2.insert("x_mm".to_string(), Value::from(cycle_start_x));
    m2.insert("z_mm".to_string(), Value::from(approach_z));
    m2.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    m2.insert("phase".to_string(), Value::String("approach".to_string()));
    m2.insert(
        "coordinate_frame".to_string(),
        Value::String("contour".to_string()),
    );
    m2.insert(
        "comment".to_string(),
        Value::String("od g71 cycle start (stock diameter)".to_string()),
    );

    let mut g71 = JsonMap::new();
    g71.insert(
        "dialect".to_string(),
        Value::String("stepsorter_g71_axial_v1".to_string()),
    );
    g71.insert("doc_mm".to_string(), Value::from(doc));
    g71.insert("retract_mm".to_string(), Value::from(1.0));
    g71.insert("u_allow_mm".to_string(), Value::from(2.0 * finish_allow_mm));
    g71.insert("w_allow_mm".to_string(), Value::from(0.1));
    g71.insert("p".to_string(), Value::from(p_block));
    g71.insert("q".to_string(), Value::from(q_block));
    g71.insert(
        "profile".to_string(),
        Value::Array(profile_points.iter().cloned().map(Value::Object).collect()),
    );
    g71.insert("escape_x_mm".to_string(), Value::from(stock_dia));
    g71.insert("cycle_start_x_mm".to_string(), Value::from(cycle_start_x));
    g71.insert("max_profile_x_mm".to_string(), Value::from(max_profile_x));

    let mut m3 = JsonMap::new();
    m3.insert("move_type".to_string(), Value::String("g71".to_string()));
    m3.insert("x_mm".to_string(), Value::from(cycle_start_x));
    m3.insert("z_mm".to_string(), first["z_mm"].clone());
    m3.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    m3.insert("feed_mm_rev".to_string(), Value::from(feed));
    m3.insert("spindle_rpm".to_string(), Value::from(rpm));
    m3.insert(
        "comment".to_string(),
        Value::String("G71 Type II OD stock removal".to_string()),
    );
    m3.insert("phase".to_string(), Value::String("cutting".to_string()));
    m3.insert(
        "coordinate_frame".to_string(),
        Value::String("contour".to_string()),
    );
    m3.insert("g71".to_string(), Value::Object(g71));

    let mut pass = JsonMap::new();
    pass.insert(
        "kind".to_string(),
        Value::String("g71_stock_removal".to_string()),
    );
    pass.insert("doc_mm".to_string(), Value::from(doc));
    pass.insert("count".to_string(), Value::from(1_i64));
    pass.insert("target_dia_mm".to_string(), Value::from(min_profile_x));
    pass.insert("p".to_string(), Value::from(p_block));
    pass.insert("q".to_string(), Value::from(q_block));
    pass.insert("cycle_start_x_mm".to_string(), Value::from(cycle_start_x));

    (vec![m1, m2, m3], vec![pass])
}

// py: lathe_cam/toolpath.py::_explicit_finish_moves @ 896cdca6fc3b
#[allow(clippy::too_many_arguments)]
pub fn _explicit_finish_moves(
    stock_dia: f64,
    z_face: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_x: f64,
    clearance_z: f64,
    profile_points: &[JsonMap<String, Value>],
    coordinate_frame: &str,
    contour_profile: Option<&[JsonMap<String, Value>]>,
    nose_radius_mm: f64,
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    // OD finish as a single explicit contour traversal (no G70 re-execution).
    let rpm = params_f64(params, "spindle_rpm");
    let feed = params_f64(params, "feed_mm_rev");
    let approach_x = stock_dia + 2.0 * clearance_x;
    let approach_z = z_face + clearance_z;
    let max_px = profile_points
        .iter()
        .map(|p| p["x_mm"].as_f64().unwrap())
        .fold(f64::NEG_INFINITY, f64::max);
    let clear_x = stock_dia.max(max_px) + 2.0 * clearance_x;
    let contour = contour_profile
        .filter(|c| !c.is_empty())
        .unwrap_or(profile_points);
    let first = &profile_points[0];

    let mut moves: Vec<JsonMap<String, Value>> = Vec::new();
    let mut m1 = JsonMap::new();
    m1.insert("move_type".to_string(), Value::String("rapid".to_string()));
    m1.insert("x_mm".to_string(), Value::from(approach_x));
    m1.insert("z_mm".to_string(), Value::from(approach_z));
    m1.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    m1.insert("spindle_rpm".to_string(), Value::from(rpm));
    m1.insert(
        "comment".to_string(),
        Value::String("od finish approach".to_string()),
    );
    m1.insert("phase".to_string(), Value::String("approach".to_string()));
    m1.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    moves.push(m1);

    let mut m2 = JsonMap::new();
    m2.insert("move_type".to_string(), Value::String("rapid".to_string()));
    m2.insert(
        "x_mm".to_string(),
        Value::from(first["x_mm"].as_f64().unwrap()),
    );
    m2.insert("z_mm".to_string(), Value::from(approach_z));
    m2.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    m2.insert("phase".to_string(), Value::String("approach".to_string()));
    m2.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    m2.insert(
        "comment".to_string(),
        Value::String("od finish align X".to_string()),
    );
    moves.push(m2);

    let mut m3 = JsonMap::new();
    m3.insert("move_type".to_string(), Value::String("linear".to_string()));
    m3.insert(
        "x_mm".to_string(),
        Value::from(first["x_mm"].as_f64().unwrap()),
    );
    m3.insert(
        "z_mm".to_string(),
        Value::from(first["z_mm"].as_f64().unwrap()),
    );
    m3.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    m3.insert("feed_mm_rev".to_string(), Value::from(feed));
    m3.insert("phase".to_string(), Value::String("approach".to_string()));
    m3.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    m3.insert(
        "comment".to_string(),
        Value::String("nose entry feed".to_string()),
    );
    moves.push(m3);

    for (i, pt) in profile_points[1..].iter().enumerate() {
        let mut mv = JsonMap::new();
        mv.insert("move_type".to_string(), Value::String("linear".to_string()));
        mv.insert(
            "x_mm".to_string(),
            Value::from(pt["x_mm"].as_f64().unwrap()),
        );
        mv.insert(
            "z_mm".to_string(),
            Value::from(pt["z_mm"].as_f64().unwrap()),
        );
        mv.insert("feed_mm_rev".to_string(), Value::from(feed));
        mv.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
        mv.insert("spindle_rpm".to_string(), Value::from(rpm));
        mv.insert(
            "comment".to_string(),
            Value::String(
                if i == 0 {
                    "od finish cut"
                } else {
                    "od finish contour"
                }
                .to_string(),
            ),
        );
        mv.insert("phase".to_string(), Value::String("cutting".to_string()));
        mv.insert(
            "coordinate_frame".to_string(),
            Value::String(coordinate_frame.to_string()),
        );
        mv.insert(
            "tool_reference".to_string(),
            Value::String("nose_centre".to_string()),
        );
        mv.insert("nose_radius_mm".to_string(), Value::from(nose_radius_mm));
        // Stock is updated from consecutive programmed endpoints (cutting boundary).
        mv.insert("apply_stock_sweep".to_string(), Value::Bool(true));
        if i == 0 {
            // Metadata for compensation checks only — not used as stock removal geometry.
            mv.insert(
                "compensated_profile".to_string(),
                Value::Array(profile_points.iter().cloned().map(Value::Object).collect()),
            );
            mv.insert(
                "contour_profile".to_string(),
                Value::Array(contour.iter().cloned().map(Value::Object).collect()),
            );
        }
        moves.push(mv);
    }

    let last_z = profile_points[profile_points.len() - 1]["z_mm"]
        .as_f64()
        .unwrap();
    let mut exit_m = JsonMap::new();
    exit_m.insert("move_type".to_string(), Value::String("linear".to_string()));
    exit_m.insert("x_mm".to_string(), Value::from(clear_x));
    exit_m.insert("z_mm".to_string(), Value::from(last_z));
    exit_m.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    exit_m.insert("feed_mm_rev".to_string(), Value::from(feed));
    exit_m.insert("phase".to_string(), Value::String("retract".to_string()));
    exit_m.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    exit_m.insert(
        "comment".to_string(),
        Value::String("nose exit feed to radial clearance".to_string()),
    );
    moves.push(exit_m);

    let mut ret_m = JsonMap::new();
    ret_m.insert("move_type".to_string(), Value::String("rapid".to_string()));
    ret_m.insert("x_mm".to_string(), Value::from(clear_x));
    ret_m.insert("z_mm".to_string(), Value::from(approach_z));
    ret_m.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    ret_m.insert("phase".to_string(), Value::String("retract".to_string()));
    ret_m.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    ret_m.insert(
        "comment".to_string(),
        Value::String("od finish retract".to_string()),
    );
    moves.push(ret_m);

    let min_contour_x = contour
        .iter()
        .map(|p| p["x_mm"].as_f64().unwrap())
        .fold(f64::INFINITY, f64::min);
    let min_ref_x = profile_points
        .iter()
        .map(|p| p["x_mm"].as_f64().unwrap())
        .fold(f64::INFINITY, f64::min);
    let mut pass = JsonMap::new();
    pass.insert(
        "kind".to_string(),
        Value::String("od_finish_explicit".to_string()),
    );
    pass.insert(
        "doc_mm".to_string(),
        Value::from(params_f64(params, "doc_mm")),
    );
    pass.insert("count".to_string(), Value::from(1_i64));
    pass.insert("target_dia_mm".to_string(), Value::from(min_contour_x));
    pass.insert(
        "tool_reference_target_dia_mm".to_string(),
        Value::from(min_ref_x),
    );
    pass.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    pass.insert(
        "tool_reference".to_string(),
        Value::String("nose_centre".to_string()),
    );
    pass.insert(
        "strategy".to_string(),
        Value::String("explicit_finish_no_g70".to_string()),
    );
    (moves, vec![pass])
}

// py: lathe_cam/toolpath.py::_feature_for_op @ 16b844a305d3
pub fn _feature_for_op<'a>(
    op: &JsonMap<String, Value>,
    feature_by_id: &IndexMap<&str, &'a MachiningFeature>,
    kinds: &BTreeSet<&str>,
) -> Option<&'a MachiningFeature> {
    let fids = op.get("feature_ids").and_then(Value::as_array)?;
    for fid_val in fids {
        let Some(fid) = fid_val.as_str() else {
            continue;
        };
        if let Some(&feat) = feature_by_id.get(fid) {
            if kinds.contains(feat.kind.as_str()) {
                return Some(feat);
            }
        }
    }
    None
}

// py: lathe_cam/toolpath.py::_role_for_operation @ 0ef3ad1f0b27
pub fn _role_for_operation(operation: &str, assembly_role: Option<&str>) -> String {
    if let Some(r) = assembly_role.filter(|s| !s.is_empty()) {
        return r.to_string();
    }
    let lower = operation.to_lowercase();
    if lower.contains("fac") {
        return "face".to_string();
    }
    if lower.contains("rough") {
        return "od_rough".to_string();
    }
    if lower.contains("profil") || lower.contains("finish") {
        return "od_profile".to_string();
    }
    if lower.contains("drill") {
        return "drill".to_string();
    }
    if lower.contains("bor") {
        return "bore".to_string();
    }
    if lower.contains("groove") || lower.contains("undercut") || lower.contains("recess") {
        return "groove_external".to_string();
    }
    if lower.contains("part") {
        return "partoff".to_string();
    }
    if lower.contains("thread") {
        return "thread_external".to_string();
    }
    "od_rough".to_string()
}

// py: lathe_cam/toolpath.py::_face_passes @ 2b1fa59203aa
pub fn _face_passes(
    stock_dia: f64,
    z_stock_face: f64,
    z_finished: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_x: f64,
    clearance_z: f64,
) -> (Vec<ToolpathMove>, Vec<JsonMap<String, Value>>) {
    // Flat facing at constant finished Z after axial approach from stock face.
    //
    // Never combine ΔX and ΔZ on the cutting move — that would be a diagonal, not a face.
    let doc = params_f64(params, "doc_mm");
    let feed = params_f64(params, "feed_mm_rev");
    let rpm = params_f64(params, "spindle_rpm");
    let clear_x = stock_dia + 2.0 * clearance_x;
    // Multi-pass axial engagement from blank face down to finished plane when stock is thick.
    let axial = (z_stock_face - z_finished).max(0.0);
    let n_pass: usize = if axial > 1e-6 {
        1_usize.max(py_ceil(axial / doc.max(0.1)).unwrap_or(1) as usize)
    } else {
        1
    };
    let mut moves = vec![make_move(
        "rapid",
        clear_x,
        z_stock_face + clearance_z,
        None,
        Some(tool_id),
        Some(rpm),
        Some("face approach"),
        Some("approach"),
        "contour",
    )];
    for i in 0..n_pass {
        // Step toward finished face; final pass lands exactly on z_finished.
        let mut z_cut = if n_pass > 1 {
            z_stock_face - (axial * ((i + 1) as f64) / (n_pass as f64))
        } else {
            z_finished
        };
        if i == n_pass - 1 {
            z_cut = z_finished;
        }
        moves.push(make_move(
            "rapid",
            clear_x,
            z_cut,
            None,
            Some(tool_id),
            None,
            None,
            Some("approach"),
            "contour",
        ));
        let comment = if i == n_pass - 1 {
            "face cut".to_string()
        } else {
            format!("face cut pass {}", i + 1)
        };
        moves.push(make_move(
            "linear",
            0.0,
            z_cut,
            Some(feed),
            Some(tool_id),
            None,
            Some(&comment),
            Some("cutting"),
            "contour",
        ));
        moves.push(make_move(
            "rapid",
            clear_x,
            z_cut,
            None,
            Some(tool_id),
            None,
            None,
            Some("retract"),
            "contour",
        ));
    }
    moves.push(make_move(
        "rapid",
        clear_x,
        z_finished + clearance_z,
        None,
        Some(tool_id),
        None,
        None,
        Some("retract"),
        "contour",
    ));
    let mut pass = JsonMap::new();
    pass.insert("kind".to_string(), Value::String("face".to_string()));
    pass.insert("doc_mm".to_string(), Value::from(doc));
    pass.insert("count".to_string(), Value::from(n_pass as i64));
    pass.insert("z_stock_face_mm".to_string(), Value::from(z_stock_face));
    pass.insert("z_finished_mm".to_string(), Value::from(z_finished));
    pass.insert("constant_z".to_string(), Value::Bool(true));
    (moves, vec![pass])
}

// py: lathe_cam/toolpath.py::_od_passes @ 5006f3748272
#[allow(clippy::too_many_arguments)]
pub fn _od_passes(
    stock_dia: f64,
    target_dia: f64,
    z0: f64,
    z1: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_x: f64,
    clearance_z: f64,
    rough: bool,
    coordinate_frame: &str,
) -> (Vec<ToolpathMove>, Vec<JsonMap<String, Value>>) {
    let doc = params_f64(params, "doc_mm");
    let feed = params_f64(params, "feed_mm_rev");
    let rpm = params_f64(params, "spindle_rpm");
    let radial_stock = ((stock_dia - target_dia) / 2.0).max(0.0);
    let count: usize = 1_usize.max(py_ceil(radial_stock / doc.max(0.05)).unwrap_or(1) as usize);
    let mut moves = vec![make_move(
        "rapid",
        stock_dia + 2.0 * clearance_x,
        z1 + clearance_z,
        None,
        Some(tool_id),
        Some(rpm),
        Some("od approach"),
        Some("approach"),
        coordinate_frame,
    )];
    let mut current_dia = stock_dia;
    for index in 0..count {
        current_dia = target_dia.max(current_dia - 2.0 * doc);
        moves.push(make_move(
            "rapid",
            current_dia,
            z1 + clearance_z,
            None,
            Some(tool_id),
            None,
            None,
            Some("approach"),
            coordinate_frame,
        ));
        moves.push(make_move(
            "rapid",
            current_dia,
            z1,
            None,
            Some(tool_id),
            None,
            None,
            Some("approach"),
            coordinate_frame,
        ));
        let comment = format!("od pass {}", index + 1);
        moves.push(make_move(
            "linear",
            current_dia,
            z0,
            Some(feed),
            Some(tool_id),
            None,
            Some(&comment),
            Some("cutting"),
            coordinate_frame,
        ));
        moves.push(make_move(
            "rapid",
            current_dia + 2.0 * clearance_x,
            z0,
            None,
            Some(tool_id),
            None,
            None,
            Some("retract"),
            coordinate_frame,
        ));
        moves.push(make_move(
            "rapid",
            current_dia + 2.0 * clearance_x,
            z1 + clearance_z,
            None,
            Some(tool_id),
            None,
            None,
            Some("link"),
            coordinate_frame,
        ));
    }
    let kind = if rough { "od_rough" } else { "od_finish" };
    let mut pass = JsonMap::new();
    pass.insert("kind".to_string(), Value::String(kind.to_string()));
    pass.insert("doc_mm".to_string(), Value::from(doc));
    pass.insert("count".to_string(), Value::from(count as i64));
    pass.insert("target_dia_mm".to_string(), Value::from(target_dia));
    pass.insert(
        "coordinate_frame".to_string(),
        Value::String(coordinate_frame.to_string()),
    );
    (moves, vec![pass])
}

// py: lathe_cam/toolpath.py::_drill_passes @ 345183d8736c
#[allow(clippy::too_many_arguments)]
pub fn _drill_passes(
    z0: f64,
    z1: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_z: f64,
    drill_dia: f64,
    max_depth_mm: Option<f64>,
    peck_depth_factor: f64,
) -> (Vec<ToolpathMove>, Vec<JsonMap<String, Value>>) {
    let feed = params_f64(params, "feed_mm_rev");
    let rpm = params_f64(params, "spindle_rpm");
    let depth = (z1 - z0).abs();
    let approach_z = z1 + clearance_z;
    // Peck when deeper than ~1×D, or when past the tool's rated depth.
    let mut peck_limit = (drill_dia * peck_depth_factor.max(0.25)).max(5.0);
    if let Some(md) = max_depth_mm.filter(|&v| v > 0.0) {
        peck_limit = peck_limit.min(md);
    }
    let use_peck = depth > peck_limit + 0.05;

    let mut moves = vec![make_move(
        "rapid",
        0.0,
        approach_z,
        None,
        Some(tool_id),
        Some(rpm),
        Some("drill approach"),
        None,
        "contour",
    )];
    if !use_peck {
        moves.push(make_move(
            "linear",
            0.0,
            z0,
            Some(feed),
            Some(tool_id),
            None,
            Some("drill"),
            Some("cutting"),
            "contour",
        ));
        moves.push(make_move(
            "rapid",
            0.0,
            approach_z,
            None,
            Some(tool_id),
            None,
            None,
            None,
            "contour",
        ));
        let mut pass = JsonMap::new();
        pass.insert("kind".to_string(), Value::String("drill".to_string()));
        pass.insert("doc_mm".to_string(), Value::from(drill_dia));
        pass.insert("count".to_string(), Value::from(1_i64));
        pass.insert("depth_mm".to_string(), Value::from(depth));
        return (moves, vec![pass]);
    }

    // Incremental peck with full retract for chip clear (Fanuc G74 alternative as explicit moves).
    let mut remaining = depth;
    let mut peck_count: i64 = 0;
    let mut current_z = z1;
    while remaining > 0.05 {
        let step = peck_limit.min(remaining);
        current_z = if z1 >= z0 {
            current_z - step
        } else {
            current_z + step
        };
        // Clamp to final depth plane
        if (z1 >= z0 && current_z < z0) || (z1 < z0 && current_z > z0) {
            current_z = z0;
        }
        peck_count += 1;
        let comment = format!("drill peck {peck_count}");
        moves.push(make_move(
            "linear",
            0.0,
            current_z,
            Some(feed),
            Some(tool_id),
            None,
            Some(&comment),
            Some("cutting"),
            "contour",
        ));
        moves.push(make_move(
            "rapid",
            0.0,
            approach_z,
            None,
            Some(tool_id),
            None,
            Some("peck retract"),
            None,
            "contour",
        ));
        if (current_z - z0).abs() < 0.05 {
            break;
        }
        remaining = (current_z - z0).abs();
    }
    let mut pass = JsonMap::new();
    pass.insert("kind".to_string(), Value::String("drill_peck".to_string()));
    pass.insert("doc_mm".to_string(), Value::from(drill_dia));
    pass.insert("count".to_string(), Value::from(peck_count));
    pass.insert("depth_mm".to_string(), Value::from(depth));
    pass.insert("peck_mm".to_string(), Value::from(peck_limit));
    (moves, vec![pass])
}

// py: lathe_cam/toolpath.py::_bore_passes @ 9565e1815510
#[allow(clippy::too_many_arguments)]
pub fn _bore_passes(
    id_dia: f64,
    entry_dia: f64,
    z0: f64,
    z1: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_z: f64,
    bar_od_mm: f64,
    entry_clearance_mm: f64,
    max_ld_ratio: f64,
    segment_length_mm: f64,
) -> (Vec<ToolpathMove>, Vec<JsonMap<String, Value>>) {
    let feed = params_f64(params, "feed_mm_rev");
    let mut rpm = params_f64(params, "spindle_rpm");
    let doc = params_f64(params, "doc_mm");
    let depth = (z1 - z0).abs();
    let approach_z = z1 + clearance_z;

    // Approach inside the pre-drilled hole — never invent a smaller "start" than the drill left.
    let tip_clear = entry_clearance_mm.max(0.2);
    let mut start = (entry_dia.min(id_dia) - tip_clear)
        .max(bar_od_mm + 0.2)
        .max(1.0);
    if start >= id_dia {
        start = (id_dia - tip_clear).max(1.0);
    }

    // Radial stock from drill to finish ID (on diameter).
    let stock = (id_dia - entry_dia).max(0.0);
    let diameters: Vec<f64> = if stock < 0.25 {
        // Sized drill — single cleanup / spring pass at finish diameter.
        vec![id_dia]
    } else {
        let n_passes: usize =
            1_usize.max(py_ceil(stock / (2.0 * doc).max(0.1)).unwrap_or(1) as usize);
        let mut ds = Vec::with_capacity(n_passes + 1);
        for i in 1..=n_passes {
            ds.push((entry_dia + stock * (i as f64) / (n_passes as f64)).min(id_dia));
        }
        if *ds.last().unwrap() < id_dia - 0.01 {
            ds.push(id_dia);
        }
        ds
    };

    // Slender bars: break the Z travel into segments with intermediate retracts.
    let ld = depth / bar_od_mm.max(1.0);
    let use_segments = ld > max_ld_ratio && depth > segment_length_mm + 0.05;
    let n_seg: usize = if use_segments {
        rpm = (rpm * 0.85).max(100.0);
        2_usize.max(py_ceil(depth / segment_length_mm.max(5.0)).unwrap_or(2) as usize)
    } else {
        1
    };

    let z_planes: Vec<f64> = if z1 < z0 {
        (1..=n_seg)
            .map(|i| z1 + (z0 - z1) * (i as f64) / (n_seg as f64))
            .collect()
    } else {
        (1..=n_seg)
            .map(|i| z1 - (z1 - z0) * (i as f64) / (n_seg as f64))
            .collect()
    };

    let mut moves = vec![
        make_move(
            "rapid",
            start,
            approach_z,
            None,
            Some(tool_id),
            Some(rpm),
            Some("bore approach"),
            None,
            "contour",
        ),
        make_move(
            "rapid",
            start,
            z1,
            None,
            Some(tool_id),
            None,
            None,
            None,
            "contour",
        ),
    ];
    let last_dia = *diameters.last().unwrap();
    for &dia in &diameters {
        moves.push(make_move(
            "linear",
            dia,
            z1,
            Some(feed),
            Some(tool_id),
            None,
            None,
            None,
            "contour",
        ));
        let mut prev_z = z1;
        for (idx, &z_target) in z_planes.iter().enumerate() {
            let comment = if idx == z_planes.len() - 1 && dia == last_dia {
                "bore".to_string()
            } else {
                format!("bore seg {}", idx + 1)
            };
            moves.push(make_move(
                "linear",
                dia,
                z_target,
                Some(feed),
                Some(tool_id),
                None,
                Some(&comment),
                None,
                "contour",
            ));
            if use_segments && idx < z_planes.len() - 1 {
                moves.push(make_move(
                    "rapid",
                    start,
                    z_target,
                    None,
                    Some(tool_id),
                    None,
                    None,
                    None,
                    "contour",
                ));
                moves.push(make_move(
                    "rapid",
                    start,
                    approach_z,
                    None,
                    Some(tool_id),
                    None,
                    Some("bore retract"),
                    None,
                    "contour",
                ));
                moves.push(make_move(
                    "rapid",
                    start,
                    z_target,
                    None,
                    Some(tool_id),
                    None,
                    None,
                    None,
                    "contour",
                ));
                moves.push(make_move(
                    "linear",
                    dia,
                    z_target,
                    Some(feed),
                    Some(tool_id),
                    None,
                    None,
                    None,
                    "contour",
                ));
            }
            prev_z = z_target;
        }
        moves.push(make_move(
            "rapid",
            start,
            prev_z,
            None,
            Some(tool_id),
            None,
            None,
            None,
            "contour",
        ));
        moves.push(make_move(
            "rapid",
            start,
            approach_z,
            None,
            Some(tool_id),
            None,
            None,
            None,
            "contour",
        ));
        if dia != last_dia {
            moves.push(make_move(
                "rapid",
                start,
                z1,
                None,
                Some(tool_id),
                None,
                None,
                None,
                "contour",
            ));
        }
    }

    let mut pass = JsonMap::new();
    pass.insert("kind".to_string(), Value::String("bore".to_string()));
    pass.insert("doc_mm".to_string(), Value::from(doc));
    pass.insert("count".to_string(), Value::from(diameters.len() as i64));
    pass.insert("target_id_mm".to_string(), Value::from(id_dia));
    pass.insert("entry_dia_mm".to_string(), Value::from(entry_dia));
    pass.insert("segments".to_string(), Value::from(n_seg as i64));
    pass.insert("ld_ratio".to_string(), Value::from(py_round(ld, 2)));
    (moves, vec![pass])
}

// py: lathe_cam/toolpath.py::_drill_entry_dia @ 5a6bf3afa381
pub fn _drill_entry_dia(process_plan: &JsonMap<String, Value>, finished_id: f64) -> f64 {
    if let Some(ops) = process_plan.get("operations").and_then(Value::as_array) {
        for op_val in ops {
            let Some(asm) = op_val
                .as_object()
                .and_then(|o| o.get("assembly"))
                .and_then(Value::as_object)
            else {
                continue;
            };
            if asm.get("role").and_then(Value::as_str) == Some("drill") {
                if let Some(dd) = asm.get("drill_dia_mm").and_then(Value::as_f64) {
                    return dd.min(finished_id);
                }
            }
        }
    }
    finished_id
}

// py: lathe_cam/toolpath.py::_opt_float @ c20a70d20716
pub fn _opt_float(value: Option<&Value>) -> ScResult<Option<f64>> {
    match value {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) if s.is_empty() => Ok(None),
        Some(v) => Ok(Some(val_f64(Some(v))?)),
    }
}

// py: lathe_cam/toolpath.py::_groove_passes @ 8f27ef53266e
#[allow(clippy::too_many_arguments)]
pub fn _groove_passes(
    od: f64,
    target_dia: f64,
    z0: f64,
    z1: f64,
    params: &JsonMap<String, Value>,
    tool_id: &str,
    clearance_x: f64,
    partoff: bool,
    insert_width_mm: f64,
    overlap_fraction: f64,
    peck_retract_mm: f64,
    full_retract_every_n: i64,
    max_doc_mm: Option<f64>,
) -> (Vec<ToolpathMove>, Vec<JsonMap<String, Value>>) {
    let feed = params_f64(params, "feed_mm_rev");
    let rpm = params_f64(params, "spindle_rpm");
    let mut doc = params_f64(params, "doc_mm");
    if let Some(md) = max_doc_mm.filter(|&v| v > 0.0) {
        doc = doc.min(md);
    }
    let clear_x = od + 2.0 * clearance_x;
    let stations = if partoff {
        vec![z0]
    } else {
        _axial_groove_stations(z0, z1, insert_width_mm, overlap_fraction)
    };
    let radial_depth = ((od - target_dia) / 2.0).max(0.0);
    let depth_passes: usize = if !partoff {
        1_usize.max(py_ceil(radial_depth / doc.max(0.05)).unwrap_or(1) as usize)
    } else {
        1
    };
    let peck_lift_dia = (2.0 * peck_retract_mm).max(0.4);

    let mut moves = vec![make_move(
        "rapid",
        clear_x,
        stations[0],
        None,
        Some(tool_id),
        Some(rpm),
        Some("groove approach"),
        None,
        "contour",
    )];
    let mut plunge_count: i64 = 0;
    let mut peck_retract_count: i64 = 0;
    let mut full_retract_count: i64 = 0;

    for (station_index, &z) in stations.iter().enumerate() {
        if station_index > 0 {
            // Clear of remaining OD before axial repositioning.
            moves.push(make_move(
                "rapid",
                clear_x,
                z,
                None,
                Some(tool_id),
                None,
                Some("groove station advance"),
                None,
                "contour",
            ));
        } else if (z - stations[0]).abs() > 1e-9 {
            moves.push(make_move(
                "rapid",
                clear_x,
                z,
                None,
                Some(tool_id),
                None,
                None,
                None,
                "contour",
            ));
        }
        let mut current = od;
        for peck_index in 0..depth_passes {
            if partoff {
                current = target_dia;
            } else {
                current = target_dia.max(current - 2.0 * doc);
            }
            let comment = if partoff { "partoff" } else { "groove plunge" };
            moves.push(make_move(
                "linear",
                current,
                z,
                Some(feed),
                Some(tool_id),
                None,
                Some(comment),
                None,
                "contour",
            ));
            plunge_count += 1;
            if partoff {
                moves.push(make_move(
                    "rapid",
                    clear_x,
                    z,
                    None,
                    Some(tool_id),
                    None,
                    None,
                    None,
                    "contour",
                ));
                full_retract_count += 1;
                break;
            }
            let is_last_peck = peck_index >= depth_passes - 1;
            let force_full = full_retract_every_n > 0
                && ((peck_index as i64) + 1) % full_retract_every_n == 0
                && !is_last_peck;
            if is_last_peck {
                moves.push(make_move(
                    "rapid",
                    clear_x,
                    z,
                    None,
                    Some(tool_id),
                    None,
                    Some("groove station retract"),
                    None,
                    "contour",
                ));
                full_retract_count += 1;
            } else if force_full {
                moves.push(make_move(
                    "rapid",
                    clear_x,
                    z,
                    None,
                    Some(tool_id),
                    None,
                    Some("groove chip-clear retract"),
                    None,
                    "contour",
                ));
                full_retract_count += 1;
            } else {
                let peck_x = clear_x.min(current + peck_lift_dia);
                moves.push(make_move(
                    "rapid",
                    peck_x,
                    z,
                    None,
                    Some(tool_id),
                    None,
                    Some("groove peck retract"),
                    None,
                    "contour",
                ));
                peck_retract_count += 1;
            }
        }
    }

    let mut pass = JsonMap::new();
    pass.insert(
        "kind".to_string(),
        Value::String(if partoff { "partoff" } else { "groove" }.to_string()),
    );
    pass.insert("doc_mm".to_string(), Value::from(doc));
    pass.insert("count".to_string(), Value::from(plunge_count));
    pass.insert("stations".to_string(), Value::from(stations.len() as i64));
    pass.insert(
        "station_z_mm".to_string(),
        Value::Array(stations.into_iter().map(Value::from).collect()),
    );
    pass.insert(
        "axial_overlap_fraction".to_string(),
        Value::from(overlap_fraction),
    );
    pass.insert("peck_retract_mm".to_string(), Value::from(peck_retract_mm));
    pass.insert(
        "peck_retract_count".to_string(),
        Value::from(peck_retract_count),
    );
    pass.insert(
        "full_retract_count".to_string(),
        Value::from(full_retract_count),
    );
    pass.insert("target_dia_mm".to_string(), Value::from(target_dia));
    pass.insert("z0_mm".to_string(), Value::from(z0.min(z1)));
    pass.insert("z1_mm".to_string(), Value::from(z0.max(z1)));
    (moves, vec![pass])
}

// py: lathe_cam/toolpath.py::_axial_groove_stations @ 89de59143660
pub fn _axial_groove_stations(
    z0: f64,
    z1: f64,
    insert_width_mm: f64,
    overlap_fraction: f64,
) -> Vec<f64> {
    // Distribute axial plunge centers for full recess coverage without near-duplicates.
    let (lo, hi) = if z0 <= z1 { (z0, z1) } else { (z1, z0) };
    let width = hi - lo;
    let tip = insert_width_mm.max(0.5);
    if width <= tip + 1e-6 {
        return vec![py_round((lo + hi) / 2.0, 4)];
    }
    let first = lo + tip / 2.0;
    let last = hi - tip / 2.0;
    let span = last - first;
    if span <= 1e-6 {
        return vec![py_round((lo + hi) / 2.0, 4)];
    }
    let overlap = overlap_fraction.clamp(0.05, 0.40);
    let pitch = tip * (1.0 - overlap);
    let n_gaps: usize = 1_usize.max(py_ceil(span / pitch.max(1e-6) - 1e-12).unwrap_or(1) as usize);
    let stations: Vec<f64> = (0..=n_gaps)
        .map(|i| py_round(first + (i as f64) * span / (n_gaps as f64), 4))
        .collect();
    // Drop residual near-duplicates while preserving wall-covering ends.
    let mut cleaned: Vec<f64> = vec![stations[0]];
    let min_spacing = (0.05_f64).max(tip * 0.05);
    for &z in &stations[1..stations.len() - 1] {
        if (z - *cleaned.last().unwrap()).abs() >= min_spacing {
            cleaned.push(z);
        }
    }
    let last_st = *stations.last().unwrap();
    if (last_st - *cleaned.last().unwrap()).abs() < min_spacing && cleaned.len() > 1 {
        let len = cleaned.len();
        cleaned[len - 1] = last_st;
    } else {
        cleaned.push(last_st);
    }
    cleaned
}

// py: lathe_cam/toolpath.py::_collapse_collinear_xz @ 00f6a6f93d6f
pub fn _collapse_collinear_xz(points: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    // Remove duplicate and intermediate collinear axis-aligned profile points.
    if points.is_empty() {
        return Vec::new();
    }
    let mut cleaned: Vec<JsonMap<String, Value>> = Vec::new();
    for point in points {
        let x = py_round(point["x_mm"].as_f64().unwrap(), 4);
        let z = py_round(point["z_mm"].as_f64().unwrap(), 4);
        if let Some(last) = cleaned.last() {
            if (last["x_mm"].as_f64().unwrap() - x).abs() < 1e-6
                && (last["z_mm"].as_f64().unwrap() - z).abs() < 1e-6
            {
                continue;
            }
        }
        let mut pt = JsonMap::new();
        pt.insert("x_mm".to_string(), Value::from(x));
        pt.insert("z_mm".to_string(), Value::from(z));
        cleaned.push(pt);
    }
    if cleaned.len() < 3 {
        return cleaned;
    }
    let mut out: Vec<JsonMap<String, Value>> = vec![cleaned[0].clone()];
    for pair in cleaned[1..].windows(2) {
        let mid = &pair[0];
        let nxt = &pair[1];
        let prev = out.last().unwrap();
        let (px, pz) = (
            prev["x_mm"].as_f64().unwrap(),
            prev["z_mm"].as_f64().unwrap(),
        );
        let (mx, mz) = (mid["x_mm"].as_f64().unwrap(), mid["z_mm"].as_f64().unwrap());
        let (nx, nz) = (nxt["x_mm"].as_f64().unwrap(), nxt["z_mm"].as_f64().unwrap());
        let same_x = (px - mx).abs() < 1e-6 && (mx - nx).abs() < 1e-6;
        let same_z = (pz - mz).abs() < 1e-6 && (mz - nz).abs() < 1e-6;
        let forward = (mx - px) * (nx - mx) + (mz - pz) * (nz - mz) > 0.0;
        if (same_x || same_z) && forward {
            continue;
        }
        out.push(mid.clone());
    }
    out.push(cleaned[cleaned.len() - 1].clone());
    out
}

// py: lathe_cam/toolpath.py::_optimize_toolpath_moves @ b08ddd276a61
pub fn _optimize_toolpath_moves(moves: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    // Drop no-motion duplicates and merge axis-aligned collinear feed/rapids within an op.
    if moves.is_empty() {
        return Vec::new();
    }
    let mut optimized: Vec<JsonMap<String, Value>> = Vec::new();
    for move_item in moves {
        let cur = move_item.clone();
        if let Some(last) = optimized.last_mut() {
            if _same_xz(last, &cur) && _mergeable_modal(last, &cur) {
                let cur_comment_truthy = cur
                    .get("comment")
                    .and_then(Value::as_str)
                    .is_some_and(|s| !s.is_empty());
                let last_comment_empty = last
                    .get("comment")
                    .and_then(Value::as_str)
                    .is_none_or(str::is_empty);
                if cur_comment_truthy && last_comment_empty {
                    last.insert("comment".to_string(), cur["comment"].clone());
                }
                if cur.get("spindle_rpm").is_some_and(|v| !v.is_null())
                    && last.get("spindle_rpm").is_none_or(Value::is_null)
                {
                    last.insert("spindle_rpm".to_string(), cur["spindle_rpm"].clone());
                }
                continue;
            }
        }
        if optimized.len() >= 2
            && _can_extend_collinear(
                &optimized[optimized.len() - 2],
                &optimized[optimized.len() - 1],
                &cur,
            )
        {
            let mut kept = optimized[optimized.len() - 1].clone();
            kept.insert("x_mm".to_string(), cur["x_mm"].clone());
            kept.insert("z_mm".to_string(), cur["z_mm"].clone());
            if cur
                .get("comment")
                .and_then(Value::as_str)
                .is_some_and(|s| s.contains("contour"))
                && kept
                    .get("comment")
                    .and_then(Value::as_str)
                    .is_none_or(str::is_empty)
            {
                kept.insert("comment".to_string(), cur["comment"].clone());
            }
            for key in [
                "compensated_profile",
                "contour_profile",
                "apply_stock_sweep",
            ] {
                if cur.contains_key(key) && !kept.contains_key(key) {
                    kept.insert(key.to_string(), cur[key].clone());
                }
            }
            let last_idx = optimized.len() - 1;
            optimized[last_idx] = kept;
            continue;
        }
        optimized.push(cur);
    }
    optimized
}

// py: lathe_cam/toolpath.py::_same_xz @ dd690238c79b
pub fn _same_xz(a: &JsonMap<String, Value>, b: &JsonMap<String, Value>) -> bool {
    let (Ok(ax), Ok(az), Ok(bx), Ok(bz)) = (
        val_f64(a.get("x_mm")),
        val_f64(a.get("z_mm")),
        val_f64(b.get("x_mm")),
        val_f64(b.get("z_mm")),
    ) else {
        return false;
    };
    (ax - bx).abs() < 1e-6 && (az - bz).abs() < 1e-6
}

// py: lathe_cam/toolpath.py::_mergeable_modal @ 9133487b1098
pub fn _mergeable_modal(a: &JsonMap<String, Value>, b: &JsonMap<String, Value>) -> bool {
    let a_type = a.get("move_type").and_then(Value::as_str);
    if !matches!(a_type, Some("rapid" | "linear")) {
        return false;
    }
    if a.get("move_type") != b.get("move_type") {
        return false;
    }
    if a.get("op_id") != b.get("op_id") {
        return false;
    }
    if a.get("tool_id") != b.get("tool_id") {
        return false;
    }
    let partoff_truthy = |m: &JsonMap<String, Value>| match m.get("partoff_separation") {
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|v| v != 0.0),
        _ => false,
    };
    if partoff_truthy(a) || partoff_truthy(b) {
        return false;
    }
    // Phase and tool-reference evidence are execution semantics. In particular,
    // merging a finish cut into its entry feed hides the cut from verification.
    let ignored = ["x_mm", "z_mm", "comment"];
    let a_count = a.keys().filter(|k| !ignored.contains(&k.as_str())).count();
    let b_count = b.keys().filter(|k| !ignored.contains(&k.as_str())).count();
    if a_count != b_count {
        return false;
    }
    a.iter()
        .filter(|(k, _)| !ignored.contains(&k.as_str()))
        .all(|(k, v)| b.get(k) == Some(v))
}

// py: lathe_cam/toolpath.py::_axis_direction @ a8faa87134a9
pub fn _axis_direction(
    a: &JsonMap<String, Value>,
    b: &JsonMap<String, Value>,
) -> Option<&'static str> {
    let (Ok(ax), Ok(az), Ok(bx), Ok(bz)) = (
        val_f64(a.get("x_mm")),
        val_f64(a.get("z_mm")),
        val_f64(b.get("x_mm")),
        val_f64(b.get("z_mm")),
    ) else {
        return None;
    };
    let same_x = (ax - bx).abs() < 1e-6 && (az - bz).abs() > 1e-6;
    let same_z = (az - bz).abs() < 1e-6 && (ax - bx).abs() > 1e-6;
    if same_x {
        return Some("z");
    }
    if same_z {
        return Some("x");
    }
    None
}

// py: lathe_cam/toolpath.py::_can_extend_collinear @ fa805408a8fb
pub fn _can_extend_collinear(
    prev: &JsonMap<String, Value>,
    cur: &JsonMap<String, Value>,
    nxt: &JsonMap<String, Value>,
) -> bool {
    // Extend cur→nxt only when prev→cur and cur→nxt share the same axis-aligned direction.
    if !_mergeable_modal(cur, nxt) {
        return false;
    }
    let mtype = cur.get("move_type").and_then(Value::as_str);
    if !matches!(mtype, Some("rapid" | "linear")) {
        return false;
    }
    if mtype == Some("linear") {
        let fa = cur.get("feed_mm_rev").and_then(Value::as_f64);
        let fb = nxt.get("feed_mm_rev").and_then(Value::as_f64);
        match (fa, fb) {
            (Some(a), Some(b)) if (a - b).abs() <= 1e-9 => {}
            _ => return false,
        }
    }
    let d1 = _axis_direction(prev, cur);
    let d2 = _axis_direction(cur, nxt);
    let Some(dir) = d1.filter(|&d| Some(d) == d2) else {
        return false;
    };
    let axis = if dir == "x" { "x_mm" } else { "z_mm" };
    let (Ok(pv), Ok(cv), Ok(nv)) = (
        val_f64(prev.get(axis)),
        val_f64(cur.get(axis)),
        val_f64(nxt.get(axis)),
    ) else {
        return false;
    };
    (cv - pv) * (nv - cv) > 0.0
}

// py: lathe_cam/toolpath.py::compute_path_metrics @ a63ed017a92e
pub fn compute_path_metrics(
    moves: &[JsonMap<String, Value>],
    rapid_mm_min: f64,
) -> JsonMap<String, Value> {
    // Estimate cutting/air travel and time from IR moves (teaching estimate only).
    let mut cutting_mm = 0.0_f64;
    let mut air_mm = 0.0_f64;
    let mut time_min = 0.0_f64;
    let mut prev: Option<(f64, f64)> = None;
    let mut feed = 0.0_f64;
    let mut rpm = 0.0_f64;

    for move_item in moves {
        if let Some(f) = move_item.get("feed_mm_rev").and_then(Value::as_f64) {
            feed = f;
        }
        if let Some(r) = move_item.get("spindle_rpm").and_then(Value::as_f64) {
            rpm = r;
        }
        let mtype = move_item
            .get("move_type")
            .and_then(Value::as_str)
            .unwrap_or("");
        if matches!(mtype, "g71" | "g70") {
            // Cycle body is expanded in replay; count approach/retract endpoints only.
            continue;
        }
        let (Ok(x), Ok(z)) = (
            val_f64(move_item.get("x_mm")),
            val_f64(move_item.get("z_mm")),
        ) else {
            continue;
        };
        let Some((prev_x, prev_z)) = prev else {
            prev = Some((x, z));
            continue;
        };
        // Diameter-mode X → radius for Cartesian length.
        let dx = (x - prev_x) / 2.0;
        let dz = z - prev_z;
        let dist = sc_py::py_hypot(dx, dz);
        if mtype == "rapid" {
            air_mm += dist;
            time_min += dist / rapid_mm_min.max(1.0);
        } else if matches!(mtype, "linear" | "arc_cw" | "arc_ccw") {
            cutting_mm += dist;
            let feed_mm_min = if feed > 0.0 && rpm > 0.0 {
                feed * rpm
            } else {
                0.0
            };
            if feed_mm_min > 1e-6 {
                time_min += dist / feed_mm_min;
            }
        }
        prev = Some((x, z));
    }

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("lathe-path-metrics/v1".to_string()),
    );
    out.insert("move_count".to_string(), Value::from(moves.len() as i64));
    out.insert(
        "cutting_distance_mm".to_string(),
        Value::from(py_round(cutting_mm, 3)),
    );
    out.insert(
        "air_travel_mm".to_string(),
        Value::from(py_round(air_mm, 3)),
    );
    out.insert(
        "estimated_time_min".to_string(),
        Value::from(py_round(time_min, 3)),
    );
    out.insert(
        "rapid_feed_mm_min_assumption".to_string(),
        Value::from(rapid_mm_min),
    );
    out.insert(
        "note".to_string(),
        Value::String(
            "Timing uses programmed feed\u{00d7}rpm for cuts and an assumed rapid rate; G71/G70 cycle internals and turret parks are excluded; arcs use chord lengths."
                .to_string(),
        ),
    );
    out
}
