//! Part 4 of `lathe_cam/v1_engine.py`: face-groove holder quality, chuck/jaw fixtures and
//! stick-out, fast travel & collision blockers, fast 2D view, tailstock result, cycle-time
//! guard, tolerance mapping, second-setup split/work/stock/execution, corner residuals,
//! setup verification entries, and final feature faces.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;

use d2cnc_classifier::manufacturing::detect_manufacturing_features;
use d2cnc_classifier::models::StepGeometry;
use sc_np::linalg::inv as linalg_inv;
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf};
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform;
use sc_occ::BRepTools::breptools;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_json_dumps, py_round, py_sha256_hex, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::axial_holes::_run_features;
use crate::cam_resources::{ManufacturingResources, MotionStream, ToolContract};
use crate::chuck_jaws::{clearance_need, setup_fixtures, sizes as chuck_jaw_sizes};
use crate::cutting_data::removal_rate_check;
use crate::face_recess::shank_place;
use crate::fast_check::FastCheckError;
use crate::feature_tolerances::{ToleranceState, MEASUREMENT_STOP_S};
use crate::machine_kinematics::validate_turning_motion;
use crate::material_regions::SectionModel;
use crate::meridian_replay::{register, revolved_volume, section_of};
use crate::part_grooves as pg;
use crate::procurable_tools::tool_rows;
use crate::production_threads::carried_thread_zones;
use crate::result_v1::{empty_result, result_issue};
use crate::sawn_blank as sb;
use crate::second_setup as ss;
use crate::section_boolean::Edge;
use crate::tailstock as ts;
use crate::thread_cycle::machine_spindle_max_rpm;
use crate::tool_availability::resolver;
use crate::uploaded_turning::recognize_uploaded_part;
use crate::view2d::{append_setup, view_file, View2D, FILE_NAME as VIEW2D_FILE_NAME};
use crate::work_dir::area;

use super::part_01::{_block, _canonical_geometry};
use super::part_03::{_tool_source_summary, extract_planned_motions, PlannedMotion};
use super::part_05::_merge_second_setup;
use super::part_06::_run;
use super::{
    btreemap_to_indexmap, fmt_g, points_zr_of, push_json_array_item, val_f64, RunOptions,
    RunSideState, SecondSetupInput, SecondSetupWork, SplitState, V1Cache, V1ControlError,
    ENGINE_VERSION,
};

pub const COLLISION_OBJECTS: &[(&str, &str)] = &[
    ("jaws", "chuck jaws"),
    ("chuck", "chuck body"),
    ("tailstock", "tailstock live centre"),
    ("stock", "stock"),
    ("part", "finished part"),
    ("fixture", "fixture"),
];

pub const COLLISION_REASONS: &[(&str, &str)] = &[
    ("jaws", "collision_tool_jaws"),
    ("chuck", "collision_tool_chuck"),
    ("tailstock", "tailstock_collision"),
    ("part", "collision_tool_part"),
    ("fixture", "collision_tool_fixture"),
];

pub const HOLDING_REASONS: &[(&str, &str)] = &[
    ("second_setup_no_grip_surface", "no free grip length"),
    (
        "second_setup_grip_diameter_out_of_range",
        "no soft jaw range",
    ),
    ("second_setup_grip_too_short", "too short"),
    ("second_setup_grip_on_thread", "a thread"),
    ("second_setup_no_soft_jaws", "no soft jaws"),
    (
        "second_setup_no_mandrel_data",
        "an expanding mandrel, no mandrel in the machine data",
    ),
];

pub const SETUP_CHECKS: &[&str] = &[
    "stock_vs_step",
    "collisions",
    "travel_limits",
    "spindle_limits",
    "independent_nc_replay",
];

pub const SETUP_2_SCOPE: &str = "setup_2_finished_part_in_setup_2_holding";

// py: lathe_cam/v1_engine.py::_face_holder_quality @ 10cb01d9195a
pub fn _face_holder_quality(
    result: &mut JsonMap<String, Value>,
    planned: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
) -> ScResult<()> {
    let mut rows: Option<IndexMap<String, JsonMap<String, Value>>> = None;
    let mut assumed = JsonMap::new();
    let selected = planned
        .get("selected_tools")
        .and_then(|v| v.as_array())
        .map(|a| a.as_slice())
        .unwrap_or(&[]);
    let empty = JsonMap::new();
    for item_val in selected {
        let Some(item) = item_val.as_object() else {
            continue;
        };
        if item.get("role").and_then(|v| v.as_str()) != Some("groove_face") {
            continue;
        }
        if rows.is_none() {
            let map: IndexMap<String, JsonMap<String, Value>> = tool_rows(machine)?
                .into_iter()
                .filter_map(|r| Some((r.get("assembly_id")?.as_str()?.to_string(), r)))
                .collect();
            rows = Some(map);
        }
        let aid = item
            .get("assembly_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let row = item
            .get("procurement")
            .and_then(|v| v.as_object())
            .or_else(|| rows.as_ref().and_then(|m| m.get(aid)))
            .unwrap_or(&empty);
        let (_, _, values) = shank_place(row, None);
        if !values.is_empty() {
            let mut m = JsonMap::new();
            for (k, v) in values {
                m.insert(k, Value::from(v));
            }
            assumed.insert(aid.to_string(), Value::Object(m));
        }
    }
    if !assumed.is_empty() {
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            dq.insert(
                "face_groove_holder".to_string(),
                serde_json::json!({"basis": "assumed", "assumed": assumed}),
            );
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_jaw_fixtures @ c6a44fd119db
pub fn _jaw_fixtures(
    result: &mut JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    stock_spec: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let setup = result
        .get("setups")
        .and_then(|v| v.as_array())
        .and_then(|a| a.last())
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let holding = setup.get("workholding").and_then(|v| v.as_object());
    if holding.is_none() || stock_spec.get("z_min_mm").is_none_or(|v| v.is_null()) {
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            dq.insert(
                "chuck_jaw_geometry".to_string(),
                serde_json::json!({"basis": "unavailable", "reason": "no workholding row"}),
            );
        }
        return None;
    }
    let holding_map = holding.unwrap();
    let is_id_grip = holding_map.get("grip_surface").and_then(|v| v.as_str())
        == Some("finished_bore")
        || holding_map.get("grip_mode").and_then(|v| v.as_str()) == Some("id");
    let (sections_opt, assumed_res, face_opt) = if is_id_grip {
        _id_jaw_fixtures(request, machine, holding_map, stock_spec)
    } else {
        setup_fixtures(request, machine, holding_map, stock_spec)
    };
    let Some(sections) = sections_opt else {
        let reason = match assumed_res {
            Err(r) => r,
            Ok(_) => "unavailable".to_string(),
        };
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            dq.insert(
                "chuck_jaw_geometry".to_string(),
                serde_json::json!({"basis": "unavailable", "reason": reason}),
            );
        }
        return None;
    };
    let assumed = assumed_res.unwrap_or_default();
    let basis = if assumed.is_empty() {
        "machine_data"
    } else {
        "assumed"
    };
    if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
        dq.insert(
            "chuck_jaw_geometry".to_string(),
            serde_json::json!({"basis": basis, "assumed": assumed}),
        );
    }
    let mut out = JsonMap::new();
    out.insert(
        "sections".to_string(),
        Value::Array(sections.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "jaw_face_z_mm".to_string(),
        face_opt.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "setup_id".to_string(),
        setup.get("setup_id").cloned().unwrap_or(Value::Null),
    );
    Some(out)
}

/// Construct true physical (Z, R) half-sections for internal 3-jaw soft-jaw gripping (`finished_bore`):
/// a turned spigot (`r = 0..bore_r`, `z = z_min..z_min+grip`) expanding inside the finished bore,
/// backed by the jaw base behind the part's seated face (`z = chuck..z_min`) and the chuck body.
fn _id_jaw_fixtures(
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    workholding: &JsonMap<String, Value>,
    stock_spec: &JsonMap<String, Value>,
) -> (
    Option<Vec<JsonMap<String, Value>>>,
    Result<Vec<String>, String>,
    Option<f64>,
) {
    let attempt = (|| -> ScResult<(Vec<JsonMap<String, Value>>, Vec<String>, f64)> {
        let (size, assumed) = chuck_jaw_sizes(request, machine, workholding)?;
        let grip = val_f64(workholding.get("grip_length_mm"))
            .ok_or_else(|| ScError::KeyError("grip_length_mm".to_string()))?;
        let dia = val_f64(workholding.get("grip_diameter_mm"))
            .ok_or_else(|| ScError::KeyError("grip_diameter_mm".to_string()))?;
        let z_min = val_f64(stock_spec.get("z_min_mm"))
            .ok_or_else(|| ScError::KeyError("z_min_mm".to_string()))?;
        let jaw_height = *size
            .get("jaw_height_mm")
            .ok_or_else(|| ScError::KeyError("jaw_height_mm".to_string()))?;
        let jaw_length = *size
            .get("jaw_length_mm")
            .ok_or_else(|| ScError::KeyError("jaw_length_mm".to_string()))?;
        let chuck_dia = *size
            .get("chuck_diameter_mm")
            .ok_or_else(|| ScError::KeyError("chuck_diameter_mm".to_string()))?;
        let body_len = *size
            .get("chuck_body_length_mm")
            .ok_or_else(|| ScError::KeyError("chuck_body_length_mm".to_string()))?;

        let bore_r = dia / 2.0;
        let spigot_end = z_min + grip;
        let back_thickness = (jaw_height - grip).max(10.0);
        let chuck = z_min - back_thickness;
        let outer = bore_r + jaw_length;
        let jaw_pts = vec![
            (chuck, 0.0),
            (spigot_end, 0.0),
            (spigot_end, bore_r),
            (z_min, bore_r),
            (z_min, outer),
            (chuck, outer),
        ];
        let rc = chuck_dia / 2.0;
        let body_pts = vec![
            (chuck - body_len, 0.0),
            (chuck, 0.0),
            (chuck, rc),
            (chuck - body_len, rc),
        ];
        let to_val = |pts: Vec<(f64, f64)>| -> Value {
            Value::Array(
                pts.into_iter()
                    .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                    .collect(),
            )
        };
        let mut jaw_row = JsonMap::new();
        jaw_row.insert("object".to_string(), Value::String("jaws".to_string()));
        jaw_row.insert("section_zr_mm".to_string(), to_val(jaw_pts));
        jaw_row.insert("jaw_face_z_mm".to_string(), Value::from(z_min));

        let mut chuck_row = JsonMap::new();
        chuck_row.insert("object".to_string(), Value::String("chuck".to_string()));
        chuck_row.insert("section_zr_mm".to_string(), to_val(body_pts));
        chuck_row.insert("chuck_face_z_mm".to_string(), Value::from(chuck));

        Ok((vec![jaw_row, chuck_row], assumed, z_min))
    })();
    match attempt {
        Ok((found, assumed, face_z)) => (Some(found), Ok(assumed), Some(face_z)),
        Err(exc) => (None, Err(exc.message().to_string()), None),
    }
}

// py: lathe_cam/v1_engine.py::_jaw_stick_out @ b4a549b034fd
pub fn _jaw_stick_out(
    result: &mut JsonMap<String, Value>,
    common_request: &mut JsonMap<String, Value>,
    planned_run: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
) -> ScResult<f64> {
    let holding = result
        .get("setups")
        .and_then(|v| v.as_array())
        .and_then(|a| a.last())
        .and_then(|v| v.as_object())
        .and_then(|s| s.get("workholding"))
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let stock = common_request
        .get("stock")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let (sections_opt, _assumed, face_opt) = setup_fixtures(request, machine, &holding, &stock);
    let motions = extract_planned_motions(planned_run);
    let has_issues = planned_run
        .get("issues")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    if sections_opt.is_none() || has_issues || motions.is_empty() {
        return Ok(0.0);
    }
    let Some(face) = face_opt else {
        return Ok(0.0);
    };
    let res_val = planned_run
        .get("manufacturing_job")
        .and_then(|v| v.as_object())
        .and_then(|j| j.get("resources"))
        .ok_or_else(|| ScError::ValueError("manufacturing_job.resources missing".to_string()))?;
    let resources = ManufacturingResources::from_dict(res_val)?;
    let tools: IndexMap<String, ToolContract> = resources
        .tools
        .into_iter()
        .map(|t| (t.tool_id.clone(), t))
        .collect();
    let streams: Vec<MotionStream> = motions.into_iter().map(|m| m.stream).collect();
    let grip_d = val_f64(holding.get("grip_diameter_mm")).unwrap_or(0.0);
    let mut need = match clearance_need(&streams, &tools, face, grip_d / 2.0, 2.0) {
        Ok(n) => n,
        Err(FastCheckError::Unsupported(_) | FastCheckError::Blocked(_)) => return Ok(0.0),
        Err(FastCheckError::Sc(e)) => return Err(e),
    };
    if need <= 1e-6 {
        return Ok(0.0);
    }
    need = (need * 10.0 - 1e-9).ceil() / 10.0;
    let longest = val_f64(
        machine
            .get("envelope")
            .and_then(|v| v.as_object())
            .and_then(|e| e.get("max_turning_length_mm")),
    );
    let cur_len = val_f64(
        result
            .get("stock")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("length_mm")),
    )
    .unwrap_or(0.0);
    if longest.is_some_and(|l| cur_len + need > l) {
        return Ok(0.0);
    }
    if let Some(Value::Object(st)) = common_request.get_mut("stock") {
        let z_min = val_f64(st.get("z_min_mm")).unwrap_or(0.0);
        st.insert("z_min_mm".to_string(), Value::from(z_min - need));
    }
    if let Some(Value::Object(rs)) = result.get_mut("stock") {
        let jc = val_f64(rs.get("jaw_clearance_mm")).unwrap_or(0.0);
        rs.insert(
            "length_mm".to_string(),
            Value::from(py_round(cur_len + need, 6)),
        );
        rs.insert(
            "jaw_clearance_mm".to_string(),
            Value::from(py_round(jc + need, 6)),
        );
    }
    if let Some(Value::Array(setups)) = result.get_mut("setups") {
        if let Some(Value::Object(last)) = setups.last_mut() {
            if let Some(Value::Object(wh)) = last.get_mut("workholding") {
                let so = val_f64(wh.get("stick_out_mm")).unwrap_or(0.0);
                wh.insert(
                    "stick_out_mm".to_string(),
                    Value::from(py_round(so + need, 6)),
                );
            }
        }
    }
    Ok(need)
}

// py: lathe_cam/v1_engine.py::_jaw_stick_out_changes_tailstock @ 6e50a539d2ee
pub fn _jaw_stick_out_changes_tailstock(
    result: &mut JsonMap<String, Value>,
    tail: &mut JsonMap<String, Value>,
    jaw_clearance: f64,
) -> ScResult<bool> {
    let added = val_f64(
        result
            .get("stock")
            .and_then(|v| v.as_object())
            .and_then(|s| s.get("jaw_clearance_mm")),
    )
    .unwrap_or(0.0);
    if added <= jaw_clearance + 1e-9 || !tail.contains_key("limits") {
        return Ok(false);
    }
    let slend_feats: Vec<JsonMap<String, Value>> = tail
        .get("slenderness_features")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let Some(res_stock) = result.get("stock").and_then(|v| v.as_object()) else {
        return Ok(false);
    };
    let Some(measured) = ts::slenderness(&slend_feats, res_stock)? else {
        return Ok(false);
    };
    let limits = tail
        .get("limits")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let decision = ts::decide(&measured, &limits, &[])?;
    let dec_use = decision
        .get("use")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let tail_use = tail.get("use").and_then(|v| v.as_bool()).unwrap_or(false);
    let has_blk = decision.get("blocker").is_some_and(|v| !v.is_null());
    if dec_use != tail_use || has_blk {
        return Ok(jaw_clearance == 0.0);
    }
    let reason = decision
        .get("reason")
        .cloned()
        .unwrap_or_else(|| Value::Object(JsonMap::new()));
    tail.insert("measured".to_string(), Value::Object(measured));
    tail.insert("reason".to_string(), reason.clone());
    if tail_use {
        if let Some(Value::Array(setups)) = result.get_mut("setups") {
            if let Some(Value::Object(s0)) = setups.first_mut() {
                s0.insert("tailstock_reason".to_string(), reason);
            }
        }
    }
    Ok(false)
}

// py: lathe_cam/v1_engine.py::_jaw_reason @ d590a7f20540
pub fn _jaw_reason(result: &JsonMap<String, Value>) -> String {
    result
        .get("data_quality")
        .and_then(|v| v.as_object())
        .and_then(|dq| dq.get("chuck_jaw_geometry"))
        .and_then(|v| v.as_object())
        .and_then(|cjg| cjg.get("reason"))
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("no jaw data")
        .to_string()
}

// py: lathe_cam/v1_engine.py::_fast_travel @ b084f58b5d9c
pub fn _fast_travel(
    motions: &[PlannedMotion],
    resources: &ManufacturingResources,
    common_request: &JsonMap<String, Value>,
    tools: &IndexMap<String, ToolContract>,
) -> Option<(usize, String)> {
    let spindle = common_request
        .get("spindle_frame")
        .and_then(|v| v.as_object());
    let Some(ref mc) = resources.machine else {
        return None;
    };
    for motion in motions {
        if let Err(exc) = validate_turning_motion(mc, &motion.stream, spindle, None, Some(tools)) {
            return Some((
                motion.task_index,
                format!(
                    "A planned move exceeds the machine travel: {}",
                    exc.message()
                ),
            ));
        }
    }
    None
}

// py: lathe_cam/v1_engine.py::_tool_role @ 46e7f7ec65b6
pub fn _tool_role(
    task: &JsonMap<String, Value>,
    tools: &IndexMap<String, ToolContract>,
) -> Option<String> {
    let tid = task.get("tool_id").and_then(|v| v.as_str())?;
    tools.get(tid).and_then(|t| t.role.clone())
}

// py: lathe_cam/v1_engine.py::_collision_block @ 67c76e9dcc02
pub fn _collision_block(
    result: &mut JsonMap<String, Value>,
    out: &JsonMap<String, Value>,
    index: Option<usize>,
    common_request: &JsonMap<String, Value>,
    tools: &IndexMap<String, ToolContract>,
    jaws: Option<&JsonMap<String, Value>>,
) -> ScResult<()> {
    let obstacle = out.get("object").and_then(|v| v.as_str());
    let element = out.get("element").and_then(|v| v.as_str());
    let check_str = out.get("check").and_then(|v| v.as_str()).unwrap_or("");
    let reason = if obstacle == Some("stock") {
        if check_str.starts_with("rapid") {
            "collision_rapid_stock"
        } else if element == Some("holder") {
            "collision_holder_stock"
        } else {
            "collision_tool_stock"
        }
    } else {
        obstacle
            .and_then(|o| {
                COLLISION_REASONS
                    .iter()
                    .find(|(k, _)| *k == o)
                    .map(|(_, v)| *v)
            })
            .unwrap_or("collision")
    };
    let mut values = JsonMap::new();
    let place = out
        .get("place_zr_mm")
        .and_then(|v| v.as_array())
        .and_then(|a| {
            if a.len() >= 2 {
                Some((a[0].as_f64()?, a[1].as_f64()?))
            } else {
                None
            }
        });
    if let Some((pz, pr)) = place {
        values.insert("z_mm".to_string(), Value::from(pz));
        values.insert("diameter_mm".to_string(), Value::from(2.0 * pr.abs()));
    }
    if let Some(area) = out.get("overlap_area_mm2").filter(|v| !v.is_null()) {
        values.insert("overlap_area_mm2".to_string(), area.clone());
    }
    if let (Some(jw), Some(obs), Some((pz, _))) = (jaws, obstacle, place) {
        if matches!(obs, "jaws" | "chuck") {
            if let Some(jfz) = val_f64(jw.get("jaw_face_z_mm")) {
                values.insert("from_jaw_face_mm".to_string(), Value::from(pz - jfz));
            }
        }
    }

    let empty = JsonMap::new();
    let task = index
        .and_then(|i| {
            common_request
                .get("operations")
                .and_then(|v| v.as_array())
                .and_then(|a| a.get(i))
                .and_then(|v| v.as_object())
        })
        .unwrap_or(&empty);
    let operation = index
        .and_then(|i| {
            result
                .get("operations")
                .and_then(|v| v.as_array())
                .and_then(|a| a.get(i))
                .and_then(|v| v.as_object())
        })
        .cloned()
        .unwrap_or_default();

    let part = if element == Some("holder") {
        "holder"
    } else {
        "cutting edge"
    };
    let where_str = match place {
        Some((pz, pr)) => format!(" at Z{pz:.1} mm, diameter {:.1} mm", 2.0 * pr.abs()),
        None => String::new(),
    };
    let tool_str = operation
        .get("tool_key")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(|tk| format!(" of tool {tk}"))
        .unwrap_or_default();
    let op_str = operation
        .get("op_id")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(|oid| format!(" in {oid}"))
        .unwrap_or_default();
    let obs_label = obstacle
        .and_then(|o| {
            COLLISION_OBJECTS
                .iter()
                .find(|(k, _)| *k == o)
                .map(|(_, v)| *v)
        })
        .unwrap_or("stock or a fixture");
    let event_id = out.get("event_id").and_then(|v| v.as_str()).unwrap_or("");
    let message = if element.is_some() {
        format!("The {part}{tool_str}{op_str} hits the {obs_label}{where_str}.")
    } else {
        format!("{check_str} at {event_id}")
    };
    let fids: Vec<String> = task
        .get("feature_id")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(|s| vec![s.to_string()])
        .unwrap_or_default();
    let role = _tool_role(task, tools);
    _block(
        result,
        "collision",
        Some(&message),
        &fids,
        Some(reason),
        Some(&Value::Object(values)),
        role.as_deref(),
    )?;
    if let Some(Value::Array(blks)) = result.get_mut("blockers") {
        if let Some(Value::Object(last)) = blks.last_mut() {
            let mut coll = JsonMap::new();
            coll.insert(
                "element".to_string(),
                element
                    .map(|s| Value::String(s.to_string()))
                    .unwrap_or(Value::Null),
            );
            coll.insert(
                "object".to_string(),
                obstacle
                    .map(|s| Value::String(s.to_string()))
                    .unwrap_or(Value::Null),
            );
            coll.insert(
                "check".to_string(),
                out.get("check").cloned().unwrap_or(Value::Null),
            );
            coll.insert(
                "event_id".to_string(),
                out.get("event_id").cloned().unwrap_or(Value::Null),
            );
            coll.insert(
                "setup_id".to_string(),
                operation.get("setup_id").cloned().unwrap_or(Value::Null),
            );
            coll.insert(
                "op_id".to_string(),
                operation.get("op_id").cloned().unwrap_or(Value::Null),
            );
            coll.insert(
                "tool_key".to_string(),
                operation.get("tool_key").cloned().unwrap_or(Value::Null),
            );
            last.insert("collision".to_string(), Value::Object(coll));
        }
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_fast_view @ 24e7e5020efe
#[allow(clippy::too_many_arguments)]
pub fn _fast_view(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    motions: &[PlannedMotion],
    tools: &IndexMap<String, ToolContract>,
    sections: &[Value],
    event_times: &IndexMap<usize, Vec<(usize, f64)>>,
    machine: &JsonMap<String, Value>,
    home: &IndexMap<String, f64>,
    planned: &JsonMap<String, Value>,
    output_dir: Option<&Path>,
    tailstock_stop_s: f64,
    keep: bool,
) -> ScResult<()> {
    if sections.len() < 2 {
        return Err(ScError::ValueError(
            "fast view needs stock and part sections".to_string(),
        ));
    }
    let stock0 = sections[0].clone();
    let part = sections.last().unwrap().clone();
    let after = &sections[1..sections.len() - 1];
    let rapid = val_f64(
        machine
            .get("playback")
            .and_then(|v| v.as_object())
            .and_then(|p| p.get("rapid_mm_min")),
    )
    .filter(|&v| v != 0.0)
    .unwrap_or(5000.0);
    let mut home_map = JsonMap::new();
    for (k, v) in home {
        home_map.insert(k.clone(), Value::from(*v));
    }
    let mut view = View2D::__init__(
        None,
        result.get("stock").and_then(|v| v.as_object()),
        Some(machine),
        Some(&home_map),
        rapid,
        6.0,
        Some(stock0),
    );
    let ts_used = result
        .get("operations")
        .and_then(|v| v.as_array())
        .is_some_and(|arr| {
            arr.iter().any(|o| {
                o.as_object()
                    .and_then(|m| m.get("tailstock_before"))
                    .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
            })
        });
    if let Some(Value::Object(m)) = view.data.get_mut("machine") {
        if let Some(Value::Object(t)) = m.get_mut("tailstock") {
            t.insert("used".to_string(), Value::Bool(ts_used));
        }
    }

    let mut changes: IndexMap<String, f64> = IndexMap::new();
    for key in ["insert_changes", "station_changes"] {
        if let Some(arr) = result.get(key).and_then(|v| v.as_array()) {
            for ch in arr {
                if let Some(o) = ch.as_object() {
                    if let Some(after_op) = o.get("after_op_id").and_then(|v| v.as_str()) {
                        let t = val_f64(o.get("time_s")).unwrap_or(0.0);
                        *changes.entry(after_op.to_string()).or_insert(0.0) += t;
                    }
                }
            }
        }
    }

    let planned_ops: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let result_ops: Vec<JsonMap<String, Value>> = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();

    let home_r = home.get("R").copied().unwrap_or(0.0);
    let home_z = home.get("Z").copied().unwrap_or(0.0);
    let mut pos_z = home_z;
    let mut active: Option<(String, Option<String>)> = None;

    for (motion, loops) in motions.iter().zip(after.iter()) {
        let idx = motion.task_index;
        let task = &planned_ops[idx];
        let operation = &result_ops[idx];
        let mut stop_s = if task
            .get("measurement_stop_before")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            MEASUREMENT_STOP_S
        } else {
            0.0
        };
        if task
            .get("tailstock_before")
            .is_some_and(|v| !v.is_null() && v != &Value::Bool(false))
        {
            stop_s += tailstock_stop_s;
        }
        let start = motion
            .stream
            .initial_position
            .as_ref()
            .map(|p| &p.linear_mm);
        let start_z = start
            .and_then(|m| m.get("Z").copied().flatten())
            .unwrap_or(0.0);
        let start_r = start
            .and_then(|m| m.get("R").copied().flatten())
            .unwrap_or(0.0);
        let tid = task
            .get("tool_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_string();
        let sid = task
            .get("setup_id")
            .and_then(|v| v.as_str())
            .map(String::from);
        let meas_stop = task
            .get("measurement_stop_before")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let ts_stop = task
            .get("tailstock_before")
            .is_some_and(|v| !v.is_null() && v != &Value::Bool(false));
        let approach = if active
            .as_ref()
            .is_none_or(|(at, asid)| at != &tid || asid != &sid)
            || meas_stop
            || ts_stop
        {
            view.rapid_path(&[(pos_z, home_r), (home_z, home_r)], rapid);
            Some(vec![(start_z, home_r), (start_z, start_r)])
        } else {
            None
        };
        active = Some((tid, sid));
        let op_id = operation
            .get("op_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let kind = operation.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        let tool_key = operation
            .get("tool_key")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let tool_contract = motion
            .stream
            .events
            .first()
            .and_then(|e| e.tool_id.as_deref())
            .and_then(|id| tools.get(id));
        let et_map: IndexMap<usize, f64> = event_times
            .get(&idx)
            .map(|v| v.iter().copied().collect())
            .unwrap_or_default();
        view.add_operation(
            op_id,
            kind,
            tool_key,
            tool_contract,
            &motion.stream,
            &et_map,
            stop_s,
            None,
            Some(loops.clone()),
            approach.as_deref(),
            Some(rapid),
        );
        let end = motion
            .stream
            .events
            .iter()
            .rev()
            .find_map(|e| e.end.as_ref())
            .or(motion.stream.initial_position.as_ref());
        pos_z = end
            .and_then(|p| p.linear_mm.get("Z").copied().flatten())
            .unwrap_or(0.0);
        if let Some(&ch_s) = changes.get(op_id) {
            if ch_s != 0.0 {
                view.pause("tool_change", ch_s);
            }
        }
    }
    view.rapid_path(&[(pos_z, home_r), (home_z, home_r)], rapid);
    let step_sha = result.get("step_sha256").and_then(|v| v.as_str());
    let (entry, payload) = view.file(ENGINE_VERSION, step_sha, None, Some(part));
    if keep {
        let parsed: JsonMap<String, Value> =
            serde_json::from_slice(&payload).map_err(|e| ScError::ValueError(e.to_string()))?;
        side.view_2d = Some(parsed);
        return Ok(());
    }
    if let Some(dir) = output_dir {
        std::fs::create_dir_all(dir).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let name = entry
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or(VIEW2D_FILE_NAME);
        std::fs::write(dir.join(name), &payload)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        push_json_array_item(result, "files", Value::Object(entry));
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_tailstock_stop_s @ 787e0bad0682
pub fn _tailstock_stop_s(tail: &JsonMap<String, Value>) -> f64 {
    if tail.get("use").and_then(|v| v.as_bool()) == Some(true) {
        val_f64(
            tail.get("limits")
                .and_then(|v| v.as_object())
                .and_then(|l| l.get("tailstock_stop_s")),
        )
        .unwrap_or(0.0)
    } else {
        0.0
    }
}

// py: lathe_cam/v1_engine.py::_tailstock_result @ 5d7e96f293cd
pub fn _tailstock_result(
    result: &mut JsonMap<String, Value>,
    tail: &JsonMap<String, Value>,
) -> ScResult<()> {
    let limits = tail
        .get("limits")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let centre_type = limits
        .get("centre_type")
        .and_then(|v| v.as_str())
        .unwrap_or("live");
    let taper = limits
        .get("taper")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("the quill taper");
    let mut notes = vec![format!(
        "Use the {centre_type} centre ({taper}) at the free end. Engage it at the first M00 stop and retract it at the second M00 stop."
    )];
    if limits
        .get("quill_pressure_adjustable")
        .and_then(|v| v.as_bool())
        == Some(false)
    {
        notes.push("The quill pressure is not adjustable. Use the machine pressure.".to_string());
    } else if limits
        .get("quill_pressure_adjustable")
        .and_then(|v| v.as_bool())
        == Some(true)
    {
        notes.push("Set the quill pressure for the part before the first M00 stop.".to_string());
    }
    if centre_type == "dead" {
        notes.push("A dead centre needs lubrication in the centre hole.".to_string());
    }
    if tail.get("in_bore").is_some_and(|v| !v.is_null()) {
        notes.push(
            "The centre hole lies inside the bore. The drill removes it after the retract."
                .to_string(),
        );
    }
    if let Some(Value::Array(setups)) = result.get_mut("setups") {
        if let Some(Value::Object(setup)) = setups.first_mut() {
            setup.insert(
                "tailstock_reason".to_string(),
                tail.get("reason")
                    .cloned()
                    .unwrap_or_else(|| Value::Object(JsonMap::new())),
            );
            setup.insert(
                "notes".to_string(),
                Value::Array(notes.into_iter().map(Value::String).collect()),
            );
        }
    }
    let kept = tail.get("choice").and_then(|v| v.as_str()) == Some("keep")
        && tail.get("in_bore").is_none_or(|v| v.is_null());
    if let Some(cf) = tail.get("centre_feature").and_then(|v| v.as_object()) {
        let rec = ts::hole_record(cf, kept)?;
        result.insert("centre_hole".to_string(), Value::Object(rec));
    }
    Ok(())
}

// py: lathe_cam/v1_engine.py::_file_entry @ 33b8f8bb24f2
pub fn _file_entry(name: &str, data: &[u8], media: &str) -> JsonMap<String, Value> {
    let mut entry = JsonMap::new();
    entry.insert("name".to_string(), Value::String(name.to_string()));
    entry.insert("sha256".to_string(), Value::String(py_sha256_hex(data)));
    entry.insert("size_bytes".to_string(), Value::from(data.len() as i64));
    entry.insert("media_type".to_string(), Value::String(media.to_string()));
    entry
}

// py: lathe_cam/v1_engine.py::_cycle_time_guard @ 425f0aa4a44e
pub fn _cycle_time_guard(
    result: &mut JsonMap<String, Value>,
    material: &Value,
    removed_mm3: f64,
    available_q: f64,
    rpm_fraction: f64,
    block: bool,
) -> ScResult<bool> {
    let cutting_s = val_f64(
        result
            .get("cycle_time")
            .and_then(|v| v.as_object())
            .and_then(|ct| ct.get("cutting_s")),
    )
    .unwrap_or(0.0);
    let sanity = removal_rate_check(material, removed_mm3, cutting_s, available_q, rpm_fraction)?;
    if let Some(Value::Object(ct)) = result.get_mut("cycle_time") {
        ct.insert("sanity_check".to_string(), Value::Object(sanity.clone()));
    }
    if !block {
        return Ok(sanity.get("ok").and_then(|v| v.as_bool()).unwrap_or(false));
    }
    _rate_verdict(result, &sanity)
}

// py: lathe_cam/v1_engine.py::_rate_verdict @ c0aab34f9eef
pub fn _rate_verdict(
    result: &mut JsonMap<String, Value>,
    sanity: &JsonMap<String, Value>,
) -> ScResult<bool> {
    let ok = sanity.get("ok").and_then(|v| v.as_bool()).unwrap_or(false);
    if !ok {
        let details = py_json_dumps(&Value::Object(sanity.clone()), true, None, false);
        let message =
            format!("The replay removal rate is outside the material range. Details: {details}");
        let w = result_issue(
            "cycle_time_outlier",
            "warning",
            &message,
            &[],
            None,
            None,
            None,
        );
        push_json_array_item(result, "warnings", Value::Object(w));
        _block(
            result,
            "verification_unresolved",
            Some(&format!(
                "The cycle time cannot support a customer price. {message}"
            )),
            &[],
            None,
            None,
            None,
        )?;
        result.insert("verdict".to_string(), Value::String("blocked".to_string()));
    }
    Ok(ok)
}

struct CachedRegisterHoles {
    shape_weak: std::sync::Weak<dyn std::any::Any + Send + Sync>,
    holes: Vec<JsonMap<String, Value>>,
}

fn register_holes_cache() -> &'static std::sync::Mutex<Vec<(usize, CachedRegisterHoles)>> {
    static CACHE: std::sync::OnceLock<std::sync::Mutex<Vec<(usize, CachedRegisterHoles)>>> =
        std::sync::OnceLock::new();
    CACHE.get_or_init(|| std::sync::Mutex::new(Vec::new()))
}

// py: lathe_cam/v1_engine.py::_map_tolerances @ 1031d69e46e4
pub fn _map_tolerances(
    state: &mut ToleranceState,
    features: &[JsonMap<String, Value>],
    links: &BTreeMap<String, Vec<i64>>,
    source: &StepGeometry,
    nonturning: &[JsonMap<String, Value>],
) {
    let links_im = btreemap_to_indexmap(links);
    let register_holes = || -> ScResult<Vec<JsonMap<String, Value>>> {
        let shape_arc = source.shape.as_ref().map(|s| &s.0);
        let shape_ptr = shape_arc.map(|a| std::sync::Arc::as_ptr(a) as *const () as usize);
        if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
            if let Ok(guard) = register_holes_cache().lock() {
                if let Some((_, cached)) = guard.iter().find(|(p, entry)| {
                    *p == ptr
                        && entry
                            .shape_weak
                            .upgrade()
                            .is_some_and(|live| std::sync::Arc::ptr_eq(&live, arc))
                }) {
                    return Ok(cached.holes.clone());
                }
            }
        }
        let detected = detect_manufacturing_features(source, false);
        let holes: Vec<JsonMap<String, Value>> = detected
            .get("holes")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
            .unwrap_or_default();
        if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
            if let Ok(mut guard) = register_holes_cache().lock() {
                guard.retain(|(_, e)| e.shape_weak.strong_count() > 0);
                if guard.len() >= 32 {
                    guard.remove(0);
                }
                guard.push((
                    ptr,
                    CachedRegisterHoles {
                        shape_weak: std::sync::Arc::downgrade(arc),
                        holes: holes.clone(),
                    },
                ));
            }
        }
        Ok(holes)
    };
    state.map_features(features, &links_im, Some(&register_holes), nonturning);
    state.assess();
}

// py: lathe_cam/v1_engine.py::_owned_tool_ids @ 5484273d3bae
pub fn _owned_tool_ids(
    machine: &JsonMap<String, Value>,
    request: &JsonMap<String, Value>,
) -> ScResult<BTreeSet<String>> {
    if let Some(pool) = machine.get("tool_pool").and_then(|v| v.as_object()) {
        if let Some(tiers) = pool.get("tiers").and_then(|v| v.as_object()) {
            let owned: BTreeSet<String> = tiers
                .iter()
                .filter(|(_, v)| v.as_i64() == Some(1))
                .map(|(k, _)| k.clone())
                .collect();
            return Ok(owned);
        }
    }
    let mut probe = machine.clone();
    probe.insert("tool_pool".to_string(), Value::Null);
    let rows: IndexMap<String, JsonMap<String, Value>> = tool_rows(&probe)?
        .into_iter()
        .filter_map(|r| Some((r.get("assembly_id")?.as_str()?.to_string(), r)))
        .collect();
    let assembly_id = resolver(&rows);
    let tooling = request
        .get("tooling")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let mut declared: BTreeSet<String> = BTreeSet::new();
    for name in ["stations", "spares"] {
        if let Some(arr) = tooling.get(name).and_then(|v| v.as_array()) {
            for item in arr {
                if let Some(obj) = item.as_object() {
                    if let Some(aid) = assembly_id(obj) {
                        declared.insert(aid);
                    }
                }
            }
        }
    }
    for (aid, row) in &rows {
        if row.get("stocked").and_then(|v| v.as_bool()) != Some(false) {
            declared.insert(aid.clone());
        }
    }
    Ok(declared)
}

// py: lathe_cam/v1_engine.py::_second_setup_split @ 2fdf948bcc68
#[allow(clippy::too_many_arguments)]
pub fn _second_setup_split(
    geometry: &StepGeometry,
    _section: &SectionModel,
    features: &[JsonMap<String, Value>],
    zones: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    hex_geometry: Option<&JsonMap<String, Value>>,
    knurls: &[JsonMap<String, Value>],
    max_rpm: Option<f64>,
) -> ScResult<Option<SplitState>> {
    let ids: Vec<String> = zones
        .iter()
        .flat_map(|z| {
            if let Some(arr) = z.get("feature_ids").and_then(|v| v.as_array()) {
                arr.iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect::<Vec<_>>()
            } else {
                z.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(|s| vec![s.to_string()])
                    .unwrap_or_default()
            }
        })
        .collect();
    let bores: Vec<JsonMap<String, Value>> = zones
        .iter()
        .filter(|z| z.get("kind").and_then(|v| v.as_str()) != Some(ss::OUTSIDE))
        .cloned()
        .collect();
    let outside: Vec<JsonMap<String, Value>> = zones
        .iter()
        .filter(|z| z.get("kind").and_then(|v| v.as_str()) == Some(ss::OUTSIDE))
        .cloned()
        .collect();
    let through: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .filter(|z| z.get("kind").and_then(|v| v.as_str()) == Some("through"))
        .collect();
    if !knurls.is_empty()
        || through.len() > 1
        || outside.len() > 1
        || (hex_geometry.is_some() && !outside.is_empty())
    {
        _block(
            result,
            "second_setup_required",
            Some("The engine plans a second setup only for one through-bore zone, blind back bores and one outside zone (not on a hex bar) of a part without a knurl."),
            &ids,
            Some("second_setup_unsupported"),
            None,
            None,
        )?;
        return Ok(None);
    }
    let limits = match ss::settings(request) {
        Ok(l) => l,
        Err(exc) => {
            _block(
                result,
                "invalid_request",
                Some(exc.message()),
                &[],
                None,
                None,
                None,
            )?;
            return Ok(None);
        }
    };
    let (held, hex_ids) = if let Some(hg) = hex_geometry {
        ss::hex_held_features(features, hg)?
    } else {
        (features.to_vec(), BTreeSet::new())
    };
    let req_threads: Vec<JsonMap<String, Value>> = request
        .get("threads")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let (grip_opt, missing, reason, values) =
        ss::holding(&limits, &held, &req_threads, None, max_rpm, None)?;
    let Some(mut grip) = grip_opt else {
        _holding_block(result, &ids, reason.as_deref(), &missing, &values)?;
        return Ok(None);
    };
    if let Some(hg) = hex_geometry {
        let gfid = grip
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        if hex_ids.contains(gfid) {
            grip.insert(
                "surface".to_string(),
                Value::String(ss::HEX_BAR.to_string()),
            );
            if let Some(af) = val_f64(hg.get("across_flats_mm")) {
                grip.insert("across_flats_mm".to_string(), Value::from(py_round(af, 6)));
            }
        }
    }
    let times = ss::missing_times(&limits);
    if !times.is_empty() {
        _block(
            result,
            "machine_profile_incomplete",
            Some(&format!(
                "The second setup time has no machine value for: {}. Record it in D2O Setup.",
                times.join(", ")
            )),
            &ids,
            Some("second_setup_times_missing"),
            None,
            None,
        )?;
        _missing_machine_data(result, &times);
        return Ok(None);
    }
    let built = (|| -> ScResult<(StepGeometry, SectionModel, Vec<JsonMap<String, Value>>)> {
        let target = ss::setup1_target(geometry, zones)?;
        let (sec1, feats1, _pts) = recognize_uploaded_part(&target)?;
        if !ss::back_zones(&feats1).is_empty() || ss::outside_zone(&feats1).is_some() {
            return Err(ScError::ValueError(
                "The setup-1 target keeps a back-end zone.".to_string(),
            ));
        }
        Ok((target, sec1, feats1))
    })();
    let (target, section1, features1) = match built {
        Ok(b) => b,
        Err(exc) => {
            _block(
                result,
                "turning_geometry_unresolved",
                Some(&format!("The setup-1 target failed: {}", exc.message())),
                &ids,
                Some("second_setup_target_failed"),
                None,
                None,
            )?;
            return Ok(None);
        }
    };
    let primary_zone = through.first().copied().or_else(|| bores.first()).cloned();
    Ok(Some(SplitState {
        kind: "second_setup".to_string(),
        zones: zones.to_vec(),
        zone: primary_zone,
        bore_zones: bores,
        outside: outside.into_iter().next(),
        grip,
        limits,
        geometry: target,
        section: section1,
        features: features1,
        final_features: features.to_vec(),
        final_geometry: None,
        setup1_target: None,
        sawn: None,
        layout: None,
        planning_fill: Vec::new(),
        setup1_grip: None,
        setup1_grip_check: None,
        hex_geometry: hex_geometry.cloned(),
        found: None,
        holes: Vec::new(),
        setup2_threads: BTreeSet::new(),
        reverse: false,
        face_rows: Vec::new(),
        part_changes: Vec::new(),
        centre_hole: None,
        setup1_drilled_radius_mm: None,
    }))
}

// py: lathe_cam/v1_engine.py::_without_threads @ 24907e821e68
pub fn _without_threads(
    request: &JsonMap<String, Value>,
    qualified: &[JsonMap<String, Value>],
    feature_ids: &BTreeSet<String>,
) -> JsonMap<String, Value> {
    if feature_ids.is_empty() {
        return request.clone();
    }
    let spans: BTreeSet<(String, i64, i64)> = qualified
        .iter()
        .filter(|q| {
            q.get("feature_id")
                .and_then(|v| v.as_str())
                .is_some_and(|fid| feature_ids.contains(fid))
        })
        .map(|q| {
            (
                q.get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string(),
                (val_f64(q.get("z_from_mm")).unwrap_or(0.0) * 1e9).round() as i64,
                (val_f64(q.get("z_to_mm")).unwrap_or(0.0) * 1e9).round() as i64,
            )
        })
        .collect();
    let threads: Vec<Value> = request
        .get("threads")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter(|t| {
                    let Some(obj) = t.as_object() else {
                        return true;
                    };
                    if obj.get("source").and_then(|v| v.as_str())
                        != Some("measured_modeled_geometry")
                    {
                        return true;
                    }
                    let key = (
                        obj.get("side")
                            .and_then(|v| v.as_str())
                            .unwrap_or("")
                            .to_string(),
                        (val_f64(obj.get("z_from_mm")).unwrap_or(0.0) * 1e9).round() as i64,
                        (val_f64(obj.get("z_to_mm")).unwrap_or(0.0) * 1e9).round() as i64,
                    );
                    !spans.contains(&key)
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();
    let mut out = request.clone();
    out.insert("threads".to_string(), Value::Array(threads));
    out
}

// py: lathe_cam/v1_engine.py::_setup2_threads @ 9ab61ccc7c13
pub fn _setup2_threads(
    qualified: &[JsonMap<String, Value>],
    zones: &[JsonMap<String, Value>],
    layout: Option<&JsonMap<String, Value>>,
) -> Vec<String> {
    let mut late = Vec::new();
    for q in qualified {
        let z0 = val_f64(q.get("z_to_mm")).unwrap_or(0.0);
        let z1 = val_f64(q.get("z_from_mm")).unwrap_or(0.0);
        let (lo, hi) = if z0 <= z1 { (z0, z1) } else { (z1, z0) };
        let radius = val_f64(
            q.get("spec")
                .and_then(|v| v.as_object())
                .and_then(|s| s.get("major_mm")),
        )
        .unwrap_or(0.0)
            / 2.0;
        let q_side = q.get("side").and_then(|v| v.as_str()).unwrap_or("");
        let mut sides: BTreeSet<&str> = BTreeSet::new();
        for z in zones {
            if let Some(zm) = z.get("z_mm").and_then(|v| v.as_array()) {
                let zs: Vec<f64> = zm.iter().filter_map(|x| x.as_f64()).collect();
                if let (Some(&zmin), Some(&zmax)) = (
                    zs.iter().min_by(|a, b| a.total_cmp(b)),
                    zs.iter().max_by(|a, b| a.total_cmp(b)),
                ) {
                    if lo < zmax - 1e-6 && hi > zmin + 1e-6 {
                        sides.insert(
                            if z.get("kind").and_then(|v| v.as_str()) == Some("outside") {
                                "od"
                            } else {
                                "id"
                            },
                        );
                    }
                }
            }
        }
        let Some(fid) = q.get("feature_id").and_then(|v| v.as_str()) else {
            continue;
        };
        if sides.contains(q_side) {
            late.push(fid.to_string());
        } else if let Some(lay) = layout {
            if q_side == "od" && sb::setup2_feature(&[(hi, radius), (lo, radius)], lay) {
                late.push(fid.to_string());
            }
        }
    }
    late
}

// py: lathe_cam/v1_engine.py::_missing_machine_data @ 4fdcf9b8003c
pub fn _missing_machine_data(result: &mut JsonMap<String, Value>, paths: &[String]) {
    if paths.is_empty() {
        return;
    }
    let keys: Vec<Value> = paths
        .iter()
        .map(|p| Value::String(p.split(' ').next().unwrap_or(p).to_string()))
        .collect();
    if let Some(Value::Array(blks)) = result.get_mut("blockers") {
        if let Some(Value::Object(last)) = blks.last_mut() {
            last.insert("missing_machine_data".to_string(), Value::Array(keys));
        }
    }
}

// py: lathe_cam/v1_engine.py::_holding_block @ 01da40b9ed1f
pub fn _holding_block(
    result: &mut JsonMap<String, Value>,
    ids: &[String],
    reason: Option<&str>,
    missing: &[String],
    values: &JsonMap<String, Value>,
) -> ScResult<()> {
    let tried: Vec<JsonMap<String, Value>> = values
        .get("holding_surfaces")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut message = _holding_message(reason.unwrap_or(""), missing, values);
    if tried.len() > 1 {
        let extra = tried
            .iter()
            .map(|item| {
                let surf = item
                    .get("surface")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .replace("finished_", "");
                let fid = item
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let diam = val_f64(item.get("diameter_mm")).unwrap_or(0.0);
                let r = item.get("reason").and_then(|v| v.as_str()).unwrap_or("");
                let rtxt = HOLDING_REASONS
                    .iter()
                    .find(|(k, _)| *k == r)
                    .map(|(_, v)| *v)
                    .unwrap_or(r);
                format!("{surf} {fid} (\u{00d8}{} mm): {rtxt}", fmt_g(diam))
            })
            .collect::<Vec<_>>()
            .join("; ");
        let base = message.unwrap_or_default();
        message = Some(format!(
            "{base} No other finished surface holds the part: {extra}."
        ));
    }
    let mut combined_ids: Vec<String> = Vec::new();
    for id in ids {
        if !combined_ids.contains(id) {
            combined_ids.push(id.clone());
        }
    }
    for item in &tried {
        if let Some(fid) = item.get("feature_id").and_then(|v| v.as_str()) {
            if !combined_ids.iter().any(|s| s == fid) {
                combined_ids.push(fid.to_string());
            }
        }
    }
    _block(
        result,
        "second_setup_required",
        message.as_deref(),
        &combined_ids,
        reason,
        Some(&Value::Object(values.clone())),
        None,
    )?;
    if !tried.is_empty() {
        if let Some(Value::Array(blks)) = result.get_mut("blockers") {
            if let Some(Value::Object(last)) = blks.last_mut() {
                last.insert(
                    "holding_surfaces".to_string(),
                    Value::Array(tried.into_iter().map(Value::Object).collect()),
                );
            }
        }
    }
    _missing_machine_data(result, missing);
    Ok(())
}

// py: lathe_cam/v1_engine.py::_holding_message @ 77bdc128dfc7
pub fn _holding_message(
    reason: &str,
    missing: &[String],
    values: &JsonMap<String, Value>,
) -> Option<String> {
    let diameter = val_f64(values.get("grip_diameter_mm")).unwrap_or(0.0);
    match reason {
        "second_setup_holding_missing" => Some(format!(
            "Setup 2 holds the part on its finished {} mm diameter in soft jaws. The machine data has no value for: {}. Record it in D2O Setup.",
            fmt_g(diameter),
            missing.join(", ")
        )),
        "second_setup_no_grip_surface" => Some(
            "Setup 2 holds the part on a finished turned surface (an outside cylinder, or a sphere in bored soft jaws). The part has no such surface.".to_string(),
        ),
        "second_setup_no_soft_jaws" => Some(
            "Setup 2 holds the finished part in soft jaws. The machine data has no soft jaws."
                .to_string(),
        ),
        "second_setup_grip_diameter_out_of_range" => Some(format!(
            "No soft jaw range in the machine data holds the finished {} mm diameter.",
            fmt_g(diameter)
        )),
        "second_setup_grip_too_short" => {
            let avail = val_f64(values.get("grip_length_available_mm")).unwrap_or(0.0);
            let min_l = val_f64(values.get("min_grip_length_mm")).unwrap_or(0.0);
            Some(format!(
                "The finished {} mm cylinder at the front end is {} mm long. The jaws need {} mm.",
                fmt_g(diameter),
                fmt_g(avail),
                fmt_g(min_l)
            ))
        }
        "second_setup_grip_insufficient" => {
            let tq = val_f64(values.get("torque_nm")).unwrap_or(0.0);
            let lim = val_f64(values.get("torque_limit_nm")).unwrap_or(0.0);
            let sf = val_f64(values.get("safety_factor")).unwrap_or(0.0);
            Some(format!(
                "The soft jaws on the finished {} mm diameter cannot hold the part against the cutting force, also with the smallest feed and depth of cut. Cut torque {} N\u{00b7}m, grip limit {} N\u{00b7}m (safety factor {}).",
                fmt_g(diameter),
                fmt_g(tq),
                fmt_g(lim),
                fmt_g(sf)
            ))
        }
        "second_setup_grip_on_thread" => Some(
            "The grip zone of setup 2 is on a thread. The jaws cannot hold a thread.".to_string(),
        ),
        _ => None,
    }
}

// py: lathe_cam/v1_engine.py::_second_setup_centres @ 080c0a4ba829
pub fn _second_setup_centres(
    geometry: &StepGeometry,
    section: &SectionModel,
    features: &[JsonMap<String, Value>],
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
) -> ScResult<(
    StepGeometry,
    SectionModel,
    Vec<JsonMap<String, Value>>,
    Vec<JsonMap<String, Value>>,
)> {
    let rows = tool_rows(machine)?;
    let centres = pg::standard_centre_holes(features, &rows, request);
    if centres.is_empty() {
        return Ok((
            geometry.clone(),
            section.clone(),
            features.to_vec(),
            Vec::new(),
        ));
    }
    let next_geom = pg::cut_grooves(geometry, &centres)?;
    let (next_sec, next_feats, _pts) = recognize_uploaded_part(&next_geom)?;
    Ok((next_geom, next_sec, next_feats, centres))
}

// py: lathe_cam/v1_engine.py::_second_setup_work @ 5ceda72fecb7
pub fn _second_setup_work(
    geometry: &StepGeometry,
    features: &[JsonMap<String, Value>],
    second: &SecondSetupInput,
    centre_hole: Option<&[(f64, f64)]>,
    reliefs: &[JsonMap<String, Value>],
    corner_residuals: &[Vec<Edge>],
) -> ScResult<SecondSetupWork> {
    let length = second.length_mm;
    let layout = second.sawn_layout.as_ref();
    let mut geom = geometry.clone();
    let mut feats = features.to_vec();

    if let Some(ch) = centre_hole {
        if !ch.is_empty() {
            geom = ss::cut_target(&geom, &[ss::flip_points(ch, length)], "second_setup_part")?;
            feats = recognize_uploaded_part(&geom)?.1;
        }
    }
    if !reliefs.is_empty() {
        let flipped: Vec<JsonMap<String, Value>> = reliefs
            .iter()
            .map(|g| {
                let mut c = g.clone();
                c.insert("flip_length_mm".to_string(), Value::from(length));
                c
            })
            .collect();
        geom = pg::cut_grooves(&geom, &flipped)?;
        feats = recognize_uploaded_part(&geom)?.1;
    }

    let mut planning: Option<StepGeometry> = None;
    let mut target = geom.clone();
    let mut candidates = feats.clone();

    if !second.planning_fill.is_empty() {
        let flipped_fills: Vec<Vec<(f64, f64)>> = second
            .planning_fill
            .iter()
            .map(|fill| ss::flip_points(fill, length))
            .collect();
        planning = Some(ss::filled_target(
            &geom,
            &flipped_fills,
            "second_setup_planning",
            &[],
        )?);
    }
    if !corner_residuals.is_empty() {
        let flipped_loops = ss::flip_edge_loops(corner_residuals, length);
        target = ss::filled_target(&geom, &[], "second_setup_target", &flipped_loops)?;
        if planning.is_none() {
            planning = Some(geom.clone());
        }
        feats = recognize_uploaded_part(&target)?.1;
    }
    if let Some(ref plan_geom) = planning {
        let (_sec, planned_feats, _pts) = recognize_uploaded_part(plan_geom)?;
        let (aligned, missing) = ts::align_features(&planned_feats, &feats);
        candidates = aligned.clone();
        feats = aligned.into_iter().chain(missing).collect();
    }
    let planning_geom = planning.unwrap_or_else(|| target.clone());

    let mut planned_ids: BTreeSet<String> = BTreeSet::new();
    if let Some(lay) = layout {
        for f in &candidates {
            if f.get("side").and_then(|v| v.as_str()) != Some("id") {
                let flipped = ss::flip_points(&points_zr_of(f), length);
                if sb::setup2_feature(&flipped, lay) {
                    if let Some(fid) = f.get("feature_id").and_then(|v| v.as_str()) {
                        planned_ids.insert(fid.to_string());
                    }
                }
            }
        }
        if planned_ids.is_empty() {
            return Err(ScError::ValueError(
                "Setup 2 of the slice has no feature to cut.".to_string(),
            ));
        }
        let edges: BTreeSet<String> = candidates
            .iter()
            .filter(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .is_some_and(|fid| planned_ids.contains(fid))
            })
            .flat_map(|f| {
                f.get("source_edges")
                    .and_then(|v| v.as_array())
                    .into_iter()
                    .flatten()
                    .filter_map(|e| e.as_str().map(String::from))
            })
            .collect();
        let grooves: Vec<&JsonMap<String, Value>> = candidates
            .iter()
            .filter(|f| {
                f.get("kind").and_then(|v| v.as_str()) == Some("groove")
                    && f.get("side").and_then(|v| v.as_str()) == Some("od")
                    && f.get("source_edges")
                        .and_then(|v| v.as_array())
                        .is_some_and(|arr| {
                            arr.iter()
                                .filter_map(|e| e.as_str())
                                .any(|e| edges.contains(e))
                        })
            })
            .collect();
        let owned: BTreeSet<String> = grooves
            .iter()
            .flat_map(|g| {
                g.get("source_edges")
                    .and_then(|v| v.as_array())
                    .into_iter()
                    .flatten()
                    .filter_map(|e| e.as_str().map(String::from))
            })
            .collect();
        let groove_ids: BTreeSet<String> = grooves
            .iter()
            .filter_map(|g| {
                g.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        for f in &candidates {
            let Some(fid) = f.get("feature_id").and_then(|v| v.as_str()) else {
                continue;
            };
            let in_grooves = groove_ids.contains(fid);
            let touches_owned = !points_zr_of(f).is_empty()
                && !fid.starts_with(ts::EXTRA_PREFIX)
                && f.get("source_edges")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| {
                        arr.iter()
                            .filter_map(|e| e.as_str())
                            .any(|e| owned.contains(e))
                    });
            if in_grooves || touches_owned {
                planned_ids.insert(fid.to_string());
            }
        }
        if second.zone.is_none() && second.outside.is_none() {
            return Ok(SecondSetupWork {
                planning_geometry: planning_geom,
                features: feats,
                target,
                planned_ids,
            });
        }
    }

    if let Some(ref outside) = second.outside {
        let outside_ids = ss::outside_planned_ids(&candidates, outside, length)?;
        if outside_ids.is_empty() {
            return Err(ScError::ValueError(
                "Setup 2 of the outside zone has no feature to cut.".to_string(),
            ));
        }
        planned_ids.extend(outside_ids);
        if second.zone.is_none() {
            return Ok(SecondSetupWork {
                planning_geometry: planning_geom,
                features: feats,
                target,
                planned_ids,
            });
        }
    }

    if second.bore_zones.len() > 1 {
        for zone in &second.bore_zones {
            let idx = zone.get("index").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
            let outline: Vec<(f64, f64)> = zone
                .get("outline")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .skip(idx)
                        .filter_map(|p| {
                            let pair = p.as_array()?;
                            Some((pair.first()?.as_f64()?, pair.get(1)?.as_f64()?))
                        })
                        .collect()
                })
                .unwrap_or_default();
            let surface = ss::flip_points(&outline, length);
            let runs: Vec<&JsonMap<String, Value>> = candidates
                .iter()
                .filter(|f| {
                    matches!(
                        f.get("kind").and_then(|v| v.as_str()),
                        Some("bore" | "centre_hole")
                    ) && !points_zr_of(f).is_empty()
                        && ss::shares_surface(&points_zr_of(f), &surface)
                })
                .collect();
            let covered_in_planned = candidates.iter().any(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .is_some_and(|fid| planned_ids.contains(fid))
                    && !points_zr_of(f).is_empty()
                    && ss::shares_surface(&points_zr_of(f), &surface)
            });
            if runs.is_empty() && !covered_in_planned {
                let zfid = zone
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                return Err(ScError::ValueError(format!(
                    "Setup 2 finds no bore of the back-end zone {zfid}."
                )));
            }
            for bore in runs {
                for rf in _run_features(&candidates, bore) {
                    if let Some(fid) = rf.get("feature_id").and_then(|v| v.as_str()) {
                        planned_ids.insert(fid.to_string());
                    }
                }
            }
        }
        return Ok(SecondSetupWork {
            planning_geometry: planning_geom,
            features: feats,
            target,
            planned_ids,
        });
    }

    let front = candidates
        .iter()
        .flat_map(points_zr_of)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let bores: Vec<&JsonMap<String, Value>> = candidates
        .iter()
        .filter(|f| {
            let ok_kind = matches!(
                f.get("kind").and_then(|v| v.as_str()),
                Some("bore" | "centre_hole")
            );
            let has_open_1 = f
                .get("openings")
                .and_then(|v| v.as_array())
                .is_some_and(|a| a.iter().any(|x| x.as_i64() == Some(1)));
            let pts = points_zr_of(f);
            let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            ok_kind && has_open_1 && (max_z - front).abs() < 1e-4
        })
        .collect();
    if bores.len() != 1 {
        return Err(ScError::ValueError(
            "Setup 2 needs one bore that opens at its front end.".to_string(),
        ));
    }
    for rf in _run_features(&candidates, bores[0]) {
        if let Some(fid) = rf.get("feature_id").and_then(|v| v.as_str()) {
            planned_ids.insert(fid.to_string());
        }
    }
    Ok(SecondSetupWork {
        planning_geometry: planning_geom,
        features: feats,
        target,
        planned_ids,
    })
}

// py: lathe_cam/v1_engine.py::_spindle_max_rpm @ 389533b4b99b
pub fn _spindle_max_rpm(machine: &JsonMap<String, Value>) -> ScResult<Option<f64>> {
    // py: no try; the error of machine_spindle_max_rpm raises.
    machine_spindle_max_rpm(machine).map(Some)
}

// py: lathe_cam/v1_engine.py::_second_setup_workholding @ d4afa33b8984
pub fn _second_setup_workholding(second: &SecondSetupInput) -> JsonMap<String, Value> {
    let grip = &second.grip;
    let grip_len = val_f64(grip.get("length_mm")).unwrap_or(0.0);
    if !grip.contains_key("soft_jaws") {
        let front_gap = val_f64(grip.get("front_gap_mm")).unwrap_or(0.0);
        let mut out = JsonMap::new();
        out.insert("type".to_string(), Value::String("3_jaw_chuck".to_string()));
        out.insert("jaws".to_string(), Value::String("soft".to_string()));
        out.insert(
            "jaw_kind".to_string(),
            grip.get("jaw_kind").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "grip_diameter_mm".to_string(),
            grip.get("diameter_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert("grip_length_mm".to_string(), Value::from(grip_len));
        out.insert(
            "stick_out_mm".to_string(),
            Value::from(py_round(second.length_mm - grip_len - front_gap, 6)),
        );
        out.insert(
            "grip_surface".to_string(),
            grip.get("surface")
                .cloned()
                .unwrap_or_else(|| Value::String("finished_od".to_string())),
        );
        if let Some(gm) = grip.get("grip_mode") {
            out.insert("grip_mode".to_string(), gm.clone());
        }
        if let Some(fg) = grip.get("front_gap_mm") {
            if grip.get("part_in_jaw_bore").and_then(|v| v.as_bool()) == Some(true) {
                out.insert("part_in_jaw_bore_mm".to_string(), fg.clone());
            } else {
                out.insert("thread_in_jaw_bore_mm".to_string(), fg.clone());
            }
        }
        out.insert("clamp_force_checked".to_string(), Value::Bool(false));
        return out;
    }
    let front_gap = val_f64(grip.get("front_gap_mm")).unwrap_or(0.0);
    let mut out = JsonMap::new();
    out.insert("type".to_string(), Value::String("3_jaw_chuck".to_string()));
    out.insert("jaws".to_string(), Value::String("soft".to_string()));
    out.insert(
        "jaw_kind".to_string(),
        grip.get("jaw_kind").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "grip_diameter_mm".to_string(),
        grip.get("diameter_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert("grip_length_mm".to_string(), Value::from(grip_len));
    out.insert(
        "stick_out_mm".to_string(),
        Value::from(py_round(second.length_mm - grip_len - front_gap, 6)),
    );
    out.insert(
        "grip_surface".to_string(),
        grip.get("surface")
            .cloned()
            .unwrap_or_else(|| Value::String("finished_od".to_string())),
    );
    out.insert(
        "soft_jaws".to_string(),
        grip.get("soft_jaws").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "grip_check".to_string(),
        second
            .grip_check
            .clone()
            .map(Value::Object)
            .unwrap_or(Value::Null),
    );
    out.insert(
        "clamp_force_checked".to_string(),
        Value::Bool(second.grip_check.is_some()),
    );
    if let Some(fg) = grip.get("front_gap_mm") {
        if grip.get("part_in_jaw_bore").and_then(|v| v.as_bool()) == Some(true) {
            out.insert("part_in_jaw_bore_mm".to_string(), fg.clone());
        } else {
            out.insert("thread_in_jaw_bore_mm".to_string(), fg.clone());
        }
    }
    if let Some(gm) = grip.get("grip_mode") {
        out.insert("grip_mode".to_string(), gm.clone());
    }
    if let Some(cd) = grip.get("contact_diameter_mm") {
        out.insert("contact_diameter_mm".to_string(), cd.clone());
    }
    out
}

// py: lathe_cam/v1_engine.py::_flipped_section @ c3e7990b6c09
pub fn _flipped_section(section: &TopoDS_Shape, length: f64) -> Option<TopoDS_Shape> {
    let mut mirror = gp_Trsf::new();
    let dir = gp_Dir::new(1.0, 0.0, 0.0).ok()?;
    let ax2 = gp_Ax2::new(&gp_Pnt::new(-length / 2.0, 0.0, 0.0), &dir).ok()?;
    mirror.SetMirror(&ax2).ok()?;
    let mut xform = BRepBuilderAPI_Transform::new(section, &mirror, true).ok()?;
    let flipped = xform.Shape().ok()?;
    let expected = revolved_volume(section).ok()?;
    let actual = revolved_volume(&flipped).ok()?;
    if (actual - expected).abs() > 1e-6 * expected.max(1.0) {
        return None;
    }
    Some(flipped)
}

fn parse_matrix4(frame: &JsonMap<String, Value>) -> ScResult<[[f64; 4]; 4]> {
    let arr = frame
        .get("source_to_canonical")
        .and_then(|v| v.as_array())
        .ok_or_else(|| ScError::ValueError("source_to_canonical missing".to_string()))?;
    if arr.len() != 4 {
        return Err(ScError::ValueError(
            "source_to_canonical must be 4x4".to_string(),
        ));
    }
    let mut out = [[0.0_f64; 4]; 4];
    for (r, row_v) in arr.iter().enumerate() {
        let row = row_v
            .as_array()
            .ok_or_else(|| ScError::ValueError("matrix row must be array".to_string()))?;
        if row.len() != 4 {
            return Err(ScError::ValueError(
                "matrix row must have 4 elements".to_string(),
            ));
        }
        for (c, val) in row.iter().enumerate() {
            out[r][c] = val.as_f64().ok_or_else(|| {
                ScError::ValueError("matrix entry must be finite float".to_string())
            })?;
        }
    }
    Ok(out)
}

fn mat4_mul(a: &[[f64; 4]; 4], b: &[[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut out = [[0.0_f64; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            out[i][j] = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}

pub(crate) fn mat4_inv(m: &[[f64; 4]; 4]) -> ScResult<[[f64; 4]; 4]> {
    let mut mat = sc_np::Array2::eye(4);
    for (i, row) in m.iter().enumerate() {
        for (j, &val) in row.iter().enumerate() {
            mat.set(i, j, val);
        }
    }
    let inv = linalg_inv(&mat).map_err(|e| ScError::ValueError(e.to_string()))?;
    let mut out = [[0.0_f64; 4]; 4];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, slot) in row.iter_mut().enumerate() {
            *slot = inv.get(i, j);
        }
    }
    Ok(out)
}

// py: lathe_cam/v1_engine.py::_second_setup_stock @ 1aefece05860
pub fn _second_setup_stock(
    carry: &TopoDS_Shape,
    frame1: &JsonMap<String, Value>,
    frame2: &JsonMap<String, Value>,
    final_features: &[JsonMap<String, Value>],
) -> ScResult<(JsonMap<String, Value>, f64)> {
    let m1 = parse_matrix4(frame1)?;
    let m2 = parse_matrix4(frame2)?;
    let matrix = mat4_mul(&m2, &mat4_inv(&m1)?);
    if (matrix[2][2] + 1.0).abs() > 1e-9
        || matrix[2][0].abs() > 1e-9
        || matrix[2][1].abs() > 1e-9
        || matrix[0][2].abs() > 1e-9
        || matrix[1][2].abs() > 1e-9
        || matrix[0][3].abs() > 1e-7
        || matrix[1][3].abs() > 1e-7
    {
        return Err(ScError::ValueError(
            "The turned-around frame is not the setup-1 frame turned about a radial axis."
                .to_string(),
        ));
    }
    let length = -matrix[2][3];
    let mut trsf = gp_Trsf::new();
    trsf.SetValues(
        matrix[0][0],
        matrix[0][1],
        matrix[0][2],
        matrix[0][3],
        matrix[1][0],
        matrix[1][1],
        matrix[1][2],
        matrix[1][3],
        matrix[2][0],
        matrix[2][1],
        matrix[2][2],
        matrix[2][3],
    )
    .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut xform = BRepBuilderAPI_Transform::new(carry, &trsf, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let shape = xform
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let text =
        breptools::WriteToString(&shape).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let sha = py_sha256_hex(text.as_bytes());
    let directory = area("second-setup")?;
    crate::work_dir::fs_create_dir_all(&directory)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let path = directory.join(format!("{sha}.brep"));
    crate::work_dir::fs_write(&path, text.as_bytes())
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    if let Some(sec) = section_of(Some(carry), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)) {
        if let Some(flipped) = _flipped_section(&sec, length) {
            // py: `register(shape, flipped, ...)` has no try (kind is the default 'stock').
            register(&shape, &flipped, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), "stock")?;
        }
    }
    let radius = final_features
        .iter()
        .filter(|f| f.get("side").and_then(|v| v.as_str()) == Some("od"))
        .flat_map(points_zr_of)
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut spec = JsonMap::new();
    spec.insert("kind".to_string(), Value::String("brep".to_string()));
    spec.insert(
        "path".to_string(),
        Value::String(path.to_string_lossy().to_string()),
    );
    spec.insert("sha256".to_string(), Value::String(sha));
    spec.insert("radius_mm".to_string(), Value::from(radius));
    spec.insert("z_min_mm".to_string(), Value::from(-length));
    spec.insert("z_max_mm".to_string(), Value::from(0.0));
    spec.insert(
        "frame_id".to_string(),
        Value::String("original_step".to_string()),
    );
    Ok((spec, length))
}

// py: lathe_cam/v1_engine.py::_corner_point @ 2adc86063401
pub fn _corner_point(item: &JsonMap<String, Value>) -> Option<(f64, f64)> {
    let pts = points_zr_of(item);
    if pts.len() == 3 {
        return Some(pts[1]);
    }
    let z = val_f64(item.get("corner_z_mm"))?;
    let d = val_f64(item.get("corner_diameter_mm"))?;
    Some((z, d / 2.0))
}

// py: lathe_cam/v1_engine.py::_second_setup_sub_ids @ d1abf1e91541
pub fn _second_setup_sub_ids<'a>(
    sub_features: impl IntoIterator<Item = &'a JsonMap<String, Value>>,
    final_features: &[JsonMap<String, Value>],
    length: f64,
) -> IndexMap<String, Vec<String>> {
    let mut mapped = IndexMap::new();
    for feature in sub_features {
        let Some(fid) = feature.get("feature_id").and_then(|v| v.as_str()) else {
            continue;
        };
        let points = ss::flip_points(&points_zr_of(feature), length);
        let matches: Vec<String> = final_features
            .iter()
            .filter(|f| ss::shares_surface(&points, &points_zr_of(f)))
            .filter_map(|f| {
                f.get("feature_id")
                    .and_then(|v| v.as_str())
                    .map(String::from)
            })
            .collect();
        mapped.insert(fid.to_string(), matches);
    }
    mapped
}

// py: lathe_cam/v1_engine.py::_run_second_setup @ aa53211695e9
#[allow(clippy::too_many_arguments)]
pub fn _run_second_setup(
    step_path: &str,
    request: &JsonMap<String, Value>,
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    mut progress: Option<&mut (dyn FnMut(&str, f64) -> Result<(), V1ControlError> + '_)>,
    output_dir: Option<&Path>,
    split: &SplitState,
    carry: &TopoDS_Shape,
    max_tier: Option<i64>,
    cache: &mut V1Cache,
    regions: Option<&JsonMap<String, Value>>,
    corner_residuals: &[Vec<Edge>],
    reference_regions: Option<&JsonMap<String, Value>>,
    as_made_loops: Option<&[Vec<Edge>]>,
    handoff: &[JsonMap<String, Value>],
    final_faces_out: &mut Option<IndexMap<String, Vec<i64>>>,
) -> Result<bool, V1ControlError> {
    let found = split
        .found
        .as_ref()
        .ok_or_else(|| ScError::ValueError("split.found missing".to_string()))?;
    let base_geom = cache
        .geometry
        .as_ref()
        .ok_or_else(|| ScError::ValueError("cache.geometry missing".to_string()))?
        .clone();
    let canonical_key = (
        base_geom.source_sha256.clone().unwrap_or_default(),
        format!("{:?}", found),
        !split.reverse,
    );
    if !cache.canonical.contains_key(&canonical_key) {
        let built = _canonical_geometry(&base_geom, found, !split.reverse)?;
        cache.canonical.insert(canonical_key.clone(), built);
    }
    let frame2 = cache.canonical[&canonical_key].1.clone();
    let frame1 = result
        .get("part_frame")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let (mut stock, length) = _second_setup_stock(carry, &frame1, &frame2, &split.final_features)?;
    if let Some(ref hg) = split.hex_geometry {
        if let Some(hr) = val_f64(hg.get("radius_mm")) {
            let cur_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
            stock.insert("radius_mm".to_string(), Value::from(cur_r.max(hr)));
        }
    } else if result
        .get("stock")
        .and_then(|s| s.get("radial_allowance_mm"))
        .and_then(Value::as_f64)
        .is_some_and(|r| r <= 1e-9)
    {
        stock.insert("allow_as_supplied_od".to_string(), Value::Bool(true));
    }
    let mut zone = split.zone.clone();
    let grip = &split.grip;
    let layout = split.layout.as_ref();
    if let Some(ref mut z) = zone {
        if z.get("kind").and_then(|v| v.as_str()) == Some("through") {
            let throat = val_f64(z.get("throat_mm")).unwrap_or(0.0);
            if let Some(drilled_r) = split.setup1_drilled_radius_mm {
                if drilled_r < throat {
                    z.insert("throat_mm".to_string(), Value::from(drilled_r));
                }
            }
            let final_throat = val_f64(z.get("throat_mm")).unwrap_or(0.0);
            stock.insert("inner_radius_mm".to_string(), Value::from(final_throat));
        }
    } else if let Some(out_inner) = split
        .outside
        .as_ref()
        .and_then(|o| val_f64(o.get("inner_radius_mm")))
        .filter(|&r| r > 0.0)
    {
        stock.insert("inner_radius_mm".to_string(), Value::from(out_inner));
    }

    let mut extra = 0.0_f64;
    if let Some(lay) = layout {
        extra = val_f64(lay.get("side_2_mm")).unwrap_or(0.0);
        stock.insert("z_max_mm".to_string(), Value::from(extra));
        if let Some(br) = lay.get("bar_radius_mm") {
            stock.insert("radius_mm".to_string(), br.clone());
        }
    }
    if let Some(reg) = regions {
        stock.insert(
            "regions".to_string(),
            Value::Object(ss::flip_regions(reg, length)),
        );
    }
    if let Some(ref_reg) = reference_regions {
        let reference = if corner_residuals.is_empty() {
            ref_reg.clone()
        } else {
            ss::with_residuals(ref_reg, corner_residuals)?
        };
        stock.insert(
            "reference_regions".to_string(),
            Value::Object(ss::flip_regions(&reference, length)),
        );
    }

    let mut planning_fill: Vec<Vec<(f64, f64)>> = Vec::new();
    if layout.is_some() {
        planning_fill.extend(split.planning_fill.iter().cloned());
    }
    if let Some(ref z) = zone {
        if let Some(zf) = ss::setup2_planning_fill(z)? {
            planning_fill.push(zf);
        }
    }
    let flipped_as_made = as_made_loops
        .filter(|l| !l.is_empty())
        .map(|l| ss::flip_edge_loops(l, length))
        .unwrap_or_default();
    let thread_zones: Vec<JsonMap<String, Value>> = result
        .get("verification")
        .and_then(|v| v.as_object())
        .and_then(|v| v.get("thread_zones"))
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let carried = carried_thread_zones(&thread_zones, length)?;

    let stock_r = val_f64(stock.get("radius_mm")).unwrap_or(0.0);
    let grip_len = val_f64(grip.get("length_mm")).unwrap_or(0.0);
    let mut stock_row = JsonMap::new();
    stock_row.insert(
        "form".to_string(),
        Value::String("setup_1_part".to_string()),
    );
    stock_row.insert(
        "diameter_mm".to_string(),
        Value::from(py_round(2.0 * stock_r, 6)),
    );
    stock_row.insert(
        "length_mm".to_string(),
        Value::from(py_round(length + extra, 6)),
    );
    stock_row.insert("grip_mm".to_string(), Value::from(grip_len));
    stock_row.insert("parting_allowance_mm".to_string(), Value::from(0.0));
    stock_row.insert("radial_allowance_mm".to_string(), Value::from(0.0));
    stock_row.insert("face_allowance_mm".to_string(), Value::from(0.0));

    let program_offset = result
        .get("programs")
        .and_then(|v| v.as_array())
        .map(|a| a.len() as i64)
        .unwrap_or(0);
    let op_offset = result
        .get("operations")
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);

    let mut second = SecondSetupInput {
        found: found.clone(),
        reverse: !split.reverse,
        program_offset,
        op_offset,
        stock,
        stock_row,
        grip: grip.clone(),
        grip_check: None,
        length_mm: length,
        planning_fill,
        zone,
        zones: split.zones.clone(),
        bore_zones: split.bore_zones.clone(),
        outside: split.outside.clone(),
        sawn_layout: layout.cloned(),
        part_changes: split.part_changes.clone(),
        modeled_threads: split.setup2_threads.clone(),
        carried_thread_zones: carried,
        as_made_loops: flipped_as_made,
        features: IndexMap::new(),
    };

    let reliefs: Vec<JsonMap<String, Value>> = split
        .part_changes
        .iter()
        .filter(|g| {
            g.get("setup").and_then(|v| v.as_str()) == Some("second_setup")
                && g.get("kind").and_then(|v| v.as_str()) == Some("relief_groove")
        })
        .cloned()
        .collect();
    let as_made_corners_failed = as_made_loops.is_none();

    let mut sub_request = request.clone();
    sub_request.insert("threads".to_string(), Value::Array(Vec::new()));
    if let Some(Value::Object(opts)) = sub_request.get_mut("options") {
        opts.shift_remove("centre_hole");
    }
    let mut ids_map = JsonMap::new();
    ids_map.insert(
        "engine_version".to_string(),
        Value::String(ENGINE_VERSION.to_string()),
    );
    ids_map.insert("verdict".to_string(), Value::String("blocked".to_string()));
    let mut sub = empty_result(&ids_map);
    if let Some(rsha) = result.get("request_sha256") {
        sub.insert("request_sha256".to_string(), rsha.clone());
    }
    let flipped_in_handoff: Vec<JsonMap<String, Value>> = handoff
        .iter()
        .map(|ho| {
            let mut flipped = ho.clone();
            if let (Some(z0), Some(z1)) = (val_f64(ho.get("z0_mm")), val_f64(ho.get("z1_mm"))) {
                let pts = ss::flip_points(&[(z0, 0.0), (z1, 0.0)], length);
                flipped.insert("z0_mm".to_string(), Value::from(pts[0].0.min(pts[1].0)));
                flipped.insert("z1_mm".to_string(), Value::from(pts[0].0.max(pts[1].0)));
            }
            let next_end = match ho.get("end").and_then(|v| v.as_str()) {
                Some("front") => "back",
                Some("back") => "front",
                other => other.unwrap_or("back"),
            };
            flipped.insert("end".to_string(), Value::String(next_end.to_string()));
            flipped
        })
        .collect();
    let mut sub_side = RunSideState::default();
    let mut sub_opts = RunOptions {
        max_tier,
        cache: Some(cache),
        second: Some(&mut second),
        handoff: flipped_in_handoff,
        reverse: false,
        jaw_clearance: 0.0,
        deadline: None,
    };
    _run(
        step_path,
        &sub_request,
        &mut sub,
        &mut sub_side,
        progress.as_deref_mut(),
        output_dir,
        &mut sub_opts,
        None,
        None,
        None,
        split.centre_hole.as_deref(),
        &reliefs,
        corner_residuals,
    )?;

    let setup1_id = result
        .get("setups")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|s| s.as_object())
        .and_then(|s| s.get("setup_id"))
        .and_then(|v| v.as_str())
        .unwrap_or("turning")
        .to_string();
    let res_ver = result
        .get("verification")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let sub_ver = sub
        .get("verification")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let sub_has_ops = sub
        .get("operations")
        .and_then(|v| v.as_array())
        .is_some_and(|a| !a.is_empty());
    let setup_checks = vec![
        _setup_check(
            &setup1_id,
            &res_ver,
            _setup_1_scope(split),
            "declared_stock",
            None,
        ),
        _setup_check(
            ss::SETUP_ID,
            &sub_ver,
            SETUP_2_SCOPE,
            if regions.is_some() {
                "setup_1_checked_part"
            } else {
                "setup_1_nc_stock"
            },
            if sub_has_ops {
                None
            } else {
                Some("setup_2_planning_stopped")
            },
        ),
    ];
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "setups".to_string(),
            Value::Array(setup_checks.iter().cloned().map(Value::Object).collect()),
        );
    }

    let sub_ids = _second_setup_sub_ids(second.features.values(), &split.final_features, length);
    let mut own: Vec<JsonMap<String, Value>> = sub
        .get("blockers")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_object().cloned())
                .filter(|b| {
                    b.get("code").and_then(|c| c.as_str()) != Some("milling_handoff_pending")
                })
                .collect()
        })
        .unwrap_or_default();
    for blocker in &mut own {
        let mut mapped_fids: Vec<String> = Vec::new();
        if let Some(arr) = blocker.get("feature_ids").and_then(|v| v.as_array()) {
            for f in arr {
                if let Some(fid) = f.as_str() {
                    if let Some(targets) = sub_ids.get(fid).filter(|v| !v.is_empty()) {
                        for t in targets {
                            if !mapped_fids.contains(t) {
                                mapped_fids.push(t.clone());
                            }
                        }
                    } else if !mapped_fids.iter().any(|s| s == fid) {
                        mapped_fids.push(fid.to_string());
                    }
                }
            }
        }
        blocker.insert(
            "feature_ids".to_string(),
            Value::Array(mapped_fids.into_iter().map(Value::String).collect()),
        );
    }

    let existing_proc: BTreeSet<String> = result
        .get("tools_to_procure")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|p| {
                    p.as_object()
                        .and_then(|o| o.get("tool"))
                        .and_then(|v| v.as_str())
                        .map(String::from)
                })
                .collect()
        })
        .unwrap_or_default();
    if let Some(sub_proc) = sub.get("tools_to_procure").and_then(|v| v.as_array()) {
        for p in sub_proc {
            let tool = p
                .as_object()
                .and_then(|o| o.get("tool"))
                .and_then(|v| v.as_str())
                .unwrap_or("");
            if !existing_proc.contains(tool) {
                push_json_array_item(result, "tools_to_procure", p.clone());
            }
        }
    }
    let sub_warns: Vec<JsonMap<String, Value>> = sub
        .get("warnings")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    _add_warnings(result, &sub_warns);

    for ho in &sub_side.handoffs {
        let mut flipped = ho.clone();
        if let (Some(z0), Some(z1)) = (val_f64(ho.get("z0_mm")), val_f64(ho.get("z1_mm"))) {
            let pts = ss::flip_points(&[(z0, 0.0), (z1, 0.0)], length);
            let fz0 = pts[0].0.min(pts[1].0);
            let fz1 = pts[0].0.max(pts[1].0);
            flipped.insert("z0_mm".to_string(), Value::from(fz0));
            flipped.insert("z1_mm".to_string(), Value::from(fz1));
        }
        let next_end = match ho.get("end").and_then(|v| v.as_str()) {
            Some("front") => "back",
            Some("back") => "front",
            other => other.unwrap_or("back"),
        };
        flipped.insert("end".to_string(), Value::String(next_end.to_string()));
        if let Some(arr) = ho.get("feature_ids").and_then(|v| v.as_array()) {
            let mut mapped_fids: Vec<String> = Vec::new();
            for f in arr {
                if let Some(fid) = f.as_str() {
                    if let Some(targets) = sub_ids.get(fid).filter(|v| !v.is_empty()) {
                        for t in targets {
                            if !mapped_fids.contains(t) {
                                mapped_fids.push(t.clone());
                            }
                        }
                    } else if !mapped_fids.iter().any(|s| s == fid) {
                        mapped_fids.push(fid.to_string());
                    }
                }
            }
            flipped.insert(
                "feature_ids".to_string(),
                Value::Array(mapped_fids.into_iter().map(Value::String).collect()),
            );
        }
        side.handoffs.push(flipped);
    }

    if !own.is_empty() && !sub_has_ops {
        for key in ["operations", "programs", "setups", "tools"] {
            result.insert(key.to_string(), Value::Array(Vec::new()));
        }
        if let Some(Value::Object(dq)) = result.get_mut("data_quality") {
            dq.insert("tool_source".to_string(), Value::Null);
        }
        if let Some(Value::Array(feats)) = result.get_mut("features") {
            for f in feats.iter_mut() {
                if let Some(obj) = f.as_object_mut() {
                    obj.insert("covered_by".to_string(), Value::Array(Vec::new()));
                }
            }
        }
        let mut kept_blks: Vec<Value> = result
            .get("blockers")
            .and_then(|v| v.as_array())
            .map(|a| {
                a.iter()
                    .filter(|b| {
                        b.as_object()
                            .and_then(|o| o.get("code"))
                            .and_then(|c| c.as_str())
                            == Some("milling_handoff_pending")
                    })
                    .cloned()
                    .collect()
            })
            .unwrap_or_default();
        kept_blks.extend(own.into_iter().map(Value::Object));
        result.insert("blockers".to_string(), Value::Array(kept_blks));
        return Ok(false);
    }

    for b in &own {
        push_json_array_item(result, "blockers", Value::Object(b.clone()));
    }
    if own.is_empty() {
        _merge_second_setup(
            result,
            side,
            &mut sub,
            &mut sub_side,
            split,
            &second,
            &sub_ids,
            as_made_corners_failed,
            final_faces_out,
        )?;
        let open_setups: Vec<String> = setup_checks
            .iter()
            .filter(|c| c.get("result").and_then(|v| v.as_str()) != Some("pass"))
            .filter_map(|c| c.get("setup_id").and_then(|v| v.as_str()).map(String::from))
            .collect();
        let has_blks = result
            .get("blockers")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty());
        if !open_setups.is_empty() && !has_blks {
            _block(
                result,
                "verification_unresolved",
                Some(&format!(
                    "The checks of this setup did not all pass: {}.",
                    open_setups.join(", ")
                )),
                &[],
                None,
                None,
                None,
            )?;
        }
    }
    Ok(true)
}

// py: lathe_cam/v1_engine.py::_setup1_corner_specs @ c1c0afa3a81f
pub fn _setup1_corner_specs(
    specs: &[JsonMap<String, Value>],
    split: &SplitState,
) -> Vec<JsonMap<String, Value>> {
    let mut out: Vec<JsonMap<String, Value>> = if let Some(ref lay) = split.layout {
        specs
            .iter()
            .filter(|spec| !sb::jaw_corner(spec, lay))
            .cloned()
            .collect()
    } else {
        specs.to_vec()
    };
    let later: Vec<(f64, f64)> = split
        .part_changes
        .iter()
        .filter(|g| g.get("setup").and_then(|v| v.as_str()) == Some("second_setup"))
        .filter_map(|g| Some((val_f64(g.get("z0_mm"))?, val_f64(g.get("z1_mm"))?)))
        .collect();
    if !later.is_empty() {
        out.retain(|spec| {
            let poly = spec
                .get("region_polygon_zr")
                .and_then(|v| v.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(|p| {
                            let pair = p.as_array()?;
                            Some((pair.first()?.as_f64()?, pair.get(1)?.as_f64()?))
                        })
                        .collect::<Vec<_>>()
                })
                .unwrap_or_default();
            !later.iter().any(|&(z0, z1)| {
                !poly.is_empty() && poly.iter().all(|p| z0 - 1e-6 <= p.0 && p.0 <= z1 + 1e-6)
            })
        });
    }
    out
}

// py: lathe_cam/v1_engine.py::_planned_tools @ f0375ac5f476
pub fn _planned_tools(
    planned_run: &JsonMap<String, Value>,
) -> ScResult<IndexMap<String, ToolContract>> {
    let res_val = planned_run
        .get("manufacturing_job")
        .and_then(|v| v.as_object())
        .and_then(|j| j.get("resources"))
        .ok_or_else(|| ScError::ValueError("manufacturing_job.resources missing".to_string()))?;
    let resources = ManufacturingResources::from_dict(res_val)?;
    Ok(resources
        .tools
        .into_iter()
        .map(|t| (t.tool_id.clone(), t))
        .collect())
}

// py: lathe_cam/v1_engine.py::_corner_loops @ c51550dea350
pub fn _corner_loops(
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    stock: Option<&TopoDS_Shape>,
) -> Option<Vec<Vec<Edge>>> {
    if specs.is_empty() {
        return Some(Vec::new());
    }
    let tools_hm: HashMap<String, ToolContract> =
        tools.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
    let loops = ss::corner_residuals(specs, &tools_hm).ok()?;
    if !loops.is_empty() {
        if let Some(st) = stock {
            return Some(ss::held_residuals(&loops, st));
        }
    }
    Some(loops)
}

// py: lathe_cam/v1_engine.py::_as_made_corners @ 1b465ee588ba
pub fn _as_made_corners(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    stock: Option<&TopoDS_Shape>,
) {
    let Some(ref mut state) = side.as_made else {
        return;
    };
    match _corner_loops(specs, tools, stock) {
        None => {
            result.insert("_as_made_corners_failed".to_string(), Value::Bool(true));
        }
        Some(loops) => {
            state.loops.extend(loops);
        }
    }
}

// py: lathe_cam/v1_engine.py::_corner_residuals @ b88cd3462d03
pub fn _corner_residuals(
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    stock: &TopoDS_Shape,
) -> ScResult<Vec<Vec<Edge>>> {
    let tools_hm: HashMap<String, ToolContract> =
        tools.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
    let loops = ss::corner_residuals(specs, &tools_hm)?;
    Ok(ss::held_residuals(&loops, stock))
}

// py: lathe_cam/v1_engine.py::_add_warnings @ c746c444e66c
pub fn _add_warnings(result: &mut JsonMap<String, Value>, warnings: &[JsonMap<String, Value>]) {
    let mut seen: BTreeSet<(Option<String>, Option<String>)> = result
        .get("warnings")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|w| {
                    let o = w.as_object()?;
                    Some((
                        o.get("code").and_then(|v| v.as_str()).map(String::from),
                        o.get("message").and_then(|v| v.as_str()).map(String::from),
                    ))
                })
                .collect()
        })
        .unwrap_or_default();
    for warning in warnings {
        let key = (
            warning
                .get("code")
                .and_then(|v| v.as_str())
                .map(String::from),
            warning
                .get("message")
                .and_then(|v| v.as_str())
                .map(String::from),
        );
        if seen.insert(key) {
            push_json_array_item(result, "warnings", Value::Object(warning.clone()));
        }
    }
}

// py: lathe_cam/v1_engine.py::_append_setup_2_view @ f6792fb15f05
pub fn _append_setup_2_view(
    result: &mut JsonMap<String, Value>,
    side: &mut RunSideState,
    output_dir: Option<&Path>,
) {
    let Some(second) = side.view_2d_second.take() else {
        return;
    };
    let Some(dir) = output_dir else {
        return;
    };
    let index = result
        .get("files")
        .and_then(|v| v.as_array())
        .and_then(|arr| {
            arr.iter().position(|f| {
                f.as_object()
                    .and_then(|o| o.get("name"))
                    .and_then(|v| v.as_str())
                    == Some(VIEW2D_FILE_NAME)
            })
        });
    let Some(idx) = index else {
        return;
    };
    let path = dir.join(VIEW2D_FILE_NAME);
    let Ok(bytes) = std::fs::read(&path) else {
        return;
    };
    let Ok(first_data) = serde_json::from_slice::<JsonMap<String, Value>>(&bytes) else {
        return;
    };
    let Some(second_data) = second.get("data").and_then(|v| v.as_object()) else {
        return;
    };
    let gap_s = val_f64(second.get("gap_s")).unwrap_or(0.0);
    let first_setup_id = result
        .get("setups")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|s| s.as_object())
        .and_then(|s| s.get("setup_id"))
        .and_then(|v| v.as_str())
        .unwrap_or("turning");
    let merged = append_setup(
        &first_data,
        second_data,
        gap_s,
        first_setup_id,
        ss::SETUP_ID,
    );
    let (entry, payload) = view_file(&merged);
    if std::fs::write(&path, &payload).is_ok() {
        if let Some(Value::Array(files)) = result.get_mut("files") {
            files[idx] = Value::Object(entry);
        }
    }
}

// py: lathe_cam/v1_engine.py::_setup_check @ e7700d06eee5
pub fn _setup_check(
    setup_id: &str,
    verification: &JsonMap<String, Value>,
    scope: &str,
    start_stock: &str,
    reason: Option<&str>,
) -> JsonMap<String, Value> {
    let norm = |v: Option<&str>| -> &'static str {
        match v {
            Some("pass") => "pass",
            Some("fail") => "fail",
            _ => "not_checked",
        }
    };
    let mut checks = JsonMap::new();
    let svs_r = norm(
        verification
            .get("stock_vs_step")
            .and_then(|v| v.as_object())
            .and_then(|m| m.get("result"))
            .and_then(|v| v.as_str()),
    );
    let col_r = norm(
        verification
            .get("collisions")
            .and_then(|v| v.as_object())
            .and_then(|m| m.get("result"))
            .and_then(|v| v.as_str()),
    );
    let trv_r = norm(verification.get("travel_limits").and_then(|v| v.as_str()));
    let spn_r = norm(verification.get("spindle_limits").and_then(|v| v.as_str()));
    let nc_r = norm(
        verification
            .get("independent_nc_replay")
            .and_then(|v| v.as_str()),
    );
    checks.insert(
        "stock_vs_step".to_string(),
        Value::String(svs_r.to_string()),
    );
    checks.insert("collisions".to_string(), Value::String(col_r.to_string()));
    checks.insert(
        "travel_limits".to_string(),
        Value::String(trv_r.to_string()),
    );
    checks.insert(
        "spindle_limits".to_string(),
        Value::String(spn_r.to_string()),
    );
    checks.insert(
        "independent_nc_replay".to_string(),
        Value::String(nc_r.to_string()),
    );

    let fast = verification
        .get("fast_check")
        .is_some_and(|v| v.is_object());
    let pairs = [
        ("stock_vs_step", svs_r),
        ("collisions", col_r),
        ("travel_limits", trv_r),
        ("spindle_limits", spn_r),
        ("independent_nc_replay", nc_r),
    ];
    let ran = pairs.iter().any(|(_, v)| *v != "not_checked");
    let open_checks: Vec<&str> = pairs
        .iter()
        .filter(|(_, v)| *v == "not_checked")
        .map(|(k, _)| *k)
        .collect();
    let needed: Vec<&str> = open_checks
        .iter()
        .copied()
        .filter(|&name| !(fast && name == "independent_nc_replay"))
        .collect();
    let res_str = if pairs.iter().any(|(_, v)| *v == "fail") {
        "fail"
    } else if !needed.is_empty() || !ran {
        "not_checked"
    } else {
        "pass"
    };

    let mut entry = JsonMap::new();
    entry.insert("setup_id".to_string(), Value::String(setup_id.to_string()));
    entry.insert("result".to_string(), Value::String(res_str.to_string()));
    entry.insert(
        "method".to_string(),
        if ran {
            Value::String(
                if fast {
                    "fast_2d_section_check_of_planned_motion"
                } else {
                    "nc_stock_replay"
                }
                .to_string(),
            )
        } else {
            Value::Null
        },
    );
    entry.insert("scope".to_string(), Value::String(scope.to_string()));
    entry.insert(
        "start_stock".to_string(),
        Value::String(start_stock.to_string()),
    );
    entry.insert("checks".to_string(), Value::Object(checks));
    entry.insert(
        "not_checked".to_string(),
        Value::Array(
            open_checks
                .into_iter()
                .map(|s| Value::String(s.to_string()))
                .collect(),
        ),
    );
    if let Some(r) = reason {
        entry.insert("reason".to_string(), Value::String(r.to_string()));
    }
    if ran {
        for key in ["stock_vs_step", "collisions", "fast_check"] {
            if let Some(v) = verification.get(key).filter(|v| v.is_object()) {
                entry.insert(key.to_string(), v.clone());
            }
        }
    }
    entry
}

// py: lathe_cam/v1_engine.py::_setup_1_scope @ 1977afe3ca97
pub fn _setup_1_scope(split: &SplitState) -> &'static str {
    if split.layout.is_some() {
        "setup_1_slice_with_filled_jaw_zone"
    } else {
        "setup_1_part_with_filled_back_zone"
    }
}

// py: lathe_cam/v1_engine.py::_setup_checks_without_setup_2 @ bca45dad1948
pub fn _setup_checks_without_setup_2(result: &mut JsonMap<String, Value>, split: &SplitState) {
    let ver_snap = result
        .get("verification")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let empty = JsonMap::new();
    let setups = vec![
        Value::Object(_setup_check(
            "turning",
            &ver_snap,
            _setup_1_scope(split),
            "declared_stock",
            None,
        )),
        Value::Object(_setup_check(
            ss::SETUP_ID,
            &empty,
            SETUP_2_SCOPE,
            "setup_1_part",
            Some("setup_1_not_verified"),
        )),
    ];
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert("setups".to_string(), Value::Array(setups));
    }
}

// py: lathe_cam/v1_engine.py::_one_setup_check @ 372c406260b2
pub fn _one_setup_check(result: &mut JsonMap<String, Value>) {
    let setup_id = {
        let Some(ver) = result.get("verification").and_then(|v| v.as_object()) else {
            return;
        };
        if ver.contains_key("setups") {
            return;
        }
        let Some(setups) = result.get("setups").and_then(|v| v.as_array()) else {
            return;
        };
        if setups.len() != 1 {
            return;
        }
        setups[0]
            .as_object()
            .and_then(|s| s.get("setup_id"))
            .and_then(|v| v.as_str())
            .unwrap_or("turning")
            .to_string()
    };
    let ver_snap = result
        .get("verification")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    let svs_scope = ver_snap
        .get("stock_vs_step")
        .and_then(|v| v.as_object())
        .and_then(|m| m.get("scope"))
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty());
    let has_fast = ver_snap.get("fast_check").is_some_and(|v| !v.is_null());
    let scope = if !has_fast {
        svs_scope.unwrap_or("turning_target_of_one_setup")
    } else {
        "turning_target_of_one_setup"
    };
    let entry = _setup_check(&setup_id, &ver_snap, scope, "declared_stock", None);
    if let Some(Value::Object(ver)) = result.get_mut("verification") {
        ver.insert(
            "setups".to_string(),
            Value::Array(vec![Value::Object(entry)]),
        );
    }
}

// py: lathe_cam/v1_engine.py::_final_feature_faces @ 3b0f7ec3f3eb
pub fn _final_feature_faces(
    final_features: &[JsonMap<String, Value>],
    face_rows: &[(JsonMap<String, Value>, Vec<i64>)],
) -> IndexMap<String, Vec<i64>> {
    let same = |f: &JsonMap<String, Value>, g: &JsonMap<String, Value>| -> bool {
        if f.get("kind") != g.get("kind") || f.get("side") != g.get("side") {
            return false;
        }
        let a = points_zr_of(f);
        let b = points_zr_of(g);
        if !a.is_empty() || !b.is_empty() {
            return a.len() == b.len()
                && a.iter()
                    .zip(b.iter())
                    .all(|(p, q)| sc_py::py_hypot(p.0 - q.0, p.1 - q.1) < 1e-6);
        }
        let f_pre = f
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .split(':')
            .next()
            .unwrap_or("");
        let g_pre = g
            .get("feature_id")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .split(':')
            .next()
            .unwrap_or("");
        let f_edges: BTreeSet<String> = f
            .get("source_edges")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|e| e.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        let g_edges: BTreeSet<String> = g
            .get("source_edges")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|e| e.as_str().map(String::from))
                    .collect()
            })
            .unwrap_or_default();
        f_pre == g_pre
            && f_edges == g_edges
            && ["z0_mm", "z1_mm"].iter().all(|k| {
                (val_f64(f.get(*k)).unwrap_or(0.0) - val_f64(g.get(*k)).unwrap_or(0.0)).abs() < 1e-6
            })
    };

    let mut mapped = IndexMap::new();
    for final_f in final_features {
        let Some(fid) = final_f.get("feature_id").and_then(|v| v.as_str()) else {
            continue;
        };
        let mut exact: Option<Vec<i64>> = face_rows
            .iter()
            .find(|(feat, _)| same(final_f, feat))
            .map(|(_, faces)| faces.clone());
        let pts = points_zr_of(final_f);
        if exact.is_none() && !pts.is_empty() {
            let mut fset: BTreeSet<i64> = BTreeSet::new();
            for (feat, faces) in face_rows {
                let ffid = feat
                    .get("feature_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                if ffid.starts_with("profile:")
                    && feat.get("side") == final_f.get("side")
                    && ss::shares_surface(&pts, &points_zr_of(feat))
                {
                    for &f in faces {
                        fset.insert(f);
                    }
                }
            }
            exact = Some(fset.into_iter().collect());
        }
        mapped.insert(fid.to_string(), exact.unwrap_or_default());
    }
    mapped
}
