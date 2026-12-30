//! Typed ClearNC Tooling & Workholding Adapter for D2O's live Milling and Lathe catalogs.
//!
//! Translates D2O's live `milling_magazine_plan`, `OwnedCutters`, `milling_placement` (vise jaws,
//! strap clamps, two-clamping M00 `clamp_swap`, soft jaws, active `G52` shifts, table rotations,
//! datum lines), and `d2o-lathe-engine::result_v1` tools/setups/chuck/tailstock into typed,
//! serializable ClearNC specs — preserving decoupled `tool_number` (`T`), `length_offset` (`H`),
//! and `diameter_offset` (`D`).

use std::collections::{BTreeMap, HashMap, HashSet};

use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Decoupled controller tool & offset numbers (`T{tool_number}`, `H{length_offset}`, `D{diameter_offset}`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ClearncToolOffset {
    pub tool_number: usize,
    pub length_offset: usize,
    pub diameter_offset: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pocket: Option<usize>,
}

/// Typed 3-axis VMC tool definition mapped from D2O's live milling program & ATC magazine plan.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncMillToolSpec {
    /// Sanitized ClearNC identifier (e.g. `t01_flat_10mm`).
    pub key: String,
    /// Original D2O catalog / assembly ID.
    pub catalog_id: String,
    pub label: String,
    /// ClearNC tool type (`flat_end_mill`, `ball_end_mill`, `face_mill`, `twist_drill`,
    /// `spot_drill`, `tap`, `thread_mill`, `chamfer_mill`, `corner_rounding_mill`, `reamer`,
    /// `bore_head`).
    pub clearnc_type: String,
    pub dia_mm: f64,
    pub flutes: u32,
    pub flute_len_mm: f64,
    pub reach_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub teeth: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub comp_mode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shank_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_ref: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_step_over_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coolant_type: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cut_width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pilot_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_feed_mm_min: Option<f64>,
    pub center_cutting: bool,
    pub offset: ClearncToolOffset,
}

/// One strap clamp keep-out box mapped from D2O `milling_placement` (honoring 2-clamping M00 swaps).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncClampSpec {
    pub name: String,
    pub x_min_mm: f64,
    pub x_max_mm: f64,
    pub y_min_mm: f64,
    pub y_max_mm: f64,
    pub z_top_mm: f64,
    /// 1 = initial clamping, 2 = post-M00 swap clamping.
    pub clamping_stage: u8,
    /// Optional protruding threaded stud / flange nut top Z (above Z0).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stud_z_top_mm: Option<f64>,
    /// Optional distance from part-bite tip back to stud center (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stud_offset_mm: Option<f64>,
    /// Optional outer diameter of protruding stud + flange nut/washer (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stud_dia_mm: Option<f64>,
}

/// One locating dowel pin for `dowel_subplate` workholding mapped from `milling_placement.dowels`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncDowelPinSpec {
    pub name: String,
    pub x_mm: f64,
    pub y_mm: f64,
    pub dia_mm: f64,
    pub height_mm: f64,
}

/// One 3D under-part support block (parallel, riser, or machinist jack) beneath the workpiece.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncUnderSupportSpec {
    /// `"parallel"`, `"riser"`, or `"support"`.
    pub kind: String,
    pub name: String,
    pub x_mm: f64,
    pub y_mm: f64,
    pub sx_mm: f64,
    pub sy_mm: f64,
    pub z_top_mm: f64,
    pub height_mm: f64,
}

/// Typed soft-jaw pocket specification mapped from `milling_placement.soft_jaws`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncSoftJawSpec {
    /// `"rect"`, `"circle"`, or custom contour name when cleanly representable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pocket_shape: Option<String>,
    pub pocket_depth_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pocket_size_mm: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_jaw_tool: Option<String>,
    /// Optional explicit 2D pocket outline vertices in setup-local XY.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub contour_pts: Vec<[f64; 2]>,
}

/// Vise workholding geometry mapped from D2O `milling_placement`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncViseSpec {
    pub jaw_width_mm: f64,
    pub jaw_height_mm: f64,
    pub jaw_grip_z_mm: f64,
    pub fixed_jaw_y_mm: f64,
    pub movable_jaw_y_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallels_mm: Option<f64>,
    pub soft_jaws: bool,
}

/// Complete setup workholding + datum + G52 shift contract for one 3-axis VMC setup.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncMillWorkholding {
    /// `"vise"`, `"soft_jaws"`, `"strap_clamps"`, `"toe_clamps"`, `"dowel_subplate"`,
    /// `"angle_plate"`, or `"fixture_plate"`.
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vise: Option<ClearncViseSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub clamps: Vec<ClearncClampSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub dowel_pins: Vec<ClearncDowelPinSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub under_supports: Vec<ClearncUnderSupportSpec>,
    /// Force of each strap / toe clamp, or of the vise (kN), that the holding plan is based on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clamp_force_kn: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_jaw_spec: Option<ClearncSoftJawSpec>,
    pub has_clamp_swap: bool,
    pub work_offset: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub g52_shift_mm: Option<[f64; 3]>,
    pub rotation_deg: i64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datum_lines: Vec<String>,
    /// Optional structured `milling_datum_plan` setup entry (`posted["setups"][i]["datum"]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_plan: Option<Value>,
}

/// Safety envelope for one 3-axis VMC setup.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncMillSafety {
    pub retract_z_mm: f64,
    pub clearance_z_mm: f64,
    pub max_spindle_rpm: u32,
    pub max_feed_mm_min: f64,
    #[serde(default)]
    pub optional_stop: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_drill_tip_z_mm: Option<f64>,
}

/// Typed CNC lathe tool mapped from D2O `d2o-lathe-engine::result_v1["tools"]`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncLatheToolSpec {
    pub key: String,
    pub assembly_id: String,
    /// Original `tool_key` emitted by `d2o-lathe-engine::result_v1["tools"]` (may differ from `assembly_id`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_key: Option<String>,
    /// Additional `tool_key` / `assembly_id` aliases consolidated onto this physical tool (e.g.
    /// `inv_od_rough_*` and `inv_od_finish_*` backed by the same physical holder + insert).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub alias_keys: Vec<String>,
    pub role: String,
    /// ClearNC lathe tool type (`od_turn`, `id_bore`, `od_groove`, `id_groove`, `face_groove`,
    /// `part_off`, `od_thread`, `id_thread`, `center_drill`, `spot_drill`, `twist_drill`,
    /// `u_drill`, `reamer`, `tap`, `rigid_tap`, `bar_stop`, `touch_probe`, `knurl`).
    pub clearnc_type: String,
    pub station: usize,
    pub offset_number: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nose_radius_mm: Option<f64>,
    /// ISO imaginary-tip orientation 1..=9.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_orientation: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shank_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pilot_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_bore_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_reach_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_depth_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hand: Option<String>,
    /// ISO 1832 turning/boring insert designation (e.g. `CNMG120408`, `VNMG160404`, `DCMT11T304`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub insert_iso: Option<String>,
    /// ISO 5608 toolholder designation (e.g. `PCLNR2020K12`, `MVJNR2525M16`, `S16Q-SCLCR09`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_iso: Option<String>,
    /// Turning holder leading cutting-edge approach angle Kr (degrees, 15..=165).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub approach_deg: Option<f64>,
    /// ClearNC tool cutting substrate (`hss`, `hss_co`, `carbide`, `coated_carbide`, `indexable`, ...).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_material: Option<String>,
    /// ClearNC coolant delivery capability (`through_spindle`, `tsc`, `external`, `flood`, `mql`, `air`, `dry`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coolant_type: Option<String>,
    /// Grooving/part-off blade touch-off reference edge (`front_edge`, `back_edge`, `center`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ref_edge: Option<String>,
    /// Turning toolholder mounting orientation (`inverted`, `upright`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mounting: Option<String>,
    /// Turning nose compensation mode (`cam`, `controller`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub comp_mode: Option<String>,
    /// Non-cutting threading insert nose offset ahead of tip toward -Z (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_offset_mm: Option<f64>,
    /// Whether turning insert is a wiper geometry rated for higher finishing feeds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wiper: Option<bool>,
    /// Optional drill depth reference (`full_dia` or `tip`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_ref: Option<String>,
    /// Whether tap tool is explicitly rigid-tapped (`Some(true)`) vs floating tension-compression (`Some(false)`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rigid_tap: Option<bool>,
    /// Optional tapping holder kind (`rigid`, `floating`, `tension_compression`, etc.).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tapping_holder: Option<String>,
}

/// Typed CNC lathe setup workholding mapped from `result_v1["setups"][i]`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncLatheWorkholding {
    pub setup_id: String,
    pub chuck_type: String,
    pub grip_diameter_mm: f64,
    pub grip_length_mm: f64,
    pub stick_out_mm: f64,
    pub jaw_face_z_mm: f64,
    pub work_offset: String,
    pub tailstock_engaged: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_mode: Option<String>,
    #[serde(default)]
    pub tailstock_pre_centered: bool,
    #[serde(default)]
    pub steady_rest: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub workpiece: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flipped: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pause: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_length_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_zero: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_shift: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub face_allowance_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grip_surface: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_stock_length_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_stock_dia_mm: Option<f64>,
}

/// Build typed milling tool specs & decoupled T/H/D offset map from live D2O `program`, `state`,
/// and `posted` payloads. Returns `Err` if required tool/magazine data is absent.
pub fn adapt_milling_tooling(
    program: &Value,
    state: &Value,
    posted: &Value,
) -> Result<(Vec<ClearncMillToolSpec>, BTreeMap<String, ClearncToolOffset>), String> {
    let mounts_by_asm = extract_magazine_mounts(state, posted);
    let snapshot_by_id = extract_snapshot_tools_by_id(state);
    let mut specs_by_catalog: BTreeMap<String, ClearncMillToolSpec> = BTreeMap::new();
    let all_mounted_tool_numbers: HashSet<usize> = mounts_by_asm
        .values()
        .map(|m| m.tool_number)
        .collect();
    let mag_cap: usize = state
        .get("machine_values")
        .or_else(|| state.get("values"))
        .and_then(|m| m.get("tool_magazine_capacity"))
        .and_then(Value::as_u64)
        .map(|n| (n as usize).max(1))
        .unwrap_or(24);
    let mut used_keys: HashSet<String> = HashSet::new();

    // Collect every real tool referenced across all operation toolpaths.
    let ops = program
        .get("operations")
        .and_then(Value::as_array)
        .ok_or_else(|| "milling program missing operations[] array".to_string())?;

    // Reserve tool numbers ONLY for mounted tools actually referenced by this program so
    // unmounted catalog tools can swap cleanly into an unused ATC pocket within `1..=mag_cap`
    // without exceeding magazine capacity (`CNC-T13`).
    let mut used_tool_numbers: HashSet<usize> = HashSet::new();
    for op in ops {
        let mut tp_list: Vec<&Value> = Vec::new();
        if let Some(arr) = op.get("toolpaths").and_then(Value::as_array) {
            tp_list.extend(arr.iter());
        } else if let Some(tp) = op.get("toolpath").filter(|v| v.is_object()) {
            tp_list.push(tp);
        }
        for tp in tp_list {
            if tp.get("clamp_change").and_then(Value::as_bool) == Some(true) {
                continue;
            }
            if let Some(tool) = tp.get("tool").or_else(|| op.get("tool")).and_then(Value::as_object) {
                if let Some(cid) = tool
                    .get("catalog_id")
                    .or_else(|| tool.get("assembly_id"))
                    .or_else(|| tool.get("id"))
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    if let Some(m) = mounts_by_asm.get(cid) {
                        used_tool_numbers.insert(m.tool_number);
                    }
                }
            }
        }
    }
    let allocate_fallback_t =
        |used: &mut HashSet<usize>| -> usize {
            if let Some(t) = (1..=mag_cap)
                .find(|t| !used.contains(t) && !all_mounted_tool_numbers.contains(t))
            {
                used.insert(t);
                return t;
            }
            if let Some(t) = (1..=mag_cap).rev().find(|t| !used.contains(t)) {
                used.insert(t);
                return t;
            }
            let mut t = mag_cap + 1;
            while used.contains(&t) {
                t += 1;
            }
            used.insert(t);
            t
        };

    for op in ops {
        let op_type = op
            .get("operation_type")
            .or_else(|| op.get("operation"))
            .and_then(Value::as_str)
            .unwrap_or("");
        // Support BOTH `op["toolpaths"][]` (milling_program.rs) AND singular `op["toolpath"]` + `op["tool"]`
        // (milling_math_program.rs:1495 Path::finish output).
        let mut tp_list: Vec<&Value> = Vec::new();
        if let Some(arr) = op.get("toolpaths").and_then(Value::as_array) {
            tp_list.extend(arr.iter());
        } else if let Some(tp) = op.get("toolpath").filter(|v| v.is_object()) {
            tp_list.push(tp);
        }
        for tp in tp_list {
            if tp.get("clamp_change").and_then(Value::as_bool) == Some(true) {
                continue;
            }
            let Some(tool) = tp
                .get("tool")
                .or_else(|| op.get("tool"))
                .and_then(Value::as_object)
            else {
                continue;
            };
            let tp_op_type = tp
                .get("operation_type")
                .or_else(|| tp.get("operation"))
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or(op_type);
            let catalog_id = tool
                .get("catalog_id")
                .or_else(|| tool.get("assembly_id"))
                .or_else(|| tool.get("id"))
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .unwrap_or("")
                .to_string();
            if catalog_id.is_empty() || specs_by_catalog.contains_key(&catalog_id) {
                continue;
            }
            let dia_mm = num_opt(tool.get("diameter_mm"))
                .or_else(|| num_opt(tool.get("dia_mm")))
                .filter(|&d| d > 0.0)
                .ok_or_else(|| format!("milling tool '{catalog_id}' missing positive diameter_mm"))?;
            let label = tool
                .get("label")
                .and_then(Value::as_str)
                .unwrap_or(&catalog_id)
                .to_string();
            let category = tool
                .get("category")
                .or_else(|| tool.get("tool_type"))
                .and_then(Value::as_str)
                .unwrap_or("");
            let clearnc_type = map_mill_tool_type(category, tp_op_type, &label);
            let flutes = tool
                .get("flutes")
                .or_else(|| tool.get("num_flutes"))
                .or_else(|| tool.get("flute_count"))
                .and_then(Value::as_u64)
                .map(|n| n.clamp(1, 24) as u32)
                .unwrap_or_else(|| default_flutes(&clearnc_type));
            let snap_tool = snapshot_by_id.get(&catalog_id).copied();
            let flute_len_mm = num_opt(tool.get("flute_length_mm"))
                .or_else(|| num_opt(tool.get("flute_mm")))
                .or_else(|| num_opt(tool.get("cutting_length_mm")))
                .or_else(|| num_opt(tool.get("cut_length_mm")))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("flute_length_mm"))))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("flute_mm"))))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("cutting_length_mm"))))
                .filter(|&v| v > 0.0)
                .unwrap_or_else(|| (dia_mm * 2.5).max(12.0));
            let reach_mm = num_opt(tool.get("reach_mm"))
                .or_else(|| num_opt(tool.get("usable_length_mm")))
                .or_else(|| num_opt(tool.get("stickout_mm")))
                .or_else(|| num_opt(tool.get("gauge_length_mm")))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("reach_mm"))))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("usable_length_mm"))))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("stickout_mm"))))
                .filter(|&v| v >= flute_len_mm)
                .unwrap_or_else(|| (flute_len_mm * 1.35).max(flute_len_mm + 8.0));
            let corner_rad_mm = num_opt(tool.get("corner_radius_mm"))
                .or_else(|| num_opt(tool.get("radius_mm")))
                .or_else(|| snap_tool.and_then(|s| num_opt(s.get("corner_radius_mm"))))
                .filter(|&r| r > 0.0);
            let tip_angle_deg = first_pos_num(&[
                tool.get("tip_angle_deg"),
                tool.get("point_angle_deg"),
                tool.get("angle_deg"),
                snap_tool.and_then(|s| s.get("tip_angle_deg")),
                snap_tool.and_then(|s| s.get("point_angle_deg")),
                snap_tool.and_then(|s| s.get("angle_deg")),
            ]);
            let pitch_mm = first_pos_num(&[
                tool.get("pitch_mm"),
                tool.get("thread_pitch_mm"),
                snap_tool.and_then(|s| s.get("pitch_mm")),
                snap_tool.and_then(|s| s.get("thread_pitch_mm")),
            ]);
            let tm_obj = tp.get("thread_milling").and_then(Value::as_object);
            let teeth = first_pos_u64(&[
                tool.get("teeth"),
                tool.get("tooth_count"),
                tool.get("num_teeth"),
                tm_obj.and_then(|tm| tm.get("teeth")),
            ])
            .map(|n| n.clamp(1, 64) as u32)
            .or_else(|| {
                if tool.get("single_tooth").and_then(Value::as_bool) == Some(true) {
                    Some(1)
                } else if clearnc_type == "thread_mill" {
                    let lbl_l = label.to_ascii_lowercase();
                    let id_l = catalog_id.to_ascii_lowercase();
                    if lbl_l.contains("single") || id_l.contains("single") || id_l.contains("_1t") {
                        Some(1)
                    } else {
                        None
                    }
                } else {
                    None
                }
            });
            let neck_dia_mm = first_pos_num(&[
                tool.get("neck_dia_mm"),
                tool.get("neck_diameter_mm"),
                tool.get("neck_dia"),
                snap_tool.and_then(|s| s.get("neck_dia_mm")),
                snap_tool.and_then(|s| s.get("neck_diameter_mm")),
            ])
            .filter(|&v| v <= dia_mm + 1e-6)
            .or_else(|| {
                infer_indexable_neck_dia_mm(
                    category,
                    &clearnc_type,
                    &label,
                    snap_tool,
                    dia_mm,
                    flute_len_mm,
                    reach_mm,
                )
            });
            let comp_mode = first_nonempty_str(&[
                tool.get("comp_mode"),
                tm_obj.and_then(|tm| tm.get("comp_mode")),
                snap_tool.and_then(|s| s.get("comp_mode")),
            ])
            .and_then(normalize_mill_comp_mode)
            .or_else(|| (clearnc_type == "thread_mill").then(|| "wear".to_string()));
            let tool_material = first_nonempty_str(&[
                tool.get("tool_material"),
                tool.get("material"),
                snap_tool.and_then(|s| s.get("tool_material")),
                snap_tool.and_then(|s| s.get("material")),
            ])
            .and_then(normalize_mill_tool_material);
            let shank_dia_mm = first_pos_num(&[
                tool.get("shank_dia_mm"),
                tool.get("shank_diameter_mm"),
                snap_tool.and_then(|s| s.get("shank_dia_mm")),
                snap_tool.and_then(|s| s.get("shank_diameter_mm")),
            ]);
            let holder_dia_mm = first_pos_num(&[
                tool.get("holder_dia_mm"),
                tool.get("holder_diameter_mm"),
                snap_tool.and_then(|s| s.get("holder_dia_mm")),
                snap_tool.and_then(|s| s.get("holder_diameter_mm")),
            ]);
            let tip_rad_mm = [
                tool.get("tip_rad_mm"),
                tool.get("tip_radius_mm"),
                snap_tool.and_then(|s| s.get("tip_rad_mm")),
                snap_tool.and_then(|s| s.get("tip_radius_mm")),
            ]
            .into_iter()
            .find_map(|c| num_opt(c).filter(|&v| v >= 0.0));
            let depth_ref = first_nonempty_str(&[
                tool.get("depth_ref"),
                snap_tool.and_then(|s| s.get("depth_ref")),
            ])
            .and_then(normalize_mill_depth_ref);
            let max_step_over_pct = first_pos_num(&[
                tool.get("max_step_over_pct"),
                tool.get("max_step_over"),
                snap_tool.and_then(|s| s.get("max_step_over_pct")),
                snap_tool.and_then(|s| s.get("max_step_over")),
            ])
            .map(|p| p.clamp(5.0, 100.0));
            let coolant_type = first_nonempty_str(&[
                tool.get("coolant_type"),
                snap_tool.and_then(|s| s.get("coolant_type")),
            ])
            .and_then(normalize_mill_coolant_type)
            .or_else(|| {
                let tsc = tool.get("coolant_through").and_then(Value::as_bool) == Some(true)
                    || snap_tool
                        .and_then(|s| s.get("coolant_through"))
                        .and_then(Value::as_bool)
                        == Some(true)
                    || clearnc_type == "u_drill";
                tsc.then(|| "through_spindle".to_string())
            });
            let cut_width_mm = first_pos_num(&[
                tool.get("cut_width_mm"),
                tool.get("cut_width"),
                tool.get("thickness_mm"),
                snap_tool.and_then(|s| s.get("cut_width_mm")),
                snap_tool.and_then(|s| s.get("thickness_mm")),
            ]);
            let body_dia_mm = first_pos_num(&[
                tool.get("body_dia_mm"),
                tool.get("body_diameter_mm"),
                snap_tool.and_then(|s| s.get("body_dia_mm")),
                snap_tool.and_then(|s| s.get("body_diameter_mm")),
            ]);
            let pilot_len_mm = first_pos_num(&[
                tool.get("pilot_len_mm"),
                tool.get("pilot_length_mm"),
                snap_tool.and_then(|s| s.get("pilot_len_mm")),
                snap_tool.and_then(|s| s.get("pilot_length_mm")),
            ]);
            let max_feed_mm_min = first_pos_num(&[
                tool.get("max_feed_mm_min"),
                tool.get("max_feed"),
                snap_tool.and_then(|s| s.get("max_feed_mm_min")),
                snap_tool.and_then(|s| s.get("max_feed")),
            ]);
            let center_cutting = tool
                .get("center_cutting")
                .and_then(Value::as_bool)
                .or_else(|| snap_tool.and_then(|s| s.get("center_cutting")).and_then(Value::as_bool))
                .unwrap_or_else(|| {
                    !matches!(
                        clearnc_type.as_str(),
                        "face_mill" | "bore_head" | "boring_head" | "t_slot_cutter" | "keyseat_cutter"
                    )
                });
            // Promote flat_end_mill with explicit corner_radius_mm into bull_nose_end_mill
            // when category/label hints bull-nose or corner-radius cutter.
            let clearnc_type = if clearnc_type == "flat_end_mill"
                && corner_rad_mm.is_some_and(|r| r > 0.05 && r < dia_mm * 0.45)
                && (category.to_ascii_lowercase().contains("bull")
                    || category.to_ascii_lowercase().contains("torus")
                    || category.to_ascii_lowercase().contains("corner_rad")
                    || label.to_ascii_lowercase().contains("bull")
                    || label.to_ascii_lowercase().contains("torus")
                    || label.to_ascii_lowercase().contains("corner rad"))
            {
                "bull_nose_end_mill".to_string()
            } else {
                clearnc_type
            };

            let offset = if let Some(m) = mounts_by_asm.get(&catalog_id) {
                used_tool_numbers.insert(m.tool_number);
                m.clone()
            } else {
                let t = allocate_fallback_t(&mut used_tool_numbers);
                ClearncToolOffset {
                    tool_number: t,
                    length_offset: t,
                    diameter_offset: t,
                    pocket: Some(t),
                }
            };
            let base_key = format!(
                "t{:02}_{}",
                offset.tool_number,
                sanitize_ident(&format!("{clearnc_type}_{}", fmt_compact(dia_mm)))
            );
            let mut key = base_key.clone();
            let mut suffix = 2usize;
            while used_keys.contains(&key) {
                key = format!("{base_key}_{suffix}");
                suffix += 1;
            }
            used_keys.insert(key.clone());

            specs_by_catalog.insert(
                catalog_id.clone(),
                ClearncMillToolSpec {
                    key,
                    catalog_id,
                    label,
                    clearnc_type,
                    dia_mm,
                    flutes,
                    flute_len_mm,
                    reach_mm,
                    corner_rad_mm,
                    tip_angle_deg,
                    pitch_mm,
                    teeth,
                    neck_dia_mm,
                    comp_mode,
                    tool_material,
                    shank_dia_mm,
                    holder_dia_mm,
                    tip_rad_mm,
                    depth_ref,
                    max_step_over_pct,
                    coolant_type,
                    cut_width_mm,
                    body_dia_mm,
                    pilot_len_mm,
                    max_feed_mm_min,
                    center_cutting,
                    offset,
                },
            );
        }
    }

    // Also surface any touch probe mounted in the tool crib / magazine / state so Op 2+
    // `locate_datum` can reference it via `probe_tool` even though no cutting toolpath uses it.
    let has_probe = specs_by_catalog
        .values()
        .any(|t| t.clearnc_type == "touch_probe");
    if !has_probe {
        let mut probe_candidates: Vec<(String, &serde_json::Map<String, Value>)> = Vec::new();
        for (id, m) in &snapshot_by_id {
            probe_candidates.push((id.clone(), *m));
        }
        for src in [
            program.get("tools"),
            state.get("tools"),
            state.get("tool_crib"),
        ] {
            if let Some(arr) = src.and_then(Value::as_array) {
                for (i, item) in arr.iter().enumerate() {
                    if let Some(m) = item.as_object() {
                        let id = m
                            .get("catalog_id")
                            .or_else(|| m.get("assembly_id"))
                            .or_else(|| m.get("id"))
                            .and_then(Value::as_str)
                            .map(str::to_string)
                            .unwrap_or_else(|| format!("TOUCH_PROBE_{}", i + 1));
                        probe_candidates.push((id, m));
                    }
                }
            }
        }
        if let Some(mounts) = state
            .get("magazine")
            .and_then(|m| m.get("mounts"))
            .and_then(Value::as_object)
        {
            for (id, item) in mounts {
                if let Some(m) = item.as_object() {
                    probe_candidates.push((id.clone(), m));
                }
            }
        }
        if let Some(m) = state.get("touch_probe").and_then(Value::as_object) {
            let id = m
                .get("catalog_id")
                .or_else(|| m.get("assembly_id"))
                .or_else(|| m.get("id"))
                .and_then(Value::as_str)
                .unwrap_or("TOUCH_PROBE")
                .to_string();
            probe_candidates.push((id, m));
        }

        for (cid, m) in probe_candidates {
            let ttype = m
                .get("tool_type")
                .or_else(|| m.get("type"))
                .or_else(|| m.get("category"))
                .or_else(|| m.get("role"))
                .and_then(Value::as_str)
                .unwrap_or("")
                .trim()
                .to_ascii_lowercase();
            let lbl = m
                .get("label")
                .or_else(|| m.get("name"))
                .and_then(Value::as_str)
                .unwrap_or(&cid)
                .to_string();
            let is_probe = ttype == "touch_probe"
                || ttype == "probe"
                || ttype.contains("touch_probe")
                || lbl.to_ascii_lowercase().contains("touch probe")
                || lbl.to_ascii_lowercase().contains("touch_probe");
            if !is_probe || specs_by_catalog.contains_key(&cid) {
                continue;
            }
            let dia_mm = first_pos_num(&[
                m.get("tip_dia_mm"),
                m.get("stylus_dia_mm"),
                m.get("diameter_mm"),
                m.get("dia_mm"),
                m.get("tip_dia"),
                m.get("stylus_dia"),
            ])
            .unwrap_or(6.0);
            let reach_mm = first_pos_num(&[
                m.get("reach_mm"),
                m.get("length_mm"),
                m.get("gauge_length_mm"),
            ])
            .unwrap_or(50.0);
            let offset = if let Some(mo) = mounts_by_asm.get(&cid) {
                used_tool_numbers.insert(mo.tool_number);
                mo.clone()
            } else {
                let t = allocate_fallback_t(&mut used_tool_numbers);
                ClearncToolOffset {
                    tool_number: t,
                    length_offset: t,
                    diameter_offset: t,
                    pocket: Some(t),
                }
            };
            let base_key = format!(
                "t{:02}_{}",
                offset.tool_number,
                sanitize_ident(&format!("touch_probe_{}", fmt_compact(dia_mm)))
            );
            let mut key = base_key.clone();
            let mut suffix = 2usize;
            while used_keys.contains(&key) {
                key = format!("{base_key}_{suffix}");
                suffix += 1;
            }
            used_keys.insert(key.clone());
            specs_by_catalog.insert(
                cid.clone(),
                ClearncMillToolSpec {
                    key,
                    catalog_id: cid,
                    label: lbl,
                    clearnc_type: "touch_probe".to_string(),
                    dia_mm: round3(dia_mm),
                    flutes: 1,
                    flute_len_mm: round3(reach_mm),
                    reach_mm: round3(reach_mm),
                    corner_rad_mm: None,
                    tip_angle_deg: None,
                    pitch_mm: None,
                    teeth: None,
                    neck_dia_mm: None,
                    comp_mode: None,
                    tool_material: None,
                    shank_dia_mm: None,
                    holder_dia_mm: None,
                    tip_rad_mm: None,
                    depth_ref: None,
                    max_step_over_pct: None,
                    coolant_type: None,
                    cut_width_mm: None,
                    body_dia_mm: None,
                    pilot_len_mm: None,
                    max_feed_mm_min: None,
                    center_cutting: false,
                    offset,
                },
            );
            break;
        }
    }

    if specs_by_catalog.is_empty() {
        return Err("milling program contains no valid cutting tools".to_string());
    }

    let mut tools: Vec<ClearncMillToolSpec> = specs_by_catalog.into_values().collect();
    tools.sort_by_key(|t| (t.offset.tool_number, t.key.clone()));

    let mut offset_map = BTreeMap::new();
    for t in &tools {
        offset_map.insert(t.key.clone(), t.offset.clone());
    }
    Ok((tools, offset_map))
}

/// Extract setup workholding, G52 shift, table rotation, clamp-swap presence, and datum lines
/// from a live D2O posted setup record (`posted["setups"][i]`) and `state`.
///
/// Parses BOTH the live `milling_placement` schema (`"holding"`, `"clampings"`, `"dowels"`,
/// `"angle_plates"`, `"angle_clamps"`, `"edge_clamps"`, `"sub_plate"`, `"soft_jaws"`,
/// `"view.solids"`, `"parallels"`/`"risers"`/`"supports"`) AND legacy simplified `placement`
/// records (`"method"`, `"clamps"`, `"first_clamps"`, `"second_clamps"`, `"vise"`).
pub fn adapt_milling_workholding(
    setup_posted: &Value,
    placement_opt: Option<&Value>,
    has_clamp_swap: bool,
    setup_index: usize,
) -> ClearncMillWorkholding {
    let work_offset = setup_posted
        .get("work_offset")
        .or_else(|| setup_posted.get("datum").and_then(|d| d.get("work_offset")))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .unwrap_or_else(|| format!("G{}", 54 + setup_index.min(5)));

    let rotation_deg = setup_posted
        .get("rotation_deg")
        .and_then(Value::as_i64)
        .or_else(|| {
            placement_opt
                .and_then(|p| p.get("rotation_deg"))
                .and_then(Value::as_i64)
        })
        .or_else(|| {
            setup_posted
                .get("placement")
                .and_then(|p| p.get("rotation_deg"))
                .and_then(Value::as_i64)
        })
        .unwrap_or(0);

    let g52_shift_mm = extract_g52_shift(setup_posted);

    let mut datum_lines: Vec<String> = setup_posted
        .get("datum_lines")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();

    let datum_plan = setup_posted
        .get("datum")
        .or_else(|| setup_posted.get("datum_plan"))
        .filter(|v| v.is_object())
        .cloned();

    let is_jaw_pocket_setup = setup_posted.get("jaw_pocket").is_some_and(|v| !v.is_null());
    let raw_placement = placement_opt
        .filter(|v| v.is_object())
        .or_else(|| setup_posted.get("placement").filter(|v| v.is_object()));
    // Treat failed/placeholder placement objects (`{"status": "no_placement", ...}` or objects
    // carrying no recognized holding/fixture/vise/clamp data) the same as `None` so the defensive
    // oversized-stock strap-clamp guard ALWAYS triggers instead of fabricating an imaginary vise.
    let placement = raw_placement.filter(|v| {
        let Some(p) = v.as_object() else {
            return false;
        };
        if p.get("status")
            .and_then(Value::as_str)
            .is_some_and(|s| s.eq_ignore_ascii_case("no_placement"))
        {
            return false;
        }
        let has_holding = p
            .get("holding")
            .or_else(|| p.get("method"))
            .or_else(|| p.get("kind"))
            .and_then(Value::as_str)
            .is_some_and(|s| !s.trim().is_empty());
        let has_any_hw = p.get("vise").is_some()
            || p.get("view").and_then(|vw| vw.get("vise")).is_some()
            || p.get("clampings").and_then(Value::as_array).is_some_and(|a| !a.is_empty())
            || p.get("clamps").is_some()
            || p.get("first_clamps").is_some()
            || p.get("second_clamps").is_some()
            || p.get("dowels").and_then(Value::as_array).is_some_and(|a| !a.is_empty())
            || p.get("angle_plates").and_then(Value::as_array).is_some_and(|a| !a.is_empty())
            || p.get("soft_jaws").is_some();
        has_holding || has_any_hw
    });

    let stock = setup_posted.get("stock_size_mm");
    let sx = stock.and_then(|s| num_opt(s.get("x"))).unwrap_or(100.0);
    let sy = stock.and_then(|s| num_opt(s.get("y"))).unwrap_or(80.0);
    let sz = stock.and_then(|s| num_opt(s.get("z"))).unwrap_or(25.0);

    let mut clamps = Vec::new();
    let mut dowel_pins = Vec::new();
    let mut under_supports = Vec::new();
    let mut soft_jaw_spec = None;
    let mut vise = None;
    let mut kind = if is_jaw_pocket_setup {
        "vise".to_string()
    } else {
        "vise".to_string()
    };

    if let Some(p) = placement.and_then(Value::as_object) {
        let raw_holding = p
            .get("holding")
            .or_else(|| p.get("method"))
            .or_else(|| p.get("kind"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();

        let has_live_clampings = p
            .get("clampings")
            .and_then(Value::as_array)
            .is_some_and(|arr| arr.iter().any(|st| st.as_array().is_some_and(|a| !a.is_empty())));
        let has_legacy_clamps = p.get("clamps").is_some()
            || p.get("first_clamps").is_some()
            || p.get("second_clamps").is_some();
        let placement_soft_jaws = raw_holding == "soft_jaws"
            || p.get("soft_jaws").and_then(Value::as_bool) == Some(true)
            || p.get("soft_jaws").is_some_and(Value::is_object);

        if raw_holding == "sub_plate" || raw_holding == "dowel_subplate" || p.get("dowels").is_some_and(|v| v.as_array().is_some_and(|a| !a.is_empty())) {
            kind = "dowel_subplate".to_string();
            extract_dowel_subplate_from_placement(p, sz, &mut dowel_pins, &mut under_supports);
        } else if raw_holding == "angle_plate" || p.get("angle_plates").is_some_and(|v| v.as_array().is_some_and(|a| !a.is_empty())) {
            kind = "angle_plate".to_string();
            extract_angle_plate_from_placement(p, sz, &mut clamps);
        } else if raw_holding == "edge_clamps" || raw_holding == "toe_clamps" {
            kind = "toe_clamps".to_string();
            extract_edge_clamps_from_placement(p, sz, &mut clamps);
        } else if raw_holding == "clamps"
            || raw_holding.contains("strap")
            || raw_holding.contains("clamp")
            || has_live_clampings
            || has_legacy_clamps
        {
            kind = "strap_clamps".to_string();
            extract_clamps_from_placement(p, &mut clamps);
        } else if raw_holding == "soft_jaws" || (placement_soft_jaws && !is_jaw_pocket_setup) {
            kind = "soft_jaws".to_string();
        } else if raw_holding.contains("fixture") {
            kind = "fixture_plate".to_string();
            extract_clamps_from_placement(p, &mut clamps);
        }

        // Extract any 3D under-part supports (parallels, risers, jacks) across all holding kinds.
        extract_under_supports_from_placement(p, sx, sy, sz, &clamps, &mut under_supports);

        // Extract soft-jaw pocket geometry when holding is `soft_jaws` (on the part setup, not the jaw-cutting setup).
        if kind == "soft_jaws" {
            soft_jaw_spec = extract_soft_jaw_spec_from_placement(p, setup_posted, sx, sy, sz);
        }

        if kind == "vise" || kind == "soft_jaws" || (p.get("vise").is_some() && clamps.is_empty() && kind != "dowel_subplate" && kind != "angle_plate" && kind != "fixture_plate") {
            let v = p
                .get("vise")
                .and_then(Value::as_object)
                .or_else(|| {
                    p.get("view")
                        .and_then(|vw| vw.get("vise"))
                        .and_then(Value::as_object)
                });
            let jaw_width = v
                .and_then(|o| num_opt(o.get("jaw_width_mm")).or_else(|| num_opt(o.get("jaw_width"))))
                .unwrap_or(150.0);
            let jaw_height = v
                .and_then(|o| num_opt(o.get("jaw_height_mm")).or_else(|| num_opt(o.get("jaw_height"))))
                .unwrap_or(40.0);
            let grip = num_opt(p.get("grip_mm"))
                .or_else(|| {
                    soft_jaw_spec
                        .as_ref()
                        .map(|sj| sj.pocket_depth_mm)
                        .filter(|&d| d > 0.0)
                })
                .or_else(|| {
                    p.get("holding_force")
                        .and_then(|hf| num_opt(hf.get("grip_mm")))
                })
                .or_else(|| v.and_then(|o| num_opt(o.get("grip_mm"))))
                .unwrap_or_else(|| (sz * 0.25).clamp(3.0, 10.0));
            let parallels = num_opt(p.get("parallels_mm")).or_else(|| {
                p.get("station")
                    .and_then(|st| st.get("parallels"))
                    .and_then(|par| num_opt(par.get("height_mm")))
            });
            vise = Some(ClearncViseSpec {
                jaw_width_mm: round3(jaw_width),
                jaw_height_mm: jaw_height,
                jaw_grip_z_mm: -(sz - grip).max(1.0),
                fixed_jaw_y_mm: sy * 0.5,
                movable_jaw_y_mm: -sy * 0.5,
                parallels_mm: parallels,
                soft_jaws: kind == "soft_jaws" || is_jaw_pocket_setup || placement_soft_jaws,
            });
        }
    } else if is_jaw_pocket_setup {
        kind = "vise".to_string();
    } else if sx.min(sy) > 200.0 || sx.max(sy) > 350.0 {
        // Defensive fallback guard: when no `milling_placement` was supplied and the stock
        // exceeds realistic single-vise limits (200 mm max opening / 350 mm span), never
        // fabricate an oversized vise — synthesize realistic 2-stage strap clamps with matched
        // 3D parallels and record an explicit workholding warning.
        kind = "strap_clamps".to_string();
        datum_lines.push(format!(
            "WARNING: Stock {:.1}x{:.1}x{:.1}mm exceeds single-vise capacity (max opening 200mm / span 350mm) with no placement provided — using 2-stage strap clamps with matched parallels",
            sx, sy, sz
        ));
        synthesize_fallback_two_stage_clamps(sx, sy, &mut clamps);
        synthesize_under_supports_for_clamps(sx, sy, sz, 25.0, &clamps, &mut under_supports);
    }

    let has_two_stages = clamps.iter().any(|c| c.clamping_stage <= 1)
        && clamps.iter().any(|c| c.clamping_stage >= 2);

    // The rating the placement was checked with; else what the caller states for the shop.
    let clamp_force_kn = placement
        .and_then(|p| p.get("holding_force"))
        .and_then(|hf| num_opt(hf.get("strap_force_kn")).or_else(|| num_opt(hf.get("clamp_force_kn"))))
        .or_else(|| {
            let p = placement?;
            if vise.is_some() {
                num_opt(p.get("clamp_force_kn"))
                    .or_else(|| p.get("vise").and_then(|v| num_opt(v.get("clamp_force_kn"))))
            } else {
                num_opt(p.get("strap_force_kn")).or_else(|| num_opt(p.get("clamp_force_kn")))
            }
        })
        .filter(|f| *f > 0.0);

    ClearncMillWorkholding {
        kind,
        clamp_force_kn,
        vise,
        clamps,
        dowel_pins,
        under_supports,
        soft_jaw_spec,
        has_clamp_swap: has_clamp_swap || has_two_stages,
        work_offset,
        g52_shift_mm,
        rotation_deg,
        datum_lines,
        datum_plan,
    }
}

/// Compute safe milling retract/clearance planes and spindle/feed limits from live D2O machine data.
pub fn adapt_milling_safety(
    state: &Value,
    workholding: &ClearncMillWorkholding,
    max_z_mm: f64,
) -> ClearncMillSafety {
    let max_clamp_top = workholding
        .clamps
        .iter()
        .map(|c| c.stud_z_top_mm.unwrap_or(c.z_top_mm).max(c.z_top_mm))
        .fold(0.0_f64, f64::max);
    let safety_cfg = state.get("safety").and_then(Value::as_object);
    let machine_vals = state.get("values").or_else(|| state.get("machine"));

    let explicit_clearance = safety_cfg
        .and_then(|s| num_opt(s.get("clearance_z_mm")).or_else(|| num_opt(s.get("clearance_z"))))
        .or_else(|| {
            machine_vals.and_then(|v| {
                num_opt(v.get("clearance_z_mm")).or_else(|| num_opt(v.get("clearance_z")))
            })
        })
        .filter(|&z| z > 0.1);
    let explicit_retract = safety_cfg
        .and_then(|s| num_opt(s.get("retract_z_mm")).or_else(|| num_opt(s.get("retract_z"))))
        .or_else(|| {
            machine_vals.and_then(|v| {
                num_opt(v.get("retract_z_mm")).or_else(|| num_opt(v.get("retract_z")))
            })
        })
        .filter(|&z| z > 1.0);

    let min_safe_retract = (max_clamp_top + 10.0).max(max_z_mm + 5.0).max(25.0);
    let retract_z = explicit_retract
        .map(|r| r.max(max_clamp_top + 5.0))
        .unwrap_or(min_safe_retract);
    let clearance_z = explicit_clearance
        .unwrap_or_else(|| if max_z_mm >= 4.5 { 5.0 } else { 2.0 })
        .min((retract_z - 1.0).max(1.0))
        .max(1.0);

    let max_rpm = machine_vals
        .and_then(|v| {
            num_opt(v.get("max_spindle_rpm"))
                .or_else(|| num_opt(v.get("spindle_max_rpm")))
                .or_else(|| num_opt(v.get("maximum_spindle_speed_rpm")))
        })
        .map(|r| r.round() as u32)
        .filter(|&r| r > 0)
        .unwrap_or(10_000);
    let max_feed = machine_vals
        .and_then(|v| {
            num_opt(v.get("max_feed_mm_min"))
                .or_else(|| num_opt(v.get("max_cutting_feed_mm_min")))
        })
        .filter(|&f| f > 0.0)
        .unwrap_or(5000.0);
    let optional_stop = safety_cfg
        .and_then(|s| s.get("optional_stop"))
        .and_then(Value::as_bool)
        .or_else(|| state.get("optional_stop").and_then(Value::as_bool))
        .unwrap_or(false);
    let max_drill_tip_z_mm = safety_cfg
        .and_then(|s| num_opt(s.get("max_drill_tip_z_mm")).or_else(|| num_opt(s.get("max_drill_tip_z"))))
        .map(round3);
    ClearncMillSafety {
        retract_z_mm: round3(retract_z),
        clearance_z_mm: round3(clearance_z),
        max_spindle_rpm: max_rpm,
        max_feed_mm_min: round3(max_feed),
        optional_stop,
        max_drill_tip_z_mm,
    }
}

/// Translate live D2O `d2o-lathe-engine::result_v1["tools"]` into typed ClearNC lathe tool specs.
/// Cross-references `request["tooling"]`, `result["tools_to_procure"]`, and `result["operations"]`
/// so real `d2o-lathe-engine` tool entries (which often omit `role`, set `station: null` with
/// `suggested_free_station`, or carry geometry in request tooling/procurement specs) retain exact
/// tool types, turret stations, offsets, and cutter dimensions.
pub fn adapt_lathe_tooling(
    result: &Value,
    request: &Value,
) -> Result<(Vec<ClearncLatheToolSpec>, BTreeMap<String, ClearncToolOffset>), String> {
    let tools_arr = result
        .get("tools")
        .and_then(Value::as_array)
        .filter(|arr| !arr.is_empty())
        .ok_or_else(|| "lathe result_v1 missing non-empty tools[] array".to_string())?;

    let turret_stations = extract_lathe_turret_stations(request);
    let aux_tools = extract_lathe_aux_tool_specs(result, request);
    let op_kinds_by_tool = collect_lathe_op_kinds_by_tool(result);

    // Pre-collect all explicitly assigned stations so fallback station allocation never collides.
    let mut used_stations: HashSet<usize> = HashSet::new();
    for tool in tools_arr {
        if let Some(obj) = tool.as_object() {
            let st = first_pos_u64(&[
                obj.get("turret_station"),
                obj.get("station"),
                obj.get("suggested_free_station"),
            ])
            .map(|n| n as usize)
            .or_else(|| {
                let tk = obj.get("tool_key").and_then(Value::as_str).unwrap_or("");
                let aid = obj.get("assembly_id").and_then(Value::as_str).unwrap_or("");
                turret_stations
                    .get(aid)
                    .or_else(|| turret_stations.get(tk))
                    .copied()
            });
            if let Some(s) = st {
                used_stations.insert(s);
            }
        }
    }

    let mut specs: Vec<ClearncLatheToolSpec> = Vec::with_capacity(tools_arr.len());
    let mut spec_physical_ids: Vec<(Option<String>, Option<String>, Option<String>)> =
        Vec::with_capacity(tools_arr.len());
    let mut offsets = BTreeMap::new();
    let mut used_station_offsets: HashSet<(usize, usize)> = HashSet::new();
    let mut next_station = 1usize;

    for tool in tools_arr {
        let Some(obj) = tool.as_object() else {
            continue;
        };
        let raw_tool_key = first_nonempty_str(&[obj.get("tool_key")]).map(str::to_string);
        let raw_asm_id =
            first_nonempty_str(&[obj.get("assembly_id"), obj.get("id")]).map(str::to_string);
        let assembly_id = raw_asm_id
            .clone()
            .or_else(|| raw_tool_key.clone())
            .ok_or_else(|| "lathe tool missing assembly_id/tool_key".to_string())?;
        let tool_key = raw_tool_key.or_else(|| Some(assembly_id.clone()));

        let aux = aux_tools
            .get(&assembly_id)
            .or_else(|| tool_key.as_ref().and_then(|tk| aux_tools.get(tk)))
            .copied();

        let op_kinds = op_kinds_by_tool
            .get(&assembly_id)
            .or_else(|| tool_key.as_ref().and_then(|tk| op_kinds_by_tool.get(tk)))
            .map(Vec::as_slice)
            .unwrap_or(&[]);

        let vals = obj.get("values").and_then(Value::as_object);
        let aux_vals = aux.and_then(|a| a.get("values")).and_then(Value::as_object);

        let raw_insert_iso = first_nonempty_str(&[
            obj.get("insert_iso"),
            obj.get("insert"),
            vals.and_then(|v| v.get("insert_iso")),
            vals.and_then(|v| v.get("insert")),
            aux.and_then(|a| a.get("insert_iso")),
            aux.and_then(|a| a.get("insert")),
            aux_vals.and_then(|v| v.get("insert_iso")),
            aux_vals.and_then(|v| v.get("insert")),
        ])
        .map(str::to_string);
        let holder_iso = first_nonempty_str(&[
            obj.get("holder_iso"),
            obj.get("holder_sku"),
            obj.get("holder"),
            vals.and_then(|v| v.get("holder_iso")),
            vals.and_then(|v| v.get("holder_sku")),
            aux.and_then(|a| a.get("holder_iso")),
            aux.and_then(|a| a.get("holder_sku")),
            aux_vals.and_then(|v| v.get("holder_iso")),
        ])
        .map(str::to_string);

        let role = resolve_lathe_tool_role(obj, aux, op_kinds, &assembly_id, tool_key.as_deref());
        let mut clearnc_type = map_lathe_tool_type(&role);

        // Upgrade drill / bore tools backed by indexable U-drill assemblies (`WC*-*D-UDRILL`,
        // `family == "udrill"`, `u_drill`, `indexable_drill`) to ClearNC's native `u_drill`.
        if matches!(clearnc_type.as_str(), "twist_drill" | "id_bore")
            && is_lathe_udrill_spec(
                obj,
                aux,
                &assembly_id,
                tool_key.as_deref(),
                holder_iso.as_deref(),
                raw_insert_iso.as_deref(),
            )
        {
            clearnc_type = "u_drill".to_string();
        }
        // Preserve `spot_drill` distinct from DIN 333 `center_drill` even when invoked by a
        // `center_drill` op in `d2o-lathe-engine`.
        if clearnc_type == "center_drill" {
            let is_spot = [tool_key.as_deref(), Some(assembly_id.as_str())]
                .into_iter()
                .flatten()
                .any(|s| {
                    let l = s.to_ascii_lowercase();
                    l.contains("spot_drill") || l.contains("spotdrill")
                });
            if is_spot {
                clearnc_type = "spot_drill".to_string();
            }
        }

        let rigid_tap = first_bool(&[
            obj.get("rigid_tap"),
            vals.and_then(|v| v.get("rigid_tap")),
            aux.and_then(|a| a.get("rigid_tap")),
            aux_vals.and_then(|v| v.get("rigid_tap")),
        ])
        .or_else(|| {
            if clearnc_type == "rigid_tap" {
                Some(true)
            } else if first_bool(&[
                obj.get("floating_holder"),
                vals.and_then(|v| v.get("floating_holder")),
                aux.and_then(|a| a.get("floating_holder")),
            ]) == Some(true)
            {
                Some(false)
            } else {
                None
            }
        });
        let tapping_holder = first_nonempty_str(&[
            obj.get("tapping_holder"),
            obj.get("holder_type"),
            vals.and_then(|v| v.get("tapping_holder")),
            vals.and_then(|v| v.get("holder_type")),
            aux.and_then(|a| a.get("tapping_holder")),
            aux.and_then(|a| a.get("holder_type")),
        ])
        .map(|s| s.to_ascii_lowercase());
        if clearnc_type == "tap" && rigid_tap == Some(true) {
            clearnc_type = "rigid_tap".to_string();
        }

        let mut station = first_pos_u64(&[
            obj.get("turret_station"),
            obj.get("station"),
            obj.get("suggested_free_station"),
        ])
        .map(|n| n as usize)
        .or_else(|| {
            turret_stations
                .get(&assembly_id)
                .or_else(|| tool_key.as_ref().and_then(|tk| turret_stations.get(tk)))
                .copied()
        })
        .unwrap_or_else(|| {
            while used_stations.contains(&next_station) {
                next_station += 1;
            }
            let s = next_station;
            used_stations.insert(s);
            next_station += 1;
            s
        });
        let mut offset_number = first_pos_u64(&[
            obj.get("offset_number"),
            obj.get("wear_offset"),
            aux.and_then(|a| a.get("offset_number")),
        ])
        .map(|n| n as usize)
        .unwrap_or(station);
        if !used_station_offsets.insert((station, offset_number)) {
            while used_stations.contains(&next_station)
                || used_station_offsets.contains(&(next_station, next_station))
            {
                next_station += 1;
            }
            station = next_station;
            offset_number = station;
            used_stations.insert(station);
            used_station_offsets.insert((station, offset_number));
            next_station += 1;
        }

        let nose_radius_mm = first_pos_num(&[
            obj.get("nose_radius_mm"),
            vals.and_then(|v| v.get("nose_radius_mm")),
            vals.and_then(|v| v.get("corner_radius_mm")),
            aux.and_then(|a| a.get("nose_radius_mm")),
            aux_vals.and_then(|v| v.get("nose_radius_mm")),
        ]);
        let tip_orientation = first_pos_u64(&[
            obj.get("tip_direction"),
            obj.get("tip_orientation"),
            vals.and_then(|v| v.get("tip_direction")),
            vals.and_then(|v| v.get("tip_orientation")),
            aux.and_then(|a| a.get("tip_direction")),
            aux.and_then(|a| a.get("tip_orientation")),
            aux_vals.and_then(|v| v.get("tip_direction")),
        ])
        .filter(|&n| (1..=9).contains(&n))
        .map(|n| n as u8);
        let width_mm = first_pos_num(&[
            obj.get("width_mm"),
            obj.get("blade_width_mm"),
            obj.get("groove_width_mm"),
            vals.and_then(|v| v.get("width_mm")),
            vals.and_then(|v| v.get("blade_width_mm")),
            vals.and_then(|v| v.get("groove_width_mm")),
            aux.and_then(|a| a.get("width_mm")),
            aux.and_then(|a| a.get("blade_width_mm")),
            aux.and_then(|a| a.get("groove_width_mm")),
            aux_vals.and_then(|v| v.get("blade_width_mm")),
        ])
        .or_else(|| {
            blade_width_from_cutting_outline(
                obj.get("cutting_outline_zr_mm"),
                clearnc_type == "face_groove",
            )
        });
        let dia_mm = first_pos_num(&[
            obj.get("diameter_mm"),
            obj.get("drill_dia_mm"),
            obj.get("cutter_diameter_mm"),
            obj.get("thread_diameter_mm"),
            vals.and_then(|v| v.get("diameter_mm")),
            vals.and_then(|v| v.get("drill_dia_mm")),
            aux.and_then(|a| a.get("diameter_mm")),
            aux.and_then(|a| a.get("drill_dia_mm")),
            aux.and_then(|a| a.get("thread_diameter_mm")),
            aux_vals.and_then(|v| v.get("diameter_mm")),
        ])
        .or_else(|| {
            if clearnc_type == "u_drill" {
                parse_udrill_dia_and_ld(
                    &assembly_id,
                    tool_key.as_deref(),
                    holder_iso.as_deref(),
                    raw_insert_iso.as_deref(),
                )
                .map(|(d, _)| d)
            } else {
                None
            }
        });
        let shank_dia_mm = first_pos_num(&[
            obj.get("body_dia_mm"),
            obj.get("actual_shank_mm"),
            obj.get("shank_dia_mm"),
            obj.get("bar_od_mm"),
            obj.get("shank_mm"),
            vals.and_then(|v| v.get("body_dia_mm")),
            vals.and_then(|v| v.get("actual_shank_mm")),
            vals.and_then(|v| v.get("shank_dia_mm")),
            vals.and_then(|v| v.get("bar_od_mm")),
            vals.and_then(|v| v.get("shank_mm")),
            aux.and_then(|a| a.get("body_dia_mm")),
            aux.and_then(|a| a.get("actual_shank_mm")),
            aux.and_then(|a| a.get("shank_dia_mm")),
            aux.and_then(|a| a.get("bar_od_mm")),
            aux.and_then(|a| a.get("shank_mm")),
            aux_vals.and_then(|v| v.get("actual_shank_mm")),
            aux_vals.and_then(|v| v.get("shank_dia_mm")),
        ]);
        let body_dia_mm = if clearnc_type == "center_drill" {
            let candidate = first_pos_num(&[
                obj.get("body_dia_mm"),
                obj.get("body_diameter_mm"),
                vals.and_then(|v| v.get("body_dia_mm")),
                vals.and_then(|v| v.get("body_diameter_mm")),
                aux.and_then(|a| a.get("body_dia_mm")),
                aux.and_then(|a| a.get("body_diameter_mm")),
            ])
            .or(shank_dia_mm);
            candidate.filter(|&bd| dia_mm.map_or(true, |d| bd > d + 1e-4))
        } else {
            None
        };
        let pilot_len_mm = if clearnc_type == "center_drill" {
            first_pos_num(&[
                obj.get("pilot_len_mm"),
                obj.get("pilot_length_mm"),
                vals.and_then(|v| v.get("pilot_len_mm")),
                vals.and_then(|v| v.get("pilot_length_mm")),
                aux.and_then(|a| a.get("pilot_len_mm")),
                aux.and_then(|a| a.get("pilot_length_mm")),
                aux_vals.and_then(|v| v.get("pilot_len_mm")),
            ])
        } else {
            None
        };
        let angle_deg = first_pos_num(&[
            obj.get("countersink_angle_deg"),
            obj.get("point_angle_deg"),
            obj.get("angle_deg"),
            vals.and_then(|v| v.get("countersink_angle_deg")),
            vals.and_then(|v| v.get("point_angle_deg")),
            vals.and_then(|v| v.get("angle_deg")),
            aux.and_then(|a| a.get("countersink_angle_deg")),
            aux.and_then(|a| a.get("point_angle_deg")),
            aux.and_then(|a| a.get("angle_deg")),
            aux_vals.and_then(|v| v.get("countersink_angle_deg")),
            aux_vals.and_then(|v| v.get("point_angle_deg")),
        ]);
        let min_bore_mm = first_pos_num(&[
            obj.get("min_bore_mm"),
            obj.get("min_bore_diameter_mm"),
            vals.and_then(|v| v.get("min_bore_mm")),
            vals.and_then(|v| v.get("min_bore_diameter_mm")),
            aux.and_then(|a| a.get("min_bore_mm")),
            aux.and_then(|a| a.get("min_bore_diameter_mm")),
            aux_vals.and_then(|v| v.get("min_bore_diameter_mm")),
        ]);
        let max_reach_mm = first_pos_num(&[
            obj.get("max_reach_mm"),
            obj.get("reach_mm"),
            obj.get("max_overhang_mm"),
            vals.and_then(|v| v.get("max_reach_mm")),
            vals.and_then(|v| v.get("max_overhang_mm")),
            vals.and_then(|v| v.get("reach_mm")),
            aux.and_then(|a| a.get("max_reach_mm")),
            aux.and_then(|a| a.get("reach_mm")),
            aux.and_then(|a| a.get("max_overhang_mm")),
            aux.and_then(|a| a.get("projection_mm")),
            aux_vals.and_then(|v| v.get("max_overhang_mm")),
        ]);
        let max_depth_mm = first_pos_num(&[
            obj.get("max_depth_mm"),
            obj.get("max_groove_depth_mm"),
            obj.get("max_cut_depth_mm"),
            vals.and_then(|v| v.get("max_depth_mm")),
            vals.and_then(|v| v.get("max_groove_depth_mm")),
            aux.and_then(|a| a.get("max_depth_mm")),
            aux.and_then(|a| a.get("max_groove_depth_mm")),
            aux.and_then(|a| a.get("max_cut_depth_mm")),
            aux.and_then(|a| a.get("flute_length_mm")),
            aux_vals.and_then(|v| v.get("max_depth_mm")),
            aux_vals.and_then(|v| v.get("max_groove_depth_mm")),
        ])
        .or_else(|| {
            if clearnc_type == "u_drill" {
                parse_udrill_dia_and_ld(
                    &assembly_id,
                    tool_key.as_deref(),
                    holder_iso.as_deref(),
                    raw_insert_iso.as_deref(),
                )
                .map(|(d, ld)| round3(d * ld))
            } else {
                None
            }
        });
        let pitch_mm = first_pos_num(&[
            obj.get("pitch_mm"),
            obj.get("thread_pitch_mm"),
            vals.and_then(|v| v.get("pitch_mm")),
            aux.and_then(|a| a.get("pitch_mm")),
            aux.and_then(|a| a.get("thread_pitch_mm")),
            aux_vals.and_then(|v| v.get("pitch_mm")),
        ]);
        let hand = first_nonempty_str(&[
            obj.get("hand"),
            vals.and_then(|v| v.get("hand")),
            aux.and_then(|a| a.get("hand")),
            aux_vals.and_then(|v| v.get("hand")),
        ])
        .and_then(normalize_lathe_hand)
        .or_else(|| {
            if matches!(clearnc_type.as_str(), "od_turn" | "id_bore") {
                holder_iso
                    .as_deref()
                    .and_then(|h| derive_hand_from_holder_iso(h, clearnc_type == "id_bore"))
            } else {
                None
            }
        });
        let layout = request
            .get("options")
            .and_then(|o| o.get("layout"))
            .or_else(|| request.get("machine").and_then(|m| m.get("layout")));
        let is_m04_upright_rear = layout
            .and_then(|l| l.get("turning_spindle_direction"))
            .and_then(Value::as_str)
            .is_some_and(|s| s.eq_ignore_ascii_case("M04"))
            || (layout
                .and_then(|l| l.get("insert_faces"))
                .and_then(Value::as_str)
                .is_some_and(|s| s.eq_ignore_ascii_case("up"))
                && layout
                    .and_then(|l| l.get("turret_position"))
                    .and_then(Value::as_str)
                    .is_some_and(|s| s.eq_ignore_ascii_case("rear")))
            || (request
                .get("machine")
                .and_then(|m| m.get("tool_mounting"))
                .and_then(Value::as_str)
                .is_some_and(|s| s.eq_ignore_ascii_case("upright"))
                && request
                    .get("machine")
                    .and_then(|m| m.get("turret"))
                    .and_then(|t| t.as_str().or_else(|| t.get("position").and_then(Value::as_str)))
                    .is_some_and(|s| s.eq_ignore_ascii_case("rear")))
            || request
                .get("machine")
                .and_then(|m| m.get("turret"))
                .and_then(|t| t.get("tool_side"))
                .and_then(Value::as_str)
                .is_some_and(|s| s.eq_ignore_ascii_case("x_positive"));
        let tip_orientation = match (clearnc_type.as_str(), hand.as_deref(), tip_orientation) {
            ("od_turn", Some("left"), None | Some(3)) if is_m04_upright_rear => Some(3),
            ("od_turn", Some("left"), None | Some(3)) => Some(4),
            ("od_turn", Some("right"), None) if is_m04_upright_rear => Some(4),
            ("id_bore", Some("left"), None | Some(2)) if !is_m04_upright_rear => Some(1),
            (_, _, other) => other,
        };

        let insert_iso = if matches!(clearnc_type.as_str(), "od_turn" | "id_bore") {
            raw_insert_iso
                .as_deref()
                .and_then(normalize_iso_turning_insert)
        } else {
            None
        };
        let approach_deg = if matches!(clearnc_type.as_str(), "od_turn" | "id_bore") {
            first_pos_num(&[
                obj.get("approach_deg"),
                obj.get("approach_angle_deg"),
                obj.get("entering_angle_deg"),
                obj.get("kr_deg"),
                vals.and_then(|v| v.get("approach_deg")),
                vals.and_then(|v| v.get("approach_angle_deg")),
                vals.and_then(|v| v.get("entering_angle_deg")),
                aux.and_then(|a| a.get("approach_deg")),
                aux.and_then(|a| a.get("approach_angle_deg")),
                aux.and_then(|a| a.get("entering_angle_deg")),
                aux_vals.and_then(|v| v.get("approach_deg")),
            ])
            .or_else(|| {
                holder_iso
                    .as_deref()
                    .and_then(|h| derive_approach_deg_from_holder_iso(h, clearnc_type == "id_bore"))
            })
            .filter(|&deg| (15.0..=165.0).contains(&deg))
            .map(round3)
        } else {
            None
        };
        let tool_material = first_nonempty_str(&[
            obj.get("tool_material"),
            obj.get("substrate"),
            obj.get("material"),
            vals.and_then(|v| v.get("tool_material")),
            vals.and_then(|v| v.get("substrate")),
            vals.and_then(|v| v.get("material")),
            aux.and_then(|a| a.get("tool_material")),
            aux.and_then(|a| a.get("substrate")),
            aux.and_then(|a| a.get("material")),
            aux_vals.and_then(|v| v.get("tool_material")),
            aux_vals.and_then(|v| v.get("material")),
        ])
        .and_then(normalize_lathe_tool_material)
        .or_else(|| {
            infer_lathe_tool_material(
                &clearnc_type,
                &assembly_id,
                tool_key.as_deref(),
                insert_iso.as_deref(),
            )
        });
        let coolant_type = first_nonempty_str(&[
            obj.get("coolant_type"),
            obj.get("coolant_delivery"),
            vals.and_then(|v| v.get("coolant_type")),
            vals.and_then(|v| v.get("coolant_delivery")),
            aux.and_then(|a| a.get("coolant_type")),
            aux.and_then(|a| a.get("coolant_delivery")),
            aux_vals.and_then(|v| v.get("coolant_type")),
        ])
        .and_then(normalize_lathe_coolant_type)
        .or_else(|| {
            if first_bool(&[
                obj.get("through_coolant"),
                obj.get("tsc"),
                vals.and_then(|v| v.get("through_coolant")),
                aux.and_then(|a| a.get("through_coolant")),
            ]) == Some(true)
            {
                Some("through_spindle".to_string())
            } else if clearnc_type == "id_bore"
                && holder_iso.as_deref().is_some_and(holder_iso_has_internal_coolant)
            {
                Some("through_spindle".to_string())
            } else {
                None
            }
        });
        let ref_edge = if matches!(
            clearnc_type.as_str(),
            "part_off" | "od_groove" | "id_groove" | "face_groove"
        ) {
            first_nonempty_str(&[
                obj.get("ref_edge"),
                obj.get("reference_edge"),
                vals.and_then(|v| v.get("ref_edge")),
                vals.and_then(|v| v.get("reference_edge")),
                aux.and_then(|a| a.get("ref_edge")),
                aux.and_then(|a| a.get("reference_edge")),
                aux_vals.and_then(|v| v.get("ref_edge")),
            ])
            .and_then(normalize_lathe_ref_edge)
        } else {
            None
        };
        let mounting = first_nonempty_str(&[
            obj.get("mounting"),
            obj.get("tool_mounting"),
            vals.and_then(|v| v.get("mounting")),
            aux.and_then(|a| a.get("mounting")),
            aux_vals.and_then(|v| v.get("mounting")),
        ])
        .and_then(normalize_lathe_mounting);
        let comp_mode = if matches!(clearnc_type.as_str(), "od_turn" | "id_bore") {
            first_nonempty_str(&[
                obj.get("comp_mode"),
                vals.and_then(|v| v.get("comp_mode")),
                aux.and_then(|a| a.get("comp_mode")),
                aux_vals.and_then(|v| v.get("comp_mode")),
            ])
            .and_then(normalize_lathe_comp_mode)
        } else {
            None
        };
        let tip_offset_mm = if matches!(clearnc_type.as_str(), "od_thread" | "id_thread") {
            first_pos_num(&[
                obj.get("tip_offset_mm"),
                obj.get("tip_offset"),
                obj.get("lead_offset_mm"),
                vals.and_then(|v| v.get("tip_offset_mm")),
                vals.and_then(|v| v.get("tip_offset")),
                aux.and_then(|a| a.get("tip_offset_mm")),
                aux.and_then(|a| a.get("tip_offset")),
                aux_vals.and_then(|v| v.get("tip_offset_mm")),
            ])
            .map(round3)
        } else {
            None
        };
        let wiper = first_bool(&[
            obj.get("wiper"),
            vals.and_then(|v| v.get("wiper")),
            aux.and_then(|a| a.get("wiper")),
            aux_vals.and_then(|v| v.get("wiper")),
        ])
        .or_else(|| {
            if matches!(clearnc_type.as_str(), "od_turn" | "id_bore")
                && insert_iso.as_deref().is_some_and(insert_iso_is_wiper)
            {
                Some(true)
            } else {
                None
            }
        });
        let depth_ref = if matches!(
            clearnc_type.as_str(),
            "twist_drill" | "u_drill" | "center_drill" | "spot_drill"
        ) {
            first_nonempty_str(&[
                obj.get("depth_ref"),
                vals.and_then(|v| v.get("depth_ref")),
                aux.and_then(|a| a.get("depth_ref")),
                aux_vals.and_then(|v| v.get("depth_ref")),
            ])
            .and_then(normalize_lathe_depth_ref)
        } else {
            None
        };

        let holder_item_id = first_nonempty_str(&[obj.get("holder_item_id")]).map(str::to_string);
        let insert_item_id = first_nonempty_str(&[obj.get("insert_item_id")]).map(str::to_string);
        let tool_source = first_nonempty_str(&[obj.get("source")]).map(str::to_string);

        // Consolidate duplicate turning/boring tool entries that represent the exact same physical
        // holder + insert (e.g., `inv_od_rough_*` and `inv_od_finish_*` from the same single holder
        // & insert across Setup 1 and Setup 2) onto one turret station so ClearNC never requests
        // two stations for one physical tool.
        if matches!(clearnc_type.as_str(), "od_turn" | "id_bore") {
            let norm_iso = |opt: Option<&str>| -> Option<String> {
                opt.map(|s| s.split_whitespace().collect::<String>().to_ascii_uppercase())
                    .filter(|s| !s.is_empty())
            };
            let cand_hiso = norm_iso(holder_iso.as_deref());
            let cand_iiso = norm_iso(insert_iso.as_deref().or(raw_insert_iso.as_deref()));
            let dup_idx = specs.iter().enumerate().position(|(i, existing)| {
                if existing.clearnc_type != clearnc_type
                    || existing.hand != hand
                    || existing.tip_orientation != tip_orientation
                {
                    return false;
                }
                let nr_ok = match (existing.nose_radius_mm, nose_radius_mm) {
                    (Some(a), Some(b)) => (a - b).abs() <= 1e-4,
                    (None, None) => true,
                    _ => false,
                };
                if !nr_ok {
                    return false;
                }
                let (ref ex_hid, ref ex_iid, ref ex_src) = spec_physical_ids[i];
                if let (Some(h1), Some(h2)) = (ex_hid.as_deref(), holder_item_id.as_deref()) {
                    return h1 == h2 && ex_iid.as_deref() == insert_item_id.as_deref();
                }
                let both_mounted_distinct = ex_src.as_deref() == Some("d2o_turret")
                    && tool_source.as_deref() == Some("d2o_turret")
                    && existing.station != station;
                if both_mounted_distinct {
                    return false;
                }
                existing.assembly_id == assembly_id
                    && cand_hiso.is_some()
                    && norm_iso(existing.holder_iso.as_deref()) == cand_hiso
                    && norm_iso(existing.insert_iso.as_deref()) == cand_iiso
            });
            if let Some(idx) = dup_idx {
                if let Some(tk) = tool_key {
                    if specs[idx].tool_key.as_deref() != Some(tk.as_str())
                        && !specs[idx].alias_keys.contains(&tk)
                    {
                        specs[idx].alias_keys.push(tk);
                    }
                }
                if specs[idx].assembly_id != assembly_id
                    && !specs[idx].alias_keys.contains(&assembly_id)
                {
                    specs[idx].alias_keys.push(assembly_id);
                }
                continue;
            }
        }

        let base_key = format!("t{:02}_{}", station, sanitize_ident(&clearnc_type));
        let mut key = base_key.clone();
        let mut suffix = 2usize;
        while offsets.contains_key(&key) {
            key = format!("{base_key}_{suffix}");
            suffix += 1;
        }

        offsets.insert(
            key.clone(),
            ClearncToolOffset {
                tool_number: station,
                length_offset: offset_number,
                diameter_offset: offset_number,
                pocket: Some(station),
            },
        );
        spec_physical_ids.push((holder_item_id, insert_item_id, tool_source));
        specs.push(ClearncLatheToolSpec {
            key,
            assembly_id,
            tool_key,
            alias_keys: Vec::new(),
            role,
            clearnc_type,
            station,
            offset_number,
            nose_radius_mm,
            tip_orientation,
            width_mm,
            dia_mm,
            shank_dia_mm,
            body_dia_mm,
            pilot_len_mm,
            angle_deg,
            min_bore_mm,
            max_reach_mm,
            max_depth_mm,
            pitch_mm,
            hand,
            insert_iso,
            holder_iso,
            approach_deg,
            tool_material,
            coolant_type,
            ref_edge,
            mounting,
            comp_mode,
            tip_offset_mm,
            wiper,
            depth_ref,
            rigid_tap,
            tapping_holder,
        });
    }

    if specs.is_empty() {
        return Err("lathe result_v1 produced zero valid tools".to_string());
    }
    specs.sort_by_key(|t| (t.station, t.key.clone()));
    Ok((specs, offsets))
}

/// Translate live D2O `result_v1["setups"]` into typed ClearNC lathe workholding contracts
/// supporting Op 1 / Op 2 multi-setup flips, soft-jaw detection (`jaws: "soft"` / `jaw_kind` /
/// `soft_jaws`), boolean or object `tailstock`, and per-setup stock dimensions.
pub fn adapt_lathe_workholding(
    result: &Value,
    _request: &Value,
) -> Result<Vec<ClearncLatheWorkholding>, String> {
    let setups = result
        .get("setups")
        .and_then(Value::as_array)
        .filter(|arr| !arr.is_empty())
        .ok_or_else(|| "lathe result_v1 missing non-empty setups[] array".to_string())?;

    let top_stock_len = result
        .get("stock")
        .and_then(|s| num_opt(s.get("length_mm")).or_else(|| num_opt(s.get("blank_length_mm"))))
        .filter(|&l| l > 0.0);
    let has_centre_hole = result
        .get("centre_hole")
        .is_some_and(|v| v.is_object());
    let tailstock_ops_by_setup: HashSet<String> = result
        .get("operations")
        .and_then(Value::as_array)
        .map(|ops| {
            ops.iter()
                .filter_map(|op| {
                    let tb = op.get("tailstock_before").and_then(Value::as_str)?;
                    if tb.eq_ignore_ascii_case("engage") {
                        op.get("setup_id").and_then(Value::as_str).map(str::to_string)
                    } else {
                        None
                    }
                })
                .collect()
        })
        .unwrap_or_default();

    let mut out = Vec::with_capacity(setups.len());
    for (idx, setup) in setups.iter().enumerate() {
        let setup_id = setup
            .get("setup_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| format!("lathe setups[{idx}] missing setup_id"))?
            .to_string();
        let wh = setup
            .get("workholding")
            .and_then(Value::as_object)
            .ok_or_else(|| format!("lathe setup '{setup_id}' missing workholding object"))?;
        let setup_stock = setup.get("stock").and_then(Value::as_object);
        let setup_stock_length_mm = setup_stock
            .and_then(|s| num_opt(s.get("length_mm")).or_else(|| num_opt(s.get("blank_length_mm"))))
            .filter(|&v| v > 0.0);
        let setup_stock_dia_mm = setup_stock
            .and_then(|s| {
                num_opt(s.get("diameter_mm"))
                    .or_else(|| num_opt(s.get("bar_diameter_mm")))
                    .or_else(|| num_opt(s.get("across_flats_mm")).map(|af| af * 2.0 / 3.0_f64.sqrt()))
            })
            .filter(|&v| v > 0.0);

        let grip_diameter_mm = num_opt(wh.get("grip_diameter_mm"))
            .filter(|&v| v > 0.0)
            .ok_or_else(|| format!("lathe setup '{setup_id}' missing positive grip_diameter_mm"))?;
        let grip_length_mm = num_opt(wh.get("grip_length_mm"))
            .filter(|&v| v > 0.0)
            .ok_or_else(|| format!("lathe setup '{setup_id}' missing positive grip_length_mm"))?;
        let stick_out_mm = num_opt(wh.get("stick_out_mm"))
            .or_else(|| {
                setup_stock_length_mm
                    .or(top_stock_len)
                    .map(|l| l - grip_length_mm)
            })
            .filter(|&v| v > 0.0)
            .ok_or_else(|| format!("lathe setup '{setup_id}' missing positive stick_out_mm"))?;

        let stock_is_hex = result
            .get("stock")
            .and_then(|s| s.get("form"))
            .and_then(Value::as_str)
            .is_some_and(|f| f.eq_ignore_ascii_case("hex_bar"))
            || result
                .get("stock")
                .and_then(|s| num_opt(s.get("across_flats_mm")))
                .is_some_and(|v| v > 0.0);

        let chuck_raw = wh
            .get("type")
            .or_else(|| wh.get("chuck"))
            .and_then(Value::as_str)
            .unwrap_or("hard_3jaw")
            .to_ascii_lowercase();
        let jaws_raw = wh
            .get("jaws")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        let jaw_kind_raw = wh
            .get("jaw_kind")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        let has_soft_jaws_obj = wh.get("soft_jaws").is_some_and(|v| !v.is_null());
        let grip_surface = wh
            .get("grip_surface")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string);

        let chuck_type = if chuck_raw.contains("collet_hex")
            || (chuck_raw.contains("collet")
                && (chuck_raw.contains("hex")
                    || stock_is_hex
                    || grip_surface
                        .as_deref()
                        .is_some_and(|gs| gs.to_ascii_lowercase().contains("hex"))))
        {
            "collet_hex".to_string()
        } else if chuck_raw.contains("collet") {
            "collet".to_string()
        } else if chuck_raw.contains("4jaw") || chuck_raw.contains("4_jaw") || chuck_raw.contains("four_jaw") {
            "4jaw".to_string()
        } else if chuck_raw.contains("faceplate") {
            "faceplate".to_string()
        } else if chuck_raw.contains("between_centers") || chuck_raw.contains("between_centres") {
            "between_centers".to_string()
        } else if chuck_raw.contains("soft")
            || jaws_raw.contains("soft")
            || jaw_kind_raw.contains("soft")
            || has_soft_jaws_obj
        {
            "soft_3jaw".to_string()
        } else {
            "hard_3jaw".to_string()
        };

        let work_offset = setup
            .get("work_offset")
            .or_else(|| setup.get("datum").and_then(|d| d.get("work_offset")))
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or(if idx == 0 { "G54" } else { "G55" })
            .to_string();
        let tailstock = setup.get("tailstock");
        let tailstock_engaged = tailstock
            .and_then(|t| {
                t.as_bool()
                    .or_else(|| t.get("engaged").and_then(Value::as_bool))
                    .or_else(|| t.get("used").and_then(Value::as_bool))
            })
            .unwrap_or(false)
            || tailstock_ops_by_setup.contains(&setup_id);
        let tailstock_z_mm = tailstock
            .and_then(|t| num_opt(t.get("contact_z_mm")).or_else(|| num_opt(t.get("z_mm"))).or_else(|| num_opt(t.get("center_z_mm"))))
            .or_else(|| if tailstock_engaged && has_centre_hole { Some(0.0) } else { None });
        let tailstock_mode = tailstock
            .and_then(|t| t.get("mode").and_then(Value::as_str))
            .or_else(|| wh.get("tailstock_mode").and_then(Value::as_str))
            .and_then(normalize_lathe_tailstock_op_mode);
        let tailstock_pre_centered = first_bool(&[
            wh.get("tailstock_pre_centered"),
            setup.get("tailstock_pre_centered"),
            tailstock.and_then(|t| t.get("pre_centered")),
        ])
        .unwrap_or(false);
        let steady_rest = wh
            .get("steady_rest")
            .or_else(|| setup.get("steady_rest"))
            .and_then(|sr| {
                sr.as_bool()
                    .or_else(|| sr.get("engaged").and_then(Value::as_bool))
                    .or_else(|| sr.get("used").and_then(Value::as_bool))
                    .or_else(|| sr.get("present").and_then(Value::as_bool))
            })
            .unwrap_or(false);
        let workpiece = first_nonempty_str(&[
            wh.get("workpiece"),
            setup.get("workpiece"),
        ])
        .and_then(normalize_lathe_workpiece_mode)
        .or_else(|| {
            if idx > 0
                && first_bool(&[
                    wh.get("bar_pull"),
                    setup.get("bar_pull"),
                    wh.get("bar_feed"),
                    setup.get("bar_feed"),
                ]) == Some(true)
            {
                Some("remaining_stock".to_string())
            } else {
                None
            }
        });
        let flipped = first_bool(&[wh.get("flipped"), setup.get("flipped")]).or_else(|| {
            first_nonempty_str(&[wh.get("flip"), setup.get("flip")]).map(|f| {
                !matches!(
                    f.trim().to_ascii_lowercase().as_str(),
                    "none" | "same" | "keep" | "false" | "same_way" | ""
                )
            })
        });
        let pause = first_nonempty_str(&[wh.get("pause"), setup.get("pause")])
            .and_then(normalize_lathe_setup_pause);
        let datum_obj = setup.get("datum").and_then(Value::as_object);
        let part_length_mm = first_pos_num(&[
            wh.get("part_length_mm"),
            wh.get("part_length"),
            setup.get("part_length_mm"),
            datum_obj.and_then(|d| d.get("part_length_mm")),
            datum_obj.and_then(|d| d.get("part_length")),
        ]);
        let z_zero = first_nonempty_str(&[
            datum_obj.and_then(|d| d.get("z_zero")),
            setup.get("z_zero"),
            wh.get("z_zero"),
        ])
        .and_then(normalize_lathe_z_zero);
        let z_shift = first_nonempty_str(&[
            datum_obj.and_then(|d| d.get("z_shift")),
            setup.get("z_shift"),
            wh.get("z_shift"),
        ])
        .and_then(normalize_lathe_z_shift);
        let face_allowance_mm = first_pos_num(&[
            setup.get("face_allowance_mm"),
            setup_stock.and_then(|s| s.get("face_allowance_mm")),
            datum_obj.and_then(|d| d.get("face_allowance_mm")),
            datum_obj.and_then(|d| d.get("face_allowance")),
            wh.get("face_allowance_mm"),
        ]);
        let jaw_face_z_mm = num_opt(wh.get("jaw_face_z_mm")).unwrap_or(-stick_out_mm);

        out.push(ClearncLatheWorkholding {
            setup_id,
            chuck_type,
            grip_diameter_mm: round3(grip_diameter_mm),
            grip_length_mm: round3(grip_length_mm),
            stick_out_mm: round3(stick_out_mm),
            jaw_face_z_mm: round3(jaw_face_z_mm),
            work_offset,
            tailstock_engaged,
            tailstock_z_mm: tailstock_z_mm.map(round3),
            tailstock_mode,
            tailstock_pre_centered,
            steady_rest,
            workpiece,
            flipped,
            pause,
            part_length_mm: part_length_mm.map(round3),
            z_zero,
            z_shift,
            face_allowance_mm: face_allowance_mm.map(round3),
            grip_surface,
            setup_stock_length_mm: setup_stock_length_mm.map(round3),
            setup_stock_dia_mm: setup_stock_dia_mm.map(round3),
        });
    }
    Ok(out)
}

fn extract_magazine_mounts(state: &Value, posted: &Value) -> HashMap<String, ClearncToolOffset> {
    let mut out = HashMap::new();
    // 1. Live `state["magazine"]["mounts" | "pockets" | "tools"]` or `state["mounts"]`
    for source in [
        state.get("magazine").and_then(|m| m.get("mounts")),
        state.get("magazine").and_then(|m| m.get("pockets")),
        state.get("magazine").and_then(|m| m.get("tools")),
        state.get("mounts"),
    ] {
        if let Some(map) = source.and_then(Value::as_object) {
            for (asm_id, mount) in map {
                if let Some(off) = parse_mount_offset(mount) {
                    out.insert(asm_id.clone(), off);
                }
            }
        } else if let Some(arr) = source.and_then(Value::as_array) {
            for mount in arr {
                if let Some(asm_id) = mount
                    .get("assembly_id")
                    .or_else(|| mount.get("catalog_id"))
                    .and_then(Value::as_str)
                {
                    if let Some(off) = parse_mount_offset(mount) {
                        out.insert(asm_id.to_string(), off);
                    }
                }
            }
        }
    }
    // 2. Fallback to `posted["setups"][]["tools"][]`
    if let Some(setups) = posted.get("setups").and_then(Value::as_array) {
        for s in setups {
            if let Some(tools) = s.get("tools").and_then(Value::as_array) {
                for t in tools {
                    if let Some(asm_id) = t
                        .get("assembly_id")
                        .or_else(|| t.get("catalog_id"))
                        .and_then(Value::as_str)
                    {
                        if !out.contains_key(asm_id) {
                            if let Some(off) = parse_mount_offset(t) {
                                out.insert(asm_id.to_string(), off);
                            }
                        }
                    }
                }
            }
        }
    }
    out
}

fn parse_mount_offset(v: &Value) -> Option<ClearncToolOffset> {
    let t = v.get("tool_number").and_then(Value::as_u64)? as usize;
    if t == 0 {
        return None;
    }
    let h = v
        .get("length_offset_number")
        .and_then(Value::as_u64)
        .map(|n| n as usize)
        .unwrap_or(t);
    let d = v
        .get("diameter_offset_number")
        .and_then(Value::as_u64)
        .map(|n| n as usize)
        .unwrap_or(t);
    let pocket = v.get("pocket").and_then(Value::as_u64).map(|n| n as usize);
    Some(ClearncToolOffset {
        tool_number: t,
        length_offset: h,
        diameter_offset: d,
        pocket,
    })
}

fn extract_g52_shift(setup_posted: &Value) -> Option<[f64; 3]> {
    let shift = setup_posted
        .get("shift")
        .or_else(|| setup_posted.get("datum").and_then(|d| d.get("shift")))?;
    let obj = shift.as_object()?;
    let x = num_opt(obj.get("x")).unwrap_or(0.0);
    let y = num_opt(obj.get("y")).unwrap_or(0.0);
    let z = num_opt(obj.get("z")).unwrap_or(0.0);
    if x.abs() < 1e-6 && y.abs() < 1e-6 && z.abs() < 1e-6 {
        return None;
    }
    Some([round3(x), round3(y), round3(z)])
}

fn placement_center_xy(placement: &serde_json::Map<String, Value>) -> (f64, f64) {
    if let Some(arr) = placement.get("center_mm").and_then(Value::as_array) {
        if arr.len() >= 2 {
            let cx = num_opt(arr.first()).unwrap_or(0.0);
            let cy = num_opt(arr.get(1)).unwrap_or(0.0);
            return (cx, cy);
        }
    }
    (0.0, 0.0)
}

fn extract_clamps_from_placement(
    placement: &serde_json::Map<String, Value>,
    out: &mut Vec<ClearncClampSpec>,
) {
    let view = placement.get("view").and_then(Value::as_object);
    let hardware = view
        .and_then(|v| v.get("hardware"))
        .and_then(Value::as_object);
    let default_strap_w = num_opt(placement.get("strap_width_mm"))
        .or_else(|| view.and_then(|v| num_opt(v.get("strap_width_mm"))))
        .unwrap_or(30.0);
    let strap_thick = num_opt(placement.get("strap_thickness_mm"))
        .or_else(|| hardware.and_then(|h| num_opt(h.get("strap_thickness_mm"))))
        .unwrap_or(18.0);
    let nut_h = hardware
        .and_then(|h| num_opt(h.get("nut_height_mm")))
        .unwrap_or(12.0);
    let stud_proj = hardware
        .and_then(|h| num_opt(h.get("stud_projection_mm")))
        .unwrap_or(15.0);
    let washer_dia = num_opt(placement.get("stud_dia_mm"))
        .or_else(|| hardware.and_then(|h| num_opt(h.get("washer_diameter_mm"))))
        .or_else(|| hardware.and_then(|h| num_opt(h.get("stud_diameter_mm"))))
        .unwrap_or(22.0);
    let default_stud_z_top = num_opt(placement.get("stud_height_mm"))
        .or_else(|| num_opt(placement.get("stud_z_top_mm")))
        .map(round3)
        .unwrap_or_else(|| round3(strap_thick + nut_h + stud_proj));

    // 1. Live `milling_placement` schema: `clampings: [[Clamp], ...]` (1 or 2 stages)
    //    with `pad_mm` (`[px, py]` point OR `[x0, x1, y0, y1]` box) and `stud_mm` in table
    //    coordinates (subtract `center_mm`).
    if let Some(stages_arr) = placement.get("clampings").and_then(Value::as_array) {
        let (cx, cy) = placement_center_xy(placement);
        for (stage_idx, stage_val) in stages_arr.iter().enumerate() {
            let Some(stage_clamps) = stage_val.as_array() else {
                continue;
            };
            let stage_num = ((stage_idx + 1).min(255)) as u8;
            for (ci, c) in stage_clamps.iter().enumerate() {
                let pad = c.get("pad_mm").and_then(Value::as_array);
                let stud = c.get("stud_mm").and_then(Value::as_array);
                if let (Some(p_arr), Some(s_arr)) = (pad, stud) {
                    if p_arr.len() >= 2 && s_arr.len() >= 2 {
                        let sx = num_opt(s_arr.first()).unwrap_or(0.0) - cx;
                        let sy = num_opt(s_arr.get(1)).unwrap_or(0.0) - cy;
                        let edge = c.get("edge").and_then(Value::as_str).unwrap_or("clamp");
                        let (x_min, x_max, y_min, y_max, stud_offset) = if p_arr.len() >= 4 {
                            // 4-element pad box `[x0, x1, y0, y1]` in table coordinates.
                            // `stud_offset` is distance from the clamp's inward part-bite tip back to the stud.
                            let x0 = num_opt(p_arr.first()).unwrap_or(0.0) - cx;
                            let x1 = num_opt(p_arr.get(1)).unwrap_or(0.0) - cx;
                            let y0 = num_opt(p_arr.get(2)).unwrap_or(0.0) - cy;
                            let y1 = num_opt(p_arr.get(3)).unwrap_or(0.0) - cy;
                            let bx0 = x0.min(x1);
                            let bx1 = x0.max(x1);
                            let by0 = y0.min(y1);
                            let by1 = y0.max(y1);
                            let so = match edge.trim().to_ascii_lowercase().as_str() {
                                "-x" | "left" => (bx1 - sx).abs(),
                                "+x" | "x" | "right" => (sx - bx0).abs(),
                                "-y" | "front" => (by1 - sy).abs(),
                                "+y" | "y" | "rear" | "back" => (sy - by0).abs(),
                                _ => {
                                    let px = 0.5 * (bx0 + bx1);
                                    let py = 0.5 * (by0 + by1);
                                    (sx - px).hypot(sy - py)
                                }
                            }
                            .max(0.0);
                            (bx0, bx1, by0, by1, so)
                        } else {
                            // Live 2-element pad point `[px, py]` + stud point `[sx, sy]`.
                            // A strap clamp spans from its part-bite nose `pad` to its `heel`
                            // along the pad->stud axis; `strap_w` (±half_w) applies ONLY
                            // perpendicular to that axis (never elongating the bite nose deeper
                            // onto the workpiece!).
                            let px = num_opt(p_arr.first()).unwrap_or(0.0) - cx;
                            let py = num_opt(p_arr.get(1)).unwrap_or(0.0) - cy;
                            let hx = 2.0 * sx - px;
                            let hy = 2.0 * sy - py;
                            let strap_w = c
                                .get("strap")
                                .and_then(|s| num_opt(s.get("width_mm")))
                                .unwrap_or(default_strap_w)
                                .max(10.0);
                            let half_w = strap_w * 0.5;
                            if (px - sx).abs() >= (py - sy).abs() {
                                // X-oriented strap (±X edge): length along X, width along Y
                                (
                                    px.min(hx),
                                    px.max(hx),
                                    py.min(hy) - half_w,
                                    py.max(hy) + half_w,
                                    (sx - px).abs(),
                                )
                            } else {
                                // Y-oriented strap (±Y edge): width along X, length along Y
                                (
                                    px.min(hx) - half_w,
                                    px.max(hx) + half_w,
                                    py.min(hy),
                                    py.max(hy),
                                    (sy - py).abs(),
                                )
                            }
                        };
                        let name = c
                            .get("name")
                            .or_else(|| c.get("label"))
                            .and_then(Value::as_str)
                            .map(str::to_string)
                            .unwrap_or_else(|| format!("clamp_s{stage_num}_{}_{}", sanitize_ident(edge), ci + 1));
                        out.push(ClearncClampSpec {
                            name,
                            x_min_mm: round3(x_min),
                            x_max_mm: round3(x_max),
                            y_min_mm: round3(y_min),
                            y_max_mm: round3(y_max),
                            z_top_mm: round3(strap_thick),
                            clamping_stage: stage_num,
                            stud_z_top_mm: Some(default_stud_z_top),
                            stud_offset_mm: Some(round3(stud_offset)),
                            stud_dia_mm: Some(round3(washer_dia)),
                        });
                    }
                }
            }
        }
    }

    // 2. Fallback to `view.solids` (already in setup-local workpiece-centered coordinates)
    //    if `clampings` wasn't populated directly.
    if out.is_empty() {
        if let Some(solids) = view.and_then(|v| v.get("solids")).and_then(Value::as_array) {
            let mut stud_tops_by_stage_label: HashMap<(u8, String), (f64, f64)> = HashMap::new();
            for s in solids {
                let skind = s.get("kind").and_then(Value::as_str).unwrap_or("");
                if matches!(skind, "stud" | "nut") {
                    if let Some(bx) = s.get("box").and_then(Value::as_array).filter(|b| b.len() >= 6) {
                        let stg = s.get("clamping").and_then(Value::as_u64).unwrap_or(1).clamp(1, 255) as u8;
                        let lbl = s.get("label").and_then(Value::as_str).unwrap_or("").to_string();
                        let z1 = num_opt(bx.get(5)).unwrap_or(default_stud_z_top);
                        let dia = (num_opt(bx.get(1)).unwrap_or(0.0) - num_opt(bx.get(0)).unwrap_or(0.0)).abs();
                        stud_tops_by_stage_label
                            .entry((stg, lbl))
                            .and_modify(|(zt, d)| {
                                *zt = zt.max(z1);
                                *d = d.max(dia);
                            })
                            .or_insert((z1, dia));
                    }
                }
            }
            for (si, s) in solids.iter().enumerate() {
                let skind = s.get("kind").and_then(Value::as_str).unwrap_or("");
                if !matches!(skind, "strap" | "edge_clamp" | "angle_clamp") {
                    continue;
                }
                let Some(bx) = s.get("box").and_then(Value::as_array).filter(|b| b.len() >= 6) else {
                    continue;
                };
                let stg = s.get("clamping").and_then(Value::as_u64).unwrap_or(1).clamp(1, 255) as u8;
                let lbl = s.get("label").and_then(Value::as_str).unwrap_or("").to_string();
                let stud_info = stud_tops_by_stage_label.get(&(stg, lbl.clone())).copied();
                let name = if lbl.is_empty() {
                    format!("{skind}_s{stg}_{}", si + 1)
                } else {
                    format!("s{stg}_{}_{}", sanitize_ident(&lbl), si + 1)
                };
                out.push(ClearncClampSpec {
                    name,
                    x_min_mm: round3(num_opt(bx.first()).unwrap_or(-10.0)),
                    x_max_mm: round3(num_opt(bx.get(1)).unwrap_or(10.0)),
                    y_min_mm: round3(num_opt(bx.get(2)).unwrap_or(-10.0)),
                    y_max_mm: round3(num_opt(bx.get(3)).unwrap_or(10.0)),
                    z_top_mm: round3(num_opt(bx.get(5)).unwrap_or(strap_thick)),
                    clamping_stage: stg,
                    stud_z_top_mm: stud_info.map(|(zt, _)| round3(zt)),
                    stud_offset_mm: None,
                    stud_dia_mm: stud_info.filter(|(_, d)| *d > 1.0).map(|(_, d)| round3(d)),
                });
            }
        }
    }

    // 3. Legacy simplified schema: `clamps` / `first_clamps` / `second_clamps`.
    if out.is_empty() {
        let sources: Vec<(u8, Option<&Value>)> = vec![
            (1, placement.get("clamps")),
            (1, placement.get("first_clamps")),
            (2, placement.get("second_clamps")),
        ];
        for (stage, val) in sources {
            let Some(arr) = val.and_then(Value::as_array) else {
                continue;
            };
            for (i, c) in arr.iter().enumerate() {
                let name = c
                    .get("name")
                    .or_else(|| c.get("id"))
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("clamp_s{stage}_{}", i + 1));
                let x_min = num_opt(c.get("x_min_mm")).or_else(|| num_opt(c.get("x_min"))).unwrap_or(-10.0);
                let x_max = num_opt(c.get("x_max_mm")).or_else(|| num_opt(c.get("x_max"))).unwrap_or(10.0);
                let y_min = num_opt(c.get("y_min_mm")).or_else(|| num_opt(c.get("y_min"))).unwrap_or(-10.0);
                let y_max = num_opt(c.get("y_max_mm")).or_else(|| num_opt(c.get("y_max"))).unwrap_or(10.0);
                let z_top = num_opt(c.get("z_top_mm"))
                    .or_else(|| num_opt(c.get("height_mm")))
                    .unwrap_or(18.0);
                let stud_z_top = num_opt(c.get("stud_z_top_mm")).or_else(|| num_opt(c.get("stud_z_top")));
                let stud_offset = num_opt(c.get("stud_offset_mm")).or_else(|| num_opt(c.get("stud_offset")));
                let stud_dia = num_opt(c.get("stud_dia_mm")).or_else(|| num_opt(c.get("stud_dia")));
                out.push(ClearncClampSpec {
                    name,
                    x_min_mm: round3(x_min),
                    x_max_mm: round3(x_max),
                    y_min_mm: round3(y_min),
                    y_max_mm: round3(y_max),
                    z_top_mm: round3(z_top),
                    clamping_stage: stage,
                    stud_z_top_mm: stud_z_top.map(round3),
                    stud_offset_mm: stud_offset.map(round3),
                    stud_dia_mm: stud_dia.map(round3),
                });
            }
        }
    }
}

fn extract_edge_clamps_from_placement(
    placement: &serde_json::Map<String, Value>,
    stock_z: f64,
    out: &mut Vec<ClearncClampSpec>,
) {
    let (cx, cy) = placement_center_xy(placement);
    let view = placement.get("view").and_then(Value::as_object);
    let edge_h = num_opt(placement.get("edge_height_mm"))
        .or_else(|| view.and_then(|v| num_opt(v.get("edge_height_mm"))))
        .unwrap_or((stock_z * 0.6).clamp(5.0, 25.0));
    let z_top = round3((-stock_z + edge_h).max(-stock_z + 2.0));
    let items = placement
        .get("edge_clamps")
        .or_else(|| view.and_then(|v| v.get("edge_clamps")))
        .and_then(Value::as_array);
    if let Some(arr) = items {
        for (i, item) in arr.iter().enumerate() {
            if let Some(bx) = item.get("box_mm").and_then(Value::as_array).filter(|b| b.len() >= 4) {
                let kind_s = item.get("kind").and_then(Value::as_str).unwrap_or("edge_clamp");
                let edge_s = item.get("edge").and_then(Value::as_str).unwrap_or("");
                let name = format!("{}_{}_{}", sanitize_ident(kind_s), sanitize_ident(edge_s), i + 1);
                out.push(ClearncClampSpec {
                    name,
                    x_min_mm: round3(num_opt(bx.first()).unwrap_or(0.0) - cx),
                    x_max_mm: round3(num_opt(bx.get(1)).unwrap_or(0.0) - cx),
                    y_min_mm: round3(num_opt(bx.get(2)).unwrap_or(0.0) - cy),
                    y_max_mm: round3(num_opt(bx.get(3)).unwrap_or(0.0) - cy),
                    z_top_mm: z_top,
                    clamping_stage: 1,
                    stud_z_top_mm: None,
                    stud_offset_mm: None,
                    stud_dia_mm: None,
                });
            }
        }
    }
    if out.is_empty() {
        extract_clamps_from_placement(placement, out);
    }
}

fn extract_dowel_subplate_from_placement(
    placement: &serde_json::Map<String, Value>,
    stock_z: f64,
    pins_out: &mut Vec<ClearncDowelPinSpec>,
    supports_out: &mut Vec<ClearncUnderSupportSpec>,
) {
    let (cx, cy) = placement_center_xy(placement);
    let view = placement.get("view").and_then(Value::as_object);
    let dowels = placement
        .get("dowels")
        .or_else(|| view.and_then(|v| v.get("dowels")))
        .and_then(Value::as_array);
    if let Some(arr) = dowels {
        for (i, d) in arr.iter().enumerate() {
            let (px, py) = if let Some(c) = d.get("center_mm").and_then(Value::as_array).filter(|a| a.len() >= 2) {
                (num_opt(c.first()).unwrap_or(0.0) - cx, num_opt(c.get(1)).unwrap_or(0.0) - cy)
            } else {
                (
                    num_opt(d.get("x_mm")).or_else(|| num_opt(d.get("x"))).unwrap_or(0.0),
                    num_opt(d.get("y_mm")).or_else(|| num_opt(d.get("y"))).unwrap_or(0.0),
                )
            };
            let dia = num_opt(d.get("diameter_mm"))
                .or_else(|| num_opt(d.get("dia_mm")))
                .filter(|&v| v > 0.0)
                .unwrap_or(6.0);
            let height = num_opt(d.get("height_mm"))
                .filter(|&v| v > 0.0)
                .unwrap_or_else(|| (stock_z * 0.5).clamp(6.0, 14.0));
            let name = d
                .get("name")
                .and_then(Value::as_str)
                .map(str::to_string)
                .unwrap_or_else(|| format!("dowel_{}", i + 1));
            pins_out.push(ClearncDowelPinSpec {
                name,
                x_mm: round3(px),
                y_mm: round3(py),
                dia_mm: round3(dia),
                height_mm: round3(height),
            });
        }
    }
    if let Some(sp) = placement
        .get("sub_plate")
        .or_else(|| view.and_then(|v| v.get("sub_plate")))
        .and_then(Value::as_object)
    {
        if let Some(bx) = sp.get("box_mm").and_then(Value::as_array).filter(|b| b.len() >= 4) {
            let x0 = num_opt(bx.first()).unwrap_or(0.0) - cx;
            let x1 = num_opt(bx.get(1)).unwrap_or(0.0) - cx;
            let y0 = num_opt(bx.get(2)).unwrap_or(0.0) - cy;
            let y1 = num_opt(bx.get(3)).unwrap_or(0.0) - cy;
            let sx = (x1 - x0).abs();
            let sy = (y1 - y0).abs();
            if sx > 1.0 && sy > 1.0 {
                let thick = num_opt(sp.get("thickness_mm")).filter(|&v| v > 0.0).unwrap_or(25.0);
                let spoil = num_opt(sp.get("spoil_mm")).unwrap_or(0.0).max(0.0);
                supports_out.push(ClearncUnderSupportSpec {
                    kind: "riser".to_string(),
                    name: "sub_plate".to_string(),
                    x_mm: round3(0.5 * (x0 + x1)),
                    y_mm: round3(0.5 * (y0 + y1)),
                    sx_mm: round3(sx),
                    sy_mm: round3(sy),
                    z_top_mm: round3(-stock_z - spoil),
                    height_mm: round3(thick),
                });
            }
        }
    }
}

fn extract_angle_plate_from_placement(
    placement: &serde_json::Map<String, Value>,
    stock_z: f64,
    clamps_out: &mut Vec<ClearncClampSpec>,
) {
    let (cx, cy) = placement_center_xy(placement);
    let view = placement.get("view").and_then(Value::as_object);
    if let Some(arr) = placement
        .get("angle_clamps")
        .or_else(|| view.and_then(|v| v.get("angle_clamps")))
        .and_then(Value::as_array)
    {
        for (i, cl) in arr.iter().enumerate() {
            if let Some(bx) = cl.get("box_mm").and_then(Value::as_array).filter(|b| b.len() >= 4) {
                let z_top = cl
                    .get("z_mm")
                    .and_then(Value::as_array)
                    .and_then(|z| num_opt(z.get(1)))
                    .map(|z1| -stock_z + z1)
                    .unwrap_or(15.0);
                clamps_out.push(ClearncClampSpec {
                    name: format!("angle_clamp_{}", i + 1),
                    x_min_mm: round3(num_opt(bx.first()).unwrap_or(0.0) - cx),
                    x_max_mm: round3(num_opt(bx.get(1)).unwrap_or(0.0) - cx),
                    y_min_mm: round3(num_opt(bx.get(2)).unwrap_or(0.0) - cy),
                    y_max_mm: round3(num_opt(bx.get(3)).unwrap_or(0.0) - cy),
                    z_top_mm: round3(z_top),
                    clamping_stage: 1,
                    stud_z_top_mm: None,
                    stud_offset_mm: None,
                    stud_dia_mm: None,
                });
            }
        }
    }
    if let Some(arr) = placement
        .get("angle_plates")
        .or_else(|| view.and_then(|v| v.get("angle_plates")))
        .and_then(Value::as_array)
    {
        for (i, pl) in arr.iter().enumerate() {
            if let Some(bx) = pl.get("box_mm").and_then(Value::as_array).filter(|b| b.len() >= 4) {
                let h = num_opt(pl.get("height_mm")).unwrap_or(stock_z);
                let z_top = round3(-stock_z + h);
                clamps_out.push(ClearncClampSpec {
                    name: format!("angle_plate_{}", i + 1),
                    x_min_mm: round3(num_opt(bx.first()).unwrap_or(0.0) - cx),
                    x_max_mm: round3(num_opt(bx.get(1)).unwrap_or(0.0) - cx),
                    y_min_mm: round3(num_opt(bx.get(2)).unwrap_or(0.0) - cy),
                    y_max_mm: round3(num_opt(bx.get(3)).unwrap_or(0.0) - cy),
                    z_top_mm: z_top,
                    clamping_stage: 1,
                    stud_z_top_mm: None,
                    stud_offset_mm: None,
                    stud_dia_mm: None,
                });
            }
        }
    }
}

pub(crate) fn synthesize_fallback_two_stage_clamps(
    stock_x: f64,
    stock_y: f64,
    out: &mut Vec<ClearncClampSpec>,
) {
    let hx = stock_x * 0.5;
    let hy = stock_y * 0.5;
    let bite = (stock_x.min(stock_y) * 0.14).clamp(10.0, 16.0);
    let overhang = 46.0;
    let half_w = 16.0;
    let strap_z = 18.0;
    let stud_z = 45.0;
    let stud_off = 30.0;
    let stud_dia = 22.0;

    if stock_x >= stock_y {
        // Stage 1: ±X short ends at y = 0; Stage 2: ±Y long edges
        out.push(ClearncClampSpec {
            name: "clamp_s1_neg_x_1".to_string(),
            x_min_mm: round3(-hx - overhang),
            x_max_mm: round3(-hx + bite),
            y_min_mm: round3(-half_w),
            y_max_mm: round3(half_w),
            z_top_mm: strap_z,
            clamping_stage: 1,
            stud_z_top_mm: Some(stud_z),
            stud_offset_mm: Some(stud_off),
            stud_dia_mm: Some(stud_dia),
        });
        out.push(ClearncClampSpec {
            name: "clamp_s1_pos_x_2".to_string(),
            x_min_mm: round3(hx - bite),
            x_max_mm: round3(hx + overhang),
            y_min_mm: round3(-half_w),
            y_max_mm: round3(half_w),
            z_top_mm: strap_z,
            clamping_stage: 1,
            stud_z_top_mm: Some(stud_z),
            stud_offset_mm: Some(stud_off),
            stud_dia_mm: Some(stud_dia),
        });
        let x_positions: Vec<f64> = if stock_x >= 180.0 {
            let off = (hx * 0.55).min(hx - half_w - 25.0).max(half_w + 15.0);
            vec![-off, off]
        } else {
            vec![0.0]
        };
        for (idx, &cx) in x_positions.iter().enumerate() {
            out.push(ClearncClampSpec {
                name: format!("clamp_s2_neg_y_{}", idx * 2 + 1),
                x_min_mm: round3(cx - half_w),
                x_max_mm: round3(cx + half_w),
                y_min_mm: round3(-hy - overhang),
                y_max_mm: round3(-hy + bite),
                z_top_mm: strap_z,
                clamping_stage: 2,
                stud_z_top_mm: Some(stud_z),
                stud_offset_mm: Some(stud_off),
                stud_dia_mm: Some(stud_dia),
            });
            out.push(ClearncClampSpec {
                name: format!("clamp_s2_pos_y_{}", idx * 2 + 2),
                x_min_mm: round3(cx - half_w),
                x_max_mm: round3(cx + half_w),
                y_min_mm: round3(hy - bite),
                y_max_mm: round3(hy + overhang),
                z_top_mm: strap_z,
                clamping_stage: 2,
                stud_z_top_mm: Some(stud_z),
                stud_offset_mm: Some(stud_off),
                stud_dia_mm: Some(stud_dia),
            });
        }
    } else {
        // Stage 1: ±Y short ends at x = 0; Stage 2: ±X long edges
        out.push(ClearncClampSpec {
            name: "clamp_s1_neg_y_1".to_string(),
            x_min_mm: round3(-half_w),
            x_max_mm: round3(half_w),
            y_min_mm: round3(-hy - overhang),
            y_max_mm: round3(-hy + bite),
            z_top_mm: strap_z,
            clamping_stage: 1,
            stud_z_top_mm: Some(stud_z),
            stud_offset_mm: Some(stud_off),
            stud_dia_mm: Some(stud_dia),
        });
        out.push(ClearncClampSpec {
            name: "clamp_s1_pos_y_2".to_string(),
            x_min_mm: round3(-half_w),
            x_max_mm: round3(half_w),
            y_min_mm: round3(hy - bite),
            y_max_mm: round3(hy + overhang),
            z_top_mm: strap_z,
            clamping_stage: 1,
            stud_z_top_mm: Some(stud_z),
            stud_offset_mm: Some(stud_off),
            stud_dia_mm: Some(stud_dia),
        });
        let y_positions: Vec<f64> = if stock_y >= 180.0 {
            let off = (hy * 0.55).min(hy - half_w - 25.0).max(half_w + 15.0);
            vec![-off, off]
        } else {
            vec![0.0]
        };
        for (idx, &cy) in y_positions.iter().enumerate() {
            out.push(ClearncClampSpec {
                name: format!("clamp_s2_neg_x_{}", idx * 2 + 1),
                x_min_mm: round3(-hx - overhang),
                x_max_mm: round3(-hx + bite),
                y_min_mm: round3(cy - half_w),
                y_max_mm: round3(cy + half_w),
                z_top_mm: strap_z,
                clamping_stage: 2,
                stud_z_top_mm: Some(stud_z),
                stud_offset_mm: Some(stud_off),
                stud_dia_mm: Some(stud_dia),
            });
            out.push(ClearncClampSpec {
                name: format!("clamp_s2_pos_x_{}", idx * 2 + 2),
                x_min_mm: round3(hx - bite),
                x_max_mm: round3(hx + overhang),
                y_min_mm: round3(cy - half_w),
                y_max_mm: round3(cy + half_w),
                z_top_mm: strap_z,
                clamping_stage: 2,
                stud_z_top_mm: Some(stud_z),
                stud_offset_mm: Some(stud_off),
                stud_dia_mm: Some(stud_dia),
            });
        }
    }
}

/// Compute fraction `[0.0, 1.0]` of a clamp's workpiece-contact pad covered by `supports`.
fn clamp_pad_support_ratio(
    c: &ClearncClampSpec,
    stock_x: f64,
    stock_y: f64,
    supports: &[ClearncUnderSupportSpec],
) -> f64 {
    let hx = stock_x * 0.5;
    let hy = stock_y * 0.5;
    let px0 = c.x_min_mm.max(-hx);
    let px1 = c.x_max_mm.min(hx);
    let py0 = c.y_min_mm.max(-hy);
    let py1 = c.y_max_mm.min(hy);
    let pad_area = (px1 - px0).max(0.0) * (py1 - py0).max(0.0);
    if pad_area <= 1e-3 {
        return 1.0;
    }
    let mut covered = 0.0;
    for s in supports {
        let sx0 = s.x_mm - s.sx_mm * 0.5;
        let sx1 = s.x_mm + s.sx_mm * 0.5;
        let sy0 = s.y_mm - s.sy_mm * 0.5;
        let sy1 = s.y_mm + s.sy_mm * 0.5;
        let ox = (px1.min(sx1) - px0.max(sx0)).max(0.0);
        let oy = (py1.min(sy1) - py0.max(sy0)).max(0.0);
        covered += ox * oy;
    }
    (covered / pad_area).min(1.0)
}

/// Synthesize matched 3D under-part parallels inset from the outer perimeter that support
/// >= 80% of every Stage 1 and Stage 2 clamp pad and bound cantilever overhang (`CNC-M23`/`CNC-M24`).
fn synthesize_under_supports_for_clamps(
    stock_x: f64,
    stock_y: f64,
    stock_z: f64,
    par_h: f64,
    clamps: &[ClearncClampSpec],
    out: &mut Vec<ClearncUnderSupportSpec>,
) {
    let hx = stock_x * 0.5;
    let hy = stock_y * 0.5;
    let edge_inset = 2.0_f64.min(stock_x.min(stock_y) * 0.08);
    if stock_x >= stock_y {
        let bar_w = (stock_y * 0.18).clamp(12.0, 24.0).min((stock_y - 2.0 * edge_inset) * 0.45);
        let bar_len = (stock_x - 2.0 * edge_inset).max(20.0);
        let y_off = (hy - edge_inset - bar_w * 0.5).max(bar_w * 0.6);
        out.push(ClearncUnderSupportSpec {
            kind: "parallel".to_string(),
            name: "auto_parallel_front".to_string(),
            x_mm: 0.0,
            y_mm: round3(-y_off),
            sx_mm: round3(bar_len),
            sy_mm: round3(bar_w),
            z_top_mm: round3(-stock_z),
            height_mm: round3(par_h),
        });
        out.push(ClearncUnderSupportSpec {
            kind: "parallel".to_string(),
            name: "auto_parallel_rear".to_string(),
            x_mm: 0.0,
            y_mm: round3(y_off),
            sx_mm: round3(bar_len),
            sy_mm: round3(bar_w),
            z_top_mm: round3(-stock_z),
            height_mm: round3(par_h),
        });
    } else {
        let bar_w = (stock_x * 0.18).clamp(12.0, 24.0).min((stock_x - 2.0 * edge_inset) * 0.45);
        let bar_len = (stock_y - 2.0 * edge_inset).max(20.0);
        let x_off = (hx - edge_inset - bar_w * 0.5).max(bar_w * 0.6);
        out.push(ClearncUnderSupportSpec {
            kind: "parallel".to_string(),
            name: "auto_parallel_left".to_string(),
            x_mm: round3(-x_off),
            y_mm: 0.0,
            sx_mm: round3(bar_w),
            sy_mm: round3(bar_len),
            z_top_mm: round3(-stock_z),
            height_mm: round3(par_h),
        });
        out.push(ClearncUnderSupportSpec {
            kind: "parallel".to_string(),
            name: "auto_parallel_right".to_string(),
            x_mm: round3(x_off),
            y_mm: 0.0,
            sx_mm: round3(bar_w),
            sy_mm: round3(bar_len),
            z_top_mm: round3(-stock_z),
            height_mm: round3(par_h),
        });
    }

    // Back every Stage 1 / Stage 2 clamp pad that falls between the main parallels
    // (e.g. end clamps centered at y = 0 on ±X edges) so zero clamps press over air (`CNC-M23`).
    let mut pad_idx = 0usize;
    for c in clamps {
        if clamp_pad_support_ratio(c, stock_x, stock_y, out) >= 0.80 {
            continue;
        }
        let px0 = c.x_min_mm.max(-hx + edge_inset);
        let px1 = c.x_max_mm.min(hx - edge_inset);
        let py0 = c.y_min_mm.max(-hy + edge_inset);
        let py1 = c.y_max_mm.min(hy - edge_inset);
        if px1 <= px0 + 1.0 || py1 <= py0 + 1.0 {
            continue;
        }
        pad_idx += 1;
        out.push(ClearncUnderSupportSpec {
            kind: "parallel".to_string(),
            name: format!("auto_parallel_pad_{pad_idx}"),
            x_mm: round3(0.5 * (px0 + px1)),
            y_mm: round3(0.5 * (py0 + py1)),
            sx_mm: round3((px1 - px0).max(10.0)),
            sy_mm: round3((py1 - py0).max(10.0)),
            z_top_mm: round3(-stock_z),
            height_mm: round3(par_h),
        });
    }
}

fn extract_under_supports_from_placement(
    placement: &serde_json::Map<String, Value>,
    stock_x: f64,
    stock_y: f64,
    stock_z: f64,
    clamps: &[ClearncClampSpec],
    out: &mut Vec<ClearncUnderSupportSpec>,
) {
    let parse_list = |kind: &str, arr: &[Value], out: &mut Vec<ClearncUnderSupportSpec>| {
        for (i, item) in arr.iter().enumerate() {
            let Some(obj) = item.as_object() else { continue };
            let (cx, cy) = if let Some(c) = obj.get("center_mm").or_else(|| obj.get("center")).and_then(Value::as_array).filter(|a| a.len() >= 2) {
                (num_opt(c.first()).unwrap_or(0.0), num_opt(c.get(1)).unwrap_or(0.0))
            } else if let (Some(x0), Some(x1), Some(y0), Some(y1)) = (
                num_opt(obj.get("x_min_mm")),
                num_opt(obj.get("x_max_mm")),
                num_opt(obj.get("y_min_mm")),
                num_opt(obj.get("y_max_mm")),
            ) {
                (0.5 * (x0 + x1), 0.5 * (y0 + y1))
            } else {
                (
                    num_opt(obj.get("x_mm")).or_else(|| num_opt(obj.get("x"))).unwrap_or(0.0),
                    num_opt(obj.get("y_mm")).or_else(|| num_opt(obj.get("y"))).unwrap_or(0.0),
                )
            };
            let (sx, sy) = if let Some(sz) = obj.get("size_mm").or_else(|| obj.get("size")).and_then(Value::as_array).filter(|a| a.len() >= 2) {
                (num_opt(sz.first()).unwrap_or(0.0), num_opt(sz.get(1)).unwrap_or(0.0))
            } else if let (Some(x0), Some(x1), Some(y0), Some(y1)) = (
                num_opt(obj.get("x_min_mm")),
                num_opt(obj.get("x_max_mm")),
                num_opt(obj.get("y_min_mm")),
                num_opt(obj.get("y_max_mm")),
            ) {
                ((x1 - x0).abs(), (y1 - y0).abs())
            } else {
                (
                    num_opt(obj.get("width_mm")).or_else(|| num_opt(obj.get("width"))).unwrap_or(0.0),
                    num_opt(obj.get("length_mm")).or_else(|| num_opt(obj.get("length"))).unwrap_or(0.0),
                )
            };
            if sx <= 0.5 || sy <= 0.5 {
                continue;
            }
            let z_top = num_opt(obj.get("z_top_mm"))
                .or_else(|| num_opt(obj.get("z_top")))
                .unwrap_or(-stock_z);
            let height = num_opt(obj.get("height_mm"))
                .or_else(|| num_opt(obj.get("height")))
                .filter(|&v| v > 0.5)
                .unwrap_or(25.0);
            let name = obj
                .get("name")
                .and_then(Value::as_str)
                .map(str::to_string)
                .unwrap_or_else(|| format!("{kind}_{}", i + 1));
            out.push(ClearncUnderSupportSpec {
                kind: kind.to_string(),
                name,
                x_mm: round3(cx),
                y_mm: round3(cy),
                sx_mm: round3(sx),
                sy_mm: round3(sy),
                z_top_mm: round3(z_top),
                height_mm: round3(height),
            });
        }
    };

    let view = placement.get("view").and_then(Value::as_object);
    for (key, kind) in [("parallels", "parallel"), ("risers", "riser"), ("supports", "support")] {
        if let Some(arr) = placement
            .get(key)
            .or_else(|| view.and_then(|v| v.get(key)))
            .and_then(Value::as_array)
        {
            parse_list(kind, arr, out);
        }
    }

    // When a strap-clamp placement specifies scalar `parallels_mm` (riser lift from `z_stack`),
    // synthesize matched 3D parallels inset from the outer perimeter that back every Stage 1
    // and Stage 2 clamp pad so ClearNC enforces `CNC-M23` / `CNC-M24` / `CNC-SIM02` cleanly.
    let holding = placement.get("holding").and_then(Value::as_str).unwrap_or("");
    if out.is_empty() && matches!(holding, "clamps" | "strap_clamps" | "fixture" | "fixture_plate") {
        if let Some(par_h) = num_opt(placement.get("parallels_mm")).filter(|&h| h >= 5.0) {
            synthesize_under_supports_for_clamps(stock_x, stock_y, stock_z, par_h, clamps, out);
        }
    }
}

fn extract_soft_jaw_spec_from_placement(
    placement: &serde_json::Map<String, Value>,
    setup_posted: &Value,
    stock_x: f64,
    stock_y: f64,
    stock_z: f64,
) -> Option<ClearncSoftJawSpec> {
    let sj_obj = placement
        .get("soft_jaws")
        .and_then(Value::as_object)
        .or_else(|| {
            placement
                .get("view")
                .and_then(|v| v.get("soft_jaws"))
                .and_then(Value::as_object)
        });
    let pocket_plan = sj_obj.and_then(|s| s.get("pocket")).and_then(Value::as_object);
    let depth = sj_obj
        .and_then(|s| num_opt(s.get("pocket_depth_mm")))
        .or_else(|| pocket_plan.and_then(|pp| num_opt(pp.get("depth_mm"))))
        .or_else(|| {
            setup_posted
                .get("jaw_pocket")
                .and_then(|jp| num_opt(jp.get("depth_mm")))
        })
        .or_else(|| num_opt(placement.get("grip_mm")))
        .filter(|&d| d > 0.5)
        .unwrap_or_else(|| (stock_z * 0.25).clamp(3.0, 10.0));

    let pocket_size = sj_obj
        .and_then(|s| s.get("pocket_mm").or_else(|| s.get("pocket_size_mm")))
        .or_else(|| pocket_plan.and_then(|pp| pp.get("pocket_size_mm")))
        .and_then(Value::as_array)
        .filter(|a| a.len() >= 2)
        .and_then(|a| Some([num_opt(a.first())?, num_opt(a.get(1))?]))
        .filter(|&[w, h]| w > 1.0 && h > 1.0);

    let mut contour_pts = Vec::new();
    if let Some(arr) = pocket_plan.and_then(|pp| pp.get("outline_mm")).and_then(Value::as_array) {
        let (ox, oy) = pocket_plan
            .and_then(|pp| pp.get("offset_mm"))
            .and_then(Value::as_array)
            .filter(|a| a.len() >= 2)
            .map(|a| (num_opt(a.first()).unwrap_or(0.0), num_opt(a.get(1)).unwrap_or(0.0)))
            .unwrap_or((0.0, 0.0));
        for p in arr {
            if let Some(xy) = p.as_array().filter(|a| a.len() >= 2) {
                if let (Some(x), Some(y)) = (num_opt(xy.first()), num_opt(xy.get(1))) {
                    contour_pts.push([round3(x + ox), round3(y + oy)]);
                }
            }
        }
    }

    let explicit_shape = sj_obj
        .and_then(|s| s.get("pocket_shape"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .filter(|s| !s.is_empty());
    let pocket_shape = explicit_shape.or_else(|| {
        if contour_pts.len() >= 3 && contour_pts.len() != 4 {
            Some("custom".to_string())
        } else if pocket_size.is_some() || (stock_x > 1.0 && stock_y > 1.0) {
            Some("rect".to_string())
        } else {
            None
        }
    });

    let soft_jaw_tool = pocket_plan
        .and_then(|pp| pp.get("tool"))
        .and_then(|t| t.get("catalog_id").or_else(|| t.get("assembly_id")))
        .and_then(Value::as_str)
        .map(str::to_string);

    Some(ClearncSoftJawSpec {
        pocket_shape,
        pocket_depth_mm: round3(depth),
        pocket_size_mm: pocket_size,
        soft_jaw_tool,
        contour_pts,
    })
}

fn extract_lathe_turret_stations(request: &Value) -> HashMap<String, usize> {
    let mut map = HashMap::new();
    let mounts = request
        .get("tooling")
        .and_then(|t| t.get("turret").or_else(|| t.get("mounts")))
        .and_then(Value::as_array);
    if let Some(arr) = mounts {
        for item in arr {
            let station = item
                .get("station")
                .or_else(|| item.get("turret_station"))
                .and_then(Value::as_u64)
                .filter(|&n| n > 0)
                .map(|n| n as usize);
            if let Some(st) = station {
                for id_key in ["assembly_id", "tool_key", "id"] {
                    if let Some(id) = item
                        .get(id_key)
                        .and_then(Value::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                    {
                        map.insert(id.to_string(), st);
                    }
                }
            }
        }
    }
    map
}

fn extract_lathe_aux_tool_specs<'a>(
    result: &'a Value,
    request: &'a Value,
) -> HashMap<String, &'a serde_json::Map<String, Value>> {
    fn insert_row<'a>(
        map: &mut HashMap<String, &'a serde_json::Map<String, Value>>,
        obj: &'a serde_json::Map<String, Value>,
    ) {
        for id_key in ["assembly_id", "tool_key", "tool", "id"] {
            if let Some(id) = obj
                .get(id_key)
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
            {
                map.entry(id.to_string()).or_insert(obj);
            }
        }
    }

    let mut map: HashMap<String, &'a serde_json::Map<String, Value>> = HashMap::new();

    if let Some(tooling) = request.get("tooling").and_then(Value::as_object) {
        for list_key in ["turret", "mounts", "spares", "assemblies", "tool_limits", "not_available"] {
            if let Some(arr) = tooling.get(list_key).and_then(Value::as_array) {
                for item in arr {
                    if let Some(obj) = item.as_object() {
                        insert_row(&mut map, obj);
                    }
                }
            }
        }
        if let Some(inv_tools) = tooling
            .get("inventory")
            .and_then(|inv| inv.get("tools"))
            .and_then(Value::as_array)
        {
            for item in inv_tools {
                if let Some(obj) = item.as_object() {
                    insert_row(&mut map, obj);
                }
            }
        }
    }

    if let Some(procure) = result.get("tools_to_procure").and_then(Value::as_array) {
        for item in procure {
            if let Some(obj) = item.as_object() {
                if let Some(spec) = obj.get("spec").and_then(Value::as_object) {
                    if let Some(id) = obj
                        .get("tool")
                        .or_else(|| obj.get("tool_key"))
                        .and_then(Value::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                    {
                        map.entry(id.to_string()).or_insert(spec);
                    }
                    insert_row(&mut map, spec);
                }
            }
        }
    }
    map
}

fn collect_lathe_op_kinds_by_tool(result: &Value) -> HashMap<String, Vec<String>> {
    let mut map: HashMap<String, Vec<String>> = HashMap::new();
    let Some(ops) = result.get("operations").and_then(Value::as_array) else {
        return map;
    };
    for op in ops {
        let Some(kind) = op
            .get("kind")
            .or_else(|| op.get("operation_type"))
            .or_else(|| op.get("op_type"))
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        let is_face_groove = op.get("face_groove").is_some_and(|v| v.is_object());
        for id_key in ["tool_key", "tool_assembly_id", "assembly_id"] {
            if let Some(id) = op
                .get(id_key)
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty())
            {
                let entry = map.entry(id.to_string()).or_default();
                let k = if is_face_groove {
                    "face_groove".to_string()
                } else {
                    kind.to_ascii_lowercase()
                };
                if !entry.contains(&k) {
                    entry.push(k);
                }
            }
        }
    }
    map
}

fn resolve_lathe_tool_role(
    obj: &serde_json::Map<String, Value>,
    aux: Option<&serde_json::Map<String, Value>>,
    op_kinds: &[String],
    assembly_id: &str,
    tool_key: Option<&str>,
) -> String {
    // 1. Explicit `role` on result tool or request/procure tool spec
    if let Some(r) = obj
        .get("role")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        return r.to_string();
    }
    if let Some(r) = aux
        .and_then(|a| a.get("role"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
    {
        return r.to_string();
    }

    // 2. Infer directly from real operation kinds executed by this tool in `result["operations"]`
    if !op_kinds.is_empty() {
        for k in op_kinds {
            if matches!(k.as_str(), "part_off" | "partoff" | "parting" | "cutoff") {
                return "part_off".to_string();
            }
            if matches!(k.as_str(), "thread_id" | "id_thread") {
                return "id_thread".to_string();
            }
            if matches!(k.as_str(), "thread_od" | "od_thread" | "thread") {
                return "od_thread".to_string();
            }
            if matches!(k.as_str(), "groove_face" | "face_groove") {
                return "groove_face".to_string();
            }
            if matches!(k.as_str(), "groove_id" | "id_groove") {
                return "id_groove".to_string();
            }
            if matches!(
                k.as_str(),
                "groove_od" | "od_groove" | "groove" | "relief_groove" | "thread_runout_groove"
            ) {
                return "od_groove".to_string();
            }
            if matches!(k.as_str(), "bar_stop" | "bar_pull" | "stock_stop") {
                return "bar_stop".to_string();
            }
            if matches!(k.as_str(), "locate_datum" | "datum_pickup" | "z_probe") {
                return "touch_probe".to_string();
            }
            if matches!(k.as_str(), "spot_drill") {
                return "spot_drill".to_string();
            }
            if matches!(k.as_str(), "center_drill" | "centre_drill") {
                return "center_drill".to_string();
            }
            if k == "tap" {
                return "tap".to_string();
            }
            if k == "ream" {
                return "ream".to_string();
            }
            if matches!(k.as_str(), "drill" | "pilot_drill" | "flat_bottom_drill") {
                return "drill".to_string();
            }
            if matches!(k.as_str(), "form_knurl" | "knurl") {
                return "knurl".to_string();
            }
            if matches!(k.as_str(), "id_rough" | "id_finish" | "id_profile" | "bore" | "bore_rough" | "bore_finish") {
                return "id_bore".to_string();
            }
        }
        if op_kinds.iter().any(|k| k == "od_finish" || k == "od_profile" || k == "turn_finish") {
            return "od_finish".to_string();
        }
        if op_kinds.iter().any(|k| matches!(k.as_str(), "od_rough" | "turn_rough" | "face" | "chamfer")) {
            return "od_rough".to_string();
        }
    }

    // 3. Infer from `tool_key` / `assembly_id` naming convention used by `d2o-lathe-engine`
    for candidate in [tool_key, Some(assembly_id)].into_iter().flatten() {
        let lower = candidate.to_ascii_lowercase();
        if lower.contains("partoff") || lower.contains("part_off") || lower.contains("cutoff") {
            return "part_off".to_string();
        }
        if (lower.contains("thread") || lower.contains("thr")) && (lower.contains("id") || lower.contains("int")) {
            return "id_thread".to_string();
        }
        if lower.contains("thread") || lower.contains("thr") {
            return "od_thread".to_string();
        }
        if (lower.contains("groove") || lower.contains("grv")) && lower.contains("face") {
            return "groove_face".to_string();
        }
        if (lower.contains("groove") || lower.contains("grv")) && (lower.contains("id") || lower.contains("int")) {
            return "id_groove".to_string();
        }
        if lower.contains("groove") || lower.contains("grv") {
            return "od_groove".to_string();
        }
        if lower.contains("bar_stop") || lower.contains("barstop") || lower.contains("stock_stop") {
            return "bar_stop".to_string();
        }
        if lower.contains("touch_probe") || lower.contains("probe") {
            return "touch_probe".to_string();
        }
        if lower.contains("spot_drill") || lower.contains("spotdrill") {
            return "spot_drill".to_string();
        }
        if lower.contains("centre_drill") || lower.contains("center_drill") {
            return "center_drill".to_string();
        }
        if lower.contains("rigid_tap") {
            return "rigid_tap".to_string();
        }
        if lower.starts_with("tap_") || lower.contains("_tap_") || lower.ends_with("_tap") {
            return "tap".to_string();
        }
        if lower.contains("ream") {
            return "ream".to_string();
        }
        if lower.contains("udrill") || lower.contains("u_drill") || lower.contains("indexable_drill") {
            return "u_drill".to_string();
        }
        if lower.contains("drill") {
            return "drill".to_string();
        }
        if lower.contains("knurl") {
            return "knurl".to_string();
        }
        if lower.contains("bore") || lower.starts_with("id_") {
            return "id_bore".to_string();
        }
    }

    // 4. Infer from ISO insert / holder code if present
    let insert_iso = obj
        .get("insert_iso")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_ascii_uppercase();
    let holder_iso = obj
        .get("holder_iso")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_ascii_uppercase();
    if insert_iso.contains("IR") || holder_iso.starts_with("SIR") || holder_iso.starts_with("SNR") {
        return "id_thread".to_string();
    }
    if insert_iso.contains("ER") || holder_iso.starts_with("SER") {
        return "od_thread".to_string();
    }
    if holder_iso.starts_with("MGFH") || holder_iso.starts_with("HFHP") || holder_iso.starts_with("RLG123") {
        return "groove_face".to_string();
    }
    if insert_iso.starts_with("MGMN") || insert_iso.starts_with("GDMN") || holder_iso.starts_with("MGEHR") {
        return "od_groove".to_string();
    }
    if holder_iso.starts_with("S") && (holder_iso.contains("SCLCR") || holder_iso.contains("SDUCR") || holder_iso.contains("SDQCR")) {
        return "id_bore".to_string();
    }

    "od_rough".to_string()
}

fn first_pos_num(candidates: &[Option<&Value>]) -> Option<f64> {
    candidates
        .iter()
        .find_map(|c| num_opt(*c).filter(|&v| v > 0.0))
}

fn normalize_lathe_hand(raw: &str) -> Option<String> {
    let s = raw.trim().to_ascii_lowercase();
    match s.as_str() {
        "r" | "rh" | "right" | "right_hand" => Some("right".to_string()),
        "l" | "lh" | "left" | "left_hand" => Some("left".to_string()),
        "n" | "neutral" => Some("neutral".to_string()),
        "" => None,
        other => Some(other.to_string()),
    }
}

fn first_bool(candidates: &[Option<&Value>]) -> Option<bool> {
    candidates.iter().find_map(|c| {
        let v = (*c)?;
        v.as_bool().or_else(|| {
            v.as_str().and_then(|s| match s.trim().to_ascii_lowercase().as_str() {
                "true" | "yes" | "1" => Some(true),
                "false" | "no" | "0" => Some(false),
                _ => None,
            })
        })
    })
}

fn is_lathe_udrill_spec(
    obj: &serde_json::Map<String, Value>,
    aux: Option<&serde_json::Map<String, Value>>,
    assembly_id: &str,
    tool_key: Option<&str>,
    holder_iso: Option<&str>,
    insert_iso: Option<&str>,
) -> bool {
    let vals = obj.get("values").and_then(Value::as_object);
    let aux_vals = aux.and_then(|a| a.get("values")).and_then(Value::as_object);
    for candidate in [
        obj.get("family").and_then(Value::as_str),
        obj.get("tool_type").and_then(Value::as_str),
        obj.get("category").and_then(Value::as_str),
        vals.and_then(|v| v.get("family")).and_then(Value::as_str),
        aux.and_then(|a| a.get("family")).and_then(Value::as_str),
        aux.and_then(|a| a.get("tool_type")).and_then(Value::as_str),
        aux_vals.and_then(|v| v.get("family")).and_then(Value::as_str),
        Some(assembly_id),
        tool_key,
        holder_iso,
        insert_iso,
    ]
    .into_iter()
    .flatten()
    {
        let u = candidate.trim().to_ascii_uppercase();
        if u.contains("UDRILL")
            || u.contains("U_DRILL")
            || u.contains("U-DRILL")
            || u.contains("INDEXABLE_DRILL")
            || u.contains("INDEXABLE-DRILL")
            || (u.starts_with("WC") && u.contains("D-"))
        {
            return true;
        }
    }
    false
}

/// Parse `(dia_mm, ld_ratio)` from `WC<dia>-<ld>D-UDRILL` or similar U-drill codes.
fn parse_udrill_dia_and_ld(
    assembly_id: &str,
    tool_key: Option<&str>,
    holder_iso: Option<&str>,
    insert_iso: Option<&str>,
) -> Option<(f64, f64)> {
    for cand in [holder_iso, tool_key, Some(assembly_id), insert_iso]
        .into_iter()
        .flatten()
    {
        let u = cand.trim().to_ascii_uppercase();
        if let Some(rest) = u.strip_prefix("WC") {
            let mut parts = rest.split('-');
            let dia_str = parts.next()?;
            let ld_part = parts.next()?;
            let dia: f64 = dia_str.parse().ok()?;
            let ld_str = ld_part.strip_suffix('D')?;
            let ld: f64 = ld_str.parse().ok()?;
            if dia > 0.0 && ld > 0.0 {
                return Some((dia, ld));
            }
        }
    }
    None
}

/// Validate and normalize an ISO 1832 turning/boring insert code for ClearNC (`IsoInsertSpec`).
fn normalize_iso_turning_insert(raw: &str) -> Option<String> {
    let cleaned = raw.trim().replace(' ', "").to_ascii_uppercase();
    if cleaned.len() < 7 {
        return None;
    }
    if clearnc::turning_geom::IsoInsertSpec::parse(&cleaned).is_ok() {
        Some(cleaned)
    } else {
        None
    }
}

/// Extract the 5-letter ISO 5608 turning holder prefix `[clamp][shape][style][clearance][hand]`
/// from an external holder (`PCLNR2020K12`, `MVJNR 2525 M16`) or internal boring bar
/// (`S16Q-SCLCR09`, `A20R-SDUCR11`, `S12M-SDQCR07`, `SCLCR12D16`).
fn extract_iso_holder_five_letters(raw: &str, is_id: bool) -> Option<[char; 5]> {
    let compact: String = raw
        .chars()
        .filter(|c| !c.is_ascii_whitespace() && *c != '-')
        .map(|c| c.to_ascii_uppercase())
        .collect();
    let bytes = compact.as_bytes();
    if bytes.len() < 5 {
        return None;
    }
    // Check direct 5-letter external/short-bar prefix (e.g. PCLNR2020K12, MVJNR2525M16, SCLCR12D16).
    let is_valid_5 = |slice: &[u8]| -> bool {
        if slice.len() != 5 || !slice.iter().all(|b| b.is_ascii_uppercase()) {
            return false;
        }
        matches!(slice[0], b'C' | b'D' | b'M' | b'P' | b'S' | b'T' | b'W')
            && matches!(slice[1], b'C' | b'D' | b'E' | b'H' | b'K' | b'L' | b'M' | b'O' | b'P' | b'R' | b'S' | b'T' | b'V' | b'W')
            && matches!(slice[4], b'R' | b'L' | b'N')
    };
    if is_id {
        // Internal boring bar format: [bar_type 1 char][dia 2 digits][optional len 1 char][5-letter ISO][size 2 digits]
        for start in [4usize, 3usize, 0usize] {
            if bytes.len() >= start + 5 && is_valid_5(&bytes[start..start + 5]) {
                return Some([
                    bytes[start] as char,
                    bytes[start + 1] as char,
                    bytes[start + 2] as char,
                    bytes[start + 3] as char,
                    bytes[start + 4] as char,
                ]);
            }
        }
    } else if is_valid_5(&bytes[0..5]) {
        return Some([
            bytes[0] as char,
            bytes[1] as char,
            bytes[2] as char,
            bytes[3] as char,
            bytes[4] as char,
        ]);
    }
    None
}

/// Derive ISO 5608 cutting-edge approach (entering) angle Kr (degrees) from `holder_iso`.
fn derive_approach_deg_from_holder_iso(holder_iso: &str, is_id: bool) -> Option<f64> {
    let letters = extract_iso_holder_five_letters(holder_iso, is_id)?;
    let style = letters[2];
    if is_id {
        match style {
            'F' => Some(90.0),
            'K' => Some(75.0),
            'L' => Some(95.0),
            'P' => Some(117.5),
            'Q' => Some(107.5),
            'S' => Some(45.0),
            'U' => Some(93.0),
            'W' => Some(60.0),
            'Y' => Some(85.0),
            _ => None,
        }
    } else {
        match style {
            'A' | 'C' | 'F' | 'G' => Some(90.0),
            'B' | 'K' | 'R' => Some(75.0),
            'D' | 'S' => Some(45.0),
            'E' | 'T' | 'W' => Some(60.0),
            'H' => Some(107.5),
            'J' | 'U' => Some(93.0),
            'L' => Some(95.0),
            'M' => Some(50.0),
            'N' => Some(63.0),
            'V' => Some(72.5),
            'Y' => Some(85.0),
            _ => None,
        }
    }
}

fn derive_hand_from_holder_iso(holder_iso: &str, is_id: bool) -> Option<String> {
    let letters = extract_iso_holder_five_letters(holder_iso, is_id)?;
    match letters[4] {
        'R' => Some("right".to_string()),
        'L' => Some("left".to_string()),
        'N' => Some("neutral".to_string()),
        _ => None,
    }
}

fn holder_iso_has_internal_coolant(holder_iso: &str) -> bool {
    let compact: String = holder_iso
        .chars()
        .filter(|c| !c.is_ascii_whitespace() && *c != '-')
        .map(|c| c.to_ascii_uppercase())
        .collect();
    let bytes = compact.as_bytes();
    bytes.len() >= 8
        && matches!(bytes[0], b'A' | b'D' | b'E' | b'G' | b'J')
        && bytes[1].is_ascii_digit()
        && bytes[2].is_ascii_digit()
}

fn insert_iso_is_wiper(insert_iso: &str) -> bool {
    let u = insert_iso.trim().to_ascii_uppercase();
    if let Some((_, suffix)) = u.split_once('-') {
        if suffix.starts_with('W') || suffix.contains("WIPER") {
            return true;
        }
    }
    false
}

pub(crate) fn normalize_lathe_tool_material(raw: &str) -> Option<String> {
    match normalize_ident_token(raw).as_str() {
        "hss" | "high_speed_steel" | "m2" | "hss_m2" | "m2_hss" | "hss_bright" => {
            Some("hss".to_string())
        }
        "hss_oxide" | "black_oxide" | "steam_oxide" | "hss_black" | "coated_hss" => {
            Some("hss_oxide".to_string())
        }
        "hss_co" | "hssco" | "hss_e" | "hsse" | "hss_e_pm" | "hsse_pm" | "cobalt" | "m35"
        | "m42" => Some("hss_co".to_string()),
        "coated_carbide" | "tialn" | "altin" | "ticn" | "tin" | "cvd" | "pvd" => {
            Some("coated_carbide".to_string())
        }
        "carbide" | "solid_carbide" | "uncoated_carbide" | "micrograin_carbide"
        | "tungsten_carbide" | "hm" | "vhm" => Some("carbide".to_string()),
        "indexable" | "indexable_carbide" | "carbide_insert" => Some("indexable".to_string()),
        "cbn" | "pcbn" => Some("cbn".to_string()),
        "ceramic" => Some("ceramic".to_string()),
        "pcd" | "diamond" => Some("pcd".to_string()),
        _ => None,
    }
}

fn has_material_token(raw: &str, token: &str) -> bool {
    raw.split(|c: char| !c.is_ascii_alphanumeric())
        .any(|part| part.eq_ignore_ascii_case(token))
}

fn infer_lathe_tool_material(
    clearnc_type: &str,
    assembly_id: &str,
    tool_key: Option<&str>,
    insert_iso: Option<&str>,
) -> Option<String> {
    for cand in [tool_key, Some(assembly_id)].into_iter().flatten() {
        let lower = cand.to_ascii_lowercase();
        if lower.contains("hssco") || lower.contains("hss_co") || lower.contains("hss-co") || lower.contains("hsse") || lower.contains("cobalt") {
            return Some("hss_co".to_string());
        }
        if lower.contains("hss") || lower.contains("din338") || lower.contains("din333") {
            return Some("hss".to_string());
        }
        // Match CBN/PCBN/PCD only as standalone tokens so ISO turning holder codes
        // like MCBNR / MCBNL are never misclassified as CBN inserts.
        if has_material_token(cand, "cbn") || has_material_token(cand, "pcbn") {
            return Some("cbn".to_string());
        }
        if has_material_token(cand, "pcd") {
            return Some("pcd".to_string());
        }
        if lower.contains("ceramic") {
            return Some("ceramic".to_string());
        }
        if lower.contains("carbide") || lower.contains("_sc_") || lower.contains("solid_carbide") {
            return Some("carbide".to_string());
        }
    }
    if clearnc_type == "u_drill" || insert_iso.is_some() {
        return Some("indexable".to_string());
    }
    None
}

pub(crate) fn normalize_lathe_coolant_type(raw: &str) -> Option<String> {
    match normalize_ident_token(raw).as_str() {
        "tsc" | "through_spindle" | "through_tool" | "internal" | "hpc" | "through_coolant" => {
            Some("through_spindle".to_string())
        }
        "external" => Some("external".to_string()),
        "flood" => Some("flood".to_string()),
        "mql" | "mist" => Some("mql".to_string()),
        "air" | "air_blast" => Some("air".to_string()),
        "dry" | "off" | "none" => Some("dry".to_string()),
        _ => None,
    }
}

fn normalize_lathe_ref_edge(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "front" | "front_edge" | "right" | "right_edge" | "leading" => Some("front_edge".to_string()),
        "back" | "back_edge" | "left" | "left_edge" | "trailing" => Some("back_edge".to_string()),
        "center" | "centre" | "middle" => Some("center".to_string()),
        _ => None,
    }
}

fn normalize_lathe_mounting(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "inverted" | "upside_down" | "rake_down" => Some("inverted".to_string()),
        "upright" | "right_side_up" | "rake_up" => Some("upright".to_string()),
        _ => None,
    }
}

fn normalize_lathe_comp_mode(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "cam" | "computer" | "toolpath" | "g40" => Some("cam".to_string()),
        "controller" | "control" | "in_control" | "crc" | "tnrc" | "g41" | "g42" => {
            Some("controller".to_string())
        }
        _ => None,
    }
}

fn normalize_lathe_depth_ref(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "full_dia" | "full_diameter" | "full" | "shoulder" => Some("full_dia".to_string()),
        "tip" | "point" | "drill_tip" => Some("tip".to_string()),
        _ => None,
    }
}

fn normalize_lathe_tailstock_op_mode(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "auto" | "programmable" | "hydraulic" | "servo" | "programmable_hydraulic" | "programmable_servo" => {
            Some("auto".to_string())
        }
        "manual" | "manual_operator" | "m00" => Some("manual".to_string()),
        _ => None,
    }
}

fn normalize_lathe_workpiece_mode(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "parted" | "flipped" | "rechuck" => Some("parted".to_string()),
        "remaining_stock" | "remaining_bar" | "bar_pull" | "bar_feed" => {
            Some("remaining_stock".to_string())
        }
        "stock" | "raw_stock" | "fresh_stock" => Some("stock".to_string()),
        _ => None,
    }
}

fn normalize_lathe_setup_pause(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "m00" | "stop" | "mandatory" => Some("m00".to_string()),
        "m01" | "optional_stop" | "optional" => Some("m01".to_string()),
        "none" | "continuous" | "off" | "no_stop" => Some("none".to_string()),
        _ => None,
    }
}

fn normalize_lathe_z_zero(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "finished_front_face" | "front_face" => Some("finished_front_face".to_string()),
        "op2_back_face" => Some("op2_back_face".to_string()),
        "raw_front_face" => Some("raw_front_face".to_string()),
        "jaw_stop" => Some("jaw_stop".to_string()),
        "back_face" => Some("back_face".to_string()),
        "chuck_face" => Some("chuck_face".to_string()),
        _ => None,
    }
}

fn normalize_lathe_z_shift(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "auto" => Some("auto".to_string()),
        "manual" => Some("manual".to_string()),
        _ => None,
    }
}

fn normalize_mill_comp_mode(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace('-', "_").as_str() {
        "cam" | "computer" | "g40" => Some("cam".to_string()),
        "wear" => Some("wear".to_string()),
        "controller" | "control" | "in_control" | "crc" => Some("controller".to_string()),
        _ => None,
    }
}

fn normalize_ident_token(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut prev_us = false;
    for ch in raw.trim().chars() {
        let mapped = if ch.is_ascii_alphanumeric() {
            prev_us = false;
            ch.to_ascii_lowercase()
        } else if matches!(ch, '_' | '-' | ' ' | '/' | '.') {
            if prev_us || out.is_empty() {
                continue;
            }
            prev_us = true;
            '_'
        } else {
            continue;
        };
        out.push(mapped);
    }
    while out.ends_with('_') {
        out.pop();
    }
    out
}

pub(crate) fn normalize_mill_tool_material(raw: &str) -> Option<String> {
    match normalize_ident_token(raw).as_str() {
        "hss" | "high_speed_steel" | "m2" | "hss_m2" | "m2_hss" | "hss_bright" => {
            Some("hss".to_string())
        }
        "hss_oxide" | "steam_oxide" | "black_oxide" | "hss_black" | "coated_hss" | "hss_tin"
        | "hss_tiain" => Some("hss_oxide".to_string()),
        "hss_co" | "hssco" | "hss_e" | "hsse" | "hss_e_pm" | "hsse_pm" | "pm_hss" | "cobalt"
        | "m35" | "m42" => Some("hss_co".to_string()),
        "coated_carbide" | "tialn" | "altin" | "ticn" | "tin" | "cvd" | "pvd" => {
            Some("coated_carbide".to_string())
        }
        "carbide" | "solid_carbide" | "uncoated_carbide" | "micrograin_carbide"
        | "tungsten_carbide" | "hm" | "vhm" => Some("carbide".to_string()),
        "indexable" | "indexable_carbide" | "carbide_insert" => {
            Some("indexable_carbide".to_string())
        }
        "cbn" | "pcbn" => Some("cbn".to_string()),
        "ceramic" => Some("ceramic".to_string()),
        "pcd" | "diamond" => Some("pcd".to_string()),
        _ => None,
    }
}

pub(crate) fn normalize_mill_depth_ref(raw: &str) -> Option<String> {
    match normalize_ident_token(raw).as_str() {
        "full_dia" | "full" => Some("full_dia".to_string()),
        "tip" | "point" => Some("tip".to_string()),
        _ => None,
    }
}

pub(crate) fn normalize_mill_coolant_type(raw: &str) -> Option<String> {
    match normalize_ident_token(raw).as_str() {
        "tsc" | "through_spindle" | "through_tool" | "high_pressure" | "hpc" | "internal"
        | "through" | "through_coolant" => Some("through_spindle".to_string()),
        "flood" | "external" => Some("flood".to_string()),
        "mist" | "mql" => Some("mist".to_string()),
        "air" | "air_blast" => Some("air".to_string()),
        "dry" | "off" | "none" => Some("dry".to_string()),
        _ => None,
    }
}

fn extract_snapshot_tools_by_id<'a>(
    state: &'a Value,
) -> HashMap<String, &'a serde_json::Map<String, Value>> {
    fn collect_from<'a>(
        map: &mut HashMap<String, &'a serde_json::Map<String, Value>>,
        arr: Option<&'a Vec<Value>>,
    ) {
        if let Some(tools) = arr {
            for item in tools {
                if let Some(obj) = item.as_object() {
                    for key in ["assembly_id", "catalog_id", "id"] {
                        if let Some(id) = obj
                            .get(key)
                            .and_then(Value::as_str)
                            .map(str::trim)
                            .filter(|s| !s.is_empty())
                        {
                            map.entry(id.to_string()).or_insert(obj);
                        }
                    }
                }
            }
        }
    }

    let mut map: HashMap<String, &'a serde_json::Map<String, Value>> = HashMap::new();
    collect_from(&mut map, state.get("plan_cutters").and_then(Value::as_array));
    collect_from(
        &mut map,
        state
            .get("snapshot")
            .and_then(|s| s.get("tools"))
            .and_then(Value::as_array),
    );
    if let Some(parts) = state.get("parts").and_then(Value::as_array) {
        for part in parts {
            collect_from(
                &mut map,
                part.get("values")
                    .and_then(|v| v.get("snapshot"))
                    .and_then(|s| s.get("tools"))
                    .and_then(Value::as_array),
            );
        }
    }
    collect_from(
        &mut map,
        state
            .get("store")
            .and_then(|s| s.get("cutters"))
            .and_then(Value::as_array),
    );
    map
}

/// Indexable end mills / shoulder mills (`APMT1604`, `APMT1135`, etc.) have carbide inserts
/// protruding past a relieved steel cutter body (`milling_end_mill_rule::INSERT_KINDS`), allowing
/// multi-pass vertical wall cutting down to `reach_mm` at `<= flute_len_mm` per axial pass.
/// When no explicit `neck_dia_mm` is recorded in the snapshot, infer a conservative relieved body
/// diameter so ClearNC's `CNC-SIM03` and native `profile_outside` lowering agree with `wall_reach`.
pub(crate) fn infer_indexable_neck_dia_mm(
    category: &str,
    clearnc_type: &str,
    label: &str,
    snap_tool: Option<&serde_json::Map<String, Value>>,
    dia_mm: f64,
    flute_len_mm: f64,
    reach_mm: f64,
) -> Option<f64> {
    if !matches!(clearnc_type, "flat_end_mill" | "bull_nose_end_mill")
        || dia_mm < 8.0
        || reach_mm <= flute_len_mm + 0.5
    {
        return None;
    }
    let cat_l = category.trim().to_ascii_lowercase();
    let lbl_l = label.to_ascii_lowercase();
    let snap_cat = snap_tool
        .and_then(|s| s.get("category").or_else(|| s.get("tool_type")))
        .and_then(Value::as_str)
        .unwrap_or("")
        .trim()
        .to_ascii_lowercase();
    let snap_name = snap_tool
        .and_then(|s| s.get("name").or_else(|| s.get("label")))
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    let has_insert = snap_tool
        .and_then(|s| s.get("insert_tool_item_id"))
        .and_then(Value::as_str)
        .is_some_and(|s| !s.trim().is_empty());
    let is_indexable = matches!(
        cat_l.as_str(),
        "indexable_end_mill" | "shoulder_mill" | "high_feed_mill"
    ) || matches!(
        snap_cat.as_str(),
        "indexable_end_mill" | "shoulder_mill" | "high_feed_mill"
    ) || has_insert
        || lbl_l.contains("indexable")
        || snap_name.contains("indexable");
    if is_indexable {
        Some(round3((dia_mm - 1.0).max(dia_mm * 0.90)))
    } else {
        None
    }
}

fn map_mill_tool_type(category: &str, op_type: &str, label: &str) -> String {
    let cat = category.to_ascii_lowercase();
    let op = op_type.to_ascii_lowercase();
    let lbl = label.to_ascii_lowercase();
    if cat.contains("touch_probe") || cat == "probe" || lbl.contains("touch probe") || lbl.contains("touch_probe") {
        "touch_probe".to_string()
    } else if cat.contains("thread_mill")
        || cat.contains("threadmill")
        || op.contains("thread_mill")
        || lbl.contains("thread mill")
        || lbl.contains("thread_mill")
    {
        "thread_mill".to_string()
    } else if cat.contains("t_slot")
        || cat.contains("tslot")
        || cat.contains("keyseat")
        || op.contains("t_slot")
        || lbl.contains("t-slot")
        || lbl.contains("t_slot")
        || lbl.contains("keyseat")
    {
        "t_slot_cutter".to_string()
    } else if cat.contains("engrav") || op.contains("engrav") || lbl.contains("engrav") {
        "engraver".to_string()
    } else if cat.contains("u_drill")
        || cat.contains("udrill")
        || cat.contains("indexable_drill")
        || lbl.contains("u-drill")
        || lbl.contains("u_drill")
        || lbl.contains("udrill")
        || lbl.contains("indexable drill")
    {
        "u_drill".to_string()
    } else if cat.contains("bull_nose")
        || cat.contains("bullnose")
        || cat.contains("corner_radius_end_mill")
        || cat.contains("torus")
        || lbl.contains("bull nose")
        || lbl.contains("bullnose")
        || lbl.contains("bull_nose")
    {
        "bull_nose_end_mill".to_string()
    } else if cat.contains("ball") || lbl.contains("ball") || op.contains("surface_finish") {
        "ball_end_mill".to_string()
    } else if cat.contains("face") || cat.contains("shell_mill") || cat.contains("fly_cutter") {
        "face_mill".to_string()
    } else if cat.contains("center_drill")
        || cat.contains("centre_drill")
        || op.contains("center_drill")
        || op.contains("centre_drill")
        || lbl.contains("center drill")
        || lbl.contains("centre drill")
    {
        "center_drill".to_string()
    } else if cat.contains("spot") || op.contains("spot") {
        "spot_drill".to_string()
    } else if cat.contains("tap") || op.contains("tap") {
        "tap".to_string()
    } else if cat.contains("ream") || op.contains("ream") {
        "reamer".to_string()
    } else if cat.contains("chamfer") || lbl.contains("chamfer") || cat.contains("countersink") {
        "chamfer_mill".to_string()
    } else if cat.contains("corner_round") || lbl.contains("corner round") {
        "corner_rounding_mill".to_string()
    } else if cat.contains("drill") || op.contains("drill") {
        "twist_drill".to_string()
    } else if cat.contains("end_mill") || cat.contains("endmill") {
        "flat_end_mill".to_string()
    } else if cat.contains("bore") || (cat.is_empty() && op.contains("bore")) {
        "bore_head".to_string()
    } else if cat.is_empty() && (op == "facing" || op.contains("face_mill") || op.starts_with("face_")) {
        "face_mill".to_string()
    } else {
        "flat_end_mill".to_string()
    }
}

fn map_lathe_tool_type(role: &str) -> String {
    let r = role.to_ascii_lowercase();
    if r.contains("bar_stop") || r.contains("barstop") || r.contains("stock_stop") {
        "bar_stop".to_string()
    } else if r.contains("touch_probe") || r.contains("probe") {
        "touch_probe".to_string()
    } else if r.contains("part") || r.contains("cutoff") {
        "part_off".to_string()
    } else if r.contains("thread") && (r.contains("id") || r.contains("internal")) {
        "id_thread".to_string()
    } else if r.contains("thread") {
        "od_thread".to_string()
    } else if (r.contains("groove") && r.contains("face")) || r == "face_groove" {
        "face_groove".to_string()
    } else if r.contains("groove") && (r.contains("id") || r.contains("internal")) {
        "id_groove".to_string()
    } else if r.contains("groove") {
        "od_groove".to_string()
    } else if r.contains("spot") {
        "spot_drill".to_string()
    } else if r.contains("center") || r.contains("centre") {
        "center_drill".to_string()
    } else if r.contains("rigid_tap") {
        "rigid_tap".to_string()
    } else if r.contains("tap") {
        "tap".to_string()
    } else if r.contains("ream") {
        "reamer".to_string()
    } else if r.contains("udrill") || r.contains("u_drill") || r.contains("u-drill") || r.contains("indexable_drill") {
        "u_drill".to_string()
    } else if r.contains("drill") {
        "twist_drill".to_string()
    } else if r.contains("knurl") {
        "knurl".to_string()
    } else if r.contains("bore") || r.contains("id") {
        "id_bore".to_string()
    } else {
        "od_turn".to_string()
    }
}

fn default_flutes(tool_type: &str) -> u32 {
    match tool_type {
        "face_mill" => 5,
        "t_slot_cutter" | "keyseat_cutter" | "reamer" => 6,
        "thread_mill" => 3,
        "twist_drill" | "spot_drill" | "center_drill" | "u_drill" | "ball_end_mill" => 2,
        "engraver" | "touch_probe" => 1,
        _ => 4,
    }
}

fn num_opt(v: Option<&Value>) -> Option<f64> {
    let val = v?;
    val.as_f64()
        .or_else(|| val.as_str().and_then(|s| s.trim().parse().ok()))
        .filter(|n| n.is_finite())
}

fn first_pos_u64(candidates: &[Option<&Value>]) -> Option<u64> {
    candidates.iter().find_map(|c| {
        let v = (*c)?;
        v.as_u64()
            .or_else(|| v.as_f64().filter(|&f| f.is_finite() && f >= 1.0).map(|f| f.round() as u64))
            .or_else(|| v.as_str().and_then(|s| s.trim().parse::<u64>().ok()))
            .filter(|&n| n > 0)
    })
}

fn first_nonempty_str<'a>(candidates: &[Option<&'a Value>]) -> Option<&'a str> {
    candidates.iter().find_map(|c| {
        (*c)?.as_str().map(str::trim).filter(|s| !s.is_empty())
    })
}

/// Extract groove/part-off blade width from `d2o-lathe-engine`'s `cutting_outline_zr_mm`
/// polygon (axial Z span for radial OD/ID/part-off blades; radial R span for axial face-grooving blades).
fn blade_width_from_cutting_outline(outline: Option<&Value>, is_face: bool) -> Option<f64> {
    let pts = outline?.as_array()?;
    if pts.len() < 2 {
        return None;
    }
    let idx = if is_face { 1 } else { 0 };
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for p in pts {
        let arr = p.as_array()?;
        let v = num_opt(arr.get(idx))?;
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let w = hi - lo;
    (w.is_finite() && w > 0.05 && w <= 25.0).then_some(round3(w))
}

fn sanitize_ident(s: &str) -> String {
    let out: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c.to_ascii_lowercase()
            } else {
                '_'
            }
        })
        .collect();
    if out.is_empty() {
        "tool".to_string()
    } else {
        out
    }
}

fn fmt_compact(v: f64) -> String {
    let s = format!("{v:.2}");
    s.trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', "p")
}

fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 { 0.0 } else { r }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn adapts_decoupled_milling_offsets_and_g52_workholding() {
        let program = json!({
            "operations": [
                {
                    "operation_type": "pocket",
                    "toolpaths": [{
                        "tool_axis": [0, 0, 1],
                        "tool": {
                            "catalog_id": "ASM-EM10",
                            "label": "10mm Carbide End Mill",
                            "category": "flat_end_mill",
                            "diameter_mm": 10.0,
                            "flutes": 4,
                            "flute_length_mm": 25.0,
                            "reach_mm": 40.0
                        }
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "ASM-EM10": {
                        "tool_number": 4,
                        "length_offset_number": 14,
                        "diameter_offset_number": 24,
                        "pocket": 4
                    }
                }
            },
            "values": { "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "rotation_deg": 90,
                "shift": { "x": 12.5, "y": -8.0, "z": 0.0 },
                "datum_lines": ["G54 VISE FIXED JAW +Y", "G52 SHIFT ACTIVE"],
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 25.0 },
                "placement": { "method": "vise", "grip_mm": 6.0, "parallels_mm": 20.0 }
            }]
        });

        let (tools, offsets) = adapt_milling_tooling(&program, &state, &posted).expect("adapt");
        assert_eq!(tools.len(), 1);
        assert_eq!(tools[0].offset.tool_number, 4);
        assert_eq!(tools[0].offset.length_offset, 14);
        assert_eq!(tools[0].offset.diameter_offset, 24);
        assert_eq!(offsets[&tools[0].key].length_offset, 14);

        let wh = adapt_milling_workholding(&posted["setups"][0], None, false, 0);
        assert_eq!(wh.work_offset, "G54");
        assert_eq!(wh.rotation_deg, 90);
        assert_eq!(wh.g52_shift_mm, Some([12.5, -8.0, 0.0]));
        assert_eq!(wh.datum_lines.len(), 2);
        let vise = wh.vise.as_ref().expect("vise");
        assert_eq!(vise.parallels_mm, Some(20.0));
    }

    #[test]
    fn adapts_lathe_multi_setup_tools_and_tailstock() {
        let result = json!({
            "tools": [
                {
                    "assembly_id": "LATHE-CNMG-01",
                    "role": "od_rough",
                    "turret_station": 1,
                    "values": { "nose_radius_mm": 0.8, "tip_direction": 3 }
                },
                {
                    "assembly_id": "LATHE-THR-05",
                    "role": "od_thread",
                    "turret_station": 5,
                    "values": { "pitch_mm": 1.5, "tip_direction": 3 }
                }
            ],
            "setups": [
                {
                    "setup_id": "op1",
                    "work_offset": "G54",
                    "workholding": {
                        "type": "hard_3jaw",
                        "grip_diameter_mm": 40.0,
                        "grip_length_mm": 20.0,
                        "stick_out_mm": 85.0
                    },
                    "tailstock": { "engaged": true, "contact_z_mm": 0.0 }
                },
                {
                    "setup_id": "op2",
                    "work_offset": "G55",
                    "workholding": {
                        "type": "soft_3jaw",
                        "grip_diameter_mm": 36.0,
                        "grip_length_mm": 18.0,
                        "stick_out_mm": 42.0
                    },
                    "tailstock": false
                }
            ]
        });
        let (tools, offsets) = adapt_lathe_tooling(&result, &json!({})).expect("lathe tools");
        assert_eq!(tools.len(), 2);
        assert_eq!(tools[0].nose_radius_mm, Some(0.8));
        assert_eq!(tools[0].tip_orientation, Some(3));
        assert_eq!(tools[1].clearnc_type, "od_thread");
        assert_eq!(offsets[&tools[1].key].tool_number, 5);

        let whs = adapt_lathe_workholding(&result, &json!({})).expect("lathe wh");
        assert_eq!(whs.len(), 2);
        assert!(whs[0].tailstock_engaged);
        assert_eq!(whs[1].chuck_type, "soft_3jaw");
        assert_eq!(whs[1].work_offset, "G55");
    }

    #[test]
    fn adapts_real_d2o_lathe_engine_result_v1_tools_without_role_and_soft_jaws() {
        let result = json!({
            "stock": { "form": "hex_bar", "across_flats_mm": 32.0, "diameter_mm": 36.95, "length_mm": 95.0, "grip_mm": 20.0 },
            "centre_hole": { "end": "free", "designation": "A2.5", "pilot_diameter_mm": 2.5, "depth_mm": 6.5, "kept": true },
            "tools": [
                {
                    "tool_key": "od_cnmg_120408_rh",
                    "assembly_id": "ASM-OD-01",
                    "station": 1,
                    "offset_number": 11,
                    "source": "d2o_turret",
                    "insert_iso": "CNMG120408",
                    "holder_iso": "PCLNR2020K12",
                    "nose_radius_mm": 0.8,
                    "tip_direction": 3
                },
                {
                    "tool_key": "drill_din338_hss_10",
                    "assembly_id": null,
                    "station": null,
                    "suggested_free_station": 4,
                    "offset_number": 4,
                    "source": "catalogue"
                },
                {
                    "tool_key": "partoff_mgmn300",
                    "assembly_id": "ASM-PO-06",
                    "station": 6,
                    "offset_number": 6,
                    "source": "d2o_turret"
                }
            ],
            "tools_to_procure": [
                {
                    "tool": "drill_din338_hss_10",
                    "reason": "catalogue drill",
                    "source": "catalogue",
                    "spec": { "drill_dia_mm": 10.0, "max_depth_mm": 55.0 }
                }
            ],
            "setups": [
                {
                    "setup_id": "turning",
                    "work_offset": "G54",
                    "tailstock": true,
                    "workholding": {
                        "type": "3_jaw_chuck",
                        "jaws": "unconfirmed",
                        "grip_diameter_mm": 32.0,
                        "grip_length_mm": 20.0,
                        "stick_out_mm": 75.0
                    }
                },
                {
                    "setup_id": "second_setup",
                    "work_offset": "G55",
                    "tailstock": false,
                    "stock": { "length_mm": 65.0, "diameter_mm": 36.95 },
                    "workholding": {
                        "type": "3_jaw_chuck",
                        "jaws": "soft",
                        "jaw_kind": "soft_s",
                        "grip_diameter_mm": 36.95,
                        "grip_length_mm": 18.0,
                        "stick_out_mm": 47.0,
                        "grip_surface": "hex_bar_corners"
                    }
                }
            ],
            "operations": [
                { "op_id": "op1", "setup_id": "turning", "kind": "od_rough", "tool_key": "od_cnmg_120408_rh", "tailstock_before": "engage" },
                { "op_id": "op2", "setup_id": "turning", "kind": "drill", "tool_key": "drill_din338_hss_10", "tailstock_before": "retract" },
                { "op_id": "op3", "setup_id": "turning", "kind": "part_off", "tool_key": "partoff_mgmn300" }
            ]
        });
        let request = json!({
            "tooling": {
                "turret": [
                    { "station": 6, "assembly_id": "ASM-PO-06", "width_mm": 3.0, "max_depth_mm": 22.0 }
                ]
            }
        });

        let (tools, offsets) = adapt_lathe_tooling(&result, &request).expect("real lathe tools");
        assert_eq!(tools.len(), 3);
        assert_eq!(tools[0].station, 1);
        assert_eq!(tools[0].offset_number, 11);
        assert_eq!(tools[0].clearnc_type, "od_turn");
        assert_eq!(tools[0].tool_key.as_deref(), Some("od_cnmg_120408_rh"));
        assert_eq!(offsets[&tools[0].key].length_offset, 11);

        assert_eq!(tools[1].station, 4);
        assert_eq!(tools[1].clearnc_type, "twist_drill");
        assert_eq!(tools[1].dia_mm, Some(10.0));
        assert_eq!(tools[1].max_depth_mm, Some(55.0));

        assert_eq!(tools[2].station, 6);
        assert_eq!(tools[2].clearnc_type, "part_off");
        assert_eq!(tools[2].width_mm, Some(3.0));
        assert_eq!(tools[2].max_depth_mm, Some(22.0));

        let whs = adapt_lathe_workholding(&result, &request).expect("real lathe wh");
        assert_eq!(whs.len(), 2);
        assert_eq!(whs[0].chuck_type, "hard_3jaw");
        assert!(whs[0].tailstock_engaged);
        assert_eq!(whs[0].tailstock_z_mm, Some(0.0));
        assert_eq!(whs[1].chuck_type, "soft_3jaw");
        assert_eq!(whs[1].grip_surface.as_deref(), Some("hex_bar_corners"));
        assert_eq!(whs[1].setup_stock_length_mm, Some(65.0));
    }

    #[test]
    fn adapts_lathe_iso_insert_holder_physics_udrill_spot_rigid_tap_and_extended_workholding() {
        let result = json!({
            "tools": [
                {
                    "tool_key": "od_cnmg_wiper",
                    "assembly_id": "ASM-CNMG-01",
                    "station": 1,
                    "offset_number": 11,
                    "insert_iso": "CNMG120408-WM",
                    "holder_iso": "PCLNR2020K12",
                    "nose_radius_mm": 0.8,
                    "tip_direction": 3,
                    "mounting": "upright",
                    "comp_mode": "controller"
                },
                {
                    "tool_key": "id_bore_tsc",
                    "assembly_id": "ASM-BORE-02",
                    "station": 2,
                    "offset_number": 2,
                    "insert_iso": "DCMT11T304",
                    "holder_iso": "A20R-SDUCR11",
                    "nose_radius_mm": 0.4,
                    "tip_direction": 2,
                    "values": { "min_bore_diameter_mm": 22.0, "max_overhang_mm": 80.0 }
                },
                {
                    "tool_key": "udrill_wc25_3d",
                    "assembly_id": "WC25-3D-UDRILL",
                    "station": 3,
                    "offset_number": 3,
                    "holder_iso": "WC25-3D-UDRILL",
                    "values": { "point_angle_deg": 180.0 }
                },
                {
                    "tool_key": "centre_drill_a2",
                    "assembly_id": "CD-A2",
                    "station": 4,
                    "offset_number": 4,
                    "values": { "diameter_mm": 2.0, "body_dia_mm": 5.0, "pilot_len_mm": 2.5, "angle_deg": 60.0 }
                },
                {
                    "tool_key": "spot_drill_90_d6",
                    "assembly_id": "SPOT-90",
                    "station": 5,
                    "offset_number": 5,
                    "values": { "diameter_mm": 6.0, "angle_deg": 90.0 }
                },
                {
                    "tool_key": "tap_m10_rigid",
                    "assembly_id": "TAP-M10",
                    "station": 6,
                    "offset_number": 6,
                    "rigid_tap": true,
                    "values": { "diameter_mm": 10.0, "pitch_mm": 1.5 }
                },
                {
                    "tool_key": "partoff_3mm",
                    "assembly_id": "PO-07",
                    "station": 7,
                    "offset_number": 7,
                    "ref_edge": "back_edge",
                    "values": { "blade_width_mm": 3.0, "max_depth_mm": 25.0 }
                },
                {
                    "tool_key": "od_thr_60",
                    "assembly_id": "THR-08",
                    "station": 8,
                    "offset_number": 8,
                    "tip_offset_mm": 1.25
                },
                {
                    "tool_key": "bar_stop_turret",
                    "assembly_id": "STOP-09",
                    "station": 9,
                    "offset_number": 9
                }
            ],
            "setups": [
                {
                    "setup_id": "op1",
                    "work_offset": "G54",
                    "tailstock": { "engaged": true, "mode": "manual", "pre_centered": true },
                    "workholding": {
                        "type": "collet_hex",
                        "steady_rest": true,
                        "grip_diameter_mm": 30.0,
                        "grip_length_mm": 20.0,
                        "stick_out_mm": 90.0,
                        "part_length_mm": 60.0,
                        "face_allowance_mm": 1.5
                    }
                },
                {
                    "setup_id": "op2",
                    "work_offset": "G54",
                    "tailstock": false,
                    "workholding": {
                        "type": "collet_hex",
                        "workpiece": "remaining_stock",
                        "flipped": false,
                        "pause": "m01",
                        "z_zero": "finished_front_face",
                        "z_shift": "auto",
                        "grip_diameter_mm": 30.0,
                        "grip_length_mm": 20.0,
                        "stick_out_mm": 90.0
                    }
                }
            ]
        });

        let (tools, offsets) = adapt_lathe_tooling(&result, &json!({})).expect("lathe tools");
        assert_eq!(tools.len(), 9);
        let t1 = &tools[0];
        assert_eq!(t1.insert_iso.as_deref(), Some("CNMG120408-WM"));
        assert_eq!(t1.approach_deg, Some(95.0));
        assert_eq!(t1.hand.as_deref(), Some("right"));
        assert_eq!(t1.tool_material.as_deref(), Some("indexable"));
        assert_eq!(t1.mounting.as_deref(), Some("upright"));
        assert_eq!(t1.comp_mode.as_deref(), Some("controller"));
        assert_eq!(t1.wiper, Some(true));
        assert_eq!(offsets[&t1.key].length_offset, 11);

        let t2 = &tools[1];
        assert_eq!(t2.clearnc_type, "id_bore");
        assert_eq!(t2.insert_iso.as_deref(), Some("DCMT11T304"));
        assert_eq!(t2.approach_deg, Some(93.0));
        assert_eq!(t2.coolant_type.as_deref(), Some("through_spindle"));

        let t3 = &tools[2];
        assert_eq!(t3.clearnc_type, "u_drill");
        assert_eq!(t3.dia_mm, Some(25.0));
        assert_eq!(t3.max_depth_mm, Some(75.0));
        assert_eq!(t3.angle_deg, Some(180.0));

        let t4 = &tools[3];
        assert_eq!(t4.clearnc_type, "center_drill");
        assert_eq!(t4.body_dia_mm, Some(5.0));
        assert_eq!(t4.pilot_len_mm, Some(2.5));

        let t5 = &tools[4];
        assert_eq!(t5.clearnc_type, "spot_drill");

        let t6 = &tools[5];
        assert_eq!(t6.clearnc_type, "rigid_tap");
        assert_eq!(t6.rigid_tap, Some(true));

        let t7 = &tools[6];
        assert_eq!(t7.ref_edge.as_deref(), Some("back_edge"));

        let t8 = &tools[7];
        assert_eq!(t8.tip_offset_mm, Some(1.25));

        let t9 = &tools[8];
        assert_eq!(t9.clearnc_type, "bar_stop");

        let whs = adapt_lathe_workholding(&result, &json!({})).expect("lathe wh");
        assert_eq!(whs.len(), 2);
        assert_eq!(whs[0].chuck_type, "collet_hex");
        assert!(whs[0].steady_rest);
        assert!(whs[0].tailstock_pre_centered);
        assert_eq!(whs[0].tailstock_mode.as_deref(), Some("manual"));
        assert_eq!(whs[0].part_length_mm, Some(60.0));
        assert_eq!(whs[0].face_allowance_mm, Some(1.5));

        assert_eq!(whs[1].workpiece.as_deref(), Some("remaining_stock"));
        assert_eq!(whs[1].flipped, Some(false));
        assert_eq!(whs[1].pause.as_deref(), Some("m01"));
        assert_eq!(whs[1].z_shift.as_deref(), Some("auto"));
    }

    #[test]
    fn adapts_single_tooth_and_multiform_thread_mills() {
        let program = json!({
            "operations": [
                {
                    "operation_type": "thread_milling",
                    "toolpaths": [
                        {
                            "tool_axis": [0, 0, 1],
                            "tool": {
                                "catalog_id": "TM-SINGLE-9P6",
                                "label": "Single-Tooth Carbide Thread Mill D9.6",
                                "category": "thread_mill",
                                "diameter_mm": 9.6,
                                "flutes": 3,
                                "cutting_length_mm": 24.0,
                                "reach_mm": 35.0,
                                "neck_dia_mm": 6.4,
                                "single_tooth": true
                            },
                            "thread_milling": {
                                "spec": "M12x1.75",
                                "pitch_mm": 1.75,
                                "teeth": 1
                            }
                        },
                        {
                            "tool_axis": [0, 0, 1],
                            "tool": {
                                "catalog_id": "TM-FULL-M12",
                                "label": "Full-Profile Thread Mill M12x1.75",
                                "category": "thread_mill",
                                "diameter_mm": 9.0,
                                "flutes": 4,
                                "flute_length_mm": 18.0,
                                "reach_mm": 32.0,
                                "pitch_mm": 1.75,
                                "teeth": 10,
                                "comp_mode": "cam"
                            }
                        }
                    ]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "TM-SINGLE-9P6": { "tool_number": 7, "length_offset_number": 17, "diameter_offset_number": 27 },
                    "TM-FULL-M12": { "tool_number": 8, "length_offset_number": 18, "diameter_offset_number": 28 }
                }
            }
        });
        let (tools, offsets) = adapt_milling_tooling(&program, &state, &json!({})).expect("adapt thread mills");
        assert_eq!(tools.len(), 2);

        assert_eq!(tools[0].clearnc_type, "thread_mill");
        assert_eq!(tools[0].teeth, Some(1));
        assert_eq!(tools[0].neck_dia_mm, Some(6.4));
        assert_eq!(tools[0].comp_mode.as_deref(), Some("wear"));
        assert_eq!(tools[0].flute_len_mm, 24.0);
        assert_eq!(offsets[&tools[0].key].tool_number, 7);

        assert_eq!(tools[1].clearnc_type, "thread_mill");
        assert_eq!(tools[1].teeth, Some(10));
        assert_eq!(tools[1].pitch_mm, Some(1.75));
        assert_eq!(tools[1].comp_mode.as_deref(), Some("cam"));
        assert_eq!(offsets[&tools[1].key].tool_number, 8);
    }

    #[test]
    fn adapts_shop_tool_metadata_from_state_snapshot_and_safety_flags() {
        let program = json!({
            "operations": [
                {
                    "operation_type": "drilling",
                    "toolpaths": [
                        {
                            "tool_axis": [0, 0, 1],
                            "tool": {
                                "catalog_id": "drill_65",
                                "label": "6.5mm Miranda HSS Drill",
                                "category": "drill_bit",
                                "diameter_mm": 6.5,
                                "flutes": 2,
                                "flute_length_mm": 35.0,
                                "reach_mm": 42.0
                            }
                        }
                    ]
                }
            ]
        });
        let state = json!({
            "safety": {
                "optional_stop": true,
                "max_drill_tip_z_mm": -24.5
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [{
                            "assembly_id": "drill_65",
                            "tool_material": "hss",
                            "shank_diameter_mm": 6.5,
                            "holder_diameter_mm": 36.0,
                            "angle_deg": 118.0,
                            "depth_ref": "full_dia"
                        }]
                    }
                }
            }]
        });
        let (tools, _) = adapt_milling_tooling(&program, &state, &json!({})).expect("adapt drill_65");
        assert_eq!(tools.len(), 1);
        assert_eq!(tools[0].tool_material.as_deref(), Some("hss"));
        assert_eq!(tools[0].shank_dia_mm, Some(6.5));
        assert_eq!(tools[0].holder_dia_mm, Some(36.0));
        assert_eq!(tools[0].tip_angle_deg, Some(118.0));
        assert_eq!(tools[0].depth_ref.as_deref(), Some("full_dia"));

        let wh = adapt_milling_workholding(&json!({}), None, false, 0);
        let safety = adapt_milling_safety(&state, &wh, 0.0);
        assert!(safety.optional_stop);
        assert_eq!(safety.max_drill_tip_z_mm, Some(-24.5));
    }

    #[test]
    fn adapts_live_milling_placement_two_stage_clampings_soft_jaws_subplate_angle_fixture() {
        // 1. Live 2-stage strap clamps with pad_mm, stud_mm, center_mm, parallels_mm
        let setup_clamps = json!({
            "work_offset": "G54",
            "stock_size_mm": { "x": 200.0, "y": 120.0, "z": 25.0 }
        });
        let placement_2stage = json!({
            "holding": "clamps",
            "center_mm": [100.0, 60.0],
            "parallels_mm": 20.0,
            "strap_thickness_mm": 16.0,
            "stud_height_mm": 45.0,
            "stud_dia_mm": 20.0,
            "clampings": [
                [
                    {
                        "label": "left_s1",
                        "edge": "-x",
                        "pad_mm": [0.0, 18.0, 40.0, 80.0],
                        "stud_mm": [-20.0, 60.0]
                    },
                    {
                        "label": "right_s1",
                        "edge": "+x",
                        "pad_mm": [182.0, 200.0, 40.0, 80.0],
                        "stud_mm": [220.0, 60.0]
                    }
                ],
                [
                    {
                        "label": "front_s2",
                        "edge": "-y",
                        "pad_mm": [80.0, 120.0, 0.0, 18.0],
                        "stud_mm": [100.0, -20.0]
                    },
                    {
                        "label": "rear_s2",
                        "edge": "+y",
                        "pad_mm": [80.0, 120.0, 102.0, 120.0],
                        "stud_mm": [100.0, 140.0]
                    }
                ]
            ]
        });
        let wh_2s = adapt_milling_workholding(&setup_clamps, Some(&placement_2stage), true, 0);
        assert_eq!(wh_2s.kind, "strap_clamps");
        assert_eq!(wh_2s.clamps.len(), 4);
        assert_eq!(wh_2s.clamps.iter().filter(|c| c.clamping_stage == 1).count(), 2);
        assert_eq!(wh_2s.clamps.iter().filter(|c| c.clamping_stage == 2).count(), 2);
        assert!((wh_2s.clamps[0].x_min_mm - (-100.0)).abs() < 0.01);
        assert_eq!(wh_2s.clamps[0].stud_z_top_mm, Some(45.0));
        assert_eq!(wh_2s.clamps[0].stud_dia_mm, Some(20.0));
        assert!(wh_2s.clamps[0].stud_offset_mm.is_some());
        assert!(!wh_2s.under_supports.is_empty());
        assert_eq!(wh_2s.under_supports[0].kind, "parallel");

        // Safety retract_z must clear protruding stud_z_top_mm (45.0 + 10.0 = 55.0)
        // and honor explicit setup.safety.clearance_z_mm
        let state_safety = json!({
            "safety": { "clearance_z_mm": 3.5 },
            "values": { "max_spindle_rpm": 12000 }
        });
        let safety = adapt_milling_safety(&state_safety, &wh_2s, 10.0);
        assert!(safety.retract_z_mm >= 55.0, "got {}", safety.retract_z_mm);
        assert!((safety.clearance_z_mm - 3.5).abs() < 1e-6);

        // 2. Native soft_jaws (NOT downgraded to vise!)
        let placement_sj = json!({
            "holding": "soft_jaws",
            "grip_mm": 6.0,
            "soft_jaws": {
                "pocket_depth_mm": 5.5,
                "pocket_shape": "rect",
                "pocket_size_mm": [80.0, 50.0]
            }
        });
        let wh_sj = adapt_milling_workholding(&setup_clamps, Some(&placement_sj), false, 1);
        assert_eq!(wh_sj.kind, "soft_jaws");
        let sj = wh_sj.soft_jaw_spec.as_ref().expect("soft_jaw_spec");
        assert!((sj.pocket_depth_mm - 5.5).abs() < 1e-3);
        assert_eq!(sj.pocket_size_mm, Some([80.0, 50.0]));

        // 3. Dowel subplate
        let placement_sp = json!({
            "holding": "sub_plate",
            "center_mm": [50.0, 40.0],
            "dowels": [
                { "name": "pin_a", "center_mm": [20.0, 40.0], "diameter_mm": 8.0, "height_mm": 12.0 },
                { "name": "pin_b", "center_mm": [80.0, 40.0], "diameter_mm": 8.0, "height_mm": 12.0 }
            ],
            "sub_plate": { "box_mm": [0.0, 100.0, 0.0, 80.0], "thickness_mm": 25.0 }
        });
        let wh_sp = adapt_milling_workholding(&setup_clamps, Some(&placement_sp), false, 0);
        assert_eq!(wh_sp.kind, "dowel_subplate");
        assert_eq!(wh_sp.dowel_pins.len(), 2);
        assert!((wh_sp.dowel_pins[0].x_mm - (-30.0)).abs() < 0.01);
        assert!(wh_sp.under_supports.iter().any(|s| s.kind == "riser" && s.name == "sub_plate"));

        // 4. Angle plate & fixture plate
        let wh_ap = adapt_milling_workholding(&setup_clamps, Some(&json!({ "holding": "angle_plate" })), false, 0);
        assert_eq!(wh_ap.kind, "angle_plate");
        let wh_fp = adapt_milling_workholding(&setup_clamps, Some(&json!({ "holding": "fixture" })), false, 0);
        assert_eq!(wh_fp.kind, "fixture_plate");
    }

    #[test]
    fn maps_extended_milling_tool_types_and_coolant_metadata() {
        let program = json!({
            "operations": [
                {
                    "operation_type": "pocket",
                    "toolpaths": [
                        {
                            "tool": { "catalog_id": "BN-10", "tool_type": "bull_nose_end_mill", "diameter_mm": 10.0, "corner_radius_mm": 1.0, "flute_length_mm": 22.0, "reach_mm": 40.0, "coolant_type": "tsc" }
                        },
                        {
                            "tool": { "catalog_id": "UD-20", "tool_type": "u_drill", "diameter_mm": 20.0, "flute_length_mm": 60.0, "reach_mm": 70.0, "coolant_type": "through_spindle" }
                        },
                        {
                            "tool": { "catalog_id": "TS-18", "tool_type": "t_slot_cutter", "diameter_mm": 18.0, "cut_width_mm": 6.0, "neck_dia_mm": 8.0, "flute_length_mm": 6.0, "reach_mm": 35.0 }
                        },
                        {
                            "tool": { "catalog_id": "ENG-1", "tool_type": "engraver", "diameter_mm": 3.0, "tip_angle_deg": 60.0, "flute_length_mm": 8.0, "reach_mm": 25.0 }
                        },
                        {
                            "tool": { "catalog_id": "CD-3", "tool_type": "center_drill", "diameter_mm": 3.15, "body_dia_mm": 8.0, "pilot_len_mm": 3.5, "flute_length_mm": 10.0, "reach_mm": 30.0 }
                        },
                        {
                            "tool": { "catalog_id": "PRB-6", "tool_type": "touch_probe", "diameter_mm": 6.0, "reach_mm": 50.0 }
                        }
                    ]
                }
            ]
        });
        let (tools, _) = adapt_milling_tooling(&program, &json!({}), &json!({})).expect("adapt extended tools");
        assert_eq!(tools.len(), 6);
        assert_eq!(tools[0].clearnc_type, "bull_nose_end_mill");
        assert_eq!(tools[0].corner_rad_mm, Some(1.0));
        assert_eq!(tools[0].coolant_type.as_deref(), Some("through_spindle"));
        assert_eq!(tools[1].clearnc_type, "u_drill");
        assert_eq!(tools[2].clearnc_type, "t_slot_cutter");
        assert_eq!(tools[2].cut_width_mm, Some(6.0));
        assert_eq!(tools[3].clearnc_type, "engraver");
        assert_eq!(tools[4].clearnc_type, "center_drill");
        assert_eq!(tools[4].body_dia_mm, Some(8.0));
        assert_eq!(tools[4].pilot_len_mm, Some(3.5));
        assert_eq!(tools[5].clearnc_type, "touch_probe");
    }

    #[test]
    fn preserves_real_vise_jaw_width_and_guards_oversized_unplaced_stock() {
        // 1. Vise jaw_width_mm must NOT be stretched to sx * 0.5
        let setup_medium = json!({
            "stock_size_mm": { "x": 340.0, "y": 110.0, "z": 25.0 },
            "work_offset": "G54"
        });
        let vise_placement = json!({
            "holding": "vise",
            "view": { "vise": { "jaw_width_mm": 150.0, "jaw_height_mm": 45.0, "max_opening_mm": 200.0 } },
            "grip_mm": 6.0,
            "parallels_mm": 25.0
        });
        let wh_vise = adapt_milling_workholding(&setup_medium, Some(&vise_placement), false, 0);
        assert_eq!(wh_vise.kind, "vise");
        let v = wh_vise.vise.as_ref().expect("vise spec");
        assert!((v.jaw_width_mm - 150.0).abs() < 1e-6, "jaw width must stay 150mm, got {}", v.jaw_width_mm);
        assert!((v.jaw_height_mm - 45.0).abs() < 1e-6);

        // 2. Oversized stock with NO placement must NOT fabricate a giant vise
        let setup_large = json!({
            "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 },
            "work_offset": "G54"
        });
        let wh_fallback = adapt_milling_workholding(&setup_large, None, false, 0);
        assert_eq!(wh_fallback.kind, "strap_clamps");
        assert!(wh_fallback.vise.is_none());
        assert!(wh_fallback.has_clamp_swap);
        assert!(wh_fallback.clamps.iter().any(|c| c.clamping_stage == 1));
        assert!(wh_fallback.clamps.iter().any(|c| c.clamping_stage == 2));
        assert!(wh_fallback.datum_lines.iter().any(|l| l.contains("WARNING:")));
        // Every clamp pad must be >= 80% supported by synthesized 3D parallels (CNC-M23 clean)
        for c in &wh_fallback.clamps {
            let ratio = clamp_pad_support_ratio(c, 625.0, 120.0, &wh_fallback.under_supports);
            assert!(ratio >= 0.80, "clamp {} support ratio {} < 0.80", c.name, ratio);
        }

        // 3. Explicit 3D parallels from milling_placement are preserved verbatim
        let explicit_placement = json!({
            "holding": "clamps",
            "center_mm": [312.5, 60.0],
            "parallels_mm": 25.0,
            "parallels": [
                { "name": "par_left", "x_mm": -295.0, "y_mm": 0.0, "size_mm": [24.0, 110.0], "z_top_mm": -20.0, "height_mm": 25.0 },
                { "name": "par_right", "x_mm": 295.0, "y_mm": 0.0, "size_mm": [24.0, 110.0], "z_top_mm": -20.0, "height_mm": 25.0 }
            ],
            "clampings": [
                [
                    { "label": "s1_l", "edge": "-x", "pad_mm": [0.0, 18.0, 40.0, 80.0], "stud_mm": [-20.0, 60.0] },
                    { "label": "s1_r", "edge": "+x", "pad_mm": [607.0, 625.0, 40.0, 80.0], "stud_mm": [645.0, 60.0] }
                ]
            ]
        });
        let wh_exp = adapt_milling_workholding(&setup_large, Some(&explicit_placement), false, 0);
        assert_eq!(wh_exp.under_supports.len(), 2);
        assert_eq!(wh_exp.under_supports[0].name, "par_left");
        assert!((wh_exp.under_supports[0].x_mm - (-295.0)).abs() < 1e-6);
        // 4-element pad_mm stud_offset measured from inward bite tip: (-294.5) - (-332.5) = 38.0mm
        assert!((wh_exp.clamps[0].stud_offset_mm.unwrap_or(0.0) - 38.0).abs() < 0.01);

        // 4. Live 2-element pad_mm applies strap width ONLY perpendicular to the strap axis
        //    (never elongating the clamp nose deeper onto the workpiece!)
        let placement_2pt = json!({
            "holding": "clamps",
            "center_mm": [312.5, 60.0],
            "parallels_mm": 20.0,
            "clampings": [
                [
                    {
                        "label": "s1_left",
                        "edge": "-x",
                        "pad_mm": [15.0, 60.0],
                        "stud_mm": [-25.0, 60.0],
                        "strap": { "width_mm": 32.0, "length_mm": 150.0 }
                    }
                ],
                [
                    {
                        "label": "s2_front",
                        "edge": "-y",
                        "pad_mm": [314.0, 15.0],
                        "stud_mm": [314.0, -25.0],
                        "strap": { "width_mm": 32.0, "length_mm": 150.0 }
                    }
                ]
            ]
        });
        let wh_2pt = adapt_milling_workholding(&setup_large, Some(&placement_2pt), true, 0);
        assert_eq!(wh_2pt.clamps.len(), 2);
        // X-oriented clamp: pad_x = 15 - 312.5 = -297.5 (exact nose!), stud_x = -337.5, heel_x = -377.5
        let c_x = &wh_2pt.clamps[0];
        assert!((c_x.x_max_mm - (-297.5)).abs() < 0.01, "X strap nose must stay at -297.5, got {}", c_x.x_max_mm);
        assert!((c_x.x_min_mm - (-377.5)).abs() < 0.01, "got {}", c_x.x_min_mm);
        assert!((c_x.y_min_mm - (-16.0)).abs() < 0.01 && (c_x.y_max_mm - 16.0).abs() < 0.01);
        assert!((c_x.stud_offset_mm.unwrap_or(0.0) - 40.0).abs() < 0.01);
        // Y-oriented clamp: pad_y = 15 - 60 = -45.0 (exact nose!), stud_y = -85.0, heel_y = -125.0
        let c_y = &wh_2pt.clamps[1];
        assert!((c_y.y_max_mm - (-45.0)).abs() < 0.01, "Y strap nose must stay at -45.0, got {}", c_y.y_max_mm);
        assert!((c_y.y_min_mm - (-125.0)).abs() < 0.01, "got {}", c_y.y_min_mm);
        assert!((c_y.x_min_mm - (-14.5)).abs() < 0.01 && (c_y.x_max_mm - 17.5).abs() < 0.01);
        assert!((c_y.stud_offset_mm.unwrap_or(0.0) - 40.0).abs() < 0.01);
    }

    #[test]
    fn adapt_milling_tooling_avoids_tool_number_and_key_collisions_between_catalogue_and_mounted_tools() {
        let program = json!({
            "operations": [
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "operation_type": "face_mill",
                        "tool": {
                            "catalog_id": "CAT-face-63",
                            "tool_type": "face_mill",
                            "diameter_mm": 63.0,
                            "flutes": 5,
                            "flute_length_mm": 12.0,
                            "reach_mm": 45.0
                        }
                    }]
                },
                {
                    "operation_type": "level_rough",
                    "toolpaths": [{
                        "operation_type": "level_rough",
                        "tool": {
                            "catalog_id": "JOB-face-63",
                            "tool_type": "face_mill",
                            "diameter_mm": 63.0,
                            "flutes": 6,
                            "flute_length_mm": 12.0,
                            "reach_mm": 45.0
                        }
                    }]
                },
                {
                    "operation_type": "pocket",
                    "toolpaths": [{
                        "operation_type": "pocket",
                        "tool": {
                            "catalog_id": "CAT-em-12-dup",
                            "tool_type": "end_mill",
                            "diameter_mm": 12.0,
                            "flutes": 4,
                            "flute_length_mm": 25.0,
                            "reach_mm": 40.0
                        }
                    }]
                },
                {
                    "operation_type": "profile",
                    "toolpaths": [{
                        "operation_type": "profile",
                        "tool": {
                            "catalog_id": "JOB-em-12-dup",
                            "tool_type": "end_mill",
                            "diameter_mm": 12.0,
                            "flutes": 4,
                            "flute_length_mm": 25.0,
                            "reach_mm": 40.0
                        }
                    }]
                }
            ]
        });
        // Owned JOB-face-63 is mounted at T01; both EM12 entries share T02 via a mount collision.
        let state = json!({
            "magazine": {
                "mounts": {
                    "JOB-face-63": { "tool_number": 1, "pocket": 1 },
                    "CAT-em-12-dup": { "tool_number": 2, "pocket": 2 },
                    "JOB-em-12-dup": { "tool_number": 2, "pocket": 2 }
                }
            }
        });
        let (tools, offsets) = adapt_milling_tooling(&program, &state, &json!({})).expect("adapt_milling_tooling");
        assert_eq!(tools.len(), 4);
        let keys: HashSet<&str> = tools.iter().map(|t| t.key.as_str()).collect();
        assert_eq!(keys.len(), 4, "Every ClearNC tool declaration must have a unique key: {tools:?}");
        assert_eq!(offsets.len(), 4);
        let cat_face = tools.iter().find(|t| t.catalog_id == "CAT-face-63").unwrap();
        let job_face = tools.iter().find(|t| t.catalog_id == "JOB-face-63").unwrap();
        assert_eq!(job_face.offset.tool_number, 1);
        assert_ne!(
            cat_face.offset.tool_number, job_face.offset.tool_number,
            "Fallback tool number for catalogue tool must skip mounted T01/T02"
        );
    }
}
