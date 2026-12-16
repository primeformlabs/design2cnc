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
    /// `"vise"`, `"strap_clamps"`, `"soft_jaws"`, or `"fixture"`.
    pub kind: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vise: Option<ClearncViseSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub clamps: Vec<ClearncClampSpec>,
    pub has_clamp_swap: bool,
    pub work_offset: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub g52_shift_mm: Option<[f64; 3]>,
    pub rotation_deg: i64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datum_lines: Vec<String>,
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
    let mut next_fallback_t: usize = 1;

    // Collect every real tool referenced across all operation toolpaths.
    let ops = program
        .get("operations")
        .and_then(Value::as_array)
        .ok_or_else(|| "milling program missing operations[] array".to_string())?;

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
            let flute_len_mm = num_opt(tool.get("flute_length_mm"))
                .or_else(|| num_opt(tool.get("cutting_length_mm")))
                .or_else(|| num_opt(tool.get("cut_length_mm")))
                .filter(|&v| v > 0.0)
                .unwrap_or_else(|| (dia_mm * 2.5).max(12.0));
            let reach_mm = num_opt(tool.get("reach_mm"))
                .or_else(|| num_opt(tool.get("stickout_mm")))
                .or_else(|| num_opt(tool.get("gauge_length_mm")))
                .filter(|&v| v >= flute_len_mm)
                .unwrap_or_else(|| (flute_len_mm * 1.35).max(flute_len_mm + 8.0));
            let snap_tool = snapshot_by_id.get(&catalog_id).copied();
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
            .filter(|&v| v <= dia_mm + 1e-6);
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
            let center_cutting = tool
                .get("center_cutting")
                .and_then(Value::as_bool)
                .or_else(|| snap_tool.and_then(|s| s.get("center_cutting")).and_then(Value::as_bool))
                .unwrap_or_else(|| {
                    !matches!(clearnc_type.as_str(), "face_mill" | "bore_head" | "boring_head")
                });

            let offset = if let Some(m) = mounts_by_asm.get(&catalog_id) {
                m.clone()
            } else {
                let t = next_fallback_t;
                next_fallback_t += 1;
                ClearncToolOffset {
                    tool_number: t,
                    length_offset: t,
                    diameter_offset: t,
                    pocket: Some(t),
                }
            };
            let key = format!(
                "t{:02}_{}",
                offset.tool_number,
                sanitize_ident(&format!("{clearnc_type}_{}", fmt_compact(dia_mm)))
            );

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
                    center_cutting,
                    offset,
                },
            );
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
pub fn adapt_milling_workholding(
    setup_posted: &Value,
    placement_opt: Option<&Value>,
    has_clamp_swap: bool,
    setup_index: usize,
) -> ClearncMillWorkholding {
    let work_offset = setup_posted
        .get("work_offset")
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
        .unwrap_or(0);

    let g52_shift_mm = extract_g52_shift(setup_posted);

    let datum_lines: Vec<String> = setup_posted
        .get("datum_lines")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();

    let is_soft_jaws = setup_posted.get("jaw_pocket").is_some_and(|v| !v.is_null());
    let placement = placement_opt.or_else(|| setup_posted.get("placement"));

    let mut clamps = Vec::new();
    let mut vise = None;
    let mut kind = if is_soft_jaws {
        "soft_jaws".to_string()
    } else {
        "vise".to_string()
    };

    if let Some(p) = placement.and_then(Value::as_object) {
        let method = p
            .get("method")
            .or_else(|| p.get("kind"))
            .and_then(Value::as_str)
            .unwrap_or("");
        if method.contains("clamp") || method.contains("strap") || p.get("clamps").is_some() {
            kind = "strap_clamps".to_string();
            extract_clamps_from_placement(p, &mut clamps);
        } else if method.contains("fixture") {
            kind = "fixture".to_string();
        }

        if kind == "vise" || kind == "soft_jaws" || p.get("vise").is_some() {
            let v = p.get("vise").and_then(Value::as_object);
            let stock = setup_posted.get("stock_size_mm");
            let sx = stock.and_then(|s| num_opt(s.get("x"))).unwrap_or(100.0);
            let sy = stock.and_then(|s| num_opt(s.get("y"))).unwrap_or(80.0);
            let sz = stock.and_then(|s| num_opt(s.get("z"))).unwrap_or(25.0);
            let jaw_width = v
                .and_then(|o| num_opt(o.get("jaw_width_mm")))
                .unwrap_or(150.0);
            let jaw_height = v
                .and_then(|o| num_opt(o.get("jaw_height_mm")))
                .unwrap_or(40.0);
            let grip = num_opt(p.get("grip_mm"))
                .or_else(|| v.and_then(|o| num_opt(o.get("grip_mm"))))
                .unwrap_or_else(|| (sz * 0.25).clamp(3.0, 10.0));
            let parallels = num_opt(p.get("parallels_mm"));
            vise = Some(ClearncViseSpec {
                jaw_width_mm: jaw_width.max(sx * 0.5),
                jaw_height_mm: jaw_height,
                jaw_grip_z_mm: -(sz - grip).max(1.0),
                fixed_jaw_y_mm: sy * 0.5,
                movable_jaw_y_mm: -sy * 0.5,
                parallels_mm: parallels,
                soft_jaws: is_soft_jaws
                    || p.get("soft_jaws").and_then(Value::as_bool).unwrap_or(false),
            });
        }
    }

    ClearncMillWorkholding {
        kind,
        vise,
        clamps,
        has_clamp_swap,
        work_offset,
        g52_shift_mm,
        rotation_deg,
        datum_lines,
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
        .map(|c| c.z_top_mm)
        .fold(0.0_f64, f64::max);
    let clearance_z = (max_clamp_top + 10.0).max(max_z_mm + 5.0).max(15.0);
    let retract_z = (clearance_z + 10.0).max(25.0);
    let machine_vals = state.get("values").or_else(|| state.get("machine"));
    let max_rpm = machine_vals
        .and_then(|v| num_opt(v.get("max_spindle_rpm")).or_else(|| num_opt(v.get("spindle_max_rpm"))))
        .map(|r| r.round() as u32)
        .filter(|&r| r > 0)
        .unwrap_or(10_000);
    let max_feed = machine_vals
        .and_then(|v| num_opt(v.get("max_feed_mm_min")))
        .filter(|&f| f > 0.0)
        .unwrap_or(5000.0);
    let safety_cfg = state.get("safety").and_then(Value::as_object);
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

    let mut specs = Vec::with_capacity(tools_arr.len());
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
        let tip_orientation = match (clearnc_type.as_str(), hand.as_deref(), tip_orientation) {
            ("od_turn", Some("left"), None | Some(3)) => Some(4),
            ("id_bore", Some("left"), None | Some(2)) => Some(1),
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
        specs.push(ClearncLatheToolSpec {
            key,
            assembly_id,
            tool_key,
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

fn extract_clamps_from_placement(
    placement: &serde_json::Map<String, Value>,
    out: &mut Vec<ClearncClampSpec>,
) {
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
            out.push(ClearncClampSpec {
                name,
                x_min_mm: round3(x_min),
                x_max_mm: round3(x_max),
                y_min_mm: round3(y_min),
                y_max_mm: round3(y_max),
                z_top_mm: round3(z_top),
                clamping_stage: stage,
            });
        }
    }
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

fn normalize_lathe_tool_material(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "hss" | "m2" | "hss_m2" => Some("hss".to_string()),
        "hss_oxide" | "black_oxide" => Some("hss_oxide".to_string()),
        "hss_co" | "hssco" | "hss_e" | "hsse" | "cobalt" | "m35" | "m42" => Some("hss_co".to_string()),
        "coated_carbide" | "tialn" | "altin" | "tin" | "cvd" | "pvd" => Some("coated_carbide".to_string()),
        "carbide" | "solid_carbide" | "hm" | "vhm" => Some("carbide".to_string()),
        "indexable" | "indexable_carbide" => Some("indexable".to_string()),
        "cbn" | "pcbn" => Some("cbn".to_string()),
        "ceramic" => Some("ceramic".to_string()),
        "pcd" | "diamond" => Some("pcd".to_string()),
        _ => None,
    }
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
        if lower.contains("cbn") {
            return Some("cbn".to_string());
        }
        if lower.contains("pcd") {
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

fn normalize_lathe_coolant_type(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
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

fn normalize_mill_tool_material(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace(['-', ' '], "_").as_str() {
        "hss" | "m2" | "hss_m2" => Some("hss".to_string()),
        "hss_oxide" => Some("hss_oxide".to_string()),
        "hss_co" | "hssco" | "cobalt" | "m35" | "m42" => Some("hss_co".to_string()),
        "coated_carbide" | "tialn" | "altin" => Some("coated_carbide".to_string()),
        "carbide" | "solid_carbide" => Some("carbide".to_string()),
        "indexable" | "indexable_carbide" => Some("indexable_carbide".to_string()),
        "cbn" => Some("cbn".to_string()),
        "ceramic" => Some("ceramic".to_string()),
        "pcd" => Some("pcd".to_string()),
        _ => None,
    }
}

fn normalize_mill_depth_ref(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().replace('-', "_").as_str() {
        "full_dia" | "full" => Some("full_dia".to_string()),
        "tip" | "point" => Some("tip".to_string()),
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
    map
}

fn map_mill_tool_type(category: &str, op_type: &str, label: &str) -> String {
    let cat = category.to_ascii_lowercase();
    let op = op_type.to_ascii_lowercase();
    let lbl = label.to_ascii_lowercase();
    if cat.contains("thread_mill")
        || cat.contains("threadmill")
        || op.contains("thread_mill")
        || lbl.contains("thread mill")
        || lbl.contains("thread_mill")
    {
        "thread_mill".to_string()
    } else if cat.contains("ball") || lbl.contains("ball") || op.contains("surface_finish") {
        "ball_end_mill".to_string()
    } else if cat.contains("face") {
        "face_mill".to_string()
    } else if cat.contains("spot") || op.contains("spot") {
        "spot_drill".to_string()
    } else if cat.contains("tap") || op.contains("tap") {
        "tap".to_string()
    } else if cat.contains("ream") || op.contains("ream") {
        "reamer".to_string()
    } else if cat.contains("chamfer") || lbl.contains("chamfer") {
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
        "thread_mill" => 3,
        "twist_drill" | "spot_drill" | "ball_end_mill" => 2,
        "reamer" => 6,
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
}
