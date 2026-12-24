//! Pure-Rust 5-Axis Milling (`d2cnc-5axis-cam`) -> ClearNC v0.29.0 (`flavor: mill_5axis`) Translator.
//!
//! Translates a typed [`d2cnc_5axis_cam::Mill5ProgramPlan`] into a validated [`Mill5ClearncPlan`]
//! and renders exact, validator-, simulator-, and certifier-clean ClearNC v1 `flavor: mill_5axis`
//! DSL source:
//! - Stock (`block`, `dovetail_block`, `cylinder`, `tube`), 5-axis workholding (`dovetail_vise`,
//!   `five_axis_vise`, `zero_point_chuck`, `riser`), mandatory `stock_center` + `stock_top` datum
//!   (`CNC-M15`), and clearance-sphere safety (`CNC-5X02`).
//! - Only actually-used tools, contours, and point sets declared at program top level, with
//!   sanitized ASCII ClearNC identifiers and decoupled `pocket` / `h_offset` / `d_offset` maps.
//! - 3+2 indexed `work_plane` blocks matching target machine kinematics (`tilt_a`+`rotate_c` for
//!   `trunnion_ac`, `tilt_b`+`rotate_c` for `trunnion_bc`/`head_table_bc`).
//! - Simultaneous 5-axis `sampled_5axis` blocks with `rtcp: true`, `feed_mode: inverse_time` (or
//!   `mm_min`), and explicit kinematics-matched rotary words (`a`/`c` or `b`/`c`) on every move
//!   (never emitting forbidden rotary axes).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;

use d2cnc_5axis_cam::types::{
    Mill5Contour2D, Mill5DatumSpec, Mill5MachineSpec, Mill5MoveKind, Mill5Op, Mill5Points2D,
    Mill5ProgramPlan, Mill5SafetySpec, Mill5StockSpec, Mill5ToolCribEntry, Mill5ToolKind,
    Mill5WorkPlane, Mill5WorkholdingSpec,
};
use d2cnc_mfg_model::ClearncVertex2D;
use serde::{Deserialize, Serialize};

use crate::clearnc_adapter::ClearncToolOffset;

/// Structured error returned when translating a [`Mill5ProgramPlan`] into ClearNC `mill_5axis`.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("mill_5axis translation error: {0}")]
pub struct ClearncMill5TranslationError(pub String);

/// Translated, validated 5-axis ClearNC program IR ready for deterministic rendering and compilation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5ClearncPlan {
    pub program_name: String,
    pub material: String,
    pub controller: String,
    pub machine: Mill5MachineSpec,
    pub stock: Mill5StockSpec,
    pub workholding: Mill5WorkholdingSpec,
    pub datum: Mill5DatumSpec,
    pub safety: Mill5SafetySpec,
    /// Only tools actually referenced by at least one operation (with sanitized ClearNC IDs).
    pub tools: Vec<Mill5ToolCribEntry>,
    /// ClearNC tool identifier -> ATC magazine pocket number.
    pub tooling_map: BTreeMap<String, usize>,
    /// Decoupled T / H / D offset register mapping per ClearNC tool identifier.
    pub tool_offsets: BTreeMap<String, ClearncToolOffset>,
    /// Only top-level 2D contours actually referenced by 3+2 operations.
    pub contours: Vec<Mill5Contour2D>,
    /// Only top-level 2D point sets actually referenced by drilling operations.
    pub point_sets: Vec<Mill5Points2D>,
    /// Ordered 3+2 indexed work planes with non-empty operations.
    pub work_planes: Vec<Mill5WorkPlane>,
    /// Simultaneous 5-axis RTCP operations (`Mill5Op::Sampled5Axis`).
    pub simultaneous_ops: Vec<Mill5Op>,
    /// Finished part `[min, max]` AABB in Op 1 stock-top-center coordinates (mm).
    pub part_bounds_op1_mm: [[f64; 3]; 2],
    /// Row-major 3x4 affine transform mapping part CAD coordinates -> Op 1 stock-top-center coordinates.
    pub op1_transform: [[f64; 4]; 3],
    /// Propagated CAM and translator warnings.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// Translate a [`Mill5ProgramPlan`] into a clean, self-consistent [`Mill5ClearncPlan`].
///
/// Enforces:
/// - Only referenced tools, contours, and point sets are emitted.
/// - All ClearNC identifiers are sanitized to valid ASCII `[a-z_][a-z0-9_]*` tokens without
///   keyword collisions.
/// - Any `Sampled5Axis` op nested inside a 3+2 `work_plane` is hoisted into `simultaneous_ops`
///   so TWP and RTCP are never simultaneously active.
/// - Datum uses ClearNC `mill_5axis`-compliant `stock_center` + `stock_top`, and safety enforces
///   `CNC-5X02` (`retract_z >= clearance_z`, `clearance_sphere_rad >= 0.60 * stock_rad`).
pub fn translate_mill5_program(
    plan: &Mill5ProgramPlan,
    title: &str,
) -> Result<Mill5ClearncPlan, ClearncMill5TranslationError> {
    let raw_name = if !title.trim().is_empty() {
        title.trim()
    } else if !plan.program_name.trim().is_empty() {
        plan.program_name.trim()
    } else {
        "Part_5Axis"
    };
    let program_name = sanitize_ascii_label(raw_name, "Part_5Axis");
    let material = sanitize_ascii_label(
        if plan.material.trim().is_empty() {
            "6061-T6"
        } else {
            plan.material.trim()
        },
        "6061-T6",
    );
    let controller = if plan.machine.controller.trim().is_empty() {
        "fanuc_5axis".to_string()
    } else {
        plan.machine.controller.trim().to_string()
    };

    let mut warnings = plan.warnings.clone();

    // 1. Separate any simultaneous ops accidentally placed inside a 3+2 work_plane so TWP & RTCP
    //    stay strictly mutually exclusive.
    let mut raw_work_planes: Vec<Mill5WorkPlane> = Vec::with_capacity(plan.work_planes.len());
    let mut raw_sim_ops: Vec<Mill5Op> = Vec::with_capacity(plan.simultaneous_ops.len());

    for wp in &plan.work_planes {
        let mut indexed_ops = Vec::with_capacity(wp.operations.len());
        for op in &wp.operations {
            if matches!(op, Mill5Op::Sampled5Axis { .. }) {
                raw_sim_ops.push(op.clone());
            } else {
                indexed_ops.push(op.clone());
            }
        }
        if !indexed_ops.is_empty() {
            let mut cloned = wp.clone();
            cloned.label = sanitize_ascii_label(&wp.label, "WorkPlane");
            cloned.operations = indexed_ops;
            raw_work_planes.push(cloned);
        }
    }
    for op in &plan.simultaneous_ops {
        raw_sim_ops.push(op.clone());
    }

    let total_ops: usize = raw_work_planes.iter().map(|w| w.operations.len()).sum::<usize>()
        + raw_sim_ops.len();
    if total_ops == 0 {
        return Err(ClearncMill5TranslationError(
            "plan contains zero 3+2 or simultaneous 5-axis operations".to_string(),
        ));
    }

    // 2. Collect actually-referenced tool IDs, contour IDs, and point-set IDs in deterministic order.
    let mut used_tools_set: HashSet<String> = HashSet::new();
    let mut used_contours_set: HashSet<String> = HashSet::new();
    let mut used_points_set: HashSet<String> = HashSet::new();

    for op in raw_work_planes
        .iter()
        .flat_map(|w| w.operations.iter())
        .chain(raw_sim_ops.iter())
    {
        used_tools_set.insert(op.tool_id().to_string());
        match op {
            Mill5Op::FaceMill {
                boundary_contour: Some(c),
                ..
            }
            | Mill5Op::LevelRough {
                boundary_contour: Some(c),
                ..
            } => {
                used_contours_set.insert(c.clone());
            }
            Mill5Op::Pocket {
                contour_id,
                island_contour_ids,
                ..
            } => {
                used_contours_set.insert(contour_id.clone());
                for isl in island_contour_ids {
                    used_contours_set.insert(isl.clone());
                }
            }
            Mill5Op::ProfileOutside { contour_id, .. }
            | Mill5Op::ProfileInside { contour_id, .. }
            | Mill5Op::Slot { contour_id, .. }
            | Mill5Op::EdgeBreak { contour_id, .. } => {
                used_contours_set.insert(contour_id.clone());
            }
            Mill5Op::SpotDrill { points_id, .. } | Mill5Op::Drill { points_id, .. } => {
                used_points_set.insert(points_id.clone());
            }
            Mill5Op::Sampled5Axis { moves, label, .. } => {
                if moves.is_empty() {
                    return Err(ClearncMill5TranslationError(format!(
                        "sampled_5axis op '{label}' has zero moves"
                    )));
                }
            }
            _ => {}
        }
    }

    // 3. Build sanitized unique ID maps for used tools, contours, and point sets.
    let mut used_ident_names: HashSet<String> = HashSet::new();

    let mut tool_id_map: HashMap<String, String> = HashMap::new();
    let mut tools: Vec<Mill5ToolCribEntry> = Vec::new();
    let mut tooling_map: BTreeMap<String, usize> = BTreeMap::new();
    let mut tool_offsets: BTreeMap<String, ClearncToolOffset> = BTreeMap::new();
    // Pre-collect explicitly requested pockets among used tools so unpocketed tools
    // do not steal an explicit pocket from a later tool in the crib.
    let claimed_pockets: HashSet<usize> = plan
        .tools
        .iter()
        .filter(|t| used_tools_set.contains(&t.id))
        .filter_map(|t| t.pocket.map(|p| p as usize).filter(|&p| p > 0))
        .collect();
    let mut used_pockets: HashSet<usize> = HashSet::new();
    let mut used_h_offsets: HashSet<usize> = HashSet::new();
    let mut used_d_offsets: HashSet<usize> = HashSet::new();
    let mut next_pocket = 1usize;

    for raw_tool in &plan.tools {
        if !used_tools_set.contains(&raw_tool.id) {
            continue;
        }
        if tool_id_map.contains_key(&raw_tool.id) {
            continue;
        }
        let clean_id = unique_clearnc_ident(&raw_tool.id, "t", &mut used_ident_names);
        tool_id_map.insert(raw_tool.id.clone(), clean_id.clone());

        let requested_pocket = raw_tool.pocket.map(|p| p as usize).filter(|&p| p > 0);
        let (pocket, pocket_reassigned) = match requested_pocket {
            Some(p) if !used_pockets.contains(&p) => (p, false),
            Some(_) => {
                // Colliding explicit pocket: pick the smallest completely free pocket.
                while used_pockets.contains(&next_pocket) || claimed_pockets.contains(&next_pocket) {
                    next_pocket += 1;
                }
                let p = next_pocket;
                next_pocket += 1;
                (p, true)
            }
            None => {
                while used_pockets.contains(&next_pocket) || claimed_pockets.contains(&next_pocket) {
                    next_pocket += 1;
                }
                let p = next_pocket;
                next_pocket += 1;
                (p, false)
            }
        };
        used_pockets.insert(pocket);

        let h_off = if !pocket_reassigned {
            match raw_tool.h_offset.map(|v| v as usize).filter(|&v| v > 0) {
                Some(v) if !used_h_offsets.contains(&v) => v,
                _ => alloc_free_offset(pocket, &used_h_offsets),
            }
        } else {
            alloc_free_offset(pocket, &used_h_offsets)
        };
        used_h_offsets.insert(h_off);

        let d_off = if !pocket_reassigned {
            match raw_tool.d_offset.map(|v| v as usize).filter(|&v| v > 0) {
                Some(v) if !used_d_offsets.contains(&v) => v,
                _ => alloc_free_offset(pocket, &used_d_offsets),
            }
        } else {
            alloc_free_offset(pocket, &used_d_offsets)
        };
        used_d_offsets.insert(d_off);

        let mut t = raw_tool.clone();
        t.id = clean_id.clone();
        t.pocket = Some(pocket as u32);
        t.h_offset = Some(h_off as u32);
        t.d_offset = Some(d_off as u32);
        if t.reach_mm < t.flute_len_mm {
            t.reach_mm = t.flute_len_mm;
        }
        tools.push(t);
        tooling_map.insert(clean_id.clone(), pocket);
        tool_offsets.insert(
            clean_id,
            ClearncToolOffset {
                tool_number: pocket,
                length_offset: h_off,
                diameter_offset: d_off,
                pocket: Some(pocket),
            },
        );
    }

    for needed_tool in &used_tools_set {
        if !tool_id_map.contains_key(needed_tool) {
            return Err(ClearncMill5TranslationError(format!(
                "operation references undeclared tool '{needed_tool}'"
            )));
        }
    }

    let mut contour_id_map: HashMap<String, String> = HashMap::new();
    let mut contours: Vec<Mill5Contour2D> = Vec::new();
    for raw_c in &plan.contours {
        if !used_contours_set.contains(&raw_c.id) {
            continue;
        }
        if contour_id_map.contains_key(&raw_c.id) {
            continue;
        }
        if raw_c.vertices.len() < 2 {
            return Err(ClearncMill5TranslationError(format!(
                "contour '{}' has fewer than 2 vertices",
                raw_c.id
            )));
        }
        let clean_id = unique_clearnc_ident(&raw_c.id, "c", &mut used_ident_names);
        contour_id_map.insert(raw_c.id.clone(), clean_id.clone());
        contours.push(Mill5Contour2D {
            id: clean_id,
            vertices: raw_c.vertices.clone(),
        });
    }
    for needed_c in &used_contours_set {
        if !contour_id_map.contains_key(needed_c) {
            return Err(ClearncMill5TranslationError(format!(
                "operation references undeclared contour '{needed_c}'"
            )));
        }
    }

    let mut points_id_map: HashMap<String, String> = HashMap::new();
    let mut point_sets: Vec<Mill5Points2D> = Vec::new();
    for raw_p in &plan.point_sets {
        if !used_points_set.contains(&raw_p.id) {
            continue;
        }
        if points_id_map.contains_key(&raw_p.id) {
            continue;
        }
        if raw_p.points.is_empty() {
            return Err(ClearncMill5TranslationError(format!(
                "point set '{}' is empty",
                raw_p.id
            )));
        }
        let clean_id = unique_clearnc_ident(&raw_p.id, "p", &mut used_ident_names);
        points_id_map.insert(raw_p.id.clone(), clean_id.clone());
        point_sets.push(Mill5Points2D {
            id: clean_id,
            points: raw_p.points.clone(),
        });
    }
    for needed_p in &used_points_set {
        if !points_id_map.contains_key(needed_p) {
            return Err(ClearncMill5TranslationError(format!(
                "operation references undeclared point set '{needed_p}'"
            )));
        }
    }

    // 4. Remap tool / contour / points references across all ops.
    let remap_op = |op: &Mill5Op| -> Mill5Op {
        let mut out = op.clone();
        match &mut out {
            Mill5Op::FaceMill {
                tool,
                boundary_contour,
                ..
            }
            | Mill5Op::LevelRough {
                tool,
                boundary_contour,
                ..
            } => {
                *tool = tool_id_map[tool.as_str()].clone();
                if let Some(c) = boundary_contour.as_mut() {
                    *c = contour_id_map[c.as_str()].clone();
                }
            }
            Mill5Op::Pocket {
                tool,
                contour_id,
                island_contour_ids,
                ..
            } => {
                *tool = tool_id_map[tool.as_str()].clone();
                *contour_id = contour_id_map[contour_id.as_str()].clone();
                for isl in island_contour_ids.iter_mut() {
                    *isl = contour_id_map[isl.as_str()].clone();
                }
            }
            Mill5Op::ProfileOutside {
                tool, contour_id, ..
            }
            | Mill5Op::ProfileInside {
                tool, contour_id, ..
            }
            | Mill5Op::Slot {
                tool, contour_id, ..
            }
            | Mill5Op::EdgeBreak {
                tool, contour_id, ..
            } => {
                *tool = tool_id_map[tool.as_str()].clone();
                *contour_id = contour_id_map[contour_id.as_str()].clone();
            }
            Mill5Op::SpotDrill {
                tool, points_id, ..
            }
            | Mill5Op::Drill {
                tool, points_id, ..
            } => {
                *tool = tool_id_map[tool.as_str()].clone();
                *points_id = points_id_map[points_id.as_str()].clone();
            }
            Mill5Op::CircleMill { tool, .. } => {
                *tool = tool_id_map[tool.as_str()].clone();
            }
            Mill5Op::Sampled5Axis {
                tool,
                rtcp,
                label,
                ..
            } => {
                *tool = tool_id_map[tool.as_str()].clone();
                *label = sanitize_ascii_label(label, "Simultaneous 5-Axis");
                if !*rtcp {
                    *rtcp = true;
                }
            }
        }
        out
    };

    let work_planes: Vec<Mill5WorkPlane> = raw_work_planes
        .into_iter()
        .map(|mut wp| {
            wp.operations = wp.operations.iter().map(remap_op).collect();
            wp
        })
        .collect();
    let simultaneous_ops: Vec<Mill5Op> = raw_sim_ops.iter().map(remap_op).collect();

    // 5. Normalize datum (`CNC-M15` forbids edge XY datums on `mill_5axis`) and safety (`CNC-5X02`).
    let mut datum = plan.datum.clone();
    if datum.work_offset.trim().is_empty() {
        datum.work_offset = "G54".to_string();
    }
    if !matches!(datum.x_zero.as_str(), "stock_center" | "center") {
        warnings.push(format!(
            "mill_5axis datum x_zero '{}' normalized to 'stock_center' per CNC-M15",
            datum.x_zero
        ));
        datum.x_zero = "stock_center".to_string();
    }
    if !matches!(datum.y_zero.as_str(), "stock_center" | "center") {
        warnings.push(format!(
            "mill_5axis datum y_zero '{}' normalized to 'stock_center' per CNC-M15",
            datum.y_zero
        ));
        datum.y_zero = "stock_center".to_string();
    }
    if !matches!(
        datum.z_zero.as_str(),
        "stock_top" | "top_of_part" | "finished_top_face"
    ) {
        datum.z_zero = "stock_top".to_string();
    }

    let mut safety = plan.safety.clone();
    if !safety.clearance_z_mm.is_finite() || safety.clearance_z_mm <= 0.0 {
        safety.clearance_z_mm = 2.0;
    }
    if !safety.retract_z_mm.is_finite() || safety.retract_z_mm < safety.clearance_z_mm.max(10.0) {
        safety.retract_z_mm = safety.clearance_z_mm.max(30.0);
    }
    let min_sphere = (0.60 * plan.stock.bounding_radius_mm()).max(60.0);
    if !safety.clearance_sphere_rad_mm.is_finite() || safety.clearance_sphere_rad_mm < min_sphere {
        safety.clearance_sphere_rad_mm = (min_sphere / 5.0).ceil() * 5.0;
    }
    if !matches!(safety.cut_direction.as_str(), "climb" | "conventional") {
        safety.cut_direction = "climb".to_string();
    }

    // 6. Validate/normalize stock dimensions against `CNC-5X04`.
    let stock = normalize_stock(&plan.stock)?;

    Ok(Mill5ClearncPlan {
        program_name,
        material,
        controller,
        machine: plan.machine.clone(),
        stock,
        workholding: plan.workholding.clone(),
        datum,
        safety,
        tools,
        tooling_map,
        tool_offsets,
        contours,
        point_sets,
        work_planes,
        simultaneous_ops,
        part_bounds_op1_mm: plan.part_bounds_op1_mm,
        op1_transform: plan.op1_transform,
        warnings,
    })
}

/// Render a translated [`Mill5ClearncPlan`] into exact, validator- & certifier-clean ClearNC v1
/// `flavor: mill_5axis` `.cnc` source text.
pub fn render_mill5_clearnc(plan: &Mill5ClearncPlan) -> String {
    let mut out = String::with_capacity(4096);
    let uses_b = plan.machine.kinematics.uses_b_axis();

    let tool_dia_by_id: HashMap<&str, f64> = plan
        .tools
        .iter()
        .map(|t| (t.id.as_str(), t.diameter_mm.max(0.5)))
        .collect();

    out.push_str("clearnc v1\n\n");

    // 1. program block
    let _ = writeln!(out, "program \"{}\" {{", escape_str(&plan.program_name));
    out.push_str("  flavor:   mill_5axis\n");
    out.push_str("  units:    metric\n");
    let _ = writeln!(out, "  material: \"{}\"", escape_str(&plan.material));
    out.push_str("  author:   auto_cam\n");
    out.push_str("}\n\n");

    // 2. machine block
    let a_lim = sanitize_angle_range(plan.machine.a_limits_deg, if uses_b { [-15.0, 15.0] } else { [-120.0, 120.0] });
    let b_lim = sanitize_angle_range(plan.machine.b_limits_deg, if uses_b { [-110.0, 110.0] } else { [-30.0, 30.0] });
    let c_lim = sanitize_angle_range(plan.machine.c_limits_deg, [-360.0, 360.0]);

    out.push_str("machine {\n");
    let _ = writeln!(
        out,
        "  kinematics:           {}",
        plan.machine.kinematics.as_clearnc_str()
    );
    let _ = writeln!(
        out,
        "  a_limits:             {}deg..{}deg",
        fmt_f(a_lim[0]),
        fmt_f(a_lim[1])
    );
    let _ = writeln!(
        out,
        "  b_limits:             {}deg..{}deg",
        fmt_f(b_lim[0]),
        fmt_f(b_lim[1])
    );
    let _ = writeln!(
        out,
        "  c_limits:             {}deg..{}deg",
        fmt_f(c_lim[0]),
        fmt_f(c_lim[1])
    );
    let _ = writeln!(
        out,
        "  clearance_sphere_rad: {}mm",
        fmt_f(plan.safety.clearance_sphere_rad_mm)
    );
    if plan.machine.spindle_power_kw.is_finite() && plan.machine.spindle_power_kw > 0.0 {
        let _ = writeln!(
            out,
            "  spindle_power_kw:     {}",
            fmt_f(plan.machine.spindle_power_kw)
        );
    }
    if let Some(brpm) = plan.machine.base_rpm.filter(|v| v.is_finite() && *v > 0.0) {
        let _ = writeln!(out, "  base_rpm:             {}", fmt_f(brpm));
    }
    if let Some(tq) = plan.machine.max_torque_nm.filter(|v| v.is_finite() && *v > 0.0) {
        let _ = writeln!(out, "  max_torque_nm:        {}", fmt_f(tq));
    }
    if let Some(td) = plan.machine.trunnion_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
        let _ = writeln!(out, "  trunnion_dia:         {}mm", fmt_f(td));
    }
    out.push_str("}\n\n");

    // 3. stock block
    out.push_str("stock {\n");
    match &plan.stock {
        Mill5StockSpec::Block { size_mm } => {
            out.push_str("  form: block\n");
            let _ = writeln!(
                out,
                "  size: ({}mm, {}mm, {}mm)",
                fmt_f(size_mm[0]),
                fmt_f(size_mm[1]),
                fmt_f(size_mm[2])
            );
        }
        Mill5StockSpec::DovetailBlock {
            size_mm,
            dovetail_height_mm,
            dovetail_angle_deg,
        } => {
            out.push_str("  form:            dovetail_block\n");
            let _ = writeln!(
                out,
                "  size:            ({}mm, {}mm, {}mm)",
                fmt_f(size_mm[0]),
                fmt_f(size_mm[1]),
                fmt_f(size_mm[2])
            );
            let _ = writeln!(out, "  dovetail_height: {}mm", fmt_f(*dovetail_height_mm));
            let _ = writeln!(out, "  dovetail_angle:  {}deg", fmt_f(*dovetail_angle_deg));
        }
        Mill5StockSpec::Cylinder {
            dia_mm,
            height_mm,
            axis,
        } => {
            out.push_str("  form:   cylinder\n");
            let _ = writeln!(out, "  dia:    {}mm", fmt_f(*dia_mm));
            let _ = writeln!(out, "  height: {}mm", fmt_f(*height_mm));
            let ax = if axis.trim().is_empty() { "z" } else { axis.trim() };
            let _ = writeln!(out, "  axis:   {ax}");
        }
        Mill5StockSpec::Tube {
            od_mm,
            id_mm,
            length_mm,
            axis,
        } => {
            out.push_str("  form:   tube\n");
            let _ = writeln!(out, "  od:     {}mm", fmt_f(*od_mm));
            let _ = writeln!(out, "  id:     {}mm", fmt_f(*id_mm));
            let _ = writeln!(out, "  length: {}mm", fmt_f(*length_mm));
            let ax = if axis.trim().is_empty() { "z" } else { axis.trim() };
            let _ = writeln!(out, "  axis:   {ax}");
        }
    }
    out.push_str("}\n\n");

    // 4. tools block (only used tools)
    out.push_str("tools {\n");
    for tool in &plan.tools {
        let mut fields: Vec<String> = Vec::new();
        fields.push(format!("type: {}", tool.kind.as_clearnc_str()));
        fields.push(format!("dia: {}mm", fmt_f(tool.diameter_mm)));
        if tool.flutes > 0 && !matches!(tool.kind, Mill5ToolKind::RigidTap | Mill5ToolKind::BoreHead) {
            fields.push(format!("flutes: {}", tool.flutes));
        }
        if tool.flute_len_mm.is_finite() && tool.flute_len_mm > 0.0 {
            fields.push(format!("flute_len: {}mm", fmt_f(tool.flute_len_mm)));
        }
        let reach = tool.reach_mm.max(tool.flute_len_mm);
        if reach.is_finite() && reach > 0.0 {
            fields.push(format!("reach: {}mm", fmt_f(reach)));
        }
        if let Some(sd) = tool.shank_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
            fields.push(format!("shank_dia: {}mm", fmt_f(sd)));
        }
        if let Some(nd) = tool
            .neck_dia_mm
            .filter(|v| v.is_finite() && *v > 0.0 && *v < tool.diameter_mm - 1e-3)
        {
            fields.push(format!("neck_dia: {}mm", fmt_f(nd)));
        }
        if let Some(hd) = tool.holder_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
            fields.push(format!("holder_dia: {}mm", fmt_f(hd)));
        }
        if let Some(hl) = tool.holder_len_mm.filter(|v| v.is_finite() && *v > 0.0) {
            fields.push(format!("holder_len: {}mm", fmt_f(hl)));
        }
        if let Some(gl) = tool.gauge_len_mm.filter(|v| v.is_finite() && *v > 0.0) {
            fields.push(format!("gauge_len: {}mm", fmt_f(gl)));
        }
        if let Some(cr) = tool.corner_rad_mm.filter(|v| v.is_finite() && *v > 0.0) {
            if matches!(
                tool.kind,
                Mill5ToolKind::BullNoseEndMill | Mill5ToolKind::FaceMill
            ) {
                fields.push(format!("corner_rad: {}mm", fmt_f(cr)));
            }
        }
        if let Some(ang) = tool.angle_deg.filter(|v| v.is_finite() && *v > 0.0) {
            if matches!(
                tool.kind,
                Mill5ToolKind::ChamferMill
                    | Mill5ToolKind::SpotDrill
                    | Mill5ToolKind::CenterDrill
                    | Mill5ToolKind::TwistDrill
            ) {
                fields.push(format!("angle: {}deg", fmt_f(ang)));
            }
        }
        if matches!(
            tool.kind,
            Mill5ToolKind::FlatEndMill
                | Mill5ToolKind::BullNoseEndMill
                | Mill5ToolKind::BallEndMill
        ) {
            fields.push(format!("center_cutting: {}", tool.center_cutting));
        }
        if let Some(md) = tool.max_depth_mm.filter(|v| v.is_finite() && *v > 0.0) {
            fields.push(format!("max_depth: {}mm", fmt_f(md)));
        }
        if let Some(mat) = normalize_tool_material(&tool.material) {
            fields.push(format!("material: {mat}"));
        }
        if let Some(ct) = normalize_tool_coolant_type(&tool.coolant_type) {
            fields.push(format!("coolant_type: {ct}"));
        }
        if let Some(pk) = tool.pocket.filter(|&p| p > 0) {
            fields.push(format!("pocket: {pk}"));
        }
        if let Some(h) = tool.h_offset.filter(|&v| v > 0) {
            fields.push(format!("h_offset: {h}"));
        }
        if let Some(d) = tool.d_offset.filter(|&v| v > 0) {
            fields.push(format!("d_offset: {d}"));
        }
        let _ = writeln!(out, "  tool {} {{ {} }}", tool.id, fields.join(", "));
    }
    out.push_str("}\n");

    // 5. Top-level contours
    for contour in &plan.contours {
        let _ = writeln!(out, "\ncontour {} {{", contour.id);
        render_contour_body(&mut out, &contour.vertices);
        out.push_str("}\n");
    }

    // 6. Top-level point sets
    for pts in &plan.point_sets {
        let _ = writeln!(out, "\npoints {} {{", pts.id);
        let formatted: Vec<String> = pts
            .points
            .iter()
            .map(|p| format!("({}mm, {}mm)", fmt_f(p[0]), fmt_f(p[1])))
            .collect();
        let _ = writeln!(out, "  {}", formatted.join(", "));
        out.push_str("}\n");
    }

    // 7. Op 1 setup block
    let _ = writeln!(
        out,
        "\nsetup \"Op 1 - {}\" (axis: +Z) {{",
        escape_str(&plan.program_name)
    );
    out.push_str("  workholding {\n");
    let _ = writeln!(
        out,
        "    type:         {}",
        plan.workholding.kind.as_clearnc_str()
    );
    let _ = writeln!(out, "    grip_z:       {}mm", fmt_f(plan.workholding.grip_z_mm));
    let _ = writeln!(
        out,
        "    vise_top_z:   {}mm",
        fmt_f(plan.workholding.vise_top_z_mm)
    );
    if plan.workholding.riser_height_mm.is_finite() && plan.workholding.riser_height_mm > 0.0 {
        let _ = writeln!(
            out,
            "    riser_height: {}mm",
            fmt_f(plan.workholding.riser_height_mm)
        );
    }
    out.push_str("  }\n");

    out.push_str("  datum {\n");
    let _ = writeln!(
        out,
        "    work_offset: \"{}\"",
        escape_str(&plan.datum.work_offset)
    );
    let _ = writeln!(out, "    x_zero:      {}", plan.datum.x_zero);
    let _ = writeln!(out, "    y_zero:      {}", plan.datum.y_zero);
    let _ = writeln!(out, "    z_zero:      {}", plan.datum.z_zero);
    out.push_str("  }\n");

    out.push_str("  safety {\n");
    let _ = writeln!(
        out,
        "    retract_z:            {}mm",
        fmt_f(plan.safety.retract_z_mm)
    );
    let _ = writeln!(
        out,
        "    clearance_z:          {}mm",
        fmt_f(plan.safety.clearance_z_mm)
    );
    let _ = writeln!(
        out,
        "    clearance_sphere_rad: {}mm",
        fmt_f(plan.safety.clearance_sphere_rad_mm)
    );
    let _ = writeln!(
        out,
        "    cut_direction:        {}",
        plan.safety.cut_direction
    );
    out.push_str("  }\n");

    // 8. 3+2 Indexed work planes
    let mut step_num = 1usize;
    for wp in &plan.work_planes {
        if wp.operations.is_empty() {
            continue;
        }
        let is_identity_top = wp.is_top_plane
            && wp.tilt_a_deg.abs() <= 1e-3
            && wp.tilt_b_deg.abs() <= 1e-3
            && wp.rotate_c_deg.abs() <= 1e-3
            && wp.origin_mm[0].abs() <= 1e-3
            && wp.origin_mm[1].abs() <= 1e-3
            && wp.origin_mm[2].abs() <= 1e-3;

        let step_label = sanitize_ascii_label(&wp.label, &format!("WorkPlane_{step_num}"));
        let _ = writeln!(out, "\n  step \"S{step_num} - {}\" {{", escape_str(&step_label));
        step_num += 1;

        if is_identity_top {
            for op in &wp.operations {
                render_mill5_op(&mut out, op, 4, uses_b, &tool_dia_by_id);
            }
        } else {
            let mut wp_args: Vec<String> = Vec::with_capacity(4);
            if uses_b {
                if wp.tilt_a_deg.abs() > 1e-3 {
                    wp_args.push(format!("tilt_a: {}deg", fmt_f(wp.tilt_a_deg)));
                }
                wp_args.push(format!("tilt_b: {}deg", fmt_f(wp.tilt_b_deg)));
            } else {
                wp_args.push(format!("tilt_a: {}deg", fmt_f(wp.tilt_a_deg)));
                if wp.tilt_b_deg.abs() > 1e-3 {
                    wp_args.push(format!("tilt_b: {}deg", fmt_f(wp.tilt_b_deg)));
                }
            }
            wp_args.push(format!("rotate_c: {}deg", fmt_f(wp.rotate_c_deg)));
            wp_args.push(format!(
                "origin: ({}mm, {}mm, {}mm)",
                fmt_f(wp.origin_mm[0]),
                fmt_f(wp.origin_mm[1]),
                fmt_f(wp.origin_mm[2])
            ));
            let _ = writeln!(
                out,
                "    work_plane \"{}\" ({}) {{",
                escape_str(&step_label),
                wp_args.join(", ")
            );
            for op in &wp.operations {
                render_mill5_op(&mut out, op, 6, uses_b, &tool_dia_by_id);
            }
            out.push_str("    }\n");
        }
        out.push_str("  }\n");
    }

    // 9. Simultaneous 5-axis RTCP ops
    for op in &plan.simultaneous_ops {
        let op_label = match op {
            Mill5Op::Sampled5Axis { label, .. } => {
                sanitize_ascii_label(label, &format!("Simultaneous_5Axis_{step_num}"))
            }
            _ => format!("Simultaneous_5Axis_{step_num}"),
        };
        let _ = writeln!(out, "\n  step \"S{step_num} - {}\" {{", escape_str(&op_label));
        step_num += 1;
        render_mill5_op(&mut out, op, 4, uses_b, &tool_dia_by_id);
        out.push_str("  }\n");
    }

    out.push_str("}\n");
    out
}

fn render_contour_body(out: &mut String, verts: &[ClearncVertex2D]) {
    // Detect exact 2-vertex full circle (two semicircles with |bulge| ~ 1.0).
    if verts.len() == 2 {
        let b0 = verts[0].bulge.unwrap_or(0.0);
        let b1 = verts[1].bulge.unwrap_or(0.0);
        if (b0.abs() - 1.0).abs() <= 1e-3 && (b1.abs() - 1.0).abs() <= 1e-3 {
            let cx = 0.5 * (verts[0].x + verts[1].x);
            let cy = 0.5 * (verts[0].y + verts[1].y);
            let dia = (verts[1].x - verts[0].x).hypot(verts[1].y - verts[0].y);
            if dia > 1e-3 {
                let _ = writeln!(
                    out,
                    "  circle center: ({}mm, {}mm), dia: {}mm",
                    fmt_f(cx),
                    fmt_f(cy),
                    fmt_f(dia)
                );
                return;
            }
        }
    }

    let pts: Vec<String> = verts
        .iter()
        .map(|v| match v.bulge {
            Some(b) if b.is_finite() && b.abs() > 1e-6 => {
                format!(
                    "({}mm, {}mm, {})",
                    fmt_f(v.x),
                    fmt_f(v.y),
                    fmt_bulge(b)
                )
            }
            _ => format!("({}mm, {}mm)", fmt_f(v.x), fmt_f(v.y)),
        })
        .collect();
    let _ = writeln!(out, "  polygon points: [{}]", pts.join(", "));
}

fn render_mill5_op(
    out: &mut String,
    op: &Mill5Op,
    indent: usize,
    uses_b: bool,
    tool_dia_by_id: &HashMap<&str, f64>,
) {
    let pad = " ".repeat(indent);
    let pad2 = " ".repeat(indent + 2);
    let pad3 = " ".repeat(indent + 4);

    match op {
        Mill5Op::FaceMill {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            z_bottom,
            step_down_mm,
            step_over_mm,
            boundary_contour,
            coolant,
        } => {
            let dia = tool_dia_by_id.get(tool.as_str()).copied().unwrap_or(50.0);
            let so_pct = ((step_over_mm / dia) * 100.0).clamp(15.0, 90.0);
            let _ = writeln!(out, "{pad}face_mill {{");
            let _ = writeln!(out, "{pad2}tool:      {tool}");
            if let Some(bnd) = boundary_contour {
                let _ = writeln!(out, "{pad2}boundary:  {bnd}");
            }
            let _ = writeln!(out, "{pad2}from_z:    {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}to_z:      {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down: {}mm", fmt_f(step_down_mm.max(0.1)));
            let _ = writeln!(out, "{pad2}step_over: {}%", fmt_f(so_pct));
            let _ = writeln!(out, "{pad2}speed:     {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:      {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:   {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::LevelRough {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            z_bottom,
            step_down_mm,
            step_over_mm,
            stock_to_leave_mm,
            boundary_contour,
            coolant,
            ..
        } => {
            let dia = tool_dia_by_id.get(tool.as_str()).copied().unwrap_or(10.0);
            let so_pct = ((step_over_mm / dia) * 100.0).clamp(5.0, 80.0);
            let _ = writeln!(out, "{pad}level_rough {{");
            let _ = writeln!(out, "{pad2}tool:        {tool}");
            if let Some(bnd) = boundary_contour {
                let _ = writeln!(out, "{pad2}boundary:    {bnd}");
            }
            let _ = writeln!(out, "{pad2}z_top:       {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}z_bottom:    {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down:   {}mm", fmt_f(step_down_mm.max(0.1)));
            let _ = writeln!(out, "{pad2}step_over:   {}%", fmt_f(so_pct));
            if *stock_to_leave_mm > 1e-4 {
                let _ = writeln!(
                    out,
                    "{pad2}leave_stock: {}mm",
                    fmt_f(*stock_to_leave_mm)
                );
            }
            let _ = writeln!(out, "{pad2}entry:       helix");
            let _ = writeln!(out, "{pad2}speed:       {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:        {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:     {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::Pocket {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            z_bottom,
            step_down_mm,
            step_over_mm,
            contour_id,
            island_contour_ids,
            finish_allowance_mm,
            entry,
            coolant,
            ..
        } => {
            let dia = tool_dia_by_id.get(tool.as_str()).copied().unwrap_or(10.0);
            let so_pct = ((step_over_mm / dia) * 100.0).clamp(5.0, 80.0);
            let _ = writeln!(out, "{pad}pocket {{");
            let _ = writeln!(out, "{pad2}tool:       {tool}");
            let _ = writeln!(out, "{pad2}boundary:   {contour_id}");
            if !island_contour_ids.is_empty() {
                let _ = writeln!(out, "{pad2}islands:    [{}]", island_contour_ids.join(", "));
            }
            let _ = writeln!(out, "{pad2}z_top:      {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}z_bottom:   {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down:  {}mm", fmt_f(step_down_mm.max(0.1)));
            let _ = writeln!(out, "{pad2}step_over:  {}%", fmt_f(so_pct));
            if *finish_allowance_mm > 1e-4 {
                let _ = writeln!(
                    out,
                    "{pad2}leave_wall: {}mm",
                    fmt_f(*finish_allowance_mm)
                );
            }
            let _ = writeln!(out, "{pad2}entry:      {}", normalize_entry(entry));
            let _ = writeln!(out, "{pad2}speed:      {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:       {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:    {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::ProfileOutside {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            z_bottom,
            step_down_mm,
            contour_id,
            finish_allowance_mm,
            coolant,
            ..
        } => {
            let _ = writeln!(out, "{pad}profile_outside {{");
            let _ = writeln!(out, "{pad2}tool:       {tool}");
            let _ = writeln!(out, "{pad2}contour:    {contour_id}");
            let _ = writeln!(out, "{pad2}z_top:      {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}z_bottom:   {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down:  {}mm", fmt_f(step_down_mm.max(0.1)));
            if *finish_allowance_mm > 1e-4 {
                let _ = writeln!(
                    out,
                    "{pad2}leave_wall: {}mm",
                    fmt_f(*finish_allowance_mm)
                );
            }
            let _ = writeln!(out, "{pad2}speed:      {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:       {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:    {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::ProfileInside {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            z_bottom,
            step_down_mm,
            contour_id,
            finish_allowance_mm,
            coolant,
            ..
        } => {
            let _ = writeln!(out, "{pad}profile_inside {{");
            let _ = writeln!(out, "{pad2}tool:       {tool}");
            let _ = writeln!(out, "{pad2}contour:    {contour_id}");
            let _ = writeln!(out, "{pad2}z_top:      {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}z_bottom:   {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down:  {}mm", fmt_f(step_down_mm.max(0.1)));
            if *finish_allowance_mm > 1e-4 {
                let _ = writeln!(
                    out,
                    "{pad2}leave_wall: {}mm",
                    fmt_f(*finish_allowance_mm)
                );
            }
            let _ = writeln!(out, "{pad2}speed:      {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:       {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:    {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::Slot {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            z_bottom,
            step_down_mm,
            contour_id,
            width_mm,
            coolant,
            ..
        } => {
            let _ = writeln!(out, "{pad}slot {{");
            let _ = writeln!(out, "{pad2}tool:      {tool}");
            let _ = writeln!(out, "{pad2}contour:   {contour_id}");
            if width_mm.is_finite() && *width_mm > 0.0 {
                let _ = writeln!(out, "{pad2}width:     {}mm", fmt_f(*width_mm));
            }
            let _ = writeln!(out, "{pad2}z_top:     {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}z_bottom:  {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down: {}mm", fmt_f(step_down_mm.max(0.1)));
            let _ = writeln!(out, "{pad2}speed:     {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:      {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:   {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::SpotDrill {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            depth_mm,
            points_id,
            coolant,
            ..
        } => {
            let _ = writeln!(out, "{pad}spot_drill {{");
            let _ = writeln!(out, "{pad2}tool:    {tool}");
            let _ = writeln!(out, "{pad2}at:      {points_id}");
            let _ = writeln!(out, "{pad2}z_top:   {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}depth:   {}mm", fmt_f(depth_mm.max(0.2)));
            let _ = writeln!(out, "{pad2}speed:   {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:    {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant: {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::Drill {
            tool,
            rpm,
            feed_mm_min,
            z_top,
            depth_mm,
            peck_mm,
            points_id,
            coolant,
            ..
        } => {
            let _ = writeln!(out, "{pad}drill {{");
            let _ = writeln!(out, "{pad2}tool:    {tool}");
            let _ = writeln!(out, "{pad2}at:      {points_id}");
            let _ = writeln!(out, "{pad2}z_top:   {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}depth:   {}mm", fmt_f(depth_mm.max(0.5)));
            if let Some(pk) = peck_mm.filter(|v| v.is_finite() && *v > 0.0) {
                let _ = writeln!(out, "{pad2}peck:    {}mm", fmt_f(pk));
            }
            let _ = writeln!(out, "{pad2}speed:   {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:    {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant: {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::CircleMill {
            tool,
            rpm,
            feed_mm_min,
            center,
            diameter_mm,
            z_top,
            z_bottom,
            step_down_mm,
            coolant,
            ..
        } => {
            let _ = writeln!(out, "{pad}circle_mill {{");
            let _ = writeln!(out, "{pad2}tool:      {tool}");
            let _ = writeln!(
                out,
                "{pad2}at:        [({}mm, {}mm)]",
                fmt_f(center[0]),
                fmt_f(center[1])
            );
            let _ = writeln!(out, "{pad2}dia:       {}mm", fmt_f(diameter_mm.max(1.0)));
            let _ = writeln!(out, "{pad2}z_top:     {}mm", fmt_f(*z_top));
            let _ = writeln!(out, "{pad2}z_bottom:  {}mm", fmt_f(*z_bottom));
            let _ = writeln!(out, "{pad2}step_down: {}mm", fmt_f(step_down_mm.max(0.1)));
            let _ = writeln!(out, "{pad2}speed:     {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:      {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:   {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::EdgeBreak {
            tool,
            rpm,
            feed_mm_min,
            z_face,
            size_mm,
            side,
            contour_id,
            coolant,
        } => {
            let clean_side = if side.eq_ignore_ascii_case("inside") {
                "inside"
            } else {
                "outside"
            };
            let _ = writeln!(out, "{pad}edge_break {{");
            let _ = writeln!(out, "{pad2}tool:    {tool}");
            let _ = writeln!(out, "{pad2}contour: {contour_id}");
            let _ = writeln!(out, "{pad2}side:    {clean_side}");
            let _ = writeln!(out, "{pad2}z_face:  {}mm", fmt_f(*z_face));
            let _ = writeln!(out, "{pad2}size:    {}mm", fmt_f(size_mm.max(0.1)));
            let _ = writeln!(out, "{pad2}speed:   {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:    {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant: {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad}}}");
        }
        Mill5Op::Sampled5Axis {
            tool,
            feed_mode,
            rpm,
            feed_mm_min,
            coolant,
            moves,
            ..
        } => {
            let fm = if feed_mode.eq_ignore_ascii_case("mm_min") {
                "mm_min"
            } else {
                "inverse_time"
            };
            let _ = writeln!(out, "{pad}sampled_5axis {{");
            let _ = writeln!(out, "{pad2}tool:      {tool}");
            let _ = writeln!(out, "{pad2}rtcp:      true");
            let _ = writeln!(out, "{pad2}feed_mode: {fm}");
            let _ = writeln!(out, "{pad2}speed:     {} rpm", (*rpm).max(100));
            let _ = writeln!(out, "{pad2}feed:      {} mm/min", fmt_f(feed_mm_min.max(10.0)));
            let _ = writeln!(out, "{pad2}coolant:   {}", normalize_op_coolant(coolant));
            let _ = writeln!(out, "{pad2}moves: [");
            for (idx, mv) in moves.iter().enumerate() {
                let kind_kw = match mv.kind {
                    Mill5MoveKind::Rapid => "rapid",
                    Mill5MoveKind::Line => "line",
                };
                let mut args = vec![
                    format!("x: {}mm", fmt_f(mv.x)),
                    format!("y: {}mm", fmt_f(mv.y)),
                    format!("z: {}mm", fmt_f(mv.z)),
                ];
                // Strictly match machine kinematics so `certify.rs` never sees a forbidden rotary axis.
                if uses_b {
                    let b = mv.b_deg.unwrap_or(0.0);
                    let c = mv.c_deg.unwrap_or(0.0);
                    args.push(format!("b: {}deg", fmt_f(b)));
                    args.push(format!("c: {}deg", fmt_f(c)));
                } else {
                    let a = mv.a_deg.unwrap_or(0.0);
                    let c = mv.c_deg.unwrap_or(0.0);
                    args.push(format!("a: {}deg", fmt_f(a)));
                    args.push(format!("c: {}deg", fmt_f(c)));
                }
                if mv.kind == Mill5MoveKind::Line {
                    if let Some(f) = mv.feed_mm_min.filter(|v| v.is_finite() && *v > 0.0) {
                        args.push(format!("feed: {} mm/min", fmt_f(f)));
                    }
                }
                let comma = if idx + 1 < moves.len() { "," } else { "" };
                let _ = writeln!(out, "{pad3}{kind_kw}({}){comma}", args.join(", "));
            }
            let _ = writeln!(out, "{pad2}]");
            let _ = writeln!(out, "{pad}}}");
        }
    }
}

fn normalize_stock(stock: &Mill5StockSpec) -> Result<Mill5StockSpec, ClearncMill5TranslationError> {
    match stock {
        Mill5StockSpec::Block { size_mm } => {
            if size_mm.iter().any(|v| !v.is_finite() || *v <= 0.0) {
                return Err(ClearncMill5TranslationError(format!(
                    "invalid block stock size: {size_mm:?}"
                )));
            }
            Ok(stock.clone())
        }
        Mill5StockSpec::DovetailBlock {
            size_mm,
            dovetail_height_mm,
            dovetail_angle_deg,
        } => {
            if size_mm.iter().any(|v| !v.is_finite() || *v <= 0.0) {
                return Err(ClearncMill5TranslationError(format!(
                    "invalid dovetail_block stock size: {size_mm:?}"
                )));
            }
            let h = dovetail_height_mm.clamp(2.0, (size_mm[2] - 1.0).max(2.0));
            let ang = dovetail_angle_deg.clamp(15.0, 85.0);
            if h >= size_mm[2] {
                return Ok(Mill5StockSpec::Block { size_mm: *size_mm });
            }
            Ok(Mill5StockSpec::DovetailBlock {
                size_mm: *size_mm,
                dovetail_height_mm: h,
                dovetail_angle_deg: ang,
            })
        }
        Mill5StockSpec::Cylinder {
            dia_mm,
            height_mm,
            axis,
        } => {
            if !dia_mm.is_finite() || *dia_mm <= 0.0 || !height_mm.is_finite() || *height_mm <= 0.0
            {
                return Err(ClearncMill5TranslationError(format!(
                    "invalid cylinder stock dia={dia_mm} height={height_mm}"
                )));
            }
            Ok(Mill5StockSpec::Cylinder {
                dia_mm: *dia_mm,
                height_mm: *height_mm,
                axis: if axis.trim().is_empty() {
                    "z".to_string()
                } else {
                    axis.trim().to_ascii_lowercase()
                },
            })
        }
        Mill5StockSpec::Tube {
            od_mm,
            id_mm,
            length_mm,
            axis,
        } => {
            if !od_mm.is_finite() || *od_mm <= 0.0 || !length_mm.is_finite() || *length_mm <= 0.0 {
                return Err(ClearncMill5TranslationError(format!(
                    "invalid tube stock od={od_mm} length={length_mm}"
                )));
            }
            let id = if !id_mm.is_finite() || *id_mm < 0.0 {
                0.0
            } else {
                id_mm.min((*od_mm - 1.0).max(0.0))
            };
            Ok(Mill5StockSpec::Tube {
                od_mm: *od_mm,
                id_mm: id,
                length_mm: *length_mm,
                axis: if axis.trim().is_empty() {
                    "z".to_string()
                } else {
                    axis.trim().to_ascii_lowercase()
                },
            })
        }
    }
}

fn sanitize_angle_range(lim: [f64; 2], fallback: [f64; 2]) -> [f64; 2] {
    if lim[0].is_finite() && lim[1].is_finite() && lim[0] < lim[1] - 1e-3 {
        lim
    } else {
        fallback
    }
}

fn sanitize_ascii_label(raw: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        match ch {
            '°' => out.push_str("deg"),
            '—' | '–' => out.push('-'),
            '"' => out.push('\''),
            '\r' | '\n' | '\t' => out.push(' '),
            c if c.is_ascii() && !c.is_ascii_control() => out.push(c),
            _ => {}
        }
    }
    let trimmed = out.trim();
    if trimmed.is_empty() {
        fallback.to_string()
    } else {
        trimmed.to_string()
    }
}

fn escape_str(s: &str) -> String {
    s.replace('\\', "/").replace('"', "'")
}

fn unique_clearnc_ident(raw: &str, prefix: &str, used: &mut HashSet<String>) -> String {
    let mut base = String::with_capacity(raw.len() + 2);
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            base.push(ch.to_ascii_lowercase());
        } else if !base.ends_with('_') {
            base.push('_');
        }
    }
    let trimmed = base.trim_matches('_').to_string();
    let cand = if trimmed.is_empty() {
        format!("{prefix}_1")
    } else if trimmed.as_bytes()[0].is_ascii_digit() || is_clearnc_keyword(&trimmed) {
        format!("{prefix}_{trimmed}")
    } else {
        trimmed
    };
    if used.insert(cand.clone()) {
        return cand;
    }
    let mut n = 2usize;
    loop {
        let next = format!("{cand}_{n}");
        if used.insert(next.clone()) {
            return next;
        }
        n += 1;
    }
}

fn is_clearnc_keyword(s: &str) -> bool {
    matches!(
        s,
        "program"
            | "machine"
            | "stock"
            | "tools"
            | "tool"
            | "contour"
            | "points"
            | "profile"
            | "setup"
            | "step"
            | "work_plane"
            | "workholding"
            | "datum"
            | "safety"
            | "pocket"
            | "drill"
            | "spot_drill"
            | "slot"
            | "face_mill"
            | "level_rough"
            | "profile_outside"
            | "profile_inside"
            | "circle_mill"
            | "edge_break"
            | "sampled_5axis"
            | "rect"
            | "circle"
            | "polygon"
            | "line"
            | "rapid"
            | "arc"
            | "true"
            | "false"
    )
}

fn normalize_tool_material(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "hss" => Some("hss"),
        "hss_oxide" => Some("hss_oxide"),
        "hss_co" | "hssco" | "cobalt" => Some("hss_co"),
        "carbide" | "solid_carbide" => Some("carbide"),
        "coated_carbide" | "tialn" | "altin" | "ticn" => Some("coated_carbide"),
        "indexable" => Some("indexable"),
        "cbn" => Some("cbn"),
        "ceramic" => Some("ceramic"),
        "pcd" => Some("pcd"),
        "" => None,
        _ => Some("carbide"),
    }
}

fn normalize_tool_coolant_type(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "external" => Some("external"),
        "flood" => Some("flood"),
        "tsc" | "through_spindle" | "through" => Some("tsc"),
        "mql" | "mist" => Some("mql"),
        "air" => Some("air"),
        "dry" | "off" | "none" => Some("dry"),
        "" => None,
        _ => Some("flood"),
    }
}

fn normalize_op_coolant(raw: &str) -> &'static str {
    match raw.trim().to_ascii_lowercase().as_str() {
        "flood" | "external" => "flood",
        "tsc" | "through_spindle" | "through" => "through_spindle",
        "mist" | "mql" => "mist",
        "air" => "air",
        "dry" | "off" | "none" => "off",
        _ => "flood",
    }
}

fn normalize_entry(raw: &str) -> &'static str {
    match raw.trim().to_ascii_lowercase().as_str() {
        "helix" => "helix",
        "ramp" => "ramp",
        "plunge" => "plunge",
        "pre_drill" => "pre_drill",
        _ => "helix",
    }
}

fn alloc_free_offset(preferred: usize, used: &HashSet<usize>) -> usize {
    if preferred > 0 && !used.contains(&preferred) {
        return preferred;
    }
    let mut cand = 1usize;
    while used.contains(&cand) {
        cand += 1;
    }
    cand
}

fn fmt_f(v: f64) -> String {
    if !v.is_finite() {
        return "0".to_string();
    }
    let r = (v * 1000.0).round() / 1000.0;
    if r.abs() < 1e-9 {
        return "0".to_string();
    }
    let s = format!("{r:.3}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" || trimmed.is_empty() {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

fn fmt_bulge(v: f64) -> String {
    let r = (v * 1_000_000.0).round() / 1_000_000.0;
    let s = format!("{r:.6}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed == "-0" || trimmed.is_empty() {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}
