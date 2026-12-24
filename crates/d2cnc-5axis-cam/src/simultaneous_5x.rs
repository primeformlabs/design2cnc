//! Simultaneous 5-axis RTCP (`sampled_5axis`) surface extraction and collision-checked toolpath planning.
//!
//! Evaluates sculpted, freeform, ruled, helical, toroidal, spherical, and conical faces directly
//! from `MfgPartModel` using `solidcore_convert::surface` + `solidcore::eval::SurfaceEval`
//! (with BVH mesh fallback), performs BOTH finished-part BVH AND uncut-3D-stock SDF shank/holder
//! collision avoidance (`CNC-SIM01` / `CNC-SIM03`), tip-compensates ball-nose cutters
//! (`P_tip = P + R*N - R*A_tool`), enforces safe above-stock rapid transitions, and caps total
//! post-subdivision moves strictly to `req.max_simultaneous_moves`.

use std::collections::HashSet;
use std::sync::Arc;

use d2cnc_mfg_model::{Bvh3D, FaceId, MfgFace, MfgPartModel, SurfaceClass};
use d2cnc_milling_math::time_formula::scallop_step;
use solidcore::eval::SurfaceEval;

use crate::frame_stock::Op1Setup;
use crate::kinematics::{
    cross3, dot3, make_sampled_move, norm3, r4, solve_rotary_for_axis, subdivide_5axis_moves,
    unit3, RotarySolution,
};
use crate::tooling::ToolLibrary;
use crate::types::{
    Mill5MachineSpec, Mill5MoveKind, Mill5Op, Mill5PlanRequest, Mill5SampledMove, Mill5StockSpec,
    Mill5ToolCribEntry,
};

/// Output of the simultaneous 5-axis planning stage.
#[derive(Clone, Debug)]
pub struct SimultaneousPlanOutput {
    pub ops: Vec<Mill5Op>,
    pub covered_faces: HashSet<u32>,
    pub warnings: Vec<String>,
}

#[derive(Clone, Copy, Debug)]
struct SurfSampleOp1 {
    point: [f64; 3],
    normal: [f64; 3],
    u_tan: [f64; 3],
    v_tan: [f64; 3],
}

/// Signed distance from Op 1 point `p` to the uncut raw stock surface (`> 0` outside, `<= 0` inside).
pub fn stock_signed_distance(p: [f64; 3], stock: &Mill5StockSpec) -> f64 {
    match *stock {
        Mill5StockSpec::Block { size_mm } | Mill5StockSpec::DovetailBlock { size_mm, .. } => {
            let hx = 0.5 * size_mm[0];
            let hy = 0.5 * size_mm[1];
            let hz = 0.5 * size_mm[2];
            let dx = p[0].abs() - hx;
            let dy = p[1].abs() - hy;
            let dz = (p[2] + hz).abs() - hz;
            let out = (dx.max(0.0).powi(2) + dy.max(0.0).powi(2) + dz.max(0.0).powi(2)).sqrt();
            let inside = dx.max(dy).max(dz).min(0.0);
            out + inside
        }
        Mill5StockSpec::Cylinder {
            dia_mm, height_mm, ..
        } => {
            let r = 0.5 * dia_mm;
            let hz = 0.5 * height_mm;
            let dr = p[0].hypot(p[1]) - r;
            let dz = (p[2] + hz).abs() - hz;
            dr.max(0.0).hypot(dz.max(0.0)) + dr.max(dz).min(0.0)
        }
        Mill5StockSpec::Tube {
            od_mm, length_mm, ..
        } => {
            // Conservative solid outer cylinder check guarantees zero shank/holder collision.
            let r = 0.5 * od_mm;
            let hz = 0.5 * length_mm;
            let dr = p[0].hypot(p[1]) - r;
            let dz = (p[2] + hz).abs() - hz;
            dr.max(0.0).hypot(dz.max(0.0)) + dr.max(dz).min(0.0)
        }
    }
}

/// Verify that at `(tip, tool_axis)` the non-cutting shank (`flute_len..reach`) and tool holder
/// (`reach..reach+holder_len`) stay strictly outside the uncut 3D stock (`CNC-SIM03`), and the
/// tip immersion does not bury the flute-to-shank shoulder in uncut stock.
pub fn tool_clears_uncut_stock(
    tip: [f64; 3],
    axis: [f64; 3],
    tool: &Mill5ToolCribEntry,
    stock: &Mill5StockSpec,
) -> bool {
    // Disallow strongly downward-tilted axes that swing the holder toward the vise/stock.
    if axis[2] < 0.05 {
        return false;
    }

    let flute_len = tool.flute_len_mm.max(2.0);
    let reach = tool.reach_mm.max(flute_len + 2.0);
    let r_shank = 0.5 * tool.shank_dia_mm.unwrap_or(tool.diameter_mm) + 1.8;
    let r_holder = 0.5 * tool.holder_dia_mm.unwrap_or(tool.diameter_mm + 20.0) + 3.5;
    let holder_len = tool.holder_len_mm.unwrap_or(42.0).max(20.0);

    // Tip cannot be buried deeper than `flute_len - 2.0` inside uncut stock.
    let tip_sdf = stock_signed_distance(tip, stock);
    if tip_sdf < -(flute_len - 2.5).max(0.5) {
        return false;
    }

    // Check non-cutting shank zone (`flute_len - 1.0 .. reach`) against uncut 3D stock.
    let shank_start = (flute_len - 1.0).max(1.0);
    let shank_steps = (((reach - shank_start) / 2.0).ceil() as usize).clamp(3, 24);
    for i in 0..=shank_steps {
        let t = shank_start + (reach - shank_start) * (i as f64 / shank_steps as f64);
        let pt = [
            tip[0] + axis[0] * t,
            tip[1] + axis[1] * t,
            tip[2] + axis[2] * t,
        ];
        if stock_signed_distance(pt, stock) < r_shank {
            return false;
        }
    }

    // Check tool holder zone (`reach .. reach + holder_len`) against uncut 3D stock.
    let holder_steps = ((holder_len / 4.0).ceil() as usize).clamp(4, 16);
    for i in 0..=holder_steps {
        let t = reach + holder_len * (i as f64 / holder_steps as f64);
        let pt = [
            tip[0] + axis[0] * t,
            tip[1] + axis[1] * t,
            tip[2] + axis[2] * t,
        ];
        if stock_signed_distance(pt, stock) < r_holder {
            return false;
        }
    }

    true
}

/// Plan collision-checked simultaneous 5-axis (`sampled_5axis`) RTCP operations for sculpted /
/// ruled / curved surfaces not already covered by 3+2 indexed operations.
pub fn plan_simultaneous_5axis(
    model: &Arc<MfgPartModel>,
    setup: &Op1Setup,
    req: &Mill5PlanRequest,
    tooling: &mut ToolLibrary,
    already_covered: &HashSet<u32>,
    bottom_clamped: &HashSet<u32>,
) -> SimultaneousPlanOutput {
    if !req.enable_simultaneous_5x || req.max_simultaneous_moves < 12 {
        return SimultaneousPlanOutput {
            ops: Vec::new(),
            covered_faces: HashSet::new(),
            warnings: Vec::new(),
        };
    }

    let topo = model.topology();
    let brep = model.brep();
    let bvh = model.tess_bvh().bvh();
    let frame = &setup.frame;
    let vise_top_z = setup.workholding.vise_top_z_mm;
    let retract_z = setup
        .safety
        .retract_z_mm
        .max(setup.safety.clearance_sphere_rad_mm + 5.0)
        .max(30.0);

    let mut warnings = Vec::new();
    let mut covered_faces: HashSet<u32> = HashSet::new();

    // 1. Classify remaining faces above vise_top_z into Swarf/Ruled vs Freeform/Sculpted.
    // Prioritize faces near the outer stock envelope so shank & holder stay clear of uncut stock!
    let mut swarf_candidates: Vec<(u32, f64)> = Vec::new();
    let mut freeform_candidates: Vec<(u32, f64)> = Vec::new();
    let mut min_concave_rad = f64::INFINITY;

    for f in &topo.faces {
        let fid = f.id.0;
        if already_covered.contains(&fid) || bottom_clamped.contains(&fid) {
            continue;
        }
        if f.area_mm2 < 1.0 {
            continue;
        }
        let c_op1 = frame.point_to_op1(f.centroid_mm);
        if c_op1[2] <= vise_top_z + 1.5 {
            continue;
        }

        let is_sculpted = matches!(
            f.surface_class,
            SurfaceClass::Freeform
                | SurfaceClass::Torus
                | SurfaceClass::Sphere
                | SurfaceClass::Cone
                | SurfaceClass::Revolved
        );
        let is_tilted_wall =
            matches!(f.surface_class, SurfaceClass::Cylinder) && f.area_mm2 >= 6.0;

        if !is_sculpted && !is_tilted_wall {
            continue;
        }

        // Skip faces deeply buried inside uncut raw stock (no tool flute can reach without shank collision).
        let sdf = stock_signed_distance(c_op1, &setup.stock);
        if sdf < -24.0 {
            continue;
        }

        if let Some(cr) = f.curvature.min_concave_radius_mm {
            if cr.is_finite() && cr > 0.5 {
                min_concave_rad = min_concave_rad.min(cr);
            }
        }

        // Prioritize outermost stock-accessible faces (shallowest depth below stock exterior first!)
        // so large buried interior faces never starve clean accessible sculpted/swarf faces.
        let depth_below_stock = (-sdf).max(0.0);
        let exposure_weight = 1.0 / (1.0 + 0.5 * depth_below_stock * depth_below_stock);
        let score = f.area_mm2.sqrt() * exposure_weight;
        if is_ruled_swarf_candidate(f, frame) {
            swarf_candidates.push((fid, score));
        } else {
            freeform_candidates.push((fid, score));
        }
    }

    if swarf_candidates.is_empty() && freeform_candidates.is_empty() {
        return SimultaneousPlanOutput {
            ops: Vec::new(),
            covered_faces,
            warnings,
        };
    }

    swarf_candidates.sort_by(|a, b| b.1.total_cmp(&a.1));
    freeform_candidates.sort_by(|a, b| b.1.total_cmp(&a.1));

    // Scan up to 96 outermost candidates per strategy; loops stop early once move budget is filled.
    let max_swarf_faces = 64usize;
    let max_freeform_faces = 128usize;
    let swarf_selected: Vec<u32> = swarf_candidates
        .iter()
        .take(max_swarf_faces)
        .map(|(fid, _)| *fid)
        .collect();
    let freeform_selected: Vec<u32> = freeform_candidates
        .iter()
        .take(max_freeform_faces)
        .map(|(fid, _)| *fid)
        .collect();

    let mut ops: Vec<Mill5Op> = Vec::new();
    let total_budget = req.max_simultaneous_moves.clamp(24, 4000);
    let mut remaining_budget = total_budget;

    let swarf_budget = if swarf_selected.is_empty() {
        0
    } else if freeform_selected.is_empty() {
        remaining_budget
    } else {
        (remaining_budget / 3).clamp(24, remaining_budget.saturating_sub(24).max(24))
    };

    // 2. Plan Ruled / Swarf Flank Finishing — one contiguous Mill5Op::Sampled5Axis per patch.
    if !swarf_selected.is_empty() && swarf_budget >= 12 {
        let swarf_reach = 36.0;
        let swarf_dia = if min_concave_rad.is_finite() {
            (min_concave_rad * 1.5).clamp(6.0, 10.0)
        } else {
            8.0
        };
        if let Some(tool) = tooling
            .select_ball_end_mill(swarf_dia, swarf_reach)
            .or_else(|| {
                tooling.select_flat_end_mill(swarf_dia, swarf_reach * 0.6, swarf_reach, false)
            })
        {
            let (swarf_ops, used_fids, move_count) = build_swarf_ops(
                &swarf_selected,
                model,
                brep,
                bvh,
                setup,
                &req.machine,
                &tool,
                tooling,
                retract_z,
                vise_top_z,
                swarf_budget,
            );
            for fid in used_fids {
                covered_faces.insert(fid);
            }
            remaining_budget = remaining_budget.saturating_sub(move_count);
            ops.extend(swarf_ops);
        }
    }

    // 3. Plan Freeform / Sculpted Ball-Nose Finishing — one contiguous Mill5Op::Sampled5Axis per patch.
    if !freeform_selected.is_empty() && remaining_budget >= 12 {
        let target_ball_dia = if min_concave_rad.is_finite() {
            (min_concave_rad * 1.6).clamp(6.0, 10.0)
        } else {
            8.0
        };
        let needed_reach = 36.0;
        if let Some(ball) = tooling.select_ball_end_mill(target_ball_dia, needed_reach) {
            let (ball_ops, used_fids, _) = build_freeform_ball_ops(
                &freeform_selected,
                model,
                brep,
                bvh,
                setup,
                req,
                &ball,
                tooling,
                retract_z,
                vise_top_z,
                remaining_budget,
            );
            for fid in used_fids {
                covered_faces.insert(fid);
            }
            ops.extend(ball_ops);
        } else {
            warnings.push(
                "No ball-nose end mill available for simultaneous 5-axis freeform finishing."
                    .to_string(),
            );
        }
    }

    if freeform_candidates.len() > max_freeform_faces || swarf_candidates.len() > max_swarf_faces {
        warnings.push(format!(
            "Simultaneous 5-axis planner focused on top {} stock-accessible sculpted/ruled patches (out of {} curved faces) within {} post-subdivision move budget.",
            swarf_selected.len() + freeform_selected.len(),
            swarf_candidates.len() + freeform_candidates.len(),
            total_budget
        ));
    }

    SimultaneousPlanOutput {
        ops,
        covered_faces,
        warnings,
    }
}

/// Detect ruled / tilted flank surfaces suited to swarf-style flank passes.
fn is_ruled_swarf_candidate(f: &MfgFace, frame: &crate::frame_stock::Op1Frame) -> bool {
    let n_op1 = unit3(frame.dir_to_op1(f.outward_normal)).unwrap_or([0.0, 0.0, 1.0]);
    let tilt_from_z = n_op1[2].clamp(-1.0, 1.0).acos().to_degrees();
    if !(20.0..=105.0).contains(&tilt_from_z) {
        return false;
    }
    match f.surface_class {
        SurfaceClass::Cone => true,
        SurfaceClass::Cylinder => f.material_side == d2cnc_mfg_model::MaterialSide::External,
        SurfaceClass::Freeform => match (f.curvature.min_curvature, f.curvature.max_curvature) {
            (Some(k1), Some(k2)) => {
                let lo = k1.abs().min(k2.abs());
                let hi = k1.abs().max(k2.abs());
                lo < 5e-4 && hi >= 2e-3
            }
            _ => false,
        },
        _ => false,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_swarf_ops(
    face_ids: &[u32],
    model: &Arc<MfgPartModel>,
    brep: &solidcore_record::brep::Brep,
    bvh: &Bvh3D,
    setup: &Op1Setup,
    machine: &Mill5MachineSpec,
    tool: &Mill5ToolCribEntry,
    tooling: &ToolLibrary,
    retract_z: f64,
    vise_top_z: f64,
    post_subdiv_budget: usize,
) -> (Vec<Mill5Op>, Vec<u32>, usize) {
    let topo = model.topology();
    let frame = &setup.frame;
    let r_tool = 0.5 * tool.diameter_mm;
    let cut = tooling.resolve_cutting_params(tool, r_tool.min(2.0), r_tool * 0.4, true);

    let mut ops: Vec<Mill5Op> = Vec::new();
    let mut total_moves = 0usize;
    let mut used_faces: Vec<u32> = Vec::new();
    let mut patch_seq = 0usize;

    for &fid in face_ids {
        if total_moves + 8 > post_subdiv_budget {
            break;
        }
        let mfg_face = topo.face(FaceId(fid));
        let samples = sample_face_grid(brep, mfg_face, frame, 6, 2, vise_top_z + 1.5);
        if samples.len() < 2 {
            continue;
        }

        let mut pass_pts: Vec<([f64; 3], [f64; 3])> = Vec::new();
        for smp in &samples {
            let mut axis_cand = if smp.v_tan[2].abs() >= smp.u_tan[2].abs() {
                smp.v_tan
            } else {
                smp.u_tan
            };
            if axis_cand[2] < 0.0 {
                axis_cand = [-axis_cand[0], -axis_cand[1], -axis_cand[2]];
            }
            let desired = unit3([
                axis_cand[0] * 0.80 + smp.normal[0] * 0.20,
                axis_cand[1] * 0.80 + smp.normal[1] * 0.20,
                (axis_cand[2] * 0.80 + smp.normal[2] * 0.20).max(0.20),
            ])
            .unwrap_or([0.0, 0.0, 1.0]);

            let Some((tip, safe_axis)) = find_collision_free_pose(
                smp.point,
                smp.normal,
                desired,
                tool,
                fid,
                topo,
                bvh,
                frame,
                &setup.stock,
                machine,
                vise_top_z,
            ) else {
                continue;
            };
            pass_pts.push((tip, safe_axis));
        }

        let runs = split_continuous_runs(&pass_pts, tool, &setup.stock);
        let mut face_added = false;
        for mut run in runs {
            if run.len() < 2 {
                continue;
            }
            smooth_axes_if_clear(&mut run, tool, &setup.stock);
            let remaining = post_subdiv_budget.saturating_sub(total_moves);
            if let Some(moves) = build_single_patch_moves(
                &run,
                tool,
                &setup.stock,
                machine,
                retract_z,
                cut.feed_mm_min,
                cut.plunge_feed_mm_min,
                remaining,
            ) {
                patch_seq += 1;
                total_moves += moves.len();
                ops.push(Mill5Op::Sampled5Axis {
                    label: format!("Simultaneous 5-Axis Swarf Flank Patch {patch_seq}"),
                    tool: tool.id.clone(),
                    rtcp: true,
                    feed_mode: "inverse_time".to_string(),
                    rpm: cut.rpm,
                    feed_mm_min: cut.feed_mm_min,
                    coolant: tool.coolant_type.clone(),
                    strategy: "swarf".to_string(),
                    target_faces: vec![fid],
                    moves,
                });
                face_added = true;
            }
        }
        if face_added {
            used_faces.push(fid);
        }
    }

    (ops, used_faces, total_moves)
}

#[allow(clippy::too_many_arguments)]
fn build_freeform_ball_ops(
    face_ids: &[u32],
    model: &Arc<MfgPartModel>,
    brep: &solidcore_record::brep::Brep,
    bvh: &Bvh3D,
    setup: &Op1Setup,
    req: &Mill5PlanRequest,
    ball: &Mill5ToolCribEntry,
    tooling: &ToolLibrary,
    retract_z: f64,
    vise_top_z: f64,
    post_subdiv_budget: usize,
) -> (Vec<Mill5Op>, Vec<u32>, usize) {
    let topo = model.topology();
    let frame = &setup.frame;
    let machine = &req.machine;
    let r_ball = 0.5 * ball.diameter_mm;
    let stepover = scallop_step(r_ball, req.scallop_height_mm.clamp(0.005, 0.25))
        .clamp(0.3, r_ball * 0.85);
    let cut = tooling.resolve_cutting_params(ball, r_ball * 0.35, stepover, true);

    let lead_rad = 7.0_f64.to_radians();
    let (sin_lead, cos_lead) = lead_rad.sin_cos();

    let mut ops: Vec<Mill5Op> = Vec::new();
    let mut total_moves = 0usize;
    let mut used_faces: Vec<u32> = Vec::new();
    let mut patch_seq = 0usize;

    for &fid in face_ids {
        if total_moves + 8 > post_subdiv_budget {
            break;
        }
        let mfg_face = topo.face(FaceId(fid));
        let ext = mfg_face.aabb_mm.extents();
        let approx_w = ext[0].max(ext[1]).max(ext[2]).max(2.0);
        let n_passes = ((approx_w / (stepover * 6.0)).ceil() as usize).clamp(2, 3);
        let n_along = 5usize;

        let grid =
            sample_face_grid_rows(brep, mfg_face, frame, n_passes, n_along, vise_top_z + 1.5);
        let mut patch_pts: Vec<([f64; 3], [f64; 3])> = Vec::new();

        for (row_idx, mut row) in grid.into_iter().enumerate() {
            if row_idx % 2 == 1 {
                row.reverse();
            }
            for i in 0..row.len() {
                let smp = row[i];
                let feed_tan = if i + 1 < row.len() {
                    unit3([
                        row[i + 1].point[0] - smp.point[0],
                        row[i + 1].point[1] - smp.point[1],
                        row[i + 1].point[2] - smp.point[2],
                    ])
                    .unwrap_or(smp.u_tan)
                } else if i > 0 {
                    unit3([
                        smp.point[0] - row[i - 1].point[0],
                        smp.point[1] - row[i - 1].point[1],
                        smp.point[2] - row[i - 1].point[2],
                    ])
                    .unwrap_or(smp.u_tan)
                } else {
                    smp.u_tan
                };

                let desired = unit3([
                    smp.normal[0] * cos_lead + feed_tan[0] * sin_lead,
                    smp.normal[1] * cos_lead + feed_tan[1] * sin_lead,
                    smp.normal[2] * cos_lead + feed_tan[2] * sin_lead,
                ])
                .unwrap_or(smp.normal);

                let Some((tip, safe_axis)) = find_collision_free_pose(
                    smp.point,
                    smp.normal,
                    desired,
                    ball,
                    fid,
                    topo,
                    bvh,
                    frame,
                    &setup.stock,
                    machine,
                    vise_top_z,
                ) else {
                    continue;
                };
                patch_pts.push((tip, safe_axis));
            }
        }

        let runs = split_continuous_runs(&patch_pts, ball, &setup.stock);
        let mut face_added = false;
        for mut run in runs {
            if run.len() < 2 {
                continue;
            }
            smooth_axes_if_clear(&mut run, ball, &setup.stock);
            let remaining = post_subdiv_budget.saturating_sub(total_moves);
            if let Some(moves) = build_single_patch_moves(
                &run,
                ball,
                &setup.stock,
                machine,
                retract_z,
                cut.feed_mm_min,
                cut.plunge_feed_mm_min,
                remaining,
            ) {
                patch_seq += 1;
                total_moves += moves.len();
                ops.push(Mill5Op::Sampled5Axis {
                    label: format!("Simultaneous 5-Axis Freeform Ball Patch {patch_seq}"),
                    tool: ball.id.clone(),
                    rtcp: true,
                    feed_mode: "inverse_time".to_string(),
                    rpm: cut.rpm,
                    feed_mm_min: cut.feed_mm_min,
                    coolant: ball.coolant_type.clone(),
                    strategy: "freeform_ball".to_string(),
                    target_faces: vec![fid],
                    moves,
                });
                face_added = true;
            }
        }
        if face_added {
            used_faces.push(fid);
        }
    }

    (ops, used_faces, total_moves)
}

/// Evaluate a flat sample list on a face via `solidcore::eval::SurfaceEval`, falling back to face centroid/normal.
fn sample_face_grid(
    brep: &solidcore_record::brep::Brep,
    mfg_face: &MfgFace,
    frame: &crate::frame_stock::Op1Frame,
    nu: usize,
    nv: usize,
    min_z_op1: f64,
) -> Vec<SurfSampleOp1> {
    sample_face_grid_rows(brep, mfg_face, frame, nv, nu, min_z_op1)
        .into_iter()
        .flatten()
        .collect()
}

/// Evaluate isoparametric rows `(row = v, col = u)` on a face via `solidcore_convert::surface` + `SurfaceEval`.
fn sample_face_grid_rows(
    brep: &solidcore_record::brep::Brep,
    mfg_face: &MfgFace,
    frame: &crate::frame_stock::Op1Frame,
    n_rows: usize,
    n_cols: usize,
    min_z_op1: f64,
) -> Vec<Vec<SurfSampleOp1>> {
    let fi = mfg_face.id.index();
    let Some(face_rec) = brep.faces.get(fi) else {
        return Vec::new();
    };
    let [u_dom, v_dom] = face_rec.domain;
    let aabb = &mfg_face.aabb_mm;
    let aabb_pad = 1.0;

    if let Ok(surf) = solidcore_convert::surface(face_rec.parameters()) {
        if let Ok(eval) = SurfaceEval::new(&surf) {
            let mut rows = Vec::with_capacity(n_rows);
            for r in 0..n_rows {
                let vf = if n_rows == 1 {
                    0.5
                } else {
                    0.12 + 0.76 * (r as f64 / (n_rows - 1) as f64)
                };
                let v = v_dom[0] + (v_dom[1] - v_dom[0]) * vf;
                let mut row = Vec::with_capacity(n_cols);
                for c in 0..n_cols {
                    let uf = if n_cols == 1 {
                        0.5
                    } else {
                        0.10 + 0.80 * (c as f64 / (n_cols - 1) as f64)
                    };
                    let u = u_dom[0] + (u_dom[1] - u_dom[0]) * uf;
                    if let Some((pt, du, dv)) = eval.derivs(u, v) {
                        let p_part = [pt.x, pt.y, pt.z];
                        if p_part[0] < aabb.min[0] - aabb_pad
                            || p_part[0] > aabb.max[0] + aabb_pad
                            || p_part[1] < aabb.min[1] - aabb_pad
                            || p_part[1] > aabb.max[1] + aabb_pad
                            || p_part[2] < aabb.min[2] - aabb_pad
                            || p_part[2] > aabb.max[2] + aabb_pad
                        {
                            continue;
                        }
                        let mut n_part =
                            match unit3(cross3([du.x, du.y, du.z], [dv.x, dv.y, dv.z])) {
                                Some(n) => n,
                                None => continue,
                            };
                        if !mfg_face.forward {
                            n_part = [-n_part[0], -n_part[1], -n_part[2]];
                        }
                        let p_op1 = frame.point_to_op1(p_part);
                        if p_op1[2] <= min_z_op1 {
                            continue;
                        }
                        let n_op1 = match unit3(frame.dir_to_op1(n_part)) {
                            Some(n) => n,
                            None => continue,
                        };
                        let u_tan =
                            unit3(frame.dir_to_op1([du.x, du.y, du.z])).unwrap_or([1.0, 0.0, 0.0]);
                        let v_tan =
                            unit3(frame.dir_to_op1([dv.x, dv.y, dv.z])).unwrap_or([0.0, 1.0, 0.0]);
                        row.push(SurfSampleOp1 {
                            point: p_op1,
                            normal: n_op1,
                            u_tan,
                            v_tan,
                        });
                    }
                }
                if !row.is_empty() {
                    rows.push(row);
                }
            }
            if !rows.is_empty() {
                return rows;
            }
        }
    }

    let p_op1 = frame.point_to_op1(mfg_face.centroid_mm);
    if p_op1[2] <= min_z_op1 {
        return Vec::new();
    }
    let n_op1 = unit3(frame.dir_to_op1(mfg_face.outward_normal)).unwrap_or([0.0, 0.0, 1.0]);
    let ref_ax = if n_op1[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u_tan = unit3(cross3(n_op1, ref_ax)).unwrap_or([1.0, 0.0, 0.0]);
    let v_tan = unit3(cross3(n_op1, u_tan)).unwrap_or([0.0, 1.0, 0.0]);
    vec![vec![SurfSampleOp1 {
        point: p_op1,
        normal: n_op1,
        u_tan,
        v_tan,
    }]]
}

/// Outward escape vector pointing from `p` toward the nearest stock exterior face.
fn outward_stock_escape_dir(p: [f64; 3], stock: &Mill5StockSpec) -> [f64; 3] {
    let [sx, sy, _sz] = stock.bounding_size_mm();
    let d_top = (-p[2]).max(0.0);
    let d_px = (0.5 * sx - p[0]).max(0.0);
    let d_nx = (0.5 * sx + p[0]).max(0.0);
    let d_py = (0.5 * sy - p[1]).max(0.0);
    let d_ny = (0.5 * sy + p[1]).max(0.0);

    let best = [
        (d_top, [0.0, 0.0, 1.0]),
        (d_px, [0.85, 0.0, 0.5268]),
        (d_nx, [-0.85, 0.0, 0.5268]),
        (d_py, [0.0, 0.85, 0.5268]),
        (d_ny, [0.0, -0.85, 0.5268]),
    ];
    best.into_iter()
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, d)| d)
        .unwrap_or([0.0, 0.0, 1.0])
}

/// Find a reachable `(tip_op1, tool_axis_op1)` pose that clears BOTH the finished-part BVH
/// AND the uncut 3D raw stock (`CNC-SIM03` shank + holder clearance).
#[allow(clippy::too_many_arguments)]
fn find_collision_free_pose(
    surf_pt_op1: [f64; 3],
    surf_n_op1: [f64; 3],
    desired_op1: [f64; 3],
    tool: &Mill5ToolCribEntry,
    face_id: u32,
    topo: &d2cnc_mfg_model::FaceAdjacencyGraph,
    bvh: &Bvh3D,
    frame: &crate::frame_stock::Op1Frame,
    stock: &Mill5StockSpec,
    machine: &Mill5MachineSpec,
    vise_top_z: f64,
) -> Option<([f64; 3], [f64; 3])> {
    let mut ignore_mask = vec![false; topo.faces.len()];
    if let Some(slot) = ignore_mask.get_mut(face_id as usize) {
        *slot = true;
    }
    for &adj in &topo.face(FaceId(face_id)).adjacent_faces {
        if let Some(slot) = ignore_mask.get_mut(adj.index()) {
            *slot = true;
        }
    }

    let tool_rad = 0.5 * tool.diameter_mm;
    let ball_center_op1 = [
        surf_pt_op1[0] + surf_n_op1[0] * tool_rad,
        surf_pt_op1[1] + surf_n_op1[1] * tool_rad,
        surf_pt_op1[2] + surf_n_op1[2] * tool_rad,
    ];
    let center_part = frame.point_to_part(ball_center_op1);
    let ray_len = (tool.reach_mm + 20.0).clamp(25.0, 120.0);

    let up = [0.0, 0.0, 1.0];
    // Keep upward fallback tilted ~3° off exact +Z pole so ClearNC's `remap_rotary_to_limits`
    // never hits the w[2]>=1.0-1e-9 C->0° singularity snap while preserving near-vertical reach.
    let min_tilt_dir = if machine.kinematics.uses_b_axis() {
        [0.05234, 0.0, 0.99863] // 3.0° B
    } else {
        [0.0, -0.05234, 0.99863] // 3.0° A
    };
    let up_tilted = blend_unit(up, desired_op1, 0.06);
    let up_tilted = if up_tilted[2] > 0.9990 {
        min_tilt_dir
    } else {
        up_tilted
    };
    let escape = outward_stock_escape_dir(surf_pt_op1, stock);
    let side = unit3(cross3(desired_op1, up)).unwrap_or([1.0, 0.0, 0.0]);
    let candidates: [[f64; 3]; 10] = [
        desired_op1,
        blend_unit(desired_op1, escape, 0.35),
        blend_unit(desired_op1, up_tilted, 0.30),
        escape,
        blend_unit(desired_op1, side, 0.25),
        blend_unit(desired_op1, [-side[0], -side[1], -side[2]], 0.25),
        blend_unit(desired_op1, up_tilted, 0.65),
        blend_unit(surf_n_op1, escape, 0.50),
        blend_unit(surf_n_op1, up_tilted, 0.50),
        up_tilted,
    ];

    for raw_cand in candidates {
        // Avoid exact vertical pole (w[2] > 0.9995, < 1.8°) inside simultaneous 5-axis RTCP paths.
        let cand = if raw_cand[2] > 0.9995 {
            min_tilt_dir
        } else {
            raw_cand
        };
        if dot3(cand, surf_n_op1) < 0.05 {
            continue;
        }
        let Some(sol) = solve_rotary_for_axis(cand, machine, None) else {
            continue;
        };
        let axis = sol.w_axis;
        // Exact ball-nose tip compensation: P_tip = P_surf + R*N - R*A_tool.
        let tip = [
            surf_pt_op1[0] + surf_n_op1[0] * tool_rad - axis[0] * tool_rad,
            surf_pt_op1[1] + surf_n_op1[1] * tool_rad - axis[1] * tool_rad,
            surf_pt_op1[2] + surf_n_op1[2] * tool_rad - axis[2] * tool_rad,
        ];
        if tip[2] - tool_rad - 2.0 < vise_top_z {
            continue;
        }
        // 1. Must strictly clear uncut 3D raw stock with both shank and holder (CNC-SIM03).
        if !tool_clears_uncut_stock(tip, axis, tool, stock) {
            continue;
        }
        // 2. Must strictly clear finished part BVH along tool shank/holder ray.
        let axis_part = unit3(frame.dir_to_part(axis)).unwrap_or([0.0, 0.0, 1.0]);
        let ray_origin = [
            center_part[0] + axis_part[0] * (tool_rad + 0.5),
            center_part[1] + axis_part[1] * (tool_rad + 0.5),
            center_part[2] + axis_part[2] * (tool_rad + 0.5),
        ];
        if bvh
            .ray_cast_masked(ray_origin, axis_part, 0.2, ray_len, &ignore_mask)
            .is_none()
        {
            return Some((tip, axis));
        }
    }

    None
}

fn blend_unit(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    unit3([
        a[0] * (1.0 - t) + b[0] * t,
        a[1] * (1.0 - t) + b[1] * t,
        a[2] * (1.0 - t) + b[2] * t,
    ])
    .unwrap_or([0.0, 0.0, 1.0])
}

/// Split a sequence of `(tip, axis)` points into continuous uncut-stock-safe runs so we never drag
/// a tilted shank/holder across a discontinuity or jump between distant face regions.
fn split_continuous_runs(
    pts: &[([f64; 3], [f64; 3])],
    tool: &Mill5ToolCribEntry,
    stock: &Mill5StockSpec,
) -> Vec<Vec<([f64; 3], [f64; 3])>> {
    if pts.is_empty() {
        return Vec::new();
    }
    let mut runs: Vec<Vec<([f64; 3], [f64; 3])>> = Vec::new();
    let mut cur: Vec<([f64; 3], [f64; 3])> = vec![pts[0]];

    for &pt in &pts[1..] {
        let prev = *cur.last().unwrap();
        let dist = norm3([
            pt.0[0] - prev.0[0],
            pt.0[1] - prev.0[1],
            pt.0[2] - prev.0[2],
        ]);
        let mid_tip = [
            0.5 * (prev.0[0] + pt.0[0]),
            0.5 * (prev.0[1] + pt.0[1]),
            0.5 * (prev.0[2] + pt.0[2]),
        ];
        let mid_ax = blend_unit(prev.1, pt.1, 0.5);
        let seg_safe = dist <= 16.0 && tool_clears_uncut_stock(mid_tip, mid_ax, tool, stock);
        if seg_safe {
            cur.push(pt);
        } else {
            if cur.len() >= 2 {
                runs.push(cur);
            }
            cur = vec![pt];
        }
    }
    if cur.len() >= 2 {
        runs.push(cur);
    }
    runs
}

/// Apply 1-pass Laplacian spherical smoothing only when the smoothed pose still clears uncut stock.
fn smooth_axes_if_clear(
    pts: &mut [([f64; 3], [f64; 3])],
    tool: &Mill5ToolCribEntry,
    stock: &Mill5StockSpec,
) {
    if pts.len() < 3 {
        return;
    }
    let orig: Vec<[f64; 3]> = pts.iter().map(|(_, a)| *a).collect();
    for i in 1..(pts.len() - 1) {
        let avg = [
            0.25 * orig[i - 1][0] + 0.5 * orig[i][0] + 0.25 * orig[i + 1][0],
            0.25 * orig[i - 1][1] + 0.5 * orig[i][1] + 0.25 * orig[i + 1][1],
            0.25 * orig[i - 1][2] + 0.5 * orig[i][2] + 0.25 * orig[i + 1][2],
        ];
        if let Some(u) = unit3(avg) {
            if u[2] <= 0.9985 && tool_clears_uncut_stock(pts[i].0, u, tool, stock) {
                pts[i].1 = u;
            }
        }
    }
}

/// Build pole-safe subdivided moves for ONE standalone contiguous surface patch:
/// - `Rapid(approach_high, first_sol)` at `z >= clearance_sphere_rad + 5mm` (safe rotary orient)
/// - `Rapid(approach_clear, first_sol)` vertical drop outside uncut stock to ~5-8mm local lead-in
///   (same rotary angles -> modal G00 without A/B/C words, never collected into `cad_csg3d`!)
/// - `Line(first_tip, ... -> last_tip)` short local lead-in + contiguous surface pass
/// - `Line(retract_clear, last_sol)` short local lead-out (~5-8mm off surface along `+last_axis`)
/// - `Rapid(retract_high, last_sol)` vertical lift back above clearance sphere (same rotary angles!)
///
/// Returns `None` if the patch exceeds `max_moves` or has a long lead-in/out (> 25 mm).
#[allow(clippy::too_many_arguments)]
fn build_single_patch_moves(
    patch_pts: &[([f64; 3], [f64; 3])],
    tool: &Mill5ToolCribEntry,
    stock: &Mill5StockSpec,
    machine: &Mill5MachineSpec,
    retract_z: f64,
    cut_feed: f64,
    plunge_feed: f64,
    max_moves: usize,
) -> Option<Vec<Mill5SampledMove>> {
    if patch_pts.len() < 2 || max_moves < 5 {
        return None;
    }
    let (first_tip, first_ax) = patch_pts[0];
    let first_sol = solve_rotary_for_axis(first_ax, machine, Some(0.0))?;
    let mut trial_c = Some(first_sol.rotate_c_deg);

    let r_holder = 0.5 * tool.holder_dia_mm.unwrap_or(tool.diameter_mm + 20.0) + 4.0;
    let safe_z = retract_z.max(r_holder + 8.0);
    let (approach_high, approach_clear) =
        safe_approach_points(first_tip, first_sol.w_axis, stock, tool, safe_z)?;

    let mut raw: Vec<Mill5SampledMove> = Vec::with_capacity(patch_pts.len() + 5);

    // 1. High above-clearance-sphere rapid with rotary orientation (`z_at_home == true` at op start).
    raw.push(make_sampled_move(
        Mill5MoveKind::Rapid,
        approach_high,
        &first_sol,
        machine,
        None,
    ));
    // 2. Rapid vertical drop OUTSIDE stock to local approach point (~5-18mm from surface, same rotary angles!).
    if norm3([
        approach_clear[0] - approach_high[0],
        approach_clear[1] - approach_high[1],
        approach_clear[2] - approach_high[2],
    ]) > 0.5
    {
        raw.push(make_sampled_move(
            Mill5MoveKind::Rapid,
            approach_clear,
            &first_sol,
            machine,
            None,
        ));
    }
    // 3. Short local Line lead-in from approach_clear onto first_tip along -first_axis.
    raw.push(make_sampled_move(
        Mill5MoveKind::Line,
        first_tip,
        &first_sol,
        machine,
        Some(r4(plunge_feed)),
    ));

    let mut last_sol: RotarySolution = first_sol;
    let mut last_tip = first_tip;
    let mut cut_pts = 1usize;

    for &(tip, ax) in &patch_pts[1..] {
        let Some(sol) = solve_rotary_for_axis(ax, machine, trial_c) else {
            continue;
        };
        let step_dist = norm3([
            tip[0] - last_tip[0],
            tip[1] - last_tip[1],
            tip[2] - last_tip[2],
        ]);
        let rot_diff = (sol.tilt_a_deg - last_sol.tilt_a_deg).abs()
            + (sol.tilt_b_deg - last_sol.tilt_b_deg).abs()
            + (sol.rotate_c_deg - last_sol.rotate_c_deg).abs();
        if step_dist < 0.05 && rot_diff < 0.25 {
            continue;
        }
        trial_c = Some(sol.rotate_c_deg);
        raw.push(make_sampled_move(
            Mill5MoveKind::Line,
            tip,
            &sol,
            machine,
            Some(r4(cut_feed)),
        ));
        last_sol = sol;
        last_tip = tip;
        cut_pts += 1;
    }

    if cut_pts < 2 {
        return None;
    }

    // 4. Short local Line lead-out off surface along +last_axis, then Rapid lift to safe_z (same rotary angles!).
    let (retract_high, retract_clear) =
        safe_approach_points(last_tip, last_sol.w_axis, stock, tool, safe_z)?;
    if norm3([
        retract_clear[0] - last_tip[0],
        retract_clear[1] - last_tip[1],
        retract_clear[2] - last_tip[2],
    ]) > 0.5
    {
        raw.push(make_sampled_move(
            Mill5MoveKind::Line,
            retract_clear,
            &last_sol,
            machine,
            Some(r4(cut_feed)),
        ));
    }
    if norm3([
        retract_high[0] - retract_clear[0],
        retract_high[1] - retract_clear[1],
        retract_high[2] - retract_clear[2],
    ]) > 0.5
    {
        raw.push(make_sampled_move(
            Mill5MoveKind::Rapid,
            retract_high,
            &last_sol,
            machine,
            None,
        ));
    }

    let subdivided = subdivide_5axis_moves(&raw, machine);
    if subdivided.len() > max_moves {
        return None;
    }
    Some(subdivided)
}

/// Compute `(high_above_sphere, local_exterior_clear)` clearance points for a single patch:
/// - `local_exterior_clear` steps out along `+tool_axis` (5–24 mm) until outside uncut stock by `r_tool + 4mm`.
/// - `high_above_sphere` lifts straight up in `+Z` to `safe_z >= clearance_sphere_rad + 5mm`.
fn safe_approach_points(
    tip: [f64; 3],
    tool_axis: [f64; 3],
    stock: &Mill5StockSpec,
    tool: &Mill5ToolCribEntry,
    safe_z: f64,
) -> Option<([f64; 3], [f64; 3])> {
    let margin = 0.5 * tool.diameter_mm + 4.5;
    let mut t = 5.0_f64;
    while t <= 26.0 {
        let cand = [
            tip[0] + tool_axis[0] * t,
            tip[1] + tool_axis[1] * t,
            tip[2] + tool_axis[2] * t,
        ];
        if stock_signed_distance(cand, stock) >= margin {
            let high = [cand[0], cand[1], cand[2].max(safe_z)];
            return Some((high, cand));
        }
        t += 2.0;
    }
    None
}
