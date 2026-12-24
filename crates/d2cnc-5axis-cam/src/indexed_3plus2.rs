//! O(F log F) 3+2 indexed work-plane clustering and per-plane 2.5D operation planning.
//!
//! Operates strictly on Tier 0 `MfgPartModel` structures (`topology()`, `coaxial_atlas()`,
//! `tess_bvh()`) so even 2,500+ face / 700+ B-spline parts plan in milliseconds without
//! triggering Tier 1 `FeatureGraph` or O(N²) legacy pipelines.

use std::collections::{BTreeMap, HashSet};
use std::f64::consts::PI;
use std::sync::Arc;

use d2cnc_mfg_model::{
    ClearncVertex2D, CurveClass, FaceId, LoopRole, MaterialSide, MfgFace, MfgLoop, MfgPartModel,
    SurfaceClass,
};

use crate::frame_stock::Op1Setup;
use crate::kinematics::{
    cross3, dot3, norm3, r4, solve_rotary_for_axis, tilted_bbox_machine_span, unit3, RotarySolution,
};
use crate::tooling::ToolLibrary;
use crate::types::{
    Mill5Contour2D, Mill5Op, Mill5PlanRequest, Mill5Points2D, Mill5StockSpec, Mill5WorkPlane,
};

const CLUSTER_MERGE_COS: f64 = 0.9993908270190958; // cos(2.0 deg)
const CARDINAL_SNAP_COS: f64 = 0.9999619230641713; // cos(0.5 deg)

/// Output of the 3+2 indexed planning stage.
#[derive(Clone, Debug)]
pub struct IndexedPlanOutput {
    pub work_planes: Vec<Mill5WorkPlane>,
    pub contours: Vec<Mill5Contour2D>,
    pub point_sets: Vec<Mill5Points2D>,
    pub covered_faces: HashSet<u32>,
    pub bottom_clamped_faces: HashSet<u32>,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug)]
struct HoleCandidate {
    entry_op1: [f64; 3],
    approach_op1: [f64; 3],
    diameter_mm: f64,
    depth_mm: f64,
    through: bool,
    face_ids: Vec<u32>,
}

#[derive(Clone, Debug)]
struct PlaneCluster {
    is_top: bool,
    normal_sum: [f64; 3],
    weight_sum: f64,
    unit_normal: [f64; 3],
    solution: RotarySolution,
    planar_faces: Vec<u32>,
    holes: Vec<HoleCandidate>,
}

/// Plan 3+2 indexed work planes and native ClearNC operations directly from Tier 0 model data.
pub fn plan_indexed_3plus2(
    model: &Arc<MfgPartModel>,
    setup: &Op1Setup,
    req: &Mill5PlanRequest,
    tooling: &mut ToolLibrary,
) -> IndexedPlanOutput {
    let topo = model.topology();
    let atlas = model.coaxial_atlas();
    let bvh = model.tess_bvh().bvh();
    let frame = &setup.frame;
    let vise_top_z = setup.workholding.vise_top_z_mm;
    let [bsx, bsy, bsz] = setup.stock.bounding_size_mm();
    let riser_h = setup.workholding.riser_height_mm;
    let part_diag = model.mass_and_frame().local_aabb_mm.diagonal().max(10.0);

    let mut warnings = Vec::new();
    let mut covered_faces: HashSet<u32> = HashSet::new();
    let mut bottom_clamped_faces: HashSet<u32> = HashSet::new();

    // 1. Identify bottom-clamped faces and accessible planar candidates in O(F).
    let mut planar_candidates: Vec<(u32, [f64; 3], f64)> = Vec::new();
    for f in &topo.faces {
        let fid = f.id.0;
        let c_op1 = frame.point_to_op1(f.centroid_mm);
        let n_op1 = unit3(frame.dir_to_op1(f.outward_normal)).unwrap_or([0.0, 0.0, 1.0]);

        // Faces on the clamped bottom of the part cannot be machined in Op 1.
        if n_op1[2] < -0.75 && c_op1[2] <= setup.frame.part_bounds_op1[0][2] + 1.5 {
            bottom_clamped_faces.insert(fid);
            continue;
        }
        if c_op1[2] <= vise_top_z + 0.25 {
            bottom_clamped_faces.insert(fid);
            continue;
        }

        if f.surface_class == SurfaceClass::Plane && f.area_mm2 >= 1.5 && n_op1[2] >= -0.35 {
            let snapped = snap_direction(n_op1);
            if let Some(sol) = solve_rotary_for_axis(snapped, &req.machine, None) {
                if workplane_fits_travels(bsx, bsy, bsz, riser_h, &sol, &req.machine.travels_mm) {
                    planar_candidates.push((fid, snapped, f.area_mm2));
                }
            }
        }
    }

    // 2. Harvest accessible internal cylindrical holes from Tier 0 CoaxialAtlas in O(H log T).
    let mut hole_candidates: Vec<HoleCandidate> = Vec::new();
    let mut ignore_mask = vec![false; topo.faces.len()];
    for fam in &atlas.families {
        let Some(axis_part) = unit3(fam.direction) else {
            continue;
        };
        let axis_op1 = unit3(frame.dir_to_op1(axis_part)).unwrap_or([0.0, 0.0, 1.0]);

        for bucket in &fam.radius_buckets {
            if bucket.material_side != MaterialSide::Internal
                || bucket.combined_angular_span_deg < 180.0
            {
                continue;
            }
            let dia = 2.0 * bucket.radius_mm;
            let depth = (bucket.axial_range_mm[1] - bucket.axial_range_mm[0]).abs();
            if !(1.5..=80.0).contains(&dia) || depth < 0.8 {
                continue;
            }

            // Endpoints along the coaxial line in part coordinates.
            let p_lo_part = [
                fam.origin[0] + axis_part[0] * bucket.axial_range_mm[0],
                fam.origin[1] + axis_part[1] * bucket.axial_range_mm[0],
                fam.origin[2] + axis_part[2] * bucket.axial_range_mm[0],
            ];
            let p_hi_part = [
                fam.origin[0] + axis_part[0] * bucket.axial_range_mm[1],
                fam.origin[1] + axis_part[1] * bucket.axial_range_mm[1],
                fam.origin[2] + axis_part[2] * bucket.axial_range_mm[1],
            ];

            for &fid in &bucket.face_ids {
                if let Some(slot) = ignore_mask.get_mut(fid.index()) {
                    *slot = true;
                }
            }

            // Evaluate both approach ends (+axis_op1 entering at p_hi, -axis_op1 entering at p_lo).
            let ends = [
                (p_hi_part, axis_part, axis_op1),
                (
                    p_lo_part,
                    [-axis_part[0], -axis_part[1], -axis_part[2]],
                    [-axis_op1[0], -axis_op1[1], -axis_op1[2]],
                ),
            ];
            let mut chosen_end: Option<([f64; 3], [f64; 3], bool)> = None;
            let mut open_ends = 0usize;

            for (pt_part, dir_part, dir_op1) in ends {
                let pt_op1 = frame.point_to_op1(pt_part);
                let dir_snapped = snap_direction(dir_op1);
                if pt_op1[2] <= vise_top_z + 1.0 || dir_snapped[2] < -0.25 {
                    continue;
                }
                let Some(sol) = solve_rotary_for_axis(dir_snapped, &req.machine, None) else {
                    continue;
                };
                if !workplane_fits_travels(bsx, bsy, bsz, riser_h, &sol, &req.machine.travels_mm) {
                    continue;
                }

                // BVH ray visibility check along tool approach from just outside the hole opening.
                let ray_origin = [
                    pt_part[0] + dir_part[0] * 0.6,
                    pt_part[1] + dir_part[1] * 0.6,
                    pt_part[2] + dir_part[2] * 0.6,
                ];
                let blocked = bvh
                    .ray_cast_masked(ray_origin, dir_part, 0.2, part_diag, &ignore_mask)
                    .is_some();
                if !blocked {
                    open_ends += 1;
                    // Prefer the end pointing more upward (+Z) for higher rigidity.
                    let replace = chosen_end.is_none_or(|(_, prev_d, _)| dir_snapped[2] > prev_d[2]);
                    if replace {
                        chosen_end = Some((pt_op1, dir_snapped, false));
                    }
                }
            }

            for &fid in &bucket.face_ids {
                if let Some(slot) = ignore_mask.get_mut(fid.index()) {
                    *slot = false;
                }
            }

            if let Some((entry_op1, approach_op1, _)) = chosen_end {
                let bottom_z = entry_op1[2] - approach_op1[2] * depth;
                if bottom_z > vise_top_z + 0.8 {
                    hole_candidates.push(HoleCandidate {
                        entry_op1,
                        approach_op1,
                        diameter_mm: dia,
                        depth_mm: depth,
                        through: open_ends >= 2,
                        face_ids: bucket.face_ids.iter().map(|f| f.0).collect(),
                    });
                }
            }
        }
    }

    // 3. Area-weighted spherical clustering (always seeding +Z top plane first).
    let top_sol = solve_rotary_for_axis([0.0, 0.0, 1.0], &req.machine, Some(0.0))
        .unwrap_or(RotarySolution {
            tilt_a_deg: 0.0,
            tilt_b_deg: 0.0,
            rotate_c_deg: 0.0,
            u_axis: [1.0, 0.0, 0.0],
            v_axis: [0.0, 1.0, 0.0],
            w_axis: [0.0, 0.0, 1.0],
        });

    let mut clusters: Vec<PlaneCluster> = vec![PlaneCluster {
        is_top: true,
        normal_sum: [0.0, 0.0, 1.0],
        weight_sum: 1.0,
        unit_normal: [0.0, 0.0, 1.0],
        solution: top_sol,
        planar_faces: Vec::new(),
        holes: Vec::new(),
    }];

    // Sort planar faces descending by area so dominant datum faces seed clusters first.
    planar_candidates.sort_by(|a, b| b.2.total_cmp(&a.2));

    let max_planes = req.max_workplanes.max(1);
    for (fid, dir, area) in &planar_candidates {
        if let Some(cl) = clusters
            .iter_mut()
            .find(|c| dot3(c.unit_normal, *dir) >= CLUSTER_MERGE_COS)
        {
            cl.planar_faces.push(*fid);
            if !cl.is_top {
                cl.normal_sum[0] += dir[0] * *area;
                cl.normal_sum[1] += dir[1] * *area;
                cl.normal_sum[2] += dir[2] * *area;
                cl.weight_sum += *area;
                if let Some(u) = unit3(cl.normal_sum) {
                    let snapped = snap_direction(u);
                    if let Some(sol) = solve_rotary_for_axis(snapped, &req.machine, None) {
                        cl.unit_normal = sol.w_axis;
                        cl.solution = sol;
                    }
                }
            }
        } else if clusters.len() < max_planes {
            if let Some(sol) = solve_rotary_for_axis(*dir, &req.machine, None) {
                clusters.push(PlaneCluster {
                    is_top: false,
                    normal_sum: [dir[0] * *area, dir[1] * *area, dir[2] * *area],
                    weight_sum: *area,
                    unit_normal: sol.w_axis,
                    solution: sol,
                    planar_faces: vec![*fid],
                    holes: Vec::new(),
                });
            }
        }
    }

    // Assign holes to matching clusters (or create a new tilted cluster if budget permits).
    hole_candidates.sort_by(|a, b| b.diameter_mm.total_cmp(&a.diameter_mm));
    for hole in hole_candidates {
        if let Some(cl) = clusters
            .iter_mut()
            .find(|c| dot3(c.unit_normal, hole.approach_op1) >= CLUSTER_MERGE_COS)
        {
            cl.holes.push(hole);
        } else if clusters.len() < max_planes {
            if let Some(sol) = solve_rotary_for_axis(hole.approach_op1, &req.machine, None) {
                clusters.push(PlaneCluster {
                    is_top: false,
                    normal_sum: hole.approach_op1,
                    weight_sum: 25.0,
                    unit_normal: sol.w_axis,
                    solution: sol,
                    planar_faces: Vec::new(),
                    holes: vec![hole],
                });
            }
        }
    }

    // Order tilted clusters cleanly: +Z top first, then ascending tilt magnitude, then C angle.
    let top_cluster = clusters.remove(0);
    clusters.sort_by(|a, b| {
        let ta = a.solution.tilt_a_deg.abs() + a.solution.tilt_b_deg.abs();
        let tb = b.solution.tilt_a_deg.abs() + b.solution.tilt_b_deg.abs();
        ta.total_cmp(&tb)
            .then_with(|| a.solution.rotate_c_deg.total_cmp(&b.solution.rotate_c_deg))
    });
    clusters.insert(0, top_cluster);

    // 4. Generate ClearNC 3+2 operations per workplane.
    let mut work_planes: Vec<Mill5WorkPlane> = Vec::new();
    let mut contours: Vec<Mill5Contour2D> = Vec::new();
    let mut point_sets: Vec<Mill5Points2D> = Vec::new();
    let mut contour_seq = 0usize;
    let mut points_seq = 0usize;

    for (wp_idx, cl) in clusters.into_iter().enumerate() {
        let sol = cl.solution;
        let (u, v, w) = (sol.u_axis, sol.v_axis, sol.w_axis);

        // Determine workplane origin in Op 1 global coords.
        let origin_mm = if cl.is_top {
            [0.0, 0.0, 0.0]
        } else {
            compute_tilted_origin(model, setup, &cl, u, v, w)
        };

        let label = if cl.is_top {
            "Top (+Z)".to_string()
        } else {
            format_workplane_label(wp_idx, sol)
        };

        let mut ops: Vec<Mill5Op> = Vec::new();
        let mut wp_faces: Vec<u32> = Vec::new();

        // A) Top plane facing & outer stock roughing above vise_top_z.
        if cl.is_top {
            if req.top_allowance_mm >= 0.2 {
                if let Some(fm) = tooling.select_face_mill(bsx.min(bsy)) {
                    let ap = req.top_allowance_mm.min(2.5);
                    let ae = (fm.diameter_mm * 0.68).clamp(4.0, fm.diameter_mm * 0.8);
                    let cut = tooling.resolve_cutting_params(&fm, ap, ae, false);
                    ops.push(Mill5Op::FaceMill {
                        tool: fm.id.clone(),
                        rpm: cut.rpm,
                        feed_mm_min: cut.feed_mm_min,
                        z_top: 0.0,
                        z_bottom: r4(-req.top_allowance_mm),
                        step_down_mm: r4(ap),
                        step_over_mm: cut.step_over_mm,
                        boundary_contour: None,
                        coolant: fm.coolant_type.clone(),
                    });
                }
            }

            // Outer profile pass for prismatic stock above vise_top_z (safe margin).
            if matches!(
                setup.stock,
                Mill5StockSpec::Block { .. } | Mill5StockSpec::DovetailBlock { .. }
            ) {
                let part_min = frame.part_bounds_op1[0];
                let part_max = frame.part_bounds_op1[1];
                let z_top = r4(-req.top_allowance_mm);
                let z_safe_floor = r4((vise_top_z + 1.5).max(part_min[2]));
                let prof_depth = (z_top - z_safe_floor).max(0.0);
                if prof_depth >= 1.0 && req.stock_allowance_mm >= 0.5 {
                    let max_em = ((bsx.min(bsy)) * 0.22).clamp(6.0, 16.0);
                    if let Some(em) = tooling.select_flat_end_mill(
                        max_em,
                        prof_depth.min(24.0),
                        prof_depth.min(36.0),
                        true,
                    ) {
                        let max_allowed = (em.flute_len_mm - 0.5)
                            .min(em.reach_mm - (-z_top).max(0.0) - 0.5)
                            .max(0.0);
                        let actual_depth = prof_depth.min(max_allowed);
                        if actual_depth >= 1.0 {
                            let z_bot = r4(z_top - actual_depth);
                            if z_bot > vise_top_z + 0.8 {
                                contour_seq += 1;
                                let cid = format!("outer_profile_{contour_seq}");
                                let verts = rect_contour_ccw(
                                    part_min[0],
                                    part_min[1],
                                    part_max[0],
                                    part_max[1],
                                );
                                contours.push(Mill5Contour2D {
                                    id: cid.clone(),
                                    vertices: verts,
                                });
                                let ap = (em.diameter_mm * 0.45).clamp(1.0, actual_depth);
                                let ae = em.diameter_mm * 0.35;
                                let cut = tooling.resolve_cutting_params(&em, ap, ae, false);
                                ops.push(Mill5Op::ProfileOutside {
                                    tool: em.id.clone(),
                                    rpm: cut.rpm,
                                    feed_mm_min: cut.feed_mm_min,
                                    plunge_feed_mm_min: cut.plunge_feed_mm_min,
                                    z_top,
                                    z_bottom: z_bot,
                                    step_down_mm: cut.step_down_mm,
                                    contour_id: cid,
                                    finish_allowance_mm: 0.0,
                                    coolant: em.coolant_type.clone(),
                                });
                            }
                        }
                    }
                }
            }
        }

        // B) Planar pockets / recessed planar features on this workplane.
        // Cap per-plane pockets so huge faceted models stay crisp and fast.
        let mut pockets_emitted = 0usize;
        let max_pockets_per_plane = 8usize;
        for &fid in &cl.planar_faces {
            let face = topo.face(FaceId(fid));
            let c_op1 = frame.point_to_op1(face.centroid_mm);
            let local_z = dot3(sub3(c_op1, origin_mm), w);

            // Faces flush with top of part are already covered by facing / outer profiling.
            if cl.is_top && (local_z + req.top_allowance_mm).abs() <= 0.35 {
                covered_faces.insert(fid);
                wp_faces.push(fid);
                continue;
            }

            if pockets_emitted >= max_pockets_per_plane {
                continue;
            }

            // Determine cut depth relative to workplane origin (z_top = 0 or top_allowance on +Z).
            let z_top = if cl.is_top {
                r4(-req.top_allowance_mm)
            } else {
                0.0
            };
            let cut_depth = z_top - local_z;
            if cut_depth < 0.35 || cut_depth > 80.0 {
                // Coplanar outer pad on a tilted face: mark as indexed coverage if shallow.
                if cut_depth.abs() <= 0.35 {
                    covered_faces.insert(fid);
                    wp_faces.push(fid);
                }
                continue;
            }

            // Extract exact 2D outer loop contour in workplane (u, v) coordinates.
            let Some(outer_loop) = face.loops.iter().find(|l| l.is_outer) else {
                continue;
            };
            let Some((verts, min_span, max_span, area_2d)) =
                extract_loop_2d(face, outer_loop, topo, frame, origin_mm, u, v)
            else {
                continue;
            };
            if verts.len() < 3 || area_2d < 6.0 || min_span < 3.0 {
                continue;
            }

            // Ensure every vertex (accounting for cutter radius on tilted planes) stays strictly
            // above vise_top_z + 2.0mm in global Op 1 Z (`CNC-SIM02` vise jaw clearance).
            let contour_min_global_z = verts
                .iter()
                .map(|pt| {
                    let z_a = origin_mm[2] + u[2] * pt.x + v[2] * pt.y + w[2] * local_z;
                    let z_b = origin_mm[2] + u[2] * pt.x + v[2] * pt.y + w[2] * z_top;
                    z_a.min(z_b)
                })
                .fold(f64::INFINITY, f64::min);
            if contour_min_global_z <= vise_top_z + 2.5 {
                continue;
            }

            // Size end mill to fit inside the narrowest span (leaving room for helical entry + offset).
            let max_tool_dia = (min_span * 0.55).clamp(2.0, 16.0);
            let Some(em) = tooling.select_flat_end_mill(max_tool_dia, cut_depth, cut_depth, false)
            else {
                continue;
            };
            let radial_z_drop = if cl.is_top {
                0.0
            } else {
                0.5 * em.diameter_mm
            };
            if contour_min_global_z - radial_z_drop - 2.0 < vise_top_z {
                continue;
            }
            let total_immersion = (-local_z).max(cut_depth);
            if cut_depth > em.flute_len_mm - 0.5
                || total_immersion > em.reach_mm - 0.5
                || em.diameter_mm >= min_span * 0.85
            {
                continue;
            }

            let mut verts = verts;
            linearize_near_tool_radius_arcs(&mut verts, 0.5 * em.diameter_mm);

            contour_seq += 1;
            let cid = format!("wp{}_pkt_{contour_seq}", wp_idx + 1);
            contours.push(Mill5Contour2D {
                id: cid.clone(),
                vertices: verts,
            });

            let ap = (em.diameter_mm * 0.45).clamp(0.5, cut_depth.min(em.flute_len_mm * 0.7));
            let ae = (em.diameter_mm * 0.45).clamp(0.5, em.diameter_mm * 0.65);
            let cut = tooling.resolve_cutting_params(&em, ap, ae, false);

            let is_slot = max_span / min_span.max(1e-3) >= 3.2 && min_span <= em.diameter_mm * 1.45;
            if is_slot {
                ops.push(Mill5Op::Slot {
                    tool: em.id.clone(),
                    rpm: cut.rpm,
                    feed_mm_min: cut.feed_mm_min,
                    plunge_feed_mm_min: cut.plunge_feed_mm_min,
                    z_top,
                    z_bottom: r4(local_z),
                    step_down_mm: cut.step_down_mm,
                    contour_id: cid.clone(),
                    width_mm: r4(min_span),
                    coolant: em.coolant_type.clone(),
                });
            } else {
                // Collect protruding island inner loops if present.
                let mut island_ids = Vec::new();
                for lp in face
                    .loops
                    .iter()
                    .filter(|l| !l.is_outer && l.role == LoopRole::ProtrudingIsland)
                {
                    if let Some((mut iv, imin, _, iarea)) =
                        extract_loop_2d(face, lp, topo, frame, origin_mm, u, v)
                    {
                        if iv.len() >= 3 && iarea >= 4.0 && imin >= 2.0 {
                            linearize_near_tool_radius_arcs(&mut iv, 0.5 * em.diameter_mm);
                            contour_seq += 1;
                            let iid = format!("wp{}_isl_{contour_seq}", wp_idx + 1);
                            contours.push(Mill5Contour2D {
                                id: iid.clone(),
                                vertices: iv,
                            });
                            island_ids.push(iid);
                        }
                    }
                }
                ops.push(Mill5Op::Pocket {
                    tool: em.id.clone(),
                    rpm: cut.rpm,
                    feed_mm_min: cut.feed_mm_min,
                    plunge_feed_mm_min: cut.plunge_feed_mm_min,
                    z_top,
                    z_bottom: r4(local_z),
                    step_down_mm: cut.step_down_mm,
                    step_over_mm: cut.step_over_mm,
                    contour_id: cid.clone(),
                    island_contour_ids: island_ids,
                    finish_allowance_mm: 0.0,
                    entry: "helix".to_string(),
                    coolant: em.coolant_type.clone(),
                });
            }

            // Optional top edge break on clean planar pocket openings (with vise + reach check).
            if pockets_emitted == 0 && min_span >= 12.0 {
                if let Some(ch) = tooling.select_chamfer_mill(0.5) {
                    let ch_rad_drop = if cl.is_top {
                        0.0
                    } else {
                        0.5 * ch.diameter_mm
                    };
                    let z_top_abs = (-z_top).max(0.0);
                    if contour_min_global_z - ch_rad_drop - 2.0 >= vise_top_z
                        && z_top_abs + 0.5 <= ch.flute_len_mm - 0.5
                        && z_top_abs + 0.5 <= ch.reach_mm - 1.0
                    {
                        let ch_cut = tooling.resolve_cutting_params(&ch, 0.5, 0.5, true);
                        ops.push(Mill5Op::EdgeBreak {
                            tool: ch.id.clone(),
                            rpm: ch_cut.rpm,
                            feed_mm_min: ch_cut.feed_mm_min,
                            z_face: z_top,
                            size_mm: 0.5,
                            side: "inside".to_string(),
                            contour_id: cid,
                            coolant: ch.coolant_type.clone(),
                        });
                    }
                }
            }

            covered_faces.insert(fid);
            wp_faces.push(fid);
            pockets_emitted += 1;
        }

        // C) Hole drilling / helical circle-milling grouped by (diameter, z_top, depth).
        let mut hole_groups: BTreeMap<(i64, i64, i64), Vec<(f64, f64, HoleCandidate)>> =
            BTreeMap::new();
        for h in &cl.holes {
            let rel = sub3(h.entry_op1, origin_mm);
            let lx = dot3(rel, u);
            let ly = dot3(rel, v);
            let lz = dot3(rel, w);
            // Clamp local z_top <= 0.0 so drill starts on/below the workplane surface.
            let z_top = lz.min(0.0);
            let depth = h.depth_mm.clamp(1.0, 80.0);
            let key = (
                (h.diameter_mm * 10.0).round() as i64,
                (z_top * 2.0).round() as i64,
                (depth * 2.0).round() as i64,
            );
            hole_groups.entry(key).or_default().push((lx, ly, h.clone()));
        }

        for ((_, _, _), group) in hole_groups {
            let dia = group[0].2.diameter_mm;
            let raw_depth = group[0].2.depth_mm;
            let through = group.iter().any(|(_, _, h)| h.through);
            let min_lz = group
                .iter()
                .map(|(_, _, h)| dot3(sub3(h.entry_op1, origin_mm), w).min(0.0))
                .fold(f64::INFINITY, f64::min);
            // On +Z top plane, only drill holes whose opening is exposed at the faced top surface
            // (deeply recessed holes below uncut stock would rapid/shank-collide in 3D stock).
            // On tilted planes, start drilling from outer stock surface `z_top = 0.0` if the hole
            // opening sits within a modest stock-allowance lead of the outer stock boundary.
            let (z_top, effective_depth) = if cl.is_top {
                let top_surf = r4(-req.top_allowance_mm);
                if min_lz < top_surf - 0.5 {
                    warnings.push(format!(
                        "Skipped recessed +Z hole group (dia={dia:.1}mm, entry Z={min_lz:.1}mm below uncut stock top {top_surf:.1}mm)."
                    ));
                    continue;
                }
                (top_surf, raw_depth)
            } else {
                let stock_lead = (0.0 - min_lz).max(0.0);
                if stock_lead > req.stock_allowance_mm + 8.0 {
                    warnings.push(format!(
                        "Skipped deeply recessed tilted hole group on '{}' (dia={dia:.1}mm, stock lead {stock_lead:.1}mm).",
                        label
                    ));
                    continue;
                }
                (0.0, raw_depth + stock_lead)
            };

            // Deduplicate coincident hole centers within 0.2mm.
            let mut pts: Vec<[f64; 2]> = Vec::new();
            for (lx, ly, _) in &group {
                if !pts
                    .iter()
                    .any(|p| (p[0] - *lx).hypot(p[1] - *ly) <= 0.2)
                {
                    pts.push([r4(*lx), r4(*ly)]);
                }
            }
            if pts.is_empty() {
                continue;
            }

            // Ensure total immersion from workplane Z=0 stays strictly within tool reach & flute_len
            // so ClearNC CNC-5X03, CNC-SIM01, and CNC-SIM03 never trigger.
            let z_top_abs = (-z_top).max(0.0);

            if let Some(drill) = tooling.select_twist_drill(dia, effective_depth) {
                let max_d = drill.max_depth_mm.unwrap_or(drill.flute_len_mm);
                let max_imm = (drill.reach_mm - z_top_abs - 1.0)
                    .min(drill.flute_len_mm - z_top_abs - 0.5)
                    .min(max_d - 0.5);
                if max_imm < 1.5 {
                    continue;
                }
                let depth = r4(effective_depth.min(max_imm).max(1.0));
                if z_top_abs + depth > drill.reach_mm - 0.5
                    || z_top_abs + depth > drill.flute_len_mm - 0.2
                {
                    continue;
                }

                // Verify global Op 1 Z (accounting for drill radius on tilted planes) clears vise_top_z.
                let hole_rad_drop = if cl.is_top { 0.0 } else { 0.5 * dia };
                let min_global_hole_z = pts
                    .iter()
                    .map(|p| {
                        let z_e = origin_mm[2] + u[2] * p[0] + v[2] * p[1] + w[2] * z_top;
                        let z_b = origin_mm[2] + u[2] * p[0] + v[2] * p[1] + w[2] * (z_top - depth);
                        z_e.min(z_b)
                    })
                    .fold(f64::INFINITY, f64::min);
                if min_global_hole_z - hole_rad_drop - 2.0 < vise_top_z {
                    continue;
                }

                points_seq += 1;
                let pid = format!("wp{}_holes_{points_seq}", wp_idx + 1);
                point_sets.push(Mill5Points2D {
                    id: pid.clone(),
                    points: pts,
                });

                if let Some(spot) = tooling.select_spot_drill(dia) {
                    let spot_depth = r4((dia * 0.35).clamp(1.0, 2.5));
                    if z_top_abs + spot_depth <= spot.reach_mm - 1.0
                        && z_top_abs + spot_depth <= spot.flute_len_mm - 0.5
                    {
                        let s_cut =
                            tooling.resolve_cutting_params(&spot, 1.5, spot.diameter_mm, false);
                        ops.push(Mill5Op::SpotDrill {
                            tool: spot.id.clone(),
                            rpm: s_cut.rpm,
                            feed_mm_min: s_cut.feed_mm_min,
                            z_top,
                            depth_mm: spot_depth,
                            points_id: pid.clone(),
                            dwell_s: Some(0.2),
                            coolant: spot.coolant_type.clone(),
                        });
                    }
                }

                let d_cut = tooling.resolve_cutting_params(&drill, depth, dia, false);
                let peck = (depth > dia * 2.2).then_some(r4((dia * 1.5).clamp(2.0, 8.0)));
                ops.push(Mill5Op::Drill {
                    tool: drill.id.clone(),
                    rpm: d_cut.rpm,
                    feed_mm_min: d_cut.feed_mm_min,
                    z_top,
                    depth_mm: depth,
                    peck_mm: peck,
                    through,
                    points_id: pid,
                    coolant: drill.coolant_type.clone(),
                });

                for (_, _, h) in &group {
                    for &fid in &h.face_ids {
                        covered_faces.insert(fid);
                        wp_faces.push(fid);
                    }
                }
            } else if dia >= 4.0 {
                // Helical circle_mill when no exact twist drill diameter fits.
                let max_em = (dia * 0.68).clamp(2.0, 16.0);
                if let Some(em) =
                    tooling.select_flat_end_mill(max_em, effective_depth, effective_depth, false)
                {
                    let max_imm = (em.reach_mm - z_top_abs - 1.0)
                        .min(em.flute_len_mm - z_top_abs - 0.5);
                    if max_imm < 1.5 {
                        continue;
                    }
                    let depth = r4(effective_depth.min(max_imm).max(1.0));
                    let ap = (em.diameter_mm * 0.35).clamp(0.5, depth);
                    let cut = tooling.resolve_cutting_params(&em, ap, em.diameter_mm * 0.3, false);
                    let mut emitted_any = false;
                    let hole_rad_drop = if cl.is_top { 0.0 } else { 0.5 * dia };
                    for center in pts.into_iter().take(16) {
                        let z_e = origin_mm[2]
                            + u[2] * center[0]
                            + v[2] * center[1]
                            + w[2] * z_top;
                        let z_b = origin_mm[2]
                            + u[2] * center[0]
                            + v[2] * center[1]
                            + w[2] * (z_top - depth);
                        if z_e.min(z_b) - hole_rad_drop - 2.0 < vise_top_z {
                            continue;
                        }
                        ops.push(Mill5Op::CircleMill {
                            tool: em.id.clone(),
                            rpm: cut.rpm,
                            feed_mm_min: cut.feed_mm_min,
                            plunge_feed_mm_min: cut.plunge_feed_mm_min,
                            center,
                            diameter_mm: r4(dia),
                            z_top,
                            z_bottom: r4(z_top - depth),
                            step_down_mm: cut.step_down_mm,
                            coolant: em.coolant_type.clone(),
                        });
                        emitted_any = true;
                    }
                    if emitted_any {
                        for (_, _, h) in &group {
                            for &fid in &h.face_ids {
                                covered_faces.insert(fid);
                                wp_faces.push(fid);
                            }
                        }
                    }
                }
            }
        }

        if !ops.is_empty() {
            wp_faces.sort_unstable();
            wp_faces.dedup();
            work_planes.push(Mill5WorkPlane {
                label,
                tilt_a_deg: sol.tilt_a_deg,
                tilt_b_deg: sol.tilt_b_deg,
                rotate_c_deg: sol.rotate_c_deg,
                origin_mm: [r4(origin_mm[0]), r4(origin_mm[1]), r4(origin_mm[2])],
                tool_axis: [r4(w[0]), r4(w[1]), r4(w[2])],
                u_axis: [r4(u[0]), r4(u[1]), r4(u[2])],
                v_axis: [r4(v[0]), r4(v[1]), r4(v[2])],
                is_top_plane: cl.is_top,
                source_face_ids: wp_faces,
                operations: ops,
            });
        }
    }

    if work_planes.is_empty() {
        warnings.push(
            "No discrete 3+2 indexed planar pockets or drills were generated; relying on top facing / simultaneous 5-axis finishing."
                .to_string(),
        );
    }

    IndexedPlanOutput {
        work_planes,
        contours,
        point_sets,
        covered_faces,
        bottom_clamped_faces,
        warnings,
    }
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn snap_direction(v: [f64; 3]) -> [f64; 3] {
    for axis in [
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
    ] {
        if dot3(v, axis) >= CARDINAL_SNAP_COS {
            return axis;
        }
    }
    v
}

fn workplane_fits_travels(
    sx: f64,
    sy: f64,
    sz: f64,
    riser_h: f64,
    sol: &RotarySolution,
    travels: &[f64; 3],
) -> bool {
    let span = tilted_bbox_machine_span(
        -0.5 * sx,
        0.5 * sx,
        -0.5 * sy,
        0.5 * sy,
        -(sz + riser_h),
        0.0,
        sol.tilt_a_deg,
        sol.tilt_b_deg,
        sol.rotate_c_deg,
    );
    span[0] <= travels[0] - 1.0 && span[1] <= travels[1] - 1.0 && span[2] <= travels[2] - 1.0
}

fn compute_tilted_origin(
    model: &Arc<MfgPartModel>,
    setup: &Op1Setup,
    cl: &PlaneCluster,
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3],
) -> [f64; 3] {
    let topo = model.topology();
    let frame = &setup.frame;
    let [sx, sy, sz] = setup.stock.bounding_size_mm();

    // Outer stock projection along +w (so local z = 0 sits cleanly at the outer stock surface).
    let mut stock_w_max = f64::NEG_INFINITY;
    for &x in &[-0.5 * sx, 0.5 * sx] {
        for &y in &[-0.5 * sy, 0.5 * sy] {
            for &z in &[-sz, 0.0] {
                stock_w_max = stock_w_max.max(dot3([x, y, z], w));
            }
        }
    }

    // Average (u, v) centroid of cluster features.
    let mut sum_u = 0.0;
    let mut sum_v = 0.0;
    let mut count = 0usize;
    for &fid in &cl.planar_faces {
        let c = frame.point_to_op1(topo.face(FaceId(fid)).centroid_mm);
        sum_u += dot3(c, u);
        sum_v += dot3(c, v);
        count += 1;
    }
    for h in &cl.holes {
        sum_u += dot3(h.entry_op1, u);
        sum_v += dot3(h.entry_op1, v);
        count += 1;
    }
    let (cu, cv) = if count > 0 {
        (sum_u / count as f64, sum_v / count as f64)
    } else {
        (0.0, 0.0)
    };

    [
        u[0] * cu + v[0] * cv + w[0] * stock_w_max,
        u[1] * cu + v[1] * cv + w[1] * stock_w_max,
        u[2] * cu + v[2] * cv + w[2] * stock_w_max,
    ]
}

fn format_workplane_label(idx: usize, sol: RotarySolution) -> String {
    if sol.tilt_b_deg.abs() > 1e-3 {
        format!(
            "Index {} (B{:.1} C{:.1})",
            idx, sol.tilt_b_deg, sol.rotate_c_deg
        )
    } else {
        format!(
            "Index {} (A{:.1} C{:.1})",
            idx, sol.tilt_a_deg, sol.rotate_c_deg
        )
    }
}

fn rect_contour_ccw(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<ClearncVertex2D> {
    vec![
        ClearncVertex2D {
            x: r4(x0),
            y: r4(y0),
            bulge: None,
        },
        ClearncVertex2D {
            x: r4(x1),
            y: r4(y0),
            bulge: None,
        },
        ClearncVertex2D {
            x: r4(x1),
            y: r4(y1),
            bulge: None,
        },
        ClearncVertex2D {
            x: r4(x0),
            y: r4(y1),
            bulge: None,
        },
    ]
}

/// Extract an ordered closed 2D contour (`ClearncVertex2D` with analytical circular-arc `bulge`)
/// from a planar face's `MfgLoop` in workplane `(u, v)` coordinates.
fn extract_loop_2d(
    _face: &MfgFace,
    lp: &MfgLoop,
    topo: &d2cnc_mfg_model::FaceAdjacencyGraph,
    frame: &crate::frame_stock::Op1Frame,
    origin_mm: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
) -> Option<(Vec<ClearncVertex2D>, f64, f64, f64)> {
    if lp.edge_ids.is_empty() {
        return None;
    }

    let proj = |p_part: [f64; 3]| -> [f64; 2] {
        let p = frame.point_to_op1(p_part);
        let rel = sub3(p, origin_mm);
        [dot3(rel, u), dot3(rel, v)]
    };

    // Single closed circular edge -> exact 2-vertex circle with bulge = 1.0 (two 180° CCW arcs).
    if lp.edge_ids.len() == 1 {
        let e = topo.edge(lp.edge_ids[0]);
        if e.curve_class == CurveClass::Circle {
            if let (Some(center_part), Some(rad)) = (e.center, e.radius_mm) {
                if rad >= 1.0 {
                    let c = proj(center_part);
                    let verts = vec![
                        ClearncVertex2D {
                            x: r4(c[0] + rad),
                            y: r4(c[1]),
                            bulge: Some(1.0),
                        },
                        ClearncVertex2D {
                            x: r4(c[0] - rad),
                            y: r4(c[1]),
                            bulge: Some(1.0),
                        },
                    ];
                    let dia = 2.0 * rad;
                    return Some((verts, dia, dia, PI * rad * rad));
                }
            }
        }
        return None;
    }

    // Chain edges into a closed 2D polyline with exact circular-arc bulge = tan(sweep/4).
    let mut segs: Vec<([f64; 2], [f64; 2], Option<[f64; 2]>, bool)> =
        Vec::with_capacity(lp.edge_ids.len());
    for &eid in &lp.edge_ids {
        let e = topo.edge(eid);
        if e.degenerated || e.length_mm < 1e-4 {
            continue;
        }
        let s = proj(e.start);
        let t = proj(e.end);
        let mid = proj(e.mid);
        let is_arc = e.curve_class == CurveClass::Circle && e.radius_mm.is_some();
        segs.push((s, t, is_arc.then_some(mid), is_arc));
    }
    if segs.len() < 2 {
        return None;
    }

    // Greedy chain ordering from segment 0.
    let mut used = vec![false; segs.len()];
    let mut ordered: Vec<([f64; 2], [f64; 2], Option<[f64; 2]>)> = Vec::with_capacity(segs.len());
    used[0] = true;
    ordered.push((segs[0].0, segs[0].1, segs[0].2));

    for _ in 1..segs.len() {
        let cur_end = ordered.last().unwrap().1;
        let mut best: Option<(usize, bool, f64)> = None;
        for (i, (s, t, _, _)) in segs.iter().enumerate() {
            if used[i] {
                continue;
            }
            let d_fwd = (s[0] - cur_end[0]).hypot(s[1] - cur_end[1]);
            let d_rev = (t[0] - cur_end[0]).hypot(t[1] - cur_end[1]);
            if d_fwd <= d_rev {
                if best.is_none_or(|(_, _, bd)| d_fwd < bd) {
                    best = Some((i, false, d_fwd));
                }
            } else if best.is_none_or(|(_, _, bd)| d_rev < bd) {
                best = Some((i, true, d_rev));
            }
        }
        let Some((idx, rev, dist)) = best else {
            break;
        };
        if dist > 0.5 {
            break;
        }
        used[idx] = true;
        if rev {
            ordered.push((segs[idx].1, segs[idx].0, segs[idx].2));
        } else {
            ordered.push((segs[idx].0, segs[idx].1, segs[idx].2));
        }
    }

    if ordered.len() < 2 {
        return None;
    }

    let mut verts: Vec<ClearncVertex2D> = Vec::with_capacity(ordered.len());
    for (s, t, mid_opt) in &ordered {
        let bulge = mid_opt.and_then(|m| arc_bulge_from_3pts(*s, m, *t));
        verts.push(ClearncVertex2D {
            x: r4(s[0]),
            y: r4(s[1]),
            bulge: bulge.filter(|b| b.abs() >= 1e-3).map(r4),
        });
    }

    // Merge consecutive vertices closer than 0.5 mm (including wrap-around), remove near-collinear
    // straight-line vertices (< 3° turn), and linearize short/shallow arcs so ClearNC's pocket
    // offsetter never emits degenerate near-zero-chord G02/G03 arcs (`DEGENERATE_FULL_CIRCLE_ARC`).
    if verts.len() >= 3 {
        let mut cleaned: Vec<ClearncVertex2D> = Vec::with_capacity(verts.len());
        for v in verts {
            if let Some(prev) = cleaned.last_mut() {
                if (v.x - prev.x).hypot(v.y - prev.y) < 0.5 {
                    prev.bulge = None;
                    continue;
                }
            }
            cleaned.push(v);
        }
        while cleaned.len() >= 3 {
            let first = cleaned[0].clone();
            let last = cleaned.last().unwrap().clone();
            if (last.x - first.x).hypot(last.y - first.y) < 0.5 {
                cleaned.pop();
                if let Some(new_last) = cleaned.last_mut() {
                    new_last.bulge = None;
                }
            } else {
                break;
            }
        }
        if cleaned.len() < 3 {
            return None;
        }

        // Drop nearly-collinear straight vertices (< 3° bend) to prevent jagged micro-fillet offsets.
        let cos_collinear = 3.0_f64.to_radians().cos();
        let mut changed = true;
        let mut passes = 0;
        while changed && cleaned.len() > 3 && passes < 4 {
            changed = false;
            passes += 1;
            let mut next_pts: Vec<ClearncVertex2D> = Vec::with_capacity(cleaned.len());
            let n_c = cleaned.len();
            for i in 0..n_c {
                let prev = &cleaned[(i + n_c - 1) % n_c];
                let cur = &cleaned[i];
                let nxt = &cleaned[(i + 1) % n_c];
                if prev.bulge.is_none() && cur.bulge.is_none() {
                    let dx1 = cur.x - prev.x;
                    let dy1 = cur.y - prev.y;
                    let dx2 = nxt.x - cur.x;
                    let dy2 = nxt.y - cur.y;
                    let l1 = dx1.hypot(dy1);
                    let l2 = dx2.hypot(dy2);
                    if l1 > 1e-6 && l2 > 1e-6 {
                        let dot_n = (dx1 * dx2 + dy1 * dy2) / (l1 * l2);
                        if dot_n >= cos_collinear {
                            changed = true;
                            continue;
                        }
                    }
                }
                next_pts.push(cur.clone());
            }
            if next_pts.len() >= 3 {
                cleaned = next_pts;
            } else {
                break;
            }
        }

        // Linearize any remaining short or shallow arc segment (< 5° sweep, chord < 1.0 mm, sagitta < 0.015 mm).
        // tan(5° / 4) = 0.02182
        let min_bulge = (5.0_f64.to_radians() * 0.25).tan();
        let n_c = cleaned.len();
        for i in 0..n_c {
            if let Some(b) = cleaned[i].bulge {
                let a = &cleaned[i];
                let next = &cleaned[(i + 1) % n_c];
                let chord = (next.x - a.x).hypot(next.y - a.y);
                let ba = b.abs();
                let sagitta = 0.5 * chord * ba;
                let radius = if ba > 1e-9 {
                    (chord * (1.0 + b * b)) / (4.0 * ba)
                } else {
                    f64::INFINITY
                };
                if chord < 1.0
                    || ba < min_bulge
                    || sagitta < 0.015
                    || !radius.is_finite()
                    || radius > 5000.0
                    || (chord / radius.max(1e-6)) < 0.08
                {
                    cleaned[i].bulge = None;
                }
            }
        }
        verts = cleaned;
    }

    // Compute signed area and ensure CCW winding (positive area).
    let mut area2 = 0.0;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let n = verts.len();
    for i in 0..n {
        let a = &verts[i];
        let b = &verts[(i + 1) % n];
        area2 += a.x * b.y - b.x * a.y;
        min_x = min_x.min(a.x);
        max_x = max_x.max(a.x);
        min_y = min_y.min(a.y);
        max_y = max_y.max(a.y);
    }

    if area2 < 0.0 {
        d2cnc_mfg_model::reverse_contour_with_bulges(&mut verts);
    }

    let dx = (max_x - min_x).max(0.0);
    let dy = (max_y - min_y).max(0.0);
    let area = 0.5 * area2.abs();
    if dx < 1e-3 || dy < 1e-3 || area < 1e-3 {
        return None;
    }
    Some((verts, dx.min(dy), dx.max(dy), area))
}

/// Linearize contour arcs whose radius is near or below `tool_rad + 1.0 mm`, preventing
/// ClearNC's pocket/profile offsetter from collapsing the offset arc into a degenerate micro-arc.
fn linearize_near_tool_radius_arcs(verts: &mut [ClearncVertex2D], tool_rad: f64) {
    let n = verts.len();
    if n < 3 {
        return;
    }
    for i in 0..n {
        if let Some(b) = verts[i].bulge {
            let a = &verts[i];
            let next = &verts[(i + 1) % n];
            let chord = (next.x - a.x).hypot(next.y - a.y);
            let ba = b.abs();
            let radius = if ba > 1e-9 {
                (chord * (1.0 + b * b)) / (4.0 * ba)
            } else {
                f64::INFINITY
            };
            if radius <= tool_rad + 1.2 || (radius - tool_rad).abs() <= 1.2 {
                verts[i].bulge = None;
            }
        }
    }
}

/// Analytical circular-arc bulge `tan(sweep / 4)` from start, midpoint-on-arc, and end points.
fn arc_bulge_from_3pts(s: [f64; 2], m: [f64; 2], e: [f64; 2]) -> Option<f64> {
    let ax = s[0];
    let ay = s[1];
    let bx = m[0];
    let by = m[1];
    let cx = e[0];
    let cy = e[1];
    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if d.abs() < 1e-8 {
        return None;
    }
    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;

    let a_s = (ay - uy).atan2(ax - ux);
    let a_m = (by - uy).atan2(bx - ux);
    let a_e = (cy - uy).atan2(cx - ux);

    // Check CCW sweep from s -> e containing m.
    let ccw_sm = (a_m - a_s).rem_euclid(2.0 * PI);
    let ccw_se = (a_e - a_s).rem_euclid(2.0 * PI);
    let sweep = if ccw_sm < ccw_se {
        ccw_se
    } else {
        ccw_se - 2.0 * PI
    };
    let bulge = (0.25 * sweep).tan();
    if bulge.is_finite() && bulge.abs() <= 4.0 {
        Some(bulge)
    } else {
        None
    }
}

#[allow(dead_code)]
fn _keep_helpers_used(v: [f64; 3]) -> f64 {
    norm3(cross3(v, [0.0, 0.0, 1.0]))
}
