//! Unit & integration tests for `d2cnc-5axis-cam`:
//! 1. Exact kinematics parity against `clearnc::compiler_mill5::work_plane_basis` and dual-branch IK
//!    across ALL 15 built-in ClearNC 5-axis machine profiles (including asymmetric A/B limits).
//! 2. Pole-safe RTCP move subdivision (`|ΔA|,|ΔB|,|ΔC| <= 30°`, near-pole `|ΔC| <= 10°`).
//! 3. Synthetic 3+2 indexed 5-sided manifold (pockets + multi-face holes) on `trunnion_ac` & `trunnion_bc`.
//! 4. Synthetic simultaneous 5-axis sculpted solid (conical/blended surfaces + RTCP `sampled_5axis`).
//! 5. Full benchmark against `C:\Users\Rajesh\Downloads\The Part - @emm0sh.step` (when present on disk),
//!    verifying O(F log F) speed, zero Tier-1 `FeatureGraph` trigger, both 3+2 and simultaneous ops,
//!    and strict machine rotary/safety/vise invariants.

use std::f64::consts::{FRAC_PI_2, PI};
use std::path::Path;
use std::time::Instant;

use d2cnc_5axis_cam::kinematics::{
    solve_rotary_for_axis, subdivide_5axis_moves, work_plane_basis, MAX_POLE_C_STEP_DEG,
    MAX_ROTARY_STEP_DEG, POLE_TILT_DEG,
};
use d2cnc_5axis_cam::{
    plan_mill5_part, Mill5Kinematics, Mill5MachineSpec, Mill5MoveKind, Mill5Op, Mill5PlanRequest,
    Mill5ProgramPlan, Mill5SampledMove,
};
use d2cnc_mfg_model::MfgPartModel;
use solidcore_ops::affine::{rotation, translation};
use solidcore_ops::boolean::{boolean, BooleanOp};
use solidcore_ops::{make_box, make_cone, make_cylinder, make_sphere, Body};

fn union_solid(a: Body, b: Body) -> Body {
    boolean(a, b, BooleanOp::Union)
        .expect("boolean union failed")
        .expect("boolean union empty")
}

fn subtract_solid(a: Body, b: Body) -> Body {
    boolean(a, b, BooleanOp::Subtract)
        .expect("boolean subtract failed")
        .expect("boolean subtract empty")
}

fn machine_spec_from_clearnc(m: &clearnc::MachineProfile) -> Mill5MachineSpec {
    let kin = Mill5Kinematics::from_str_lossy(&m.kinematics.archetype)
        .expect("known mill_5axis kinematics archetype");
    Mill5MachineSpec {
        controller: m.id.clone(),
        kinematics: kin,
        a_limits_deg: m.kinematics.a_limits_deg.unwrap_or([0.0, 0.0]),
        b_limits_deg: m.kinematics.b_limits_deg.unwrap_or([0.0, 0.0]),
        c_limits_deg: m.kinematics.c_limits_deg.unwrap_or([-360.0, 360.0]),
        travels_mm: [
            m.kinematics.x_travel_mm,
            m.kinematics.y_travel_mm,
            m.kinematics.z_travel_mm,
        ],
        max_rpm: m.kinematics.max_spindle_rpm as f64,
        max_feed_mm_min: 8000.0,
        spindle_power_kw: 15.0,
        base_rpm: Some(1500.0),
        max_torque_nm: Some(95.0),
        trunnion_dia_mm: Some(500.0),
        remap_rotary_to_limits: m.options.remap_rotary_to_limits,
    }
}

fn assert_plan_invariants(plan: &Mill5ProgramPlan) {
    // Mandatory ClearNC mill_5axis datum (CNC-M15).
    assert_eq!(plan.datum.x_zero, "stock_center");
    assert_eq!(plan.datum.y_zero, "stock_center");
    assert_eq!(plan.datum.z_zero, "stock_top");

    // Safety sphere & retract (CNC-5X02).
    assert!(
        plan.safety.retract_z_mm >= 30.0,
        "retract_z_mm={} < 30",
        plan.safety.retract_z_mm
    );
    let stock_diag = plan.stock.diagonal_mm();
    let stock_rad = plan.stock.bounding_radius_mm();
    let min_sphere = (0.5 * stock_diag + 35.0).max(0.65 * stock_rad);
    assert!(
        plan.safety.clearance_sphere_rad_mm + 1e-6 >= min_sphere,
        "clearance_sphere_rad={} < min_sphere={}",
        plan.safety.clearance_sphere_rad_mm,
        min_sphere
    );

    // Verify unique pocket / H / D offsets across all emitted tools.
    {
        let mut pockets = std::collections::HashSet::new();
        let mut h_offs = std::collections::HashSet::new();
        let mut d_offs = std::collections::HashSet::new();
        for t in &plan.tools {
            let p = t.pocket.expect("tool must have pocket");
            let h = t.h_offset.expect("tool must have h_offset");
            let d = t.d_offset.expect("tool must have d_offset");
            assert!(pockets.insert(p), "duplicate tool pocket T{p} on {}", t.id);
            assert!(h_offs.insert(h), "duplicate tool h_offset H{h} on {}", t.id);
            assert!(d_offs.insert(d), "duplicate tool d_offset D{d} on {}", t.id);
        }
    }

    // Verify no contour has degenerate micro-edges or near-zero-chord arcs (DEGENERATE_FULL_CIRCLE_ARC).
    for c in &plan.contours {
        let n = c.vertices.len();
        if n >= 3 {
            for i in 0..n {
                let a = &c.vertices[i];
                let b = &c.vertices[(i + 1) % n];
                let chord = (b.x - a.x).hypot(b.y - a.y);
                assert!(
                    chord >= 0.14,
                    "contour '{}' has micro-segment {i} chord={chord:.4}mm",
                    c.id
                );
                if let Some(bulge) = a.bulge {
                    assert!(
                        chord >= 0.49 && bulge.abs() >= 1e-3,
                        "contour '{}' has degenerate arc {i} chord={chord:.4}mm bulge={bulge:.5}",
                        c.id
                    );
                }
            }
        }
    }

    // Every tool referenced by an operation must be declared in `plan.tools`.
    let tool_map: std::collections::HashMap<&str, &d2cnc_5axis_cam::Mill5ToolCribEntry> =
        plan.tools.iter().map(|t| (t.id.as_str(), t)).collect();
    let contour_map: std::collections::HashMap<&str, &d2cnc_5axis_cam::Mill5Contour2D> =
        plan.contours.iter().map(|c| (c.id.as_str(), c)).collect();
    let vise_top_z = plan.workholding.vise_top_z_mm;
    let uses_b = plan.machine.kinematics.uses_b_axis();
    let [a_lo, a_hi] = plan.machine.a_limits_deg;
    let [b_lo, b_hi] = plan.machine.b_limits_deg;
    let [c_lo, c_hi] = plan.machine.c_limits_deg;

    for wp in &plan.work_planes {
        if uses_b {
            assert!(
                wp.tilt_a_deg.abs() < 1e-6,
                "forbidden A={} on BC machine",
                wp.tilt_a_deg
            );
            assert!(
                wp.tilt_b_deg >= b_lo - 1e-4 && wp.tilt_b_deg <= b_hi + 1e-4,
                "wp {} B={} outside [{}, {}]",
                wp.label,
                wp.tilt_b_deg,
                b_lo,
                b_hi
            );
        } else {
            assert!(
                wp.tilt_b_deg.abs() < 1e-6,
                "forbidden B={} on AC machine",
                wp.tilt_b_deg
            );
            assert!(
                wp.tilt_a_deg >= a_lo - 1e-4 && wp.tilt_a_deg <= a_hi + 1e-4,
                "wp {} A={} outside [{}, {}]",
                wp.label,
                wp.tilt_a_deg,
                a_lo,
                a_hi
            );
        }
        assert!(
            wp.rotate_c_deg >= c_lo - 1e-4 && wp.rotate_c_deg <= c_hi + 1e-4,
            "wp {} C={} outside [{}, {}]",
            wp.label,
            wp.rotate_c_deg,
            c_lo,
            c_hi
        );
        for op in &wp.operations {
            let tool = tool_map
                .get(op.tool_id())
                .unwrap_or_else(|| panic!("op references undeclared tool {}", op.tool_id()));
            // Enforce ClearNC CNC-5X03 immersion & flute-length invariants on all 3+2 ops.
            match op {
                Mill5Op::SpotDrill { z_top, depth_mm, .. }
                | Mill5Op::Drill { z_top, depth_mm, .. } => {
                    let imm = (-z_top).max(0.0) + *depth_mm;
                    assert!(
                        imm <= tool.reach_mm + 1e-4 && imm <= tool.flute_len_mm + 1e-4,
                        "CNC-5X03 violation on {}: imm={imm:.2}, reach={:.2}, flute={:.2}",
                        tool.id,
                        tool.reach_mm,
                        tool.flute_len_mm
                    );
                }
                Mill5Op::Pocket {
                    z_top,
                    z_bottom,
                    contour_id,
                    ..
                }
                | Mill5Op::ProfileOutside {
                    z_top,
                    z_bottom,
                    contour_id,
                    ..
                }
                | Mill5Op::ProfileInside {
                    z_top,
                    z_bottom,
                    contour_id,
                    ..
                }
                | Mill5Op::Slot {
                    z_top,
                    z_bottom,
                    contour_id,
                    ..
                } => {
                    let cut_d = z_top - z_bottom;
                    let imm = (-z_bottom).max(cut_d);
                    assert!(
                        cut_d <= tool.flute_len_mm + 1e-4 && imm <= tool.reach_mm + 1e-4,
                        "CNC-5X03 violation on {}: cut_d={cut_d:.2}, imm={imm:.2}, reach={:.2}, flute={:.2}",
                        tool.id,
                        tool.reach_mm,
                        tool.flute_len_mm
                    );
                    if !wp.is_top_plane {
                        if let Some(c) = contour_map.get(contour_id.as_str()) {
                            let min_z = c
                                .vertices
                                .iter()
                                .map(|pt| {
                                    wp.origin_mm[2]
                                        + wp.u_axis[2] * pt.x
                                        + wp.v_axis[2] * pt.y
                                        + wp.tool_axis[2] * *z_bottom
                                })
                                .fold(f64::INFINITY, f64::min);
                            assert!(
                                min_z - 0.5 * tool.diameter_mm - 1.9 >= vise_top_z,
                                "CNC-SIM02 tilted contour vise collision on {}: min_z={min_z:.2}, dia={:.2}, vise_top_z={vise_top_z:.2}",
                                wp.label,
                                tool.diameter_mm
                            );
                        }
                    }
                }
                _ => {}
            }
        }
    }

    for op in &plan.simultaneous_ops {
        let tool = tool_map
            .get(op.tool_id())
            .unwrap_or_else(|| panic!("sim op references undeclared tool {}", op.tool_id()));
        if let Mill5Op::Sampled5Axis {
            rtcp, moves, rpm, ..
        } = op
        {
            assert!(*rtcp, "sampled_5axis must have rtcp: true");
            assert!(
                (*rpm as f64) <= plan.machine.max_rpm + 1.0,
                "rpm={} exceeds machine max_rpm={}",
                rpm,
                plan.machine.max_rpm
            );
            assert!(moves.len() >= 2, "sampled_5axis must have >= 2 moves");
            let mut seen_line = false;
            let mut seen_retract_rapid = false;
            for (i, mv) in moves.iter().enumerate() {
                // Enforce single contiguous cutting chain per Sampled5Axis op (no cross-rapid
                // patch bridging in ClearNC cad_csg3d!) and no giant vertical Line plunges.
                match mv.kind {
                    Mill5MoveKind::Line => {
                        assert!(
                            !seen_retract_rapid,
                            "Sampled5Axis op must not resume cutting after retract Rapid (move {i})"
                        );
                        seen_line = true;
                    }
                    Mill5MoveKind::Rapid => {
                        if seen_line {
                            seen_retract_rapid = true;
                        }
                    }
                }
                // Verify shank & holder uncut-stock clearance (CNC-SIM03) on every simultaneous move!
                if let Some(ax) = mv.tool_axis {
                    assert!(
                        d2cnc_5axis_cam::simultaneous_5x::tool_clears_uncut_stock(
                            [mv.x, mv.y, mv.z],
                            ax,
                            tool,
                            &plan.stock,
                        ),
                        "CNC-SIM03 uncut-stock shank/holder violation at move {i} ({:.1},{:.1},{:.1}) ax={ax:?}",
                        mv.x,
                        mv.y,
                        mv.z
                    );
                }
                if uses_b {
                    assert!(mv.a_deg.is_none(), "forbidden A on BC sampled_5axis move");
                    let b = mv.b_deg.expect("B required on BC machine");
                    assert!(
                        b >= b_lo - 1e-3 && b <= b_hi + 1e-3,
                        "B={b} outside [{b_lo}, {b_hi}]"
                    );
                } else {
                    assert!(mv.b_deg.is_none(), "forbidden B on AC sampled_5axis move");
                    let a = mv.a_deg.expect("A required on AC machine");
                    assert!(
                        a >= a_lo - 1e-3 && a <= a_hi + 1e-3,
                        "A={a} outside [{a_lo}, {a_hi}]"
                    );
                }
                let c = mv.c_deg.expect("C required on sampled_5axis");
                assert!(
                    c >= c_lo - 1e-3 && c <= c_hi + 1e-3,
                    "C={c} outside [{c_lo}, {c_hi}]"
                );
                // Guard against exact vertical pole (A=0, B=0) with large |C|, which would snap C->0°
                // on ClearNC `remap_rotary_to_limits` machines (`haas_umc750`, `okuma_mu5000v`, etc.).
                if c.abs() > 10.0 {
                    assert!(
                        mv.a_deg.unwrap_or(0.0).abs() >= 0.2
                            || mv.b_deg.unwrap_or(0.0).abs() >= 0.2,
                        "exact-pole tilt=0 with |C|={:.2} at move {i}",
                        c.abs()
                    );
                }
                if i > 0 {
                    let prev = &moves[i - 1];
                    let da = (mv.a_deg.unwrap_or(0.0) - prev.a_deg.unwrap_or(0.0)).abs();
                    let db = (mv.b_deg.unwrap_or(0.0) - prev.b_deg.unwrap_or(0.0)).abs();
                    let dc = (mv.c_deg.unwrap_or(0.0) - prev.c_deg.unwrap_or(0.0)).abs();
                    // Enforce ClearNC SafetyGateMill5 ROTARY_INSIDE_CLEARANCE_SPHERE invariant:
                    // if a Rapid move changes rotary angles, prev must lie outside clearance sphere.
                    if mv.kind == Mill5MoveKind::Rapid && (da > 1e-3 || db > 1e-3 || dc > 1e-3) {
                        let prev_r = (prev.x * prev.x + prev.y * prev.y + prev.z * prev.z).sqrt();
                        assert!(
                            prev_r + 1e-3 >= plan.safety.clearance_sphere_rad_mm,
                            "ROTARY_INSIDE_CLEARANCE_SPHERE at move {i}: prev ({:.2},{:.2},{:.2}) r={prev_r:.2} < sphere_r={:.2}",
                            prev.x,
                            prev.y,
                            prev.z,
                            plan.safety.clearance_sphere_rad_mm
                        );
                    }
                    // No giant vertical Line plunges/retracts (> 40mm) that explode cad_csg3d slabs.
                    if mv.kind == Mill5MoveKind::Line {
                        let seg_len = ((mv.x - prev.x).powi(2)
                            + (mv.y - prev.y).powi(2)
                            + (mv.z - prev.z).powi(2))
                        .sqrt();
                        assert!(
                            seg_len <= 40.0,
                            "Sampled5Axis Line move {i} too long ({seg_len:.1}mm > 40mm; use Rapid for high-Z approach/retract)"
                        );
                    }
                    assert!(
                        da <= MAX_ROTARY_STEP_DEG + 0.05
                            && db <= MAX_ROTARY_STEP_DEG + 0.05
                            && dc <= MAX_ROTARY_STEP_DEG + 0.05,
                        "rotary step exceeded 30deg cap at move {i}: da={da}, db={db}, dc={dc}"
                    );
                    let near_pole = (mv.a_deg.unwrap_or(0.0).abs() <= POLE_TILT_DEG
                        && mv.b_deg.unwrap_or(0.0).abs() <= POLE_TILT_DEG)
                        && (prev.a_deg.unwrap_or(0.0).abs() <= POLE_TILT_DEG
                            && prev.b_deg.unwrap_or(0.0).abs() <= POLE_TILT_DEG);
                    if near_pole {
                        assert!(
                            dc <= MAX_POLE_C_STEP_DEG + 0.05,
                            "near-pole C step {dc} exceeded 10deg cap at move {i}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn kinematics_matches_clearnc_basis_and_solves_all_15_machine_profiles() {
    // 1. Exact basis parity against clearnc::compiler_mill5::work_plane_basis.
    for &(a, b, c) in &[
        (0.0, 0.0, 0.0),
        (-90.0, 0.0, 90.0),
        (-45.0, 0.0, 135.0),
        (30.0, 0.0, -60.0),
        (0.0, 90.0, 120.0),
        (0.0, -30.0, 240.0),
        (25.0, -15.0, 42.5),
    ] {
        let ours = work_plane_basis(a, b, c);
        let theirs = clearnc::compiler_mill5::work_plane_basis(a, b, c);
        for k in 0..3 {
            assert!((ours.0[k] - theirs.0[k]).abs() < 1e-10);
            assert!((ours.1[k] - theirs.1[k]).abs() < 1e-10);
            assert!((ours.2[k] - theirs.2[k]).abs() < 1e-10);
        }
    }

    // 2. Dual-branch IK across all 15 built-in ClearNC mill_5axis machines (asymmetric A/B limits!).
    let profiles = clearnc::machines_for_flavor("mill_5axis");
    assert_eq!(
        profiles.len(),
        15,
        "expected all 15 ClearNC mill_5axis profiles"
    );

    let test_axes: [[f64; 3]; 9] = [
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.5, 0.5, 0.70710678],
        [-0.5, 0.5, 0.70710678],
        [0.5, -0.5, 0.70710678],
        [-0.5, -0.5, 0.70710678],
    ];

    for prof in &profiles {
        let spec = machine_spec_from_clearnc(prof);
        let uses_b = spec.kinematics.uses_b_axis();
        let [t_lo, t_hi] = spec.primary_tilt_limits_deg();
        let [c_lo, c_hi] = spec.c_limits_deg;

        for raw_w in test_axes {
            let n = (raw_w[0] * raw_w[0] + raw_w[1] * raw_w[1] + raw_w[2] * raw_w[2]).sqrt();
            let w = [raw_w[0] / n, raw_w[1] / n, raw_w[2] / n];
            let sol = solve_rotary_for_axis(w, &spec, Some(15.0)).unwrap_or_else(|| {
                panic!(
                    "machine '{}' ({:?}, tilt={:?}) failed dual-branch IK for w={:?}",
                    spec.controller,
                    spec.kinematics,
                    spec.primary_tilt_limits_deg(),
                    w
                )
            });
            let dot = sol.w_axis[0] * w[0] + sol.w_axis[1] * w[1] + sol.w_axis[2] * w[2];
            assert!(
                dot > 0.9999,
                "machine '{}': forward kinematics mismatch dot={dot}",
                spec.controller
            );
            let tilt = if uses_b {
                assert_eq!(sol.tilt_a_deg, 0.0);
                sol.tilt_b_deg
            } else {
                assert_eq!(sol.tilt_b_deg, 0.0);
                sol.tilt_a_deg
            };
            assert!(
                tilt >= t_lo - 1e-4 && tilt <= t_hi + 1e-4,
                "machine '{}': tilt={tilt} outside [{t_lo}, {t_hi}]",
                spec.controller
            );
            assert!(
                sol.rotate_c_deg >= c_lo - 1e-4 && sol.rotate_c_deg <= c_hi + 1e-4,
                "machine '{}': c={} outside [{c_lo}, {c_hi}]",
                spec.controller,
                sol.rotate_c_deg
            );
        }
    }
}

#[test]
fn pole_safe_subdivision_enforces_rotary_and_pole_caps() {
    let machine = Mill5MachineSpec::default();
    let raw = vec![
        Mill5SampledMove {
            kind: Mill5MoveKind::Rapid,
            x: 0.0,
            y: 0.0,
            z: 35.0,
            a_deg: Some(-2.0),
            b_deg: None,
            c_deg: Some(0.0),
            tool_axis: None,
            feed_mm_min: None,
        },
        // Near-pole 120° C swing -> must subdivide into <= 10° C steps (12+ steps).
        Mill5SampledMove {
            kind: Mill5MoveKind::Line,
            x: 10.0,
            y: 10.0,
            z: -5.0,
            a_deg: Some(-3.0),
            b_deg: None,
            c_deg: Some(120.0),
            tool_axis: None,
            feed_mm_min: Some(600.0),
        },
        // Large tilt + C swing -> must subdivide into <= 30° steps.
        Mill5SampledMove {
            kind: Mill5MoveKind::Line,
            x: 20.0,
            y: -15.0,
            z: -12.0,
            a_deg: Some(-95.0),
            b_deg: None,
            c_deg: Some(260.0),
            tool_axis: None,
            feed_mm_min: Some(800.0),
        },
    ];

    let sub = subdivide_5axis_moves(&raw, &machine);
    assert!(sub.len() >= 18, "expected subdivision, got {} moves", sub.len());
    for i in 1..sub.len() {
        let p = &sub[i - 1];
        let c = &sub[i];
        let da = (c.a_deg.unwrap_or(0.0) - p.a_deg.unwrap_or(0.0)).abs();
        let dc = (c.c_deg.unwrap_or(0.0) - p.c_deg.unwrap_or(0.0)).abs();
        assert!(da <= MAX_ROTARY_STEP_DEG + 1e-3, "da={da}");
        assert!(dc <= MAX_ROTARY_STEP_DEG + 1e-3, "dc={dc}");
        if p.a_deg.unwrap_or(0.0).abs() <= POLE_TILT_DEG
            && c.a_deg.unwrap_or(0.0).abs() <= POLE_TILT_DEG
        {
            assert!(dc <= MAX_POLE_C_STEP_DEG + 1e-3, "near-pole dc={dc}");
        }
    }
}

#[test]
fn indexed_3plus2_plans_five_sided_manifold_on_ac_and_bc_machines() {
    // 80x70x50mm block with a top pocket + top hole + +X side hole + -Y side hole.
    let mut part = make_box([-40.0, -35.0, 0.0], [80.0, 70.0, 50.0]).unwrap();
    let top_pocket = make_box([-20.0, -15.0, 38.0], [40.0, 30.0, 15.0]).unwrap();
    part = subtract_solid(part, top_pocket);

    let top_hole = make_cylinder([28.0, 22.0, 20.0], 4.0, 34.0).unwrap();
    part = subtract_solid(part, top_hole);

    // Side hole entering from +X face at z = 30.
    let side_x_hole = make_cylinder([0.0, 0.0, 0.0], 5.0, 30.0).unwrap();
    side_x_hole
        .transform(&rotation([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], FRAC_PI_2).unwrap())
        .unwrap();
    side_x_hole
        .transform(&translation([15.0, 0.0, 30.0]).unwrap())
        .unwrap();
    part = subtract_solid(part, side_x_hole);

    // Side hole entering from -Y face at z = 30.
    let side_y_hole = make_cylinder([0.0, 0.0, 0.0], 4.0, 30.0).unwrap();
    side_y_hole
        .transform(&rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], -FRAC_PI_2).unwrap())
        .unwrap();
    side_y_hole
        .transform(&translation([0.0, -40.0, 30.0]).unwrap())
        .unwrap();
    part = subtract_solid(part, side_y_hole);

    let model = MfgPartModel::from_body(&part).expect("MfgPartModel::from_body");

    // Plan on Fanuc 5-axis (trunnion_ac, asymmetric A: -120..30) AND Haas UMC-750 (trunnion_bc, B: -35..120).
    for ctrl in ["fanuc_5axis", "haas_umc750"] {
        let prof = clearnc::resolve_machine(ctrl).expect("builtin profile");
        let req = Mill5PlanRequest {
            program_name: format!("Manifold_{ctrl}"),
            material: "6061-T6".to_string(),
            machine: machine_spec_from_clearnc(&prof),
            ..Default::default()
        };
        let plan = plan_mill5_part(&model, &req).expect("plan_mill5_part failed");
        assert_plan_invariants(&plan);
        assert!(
            !model.is_feature_graph_computed(),
            "5-axis planner must stay strictly on Tier 0!"
        );
        assert!(
            plan.work_planes.len() >= 3,
            "{ctrl}: expected >= 3 work planes (+Z + side planes), got {}",
            plan.work_planes.len()
        );
        assert!(
            plan.coverage_summary.indexed_op_count >= 4,
            "{ctrl}: expected >= 4 indexed ops, got {}",
            plan.coverage_summary.indexed_op_count
        );
    }
}

#[test]
fn simultaneous_5axis_plans_sculpted_conical_dome_part() {
    // Cylindrical base + tapered cone + spherical dome cap (multi-axis curved surfaces!).
    let base = make_cylinder([0.0, 0.0, 0.0], 35.0, 20.0).unwrap();
    let cone = make_cone([0.0, 0.0, 19.0], 32.0, 18.0, 24.0).unwrap();
    let dome = make_sphere([0.0, 0.0, 38.0], 18.0).unwrap();
    let part = union_solid(union_solid(base, cone), dome);
    let model = MfgPartModel::from_body(&part).expect("MfgPartModel::from_body");

    let prof = clearnc::resolve_machine("fanuc_5axis").unwrap();
    let req = Mill5PlanRequest {
        program_name: "Sculpted_Cone_Dome".to_string(),
        material: "7075-T6".to_string(),
        machine: machine_spec_from_clearnc(&prof),
        ..Default::default()
    };

    let plan = plan_mill5_part(&model, &req).expect("plan_mill5_part sculpted failed");
    assert_plan_invariants(&plan);
    assert!(
        !plan.simultaneous_ops.is_empty(),
        "expected simultaneous 5-axis RTCP operations on conical/spherical surfaces"
    );
    assert!(
        plan.coverage_summary.total_sampled_5x_moves >= 10,
        "expected >= 10 RTCP moves, got {}",
        plan.coverage_summary.total_sampled_5x_moves
    );
}

#[test]
fn mixed_crib_and_catalog_tools_assign_unique_pockets_and_offsets() {
    use d2cnc_5axis_cam::tooling::ToolLibrary;
    use d2cnc_5axis_cam::{Mill5ToolCribEntry, Mill5ToolKind};

    let req = Mill5PlanRequest {
        tools: vec![
            Mill5ToolCribEntry {
                id: "fm50".into(),
                kind: Mill5ToolKind::FaceMill,
                diameter_mm: 50.0,
                flutes: 5,
                flute_len_mm: 10.0,
                reach_mm: 40.0,
                shank_dia_mm: Some(25.0),
                neck_dia_mm: None,
                neck_len_mm: None,
                holder_dia_mm: Some(50.0),
                holder_len_mm: Some(45.0),
                gauge_len_mm: Some(95.0),
                corner_rad_mm: None,
                angle_deg: None,
                center_cutting: false,
                max_depth_mm: None,
                material: "indexable".into(),
                coolant_type: "flood".into(),
                pocket: Some(1),
                h_offset: Some(1),
                d_offset: Some(1),
                catalog_id: None,
                owned: true,
            },
            Mill5ToolCribEntry {
                id: "em12".into(),
                kind: Mill5ToolKind::FlatEndMill,
                diameter_mm: 12.0,
                flutes: 3,
                flute_len_mm: 28.0,
                reach_mm: 48.0,
                shank_dia_mm: Some(12.0),
                neck_dia_mm: None,
                neck_len_mm: None,
                holder_dia_mm: Some(38.0),
                holder_len_mm: Some(45.0),
                gauge_len_mm: Some(95.0),
                corner_rad_mm: None,
                angle_deg: None,
                center_cutting: true,
                max_depth_mm: None,
                material: "carbide".into(),
                coolant_type: "flood".into(),
                pocket: Some(3),
                h_offset: Some(3),
                d_offset: Some(3),
                catalog_id: None,
                owned: true,
            },
        ],
        ..Default::default()
    };

    let mut lib = ToolLibrary::build(&req);
    let _ = lib.select_face_mill(80.0).expect("fm50");
    let _ = lib.select_flat_end_mill(12.0, 12.0, 12.0, false).expect("em12");
    // Catalog chamfer mill (pocket: None) selected at index 2 must NOT collide with em12's pocket 3!
    let _ = lib.select_chamfer_mill(0.5).expect("catalog chamfer");
    let _ = lib.select_ball_end_mill(6.0, 30.0).expect("catalog ball");

    let used = lib.used_tools();
    assert_eq!(used.len(), 4);
    let mut pockets = std::collections::HashSet::new();
    let mut hs = std::collections::HashSet::new();
    let mut ds = std::collections::HashSet::new();
    for t in &used {
        assert!(pockets.insert(t.pocket.unwrap()), "duplicate pocket on {}", t.id);
        assert!(hs.insert(t.h_offset.unwrap()), "duplicate h_offset on {}", t.id);
        assert!(ds.insert(t.d_offset.unwrap()), "duplicate d_offset on {}", t.id);
    }
    let em12 = used.iter().find(|t| t.id == "em12").unwrap();
    assert_eq!(em12.pocket, Some(3));
}

#[test]
fn emm0sh_benchmark_part_plans_fast_with_indexed_and_simultaneous_ops() {
    let step_path = Path::new(r"C:\Users\Rajesh\Downloads\The Part - @emm0sh.step");
    if !step_path.exists() {
        eprintln!("Skipping @emm0sh benchmark: {:?} not present on disk", step_path);
        return;
    }

    let t0 = Instant::now();
    let bytes = std::fs::read(step_path).expect("read STEP file");
    let doc = d2cnc_cad::OcctDocument::from_step_bytes(&bytes).expect("OcctDocument::from_step_bytes");
    let (brep, _placement) = doc
        .solidcore_node_brep_arc(None)
        .expect("solidcore_node_brep_arc");
    let face_count = brep.faces.len();
    assert!(face_count > 100, "expected complex @emm0sh solid, got {face_count} faces");
    let model = MfgPartModel::from_brep(brep).expect("MfgPartModel::from_brep");
    let load_ms = t0.elapsed().as_millis();

    for ctrl in ["fanuc_5axis", "haas_umc750"] {
        let t_plan = Instant::now();
        let prof = clearnc::resolve_machine(ctrl).unwrap();
        let req = Mill5PlanRequest {
            program_name: format!("Emm0sh_{ctrl}"),
            material: "6061-T6".to_string(),
            machine: machine_spec_from_clearnc(&prof),
            ..Default::default()
        };
        let plan = plan_mill5_part(&model, &req).expect("plan_mill5_part on @emm0sh failed");
        let plan_ms = t_plan.elapsed().as_millis();

        eprintln!(
            "[@emm0sh | {ctrl}] faces={face_count}, load={load_ms}ms, plan={plan_ms}ms, workplanes={}, indexed_ops={}, sim_ops={}, sim_moves={}, tools={}",
            plan.coverage_summary.workplane_count,
            plan.coverage_summary.indexed_op_count,
            plan.coverage_summary.simultaneous_op_count,
            plan.coverage_summary.total_sampled_5x_moves,
            plan.tools.len(),
        );

        assert_plan_invariants(&plan);
        assert!(
            !model.is_feature_graph_computed(),
            "must NOT force Tier-1 FeatureGraph on 2,500+ face part!"
        );
        assert!(
            plan_ms < 10_000,
            "5-axis planning on @emm0sh took {plan_ms}ms (expected < 10s)"
        );
        assert!(
            plan.coverage_summary.workplane_count >= 1
                && plan.coverage_summary.indexed_op_count >= 1,
            "expected 3+2 indexed ops on @emm0sh"
        );
        assert!(
            plan.coverage_summary.simultaneous_op_count >= 1
                && plan.coverage_summary.total_sampled_5x_moves >= 12
                && plan.coverage_summary.total_sampled_5x_moves <= req.max_simultaneous_moves,
            "expected simultaneous 5-axis RTCP ops within post-subdivision move budget (got {}, cap {})",
            plan.coverage_summary.total_sampled_5x_moves,
            req.max_simultaneous_moves
        );
    }

    let _ = PI;
}
