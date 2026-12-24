use std::collections::BTreeMap;

use clearnc::{machines_for_flavor, Mill5PostOptions};
use d2cnc_5axis_cam::types::{
    Mill5Contour2D, Mill5CoverageSummary, Mill5DatumSpec, Mill5Kinematics, Mill5MachineSpec,
    Mill5MoveKind, Mill5Op, Mill5Points2D, Mill5ProgramPlan, Mill5SafetySpec, Mill5SampledMove,
    Mill5StockSpec, Mill5ToolCribEntry, Mill5ToolKind, Mill5WorkPlane, Mill5WorkholdingKind,
    Mill5WorkholdingSpec,
};
use d2cnc_clearnc::clearnc_geom_verify::{
    verify_mill5_geometry, AxisBounds3D, GeomVerifyTolerances, Mill5GeomVerifyInput,
};
use d2cnc_clearnc::clearnc_mill5::{render_mill5_clearnc, translate_mill5_program};
use d2cnc_clearnc::clearnc_pipeline::{
    compile_clearnc_source_with_config, compile_mill5_plan_with_config, ordered_compiled_setup_nc,
    ClearncCompileConfig, MILL5_REPLAY_VERIFIER,
};
use d2cnc_clearnc::clearnc_verify::verify_mill5_nc_setups_for_controller;
use d2cnc_mfg_model::ClearncVertex2D;

const INDEXED_3PLUS2_MILL5_SRC: &str = r#"
clearnc v1

program "Bridge_3Plus2_Block" {
  flavor:   mill_5axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}

machine {
  kinematics:           trunnion_ac
  a_limits:             -120deg..120deg
  b_limits:             -30deg..30deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 130mm
}

stock {
  form:            dovetail_block
  size:            (80mm, 70mm, 56mm)
  dovetail_height: 10mm
  dovetail_angle:  45deg
}

tools {
  tool em10  { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 22mm, reach: 42mm, shank_dia: 10mm, holder_dia: 34mm, holder_len: 42mm, gauge_len: 92mm, center_cutting: true }
  tool spot8 { type: spot_drill,    dia: 8mm,  flute_len: 16mm, reach: 34mm, shank_dia: 8mm,  holder_dia: 32mm, holder_len: 40mm }
  tool d6    { type: twist_drill,   dia: 6mm,  flute_len: 32mm, reach: 44mm, max_depth: 32mm, shank_dia: 6mm, holder_dia: 30mm, holder_len: 40mm }
}

contour top_pocket {
  rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm
}

contour tilted_port {
  circle center: (0mm, 0mm), dia: 18mm
}

points top_holes {
  (-28mm, -20mm), (28mm, 20mm)
}

setup "Op 1 - 3+2 Indexed Block" (axis: +Z) {
  workholding {
    type:       dovetail_vise
    grip_z:     -46mm
    vise_top_z: -46mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  safety {
    retract_z:            30mm
    clearance_z:          2mm
    clearance_sphere_rad: 130mm
    cut_direction:        climb
  }

  step "Top Face (+Z): Pocket and Holes" {
    pocket {
      tool:      em10
      boundary:  top_pocket
      z_top:     0mm
      z_bottom:  -6mm
      step_down: 3mm
      entry:     helix
      speed:     7500 rpm
      feed:      1100 mm/min
      coolant:   flood
    }
    spot_drill { tool: spot8, at: top_holes, z_top: 0mm, depth: 2mm,  speed: 4500 rpm, feed: 320 mm/min, coolant: flood }
    drill      { tool: d6,    at: top_holes, z_top: 0mm, depth: 12mm, peck: 4mm, speed: 4000 rpm, feed: 380 mm/min, coolant: flood }
  }

  step "Angled Face (-30deg A): Tilted Port" {
    work_plane "Back 30deg Port" (tilt_a: -30deg, rotate_c: 0deg, origin: (0mm, 35mm, 0mm)) {
      pocket {
        tool:      em10
        boundary:  tilted_port
        z_top:     0mm
        z_bottom:  -6mm
        step_down: 3mm
        entry:     helix
        speed:     7500 rpm
        feed:      1000 mm/min
        coolant:   flood
      }
      drill { tool: d6, at: [(0mm, 0mm)], z_top: 0mm, depth: 14mm, peck: 5mm, speed: 4000 rpm, feed: 380 mm/min, coolant: flood }
    }
  }
}
"#;

const SIMULTANEOUS_RTCP_MILL5_SRC: &str = r#"
clearnc v1

program "Bridge_Simultaneous_Hub" {
  flavor:   mill_5axis
  units:    metric
  material: "7075-T6" (150 HB)
  author:   auto_cam
}

machine {
  kinematics:           trunnion_ac
  a_limits:             -110deg..110deg
  b_limits:             -30deg..30deg
  c_limits:             -360deg..360deg
  clearance_sphere_rad: 135mm
}

stock {
  form:   tube
  od:     92mm
  id:     46mm
  length: 64mm
  axis:   z
}

tools {
  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 38mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 90mm, center_cutting: true }
  tool bm8 { type: ball_end_mill, dia: 8mm, flutes: 2, flute_len: 18mm, reach: 40mm, shank_dia: 8mm, holder_dia: 32mm, holder_len: 42mm, gauge_len: 92mm, center_cutting: true }
}

contour radial_slot {
  rect center: (0mm, 0mm), size: (20mm, 14mm), corner_rad: 4mm
}

setup "Op 1 - Hybrid 3+2 and Simultaneous 5-Axis" (axis: +Z) {
  workholding {
    type:       five_axis_vise
    grip_z:     -54mm
    vise_top_z: -54mm
  }
  datum {
    work_offset: "G54"
    x_zero:      stock_center
    y_zero:      stock_center
    z_zero:      stock_top
  }
  safety {
    retract_z:            30mm
    clearance_z:          2mm
    clearance_sphere_rad: 135mm
    cut_direction:        climb
  }

  step "Radial 3+2 Pocket (A=-30deg, C=0deg)" {
    work_plane "Tilted Rim" (tilt_a: -30deg, rotate_c: 0deg, origin: (0mm, 46mm, 0mm)) {
      pocket {
        tool:      em8
        boundary:  radial_slot
        z_top:     0mm
        z_bottom:  -8mm
        step_down: 4mm
        entry:     helix
        speed:     7500 rpm
        feed:      950 mm/min
        coolant:   flood
      }
    }
  }

  step "Simultaneous 5-Axis Shroud Blend (RTCP + G93)" {
    sampled_5axis {
      tool:      bm8
      rtcp:      true
      feed_mode: inverse_time
      speed:     7800 rpm
      feed:      850 mm/min
      coolant:   flood
      moves: [
        rapid(x: 0mm,     y: -52mm,   z: 18mm,  a: -30deg, c: 0deg),
        line (x: 0mm,     y: -44mm,   z: -2mm,  a: -30deg, c: 0deg,   feed: 600 mm/min),
        line (x: 22mm,    y: -38.1mm, z: -2.5mm,a: -30deg, c: 30deg,  feed: 850 mm/min),
        line (x: 38.1mm,  y: -22mm,   z: -3mm,  a: -30deg, c: 60deg,  feed: 850 mm/min),
        line (x: 44mm,    y: 0mm,     z: -3mm,  a: -30deg, c: 90deg,  feed: 850 mm/min),
        line (x: 38.1mm,  y: 22mm,    z: -2.5mm,a: -30deg, c: 120deg, feed: 850 mm/min),
        line (x: 22mm,    y: 38.1mm,  z: -2mm,  a: -30deg, c: 150deg, feed: 850 mm/min),
        line (x: 0mm,     y: 44mm,    z: -2mm,  a: -30deg, c: 180deg, feed: 850 mm/min)
      ]
    }
  }
}
"#;

#[test]
fn indexed_3plus2_compiles_verifies_geom_and_certifies_across_all_15_controllers() {
    let machines = machines_for_flavor("mill_5axis");
    assert_eq!(machines.len(), 15, "expected 15 built-in ClearNC mill_5axis machines");

    for machine in &machines {
        let cfg = ClearncCompileConfig {
            controller: Some(machine.id.clone()),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".to_string()),
            mill5_post: Mill5PostOptions {
                prove_mode: false,
                safe_restart: true,
            },
            certify: true,
            ..Default::default()
        };
        let outcome = compile_clearnc_source_with_config(INDEXED_3PLUS2_MILL5_SRC, &cfg);
        assert!(
            outcome.ok,
            "controller '{}' failed 3+2 compile/verify/certify: replay={:?}, gcv={:?}, cert={:?}, val={}",
            machine.id,
            outcome.replay,
            outcome.gcode_verification,
            outcome.certification.as_ref().map(|c| (c.ok, c.failures.len())),
            outcome.validation
        );
        assert_eq!(outcome.flavor.as_deref(), Some("mill_5axis"));
        let replay = outcome.replay.as_ref().expect("replay present");
        assert!(replay.ok, "{} replay failed: {:?}", machine.id, replay.problems);
        assert_eq!(replay.verifier, MILL5_REPLAY_VERIFIER);

        let cert = outcome.certification.as_ref().expect("certification present");
        assert!(cert.ok, "{} certification failed: {:?}", machine.id, cert.failures);

        let setups_nc = ordered_compiled_setup_nc(outcome.gcode.as_ref().expect("gcode present"));
        let geom = verify_mill5_geometry(
            &Mill5GeomVerifyInput {
                clearnc_setups_nc: setups_nc,
                controller: Some(machine.id.clone()),
                clearnc_simulation: outcome.simulation.clone(),
                expected_tools: vec![1, 2, 3],
                expected_work_plane_count: 1,
                expect_rtcp: false,
                target_part_bounds: Some(AxisBounds3D {
                    x_min: -38.0,
                    x_max: 38.0,
                    y_min: -33.0,
                    y_max: 33.0,
                    z_min: -54.0,
                    z_max: 0.0,
                }),
                stock_bounds: None,
                clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(
            geom.overall_ok,
            "{} geom verification failed: {:?}",
            machine.id, geom.findings
        );
        assert_eq!(geom.flavor, "mill_5axis");
        assert_eq!(geom.geometry.sim_collision_count, 0);
    }
}

#[test]
fn simultaneous_rtcp_compiles_verifies_geom_and_certifies_across_all_15_controllers() {
    let machines = machines_for_flavor("mill_5axis");
    assert_eq!(machines.len(), 15);

    for machine in &machines {
        let cfg = ClearncCompileConfig {
            controller: Some(machine.id.clone()),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".to_string()),
            mill5_post: Mill5PostOptions {
                prove_mode: true,
                safe_restart: true,
            },
            certify: true,
            ..Default::default()
        };
        let outcome = compile_clearnc_source_with_config(SIMULTANEOUS_RTCP_MILL5_SRC, &cfg);
        assert!(
            outcome.ok,
            "controller '{}' failed simultaneous RTCP compile/verify/certify: replay={:?}, gcv={:?}, cert={:?}, val={}",
            machine.id,
            outcome.replay,
            outcome.gcode_verification,
            outcome.certification.as_ref().map(|c| (c.ok, &c.failures)),
            outcome.validation
        );
        let replay = outcome.replay.as_ref().expect("replay present");
        assert!(replay.ok, "{} replay failed: {:?}", machine.id, replay.problems);
        assert_eq!(replay.verifier, MILL5_REPLAY_VERIFIER);

        let cert = outcome.certification.as_ref().expect("certification present");
        assert!(cert.ok, "{} certification failed: {:?}", machine.id, cert.failures);

        let setups_nc = ordered_compiled_setup_nc(outcome.gcode.as_ref().expect("gcode present"));
        let geom = verify_mill5_geometry(
            &Mill5GeomVerifyInput {
                clearnc_setups_nc: setups_nc,
                controller: Some(machine.id.clone()),
                clearnc_simulation: outcome.simulation.clone(),
                expected_tools: vec![1, 2],
                expected_work_plane_count: 1,
                expect_rtcp: true,
                target_part_bounds: Some(AxisBounds3D {
                    x_min: -45.0,
                    x_max: 45.0,
                    y_min: -45.0,
                    y_max: 45.0,
                    z_min: -62.0,
                    z_max: 0.0,
                }),
                stock_bounds: None,
                clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(
            geom.overall_ok,
            "{} simultaneous geom verification failed: {:?}",
            machine.id, geom.findings
        );
        assert_eq!(geom.geometry.sim_collision_count, 0);
    }
}

#[test]
fn mill5_dialect_verifier_catches_unbalanced_twp_rtcp_g93_and_dialect_violations() {
    // 1. Fanuc: G68.2 never cancelled before M30
    let mut fanuc_bad = BTreeMap::new();
    fanuc_bad.insert(
        "setup_1".to_string(),
        "%\nO1001\nG90 G21 G54\nT01 M06\nS6000 M03\nG68.2 X0. Y0. Z0. I0. J-30. K0.\nG01 Z-5. F500.\nM05\nM30\n%".to_string(),
    );
    let r = verify_mill5_nc_setups_for_controller(&fanuc_bad, Some("fanuc_5axis"));
    assert!(!r.ok);
    assert!(
        r.problems.iter().any(|p| p.contains("twp_uncancelled_at_program_end")),
        "expected uncancelled G68.2 error, got: {:?}",
        r.problems
    );

    // 2. Siemens: TRAORI activated while CYCLE800 is still active + ISO comment CNC-GC12
    let mut siemens_bad = BTreeMap::new();
    siemens_bad.insert(
        "setup_1".to_string(),
        "; SIEMENS TEST\nG90 G71 G54\nT1 M06\nS6000 M03\nCYCLE800(1,\"\",0,27,0,0,0,0,-30,0,0,0,0,1)\nTRAORI(1)\nM05\nM30".to_string(),
    );
    let rs = verify_mill5_nc_setups_for_controller(&siemens_bad, Some("siemens_840d"));
    assert!(!rs.ok);
    assert!(
        rs.problems.iter().any(|p| p.contains("rtcp_activated_while_twp_active")),
        "expected mutual exclusion error, got: {:?}",
        rs.problems
    );
    assert!(
        rs.problems.iter().any(|p| p.contains("rtcp_uncancelled_at_program_end")),
        "expected uncancelled TRAORI error, got: {:?}",
        rs.problems
    );

    // 3. Haas: G234 left active across M06 tool change + G93 left active
    let mut haas_bad = BTreeMap::new();
    haas_bad.insert(
        "setup_1".to_string(),
        "%\nO2001\nG90 G21 G54\nT01 M06\nS6000 M03\nG234 H01\nG93\nG01 X10. B15. F20.\nT02 M06\nM05\nM30\n%".to_string(),
    );
    let rh = verify_mill5_nc_setups_for_controller(&haas_bad, Some("haas_umc750"));
    assert!(!rh.ok);
    assert!(
        rh.problems.iter().any(|p| p.contains("rtcp_active_at_tool_change")),
        "expected G234 at M06 error, got: {:?}",
        rh.problems
    );
    assert!(
        rh.problems.iter().any(|p| p.contains("g93_active_at_tool_change")),
        "expected G93 at M06 error, got: {:?}",
        rh.problems
    );

    // 4. Okuma: CALL OO88 activated, cancelled cleanly, G169 not cancelled before M02
    let mut okuma_bad = BTreeMap::new();
    okuma_bad.insert(
        "setup_1".to_string(),
        "$PART_S1.MIN%\nG15 H1\nT1 M06\nS6000 M03\nCALL OO88 PX=0 PY=0 PZ=0 PH=1 PA=-30 PB=0 PC=0\nG01 Z-2. F400.\nCALL OO88\nG169 H1\nG01 X10. A-15. F400.\nM05\nM02\n%".to_string(),
    );
    let ro = verify_mill5_nc_setups_for_controller(&okuma_bad, Some("okuma_mu5000v"));
    assert!(!ro.ok);
    assert!(
        ro.problems.iter().any(|p| p.contains("rtcp_uncancelled_at_program_end")),
        "expected uncancelled G169 error, got: {:?}",
        ro.problems
    );
}

#[test]
fn mill5_geom_verifier_catches_bounds_missing_rtcp_and_missing_workplanes() {
    let report = verify_mill5_geometry(
        &Mill5GeomVerifyInput {
            clearnc_setups_nc: vec![(
                "setup_1".to_string(),
                "%\nO1001\nG90 G21 G54\nT01 M06\nS6000 M03\nG01 X10. Z-2. F500.\nM05\nM30\n%"
                    .to_string(),
            )],
            controller: Some("fanuc_5axis".to_string()),
            clearnc_simulation: None,
            expected_tools: vec![1, 2],
            expected_work_plane_count: 2,
            expect_rtcp: true,
            target_part_bounds: Some(AxisBounds3D {
                x_min: -60.0,
                x_max: 60.0,
                y_min: -40.0,
                y_max: 40.0,
                z_min: -50.0,
                z_max: 0.0,
            }),
            stock_bounds: Some(AxisBounds3D {
                x_min: -40.0,
                x_max: 40.0,
                y_min: -40.0,
                y_max: 40.0,
                z_min: -50.0,
                z_max: 0.0,
            }),
            clearnc_estimated_seconds: Some(12.0),
        },
        &GeomVerifyTolerances::default(),
    );
    assert!(!report.overall_ok);
    let codes: Vec<&str> = report.findings.iter().map(|f| f.code.as_str()).collect();
    assert!(codes.contains(&"missing_expected_tools"), "codes={codes:?}");
    assert!(codes.contains(&"missing_expected_work_planes"), "codes={codes:?}");
    assert!(codes.contains(&"missing_expected_rtcp_blocks"), "codes={codes:?}");
    assert!(codes.contains(&"part_exceeds_stock_bounds"), "codes={codes:?}");
}

fn rect_vertices(cx: f64, cy: f64, w: f64, h: f64) -> Vec<ClearncVertex2D> {
    let hw = 0.5 * w;
    let hh = 0.5 * h;
    vec![
        ClearncVertex2D { x: cx - hw, y: cy - hh, bulge: None },
        ClearncVertex2D { x: cx + hw, y: cy - hh, bulge: None },
        ClearncVertex2D { x: cx + hw, y: cy + hh, bulge: None },
        ClearncVertex2D { x: cx - hw, y: cy + hh, bulge: None },
    ]
}

fn circle_vertices(cx: f64, cy: f64, dia: f64) -> Vec<ClearncVertex2D> {
    let r = 0.5 * dia;
    vec![
        ClearncVertex2D { x: cx - r, y: cy, bulge: Some(1.0) },
        ClearncVertex2D { x: cx + r, y: cy, bulge: Some(1.0) },
    ]
}

fn sample_tool(
    id: &str,
    kind: Mill5ToolKind,
    dia: f64,
    flute_len: f64,
    reach: f64,
    pocket: u32,
) -> Mill5ToolCribEntry {
    Mill5ToolCribEntry {
        id: id.to_string(),
        kind,
        diameter_mm: dia,
        flutes: if matches!(kind, Mill5ToolKind::BallEndMill) { 2 } else { 3 },
        flute_len_mm: flute_len,
        reach_mm: reach,
        shank_dia_mm: Some(dia),
        neck_dia_mm: None,
        neck_len_mm: None,
        holder_dia_mm: Some(32.0),
        holder_len_mm: Some(42.0),
        gauge_len_mm: Some(92.0),
        corner_rad_mm: None,
        angle_deg: match kind {
            Mill5ToolKind::SpotDrill | Mill5ToolKind::ChamferMill => Some(90.0),
            Mill5ToolKind::TwistDrill => Some(118.0),
            _ => None,
        },
        center_cutting: true,
        max_depth_mm: matches!(kind, Mill5ToolKind::TwistDrill).then_some(34.0),
        material: "carbide".to_string(),
        coolant_type: "flood".to_string(),
        pocket: Some(pocket),
        h_offset: Some(pocket),
        d_offset: Some(pocket),
        catalog_id: None,
        owned: true,
    }
}

fn build_hybrid_mill5_plan_for_machine(controller: &str, kinematics: Mill5Kinematics) -> Mill5ProgramPlan {
    let uses_b = kinematics.uses_b_axis();
    let tilt_angle = if uses_b { 30.0 } else { -30.0 };
    let mut moves = Vec::new();
    let c_steps: [f64; 7] = [0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0];
    let r = 44.0_f64;
    for (idx, &c) in c_steps.iter().enumerate() {
        let rad = c.to_radians();
        let x = r * rad.sin();
        let y = -r * rad.cos();
        let z = if idx == 0 { -2.0 } else { -2.5 };
        if idx == 0 {
            moves.push(Mill5SampledMove {
                kind: Mill5MoveKind::Rapid,
                x: 0.0,
                y: -52.0,
                z: 18.0,
                a_deg: if uses_b { None } else { Some(tilt_angle) },
                b_deg: if uses_b { Some(tilt_angle) } else { None },
                c_deg: Some(0.0),
                tool_axis: None,
                feed_mm_min: None,
            });
        }
        moves.push(Mill5SampledMove {
            kind: Mill5MoveKind::Line,
            x,
            y,
            z,
            a_deg: if uses_b { None } else { Some(tilt_angle) },
            b_deg: if uses_b { Some(tilt_angle) } else { None },
            c_deg: Some(c),
            tool_axis: None,
            feed_mm_min: Some(if idx == 0 { 600.0 } else { 850.0 }),
        });
    }

    Mill5ProgramPlan {
        program_name: "Translated Hybrid 5-Axis Part".to_string(),
        material: "7075-T6".to_string(),
        machine: Mill5MachineSpec {
            controller: controller.to_string(),
            kinematics,
            a_limits_deg: if uses_b { [-15.0, 15.0] } else { [-120.0, 120.0] },
            b_limits_deg: if uses_b { [-30.0, 110.0] } else { [-30.0, 30.0] },
            c_limits_deg: [-360.0, 360.0],
            travels_mm: [650.0, 500.0, 450.0],
            max_rpm: 8000.0,
            max_feed_mm_min: 6000.0,
            spindle_power_kw: 15.0,
            base_rpm: Some(1500.0),
            max_torque_nm: Some(95.0),
            trunnion_dia_mm: Some(500.0),
            remap_rotary_to_limits: uses_b,
        },
        stock: Mill5StockSpec::Tube {
            od_mm: 92.0,
            id_mm: 46.0,
            length_mm: 64.0,
            axis: "z".to_string(),
        },
        workholding: Mill5WorkholdingSpec {
            kind: Mill5WorkholdingKind::FiveAxisVise,
            grip_z_mm: -54.0,
            vise_top_z_mm: -54.0,
            riser_height_mm: 0.0,
        },
        datum: Mill5DatumSpec {
            work_offset: "G54".to_string(),
            x_zero: "stock_center".to_string(),
            y_zero: "stock_center".to_string(),
            z_zero: "stock_top".to_string(),
        },
        safety: Mill5SafetySpec {
            retract_z_mm: 30.0,
            clearance_z_mm: 2.0,
            clearance_sphere_rad_mm: 135.0,
            cut_direction: "climb".to_string(),
        },
        op1_transform: [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
        part_bounds_op1_mm: [[-45.0, -45.0, -60.0], [45.0, 45.0, 0.0]],
        tools: vec![
            sample_tool("em8", Mill5ToolKind::FlatEndMill, 8.0, 20.0, 38.0, 1),
            sample_tool("bm8", Mill5ToolKind::BallEndMill, 8.0, 18.0, 40.0, 2),
            sample_tool("d6", Mill5ToolKind::TwistDrill, 6.0, 32.0, 44.0, 3),
            // Unused tool must be pruned by `translate_mill5_program`!
            sample_tool("unused_em20", Mill5ToolKind::FlatEndMill, 20.0, 30.0, 50.0, 9),
        ],
        contours: vec![
            Mill5Contour2D {
                id: "rim_pocket".to_string(),
                vertices: rect_vertices(0.0, 0.0, 20.0, 14.0),
            },
            Mill5Contour2D {
                id: "circular_seat".to_string(),
                vertices: circle_vertices(0.0, 0.0, 16.0),
            },
            Mill5Contour2D {
                id: "unused_contour".to_string(),
                vertices: rect_vertices(0.0, 0.0, 10.0, 10.0),
            },
        ],
        point_sets: vec![
            Mill5Points2D {
                id: "top_bolts".to_string(),
                points: vec![[34.5, 0.0], [-34.5, 0.0]],
            },
            Mill5Points2D {
                id: "unused_pts".to_string(),
                points: vec![[0.0, 0.0]],
            },
        ],
        work_planes: vec![
            Mill5WorkPlane {
                label: "Top Face (+Z)".to_string(),
                tilt_a_deg: 0.0,
                tilt_b_deg: 0.0,
                rotate_c_deg: 0.0,
                origin_mm: [0.0, 0.0, 0.0],
                tool_axis: [0.0, 0.0, 1.0],
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 1.0, 0.0],
                is_top_plane: true,
                source_face_ids: vec![1],
                operations: vec![Mill5Op::Drill {
                    tool: "d6".to_string(),
                    rpm: 4500,
                    feed_mm_min: 420.0,
                    z_top: 0.0,
                    depth_mm: 12.0,
                    peck_mm: Some(4.0),
                    through: false,
                    points_id: "top_bolts".to_string(),
                    coolant: "flood".to_string(),
                }],
            },
            Mill5WorkPlane {
                label: "Tilted 30° Rim".to_string(),
                tilt_a_deg: if uses_b { 0.0 } else { tilt_angle },
                tilt_b_deg: if uses_b { tilt_angle } else { 0.0 },
                rotate_c_deg: 0.0,
                origin_mm: if uses_b { [46.0, 0.0, 0.0] } else { [0.0, 46.0, 0.0] },
                tool_axis: if uses_b { [0.5, 0.0, 0.866025] } else { [0.0, 0.5, 0.866025] },
                u_axis: [1.0, 0.0, 0.0],
                v_axis: [0.0, 1.0, 0.0],
                is_top_plane: false,
                source_face_ids: vec![2],
                operations: vec![Mill5Op::Pocket {
                    tool: "em8".to_string(),
                    rpm: 7500,
                    feed_mm_min: 950.0,
                    plunge_feed_mm_min: 300.0,
                    z_top: 0.0,
                    z_bottom: -8.0,
                    step_down_mm: 4.0,
                    step_over_mm: 3.6,
                    contour_id: "rim_pocket".to_string(),
                    island_contour_ids: vec![],
                    finish_allowance_mm: 0.0,
                    entry: "helix".to_string(),
                    coolant: "flood".to_string(),
                }],
            },
        ],
        simultaneous_ops: vec![Mill5Op::Sampled5Axis {
            label: "Shroud Blend 5-Axis".to_string(),
            tool: "bm8".to_string(),
            rtcp: true,
            feed_mode: "inverse_time".to_string(),
            rpm: 7600,
            feed_mm_min: 850.0,
            coolant: "flood".to_string(),
            strategy: "freeform_ball".to_string(),
            target_faces: vec![3],
            moves,
        }],
        coverage_summary: Mill5CoverageSummary::default(),
        warnings: vec![],
    }
}

#[test]
fn translated_mill5_program_compiles_simulates_verifies_and_certifies_across_all_15_controllers() {
    let machines = machines_for_flavor("mill_5axis");
    assert_eq!(machines.len(), 15);

    for machine in &machines {
        let kin = Mill5Kinematics::from_str_lossy(&machine.kinematics.archetype)
            .unwrap_or(Mill5Kinematics::TrunnionAc);
        let raw_plan = build_hybrid_mill5_plan_for_machine(&machine.id, kin);
        let translated = translate_mill5_program(&raw_plan, "Bridge Translated Hub")
            .expect("translate_mill5_program should succeed");

        // Verify unused tool, contour, and point set were pruned!
        assert_eq!(translated.tools.len(), 3, "unused tool should be pruned");
        assert!(translated.tools.iter().all(|t| t.id != "unused_em20"));
        assert_eq!(translated.contours.len(), 1, "unused contours should be pruned");
        assert_eq!(translated.point_sets.len(), 1, "unused point sets should be pruned");

        let dsl = render_mill5_clearnc(&translated);
        assert!(dsl.is_ascii(), "rendered ClearNC DSL must be strictly ASCII");
        assert!(dsl.contains("flavor:   mill_5axis"));
        assert!(dsl.contains("work_plane"));
        assert!(dsl.contains("sampled_5axis"));
        assert!(dsl.contains("rtcp:      true"));
        assert!(dsl.contains("feed_mode: inverse_time"));

        let cfg = ClearncCompileConfig {
            controller: Some(machine.id.clone()),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".to_string()),
            mill5_post: Mill5PostOptions {
                prove_mode: false,
                safe_restart: true,
            },
            certify: true,
            ..Default::default()
        };
        let outcome = compile_mill5_plan_with_config(&translated, &cfg);
        assert!(
            outcome.ok,
            "translated Mill5ProgramPlan failed on '{}' (kin={:?}):\nDSL:\n{}\nreplay={:?}\ngcv={:?}\ncert={:?}\nval={}",
            machine.id,
            kin,
            dsl,
            outcome.replay,
            outcome.gcode_verification,
            outcome.certification.as_ref().map(|c| (c.ok, &c.failures)),
            outcome.validation
        );

        let setups_nc = ordered_compiled_setup_nc(outcome.gcode.as_ref().expect("gcode"));
        let geom = verify_mill5_geometry(
            &Mill5GeomVerifyInput {
                clearnc_setups_nc: setups_nc,
                controller: Some(machine.id.clone()),
                clearnc_simulation: outcome.simulation.clone(),
                expected_tools: vec![1, 2, 3],
                expected_work_plane_count: 1,
                expect_rtcp: true,
                target_part_bounds: Some(AxisBounds3D {
                    x_min: -45.0,
                    x_max: 45.0,
                    y_min: -45.0,
                    y_max: 45.0,
                    z_min: -60.0,
                    z_max: 0.0,
                }),
                stock_bounds: None,
                clearnc_estimated_seconds: outcome.estimated_cycle_seconds,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(
            geom.overall_ok,
            "translated geom verify failed on '{}': {:?}",
            machine.id, geom.findings
        );
    }
}

#[test]
fn translate_mill5_rejects_empty_plans_and_normalizes_edge_datum() {
    let mut plan = build_hybrid_mill5_plan_for_machine("fanuc_5axis", Mill5Kinematics::TrunnionAc);
    plan.datum.x_zero = "left_edge".to_string();
    plan.datum.y_zero = "front_edge".to_string();
    let translated = translate_mill5_program(&plan, "").expect("edge datum should normalize");
    assert_eq!(translated.datum.x_zero, "stock_center");
    assert_eq!(translated.datum.y_zero, "stock_center");
    assert!(translated.warnings.iter().any(|w| w.contains("CNC-M15")));

    let mut empty = plan;
    empty.work_planes.clear();
    empty.simultaneous_ops.clear();
    let err = translate_mill5_program(&empty, "Empty").expect_err("empty plan must fail");
    assert!(err.to_string().contains("zero 3+2 or simultaneous"));
}

#[test]
fn translate_mill5_reassigned_pocket_updates_h_and_d_offsets_without_duplicates() {
    let mut plan = build_hybrid_mill5_plan_for_machine("fanuc_5axis", Mill5Kinematics::TrunnionAc);
    // Simulate upstream pocket collision (em8 and bm8 both claim pocket 3, H3, D3)
    // plus an unpocketed tool (d6 = None) while pocket 1 is free.
    plan.tools = vec![
        sample_tool("em8", Mill5ToolKind::FlatEndMill, 8.0, 20.0, 38.0, 3),
        sample_tool("bm8", Mill5ToolKind::BallEndMill, 8.0, 18.0, 40.0, 3),
        {
            let mut d = sample_tool("d6", Mill5ToolKind::TwistDrill, 6.0, 32.0, 44.0, 1);
            d.pocket = None;
            d.h_offset = None;
            d.d_offset = None;
            d
        },
    ];

    let translated =
        translate_mill5_program(&plan, "Pocket Collision Guard").expect("translation succeeds");
    assert_eq!(translated.tools.len(), 3);

    let pockets: std::collections::BTreeSet<u32> =
        translated.tools.iter().filter_map(|t| t.pocket).collect();
    let h_offs: std::collections::BTreeSet<u32> =
        translated.tools.iter().filter_map(|t| t.h_offset).collect();
    let d_offs: std::collections::BTreeSet<u32> =
        translated.tools.iter().filter_map(|t| t.d_offset).collect();

    assert_eq!(pockets.len(), 3, "every tool must have a unique pocket: {:?}", translated.tools);
    assert_eq!(h_offs.len(), 3, "every tool must have a unique h_offset: {:?}", translated.tools);
    assert_eq!(d_offs.len(), 3, "every tool must have a unique d_offset: {:?}", translated.tools);

    let em8 = translated.tools.iter().find(|t| t.id == "em8").unwrap();
    let bm8 = translated.tools.iter().find(|t| t.id == "bm8").unwrap();
    assert_eq!((em8.pocket, em8.h_offset, em8.d_offset), (Some(3), Some(3), Some(3)));
    assert_ne!(bm8.pocket, Some(3), "colliding bm8 pocket must be reassigned");
    assert_eq!(bm8.h_offset, bm8.pocket, "reassigned bm8 h_offset must follow new pocket");
    assert_eq!(bm8.d_offset, bm8.pocket, "reassigned bm8 d_offset must follow new pocket");

    for t in &translated.tools {
        let off = translated.tool_offsets.get(&t.id).expect("offset entry");
        assert_eq!(off.tool_number, t.pocket.unwrap() as usize);
        assert_eq!(off.length_offset, t.h_offset.unwrap() as usize);
        assert_eq!(off.diameter_offset, t.d_offset.unwrap() as usize);
    }

    let dsl = render_mill5_clearnc(&translated);
    assert!(
        dsl.contains("tool em8 {") && dsl.contains("pocket: 3, h_offset: 3, d_offset: 3"),
        "em8 keeps pocket 3/H3/D3:\n{dsl}"
    );
    assert!(
        !dsl.contains("tool bm8 {")
            || !dsl
                .lines()
                .find(|l| l.contains("tool bm8 {"))
                .unwrap()
                .contains("h_offset: 3"),
        "reassigned bm8 must NOT keep duplicate h_offset: 3:\n{dsl}"
    );
}
