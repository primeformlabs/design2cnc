//! End-to-end tests for the 5-axis (`mill_5axis`) facade in `design2cnc`:
//! 1. `build_mill5_setup` parity across all 15 built-in ClearNC `mill_5axis` profiles.
//! 2. Synthetic 3+2 compound-tilted-plane part with `ProcessOverride::Auto` -> classifies
//!    `mill_5axis`, generates ClearNC + verified G-code + passes `certify`, `simulation`,
//!    `geom_verify`, `setup_card`, `process_health`, `tool_setup_gcode`, and `cad_mesh` across
//!    Fanuc, Mitsubishi M80, Siemens 840D, Haas UMC-750, and Okuma MU-5000V.
//! 3. Forced `ProcessOverride::Mill3axis` on a 5-axis part fast-fails in milliseconds with
//!    `mill3axis_unsupported_5axis_geometry`.
//! 4. Full E2E benchmark on `C:\Users\Rajesh\Downloads\The Part - @emm0sh.step` (when present on
//!    disk) with `ProcessOverride::Auto`, `certify: true`, `include_simulation: true`, and
//!    `include_geom_verify: true`.

use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use design2cnc::{
    build_mill5_setup, detect_five_axis_from_mfg_model, step_to_nc, MfgPartModel, Mill5Kinematics,
    Mill5PostOptions, MillingPlanConfig, PresetOverrides, ProcessOverride, StepSession,
    StepToNcError, StepToNcRequest, ToolSetupOptions,
};
use solidcore_ops::affine::{rotation, translation};
use solidcore_ops::boolean::{boolean, BooleanOp};
use solidcore_ops::{make_box, make_cylinder, Body};

fn subtract_solid(a: Body, b: Body) -> Body {
    boolean(a, b, BooleanOp::Subtract)
        .expect("boolean subtract failed")
        .expect("boolean subtract empty")
}

/// Synthesize a 3+2 indexed 5-axis block with a top pocket, a vertical top hole, and two
/// compound-3D tilted holes (> 15° from all 3 principal planes), exported to ISO-10303-21 STEP.
fn build_synthetic_3plus2_tilted_step_bytes() -> Vec<u8> {
    let mut part = make_box([-40.0, -35.0, 0.0], [80.0, 70.0, 50.0]).unwrap();

    // Top rectangular pocket (+Z)
    let top_pocket = make_box([-18.0, -14.0, 42.0], [36.0, 28.0, 12.0]).unwrap();
    part = subtract_solid(part, top_pocket);

    // Vertical top drilled hole (+Z)
    let top_hole = make_cylinder([28.0, 22.0, 28.0], 4.0, 26.0).unwrap();
    part = subtract_solid(part, top_hole);

    // Compound-3D tilted hole #1: tilted 30° around X then rotated 35° around Z (axis is compound 3D).
    let tilted_1 = make_cylinder([0.0, 0.0, 0.0], 5.0, 34.0).unwrap();
    tilted_1
        .transform(&rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 30.0_f64.to_radians()).unwrap())
        .unwrap();
    tilted_1
        .transform(&rotation([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], 35.0_f64.to_radians()).unwrap())
        .unwrap();
    tilted_1
        .transform(&translation([-22.0, 16.0, 28.0]).unwrap())
        .unwrap();
    part = subtract_solid(part, tilted_1);

    // Compound-3D tilted hole #2: tilted 30° around X then rotated -35° around Z.
    let tilted_2 = make_cylinder([0.0, 0.0, 0.0], 5.0, 34.0).unwrap();
    tilted_2
        .transform(&rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 30.0_f64.to_radians()).unwrap())
        .unwrap();
    tilted_2
        .transform(&rotation([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], -35.0_f64.to_radians()).unwrap())
        .unwrap();
    tilted_2
        .transform(&translation([22.0, -16.0, 28.0]).unwrap())
        .unwrap();
    part = subtract_solid(part, tilted_2);

    let model = MfgPartModel::from_body(&part).expect("MfgPartModel::from_body");
    let shape = sc_occ::TopoDS::TopoDS_Shape::from_solidcore_brep(Arc::clone(model.brep()));
    let mut writer = sc_occ::STEPControl::STEPControl_Writer::new();
    writer
        .Transfer(&shape, sc_occ::STEPControl::STEPControl_AsIs)
        .expect("STEP transfer");
    writer
        .write_to_bytes("synthetic_3plus2_tilted.step")
        .expect("STEP export")
}

#[test]
fn mill5_preset_setup_resolves_all_15_clearnc_profiles() {
    let profiles = clearnc::machines_for_flavor("mill_5axis");
    assert_eq!(profiles.len(), 15, "expected 15 built-in ClearNC mill_5axis profiles");

    for prof in &profiles {
        let setup = build_mill5_setup(&PresetOverrides {
            material_family: Some("aluminum"),
            controller: Some(&prof.id),
            ..Default::default()
        });
        assert_eq!(setup.controller, prof.id);
        assert_eq!(setup.machine.controller, prof.id);
        let expected_kin = Mill5Kinematics::from_str_lossy(&prof.kinematics.archetype)
            .expect("known mill_5axis kinematics");
        assert_eq!(setup.machine.kinematics, expected_kin, "{}", prof.id);
        assert_eq!(
            setup.machine.remap_rotary_to_limits,
            prof.options.remap_rotary_to_limits,
            "{}",
            prof.id
        );
        if let Some(a) = prof.kinematics.a_limits_deg {
            assert_eq!(setup.machine.a_limits_deg, a, "{}", prof.id);
        }
        if let Some(b) = prof.kinematics.b_limits_deg {
            assert_eq!(setup.machine.b_limits_deg, b, "{}", prof.id);
        }
        if let Some(c) = prof.kinematics.c_limits_deg {
            assert_eq!(setup.machine.c_limits_deg, c, "{}", prof.id);
        }
        assert_eq!(
            setup.machine.travels_mm,
            [
                prof.kinematics.x_travel_mm,
                prof.kinematics.y_travel_mm,
                prof.kinematics.z_travel_mm,
            ],
            "{}",
            prof.id
        );
        assert_eq!(
            setup.machine.max_rpm, prof.kinematics.max_spindle_rpm as f64,
            "{}",
            prof.id
        );
        assert!(!setup.tools.is_empty(), "default 5-axis crib must not be empty");
    }
}

#[test]
fn synthetic_3plus2_auto_classifies_and_certifies_across_5axis_controllers() {
    let step_bytes = build_synthetic_3plus2_tilted_step_bytes();

    // Verify fast Tier-0 detector classifies our synthetic part as 5-axis.
    let session = StepSession::from_step_bytes(&step_bytes, None, Some("tilted_block"))
        .expect("StepSession::from_step_bytes");
    let assessment = detect_five_axis_from_mfg_model(session.mfg_model());
    assert!(
        assessment.is_five_axis,
        "expected synthetic tilted part to detect as 5-axis, got: {assessment:?}"
    );

    let controllers = [
        "fanuc_5axis",
        "mitsubishi_m80_5axis",
        "siemens_840d",
        "haas_umc750",
        "okuma_mu5000v",
    ];

    for ctrl in controllers {
        let res = step_to_nc(
            &step_bytes,
            &StepToNcRequest {
                part_name: Some(format!("tilted_3plus2_{ctrl}")),
                material_family: Some("aluminum".into()),
                material_grade: Some("AL6061-T6".into()),
                process_override: Some(ProcessOverride::Auto),
                controller: Some(ctrl.into()),
                include_simulation: true,
                include_geom_verify: true,
                include_cad_mesh: true,
                mill5_post: Some(Mill5PostOptions {
                    prove_mode: false,
                    safe_restart: true,
                }),
                tool_setup: Some(ToolSetupOptions {
                    include_all_tools: true,
                    ..Default::default()
                }),
                certify: true,
                normalize_crlf: true,
                ..Default::default()
            },
        )
        .unwrap_or_else(|e| panic!("step_to_nc failed on {ctrl}: {e}"));

        assert!(
            res.ok,
            "[{ctrl}] expected ok=true, errors={:?}\nwarnings={:?}\nclearnc:\n{}",
            res.errors, res.warnings, res.clearnc_source
        );
        assert_eq!(res.process_family, "mill_5axis", "[{ctrl}]");
        assert_eq!(
            res.classification_summary.family.as_deref(),
            Some("mill_5axis"),
            "[{ctrl}]"
        );
        assert!(
            res.clearnc_source.contains("flavor:   mill_5axis"),
            "[{ctrl}] ClearNC must use mill_5axis flavor"
        );
        assert!(
            !res.setups_nc.is_empty() && res.setups_nc.iter().all(|(_, nc)| !nc.trim().is_empty()),
            "[{ctrl}] expected non-empty compiled G-code"
        );
        assert!(
            res.setups_nc.iter().all(|(_, nc)| nc.contains("\r\n")),
            "[{ctrl}] expected CRLF-normalized G-code"
        );
        assert!(
            res.certification.as_ref().is_some_and(|c| c.ok),
            "[{ctrl}] expected certification ok=true: {:?}",
            res.certification
        );
        assert!(
            res.geom_verify.as_ref().is_some_and(|g| g.overall_ok),
            "[{ctrl}] expected geom_verify overall_ok=true: {:?}",
            res.geom_verify
        );
        assert!(
            res.replay_summary.as_ref().is_some_and(|r| r.ok),
            "[{ctrl}] expected replay ok=true: {:?}",
            res.replay_summary
        );
        assert!(res.simulation.is_some(), "[{ctrl}] expected simulation");
        assert!(res.setup_card.is_some(), "[{ctrl}] expected setup_card");
        assert!(res.process_health.is_some(), "[{ctrl}] expected process_health");
        assert!(
            res.tool_setup_gcode.is_some(),
            "[{ctrl}] expected tool_setup_gcode"
        );
        assert!(
            res.cad_mesh
                .as_ref()
                .is_some_and(|m| m.frame == "op1_datum" && m.triangle_count > 0),
            "[{ctrl}] expected Op 1 aligned cad_mesh"
        );
    }
}

#[test]
fn forced_mill3axis_on_5axis_part_fast_fails_with_clear_error() {
    let step_bytes = build_synthetic_3plus2_tilted_step_bytes();
    let session = StepSession::from_step_bytes(&step_bytes, None, Some("tilted_fast_fail"))
        .expect("StepSession::from_step_bytes");

    // 1. Staged API fast-fail timing check (must be milliseconds, not minutes!)
    let t0 = Instant::now();
    let setup = design2cnc::build_milling_setup(&PresetOverrides::default());
    let err = session
        .plan_milling(&MillingPlanConfig::new(setup))
        .expect_err("forced 3-axis milling on a 5-axis part must fast-fail");
    let staged_ms = t0.elapsed().as_millis();
    let msg = err.to_string();
    assert!(
        matches!(err, StepToNcError::MillingPlan(_))
            && msg.contains("mill3axis_unsupported_5axis_geometry"),
        "expected mill3axis_unsupported_5axis_geometry error, got: {msg}"
    );
    assert!(
        staged_ms < 2_000,
        "staged plan_milling fast-fail took {staged_ms}ms (expected < 2000ms)"
    );

    // 2. One-shot API forced `--process mill3axis` fast-fail check.
    let err2 = step_to_nc(
        &step_bytes,
        &StepToNcRequest {
            part_name: Some("tilted_forced_3x".into()),
            process_override: Some(ProcessOverride::Mill3axis),
            ..Default::default()
        },
    )
    .expect_err("one-shot forced mill_3axis on a 5-axis part must fast-fail");
    assert!(
        err2.to_string().contains("mill3axis_unsupported_5axis_geometry"),
        "unexpected one-shot error: {err2}"
    );
}

#[test]
fn emm0sh_step_end_to_end_auto_mill5_certify_simulate_and_geom_verify() {
    let step_path = Path::new(r"C:\Users\Rajesh\Downloads\The Part - @emm0sh.step");
    if !step_path.exists() {
        eprintln!(
            "Skipping @emm0sh E2E test: {} not present on disk",
            step_path.display()
        );
        return;
    }

    let step_bytes = std::fs::read(step_path).expect("read @emm0sh STEP");

    // 1. Verify fast-fail gate on @emm0sh when forcing mill_3axis via staged session.
    let t_load = Instant::now();
    let session = StepSession::from_step_bytes(&step_bytes, None, Some("emm0sh_part"))
        .expect("StepSession::from_step_bytes(@emm0sh)");
    let load_ms = t_load.elapsed().as_millis();

    let t_fastfail = Instant::now();
    let m3_setup = design2cnc::build_milling_setup(&PresetOverrides::default());
    let fast_err = session
        .plan_milling(&MillingPlanConfig::new(m3_setup))
        .expect_err("@emm0sh forced mill_3axis must fast-fail");
    let fastfail_ms = t_fastfail.elapsed().as_millis();
    assert!(
        fast_err
            .to_string()
            .contains("mill3axis_unsupported_5axis_geometry"),
        "unexpected fast-fail error on @emm0sh: {fast_err}"
    );
    assert!(
        fastfail_ms < 500,
        "@emm0sh forced mill_3axis fast-fail took {fastfail_ms}ms (expected < 500ms)"
    );

    // 2. Full one-shot E2E with ProcessOverride::Auto + certify + simulation + geom_verify.
    // Note: MfgModelCache already cached the parsed MfgPartModel from step 1.
    let t_e2e = Instant::now();
    let res = step_to_nc(
        &step_bytes,
        &StepToNcRequest {
            part_name: Some("emm0sh_5axis".into()),
            material_family: Some("aluminum".into()),
            material_grade: Some("AL6061-T6".into()),
            process_override: Some(ProcessOverride::Auto),
            controller: Some("fanuc_5axis".into()),
            include_simulation: true,
            include_geom_verify: true,
            include_cad_mesh: true,
            certify: true,
            ..Default::default()
        },
    )
    .expect("step_to_nc(@emm0sh)");
    let e2e_ms = t_e2e.elapsed().as_millis();

    let nc_bytes: usize = res.setups_nc.iter().map(|(_, s)| s.len()).sum();
    eprintln!(
        "[@emm0sh E2E] load={}ms fastfail_3x={}ms e2e={}ms ok={} family={} cls={:?} clearnc_lines={} nc_bytes={} cycle_s={:.1} cert_ok={:?} geom_ok={:?} replay_ok={:?} errors={:?}",
        load_ms,
        fastfail_ms,
        e2e_ms,
        res.ok,
        res.process_family,
        res.classification_summary.family,
        res.clearnc_source.lines().count(),
        nc_bytes,
        res.estimated_cycle_seconds.unwrap_or(0.0),
        res.certification.as_ref().map(|c| c.ok),
        res.geom_verify.as_ref().map(|g| g.overall_ok),
        res.replay_summary.as_ref().map(|r| r.ok),
        res.errors,
    );

    assert!(
        res.ok,
        "@emm0sh E2E failed: errors={:?}\nwarnings={:?}",
        res.errors, res.warnings
    );
    assert_eq!(res.process_family, "mill_5axis");
    assert_eq!(
        res.classification_summary.family.as_deref(),
        Some("mill_5axis")
    );
    assert!(res.clearnc_source.contains("flavor:   mill_5axis"));
    assert!(
        !res.setups_nc.is_empty() && nc_bytes > 200,
        "expected substantial compiled 5-axis G-code, got {nc_bytes} bytes"
    );
    assert!(
        res.certification.as_ref().is_some_and(|c| c.ok),
        "@emm0sh certification failed: {:?}",
        res.certification
    );
    assert!(
        res.geom_verify.as_ref().is_some_and(|g| g.overall_ok),
        "@emm0sh geom_verify failed: {:?}",
        res.geom_verify
    );
    assert!(
        res.replay_summary.as_ref().is_some_and(|r| r.ok),
        "@emm0sh replay failed: {:?}",
        res.replay_summary
    );
    assert!(res.simulation.is_some());
    assert!(res.setup_card.is_some());
    assert!(res.process_health.is_some());
}
