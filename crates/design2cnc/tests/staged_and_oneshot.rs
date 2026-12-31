//! Integration tests for `d2o-step-to-nc` Staged API (D2O zero-overhead reuse) and One-Shot API.

use std::path::PathBuf;
use std::sync::Arc;

use design2cnc::{
    build_milling_setup, compile_and_verify, render_milling_clearnc, step_to_nc,
    translate_milling_to_clearnc, CompileAndVerifyOptions, MillingPlanConfig, PresetOverrides,
    ProcessOverride, StepSession, StepToNcRequest,
};

/// Where `test_files` is: the d2o repository, around this one or in the folder next to it.
fn repo_root() -> PathBuf {
    let around = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");
    let beside = around.join("d2o");
    if beside.join("test_files").is_dir() { beside } else { around }
}

#[test]
fn staged_api_milling_reuses_single_mfg_model_zero_copy() {
    let step_path = repo_root().join("test_files/fixture_demos/fixture_demo_hard_jaw_pocket_plate.step");
    let step_bytes = std::fs::read(&step_path).expect("read milling STEP fixture");

    let session = StepSession::from_step_bytes(&step_bytes, None, Some("hard_jaw_pocket_plate"))
        .expect("StepSession::from_step_bytes");
    let model_ptr_1 = Arc::as_ptr(session.mfg_model());

    // Zero-copy re-entry from an existing Arc<MfgPartModel>
    let session2 = StepSession::from_mfg_model(
        Arc::clone(session.mfg_model()),
        Some(Arc::from(step_bytes.as_slice())),
        Some("hard_jaw_pocket_plate"),
    );
    assert_eq!(model_ptr_1, Arc::as_ptr(session2.mfg_model()));

    let cls = session2.classify().expect("classify");
    assert!(cls.family.is_some(), "expected classified family");

    let setup = build_milling_setup(&PresetOverrides {
        material_family: Some("aluminum"),
        material_grade: Some("AL6061-T6"),
        controller: Some("mitsubishi_m80"),
        ..Default::default()
    });
    let planned = session2
        .plan_milling(&MillingPlanConfig::new(setup))
        .expect("plan_milling");
    let bridge = session2.clearnc_mfg_bridge();
    let plan = translate_milling_to_clearnc(
        &planned.program,
        "hard_jaw_pocket_plate",
        &planned.state,
        &planned.posted,
        Some(&bridge),
    )
    .expect("translate_milling_to_clearnc");
    let source = render_milling_clearnc(&plan);
    assert!(source.contains("program "), "expected ClearNC program source");

    let outcome = compile_and_verify(
        &source,
        &CompileAndVerifyOptions {
            controller: Some(plan.controller.clone()),
            tooling_map: Some(plan.tooling_map.iter().map(|(k, &v)| (k.clone(), v)).collect()),
            tool_offsets: Some(plan.tool_offsets.clone()),
            ..Default::default()
        },
    );
    assert!(outcome.ok, "expected compiled & verified milling NC");
    assert!(outcome.gcode.is_some());
    assert!(outcome.replay.as_ref().is_some_and(|r| r.ok));
}

#[test]
fn oneshot_api_milling_and_lathe_real_step() {
    // 1. Milling one-shot (auto-classified)
    let mill_bytes = std::fs::read(
        repo_root().join("test_files/fixture_demos/fixture_demo_hard_jaw_pocket_plate.step"),
    )
    .expect("read milling STEP");
    let mill_res = step_to_nc(
        &mill_bytes,
        &StepToNcRequest {
            part_name: Some("hard_jaw_pocket_plate".to_string()),
            material_family: Some("aluminum".to_string()),
            material_grade: Some("AL6061-T6".to_string()),
            controller: Some("mitsubishi_m80".to_string()),
            include_geom_verify: true,
            ..Default::default()
        },
    )
    .expect("oneshot milling step_to_nc");
    assert!(mill_res.ok, "milling oneshot failed: {:?}", mill_res.errors);
    assert_eq!(mill_res.process_family, "mill_3axis");
    assert!(!mill_res.setups_nc.is_empty());
    assert!(mill_res.geom_verify.as_ref().is_some_and(|g| g.overall_ok));

    // 2. Lathe one-shot (auto-classified turning shaft)
    let lathe_bytes =
        std::fs::read(repo_root().join("test_files/local-bench/stepped_shaft_20_14.step"))
            .expect("read lathe STEP");
    let lathe_res = step_to_nc(
        &lathe_bytes,
        &StepToNcRequest {
            part_name: Some("stepped_shaft_20_14".to_string()),
            material_family: Some("steel".to_string()),
            material_grade: Some("EN8".to_string()),
            process_override: Some(ProcessOverride::Auto),
            controller: Some("syntec_22ta".to_string()),
            lathe_purpose: Some("quote".to_string()),
            ..Default::default()
        },
    )
    .expect("oneshot lathe step_to_nc");
    assert!(lathe_res.ok, "lathe oneshot failed: {:?}", lathe_res.errors);
    assert_eq!(lathe_res.process_family, "lathe");
    assert!(!lathe_res.setups_nc.is_empty());
    assert!(lathe_res.replay_summary.as_ref().is_some_and(|r| r.ok));
    // v0.1.0 backwards compat: cad_mesh omitted when not requested
    assert!(lathe_res.cad_mesh.is_none());
    let json = serde_json::to_string(&lathe_res).expect("serialize");
    assert!(!json.contains("\"cad_mesh\""));
}

fn base64_decode(input: &str) -> Vec<u8> {
    fn val(b: u8) -> u8 {
        match b {
            b'A'..=b'Z' => b - b'A',
            b'a'..=b'z' => b - b'a' + 26,
            b'0'..=b'9' => b - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => 0,
        }
    }
    let bytes = input.as_bytes();
    assert_eq!(bytes.len() % 4, 0, "base64 length must be multiple of 4");
    let mut out = Vec::with_capacity(bytes.len() / 4 * 3);
    for chunk in bytes.chunks_exact(4) {
        let a = val(chunk[0]) as u32;
        let b = val(chunk[1]) as u32;
        let c = val(chunk[2]) as u32;
        let d = val(chunk[3]) as u32;
        let n = (a << 18) | (b << 12) | (c << 6) | d;
        out.push(((n >> 16) & 0xff) as u8);
        if chunk[2] != b'=' {
            out.push(((n >> 8) & 0xff) as u8);
        }
        if chunk[3] != b'=' {
            out.push((n & 0xff) as u8);
        }
    }
    out
}

fn assert_valid_cad_mesh(mesh: &design2cnc::CadMeshPayload) {
    assert_eq!(mesh.format, "indexed_f32_le_b64");
    assert_eq!(mesh.units, "mm");
    assert!(mesh.vertex_count > 0);
    assert!(mesh.triangle_count > 0);
    assert!(mesh.edge_segment_count > 0);

    let pos_bytes = base64_decode(&mesh.positions_f32_b64);
    let norm_bytes = base64_decode(&mesh.normals_f32_b64);
    let idx_bytes = base64_decode(&mesh.indices_u32_b64);
    assert_eq!(pos_bytes.len(), mesh.vertex_count * 12);
    assert_eq!(norm_bytes.len(), mesh.vertex_count * 12);
    assert_eq!(idx_bytes.len(), mesh.triangle_count * 12);

    // Verify all positions & unit normals are finite
    for c in pos_bytes.chunks_exact(4) {
        let f = f32::from_le_bytes(c.try_into().unwrap());
        assert!(f.is_finite(), "non-finite position f32");
    }
    for tri_n in norm_bytes.chunks_exact(12) {
        let nx = f32::from_le_bytes(tri_n[0..4].try_into().unwrap());
        let ny = f32::from_le_bytes(tri_n[4..8].try_into().unwrap());
        let nz = f32::from_le_bytes(tri_n[8..12].try_into().unwrap());
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        assert!(len.is_finite() && (len - 1.0).abs() < 1e-3, "non-unit normal len={len}");
    }
    for idx_c in idx_bytes.chunks_exact(4) {
        let idx = u32::from_le_bytes(idx_c.try_into().unwrap()) as usize;
        assert!(idx < mesh.vertex_count, "index out of bounds");
    }

    let edge_b64 = mesh.edges_f32_b64.as_ref().expect("expected crease edges");
    let edge_bytes = base64_decode(edge_b64);
    assert_eq!(edge_bytes.len(), mesh.edge_segment_count * 24);
    for c in edge_bytes.chunks_exact(4) {
        let f = f32::from_le_bytes(c.try_into().unwrap());
        assert!(f.is_finite(), "non-finite edge coord");
    }
}

#[test]
fn v020_preview_only_and_op1_datum_aligned_cad_meshes() {
    // 1. Milling: preview_only (raw_step) + include_cad_mesh (op1_datum)
    let mill_bytes = std::fs::read(
        repo_root().join("test_files/fixture_demos/fixture_demo_hard_jaw_pocket_plate.step"),
    )
    .expect("read milling STEP");
    let mill_preview = step_to_nc(
        &mill_bytes,
        &StepToNcRequest {
            part_name: Some("hard_jaw_pocket_plate".to_string()),
            preview_only: true,
            ..Default::default()
        },
    )
    .expect("milling preview_only");
    assert!(mill_preview.ok);
    assert_eq!(mill_preview.process_family, "mill_3axis");
    assert!(mill_preview.clearnc_source.is_empty());
    let pm = mill_preview.cad_mesh.as_ref().expect("preview cad_mesh");
    assert_eq!(pm.frame, "raw_step");
    assert_eq!(pm.coordinate_convention, "raw_step_mm");
    assert_valid_cad_mesh(pm);

    let mill_full = step_to_nc(
        &mill_bytes,
        &StepToNcRequest {
            part_name: Some("hard_jaw_pocket_plate".to_string()),
            material_family: Some("aluminum".to_string()),
            material_grade: Some("AL6061-T6".to_string()),
            controller: Some("mitsubishi_m80".to_string()),
            include_cad_mesh: true,
            ..Default::default()
        },
    )
    .expect("milling include_cad_mesh");
    assert!(mill_full.ok);
    let mm = mill_full.cad_mesh.as_ref().expect("milling op1 cad_mesh");
    assert_eq!(mm.frame, "op1_datum");
    assert_eq!(mm.coordinate_convention, "mill_op1_workpiece");
    assert_valid_cad_mesh(mm);
    // Stock is 100x62x24 centered at XY=(0,0), Z in [-24, 0]: target part must sit centered inside stock!
    assert!(mm.bbox_mm.min[0] >= -50.1 && mm.bbox_mm.max[0] <= 50.1, "mill X bbox {:?}", mm.bbox_mm);
    assert!(mm.bbox_mm.min[1] >= -31.1 && mm.bbox_mm.max[1] <= 31.1, "mill Y bbox {:?}", mm.bbox_mm);
    assert!(mm.bbox_mm.min[2] >= -24.1 && mm.bbox_mm.max[2] <= 0.1, "mill Z bbox {:?}", mm.bbox_mm);
    assert!((mm.bbox_mm.min[0] + mm.bbox_mm.max[0]).abs() < 0.1, "mill X centered {:?}", mm.bbox_mm);
    assert!((mm.bbox_mm.min[1] + mm.bbox_mm.max[1]).abs() < 0.1, "mill Y centered {:?}", mm.bbox_mm);

    // 2. Lathe stepped_shaft_20_14: preview_only + include_cad_mesh (op1_datum)
    let shaft_bytes =
        std::fs::read(repo_root().join("test_files/local-bench/stepped_shaft_20_14.step"))
            .expect("read shaft STEP");
    let shaft_preview = step_to_nc(
        &shaft_bytes,
        &StepToNcRequest {
            part_name: Some("stepped_shaft_20_14".to_string()),
            preview_only: true,
            ..Default::default()
        },
    )
    .expect("shaft preview_only");
    assert!(shaft_preview.ok);
    assert_eq!(shaft_preview.process_family, "lathe");
    let spm = shaft_preview.cad_mesh.as_ref().expect("shaft preview mesh");
    assert_eq!(spm.frame, "raw_step");
    assert_valid_cad_mesh(spm);

    let shaft_full = step_to_nc(
        &shaft_bytes,
        &StepToNcRequest {
            part_name: Some("stepped_shaft_20_14".to_string()),
            material_family: Some("steel".to_string()),
            material_grade: Some("EN8".to_string()),
            controller: Some("syntec_22ta".to_string()),
            lathe_purpose: Some("quote".to_string()),
            include_cad_mesh: true,
            ..Default::default()
        },
    )
    .expect("shaft include_cad_mesh");
    assert!(shaft_full.ok);
    let sm = shaft_full.cad_mesh.as_ref().expect("shaft op1 mesh");
    assert_eq!(sm.frame, "op1_datum");
    assert_eq!(sm.coordinate_convention, "lathe_op1_spindle_z");
    assert_valid_cad_mesh(sm);
    // Finished front face at Z = 0, extending into -Z, centered on X=0, Y=0
    assert!(sm.bbox_mm.max[2].abs() < 0.1, "shaft front Z should be 0: {:?}", sm.bbox_mm);
    assert!(sm.bbox_mm.min[2] < -1.0, "shaft extends into -Z: {:?}", sm.bbox_mm);
    assert!((sm.bbox_mm.min[0] + sm.bbox_mm.max[0]).abs() < 0.1, "shaft X centered: {:?}", sm.bbox_mm);
    assert!((sm.bbox_mm.min[1] + sm.bbox_mm.max[1]).abs() < 0.1, "shaft Y centered: {:?}", sm.bbox_mm);

    // 3. Lathe pin.STEP: include_cad_mesh (op1_datum, L=115mm, max OD=44mm -> R=22mm)
    let pin_bytes =
        std::fs::read(repo_root().join("test_files/fixture_demos/cnc_turning/pin.STEP"))
            .expect("read pin STEP");
    let pin_full = step_to_nc(
        &pin_bytes,
        &StepToNcRequest {
            part_name: Some("pin".to_string()),
            material_family: Some("steel".to_string()),
            material_grade: Some("EN8".to_string()),
            controller: Some("syntec_22ta".to_string()),
            lathe_purpose: Some("quote".to_string()),
            include_cad_mesh: true,
            ..Default::default()
        },
    )
    .expect("pin include_cad_mesh");
    assert!(pin_full.ok);
    let pin_m = pin_full.cad_mesh.as_ref().expect("pin op1 mesh");
    assert_eq!(pin_m.frame, "op1_datum");
    assert_eq!(pin_m.coordinate_convention, "lathe_op1_spindle_z");
    assert_valid_cad_mesh(pin_m);
    assert!(pin_m.bbox_mm.max[2].abs() < 0.1, "pin front Z=0: {:?}", pin_m.bbox_mm);
    assert!((pin_m.bbox_mm.min[2] + 115.0).abs() < 0.1, "pin back Z=-115: {:?}", pin_m.bbox_mm);
    assert!((pin_m.dimensions_mm.x - 44.0).abs() < 0.1, "pin OD X=44: {:?}", pin_m.dimensions_mm);
    assert!((pin_m.dimensions_mm.y - 44.0).abs() < 0.1, "pin OD Y=44: {:?}", pin_m.dimensions_mm);
}

#[test]
fn issue_2293_taper_2grooves_simple_bore_preserves_shoulder_and_uses_tailstock_with_60deg_center_drill() {
    let step_bytes = std::fs::read(
        repo_root().join("test_files/local-bench/F_taper_2grooves_simple_bore.step"),
    )
    .expect("read F_taper_2grooves_simple_bore.step");

    let res = step_to_nc(
        &step_bytes,
        &StepToNcRequest {
            part_name: Some("F_taper_2grooves_simple_bore".to_string()),
            material_family: Some("aluminum".to_string()),
            material_grade: Some("AL6061-T6".to_string()),
            controller: Some("syntec_22ta".to_string()),
            lathe_purpose: Some("quote".to_string()),
            ..Default::default()
        },
    )
    .expect("step_to_nc for F_taper_2grooves_simple_bore");

    assert!(res.ok, "step_to_nc failed: errors={:?}\nsrc=\n{}", res.errors, res.clearnc_source);
    assert_eq!(res.process_family, "lathe");
    let src = &res.clearnc_source;

    // 1. OD profile must preserve the Ø22 journal & vertical shoulder corner at Z=-16mm
    assert!(src.contains("start dia 19mm, z 0mm"), "missing front chamfer start:\n{src}");
    assert!(src.contains("line dia 22mm, z -1.5mm"), "missing front chamfer end:\n{src}");
    assert!(src.contains("line dia 22mm, z -16mm"), "dropped OD shoulder corner (dia 22mm, z -16mm):\n{src}");
    assert!(src.contains("line dia 30mm, z -16mm"), "missing shoulder top (dia 30mm, z -16mm):\n{src}");
    assert!(src.contains("line dia 40mm, z -64mm"), "missing rear shoulder bottom:\n{src}");
    assert!(src.contains("line dia 48mm, z -64mm"), "missing rear shoulder top:\n{src}");

    // 2. Tailstock workflow sequencing: Face -> Center Drill -> Tailstock Engage -> OD turn/groove -> Tailstock Retract -> Drill -> Part Off
    let idx_face = src.find("\n    face {").expect("face op");
    let idx_cd = src.find("\n    center_drill {").expect("center_drill op");
    let idx_engage = src.find("action: engage").expect("tailstock engage");
    let idx_rough = src.find("\n    turn_rough {").expect("turn_rough op");
    let idx_finish = src.find("\n    turn_finish {").expect("turn_finish op");
    let idx_retract = src.find("action: retract").expect("tailstock retract");
    let idx_drill = src.find("\n    drill {").expect("through-drill op");
    let idx_partoff = src.find("\n    part_off {").expect("part_off op");
    assert!(
        idx_face < idx_cd
            && idx_cd < idx_engage
            && idx_engage < idx_rough
            && idx_rough < idx_finish
            && idx_finish < idx_retract
            && idx_retract < idx_drill
            && idx_drill < idx_partoff,
        "unexpected lathe operation sequence:\n{src}"
    );
    assert_eq!(src.matches("\n    center_drill {").count(), 1, "expected single 60-deg center_drill:\n{src}");

    // 3. 60-degree DIN 333 center-drill tool geometry & plunge depth past pilot length
    assert!(src.contains("angle: 60deg"), "center_drill missing angle: 60deg:\n{src}");
    assert!(src.contains("shank_dia:"), "center_drill missing shank_dia:\n{src}");
    // ClearNC knows body_dia (countersink body of a stepped center drill) since its validator checks it against dia.
    assert!(src.contains("body_dia: 5mm"), "center_drill missing body_dia:\n{src}");

    // 4. Zero ClearNC validation diagnostics (0 errors, 0 warnings including 0 CNC-L12)
    let diags = res
        .validation
        .get("diagnostics")
        .and_then(|v| v.as_array())
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    assert!(
        diags.is_empty(),
        "expected 0 ClearNC diagnostics, got: {diags:?}\nsrc=\n{src}"
    );
    assert!(
        res.replay_summary.as_ref().is_some_and(|r| r.ok),
        "expected clean ClearNC replay: {:?}",
        res.replay_summary
    );
}

#[test]
fn aluminum_stepped_shaft_has_no_duplicate_od_tools_or_redundant_finish_passes() {
    let step_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/step/stepped_shaft_20_14.step");
    let step_bytes = std::fs::read(&step_path).expect("read examples/step/stepped_shaft_20_14.step");

    let res = step_to_nc(
        &step_bytes,
        &StepToNcRequest {
            part_name: Some("stepped_shaft_al".to_string()),
            material_family: Some("aluminum".to_string()),
            material_grade: Some("AL6061-T6".to_string()),
            controller: Some("syntec_22ta".to_string()),
            lathe_purpose: Some("quote".to_string()),
            ..Default::default()
        },
    )
    .expect("step_to_nc for aluminum stepped_shaft");

    assert!(
        res.ok,
        "step_to_nc failed: errors={:?}\nsrc=\n{}",
        res.errors, res.clearnc_source
    );
    assert_eq!(res.process_family, "lathe");
    let src = &res.clearnc_source;

    let mut tool_decls: Vec<(String, String)> = Vec::new();
    for line in src.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("tool ") {
            if let Some((name, spec)) = rest.split_once('{') {
                tool_decls.push((name.trim().to_string(), spec.trim().to_string()));
            }
        }
    }
    assert!(!tool_decls.is_empty(), "expected non-empty tools block:\n{src}");

    let mut seen_specs: std::collections::HashSet<&str> = std::collections::HashSet::new();
    for (name, spec) in &tool_decls {
        assert!(
            seen_specs.insert(spec.as_str()),
            "duplicate identical tool spec emitted for '{name}': {{{spec}\nfull program:\n{src}"
        );
        let tool_ref = format!("tool: {name}");
        assert!(
            src.contains(&tool_ref),
            "declared tool '{name}' is never used in any step:\n{src}"
        );
    }

    assert_eq!(
        src.matches("\n    turn_finish {").count(),
        1,
        "expected exactly one turn_finish pass:\n{src}"
    );
}

#[test]
fn classify_family_matches_full_classify_and_preview_only_is_fast() {
    let examples_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/step");
    for (file, expected_process) in [
        ("stepped_shaft_20_14.step", "lathe"),
        ("turnmill_cross_drilled_sleeve.step", "lathe"),
        ("hard_jaw_pocket_plate.step", "mill_3axis"),
    ] {
        let step_bytes = std::fs::read(examples_dir.join(file)).expect("read example STEP");
        let session =
            StepSession::from_step_bytes(&step_bytes, None, Some(file)).expect("from_step_bytes");
        let fast = session.classify_family().expect("classify_family");
        let full = session.classify().expect("classify");
        assert_eq!(fast.status, full.status, "status mismatch on {file}");
        assert_eq!(fast.family, full.family, "family mismatch on {file}");
        assert_eq!(fast.confidence, full.confidence, "confidence mismatch on {file}");
        assert!(
            fast.feature_register.is_none(),
            "classify_family should skip heavy feature_register build on {file}"
        );

        let t0 = std::time::Instant::now();
        let preview = step_to_nc(
            &step_bytes,
            &StepToNcRequest {
                part_name: Some(file.to_string()),
                preview_only: true,
                ..Default::default()
            },
        )
        .expect("preview_only");
        let elapsed = t0.elapsed();
        assert!(preview.ok, "preview_only not ok on {file}");
        assert_eq!(preview.process_family, expected_process, "process mismatch on {file}");
        assert!(
            elapsed.as_secs_f64() < 15.0,
            "preview_only too slow on {file}: {elapsed:?}"
        );
        let mesh = preview.cad_mesh.as_ref().expect("preview cad_mesh");
        assert_valid_cad_mesh(mesh);
    }
}
