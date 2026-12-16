//! End-to-end ClearNC 3-Axis Milling translation fidelity tests covering:
//! 1. Live `milling_placement` 2-stage strap clamps (`clampings` with `pad_mm`/`stud_mm`),
//!    protruding `stud_z_top`/`stud_offset`/`stud_dia`, `stages`, `clamp_swap` (`release_clamps`/
//!    `install_clamps`/`stage_name`), and 3D `parallels`/`risers`.
//! 2. Native workholding types (`soft_jaws` with `pocket_shape`/`pocket_depth`, `dowel_subplate`
//!    with `pins`, `angle_plate`, `fixture_plate`).
//! 3. Tooling, Program, Machine, Datum, Safety, Rotation, Coolant & all 25 Mill3 Controllers:
//!    - `corner_rad` + `bull_nose_end_mill`, `u_drill`, `t_slot_cutter`, `engraver`, `center_drill`,
//!      `pocket`/`h_offset`/`d_offset`, relieved-neck `reach_mm`.
//!    - `program.hardness_hb`, `machine.spindle_power_kw`, real `safety.clearance_z` & `max_spindle`.
//!    - `datum.z_zero: stock_top` vs `finished_top_face`, structured `milling_datum_plan` + Op 2+
//!      consumption of Op 1 `datum_tag` (`xy_from_datum` + `datum_pickup`), `datum.corner`.
//!    - Blind tap bug fix (`through: false` vs `through: true` — never hardcoded `true`).
//!    - Cross-axis `rotation_deg` preservation (exact `R_from^T * R_to` canonical flip matching).
//!    - Real per-op `coolant` (`through_spindle`, `mist`, `air`, `off`, `flood`).
//!    - All 25 ClearNC `mill_3axis` machine profiles recognized.
//! 4. Native ClearNC operations replacing raw `SampledSurface` fallbacks:
//!    - `face_mill` with `boundary` (`surface_mill`) & `strategy: auto`
//!    - `pocket` with `plunge_feed`, `open_sides: auto`, `leave_wall`, `leave_floor`, relieved-neck reach
//!    - `rest_pocket` with `prev_tool_dia`
//!    - `profile_outside` & `profile_inside` with `step_over`, `leave_wall`, `sides`, `prev_tool`
//!    - `slot` (exact-width straight slot)
//!    - Holemaking: mixed-depth `drill` split + `peck_mode` + `order: auto`, native `circle_mill` /
//!      helical `bore(dia:)`, orbital `countersink(dia:)`, cross-setup pilot tracking for `ream`/`thread_mill`
//!    - `edge_break`, `t_slot`, `engrave`, `level_rough`, `surface_finish`
//!    - Named `points` blocks for shared multi-hole patterns & opt-in multi-tool `tools`/`finish` IR hook.

use d2cnc_clearnc::clearnc_milling::{
    render_milling_clearnc, translate_milling_program, ClearncMillingOp,
};
use d2cnc_clearnc::clearnc_pipeline::compile_clearnc_source;
use d2cnc_mfg_model::{
    ClearncContour2D, ClearncEdgeBreak2D, ClearncMfgBridge, ClearncPatternGroup, ClearncSlot2D,
    ClearncTransformHint, ClearncUndercut2D, ClearncVertex2D,
};
use serde_json::json;

fn rect_verts(hx: f64, hy: f64) -> Vec<ClearncVertex2D> {
    vec![
        ClearncVertex2D { x: -hx, y: -hy, bulge: None },
        ClearncVertex2D { x: hx, y: -hy, bulge: None },
        ClearncVertex2D { x: hx, y: hy, bulge: None },
        ClearncVertex2D { x: -hx, y: hy, bulge: None },
    ]
}

fn assert_compiles_cleanly(
    src: &str,
    controller: &str,
    offsets: &std::collections::BTreeMap<String, d2cnc_clearnc::clearnc_adapter::ClearncToolOffset>,
    label: &str,
) {
    let outcome = compile_clearnc_source(
        src,
        Some(controller),
        None,
        Some(offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        outcome.ok,
        "{label} compile failed:\nvalidation={}\ngcode_verify={:?}\nreplay={:?}\nsrc=\n{src}",
        outcome.validation, outcome.gcode_verification, outcome.replay
    );
}

#[test]
fn two_stage_clamps_studs_parallels_and_clamp_swap_compile_cleanly() {
    let program = json!({
        "material": "AL6061-T6",
        "hardness_hb": 95.0,
        "stock_box": { "x_min": -100.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": -25.0, "z_max": 0.0 },
        "operations": [
            {
                "operation_type": "drill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3600.0,
                    "feed_mm_min": 360.0,
                    "coolant": "through_spindle",
                    "tool": { "catalog_id": "DR-8", "tool_type": "twist_drill", "diameter_mm": 8.0, "flutes": 2, "flute_length_mm": 45.0, "reach_mm": 60.0, "coolant_type": "tsc" },
                    "moves": [
                        { "type": "rapid", "position": [-20.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [-20.0, 0.0, -15.0] },
                        { "type": "retract", "position": [-20.0, 0.0, 5.0] },
                        { "type": "rapid", "position": [20.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [20.0, 0.0, -15.0] },
                        { "type": "retract", "position": [20.0, 0.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "clamp_change",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "clamp_change": true,
                    "message": "Install Y-edge clamps and remove X-end clamps"
                }]
            },
            {
                "operation_type": "drill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3600.0,
                    "feed_mm_min": 360.0,
                    "tool": { "catalog_id": "DR-8", "tool_type": "twist_drill", "diameter_mm": 8.0, "flutes": 2, "flute_length_mm": 45.0, "reach_mm": 60.0 },
                    "moves": [
                        { "type": "rapid", "position": [-70.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [-70.0, 0.0, -15.0] },
                        { "type": "retract", "position": [-70.0, 0.0, 5.0] },
                        { "type": "rapid", "position": [70.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [70.0, 0.0, -15.0] },
                        { "type": "retract", "position": [70.0, 0.0, 5.0] }
                    ]
                }]
            }
        ]
    });
    let state = json!({
        "safety": { "clearance_z_mm": 3.0 },
        "profile": { "spindle_power_kw": 11.0 },
        "magazine": {
            "mounts": {
                "DR-8": { "tool_number": 3, "pocket": 3, "length_offset_number": 13, "diameter_offset_number": 23 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "stock_size_mm": { "x": 200.0, "y": 120.0, "z": 25.0 },
            "placement": {
                "holding": "clamps",
                "center_mm": [100.0, 60.0],
                "parallels_mm": 20.0,
                "strap_thickness_mm": 16.0,
                "stud_height_mm": 42.0,
                "stud_dia_mm": 20.0,
                "clampings": [
                    [
                        { "label": "left_end", "edge": "-x", "pad_mm": [-20.0, 20.0, 40.0, 80.0], "stud_mm": [-12.0, 60.0] },
                        { "label": "right_end", "edge": "+x", "pad_mm": [180.0, 220.0, 40.0, 80.0], "stud_mm": [212.0, 60.0] }
                    ],
                    [
                        { "label": "front_edge", "edge": "-y", "pad_mm": [80.0, 120.0, -20.0, 20.0], "stud_mm": [100.0, -12.0] },
                        { "label": "rear_edge", "edge": "+y", "pad_mm": [80.0, 120.0, 100.0, 140.0], "stud_mm": [100.0, 132.0] }
                    ]
                ]
            }
        }]
    });

    let plan = translate_milling_program(&program, "TWO_STAGE_CLAMPS", &state, &posted, None)
        .expect("translate 2-stage clamps");
    assert_eq!(plan.hardness_hb, Some(95.0));
    assert_eq!(plan.spindle_power_kw, Some(11.0));
    let src = render_milling_clearnc(&plan);

    assert!(src.contains("(95 HB)"), "{src}");
    assert!(src.contains("spindle_power_kw: 11"), "{src}");
    assert!(src.contains("pocket: 3"), "{src}");
    assert!(src.contains("h_offset: 13"), "{src}");
    assert!(src.contains("d_offset: 23"), "{src}");
    assert!(src.contains("clearance_z: 3mm"), "{src}");
    assert!(src.contains("max_spindle: 12000 rpm"), "{src}");
    assert!(src.contains("type: strap_clamps"), "{src}");
    assert!(src.contains("stages: ["), "{src}");
    assert!(src.contains("stud_z_top: 42mm"), "{src}");
    assert!(src.contains("parallels: ["), "{src}");
    assert!(src.contains("release_clamps: ["), "{src}");
    assert!(src.contains("install_clamps: ["), "{src}");
    assert!(src.contains("stage_name: \"Stage 2\""), "{src}");
    assert!(src.contains("coolant: through_spindle"), "{src}");

    assert_compiles_cleanly(&src, "mitsubishi_m80", &plan.tool_offsets, "2-stage clamps");
}

#[test]
fn native_workholding_types_soft_jaws_dowel_subplate_angle_plate_fixture_plate_compile() {
    let base_program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [{
            "operation_type": "drill",
            "toolpaths": [{
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "spindle_rpm": 3500.0,
                "feed_mm_min": 350.0,
                "tool": { "catalog_id": "DR-6", "tool_type": "twist_drill", "diameter_mm": 6.0, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 50.0 },
                "moves": [
                    { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                    { "type": "plunge", "position": [0.0, 0.0, -10.0] },
                    { "type": "retract", "position": [0.0, 0.0, 5.0] }
                ]
            }]
        }]
    });
    let state = json!({
        "magazine": { "mounts": { "DR-6": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
        "values": { "nc_dialect": "fanuc_mill", "max_spindle_rpm": 12000 }
    });

    // 1. soft_jaws with pocket_shape & pocket_depth
    let posted_sj = json!({
        "setups": [{
            "work_offset": "G54",
            "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
            "placement": {
                "holding": "soft_jaws",
                "grip_mm": 6.0,
                "soft_jaws": { "pocket_depth_mm": 5.0, "pocket_shape": "rect", "pocket_size_mm": [100.0, 80.0] }
            }
        }]
    });
    let plan_sj = translate_milling_program(&base_program, "WH_SJ", &state, &posted_sj, None).unwrap();
    let src_sj = render_milling_clearnc(&plan_sj);
    assert!(src_sj.contains("type: soft_jaws"), "{src_sj}");
    assert!(src_sj.contains("pocket_shape: s1_soft_jaw_pocket"), "{src_sj}");
    assert!(src_sj.contains("pocket_depth: 5mm"), "{src_sj}");
    assert_compiles_cleanly(&src_sj, "fanuc_mill", &plan_sj.tool_offsets, "soft_jaws");

    // 2. dowel_subplate with pins + sub_plate riser
    let posted_dp = json!({
        "setups": [{
            "work_offset": "G54",
            "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
            "placement": {
                "holding": "sub_plate",
                "center_mm": [50.0, 40.0],
                "dowels": [
                    { "name": "dowel_l", "center_mm": [20.0, 40.0], "diameter_mm": 8.0, "height_mm": 10.0 },
                    { "name": "dowel_r", "center_mm": [80.0, 40.0], "diameter_mm": 8.0, "height_mm": 10.0 }
                ],
                "sub_plate": { "box_mm": [0.0, 100.0, 0.0, 80.0], "thickness_mm": 25.0 }
            }
        }]
    });
    let plan_dp = translate_milling_program(&base_program, "WH_DOWEL", &state, &posted_dp, None).unwrap();
    let src_dp = render_milling_clearnc(&plan_dp);
    assert!(src_dp.contains("type: dowel_subplate"), "{src_dp}");
    assert!(src_dp.contains("pins: ["), "{src_dp}");
    assert!(src_dp.contains("risers: ["), "{src_dp}");
    assert_compiles_cleanly(&src_dp, "fanuc_mill", &plan_dp.tool_offsets, "dowel_subplate");

    // 3. angle_plate & fixture_plate
    for (holding, expected) in [("angle_plate", "type: angle_plate"), ("fixture", "type: fixture_plate")] {
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "holding": holding }
            }]
        });
        let plan = translate_milling_program(&base_program, "WH_OTHER", &state, &posted, None).unwrap();
        let src = render_milling_clearnc(&plan);
        assert!(src.contains(expected), "expected {expected} in:\n{src}");
        assert_compiles_cleanly(&src, "fanuc_mill", &plan.tool_offsets, holding);
    }
}

#[test]
fn datum_stock_top_datum_plan_op2_pickup_blind_tap_and_rotation_fidelity() {
    let program = json!({
        "material": "AL6061-T6",
        "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": 0.0, "max_z": 24.0 },
        "operations": [
            {
                "operation_type": "face_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3200.0,
                    "feed_mm_min": 960.0,
                    "tool": { "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0, "flutes": 5, "flute_length_mm": 12.0, "reach_mm": 45.0 },
                    "moves": [
                        { "type": "rapid", "position": [-76.0, -25.0, 29.0] },
                        { "type": "plunge", "position": [-76.0, -25.0, 23.0] },
                        { "type": "feed", "position": [76.0, -25.0, 23.0] },
                        { "type": "feed", "position": [76.0, 25.0, 23.0] },
                        { "type": "feed", "position": [-76.0, 25.0, 23.0] },
                        { "type": "retract", "position": [-76.0, 25.0, 29.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3600.0,
                    "feed_mm_min": 360.0,
                    "tool": { "catalog_id": "DR-5", "tool_type": "twist_drill", "diameter_mm": 5.0, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 50.0 },
                    "moves": [
                        { "type": "rapid", "position": [-20.0, 0.0, 29.0] },
                        { "type": "plunge", "position": [-20.0, 0.0, 6.0] },
                        { "type": "retract", "position": [-20.0, 0.0, 29.0] }
                    ]
                }]
            },
            {
                "operation_type": "tapping",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 600.0,
                    "feed_mm_min": 600.0,
                    "tool": { "catalog_id": "TAP-M6", "tool_type": "tap", "diameter_mm": 6.0, "flutes": 3, "flute_length_mm": 22.0, "reach_mm": 45.0, "pitch_mm": 1.0 },
                    "tapping": { "pitch_mm": 1.0, "through": false, "depth_mm": 10.0 },
                    "moves": [
                        { "type": "rapid", "position": [-20.0, 0.0, 29.0] },
                        { "type": "plunge", "position": [-20.0, 0.0, 12.0] },
                        { "type": "retract", "position": [-20.0, 0.0, 29.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 2,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, -1],
                    "spindle_rpm": 3600.0,
                    "feed_mm_min": 360.0,
                    "tool": { "catalog_id": "DR-5", "tool_type": "twist_drill", "diameter_mm": 5.0, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 50.0 },
                    "moves": [
                        { "type": "rapid", "position": [15.0, 0.0, -5.0] },
                        { "type": "plunge", "position": [15.0, 0.0, 10.0] },
                        { "type": "retract", "position": [15.0, 0.0, -5.0] }
                    ]
                }]
            }
        ]
    });
    let state = json!({
        "magazine": {
            "mounts": {
                "FM-50": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "DR-5": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                "TAP-M6": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [
            {
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 24.0 },
                "placement": { "holding": "vise", "grip_mm": 6.0 },
                "datum_plan": {
                    "corner": "front_left",
                    "references": {
                        "x": { "method": "edge_finder", "surface": { "state": "raw" } },
                        "y": { "method": "touch_fixed_jaw", "surface": { "state": "raw" } },
                        "z": { "method": "touch_face", "surface": { "state": "raw" } }
                    }
                }
            },
            {
                "work_offset": "G55",
                "tool_axis_name": "-Z",
                "rotation_deg": 180,
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 24.0 },
                "placement": { "holding": "vise", "grip_mm": 6.0 },
                "datum_plan": {
                    "references": {
                        "x": { "method": "centre_on_walls", "surface": { "state": "machined" } },
                        "y": { "method": "touch_fixed_jaw", "surface": { "state": "machined" } },
                        "z": { "method": "touch_support", "surface": { "state": "machined" } }
                    }
                }
            }
        ]
    });

    let plan = translate_milling_program(&program, "DATUM_BLIND_TAP", &state, &posted, None)
        .expect("translate datum & blind tap");
    assert_eq!(plan.controller, "mitsubishi_m80");
    assert_eq!(plan.setups[0].z_zero.as_deref(), Some("stock_top"));
    assert_eq!(plan.setups[0].datum_corner.as_deref(), Some("front_left"));
    // Op 2 rotated 180 deg on -Z MUST preserve rotation_deg=180 and map to flip_left_to_right!
    assert_eq!(plan.setups[1].workholding.rotation_deg, 180);
    assert_eq!(plan.setups[1].flip_mode.as_deref(), Some("flip_left_to_right"));
    assert_eq!(plan.setups[1].z_zero.as_deref(), Some("finished_top_face"));

    // Blind tap must NOT have through: Some(true)!
    let tap_op = plan.setups[0]
        .operations
        .iter()
        .find(|op| matches!(op, ClearncMillingOp::DrillCycle { op_kind, .. } if op_kind == "tap"))
        .expect("tap op");
    match tap_op {
        ClearncMillingOp::DrillCycle { through, .. } => assert_eq!(*through, Some(false)),
        _ => unreachable!(),
    }

    let src = render_milling_clearnc(&plan);
    assert!(src.contains("z_zero: stock_top"), "{src}");
    assert!(src.contains("corner: front_left"), "{src}");
    // Verify `datum.corner` is NOT overridden by `x_zero: stock_center` on Setup 1
    let setup1_section = src.split("setup \"Setup 2").next().unwrap_or(&src);
    assert!(
        !setup1_section.contains("x_zero: stock_center"),
        "datum.corner must not be overridden by x_zero: stock_center:\n{setup1_section}"
    );
    assert!(src.contains("through: false"), "{src}");
    assert!(src.contains("flip: \"flip_left_to_right\""), "{src}");
    assert!(src.contains("xy_from_datum: \"op1_datum_holes\""), "{src}");
    assert!(src.contains("datum_pickup"), "{src}");
    assert!(!src.contains("touch_probe"), "{src}");

    assert_compiles_cleanly(&src, "mitsubishi_m80", &plan.tool_offsets, "datum+blind_tap+rot180");
    // Also verify Haas VF-2SS ClearNC compilation + gcode_verify pass cleanly (Haas uses direct G84 without M29)
    let haas_outcome = compile_clearnc_source(
        &src,
        Some("haas_vf2ss"),
        None,
        Some(&plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(haas_outcome.gcode_verification.as_ref().is_some_and(|g| g.ok));
}

#[test]
fn native_ops_replace_sampled_surface_and_compile_in_clearnc() {
    let bridge = ClearncMfgBridge {
        patterns: vec![ClearncPatternGroup {
            prototype_id: 1,
            macro_name: "bolt_4x".to_string(),
            kind_tag: "hole".to_string(),
            is_compound: false,
            representative_feature_id: 10,
            member_feature_ids: vec![10, 11, 12, 13],
            placement_feature_ids: vec![10, 11, 12, 13],
            transform: ClearncTransformHint::BoltCircle {
                center_mm: [0.0, 0.0, 0.0],
                radius_mm: 20.0,
                count: 4,
                start_angle_deg: 0.0,
            },
            has_obstructed_placement: false,
        }],
        precedence_edges: Vec::new(),
        machining_order: vec![1, 2, 3],
        contours: vec![
            ClearncContour2D {
                feature_id: 1,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [-20.0, 0.0, -18.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 18.0,
                floor_z_mm: -18.0,
                outer: rect_verts(16.0, 14.0),
                islands: Vec::new(),
                min_corner_radius_mm: Some(3.0),
            },
            ClearncContour2D {
                feature_id: 2,
                kind: "outer_profile".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 10.0,
                floor_z_mm: -10.0,
                outer: rect_verts(45.0, 35.0),
                islands: Vec::new(),
                min_corner_radius_mm: Some(2.0),
            },
        ],
        ..Default::default()
    };

    let program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -25.0, "z_max": 0.0 },
        "operations": [
            // 1. Stepped surface_mill with explicit boundary -> native FaceMill(boundary)
            {
                "operation_type": "surface_mill",
                "params": {
                    "boundary": [[-45.0, -35.0], [45.0, -35.0], [45.0, 35.0], [-45.0, 35.0]],
                    "strategy": "auto"
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 6000.0,
                    "feed_mm_min": 1200.0,
                    "tool": { "catalog_id": "BN-12", "tool_type": "bull_nose_end_mill", "diameter_mm": 12.0, "corner_radius_mm": 1.0, "flutes": 4, "flute_length_mm": 24.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-45.0, -35.0, 5.0] },
                        { "type": "plunge", "position": [-45.0, -35.0, -1.0] },
                        { "type": "feed", "position": [45.0, -35.0, -1.0] },
                        { "type": "retract", "position": [45.0, -35.0, 5.0] }
                    ]
                }]
            },
            // 2. Relieved-neck deep pocket (depth 18mm > flute_len 12mm, <= reach 32mm) + leave_wall/leave_floor + multi-tool opt-in
            {
                "operation_type": "pocket",
                "params": {
                    "leave_wall_mm": 0.25,
                    "leave_floor_mm": 0.15,
                    "open_sides": ["+x", "-y"],
                    "tools": ["BN-12", "EM-6"],
                    "optimize": "balanced",
                    "finish": true
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7000.0,
                    "feed_mm_min": 1100.0,
                    "tool": { "catalog_id": "EM-10-NECK", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "neck_dia_mm": 8.5, "flutes": 4, "flute_length_mm": 20.0, "reach_mm": 32.0 },
                    "moves": [
                        { "type": "rapid", "position": [-31.0, -9.0, 5.0] },
                        { "type": "plunge", "position": [-31.0, -9.0, -18.0], "feed_mm_min": 320.0 },
                        { "type": "feed", "position": [-9.0, -9.0, -18.0] },
                        { "type": "feed", "position": [-9.0, 9.0, -18.0] },
                        { "type": "feed", "position": [-31.0, 9.0, -18.0] },
                        { "type": "feed", "position": [-31.0, -9.0, -18.0] },
                        { "type": "retract", "position": [-31.0, -9.0, 5.0] }
                    ]
                }]
            },
            // 3. Rest pocket referencing prior pocket
            {
                "operation_type": "rest_pocket",
                "params": { "rest_from_diameter": 10.0, "leave_wall_mm": 0.1 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 9000.0,
                    "feed_mm_min": 800.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flutes": 4, "flute_length_mm": 20.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [-33.0, -11.0, 5.0] },
                        { "type": "plunge", "position": [-33.0, -11.0, -18.0] },
                        { "type": "feed", "position": [-33.0, -8.0, -18.0] },
                        { "type": "retract", "position": [-33.0, -8.0, 5.0] }
                    ]
                }]
            },
            // 4. Multi-pass profile_outside with step_over, leave_wall, sides: x_ends
            {
                "operation_type": "profile_outside",
                "params": { "step_over_mm": 2.0, "leave_wall_mm": 0.2, "sides": "x_ends", "strategy": "auto" },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 6000.0,
                    "feed_mm_min": 1000.0,
                    "tool": { "catalog_id": "BN-12", "tool_type": "bull_nose_end_mill", "diameter_mm": 12.0, "corner_radius_mm": 1.0, "flutes": 4, "flute_length_mm": 24.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-51.0, -41.0, 5.0] },
                        { "type": "plunge", "position": [-51.0, -41.0, -10.0] },
                        { "type": "feed", "position": [51.0, -41.0, -10.0] },
                        { "type": "feed", "position": [51.0, 41.0, -10.0] },
                        { "type": "feed", "position": [-51.0, 41.0, -10.0] },
                        { "type": "feed", "position": [-51.0, -41.0, -10.0] },
                        { "type": "retract", "position": [-51.0, -41.0, 5.0] }
                    ]
                }]
            },
            // 5. Exact-width straight slot -> native ClearNC `slot`
            {
                "operation_type": "slot_mill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 650.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flutes": 4, "flute_length_mm": 20.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [10.0, 20.0, 5.0] },
                        { "type": "plunge", "position": [10.0, 20.0, -6.0] },
                        { "type": "feed", "position": [35.0, 20.0, -6.0] },
                        { "type": "retract", "position": [35.0, 20.0, 5.0] }
                    ]
                }]
            },
            // 6. Mixed-depth drill + peck_mode + shared 4-hole bolt circle pattern -> named `points` block + split DrillCycles
            {
                "operation_type": "drill",
                "params": { "peck_mm": 4.0, "peck_mode": "chip_break" },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3500.0,
                    "feed_mm_min": 350.0,
                    "tool": { "catalog_id": "DR-6", "tool_type": "twist_drill", "diameter_mm": 6.0, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 50.0 },
                    "moves": [
                        { "type": "rapid", "position": [20.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [20.0, 0.0, -10.0] },
                        { "type": "retract", "position": [20.0, 0.0, 5.0] },
                        { "type": "rapid", "position": [0.0, 20.0, 5.0] },
                        { "type": "plunge", "position": [0.0, 20.0, -10.0] },
                        { "type": "retract", "position": [0.0, 20.0, 5.0] },
                        { "type": "rapid", "position": [25.0, -20.0, 5.0] },
                        { "type": "plunge", "position": [25.0, -20.0, -16.0] },
                        { "type": "retract", "position": [25.0, -20.0, 5.0] }
                    ]
                }]
            },
            // 7. Orbital countersink(dia:) on the drilled holes
            {
                "operation_type": "countersink",
                "params": { "dia_mm": 12.0, "hole_dia_mm": 6.0, "tip_offset_mm": 0.5, "passes": 2 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3000.0,
                    "feed_mm_min": 250.0,
                    "tool": { "catalog_id": "CH-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0, "tip_angle_deg": 90.0, "flutes": 3, "flute_length_mm": 12.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [20.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [20.0, 0.0, -2.5] },
                        { "type": "arc_ccw", "position": [20.0, 0.0, -2.5], "i": 0.0, "j": 0.0 },
                        { "type": "retract", "position": [20.0, 0.0, 5.0] }
                    ]
                }]
            },
            // 8. Helical circle_mill / bore(dia:) with end mill
            {
                "operation_type": "circle_mill",
                "params": { "dia_mm": 12.0, "points": [[25.0, -20.0]] },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7500.0,
                    "feed_mm_min": 450.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flutes": 4, "flute_length_mm": 20.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [28.0, -20.0, 5.0] },
                        { "type": "plunge", "position": [28.0, -20.0, -2.0] },
                        { "type": "arc_ccw", "position": [28.0, -20.0, -10.0], "i": -3.0, "j": 0.0 },
                        { "type": "retract", "position": [28.0, -20.0, 5.0] }
                    ]
                }]
            },
            // 9. Native edge_break on verified outer contour
            {
                "operation_type": "edge_break",
                "params": { "side": "outside", "size_mm": 0.8, "z_face": 0.0, "floor_z": -10.0, "tip_offset": 0.5 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 1000.0,
                    "tool": { "catalog_id": "CH-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0, "tip_angle_deg": 90.0, "flutes": 3, "flute_length_mm": 12.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [-46.0, -36.0, 5.0] },
                        { "type": "plunge", "position": [-46.0, -36.0, -1.3] },
                        { "type": "feed", "position": [46.0, -36.0, -1.3] },
                        { "type": "feed", "position": [46.0, 36.0, -1.3] },
                        { "type": "feed", "position": [-46.0, 36.0, -1.3] },
                        { "type": "feed", "position": [-46.0, -36.0, -1.3] },
                        { "type": "retract", "position": [-46.0, -36.0, 5.0] }
                    ]
                }]
            },
            // 10. Native engrave with mist coolant
            {
                "operation_type": "engrave",
                "params": { "text": "D2O-01", "at": [0.0, -28.0], "height_mm": 5.0, "depth_mm": 0.2, "z_face": 0.0, "align": "center" },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 250.0,
                    "coolant": "mist",
                    "tool": { "catalog_id": "ENG-3", "tool_type": "engraver", "diameter_mm": 3.0, "tip_angle_deg": 60.0, "flutes": 1, "flute_length_mm": 8.0, "reach_mm": 25.0 },
                    "moves": [
                        { "type": "rapid", "position": [0.0, -28.0, 5.0] },
                        { "type": "plunge", "position": [0.0, -28.0, -0.2] },
                        { "type": "retract", "position": [0.0, -28.0, 5.0] }
                    ]
                }]
            }
        ]
    });

    let state = json!({
        "magazine": {
            "mounts": {
                "BN-12": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "EM-10-NECK": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                "EM-6": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                "DR-6": { "tool_number": 4, "length_offset_number": 4, "diameter_offset_number": 4 },
                "CH-10": { "tool_number": 5, "length_offset_number": 5, "diameter_offset_number": 5 },
                "ENG-3": { "tool_number": 6, "length_offset_number": 6, "diameter_offset_number": 6 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 25.0 },
            "placement": { "holding": "vise", "grip_mm": 6.0 }
        }]
    });

    let plan = translate_milling_program(&program, "NATIVE_OPS", &state, &posted, Some(&bridge))
        .expect("translate native ops");
    let ops = &plan.setups[0].operations;

    // Verify EVERY op lowered natively (zero SampledSurface fallbacks!)
    assert!(
        !ops.iter().any(|op| matches!(op, ClearncMillingOp::SampledSurface { .. })),
        "expected ZERO SampledSurface fallbacks, got: {ops:#?}"
    );
    assert!(matches!(ops[0], ClearncMillingOp::FaceMill { boundary: Some(_), .. }));
    assert!(matches!(
        ops[1],
        ClearncMillingOp::PolygonPocket {
            leave_wall_mm: Some(_),
            leave_floor_mm: Some(_),
            finish: Some(true),
            ..
        }
    ));
    assert!(matches!(ops[2], ClearncMillingOp::RestPocket { prev_tool_dia_mm: Some(_), .. }));
    assert!(matches!(
        ops[3],
        ClearncMillingOp::PolygonProfile {
            step_over_mm: Some(_),
            leave_wall_mm: Some(_),
            sides: Some(_),
            ..
        }
    ));
    assert!(matches!(ops[4], ClearncMillingOp::Slot { start_xy: Some(_), end_xy: Some(_), .. }));
    // Mixed-depth drill split into 2 native DrillCycle ops (-10 and -16)
    assert!(matches!(ops[5], ClearncMillingOp::DrillCycle { ref op_kind, peck_mode: Some(_), .. } if op_kind == "drill"));
    assert!(matches!(ops[6], ClearncMillingOp::DrillCycle { ref op_kind, .. } if op_kind == "drill"));
    // Orbital countersink
    assert!(matches!(ops[7], ClearncMillingOp::DrillCycle { ref op_kind, dia_mm: Some(_), .. } if op_kind == "countersink"));
    // Helical circle_mill
    assert!(matches!(ops[8], ClearncMillingOp::CircleMill { .. }));
    // EdgeBreak
    assert!(matches!(ops[9], ClearncMillingOp::EdgeBreak { .. }));
    // Engrave
    assert!(matches!(ops[10], ClearncMillingOp::Engrave { .. }));

    let src = render_milling_clearnc(&plan);
    assert!(src.contains("type: bull_nose_end_mill"), "{src}");
    assert!(src.contains("corner_rad: 1mm"), "{src}");
    assert!(src.contains("face_mill"), "{src}");
    assert!(src.contains("plunge_feed: 320 mm/min"), "{src}");
    assert!(src.contains("open_sides: [\"+x\", \"-y\"]"), "{src}");
    assert!(src.contains("leave_wall: 0.25mm"), "{src}");
    assert!(src.contains("leave_floor: 0.15mm"), "{src}");
    assert!(src.contains("rest_pocket"), "{src}");
    assert!(src.contains("sides: x_ends"), "{src}");
    assert!(src.contains("slot {"), "{src}");
    assert!(src.contains("peck_mode: chip_break"), "{src}");
    assert!(src.contains("order: auto"), "{src}");
    assert!(src.contains("points s1_pts_1"), "{src}");
    assert!(src.contains("circle_mill {"), "{src}");
    assert!(src.contains("edge_break {"), "{src}");
    assert!(src.contains("engrave {"), "{src}");
    assert!(src.contains("coolant: mist"), "{src}");

    assert_compiles_cleanly(&src, "mitsubishi_m80", &plan.tool_offsets, "native ops");
}

#[test]
fn detects_all_25_clearnc_mill3_machine_profiles() {
    let all_25 = [
        "mitsubishi_m80",
        "fanuc_mill",
        "mazak_matrix_nexus2",
        "haas_vf2ss",
        "fanuc_robodrill_d21lib5",
        "dn_solutions_dnm5700",
        "makino_f5",
        "haas_vf4ss",
        "dmg_mori_cmx600v",
        "dmg_mori_cmx600v_siemens",
        "siemens_828d_mill",
        "bfw_bmv45_plus",
        "bfw_bmv60_plus",
        "jyoti_px20",
        "ace_micromatic_mcv450",
        "lmw_jv55",
        "syntec_21ma_vmc",
        "brother_speedio_s700xd1",
        "okuma_genos_m560v",
        "makino_a51nx",
        "bfw_bmv45_plus_siemens",
        "bfw_bmv60_plus_siemens",
        "jyoti_px20_siemens",
        "lmw_jv55_siemens",
        "ace_micromatic_mcv450_m80",
    ];
    let program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -30.0, "x_max": 30.0, "y_min": -20.0, "y_max": 20.0, "z_min": -15.0, "z_max": 0.0 },
        "operations": [{
            "operation_type": "drill",
            "toolpaths": [{
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "spindle_rpm": 3000.0,
                "feed_mm_min": 300.0,
                "tool": { "catalog_id": "DR-6", "tool_type": "twist_drill", "diameter_mm": 6.0, "flutes": 2, "flute_length_mm": 30.0, "reach_mm": 45.0 },
                "moves": [
                    { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                    { "type": "plunge", "position": [0.0, 0.0, -8.0] },
                    { "type": "retract", "position": [0.0, 0.0, 5.0] }
                ]
            }]
        }]
    });
    let posted = json!({
        "setups": [{ "work_offset": "G54", "stock_size_mm": { "x": 60.0, "y": 40.0, "z": 15.0 } }]
    });

    for profile in all_25 {
        let state = json!({ "values": { "nc_dialect": profile } });
        let plan = translate_milling_program(&program, "CTRL_TEST", &state, &posted, None).unwrap();
        assert_eq!(plan.controller, profile, "failed to recognize {profile}");
    }
}

#[test]
fn t_slot_level_rough_surface_finish_udrill_center_drill_and_cross_setup_pilots_compile() {
    let program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -60.0, "x_max": 60.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [
            {
                "operation_type": "center_drill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 2500.0,
                    "feed_mm_min": 180.0,
                    "tool": { "catalog_id": "CD-3", "tool_type": "center_drill", "diameter_mm": 3.15, "body_dia_mm": 8.0, "pilot_len_mm": 3.5, "tip_angle_deg": 60.0, "flutes": 2, "flute_length_mm": 10.0, "reach_mm": 30.0 },
                    "moves": [
                        { "type": "rapid", "position": [-20.0, 20.0, 5.0] },
                        { "type": "plunge", "position": [-20.0, 20.0, -3.0] },
                        { "type": "retract", "position": [-20.0, 20.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 2600.0,
                    "feed_mm_min": 310.0,
                    "tool": { "catalog_id": "UD-16", "tool_type": "u_drill", "diameter_mm": 16.0, "flutes": 2, "flute_length_mm": 48.0, "reach_mm": 60.0 },
                    "moves": [
                        { "type": "rapid", "position": [20.0, 20.0, 5.0] },
                        { "type": "plunge", "position": [20.0, 20.0, -21.0] },
                        { "type": "retract", "position": [20.0, 20.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "slot_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 6000.0,
                    "feed_mm_min": 600.0,
                    "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 22.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-60.0, -15.0, 5.0] },
                        { "type": "plunge", "position": [-60.0, -15.0, -14.0] },
                        { "type": "feed", "position": [60.0, -15.0, -14.0] },
                        { "type": "retract", "position": [60.0, -15.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "t_slot",
                "setup_rank": 1,
                "params": {
                    "from": [-60.0, -15.0],
                    "to": [60.0, -15.0],
                    "slot_width_mm": 18.0,
                    "neck_width_mm": 10.0,
                    "entry": "open_edge"
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 1400.0,
                    "feed_mm_min": 200.0,
                    "tool": { "catalog_id": "TS-18", "tool_type": "t_slot_cutter", "diameter_mm": 18.0, "cut_width_mm": 6.0, "neck_dia_mm": 8.0, "flutes": 6, "flute_length_mm": 6.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [-70.0, -15.0, 5.0] },
                        { "type": "plunge", "position": [-70.0, -15.0, -14.0] },
                        { "type": "feed", "position": [70.0, -15.0, -14.0] },
                        { "type": "retract", "position": [70.0, -15.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "level_rough",
                "setup_rank": 1,
                "params": {
                    "leave_stock_mm": 0.4,
                    "boundary": [[-45.0, 0.0], [-15.0, 0.0], [-15.0, 28.0], [-45.0, 28.0]]
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7000.0,
                    "feed_mm_min": 1200.0,
                    "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 22.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-38.0, 6.0, 5.0] },
                        { "type": "plunge", "position": [-38.0, 6.0, -6.0] },
                        { "type": "feed", "position": [-22.0, 22.0, -6.0] },
                        { "type": "retract", "position": [-22.0, 22.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "surface_finish",
                "setup_rank": 1,
                "params": {
                    "scallop_mm": 0.015,
                    "boundary": [[-45.0, 0.0], [-15.0, 0.0], [-15.0, 28.0], [-45.0, 28.0]]
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 10000.0,
                    "feed_mm_min": 1100.0,
                    "tool": { "catalog_id": "BM-6", "tool_type": "ball_end_mill", "diameter_mm": 6.0, "flutes": 2, "flute_length_mm": 16.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [-40.0, 5.0, 5.0] },
                        { "type": "plunge", "position": [-40.0, 5.0, -6.0] },
                        { "type": "feed", "position": [-20.0, 22.0, -6.0] },
                        { "type": "retract", "position": [-20.0, 22.0, 5.0] }
                    ]
                }]
            }
        ]
    });
    let state = json!({
        "magazine": {
            "mounts": {
                "CD-3": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "UD-16": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                "EM-10": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                "TS-18": { "tool_number": 4, "length_offset_number": 4, "diameter_offset_number": 4 },
                "BM-6": { "tool_number": 5, "length_offset_number": 5, "diameter_offset_number": 5 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "stock_size_mm": { "x": 120.0, "y": 80.0, "z": 20.0 },
            "placement": { "holding": "vise", "grip_mm": 4.0, "parallels_mm": 20.0 }
        }]
    });

    let plan = translate_milling_program(&program, "EXTENDED_NATIVE_OPS", &state, &posted, None)
        .expect("translate extended native ops");
    let ops = &plan.setups[0].operations;
    assert!(matches!(ops[0], ClearncMillingOp::DrillCycle { ref op_kind, .. } if op_kind == "center_drill"));
    assert!(matches!(ops[1], ClearncMillingOp::DrillCycle { ref op_kind, ref coolant, .. } if op_kind == "drill" && coolant == "through_spindle"));
    assert!(matches!(ops[2], ClearncMillingOp::Slot { .. }));
    assert!(matches!(ops[3], ClearncMillingOp::TSlot { .. }));
    assert!(matches!(ops[4], ClearncMillingOp::LevelRough { .. }));
    assert!(matches!(ops[5], ClearncMillingOp::SurfaceFinish { .. }));

    let src = render_milling_clearnc(&plan);
    assert!(src.contains("type: center_drill"), "{src}");
    assert!(src.contains("type: u_drill"), "{src}");
    assert!(src.contains("type: t_slot_cutter"), "{src}");
    assert!(src.contains("t_slot {"), "{src}");
    assert!(src.contains("level_rough {"), "{src}");
    assert!(src.contains("surface_finish {"), "{src}");

    assert_compiles_cleanly(&src, "mitsubishi_m80", &plan.tool_offsets, "t_slot+level_rough+surface_finish+udrill");
}

#[test]
fn relieved_neck_reach_and_cross_setup_pilot_tracking_lower_natively() {
    let bridge = ClearncMfgBridge {
        patterns: Vec::new(),
        precedence_edges: Vec::new(),
        machining_order: vec![1],
        contours: vec![ClearncContour2D {
            feature_id: 1,
            kind: "pocket".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, -18.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 18.0,
            floor_z_mm: -18.0,
            outer: rect_verts(16.0, 14.0),
            islands: Vec::new(),
            min_corner_radius_mm: Some(3.0),
        }],
        ..Default::default()
    };
    let program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [
            {
                "operation_type": "pocket",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7000.0,
                    "feed_mm_min": 1000.0,
                    "tool": { "catalog_id": "EM-10-RN", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "neck_dia_mm": 8.5, "flutes": 4, "flute_length_mm": 12.0, "reach_mm": 32.0 },
                    "moves": [
                        { "type": "rapid", "position": [-11.0, -9.0, 5.0] },
                        { "type": "plunge", "position": [-11.0, -9.0, -18.0] },
                        { "type": "feed", "position": [11.0, -9.0, -18.0] },
                        { "type": "feed", "position": [11.0, 9.0, -18.0] },
                        { "type": "feed", "position": [-11.0, 9.0, -18.0] },
                        { "type": "feed", "position": [-11.0, -9.0, -18.0] },
                        { "type": "retract", "position": [-11.0, -9.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3000.0,
                    "feed_mm_min": 300.0,
                    "tool": { "catalog_id": "DR-7P8", "tool_type": "twist_drill", "diameter_mm": 7.8, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 50.0 },
                    "moves": [
                        { "type": "rapid", "position": [30.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [30.0, 0.0, -21.0] },
                        { "type": "retract", "position": [30.0, 0.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "circle_mill",
                "setup_rank": 2,
                "params": { "dia_mm": 12.0, "step_down_mm": 2.0 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, -1],
                    "spindle_rpm": 6000.0,
                    "feed_mm_min": 500.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flutes": 3, "flute_length_mm": 18.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [30.0, 0.0, -25.0] },
                        { "type": "plunge", "position": [30.0, 0.0, -12.0] },
                        { "type": "feed", "position": [33.0, 0.0, -12.0] },
                        { "type": "retract", "position": [30.0, 0.0, -25.0] }
                    ]
                }]
            },
            {
                "operation_type": "ream",
                "setup_rank": 2,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, -1],
                    "spindle_rpm": 1200.0,
                    "feed_mm_min": 180.0,
                    "tool": { "catalog_id": "RM-8", "tool_type": "reamer", "diameter_mm": 8.0, "flutes": 6, "flute_length_mm": 30.0, "reach_mm": 50.0 },
                    "moves": [
                        { "type": "rapid", "position": [30.0, 0.0, -25.0] },
                        { "type": "plunge", "position": [30.0, 0.0, -5.0] },
                        { "type": "retract", "position": [30.0, 0.0, -25.0] }
                    ]
                }]
            }
        ]
    });
    let state = json!({
        "magazine": {
            "mounts": {
                "EM-10-RN": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "DR-7P8": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                "RM-8": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                "EM-6": { "tool_number": 4, "length_offset_number": 4, "diameter_offset_number": 4 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [
            { "work_offset": "G54", "tool_axis_name": "+Z", "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 } },
            { "work_offset": "G55", "tool_axis_name": "-Z", "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 } }
        ]
    });

    let plan = translate_milling_program(&program, "RN_AND_XPILOT", &state, &posted, Some(&bridge))
        .expect("translate relieved neck + cross-setup circle_mill & ream");
    // Relieved-neck pocket (18mm deep > 12mm flute_len, <= 32mm reach) lowers natively with clamped step_down!
    match &plan.setups[0].operations[0] {
        ClearncMillingOp::PolygonPocket { step_down_mm, .. } => {
            assert!(*step_down_mm <= 10.25, "expected step_down <= 0.85*flute_len, got {step_down_mm}");
        }
        other => panic!("expected native PolygonPocket for relieved-neck cutter, got {other:?}"),
    }
    // Cross-setup circle_mill recognizes Op 1 Ø7.8mm through-hole pilot natively (`pilot_dia: 7.8mm`)!
    assert!(
        matches!(
            &plan.setups[1].operations[0],
            ClearncMillingOp::CircleMill { pilot_dia_mm: Some(pd), .. } if (*pd - 7.8).abs() < 1e-3
        ),
        "expected Op 2 circle_mill to carry Op 1 cross-setup pilot_dia=7.8mm, got {:?}",
        plan.setups[1].operations[0]
    );
    // Cross-setup ream without same-setup drill stays lossless SampledSurface (avoids ClearNC CNC-M02)!
    assert!(
        matches!(&plan.setups[1].operations[1], ClearncMillingOp::SampledSurface { .. }),
        "expected cross-setup ream to stay SampledSurface to avoid CNC-M02, got {:?}",
        plan.setups[1].operations[1]
    );
    let src = render_milling_clearnc(&plan);
    assert!(src.contains("neck_dia: 8.5mm"), "{src}");
    assert!(src.contains("pilot_dia: 7.8mm"), "{src}");

    // Verify relieved-neck deep pocket compiles cleanly in ClearNC v0.27.1 with ZERO CNC-SIM03 errors!
    let outcome = compile_clearnc_source(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(&plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        outcome.ok,
        "relieved-neck deep pocket failed in ClearNC v0.27.1: validation={}\nreplay={:?}\ngv={:?}\nsrc=\n{src}",
        outcome.validation, outcome.replay, outcome.gcode_verification
    );
    let sim_json = outcome.simulation.as_ref().expect("expected simulation");
    assert_eq!(sim_json.get("ok").and_then(serde_json::Value::as_bool), Some(true));
    assert!(
        !outcome.validation.to_string().contains("CNC-SIM03"),
        "relieved neck_dia should avoid CNC-SIM03 shank collision: {}",
        outcome.validation
    );
}

#[test]
fn bridge_slots_edge_breaks_and_undercuts_lower_to_native_clearnc_ops_and_compile() {
    let bridge = ClearncMfgBridge {
        slots: vec![ClearncSlot2D {
            feature_id: 101,
            kind: "open_slot".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, -24.0, -5.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            width_mm: 6.0,
            length_mm: 40.0,
            depth_mm: 5.0,
            floor_z_mm: -5.0,
            centerline: vec![
                ClearncVertex2D { x: -20.0, y: 0.0, bulge: None },
                ClearncVertex2D { x: 20.0, y: 0.0, bulge: None },
            ],
            is_through: false,
            open_ends: 1,
        }],
        edge_breaks: vec![ClearncEdgeBreak2D {
            feature_id: Some(102),
            break_kind: "chamfer".to_string(),
            side: "outside".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            size_mm: 0.8,
            z_face_mm: 0.0,
            floor_z_mm: Some(-10.0),
            closed: true,
            contour: rect_verts(44.0, 34.0),
        }],
        undercuts: vec![ClearncUndercut2D {
            feature_id: Some(103),
            kind: "t_slot".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 22.0, -10.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            from_xy: [-50.0, 0.0],
            to_xy: [50.0, 0.0],
            z_top_mm: 0.0,
            roof_z_mm: -5.0,
            z_bottom_mm: -10.0,
            slot_width_mm: 16.0,
            neck_width_mm: Some(9.5),
            entry: "open_edge".to_string(),
        }],
        ..Default::default()
    };

    // Note: NO explicit op_params for slot/edge_break/t_slot — geometry comes purely from ClearncMfgBridge!
    let program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [
            // Pre-mill throat slot above the T-slot at Y=+22
            {
                "operation_type": "slot_mill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7000.0,
                    "feed_mm_min": 800.0,
                    "tool": { "catalog_id": "EM-8", "tool_type": "flat_end_mill", "diameter_mm": 8.0, "flutes": 3, "flute_length_mm": 20.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [-52.0, 22.0, 5.0] },
                        { "type": "plunge", "position": [-52.0, 22.0, -10.0] },
                        { "type": "feed", "position": [52.0, 22.0, -10.0] },
                        { "type": "retract", "position": [52.0, 22.0, 5.0] }
                    ]
                }]
            },
            // Bridge ClearncSlot2D at Y=-24 (6mm exact-width slot)
            {
                "operation_type": "slot_mill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 750.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flutes": 3, "flute_length_mm": 18.0, "reach_mm": 32.0 },
                    "moves": [
                        { "type": "rapid", "position": [-20.0, -24.0, 5.0] },
                        { "type": "plunge", "position": [-20.0, -24.0, -5.0] },
                        { "type": "feed", "position": [20.0, -24.0, -5.0] },
                        { "type": "retract", "position": [20.0, -24.0, 5.0] }
                    ]
                }]
            },
            // Bridge ClearncUndercut2D at Y=+22 (16mm T-slot, 9.5mm neck, open_edge)
            {
                "operation_type": "t_slot",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 1400.0,
                    "feed_mm_min": 200.0,
                    "tool": { "catalog_id": "TS-16", "tool_type": "t_slot_cutter", "diameter_mm": 16.0, "cut_width_mm": 5.0, "neck_dia_mm": 7.5, "flutes": 6, "flute_length_mm": 5.0, "reach_mm": 30.0 },
                    "moves": [
                        { "type": "rapid", "position": [-55.0, 22.0, 5.0] },
                        { "type": "plunge", "position": [-55.0, 22.0, -10.0] },
                        { "type": "feed", "position": [55.0, 22.0, -10.0] },
                        { "type": "retract", "position": [55.0, 22.0, 5.0] }
                    ]
                }]
            },
            // Bridge ClearncEdgeBreak2D (0.8mm outside chamfer at Z=0 with floor_z=-10)
            {
                "operation_type": "edge_break",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 1000.0,
                    "tool": { "catalog_id": "CM-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0, "angle_deg": 90.0, "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 30.0 },
                    "moves": [
                        { "type": "rapid", "position": [-44.0, -34.0, 5.0] },
                        { "type": "plunge", "position": [-44.0, -34.0, -1.3] },
                        { "type": "feed", "position": [44.0, -34.0, -1.3] },
                        { "type": "feed", "position": [44.0, 34.0, -1.3] },
                        { "type": "feed", "position": [-44.0, 34.0, -1.3] },
                        { "type": "feed", "position": [-44.0, -34.0, -1.3] },
                        { "type": "retract", "position": [-44.0, -34.0, 5.0] }
                    ]
                }]
            }
        ]
    });
    let state = json!({
        "magazine": {
            "mounts": {
                "EM-8": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "EM-6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                "TS-16": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                "CM-10": { "tool_number": 4, "length_offset_number": 4, "diameter_offset_number": 4 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis_name": "+Z",
            "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
            "placement": { "method": "vise", "grip_mm": 6.0 }
        }]
    });

    let plan = translate_milling_program(&program, "BRIDGE_WIRING_E2E", &state, &posted, Some(&bridge))
        .expect("translate bridge slots/edge_breaks/undercuts");

    let ops = &plan.setups[0].operations;
    assert!(
        matches!(&ops[1], ClearncMillingOp::Slot { width_mm: Some(w), .. } if (*w - 6.0).abs() < 1e-3),
        "expected bridge ClearncSlot2D -> native Slot(width=6mm), got {:?}",
        ops[1]
    );
    assert!(
        matches!(
            &ops[2],
            ClearncMillingOp::TSlot { slot_width_mm, neck_width_mm, entry, .. }
                if (*slot_width_mm - 16.0).abs() < 1e-3
                    && (*neck_width_mm - 9.5).abs() < 1e-3
                    && entry == "open_edge"
        ),
        "expected bridge ClearncUndercut2D -> native TSlot, got {:?}",
        ops[2]
    );
    assert!(
        matches!(
            &ops[3],
            ClearncMillingOp::EdgeBreak { size_mm, floor_z_mm, side, .. }
                if (*size_mm - 0.8).abs() < 1e-3
                    && *floor_z_mm == Some(-10.0)
                    && side == "outside"
        ),
        "expected bridge ClearncEdgeBreak2D -> native EdgeBreak(size=0.8, floor_z=-10), got {:?}",
        ops[3]
    );

    let src = render_milling_clearnc(&plan);
    assert!(src.contains("slot {"), "{src}");
    assert!(src.contains("width: 6mm"), "{src}");
    assert!(src.contains("t_slot {"), "{src}");
    assert!(src.contains("slot_width: 16mm"), "{src}");
    assert!(src.contains("neck_width: 9.5mm"), "{src}");
    assert!(src.contains("edge_break {"), "{src}");
    assert!(src.contains("floor_z: -10mm"), "{src}");

    let outcome = compile_clearnc_source(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(&plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        outcome.ok,
        "bridge slot/t_slot/edge_break failed to compile: validation={}\nreplay={:?}\ngv={:?}\nsrc=\n{src}",
        outcome.validation, outcome.replay, outcome.gcode_verification
    );
}

#[test]
fn v027_schema_gated_features_activate_end_to_end_and_certify() {
    use d2cnc_clearnc::clearnc_pipeline::{compile_clearnc_source_with_config, ClearncCompileConfig};

    let bridge = ClearncMfgBridge {
        contours: vec![
            ClearncContour2D {
                feature_id: 1,
                kind: "outer_profile".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 8.0,
                floor_z_mm: -8.0,
                outer: rect_verts(42.0, 32.0),
                islands: Vec::new(),
                min_corner_radius_mm: Some(3.0),
            },
            ClearncContour2D {
                feature_id: 2,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, -8.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 8.0,
                floor_z_mm: -8.0,
                outer: rect_verts(24.0, 18.0),
                islands: Vec::new(),
                min_corner_radius_mm: Some(3.5),
            },
        ],
        ..Default::default()
    };

    let program = json!({
        "material": "AL6061-T6",
        "clearnc_multi_tool": true,
        "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [
            // 1. profile_outside with step_over -> activates v0.27.1 `strategy: auto` HEM + multi-tool `tools`/`optimize`/`finish`
            {
                "operation_type": "profile_contour",
                "setup_rank": 1,
                "params": {
                    "side": "outside",
                    "step_over_mm": 1.5,
                    "tools": ["EM-12", "EM-6"],
                    "optimize": "balanced",
                    "finish": true
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7000.0,
                    "feed_mm_min": 1400.0,
                    "tool": { "catalog_id": "EM-12", "tool_type": "flat_end_mill", "diameter_mm": 12.0, "flutes": 3, "flute_length_mm": 24.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-48.0, -38.0, 5.0] },
                        { "type": "plunge", "position": [-48.0, -38.0, -8.0] },
                        { "type": "feed", "position": [48.0, -38.0, -8.0] },
                        { "type": "feed", "position": [48.0, 38.0, -8.0] },
                        { "type": "feed", "position": [-48.0, 38.0, -8.0] },
                        { "type": "feed", "position": [-48.0, -38.0, -8.0] },
                        { "type": "retract", "position": [-48.0, -38.0, 5.0] }
                    ]
                }]
            },
            // 2. pocket with multi-tool pool -> activates v0.27.1 `tools: [...]`, `optimize`, `finish: true`
            {
                "operation_type": "pocket",
                "setup_rank": 1,
                "params": {
                    "tools": ["EM-12", "EM-6"],
                    "optimize": "fastest",
                    "finish": true
                },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 1500.0,
                    "tool": { "catalog_id": "EM-12", "tool_type": "flat_end_mill", "diameter_mm": 12.0, "flutes": 3, "flute_length_mm": 24.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-18.0, -12.0, 5.0] },
                        { "type": "plunge", "position": [-18.0, -12.0, -8.0] },
                        { "type": "feed", "position": [18.0, -12.0, -8.0] },
                        { "type": "feed", "position": [18.0, 12.0, -8.0] },
                        { "type": "feed", "position": [-18.0, 12.0, -8.0] },
                        { "type": "feed", "position": [-18.0, -12.0, -8.0] },
                        { "type": "retract", "position": [-18.0, -12.0, 5.0] }
                    ]
                }]
            },
            // 3. Secondary finishing tool declared in program so multi-tool pool resolves both cutters
            {
                "operation_type": "face_mill",
                "setup_rank": 2,
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, -1],
                    "spindle_rpm": 9000.0,
                    "feed_mm_min": 1100.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flutes": 4, "flute_length_mm": 18.0, "reach_mm": 35.0 },
                    "moves": [
                        { "type": "rapid", "position": [-45.0, -35.0, -25.0] },
                        { "type": "plunge", "position": [-45.0, -35.0, -19.5] },
                        { "type": "feed", "position": [45.0, -35.0, -19.5] },
                        { "type": "retract", "position": [45.0, -35.0, -25.0] }
                    ]
                }]
            }
        ]
    });
    let state = json!({
        "magazine": {
            "mounts": {
                "EM-12": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "EM-6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({
        "setups": [
            {
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            },
            {
                "work_offset": "G55",
                "tool_axis_name": "-Z",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 },
                "datum_plan": {
                    "references": {
                        "xy": { "method": "edge_finder" },
                        "z": { "method": "parallels", "surface": { "state": "machined" } }
                    }
                }
            }
        ]
    });

    let plan = translate_milling_program(&program, "V027_ACTIVATION", &state, &posted, Some(&bridge))
        .expect("translate v0.27.1 schema-gated program");
    let src = render_milling_clearnc(&plan);

    // Confirm EVERY v0.27.1 schema-gated field actually activated in rendered ClearNC source!
    assert!(src.contains("profile_outside {"), "{src}");
    assert!(src.contains("strategy: auto"), "expected profile_outside strategy: auto:\n{src}");
    assert!(src.contains("tools: [t01_flat_end_mill_12, t02_flat_end_mill_6]"), "expected multi-tool pool:\n{src}");
    assert!(src.contains("optimize: balanced"), "expected optimize: balanced:\n{src}");
    assert!(src.contains("optimize: fastest"), "expected optimize: fastest:\n{src}");
    assert!(src.contains("finish: true"), "expected finish: true:\n{src}");
    assert!(src.contains("datum_pickup {"), "expected Op 2 datum_pickup:\n{src}");
    assert!(src.contains("method: manual"), "expected v0.26+/v0.27.1 datum_pickup.method:\n{src}");

    // Compile + formally certify (`certify: true` audits CNC-GC12 hardware compliance too!)
    let outcome = compile_clearnc_source_with_config(
        &src,
        &ClearncCompileConfig {
            controller: Some("mitsubishi_m80".to_string()),
            tool_offsets: Some(plan.tool_offsets.clone()),
            certify: true,
            normalize_crlf: true,
            ..Default::default()
        },
    );
    assert!(
        outcome.ok,
        "v0.27.1 schema-gated compile/certify failed: validation={}\nreplay={:?}\ngv={:?}\ncert={:?}\nsrc=\n{src}",
        outcome.validation, outcome.replay, outcome.gcode_verification, outcome.certification
    );
    assert!(
        !outcome.multi_tool_plans.is_empty(),
        "expected ClearNC v0.27.1 multi_tool_plans to be populated!"
    );
    assert!(
        outcome.certification.as_ref().is_some_and(|c| c.ok),
        "expected formal CNC-GC12 certification ok: {:?}",
        outcome.certification
    );
}
