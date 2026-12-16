use std::collections::HashSet;
use std::rc::Rc;

use d2cnc_milling_cam::machining_target::SnapshotRead;
use d2cnc_milling_cam::milling_hole_methods::CutterList;
use d2cnc_milling_cam::milling_math_program::{MathematicalProgram, Tool};
use d2cnc_milling_cam::milling_program::{_kept_toolpath, build_program, BuildProgramArgs};
use d2cnc_milling_cam::milling_tapping::tap_path;
use serde_json::{json, Value};

fn sample_machine() -> Value {
    json!({
        "machine_id": "vmc-1",
        "machine_code": "VMC-1",
        "interface": "BT40",
        "spindle_interface": "BT40",
        "maximum_spindle_speed_rpm": 12000.0,
        "max_cutting_feed_mm_min": 8000.0,
        "rapid_rate_mm_min": 24000.0,
        "tool_change_seconds": 6.0,
        "rigid_tapping": "full_retract_peck",
        "nc_dialect": "fanuc_0i"
    })
}

fn sample_cutting() -> Value {
    json!({
        "_group": "CN-AL",
        "end_mill": { "vc_m_min": 200.0, "feed_per_tooth_ratio": 0.008, "ap_ratio": 0.5, "ae_ratio": 0.4 },
        "drill": { "vc_m_min": 80.0, "feed_per_rev_ratio": 0.015 },
        "tap": { "HSS-E": { "vc_m_min": 15.0 } }
    })
}

#[test]
fn kept_toolpath_preserves_engagement_coolant_through_and_full_cutter_metadata() {
    let tool = Tool {
        row: json!({
            "assembly_id": "EM-10-BN",
            "tool_type": "bull_nose",
            "category": "corner_radius_end_mill",
            "name": "10mm R1.5 Bull Nose",
            "diameter_mm": 10.0,
            "corner_radius_mm": 1.5,
            "flute_length_mm": 22.0,
            "cutting_length_mm": 22.0,
            "reach_mm": 38.0,
            "stickout_mm": 40.0,
            "num_flutes": 4,
            "tool_material": "carbide",
            "holder_diameter_mm": 42.0,
            "holder_length_mm": 65.0,
            "shank_diameter_mm": 10.0,
            "neck_diameter_mm": 9.2,
            "tip_angle_deg": 90.0,
            "depth_ref": "full_dia",
            "max_step_over_pct": 35.0,
            "tip_rad_mm": 0.4,
            "center_cutting": false,
            "coolant_type": "through_spindle",
            "owned": true,
            "source": "owned"
        }),
        cutter: json!({}),
        feed: 1200.0,
        rpm: 6000.0,
    };
    let native_tool = tool.native().expect("Tool::native");
    let native = json!({
        "operation": "pocket_rough",
        "op_type": "pocket",
        "face_selector": ">Z",
        "tool": native_tool,
        "toolpath_status": "ready"
    });
    let toolpath = json!({
        "spindle_rpm": 6000.0,
        "feed_mm_min": 1200.0,
        "coolant": "through_spindle",
        "through": false,
        "tapping": {
            "hole_id": "H-BLIND",
            "pitch_mm": 1.25,
            "through": false
        },
        "moves": [
            { "type": "rapid", "position": [0.0, 0.0, 15.0] },
            { "type": "plunge", "position": [0.0, 0.0, -5.0], "feed_mm_min": 300.0 }
        ],
        "metadata": {
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "engine": "math-v1",
            "pass": "rough",
            "engagement": {
                "ae_mm": 3.5,
                "ap_mm": 5.0,
                "slot_ae_mm": 10.0
            }
        }
    });

    let kept = _kept_toolpath(&native, &toolpath);

    // Smoking Gun #1: metadata.engagement, coolant, and blind through=false preserved!
    assert_eq!(kept["metadata"]["engagement"]["ae_mm"], json!(3.5));
    assert_eq!(kept["metadata"]["engagement"]["ap_mm"], json!(5.0));
    assert_eq!(kept["metadata"]["engagement"]["slot_ae_mm"], json!(10.0));
    assert_eq!(kept["metadata"]["pass"], json!("rough"));
    assert_eq!(kept["coolant"], json!("through_spindle"));
    assert_eq!(kept["through"], json!(false));
    assert_eq!(kept["tapping"]["through"], json!(false));

    // Smoking Gun #2: full cutter metadata preserved on kept.tool!
    let kt = &kept["tool"];
    assert_eq!(kt["tool_material"], json!("carbide"));
    assert_eq!(kt["material"], json!("carbide"));
    assert_eq!(kt["holder_diameter_mm"], json!(42.0));
    assert_eq!(kt["shank_diameter_mm"], json!(10.0));
    assert_eq!(kt["neck_diameter_mm"], json!(9.2));
    assert_eq!(kt["neck_dia_mm"], json!(9.2));
    assert_eq!(kt["corner_radius_mm"], json!(1.5));
    assert_eq!(kt["tip_angle_deg"], json!(90.0));
    assert_eq!(kt["angle_deg"], json!(90.0));
    assert_eq!(kt["depth_ref"], json!("full_dia"));
    assert_eq!(kt["max_step_over_pct"], json!(35.0));
    assert_eq!(kt["tip_rad_mm"], json!(0.4));
    assert_eq!(kt["center_cutting"], json!(false));
    assert_eq!(kt["coolant_type"], json!("through_spindle"));
    assert_eq!(kt["category"], json!("corner_radius_end_mill"));
    assert_eq!(kt["reach_mm"], json!(38.0));
    assert_eq!(kt["stickout_mm"], json!(40.0));
    assert_eq!(kt["flute_length_mm"], json!(22.0));
}

#[test]
fn build_program_preserves_operation_params_and_blind_vs_through_flags() {
    let plan = json!({
        "status": "ready",
        "stock": {
            "stock_form": "block",
            "length": 100.0,
            "width": 80.0,
            "height": 25.0
        },
        "finished_envelope": {
            "length": 100.0,
            "width": 80.0,
            "height": 25.0,
            "center_mm": { "x": 0.0, "y": 0.0, "z": 0.0 }
        },
        "coverage": {
            "setup_plan": {
                "setups": [
                    { "rank": 1, "face": ">Z", "holding": "vise" }
                ]
            }
        },
        "operations": [
            {
                "id": "op10_drill_blind",
                "label": "Drill blind M6 pilot",
                "operation_type": "drill",
                "status": "ready",
                "params": {
                    "setup_rank": 1,
                    "face_selector": ">Z",
                    "diameter": 5.0,
                    "depth": 14.0,
                    "through": false,
                    "peck": true,
                    "peck_depth": 4.0,
                    "coolant": "through_spindle",
                    "depth_ref": "full_dia",
                    "holes": [
                        { "id": "H1", "cx": 0.0, "cy": 0.0, "diameter": 5.0, "depth": 14.0, "through": false, "peck": true, "peck_depth": 4.0 }
                    ]
                }
            },
            {
                "id": "op20_pocket_rest",
                "label": "Pocket rest corner",
                "operation_type": "pocket",
                "status": "ready",
                "params": {
                    "setup_rank": 1,
                    "face_selector": ">Z",
                    "cx": 20.0,
                    "cy": 0.0,
                    "length": 30.0,
                    "width": 20.0,
                    "depth": 6.0,
                    "rest_from_diameter": 12.0,
                    "leave_wall_mm": 0.25,
                    "finish_allowance_mm": 0.15,
                    "strategy": "adaptive",
                    "micro_lift": 0.2,
                    "max_engagement": 25.0,
                    "chip_thinning": true,
                    "open_sides": ["+x"],
                    "coolant": "mist"
                }
            }
        ]
    });

    let tool_snapshot = json!({
        "tools": [
            {
                "assembly_id": "DR-5",
                "tool_type": "drill",
                "category": "drill_bit",
                "name": "5.0mm Carbide Drill",
                "diameter_mm": 5.0,
                "flute_length_mm": 35.0,
                "reach_mm": 45.0,
                "stickout_mm": 45.0,
                "shank_diameter_mm": 5.0,
                "holder_diameter_mm": 32.0,
                "tip_angle_deg": 140.0,
                "tool_material": "carbide",
                "coolant_type": "through_spindle",
                "num_flutes": 2,
                "owned": true,
                "source": "owned",
                "eligible_for_current_material": true
            },
            {
                "assembly_id": "EM-6",
                "tool_type": "flat_endmill",
                "category": "end_mill",
                "name": "6mm 4F Carbide EM",
                "diameter_mm": 6.0,
                "flute_length_mm": 18.0,
                "reach_mm": 30.0,
                "stickout_mm": 30.0,
                "shank_diameter_mm": 6.0,
                "neck_diameter_mm": 5.6,
                "holder_diameter_mm": 32.0,
                "corner_radius_mm": 0.0,
                "tool_material": "carbide",
                "center_cutting": true,
                "coolant_type": "mist",
                "num_flutes": 4,
                "owned": true,
                "source": "owned",
                "eligible_for_current_material": true
            }
        ]
    });
    let cutters = tool_snapshot["tools"].as_array().unwrap().clone();
    let machine = sample_machine();
    let cutting = sample_cutting();
    let not_needed = HashSet::new();
    let read = Rc::new(|_: &str| SnapshotRead::Failed);

    let program = build_program(
        &json!({}),
        None,
        BuildProgramArgs {
            tool_snapshot: &tool_snapshot,
            milling_cutters: CutterList::Plain(&cutters),
            machine: &machine,
            cutting: Some(&cutting),
            keep_toolpaths: true,
            on_operation: None,
            plan_tools: None,
            part_check: false,
            not_needed: &not_needed,
            plan: Some(plan),
            replace_tools: false,
            holder_tools: None,
            force_limits: None,
            read,
            step_reads: None,
        },
    )
    .expect("build_program");

    let ops = program["operations"].as_array().expect("operations array");
    assert_eq!(ops.len(), 2);

    // Op 0: blind drill params & toolpath flags preserved
    let drill_op = &ops[0];
    assert_eq!(
        drill_op["status"],
        json!("ready"),
        "drill_op failed: {}",
        drill_op["reason"]
    );
    assert_eq!(drill_op["operation_type"], json!("drill"));
    assert_eq!(drill_op["params"]["through"], json!(false));
    assert_eq!(drill_op["params"]["peck_depth"], json!(4.0));
    assert_eq!(drill_op["params"]["coolant"], json!("through_spindle"));
    assert_eq!(drill_op["params"]["depth_ref"], json!("full_dia"));
    let drill_tp = &drill_op["toolpaths"][0];
    assert_eq!(drill_tp["through"], json!(false));
    assert_eq!(drill_tp["coolant"], json!("through_spindle"));
    assert_eq!(drill_tp["tool"]["tip_angle_deg"], json!(140.0));
    assert_eq!(drill_tp["tool"]["shank_diameter_mm"], json!(5.0));
    assert_eq!(drill_tp["tool"]["holder_diameter_mm"], json!(32.0));
    assert_eq!(drill_tp["tool"]["tool_material"], json!("carbide"));
    assert_eq!(drill_tp["tool"]["coolant_type"], json!("through_spindle"));

    // Op 1: pocket params preserved (rest_from_diameter, leave_wall_mm, open_sides, strategy, etc.)
    let pocket_op = &ops[1];
    assert_eq!(pocket_op["operation_type"], json!("pocket"));
    assert_eq!(pocket_op["params"]["rest_from_diameter"], json!(12.0));
    assert_eq!(pocket_op["params"]["leave_wall_mm"], json!(0.25));
    assert_eq!(pocket_op["params"]["finish_allowance_mm"], json!(0.15));
    assert_eq!(pocket_op["params"]["strategy"], json!("adaptive"));
    assert_eq!(pocket_op["params"]["micro_lift"], json!(0.2));
    assert_eq!(pocket_op["params"]["max_engagement"], json!(25.0));
    assert_eq!(pocket_op["params"]["chip_thinning"], json!(true));
    assert_eq!(pocket_op["params"]["open_sides"], json!(["+x"]));
    assert_eq!(pocket_op["params"]["coolant"], json!("mist"));
}

#[test]
fn tap_path_preserves_blind_vs_through_flag_accurately() {
    let plan = json!({
        "status": "ready",
        "stock": { "stock_form": "block", "length": 80.0, "width": 60.0, "height": 25.0 },
        "finished_envelope": {
            "length": 80.0, "width": 60.0, "height": 25.0,
            "center_mm": { "x": 0.0, "y": 0.0, "z": 0.0 }
        },
        "operations": []
    });
    let snapshot = json!({
        "tools": [
            {
                "assembly_id": "TAP-M6-BLIND",
                "source": "owned",
                "owned": true,
                "tool_type": "tap",
                "name": "M6x1.0 Spiral Flute Tap",
                "diameter_mm": 6.0,
                "flute_length_mm": 25.0,
                "reach_mm": 40.0,
                "stickout_mm": 45.0,
                "shank_diameter_mm": 6.0,
                "holder_diameter_mm": 38.0,
                "num_flutes": 3,
                "tool_material": "HSS-E",
                "eligible_for_current_material": true,
                "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
                "tap_specs": {
                    "thread": "M6",
                    "pitch_mm": 1.0,
                    "tap_type": "spiral_flute",
                    "hand": "right",
                    "tolerance": "6H",
                    "flutes": 3,
                    "tool_material": "HSS-E"
                }
            }
        ]
    });
    let cutters = snapshot["tools"].as_array().unwrap().clone();
    let machine = sample_machine();
    let cutting = sample_cutting();
    let mut gen = MathematicalProgram::__init__(
        &plan,
        json!({}),
        &snapshot,
        &cutters,
        &machine,
        &cutting,
    )
    .expect("MathematicalProgram");

    // Register a blind pilot hole (depth 18mm in 25mm stock: entry=+12.5, bottom=-5.5)
    gen.pilot_holes
        .insert((">Z".to_string(), "H_BLIND".to_string()), (0.0, 0.0, 5.0, 12.5, -5.5));
    // Register a through pilot hole (depth 25mm in 25mm stock: entry=+12.5, bottom=-12.5)
    gen.pilot_holes
        .insert((">Z".to_string(), "H_THRU".to_string()), (15.0, 0.0, 5.0, 12.5, -12.5));

    let blind_thread = json!({
        "hole_id": "H_BLIND",
        "cx": 0.0,
        "cy": 0.0,
        "drill_mm": 5.0,
        "entry_plane_mm": 12.5,
        "size": "M6",
        "thread_pitch": 1.0,
        "starts": 1,
        "hand": "right",
        "depth": 10.0,
        "hole_depth": 18.0,
        "through": false,
        "confirmed": true
    });
    let blind_native = tap_path(&mut gen, &json!(">Z"), &blind_thread, None).expect("blind tap");
    let blind_kept = _kept_toolpath(&blind_native, &blind_native["toolpath"]);
    assert_eq!(blind_kept["through"], json!(false));
    assert_eq!(blind_kept["tapping"]["through"], json!(false));

    let thru_thread = json!({
        "hole_id": "H_THRU",
        "cx": 15.0,
        "cy": 0.0,
        "drill_mm": 5.0,
        "entry_plane_mm": 12.5,
        "size": "M6",
        "thread_pitch": 1.0,
        "starts": 1,
        "hand": "right",
        "depth": 15.0,
        "hole_depth": 25.0,
        "through": true,
        "confirmed": true
    });
    let thru_native = tap_path(&mut gen, &json!(">Z"), &thru_thread, None).expect("through tap");
    let thru_kept = _kept_toolpath(&thru_native, &thru_native["toolpath"]);
    assert_eq!(thru_kept["through"], json!(true));
    assert_eq!(thru_kept["tapping"]["through"], json!(true));
}
