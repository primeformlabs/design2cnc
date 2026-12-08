use d2cnc_clearnc::clearnc_milling::{
    render_milling_clearnc, translate_milling_program, ClearncMillingOp,
};
use d2cnc_clearnc::clearnc_pipeline::compile_clearnc_source;
use d2cnc_milling_cam::milling_math_program::MathematicalProgram;
use d2cnc_milling_cam::milling_program::_kept_toolpath;
use d2cnc_milling_cam::milling_tapping::tap_path;
use serde_json::{json, Value};

#[test]
fn thread_mill_e2e_from_tap_path_through_kept_toolpath_to_clearnc_compile() {
    // Real owned crib with an M12 bottoming tap (which refuses a shallow 10mm blind hole due to
    // blind_tip_refusal) AND a real owned single-tooth carbide thread mill D9.6.
    let owned_tap = json!({
        "assembly_id": "ASM-TAP-M12",
        "source": "owned",
        "owned": true,
        "tool_type": "tap",
        "name": "Tap M12x1.75 bottoming",
        "diameter_mm": 12.0,
        "flute_length_mm": 28.0,
        "reach_mm": 40.0,
        "stickout_mm": 45.0,
        "shank_diameter_mm": 9.0,
        "overall_length_mm": 100.0,
        "num_flutes": 3,
        "holder_diameter_mm": 42.0,
        "holder_length_mm": 70.0,
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "tap_specs": {
            "thread": "M12x1.75",
            "pitch_mm": 1.75,
            "tap_type": "bottoming",
            "hand": "right",
            "tolerance": "6H",
            "flutes": 3,
            "tool_material": "HSS-E"
        }
    });

    let owned_tm = json!({
        "assembly_id": "ASM-TM-SINGLE-9P6",
        "source": "owned",
        "owned": true,
        "tool_type": "thread_mill",
        "name": "Owned Single-Tooth Carbide Thread Mill D9.6",
        "diameter_mm": 9.6,
        "flute_length_mm": 24.0,
        "cutting_length_mm": 24.0,
        "reach_mm": 40.0,
        "stickout_mm": 40.0,
        "shank_diameter_mm": 10.0,
        "neck_dia_mm": 6.2,
        "neck_diameter_mm": 6.2,
        "neck_length_mm": 30.0,
        "overall_length_mm": 75.0,
        "num_flutes": 3,
        "holder_diameter_mm": 42.0,
        "holder_length_mm": 70.0,
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "single_tooth": true,
        "teeth": 1,
        "comp_mode": "wear",
        "tool_material": "carbide",
        "thread_mill_specs": {
            "diameter_mm": 9.6,
            "cutting_length_mm": 24.0,
            "shank_diameter_mm": 10.0,
            "neck_dia_mm": 6.2,
            "single_tooth": true,
            "teeth": 1,
            "pitch_min_mm": 1.0,
            "pitch_max_mm": 2.0,
            "profile": "metric60",
            "flutes": 3,
            "comp_mode": "wear",
            "tool_material": "carbide"
        }
    });

    let plan = json!({
        "stock": { "length": 80.0, "width": 80.0, "height": 25.0, "axis": "z" },
        "operations": [],
        "finished_envelope": { "center_mm": { "x": 0.0, "y": 0.0, "z": 0.0 } }
    });
    let snapshot = json!({ "tools": [owned_tap, owned_tm] });
    let machine = json!({
        "machine_id": "vmc-1",
        "code": "VMC-1",
        "name": "3-Axis VMC",
        "interface": "BT40",
        "spindle_interface": "BT40",
        "maximum_spindle_speed_rpm": 10000.0,
        "max_cutting_feed_mm_min": 8000.0,
        "rapid_rate_mm_min": 24000.0,
        "tool_change_seconds": 6.0,
        "rigid_tapping": "full_retract_peck",
        "nc_dialect": "mitsubishi_m80"
    });
    let cutting = json!({
        "_group": "CN-AL",
        "end_mill": { "carbide": { "vc_m_min": 120.0, "fz_mm": 0.04 } },
        "tap": { "HSS-E": { "vc_m_min": 10.0 } }
    });

    let mut gen = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &[], &machine, &cutting)
        .expect("MathematicalProgram::__init__");
    // Pilot hole at (0, 0), pilot dia 10.2mm, entry Z=0.0, bottom Z=-15.0
    gen.pilot_holes
        .insert((">Z".to_string(), "H1".to_string()), (0.0, 0.0, 10.2, 0.0, -15.0));

    // Shallow blind M12x1.75 demanding 12.0mm full thread inside a 15.0mm blind pilot hole:
    // Rigid bottoming tap requires 12.0 + 3.5*1.75 = 18.125mm > 15.0mm -> blind_tip_refusal -> thread_mill fallback!
    let thread = json!({
        "hole_id": "H1",
        "size": "M12",
        "thread_pitch": 1.75,
        "hand": "right",
        "starts": 1,
        "through": false,
        "confirmed": true,
        "cx": 0.0,
        "cy": 0.0,
        "drill_mm": 10.2,
        "entry_plane_mm": 0.0,
        "hole_depth": 15.0,
        "depth": 12.0
    });

    let native = tap_path(&mut gen, &json!(">Z"), &thread, None)
        .expect("shallow blind M12 must fall back to owned thread mill");
    assert_eq!(native["op_type"], json!("thread_milling"));

    // 2. Pass through milling_program::_kept_toolpath (exact glue boundary!)
    let kept = _kept_toolpath(&native, &native["toolpath"]);
    assert_eq!(kept["op_type"], json!("thread_milling"));
    assert!(
        kept["thread_milling"].is_object(),
        "_kept_toolpath must preserve toolpath['thread_milling']: {kept}"
    );
    assert_eq!(kept["thread_milling"]["spec"], json!("M12x1.75"));
    assert_eq!(kept["thread_milling"]["teeth"], json!(1));
    assert_eq!(kept["thread_milling"]["passes"], Value::Null);
    assert_eq!(kept["tool"]["teeth"], json!(1));
    assert_eq!(kept["tool"]["neck_dia_mm"], json!(6.2));
    assert_eq!(kept["tool"]["comp_mode"], json!("wear"));
    assert_eq!(kept["tool"]["shank_diameter_mm"], json!(10.0));
    assert_eq!(kept["tool"]["reach_mm"], json!(40.0));
    assert_eq!(kept["tool"]["cutting_length_mm"], json!(24.0));
    assert_eq!(kept["tool"]["pitch_mm"], json!(1.75));

    // 3. Feed kept toolpath into full ClearNC milling translator -> renderer -> compiler!
    let program = json!({
        "material": "AL6061-T6",
        "stock": { "min_x": -40.0, "max_x": 40.0, "min_y": -40.0, "max_y": 40.0, "min_z": -25.0, "max_z": 0.0 },
        "operations": [
            {
                "operation_type": "drill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 2600.0,
                    "feed_mm_min": 320.0,
                    "tool": {
                        "catalog_id": "ASM-DR-10P2",
                        "label": "Carbide Drill D10.2",
                        "tool_type": "twist_drill",
                        "diameter_mm": 10.2,
                        "num_flutes": 2,
                        "flute_length_mm": 45.0,
                        "stickout_mm": 55.0
                    },
                    "moves": [
                        { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                        { "type": "linear", "position": [0.0, 0.0, -15.0] },
                        { "type": "rapid", "position": [0.0, 0.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "tapping",
                "toolpaths": [kept]
            }
        ]
    });

    let state = json!({
        "magazine": {
            "mounts": {
                "ASM-DR-10P2": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "ASM-TM-SINGLE-9P6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000 }
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "stock_size_mm": { "x": 80.0, "y": 80.0, "z": 25.0 },
            "placement": { "method": "vise", "grip_mm": 6.0 }
        }]
    });

    let clearnc_plan = translate_milling_program(&program, "TM_E2E_GLUE", &state, &posted, None)
        .expect("translate_milling_program failed");
    assert_eq!(clearnc_plan.setups.len(), 1);
    assert!(
        matches!(
            &clearnc_plan.setups[0].operations[1],
            ClearncMillingOp::ThreadMill { spec, passes: None, .. } if spec == "M12x1.75"
        ),
        "expected native ClearncMillingOp::ThreadMill from kept toolpath, got {:?}",
        clearnc_plan.setups[0].operations[1]
    );

    let src = render_milling_clearnc(&clearnc_plan);
    assert!(src.contains("type: thread_mill"), "{src}");
    assert!(src.contains("teeth: 1"), "must emit explicit teeth: 1: {src}");
    assert!(src.contains("neck_dia: 6.2mm"), "{src}");
    assert!(src.contains("comp_mode: wear"), "{src}");
    assert!(!src.contains("passes:"), "must omit passes for ClearNC auto-selection: {src}");

    let compiled = compile_clearnc_source(
        &src,
        Some("mitsubishi_m80"),
        None,
        Some(&clearnc_plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        compiled.ok,
        "end-to-end thread_mill compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{src}",
        compiled.validation, compiled.gcode_verification, compiled.replay
    );
    assert!(
        compiled.gcode_verification.as_ref().is_some_and(|g| g.ok),
        "gcode_verify failed: {:?}",
        compiled.gcode_verification
    );
    assert!(
        compiled.replay.as_ref().is_some_and(|r| r.ok),
        "milling_nc_post replay failed: {:?}",
        compiled.replay
    );
}
