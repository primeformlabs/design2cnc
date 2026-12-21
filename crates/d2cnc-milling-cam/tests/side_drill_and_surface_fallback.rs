//! Targeted unit tests for NIST MBE PMI side-access drilling / helical boring fallback,
//! recessed-step hole reach separation, and SimJEB 3D ball-mill fallback sizing.

use d2cnc_milling_cam::milling_math_program::MathematicalProgram;
use serde_json::{json, Value};

fn aluminum_cutting() -> Value {
    json!({
        "_group": "AL",
        "end_mill": {
            "vc_m_min": 240.0,
            "feed_per_tooth_ratio": 0.008,
            "ap_ratio": 0.5,
            "ae_ratio": 0.4
        },
        "drill": {
            "vc_m_min": 35.0,
            "feed_per_rev_ratio": 0.020
        },
        "ball_end_mill": {
            "vc_m_min": 180.0,
            "feed_per_tooth_ratio": 0.008,
            "ap_ratio": 0.25,
            "ae_ratio": 0.25
        }
    })
}

fn default_machine() -> Value {
    json!({
        "machine_id": "vmc-1",
        "code": "VMC-1",
        "name": "3-Axis VMC",
        "interface": "BT40",
        "spindle_interface": "BT40",
        "maximum_spindle_speed_rpm": 10000.0,
        "max_cutting_feed_mm_min": 8000.0,
        "rapid_rate_mm_min": 24000.0,
        "tool_change_seconds": 6.0,
        "nc_dialect": "mitsubishi_m80"
    })
}

fn make_drill_row(
    id: &str,
    dia: f64,
    flute: f64,
    reach: f64,
    max_depth: f64,
    tip_angle: f64,
) -> Value {
    json!({
        "id": id,
        "assembly_id": id,
        "cutter_tool_item_id": id,
        "name": id,
        "category": "drill_bit",
        "tool_type": "drill",
        "tool_material": "hss_co",
        "diameter_mm": dia,
        "flutes": 2,
        "num_flutes": 2,
        "flute_mm": flute,
        "flute_length_mm": flute,
        "reach_mm": reach,
        "stickout_mm": reach,
        "max_depth_mm": max_depth,
        "tip_angle_deg": tip_angle,
        "point_angle_deg": tip_angle,
        "shank_diameter_mm": dia,
        "holder_diameter_mm": 50.0,
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "source": "catalogue",
        "owned": false
    })
}

fn make_endmill_row(
    id: &str,
    dia: f64,
    flute: f64,
    reach: f64,
    shank: f64,
    neck: Option<(f64, f64)>,
) -> Value {
    let mut row = json!({
        "id": id,
        "assembly_id": id,
        "cutter_tool_item_id": id,
        "name": id,
        "category": "end_mill",
        "tool_type": "flat_endmill",
        "tool_material": "carbide",
        "diameter_mm": dia,
        "flutes": 3,
        "num_flutes": 3,
        "flute_mm": flute,
        "flute_length_mm": flute,
        "reach_mm": reach,
        "stickout_mm": reach,
        "shank_diameter_mm": shank,
        "holder_diameter_mm": 42.0,
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "source": "owned",
        "owned": true
    });
    if let Some((nd, nl)) = neck {
        row["neck_diameter_mm"] = json!(nd);
        row["neck_length_mm"] = json!(nl);
    }
    row
}

fn make_program(stock_l: f64, stock_w: f64, stock_h: f64, tools: Vec<Value>) -> MathematicalProgram {
    let plan = json!({
        "stock": { "length": stock_l, "width": stock_w, "height": stock_h, "axis": "z" },
        "finished_envelope": {
            "length": stock_l,
            "width": stock_w,
            "height": stock_h,
            "center_mm": { "x": 0.0, "y": 0.0, "z": 0.0 }
        },
        "operations": []
    });
    let part = json!({
        "bounding_box": {
            "x_min": -stock_l * 0.5, "x_max": stock_l * 0.5,
            "y_min": -stock_w * 0.5, "y_max": stock_w * 0.5,
            "z_min": -stock_h * 0.5, "z_max": stock_h * 0.5
        },
        "faces": []
    });
    let snapshot = json!({ "tools": tools });
    MathematicalProgram::__init__(
        &plan,
        part,
        &snapshot,
        &tools,
        &default_machine(),
        &aluminum_cutting(),
    )
    .expect("init MathematicalProgram")
}

/// Recessed side-access D20 mm hole (45 mm solid depth on a 100 mm recessed step -> 145 mm total
/// immersion from stock top, matching `nist_ctc_01` `op40_side_group_01`):
/// - Rejects the short 64 mm U-drill (which would crash holder / fail ClearNC CNC-M05).
/// - Selects the long-reach DIN 340 D20 mm drill (flute 166, max_depth 146, reach 226) because
///   chip evacuation only engages the 45 mm + 4.14 mm cone solid cut while reach clears 149.14 mm.
/// - Emits a rapid to the recessed step entry plane before plunging to floor.
#[test]
fn recessed_side_drill_upgrades_short_udrill_to_long_reach_drill_and_rapids_to_step() {
    let udrill_20 = make_drill_row("UDRILL-20-3D", 20.0, 60.0, 64.0, 60.0, 180.0);
    let din340_20 = make_drill_row("DIN340-20", 20.0, 166.0, 226.0, 146.0, 135.0);
    let mut prog = make_program(200.0, 450.0, 200.0, vec![udrill_20.clone(), din340_20]);

    let op = json!({
        "id": "op40_side_group_01",
        "operation_type": "side_drill",
        "params": {
            "face_selector": "<Y",
            "holes": [{
                "id": "H1",
                "diameter": 20.0,
                "depth": 145.0,
                "cx": 0.0,
                "cy": 0.0,
                "through": false,
                "face_selector": "<Y",
                "method": "drill",
                "tool": { "assembly_id": "UDRILL-20-3D", "diameter_mm": 20.0 },
                "cut": { "flute_mm": 45.0, "reach_mm": 45.0 }
            }]
        }
    });

    let paths = prog.hole(&op, None).expect("recessed side_drill should succeed");
    assert_eq!(paths.len(), 1);
    assert_eq!(paths[0]["tool"]["assembly"]["assembly_id"].as_str(), Some("DIN340-20"));
    assert_eq!(paths[0]["operation"].as_str(), Some("drill"));
    // Verify rapid-to-step entry move before linear plunge (prevents ClearNC CNC-M05 air-drill).
    let moves = paths[0]["toolpath"]["moves"].as_array().expect("moves");
    let has_step_rapid = moves.iter().any(|m| {
        m["type"].as_str() == Some("rapid")
            && m["position"].as_array().is_some_and(|p| (p[1].as_f64().unwrap_or(0.0) - (-125.0)).abs() < 1.0)
    });
    assert!(has_step_rapid, "expected rapid move to recessed step entry at Y=-125mm");
}

/// When `side_drill` has no matching exact twist drill (e.g. D20 mm without a D20 drill, or
/// fractional imperial D7.94 mm = 5/16"), it cleanly falls back to helical/circular boring with
/// a stiff flat end mill and emits a `"bore"` path.
#[test]
fn side_drill_falls_back_to_helical_boring_for_large_and_fractional_holes() {
    let em16 = make_endmill_row("EM-16", 16.0, 40.0, 65.0, 16.0, Some((15.2, 65.0)));
    let em6 = make_endmill_row("EM-6", 6.0, 20.0, 40.0, 6.0, None);
    let drill8 = make_drill_row("DR-8", 8.0, 60.0, 75.0, 52.0, 118.0);
    let mut prog = make_program(120.0, 120.0, 60.0, vec![em16, em6, drill8]);

    // Case 1: Large D20 mm side_drill with no D20 drill -> falls back to EM-16 helical bore.
    let op_d20 = json!({
        "id": "op40_side_group_d20",
        "operation_type": "side_drill",
        "params": {
            "face_selector": ">X",
            "holes": [{
                "id": "H20",
                "diameter": 20.0,
                "depth": 35.0,
                "cx": 0.0,
                "cy": 0.0,
                "through": false,
                "face_selector": ">X"
            }]
        }
    });
    let res_d20 = prog.hole(&op_d20, None).expect("D20 side_drill helical fallback");
    assert_eq!(res_d20[0]["tool"]["assembly"]["assembly_id"].as_str(), Some("EM-16"));
    assert_eq!(res_d20[0]["operation"].as_str(), Some("bore"));

    // Case 2: Fractional imperial D7.94 mm (5/16") side_drill with only D8 drill -> falls back to EM-6.
    let op_imp = json!({
        "id": "op40_side_group_imp",
        "operation_type": "side_drill",
        "params": {
            "face_selector": ">Y",
            "holes": [{
                "id": "H794",
                "diameter": 7.94,
                "depth": 18.0,
                "cx": 0.0,
                "cy": 0.0,
                "through": false,
                "face_selector": ">Y"
            }]
        }
    });
    let res_imp = prog.hole(&op_imp, None).expect("D7.94 fractional side_drill helical fallback");
    assert_eq!(res_imp[0]["tool"]["assembly"]["assembly_id"].as_str(), Some("EM-6"));
    assert_eq!(res_imp[0]["operation"].as_str(), Some("bore"));
}

/// Stepped-up-shank micro end mill without relieved neck must still be rejected during `side_drill`
/// helical boring fallback when bore depth exceeds flute length.
#[test]
fn side_drill_helical_fallback_respects_stepped_shank_guard() {
    let bad_em3 = make_endmill_row("EM-3-STEPPED", 3.0, 8.0, 30.0, 6.0, None);
    let mut prog = make_program(80.0, 80.0, 40.0, vec![bad_em3]);

    let op = json!({
        "id": "op40_side_group_micro",
        "operation_type": "side_drill",
        "params": {
            "face_selector": ">X",
            "holes": [{
                "id": "HM",
                "diameter": 4.5,
                "depth": 20.0,
                "cx": 0.0,
                "cy": 0.0,
                "through": false,
                "face_selector": ">X"
            }]
        }
    });
    assert!(
        prog.hole(&op, None).is_err(),
        "stepped-shank D3/shank D6 end mill must be rejected for 20 mm deep D4.5 hole"
    );
}

/// Recessed bore on a deep pocket floor (like `simjeb/407.stp` 5 mm bore at Z=-51.33..-56.33) must
/// still enforce full holder-to-stock-top reach so a short 35 mm end mill cannot collide with upper
/// cavity walls (`CNC-M05` / `CNC-SIM03`), upgrading to a long-reach end mill instead.
#[test]
fn recessed_bore_still_enforces_full_holder_reach_and_upgrades_tool() {
    let short_em14 = make_endmill_row("EM-14-SHORT", 14.0, 28.0, 35.0, 14.0, None);
    let long_em12 = make_endmill_row("EM-12-LONG", 12.0, 24.0, 72.0, 12.0, Some((11.0, 72.0)));
    let mut prog = make_program(120.0, 120.0, 120.0, vec![short_em14, long_em12]);

    let op = json!({
        "id": "op23_recessed_bore",
        "operation_type": "bore",
        "params": {
            "face_selector": ">Z",
            "method": "circular_interpolation",
            "holes": [{
                "id": "HB",
                "diameter": 20.0,
                "depth": 56.33,
                "cx": 0.0,
                "cy": 0.0,
                "through": false,
                "face_selector": ">Z",
                "method": "circular_interpolation",
                "tool": { "assembly_id": "EM-14-SHORT", "diameter_mm": 14.0 },
                "cut": { "flute_mm": 5.0, "reach_mm": 5.0 }
            }]
        }
    });

    let res = prog.hole(&op, None).expect("recessed bore should upgrade to long-reach EM-12");
    assert_eq!(res[0]["tool"]["assembly"]["assembly_id"].as_str(), Some("EM-12-LONG"));
}

/// Non-recessed deep drill starting at stock top must STILL strictly enforce `max_depth_mm`
/// against full immersion + drill point cone (`CNC-M05`).
#[test]
fn non_recessed_deep_drill_still_enforces_max_depth() {
    let din340_20 = make_drill_row("DIN340-20", 20.0, 166.0, 226.0, 146.0, 135.0);
    let mut prog = make_program(200.0, 450.0, 200.0, vec![din340_20]);

    let op = json!({
        "id": "op40_full_depth_drill",
        "operation_type": "side_drill",
        "params": {
            "face_selector": "<Y",
            "holes": [{
                "id": "HF",
                "diameter": 20.0,
                "depth": 145.0,
                "cx": 0.0,
                "cy": 0.0,
                "through": false,
                "face_selector": "<Y",
                "cut": { "flute_mm": 145.0, "reach_mm": 145.0 }
            }]
        }
    });
    assert!(
        prog.hole(&op, None).is_err(),
        "non-recessed 145 mm + 4.14 mm cone = 149.14 mm must exceed max_depth_mm=146.0"
    );
}
