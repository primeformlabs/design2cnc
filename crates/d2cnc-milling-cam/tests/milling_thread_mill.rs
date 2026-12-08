use d2cnc_milling_cam::milling_catalogue::{catalogue_options, solid_cutters, tap_cutter, SOLID_CATEGORIES};
use d2cnc_milling_cam::milling_hole_methods::{OwnedCutters, _tool, ASSEMBLY_HOLE_CATEGORIES};
use d2cnc_milling_cam::milling_job_tooling::{cutter_kind, plan_job_tools, JOB_BUILD_KINDS};
use d2cnc_milling_cam::milling_math_program::MathematicalProgram;
use d2cnc_milling_cam::milling_nc_post::{post_setup, replay, NcSetup, PostArgs};
use d2cnc_milling_cam::milling_program_check::{check_program, tool_profile, CheckArgs};
use d2cnc_milling_cam::milling_surface_extraction::CqShape;
use d2cnc_milling_cam::milling_tapping::{made_thread, tap_path};
use d2cnc_milling_cam::milling_thread_mill::{
    effective_helical_turns, thread_mill_cutter, thread_mill_path, thread_mill_refusal,
    thread_mill_seconds,
};
use d2cnc_milling_cam::milling_time::{formula_program, formula_program_for_fast_quote};
use indexmap::IndexMap;
use serde_json::{json, Value};

fn machine_record() -> Value {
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
        "rigid_tapping": "full_retract_peck",
        "nc_dialect": "fanuc_0i"
    })
}

fn cutting_data(group: &str) -> Value {
    json!({
        "_group": group,
        "end_mill": {
            "carbide": { "vc_m_min": 120.0, "fz_mm": 0.04 }
        },
        "tap": {
            "HSS-E": { "vc_m_min": 10.0 }
        }
    })
}

fn owned_tap_snapshot(id: &str, thread: &str, d: f64, pitch: f64, tap_type: &str, eligible: bool) -> Value {
    json!({
        "assembly_id": id,
        "source": "owned",
        "owned": true,
        "tool_type": "tap",
        "name": format!("Tap {thread} {tap_type}"),
        "diameter_mm": d,
        "flute_length_mm": 28.0,
        "reach_mm": 40.0,
        "stickout_mm": 45.0,
        "shank_diameter_mm": if d <= 10.0 { d } else { 9.0 },
        "overall_length_mm": 100.0,
        "num_flutes": 3,
        "holder_diameter_mm": 42.0,
        "holder_length_mm": 70.0,
        "eligible_for_current_material": eligible,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "tap_specs": {
            "thread": thread,
            "pitch_mm": pitch,
            "tap_type": tap_type,
            "hand": "right",
            "tolerance": "6H",
            "flutes": 3,
            "tool_material": "HSS-E"
        }
    })
}

fn thread_mill_snapshot(
    id: &str,
    name: &str,
    d: f64,
    cutting_len: f64,
    shank: f64,
    neck_dia: Option<f64>,
    single_tooth: bool,
    pitch_mm: Option<f64>,
    pitch_range: Option<(f64, f64)>,
    owned: bool,
    eligible: bool,
) -> Value {
    let mut tm_specs = json!({
        "diameter_mm": d,
        "cutting_length_mm": cutting_len,
        "shank_diameter_mm": shank,
        "single_tooth": single_tooth,
        "profile": "metric60",
        "flutes": 3,
        "comp_mode": "wear",
        "tool_material": "carbide"
    });
    if single_tooth {
        tm_specs["teeth"] = json!(1);
    } else if let Some(p) = pitch_mm {
        tm_specs["pitch_mm"] = json!(p);
        tm_specs["teeth"] = json!((cutting_len / p).floor() as i64);
    }
    if let Some((lo, hi)) = pitch_range {
        tm_specs["pitch_min_mm"] = json!(lo);
        tm_specs["pitch_max_mm"] = json!(hi);
    }
    if let Some(nd) = neck_dia {
        tm_specs["neck_dia_mm"] = json!(nd);
    }

    let mut row = json!({
        "assembly_id": id,
        "source": if owned { "owned" } else { "catalogue" },
        "owned": owned,
        "tool_type": "thread_mill",
        "name": name,
        "diameter_mm": d,
        "flute_length_mm": cutting_len,
        "cutting_length_mm": cutting_len,
        "reach_mm": 45.0,
        "stickout_mm": 45.0,
        "shank_diameter_mm": shank,
        "overall_length_mm": 75.0,
        "num_flutes": 3,
        "holder_diameter_mm": 42.0,
        "holder_length_mm": 70.0,
        "eligible_for_current_material": eligible,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "single_tooth": single_tooth,
        "teeth": tm_specs["teeth"].clone(),
        "comp_mode": "wear",
        "tool_material": "carbide",
        "thread_mill_specs": tm_specs
    });
    if let Some(p) = pitch_mm {
        row["pitch_mm"] = json!(p);
    }
    if let Some((lo, hi)) = pitch_range {
        row["pitch_min_mm"] = json!(lo);
        row["pitch_max_mm"] = json!(hi);
    }
    if let Some(nd) = neck_dia {
        row["neck_dia_mm"] = json!(nd);
        row["neck_diameter_mm"] = json!(nd);
        row["neck_length_mm"] = json!(cutting_len + 6.0);
    }
    row
}

fn make_generator(tools: Vec<Value>, group: &str, pilot: (&str, f64, f64, f64, f64, f64)) -> MathematicalProgram {
    let plan = json!({
        "stock": { "length": 80.0, "width": 80.0, "height": 30.0, "axis": "z" },
        "operations": [],
        "finished_envelope": { "center_mm": { "x": 0.0, "y": 0.0, "z": 0.0 } }
    });
    let snapshot = json!({ "tools": tools });
    let mut gen = MathematicalProgram::__init__(
        &plan,
        json!({}),
        &snapshot,
        &[],
        &machine_record(),
        &cutting_data(group),
    )
    .expect("MathematicalProgram::__init__");
    gen.pilot_holes.insert(
        (">Z".to_string(), pilot.0.to_string()),
        (pilot.1, pilot.2, pilot.3, pilot.4, pilot.5),
    );
    gen
}

fn sample_catalogue_rows_and_store() -> (Vec<Value>, Value, Value, Value) {
    // Exact catalogue row shapes from `d2cnc-toolcat/src/data.rs:3298-3371`
    let rows = vec![
        json!({
            "id": "thread_mill:single-9.6",
            "family": "thread_mill",
            "category_key": "thread_mill",
            "active": true,
            "machines": ["vmc"],
            "material_groups": ["P", "M", "K", "N", "H"],
            "tool_material": "carbide",
            "coating": "TiAlN",
            "price_inr": 4900.0,
            "pack_qty": 1,
            "order_code": "Thread mill single tooth D9.6",
            "version": 1,
            "params": {
                "profile": "metric60",
                "single_tooth": true,
                "pitch_min_mm": 1.0,
                "pitch_max_mm": 2.0,
                "diameter_mm": 9.6,
                "cutting_length_mm": 24,
                "min_hole_mm": 12,
                "shank_diameter_mm": 10.0,
                "overall_length_mm": 75
            }
        }),
        json!({
            "id": "thread_mill:full-M12",
            "family": "thread_mill",
            "category_key": "thread_mill",
            "active": true,
            "machines": ["vmc"],
            "material_groups": ["P", "M", "K", "N"],
            "tool_material": "carbide",
            "coating": "TiAlN",
            "price_inr": 5850.0,
            "pack_qty": 1,
            "order_code": "Thread mill full profile M12",
            "version": 1,
            "params": {
                "profile": "metric60",
                "single_tooth": false,
                "pitch_mm": 1.75,
                "diameter_mm": 9.5,
                "cutting_length_mm": 24,
                "min_hole_mm": 10.25,
                "shank_diameter_mm": 10.0,
                "overall_length_mm": 75
            }
        }),
    ];

    let store = json!({
        "cutters": [],
        "holders": [{
            "id": "H-ER32",
            "name": "BT40 ER32 collet chuck",
            "taper": "BT40",
            "holder_type": "ER collet chuck",
            "size": "ER32",
            "range_min_mm": 2.0,
            "range_max_mm": 20.0,
            "gauge_length_mm": 70.0,
            "diameter_mm": 50.0,
            "quantity": 2
        }],
        "couplings": [{
            "id": "C-ER32-10",
            "category": "collet",
            "system": "ER32",
            "size_mm": 10.0,
            "quantity": 2
        }],
        "studs": [{
            "id": "PS-BT40",
            "taper": "BT40",
            "standard": "MAS-403",
            "quantity": 4
        }],
        "assemblies": []
    });

    let machines = json!({
        "profiles": [{
            "machine_id": "vmc-1",
            "machine_code": "VMC-1",
            "machine_name": "3-Axis VMC",
            "factory_id": "fac-1",
            "status": "ready",
            "signature": "sig-1",
            "values": {
                "spindle_interface": "BT40",
                "pull_stud_standard": "MAS-403",
                "max_tool_length_mm": 250.0,
                "max_tool_diameter_mm": 80.0,
                "maximum_spindle_speed_rpm": 10000.0,
                "through_spindle_coolant": false
            }
        }]
    });

    let materials = json!({
        "grades": [
            { "engine_material_key": "mild_steel_1018", "family": "steel", "properties": {} },
            { "engine_material_key": "aluminum_6061", "family": "aluminum", "properties": {} },
            { "engine_material_key": "stainless_304", "family": "stainless", "properties": {} },
            { "engine_material_key": "tool_steel_d2", "family": "hardened_steel", "properties": { "hardness_hrc": 58 } }
        ]
    });

    (rows, store, machines, materials)
}

#[test]
fn shallow_blind_m12_falls_back_to_real_crib_thread_mill_and_keeps_rigid_tap_first_when_safe() {
    let tap = owned_tap_snapshot("TAP-M12-SF", "M12", 12.0, 1.75, "spiral_flute", true);
    let tm_single = thread_mill_snapshot(
        "TM-SINGLE-9.6",
        "Thread mill single tooth D9.6",
        9.6,
        24.0,
        10.0,
        Some(7.0),
        true,
        None,
        Some((1.0, 2.0)),
        true,
        true,
    );

    // 1. Shallow blind M12x1.75: depth=12.0 in hole_depth=15.0.
    // Rigid tap requires 12.0 + 2.5*1.75 + 1.0*1.75 = 18.125 > 15.0 -> blind_tip_refusal!
    // Thread mill requires only pilot_depth >= 12.0 (zero tap-lead chamfer penalty) -> succeeds!
    let shallow_thread = json!({
        "hole_id": "H-M12-SHALLOW",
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

    let mut gen = make_generator(
        vec![tap.clone(), tm_single.clone()],
        "CN-ST",
        ("H-M12-SHALLOW", 0.0, 0.0, 10.2, 0.0, -15.0),
    );
    let native = tap_path(&mut gen, &json!(">Z"), &shallow_thread, None)
        .expect("shallow blind M12 should fall back cleanly to real-crib single-tooth thread mill");

    assert_eq!(native["operation"], json!("thread_milling"));
    assert_eq!(native["op_type"], json!("thread_milling"));
    assert_eq!(native["tool"]["tool_type"], json!("thread_mill"));
    assert_eq!(native["tool"]["catalog_id"], json!("TM-SINGLE-9.6"));
    assert_eq!(native["tool"]["teeth"], json!(1), "ClearNC requires explicit teeth: 1 for single-tooth");
    assert_eq!(native["tool"]["comp_mode"], json!("wear"));
    assert_eq!(native["tool"]["neck_dia_mm"], json!(7.0));
    assert_eq!(native["tool"]["cutting_length_mm"], json!(24.0));

    let tm_meta = &native["toolpath"]["thread_milling"];
    assert_eq!(tm_meta["spec"], json!("M12x1.75"));
    assert_eq!(tm_meta["pitch_mm"], json!(1.75));
    assert_eq!(tm_meta["side"], json!("inside"));
    assert_eq!(tm_meta["hand"], json!("right"));
    assert_eq!(tm_meta["direction"], json!("climb"));
    assert_eq!(tm_meta["teeth"], json!(1));
    assert!(tm_meta["passes"].is_null(), "passes stays null so ClearNC auto-applies material defaults");
    assert_eq!(tm_meta["spring_pass"], json!(false));
    assert_eq!(tm_meta["pilot_mm"], json!(10.2));
    assert_eq!(tm_meta["entry_mm"], json!(0.0));
    assert_eq!(tm_meta["depth_mm"], json!(12.0));

    let moves = native["toolpath"]["moves"].as_array().expect("moves array");
    let arc_moves: Vec<&Value> = moves.iter().filter(|m| m["type"] == json!("arc")).collect();
    let expected_turns = effective_helical_turns(12.0, 1.75, 1);
    assert_eq!(expected_turns, 7);
    assert_eq!(arc_moves.len(), expected_turns + 2, "lead-in + 7 full helical turns + lead-out");
    assert!(arc_moves.iter().all(|m| m["arc_direction"] == json!("ccw")), "internal RH climb must be CCW (G03)");
    // Lowest Z must never dip below entry - depth (-12.0)
    let min_z = moves
        .iter()
        .filter_map(|m| m["position"][2].as_f64())
        .fold(f64::INFINITY, f64::min);
    assert!(min_z >= -12.001, "helical path dipped below z_bot=-12.0: min_z={min_z}");

    // 2. Deep blind M12x1.75: depth=12.0 in hole_depth=22.0 (12 + 4.375 + 1.75 = 18.125 <= 22.0).
    // Rigid tapping MUST remain first priority!
    let deep_thread = json!({
        "hole_id": "H-M12-DEEP",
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
        "hole_depth": 22.0,
        "depth": 12.0
    });
    let mut gen_deep = make_generator(
        vec![tap, tm_single],
        "CN-ST",
        ("H-M12-DEEP", 0.0, 0.0, 10.2, 0.0, -22.0),
    );
    let deep_native = tap_path(&mut gen_deep, &json!(">Z"), &deep_thread, None)
        .expect("deep blind M12 should still rigid-tap first");
    assert_eq!(deep_native["operation"], json!("tapping"));
    assert_eq!(deep_native["tool"]["tool_type"], json!("tap"));
    assert_eq!(deep_native["tool"]["catalog_id"], json!("TAP-M12-SF"));

    // 3. Multi-form full-profile M12x1.75 thread mill emits teeth > 1 and only 1 full turn!
    let tm_multi = thread_mill_snapshot(
        "TM-FULL-M12",
        "Thread mill full profile M12",
        9.5,
        24.0,
        10.0,
        None,
        false,
        Some(1.75),
        None,
        true,
        true,
    );
    let mut gen_multi = make_generator(
        vec![tm_multi],
        "CN-AL",
        ("H-M12-SHALLOW", 0.0, 0.0, 10.2, 0.0, -15.0),
    );
    let multi_native = tap_path(&mut gen_multi, &json!(">Z"), &shallow_thread, None)
        .expect("multi-form M12 thread mill should succeed");
    assert_eq!(multi_native["tool"]["teeth"], json!(13));
    assert_eq!(multi_native["toolpath"]["thread_milling"]["teeth"], json!(13));
    let multi_arcs: Vec<&Value> = multi_native["toolpath"]["moves"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|m| m["type"] == json!("arc"))
        .collect();
    assert_eq!(multi_arcs.len(), 3, "multi-form full-profile uses lead-in + 1 full turn + lead-out");
}

#[test]
fn fine_pitch_hard_material_and_left_hand_threads_succeed_with_real_crib_thread_mill() {
    let tm_single_96 = thread_mill_snapshot(
        "TM-SINGLE-9.6",
        "Thread mill single tooth D9.6",
        9.6,
        24.0,
        10.0,
        Some(7.0),
        true,
        None,
        Some((1.0, 2.0)),
        true,
        true,
    );
    let tm_single_58 = thread_mill_snapshot(
        "TM-SINGLE-5.8",
        "Thread mill single tooth D5.8",
        5.8,
        15.0,
        6.0,
        Some(4.2),
        true,
        None,
        Some((0.75, 1.5)),
        true,
        true,
    );

    // 1. Fine-pitch M12x1.25 (missing tap in crib; single-tooth D9.6 covers pitch 1.0..=2.0).
    let fine_thread = json!({
        "hole_id": "H-FINE",
        "size": "M12x1.25",
        "thread_pitch": 1.25,
        "hand": "right",
        "starts": 1,
        "through": false,
        "confirmed": true,
        "cx": 10.0,
        "cy": -5.0,
        "drill_mm": 10.8,
        "entry_plane_mm": 0.0,
        "hole_depth": 12.0,
        "depth": 10.0
    });
    let mut gen_fine = make_generator(
        vec![tm_single_96.clone()],
        "CN-ST",
        ("H-FINE", 10.0, -5.0, 10.8, 0.0, -12.0),
    );
    let fine_native = tap_path(&mut gen_fine, &json!(">Z"), &fine_thread, None)
        .expect("fine-pitch M12x1.25 should thread-mill with single-tooth D9.6");
    assert_eq!(fine_native["operation"], json!("thread_milling"));
    assert_eq!(fine_native["toolpath"]["thread_milling"]["spec"], json!("M12x1.25"));
    assert_eq!(fine_native["toolpath"]["thread_milling"]["teeth"], json!(1));

    // 2. Hard material CN-HD (ISO "H"): tap is NOT eligible, single-tooth carbide thread mill IS eligible.
    let tap_ineligible = owned_tap_snapshot("TAP-M12-SF", "M12", 12.0, 1.75, "spiral_flute", false);
    let hard_thread = json!({
        "hole_id": "H-HARD",
        "size": "M12",
        "thread_pitch": 1.75,
        "hand": "right",
        "starts": 1,
        "through": true,
        "confirmed": true,
        "cx": 0.0,
        "cy": 0.0,
        "drill_mm": 10.2,
        "entry_plane_mm": 0.0,
        "hole_depth": 14.0,
        "depth": 14.0
    });
    let mut gen_hard = make_generator(
        vec![tap_ineligible, tm_single_96.clone()],
        "CN-HD",
        ("H-HARD", 0.0, 0.0, 10.2, 0.0, -14.0),
    );
    let hard_native = tap_path(&mut gen_hard, &json!(">Z"), &hard_thread, None)
        .expect("CN-HD hardened steel should fall back to H-rated single-tooth carbide thread mill");
    assert_eq!(hard_native["operation"], json!("thread_milling"));
    assert_eq!(hard_native["tool"]["catalog_id"], json!("TM-SINGLE-9.6"));
    // CN-HD uses 3 radial passes in native move generation while leaving `passes: null` for ClearNC auto-selection.
    assert!(hard_native["toolpath"]["thread_milling"]["passes"].is_null());
    let hard_arcs = hard_native["toolpath"]["moves"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|m| m["type"] == json!("arc"))
        .count();
    let turns = effective_helical_turns(14.0, 1.75, 1);
    assert_eq!(hard_arcs, 3 * (turns + 2), "CN-HD generates 3 radial passes of helical arcs");

    // 3. Left-hand M10x1.5 thread: rigid tapping rejects LH, falls back to real-crib single-tooth D5.8.
    let lh_thread = json!({
        "hole_id": "H-LH",
        "size": "M10",
        "thread_pitch": 1.5,
        "hand": "left",
        "starts": 1,
        "through": false,
        "confirmed": true,
        "cx": 5.0,
        "cy": 5.0,
        "drill_mm": 8.5,
        "entry_plane_mm": 0.0,
        "hole_depth": 12.0,
        "depth": 10.0
    });
    let tap_m10 = owned_tap_snapshot("TAP-M10-SF", "M10", 10.0, 1.5, "spiral_flute", true);
    let mut gen_lh = make_generator(
        vec![tap_m10, tm_single_58],
        "CN-AL",
        ("H-LH", 5.0, 5.0, 8.5, 0.0, -12.0),
    );
    let lh_native = tap_path(&mut gen_lh, &json!(">Z"), &lh_thread, None)
        .expect("left-hand M10x1.5 should fall back to real-crib thread mill");
    assert_eq!(lh_native["operation"], json!("thread_milling"));
    assert_eq!(lh_native["toolpath"]["thread_milling"]["hand"], json!("left"));
    assert_eq!(lh_native["toolpath"]["thread_milling"]["spec"], json!("M10x1.5"));
    // Internal LH climb under M03 is CCW top-down (Z decreases during the helix).
    let lh_arcs: Vec<&Value> = lh_native["toolpath"]["moves"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|m| m["type"] == json!("arc"))
        .collect();
    assert!(lh_arcs.len() >= 3);
    let z_first = lh_arcs.first().unwrap()["position"][2].as_f64().unwrap();
    let z_last = lh_arcs.last().unwrap()["position"][2].as_f64().unwrap();
    assert!(z_last < z_first, "internal LH climb must helix top-down: z_first={z_first}, z_last={z_last}");
}

#[test]
fn empty_or_incompatible_crib_refuses_cleanly_with_zero_fabricated_tools() {
    let m12_thread = json!({
        "hole_id": "H-M12",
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
        "hole_depth": 14.0,
        "depth": 12.0
    });

    // 1. Completely empty crib -> must refuse cleanly!
    let (chosen, reason) = tap_cutter(&json!([m12_thread.clone()]), Some(&[]), Some("mild_steel_1018")).unwrap();
    assert!(chosen.is_none(), "empty crib must never fabricate a tool");
    assert!(reason.is_some());

    let mut gen_empty = make_generator(vec![], "CN-ST", ("H-M12", 0.0, 0.0, 10.2, 0.0, -14.0));
    assert!(tap_path(&mut gen_empty, &json!(">Z"), &m12_thread, None).is_err());

    // 2. Oversized thread mill (D12.6 >= minor 10.106 - 0.05) -> must refuse!
    let too_big = thread_mill_snapshot(
        "TM-SINGLE-12.6",
        "Thread mill single tooth D12.6",
        12.6,
        32.0,
        12.0,
        None,
        true,
        None,
        Some((1.5, 3.0)),
        true,
        true,
    );
    // Also test borderline diameter violating `dia < minor - 0.05` (minor = 10.1056, limit = 10.0556; D10.08 fails!)
    let borderline = thread_mill_snapshot(
        "TM-BORDERLINE-10.08",
        "Borderline D10.08",
        10.08,
        24.0,
        10.0,
        None,
        true,
        None,
        Some((1.0, 2.0)),
        true,
        true,
    );
    // Wrong-pitch multi-form (M10x1.5 pitch != 1.75) -> must refuse!
    let wrong_pitch = thread_mill_snapshot(
        "TM-FULL-M10",
        "Thread mill full profile M10",
        8.0,
        20.0,
        8.0,
        None,
        false,
        Some(1.5),
        None,
        true,
        true,
    );

    assert!(thread_mill_refusal(&too_big, &m12_thread, Some("P")).unwrap().is_some());
    assert!(thread_mill_refusal(&borderline, &m12_thread, Some("P")).unwrap().is_some());
    assert!(thread_mill_refusal(&wrong_pitch, &m12_thread, Some("P")).unwrap().is_some());

    let mut gen_bad = make_generator(
        vec![too_big, borderline, wrong_pitch],
        "CN-ST",
        ("H-M12", 0.0, 0.0, 10.2, 0.0, -14.0),
    );
    assert!(
        tap_path(&mut gen_bad, &json!(">Z"), &m12_thread, None).is_err(),
        "incompatible thread mills must refuse cleanly without fabricating a tool"
    );
}

#[test]
fn catalogue_options_and_release_scope_enforced_strictly() {
    let (rows, store, machines, materials) = sample_catalogue_rows_and_store();

    // 1. Quoting scope (`include_catalogue == true`): `catalogue_options` qualifies real thread mills
    let opts = catalogue_options(&rows, &store, &machines, &materials).expect("catalogue_options");
    assert_eq!(opts.len(), 2, "both single-tooth D9.6 and full-profile M12 catalogue rows qualify");

    let single = opts.iter().find(|o| o["id"] == json!("thread_mill:single-9.6")).expect("single-tooth option");
    assert_eq!(single["category"], json!("thread_mill"));
    assert_eq!(single["owned"], json!(false));
    assert_eq!(single["source"], json!("catalogue"));
    assert_eq!(single["teeth"], json!(1), "catalogue single-tooth must set explicit teeth: 1");
    assert_eq!(single["comp_mode"], json!("wear"));
    assert_eq!(single["snapshot"]["tool_type"], json!("thread_mill"));
    assert_eq!(single["snapshot"]["teeth"], json!(1));

    let full = opts.iter().find(|o| o["id"] == json!("thread_mill:full-M12")).expect("full-profile option");
    assert_eq!(full["category"], json!("thread_mill"));
    assert_eq!(full["teeth"], json!(13));
    assert_eq!(full["pitch_mm"], json!(1.75));
    assert_eq!(full["snapshot"]["tool_type"], json!("thread_mill"));
    assert_eq!(full["snapshot"]["teeth"], json!(13));

    // Verify SOLID_CATEGORIES, ASSEMBLY_HOLE_CATEGORIES, JOB_BUILD_KINDS, and `_tool` preserve thread_mill.
    assert!(SOLID_CATEGORIES.contains(&"thread_mill"));
    assert!(ASSEMBLY_HOLE_CATEGORIES.iter().any(|&(k, c)| k == "thread_mill" && c == "thread_mill"));
    assert!(JOB_BUILD_KINDS.contains(&"thread_mill"));
    let owned_list = OwnedCutters::__init__(opts.clone(), None, None);
    let kept = solid_cutters(Some(&owned_list)).unwrap();
    assert_eq!(kept.items.len(), 2);
    let preserved = _tool(single);
    assert_eq!(preserved["teeth"], json!(1));
    assert_eq!(preserved["comp_mode"], json!("wear"));
    assert_eq!(preserved["pitch_min_mm"], json!(1.0));
    assert_eq!(preserved["pitch_max_mm"], json!(2.0));

    // 2. Quoting scope (`tap_cutter` with catalogue options included) selects real catalogue thread mill
    // for shallow blind M12x1.75 and for hardened steel (ISO "H" -> picks single-tooth only!).
    let shallow_m12 = json!({
        "hole_id": "H1",
        "size": "M12",
        "thread_pitch": 1.75,
        "hand": "right",
        "starts": 1,
        "through": false,
        "drill_mm": 10.2,
        "hole_depth": 14.0,
        "depth": 12.0
    });
    let (chosen_quote, reason_quote) = tap_cutter(&json!([shallow_m12.clone()]), Some(&opts), Some("mild_steel_1018")).unwrap();
    assert!(reason_quote.is_none());
    let chosen_quote = chosen_quote.expect("quoting scope should pick a real catalogue thread mill");
    assert_eq!(chosen_quote["category"], json!("thread_mill"));
    assert_eq!(chosen_quote["source"], json!("catalogue"));

    // For hardened tool_steel_d2 (ISO "H"), full-profile (P/M/K/N only) is rejected and single-tooth (P/M/K/N/H) is chosen!
    let h_opts: Vec<Value> = opts
        .iter()
        .filter(|o| o["material_groups"].as_array().unwrap().iter().any(|g| g == &json!("H")))
        .cloned()
        .collect();
    let (chosen_h, _) = thread_mill_cutter(&json!([shallow_m12.clone()]), Some(&h_opts), Some("tool_steel_d2")).unwrap();
    assert_eq!(chosen_h.expect("single-tooth rated H")["id"], json!("thread_mill:single-9.6"));

    // 3. Owned shop crib strictly beats procurable catalogue tool!
    let mut owned_tm = single.clone();
    owned_tm["id"] = json!("SHOP-TM-9.6");
    owned_tm["assembly_id"] = json!("ASM-SHOP-TM-9.6");
    owned_tm["owned"] = json!(true);
    owned_tm["source"] = json!("owned");
    let mut mixed = opts.clone();
    mixed.push(owned_tm.clone());
    let (chosen_mixed, _) = tap_cutter(&json!([shallow_m12.clone()]), Some(&mixed), Some("mild_steel_1018")).unwrap();
    assert_eq!(
        chosen_mixed.expect("owned thread mill must win over catalogue")["id"],
        json!("SHOP-TM-9.6")
    );

    // 4. Release scope (`include_catalogue == false`): unowned catalogue thread mills are excluded!
    let release_cutters: Vec<Value> = opts.iter().filter(|c| c["owned"] == json!(true)).cloned().collect();
    assert!(release_cutters.is_empty());
    let (release_choice, release_reason) =
        tap_cutter(&json!([shallow_m12.clone()]), Some(&release_cutters), Some("mild_steel_1018")).unwrap();
    assert!(release_choice.is_none(), "release scope must ignore unowned catalogue thread mills");
    assert!(release_reason.is_some());

    // Release scope in `tap_path`: records filtered to `owned == true` only (matching `ProgramInputs(include_catalogue=False)`).
    let release_snapshots: Vec<Value> = opts
        .iter()
        .filter(|o| o["owned"] == json!(true))
        .map(|o| o["snapshot"].clone())
        .collect();
    let mut gen_release = make_generator(
        release_snapshots,
        "CN-ST",
        ("H1", 0.0, 0.0, 10.2, 0.0, -14.0),
    );
    assert!(
        tap_path(&mut gen_release, &json!(">Z"), &shallow_m12, None).is_err(),
        "release scope without owned thread mill must refuse cleanly"
    );

    // 5. `milling_job_tooling::plan_job_tools` builds an owned store `thread_mill` assembly cleanly.
    let mut owned_store = store.clone();
    owned_store["cutters"] = json!([{
        "id": "CUT-TM-1",
        "category": "thread_mill",
        "name": "Shop single-tooth thread mill D9.6",
        "diameter_mm": 9.6,
        "cutting_length_mm": 24.0,
        "shank_diameter_mm": 10.0,
        "neck_dia_mm": 7.0,
        "overall_length_mm": 75.0,
        "single_tooth": true,
        "pitch_min_mm": 1.0,
        "pitch_max_mm": 2.0,
        "tool_material": "carbide"
    }]);
    assert_eq!(cutter_kind(&owned_store["cutters"][0]).as_deref(), Some("thread_mill"));
    let built = plan_job_tools(&owned_store, &["CUT-TM-1".to_string()], Some("BT40"), None)
        .expect("plan_job_tools for owned thread_mill");
    assert!(built["conditions"].as_array().unwrap().is_empty(), "conditions: {:?}", built["conditions"]);
    let built_tool = &built["tools"][0];
    assert_eq!(built_tool["tool_type"], json!("thread_mill"));
    assert_eq!(built_tool["teeth"], json!(1));
    assert_eq!(built_tool["cutting_length_mm"], json!(24.0));
    assert_eq!(built_tool["neck_dia_mm"], json!(7.0));
    assert_eq!(built_tool["comp_mode"], json!("wear"));

    // Verify `made_thread` with a thread_mill does NOT apply tap-lead depth shortening!
    let blind_unshortened = json!({
        "size": "M12",
        "thread_pitch": 1.75,
        "through": false,
        "hole_depth": 12.0
    });
    let tm_made = made_thread(&blind_unshortened, Some(&owned_tm)).unwrap();
    assert_eq!(tm_made["depth"], json!(12.0), "thread mill must have zero tap-lead depth penalty");
}

/// Build a simple 3D triangulated box mesh (`[-20, 20] x [-20, 20] x [-20, 0]`) with a coaxial
/// cylindrical blind pilot hole of `pilot_d` and `hole_depth` centered at `(0, 0)` from `z=0` to `z=-hole_depth`.
fn blind_hole_part_mesh(pilot_d: f64, hole_depth: f64) -> (Vec<[f64; 3]>, Vec<[usize; 3]>, Vec<Value>) {
    let r = pilot_d / 2.0;
    let n_seg = 48usize;
    let mut verts: Vec<[f64; 3]> = Vec::new();
    let mut tris: Vec<[usize; 3]> = Vec::new();
    let mut faces: Vec<Value> = Vec::new();

    // Face 0: coaxial pilot hole cylinder wall from z=-hole_depth to z=0.
    let cyl_start = tris.len();
    for i in 0..n_seg {
        let a = 2.0 * std::f64::consts::PI * (i as f64) / (n_seg as f64);
        verts.push([r * a.cos(), r * a.sin(), 0.0]);
        verts.push([r * a.cos(), r * a.sin(), -hole_depth]);
    }
    for i in 0..n_seg {
        let j = (i + 1) % n_seg;
        let top_i = 2 * i;
        let bot_i = 2 * i + 1;
        let top_j = 2 * j;
        let bot_j = 2 * j + 1;
        tris.push([top_i, bot_i, bot_j]);
        tris.push([top_i, bot_j, top_j]);
    }
    let cyl_end = tris.len();
    faces.push(json!({
        "start": cyl_start,
        "end": cyl_end,
        "area": std::f64::consts::PI * pilot_d * hole_depth,
        "centre": [0.0, 0.0, -hole_depth / 2.0],
        "cylinder": [[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], r]
    }));

    // Face 1: blind hole floor disk at z = -hole_depth (horizontal plane, NOT exempted below -hole_depth!).
    let floor_start = tris.len();
    let floor_center = verts.len();
    verts.push([0.0, 0.0, -hole_depth]);
    for i in 0..n_seg {
        let j = (i + 1) % n_seg;
        tris.push([floor_center, 2 * i + 1, 2 * j + 1]);
    }
    let floor_end = tris.len();
    faces.push(json!({
        "start": floor_start,
        "end": floor_end,
        "area": std::f64::consts::PI * r * r,
        "centre": [0.0, 0.0, -hole_depth]
    }));

    // Face 2: top face annulus at z = 0 from r to R_outer = 20.
    let top_start = tris.len();
    let outer_base = verts.len();
    for i in 0..n_seg {
        let a = 2.0 * std::f64::consts::PI * (i as f64) / (n_seg as f64);
        verts.push([20.0 * a.cos(), 20.0 * a.sin(), 0.0]);
    }
    for i in 0..n_seg {
        let j = (i + 1) % n_seg;
        tris.push([2 * i, outer_base + i, outer_base + j]);
        tris.push([2 * i, outer_base + j, 2 * j]);
    }
    let top_end = tris.len();
    faces.push(json!({
        "start": top_start,
        "end": top_end,
        "area": std::f64::consts::PI * (400.0 - r * r),
        "centre": [10.0, 0.0, 0.0]
    }));

    (verts, tris, faces)
}

#[test]
fn milling_time_program_check_and_nc_post_pass_cleanly_on_thread_milling() {
    let tm = thread_mill_snapshot(
        "TM-SINGLE-9.6",
        "Thread mill single tooth D9.6",
        9.6,
        24.0,
        10.0,
        Some(7.0),
        true,
        None,
        Some((1.0, 2.0)),
        true,
        true,
    );
    let tm_cutter = json!({
        "id": "TM-SINGLE-9.6",
        "assembly_id": "TM-SINGLE-9.6",
        "category": "thread_mill",
        "name": "Thread mill single tooth D9.6",
        "diameter_mm": 9.6,
        "cutting_length_mm": 24.0,
        "flute_mm": 24.0,
        "reach_mm": 45.0,
        "shank_diameter_mm": 10.0,
        "neck_dia_mm": 7.0,
        "flutes": 3,
        "single_tooth": true,
        "teeth": 1,
        "pitch_min_mm": 1.0,
        "pitch_max_mm": 2.0,
        "comp_mode": "wear",
        "source": "owned",
        "owned": true,
        "tool_material": "carbide"
    });

    // 1. `milling_time`: both `formula_program_for_fast_quote` (on `threading` with `thread_mill`)
    // and `formula_program` (on `thread_milling`) produce complete positive timing!
    let thread_entry = json!({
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
        "hole_depth": 13.0,
        "depth": 12.0
    });
    let plan_threading = json!({
        "stock": { "length": 40.0, "width": 40.0, "height": 20.0 },
        "operations": [{
            "id": "op30_threading",
            "label": "Thread M12x1.75 blind",
            "operation_type": "threading",
            "status": "ready",
            "params": {
                "face_selector": ">Z",
                "setup_rank": 1,
                "tool": tm_cutter.clone(),
                "threads": [thread_entry.clone()]
            }
        }]
    });
    let cutters = OwnedCutters::__init__(vec![tm_cutter.clone()], None, None);
    let rates = json!({ "rate_per_hour": 1200.0, "labor_rate_per_hour": 300.0 });
    let fq = formula_program_for_fast_quote(
        &plan_threading,
        &json!({}),
        Some(&cutters),
        Some(&cutting_data("CN-ST")),
        &rates,
        Some(&machine_record()),
        None,
        None,
        Some("CN-ST"),
        Some("P"),
        1,
        None,
    )
    .expect("formula_program_for_fast_quote");
    assert_eq!(fq["status"], json!("complete"));
    assert!(fq["cutting_seconds"].as_f64().unwrap() > 1.0);
    assert_eq!(fq["operations"][0]["tool"]["tool_type"], json!("thread_mill"));

    let mut plan_tm = plan_threading.clone();
    plan_tm["operations"][0]["operation_type"] = json!("thread_milling");
    let fp = formula_program(
        &plan_tm,
        &json!({}),
        Some(&cutters),
        Some(&cutting_data("CN-ST")),
        &rates,
        Some(&machine_record()),
        None,
        None,
        Some("CN-ST"),
        Some("P"),
        1,
        None,
    )
    .expect("formula_program on thread_milling");
    assert_eq!(fp["status"], json!("complete"));
    assert!(fp["cutting_seconds"].as_f64().unwrap() > 1.0);
    assert_eq!(fp["operations"][0]["tool"]["tool_type"], json!("thread_mill"));

    // Verify `thread_mill_seconds` directly gives sensible RPM and centerline-scaled feed.
    let timing = thread_mill_seconds(12.0, 1.75, 12.0, 9.6, 3, 1, 100.0, 0.03, 1, false, Some(10000.0), Some(8000.0))
        .expect("thread_mill_seconds");
    assert!(timing["rpm"].as_i64().unwrap() > 2500);
    assert!(timing["feed_mm_min"].as_f64().unwrap() < timing["periph_feed_mm_min"].as_f64().unwrap());
    assert!(timing["seconds"].as_f64().unwrap() > 1.0);

    // 2. `milling_program_check::tool_profile` handles `"thread_mill"` cleanly.
    let tool_spec = json!({
        "catalog_id": "TM-SINGLE-9.6",
        "tool_type": "thread_mill",
        "diameter_mm": 9.6,
        "flute_length_mm": 24.0,
        "stickout_mm": 45.0
    });
    let (pieces, _) = tool_profile(&tool_spec, Some(&tm), None).expect("tool_profile for thread_mill");
    assert!(pieces.iter().any(|p| p.4 == "cutter"), "cutter piece present");
    assert!(pieces.iter().any(|p| p.4 == "neck"), "relieved neck piece preserved from tool_stack");
    assert!(pieces.iter().any(|p| p.4 == "shank"), "shank piece present");
    assert!(pieces.iter().any(|p| p.4 == "holder"), "holder piece present");

    // 3. Full `milling_program_check::check_program` on a real 3D blind-hole mesh!
    let mut gen = make_generator(vec![tm.clone()], "CN-ST", ("H1", 0.0, 0.0, 10.2, 0.0, -13.0));
    let native = thread_mill_path(&mut gen, &json!(">Z"), &thread_entry, None).expect("thread_mill_path");

    // Convert `native` to the program toolpath record shape expected by `check_program` and `post_setup`.
    let tp_record = json!({
        "operation": native["operation"].clone(),
        "face_selector": ">Z",
        "tool_axis": [0, 0, 1],
        "tool": native["tool"].clone(),
        "spindle_rpm": native["toolpath"]["spindle_rpm"].clone(),
        "feed_mm_min": native["toolpath"]["feed_mm_min"].clone(),
        "coolant": true,
        "thread_milling": native["toolpath"]["thread_milling"].clone(),
        "moves": native["toolpath"]["moves"].clone()
    });
    let setups = vec![json!({
        "axis": [0, 0, 1],
        "toolpaths": [tp_record.clone()]
    })];
    let mesh = blind_hole_part_mesh(10.2, 13.0);
    let mut records = IndexMap::new();
    records.insert("TM-SINGLE-9.6".to_string(), tm.clone());
    let mut check_args = CheckArgs::new(&records, None);
    check_args.mesh = Some(&mesh);
    let check_res = check_program(&CqShape::default(), &setups, check_args)
        .expect("check_program on thread_milling");
    assert_eq!(check_res["stock_vs_step"]["result"], json!("pass"), "check_res = {check_res}");
    assert_eq!(check_res["collisions"]["result"], json!("pass"), "check_res = {check_res}");
    assert!(check_res["stock_vs_step"].get("gouges").is_none(), "unexpected gouges = {check_res}");
    assert!(check_res["collisions"].get("hits").is_none(), "unexpected hits = {check_res}");
    assert!(check_res["stock_vs_step"].get("unsupported").is_none(), "unexpected unsupported = {check_res}");

    // 4. Safety check: a thread mill crashing 1.0mm BELOW the blind hole floor MUST still be caught as a gouge!
    let mut bad_tp = tp_record.clone();
    if let Some(moves) = bad_tp["moves"].as_array_mut() {
        for m in moves.iter_mut() {
            if m["type"] == json!("plunge") {
                m["position"][2] = json!(-14.0); // 1.0 mm below the -13.0 blind hole floor!
            }
        }
    }
    let bad_setups = vec![json!({
        "axis": [0, 0, 1],
        "toolpaths": [bad_tp]
    })];
    let mut bad_args = CheckArgs::new(&records, None);
    bad_args.mesh = Some(&mesh);
    let bad_check = check_program(&CqShape::default(), &bad_setups, bad_args)
        .expect("check_program on floor crash");
    assert_eq!(
        bad_check["stock_vs_step"]["result"],
        json!("fail"),
        "floor crash must fail check_program: {bad_check}"
    );
    assert!(
        bad_check["stock_vs_step"]["gouges"].as_i64().unwrap_or(0) >= 1,
        "floor crash must report at least 1 gouge: {bad_check}"
    );
    assert!(
        (bad_check["stock_vs_step"]["worst"]["depth_mm"].as_f64().unwrap_or(0.0) - 1.0).abs() < 0.05,
        "floor crash depth should be ~1.0 mm: {bad_check}"
    );

    // 5. Legacy `milling_nc_post::post_setup` + `replay` passes cleanly on helical thread-milling moves!
    let nc_setup = NcSetup {
        axis: [0, 0, 1],
        rank: 1,
        first: 0,
        toolpaths: vec![tp_record],
    };
    let posted = post_setup(
        &nc_setup,
        &PostArgs {
            dialect: "fanuc".to_string(),
            work_offset: Some("G54".to_string()),
            frame_box: json!({ "x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": -20.0, "z_max": 0.0 }),
            mounts: json!({
                "TM-SINGLE-9.6": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1, "pocket": 1 }
            }),
            min_clearance: Some(5.0),
            ..Default::default()
        },
    )
    .expect("post_setup on helical thread_milling");
    let nc_text = posted["text"].as_str().expect("NC text");
    assert!(nc_text.contains("G03 "), "NC must emit helical G03 blocks:\n{nc_text}");
    let replayed = replay(nc_text).expect("replay on helical thread_milling");
    assert!(
        replayed["problems"].as_array().map_or(true, |p| p.is_empty()),
        "replay reported problems: {replayed}"
    );
}
