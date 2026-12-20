//! Regression tests for MachinePlan-10K milling CAM fixes:
//! - Priority #2: Relieved-neck / long-reach end-mill reach honored in `cutter_record` & `_reach_status`,
//!   and automatic circular-milling fallback (single-sided and two-sided through-holes) for non-crib
//!   fractional hole diameters.
//! - Priority #4: Cavity-aware Stage-2 strap-clamp placement (`CNC-M23` prevention: `>= 60%` solid
//!   bearing area and part-bite center off machined cavities).
//! - Priority #5B: Twist drill total-depth check including tip cone + face allowance `<= flute_len`
//!   (`CNC-M05` prevention), with clean two-sided split or circular-milling fallback.

use d2cnc_milling_cam::machine_reach::milling_machine_row;
use d2cnc_milling_cam::machining_plan::MachiningGeometryPlanBuilder;
use d2cnc_milling_cam::milling_end_mill_rule::wall_reach;
use d2cnc_milling_cam::milling_hole_methods::{
    _reach_status, cheaper_hole_method, cutter_record, floor_cone_mm, hole_method, OwnedCutters,
    Reach, INTERPOLATION, MISSING,
};
use d2cnc_milling_cam::milling_placement::{
    clamp_cavity_bearing, holding_kit, place_setup, placement_values, table_layout,
    STAGE2_MIN_SOLID_BEARING_FRAC,
};
use serde_json::{json, Value};
use std::sync::Once;

fn init_stock_engine() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        d2cnc_milling_cam::cnc_stock::set_planning_engine(Some(std::sync::Arc::new(|_, _, _| {
            Ok(None)
        })));
    });
}

fn default_shop_crib() -> OwnedCutters {
    OwnedCutters::__init__(
        vec![
            json!({
                "id": "em-16", "assembly_id": "EM-16", "category": "end_mill",
                "name": "16mm Flat End Mill", "diameter_mm": 16.0, "flute_mm": 40.0,
                "reach_mm": 65.0, "neck_diameter_mm": 15.2, "neck_length_mm": 65.0,
                "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "em-12", "assembly_id": "EM-12", "category": "end_mill",
                "name": "12mm Flat End Mill", "diameter_mm": 12.0, "flute_mm": 32.0,
                "reach_mm": 55.0, "neck_diameter_mm": 11.4, "neck_length_mm": 55.0,
                "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "em-10", "assembly_id": "EM-10", "category": "end_mill",
                "name": "10mm Flat End Mill", "diameter_mm": 10.0, "flute_mm": 28.0,
                "reach_mm": 50.0, "neck_diameter_mm": 9.4, "neck_length_mm": 50.0,
                "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "em-8", "assembly_id": "EM-8", "category": "end_mill",
                "name": "8mm Flat End Mill", "diameter_mm": 8.0, "flute_mm": 24.0,
                "reach_mm": 45.0, "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "em-6", "assembly_id": "EM-6", "category": "end_mill",
                "name": "6mm Flat End Mill", "diameter_mm": 6.0, "flute_mm": 20.0,
                "reach_mm": 40.0, "flutes": 3, "source": "owned", "owned": true
            }),
            json!({
                "id": "dr-8", "assembly_id": "DR-8", "category": "drill_bit",
                "name": "8.0mm Carbide Drill", "diameter_mm": 8.0, "flute_mm": 60.0,
                "reach_mm": 75.0, "max_depth_mm": 60.0, "flutes": 2,
                "source": "owned", "owned": true
            }),
            json!({
                "id": "dr-10", "assembly_id": "DR-10", "category": "drill_bit",
                "name": "10.0mm Carbide Drill", "diameter_mm": 10.0, "flute_mm": 70.0,
                "reach_mm": 85.0, "max_depth_mm": 70.0, "flutes": 2,
                "source": "owned", "owned": true
            }),
        ],
        None,
        None,
    )
}

fn synthetic_block_with_z_hole(
    name: &str,
    height_mm: f64,
    hole_dia: f64,
    hole_z_min: f64,
    hole_z_max: f64,
    through: bool,
) -> Value {
    let r = hole_dia / 2.0;
    let depth = (hole_z_max - hole_z_min).abs();
    let mut faces = vec![
        json!({
            "id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": height_mm,
            "area": 10000.0,
            "bbox": {"x_min": -50.0, "x_max": 50.0, "y_min": -50.0, "y_max": 50.0, "z_min": height_mm, "z_max": height_mm}
        }),
        json!({
            "id": "F2", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 0.0,
            "area": 10000.0,
            "bbox": {"x_min": -50.0, "x_max": 50.0, "y_min": -50.0, "y_max": 50.0, "z_min": 0.0, "z_max": 0.0}
        }),
        json!({
            "id": "F3", "type": "cylinder", "axis": "z", "axis_name": "z",
            "material_side": "internal", "is_internal_cylinder": true,
            "diameter": hole_dia, "depth": depth, "angular_span_deg": 360.0,
            "center": {"x": 0.0, "y": 0.0, "z": 0.5 * (hole_z_min + hole_z_max)},
            "analytic_geometry": {
                "radius_mm": r,
                "axis_origin_mm": [0.0, 0.0, hole_z_min],
                "axial_range_mm": [hole_z_min, hole_z_max]
            },
            "bbox": {"x_min": -r, "x_max": r, "y_min": -r, "y_max": r, "z_min": hole_z_min, "z_max": hole_z_max}
        }),
    ];
    if !through {
        faces.push(json!({
            "id": "F4", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": hole_z_min,
            "area": std::f64::consts::PI * r * r,
            "bbox": {"x_min": -r, "x_max": r, "y_min": -r, "y_max": r, "z_min": hole_z_min, "z_max": hole_z_min}
        }));
    }
    let holes = vec![json!({
        "id": "F3",
        "face_id": "F3",
        "source_face_ids": ["F3"],
        "diameter": hole_dia,
        "depth": depth,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 0.0, "y": 0.0, "z": 0.5 * (hole_z_min + hole_z_max)},
        "through": through,
        "blind": !through
    })];
    let bbox = json!({
        "x_min": -50.0, "x_max": 50.0,
        "y_min": -50.0, "y_max": 50.0,
        "z_min": 0.0, "z_max": height_mm
    });
    let analysis = json!({
        "bounding_box": bbox,
        "faces": faces,
        "holes": holes,
        "machining_features": {
            "faces": faces,
            "holes": holes,
            "pockets": [],
            "slots": [],
            "profiles": [],
            "countersinks": [],
            "counterbores": [],
            "planar_steps": [],
            "planar_levels": [],
            "cylindrical_grooves": []
        }
    });
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    let sha = json!("test-sha256");
    let rec = part_record(&json!({}), &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let base = json!({"step_sha256": sha, "bounding_box": analysis["bounding_box"]});
    let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
    json!({
        "id": name,
        "material": "steel",
        "material_family": "steel",
        "material_grade": "EN8",
        "process_type": "cnc_milling",
        "selected_configuration": {"material_family": "steel", "material_grade": "EN8", "process": "cnc_milling"},
        "bounding_box": analysis["bounding_box"],
        "geometry_data": geometry_data
    })
}

#[test]
fn priority2_cutter_record_and_reach_status_honor_relieved_neck_reach_without_stickout() {
    // 1. `cutter_record` must preserve explicit `reach_mm` and `neck_diameter_mm` even when
    //    `stickout_mm` / `projection_mm` is absent.
    let specs = json!({
        "diameter_mm": 12.0,
        "end_type": "flat",
        "flute_length_mm": 32.0,
        "reach_mm": 55.0,
        "neck_diameter_mm": 11.4,
        "flutes": 3
    });
    let rec = cutter_record("em-12", "end_mill", Some("12mm Relieved End Mill"), &specs, None)
        .expect("cutter_record must accept flat relieved-neck end mill");
    assert_eq!(rec["flute_mm"], json!(32.0));
    assert_eq!(rec["reach_mm"], json!(55.0));
    assert_eq!(rec["neck_diameter_mm"], json!(11.4));

    // `wall_reach` must also honor `neck_diameter_mm < dia` even without explicit `neck_length_mm`.
    assert!(
        (wall_reach(&rec) - 55.0).abs() < 1e-6,
        "relieved-neck wall_reach should reach 55mm, got {}",
        wall_reach(&rec)
    );

    // 2. `_reach_status` must return "ok" for a 48mm deep hole (flute=32 < 48 <= reach=55).
    assert_eq!(
        _reach_status(&rec, Some(48.0), Reach::Num(Some(48.0))),
        "ok",
        "relieved-neck end mill with 55mm reach must clear 48mm hole"
    );
    // And reject a 60mm hole (> 55mm reach).
    assert_eq!(
        _reach_status(&rec, Some(60.0), Reach::Num(Some(60.0))),
        "short",
        "relieved-neck end mill with 55mm reach must reject 60mm hole"
    );

    // 3. Stepped-up-shank micro end mill (dia=3mm, shank_dia=6mm, flute=12mm, reach=30mm)
    //    must NOT be granted 30mm reach beyond its 12mm flutes (shank collision in small bore).
    let micro_stepped = json!({
        "id": "em-3-s6",
        "category": "end_mill",
        "diameter_mm": 3.0,
        "shank_diameter_mm": 6.0,
        "flute_mm": 12.0,
        "reach_mm": 30.0,
        "source": "owned",
        "owned": true
    });
    assert_eq!(
        _reach_status(&micro_stepped, Some(10.0), Reach::Num(Some(10.0))),
        "ok",
        "stepped-up-shank micro end mill must pass within its 12mm flute length"
    );
    assert_eq!(
        _reach_status(&micro_stepped, Some(20.0), Reach::Num(Some(20.0))),
        "short",
        "stepped-up-shank micro end mill (D3 / shank D6, flute 12mm) must reject 20mm bore"
    );
    let micro_crib = OwnedCutters::__init__(vec![micro_stepped], None, None);
    let micro_res = hole_method(4.5, Some(20.0), &micro_crib, Reach::Num(Some(20.0)), false)
        .expect("hole_method stepped shank");
    assert_eq!(
        micro_res["method"],
        json!(MISSING),
        "D3 / shank D6 micro end mill must not interpolate D4.5 x 20mm bore past 12mm flute: {micro_res}"
    );

    // 4. Straight-shank non-relieved end mill (EM-8: dia=8, shank=8, flute=24, reach=45, no neck relief)
    //    must stay capped at 24mm solid wall height (`CNC-SIM03`), while still honoring 45mm reach when
    //    cutting a recessed bore whose solid wall height is <= 24mm (e.g. 11mm wall below a 24mm pocket).
    let em8_straight = json!({
        "id": "em-8",
        "category": "end_mill",
        "diameter_mm": 8.0,
        "shank_diameter_mm": 8.0,
        "flute_mm": 24.0,
        "reach_mm": 45.0,
        "source": "owned",
        "owned": true
    });
    assert_eq!(
        _reach_status(&em8_straight, Some(24.0), Reach::Num(Some(24.0))),
        "ok",
        "straight-shank EM-8 must pass at 24mm flute length"
    );
    assert_eq!(
        _reach_status(&em8_straight, Some(11.0), Reach::Num(Some(35.0))),
        "ok",
        "straight-shank EM-8 must pass recessed 11mm wall at 35mm total reach (<= 45mm)"
    );
    assert_eq!(
        _reach_status(&em8_straight, Some(25.0), Reach::Num(Some(25.0))),
        "short",
        "straight-shank EM-8 without neck relief must reject 25mm solid wall (> 24mm flute, CNC-SIM03)"
    );

    // Relieved-neck EM-16 (neck_dia=15.2, neck_len=65, flute=40, reach=65) honors full 65mm.
    let em16_relieved = json!({
        "id": "em-16",
        "category": "end_mill",
        "diameter_mm": 16.0,
        "shank_diameter_mm": 16.0,
        "neck_diameter_mm": 15.2,
        "neck_length_mm": 65.0,
        "flute_mm": 40.0,
        "reach_mm": 65.0,
        "source": "owned",
        "owned": true
    });
    assert_eq!(
        _reach_status(&em16_relieved, Some(65.0), Reach::Num(Some(65.0))),
        "ok",
        "relieved-neck EM-16 must honor full 65mm neck reach"
    );
}

#[test]
fn priority2_non_crib_fractional_holes_auto_plan_as_circular_milling_single_and_two_sided() {
    init_stock_engine();
    let crib = default_shop_crib();

    // Single-sided fractional non-crib hole diameters:
    // - Straight-shank EM-8 (flute=24mm, reach=45mm) handles D10.1 up to 24mm wall height;
    // - Relieved-neck EM-12 (flute=32mm, reach=55mm) & EM-16 (flute=40mm, reach=65mm) honor full neck reach.
    for (dia, depth, expected_tool) in [
        (10.1, 22.0, "em-8"),
        (16.3, 48.0, "em-12"),
        (16.9, 50.0, "em-12"),
        (33.5, 58.0, "em-16"),
    ] {
        let method = hole_method(dia, Some(depth), &crib, Reach::Num(Some(depth)), false)
            .expect("hole_method");
        assert_eq!(
            method["method"],
            json!(INTERPOLATION),
            "D{dia} x {depth}mm must select circular_interpolation instead of missing_tool: {method}"
        );
        assert_eq!(
            method["tool"]["id"],
            json!(expected_tool),
            "D{dia} x {depth}mm expected tool {expected_tool}, got: {method}"
        );
    }

    // Full plan test: single-sided D16.3 x 46mm blind hole -> emits `bore` (NOT unmatchable `drill`).
    let body_single = synthetic_block_with_z_hole("non-crib-single", 60.0, 16.3, 14.0, 60.0, false);
    let plan_single = MachiningGeometryPlanBuilder
        .build(&body_single, None, Some(&crib), "")
        .expect("build single-sided non-crib plan");
    assert!(
        plan_single.operations.iter().any(|op| op.operation_type == "bore" && op.status == "ready"),
        "D16.3 x 46mm hole must emit a ready circular-mill bore op: {:?}",
        plan_single
            .operations
            .iter()
            .map(|o| (&o.id, &o.operation_type, &o.status))
            .collect::<Vec<_>>()
    );
    assert!(
        !plan_single.operations.iter().any(|op| op.operation_type == "drill"),
        "D16.3 non-crib hole must not emit an unmatchable drill op"
    );

    // Full plan test: deep D33.5 x 100mm through-hole (> single-sided 65mm reach, <= 2*65mm = 130mm)
    // -> automatically plans two-sided circular milling (`bore`) from >Z and <Z!
    let body_two = synthetic_block_with_z_hole("non-crib-two-sided", 100.0, 33.5, 0.0, 100.0, true);
    let plan_two = MachiningGeometryPlanBuilder
        .build(&body_two, None, Some(&crib), "")
        .expect("build two-sided non-crib plan");
    let bore_faces: Vec<String> = plan_two
        .operations
        .iter()
        .filter(|op| op.operation_type == "bore")
        .filter_map(|op| op.params.get("face_selector").and_then(Value::as_str).map(str::to_string))
        .collect();
    assert!(
        bore_faces.contains(&">Z".to_string()) && bore_faces.contains(&"<Z".to_string()),
        "D33.5 x 100mm through-hole must split into two-sided circular milling from >Z and <Z, got: {bore_faces:?}"
    );
    assert!(
        !plan_two.operations.iter().any(|op| op.operation_type == "drill"),
        "D33.5 through-hole must not emit an unmatchable drill op"
    );
}

#[test]
fn priority4_stage2_strap_clamps_avoid_stage1_machined_cavities() {
    // Machine table with 5 T-slots at Y = 100, 200, 300, 400, 500 mm (length 1250 x width 600).
    let raw_machine = json!({
        "id": "vmc-test",
        "code": "VMC-1",
        "name": "VMC Test",
        "machine_type": "cnc_mill",
        "is_active": true,
        "process_capabilities": ["cnc_milling"],
        "process_configuration": {
            "process_type": "cnc_milling",
            "schema_version": 1,
            "values": {
                "axis_count": 3,
                "axis_names": ["X", "Y", "Z"],
                "reach_origin": {"x": {"unit": "mm", "value": 116}, "y": {"unit": "mm", "value": -1}},
                "spindle_nose_to_table": {"unit": "mm", "value": 762},
                "t_slots": {
                    "count": {"unit": "slots", "value": 5},
                    "first_offset": {"unit": "mm", "value": 100},
                    "pitch": {"unit": "mm", "value": 100},
                    "width": {"unit": "mm", "value": 18}
                },
                "table_size": {"length": {"unit": "mm", "value": 1250}, "width": {"unit": "mm", "value": 600}},
                "travels": {"x": {"unit": "mm", "value": 1018}, "y": {"unit": "mm", "value": 602}, "z": {"unit": "mm", "value": 612}}
            }
        }
    });
    let machine = milling_machine_row(&raw_machine).expect("machine_row");
    let layout = table_layout(&machine["values"]).expect("table_layout").expect("layout");
    let values = placement_values(&json!({})).expect("placement_values");
    let items = vec![json!({
        "id": "kit-1",
        "name": "Step clamp kit",
        "category": "clamp",
        "status": "available",
        "quantity": 1,
        "specs": {
            "clamp_type": "Step clamp kit",
            "slot_width_mm": 18,
            "strap_count": 6,
            "strap_length_mm": 150,
            "strap_sizes": "2x150x32, 4x100x32",
            "strap_width_mm": 32,
            "stud_thread": "M16"
        }
    })];
    let kit = holding_kit(&items, Some(18.0)).expect("holding_kit");

    // Case A (like featured_part_03439): 276 x 338 x 85 mm block with a full-length slot/pocket
    // running along the entire +X edge (`X in [106, 131], Y in [-167, +167]`).
    // Any Stage 2 clamp placed on the +X edge would lose >50% solid bearing (`CNC-M23`).
    let cav_a = [106.0, 131.0, -167.0, 167.0];
    let setup_a = json!({
        "rank": 1,
        "face": ">Z",
        "holding": "clamps",
        "workpiece_mm": {"length": 276.0, "width": 338.0, "height": 85.0},
        "reach_mm": {"x": 276.0, "y": 338.0, "z": 40.0},
        "cut_regions": [
            {"box": [-138.0, 138.0, -169.0, 169.0], "divisible": true, "depth_mm": 2.0, "operation_type": "face_mill"},
            {"box": cav_a, "divisible": false, "cavity": true, "depth_mm": 40.0, "operation_type": "pocket"},
            {"box": [-35.0, 70.0, -32.0, 52.0], "divisible": false, "cavity": true, "depth_mm": 28.0, "operation_type": "pocket"}
        ]
    });
    let placed_a = place_setup(&setup_a, &layout, &kit, &values, &json!([]), None, None, None)
        .expect("place_setup case A");
    assert_eq!(placed_a["status"], json!("placed"), "case A must place: {placed_a}");
    assert_eq!(placed_a["holding"], json!("clamps"));
    let stages_a = placed_a["clampings"].as_array().expect("clampings");
    assert_eq!(stages_a.len(), 2, "case A requires 2 stages: {placed_a}");

    // Verify EVERY Stage 2 clamp has >= 60% solid bearing and its bite center is off the cavities.
    let centre_a = placed_a["center_mm"].as_array().unwrap();
    let (cx_a, cy_a) = (centre_a[0].as_f64().unwrap(), centre_a[1].as_f64().unwrap());
    let rot_a = placed_a["rotation_deg"].as_i64().unwrap_or(0);
    let size_a = if rot_a == 0 { (276.0, 338.0) } else { (338.0, 276.0) };
    let rot_cavs_a: Vec<[f64; 4]> = vec![cav_a, [-35.0, 70.0, -32.0, 52.0]]
        .into_iter()
        .map(|b| d2cnc_milling_cam::milling_placement::_rotate(b, rot_a).unwrap())
        .collect();
    for clamp in stages_a[1].as_array().unwrap() {
        let pad = clamp["pad_mm"].as_array().unwrap();
        let stud = clamp["stud_mm"].as_array().unwrap();
        let w = clamp["strap_width_mm"].as_f64().unwrap_or(32.0);
        let fp = d2cnc_milling_cam::milling_holding_solids::clamp_footprint(
            (pad[0].as_f64().unwrap() - cx_a, pad[1].as_f64().unwrap() - cy_a),
            (stud[0].as_f64().unwrap() - cx_a, stud[1].as_f64().unwrap() - cy_a),
            w,
            None,
        );
        let (solid, center_in_cav) = clamp_cavity_bearing(&fp, size_a, &rot_cavs_a);
        assert!(
            !center_in_cav && solid >= STAGE2_MIN_SOLID_BEARING_FRAC - 1e-6,
            "Stage 2 clamp {clamp} violated cavity bearing (solid={solid:.3}, center_in_cav={center_in_cav})"
        );
    }

    // Case B (like featured_part_05375): 465 x 224 x 63 mm plate with an open corner pocket on (+X, -Y)
    // (`X in [80, 230], Y in [-110, -46]`). Stage 2 right clamp must avoid the pocketed corner.
    let cav_b = [80.0, 230.0, -110.0, -46.0];
    let setup_b = json!({
        "rank": 1,
        "face": ">Z",
        "holding": "clamps",
        "workpiece_mm": {"length": 465.0, "width": 224.0, "height": 63.0},
        "reach_mm": {"x": 465.0, "y": 224.0, "z": 35.0},
        "cut_regions": [
            {"box": [-232.5, 232.5, -112.0, 112.0], "divisible": true, "depth_mm": 2.0, "operation_type": "face_mill"},
            {"box": cav_b, "divisible": false, "cavity": true, "depth_mm": 18.0, "operation_type": "pocket"},
            {"box": [18.0, 111.0, 20.0, 82.0], "divisible": false, "cavity": true, "depth_mm": 33.0, "operation_type": "pocket"}
        ]
    });
    let placed_b = place_setup(&setup_b, &layout, &kit, &values, &json!([]), None, None, None)
        .expect("place_setup case B");
    assert_eq!(placed_b["status"], json!("placed"), "case B must place: {placed_b}");
    let stages_b = placed_b["clampings"].as_array().expect("clampings B");
    assert_eq!(stages_b.len(), 2, "case B requires 2 stages: {placed_b}");
    let centre_b = placed_b["center_mm"].as_array().unwrap();
    let (cx_b, cy_b) = (centre_b[0].as_f64().unwrap(), centre_b[1].as_f64().unwrap());
    let rot_b = placed_b["rotation_deg"].as_i64().unwrap_or(0);
    let size_b = if rot_b == 0 { (465.0, 224.0) } else { (224.0, 465.0) };
    let rot_cavs_b: Vec<[f64; 4]> = vec![cav_b, [18.0, 111.0, 20.0, 82.0]]
        .into_iter()
        .map(|b| d2cnc_milling_cam::milling_placement::_rotate(b, rot_b).unwrap())
        .collect();
    for clamp in stages_b[1].as_array().unwrap() {
        let pad = clamp["pad_mm"].as_array().unwrap();
        let stud = clamp["stud_mm"].as_array().unwrap();
        let w = clamp["strap_width_mm"].as_f64().unwrap_or(32.0);
        let fp = d2cnc_milling_cam::milling_holding_solids::clamp_footprint(
            (pad[0].as_f64().unwrap() - cx_b, pad[1].as_f64().unwrap() - cy_b),
            (stud[0].as_f64().unwrap() - cx_b, stud[1].as_f64().unwrap() - cy_b),
            w,
            None,
        );
        let (solid, center_in_cav) = clamp_cavity_bearing(&fp, size_b, &rot_cavs_b);
        assert!(
            !center_in_cav && solid >= STAGE2_MIN_SOLID_BEARING_FRAC - 1e-6,
            "Stage 2 clamp {clamp} violated cavity bearing (solid={solid:.3}, center_in_cav={center_in_cav})"
        );
    }
}

#[test]
fn priority5b_drill_depth_check_accounts_for_tip_cone_and_face_allowance() {
    init_stock_engine();
    let drill_8 = json!({
        "id": "dr-8",
        "assembly_id": "DR-8",
        "category": "drill_bit",
        "diameter_mm": 8.0,
        "flute_mm": 60.0,
        "reach_mm": 75.0,
        "max_depth_mm": 60.0,
        "tip_angle_deg": 118.0,
        "source": "owned",
        "owned": true
    });
    let tip = floor_cone_mm(8.0, Some(&drill_8));
    assert!((tip - 2.4034).abs() < 0.01, "expected ~2.4034mm tip cone for D8 118deg, got {tip}");

    // 1. 58.0mm cylindrical cut + 2.4034mm tip cone = 60.4034mm > 60.0mm flute/max_depth -> must be "short"!
    assert_eq!(
        _reach_status(&drill_8, Some(58.0), Reach::Num(Some(58.0))),
        "short",
        "58mm + 2.4mm tip cone > 60mm flute_len must reject over-flute drill (CNC-M05)"
    );
    // 2. 55.0mm hole + 3.0mm face allowance (reach=58.0) + 2.4mm tip cone = 60.4mm > 60.0mm -> "short"!
    assert_eq!(
        _reach_status(&drill_8, Some(55.0), Reach::Num(Some(58.0))),
        "short",
        "55mm hole + 3mm allowance + 2.4mm tip cone > 60mm max_depth must reject (CNC-M05)"
    );
    // 3. 55.0mm total immersion + 2.4034mm tip cone = 57.4034mm <= 60.0mm -> "ok"!
    assert_eq!(
        _reach_status(&drill_8, Some(55.0), Reach::Num(Some(55.0))),
        "ok",
        "55mm + 2.4mm tip cone <= 60mm flute_len must be ok"
    );

    // 4. End-to-end plan: Ø8mm through-hole through 59mm plate (with 2mm top + 2mm bottom stock allowance
    //    -> 63mm + 2.4mm tip = 65.4mm > 60mm flute) must split into two-sided drilling instead of
    //    emitting a single-sided CNC-M05-violating drill op!
    let crib = default_shop_crib();
    let body_thru = synthetic_block_with_z_hole("drill-over-flute-thru", 59.0, 8.0, 0.0, 59.0, true);
    let plan_thru = MachiningGeometryPlanBuilder
        .build(&body_thru, None, Some(&crib), "")
        .expect("build over-flute through-hole plan");
    let drill_ops: Vec<_> = plan_thru
        .operations
        .iter()
        .filter(|op| op.operation_type == "drill")
        .collect();
    assert!(
        drill_ops.len() >= 2,
        "59mm Ø8 through-hole (+allowances + tip > 60mm flute) must split two-sided, got: {:?}",
        drill_ops.iter().map(|o| (&o.id, &o.params)).collect::<Vec<_>>()
    );
    for op in &drill_ops {
        for hole in op.params["holes"].as_array().unwrap() {
            let d = hole["depth"].as_f64().unwrap();
            assert!(
                d + tip <= 60.0 + 1e-3,
                "split drill depth {d} + tip {tip} must stay within 60mm flute_len: {hole}"
            );
        }
    }

    // 5. Over-flute blind hole (Ø10mm x 68mm + 2mm top allowance + 3.0mm tip = 73mm > 70mm DR-10 flute):
    //    `cheaper_hole_method` with only DR-10 (70mm) + EM-8 (reach 45mm) must return MISSING rather
    //    than emitting an over-flute DR-10 op.
    let method_over = cheaper_hole_method(
        10.0,
        Some(70.0),
        &crib,
        Reach::Num(Some(70.0)),
        false,
        None,
        false,
        Some("steel_en8"),
    )
    .expect("cheaper_hole_method");
    assert_eq!(
        method_over["method"],
        json!(MISSING),
        "70mm + 3mm tip cone > 70mm DR-10 flute must not emit over-flute drill: {method_over}"
    );
}
