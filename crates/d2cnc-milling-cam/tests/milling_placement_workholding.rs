//! Regression tests for milling workholding (GitHub Issue #2301):
//! - Hard shop constraint: "Whatever we can in vise we will do, else we have to make custom fixtures."
//! - Never invent vacuum tables or double-sided tape.
//! - Setup 1 curved ring halves (`PT-008988`..`PT-008994`) grip rectangular raw stock in the vise.
//! - Thin plates (1.7–3 mm: `PT-009281`, `PT-009283`, `PT-009307`, `PT-009167`) use step jaws or
//!   sacrificial carrier stock in the vise on Setup 1 when vise-feasible, and transition cleanly to
//!   custom fixture (`holding: "fixture"` / `needs_fixture` + `custom_fixture_review: true`) when
//!   vise grip is genuinely impossible (e.g. thin curved ring Setup 2 or `PT-008952` `clamp_head`
//!   Setup 2 failing holding force).
//! - Genuine machine reach limits and thick-block jaw collisions still fail placement.

use d2cnc_milling_cam::machine_reach::{milling_machine_row, milling_reach_check};
use d2cnc_milling_cam::milling_holding_force;
use d2cnc_milling_cam::milling_placement::{
    _min_vise_grip, is_setup1_raw_stock, place_setups, placement_text, with_placements,
    STEP_JAW_MIN_GRIP_MM,
};
use serde_json::{json, Value};

fn vm11_machine_row() -> Value {
    let raw = json!({
        "id": "c924514b-07e0-4c7f-bc2f-7ba57c0e788d",
        "code": "VM11",
        "name": "VM11 VMC",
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
                "table_size": {
                    "length": {"unit": "mm", "value": 1250},
                    "width": {"unit": "mm", "value": 600}
                },
                "travels": {
                    "x": {"unit": "mm", "value": 1018},
                    "y": {"unit": "mm", "value": 602},
                    "z": {"unit": "mm", "value": 612}
                }
            }
        }
    });
    milling_machine_row(&raw).expect("VM11 milling_machine_row")
}

fn vm11_fixtures() -> Vec<Value> {
    vec![
        json!({
            "id": "20365f65-2c8b-49a9-b9c9-d313466e4cc1",
            "name": "58-piece clamping kit, M16 stud, 18 mm slot",
            "category": "clamp",
            "status": "available",
            "quantity": 1,
            "specs": {
                "clamp_type": "Step clamp kit",
                "slot_width_mm": 18,
                "strap_count": 6,
                "strap_length_mm": 150,
                "strap_sizes": "2x150x38, 2x100.4x38, 2x63.3x31",
                "strap_width_mm": 38,
                "stud_thread": "M16"
            }
        }),
        json!({
            "id": "73d1e44b-7aab-4c38-93eb-c1fa7499a988",
            "name": "Unique U3510 hydraulic vise",
            "category": "machine_vise",
            "status": "available",
            "quantity": 1,
            "specs": {
                "body_length_mm": 510,
                "body_width_mm": 230,
                "height_mm": 145,
                "jaw_height_mm": 58,
                "jaw_type": "Smooth",
                "jaw_width_mm": 150,
                "max_opening_mm": 150.0,
                "vise_type": "Hydraulic"
            }
        }),
    ]
}

/// Approximate a semicircular ring half (like `PT-008988` CuCrZr `purge_ring_a`) with curved outer
/// and inner arcs so opposite faces have no parallel flats.
fn semicircle_ring_outline(outer_r: f64, steps: usize) -> Value {
    let mut pts = Vec::new();
    for i in 0..=steps {
        let theta = std::f64::consts::PI * (i as f64) / (steps as f64);
        let x = outer_r * theta.cos();
        let y = outer_r * theta.sin() - outer_r * 0.5;
        pts.push(json!([
            (x * 1000.0).round() / 1000.0,
            (y * 1000.0).round() / 1000.0
        ]));
    }
    Value::Array(pts)
}

/// Approximate a full circle outline (like `PT-009283` FR-4 washer or `PT-009307` PTFE seal).
fn circle_outline(radius: f64, steps: usize) -> Value {
    let mut pts = Vec::new();
    for i in 0..steps {
        let theta = 2.0 * std::f64::consts::PI * (i as f64) / (steps as f64);
        let x = radius * theta.cos();
        let y = radius * theta.sin();
        pts.push(json!([
            (x * 1000.0).round() / 1000.0,
            (y * 1000.0).round() / 1000.0
        ]));
    }
    Value::Array(pts)
}

#[test]
fn setup1_curved_ring_half_grips_rectangular_raw_stock_in_vise() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();
    let ring_outline = semicircle_ring_outline(55.0, 24);
    let setups = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 115.0, "width": 65.0, "height": 14.0},
        "reach_mm": {"x": 115.0, "y": 65.0, "z": 14.0},
        "density_g_cm3": 8.9,
        "youngs_modulus_mpa": 117000.0,
        "workpiece_outline": ring_outline,
        "cut_regions": [
            {"box": [-57.5, 57.5, -32.5, 32.5], "divisible": true, "depth_mm": 14.0}
        ]
    })];

    assert!(is_setup1_raw_stock(&setups[0]));

    let (reach, blocker) = milling_reach_check(
        &machines,
        Some(&setups),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check");

    assert!(blocker.is_none(), "Setup 1 curved ring half from raw stock must not block: {blocker:?}");
    assert_eq!(reach["status"], json!("fits"));
    let placements = reach["placements"].as_array().expect("placements");
    assert_eq!(placements[0]["status"], json!("placed"));
    assert_eq!(placements[0]["holding"], json!("vise"));
    assert!(
        placements[0]["sacrificial_carrier_mm"].as_f64().unwrap_or(0.0) >= 5.0,
        "Full-depth Setup 1 profile should record sacrificial carrier grip in vise: {}",
        placements[0]
    );
}

#[test]
fn thin_plates_use_step_jaw_or_sacrificial_carrier_vise_in_setup1() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();

    // 1. PT-009281: FR-4 70x100x3 mm plate with full-depth perimeter cut on Setup 1 -> sacrificial carrier in vise.
    let fr4_plate = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 100.0, "width": 70.0, "height": 3.0},
        "reach_mm": {"x": 100.0, "y": 70.0, "z": 3.0},
        "density_g_cm3": 1.85,
        "youngs_modulus_mpa": 20000.0,
        "cut_regions": [
            {"box": [-50.0, 50.0, -35.0, 35.0], "divisible": true, "depth_mm": 3.0}
        ]
    })];
    let (reach_fr4, blocker_fr4) = milling_reach_check(
        &machines,
        Some(&fr4_plate),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check FR-4 plate");
    assert!(blocker_fr4.is_none(), "PT-009281 FR-4 plate should not block: {blocker_fr4:?}");
    assert_eq!(reach_fr4["placements"][0]["holding"], json!("vise"));
    assert!(reach_fr4["placements"][0]["sacrificial_carrier_mm"].as_f64().unwrap_or(0.0) >= 5.0);

    // 2. PT-009307-like 1.7 mm PTFE plate with internal bore only (clear of jaws) -> step-jaw vise grip.
    let ptfe_internal = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 120.0, "width": 120.0, "height": 1.7},
        "reach_mm": {"x": 100.0, "y": 100.0, "z": 1.7},
        "density_g_cm3": 2.2,
        "youngs_modulus_mpa": 500.0,
        "cut_regions": [
            {"box": [-40.0, 40.0, -40.0, 40.0], "divisible": false, "depth_mm": 1.7}
        ]
    })];
    assert_eq!(
        _min_vise_grip(1.7, &json!({"vise_grip_mm": 5.0})).unwrap(),
        STEP_JAW_MIN_GRIP_MM
    );
    let (reach_ptfe, blocker_ptfe) = milling_reach_check(
        &machines,
        Some(&ptfe_internal),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check PTFE step jaws");
    assert!(blocker_ptfe.is_none(), "1.7 mm plate clear of jaws should grip on step jaws: {blocker_ptfe:?}");
    assert_eq!(reach_ptfe["placements"][0]["holding"], json!("vise"));
    assert_eq!(reach_ptfe["placements"][0]["step_jaws"], json!(true));
}

#[test]
fn thin_ring_setup2_falls_back_to_custom_fixture_not_cannot_make() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();
    let ring = circle_outline(58.0, 32);

    // Setup 1: rectangular PTFE/FR-4 raw stock in vise (sacrificial carrier).
    // Setup 2: flipped 1.7 mm curved thin ring with no flat vise faces and full-face skim cut -> custom fixture.
    let setups = vec![
        json!({
            "rank": 1,
            "face": ">Z",
            "holding": "vise",
            "workpiece_mm": {"length": 120.0, "width": 120.0, "height": 1.7},
            "reach_mm": {"x": 120.0, "y": 120.0, "z": 1.7},
            "density_g_cm3": 2.2,
            "youngs_modulus_mpa": 500.0,
            "outlines": [{"points": ring, "depth_mm": 1.7}],
            "cut_regions": [
                {"box": [-60.0, 60.0, -60.0, 60.0], "divisible": true, "depth_mm": 1.7}
            ]
        }),
        json!({
            "rank": 2,
            "face": "<Z",
            "holding": "vise",
            "workpiece_mm": {"length": 120.0, "width": 120.0, "height": 1.7},
            "reach_mm": {"x": 120.0, "y": 120.0, "z": 1.7},
            "density_g_cm3": 2.2,
            "youngs_modulus_mpa": 500.0,
            "cut_regions": [
                {"box": [-60.0, 60.0, -60.0, 60.0], "divisible": true, "depth_mm": 1.7}
            ]
        }),
    ];

    let (reach, blocker) = milling_reach_check(
        &machines,
        Some(&setups),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check thin ring two-setup");

    assert!(blocker.is_none(), "Thin ring Setup 2 must fall back to custom fixture, not block: {blocker:?}");
    assert_eq!(reach["status"], json!("fits"));
    let placements = reach["placements"].as_array().expect("placements");
    assert_eq!(placements.len(), 2);
    assert_eq!(placements[0]["holding"], json!("vise"));
    assert_eq!(placements[1]["status"], json!("placed"));
    assert_eq!(placements[1]["holding"], json!("fixture"));
    assert_eq!(placements[1]["custom_fixture_review"], json!(true));
    assert!(
        placements[1]["needs"]
            .as_array()
            .unwrap()
            .iter()
            .any(|n| n["item"].as_str().unwrap_or("").contains("custom fixture")),
        "Fixture placement must list custom fixture need: {}",
        placements[1]
    );
    // Ensure placement_text handles custom fixture cleanly without panicking on empty clampings.
    let text = placement_text(&placements[1]).expect("placement_text for fixture");
    assert!(text.as_deref().unwrap_or("").contains("custom fixture"));

    // Verify with_placements sets both holding="needs_fixture" and placement_holding="fixture".
    let merged = with_placements(Some(setups), Some(placements), None)
        .expect("with_placements")
        .expect("merged setups");
    assert_eq!(merged[0]["holding"], json!("vise"));
    assert_eq!(merged[0]["placement_holding"], json!("vise"));
    assert_eq!(merged[1]["holding"], json!("needs_fixture"));
    assert_eq!(merged[1]["placement_holding"], json!("fixture"));
    assert_eq!(merged[1]["custom_fixture_review"], json!(true));
}

#[test]
fn pt008952_setup2_excessive_cutting_force_falls_back_to_custom_fixture() {
    let machine = vm11_machine_row();
    let fixtures = vm11_fixtures();
    // Contoured CuCrZr clamp block Setup 2: programmed cutting force exceeds vise/clamp sliding
    // capacity even after force checks, so instead of "We cannot hold this part firmly enough to cut it",
    // it transitions cleanly to a custom fixture.
    let setups = vec![json!({
        "rank": 2,
        "face": "<Z",
        "holding": "vise",
        "workpiece_mm": {"length": 90.0, "width": 70.0, "height": 40.0},
        "reach_mm": {"x": 90.0, "y": 70.0, "z": 30.0},
        "density_g_cm3": 8.9,
        "youngs_modulus_mpa": 117000.0,
        "cut_regions": [
            {"box": [-45.0, 45.0, -35.0, 35.0], "divisible": true, "depth_mm": 30.0}
        ]
    })];
    let forces = json!({
        "2": {
            "side_n": 18000.0,
            "lift_n": 4000.0,
            "min_side_n": 18000.0,
            "ap_mm": 6.0,
            "source": "program"
        }
    });

    let placements = place_setups(&setups, &machine["values"], &fixtures, &Value::Null, None, &forces, &Value::Null)
        .expect("place_setups")
        .expect("placements");
    assert_eq!(placements.len(), 1);
    assert_eq!(placements[0]["status"], json!("placed"));
    assert_eq!(placements[0]["holding"], json!("fixture"));
    assert_eq!(placements[0]["custom_fixture_review"], json!(true));
}

#[test]
fn thick_block_jaw_collision_and_machine_reach_still_fail() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();

    // 1. Thick block Setup 2 milling into vise jaws (no curved faces, no force failure) still blocks.
    let jaw_collision = vec![json!({
        "rank": 2,
        "face": "<Z",
        "holding": "vise",
        "workpiece_mm": {"length": 44.5, "width": 32.0, "height": 25.0},
        "reach_mm": {"x": 44.5, "y": 32.0, "z": 21.0},
        "density_g_cm3": 8.0,
        "cut_regions": [
            {"box": [-22.25, 22.25, -16.0, 16.0], "depth_mm": 6.0, "divisible": true, "tool_diameter_mm": 10.0},
            {"box": [-31.5, 31.5, -31.5, 31.5], "depth_mm": 21.0, "divisible": true, "tool_diameter_mm": 63.0}
        ]
    })];
    let (reach_jaw, blocker_jaw) = milling_reach_check(
        &machines,
        Some(&jaw_collision),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check jaw collision");
    assert_eq!(reach_jaw["status"], json!("cannot_reach"));
    assert!(blocker_jaw.is_some());

    // 2. Oversized cutter sweeping across thick block in Setup 1 still blocks.
    let oversized_s1 = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 44.5, "width": 32.0, "height": 25.0},
        "reach_mm": {"x": 44.5, "y": 32.0, "z": 20.0},
        "density_g_cm3": 8.0,
        "cut_regions": [
            {"box": [-22.25, 22.25, -16.0, 16.0], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 10.0},
            {"box": [-31.5, 31.5, -31.5, 31.5], "depth_mm": 20.0, "divisible": true, "tool_diameter_mm": 63.0}
        ]
    })];
    let (reach_s1, blocker_s1) = milling_reach_check(
        &machines,
        Some(&oversized_s1),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check oversized cutter");
    assert_eq!(reach_s1["status"], json!("cannot_reach"));
    assert!(blocker_s1.is_some());

    // 3. Part exceeding machine travels still blocks.
    let too_large = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 1200.0, "width": 700.0, "height": 50.0},
        "reach_mm": {"x": 1200.0, "y": 700.0, "z": 30.0},
        "density_g_cm3": 2.7,
        "cut_regions": [
            {"box": [-600.0, 600.0, -350.0, 350.0], "divisible": true, "depth_mm": 30.0}
        ]
    })];
    let (reach_big, blocker_big) = milling_reach_check(
        &machines,
        Some(&too_large),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check too large");
    assert_eq!(reach_big["status"], json!("cannot_reach"));
    assert!(blocker_big.is_some());
}

#[test]
fn youngs_modulus_supports_fr4_g10_and_ptfe() {
    assert_eq!(milling_holding_force::youngs_modulus(&json!("fr4")), Some(20_000.0));
    assert_eq!(milling_holding_force::youngs_modulus(&json!("g10")), Some(20_000.0));
    assert_eq!(milling_holding_force::youngs_modulus(&json!("ptfe")), Some(500.0));
}

#[test]
fn curved_ring_setup2_without_soft_jaw_plan_falls_back_to_custom_fixture() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();
    let ring = semicircle_ring_outline(55.0, 24);

    // Setup 2 curved ring half (14 mm tall) with earlier Setup 1 outline and no jaw_tools passed:
    // soft jaws are not_planned, so placement falls back cleanly to custom fixture rather than cannot_reach.
    let setups = vec![
        json!({
            "rank": 1,
            "face": ">Z",
            "holding": "vise",
            "workpiece_mm": {"length": 115.0, "width": 65.0, "height": 14.0},
            "reach_mm": {"x": 115.0, "y": 65.0, "z": 14.0},
            "density_g_cm3": 8.9,
            "youngs_modulus_mpa": 117000.0,
            "outlines": [{"points": ring, "depth_mm": 14.0}],
            "cut_regions": [
                {"box": [-57.5, 57.5, -32.5, 32.5], "divisible": true, "depth_mm": 14.0}
            ]
        }),
        json!({
            "rank": 2,
            "face": "<Z",
            "holding": "vise",
            "workpiece_mm": {"length": 115.0, "width": 65.0, "height": 14.0},
            "reach_mm": {"x": 115.0, "y": 65.0, "z": 3.0},
            "density_g_cm3": 8.9,
            "youngs_modulus_mpa": 117000.0,
            "cut_regions": [
                {"box": [-57.5, 57.5, -32.5, 32.5], "divisible": true, "depth_mm": 3.0}
            ]
        }),
    ];

    let (reach, blocker) = milling_reach_check(
        &machines,
        Some(&setups),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check");

    assert!(blocker.is_none(), "Curved ring Setup 2 must not block: {blocker:?}");
    assert_eq!(reach["status"], json!("fits"));
    let placements = reach["placements"].as_array().expect("placements");
    assert_eq!(placements[0]["holding"], json!("vise"));
    assert_eq!(placements[1]["holding"], json!("fixture"), "placements[1] = {}", placements[1]);
    assert_eq!(placements[1]["custom_fixture_review"], json!(true));
}

#[test]
fn setup1_8mm_raw_stock_and_deep_profiles_use_sacrificial_carrier_in_vise() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();

    // 1. PT-009547 / PT-009548 (purge_ring_a/b, CuCrZr): 8 mm raw stock for ~4.5 mm curved ring half,
    //    full-depth 8 mm outside-profile perimeter strips on Setup 1, curved Setup 2 (<Z).
    let purge_ring = vec![
        json!({
            "rank": 1,
            "face": ">Z",
            "holding": "vise",
            "workpiece_mm": {"length": 65.2, "width": 126.998, "height": 8.0},
            "reach_mm": {"x": 65.2, "y": 126.998, "z": 8.0},
            "faced_mm": 2.0,
            "density_g_cm3": 8.96,
            "cut_regions": [
                {"box": [-32.6, 32.6, -63.499, 63.499], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 25.0},
                {"box": [-32.6, 32.6, -63.499, -61.499], "depth_mm": 8.0, "divisible": true, "tool_diameter_mm": 25.0},
                {"box": [-32.6, 32.6, 61.499, 63.499], "depth_mm": 8.0, "divisible": true, "tool_diameter_mm": 25.0},
                {"box": [-32.6, -30.6, -61.499, 61.499], "depth_mm": 8.0, "divisible": true, "tool_diameter_mm": 25.0},
                {"box": [30.6, 32.6, -61.499, 61.499], "depth_mm": 8.0, "divisible": true, "tool_diameter_mm": 25.0}
            ]
        }),
        json!({
            "rank": 2,
            "face": "<Z",
            "holding": "needs_fixture",
            "workpiece_mm": {"length": 65.2, "width": 126.998, "height": 8.0},
            "reach_mm": {"x": 65.2, "y": 126.998, "z": 3.0},
            "faced_mm": 2.0,
            "density_g_cm3": 8.96,
            "cut_regions": [
                {"box": [-32.6, 32.6, -63.499, 63.499], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 25.0},
                {"box": [-30.6, 27.4, -58.299, 58.299], "depth_mm": 3.0, "divisible": true, "tool_diameter_mm": 25.0}
            ]
        }),
    ];
    let (reach_ring, blocker_ring) = milling_reach_check(
        &machines,
        Some(&purge_ring),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check purge_ring");
    assert!(blocker_ring.is_none(), "PT-009547 purge_ring must not block: {blocker_ring:?}");
    assert_eq!(reach_ring["status"], json!("fits"));
    assert_eq!(reach_ring["placements"][0]["holding"], json!("vise"));
    assert!(reach_ring["placements"][0]["sacrificial_carrier_mm"].as_f64().unwrap_or(0.0) >= 5.0);
    assert_eq!(reach_ring["placements"][1]["holding"], json!("fixture"));
    assert_eq!(reach_ring["placements"][1]["custom_fixture_review"], json!(true));

    // 2. PT-009871 / PT-009873 (g10_column_pad / g10_washer, FR-4): 8 mm raw stock for 3 mm FR-4 plate.
    for (name, len, wid) in [("PT-009871", 74.0, 104.0), ("PT-009873", 134.0, 134.0)] {
        let fr4 = vec![json!({
            "rank": 1,
            "face": ">Z",
            "holding": "vise",
            "workpiece_mm": {"length": len, "width": wid, "height": 8.0},
            "reach_mm": {"x": len, "y": wid, "z": 8.0},
            "faced_mm": 5.0,
            "density_g_cm3": 1.85,
            "youngs_modulus_mpa": 20000.0,
            "cut_regions": [
                {"box": [-len / 2.0, len / 2.0, -wid / 2.0, wid / 2.0], "depth_mm": 5.0, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-len / 2.0, len / 2.0, -wid / 2.0, -wid / 2.0 + 2.0], "depth_mm": 8.0, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-len / 2.0, len / 2.0, wid / 2.0 - 2.0, wid / 2.0], "depth_mm": 8.0, "divisible": true, "tool_diameter_mm": 12.0}
            ]
        })];
        let (reach, blocker) = milling_reach_check(
            &machines,
            Some(&fr4),
            Some(&fixtures),
            &json!({}),
            None,
            &Value::Null,
            &Value::Null,
        )
        .expect("milling_reach_check FR-4");
        assert!(blocker.is_none(), "{name} must not block: {blocker:?}");
        assert_eq!(reach["placements"][0]["holding"], json!("vise"));
        assert!(reach["placements"][0]["sacrificial_carrier_mm"].as_f64().unwrap_or(0.0) >= 5.0);
    }

    // 3. PT-010087 / PT-010111 (back_cap_roller / stop_cup_roller, D2): 43.081 mm deep cut in 47.598 mm
    //    Setup 1 raw stock leaves only 3.517 mm < 5.0 mm grip -> uses sacrificial carrier in vise.
    let roller = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 50.0, "width": 64.0, "height": 47.598},
        "reach_mm": {"x": 50.0, "y": 64.0, "z": 43.081},
        "faced_mm": 2.0,
        "density_g_cm3": 7.8,
        "cut_regions": [
            {"box": [-25.0, 25.0, -32.0, 32.0], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 25.0},
            {"box": [-25.0, 25.0, -32.0, -30.0], "depth_mm": 41.598, "divisible": true, "tool_diameter_mm": 25.0},
            {"box": [-25.0, 25.0, 30.0, 32.0], "depth_mm": 41.598, "divisible": true, "tool_diameter_mm": 25.0},
            {"box": [-25.0, 25.0, -32.0, 32.0], "depth_mm": 43.081, "divisible": true, "tool_diameter_mm": 25.0}
        ]
    })];
    let (reach_roller, blocker_roller) = milling_reach_check(
        &machines,
        Some(&roller),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check roller");
    assert!(blocker_roller.is_none(), "PT-010087 Setup 1 deep profile must use sacrificial carrier: {blocker_roller:?}");
    assert_eq!(reach_roller["placements"][0]["holding"], json!("vise"));
    assert!(reach_roller["placements"][0]["sacrificial_carrier_mm"].as_f64().unwrap_or(0.0) >= 5.0);
}

#[test]
fn setup1_raw_stock_ignores_populated_grip_outlines_unless_precut_blank() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();
    let ring = semicircle_ring_outline(55.0, 24);

    // Setup 1 from rectangular raw stock with populated grip_outlines still treats stock as rectangular raw stock.
    let setup1_raw = json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 115.0, "width": 65.0, "height": 8.0},
        "reach_mm": {"x": 115.0, "y": 65.0, "z": 8.0},
        "density_g_cm3": 8.9,
        "grip_outlines": [{"points": ring, "depth_mm": 8.0, "from": "same"}],
        "cut_regions": [
            {"box": [-57.5, 57.5, -32.5, 32.5], "divisible": true, "depth_mm": 8.0}
        ]
    });
    assert!(is_setup1_raw_stock(&setup1_raw));

    let (reach, blocker) = milling_reach_check(
        &machines,
        Some(&[setup1_raw]),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check setup1 raw with grip_outlines");
    assert!(blocker.is_none(), "Setup 1 raw stock must not fail on populated grip_outlines: {blocker:?}");
    assert_eq!(reach["placements"][0]["holding"], json!("vise"));

    // Explicit pre-cut blank is NOT raw stock.
    let precut = json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "stock_source": "laser_blank",
        "workpiece_mm": {"length": 115.0, "width": 65.0, "height": 8.0},
        "reach_mm": {"x": 115.0, "y": 65.0, "z": 8.0}
    });
    assert!(!is_setup1_raw_stock(&precut));
}

#[test]
fn pt009972_setup4_deep_jaw_zone_cut_falls_back_to_custom_fixture() {
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();
    let rect_outline = json!([[-10.0, -9.0], [10.0, -9.0], [10.0, 9.0], [-10.0, 9.0]]);

    // Exact PT-009972 (drain_pad, 316L) 4-setup geometry:
    // Setup 1..3 hold in vise; Setup 4 (<Y) has 17.4–20 mm deep cuts on shrunk 18 mm block
    // where standard vise jaws cannot grip 5 mm below the cut -> custom fixture, NOT cannot_reach.
    let setups = vec![
        json!({
            "rank": 1,
            "face": ">Z",
            "holding": "vise",
            "workpiece_mm": {"length": 24.0, "width": 22.0, "height": 20.0},
            "reach_mm": {"x": 24.0, "y": 22.0, "z": 14.0},
            "faced_mm": 2.0,
            "density_g_cm3": 8.0,
            "outlines": [{"points": rect_outline, "depth_mm": 14.0}],
            "cut_regions": [
                {"box": [-12.0, 12.0, -11.0, 11.0], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-12.0, 12.0, -11.0, -9.0], "depth_mm": 14.0, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-12.0, 12.0, 9.0, 11.0], "depth_mm": 14.0, "divisible": true, "tool_diameter_mm": 12.0}
            ]
        }),
        json!({
            "rank": 2,
            "face": ">X",
            "holding": "vise",
            "workpiece_mm": {"length": 22.0, "width": 20.0, "height": 24.0},
            "reach_mm": {"x": 9.73, "y": 9.73, "z": 10.01},
            "density_g_cm3": 8.0,
            "cut_regions": [
                {"box": [-4.865, 4.865, -3.503, 6.227], "depth_mm": 7.0, "divisible": false, "tool": {"diameter_mm": 6.0, "flute_mm": 18.0, "holder_diameter_mm": 50.0, "stickout_mm": 30.0}}
            ]
        }),
        json!({
            "rank": 3,
            "face": "<Z",
            "holding": "vise",
            "workpiece_mm": {"length": 24.0, "width": 22.0, "height": 20.0},
            "reach_mm": {"x": 24.0, "y": 22.0, "z": 12.01},
            "faced_mm": 3.275,
            "density_g_cm3": 8.0,
            "outlines": [{"points": rect_outline, "depth_mm": 6.5}],
            "cut_regions": [
                {"box": [-12.0, 12.0, -11.0, 11.0], "depth_mm": 3.275, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-6.4, 6.4, -6.4, 6.4], "depth_mm": 5.595, "divisible": false, "tool": {"diameter_mm": 12.8, "flute_mm": 88.2, "shank_diameter_mm": 12.8, "stickout_mm": 123.0}}
            ]
        }),
        json!({
            "rank": 4,
            "face": "<Y",
            "holding": "vise",
            "workpiece_mm": {"length": 24.0, "width": 20.0, "height": 22.0},
            "reach_mm": {"x": 24.0, "y": 14.957, "z": 20.0},
            "density_g_cm3": 8.0,
            "cut_regions": [
                {"box": [-3.975, 3.975, -6.499, -6.338], "depth_mm": 14.975, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-10.0, 10.0, -7.363, -6.338], "depth_mm": 20.0, "divisible": true, "tool_diameter_mm": 12.0},
                {"box": [-12.0, 12.0, -10.0, 4.957], "depth_mm": 17.401, "divisible": true, "tool_diameter_mm": 12.0}
            ]
        }),
    ];

    let (reach, blocker) = milling_reach_check(
        &machines,
        Some(&setups),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check PT-009972");
    assert!(blocker.is_none(), "PT-009972 Setup 4 must fall back to custom fixture, not block: {blocker:?}");
    assert_eq!(reach["status"], json!("fits"));
    let placements = reach["placements"].as_array().expect("placements");
    assert_eq!(placements.len(), 4);
    assert_eq!(placements[0]["holding"], json!("vise"));
    assert_eq!(placements[1]["holding"], json!("vise"));
    assert_eq!(placements[2]["holding"], json!("vise"));
    assert_eq!(placements[3]["holding"], json!("fixture"));
    assert_eq!(placements[3]["custom_fixture_review"], json!(true));
}

#[test]
fn issue_2307_pillar_perimeter_cut_clears_vise_or_fixture_while_face_mill_jaw_sweep_stays_blocked() {
    // Regression test for Issue #2307 (PT-009467 / PT-009468):
    // A 20 x 20 x 80.7 mm vertical pillar has a deep `finish_envelope` perimeter cut (76.7 mm)
    // whose cut_region box is expanded to [-16, 16, -16, 16] by Ø32 cutter radius.
    // Because it is a perimeter envelope cut (marked `perimeter_cut: true` and/or matching an
    // outline depth in `setup.outlines`), it must NOT falsely trigger `has_oversized_jaw_sweep`
    // and must fit cleanly under both assumed force (sacrificial carrier vise) and real program
    // force (custom fixture fallback).
    let machines = vec![vm11_machine_row()];
    let fixtures = vm11_fixtures();
    let pillar_outline = json!([[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]]);
    let pillar_setups = vec![
        json!({
            "rank": 1,
            "face": ">Z",
            "holding": "vise",
            "workpiece_mm": {"length": 20.0, "width": 20.0, "height": 80.7},
            "reach_mm": {"x": 20.0, "y": 20.0, "z": 76.7},
            "faced_mm": 2.0,
            "density_g_cm3": 8.0,
            "outlines": [{"points": pillar_outline, "depth_mm": 76.7}],
            "cut_regions": [
                {"box": [-10.0, 10.0, -10.0, 10.0], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 32.0},
                {"box": [-16.0, 16.0, -16.0, 16.0], "depth_mm": 76.7, "divisible": false, "perimeter_cut": true, "tool_diameter_mm": 32.0}
            ]
        }),
        json!({
            "rank": 2,
            "face": "<Z",
            "holding": "vise",
            "workpiece_mm": {"length": 20.0, "width": 20.0, "height": 80.7},
            "reach_mm": {"x": 20.0, "y": 20.0, "z": 10.0},
            "faced_mm": 2.0,
            "density_g_cm3": 8.0,
            "cut_regions": [
                {"box": [-10.0, 10.0, -10.0, 10.0], "depth_mm": 2.0, "divisible": true, "tool_diameter_mm": 32.0}
            ]
        }),
    ];

    // 1) Assumed force -> fits on vise with sacrificial carrier stock
    let (reach_assumed, blk_assumed) = milling_reach_check(
        &machines,
        Some(&pillar_setups),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check pillar assumed force");
    assert!(blk_assumed.is_none(), "pillar perimeter cut must not block assumed force: {blk_assumed:?}");
    assert_eq!(reach_assumed["status"], json!("fits"));
    assert_eq!(reach_assumed["placements"][0]["holding"], json!("vise"));

    // 2) Program force (1500 N side) -> falls back cleanly to custom fixture, NOT jaw-collision block
    let prog_forces = json!({"1": {"side_n": 1500.0, "lift_n": 500.0, "ap_mm": 4.0, "source": "program"}});
    let (reach_prog, blk_prog) = milling_reach_check(
        &machines,
        Some(&pillar_setups),
        Some(&fixtures),
        &json!({}),
        None,
        &prog_forces,
        &Value::Null,
    )
    .expect("milling_reach_check pillar program force");
    assert!(blk_prog.is_none(), "pillar perimeter cut must fall back to custom fixture under high force: {blk_prog:?}");
    assert_eq!(reach_prog["status"], json!("fits"));
    assert_eq!(reach_prog["placements"][0]["holding"], json!("fixture"));
    assert_eq!(reach_prog["placements"][0]["custom_fixture_review"], json!(true));

    // 3) Negative safety test (pt000264 class): genuine oversized non-perimeter Ø63 face-mill sweep
    //    across the full jaw zone (no `perimeter_cut`, no matching `outlines`) MUST remain strictly blocked!
    let unsafe_face_mill = vec![json!({
        "rank": 1,
        "face": ">Z",
        "holding": "vise",
        "workpiece_mm": {"length": 44.0, "width": 16.0, "height": 18.0},
        "reach_mm": {"x": 44.0, "y": 16.0, "z": 16.0},
        "faced_mm": 2.0,
        "density_g_cm3": 2.7,
        "cut_regions": [
            {"box": [-31.5, 31.5, -31.5, 31.5], "depth_mm": 16.0, "divisible": false, "tool_diameter_mm": 63.0}
        ]
    })];
    let (reach_unsafe, blk_unsafe) = milling_reach_check(
        &machines,
        Some(&unsafe_face_mill),
        Some(&fixtures),
        &json!({}),
        None,
        &Value::Null,
        &Value::Null,
    )
    .expect("milling_reach_check unsafe face mill");
    assert!(blk_unsafe.is_some(), "genuine oversized Ø63 face-mill jaw sweep MUST remain blocked");
    assert_eq!(reach_unsafe["status"], json!("cannot_reach"));
}


