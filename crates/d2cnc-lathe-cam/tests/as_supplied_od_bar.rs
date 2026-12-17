//! End-to-end tests for turning with `radial_allowance_mm = 0.0` (exact-diameter raw bar stock
//! when the customer marks the largest OD as "Leave as-supplied") and `radial_allowance_mm = 1.0`.

use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
use d2cnc_lathe_cam::v1_engine::temp_dir_guard;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeBox, BRepPrimAPI_MakeRevol};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
use serde_json::{Map as JsonMap, Value};

fn make_revolved_shape(section_zr: &[(f64, f64)]) -> TopoDS_Shape {
    let mut poly = BRepBuilderAPI_MakePolygon::new();
    for &(z, r) in section_zr {
        poly.Add(&gp_Pnt::new(r, 0.0, z)).expect("add pt");
    }
    poly.Close().expect("close poly");
    let wire = poly.Wire().expect("wire");
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire, true)
        .expect("face")
        .Face()
        .expect("face shape");
    let axis = gp_Ax1::new(
        &gp_Pnt::new(0.0, 0.0, 0.0),
        &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
    );
    let mut revol =
        BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, true).expect("revol");
    revol.Shape().expect("revolved shape")
}

fn write_shape_step(
    label: &str,
    shape: &TopoDS_Shape,
) -> (d2cnc_lathe_cam::v1_engine::TempDirGuard, String) {
    let dir = temp_dir_guard(label).expect("temp_dir_guard");
    let bytes = _step_bytes(shape).expect("export STEP");
    let step_path = dir.path().join(format!("{label}.step"));
    std::fs::write(&step_path, bytes).expect("write STEP");
    let step_str = step_path.to_string_lossy().to_string();
    (dir, step_str)
}

fn shaft_request(radial_allowance_mm: f64, fixed_diameter_mm: Option<f64>) -> JsonMap<String, Value> {
    let mut stock = serde_json::json!({
        "form": "round_bar",
        "available_diameters_mm": [20.0, 25.0, 28.0, 30.0, 32.0, 35.0, 40.0],
        "radial_allowance_mm": radial_allowance_mm
    });
    if let Some(d) = fixed_diameter_mm {
        stock["fixed_diameter_mm"] = Value::from(d);
    }
    serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": "turning" },
        "material": {
            "class": "carbon_steel",
            "grade": "1045",
            "iso_group": "P",
            "hardness_hb": 201.0
        },
        "tooling": {
            "stations": [
                {
                    "station": 1, "offset_number": 1, "role": "od_rough",
                    "tool_key": "od_rough_cnmg_steel", "assembly_id": "od_rough_cnmg_steel",
                    "holder_iso": "MCBNR 2525", "insert_iso": "CNMG120408",
                    "hand": "R", "nose_radius_mm": 0.8, "tip_direction": 3
                },
                {
                    "station": 2, "offset_number": 2, "role": "od_finish",
                    "tool_key": "od_finish_vbmt", "assembly_id": "od_finish_vbmt",
                    "holder_iso": "SVUBR 2525-M16", "insert_iso": "VBMT160404",
                    "hand": "R", "nose_radius_mm": 0.4, "tip_direction": 3
                },
                {
                    "station": 3, "offset_number": 3, "role": "part_off",
                    "tool_key": "partoff_mgmn", "assembly_id": "partoff_mgmn",
                    "holder_iso": "AFQCR 2525", "insert_iso": "MGMN300",
                    "hand": "N", "width_mm": 3.0, "max_depth_mm": 20.0,
                    "nose_radius_mm": 0.2, "tip_direction": 3
                },
                {
                    "station": 4, "offset_number": 4, "role": "groove_od",
                    "tool_key": "groove_tdc_external", "assembly_id": "groove_tdc_external",
                    "holder_iso": "TTER/L 2525 T22", "insert_iso": "TDC3",
                    "hand": "L", "width_mm": 3.0, "max_depth_mm": 5.0,
                    "nose_radius_mm": 0.2, "tip_direction": 3
                }
            ],
            "spares": [
                {
                    "role": "centre_drill", "tool_key": "centre_drill_a2",
                    "assembly_id": "centre_drill_a2", "holder_iso": "A2X5 CENTRE DRILL",
                    "diameter_mm": 2.0, "max_depth_mm": 4.0
                }
            ],
            "not_available": []
        },
        "stock": stock,
        "options": {
            "tool_fallback": { "catalogue": true },
            "layout": {
                "insert_faces": "up",
                "headstock_side": "left",
                "turret_position": "rear",
                "turning_spindle_direction": "M04"
            },
            "tailstock": {
                "taper": "MT-4",
                "present": true,
                "centre_type": "live",
                "tailstock_stop_s": 60.0,
                "centre_point_length_mm": 40.0,
                "centre_body_diameter_mm": 60.0,
                "quill_pressure_adjustable": false,
                "max_slenderness_chuck_only": 4.0,
                "max_slenderness_with_tailstock": 20.0
            },
            "chuck": {
                "jaw_sets": ["hard", "soft"],
                "jaw_count": 3,
                "clamp_force_kn": 60.0,
                "min_grip_length_mm": 20.0,
                "grip_ranges": [
                    { "kind": "soft_s", "min_diameter_mm": 10.0, "max_diameter_mm": 83.0 }
                ],
                "soft_jaw_blank": { "material": "mild_steel", "height_mm": 40.0, "length_mm": 50.0 },
                "reclamp_s": 120.0,
                "work_zero_s": 180.0
            },
            "turret": {
                "stations": 8,
                "tool_side": "x_positive",
                "insert_change_s": 120.0,
                "external_shank_mm": [25.0, 25.0],
                "max_boring_bar_od_mm": 40.0
            },
            "sockets": [
                { "id": "LML-40-08", "bore_mm": 8.0, "outer_diameter_mm": 40.0 }
            ]
        }
    }))
    .expect("shaft_request")
}

#[test]
fn single_setup_stepped_shaft_uses_exact_30mm_bar_when_radial_allowance_is_zero() {
    d2cnc_lathe_cam::init_runtime_hooks();
    // Ø30 mm base × 40 mm + Ø24 mm step × 25 mm + Ø18 mm nose × 15 mm (total L = 80 mm).
    let shape = make_revolved_shape(&[
        (0.0, 0.0),
        (0.0, 15.0),
        (40.0, 15.0),
        (40.0, 12.0),
        (65.0, 12.0),
        (65.0, 9.0),
        (80.0, 9.0),
        (80.0, 0.0),
    ]);
    let (_dir, step_path) = write_shape_step("as_supplied_od_single", &shape);

    // 1. With radial_allowance_mm = 0.0: selects Ø30 mm bar and verifies cleanly.
    let req0 = shaft_request(0.0, None);
    let res0 = run_v1_job(&step_path, &req0, None, None, None, None);
    assert_eq!(
        res0["verdict"], "verified",
        "expected verified verdict with 0 mm radial allowance, got blockers={:?}",
        res0["blockers"]
    );
    assert_eq!(res0["stock"]["diameter_mm"].as_f64(), Some(30.0));

    // 2. With radial_allowance_mm = 1.0: selects Ø32 mm bar and verifies cleanly.
    let req1 = shaft_request(1.0, None);
    let res1 = run_v1_job(&step_path, &req1, None, None, None, None);
    assert_eq!(
        res1["verdict"], "verified",
        "expected verified verdict with 1 mm radial allowance, got blockers={:?}",
        res1["blockers"]
    );
    assert_eq!(res1["stock"]["diameter_mm"].as_f64(), Some(32.0));

    // 3. Negative control: fixed Ø28 mm stock for Ø30 mm shaft must still block.
    let req_small = shaft_request(0.0, Some(28.0));
    let res_small = run_v1_job(&step_path, &req_small, None, None, None, None);
    assert_eq!(res_small["verdict"], "blocked");
}

#[test]
fn double_ended_shaft_like_fan_shaft_uses_exact_30mm_bar_when_radial_allowance_is_zero() {
    d2cnc_lathe_cam::init_runtime_hooks();
    // Ø30 mm central barrel with stepped ends on BOTH sides (forces 2 setups, total L = 160 mm).
    let shape = make_revolved_shape(&[
        (0.0, 0.0),
        (0.0, 10.0),
        (35.0, 10.0),
        (35.0, 15.0),
        (120.0, 15.0),
        (120.0, 12.5),
        (160.0, 12.5),
        (160.0, 0.0),
    ]);
    let (_dir, step_path) = write_shape_step("as_supplied_od_double_ended", &shape);

    let req = shaft_request(0.0, None);
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    assert_eq!(
        res["verdict"], "verified",
        "expected verified verdict on 2-setup shaft with 0 mm radial allowance, got blockers={:?}",
        res["blockers"]
    );
    assert_eq!(res["stock"]["diameter_mm"].as_f64(), Some(30.0));
}

#[test]
fn slender_218mm_turn_mill_fan_shaft_with_keyway_uses_exact_30mm_bar_when_radial_allowance_is_zero() {
    d2cnc_lathe_cam::init_runtime_hooks();
    // Slender 218 mm fan shaft (L/D > 4 -> tailstock) with Ø30 mm central barrel, stepped ends,
    // and a milled flat/keyway (turn_mill family, matching PT-003586).
    let base = make_revolved_shape(&[
        (0.0, 0.0),
        (0.0, 12.5),
        (40.0, 12.5),
        (40.0, 15.0),
        (170.0, 15.0),
        (170.0, 12.5),
        (218.0, 12.5),
        (218.0, 0.0),
    ]);
    // Cut a milled keyway flat on the front stepped section.
    let keyway = BRepPrimAPI_MakeBox::from_pnts(
        &gp_Pnt::new(-4.0, 9.0, 180.0),
        &gp_Pnt::new(4.0, 15.0, 212.0),
    )
    .expect("keyway box")
    .Shape()
    .expect("keyway shape");
    let shape = BRepAlgoAPI_Cut::new(&base, &keyway)
        .expect("cut keyway")
        .Shape()
        .expect("shaft with keyway");
    let (_dir, step_path) = write_shape_step("as_supplied_od_slender_turn_mill", &shape);

    let mut req = shaft_request(0.0, None);
    req.insert("routing".to_string(), serde_json::json!({ "family": "turn_mill" }));
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    assert_eq!(res["stock"]["diameter_mm"].as_f64(), Some(30.0));
    let blockers = res["blockers"].as_array().cloned().unwrap_or_default();
    let has_od_stock_blocker = blockers.iter().any(|b| {
        b.get("reason").and_then(Value::as_str) == Some("od_stock_does_not_contain_profile")
            || b.get("code").and_then(Value::as_str) == Some("turning_geometry_unresolved")
    });
    assert!(
        !has_od_stock_blocker,
        "slender 218 mm turn_mill shaft with 0 mm radial allowance must not fail with od_stock_does_not_contain_profile: blockers={blockers:?}"
    );
    // Turning step must succeed (either fully verified or only handing off milled keyway).
    let non_handoff_blockers: Vec<&Value> = blockers
        .iter()
        .filter(|b| {
            !matches!(
                b.get("code").and_then(Value::as_str),
                Some("feature_not_turnable" | "milling_handoff_pending")
            )
        })
        .collect();
    assert!(
        non_handoff_blockers.is_empty(),
        "expected only milling handoff (no turning blockers), got {non_handoff_blockers:?}"
    );
}
