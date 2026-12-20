//! Regression tests for stepped shafts with radial keyways opening flush into turning shoulders
//! (PT-003586 / PC-602_fan-shaft):
//!
//! 1. Annular turning shoulders whose rising smaller OD step carries a radial keyway must NEVER be
//!    misclassified as axial `slot_floor` features, so turning-target recovery preserves every OD
//!    step (`Ø19 -> Ø25 -> Ø30 -> Ø24`) instead of healing over them.
//! 2. Negative control: a true axial cross-slot cut all the way across a stepped shaft end flush
//!    with the shoulder (no radial keyway floor) must STILL be recognized as `slot_floor`.

use std::collections::BTreeSet;

use d2cnc_classifier::geometry_loader::load_step_geometry;
use d2cnc_lathe_cam::section_target::geometry_3d;
use d2cnc_lathe_cam::v1_engine::part_01::{
    _canonical_geometry, _find_axis, _nonturning_features, _turning_target,
};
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

fn cut_box(shape: &TopoDS_Shape, x0: f64, y0: f64, z0: f64, dx: f64, dy: f64, dz: f64) -> TopoDS_Shape {
    let mut bx = BRepPrimAPI_MakeBox::from_pnts(
        &gp_Pnt::new(x0, y0, z0),
        &gp_Pnt::new(x0 + dx, y0 + dy, z0 + dz),
    )
    .expect("box");
    let box_shape = bx.Shape().expect("box shape");
    let cut = BRepAlgoAPI_Cut::new(shape, &box_shape).expect("cut");
    cut.Shape().expect("cut shape")
}

#[test]
fn stepped_shaft_with_shoulder_flush_keyways_preserves_all_od_steps() {
    d2cnc_lathe_cam::init_runtime_hooks();
    // Exact stepped profile of PT-003586 (PC-602_fan-shaft):
    // z=0..45: Ø19 (R=9.5), z=45..177: Ø25 (R=12.5), z=177..191: Ø30 (R=15.0), z=191..218: Ø24 (R=12.0)
    let shaft = make_revolved_shape(&[
        (0.0, 0.0),
        (0.0, 9.5),
        (45.0, 9.5),
        (45.0, 12.5),
        (177.0, 12.5),
        (177.0, 15.0),
        (191.0, 15.0),
        (191.0, 12.0),
        (218.0, 12.0),
        (218.0, 0.0),
    ]);
    // Keyway 1 on Ø19 step: 6mm wide (x=-3..3), floor at y=-6.5, flush with shoulder z=45.
    let with_kw1 = cut_box(&shaft, -3.0, -14.0, -1.0, 6.0, 7.5, 46.0);
    // Keyway 2 on Ø24 step: 8mm wide (x=-4..4), floor at y=-8.0, flush with shoulder z=191.
    let final_part = cut_box(&with_kw1, -4.0, -16.0, 191.0, 8.0, 8.0, 28.0);

    let dir = temp_dir_guard("pt3586_regression").expect("temp_dir");
    let step_path = dir.path().join("fan_shaft.step");
    std::fs::write(&step_path, _step_bytes(&final_part).expect("step bytes")).expect("write step");

    let raw = load_step_geometry(&step_path, None).expect("load step");
    let axis = _find_axis(&raw, None).expect("find axis").expect("axis");
    let (canonical, _) = _canonical_geometry(&raw, &axis, false).expect("canonicalize");

    let nonturning = _nonturning_features(&canonical, &BTreeSet::new()).expect("nonturning");
    // Must recognize ONLY the 2 real radial keyways — never the 2 annular turning shoulders!
    assert_eq!(
        nonturning.len(),
        2,
        "expected exactly 2 radial keyway slots, got: {nonturning:#?}"
    );
    for feat in &nonturning {
        assert_eq!(
            feat.get("kind").and_then(|v| v.as_str()),
            Some("slot_floor"),
            "unexpected feature kind: {feat:#?}"
        );
    }

    let target = _turning_target(&canonical, &nonturning, &[])
        .expect("turning target recovery must preserve all 4 stepped diameters");
    let target_3d = geometry_3d(&target).expect("materialize 3D turning target");

    let mut cyl_dias: Vec<i64> = target_3d
        .face_features
        .iter()
        .filter(|f| f.surface_type == "cylinder" && f.orientation == 0)
        .filter_map(|f| f.radius.map(|r| (r * 2.0).round() as i64))
        .collect();
    cyl_dias.sort();
    cyl_dias.dedup();
    assert_eq!(
        cyl_dias,
        vec![19, 24, 25, 30],
        "turned target must preserve all 4 OD steps (Ø19, Ø24, Ø25, Ø30), got {cyl_dias:?}"
    );

    // Full end-to-end v1 lathe CAM job on the exact PT-003586 fan-shaft geometry:
    // verify that all 4 OD steps (Ø19, Ø24, Ø25, Ø30) appear in the lathe plan and the job verifies!
    let request: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": "turn_mill" },
        "material": {
            "class": "mild_steel",
            "grade": "1045",
            "iso_group": "P",
            "hardness_hb": 180.0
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
        "stock": {
            "form": "round_bar",
            "available_diameters_mm": [20.0, 25.0, 30.0, 32.0, 35.0, 40.0]
        },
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
            "internal_corners": { "policy": "allow_tool_radius" },
            "tailstock_centre_hole": { "policy": "keep" },
            "sharp_corners": { "relief_groove": false },
            "radial_allowance_mm": 1.0
        }
    }))
    .expect("request json");

    let step_str = step_path.to_string_lossy().to_string();
    let result = run_v1_job(&step_str, &request, None, None, None, None);
    let blockers = result
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let setups = result.get("setups").and_then(Value::as_array);
    let outside = result
        .get("section_profile")
        .and_then(|sp| sp.get("outside"))
        .and_then(Value::as_array);
    let uncovered = result.get("uncovered_features").and_then(Value::as_array);
    let blocker_codes: Vec<&str> = blockers
        .iter()
        .filter_map(|b| b.get("code").and_then(Value::as_str))
        .collect();
    assert_eq!(
        blocker_codes,
        vec!["milling_handoff_pending"],
        "turning NC must verify cleanly with only the 2 milled keyways handed off, got blockers={blockers:?}"
    );
    assert_eq!(uncovered.map_or(0, Vec::len), 2, "must hand off exactly 2 milled keyways");
    assert_eq!(
        setups.map_or(0, Vec::len),
        2,
        "stepped shaft with Ø24 behind Ø30 collar must plan Op 1 + Op 2 flip"
    );
    let setup2_wh = setups
        .and_then(|s| s.get(1))
        .and_then(|s| s.get("workholding"))
        .and_then(Value::as_object)
        .expect("setup 2 workholding");
    let s2_grip_d = setup2_wh
        .get("grip_diameter_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let s2_stick_out = setup2_wh
        .get("stick_out_mm")
        .and_then(Value::as_f64)
        .unwrap_or(999.0);
    assert!(
        (s2_grip_d - 25.0).abs() < 0.1,
        "Setup 2 on 218mm fan shaft must slide Ø19 end into spindle bore and grip Ø25 middle land, got grip_diameter_mm={s2_grip_d} ({setup2_wh:?})"
    );
    assert!(
        s2_stick_out < 55.0,
        "Setup 2 through-bore chucking must keep cantilever stick_out < 55mm (L/D < 2.3), got stick_out_mm={s2_stick_out} ({setup2_wh:?})"
    );
    assert_eq!(
        setup2_wh
            .get("soft_jaws")
            .and_then(|j| j.get("through_bore_clearance"))
            .and_then(Value::as_bool),
        Some(true),
        "Setup 2 soft jaws must flag through_bore_clearance=true"
    );
    let mut prof_dias: Vec<i64> = outside
        .into_iter()
        .flatten()
        .filter_map(|seg| seg.get("diameter_mm").and_then(Value::as_f64))
        .map(|d| d.round() as i64)
        .collect();
    prof_dias.sort();
    prof_dias.dedup();
    for expected_d in [19, 24, 25, 30] {
        assert!(
            prof_dias.contains(&expected_d),
            "turning section_profile.outside missing Ø{expected_d} mm step: got {prof_dias:?}"
        );
    }

    // Exact production PT-003586 configuration: exact 30mm as-supplied bar (`radial_allowance_mm: 0.0`),
    // tailstock centre hole kept, AND DIN 509 relief groove selected on the Ø19/Ø25 shoulder.
    // Setup 1's relief groove must carry into `setup1_target` so Setup 2 verifies with 0 uncut stock.
    let mut relief_req = request.clone();
    relief_req.insert(
        "corner_choices".to_string(),
        serde_json::json!([
            { "choice": "relief_groove", "feature_id": "profile:section:0:7" }
        ]),
    );
    if let Some(Value::Object(opts)) = relief_req.get_mut("options") {
        opts.insert("radial_allowance_mm".to_string(), Value::from(0.0));
        opts.insert("standard_reliefs".to_string(), Value::Bool(true));
        opts.insert("standard_centre_holes".to_string(), Value::Bool(true));
    }
    let relief_res = run_v1_job(&step_str, &relief_req, None, None, None, None);
    let relief_blockers = relief_res
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let relief_codes: Vec<&str> = relief_blockers
        .iter()
        .filter_map(|b| b.get("code").and_then(Value::as_str))
        .collect();
    assert_eq!(
        relief_codes,
        vec!["milling_handoff_pending"],
        "2-setup shaft with tailstock + Setup 1 relief groove must verify cleanly in Setup 2, got blockers={relief_blockers:?}"
    );
    let has_relief_change = relief_res
        .get("part_changes")
        .and_then(Value::as_array)
        .is_some_and(|arr| {
            arr.iter()
                .any(|c| c.get("kind").and_then(Value::as_str) == Some("relief_groove"))
        });
    assert!(
        has_relief_change,
        "test must actually exercise a Setup 1 DIN 509 relief groove: part_changes={:?}",
        relief_res.get("part_changes")
    );
    let relief_setups = relief_res
        .get("setups")
        .and_then(Value::as_array)
        .map_or(0, Vec::len);
    assert_eq!(
        relief_setups, 2,
        "2-setup shaft with Setup 1 relief groove must emit both Op 1 and Op 2 setups"
    );

    // SS 304 stainless steel with ONLY stocked left-hand BTJNL 2525-M16 + TNMG160404-SS in
    // `tooling.inventory` (and ONLY `od_face_tnmg_stainless` in `spares` — matching live D2O):
    // Design2CNC must dynamically synthesize OD roughing + OD finishing from inventory and verify
    // cleanly in Tier 1 (OWNED) with ZERO procured tools!
    let mut ss_req = relief_req.clone();
    ss_req.insert(
        "material".to_string(),
        serde_json::json!({
            "class": "stainless_steel",
            "grade": "304",
            "iso_group": "M",
            "hardness_hb": 201.0
        }),
    );
    ss_req.insert(
        "tooling".to_string(),
        serde_json::json!({
            "stations": [],
            "spares": [
                {
                    "role": "face", "tool_key": "od_face_tnmg_stainless",
                    "assembly_id": "od_face_tnmg_stainless", "holder_iso": "BTJNL 2525-M16",
                    "insert_iso": "TNMG160404", "hand": "L", "nose_radius_mm": 0.4, "tip_direction": 3
                },
                {
                    "role": "part_off", "tool_key": "partoff_mgmn", "assembly_id": "partoff_mgmn",
                    "holder_iso": "AFQCR 2525", "insert_iso": "MGMN300", "hand": "N",
                    "width_mm": 3.0, "max_depth_mm": 20.0, "nose_radius_mm": 0.2
                },
                {
                    "role": "groove_od", "tool_key": "groove_mgmn", "assembly_id": "groove_mgmn",
                    "holder_iso": "AFQCR 2525", "insert_iso": "MGMN300", "hand": "N",
                    "width_mm": 3.0, "max_depth_mm": 20.0, "nose_radius_mm": 0.2
                },
                {
                    "role": "centre_drill", "tool_key": "centre_drill_a2",
                    "assembly_id": "centre_drill_a2", "holder_iso": "A2X5 CENTRE DRILL",
                    "diameter_mm": 2.0, "max_depth_mm": 4.0
                }
            ],
            "not_available": [],
            "inventory": {
                "holders": [
                    {
                        "item_id": "d2220c2c-d099-44ad-a6e9-1fb6b4beeb8b",
                        "type_id": "17ebdf0b-7d61-447b-b4fd-6abdd367b5c0",
                        "category": "turning_holder",
                        "iso_code": "BTJNL 2525-M16",
                        "quantity": 1,
                        "specs": {
                            "hand": "L",
                            "iso_code": "BTJNL 2525-M16",
                            "shank_mm": 25,
                            "insert_iso_code": "TNMG1604"
                        }
                    },
                    {
                        "item_id": "935cac79-8540-474a-9f5a-633dd78b4629",
                        "type_id": "f97d260d-fd90-48a3-a0b9-1b009fd2580d",
                        "category": "grooving_holder",
                        "iso_code": "AFQCR 2525",
                        "quantity": 1,
                        "specs": { "iso_code": "AFQCR 2525", "shank_mm": 25 }
                    }
                ],
                "inserts": [
                    {
                        "item_id": "c6cea092-39aa-4131-9c0a-8f8235ecb109",
                        "type_id": "b8f616e8-1db7-45e1-86e0-19e24e19d9a1",
                        "category": "turning_insert",
                        "iso_code": "TNMG160404",
                        "grade": "PC9030",
                        "quantity": 10,
                        "catalogue_id": "turning_insert:tnmg160404-m",
                        "specs": {
                            "grade": "PC9030",
                            "iso_code": "TNMG160404",
                            "application": "M (stainless)",
                            "chipbreaker": "HS",
                            "cutting_edges": 6,
                            "nose_radius_mm": 0.4
                        }
                    },
                    {
                        "item_id": "ca0a38a9-6b4f-4f4a-9452-a330fe8f6a95",
                        "type_id": "6138cf51-e50c-4cb6-becc-177fa08335e3",
                        "category": "turning_insert",
                        "iso_code": "MGMN300",
                        "grade": "T15H",
                        "quantity": 10,
                        "specs": { "iso_code": "MGMN300", "nose_radius_mm": 0.2 }
                    }
                ],
                "tools": [],
                "built": []
            }
        }),
    );
    let ss_res = run_v1_job(&step_str, &ss_req, None, None, None, None);
    let ss_blockers: Vec<&str> = ss_res
        .get("blockers")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|b| b.get("code").and_then(Value::as_str))
        .collect();
    assert_eq!(
        ss_blockers,
        vec!["milling_handoff_pending"],
        "SS 304 shaft with stocked BTJNL/TNMG160404-SS in tooling.inventory must verify cleanly, got blockers={:?}",
        ss_res.get("blockers")
    );
    let ss_procure = ss_res
        .get("tools_to_procure")
        .and_then(Value::as_array)
        .map_or(0, Vec::len);
    assert_eq!(
        ss_procure, 0,
        "SS 304 shaft with stocked BTJNL/TNMG160404-SS in tooling.inventory must require 0 procured tools, got {:?}",
        ss_res.get("tools_to_procure")
    );
    let ss_tier = ss_res
        .get("tool_availability")
        .and_then(|ta| ta.get("tier_used"))
        .and_then(Value::as_i64)
        .unwrap_or(99);
    assert_eq!(
        ss_tier, 1,
        "SS 304 shaft must use Tier 1 (OWNED) stocked tools, got tier_used={ss_tier} ({:?})",
        ss_res.get("tool_availability")
    );

    // Production order case: tight fixed_diameter_mm = 31.0 mm bar (0.5 mm radial allowance over Ø30 collar)
    // in SS 304 (ISO M) with R0.2 finishing insert, 3 mm MGMN parting blade, Setup 1 relief groove, and kept centre hole.
    let mut fixed31_req = relief_req.clone();
    fixed31_req.insert(
        "material".to_string(),
        serde_json::json!({ "class": "stainless", "grade": "304", "iso_group": "M", "hardness_hb": 201.0 }),
    );
    if let Some(Value::Object(stock)) = fixed31_req.get_mut("stock") {
        stock.insert("fixed_diameter_mm".to_string(), Value::from(31.0));
        stock.insert("radial_allowance_mm".to_string(), Value::from(0.0));
    }
    if let Some(Value::Object(tooling)) = fixed31_req.get_mut("tooling") {
        if let Some(Value::Array(stations)) = tooling.get_mut("stations") {
            for t in stations.iter_mut() {
                if t.get("role").and_then(Value::as_str) == Some("od_finish") {
                    if let Some(obj) = t.as_object_mut() {
                        obj.insert("insert_iso".to_string(), Value::from("VBMT160402"));
                        obj.insert("nose_radius_mm".to_string(), Value::from(0.2));
                    }
                }
            }
        }
    }
    let fixed31_res = run_v1_job(&step_str, &fixed31_req, None, None, None, None);
    let fixed31_blockers = fixed31_res
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let fixed31_codes: Vec<&str> = fixed31_blockers
        .iter()
        .filter_map(|b| b.get("code").and_then(Value::as_str))
        .collect();
    assert_eq!(
        fixed31_codes,
        vec!["milling_handoff_pending"],
        "tight Ø31mm fixed bar in SS 304 must verify cleanly through parting + Setup 2, got blockers={fixed31_blockers:?}"
    );
    let fixed31_setups = fixed31_res
        .get("setups")
        .and_then(Value::as_array)
        .map_or(0, Vec::len);
    assert_eq!(
        fixed31_setups, 2,
        "tight Ø31mm fixed bar in SS 304 must emit both Op 1 and Op 2 setups"
    );

    // Production-mode verification (full 2-setup replay + parting separation + Setup 2 flip +
    // independent NC replay): must stay on the 2D meridian fast path and complete well under
    // the 180s worker timeout rather than falling back to per-move 3D solid booleans in Setup 2.
    let mut prod_req = fixed31_req.clone();
    prod_req.insert(
        "client_ref".to_string(),
        serde_json::json!({ "purpose": "production" }),
    );
    let t0 = std::time::Instant::now();
    let step_for_thread = step_str.clone();
    let prod_res = std::thread::Builder::new()
        .name("prod-fixed31-2setup".to_string())
        .stack_size(16 * 1024 * 1024)
        .spawn(move || run_v1_job(&step_for_thread, &prod_req, None, None, None, None))
        .expect("spawn production-mode test thread")
        .join()
        .expect("join production-mode test thread");
    let prod_elapsed = t0.elapsed().as_secs_f64();
    let stats = d2cnc_lathe_cam::meridian_replay::stats_snapshot();
    let prod_blockers = prod_res
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let prod_codes: Vec<&str> = prod_blockers
        .iter()
        .filter_map(|b| b.get("code").and_then(Value::as_str))
        .collect();
    assert_eq!(
        prod_codes,
        vec!["milling_handoff_pending"],
        "production-mode tight Ø31mm fixed bar in SS 304 must verify cleanly through parting + Setup 2 + independent NC replay, got blockers={prod_blockers:?}"
    );
    let prod_setups = prod_res
        .get("setups")
        .and_then(Value::as_array)
        .map_or(0, Vec::len);
    assert_eq!(
        prod_setups, 2,
        "production-mode tight Ø31mm fixed bar must emit both Op 1 and Op 2 setups"
    );
    assert_eq!(
        stats.get("no_section").and_then(Value::as_i64).unwrap_or(0),
        0,
        "production 2-setup parting + flip must keep 2D meridian section across Setup 2 (no 3D fallback), stats={stats:?}"
    );
    #[cfg(not(debug_assertions))]
    assert!(
        prod_elapsed < 120.0,
        "production-mode 2-setup verification took {prod_elapsed:.2}s (expected < 120s; stats={stats:?})"
    );
    let _ = prod_elapsed;
}

#[test]
fn true_axial_cross_slot_flush_with_shoulder_is_still_recognized_as_slot_floor() {
    // Negative control: Ø30 base (z=0..20) + Ø20 boss (z=20..35) with a 6mm wide cross-slot
    // cut ALL THE WAY ACROSS the Ø20 boss right down to z=20 (no radial keyway floor).
    let base = make_revolved_shape(&[
        (0.0, 0.0),
        (0.0, 15.0),
        (20.0, 15.0),
        (20.0, 10.0),
        (35.0, 10.0),
        (35.0, 0.0),
    ]);
    let slotted = cut_box(&base, -3.0, -12.0, 20.0, 6.0, 24.0, 16.0);

    let dir = temp_dir_guard("axial_cross_slot_neg").expect("temp_dir");
    let step_path = dir.path().join("cross_slot.step");
    std::fs::write(&step_path, _step_bytes(&slotted).expect("step bytes")).expect("write step");

    let raw = load_step_geometry(&step_path, None).expect("load step");
    let axis = _find_axis(&raw, None).expect("find axis").expect("axis");
    let (canonical, _) = _canonical_geometry(&raw, &axis, false).expect("canonicalize");

    let nonturning = _nonturning_features(&canonical, &BTreeSet::new()).expect("nonturning");
    assert!(
        nonturning
            .iter()
            .any(|f| f.get("kind").and_then(|v| v.as_str()) == Some("slot_floor")),
        "true axial cross-slot flush with shoulder must still be recognized as slot_floor: {nonturning:#?}"
    );
}
