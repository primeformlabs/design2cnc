//! Regression tests for primeformlabs/d2o#2360:
//! 1. Cross-turret physical equivalence during station assignment: `groove_mgmn` matches mounted
//!    equivalent `partoff_mgmn` on T2 (AFQCR 2525 + MGMN300) and stays on T2 without displacing
//!    another station or dragging `partoff_mgmn` off T2.
//! 2. Prefer insert-only swaps over full-holder swaps: when all 8 turret stations are occupied and
//!    `od_face_tnmg_stainless` (`BTJNL 2525-M16` + `TNMG160404` stainless) is needed, assign it to
//!    a station already holding `BTJNL 2525-M16` (T3 `od_face_tnmg_aluminium`, same holder + same
//!    insert ISO `TNMG160404`, or T5 `od_face_tnmg_steel`) instead of displacing unrelated T1
//!    (`thread_ext_ag55`, `SER 2525-M16`).

use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
use d2cnc_lathe_cam::v1_engine::temp_dir_guard;
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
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

#[test]
fn issue_2360_keeps_equivalent_mgmn_on_t2_and_prefers_btjnl_insert_only_swap_over_t1() {
    d2cnc_lathe_cam::init_runtime_hooks();

    // Stepped 304 stainless shaft with an external groove requiring groove_mgmn + partoff_mgmn
    // + od_face_tnmg_stainless + centre_drill_a2 (matching Order 261217003 / PC-602_fan-shaft).
    let shaft = make_revolved_shape(&[
        (0.0, 0.0),
        (0.0, 9.5),
        (45.0, 9.5),
        (45.0, 12.5),
        (110.0, 12.5),
        (110.0, 10.0),
        (114.0, 10.0),
        (114.0, 12.5),
        (177.0, 12.5),
        (177.0, 15.0),
        (191.0, 15.0),
        (191.0, 12.0),
        (218.0, 12.0),
        (218.0, 0.0),
    ]);

    let dir = temp_dir_guard("issue_2360_turret").expect("temp_dir");
    let step_path = dir.path().join("fan_shaft_304.step");
    std::fs::write(&step_path, _step_bytes(&shaft).expect("step bytes")).expect("write step");

    // Exact live LOKESH-TL460 turret (T1..T8) + inventory from primeformlabs/d2o#2360.
    let request: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "production" },
        "routing": { "family": "cnc_turning" },
        "material": {
            "class": "stainless_steel",
            "grade": "304",
            "iso_group": "M",
            "hardness_hb": 201.0
        },
        "tooling": {
            "stations": [
                {
                    "station": 1, "offset_number": 1, "role": "thread_od",
                    "tool_key": "thread_ext_ag55", "assembly_id": "thread_ext_ag55",
                    "holder_iso": "SER 2525-M16", "insert_iso": "16ER AG55",
                    "holder_tool_master_id": "616d0340-d072-4aca-ad79-120a2dff9a1f",
                    "insert_tool_master_id": "713bcd0b-126c-4ed8-9c3d-1589ab25c275",
                    "hand": "R", "pitch_range": [0.5, 3.0], "profile_angle": 55.0,
                    "nose_radius_mm": 0.05, "tip_direction": 3
                },
                {
                    "station": 2, "offset_number": 2, "role": "part_off",
                    "tool_key": "partoff_mgmn", "assembly_id": "partoff_mgmn",
                    "holder_iso": "AFQCR 2525", "insert_iso": "MGMN300",
                    "holder_tool_master_id": "f97d260d-fd90-48a3-a0b9-1b009fd2580d",
                    "insert_tool_master_id": "9ba73f7a-e4e2-401a-85d3-f83d4952b085",
                    "equivalent_assembly_ids": ["groove_mgmn"],
                    "hand": "N", "width_mm": 3.0, "max_depth_mm": 20.0,
                    "nose_radius_mm": 0.2, "tip_direction": 3
                },
                {
                    "station": 3, "offset_number": 3, "role": "face",
                    "tool_key": "od_face_tnmg_aluminium", "assembly_id": "od_face_tnmg_aluminium",
                    "holder_iso": "BTJNL 2525-M16", "insert_iso": "TNMG160404",
                    "holder_tool_master_id": "17ebdf0b-7d61-447b-b4fd-6abdd367b5c0",
                    "insert_tool_master_id": "a3627abd-ae2f-4dfd-9b67-79b9a1458b1f",
                    "hand": "L", "nose_radius_mm": 0.4, "tip_direction": 3
                },
                {
                    "station": 4, "offset_number": 4, "role": "groove_od",
                    "tool_key": "groove_tdc_external", "assembly_id": "groove_tdc_external",
                    "holder_iso": "TTER/L 2525 T22", "insert_iso": "TDC3",
                    "holder_tool_master_id": "a6230def-6644-4319-8b6a-36a19d3182de",
                    "insert_tool_master_id": "cf12c645-af8c-44ed-a978-7962e3c3e78c",
                    "hand": "L", "width_mm": 3.0, "max_depth_mm": 5.0,
                    "nose_radius_mm": 0.2, "tip_direction": 3
                },
                {
                    "station": 5, "offset_number": 5, "role": "face",
                    "tool_key": "od_face_tnmg_steel", "assembly_id": "od_face_tnmg_steel",
                    "holder_iso": "BTJNL 2525-M16", "insert_iso": "TNMG160408",
                    "holder_tool_master_id": "17ebdf0b-7d61-447b-b4fd-6abdd367b5c0",
                    "insert_tool_master_id": "a7789939-07fa-4e37-ac79-8d16a34097f9",
                    "hand": "L", "nose_radius_mm": 0.8, "tip_direction": 3
                },
                {
                    "station": 6, "offset_number": 6, "role": "bore",
                    "tool_key": "bore_ccmt06_d12", "assembly_id": "bore_ccmt06_d12",
                    "holder_iso": "SCLCL-06 D12", "insert_iso": "CCMT060204",
                    "holder_tool_master_id": "25a7247b-9cd1-4571-bed3-89a96fca6d7b",
                    "insert_tool_master_id": "8f410887-1c3d-4e3b-858e-fe1d1df46bd6",
                    "hand": "L", "min_bore_mm": 16.0, "shank_diameter_mm": 12.0,
                    "nose_radius_mm": 0.4, "tip_direction": 2
                },
                {
                    "station": 7, "offset_number": 7, "role": "thread_id",
                    "tool_key": "thread_int_sinr016_ag55", "assembly_id": "thread_int_sinr016_ag55",
                    "holder_iso": "SINR 016-M16", "insert_iso": "16IR AG55",
                    "holder_tool_master_id": "0e979bae-533d-4784-a22c-8f4507819637",
                    "insert_tool_master_id": "e2d4fed6-a35e-41ec-bf4e-526b46ebd36e",
                    "hand": "R", "min_bore_mm": 20.0, "shank_diameter_mm": 16.0,
                    "pitch_range": [0.5, 3.0], "profile_angle": 55.0,
                    "nose_radius_mm": 0.05, "tip_direction": 2
                },
                {
                    "station": 8, "offset_number": 8, "role": "centre_drill",
                    "tool_key": "centre_drill_a2", "assembly_id": "centre_drill_a2",
                    "holder_iso": "A2X5 CENTRE DRILL",
                    "holder_tool_master_id": "8851ded3-24ec-4c34-a0b8-99274546754b",
                    "diameter_mm": 2.0, "max_depth_mm": 4.0
                }
            ],
            "spares": [
                {
                    "role": "groove_od", "tool_key": "groove_mgmn", "assembly_id": "groove_mgmn",
                    "holder_iso": "AFQCR 2525", "insert_iso": "MGMN300",
                    "holder_tool_master_id": "f97d260d-fd90-48a3-a0b9-1b009fd2580d",
                    "insert_tool_master_id": "9ba73f7a-e4e2-401a-85d3-f83d4952b085",
                    "equivalent_assembly_ids": ["partoff_mgmn"],
                    "hand": "N", "width_mm": 3.0, "max_depth_mm": 20.0,
                    "nose_radius_mm": 0.2, "tip_direction": 3
                },
                {
                    "role": "face", "tool_key": "od_face_tnmg_stainless", "assembly_id": "od_face_tnmg_stainless",
                    "holder_iso": "BTJNL 2525-M16", "insert_iso": "TNMG160404",
                    "holder_tool_master_id": "17ebdf0b-7d61-447b-b4fd-6abdd367b5c0",
                    "insert_tool_master_id": "b8f616e8-1db7-45e1-86e0-19e24e19d9a1",
                    "hand": "L", "nose_radius_mm": 0.4, "tip_direction": 3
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
                        "quantity": 3,
                        "specs": {"hand": "L", "shank_mm": 25, "insert_iso_code": "TNMG1604"}
                    },
                    {
                        "item_id": "935cac79-8540-474a-9f5a-633dd78b4629",
                        "type_id": "f97d260d-fd90-48a3-a0b9-1b009fd2580d",
                        "category": "parting_grooving_holder",
                        "iso_code": "AFQCR 2525",
                        "quantity": 1,
                        "specs": {"hand": "N", "shank_mm": 25, "insert_iso_code": "MGMN300"}
                    },
                    {
                        "item_id": "64bdbe39-a935-4347-9e2b-c45c4ef57fd2",
                        "type_id": "8851ded3-24ec-4c34-a0b8-99274546754b",
                        "category": "centre_drill",
                        "iso_code": "A2X5 CENTRE DRILL",
                        "quantity": 1,
                        "specs": {"diameter_mm": 2.0}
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
                        "specs": {"application": "M (stainless)", "nose_radius_mm": 0.4}
                    },
                    {
                        "item_id": "ca0a38a9-6b4f-4f4a-9452-a330fe8f6a95",
                        "type_id": "9ba73f7a-e4e2-401a-85d3-f83d4952b085",
                        "category": "grooving_insert",
                        "iso_code": "MGMN300",
                        "grade": "T15H",
                        "quantity": 10,
                        "specs": {"width_mm": 3.0, "nose_radius_mm": 0.2}
                    }
                ],
                "tools": [
                    {
                        "item_id": "64bdbe39-a935-4347-9e2b-c45c4ef57fd2",
                        "type_id": "8851ded3-24ec-4c34-a0b8-99274546754b",
                        "category": "centre_drill",
                        "quantity": 1,
                        "specs": {"diameter_mm": 2.0}
                    }
                ],
                "built": [
                    { "assembly_id": "thread_ext_ag55", "holder_item_id": null, "station": 1 },
                    { "assembly_id": "partoff_mgmn", "holder_item_id": null, "station": 2 },
                    { "assembly_id": "od_face_tnmg_aluminium", "holder_item_id": null, "station": 3 },
                    { "assembly_id": "groove_tdc_external", "holder_item_id": null, "station": 4 },
                    { "assembly_id": "od_face_tnmg_steel", "holder_item_id": null, "station": 5 },
                    { "assembly_id": "bore_ccmt06_d12", "holder_item_id": null, "station": 6 },
                    { "assembly_id": "thread_int_sinr016_ag55", "holder_item_id": null, "station": 7 },
                    { "assembly_id": "centre_drill_a2", "holder_item_id": null, "station": 8 }
                ]
            }
        },
        "stock": {
            "form": "round_bar",
            "available_diameters_mm": [32.0, 35.0, 40.0]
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
    let tools = result
        .get("tools")
        .and_then(Value::as_array)
        .expect("result.tools array");
    assert!(!tools.is_empty(), "expected non-empty result.tools: {result:?}");

    let station_of = |aid: &str| -> Option<i64> {
        tools.iter().find_map(|t| {
            let a = t.get("assembly_id").and_then(Value::as_str);
            let tk = t.get("tool_key").and_then(Value::as_str);
            if a == Some(aid) || tk == Some(aid) {
                t.get("station").and_then(Value::as_i64)
            } else {
                None
            }
        })
    };

    // 1. centre_drill_a2 stays mounted on T8.
    if let Some(cd_st) = station_of("centre_drill_a2") {
        assert_eq!(cd_st, 8, "centre_drill_a2 must stay on T8: {tools:?}");
    }

    // 2. Both groove_mgmn and partoff_mgmn MUST stay on T2 (mounted equivalent AFQCR 2525 + MGMN300).
    let groove_st = station_of("groove_mgmn");
    let partoff_st = station_of("partoff_mgmn");
    assert!(
        groove_st.is_some() || partoff_st.is_some(),
        "expected MGMN groove or partoff tool in plan: {tools:?}"
    );
    if let Some(st) = groove_st {
        assert_eq!(st, 2, "groove_mgmn must stay on mounted equivalent station T2: {tools:?}");
    }
    if let Some(st) = partoff_st {
        assert_eq!(st, 2, "partoff_mgmn must remain on mounted station T2: {tools:?}");
    }

    // 3. Stainless TNMG turning tool (BTJNL 2525-M16) MUST land on a station already holding
    //    BTJNL 2525-M16 (T3 preferred for same insert_iso TNMG160404, or T5), NEVER displacing
    //    unrelated T1 (SER 2525-M16).
    let tnmg_st = tools
        .iter()
        .find_map(|t| {
            let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
            let hiso = t.get("holder_iso").and_then(Value::as_str).unwrap_or("");
            if aid.contains("tnmg") || hiso.to_ascii_uppercase().contains("BTJNL") {
                t.get("station").and_then(Value::as_i64)
            } else {
                None
            }
        })
        .expect("expected BTJNL / TNMG turning tool in plan");
    assert_eq!(
        tnmg_st, 3,
        "od_face_tnmg_stainless must prefer insert-only swap on T3 (BTJNL 2525-M16 + TNMG160404), not T1: {tools:?}"
    );
}
