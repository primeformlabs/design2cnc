//! Self-contained regression tests for:
//! - d2o#2346: `_shank_setback` reading top-level `holder_sku` / `holder_iso` on owned/stocked
//!   inventory turning assemblies (e.g. `inv_od_rough_btjnl2525m16_tnmg160404_m` with
//!   `BTJNL 2525-M16`), preventing false `collision_holder_stock` during `sawn_slice` rough facing.
//! - d2o#2347: Preserving `sawn_blank::stock_surface_ids` (and `unplanned_ids`) in
//!   `inherited_ids` across deviation re-planning (`size_deviations` and `groove_deviations`),
//!   preventing false `turning_geometry_unresolved` (`od_stock_does_not_contain_profile`) on
//!   `sawn_slice` parts whose OD groove width is widened within tolerance.

use d2cnc_lathe_cam::uploaded_turning::part_03::{_holder_polygon, _shank_setback};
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

fn run_on_large_stack<F, R>(f: F) -> R
where
    F: FnOnce() -> R + Send + 'static,
    R: Send + 'static,
{
    std::thread::Builder::new()
        .stack_size(32 * 1024 * 1024)
        .spawn(f)
        .expect("spawn test thread")
        .join()
        .expect("join test thread")
}

fn sawn_slice_ss304_btjnl_request(with_saw: bool) -> JsonMap<String, Value> {
    let saws = if with_saw {
        serde_json::json!([
            {
                "id": "saw-1",
                "method": "saw",
                "kerf_mm": 2.0,
                "min_slice_mm": 10.0,
                "cut_accuracy_mm": 0.5,
                "cut_rate_mm2_min": 3000.0,
                "rate_inr_per_hour": 160.0,
                "max_bar_diameter_mm": 150.0,
                "materials": ["stainless", "stainless_steel"]
            }
        ])
    } else {
        serde_json::json!([])
    };
    serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": "turning" },
        "material": {
            "class": "stainless_steel",
            "grade": "304",
            "iso_group": "M",
            "hardness_hb": 201.0
        },
        "tooling": {
            "stations": [],
            "spares": [
                {
                    "role": "face",
                    "tool_key": "od_face_tnmg_stainless",
                    "assembly_id": "od_face_tnmg_stainless",
                    "holder_iso": "BTJNL 2525-M16",
                    "insert_iso": "TNMG160404",
                    "hand": "L",
                    "nose_radius_mm": 0.4,
                    "tip_direction": 3
                },
                {
                    "role": "part_off",
                    "tool_key": "partoff_mgmn",
                    "assembly_id": "partoff_mgmn",
                    "holder_iso": "AFQCR 2525",
                    "insert_iso": "MGMN300",
                    "hand": "N",
                    "width_mm": 3.0,
                    "max_depth_mm": 32.0,
                    "nose_radius_mm": 0.2
                },
                {
                    "role": "groove_od",
                    "tool_key": "groove_mgmn",
                    "assembly_id": "groove_mgmn",
                    "holder_iso": "AFQCR 2525",
                    "insert_iso": "MGMN300",
                    "hand": "N",
                    "width_mm": 3.0,
                    "max_depth_mm": 20.0,
                    "nose_radius_mm": 0.2
                },
                {
                    "role": "bore",
                    "tool_key": "bore_ccmt06_d12",
                    "assembly_id": "bore_ccmt06_d12",
                    "holder_iso": "S12M-SCLCR06",
                    "insert_iso": "CCMT060204",
                    "hand": "R",
                    "min_bore_mm": 16.0,
                    "shank_diameter_mm": 12.0,
                    "nose_radius_mm": 0.4,
                    "tip_direction": 2
                },
                {
                    "role": "centre_drill",
                    "tool_key": "centre_drill_a2",
                    "assembly_id": "centre_drill_a2",
                    "holder_iso": "A2X5 CENTRE DRILL",
                    "diameter_mm": 2.0,
                    "max_depth_mm": 4.0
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
        },
        "stock": {
            "form": "round_bar",
            "available_diameters_mm": [20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0],
            "plates": [],
            "density_g_cm3": 8.0,
            "bar_rate_inr_per_kg": 280.0
        },
        "options": {
            "machine_rate_inr_per_hour": 500.0,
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
                    { "kind": "soft_s", "min_diameter_mm": 10.0, "max_diameter_mm": 83.0 },
                    { "kind": "soft_l", "min_diameter_mm": 84.0, "max_diameter_mm": 200.0 }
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
                { "id": "LML-40-12", "bore_mm": 12.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-16", "bore_mm": 16.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-20", "bore_mm": 20.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-25", "bore_mm": 25.0, "outer_diameter_mm": 40.0 }
            ]
        },
        "machines": {
            "saws": saws
        }
    }))
    .expect("request json")
}

// ---------------------------------------------------------------------------
// d2o#2346: `_shank_setback` top-level `holder_sku` / `holder_iso` + E2E
// ---------------------------------------------------------------------------

#[test]
fn issue_2346_shank_setback_reads_top_level_holder_sku_and_holder_iso() {
    // Stocked/owned assembly from physical_setup: top-level `holder_sku`, no `procurement` dict.
    let owned_sku: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "assembly_id": "inv_od_rough_btjnl2525m16_tnmg160404_m",
        "role": "od_rough",
        "holder_sku": "BTJNL 2525-M16",
        "tip_direction": 3,
        "fields": {
            "shank_height_mm": { "value": 25.0, "state": "assumed" },
            "hand": { "value": "left_hand", "state": "assumed" }
        }
    }))
    .unwrap();
    assert!(
        (_shank_setback(&owned_sku, 25.0) - 7.0).abs() < 1e-9,
        "ISO 5608 BTJNL 2525-M16 must have f1 - shank = 32 - 25 = 7.0 mm setback"
    );

    // Holder polygon must start at z = 7.0 mm behind the tip, not 0.2 mm.
    let poly = _holder_polygon(&owned_sku, Some("od_rough"))
        .expect("holder polygon")
        .expect("Some polygon");
    let min_z = poly
        .as_array()
        .unwrap()
        .iter()
        .map(|p| p.as_array().unwrap()[0].as_f64().unwrap())
        .fold(f64::INFINITY, f64::min);
    assert!(
        (min_z - 7.0).abs() < 1e-9,
        "BTJNL 2525-M16 holder polygon must start at z = 7.0 mm, got {min_z}"
    );

    // Top-level `holder_iso` fallback when `holder_sku` is absent.
    let owned_iso: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "assembly_id": "inv_od_rough_btjnl2525m16_tnmg160404_m",
        "holder_iso": "BTJNL 2525-M16"
    }))
    .unwrap();
    assert!((_shank_setback(&owned_iso, 25.0) - 7.0).abs() < 1e-9);

    // Tier-3 procurement path continues to work.
    let procured: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "assembly_id": "od_finish_cat",
        "procurement": { "holder_sku": "SVJBL-2525M-16" }
    }))
    .unwrap();
    assert!((_shank_setback(&procured, 25.0) - 7.0).abs() < 1e-9);

    // Negative controls: style B (not in ISO 5608 J/L/U f1 styles) and missing code stay 0.2 mm.
    let style_b: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "holder_sku": "MCBNR 2525"
    }))
    .unwrap();
    assert!((_shank_setback(&style_b, 25.0) - 0.2).abs() < 1e-9);

    let empty = JsonMap::new();
    assert!((_shank_setback(&empty, 25.0) - 0.2).abs() < 1e-9);
}

#[test]
fn issue_2346_owned_btjnl_sawn_slice_verifies_without_false_holder_collision() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // Ø48 × 28 mm stepped SS 304 flange/head on Ø50 bar sawn_slice (2.5 mm face allowance),
        // exercising owned `inv_od_rough_btjnl2525m16_tnmg160404_m` facing across the Ø50 face
        // including the centerline-pip overcut that previously triggered `collision_holder_stock`.
        let shape = make_revolved_shape(&[
            (-28.0, 0.0),
            (-28.0, 24.0),
            (-10.0, 24.0),
            (-10.0, 14.0),
            (0.0, 14.0),
            (0.0, 0.0),
        ]);
        let (_dir, step_path) = write_shape_step("i2346_btjnl_sawn_slice", &shape);
        let req = sawn_slice_ss304_btjnl_request(true);
        let res = run_v1_job(&step_path, &req, None, None, None, None);

        assert_eq!(
            res.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "owned BTJNL 2525-M16 on Ø50 sawn_slice must verify without collision_holder_stock, blockers={:?}",
            res.get("blockers")
        );
        assert_eq!(
            res.get("stock")
                .and_then(|s| s.get("blank"))
                .and_then(Value::as_str),
            Some("sawn_slice"),
            "expected sawn_slice route"
        );
        let ops = res
            .get("operations")
            .and_then(Value::as_array)
            .expect("operations");
        assert!(
            ops.iter().any(|o| {
                o.get("tool_key")
                    .and_then(Value::as_str)
                    .is_some_and(|tk| tk.contains("btjnl2525m16"))
            }),
            "expected owned BTJNL 2525-M16 tool in operations: {ops:?}"
        );
    });
}

// ---------------------------------------------------------------------------
// d2o#2347: `sawn_slice` + `groove_width` deviation preserves stock surfaces
// ---------------------------------------------------------------------------

#[test]
fn issue_2347_sawn_slice_groove_width_deviation_preserves_inherited_stock_surfaces() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // Short Ø48 × 6.5 mm cap with Ø18 through-bore and a 1.4 mm OD groove (widened to 1.5 mm
        // catalog blade within ISO 2768-m ±0.1 mm), triggering `groove_deviations` re-planning on
        // `sawn_slice` where the back-side raw stock surface must stay in `inherited_ids`.
        let shape = make_revolved_shape(&[
            (-6.5, 9.0),
            (-6.5, 24.0),
            (-4.2, 24.0),
            (-4.2, 20.0),
            (-2.8, 20.0),
            (-2.8, 24.0),
            (0.0, 24.0),
            (0.0, 9.0),
        ]);
        let (_dir, step_path) = write_shape_step("i2347_sawn_slice_groove_dev", &shape);

        // 1. Sawn-slice route (the failing path in #2347).
        let req_sawn = sawn_slice_ss304_btjnl_request(true);
        let res_sawn = run_v1_job(&step_path, &req_sawn, None, None, None, None);
        assert_eq!(
            res_sawn.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "sawn_slice cap with 1.4->1.5 mm groove_width deviation must verify cleanly, blockers={:?}",
            res_sawn.get("blockers")
        );
        assert_eq!(
            res_sawn
                .get("stock")
                .and_then(|s| s.get("blank"))
                .and_then(Value::as_str),
            Some("sawn_slice"),
            "expected sawn_slice route"
        );
        let devs = res_sawn
            .get("deviations")
            .and_then(Value::as_array)
            .expect("deviations");
        assert!(
            devs.iter()
                .any(|d| d.get("kind").and_then(Value::as_str) == Some("groove_width")),
            "expected groove_width deviation to have exercised the re-plan path, got {devs:?}"
        );

        // 2. Bar part-off route must also continue to verify cleanly.
        let req_bar = sawn_slice_ss304_btjnl_request(false);
        let res_bar = run_v1_job(&step_path, &req_bar, None, None, None, None);
        assert_eq!(
            res_bar.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "bar_part_off cap with 1.4->1.5 mm groove_width deviation must also verify cleanly, blockers={:?}",
            res_bar.get("blockers")
        );
        assert_eq!(
            res_bar
                .get("stock")
                .and_then(|s| s.get("blank"))
                .and_then(Value::as_str),
            Some("bar_part_off"),
            "expected bar_part_off route when no saw is configured"
        );
    });
}
