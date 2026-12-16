//! Anonymized synthetic SolidCore B-Rep regression tests for:
//! - d2o#2328: Blind bore with raised central stop boss — boss-top depth reporting, VMC
//!   `bore_boss_recess` handoff in `turn_mill`, real blade-reach blocker preserved in `turning`,
//!   Setup-2 handoff propagation, synthetic plug-corner suppression, and `outside_planned_ids`
//!   excluding back-facing internal radial walls sharing `z == edge`.
//! - d2o#2329: Radial blind hole closing floor claiming, recessed annular pocket inner-island wall
//!   claiming (without claiming proud radial bosses), and `_turning_target` fast-failing instead of
//!   hanging in `BRepAlgoAPI_Defeaturing` when unclaimed non-turned faces exist.

use std::collections::BTreeSet;
use std::path::Path;

use d2cnc_classifier::geometry_loader::load_step_geometry;
use d2cnc_lathe_cam::second_setup::outside_planned_ids;
use d2cnc_lathe_cam::v1_engine::part_01::{
    _canonical_geometry, _find_axis, _nonturning_features, _radial_bosses, _turned_face,
    _turning_target,
};
use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
use d2cnc_lathe_cam::v1_engine::temp_dir_guard;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse};
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepPrimAPI::{
    BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol,
};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_occ::gp::{gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt};
use serde_json::{Map as JsonMap, Value};

fn write_revolved_step(label: &str, section_zr: &[(f64, f64)]) -> (d2cnc_lathe_cam::v1_engine::TempDirGuard, String) {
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
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let mut revol = BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, true).expect("revol");
    let shape = revol.Shape().expect("revolved shape");
    write_shape_step(label, &shape)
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

fn stainless_request(family: &str) -> JsonMap<String, Value> {
    serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": family },
        "material": { "class": "stainless", "grade": "304", "iso_group": "M", "hardness_hb": 201.0 },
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
                },
                {
                    "station": 5, "offset_number": 5, "role": "bore",
                    "tool_key": "bore_ccmt06_d8", "assembly_id": "bore_ccmt06_d8",
                    "holder_iso": "S08K-SCLCR06", "insert_iso": "CCMT060204",
                    "hand": "R", "min_bore_mm": 10.0, "shank_diameter_mm": 8.0,
                    "nose_radius_mm": 0.4, "tip_direction": 2
                },
                {
                    "station": 6, "offset_number": 6, "role": "drill",
                    "tool_key": "drill_udrill_20", "assembly_id": "drill_udrill_20",
                    "holder_iso": "WC20-2D-C25", "insert_iso": "WCMX040208",
                    "diameter_mm": 20.0, "max_depth_mm": 40.0,
                    "shank_diameter_mm": 25.0, "nose_radius_mm": 0.8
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
            "available_diameters_mm": [20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0]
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
                { "id": "LML-40-08", "bore_mm": 8.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-12", "bore_mm": 12.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-16", "bore_mm": 16.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-20", "bore_mm": 20.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-25", "bore_mm": 25.0, "outer_diameter_mm": 40.0 },
                { "id": "OD40-MT4", "taper": "MT4", "outer_diameter_mm": 40.0 }
            ]
        },
        "machines": {
            "saws": [
                {
                    "id": "saw-1",
                    "method": "saw",
                    "kerf_mm": 2.0,
                    "min_slice_mm": 10.0,
                    "cut_accuracy_mm": 0.5,
                    "cut_rate_mm2_min": 3000.0,
                    "rate_inr_per_hour": 160.0,
                    "max_bar_diameter_mm": 150.0,
                    "materials": ["stainless"]
                }
            ]
        }
    }))
    .expect("request json")
}

/// Issue #2328: Synthetic Ø48 × 28.85 mm cylinder with a Ø33 × 22.05 mm front blind bore
/// containing a Ø12.6 × 5.72 mm central stop boss (`z_boss = -16.33`, `z_floor = -22.05`) and a
/// back-end Ø44 × 6.80 mm spigot + 3.8 mm O-ring groove whose shoulder sits at the exact same Z
/// (`-22.05`) as the internal bore floor.
#[test]
fn issue_2328_central_bore_boss_hands_off_in_turn_mill_and_blocks_honestly_in_turning() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let section = vec![
        (0.0, 24.0),
        (-22.05, 24.0),
        (-22.05, 22.0),
        (-23.55, 22.0),
        (-23.55, 19.6),
        (-27.35, 19.6),
        (-27.35, 22.0),
        (-28.85, 22.0),
        (-28.85, 0.0),
        (-16.33, 0.0),
        (-16.33, 6.3),
        (-22.05, 6.3),
        (-22.05, 16.5),
        (0.0, 16.5),
    ];
    let (_dir, step_path) = write_revolved_step("issue_2328_bore_boss", &section);

    // 1. Negative control (`turning`-only): real blade-reach clearance safety is preserved,
    //    depth_mm reports the boss height (5.72 mm) separately from bore_depth_mm (22.05 mm).
    let req_turning = stainless_request("turning");
    let res_turning = run_v1_job(&step_path, &req_turning, None, None, None, None);
    let blockers_t = res_turning
        .get("blockers")
        .and_then(Value::as_array)
        .expect("turning blockers");
    let fg_blk = blockers_t
        .iter()
        .find(|b| b.get("reason").and_then(Value::as_str) == Some("face_groove_tool_unavailable"))
        .unwrap_or_else(|| panic!("expected face_groove_tool_unavailable in turning-only, got {blockers_t:?}"));
    let vals = fg_blk.get("values").and_then(Value::as_object).expect("values");
    let depth_mm = vals.get("depth_mm").and_then(Value::as_f64).expect("depth_mm");
    let bore_depth_mm = vals
        .get("bore_depth_mm")
        .and_then(Value::as_f64)
        .expect("bore_depth_mm");
    assert!(
        (depth_mm - 5.72).abs() < 0.05,
        "depth_mm should be boss height (~5.72 mm), got {depth_mm}"
    );
    assert!(
        (bore_depth_mm - 22.05).abs() < 0.05,
        "bore_depth_mm should be full bore reach (~22.05 mm), got {bore_depth_mm}"
    );

    // 2. `turn_mill`: hands off `bore_boss_recess` to `cnc_milling`, completes both Setup 1 and
    //    Setup 2 with ONLY `milling_handoff_pending`, and suppresses synthetic plug-corner
    //    deviations at the temporary flat-bottom bore junction (z_boss = -16.33, Ø33.0).
    let req_tm = stainless_request("turn_mill");
    let res_tm = run_v1_job(&step_path, &req_tm, None, None, None, None);
    let blockers_tm = res_tm
        .get("blockers")
        .and_then(Value::as_array)
        .expect("turn_mill blockers");
    assert_eq!(
        blockers_tm.len(),
        1,
        "expected ONLY milling_handoff_pending in turn_mill, got {blockers_tm:?}"
    );
    assert_eq!(
        blockers_tm[0].get("code").and_then(Value::as_str),
        Some("milling_handoff_pending")
    );
    let uncovered = res_tm
        .get("uncovered_features")
        .and_then(Value::as_array)
        .expect("uncovered_features");
    let boss_ho = uncovered
        .iter()
        .find(|u| u.get("kind").and_then(Value::as_str) == Some("bore_boss_recess"))
        .unwrap_or_else(|| panic!("expected bore_boss_recess in uncovered_features, got {uncovered:?}"));
    assert_eq!(
        boss_ho.get("route_to").and_then(Value::as_str),
        Some("cnc_milling")
    );
    let ho_depth = boss_ho.get("depth_mm").and_then(Value::as_f64).unwrap_or(0.0);
    assert!(
        (ho_depth - 5.72).abs() < 0.05,
        "handed-off recess depth_mm should be ~5.72 mm, got {ho_depth}"
    );
    let devs = res_tm
        .get("deviations")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let has_synthetic_plug_corner = devs.iter().any(|d| {
        d.get("kind").and_then(Value::as_str) == Some("internal_corner_radius")
            && d.get("corner_z_mm")
                .and_then(Value::as_f64)
                .is_some_and(|z| (z - (-16.33)).abs() < 0.05)
            && d.get("corner_diameter_mm")
                .and_then(Value::as_f64)
                .is_some_and(|dia| (dia - 33.0).abs() < 0.1)
    });
    assert!(
        !has_synthetic_plug_corner,
        "synthetic plug-corner deviation at temporary bore bottom must be suppressed: {devs:?}"
    );
}

/// Issue #2328 unit test: `outside_planned_ids` with `include_edge_wall` must include a
/// front-facing (+Z, dr > 0) external shoulder at `z == edge` and EXCLUDE a back-facing (-Z,
/// dr < 0) internal bore floor that happens to share the exact same Z plane.
#[test]
fn issue_2328_outside_planned_ids_excludes_back_facing_internal_wall_at_edge() {
    let length = 28.85;
    // Setup 1 zone [-28.85, -22.05] -> flipped Setup 2 edge = -(-22.05) - 28.85 = -6.80.
    let zone: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "kind": "outside",
        "z_mm": [-28.85, -22.05],
        "fill_radius_mm": 24.0,
        "include_edge_wall": true,
        "surfaces_zr": []
    }))
    .unwrap();
    let features: Vec<JsonMap<String, Value>> = vec![
        serde_json::from_value(serde_json::json!({
            "feature_id": "profile:spigot",
            "kind": "cylinder",
            "side": "od",
            "points_zr": [[0.0, 22.0], [-6.80, 22.0]]
        }))
        .unwrap(),
        // Front-facing (+Z) external shoulder at edge (-6.80): dr = +2.0 > 0.
        serde_json::from_value(serde_json::json!({
            "feature_id": "profile:ext_shoulder",
            "kind": "shoulder",
            "side": "radial_wall",
            "points_zr": [[-6.80, 22.0], [-6.80, 24.0]]
        }))
        .unwrap(),
        // Back-facing (-Z) internal bore floor at the exact same Z (-6.80): dr = -10.2 < 0.
        serde_json::from_value(serde_json::json!({
            "feature_id": "profile:internal_bore_floor",
            "kind": "shoulder",
            "side": "radial_wall",
            "points_zr": [[-6.80, 16.5], [-6.80, 6.3]]
        }))
        .unwrap(),
    ];
    let ids = outside_planned_ids(&features, &zone, length).expect("outside_planned_ids");
    assert!(
        ids.contains("profile:ext_shoulder"),
        "front-facing external shoulder at edge must be planned: {ids:?}"
    );
    assert!(
        !ids.contains("profile:internal_bore_floor"),
        "back-facing internal bore floor at edge must NOT be planned in Setup 2 outside zone: {ids:?}"
    );
}

/// Issue #2329: Synthetic Ø48 × 40 mm cylinder with:
/// - a radial blind flat-bottom hole (side cylinder + perpendicular planar floor disc), and
/// - a flat-bottomed side pocket containing a strictly recessed cylindrical inner island (mimicking
///   an O-ring gland on a machined flat).
/// Verifies that:
/// 1. `recognize_holes` claims the radial blind hole's closing bottom floor face.
/// 2. `recognize_flats_slots_pockets` claims the strictly recessed island wall inside the pocket.
/// 3. `_turning_target` completes quickly with zero unclaimed non-turned faces.
/// 4. Negative control: calling `_turning_target` with an empty feature list fast-fails with
///    `nonturned_face_unclaimed` instead of hanging inside `BRepAlgoAPI_Defeaturing`.
#[test]
fn issue_2329_radial_blind_hole_floor_recessed_island_and_defeaturing_guard() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let dir_z = gp_Dir::new(0.0, 0.0, 1.0).unwrap();
    let dir_x = gp_Dir::new(1.0, 0.0, 0.0).unwrap();
    let dir_neg_y = gp_Dir::new(0.0, -1.0, 0.0).unwrap();

    // Base Ø48 × 40 mm cylinder along Z = -40..0.
    let base_ax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, -40.0), &dir_z).unwrap();
    let base = BRepPrimAPI_MakeCylinder::new(&base_ax, 24.0, 40.0)
        .unwrap()
        .Shape()
        .unwrap();

    // 1. Cut a flat radial blind hole along +X at Z = -10 (Ø6 mm, depth 8 mm from OD: X = 16..26).
    let hole_ax = gp_Ax2::new(&gp_Pnt::new(16.0, 0.0, -10.0), &dir_x).unwrap();
    let hole_cyl = BRepPrimAPI_MakeCylinder::new(&hole_ax, 3.0, 12.0)
        .unwrap()
        .Shape()
        .unwrap();
    let after_hole = BRepAlgoAPI_Cut::new(&base, &hole_cyl)
        .unwrap()
        .Shape()
        .unwrap();

    // 2. Cut a flat on -Y at Y = -18, then cut an oblong stadium O-ring gland (2 semicircular ends
    //    at Z = -15 and Z = -25, outer R = 7, inner island R = 3.5, floor at Y = -15, island top
    //    flush with the flat at Y = -18, strictly recessed inside the gland).
    let flat_box = BRepPrimAPI_MakeBox::from_pnts(
        &gp_Pnt::new(-25.0, -25.0, -40.0),
        &gp_Pnt::new(25.0, -18.0, 0.0),
    )
    .unwrap()
    .Shape()
    .unwrap();
    let after_flat = BRepAlgoAPI_Cut::new(&after_hole, &flat_box)
        .unwrap()
        .Shape()
        .unwrap();
    let make_stadium = |r: f64, y_lo: f64, y_hi: f64| -> TopoDS_Shape {
        let h = (y_hi - y_lo).abs();
        let c1 = BRepPrimAPI_MakeCylinder::new(
            &gp_Ax2::new(&gp_Pnt::new(0.0, y_hi, -15.0), &dir_neg_y).unwrap(),
            r,
            h,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let c2 = BRepPrimAPI_MakeCylinder::new(
            &gp_Ax2::new(&gp_Pnt::new(0.0, y_hi, -25.0), &dir_neg_y).unwrap(),
            r,
            h,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let mid = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(-r, y_lo, -25.0),
            &gp_Pnt::new(r, y_hi, -15.0),
        )
        .unwrap()
        .Shape()
        .unwrap();
        let u1 = BRepAlgoAPI_Fuse::new(&c1, &c2).unwrap().Shape().unwrap();
        BRepAlgoAPI_Fuse::new(&u1, &mid).unwrap().Shape().unwrap()
    };
    let gland_outer = make_stadium(7.0, -22.0, -15.0);
    let gland_inner = make_stadium(3.5, -18.0, -15.0);
    let gland_ring = BRepAlgoAPI_Cut::new(&gland_outer, &gland_inner)
        .unwrap()
        .Shape()
        .unwrap();
    let part = BRepAlgoAPI_Cut::new(&after_flat, &gland_ring)
        .unwrap()
        .Shape()
        .unwrap();

    let (_dir, step_path) = write_shape_step("issue_2329_blind_hole_and_gland", &part);
    let g0 = load_step_geometry(Path::new(&step_path), None).expect("load step");
    let found = _find_axis(&g0, None).expect("axis").expect("found axis");
    let (geom, _) = _canonical_geometry(&g0, &found, false).expect("canonical");

    let excluded = BTreeSet::new();
    let nt = _nonturning_features(&geom, &excluded).expect("nonturning");
    let claimed: BTreeSet<i64> = nt
        .iter()
        .flat_map(|f| {
            f.get("source_face_ids")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_i64)
        })
        .collect();
    let nonturned: BTreeSet<i64> = geom
        .face_features
        .iter()
        .filter(|f| !_turned_face(f))
        .map(|f| f.index)
        .collect();
    let unclaimed: Vec<i64> = nonturned.difference(&claimed).copied().collect();
    assert!(
        unclaimed.is_empty(),
        "every non-turned face (incl. radial blind hole bottom and recessed gland island) must be claimed; unclaimed={unclaimed:?}"
    );
    // Verify the radial hole feature includes >= 2 faces (cylindrical wall + flat bottom disc).
    let radial_hole = nt
        .iter()
        .find(|f| f.get("kind").and_then(Value::as_str) == Some("radial_hole"))
        .expect("radial_hole feature");
    let rh_faces = radial_hole
        .get("source_face_ids")
        .and_then(Value::as_array)
        .expect("source_face_ids");
    assert!(
        rh_faces.len() >= 2,
        "radial blind hole must claim both wall and bottom floor, got {rh_faces:?}"
    );

    // Turning target succeeds cleanly when all non-turned faces are claimed.
    let tg = _turning_target(&geom, &nt, &[]);
    assert!(
        tg.is_ok(),
        "turning target should succeed when all non-turned faces are claimed: {:?}",
        tg.err()
    );

    // Negative control: calling `_turning_target` with an incomplete list (leaving unclaimed
    // non-turned faces) must immediately fail with `nonturned_face_unclaimed` rather than hanging.
    let err = _turning_target(&geom, &[], &[]).expect_err("must fail fast on unclaimed faces");
    assert_eq!(
        err.reason.as_deref(),
        Some("nonturned_face_unclaimed"),
        "expected nonturned_face_unclaimed fast-fail guard, got {err:?}"
    );
}

/// Issue #2329 negative control: a proud radial boss protruding ABOVE a side flat must NOT be
/// swallowed by recessed pocket island claiming — it remains a proud radial boss.
#[test]
fn issue_2329_proud_radial_boss_is_not_swallowed_as_recessed_island() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let dir_z = gp_Dir::new(0.0, 0.0, 1.0).unwrap();
    let dir_x = gp_Dir::new(1.0, 0.0, 0.0).unwrap();

    let base_ax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, -40.0), &dir_z).unwrap();
    let base = BRepPrimAPI_MakeCylinder::new(&base_ax, 20.0, 40.0)
        .unwrap()
        .Shape()
        .unwrap();
    // Add a proud Ø12 radial boss protruding 10 mm beyond the Ø40 OD along +X (X = 15..30).
    let boss_ax = gp_Ax2::new(&gp_Pnt::new(15.0, 0.0, -20.0), &dir_x).unwrap();
    let boss = BRepPrimAPI_MakeCylinder::new(&boss_ax, 6.0, 15.0)
        .unwrap()
        .Shape()
        .unwrap();
    let part = BRepAlgoAPI_Fuse::new(&base, &boss)
        .unwrap()
        .Shape()
        .unwrap();

    let (_dir, step_path) = write_shape_step("issue_2329_proud_radial_boss", &part);
    let g0 = load_step_geometry(Path::new(&step_path), None).expect("load step");
    let found = _find_axis(&g0, None).expect("axis").expect("found axis");
    let (geom, _) = _canonical_geometry(&g0, &found, false).expect("canonical");

    let excluded = BTreeSet::new();
    let bosses = _radial_bosses(&geom, &excluded);
    assert!(
        !bosses.is_empty(),
        "proud radial boss must still be detected by _radial_bosses"
    );
}
