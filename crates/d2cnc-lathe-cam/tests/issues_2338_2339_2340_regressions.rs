//! Anonymized synthetic SolidCore B-Rep regression tests for:
//! - d2o#2338 item 1: SS 304 Ø6.3 mm × 11 mm 118° blind drill (`DIN338 HSS-Co 118°` catalog
//!   availability) + negative control for genuinely impossible depth.
//! - d2o#2338 item 3: Slender turned punch (`L/D > 4` requiring tailstock + `centre_drill_a2`)
//!   with CNMG rough facing overcutting past centerline (`R = 0`) to eliminate the 5° flank
//!   centerline pip + 1.6 mm OD circlip groove, plus negative overtravel control.
//! - d2o#2340: SS 304 (`iso_group: "M"`, normalized `"stainless"`) blind `M4x0.7-6H` axial tap
//!   matching catalogue `"stainless_steel"` across `tapping`, `uploaded_turning`, and `tooling`,
//!   plus negative control rejecting unsupported ISO-N aluminium.
//! - d2o#2339: Turn-mill turning-target recovery & timeout elimination:
//!   - Coaxial entrance countersink cones claimed on off-axis axial holes (plus negative control
//!     ensuring genuinely unclaimed non-turned faces still fail fast with `nonturned_face_unclaimed`).
//!   - 2-leg corner & line-to-axis section healing (`_bridge_corner`) + CW unclosed wire
//!     normalization + conservative midpoint-subdivision `mesh_inside` on internal cones + direct
//!     3D revolution materialization of proven `SectionTarget` loops (avoiding HANG-52), plus
//!     negative containment safety control verifying protruding geometry is still rejected.

use std::collections::BTreeSet;
use std::path::Path;
use std::time::Instant;

use d2cnc_classifier::geometry_loader::load_step_geometry;
use d2cnc_lathe_cam::section_target::{geometry_3d, mesh_inside};
use d2cnc_lathe_cam::turning_axis::qualify_axis_sweep;
use d2cnc_lathe_cam::v1_engine::part_01::{
    _canonical_geometry, _find_axis, _nonturning_features, _turned_face, _turning_target,
};
use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
use d2cnc_lathe_cam::v1_engine::temp_dir_guard;
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepPrimAPI::{
    BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol,
};
use sc_occ::TopoDS::TopoDS_Shape;
use sc_occ::gp::{gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt};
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

fn base_request(
    family: &str,
    mat_class: &str,
    grade: &str,
    iso_group: &str,
) -> JsonMap<String, Value> {
    serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": family },
        "material": {
            "class": mat_class,
            "grade": grade,
            "iso_group": iso_group,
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
            "available_diameters_mm": [16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0, 85.0, 100.0]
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
                { "id": "LML-40-10", "bore_mm": 10.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-12", "bore_mm": 12.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-16", "bore_mm": 16.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-20", "bore_mm": 20.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-25", "bore_mm": 25.0, "outer_diameter_mm": 40.0 },
                { "id": "LML-40-32", "bore_mm": 32.0, "outer_diameter_mm": 40.0 }
            ]
        }
    }))
    .expect("base_request json")
}

fn blocker_codes(res: &JsonMap<String, Value>) -> Vec<String> {
    res.get("blockers")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|b| b.get("code").and_then(Value::as_str).map(String::from))
        .collect()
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

// ---------------------------------------------------------------------------
// d2o#2338 item 1: SS 304 Ø6.3 × 11 mm 118° blind drill + negative control
// ---------------------------------------------------------------------------

#[test]
fn issue_2338_stainless_6p3_118deg_blind_drill_and_negative_depth_control() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // 118° drill point: half-angle 59°, cone height = r / tan(59°) = 3.15 / 1.6642795 = 1.892711 mm.
        let r = 3.15_f64;
        let tip_h = r / 59.0_f64.to_radians().tan();
        let cyl_depth = 9.0_f64;
        let part_len = 22.0_f64;

        let shape = make_revolved_shape(&[
            (-part_len, 0.0),
            (-part_len, 12.5),
            (0.0, 12.5),
            (0.0, r),
            (-cyl_depth, r),
            (-(cyl_depth + tip_h), 0.0),
        ]);
        let (_dir, step_path) = write_shape_step("i2338_ss304_d6p3_118", &shape);
        let req = base_request("turning", "stainless", "304", "M");
        let res = run_v1_job(&step_path, &req, None, None, None, None);

        assert_eq!(
            res.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "SS 304 Ø6.3×11 mm 118° blind drill must verify cleanly, blockers={:?}",
            res.get("blockers")
        );
        let ops = res
            .get("operations")
            .and_then(Value::as_array)
            .expect("operations");
        assert!(
            ops.iter().any(|o| {
                o.get("tool_key")
                    .and_then(Value::as_str)
                    .is_some_and(|tk| tk.contains("din338_hss-co_118_6p3"))
            }),
            "expected DIN 338 HSS-Co 118° 6.3 mm drill in operations: {ops:?}"
        );

        // Negative safety control: 120 mm deep Ø6.3 118° blind hole exceeds DIN 338 flute length
        // (~63 mm) and MUST still be blocked with `drill_unavailable`.
        let deep_shape = make_revolved_shape(&[
            (-135.0, 0.0),
            (-135.0, 12.5),
            (0.0, 12.5),
            (0.0, r),
            (-118.0, r),
            (-(118.0 + tip_h), 0.0),
        ]);
        let (_dir2, deep_path) = write_shape_step("i2338_ss304_d6p3_too_deep", &deep_shape);
        let deep_res = run_v1_job(&deep_path, &req, None, None, None, None);
        assert_eq!(
            deep_res.get("verdict").and_then(Value::as_str),
            Some("blocked"),
            "impossibly deep Ø6.3 blind hole must stay blocked"
        );
        let codes = blocker_codes(&deep_res);
        assert!(
            codes.iter().any(|c| c == "drill_unavailable" || c == "tool_missing_for_feature"),
            "expected drill_unavailable blocker on 120 mm deep Ø6.3 hole, got {codes:?}"
        );
    });
}

// ---------------------------------------------------------------------------
// d2o#2338 item 3: Slender punch CNMG facing centerline pip + 1.6 mm OD groove
// ---------------------------------------------------------------------------

#[test]
fn issue_2338_slender_punch_clears_centerline_pip_and_1p6_circlip_groove() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // Slender EN19/4140 shaft (Ø20 × 125 mm, L/D = 6.25 -> triggers tailstock + centre_drill_a2)
        // with a 1.6 mm wide × 1.0 mm deep DIN 471 external circlip groove at Z = -20..-21.6.
        let shape = make_revolved_shape(&[
            (-125.0, 0.0),
            (-125.0, 10.0),
            (-21.6, 10.0),
            (-21.6, 9.0),
            (-20.0, 9.0),
            (-20.0, 10.0),
            (0.0, 10.0),
            (0.0, 0.0),
        ]);
        let (_dir, step_path) = write_shape_step("i2338_slender_punch_circlip", &shape);
        let req = base_request("turning", "steel", "EN19", "P");
        let res = run_v1_job(&step_path, &req, None, None, None, None);

        assert_eq!(
            res.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "slender punch with tailstock centre drill + 1.6 mm OD circlip groove must verify, blockers={:?}",
            res.get("blockers")
        );
        assert!(blocker_codes(&res).is_empty());

        // Negative safety control: excessive negative-X overtravel beyond nose_radius_mm must still
        // be rejected by `qualify_axis_sweep`.
        let fake_payload: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "test_cnmg",
            "role": "od_rough",
            "nose_radius_mm": 0.8,
            "cutting_polygon": [[-0.8, 0.0], [0.0, -0.8], [4.0, 0.0], [0.0, 4.0]],
            "materials": ["steel"]
        }))
        .expect("fake tool json");
        let fake_tool = d2cnc_lathe_cam::resource_adapters::adapt_tool(
            &fake_payload,
            "test",
            "test",
            None,
            None,
        );
        let poly = vec![(-0.8, 0.0), (0.0, -0.8), (4.0, 0.0), (0.0, 4.0)];
        assert!(
            qualify_axis_sweep(&poly, (6.0, 10.0), (6.0, -1.2), &fake_tool).is_err(),
            "overtravel beyond nose_radius_mm must be rejected"
        );
    });
}

// ---------------------------------------------------------------------------
// d2o#2340: SS 304 blind M4x0.7-6H tap + negative ISO-N aluminium control
// ---------------------------------------------------------------------------

#[test]
fn issue_2340_stainless_blind_m4_tap_and_negative_aluminium_control() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // Ø20 × 28 mm cylinder with Ø3.3 × 10 mm blind axial pilot bore (118° drill point).
        let r = 1.65_f64;
        let tip_h = r / 59.0_f64.to_radians().tan();
        let shape = make_revolved_shape(&[
            (-28.0, 0.0),
            (-28.0, 10.0),
            (0.0, 10.0),
            (0.0, r),
            (-10.0, r),
            (-(10.0 + tip_h), 0.0),
        ]);
        let (_dir, step_path) = write_shape_step("i2340_ss304_m4_blind_tap", &shape);

        let mut ss_req = base_request("turning", "stainless", "304", "M");
        ss_req.insert(
            "threads".to_string(),
            serde_json::json!([
                {
                    "confirmed": true,
                    "designation": "M4x0.7-6H",
                    "side": "id",
                    "z_from_mm": -6.0,
                    "z_to_mm": 0.0
                }
            ]),
        );
        let res = run_v1_job(&step_path, &ss_req, None, None, None, None);
        assert_eq!(
            res.get("verdict").and_then(Value::as_str),
            Some("verified"),
            "SS 304 blind M4x0.7-6H tap must verify cleanly, blockers={:?}",
            res.get("blockers")
        );
        let ops = res
            .get("operations")
            .and_then(Value::as_array)
            .expect("operations");
        assert!(
            ops.iter().any(|o| {
                o.get("tool_key")
                    .and_then(Value::as_str)
                    .is_some_and(|tk| tk == "tap_m4_blind")
            }),
            "expected tap_m4_blind operation for SS 304 M4x0.7 blind tap: {ops:?}"
        );

        // Negative safety control: tap_m4_blind only supports P & M, NOT ISO-N aluminium.
        let mut al_req = base_request("turning", "aluminium", "6061", "N");
        al_req.insert(
            "threads".to_string(),
            serde_json::json!([
                {
                    "confirmed": true,
                    "designation": "M4x0.7-6H",
                    "side": "id",
                    "z_from_mm": -6.0,
                    "z_to_mm": 0.0
                }
            ]),
        );
        let al_res = run_v1_job(&step_path, &al_req, None, None, None, None);
        assert_eq!(
            al_res.get("verdict").and_then(Value::as_str),
            Some("blocked"),
            "blind M4x0.7 tap in unsupported ISO-N aluminium must remain blocked"
        );
    });
}

// ---------------------------------------------------------------------------
// d2o#2339: Coaxial entrance countersink cones on axial holes + negative control
// ---------------------------------------------------------------------------

#[test]
fn issue_2339_axial_hole_entrance_countersink_claimed_and_unclaimed_cone_blocked_fast() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // Flange Ø80 × 16 mm with 3 off-axis Ø12.6 blind holes + Ø13.8 × 0.6 mm 45° entrance countersinks.
        let mut shape = make_revolved_shape(&[
            (-16.0, 0.0),
            (-16.0, 40.0),
            (0.0, 40.0),
            (0.0, 0.0),
        ]);
        let dir_neg_z = gp_Dir::new(0.0, 0.0, -1.0).unwrap();
        for deg in [0.0_f64, 120.0, 240.0] {
            let rad = deg.to_radians();
            let (cx, cy) = (26.0 * rad.cos(), 26.0 * rad.sin());
            let hole_ax = gp_Ax2::new(&gp_Pnt::new(cx, cy, 0.5), &dir_neg_z).unwrap();
            let hole = BRepPrimAPI_MakeCylinder::new(&hole_ax, 6.3, 10.5)
                .unwrap()
                .Shape()
                .unwrap();
            shape = BRepAlgoAPI_Cut::new(&shape, &hole)
                .unwrap()
                .Shape()
                .unwrap();
            let csink_ax = gp_Ax2::new(&gp_Pnt::new(cx, cy, 0.0), &dir_neg_z).unwrap();
            let csink = BRepPrimAPI_MakeCone::new(&csink_ax, 6.9, 6.3, 0.6)
                .unwrap()
                .Shape()
                .unwrap();
            shape = BRepAlgoAPI_Cut::new(&shape, &csink)
                .unwrap()
                .Shape()
                .unwrap();
        }
        let (_dir, step_path) = write_shape_step("i2339_axial_csink", &shape);
        let raw = load_step_geometry(Path::new(&step_path), None).expect("load");
        let ax = _find_axis(&raw, None).expect("axis").expect("some axis");
        let (geom, _) = _canonical_geometry(&raw, &ax, false).expect("canonical");

        let t0 = Instant::now();
        let nt = _nonturning_features(&geom, &BTreeSet::new()).expect("nonturning");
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
        let unclaimed_cones: Vec<i64> = geom
            .face_features
            .iter()
            .filter(|f| f.surface_type == "cone" && !_turned_face(f) && !claimed.contains(&f.index))
            .map(|f| f.index)
            .collect();
        assert!(
            unclaimed_cones.is_empty(),
            "all 3 entrance countersink cones must be claimed by their axial holes, unclaimed={unclaimed_cones:?}"
        );
        let target = _turning_target(&geom, &nt, &[]).expect("turning target");
        let _mat = geometry_3d(&target).expect("materialize 3D target");
        assert!(
            t0.elapsed().as_secs_f64() < 15.0,
            "countersink flange turning target must resolve fast"
        );

        // Negative safety control: standalone off-axis truncated cone with NO hole cylinder must
        // stay unclaimed and fail fast with `nonturned_face_unclaimed`.
        let base = make_revolved_shape(&[(-16.0, 0.0), (-16.0, 40.0), (0.0, 40.0), (0.0, 0.0)]);
        let rogue_ax = gp_Ax2::new(&gp_Pnt::new(22.0, 0.0, 0.0), &dir_neg_z).unwrap();
        let rogue_cone = BRepPrimAPI_MakeCone::new(&rogue_ax, 8.0, 4.0, 6.0)
            .unwrap()
            .Shape()
            .unwrap();
        let rogue_shape = BRepAlgoAPI_Cut::new(&base, &rogue_cone)
            .unwrap()
            .Shape()
            .unwrap();
        let (_dir2, rogue_path) = write_shape_step("i2339_unclaimed_cone", &rogue_shape);
        let raw2 = load_step_geometry(Path::new(&rogue_path), None).expect("load rogue");
        let ax2 = _find_axis(&raw2, None).expect("axis2").expect("some axis2");
        let (geom2, _) = _canonical_geometry(&raw2, &ax2, false).expect("canonical2");
        let t1 = Instant::now();
        let nt2 = _nonturning_features(&geom2, &BTreeSet::new()).expect("nt2");
        let err = _turning_target(&geom2, &nt2, &[])
            .expect_err("standalone off-axis cone must NOT be silently defeated");
        assert_eq!(err.reason.as_deref(), Some("nonturned_face_unclaimed"));
        assert!(
            t1.elapsed().as_secs_f64() < 5.0,
            "unclaimed cone must fail fast without hanging"
        );
    });
}

// ---------------------------------------------------------------------------
// d2o#2339: 2-leg corner bridge, internal cone mesh_inside, direct 3D revolve
// ---------------------------------------------------------------------------

#[test]
fn issue_2339_corner_bridge_internal_cone_mesh_inside_and_negative_containment() {
    run_on_large_stack(|| {
        d2cnc_lathe_cam::init_runtime_hooks();

        // Case A (PT-013600 pattern): Blind stepped bore ending in 118° drill cone intersected by
        // a radial cross-hole through the cone apex region.
        let r_bore = 3.4_f64;
        let tip_h = r_bore / 59.0_f64.to_radians().tan();
        let blank_a = make_revolved_shape(&[
            (-28.0, 0.0),
            (-28.0, 8.0),
            (0.0, 8.0),
            (0.0, 4.15),
            (-15.0, 4.15),
            (-15.0, r_bore),
            (-18.75, r_bore),
            (-(18.75 + tip_h), 0.0),
        ]);
        let cross_ax = gp_Ax2::new(
            &gp_Pnt::new(0.0, -10.0, -18.0),
            &gp_Dir::new(0.0, 1.0, 0.0).unwrap(),
        )
        .unwrap();
        let cross_hole = BRepPrimAPI_MakeCylinder::new(&cross_ax, 3.15, 20.0)
            .unwrap()
            .Shape()
            .unwrap();
        let shape_a = BRepAlgoAPI_Cut::new(&blank_a, &cross_hole)
            .unwrap()
            .Shape()
            .unwrap();
        let (_da, path_a) = write_shape_step("i2339_cross_hole_cone", &shape_a);
        let raw_a = load_step_geometry(Path::new(&path_a), None).expect("load a");
        let ax_a = _find_axis(&raw_a, None).expect("ax_a").expect("some ax_a");
        let (geom_a, _) = _canonical_geometry(&raw_a, &ax_a, false).expect("canon_a");
        let t_a = Instant::now();
        let nt_a = _nonturning_features(&geom_a, &BTreeSet::new()).expect("nt_a");
        let target_a = _turning_target(&geom_a, &nt_a, &[]).expect("target_a must heal cleanly");
        let _mat_a = geometry_3d(&target_a).expect("materialize_a via direct revolve");
        assert!(
            t_a.elapsed().as_secs_f64() < 20.0,
            "cross-hole + drill-cone target must resolve without hang"
        );

        // Case B (PT-014432 + PT-014444 pattern): Front square milled pocket + OD flats + internal
        // rear tapered cone (tests 2-leg corner bridges + internal cone mesh_inside subdivision).
        let blank_b = make_revolved_shape(&[
            (-28.0, 12.8),
            (-28.0, 20.0),
            (0.0, 20.0),
            (0.0, 0.0),
            (-11.0, 0.0),
            (-11.0, 10.3),
            (-18.0, 10.3),
        ]);
        let pocket = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(-3.2, -3.2, -8.0),
            &gp_Pnt::new(3.2, 3.2, 1.0),
        )
        .unwrap()
        .Shape()
        .unwrap();
        let flat_pos = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(16.0, -25.0, -10.0),
            &gp_Pnt::new(25.0, 25.0, 1.0),
        )
        .unwrap()
        .Shape()
        .unwrap();
        let flat_neg = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(-25.0, -25.0, -10.0),
            &gp_Pnt::new(-16.0, 25.0, 1.0),
        )
        .unwrap()
        .Shape()
        .unwrap();
        let s1 = BRepAlgoAPI_Cut::new(&blank_b, &pocket)
            .unwrap()
            .Shape()
            .unwrap();
        let s2 = BRepAlgoAPI_Cut::new(&s1, &flat_pos)
            .unwrap()
            .Shape()
            .unwrap();
        let shape_b = BRepAlgoAPI_Cut::new(&s2, &flat_neg)
            .unwrap()
            .Shape()
            .unwrap();
        let (_db, path_b) = write_shape_step("i2339_pocket_flats_taper", &shape_b);
        let raw_b = load_step_geometry(Path::new(&path_b), None).expect("load b");
        let ax_b = _find_axis(&raw_b, None).expect("ax_b").expect("some ax_b");
        let (geom_b, _) = _canonical_geometry(&raw_b, &ax_b, false).expect("canon_b");
        let t_b = Instant::now();
        let nt_b = _nonturning_features(&geom_b, &BTreeSet::new()).expect("nt_b");
        let target_b = _turning_target(&geom_b, &nt_b, &[]).expect("target_b must heal cleanly");
        let _mat_b = geometry_3d(&target_b).expect("materialize_b via direct revolve");
        assert!(
            t_b.elapsed().as_secs_f64() < 15.0,
            "pocket + flats + internal taper target must resolve fast"
        );

        // Negative containment safety control: a smaller section model (OD 18 mm vs actual OD 20 mm)
        // MUST be rejected by `mesh_inside` even with midpoint subdivision enabled.
        let smaller = make_revolved_shape(&[
            (-28.0, 0.0),
            (-28.0, 18.0),
            (0.0, 18.0),
            (0.0, 0.0),
        ]);
        let (_ds, path_s) = write_shape_step("i2339_smaller_section", &smaller);
        let raw_s = load_step_geometry(Path::new(&path_s), None).expect("load s");
        let ax_s = _find_axis(&raw_s, None).expect("ax_s").expect("some ax_s");
        let (geom_s, _) = _canonical_geometry(&raw_s, &ax_s, false).expect("canon_s");
        let smaller_sec = d2cnc_lathe_cam::material_regions::extract_section_loops(
            &geom_s,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            Some((0.0, 1.0, 0.0)),
            None,
        )
        .expect("smaller section");
        assert!(
            mesh_inside(&geom_b, &smaller_sec, 3.0).is_none(),
            "mesh_inside must STILL reject a section whose revolution fails to enclose the 3D part"
        );
    });
}
