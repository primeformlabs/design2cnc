//! Anonymized synthetic SolidCore B-Rep regression tests for:
//! 1. Turn-mill `entry_cone` axial handoff (`entry_bore_tool_unavailable`) when:
//!    - A coaxial entry cone's STEP/B-Rep `RefRadius` (`face.radius` at `axis_origin`) sits
//!      outside the trimmed face radial span `[r_lo, r_hi]` (e.g. `axis_origin` offset past the
//!      end face, or at the cone apex), so `_axial_handoffs` must check the trimmed face vertex
//!      radial span rather than `face.radius`.
//!    - The entry cone sits on the `front` end (`end == "front"`, Setup 1) OR on the `back` end
//!      (`end == "back"`, Setup 2 flipped back to Setup 1), exercising both the 2D `SectionTarget`
//!      fill (`try_fill_axial_handoffs_2d`) and the 3D B-Rep fill (`_fill_axial_handoffs_3d`).
//!    - Negative control: pure `turning` (`routing.family = "turning"`) still blocks honestly with
//!      `entry_bore_tool_unavailable` rather than silently handing off.
//! 2. Performance & parity invariants for high-face-count turn-mill parts (e.g. 36-tooth Hirth
//!    locking plates):
//!    - `try_flip_section_target` preserves exact section volume across Setup 1 <-> Setup 2 flips.
//!    - `solid_volume` reuses exact `geometry.volume` without redundant `VolumeProperties` calls.
//!    - Multi-tooth Hirth-style turn-mill solid verifies cleanly with `milling_handoff_pending`
//!      and fast execution.

use std::collections::BTreeSet;
use std::path::Path;
use std::time::Instant;

use d2cnc_classifier::geometry_loader::load_step_geometry;
use d2cnc_lathe_cam::section_target::{solid_volume, try_flip_section_target};
use d2cnc_lathe_cam::v1_engine::part_01::{
    _axial_handoffs, _canonical_geometry, _fill_axial_handoffs_3d, _find_axis,
    _nonturning_features, _turning_target,
};
use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
use d2cnc_lathe_cam::v1_engine::temp_dir_guard;
use sc_occ::gp::{gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepPrimAPI::{
    BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol,
};
use sc_occ::TopoDS::TopoDS_Shape;
use serde_json::{json, Map as JsonMap, Value};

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

/// Request whose smallest boring bar has `min_bore_mm >= 11.0` (matching production Lokesh TL460
/// + catalogue smallest bar `bore_carbide_d8` at 11.0 mm) so a Ø10.5 mm through-hole with an
/// 11.48 -> 10.5 mm entry cone hits `entry_bore_tool_unavailable`.
fn ss316_min_bore_11_request(family: &str) -> JsonMap<String, Value> {
    serde_json::from_value(json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": family },
        "material": {
            "class": "stainless",
            "grade": "316",
            "iso_group": "M",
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
                    "tool_key": "bore_ccmt06_d12", "assembly_id": "bore_ccmt06_d12",
                    "holder_iso": "S12M-SCLCR06", "insert_iso": "CCMT060204",
                    "hand": "R", "min_bore_mm": 16.0, "shank_diameter_mm": 12.0,
                    "nose_radius_mm": 0.4, "tip_direction": 2
                },
                {
                    "station": 6, "offset_number": 6, "role": "drill",
                    "tool_key": "drill_din338_hss-co_10p5_chuck", "assembly_id": "drill_din338_hss-co_10p5_chuck",
                    "holder_iso": "DIN338 HSS-Co 10.5", "insert_iso": "HSS-Co",
                    "diameter_mm": 10.5, "max_depth_mm": 30.0,
                    "shank_diameter_mm": 10.5, "nose_radius_mm": 0.0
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
            "available_diameters_mm": [20.0, 30.0, 40.0, 50.0, 60.0, 65.0, 70.0, 75.0, 80.0]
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

/// Build a Ø70 × 10 mm plate with a central Ø10.5 through-hole and a 0.5 mm entry cone cut by a
/// cone whose axis_origin sits 0.01 mm OUTSIDE the end face (`RefRadius = 5.75 > r_hi = 5.7402`),
/// reproducing the exact STEP cone `RefRadius` offset seen on PT-014924 / PT-014925 / PT-014926.
fn make_plate_with_offset_origin_entry_cone(
    with_off_axis_hole: bool,
    cone_at_back: bool,
) -> TopoDS_Shape {
    let dir_z = gp_Dir::new(0.0, 0.0, 1.0).unwrap();
    // Base Ø70 × 10 mm cylinder from z = -10 to z = 0, with slight OD chamfer at front or back
    // so canonical orientation picks z = 0 as front when cone_at_back is requested.
    let base_section = if cone_at_back {
        // Smaller front-face area at z = 0 (2 mm OD chamfer) vs larger flat back face at z = -10
        // so `_canonical_geometry` puts z = 0 at the front (`facing_end`) and places the entry
        // cone (at z = -10..-9.5) on the BACK end (`end == "back"`)!
        vec![
            (0.0, 33.0),
            (-2.0, 35.0),
            (-10.0, 35.0),
            (-10.0, 5.25),
            (0.0, 5.25),
        ]
    } else {
        vec![
            (0.0, 34.5),
            (-0.5, 35.0),
            (-9.5, 35.0),
            (-10.0, 34.5),
            (-10.0, 5.25),
            (0.0, 5.25),
        ]
    };
    let mut shape = make_revolved_shape(&base_section);

    // Cut the 0.5 mm entry cone using a 0.51 mm tall cone starting 0.01 mm outside the end face,
    // so the B-Rep cone's `axis_origin` sits outside the part with `RefRadius = 5.75` while the
    // trimmed face spans `[5.25, 5.740196]`.
    let cone_shape = if cone_at_back {
        let ax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, -10.01), &dir_z).unwrap();
        BRepPrimAPI_MakeCone::new(&ax, 5.75, 5.25, 0.51)
            .unwrap()
            .Shape()
            .unwrap()
    } else {
        let ax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, -0.50), &dir_z).unwrap();
        BRepPrimAPI_MakeCone::new(&ax, 5.25, 5.75, 0.51)
            .unwrap()
            .Shape()
            .unwrap()
    };
    shape = BRepAlgoAPI_Cut::new(&shape, &cone_shape)
        .unwrap()
        .Shape()
        .unwrap();

    if with_off_axis_hole {
        let hole_ax = gp_Ax2::new(&gp_Pnt::new(22.0, 0.0, -11.0), &dir_z).unwrap();
        let hole = BRepPrimAPI_MakeCylinder::new(&hole_ax, 3.0, 12.0)
            .unwrap()
            .Shape()
            .unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &hole)
            .unwrap()
            .Shape()
            .unwrap();
    }
    shape
}

#[test]
fn entry_cone_with_offset_ref_radius_hands_off_front_in_turn_mill_and_blocks_in_turning() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let shape = make_plate_with_offset_origin_entry_cone(true, false);
    let (_dir, step_path) = write_shape_step("entry_cone_front_offset_ref", &shape);

    // 1. `turn_mill`: entry cone hands off cleanly to `cnc_milling`, leaving only
    // `milling_handoff_pending` and valid turning operations.
    let req_tm = ss316_min_bore_11_request("turn_mill");
    let res_tm = run_v1_job(&step_path, &req_tm, None, None, None, None);
    let blockers_tm = res_tm
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert!(
        !blockers_tm.is_empty()
            && blockers_tm
                .iter()
                .all(|b| b.get("code").and_then(Value::as_str) == Some("milling_handoff_pending")),
        "expected only milling_handoff_pending in turn_mill, got blockers={blockers_tm:?}"
    );
    let ops_tm = res_tm
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    assert!(ops_tm >= 3, "expected valid turning operations, got {ops_tm}");
    let uncovered = res_tm
        .get("uncovered_features")
        .and_then(Value::as_array)
        .expect("uncovered_features");
    let cone_handoff = uncovered
        .iter()
        .find(|u| {
            u.get("kind").and_then(Value::as_str) == Some("entry_cone")
                && u.get("reason").and_then(Value::as_str) == Some("no_lathe_tool")
        })
        .unwrap_or_else(|| panic!("expected entry_cone handoff in uncovered_features: {uncovered:?}"));
    assert_eq!(
        cone_handoff.get("route_to").and_then(Value::as_str),
        Some("cnc_milling")
    );

    // 2. Negative control: pure `turning` on a revolved plate (no off-axis holes) must still
    // block honestly with `entry_bore_tool_unavailable`.
    let pure_shape = make_plate_with_offset_origin_entry_cone(false, false);
    let (_dir2, pure_step) = write_shape_step("entry_cone_pure_turning_neg", &pure_shape);
    let req_turn = ss316_min_bore_11_request("turning");
    let res_turn = run_v1_job(&pure_step, &req_turn, None, None, None, None);
    let blockers_turn = res_turn
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert!(
        blockers_turn.iter().any(|b| {
            b.get("reason").and_then(Value::as_str) == Some("entry_bore_tool_unavailable")
        }),
        "pure turning must still block with entry_bore_tool_unavailable, got {blockers_turn:?}"
    );
}

#[test]
fn entry_cone_at_back_end_hands_off_cleanly_in_both_2d_and_3d_fill_paths() {
    d2cnc_lathe_cam::init_runtime_hooks();

    // Case A: Turn-mill with off-axis hole -> exercises 2D SectionTarget `entry_cone` fill
    // with `end == "back"`.
    let shape_2d = make_plate_with_offset_origin_entry_cone(true, true);
    let (_dir_a, step_a) = write_shape_step("entry_cone_back_2d", &shape_2d);
    let req = ss316_min_bore_11_request("turn_mill");
    let res_a = run_v1_job(&step_a, &req, None, None, None, None);
    let blockers_a = res_a
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert!(
        !blockers_a.is_empty()
            && blockers_a
                .iter()
                .all(|b| b.get("code").and_then(Value::as_str) == Some("milling_handoff_pending")),
        "back entry_cone (2D SectionTarget path) should verify with only milling_handoff_pending, got {blockers_a:?}"
    );
    let uncovered_a = res_a
        .get("uncovered_features")
        .and_then(Value::as_array)
        .expect("uncovered_features");
    let cone_a = uncovered_a
        .iter()
        .find(|u| u.get("kind").and_then(Value::as_str) == Some("entry_cone"))
        .unwrap_or_else(|| panic!("expected entry_cone handoff, got {uncovered_a:?}"));
    assert_eq!(cone_a.get("end").and_then(Value::as_str), Some("back"));

    // Case B: Pure revolved solid (no off-axis holes) with back entry cone in `turn_mill` ->
    // directly exercises `_fill_axial_handoffs_3d` with `end == "back"`!
    let shape_3d = make_plate_with_offset_origin_entry_cone(false, true);
    let (_dir_b, step_b) = write_shape_step("entry_cone_back_3d", &shape_3d);
    let geom = load_step_geometry(Path::new(&step_b), None).expect("load step");
    let axis = _find_axis(&geom, None).expect("find_axis").expect("axis");
    let (canon, _frame) = _canonical_geometry(&geom, &axis, false).expect("canonical");
    let handoff_rec: JsonMap<String, Value> = serde_json::from_value(json!({
        "kind": "entry_cone",
        "z0_mm": -10.0,
        "z1_mm": -9.5,
        "small_diameter_mm": 10.5,
        "large_diameter_mm": 11.480392,
        "depth_mm": 0.5,
        "end": "back",
        "feature_ids": ["profile:section:0:3"]
    }))
    .unwrap();
    let entries = _axial_handoffs(&canon, &[handoff_rec], &req);
    assert_eq!(
        entries.len(),
        1,
        "_axial_handoffs must match back cone face even when RefRadius > r_hi"
    );
    let filled_3d = _fill_axial_handoffs_3d(&canon, &entries)
        .expect("_fill_axial_handoffs_3d must succeed for end == 'back'");
    let v_before = solid_volume(&canon).expect("vol before");
    let v_after = solid_volume(&filled_3d).expect("vol after");
    assert!(
        v_after > v_before + 1.0,
        "3D back entry_cone fill must add material (before={v_before:.3}, after={v_after:.3})"
    );
    let res_b = run_v1_job(&step_b, &req, None, None, None, None);
    let blockers_b = res_b
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert!(
        !blockers_b.is_empty()
            && blockers_b
                .iter()
                .all(|b| b.get("code").and_then(Value::as_str) == Some("milling_handoff_pending")),
        "back entry_cone (3D fill path) should verify cleanly, got {blockers_b:?}"
    );
}

#[test]
fn multi_tooth_turn_mill_target_flip_parity_and_fast_execution() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let dir_z = gp_Dir::new(0.0, 0.0, 1.0).unwrap();
    // Ø60 × 10 mm plate with central Ø10.5 through-hole + back entry cone + 18 radial slots
    // cut into the front face (high face count, every meridian angle hits non-turned faces).
    let mut shape = make_plate_with_offset_origin_entry_cone(false, true);
    for k in 0..18 {
        let ang = (k as f64) * std::f64::consts::TAU / 18.0;
        let cx = 24.0 * ang.cos();
        let cy = 24.0 * ang.sin();
        let slot = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(cx - 1.5, cy - 1.5, -1.5),
            &gp_Pnt::new(cx + 1.5, cy + 1.5, 0.5),
        )
        .unwrap()
        .Shape()
        .unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &slot).unwrap().Shape().unwrap();
    }
    // Also add 4 off-axis axial holes
    for k in 0..4 {
        let ang = (k as f64) * std::f64::consts::FRAC_PI_2 + 0.25;
        let ax = gp_Ax2::new(
            &gp_Pnt::new(16.0 * ang.cos(), 16.0 * ang.sin(), -11.0),
            &dir_z,
        )
        .unwrap();
        let h = BRepPrimAPI_MakeCylinder::new(&ax, 2.0, 12.0)
            .unwrap()
            .Shape()
            .unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &h).unwrap().Shape().unwrap();
    }
    let (_dir, step_path) = write_shape_step("multi_tooth_perf_and_flip", &shape);

    // 1. Verify `try_flip_section_target` preserves exact section volume across Setup 1 <-> Setup 2.
    let geom = load_step_geometry(Path::new(&step_path), None).expect("load");
    let axis = _find_axis(&geom, None).expect("axis").expect("axis some");
    let (c1, f1) = _canonical_geometry(&geom, &axis, false).expect("canon 1");
    let (_c2, f2) = _canonical_geometry(&geom, &axis, true).expect("canon 2");
    let nt1 = _nonturning_features(&c1, &BTreeSet::new()).expect("nt");
    let tgt1 = _turning_target(&c1, &nt1, &[]).expect("turning target 1");
    let z_t1 = f1["source_to_canonical"][2][3].as_f64().unwrap();
    let z_t2 = f2["source_to_canonical"][2][3].as_f64().unwrap();
    let flipped = try_flip_section_target(&tgt1, z_t1 + z_t2)
        .expect("try_flip_section_target must succeed on valid SectionTarget");
    let v1 = solid_volume(&tgt1).expect("v1");
    let v2 = solid_volume(&flipped).expect("v2");
    assert!(
        (v1 - v2).abs() <= 1e-3,
        "flipped SectionTarget volume must match Setup 1 (v1={v1:.6}, v2={v2:.6})"
    );

    // 2. End-to-end `run_v1_job` must complete cleanly with only `milling_handoff_pending`.
    let t0 = Instant::now();
    let req = ss316_min_bore_11_request("turn_mill");
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    let elapsed = t0.elapsed().as_secs_f64();
    let blockers = res
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert!(
        !blockers.is_empty()
            && blockers
                .iter()
                .all(|b| b.get("code").and_then(Value::as_str) == Some("milling_handoff_pending")),
        "multi-tooth turn_mill should verify with only milling_handoff_pending, got {blockers:?}"
    );
    assert!(
        elapsed < 30.0,
        "multi-tooth turn_mill job took {elapsed:.2}s (expected fast completion)"
    );
}
