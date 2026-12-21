//! Anonymized synthetic SolidCore B-Rep DFM round-trip regression tests for:
//! - d2o#2352: Modeling D2O-recommended R0.25 / R0.45 concave turning fillets must never break
//!   lathe planning:
//!   1. Filleted OD O-ring grooves (`R0.25` root fillets cut by an `R0.20` grooving blade) must be
//!      recognized as grooves, cut cleanly without gouging or `axis_travel_exceeded`, and report
//!      zero `internal_corner_radius` deviations.
//!   2. Parts with an internal central bore boss (`side == "od"`, radius < enclosing bore radius)
//!      in `sawn_slice` mode must keep the sawn-slice jaw fill in the outer wall so the internal
//!      boss hands off cleanly to VMC milling (`bore_boss_recess:*`) instead of failing Setup 2.
//!   3. Through-bores with a full-depth curved back recess (`R0.45` concave quarter-circle arc)
//!      must offset the Setup-1 fill polygon along the true solid-side circle normal so the fused
//!      Setup-1 target has zero crescent sliver voids (`recess_unresolved`).
//! - d2o#2353: Blind lathe tapping must not demand unconditional `+chamfer+overrun` extra drill
//!   depth on every iteration:
//!   - Auto mode (no `thread_depth_mm`) fits full thread inside the modeled blind bore whenever
//!     viable (`>= 3*pitch`), reporting zero `tap_drill_depth` deviations.
//!   - Explicit `thread_depth_mm` fits cleanly when `depth + chamfer + overrun <= bore_depth`, and
//!     honestly reports `tap_drill_depth` when the requested thread depth exceeds available depth.
//!   - Genuinely too-shallow blind holes still honestly report `tap_drill_depth`.

use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
use serde_json::{Map as JsonMap, Value};

use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
use d2cnc_lathe_cam::v1_engine::{TempDirGuard, temp_dir_guard};

#[derive(Clone, Copy)]
enum Seg {
    Line((f64, f64), (f64, f64)),
    Arc((f64, f64), (f64, f64), (f64, f64)),
}

fn write_revolved_profile(label: &str, segs: &[Seg]) -> (TempDirGuard, String) {
    let pnt = |p: (f64, f64)| gp_Pnt::new(p.1, 0.0, p.0);
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for &seg in segs {
        match seg {
            Seg::Line(a, b) => {
                let e = BRepBuilderAPI_MakeEdge::from_pnts(&pnt(a), &pnt(b))
                    .expect("line edge")
                    .Edge()
                    .expect("edge");
                wire_mk.Add(&e).expect("add line");
            }
            Seg::Arc(a, m, b) => {
                let curve = GC_MakeArcOfCircle::from_3pnts(&pnt(a), &pnt(m), &pnt(b))
                    .expect("arc curve")
                    .Value()
                    .expect("arc value");
                let e = BRepBuilderAPI_MakeEdge::from_curve(&curve)
                    .expect("arc edge")
                    .Edge()
                    .expect("edge");
                wire_mk.Add(&e).expect("add arc");
            }
        }
    }
    let wire = wire_mk.Wire().expect("wire");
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
    let shape: TopoDS_Shape = revol.Shape().expect("revolved shape");
    let dir = temp_dir_guard(label).expect("temp_dir_guard");
    let bytes = _step_bytes(&shape).expect("export STEP");
    let step_path = dir.path().join(format!("{label}.step"));
    std::fs::write(&step_path, bytes).expect("write STEP");
    (dir, step_path.to_string_lossy().to_string())
}

fn quarter_arc_mid(center: (f64, f64), r: f64, ang_a: f64, ang_b: f64) -> (f64, f64) {
    let mid = 0.5 * (ang_a + ang_b);
    (center.0 + r * mid.cos(), center.1 + r * mid.sin())
}

fn stainless_request(family: &str) -> JsonMap<String, Value> {
    serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": family },
        "material": {
            "class": "stainless",
            "grade": "304",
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
            "deeper_tap_drills": true,
            "drill_point_bottoms": true,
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

fn blocker_codes(res: &JsonMap<String, Value>) -> Vec<String> {
    res.get("blockers")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|b| b.get("code").and_then(Value::as_str).map(String::from))
        .collect()
}

fn deviation_kinds(res: &JsonMap<String, Value>) -> Vec<String> {
    res.get("deviations")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|d| d.get("kind").and_then(Value::as_str).map(String::from))
        .collect()
}

/// Issue #2352-A (DFM round-trip): modeling R0.25 groove root fillets + R0.45 OD shoulder fillet
/// on a Ø48 x 47.5 mm housing with a rear Ø44 spigot and Ø39.2 x 3.8 mm O-ring groove must pass
/// cleanly with zero blockers and zero `internal_corner_radius` deviations.
#[test]
fn issue_2352_filleted_oring_groove_on_stepped_spigot_round_trip() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let pi = std::f64::consts::PI;
    // Filleted variant:
    //   Rear face z = -47.5, front face z = 0.0, outer R = 24.0, rear spigot R = 22.0 (-47.5..-35.0)
    //   Shoulder fillet R0.45 at (-35.0, 22.0) -> (-34.55, 22.0) .. (-35.0, 22.45)?
    //   Wait: concave OD shoulder fillet between spigot R=22 (z=-47.5..-35.45) and wall z=-35.0:
    //   center = (-35.45, 22.45), radius = 0.45, from (-35.45, 22.0) [angle -pi/2] to (-35.0, 22.45) [angle 0].
    //   O-ring groove on rear spigot: z = -43.8..-40.0, floor R = 19.6, R0.25 concave root fillets on both ends.
    let rg = 0.25;
    let rs = 0.45;
    let c_gl = (-43.8 + rg, 19.6 + rg);
    let c_gr = (-40.0 - rg, 19.6 + rg);
    let c_sh = (-35.0 - rs, 22.0 + rs);
    let segs_filleted = vec![
        Seg::Line((-47.5, 0.0), (0.0, 0.0)),
        Seg::Line((0.0, 0.0), (0.0, 24.0)),
        Seg::Line((0.0, 24.0), (-35.0, 24.0)),
        Seg::Line((-35.0, 24.0), (-35.0, 22.0 + rs)),
        Seg::Arc(
            (-35.0, 22.0 + rs),
            quarter_arc_mid(c_sh, rs, 0.0, -pi / 2.0),
            (-35.0 - rs, 22.0),
        ),
        Seg::Line((-35.0 - rs, 22.0), (-40.0, 22.0)),
        Seg::Line((-40.0, 22.0), (-40.0, 19.6 + rg)),
        Seg::Arc(
            (-40.0, 19.6 + rg),
            quarter_arc_mid(c_gr, rg, 0.0, -pi / 2.0),
            (-40.0 - rg, 19.6),
        ),
        Seg::Line((-40.0 - rg, 19.6), (-43.8 + rg, 19.6)),
        Seg::Arc(
            (-43.8 + rg, 19.6),
            quarter_arc_mid(c_gl, rg, -pi / 2.0, -pi),
            (-43.8, 19.6 + rg),
        ),
        Seg::Line((-43.8, 19.6 + rg), (-43.8, 22.0)),
        Seg::Line((-43.8, 22.0), (-47.5, 22.0)),
        Seg::Line((-47.5, 22.0), (-47.5, 0.0)),
    ];
    let (_dir, step_path) = write_revolved_profile("issue_2352_filleted_groove", &segs_filleted);
    let req = stainless_request("turning");
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    let codes = blocker_codes(&res);
    let devs = deviation_kinds(&res);
    assert!(
        codes.is_empty(),
        "filleted O-ring groove + shoulder must pass with zero blockers, got: {:?}",
        res.get("blockers")
    );
    assert!(
        !devs.iter().any(|k| k == "internal_corner_radius"),
        "R0.25 groove root fillets + R0.45 shoulder fillet must emit zero internal_corner_radius deviations, got: {:?}",
        res.get("deviations")
    );
}

/// Issue #2352-B: Ø48 x 28.85 mm front head with a Ø33 blind bore housing an internal Ø12.6
/// central spring boss (`side == "od"`, R = 6.3 < 16.5) plus a rear Ø44 spigot with a filleted
/// Ø39.2 x 3.8 mm O-ring groove (R0.25 root fillets) and R0.45 shoulder fillet under `sawn_slice`
/// must hand the bore boss off to VMC (`bore_boss_recess:*`) and pass turning with zero corner
/// deviations.
#[test]
fn issue_2352_internal_bore_boss_sawn_slice_with_filleted_groove_hands_off_to_vmc() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let pi = std::f64::consts::PI;
    let rg = 0.25;
    let rs = 0.45;
    let c_gl = (-27.35 + rg, 19.6 + rg);
    let c_gr = (-23.55 - rg, 19.6 + rg);
    let c_sh = (-22.05 - rs, 22.0 + rs);
    // Front z = 0.0, back z = -28.85.
    // Front blind bore: R = 16.5 from z = 0.0 down to z = -22.05 (inside the sawn_slice jaw zone),
    // with concentric central spring boss R = 6.3 rising from z = -22.05 up to z = -16.33.
    // Rear Ø44 spigot starts at z = -22.05 (same Z as bore floor) with R0.45 shoulder fillet and
    // Ø39.2 x 3.8 mm O-ring groove (z = -23.55..-27.35) with R0.25 root fillets.
    let segs = vec![
        Seg::Line((-28.85, 0.0), (-16.33, 0.0)),
        Seg::Line((-16.33, 0.0), (-16.33, 6.3)),
        Seg::Line((-16.33, 6.3), (-22.05, 6.3)),
        Seg::Line((-22.05, 6.3), (-22.05, 16.5)),
        Seg::Line((-22.05, 16.5), (0.0, 16.5)),
        Seg::Line((0.0, 16.5), (0.0, 24.0)),
        Seg::Line((0.0, 24.0), (-22.05, 24.0)),
        Seg::Line((-22.05, 24.0), (-22.05, 22.0 + rs)),
        Seg::Arc(
            (-22.05, 22.0 + rs),
            quarter_arc_mid(c_sh, rs, 0.0, -pi / 2.0),
            (-22.05 - rs, 22.0),
        ),
        Seg::Line((-22.05 - rs, 22.0), (-23.55, 22.0)),
        Seg::Line((-23.55, 22.0), (-23.55, 19.6 + rg)),
        Seg::Arc(
            (-23.55, 19.6 + rg),
            quarter_arc_mid(c_gr, rg, 0.0, -pi / 2.0),
            (-23.55 - rg, 19.6),
        ),
        Seg::Line((-23.55 - rg, 19.6), (-27.35 + rg, 19.6)),
        Seg::Arc(
            (-27.35 + rg, 19.6),
            quarter_arc_mid(c_gl, rg, -pi / 2.0, -pi),
            (-27.35, 19.6 + rg),
        ),
        Seg::Line((-27.35, 19.6 + rg), (-27.35, 22.0)),
        Seg::Line((-27.35, 22.0), (-28.85, 22.0)),
        Seg::Line((-28.85, 22.0), (-28.85, 0.0)),
    ];
    let (_dir, step_path) = write_revolved_profile("issue_2352_bore_boss_sawn", &segs);
    let req = stainless_request("turn_mill");
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    let codes = blocker_codes(&res);
    let devs = deviation_kinds(&res);
    assert_eq!(
        codes,
        vec!["milling_handoff_pending".to_string()],
        "expected ONLY milling_handoff_pending (with internal spring boss handed to VMC), got: {:?}",
        res.get("blockers")
    );
    let handed_ids: Vec<String> = res
        .get("blockers")
        .and_then(Value::as_array)
        .and_then(|a| a.first())
        .and_then(|b| b.get("feature_ids"))
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(String::from))
        .collect();
    assert!(
        handed_ids.iter().any(|id| id.starts_with("bore_boss_recess:")),
        "expected internal spring boss to be handed off as bore_boss_recess, got: {handed_ids:?}"
    );
    assert!(
        !devs.iter().any(|k| k == "internal_corner_radius"),
        "expected zero internal_corner_radius deviations, got: {:?}",
        res.get("deviations")
    );
}

/// Issue #2352-C: Ø48 x 6.5 mm nose cap with Ø18 through bore, full-depth R0.45 quarter-circle
/// concave back diaphragm recess (`(-6.05, 13.05) -> (-6.50, 13.50)`), and front Ø33 spigot with
/// R0.45 concave shoulder fillet must pass with zero blockers (no `recess_unresolved` crescent
/// sliver voids) and zero `internal_corner_radius` deviations.
#[test]
fn issue_2352_curved_full_depth_bore_fillet_second_setup_no_slivers() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let pi = std::f64::consts::PI;
    let r = 0.45;
    let c_id = (-6.5, 13.05);
    let c_od = (-4.0 + r, 16.5 + r);
    let segs = vec![
        Seg::Line((-6.5, 13.5), (-6.5, 24.0)),
        Seg::Line((-6.5, 24.0), (-4.0, 24.0)),
        Seg::Line((-4.0, 24.0), (-4.0, 16.5 + r)),
        Seg::Arc(
            (-4.0, 16.5 + r),
            quarter_arc_mid(c_od, r, pi, 1.5 * pi),
            (-4.0 + r, 16.5),
        ),
        Seg::Line((-4.0 + r, 16.5), (0.0, 16.5)),
        Seg::Line((0.0, 16.5), (0.0, 9.0)),
        Seg::Line((0.0, 9.0), (-6.05, 9.0)),
        Seg::Line((-6.05, 9.0), (-6.05, 13.05)),
        Seg::Arc(
            (-6.05, 13.05),
            quarter_arc_mid(c_id, r, 0.0, pi / 2.0),
            (-6.5, 13.5),
        ),
    ];
    let (_dir, step_path) = write_revolved_profile("issue_2352_nose_cap_arc_bore", &segs);
    let req = stainless_request("turning");
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    let codes = blocker_codes(&res);
    let devs = deviation_kinds(&res);
    assert!(
        codes.is_empty(),
        "curved full-depth bore fillet must plan cleanly with zero blockers, got: {:?}",
        res.get("blockers")
    );
    assert!(
        !devs.iter().any(|k| k == "internal_corner_radius"),
        "R0.45 bore & spigot fillets must emit zero internal_corner_radius deviations, got: {:?}",
        res.get("deviations")
    );
}

/// Issue #2353: blind lathe M4x0.7 tapping must fit inside the modeled bore by default without an
/// infinite `+3.15 mm` depth loop, honor explicit `thread_depth_mm`, and still honestly report
/// `tap_drill_depth` when the requested thread depth or minimum viable engagement genuinely needs
/// deeper drilling.
#[test]
fn issue_2353_blind_lathe_tapping_auto_and_explicit_depth_no_infinite_loop() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let drill_r = 1.65; // Ø3.3 mm M4x0.7 tap drill
    let cone_h = drill_r / (59.0_f64).to_radians().tan(); // 118° drill point

    let make_carrier = |label: &str, cyl_depth: f64| -> (TempDirGuard, String) {
        let z_cyl = -cyl_depth;
        let z_apex = z_cyl - cone_h;
        let segs = vec![
            Seg::Line((-20.0, 0.0), (z_apex, 0.0)),
            Seg::Line((z_apex, 0.0), (z_cyl, drill_r)),
            Seg::Line((z_cyl, drill_r), (0.0, drill_r)),
            Seg::Line((0.0, drill_r), (0.0, 5.0)),
            Seg::Line((0.0, 5.0), (-20.0, 5.0)),
            Seg::Line((-20.0, 5.0), (-20.0, 0.0)),
        ];
        write_revolved_profile(label, &segs)
    };

    // 1. 11.51 mm blind M4x0.7 bore — auto depth (no thread_depth_mm): ZERO tap_drill_depth.
    let (_d1, path_1151) = make_carrier("issue_2353_carrier_1151", 11.50858);
    {
        let mut req = stainless_request("turning");
        req.insert(
            "threads".to_string(),
            serde_json::json!([{
                "side": "id",
                "diameter_mm": 3.3,
                "z_from_mm": -11.50858,
                "z_to_mm": 0.0,
                "designation": "M4x0.7",
                "class": "6H",
                "confirmed": true
            }]),
        );
        let res = run_v1_job(&path_1151, &req, None, None, None, None);
        assert!(
            blocker_codes(&res).is_empty(),
            "auto-depth blind M4x0.7 at 11.51 mm must pass, got: {:?}",
            res.get("blockers")
        );
        assert!(
            !deviation_kinds(&res).iter().any(|k| k == "tap_drill_depth"),
            "auto-depth blind M4x0.7 at 11.51 mm must not loop on tap_drill_depth, got: {:?}",
            res.get("deviations")
        );
    }

    // 2. 11.51 mm bore with explicit `thread_depth_mm: 7.5`: ZERO tap_drill_depth.
    {
        let mut req = stainless_request("turning");
        req.insert(
            "threads".to_string(),
            serde_json::json!([{
                "side": "id",
                "diameter_mm": 3.3,
                "z_from_mm": -11.50858,
                "z_to_mm": 0.0,
                "designation": "M4x0.7",
                "class": "6H",
                "thread_depth_mm": 7.5,
                "confirmed": true
            }]),
        );
        let res = run_v1_job(&path_1151, &req, None, None, None, None);
        assert!(
            blocker_codes(&res).is_empty(),
            "explicit 7.5 mm thread in 11.51 mm bore must pass, got: {:?}",
            res.get("blockers")
        );
        assert!(
            !deviation_kinds(&res).iter().any(|k| k == "tap_drill_depth"),
            "explicit 7.5 mm thread in 11.51 mm bore must have zero tap_drill_depth, got: {:?}",
            res.get("deviations")
        );
    }

    // 3. 11.51 mm bore with explicit `thread_depth_mm: 10.0`: HONEST tap_drill_depth (~13.15 mm).
    {
        let mut req = stainless_request("turning");
        req.insert(
            "threads".to_string(),
            serde_json::json!([{
                "side": "id",
                "diameter_mm": 3.3,
                "z_from_mm": -11.50858,
                "z_to_mm": 0.0,
                "designation": "M4x0.7",
                "class": "6H",
                "thread_depth_mm": 10.0,
                "confirmed": true
            }]),
        );
        let res = run_v1_job(&path_1151, &req, None, None, None, None);
        assert!(
            blocker_codes(&res).is_empty(),
            "explicit 10.0 mm thread with deeper_tap_drills must pass, got: {:?}",
            res.get("blockers")
        );
        let tap_dev = res
            .get("deviations")
            .and_then(Value::as_array)
            .and_then(|a| a.iter().find(|d| d.get("kind").and_then(Value::as_str) == Some("tap_drill_depth")))
            .expect("explicit 10.0 mm thread in 11.51 mm bore must honestly emit tap_drill_depth");
        assert!(
            (tap_dev["full_thread_mm"].as_f64().unwrap_or(0.0) - 10.0).abs() < 1e-4,
            "expected full_thread_mm == 10.0, got: {tap_dev}"
        );
    }

    // 4. Too-shallow 4.0 mm bore in auto mode: HONEST tap_drill_depth to minimum viable engagement.
    let (_d2, path_40) = make_carrier("issue_2353_carrier_40", 4.0);
    {
        let mut req = stainless_request("turning");
        req.insert(
            "threads".to_string(),
            serde_json::json!([{
                "side": "id",
                "diameter_mm": 3.3,
                "z_from_mm": -4.0,
                "z_to_mm": 0.0,
                "designation": "M4x0.7",
                "class": "6H",
                "confirmed": true
            }]),
        );
        let res = run_v1_job(&path_40, &req, None, None, None, None);
        assert!(
            blocker_codes(&res).is_empty(),
            "too-shallow 4.0 mm bore with deeper_tap_drills must pass, got: {:?}",
            res.get("blockers")
        );
        let tap_dev = res
            .get("deviations")
            .and_then(Value::as_array)
            .and_then(|a| a.iter().find(|d| d.get("kind").and_then(Value::as_str) == Some("tap_drill_depth")))
            .expect("too-shallow 4.0 mm blind M4x0.7 bore must honestly emit tap_drill_depth");
        let made = tap_dev["made_full_diameter_depth_mm"].as_f64().unwrap_or(0.0);
        assert!(
            made < 6.0 && made >= 5.0,
            "expected minimum-viable deepen (~5.25 mm), not 4.0+3.15=7.15 mm, got: {tap_dev}"
        );
    }
}
