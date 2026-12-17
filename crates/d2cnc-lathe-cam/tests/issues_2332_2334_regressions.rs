//! Anonymized synthetic SolidCore B-Rep regression tests for:
//! - d2o#2334: False-positive 0.4 mm `internal_corner_radius` deviation on flat 4-face cylindrical
//!   washers / spacer rings (`sawn_slice` with open air behind `part_min_mm`), plus negative control
//!   verifying a real internal step corner on a finished part face STILL reports deviation.
//! - d2o#2332: Modeled R0.20–R0.50 mm concave lathe fillets across all 4 failure buckets:
//!   - Bucket 1: Stepped-ID bushings/sleeves (`profile arc radius mismatch`)
//!   - Buckets 2 & 3: OD shoulder concave fillets (`R0.20`, `R0.25`, `R0.40`, `R0.42`, `R0.45`,
//!     `R0.50` — exact-match nose, no part-off blade hijack, tiny-margin roughing / micro-arc
//!     3-decimal quantization, `end_wall_stock_leave_mm`, safe retract)
//!   - Bucket 4: Two-setup & `sawn_slice` parts with concave fillets at split boundaries
//!   - Negative control: `sharp_internal_corners_required` (`strict`) refusal when `R_fillet` is
//!     smaller than the smallest available insert.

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

fn lathe_request(material_class: &str, grade: &str, iso_group: &str) -> JsonMap<String, Value> {
    serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": "turning" },
        "material": {
            "class": material_class,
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
            "available_diameters_mm": [20.0, 25.0, 30.0, 35.0, 40.0, 42.0, 45.0, 50.0, 55.0, 60.0, 120.0]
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
                    "materials": ["stainless", "plastic", "aluminum"]
                }
            ]
        }
    }))
    .expect("request json")
}

fn corner_deviations(res: &JsonMap<String, Value>) -> Vec<&JsonMap<String, Value>> {
    res.get("deviations")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .filter(|d| d.get("kind").and_then(Value::as_str) == Some("internal_corner_radius"))
        .collect()
}

fn assert_verified_no_corner_deviations(label: &str, res: &JsonMap<String, Value>) {
    let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
    let blockers = res.get("blockers").and_then(Value::as_array);
    assert_eq!(
        verdict, "verified",
        "{label}: expected verified, got verdict={verdict:?}, blockers={blockers:?}"
    );
    assert!(
        blockers.is_none_or(|b| b.is_empty()),
        "{label}: expected zero blockers, got {blockers:?}"
    );
    let devs = corner_deviations(res);
    assert!(
        devs.is_empty(),
        "{label}: expected zero internal_corner_radius deviations, got {devs:?}"
    );
}

fn assert_no_partoff_on_profile_ops(label: &str, res: &JsonMap<String, Value>) {
    let ops = res
        .get("operations")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    for op in ops {
        let strategy = op.get("strategy").and_then(Value::as_str).unwrap_or("");
        let tool_id = op.get("tool_id").and_then(Value::as_str).unwrap_or("");
        let role = op.get("cutting_role").and_then(Value::as_str).unwrap_or("");
        assert!(
            !(strategy == "profile" && (tool_id.contains("partoff") || role == "part_off")),
            "{label}: concave profile op was hijacked onto part-off blade: {op:?}"
        );
    }
}

fn without_partoff(mut req: JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut moved: Vec<Value> = Vec::new();
    if let Some(tooling) = req.get_mut("tooling").and_then(Value::as_object_mut) {
        if let Some(stations) = tooling.get_mut("stations").and_then(Value::as_array_mut) {
            let mut kept = Vec::new();
            for s in stations.drain(..) {
                if s.get("role").and_then(Value::as_str) == Some("part_off") {
                    moved.push(s);
                } else {
                    kept.push(s);
                }
            }
            *stations = kept;
        }
        if let Some(na) = tooling.get_mut("not_available").and_then(Value::as_array_mut) {
            for mut m in moved {
                if let Some(obj) = m.as_object_mut() {
                    obj.remove("station");
                    obj.remove("offset_number");
                }
                na.push(m);
            }
        }
    }
    if let Some(stock) = req.get_mut("stock").and_then(Value::as_object_mut) {
        stock.insert("plates".to_string(), Value::Array(Vec::new()));
        stock.insert("density_g_cm3".to_string(), Value::from(8.0));
        stock.insert("bar_rate_inr_per_kg".to_string(), Value::from(5000.0));
    }
    if let Some(options) = req.get_mut("options").and_then(Value::as_object_mut) {
        options.insert("machine_rate_inr_per_hour".to_string(), Value::from(400.0));
    }
    req
}

fn with_catalogue_fallback(mut req: JsonMap<String, Value>, enabled: bool) -> JsonMap<String, Value> {
    req.get_mut("options")
        .and_then(Value::as_object_mut)
        .unwrap()
        .insert(
            "tool_fallback".to_string(),
            serde_json::json!({ "catalogue": enabled }),
        );
    req
}

fn washer_segs(od_r: f64, id_r: f64, length: f64) -> Vec<Seg> {
    vec![
        Seg::Line((0.0, id_r), (0.0, od_r)),
        Seg::Line((0.0, od_r), (-length, od_r)),
        Seg::Line((-length, od_r), (-length, id_r)),
        Seg::Line((-length, id_r), (0.0, id_r)),
    ]
}

fn od_shoulder_fillet_segs(
    r_small: f64,
    r_big: f64,
    z_step: f64,
    z_back: f64,
    fillet_r: f64,
) -> Vec<Seg> {
    let k = std::f64::consts::FRAC_1_SQRT_2;
    let cz = z_step + fillet_r;
    let cr = r_small + fillet_r;
    let a = (cz, r_small);
    let m = (cz - fillet_r * k, cr - fillet_r * k);
    let b = (z_step, cr);
    vec![
        Seg::Line((0.0, 0.0), (0.0, r_small)),
        Seg::Line((0.0, r_small), a),
        Seg::Arc(a, m, b),
        Seg::Line(b, (z_step, r_big)),
        Seg::Line((z_step, r_big), (z_back, r_big)),
        Seg::Line((z_back, r_big), (z_back, 0.0)),
        Seg::Line((z_back, 0.0), (0.0, 0.0)),
    ]
}

fn id_stepped_bush_fillet_segs(
    od_r: f64,
    r_small: f64,
    r_big: f64,
    z_step: f64,
    z_back: f64,
    fillet_r: f64,
) -> Vec<Seg> {
    let k = std::f64::consts::FRAC_1_SQRT_2;
    let cz = z_step + fillet_r;
    let cr = r_big - fillet_r;
    let a = (z_step, cr);
    let m = (cz - fillet_r * k, cr + fillet_r * k);
    let b = (cz, r_big);
    vec![
        Seg::Line((0.0, r_big), (0.0, od_r)),
        Seg::Line((0.0, od_r), (z_back, od_r)),
        Seg::Line((z_back, od_r), (z_back, r_small)),
        Seg::Line((z_back, r_small), (z_step, r_small)),
        Seg::Line((z_step, r_small), a),
        Seg::Arc(a, m, b),
        Seg::Line(b, (0.0, r_big)),
    ]
}

/// Issue #2334: Flat 4-face cylindrical washers / spacer rings on `sawn_slice` must over-turn the
/// OD past `part_min_mm` into sacrificial waste stock and emit zero `internal_corner_radius`
/// deviations while passing Setup 1 and Setup 2 `stock_vs_step`.
#[test]
fn issue_2334_flat_washers_sawn_slice_zero_corner_deviations() {
    d2cnc_lathe_cam::init_runtime_hooks();

    // Small spacer ring (Ø16 x Ø9 x 3.4 mm) and medium washer (Ø37 x Ø13 x 4.0 mm)
    // With `partoff_mgmn` unavailable (matching production `parting_reach_insufficient`),
    // all three flat 4-face rings choose `sawn_slice` with open air behind `part_min_mm`.
    for (label, od, id, len, mat_class, grade, iso) in [
        ("issue_2334_small_ring", 16.0, 9.0, 3.4, "plastic", "PTFE", "O"),
        ("issue_2334_medium_washer", 37.0, 13.0, 4.0, "stainless", "304", "M"),
        ("issue_2334_large_ring", 116.0, 100.0, 1.7, "plastic", "PTFE", "O"),
    ] {
        let (_dir, step_path) = write_revolved_profile(label, &washer_segs(od / 2.0, id / 2.0, len));
        let req = without_partoff(lathe_request(mat_class, grade, iso));
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations(label, &res);
        assert_eq!(
            res.get("stock")
                .and_then(|s| s.get("blank"))
                .and_then(Value::as_str),
            Some("sawn_slice"),
            "{label}: expected sawn_slice route"
        );
    }
}

/// Issue #2334 edge case: Thin flat 4-face washers (`Ø37 × Ø13 × 4.0 mm` and `4.5 mm`) on a
/// `10 mm` sawn slice where nominal `face_allowance_side_1_mm = 2.5` leaves `< JAW_CLEARANCE_MM +
/// nose_radius` behind `part_min_mm` must shift excess Side-1 facing stock onto Side 2 (and grow
/// `slice_length_mm` only when Side 1 hits its minimum clean-up allowance) so Setup 1 keeps full
/// `JAW_CLEARANCE_MM` + OD over-turn and emits zero `internal_corner_radius` deviations.
#[test]
fn issue_2334_tight_sawn_slice_washers_shift_side1_and_preserve_jaw_clearance() {
    d2cnc_lathe_cam::init_runtime_hooks();

    let with_inventory_drill_13 = |mut req: JsonMap<String, Value>| {
        if let Some(tooling) = req.get_mut("tooling").and_then(Value::as_object_mut) {
            tooling.insert(
                "inventory".to_string(),
                serde_json::json!({
                    "tools": [
                        {
                            "item_id": "drill-13", "category": "drill_bit", "quantity": 1,
                            "specs": {
                                "diameter_mm": 13.0, "shank_diameter_mm": 13.0,
                                "shank": "Straight", "length_class": "Jobber",
                                "tool_material": "HSS", "length_of_cut_mm": 101.0,
                                "max_depth_mm": 101.0, "overall_length_mm": 151.0,
                                "point_angle_deg": 118.0
                            }
                        },
                        {
                            "item_id": "spot-6", "category": "spot_drill", "quantity": 1,
                            "specs": {
                                "diameter_mm": 6.0, "shank_diameter_mm": 6.0,
                                "shank": "Straight", "tool_material": "Carbide",
                                "length_of_cut_mm": 12.0, "max_depth_mm": 12.0,
                                "overall_length_mm": 50.0, "point_angle_deg": 90.0
                            }
                        }
                    ],
                    "holders": [
                        {
                            "item_id": "chuck-1", "category": "drill_chuck",
                            "iso_code": "DRILL CHUCK 1-13 JT6", "quantity": 1,
                            "specs": { "taper": "JT6", "clamping_range_mm": [1.0, 13.0] }
                        },
                        {
                            "item_id": "arbor-1", "category": "arbor",
                            "iso_code": "MT4-JT6", "quantity": 1,
                            "specs": { "taper": "MT4-JT6" }
                        },
                        {
                            "item_id": "socket-mt4", "category": "socket",
                            "iso_code": "OD40-MT4", "quantity": 1,
                            "specs": { "taper": "MT4" }
                        }
                    ]
                }),
            );
        }
        if let Some(stock) = req.get_mut("stock").and_then(Value::as_object_mut) {
            stock.insert("radial_allowance_mm".to_string(), Value::from(2.0));
            stock.insert("face_allowance_mm".to_string(), Value::from(2.0));
        }
        req
    };

    // (a) Ø37 × Ø13 × 4.0 mm flat washer with R0.4 VBGT tooling (exact `grip = 2.55` dead zone:
    //     old `side_1 = 2.5, side_2 = 3.5` left only 0.95 mm < JAW_CLEARANCE_MM behind part_min).
    {
        let (_dir, step_path) =
            write_revolved_profile("issue_2334_4mm_r04_tight", &washer_segs(18.5, 6.5, 4.0));
        let mut req = with_inventory_drill_13(with_catalogue_fallback(
            without_partoff(lathe_request("aluminum", "6082", "N")),
            false,
        ));
        if let Some(tooling) = req.get_mut("tooling").and_then(Value::as_object_mut) {
            tooling.insert("stations".to_string(), Value::Array(Vec::new()));
            if let Some(na) = tooling.get_mut("not_available").and_then(Value::as_array_mut) {
                na.push(serde_json::json!({
                    "role": "od_rough",
                    "tool_key": "od_profile_vbgt_polished_svubr",
                    "assembly_id": "od_profile_vbgt_polished_svubr",
                    "holder_iso": "SVUBR-2525M-16", "insert_iso": "VBGT160404-AR",
                    "hand": "R", "nose_radius_mm": 0.4, "tip_direction": 3
                }));
                na.push(serde_json::json!({
                    "role": "od_finish",
                    "tool_key": "od_finish_vbgt_polished_svubr",
                    "assembly_id": "od_finish_vbgt_polished_svubr",
                    "holder_iso": "SVUBR-2525M-16", "insert_iso": "VBGT160404-AR",
                    "hand": "R", "nose_radius_mm": 0.4, "tip_direction": 3
                }));
            }
        }
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations("issue_2334_4mm_r04_tight", &res);
        assert!(
            res.get("verification")
                .and_then(|v| v.get("findings"))
                .is_none_or(Value::is_null),
            "expected no verification findings"
        );
        let stock = res.get("stock").and_then(Value::as_object).expect("stock");
        assert_eq!(stock.get("blank").and_then(Value::as_str), Some("sawn_slice"));
        let slice = stock.get("slice_length_mm").and_then(Value::as_f64).unwrap();
        let s1 = stock.get("face_allowance_side_1_mm").and_then(Value::as_f64).unwrap();
        let s2 = stock.get("face_allowance_side_2_mm").and_then(Value::as_f64).unwrap();
        let grip = stock.get("grip_mm").and_then(Value::as_f64).unwrap();
        assert!((slice - 10.0).abs() < 1e-6, "slice should stay 10.0 mm, got {slice}");
        assert!(s1 >= 1.0 - 1e-6 && s1 < 2.5, "side_1 should shift down cleanly, got {s1}");
        assert!(
            s2 - grip >= d2cnc_lathe_cam::sawn_blank::JAW_CLEARANCE_MM + 0.4,
            "Setup 1 must retain full JAW_CLEARANCE_MM + overturn behind part_min: s2={s2}, grip={grip}"
        );
    }

    // (b) Ø37 × Ø13 × 4.0 mm SS304 + EN8 shop-only (R0.8 rough + R0.4 finish, `grip = 2.35`)
    //     on a 10.0 mm sawn slice.
    for (label, mat_class, grade, iso, cat) in [
        ("issue_2334_4mm_ss304_slice", "stainless", "304", "M", true),
        ("issue_2334_4mm_en8_r08_r04_slice", "steel", "EN8", "P", false),
    ] {
        let (_dir, step_path) = write_revolved_profile(label, &washer_segs(18.5, 6.5, 4.0));
        let req = with_inventory_drill_13(with_catalogue_fallback(
            without_partoff(lathe_request(mat_class, grade, iso)),
            cat,
        ));
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations(label, &res);
        let stock = res.get("stock").and_then(Value::as_object).expect("stock");
        assert_eq!(stock.get("blank").and_then(Value::as_str), Some("sawn_slice"));
        let slice = stock.get("slice_length_mm").and_then(Value::as_f64).unwrap();
        let s2 = stock.get("face_allowance_side_2_mm").and_then(Value::as_f64).unwrap();
        let grip = stock.get("grip_mm").and_then(Value::as_f64).unwrap();
        assert!((slice - 10.0).abs() < 1e-6, "{label}: expected 10.0 mm slice, got {slice}");
        assert!(
            s2 - grip >= d2cnc_lathe_cam::sawn_blank::JAW_CLEARANCE_MM + 0.8,
            "{label}: Setup 1 must retain full JAW_CLEARANCE_MM + overturn: s2={s2}, grip={grip}"
        );
    }

    // (c) Ø37 × Ø13 × 4.5 mm flat washer: shifting Side 1 to minimum 1.0 mm still leaves a 0.2 mm
    //     deficit on a 10.0 mm slice, so `slice_length_mm` grows cleanly to 10.2 mm.
    {
        let (_dir, step_path) =
            write_revolved_profile("issue_2334_4p5mm_slice_bump", &washer_segs(18.5, 6.5, 4.5));
        let mut req = with_inventory_drill_13(with_catalogue_fallback(
            without_partoff(lathe_request("aluminum", "6082", "N")),
            false,
        ));
        if let Some(tooling) = req.get_mut("tooling").and_then(Value::as_object_mut) {
            tooling.insert("stations".to_string(), Value::Array(Vec::new()));
            if let Some(na) = tooling.get_mut("not_available").and_then(Value::as_array_mut) {
                na.push(serde_json::json!({
                    "role": "od_rough",
                    "tool_key": "od_profile_vbgt_polished_svubr",
                    "assembly_id": "od_profile_vbgt_polished_svubr",
                    "holder_iso": "SVUBR-2525M-16", "insert_iso": "VBGT160404-AR",
                    "hand": "R", "nose_radius_mm": 0.4, "tip_direction": 3
                }));
                na.push(serde_json::json!({
                    "role": "od_finish",
                    "tool_key": "od_finish_vbgt_polished_svubr",
                    "assembly_id": "od_finish_vbgt_polished_svubr",
                    "holder_iso": "SVUBR-2525M-16", "insert_iso": "VBGT160404-AR",
                    "hand": "R", "nose_radius_mm": 0.4, "tip_direction": 3
                }));
            }
        }
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations("issue_2334_4p5mm_slice_bump", &res);
        let stock = res.get("stock").and_then(Value::as_object).expect("stock");
        let slice = stock.get("slice_length_mm").and_then(Value::as_f64).unwrap();
        let s1 = stock.get("face_allowance_side_1_mm").and_then(Value::as_f64).unwrap();
        let s2 = stock.get("face_allowance_side_2_mm").and_then(Value::as_f64).unwrap();
        let grip = stock.get("grip_mm").and_then(Value::as_f64).unwrap();
        assert!((s1 - 1.0).abs() < 1e-6, "side_1 should clamp at 1.0 mm, got {s1}");
        assert!(slice > 10.0, "slice_length_mm should grow past 10.0 mm, got {slice}");
        assert!(
            s2 - grip >= d2cnc_lathe_cam::sawn_blank::JAW_CLEARANCE_MM + 0.4,
            "Setup 1 must retain full JAW_CLEARANCE_MM + overturn: s2={s2}, grip={grip}"
        );
    }
}

/// Issue #2334 unit check: `sawn_blank::slice_plan` shifts Side 1 onto Side 2 inside a fixed
/// `min_slice_mm` when possible, grows the slice when Side 1 hits its floor, preserves gas-cutter
/// HAZ + accuracy floor, and leaves the `band_radius` regime untouched.
#[test]
fn issue_2334_slice_plan_sizing_invariants() {
    use d2cnc_lathe_cam::sawn_blank::{slice_plan, JAW_CLEARANCE_MM};

    let saw: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "cut_accuracy_mm": 0.5,
        "heat_affected_mm": 0.0,
        "min_slice_mm": 10.0,
        "kerf_mm": 2.0
    }))
    .unwrap();

    // 1. 4.0 mm washer, grip=2.55, corner=0.4: shifts 0.95 mm from Side 1 -> Side 2, slice stays 10.0.
    let p1 = slice_plan((-4.0, 0.0), 2.0, 2.55, &saw, 0.4).unwrap();
    assert!((p1["face_allowance_side_1_mm"].as_f64().unwrap() - 1.55).abs() < 1e-9);
    assert!((p1["face_allowance_side_2_mm"].as_f64().unwrap() - 4.45).abs() < 1e-9);
    assert!((p1["slice_length_mm"].as_f64().unwrap() - 10.0).abs() < 1e-9);
    assert!(p1["face_allowance_side_2_mm"].as_f64().unwrap() - 2.55 >= JAW_CLEARANCE_MM + 0.9 - 1e-9);

    // 2. 4.5 mm washer, grip=2.80, corner=0.4: Side 1 hits 1.0 floor, slice grows cleanly to 10.2.
    let p2 = slice_plan((-4.5, 0.0), 2.0, 2.80, &saw, 0.4).unwrap();
    assert!((p2["face_allowance_side_1_mm"].as_f64().unwrap() - 1.0).abs() < 1e-9);
    assert!((p2["face_allowance_side_2_mm"].as_f64().unwrap() - 4.70).abs() < 1e-9);
    assert!((p2["slice_length_mm"].as_f64().unwrap() - 10.20).abs() < 1e-9);

    // 3. Gas cutter with HAZ=1.5 + cut_accuracy=1.5: Side 1 never drops below 3.5 mm.
    let gas: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "cut_accuracy_mm": 1.5,
        "heat_affected_mm": 1.5,
        "min_slice_mm": 10.0,
        "kerf_mm": 3.0
    }))
    .unwrap();
    let p3 = slice_plan((-4.0, 0.0), 2.0, 4.0, &gas, 0.4).unwrap();
    assert!(p3["face_allowance_side_1_mm"].as_f64().unwrap() >= 3.5 - 1e-9);
    assert!(p3["face_allowance_side_2_mm"].as_f64().unwrap() - 4.0 >= JAW_CLEARANCE_MM + 0.9 - 1e-9);

    // 4. Band-radius regime (6.0 mm part, grip=3.55 > side_2=2.5): untouched.
    let p4 = slice_plan((-6.0, 0.0), 2.0, 3.55, &saw, 0.4).unwrap();
    assert!((p4["face_allowance_side_1_mm"].as_f64().unwrap() - 2.5).abs() < 1e-9);
    assert!((p4["face_allowance_side_2_mm"].as_f64().unwrap() - 2.5).abs() < 1e-9);
    assert!((p4["slice_length_mm"].as_f64().unwrap() - 11.0).abs() < 1e-9);
}

/// Issue #2334 negative control: A stepped washer on `sawn_slice` with a REAL sharp 90° internal
/// shoulder corner on a finished part face MUST STILL report `internal_corner_radius` at that real
/// corner, while NOT reporting any spurious deviation at `part_min_mm`.
#[test]
fn issue_2334_negative_control_stepped_washer_keeps_real_internal_corner_deviation() {
    d2cnc_lathe_cam::init_runtime_hooks();
    // Ø25 front boss (2.0 mm) + Ø37 rear flange (2.0 mm), Ø13 through bore, sharp step at Z=-2.0
    let segs = vec![
        Seg::Line((0.0, 6.5), (0.0, 12.5)),
        Seg::Line((0.0, 12.5), (-2.0, 12.5)),
        Seg::Line((-2.0, 12.5), (-2.0, 18.5)),
        Seg::Line((-2.0, 18.5), (-4.0, 18.5)),
        Seg::Line((-4.0, 18.5), (-4.0, 6.5)),
        Seg::Line((-4.0, 6.5), (0.0, 6.5)),
    ];
    let (_dir, step_path) = write_revolved_profile("issue_2334_stepped_neg_ctrl", &segs);
    let req = without_partoff(lathe_request("stainless", "304", "M"));
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
    assert_eq!(
        verdict,
        "verified",
        "stepped washer should verify, blockers={:?}",
        res.get("blockers")
    );
    let devs = corner_deviations(&res);
    assert_eq!(
        devs.len(),
        1,
        "expected exactly 1 real internal_corner_radius deviation (at Z=-2.0, NOT Z=-4.0), got {devs:?}"
    );
    let cz = devs[0]
        .get("corner_z_mm")
        .and_then(Value::as_f64)
        .expect("corner_z_mm");
    assert!(
        (cz - (-2.0)).abs() < 0.05,
        "real corner deviation must be at Z=-2.0, got {cz}"
    );
}

/// Issue #2332 Bucket 1: Stepped-ID bushings/sleeves with modeled R0.45 and R0.50 concave fillets
/// at the bore step must not fail with `profile arc radius mismatch`.
#[test]
fn issue_2332_bucket1_stepped_id_bush_concave_fillets() {
    d2cnc_lathe_cam::init_runtime_hooks();
    for (label, r_fillet) in [
        ("issue_2332_b1_id_r040", 0.40),
        ("issue_2332_b1_id_r045", 0.45),
        ("issue_2332_b1_id_r050", 0.50),
    ] {
        let segs = id_stepped_bush_fillet_segs(18.0, 7.0, 11.0, -10.0, -22.0, r_fillet);
        let (_dir, step_path) = write_revolved_profile(label, &segs);
        let req = lathe_request("stainless", "304", "M");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations(label, &res);
    }
}

/// Issue #2332 Buckets 2 & 3: Stepped shafts with modeled OD shoulder concave fillets across
/// R0.20, R0.25, R0.40, R0.42, R0.45, R0.50 must verify cleanly without `partoff` hijack,
/// `nc_replay_mismatch`, or `collision`.
#[test]
fn issue_2332_buckets2_3_od_shoulder_concave_fillets() {
    d2cnc_lathe_cam::init_runtime_hooks();
    // 1. Catalogue enabled (VBMT160402 R0.20 available for R0.20/R0.25; VBMT160404 R0.40 for R0.40+):
    for (label, r_fillet, z_step) in [
        ("issue_2332_b23_od_r020", 0.20, -14.0),
        ("issue_2332_b23_od_r025", 0.25, -14.0),
        ("issue_2332_b23_od_r040", 0.40, -14.0),
        ("issue_2332_b23_od_r042_frac", 0.42, -14.373),
        ("issue_2332_b23_od_r045_frac", 0.45, -14.373),
        ("issue_2332_b23_od_r050_frac", 0.50, -14.373),
    ] {
        let segs = od_shoulder_fillet_segs(8.0, 24.0, z_step, -28.0, r_fillet);
        let (_dir, step_path) = write_revolved_profile(label, &segs);
        let req = lathe_request("stainless", "304", "M");
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations(label, &res);
        assert_no_partoff_on_profile_ops(label, &res);
    }

    // 2. Shop tools only (catalogue disabled: ONLY R0.40 VBMT160404 + R0.20 partoff_mgmn on turret):
    //    R0.40, R0.42, R0.45, R0.50 MUST cut cleanly with VBMT160404 (NEVER hijacked to partoff!).
    for (label, r_fillet, z_step) in [
        ("issue_2332_b23_shop_r040", 0.40, -14.0),
        ("issue_2332_b23_shop_r042", 0.42, -14.373),
        ("issue_2332_b23_shop_r045", 0.45, -14.373),
        ("issue_2332_b23_shop_r050", 0.50, -14.373),
    ] {
        let segs = od_shoulder_fillet_segs(8.0, 24.0, z_step, -28.0, r_fillet);
        let (_dir, step_path) = write_revolved_profile(label, &segs);
        let req = with_catalogue_fallback(lathe_request("steel", "EN8", "P"), false);
        let res = run_v1_job(&step_path, &req, None, None, None, None);
        assert_verified_no_corner_deviations(label, &res);
        assert_no_partoff_on_profile_ops(label, &res);
    }
}

/// Issue #2332 Bucket 4: Two-setup and `sawn_slice` parts with modeled R0.40/R0.50 concave fillets
/// adjacent to Setup-1/Setup-2 split boundaries must not fail with `turning_geometry_unresolved`.
#[test]
fn issue_2332_bucket4_two_setup_and_sawn_slice_concave_fillets() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let k = std::f64::consts::FRAC_1_SQRT_2;

    // (a) Two-setup stepped plug/flange: front Ø26 spigot (-12..0) with R0.40 concave fillet to
    //     Ø42 centre flange (-22..-12), and rear Ø28 spigot (-34..-22) with R0.50 back-facing
    //     concave fillet at the Setup-2 split shoulder (Z=-22).
    let r_f = 0.40;
    let r_b = 0.50;
    let two_setup_segs = vec![
        Seg::Line((0.0, 0.0), (0.0, 13.0)),
        Seg::Line((0.0, 13.0), (-12.0 + r_f, 13.0)),
        Seg::Arc(
            (-12.0 + r_f, 13.0),
            (-12.0 + r_f * (1.0 - k), 13.0 + r_f * (1.0 - k)),
            (-12.0, 13.0 + r_f),
        ),
        Seg::Line((-12.0, 13.0 + r_f), (-12.0, 21.0)),
        Seg::Line((-12.0, 21.0), (-22.0, 21.0)),
        Seg::Line((-22.0, 21.0), (-22.0, 14.0 + r_b)),
        Seg::Arc(
            (-22.0, 14.0 + r_b),
            (-22.0 - r_b * (1.0 - k), 14.0 + r_b * (1.0 - k)),
            (-22.0 - r_b, 14.0),
        ),
        Seg::Line((-22.0 - r_b, 14.0), (-34.0, 14.0)),
        Seg::Line((-34.0, 14.0), (-34.0, 0.0)),
        Seg::Line((-34.0, 0.0), (0.0, 0.0)),
    ];
    let (_dir1, step1) = write_revolved_profile("issue_2332_b4_two_setup_od", &two_setup_segs);
    let req1 = lathe_request("stainless", "304", "M");
    let res1 = run_v1_job(&step1, &req1, None, None, None, None);
    assert_verified_no_corner_deviations("issue_2332_b4_two_setup_od", &res1);

    // (b) Short `sawn_slice` stepped cover plug (6.0 mm long) with modeled R0.40 OD concave fillet.
    let short_segs = od_shoulder_fillet_segs(12.0, 18.0, -3.0, -6.0, 0.40);
    let (_dir2, step2) = write_revolved_profile("issue_2332_b4_sawn_slice_plug", &short_segs);
    let req2 = lathe_request("stainless", "304", "M");
    let res2 = run_v1_job(&step2, &req2, None, None, None, None);
    assert_verified_no_corner_deviations("issue_2332_b4_sawn_slice_plug", &res2);

    // (c) Two-setup stepped through-bore with R0.45 concave fillet on the back counterbore.
    let r_id = 0.45;
    let bore_split_segs = vec![
        Seg::Line((0.0, 7.0), (0.0, 20.0)),
        Seg::Line((0.0, 20.0), (-26.0, 20.0)),
        Seg::Line((-26.0, 20.0), (-26.0, 12.0)),
        Seg::Line((-26.0, 12.0), (-15.0 - r_id, 12.0)),
        Seg::Arc(
            (-15.0 - r_id, 12.0),
            (-15.0 - r_id * (1.0 - k), 12.0 - r_id * (1.0 - k)),
            (-15.0, 12.0 - r_id),
        ),
        Seg::Line((-15.0, 12.0 - r_id), (-15.0, 7.0)),
        Seg::Line((-15.0, 7.0), (0.0, 7.0)),
    ];
    let (_dir3, step3) = write_revolved_profile("issue_2332_b4_back_bore_fillet", &bore_split_segs);
    let req3 = lathe_request("stainless", "304", "M");
    let res3 = run_v1_job(&step3, &req3, None, None, None, None);
    assert_verified_no_corner_deviations("issue_2332_b4_back_bore_fillet", &res3);

    // (d) Short `sawn_slice` stepped plug with BOTH a front-facing R0.40 OD fillet AND a
    //     back-facing R0.50 OD fillet (adjacent to the `outside_zone` + `sawn_slice` split).
    let r_s1 = 0.40;
    let r_s2 = 0.50;
    let sawn_double_segs = vec![
        Seg::Line((0.0, 0.0), (0.0, 14.0)),
        Seg::Line((0.0, 14.0), (-2.0 + r_s1, 14.0)),
        Seg::Arc(
            (-2.0 + r_s1, 14.0),
            (-2.0 + r_s1 * (1.0 - k), 14.0 + r_s1 * (1.0 - k)),
            (-2.0, 14.0 + r_s1),
        ),
        Seg::Line((-2.0, 14.0 + r_s1), (-2.0, 22.0)),
        Seg::Line((-2.0, 22.0), (-6.0, 22.0)),
        Seg::Line((-6.0, 22.0), (-6.0, 15.0 + r_s2)),
        Seg::Arc(
            (-6.0, 15.0 + r_s2),
            (-6.0 - r_s2 * (1.0 - k), 15.0 + r_s2 * (1.0 - k)),
            (-6.0 - r_s2, 15.0),
        ),
        Seg::Line((-6.0 - r_s2, 15.0), (-8.5, 15.0)),
        Seg::Line((-8.5, 15.0), (-8.5, 0.0)),
        Seg::Line((-8.5, 0.0), (0.0, 0.0)),
    ];
    let (_dir4, step4) = write_revolved_profile("issue_2332_b4_sawn_double_fillet", &sawn_double_segs);
    let req4 = without_partoff(lathe_request("stainless", "304", "M"));
    let res4 = run_v1_job(&step4, &req4, None, None, None, None);
    assert_verified_no_corner_deviations("issue_2332_b4_sawn_double_fillet", &res4);
}

/// Issue #2332 negative control: In strict mode (`sharp_internal_corners_required: true`), an
/// unmachinably small R0.10 mm concave fillet (< smallest available R0.20 insert) MUST fail closed
/// with `profile_corner_tool_unavailable`.
#[test]
fn issue_2332_strict_negative_control_rejects_sub_insert_concave_fillet() {
    d2cnc_lathe_cam::init_runtime_hooks();
    let segs = od_shoulder_fillet_segs(11.0, 19.0, -14.0, -28.0, 0.10);
    let (_dir, step_path) = write_revolved_profile("issue_2332_strict_r010", &segs);
    let mut req = lathe_request("stainless", "304", "M");
    req.get_mut("options")
        .and_then(Value::as_object_mut)
        .unwrap()
        .insert("sharp_internal_corners_required".to_string(), Value::Bool(true));
    let res = run_v1_job(&step_path, &req, None, None, None, None);
    let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
    assert_ne!(
        verdict, "verified",
        "strict mode must refuse R0.10 concave fillet (< R0.20 smallest insert)"
    );
    let blockers = res
        .get("blockers")
        .and_then(Value::as_array)
        .expect("blockers");
    assert!(
        blockers
            .iter()
            .any(|b| b.get("code").and_then(Value::as_str) == Some("profile_corner_tool_unavailable")),
        "expected profile_corner_tool_unavailable blocker, got {blockers:?}"
    );
}
