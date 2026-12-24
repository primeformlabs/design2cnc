//! Regressions for PT-015181 (*Headmass with Foam*):
//! - Off-axis modeled M4x0.7 screw threads: claim adjacent helical B-spline faces and radial
//!   termination caps in `thread_termination_faces` and `modeled_threads::qualify` so the
//!   turn-mill lathe route does not fail with `nonturned_face_unclaimed`.
//! - Negative control: an unrelated distant B-spline face is NOT claimed as part of the thread.

use std::collections::BTreeSet;
use std::path::PathBuf;

use d2cnc_classifier::models::{EdgeFeature, FaceFeature, StepGeometry};
use d2cnc_lathe_cam::modeled_features::thread_termination_faces;
use d2cnc_lathe_cam::modeled_threads::qualify;
use serde_json::{Map as JsonMap, Value};

fn make_face(
    index: i64,
    surface_type: &str,
    center: (f64, f64, f64),
    area: f64,
    normal: Option<(f64, f64, f64)>,
    axis_origin: Option<(f64, f64, f64)>,
    axis_direction: Option<(f64, f64, f64)>,
    radius: Option<f64>,
) -> FaceFeature {
    FaceFeature {
        index,
        surface_type: surface_type.to_string(),
        area,
        center,
        orientation: 0,
        normal,
        oriented_normal: normal,
        axis_origin,
        axis_direction,
        radius,
        angular_span: None,
        body_id: 0,
        concave: if surface_type == "cylinder" {
            Some(true)
        } else {
            None
        },
        extrusion_direction: None,
    }
}

fn make_edge(
    index: i64,
    curve_type: &str,
    length: f64,
    face_ids: Vec<i64>,
    vertex_ids: Vec<i64>,
) -> EdgeFeature {
    EdgeFeature {
        index,
        curve_type: curve_type.to_string(),
        length,
        center: (0.0, 0.0, 0.0),
        orientation: 0,
        vertex_ids,
        face_ids,
        radius: None,
        body_ids: vec![0],
        curve_origin: None,
        curve_x_direction: None,
        curve_y_direction: None,
        parameter_range: None,
        minor_radius: None,
        convexity: None,
        dihedral_deg: None,
    }
}

#[test]
fn pt015181_qualify_and_termination_claim_4th_helical_bspline_and_cap() {
    d2cnc_lathe_cam::init_runtime_hooks();

    // Off-axis M4x0.7 modeled internal thread centered at (-19, 0, -3.9) along +Z:
    // - face 5: coaxial Ø3.3 mm hole cylinder
    // - face 18: perpendicular disc end face (normal +Z)
    // - faces 33, 34, 35: helical B-spline faces detected directly by >=0.75-turn helical edges
    // - face 32: tiny radial start/end closure plane (0.379 x 0.525 mm, area 0.20 mm²)
    // - face 31: 4th helical B-spline face adjacent to 32 & 5 inside the M4 hole envelope
    // - face 99: unrelated freeform B-spline far away (negative control)
    let mut geom = StepGeometry::new(PathBuf::from("pt015181.step"), "pt015181.step".to_string());
    geom.face_features = vec![
        make_face(
            5,
            "cylinder",
            (-19.0, 0.0, -4.1),
            12.0,
            None,
            Some((-19.0, 0.0, -3.9)),
            Some((0.0, 0.0, 1.0)),
            Some(1.65),
        ),
        make_face(
            18,
            "plane",
            (0.0, 0.0, -3.9),
            500.0,
            Some((0.0, 0.0, 1.0)),
            None,
            None,
            None,
        ),
        make_face(31, "bspline", (-17.2, 0.0, -4.1), 4.0, None, None, None, None),
        make_face(
            32,
            "plane",
            (-17.15, 0.0, -4.16),
            0.20,
            Some((0.0, 1.0, 0.0)),
            None,
            None,
            None,
        ),
        make_face(33, "bspline", (-17.1, 0.1, -4.1), 8.0, None, None, None, None),
        make_face(34, "bspline", (-17.0, 0.0, -4.1), 6.0, None, None, None, None),
        make_face(35, "bspline", (-17.1, -0.1, -4.1), 10.2, None, None, None, None),
        make_face(99, "bspline", (10.0, 15.0, -4.1), 12.0, None, None, None, None),
    ];
    geom.face_adjacency = vec![
        (5, 31),
        (5, 32),
        (5, 33),
        (18, 31),
        (18, 32),
        (31, 32),
        (32, 33),
        (33, 34),
        (34, 35),
        (35, 99),
    ];
    geom.vertex_points.insert(1, (-17.25, 0.1, -4.4));
    geom.vertex_points.insert(2, (-17.0, -0.1, -3.9));
    geom.vertex_points.insert(3, (-17.2, 0.0, -4.42));
    geom.vertex_points.insert(4, (-17.1, 0.0, -3.9));
    geom.vertex_points.insert(5, (10.0, 15.0, -4.1));
    geom.edge_features = vec![
        make_edge(0, "bspline", 2.0, vec![31, 32], vec![1, 2]),
        make_edge(1, "line", 0.52, vec![32, 33], vec![3, 4]),
        make_edge(2, "bspline", 5.0, vec![99], vec![5]),
    ];
    geom.face_edges.insert(31, vec![0]);
    geom.face_edges.insert(32, vec![0, 1]);
    geom.face_edges.insert(99, vec![2]);

    let detected_edges: Vec<JsonMap<String, Value>> = vec![serde_json::from_value(serde_json::json!({
        "edge_id": 86,
        "face_ids": [33, 34, 35],
        "side": "internal",
        "axis_origin": [-19.0, 0.0, -3.9],
        "axis_direction": [0.0, 0.0, 1.0],
        "radius_mm": 1.85,
        "turns": 1.2,
        "measured_lead_mm": 0.7,
        "signed_lead_mm": 0.7,
        "lead_mm": 0.7,
        "handedness": "right",
        "z_min_mm": -0.525,
        "z_max_mm": 0.0,
        "fit_residual_mm": 0.001,
    }))
    .unwrap()];

    // 1. `thread_termination_faces` must now recognize radial cap 32 once adjacent bspline 31 is owned.
    let caps = thread_termination_faces(&geom, &detected_edges);
    assert_eq!(caps, vec![32], "radial closure cap 32 must be claimed once bspline 31 is included");

    // 2. `modeled_threads::qualify` must claim all 5 thread faces [31, 32, 33, 34, 35] in
    //    `source_face_ids` (and emit `modeled_thread_off_axis` limit for turn-mill handoff),
    //    while excluding unrelated B-spline face 99.
    let q = qualify(&geom, &detected_edges, false, false).expect("qualify");
    let regions = q
        .get("threads")
        .and_then(|t| t.get("regions"))
        .and_then(Value::as_array)
        .expect("regions");
    assert_eq!(regions.len(), 1);
    let src_fids: BTreeSet<i64> = regions[0]
        .get("source_face_ids")
        .and_then(Value::as_array)
        .expect("source_face_ids")
        .iter()
        .filter_map(Value::as_i64)
        .collect();
    assert_eq!(
        src_fids,
        BTreeSet::from([31, 32, 33, 34, 35]),
        "all 5 modeled-thread faces (including 4th bspline 31 and cap 32) must be claimed; unrelated 99 must stay excluded"
    );
    let term_fids: Vec<i64> = regions[0]
        .get("thread_termination_face_ids")
        .and_then(Value::as_array)
        .expect("thread_termination_face_ids")
        .iter()
        .filter_map(Value::as_i64)
        .collect();
    assert_eq!(term_fids, vec![32]);
}

#[test]
fn pt015201_thin_flanged_disc_grows_sawn_slice_back_stock_and_turns_cleanly() {
    use d2cnc_lathe_cam::v1_engine::part_07::{_step_bytes, run_v1_job};
    use d2cnc_lathe_cam::v1_engine::temp_dir_guard;
    use sc_occ::BRepBuilderAPI::{
        BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
    };
    use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
    use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};

    // Exact turned envelope of PT-015201 (Headmass with Foam, 7.4 mm thick Aluminum 6061 disc):
    // - Z = 0.0..-2.9: Ø46.4 mm central bore (R = 23.2)
    // - Z = 0.0..-2.2: Ø53.0 mm front OD (R = 26.5)
    // - Z = -2.2..-4.9: 2.7 mm wide x 1.4 mm deep external OD groove down to Ø50.2 mm (R = 25.1)
    // - Z = -4.9..-6.1: Ø53.0 mm neck OD (R = 26.5)
    // - Z = -6.1..-7.4: 1.3 mm thick Ø59.2 mm back outer rim flange (R = 29.6)
    let pts: &[(f64, f64)] = &[
        (-7.4, 0.0),
        (-7.4, 29.6),
        (-6.1, 29.6),
        (-6.1, 26.5),
        (-4.9, 26.5),
        (-4.9, 25.1),
        (-2.2, 25.1),
        (-2.2, 26.5),
        (0.0, 26.5),
        (0.0, 23.2),
        (-2.9, 23.2),
        (-2.9, 0.0),
    ];
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let edge = BRepBuilderAPI_MakeEdge::from_pnts(
            &gp_Pnt::new(a.1, 0.0, a.0),
            &gp_Pnt::new(b.1, 0.0, b.0),
        )
        .expect("edge")
        .Edge()
        .expect("edge shape");
        wire_mk.Add(&edge).expect("add edge");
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
    let shape = BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, true)
        .expect("revol")
        .Shape()
        .expect("shape");
    let dir = temp_dir_guard("pt015201_flanged_disc").expect("temp dir");
    let step_path = dir.path().join("pt015201_flanged_disc.step");
    std::fs::write(&step_path, _step_bytes(&shape).expect("step bytes")).expect("write step");

    let req: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
        "client_ref": { "purpose": "quote" },
        "routing": { "family": "turning" },
        "material": { "class": "aluminum", "grade": "6061", "iso_group": "N", "hardness_hb": 95.0 },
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
            "available_diameters_mm": [20.0, 30.0, 40.0, 50.0, 65.0, 80.0]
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
    .unwrap();

    let res = run_v1_job(
        step_path.to_string_lossy().as_ref(),
        &req,
        None,
        None,
        None,
        None,
    );
    let blockers = res
        .get("blockers")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert_eq!(
        res.get("verdict").and_then(Value::as_str),
        Some("verified"),
        "PT-015201 thin flanged disc must verify cleanly without back-shoulder blocker; verdict={:?}, blockers={blockers:?}",
        res.get("verdict")
    );
    assert!(blockers.is_empty(), "expected zero blockers, got: {blockers:?}");
    let side2 = res
        .get("stock")
        .and_then(|s| s.get("face_allowance_side_2_mm"))
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    assert!(
        side2 >= 5.0,
        "sawn slice must grow face_allowance_side_2_mm past Setup-1 jaw grip so Setup 1 turns the Ø59.2->Ø53.0 flange shoulder from the front; got side_2={side2}"
    );
}
