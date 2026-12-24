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
