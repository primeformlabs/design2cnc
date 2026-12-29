use d2cnc_milling_cam::face_check::face_check;
use d2cnc_milling_cam::milling_surface_extraction::CqShape;
use d2cnc_milling_cam::milling_surface_finish::{
    face_plan, finish_operations, is_horizontal_wall_to_floor_torus_fillet, plan_faces,
    sinker_edm_handoff_features_from_ops, surface_facts, FaceFacts, RadiusRow, Samples, SetupFacts,
};
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_occ::GProp::GProp_GProps;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer};
use sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
use sc_py::{IndexMap, Value};
use serde_json::json;
use std::collections::HashSet;

#[test]
fn horizontal_wall_to_floor_torus_fillets_excluded_from_3d_surfacing_and_sinker_edm() {
    // 1. PT-012506 F104: internal bore R0.2 horizontal wall-to-floor quarter-torus
    //    (R_maj 49.8, R_min 0.2, z=33.8..34.0, inward + -Z normals).
    let mut f104_pts = Vec::new();
    let mut f104_norms = Vec::new();
    for &theta_deg in &[0.0_f64, 90.0, 180.0, 270.0] {
        let th = theta_deg.to_radians();
        for &phi_deg in &[15.0_f64, 45.0, 75.0] {
            let ph = phi_deg.to_radians();
            let r = 49.8 + 0.2 * ph.cos();
            let z = 33.8 + 0.2 * ph.sin();
            f104_pts.push([r * th.cos(), r * th.sin(), z]);
            f104_norms.push([-ph.cos() * th.cos(), -ph.cos() * th.sin(), -ph.sin()]);
        }
    }
    let n_f104 = f104_pts.len();
    let f104_samples = Samples {
        points: f104_pts,
        normals: f104_norms,
        concave: vec![1.0 / 0.2; n_f104],
        edge: vec![0.1; n_f104],
        min_abs_curvature: vec![Some(1.0 / 50.0); n_f104],
    };
    assert!(
        is_horizontal_wall_to_floor_torus_fillet(
            [0.0, 0.0, 33.8],
            [0.0, 0.0, 1.0],
            49.8,
            0.2,
            &f104_samples,
            Some([-50.0, -50.0, 33.8, 50.0, 50.0, 34.0]),
        ),
        "PT-012506 F104 internal bore R0.2 quarter-torus must be recognized as wall-to-floor fillet"
    );

    // 2. PT-012506 F2: external shoulder R0.2 horizontal wall-to-floor quarter-torus
    //    (R_maj 77.65, R_min 0.2, outward + +Z normals).
    let mut f2_pts = Vec::new();
    let mut f2_norms = Vec::new();
    for &theta_deg in &[0.0_f64, 120.0, 240.0] {
        let th = theta_deg.to_radians();
        for &phi_deg in &[15.0_f64, 45.0, 75.0] {
            let ph = phi_deg.to_radians();
            let r = 77.65 - 0.2 * ph.cos();
            let z = 32.0 - 0.2 * ph.sin();
            f2_pts.push([r * th.cos(), r * th.sin(), z]);
            f2_norms.push([ph.cos() * th.cos(), ph.cos() * th.sin(), ph.sin()]);
        }
    }
    let n_f2 = f2_pts.len();
    let f2_samples = Samples {
        points: f2_pts,
        normals: f2_norms,
        concave: vec![1.0 / 0.2; n_f2],
        edge: vec![0.1; n_f2],
        min_abs_curvature: vec![Some(1.0 / 77.65); n_f2],
    };
    assert!(
        is_horizontal_wall_to_floor_torus_fillet(
            [0.0, 0.0, 32.0],
            [0.0, 0.0, 1.0],
            77.65,
            0.2,
            &f2_samples,
            Some([-77.65, -77.65, 31.8, 77.65, 77.65, 32.0]),
        ),
        "PT-012506 F2 external shoulder R0.2 quarter-torus must be recognized as wall-to-floor fillet"
    );

    // 3. PT-009014 elastomer mould: 180° semicircular annular O-ring trough
    //    (R_maj 9.23, R_min 1.74, normals point BOTH radially inward and outward).
    let mut mould_pts = Vec::new();
    let mut mould_norms = Vec::new();
    for &theta_deg in &[0.0_f64, 90.0, 180.0, 270.0] {
        let th = theta_deg.to_radians();
        for &phi_deg in &[20.0_f64, 90.0, 160.0] {
            let ph = phi_deg.to_radians();
            let r = 9.23 + 1.74 * ph.cos();
            let z = -7.38 - 1.74 * ph.sin();
            mould_pts.push([r * th.cos(), r * th.sin(), z]);
            mould_norms.push([-ph.cos() * th.cos(), -ph.cos() * th.sin(), ph.sin()]);
        }
    }
    let n_m = mould_pts.len();
    let mould_samples = Samples {
        points: mould_pts,
        normals: mould_norms,
        concave: vec![1.0 / 1.74; n_m],
        edge: vec![0.5; n_m],
        min_abs_curvature: vec![Some(1.0 / 9.23); n_m],
    };
    assert!(
        !is_horizontal_wall_to_floor_torus_fillet(
            [0.0, 0.0, -7.38],
            [0.0, 0.0, 1.0],
            9.23,
            1.74,
            &mould_samples,
            None,
        ),
        "PT-009014 180-deg annular mould trough must NOT be excluded as a wall-to-floor fillet"
    );

    // 4. `finish_operations` + `sinker_edm_handoff_features_from_ops` skip wall-to-floor fillets
    //    while keeping genuine deep mould cavities eligible for Sinker EDM.
    let mut plans: IndexMap<String, Value> = IndexMap::new();
    plans.insert("F104".into(), json!({"limit": ["concave", 0.2, 1.0]}));
    plans.insert("F14".into(), json!({"limit": ["concave", 0.5, 2.0]}));
    let mut facts: IndexMap<String, FaceFacts> = IndexMap::new();
    facts.insert(
        "F104".into(),
        FaceFacts {
            area_mm2: 98.0,
            concave_radius_mm: Some(0.2),
            concave: true,
            turned: false,
            wall_to_floor_fillet: true,
            extruded_wall: None,
            surface: json!({"kind": "torus", "major_radius_mm": 49.8, "minor_radius_mm": 0.2, "wall_to_floor_fillet": true}),
            triangles: vec![],
            setups: IndexMap::new(),
        },
    );
    facts.insert(
        "F14".into(),
        FaceFacts {
            area_mm2: 160.0,
            concave_radius_mm: Some(0.5),
            concave: true,
            turned: false,
            wall_to_floor_fillet: false,
            extruded_wall: None,
            surface: json!({"kind": "torus", "major_radius_mm": 9.23, "minor_radius_mm": 1.74}),
            triangles: vec![[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 9.1]]],
            setups: IndexMap::new(),
        },
    );
    let ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations");
    assert_eq!(ops.len(), 1, "only genuine mould cavity F14 should emit op81: {ops:?}");
    assert_eq!(ops[0]["feature_ids"], json!(["F14"]));
    let handoff = sinker_edm_handoff_features_from_ops(&ops, Some("aluminum"), Some("6061"));
    assert_eq!(handoff.len(), 1);
    assert_eq!(handoff[0]["face_ids"], json!([13]), "only F14 (0-idx 13), never F104 (103)");
}

#[test]
fn solidcore_3d_open_bore_r02_torus_fillet_skips_ball_surfacing_and_passes_face_check() {
    // Build a real 3D Ø180 x 43 mm stepped housing with open Ø100 blind bore (37 mm deep) and
    // an R0.2 horizontal wall-to-floor torus fillet (`F104`-style) via SolidCore revolve.
    let p0 = gp_Pnt::new(90.0, 0.0, 0.0);
    let p1 = gp_Pnt::new(90.0, 0.0, 43.0);
    let p2 = gp_Pnt::new(20.0, 0.0, 43.0);
    let p3 = gp_Pnt::new(20.0, 0.0, 37.0);
    let p4 = gp_Pnt::new(49.8, 0.0, 37.0);
    let p_arc_mid = gp_Pnt::new(
        49.8 + 0.2 * std::f64::consts::FRAC_1_SQRT_2,
        0.0,
        36.8 + 0.2 * std::f64::consts::FRAC_1_SQRT_2,
    );
    let p5 = gp_Pnt::new(50.0, 0.0, 36.8);
    let p6 = gp_Pnt::new(50.0, 0.0, 0.0);

    let e0 = BRepBuilderAPI_MakeEdge::from_pnts(&p0, &p6).unwrap().Edge().unwrap();
    let e1 = BRepBuilderAPI_MakeEdge::from_pnts(&p6, &p5).unwrap().Edge().unwrap();
    let arc_curve = GC_MakeArcOfCircle::from_3pnts(&p5, &p_arc_mid, &p4)
        .unwrap()
        .Value()
        .unwrap();
    let e2 = BRepBuilderAPI_MakeEdge::from_curve(&arc_curve).unwrap().Edge().unwrap();
    let e3 = BRepBuilderAPI_MakeEdge::from_pnts(&p4, &p3).unwrap().Edge().unwrap();
    let e4 = BRepBuilderAPI_MakeEdge::from_pnts(&p3, &p2).unwrap().Edge().unwrap();
    let e5 = BRepBuilderAPI_MakeEdge::from_pnts(&p2, &p1).unwrap().Edge().unwrap();
    let e6 = BRepBuilderAPI_MakeEdge::from_pnts(&p1, &p0).unwrap().Edge().unwrap();

    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for edge in [&e0, &e1, &e2, &e3, &e4, &e5, &e6] {
        wire_mk.Add(edge).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let profile_face = BRepBuilderAPI_MakeFace::from_wire(&wire, true).unwrap().Face().unwrap();
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let housing_occ = BRepPrimAPI_MakeRevol::new(&profile_face, &axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    let mut writer = STEPControl_Writer::new();
    writer.Transfer(&housing_occ, STEPControl_AsIs).unwrap();
    let step_bytes = writer.write_to_bytes("pt012506_housing.step").unwrap();
    let mut reader = STEPControl_Reader::new();
    reader.ReadBytes(&step_bytes).unwrap();
    reader.TransferRoots().unwrap();
    let imported = reader.OneShape().unwrap();
    let cq_shape = CqShape {
        wrapped: Some(imported),
        ..Default::default()
    };
    cq_shape.mesh(0.05, 0.2).expect("mesh housing");

    // Find the torus face in the 3D B-Rep and construct its candidate descriptor matching `part["faces"]`.
    let cq_faces = cq_shape.faces().expect("cq faces");
    let mut torus_face_entry: Option<Value> = None;
    for (idx, face) in cq_faces.iter().enumerate() {
        if face.geom_type().ok().as_deref() == Some("TORUS") {
            let (nodes, _) = face.triangulation().unwrap().unwrap_or_default();
            assert!(!nodes.is_empty());
            let mut props = GProp_GProps::new();
            brepgprop::SurfaceProperties(face.wrapped.as_ref().unwrap(), &mut props).unwrap();
            let area = props.Mass();
            let mut x_min = f64::INFINITY;
            let mut y_min = f64::INFINITY;
            let mut z_min = f64::INFINITY;
            let mut x_max = f64::NEG_INFINITY;
            let mut y_max = f64::NEG_INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            for p in &nodes {
                x_min = x_min.min(p[0]);
                y_min = y_min.min(p[1]);
                z_min = z_min.min(p[2]);
                x_max = x_max.max(p[0]);
                y_max = y_max.max(p[1]);
                z_max = z_max.max(p[2]);
            }
            torus_face_entry = Some(json!({
                "id": format!("F{}", idx + 1),
                "type": "freeform",
                "area": area,
                "center": {"x": 0.0, "y": 0.0, "z": 36.9},
                "bbox": {
                    "x_min": x_min, "x_max": x_max,
                    "y_min": y_min, "y_max": y_max,
                    "z_min": z_min, "z_max": z_max,
                }
            }));
            break;
        }
    }
    let torus_face = torus_face_entry.expect("revolved housing must contain R0.2 torus face");
    let torus_id = torus_face["id"].as_str().unwrap().to_string();

    let sf = surface_facts(
        &cq_shape,
        std::slice::from_ref(&torus_face),
        &[(0.5, 2.0), (1.0, 3.0)],
        None,
        Some("pt012506_test_shape"),
        None,
    )
    .expect("surface_facts");
    let fact = sf.faces.get(&torus_id).expect("torus face facts");
    assert!(fact.concave, "bore bottom torus must be concave");
    assert!(
        fact.concave_radius_mm.is_some_and(|r| (r - 0.2).abs() < 0.02),
        "bore bottom torus concave radius must be ~0.2 mm, got {:?}",
        fact.concave_radius_mm
    );
    assert!(
        fact.wall_to_floor_fillet,
        "3D SolidCore R0.2 bore floor torus must be flagged wall_to_floor_fillet"
    );
    assert_eq!(fact.surface["wall_to_floor_fillet"], json!(true));

    // `plan_faces` must NOT emit a 3D ball-nose plan (nor unavailable concave_radius_below_ball_tool) for it.
    let part = json!({
        "faces": [torus_face.clone()],
        "holes": [],
        "bounding_box": {"x_min": -90.0, "x_max": 90.0, "y_min": -90.0, "y_max": 90.0, "z_min": 0.0, "z_max": 43.0},
    });
    let cutters = vec![
        json!({"id": "em-12", "category": "end_mill", "diameter_mm": 12.0, "corner_radius_mm": 0.0, "flute_mm": 45.0, "reach_mm": 45.0}),
        json!({"id": "ball-1", "category": "ball_end_mill", "diameter_mm": 1.0, "flute_mm": 4.0, "reach_mm": 4.0}),
    ];
    let (plans, facts, _) = plan_faces(
        &part,
        &|| Some((cq_shape.clone(), "pt012506_test_shape".to_string())),
        Some(&cutters),
        None,
        None,
        &json!("aluminium"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces");
    assert!(
        !plans.contains_key(&torus_id),
        "wall-to-floor R0.2 bore torus must NOT enter 3D surface plans: {plans:?}"
    );
    let ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations");
    assert!(ops.is_empty(), "expected 0 op81 surface_finish ops, got: {ops:?}");
    let handoff = sinker_edm_handoff_features_from_ops(&ops, Some("aluminum"), Some("6061"));
    assert!(handoff.is_empty(), "expected 0 sinker-surface EDM handoff features, got: {handoff:?}");

    // `face_check` with flat end mills (corner R0 <= R0.2) must mark the wall-to-floor torus `made`.
    let plan = json!({
        "operations": [],
        "stock": {"stock_form": "block"},
        "coverage": {
            "surface_kinds": {
                torus_id.clone(): fact.surface.clone()
            }
        }
    });
    let check = face_check(&part, &plan, Some(&cutters), None).expect("face_check");
    let row = check["rows"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["id"] == json!(torus_id))
        .expect("torus row in face_check");
    assert_eq!(row["status"], json!("made"), "wall-to-floor R0.2 fillet must be made by flat end mill: {row}");
    assert_eq!(row["by"], json!("milling"));
}

#[test]
fn convex_outer_edge_break_saddle_torus_is_not_wall_to_floor_fillet_pt15259() {
    // PT-015259 F64/F66/F68/F70/F79: R1 convex bottom outer edge-break wrapping around an R3
    // concave vertical corner -> saddle torus with R_maj = 4.0, R_min = 1.0, Z = [0, 1].
    // Its major curvature is concave (+1/3.0), but its minor cross-section is CONVEX (outward
    // normal points AWAY from the minor-circle center at r = 4.0, z = 1.0).
    let mut pts = Vec::new();
    let mut norms = Vec::new();
    for &theta_deg in &[15.0_f64, 45.0, 75.0] {
        let th = theta_deg.to_radians();
        for &phi_deg in &[15.0_f64, 45.0, 75.0] {
            let ph = phi_deg.to_radians();
            // Point on inner half of torus (r = 4 - 1*cos(phi), z = 1 - 1*sin(phi))
            // Outward normal points radially inward (-cos(phi)) and down (-sin(phi)):
            // vector from minor center (r=4, z=1) to p is (-cos(phi), -sin(phi)), so
            // dot(n, p - C_minor) = +1.0 > 0 (convex minor arc!).
            let r = 4.0 - 1.0 * ph.cos();
            let z = 1.0 - 1.0 * ph.sin();
            pts.push([r * th.cos(), r * th.sin(), z]);
            norms.push([-ph.cos() * th.cos(), -ph.cos() * th.sin(), -ph.sin()]);
        }
    }
    let n = pts.len();
    let samples = Samples {
        points: pts,
        normals: norms,
        concave: vec![1.0 / 3.0; n],
        edge: vec![0.3; n],
        min_abs_curvature: vec![Some(1.0 / 3.0); n],
    };
    assert!(
        !is_horizontal_wall_to_floor_torus_fillet(
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 1.0],
            4.0,
            1.0,
            &samples,
            Some([0.0, 0.0, 0.0, 4.0, 4.0, 1.0]),
        ),
        "convex R1 outer edge-break saddle torus around R3 vertical corner must NOT be classified as wall-to-floor fillet"
    );
}

#[test]
fn face_plan_short_reach_uses_min_covering_depth_not_long_leg_single_axis_pt15259() {
    // PT-015259 F48 on an 86 x 82 x 34 mm L-shaped part:
    // - >Y sees 100% of samples but requires 78.0 mm reach across the 86 mm horizontal base plate.
    // - <Z (9.64 mm), <X (12.79 mm), and >Z (27.45 mm) collectively cover 100% of samples.
    // With only a Ø1 mm ball end mill of reach 4 mm, `face_plan` must still refuse reach,
    // reporting 27.45 mm (exact minimum covering depth across cardinal setups) rather than 78.0 mm.
    let mut setups = IndexMap::new();
    setups.insert(
        ">Y".to_string(),
        SetupFacts {
            facing: vec![true, true, true, true],
            radii: vec![RadiusRow {
                radius_mm: 0.5,
                reach_mm: Some(78.0),
                stickout_mm: Some(78.04),
                blocked: 0,
                reached: vec![true, true, true, true],
            }],
        },
    );
    setups.insert(
        ">Z".to_string(),
        SetupFacts {
            facing: vec![true, true, true, false],
            radii: vec![RadiusRow {
                radius_mm: 0.5,
                reach_mm: Some(27.45),
                stickout_mm: Some(27.48),
                blocked: 0,
                reached: vec![true, true, true, false],
            }],
        },
    );
    setups.insert(
        "<X".to_string(),
        SetupFacts {
            facing: vec![true, true, false, false],
            radii: vec![RadiusRow {
                radius_mm: 0.5,
                reach_mm: Some(12.79),
                stickout_mm: Some(12.96),
                blocked: 0,
                reached: vec![true, true, false, false],
            }],
        },
    );
    setups.insert(
        "<Z".to_string(),
        SetupFacts {
            facing: vec![false, false, false, true],
            radii: vec![RadiusRow {
                radius_mm: 0.5,
                reach_mm: Some(9.64),
                stickout_mm: Some(9.64),
                blocked: 0,
                reached: vec![false, false, false, true],
            }],
        },
    );
    let facts = FaceFacts {
        area_mm2: 6.22,
        concave_radius_mm: Some(0.6867),
        concave: true,
        turned: false,
        wall_to_floor_fillet: false,
        extruded_wall: None,
        surface: json!({"kind": "bspline"}),
        triangles: vec![],
        setups,
    };
    let cutters = vec![json!({
        "id": "ball-1",
        "category": "ball_end_mill",
        "diameter_mm": 1.0,
        "flute_mm": 4.0,
        "reach_mm": 4.0,
        "overall_length_mm": 50.0,
    })];
    let plan = face_plan(&facts, &cutters, &json!("aluminum_6061"), None, None, None).expect("face_plan");
    let limit = plan["limit"].as_array().expect("reach limit");
    assert_eq!(limit[0], json!("reach"));
    let reported_depth = limit[1].as_f64().expect("depth");
    assert!(
        (reported_depth - 27.45).abs() < 0.05,
        "expected minimum covering depth ~27.45 mm, not 78.0 mm; got {reported_depth}"
    );

    // Negative check: a genuine single-axis 45 mm deep blind cavity with no other covering setup
    // must still report 45.0 mm.
    let mut blind_setups = IndexMap::new();
    blind_setups.insert(
        ">Z".to_string(),
        SetupFacts {
            facing: vec![true, true, true],
            radii: vec![RadiusRow {
                radius_mm: 0.5,
                reach_mm: Some(45.0),
                stickout_mm: Some(45.0),
                blocked: 0,
                reached: vec![true, true, true],
            }],
        },
    );
    let blind_facts = FaceFacts { setups: blind_setups, ..facts };
    let blind_plan = face_plan(&blind_facts, &cutters, &json!("aluminum_6061"), None, None, None).expect("face_plan");
    assert_eq!(blind_plan["limit"], json!(["reach", 45.0]));
}
