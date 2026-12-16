//! Regression tests for d2o#2318:
//! 1. Separating local cutter/shank flute-reach (`RadiusRow::reach_mm`) from distant holder-clearance
//!    stickout (`RadiusRow::stickout_mm`) so a distant tall boss does not reject a shallow groove's
//!    ball end mill, while genuine holder collisions (distant boss > `stickout_mm`) are STILL blocked.
//! 2. Adding 4D/6D long-neck ball end mills (`d2cnc-toolcat`) for deep millable mould troughs (~3xD)
//!    while genuine deep unmillable cavities (> 6xD) STILL hand off to Sinker EDM.
//! 3. Periodic UV seam unwrapping (`0 / 2π`) in `_Mesh::samples` so triangle centroids crossing the
//!    seam of a periodic torus trough do not jump onto the non-existent opposite half of the torus.

#![cfg(feature = "solidcore")]

use d2cnc_cad::sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use d2cnc_cad::sc_occ::BRepGProp::brepgprop;
use d2cnc_cad::sc_occ::BRepPrimAPI::BRepPrimAPI_MakeRevol;
use d2cnc_cad::sc_occ::GC::GC_MakeArcOfCircle;
use d2cnc_cad::sc_occ::GProp::GProp_GProps;
use d2cnc_cad::sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer};
use d2cnc_cad::sc_occ::gp::{gp_Ax1, gp_Dir, gp_Pnt};
use d2cnc_milling_cam::milling_catalogue::catalogue_options;
use d2cnc_milling_cam::milling_surface_extraction::CqShape;
use d2cnc_milling_cam::milling_surface_finish::{
    _choose_with_stickout, _holder_radius, _shank_radius, _Mesh, ball_cutters, cutter_reach_mm,
    cutter_stickout_mm, finish_operations, plan_faces, sinker_edm_handoff_features_from_ops,
    surface_facts_with_shanks, unwrap_periodic,
};
use serde_json::{json, Value};
use std::collections::HashSet;

fn catalogue_cutters_bt40() -> Vec<Value> {
    let raw_rows = d2cnc_toolcat::data::all_rows().expect("all_rows");
    let rows: Vec<Value> = raw_rows
        .into_iter()
        .map(|mut r| {
            let fam = r.get("family").and_then(Value::as_str).unwrap_or("").to_string();
            let sp = d2cnc_toolcat::d2o::specs(&r);
            if let Some(obj) = r.as_object_mut() {
                obj.insert("category".into(), Value::String(d2cnc_toolcat::d2o::category(&fam).into()));
                obj.insert("specs".into(), Value::Object(sp));
                obj.insert("active".into(), Value::Bool(true));
                obj.insert("version".into(), json!("test"));
            }
            r
        })
        .collect();

    let store = json!({
        "cutters": [],
        "holders": [
            {"id": "H-ER32", "name": "BT40 ER32 collet chuck", "holder_type": "ER collet chuck", "taper": "BT40", "size": "ER32", "range_min_mm": 2.0, "range_max_mm": 20.0, "gauge_length_mm": 70.0, "diameter_mm": 50.0, "quantity": 10},
            {"id": "H-ER20", "name": "BT40 ER20 collet chuck", "holder_type": "ER collet chuck", "taper": "BT40", "size": "ER20", "range_min_mm": 1.0, "range_max_mm": 13.0, "gauge_length_mm": 70.0, "diameter_mm": 34.0, "quantity": 10}
        ],
        "couplings": [
            {"id": "C-ER20-4", "category": "collet", "system": "ER20", "size_mm": 4.0, "quantity": 10},
            {"id": "C-ER20-6", "category": "collet", "system": "ER20", "size_mm": 6.0, "quantity": 10},
            {"id": "C-ER32-4", "category": "collet", "system": "ER32", "size_mm": 4.0, "quantity": 10},
            {"id": "C-ER32-6", "category": "collet", "system": "ER32", "size_mm": 6.0, "quantity": 10},
            {"id": "C-ER32-8", "category": "collet", "system": "ER32", "size_mm": 8.0, "quantity": 10},
            {"id": "C-ER32-10", "category": "collet", "system": "ER32", "size_mm": 10.0, "quantity": 10},
            {"id": "C-ER32-12", "category": "collet", "system": "ER32", "size_mm": 12.0, "quantity": 10},
            {"id": "C-ER32-16", "category": "collet", "system": "ER32", "size_mm": 16.0, "quantity": 10},
            {"id": "C-ER32-20", "category": "collet", "system": "ER32", "size_mm": 20.0, "quantity": 10}
        ],
        "studs": [
            {"id": "PS-BT40", "taper": "BT40", "standard": "MAS403-BT40-45", "quantity": 20}
        ],
        "assemblies": []
    });
    let machines = json!({
        "profiles": [{
            "machine_id": "VMC-1",
            "machine_code": "VMC-1",
            "machine_name": "VMC-1",
            "status": "ready",
            "factory_id": null,
            "signature": "vmc1",
            "values": {
                "spindle_interface": "BT40",
                "pull_stud_standard": "MAS403-BT40-45",
                "max_tool_length_mm": 280.0,
                "max_tool_diameter_mm": 80.0,
                "maximum_spindle_speed_rpm": 10000.0,
                "through_spindle_coolant": false
            }
        }]
    });
    let materials = json!({
        "grades": [
            {"engine_material_key": "aluminum_6082", "family": "aluminum", "properties": {"hardness_hrc": 10}},
            {"engine_material_key": "tool_steel_1_2316", "family": "tool_steel", "properties": {"hardness_hrc": 34}}
        ]
    });
    catalogue_options(&rows, &store, &machines, &materials).expect("catalogue_options")
}

/// Round-trip a SolidCore shape through STEP bytes so face triangulation and UV parameterization
/// match real imported STEP files.
fn roundtrip_step(shape: &d2cnc_cad::sc_occ::TopoDS::TopoDS_Shape, label: &str) -> CqShape {
    let mut writer = STEPControl_Writer::new();
    writer.Transfer(shape, STEPControl_AsIs).unwrap();
    let step_bytes = writer.write_to_bytes(label).unwrap();
    let mut reader = STEPControl_Reader::new();
    reader.ReadBytes(&step_bytes).unwrap();
    reader.TransferRoots().unwrap();
    let imported = reader.OneShape().unwrap();
    let cq = CqShape {
        wrapped: Some(imported),
        ..Default::default()
    };
    cq.mesh(0.05, 0.25).expect("mesh");
    cq
}

fn candidate_faces_of_kinds(cq: &CqShape, wanted: &[&str]) -> Vec<Value> {
    let mut out = Vec::new();
    for (idx, face) in cq.faces().unwrap().iter().enumerate() {
        let gtype = face.geom_type().unwrap_or_default();
        if !wanted.contains(&gtype.as_str()) {
            continue;
        }
        let (nodes, _) = face.triangulation().unwrap().unwrap_or_default();
        if nodes.is_empty() {
            continue;
        }
        let mut props = GProp_GProps::new();
        brepgprop::SurfaceProperties(face.wrapped.as_ref().unwrap(), &mut props).unwrap();
        let (mut x0, mut y0, mut z0) = (f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let (mut x1, mut y1, mut z1) = (f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &nodes {
            x0 = x0.min(p[0]);
            y0 = y0.min(p[1]);
            z0 = z0.min(p[2]);
            x1 = x1.max(p[0]);
            y1 = y1.max(p[1]);
            z1 = z1.max(p[2]);
        }
        let kind = match gtype.as_str() {
            "CONE" => "cone",
            "TORUS" => "freeform",
            _ => "freeform",
        };
        out.push(json!({
            "id": format!("F{}", idx + 1),
            "type": kind,
            "area": props.Mass(),
            "center": {"x": 0.5 * (x0 + x1), "y": 0.5 * (y0 + y1), "z": 0.5 * (z0 + z1)},
            "bbox": {
                "x_min": x0, "x_max": x1,
                "y_min": y0, "y_max": y1,
                "z_min": z0, "z_max": z1,
            }
        }));
    }
    out
}

/// Build an anonymized circular mould plate (OD 140 mm, base z=-16..0) with:
/// - a shallow 1.54 mm deep x 4.04 mm wide annular flash groove (R=36.96..41.00, 1° drafted outer cone wall), AND
/// - a distant central male boss (R=22 mm, > 15 mm from the groove) rising `boss_height_mm` above z=0.
fn build_plate_with_flash_groove_and_boss(boss_height_mm: f64, label: &str) -> CqShape {
    let draft_dx = 1.54 * 1.0_f64.to_radians().tan();
    let pts = [
        gp_Pnt::new(0.001, 0.0, -16.0),
        gp_Pnt::new(70.0, 0.0, -16.0),
        gp_Pnt::new(70.0, 0.0, 0.0),
        gp_Pnt::new(41.0 + draft_dx, 0.0, 0.0),
        gp_Pnt::new(41.0, 0.0, -1.54),
        gp_Pnt::new(36.96, 0.0, -1.54),
        gp_Pnt::new(36.96, 0.0, 0.0),
        gp_Pnt::new(22.0, 0.0, 0.0),
        gp_Pnt::new(22.0, 0.0, boss_height_mm),
        gp_Pnt::new(0.001, 0.0, boss_height_mm),
    ];
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for i in 0..pts.len() {
        let a = &pts[i];
        let b = &pts[(i + 1) % pts.len()];
        let edge = BRepBuilderAPI_MakeEdge::from_pnts(a, b).unwrap().Edge().unwrap();
        wire_mk.Add(&edge).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire, true).unwrap().Face().unwrap();
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let solid = BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    roundtrip_step(&solid, label)
}

/// Build an anonymized circular mould plate (OD 80 mm) with an annular 180° semicircular O-ring
/// trough (major R=10.0 mm, minor R=1.75 mm -> width 3.50 mm) sunk `trough_depth_mm` below the
/// top plane z=0, with 1° drafted straight walls above the semicircular bottom.
fn build_plate_with_annular_oring_trough(trough_depth_mm: f64, label: &str) -> CqShape {
    let r_maj = 10.0_f64;
    let r_min = 1.75_f64;
    let z_arc_center = -(trough_depth_mm - r_min);
    assert!(z_arc_center < -1.0, "trough must be deeper than r_min + 1mm");
    let wall_h = -z_arc_center;
    let draft = wall_h * 1.0_f64.to_radians().tan();

    let p_bot_in = gp_Pnt::new(0.001, 0.0, -(trough_depth_mm + 10.0));
    let p_bot_out = gp_Pnt::new(40.0, 0.0, -(trough_depth_mm + 10.0));
    let p_top_out = gp_Pnt::new(40.0, 0.0, 0.0);
    let p_rim_out = gp_Pnt::new(r_maj + r_min + draft, 0.0, 0.0);
    let p_arc_out = gp_Pnt::new(r_maj + r_min, 0.0, z_arc_center);
    let p_arc_bot = gp_Pnt::new(r_maj, 0.0, -trough_depth_mm);
    let p_arc_in = gp_Pnt::new(r_maj - r_min, 0.0, z_arc_center);
    let p_rim_in = gp_Pnt::new(r_maj - r_min - draft, 0.0, 0.0);
    let p_top_in = gp_Pnt::new(0.001, 0.0, 0.0);

    let arc = GC_MakeArcOfCircle::from_3pnts(&p_arc_out, &p_arc_bot, &p_arc_in)
        .unwrap()
        .Value()
        .unwrap();

    let edges = [
        BRepBuilderAPI_MakeEdge::from_pnts(&p_bot_in, &p_bot_out).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_bot_out, &p_top_out).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_top_out, &p_rim_out).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_rim_out, &p_arc_out).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_curve(&arc).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_arc_in, &p_rim_in).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_rim_in, &p_top_in).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_top_in, &p_bot_in).unwrap().Edge().unwrap(),
    ];

    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for e in &edges {
        wire_mk.Add(e).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire, true).unwrap().Face().unwrap();
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let solid = BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    roundtrip_step(&solid, label)
}

#[test]
fn shallow_groove_with_distant_boss_uses_stickout_for_holder_and_blocks_real_holder_collision() {
    // 1. Distant boss 9.0 mm above groove rim (10.54 mm above floor) clears a standard Ø3 ball mill's
    //    22 mm stickout even though its flute reach is only 6.0 mm (local groove is only 1.54 mm deep!).
    let cq_clear = build_plate_with_flash_groove_and_boss(9.0, "synth_flash_groove_clear.step");
    let cone_faces = candidate_faces_of_kinds(&cq_clear, &["CONE"]);
    assert_eq!(cone_faces.len(), 1, "expected 1 drafted outer groove cone face");

    let stub_ball_3 = json!({
        "id": "ball_end_mill:2f-3",
        "category": "ball_end_mill",
        "diameter_mm": 3.0,
        "flutes": 2,
        "flute_mm": 4.5,
        "reach_mm": 6.0,
        "stickout_mm": 22.0,
        "shank_diameter_mm": 4.0,
        "holder_diameter_mm": 50.0,
        "source": "owned"
    });
    let cutters = vec![stub_ball_3.clone()];
    let holders = vec![(1.5, _holder_radius(&cutters, 1.5))];
    let shanks = vec![(1.5, _shank_radius(&cutters, 1.5))];
    let sf = surface_facts_with_shanks(
        &cq_clear,
        &cone_faces,
        &holders,
        Some(&shanks),
        None,
        Some("synth_flash_groove_clear"),
        None,
    )
    .expect("surface_facts_with_shanks");
    let fid = cone_faces[0]["id"].as_str().unwrap();
    let row = &sf.faces[fid].setups[">Z"].radii[0];
    let local_reach = row.reach_mm.expect("local reach");
    let holder_stickout = row.stickout_mm.expect("holder stickout");
    assert!(
        local_reach < 6.0,
        "local groove reach ({local_reach:.3} mm) must reflect the 1.54 mm groove, not the distant boss"
    );
    assert!(
        holder_stickout > 10.5,
        "holder stickout ({holder_stickout:.3} mm) must still see the distant 9 mm boss within ER32 holder footprint"
    );

    let part_clear = json!({
        "faces": cone_faces,
        "holes": [],
        "bounding_box": {"x_min": -70.0, "x_max": 70.0, "y_min": -70.0, "y_max": 70.0, "z_min": -16.0, "z_max": 9.0}
    });
    let (plans, facts, _) = plan_faces(
        &part_clear,
        &|| Some((cq_clear.clone(), "synth_flash_groove_clear".into())),
        Some(&cutters),
        None,
        None,
        &json!("aluminum_6082"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces");
    let ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations");
    assert_eq!(ops.len(), 1);
    assert_eq!(ops[0]["status"], json!("ready"), "shallow groove + clear distant boss must mill cleanly: {ops:?}");
    assert!(
        sinker_edm_handoff_features_from_ops(&ops, Some("aluminum"), Some("Aluminum 6082")).is_empty(),
        "must produce ZERO Sinker EDM handoff"
    );

    // 2. NEGATIVE SAFETY CHECK: Distant boss 28 mm tall (> 22 mm stickout of `stub_ball_3`) MUST
    //    STILL FAIL holder clearance so a holder collision is NEVER allowed!
    let cq_tall = build_plate_with_flash_groove_and_boss(28.0, "synth_flash_groove_tall_boss.step");
    let tall_cones = candidate_faces_of_kinds(&cq_tall, &["CONE"]);
    assert_eq!(tall_cones.len(), 1);
    let part_tall = json!({
        "faces": tall_cones,
        "holes": [],
        "bounding_box": {"x_min": -70.0, "x_max": 70.0, "y_min": -70.0, "y_max": 70.0, "z_min": -16.0, "z_max": 28.0}
    });
    let (tall_plans, tall_facts, _) = plan_faces(
        &part_tall,
        &|| Some((cq_tall.clone(), "synth_flash_groove_tall_boss".into())),
        Some(&cutters),
        None,
        None,
        &json!("aluminum_6082"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces tall boss");
    let tall_ops = finish_operations(&tall_plans, &tall_facts, &json!({}), None).expect("finish_operations");
    assert_eq!(tall_ops.len(), 1);
    assert_eq!(
        tall_ops[0]["status"],
        json!("unavailable"),
        "distant boss exceeding stickout_mm (28 mm > 22 mm) MUST remain blocked to prevent holder collision!"
    );
    assert_eq!(tall_ops[0]["params"]["limit_kind"], json!("reach"));
}

#[test]
fn deep_oring_trough_uses_long_neck_ball_mill_and_genuine_unmillable_trough_still_goes_to_sinker_edm() {
    let full_cutters = catalogue_cutters_bt40();

    // 1. Millable 3.50 mm wide x 9.20 mm deep O-ring trough (~3.07xD for Ø3 ball) on Al 6082.
    let cq_9mm = build_plate_with_annular_oring_trough(9.2, "synth_oring_9mm.step");
    let trough_faces = candidate_faces_of_kinds(&cq_9mm, &["TORUS", "CONE"]);
    assert!(trough_faces.len() >= 3, "expected torus trough + drafted cone walls");

    // Verify periodic UV seam unwrapping produces ZERO inverted-normal (n_z < -1e-3) phantom samples.
    let mesh = _Mesh::__init__(&cq_9mm).expect("mesh");
    for (idx, mf) in mesh.faces.iter().enumerate() {
        if mf.face.geom_type().ok().as_deref() == Some("TORUS") {
            let samples = mesh.samples(idx).unwrap().expect("torus samples");
            let neg_z = samples.normals.iter().filter(|n| n[2] < -1e-3).count();
            assert_eq!(neg_z, 0, "periodic torus UV seam must not produce phantom inverted-Z samples");
        }
    }

    let part_9mm = json!({
        "faces": trough_faces,
        "holes": [],
        "bounding_box": {"x_min": -40.0, "x_max": 40.0, "y_min": -40.0, "y_max": 40.0, "z_min": -19.2, "z_max": 0.0}
    });

    // 1a. With ONLY 2D stub ball end mills (reach <= 6 mm for Ø3), the 9.2 mm trough MUST fail local reach!
    let stub_only: Vec<Value> = full_cutters
        .iter()
        .filter(|c| {
            c["category"] != "ball_end_mill"
                || !c["id"].as_str().unwrap_or("").contains("long-neck")
        })
        .cloned()
        .collect();
    let (stub_plans, stub_facts, _) = plan_faces(
        &part_9mm,
        &|| Some((cq_9mm.clone(), "synth_oring_9mm_stub".into())),
        Some(&stub_only),
        None,
        None,
        &json!("aluminum_6082"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces stub");
    let stub_ops = finish_operations(&stub_plans, &stub_facts, &json!({}), None).expect("finish_operations");
    assert!(
        stub_ops.iter().any(|op| op["status"] == json!("unavailable") && op["params"]["limit_kind"] == json!("reach")),
        "stub 2D Ø3 ball (6 mm reach) must STILL reject a 9.2 mm deep local trough"
    );

    // 1b. With the real d2cnc-toolcat catalogue (including 4D/6D long-neck ball end mills), the
    //     9.2 mm trough + drafted walls MUST plan pure CNC Milling with ZERO Sinker EDM!
    let (plans_9mm, facts_9mm, _) = plan_faces(
        &part_9mm,
        &|| Some((cq_9mm.clone(), "synth_oring_9mm_full".into())),
        Some(&full_cutters),
        None,
        None,
        &json!("aluminum_6082"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces full");
    let ops_9mm = finish_operations(&plans_9mm, &facts_9mm, &json!({}), None).expect("finish_operations");
    assert!(!ops_9mm.is_empty());
    assert!(
        ops_9mm.iter().all(|op| op["status"] == json!("ready")),
        "9.2 mm O-ring trough must be 100% ready CNC milling with long-neck Ø3 ball mill: {ops_9mm:?}"
    );
    assert!(
        ops_9mm.iter().any(|op| op["params"]["tool"]["id"] == json!("ball_end_mill:long-neck-3-4d")),
        "expected ball_end_mill:long-neck-3-4d to be chosen for 9.2 mm trough: {ops_9mm:?}"
    );
    assert!(
        sinker_edm_handoff_features_from_ops(&ops_9mm, Some("aluminum"), Some("Aluminum 6082")).is_empty(),
        "9.2 mm millable trough must emit ZERO Sinker EDM handoff"
    );

    // 2. NEGATIVE DEEP-CAVITY CHECK: 3.50 mm wide x 24.0 mm deep trough (8xD for Ø3, exceeding even
    //    long-neck-3-6d's 18 mm reach!) MUST STILL fail reach and hand off to Sinker EDM on conductive metal!
    let cq_24mm = build_plate_with_annular_oring_trough(24.0, "synth_oring_24mm_deep.step");
    let deep_faces = candidate_faces_of_kinds(&cq_24mm, &["TORUS", "CONE"]);
    let part_24mm = json!({
        "faces": deep_faces,
        "holes": [],
        "bounding_box": {"x_min": -40.0, "x_max": 40.0, "y_min": -40.0, "y_max": 40.0, "z_min": -34.0, "z_max": 0.0}
    });
    let (plans_24mm, facts_24mm, _) = plan_faces(
        &part_24mm,
        &|| Some((cq_24mm.clone(), "synth_oring_24mm_full".into())),
        Some(&full_cutters),
        None,
        None,
        &json!("tool_steel_1_2316"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces 24mm");
    let ops_24mm = finish_operations(&plans_24mm, &facts_24mm, &json!({}), None).expect("finish_operations");
    assert!(
        ops_24mm.iter().any(|op| op["status"] == json!("unavailable") && op["params"]["limit_kind"] == json!("reach")),
        "24 mm deep narrow trough (8xD > 6D max reach) must STILL fail ball reach: {ops_24mm:?}"
    );
    let edm_handoffs = sinker_edm_handoff_features_from_ops(&ops_24mm, Some("tool_steel"), Some("1.2316"));
    assert!(
        !edm_handoffs.is_empty()
            && edm_handoffs
                .iter()
                .all(|f| f["method"] == json!("sinker_edm")
                    && f["binding_limit"]["rule"] == json!("cavity_depth_beyond_ball_reach")),
        "genuine deep unmillable cavity must still emit Sinker EDM handoff on conductive material: {edm_handoffs:?}"
    );
    assert!(
        sinker_edm_handoff_features_from_ops(&ops_24mm, Some("plastic"), Some("POM")).is_empty(),
        "non-conductive material must never hand off to Sinker EDM"
    );
}

#[test]
fn unit_periodic_uv_unwrap_and_stickout_vs_reach_selection() {
    let tau = std::f64::consts::TAU;
    // Triangle straddling 0 / 2π seam: [0.0, 0.0, 2π - 0.12] -> centroid must be -0.04 (near 0), NOT ~2.05!
    let u0 = 0.0;
    let u1 = unwrap_periodic(0.0, u0, Some(tau));
    let u2 = unwrap_periodic(tau - 0.12, u0, Some(tau));
    let avg = (u0 + u1 + u2) / 3.0;
    assert!((avg - (-0.04)).abs() < 1e-9, "expected -0.04, got {avg}");
    // Non-periodic unchanged
    assert_eq!(unwrap_periodic(tau - 0.12, 0.0, None), tau - 0.12);

    // `cutter_stickout_mm` precedence: stickout_mm > overall_length_mm - 30 > reach_mm
    let with_so = json!({"id": "b1", "diameter_mm": 4.0, "reach_mm": 8.0, "stickout_mm": 26.0});
    assert_eq!(cutter_reach_mm(&with_so), 8.0);
    assert_eq!(cutter_stickout_mm(&with_so), 26.0);

    let with_oal = json!({"id": "b2", "diameter_mm": 4.0, "reach_mm": 8.0, "overall_length_mm": 56.0});
    assert_eq!(cutter_stickout_mm(&with_oal), 26.0);

    let minimal = json!({"id": "b3", "diameter_mm": 4.0, "reach_mm": 8.0});
    assert_eq!(cutter_stickout_mm(&minimal), 8.0);

    // `_choose_with_stickout` enforces BOTH local reach AND holder stickout independently.
    let cutters = vec![with_so];
    assert!(
        _choose_with_stickout(&cutters, 2.0, 3.0, 12.0, &json!("aluminum_6082"), None)
            .unwrap()
            .is_some(),
        "local 3 mm <= reach 8 mm and holder 12 mm <= stickout 26 mm must pass"
    );
    assert!(
        _choose_with_stickout(&cutters, 2.0, 9.5, 12.0, &json!("aluminum_6082"), None)
            .unwrap()
            .is_none(),
        "local 9.5 mm > reach 8 mm must fail even when stickout 26 mm >= 12 mm"
    );
    assert!(
        _choose_with_stickout(&cutters, 2.0, 3.0, 30.0, &json!("aluminum_6082"), None)
            .unwrap()
            .is_none(),
        "holder 30 mm > stickout 26 mm must fail even when local 3 mm <= reach 8 mm"
    );
    assert!(
        ball_cutters(Some(&[json!({"category": "ball_end_mill", "diameter_mm": 3.0})])).len() == 1
    );
}
