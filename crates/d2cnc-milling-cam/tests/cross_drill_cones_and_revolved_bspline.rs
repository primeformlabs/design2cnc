//! Anonymized SolidCore regression tests for GitHub Issues #2327 and #2331:
//!
//! 1. `#2327` (cross-drill L-vent stubs): residual partial-cylinder lobes (`angular_span < 330°`)
//!    and split crescent end-caps left past a 90° cross-drill intersection are absorbed into the
//!    drilled side-hole's `source_face_ids` and `floor_face_ids` (zero Sinker EDM handoff), while
//!    standalone coaxial open semi-cylindrical grooves without an intersecting cross-hole are NOT
//!    swallowed.
//! 2. `#2327` (revolved 3D cavity cones vs screw countersinks): blind cavity frustums coaxial with
//!    a small central bore (and non-standard / un-chamferable entry cones) route cleanly to 3D
//!    ball-nose surface finishing (`op80_surface_finish`), never spawn fake through-countersink
//!    holes, and never block the part, while genuine 90° dowel-hole countersinks and genuine
//!    thin-plate through-countersinks remain planned as countersinks.
//! 3. `#2331` (shallow open revolved B-spline groove): `sc-occ` projects mesh UV nodes onto the
//!    same NURBS parameterization evaluated by `BRepAdaptor_Surface` (zero UV/normal drift),
//!    detects closed periodic NURBS revolution periods (`UPeriod`), and accepts harmless
//!    boundary-only near-vertical spline endpoint tangents when unblocked — routing shallow open
//!    revolved B-spline grooves to 3D ball-nose finishing with zero Sinker EDM, while genuine
//!    deep narrow cavities (> 6xD) and genuine undercut overhangs STILL hand off to Sinker EDM.

#![cfg(feature = "solidcore")]

use d2cnc_cad::sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use d2cnc_cad::sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use d2cnc_cad::sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use d2cnc_cad::sc_occ::BRepGProp::brepgprop;
use d2cnc_cad::sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol};
use d2cnc_cad::sc_occ::GC::GC_MakeArcOfCircle;
use d2cnc_cad::sc_occ::GProp::GProp_GProps;
use d2cnc_cad::sc_occ::Geom::Geom_Curve;
use d2cnc_cad::sc_occ::GeomAbs::GeomAbs_SurfaceType;
use d2cnc_cad::sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer};
use d2cnc_cad::sc_occ::TopAbs::TopAbs_ShapeEnum;
use d2cnc_cad::sc_occ::TopExp::TopExp_Explorer;
use d2cnc_cad::sc_occ::TopoDS::{topods, TopoDS_Shape};
use d2cnc_cad::sc_occ::gp::{gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt};
use d2cnc_milling_cam::face_check::face_check;
use d2cnc_milling_cam::machining_feature_recognition::MachiningFeatureRecognizer;
use d2cnc_milling_cam::machining_plan::{MachiningGeometryPlanBuilder, PLAN_VERSION};
use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
use d2cnc_milling_cam::milling_catalogue::catalogue_options;
use d2cnc_milling_cam::milling_hole_methods::OwnedCutters;
use d2cnc_milling_cam::milling_surface_extraction::{with_step_reads, CqShape, StepReads};
use d2cnc_milling_cam::milling_surface_finish::{
    finish_operations, plan_faces, sinker_edm_handoff_features_from_ops, _Mesh,
};
use d2cnc_milling_cam::sheet_feature_classification::absorb_coaxial_cross_hole_stubs;
use serde_json::{json, Value};
use std::collections::HashSet;
use std::rc::Rc;
use std::sync::{Arc, Once};

fn init_stock_engine() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        d2cnc_milling_cam::cnc_stock::set_planning_engine(Some(Arc::new(|_, _, _| Ok(None))));
    });
}

fn catalogue_cutters_bt40() -> Vec<Value> {
    let raw_rows = d2cnc_toolcat::data::all_rows().expect("all_rows");
    let rows: Vec<Value> = raw_rows
        .into_iter()
        .map(|mut r| {
            let fam = r.get("family").and_then(Value::as_str).unwrap_or("").to_string();
            let sp = d2cnc_toolcat::d2o::specs(&r);
            if let Some(obj) = r.as_object_mut() {
                obj.insert(
                    "category".into(),
                    Value::String(d2cnc_toolcat::d2o::category(&fam).into()),
                );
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
            {"id": "C-ER20-2", "category": "collet", "system": "ER20", "size_mm": 2.0, "quantity": 10},
            {"id": "C-ER20-3", "category": "collet", "system": "ER20", "size_mm": 3.0, "quantity": 10},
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
        "studs": [{"id": "PS-BT40", "taper": "BT40", "standard": "MAS403-BT40-45", "quantity": 20}],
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
            {"engine_material_key": "steel_4140", "family": "steel", "properties": {"hardness_hrc": 30}},
            {"engine_material_key": "tool_steel_1_2316", "family": "tool_steel", "properties": {"hardness_hrc": 34}}
        ]
    });
    catalogue_options(&rows, &store, &machines, &materials).expect("catalogue_options")
}

fn roundtrip_step_bytes(shape: &TopoDS_Shape, label: &str) -> (Vec<u8>, TopoDS_Shape, CqShape) {
    let mut writer = STEPControl_Writer::new();
    writer.Transfer(shape, STEPControl_AsIs).unwrap();
    let step_bytes = writer.write_to_bytes(label).unwrap();
    let mut reader = STEPControl_Reader::new();
    reader.ReadBytes(&step_bytes).unwrap();
    reader.TransferRoots().unwrap();
    let imported = reader.OneShape().unwrap();
    let cq = CqShape {
        wrapped: Some(imported.clone()),
        ..Default::default()
    };
    cq.mesh(0.05, 0.25).expect("mesh");
    (step_bytes, imported, cq)
}

fn extract_raw_holes(shape: &TopoDS_Shape) -> Vec<Value> {
    let mut raw_holes = Vec::new();
    if let Ok(mut faces) = TopExp_Explorer::new(shape, TopAbs_ShapeEnum::TopAbs_FACE) {
        let mut idx = 0i64;
        while faces.More() {
            if let Ok(cur) = faces.Current() {
                if let Ok(face) = topods::Face(&cur) {
                    if let Ok(surf) = BRepAdaptor_Surface::new(&face) {
                        if surf.GetType() == GeomAbs_SurfaceType::GeomAbs_Cylinder {
                            if let Ok(cyl) = surf.Cylinder() {
                                let radius = cyl.Radius();
                                let center = cyl.Location();
                                let dir = cyl.Axis().Direction();
                                let mut fp = GProp_GProps::new();
                                let _ = brepgprop::SurfaceProperties(&face, &mut fp);
                                let depth = if radius > 0.0 {
                                    fp.Mass() / (2.0 * std::f64::consts::PI * radius)
                                } else {
                                    0.0
                                };
                                raw_holes.push(json!({
                                    "face_id": format!("F{}", idx + 1),
                                    "diameter": ((radius * 2.0) * 100.0).round() / 100.0,
                                    "depth": if depth > 0.0 { json!((depth * 100.0).round() / 100.0) } else { Value::Null },
                                    "center": { "x": center.X(), "y": center.Y(), "z": center.Z() },
                                    "axis": { "x": dir.X(), "y": dir.Y(), "z": dir.Z() },
                                    "source": "cylindrical_surface",
                                }));
                            }
                        }
                    }
                }
            }
            faces.Next();
            idx += 1;
        }
    }
    raw_holes
}

fn run_full_milling_plan(
    label: &str,
    step_bytes: Vec<u8>,
    shape: &TopoDS_Shape,
) -> (Value, Value, Vec<Value>, Value) {
    init_stock_engine();
    let mut bnd = d2cnc_cad::sc_occ::Bnd::Bnd_Box::new();
    d2cnc_cad::sc_occ::BRepBndLib::brepbndlib::Add(shape, &mut bnd).unwrap();
    let (x0, y0, z0, x1, y1, z1) = bnd.Get().unwrap();
    let bbox = json!({
        "x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1, "z_min": z0, "z_max": z1,
        "length": x1 - x0, "width": y1 - y0, "height": z1 - z0
    });
    let mut vprops = GProp_GProps::new();
    let _ = brepgprop::VolumeProperties(shape, &mut vprops);

    let raw_holes = extract_raw_holes(shape);
    let mf = MachiningFeatureRecognizer
        .recognize_from_shape(shape, &bbox, &raw_holes, Some(&[]))
        .expect("recognize_from_shape");

    let analysis = json!({
        "bounding_box": bbox,
        "holes": mf["holes"],
        "countersinks": mf["countersinks"],
        "machining_features": mf,
    });
    let sha = json!(format!("sha-{label}"));
    let rec = part_record(&Value::Null, &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let base = json!({
        "step_sha256": sha,
        "bounding_box": bbox,
        "file_key": format!("{label}.step"),
        "volume": vprops.Mass(),
    });
    let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
    let body = json!({
        "id": label,
        "material": "steel_4140",
        "material_family": "steel",
        "material_grade": "steel_4140",
        "process_type": "cnc_milling",
        "selected_configuration": {
            "material_family": "steel",
            "material_grade": "steel_4140",
            "process": "cnc_milling"
        },
        "geometry_data": geometry_data,
    });

    let cutters = catalogue_cutters_bt40();
    let owned = OwnedCutters::__init__(cutters.clone(), None, None);
    let bytes_a = Arc::<[u8]>::from(step_bytes);
    let bytes_b = Arc::clone(&bytes_a);
    let reads = StepReads {
        private_artifact: Rc::new(move |_k: &str, _r: &str| Ok(bytes_a.to_vec())),
        part_step_contents: Rc::new(move |_f: &Value, _n: &str| Ok(bytes_b.to_vec())),
    };

    let plan = with_step_reads(Some(reads), || {
        MachiningGeometryPlanBuilder.build(&body, None, Some(&owned), "")
    })
    .expect("build milling plan");

    let op_dicts: Vec<Value> = plan.operations.iter().map(|o| o.to_dict()).collect();
    let sinker = sinker_edm_handoff_features_from_ops(&op_dicts, Some("steel"), Some("steel_4140"));

    let mut part_for_check = mf.clone();
    part_for_check["bounding_box"] = bbox;
    let plan_val = plan.to_dict();
    let fc = face_check(&part_for_check, &plan_val, Some(cutters.as_slice()), None)
        .expect("face_check");

    (mf, plan_val, sinker, fc)
}

#[test]
fn issue_2327_intersecting_cross_drill_l_vent_stubs_absorbed_into_side_drill_zero_sinker_edm() {
    assert_eq!(PLAN_VERSION, "machining-geometry-plan-v35");

    // Build an anonymized Ø56 × 14 mm round plate with a Ø2 mm axial blind vent hole (z = 0..8)
    // intersecting a Ø2 mm radial side vent hole at @Z-135 (direction (+1/√2, +1/√2, 0), z = 7)
    // drilled 0.5 mm past the center axis — leaving two tiny residual partial-cylinder lobes
    // and two crescent flat end-caps past the 90° intersection.
    let z_ax2 = gp_Ax2::new(
        &gp_Pnt::new(0.0, 0.0, 0.0),
        &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
    )
    .unwrap();
    let plate = BRepPrimAPI_MakeCylinder::new(&z_ax2, 28.0, 14.0)
        .unwrap()
        .Shape()
        .unwrap();
    let axial_vent = BRepPrimAPI_MakeCylinder::new(&z_ax2, 1.0, 8.0)
        .unwrap()
        .Shape()
        .unwrap();
    let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
    let radial_ax = gp_Ax2::new(
        &gp_Pnt::new(-28.0 * inv_s2, -28.0 * inv_s2, 7.0),
        &gp_Dir::new(inv_s2, inv_s2, 0.0).unwrap(),
    )
    .unwrap();
    let radial_vent = BRepPrimAPI_MakeCylinder::new(&radial_ax, 1.0, 28.5)
        .unwrap()
        .Shape()
        .unwrap();
    let with_axial = BRepAlgoAPI_Cut::new(&plate, &axial_vent)
        .unwrap()
        .Shape()
        .unwrap();
    let solid = BRepAlgoAPI_Cut::new(&with_axial, &radial_vent)
        .unwrap()
        .Shape()
        .unwrap();

    let (step_bytes, imported, _cq) = roundtrip_step_bytes(&solid, "synth_l_vent_plate.step");
    let (mf, plan_val, sinker, fc) = run_full_milling_plan("synth_l_vent_plate", step_bytes, &imported);

    // Must produce ZERO Sinker EDM handoffs and 100% made faces.
    assert!(
        sinker.is_empty(),
        "intersecting L-vent stubs must NOT route to Sinker EDM, got: {sinker:?}"
    );
    let rows = fc["rows"].as_array().expect("face_check rows");
    let not_made: Vec<&Value> = rows
        .iter()
        .filter(|r| r["status"].as_str() != Some("made"))
        .collect();
    assert!(
        not_made.is_empty(),
        "expected every face of L-vent plate made, got not_made: {not_made:?}"
    );

    // Confirm the radial hole absorbed its coaxial cross-drill partial-cylinder stubs in `source_face_ids`.
    let holes = mf["holes"].as_array().expect("holes");
    let radial_hole = holes
        .iter()
        .find(|h| {
            let ax = &h["axis"];
            ax["z"].as_f64().unwrap_or(1.0).abs() < 0.1
        })
        .expect("radial Ø2 mm hole must be recognized");
    let src_ids: Vec<&str> = radial_hole["source_face_ids"]
        .as_array()
        .expect("radial hole must carry absorbed stub source_face_ids")
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert!(
        src_ids.len() >= 3,
        "radial hole must absorb both residual cross-drill cylinder stubs, got: {src_ids:?}"
    );

    // Confirm the side drill op exists, is ready, and claims both cylinder stubs and crescent end caps.
    let ops = plan_val["operations"].as_array().expect("operations");
    let side_op = ops
        .iter()
        .find(|op| op["operation_type"].as_str() == Some("side_drill"))
        .expect("expected ready side_drill op for radial vent");
    assert_eq!(side_op["status"].as_str(), Some("ready"));
    let side_op_id = side_op["id"].as_str().unwrap();
    let credited_to_side = rows
        .iter()
        .filter(|r| r["operation_id"].as_str() == Some(side_op_id))
        .count();
    assert!(
        credited_to_side >= 5,
        "side_drill op must credit main bore + 2 stubs + 2 crescent end-caps (>=5 faces), got {credited_to_side}"
    );

    // Negative control: a standalone coaxial open semi-cylindrical groove WITHOUT an intersecting
    // cross-hole must NOT be absorbed by `absorb_coaxial_cross_hole_stubs`.
    let mut single_hole = vec![json!({
        "face_id": "F1", "diameter": 6.0,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
        "center": {"x": 5.0, "y": 0.0, "z": 0.0}
    })];
    let faces_no_cross = vec![
        json!({
            "id": "F1", "type": "cylinder", "material_side": "internal", "angular_span_deg": 360.0,
            "analytic_geometry": {"radius_mm": 3.0, "axis_origin_mm": [0.0, 0.0, 0.0], "axis_direction": [1.0, 0.0, 0.0], "v_range_mm": [0.0, 10.0]}
        }),
        json!({
            "id": "F2", "type": "cylinder", "material_side": "internal", "angular_span_deg": 180.0, "partial_cylinder": true,
            "analytic_geometry": {"radius_mm": 3.0, "axis_origin_mm": [0.0, 0.0, 0.0], "axis_direction": [1.0, 0.0, 0.0], "v_range_mm": [10.0, 14.0]}
        }),
    ];
    absorb_coaxial_cross_hole_stubs(&mut single_hole, &faces_no_cross);
    assert!(
        single_hole[0].get("source_face_ids").is_none(),
        "must not absorb partial cylinder without an intersecting cross-hole"
    );
}

#[test]
fn issue_2327_revolved_cavity_cones_route_to_ball_nose_while_true_countersinks_stay_countersinks() {
    // Build an anonymized Ø56 × 14 mm round mould plate with:
    // - A Ø2.0 mm central axial bore (z = 0.4..8.0) on (0, 0, Z)
    // - Coaxial revolved conical cavity frustums at non-standard angles (28°, 19°, 73.7°, 152.5°
    //   internal + 132°, 66°, 72° external) descending to z = -2.06 mm
    // - Two off-center Ø5.04 mm dowel holes with genuine 90° entry countersinks (Ø5.04 -> Ø6.04)
    let profile_pts = [
        gp_Pnt::new(1.0, 0.0, 8.0),
        gp_Pnt::new(1.0, 0.0, 0.4),
        gp_Pnt::new(3.9, 0.0, 0.4),       // cavity ceiling
        gp_Pnt::new(4.15, 0.0, -0.6),     // ~28° internal cone frustum
        gp_Pnt::new(5.67, 0.0, -0.6),     // step
        gp_Pnt::new(5.77, 0.0, -1.22),    // ~18.5° internal cone frustum
        gp_Pnt::new(6.23, 0.0, -1.84),    // ~73.5° internal cone frustum (must NOT become fake through-countersink!)
        gp_Pnt::new(7.15, 0.0, -2.06),    // ~152° internal cone frustum
        gp_Pnt::new(8.07, 0.0, -1.66),    // ~132° external cone
        gp_Pnt::new(8.74, 0.0, -0.63),    // ~66° external cone
        gp_Pnt::new(9.20, 0.0, 0.0),      // ~72° external cone
        gp_Pnt::new(28.0, 0.0, 0.0),
        gp_Pnt::new(28.0, 0.0, 14.0),
        gp_Pnt::new(0.0, 0.0, 14.0),
        gp_Pnt::new(0.0, 0.0, 8.0),
    ];
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for i in 0..profile_pts.len() {
        let e = BRepBuilderAPI_MakeEdge::from_pnts(
            &profile_pts[i],
            &profile_pts[(i + 1) % profile_pts.len()],
        )
        .unwrap()
        .Edge()
        .unwrap();
        wire_mk.Add(&e).unwrap();
    }
    let prof_face = BRepBuilderAPI_MakeFace::from_wire(&wire_mk.Wire().unwrap(), true)
        .unwrap()
        .Face()
        .unwrap();
    let z_axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let mut solid = BRepPrimAPI_MakeRevol::new(&prof_face, &z_axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();

    // Cut two off-center Ø5.04 mm blind dowel holes with genuine 90° entry countersinks (Ø5.04 -> Ø6.04).
    for &(hx, hy) in &[(22.0_f64, 0.0_f64), (-21.0, 6.0)] {
        let pin_pts = [
            gp_Pnt::new(0.0, 0.0, -0.5),
            gp_Pnt::new(3.52, 0.0, -0.5),
            gp_Pnt::new(3.02, 0.0, 0.0),
            gp_Pnt::new(2.52, 0.0, 0.5),
            gp_Pnt::new(2.52, 0.0, 10.5),
            gp_Pnt::new(0.0, 0.0, 10.5),
        ];
        let mut w = BRepBuilderAPI_MakeWire::new();
        for i in 0..pin_pts.len() {
            let e = BRepBuilderAPI_MakeEdge::from_pnts(&pin_pts[i], &pin_pts[(i + 1) % pin_pts.len()])
                .unwrap()
                .Edge()
                .unwrap();
            w.Add(&e).unwrap();
        }
        let f = BRepBuilderAPI_MakeFace::from_wire(&w.Wire().unwrap(), true)
            .unwrap()
            .Face()
            .unwrap();
        let pin_tool = BRepPrimAPI_MakeRevol::new(
            &f,
            &gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()),
            std::f64::consts::TAU,
            false,
        )
        .unwrap()
        .Shape()
        .unwrap();
        let mut trsf = d2cnc_cad::sc_occ::gp::gp_Trsf::new();
        trsf.SetTranslation(&d2cnc_cad::sc_occ::gp::gp_Vec::new(hx, hy, 0.0))
            .unwrap();
        let moved_pin = d2cnc_cad::sc_occ::BRepBuilderAPI::BRepBuilderAPI_Transform::new(
            &pin_tool, &trsf, true,
        )
        .unwrap()
        .Shape()
        .unwrap();
        solid = BRepAlgoAPI_Cut::new(&solid, &moved_pin)
            .unwrap()
            .Shape()
            .unwrap();
    }

    let (step_bytes, imported, _cq) = roundtrip_step_bytes(&solid, "synth_revolved_cones.step");
    let (mf, plan_val, sinker, fc) =
        run_full_milling_plan("synth_revolved_cones", step_bytes, &imported);

    // 1. No fake through-countersink hole created for the 73.5° blind cavity frustum.
    let holes = mf["holes"].as_array().expect("holes");
    assert!(
        holes.iter().all(|h| h["source"].as_str() != Some("through_countersink")),
        "blind revolved cavity frustum must NOT be classified as a through-countersink hole: {holes:?}"
    );

    // 2. Only the two genuine 90° dowel-hole countersinks remain in `countersinks`.
    let csks = mf["countersinks"].as_array().expect("countersinks");
    assert_eq!(
        csks.len(),
        2,
        "only the 2 genuine 90° dowel countersinks should be emitted, got: {csks:?}"
    );

    // 3. Zero unavailable countersinks, zero Sinker EDM, 100% faces made.
    let ops = plan_val["operations"].as_array().expect("operations");
    let unavail_csk: Vec<&Value> = ops
        .iter()
        .filter(|op| {
            op["operation_type"].as_str() == Some("countersink")
                && op["status"].as_str() != Some("ready")
        })
        .collect();
    assert!(
        unavail_csk.is_empty(),
        "no countersink op should be unavailable, got: {unavail_csk:?}"
    );
    assert!(
        sinker.is_empty(),
        "revolved cavity cones must NOT hand off to Sinker EDM, got: {sinker:?}"
    );

    let rows = fc["rows"].as_array().expect("face_check rows");
    let not_made: Vec<&Value> = rows
        .iter()
        .filter(|r| r["status"].as_str() != Some("made"))
        .collect();
    assert!(
        not_made.is_empty(),
        "every face (including all cavity cones) must be made, got: {not_made:?}"
    );
    let surface_cones = rows
        .iter()
        .filter(|r| r["type"].as_str() == Some("cone") && r["by"].as_str() == Some("surface"))
        .count();
    let csk_cones = rows
        .iter()
        .filter(|r| r["type"].as_str() == Some("cone") && r["by"].as_str() == Some("countersink"))
        .count();
    assert!(
        surface_cones >= 7,
        "all 7 revolved cavity cones must be finished by 3D ball-nose surfacing, got {surface_cones}"
    );
    assert_eq!(
        csk_cones, 2,
        "the 2 genuine 90° dowel countersinks must remain countersinks, got {csk_cones}"
    );

    // 4. Positive control: a genuine thin-plate 90° full-depth through-countersink IS still recognized.
    let thin_pts = [
        gp_Pnt::new(2.0, 0.0, 0.0),
        gp_Pnt::new(3.5, 0.0, 1.5),
        gp_Pnt::new(15.0, 0.0, 1.5),
        gp_Pnt::new(15.0, 0.0, 0.0),
    ];
    let mut tw = BRepBuilderAPI_MakeWire::new();
    for i in 0..thin_pts.len() {
        let e = BRepBuilderAPI_MakeEdge::from_pnts(&thin_pts[i], &thin_pts[(i + 1) % thin_pts.len()])
            .unwrap()
            .Edge()
            .unwrap();
        tw.Add(&e).unwrap();
    }
    let tf = BRepBuilderAPI_MakeFace::from_wire(&tw.Wire().unwrap(), true)
        .unwrap()
        .Face()
        .unwrap();
    let thin_plate = BRepPrimAPI_MakeRevol::new(&tf, &z_axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    let (_tb, thin_imported, _) = roundtrip_step_bytes(&thin_plate, "synth_thin_through_csk.step");
    let mut tbnd = d2cnc_cad::sc_occ::Bnd::Bnd_Box::new();
    d2cnc_cad::sc_occ::BRepBndLib::brepbndlib::Add(&thin_imported, &mut tbnd).unwrap();
    let (tx0, ty0, tz0, tx1, ty1, tz1) = tbnd.Get().unwrap();
    let tbbox = json!({"x_min": tx0, "x_max": tx1, "y_min": ty0, "y_max": ty1, "z_min": tz0, "z_max": tz1});
    let tmf = MachiningFeatureRecognizer
        .recognize_from_shape(&thin_imported, &tbbox, &extract_raw_holes(&thin_imported), Some(&[]))
        .expect("thin plate recognize");
    assert!(
        tmf["holes"]
            .as_array()
            .unwrap()
            .iter()
            .any(|h| h["source"].as_str() == Some("through_countersink")),
        "genuine thin-plate 90° through-countersink must still be recognized: {:?}",
        tmf["holes"]
    );
}

/// Build an anonymized circular plate (OD 56 mm, z = 0..14) with a shallow 2.1 mm deep open
/// revolved cubic B-spline diaphragm groove on the bottom face (z = -2.07..0.0, R = 5.67..9.20 mm),
/// including a realistic slight (~3.5°) boundary tangent dip at the inner spline start point.
fn build_plate_with_revolved_bspline_groove(label: &str) -> (Vec<u8>, TopoDS_Shape, CqShape) {
    // Cubic B-spline control poles matching a smooth open annular diaphragm convolution (2.1 mm deep,
    // radial span ~3.5 mm, slight ~3° cubic-endpoint inward tangent at the inner edge r = 5.67).
    let poles = vec![
        gp_Pnt::new(5.672, 0.0, -0.613),
        gp_Pnt::new(5.650, 0.0, -0.950),
        gp_Pnt::new(6.100, 0.0, -1.950),
        gp_Pnt::new(7.050, 0.0, -2.200),
        gp_Pnt::new(7.950, 0.0, -1.900),
        gp_Pnt::new(8.600, 0.0, -0.900),
        gp_Pnt::new(9.198, 0.0, 0.000),
    ];
    let knots = vec![0.0, 0.25, 0.5, 0.75, 1.0];
    let mults = vec![4, 1, 1, 1, 4];
    let bspline = Geom_Curve::from_bspline(&poles, &knots, &mults, 3).expect("Geom_Curve::from_bspline");

    let p_in_bot = gp_Pnt::new(0.0, 0.0, -0.613);
    let p_spl_start = gp_Pnt::new(5.672, 0.0, -0.613);
    let p_spl_end = gp_Pnt::new(9.198, 0.0, 0.0);
    let p_od_bot = gp_Pnt::new(28.0, 0.0, 0.0);
    let p_od_top = gp_Pnt::new(28.0, 0.0, 14.0);
    let p_in_top = gp_Pnt::new(0.0, 0.0, 14.0);

    let edges = [
        BRepBuilderAPI_MakeEdge::from_pnts(&p_in_bot, &p_spl_start).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_curve(&bspline).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_spl_end, &p_od_bot).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_od_bot, &p_od_top).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_od_top, &p_in_top).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_in_top, &p_in_bot).unwrap().Edge().unwrap(),
    ];
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for e in &edges {
        wire_mk.Add(e).unwrap();
    }
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire_mk.Wire().unwrap(), true)
        .unwrap()
        .Face()
        .unwrap();
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let solid = BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    roundtrip_step_bytes(&solid, label)
}

#[test]
fn issue_2331_shallow_open_revolved_bspline_groove_mills_with_ball_nose_zero_sinker_edm() {
    let (step_bytes, imported, cq) =
        build_plate_with_revolved_bspline_groove("synth_revolved_bspline_groove.step");

    // 1. Verify `sc-occ` UV projection aligns with `BRepAdaptor_Surface` (zero UV/normal drift)
    //    and reports closed U-periodicity on the revolved B-spline face.
    let mesh = _Mesh::__init__(&cq).expect("mesh");
    let mut found_rev = false;
    for mf in &mesh.faces {
        let gt = mf.face.geom_type().unwrap_or_default();
        if !matches!(gt.as_str(), "PLANE" | "CYLINDER" | "CONE") {
            found_rev = true;
            let adaptor = BRepAdaptor_Surface::new(mf.face.wrapped.as_ref().unwrap()).unwrap();
            assert!(
                adaptor.IsUPeriodic(),
                "360° revolved B-spline must report IsUPeriodic() == true"
            );
            assert!(
                adaptor.UPeriod().unwrap() > 0.0,
                "360° revolved B-spline must report finite positive UPeriod"
            );
            let nodes = mf.nodes.as_ref().expect("nodes");
            let mut max_err = 0.0_f64;
            for (ni, np) in nodes.iter().enumerate() {
                let uv = mf.uv_nodes[ni];
                let q = adaptor.Value(uv[0], uv[1]).unwrap();
                let err = ((q.X() - np[0]).powi(2)
                    + (q.Y() - np[1]).powi(2)
                    + (q.Z() - np[2]).powi(2))
                .sqrt();
                max_err = max_err.max(err);
            }
            assert!(
                max_err < 1e-3,
                "revolved B-spline mesh UV projection must match BRepAdaptor_Surface (< 0.001 mm), got {max_err}"
            );
        }
    }
    assert!(found_rev, "expected at least one non-analytic revolved B-spline face");

    // 2. Full milling plan: revolved B-spline groove must be milled by `op80_surface_finish`
    //    with ZERO Sinker EDM handoffs and 100% faces made.
    let (_mf, plan_val, sinker, fc) =
        run_full_milling_plan("synth_revolved_bspline_groove", step_bytes, &imported);
    assert!(
        sinker.is_empty(),
        "2.1 mm shallow open revolved B-spline groove must NOT hand off to Sinker EDM, got: {sinker:?}"
    );
    let rows = fc["rows"].as_array().expect("face_check rows");
    let not_made: Vec<&Value> = rows
        .iter()
        .filter(|r| r["status"].as_str() != Some("made"))
        .collect();
    assert!(
        not_made.is_empty(),
        "every face of shallow revolved B-spline plate must be made, got: {not_made:?}"
    );
    let freeform_rows: Vec<&Value> = rows
        .iter()
        .filter(|r| r["type"].as_str() == Some("freeform"))
        .collect();
    assert_eq!(freeform_rows.len(), 1);
    assert_eq!(freeform_rows[0]["by"].as_str(), Some("surface"));
    let ops = plan_val["operations"].as_array().expect("operations");
    let surf_op = ops
        .iter()
        .find(|op| op["operation_type"].as_str() == Some("surface_finish"))
        .expect("expected ready surface_finish op");
    assert_eq!(surf_op["status"].as_str(), Some("ready"));
}

#[test]
fn genuine_deep_narrow_cavity_and_true_undercut_still_hand_off_to_sinker_edm() {
    let cutters = catalogue_cutters_bt40();
    let material = json!("tool_steel_1_2316");

    // 1. Genuine deep narrow unmillable cavity (> 6xD): 15 mm deep x 2.0 mm wide (7.5xD) semicircular
    //    annular trough in conductive tool steel — exceeds even 6D long-neck Ø2 ball mill reach (12 mm).
    let r_maj = 10.0_f64;
    let r_min = 1.0_f64;
    let trough_depth = 15.0_f64;
    let z_arc = -(trough_depth - r_min);
    let draft = (-z_arc) * 0.5_f64.to_radians().tan();
    let p_arc_out = gp_Pnt::new(r_maj + r_min, 0.0, z_arc);
    let p_arc_bot = gp_Pnt::new(r_maj, 0.0, -trough_depth);
    let p_arc_in = gp_Pnt::new(r_maj - r_min, 0.0, z_arc);
    let arc = GC_MakeArcOfCircle::from_3pnts(&p_arc_out, &p_arc_bot, &p_arc_in)
        .unwrap()
        .Value()
        .unwrap();
    let deep_edges = [
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(0.001, 0.0, -25.0), &gp_Pnt::new(30.0, 0.0, -25.0)).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(30.0, 0.0, -25.0), &gp_Pnt::new(30.0, 0.0, 0.0)).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(30.0, 0.0, 0.0), &gp_Pnt::new(r_maj + r_min + draft, 0.0, 0.0)).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(r_maj + r_min + draft, 0.0, 0.0), &p_arc_out).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_curve(&arc).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_arc_in, &gp_Pnt::new(r_maj - r_min - draft, 0.0, 0.0)).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(r_maj - r_min - draft, 0.0, 0.0), &gp_Pnt::new(0.001, 0.0, 0.0)).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&gp_Pnt::new(0.001, 0.0, 0.0), &gp_Pnt::new(0.001, 0.0, -25.0)).unwrap().Edge().unwrap(),
    ];
    let mut dw = BRepBuilderAPI_MakeWire::new();
    for e in &deep_edges {
        dw.Add(e).unwrap();
    }
    let df = BRepBuilderAPI_MakeFace::from_wire(&dw.Wire().unwrap(), true).unwrap().Face().unwrap();
    let z_axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let deep_solid = BRepPrimAPI_MakeRevol::new(&df, &z_axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    let (_b1, _imp1, cq_deep) = roundtrip_step_bytes(&deep_solid, "synth_deep_unmillable.step");

    let mut deep_torus = Vec::new();
    for (idx, face) in cq_deep.faces().unwrap().iter().enumerate() {
        if face.geom_type().unwrap_or_default() == "TORUS" {
            let (nodes, _) = face.triangulation().unwrap().unwrap();
            let mut props = GProp_GProps::new();
            brepgprop::SurfaceProperties(face.wrapped.as_ref().unwrap(), &mut props).unwrap();
            let (mut x0, mut y0, mut z0) = (f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let (mut x1, mut y1, mut z1) = (f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for p in &nodes {
                x0 = x0.min(p[0]); y0 = y0.min(p[1]); z0 = z0.min(p[2]);
                x1 = x1.max(p[0]); y1 = y1.max(p[1]); z1 = z1.max(p[2]);
            }
            deep_torus.push(json!({
                "id": format!("F{}", idx + 1), "type": "freeform", "area": props.Mass(),
                "center": {"x": 0.5*(x0+x1), "y": 0.5*(y0+y1), "z": 0.5*(z0+z1)},
                "bbox": {"x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1, "z_min": z0, "z_max": z1}
            }));
        }
    }
    assert_eq!(deep_torus.len(), 1);
    let deep_part = json!({"faces": deep_torus, "holes": [], "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": -25.0, "z_max": 0.0}});
    let (plans, facts, _) = plan_faces(
        &deep_part,
        &|| Some((cq_deep.clone(), "synth_deep_unmillable".into())),
        Some(&cutters),
        None,
        None,
        &material,
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces deep");
    let ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations deep");
    let deep_handoff = sinker_edm_handoff_features_from_ops(&ops, Some("tool_steel"), Some("tool_steel_1_2316"));
    assert_eq!(
        deep_handoff.len(),
        1,
        "genuine 15 mm deep narrow (>6xD) cavity must STILL hand off to Sinker EDM: {ops:?}"
    );
    assert_eq!(deep_handoff[0]["kind"].as_str(), Some("deep_mould_cavity"));

    // 2. Genuine blind undercut (25° internal dovetail wall overhanging by > 2 mm):
    //    must STILL be blocked (`covered`) and hand off to Sinker EDM (`blind_undercut`).
    let dt_pts = [
        gp_Pnt::new(0.001, 0.0, -15.0),
        gp_Pnt::new(30.0, 0.0, -15.0),
        gp_Pnt::new(30.0, 0.0, 0.0),
        gp_Pnt::new(10.0, 0.0, 0.0),
        gp_Pnt::new(12.5, 0.0, -5.0), // 26.6° negative-draft undercut overhang!
        gp_Pnt::new(0.001, 0.0, -5.0),
    ];
    let mut uw = BRepBuilderAPI_MakeWire::new();
    for i in 0..dt_pts.len() {
        let e = BRepBuilderAPI_MakeEdge::from_pnts(&dt_pts[i], &dt_pts[(i + 1) % dt_pts.len()])
            .unwrap()
            .Edge()
            .unwrap();
        uw.Add(&e).unwrap();
    }
    let uf = BRepBuilderAPI_MakeFace::from_wire(&uw.Wire().unwrap(), true).unwrap().Face().unwrap();
    let undercut_solid = BRepPrimAPI_MakeRevol::new(&uf, &z_axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();
    let (_b2, _imp2, cq_undercut) = roundtrip_step_bytes(&undercut_solid, "synth_dovetail_undercut.step");
    let mut dt_cones = Vec::new();
    for (idx, face) in cq_undercut.faces().unwrap().iter().enumerate() {
        if face.geom_type().unwrap_or_default() == "CONE" {
            let (nodes, _) = face.triangulation().unwrap().unwrap();
            let mut props = GProp_GProps::new();
            brepgprop::SurfaceProperties(face.wrapped.as_ref().unwrap(), &mut props).unwrap();
            let (mut x0, mut y0, mut z0) = (f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let (mut x1, mut y1, mut z1) = (f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for p in &nodes {
                x0 = x0.min(p[0]); y0 = y0.min(p[1]); z0 = z0.min(p[2]);
                x1 = x1.max(p[0]); y1 = y1.max(p[1]); z1 = z1.max(p[2]);
            }
            dt_cones.push(json!({
                "id": format!("F{}", idx + 1), "type": "cone", "area": props.Mass(),
                "center": {"x": 0.5*(x0+x1), "y": 0.5*(y0+y1), "z": 0.5*(z0+z1)},
                "bbox": {"x_min": x0, "x_max": x1, "y_min": y0, "y_max": y1, "z_min": z0, "z_max": z1}
            }));
        }
    }
    assert_eq!(dt_cones.len(), 1);
    let uc_part = json!({"faces": dt_cones, "holes": [], "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": -15.0, "z_max": 0.0}});
    let (uplans, ufacts, _) = plan_faces(
        &uc_part,
        &|| Some((cq_undercut.clone(), "synth_dovetail_undercut".into())),
        Some(&cutters),
        None,
        None,
        &material,
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces undercut");
    let uops = finish_operations(&uplans, &ufacts, &json!({}), None).expect("finish_operations undercut");
    let uc_handoff = sinker_edm_handoff_features_from_ops(&uops, Some("tool_steel"), Some("tool_steel_1_2316"));
    assert_eq!(
        uc_handoff.len(),
        1,
        "genuine 26.6° dovetail undercut must STILL hand off to Sinker EDM: {uops:?}"
    );
    assert_eq!(uc_handoff[0]["kind"].as_str(), Some("blind_undercut"));
}
