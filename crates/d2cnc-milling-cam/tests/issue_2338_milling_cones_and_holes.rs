//! Anonymized SolidCore B-Rep regression tests for GitHub Issue #2338:
//!
//! 1. Coaxial stepped plug (`PT-014539` equivalent): a wide coaxial milled pocket (`Ø54`) enclosing
//!    a central boss (`Ø33`) with a small coaxial blind drilled hole (`Ø6.3 × 8.9 mm`) and a `118°`
//!    drill-point cone (`1.89 mm` deep). `_hole_cone_in` must match the `118°` drill point to the
//!    `Ø6.3` drilled hole (never hijack it onto the `Ø54` outer pocket wall), yielding 100% `made`.
//! 2. Cross-drilled translated post (`PT-013600` equivalent): off-origin (`x = 105 mm`) cylindrical
//!    post with a `Ø8.3` counterbore, a coaxial `Ø6.8` blind hole with a `118°` drill-point cone,
//!    and a transverse `Ø6.3` cross-hole splitting both the `Ø6.8` cylinder and its `118°` cone
//!    into two symmetric crescent lobes. `conical_frustum_features` must evaluate `(point, normal)`
//!    directly at `(u, v)` via `normal_at_uv` (zero `GeomAPI_ProjectPointOnSurf` azimuth drift ->
//!    0 false `"trimmed boundary"` errors), the split `> 270°` blind hole promotes to a real `Ø6.8`
//!    drill op, and `face_check` returns 100% `made`.
//! 3. Countersunk plate (`PT-014309` equivalent): through `Ø9` holes with `90°` countersinks
//!    (`Ø9 -> Ø18.2`) whose cylinder CAD origin sits below the cone. `_through_countersinks` checks
//!    coaxial perpendicular distance + axial adjacency (zero duplicate `through_countersink` holes
//!    or duplicate countersinks), and `face_check` lets a ready `op25_countersinks` handle a
//!    cached/laser-blank `through_countersink` cone without shadowing it behind `hole_faces = Null`.
//! 4. Negative safety controls:
//!    - Genuine external trimmed conical frustum MUST still emit `"trimmed boundary"` review error.
//!    - Un-drillable blind hole (`missing_tool`) MUST still fail `face_check` on both cylinder and
//!      `118°` drill-point cone.
//!    - Narrow non-drill `60°` tapered bore cone MUST NOT be credited to a twist drill as `"point"`.
//!    - Truncated `118°` coaxial cone without an intersecting cross-hole MUST NOT be promoted.
//!    - Unready / missing-tool `op25_countersinks` MUST still fail `face_check`.

#![cfg(feature = "solidcore")]

use d2cnc_cad::sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use d2cnc_cad::sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
use d2cnc_cad::sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use d2cnc_cad::sc_occ::BRepGProp::brepgprop;
use d2cnc_cad::sc_occ::BRepPrimAPI::{
    BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol,
};
use d2cnc_cad::sc_occ::GProp::GProp_GProps;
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
use d2cnc_milling_cam::milling_surface_extraction::{
    conical_frustum_features, with_step_reads, CqShape, StepReads,
};
use d2cnc_milling_math::DEFAULT_MACHINING_PLAN_VERSION;
use serde_json::{json, Value};
use std::rc::Rc;
use std::sync::{Arc, Once};

fn init_stock_engine() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        d2cnc_milling_cam::cnc_stock::set_planning_engine(Some(Arc::new(|_, _, _| Ok(None))));
    });
}

fn catalogue_cutters_bt40(material_key: &str, family: &str) -> Vec<Value> {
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

    let mut couplings = Vec::new();
    for s in 1..=13 {
        couplings.push(json!({
            "id": format!("C-ER20-{s}"),
            "category": "collet",
            "system": "ER20",
            "size_mm": s as f64,
            "quantity": 10
        }));
    }
    for s in 2..=20 {
        couplings.push(json!({
            "id": format!("C-ER32-{s}"),
            "category": "collet",
            "system": "ER32",
            "size_mm": s as f64,
            "quantity": 10
        }));
    }
    let store = json!({
        "cutters": [],
        "holders": [
            {"id": "H-ER32", "name": "BT40 ER32 collet chuck", "holder_type": "ER collet chuck", "taper": "BT40", "size": "ER32", "range_min_mm": 2.0, "range_max_mm": 20.0, "gauge_length_mm": 70.0, "diameter_mm": 50.0, "quantity": 10},
            {"id": "H-ER20", "name": "BT40 ER20 collet chuck", "holder_type": "ER collet chuck", "taper": "BT40", "size": "ER20", "range_min_mm": 1.0, "range_max_mm": 13.0, "gauge_length_mm": 70.0, "diameter_mm": 34.0, "quantity": 10},
            {"id": "H-SM22", "name": "BT40 FMB22 shell mill arbor", "holder_type": "Shell mill arbor", "taper": "BT40", "size": "22", "bore_mm": 22.0, "gauge_length_mm": 60.0, "diameter_mm": 48.0, "quantity": 10},
            {"id": "H-SM27", "name": "BT40 FMB27 shell mill arbor", "holder_type": "Shell mill arbor", "taper": "BT40", "size": "27", "bore_mm": 27.0, "gauge_length_mm": 60.0, "diameter_mm": 55.0, "quantity": 10},
            {"id": "H-SL20", "name": "BT40 SLA20 side lock", "holder_type": "Side lock", "taper": "BT40", "size": "20", "bore_mm": 20.0, "gauge_length_mm": 70.0, "diameter_mm": 52.0, "quantity": 10}
        ],
        "couplings": couplings,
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
            {"engine_material_key": material_key, "family": family, "properties": {"hardness_hrc": 30}}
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

fn run_full_plan(
    label: &str,
    step_bytes: Vec<u8>,
    shape: &TopoDS_Shape,
    material_key: &str,
    family: &str,
    cutters_override: Option<Vec<Value>>,
) -> (Value, Value, Value) {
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
    let volume_mm3 = vprops.Mass();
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
        "volume": volume_mm3,
    });
    let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
    let body = json!({
        "id": label,
        "material": material_key,
        "material_family": family,
        "material_grade": material_key,
        "process_type": "cnc_milling",
        "selected_configuration": {
            "material_family": family,
            "material_grade": material_key,
            "process": "cnc_milling"
        },
        "geometry_data": geometry_data,
    });
    let cutters = cutters_override.unwrap_or_else(|| catalogue_cutters_bt40(material_key, family));
    let owned = OwnedCutters::__init__(cutters.clone(), None, None);
    let bytes_a = Arc::<[u8]>::from(step_bytes);
    let bytes_b = Arc::clone(&bytes_a);
    let reads = StepReads {
        private_artifact: Rc::new(move |_k: &str, _r: &str| Ok(bytes_a.to_vec())),
        part_step_contents: Rc::new(move |_f: &Value, _n: &str| Ok(bytes_b.to_vec())),
    };
    let plan = with_step_reads(Some(reads), || {
        MachiningGeometryPlanBuilder.build(&body, None, Some(&owned), "test")
    })
    .expect("build milling plan");
    let plan_val = plan.to_dict();
    let mut part_for_check = mf.clone();
    part_for_check["bounding_box"] = bbox;
    part_for_check["volume"] = json!(volume_mm3);
    let fc = face_check(&part_for_check, &plan_val, Some(cutters.as_slice()), None).expect("face_check");
    (mf, plan_val, fc)
}

/// Revolve a closed XZ polygon `(r, z)` around the Z axis through `x_center`.
fn revolve_rz_profile(x_center: f64, pts: &[(f64, f64)]) -> TopoDS_Shape {
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for i in 0..pts.len() {
        let (r0, z0) = pts[i];
        let (r1, z1) = pts[(i + 1) % pts.len()];
        let e = BRepBuilderAPI_MakeEdge::from_pnts(
            &gp_Pnt::new(x_center + r0, 0.0, z0),
            &gp_Pnt::new(x_center + r1, 0.0, z1),
        )
        .unwrap()
        .Edge()
        .unwrap();
        wire_mk.Add(&e).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let face = BRepBuilderAPI_MakeFace::from_wire(&wire, true)
        .unwrap()
        .Face()
        .unwrap();
    let axis = gp_Ax1::new(
        &gp_Pnt::new(x_center, 0.0, 0.0),
        &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
    );
    BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap()
}

/// Build an anonymized stepped plug with coaxial Ø54 annular pocket, central boss, and coaxial
/// Ø6.3 × 8.9 mm blind drilled hole with 118° drill-point cone (`PT-014539` equivalent).
fn build_stepped_plug_with_blind_drill_cone(cone_half_angle_deg: f64) -> TopoDS_Shape {
    let r_hole = 3.15_f64;
    let tip_depth = r_hole / cone_half_angle_deg.to_radians().tan();
    let z_cyl_bot = 24.3_f64;
    let z_apex = z_cyl_bot - tip_depth;
    let profile = [
        (0.0, -24.7),
        (20.0, -24.7),
        (20.0, 5.3),
        (32.7, 5.3),
        (32.7, 30.3),
        (29.2, 33.8),
        (27.0, 33.8),
        (27.0, 14.6),
        (16.7, 14.6),
        (16.7, 31.2),
        (15.7, 32.2),
        (9.0, 32.2),
        (9.0, 33.2),
        (r_hole, 33.2),
        (r_hole, z_cyl_bot),
        (0.0, z_apex),
    ];
    revolve_rz_profile(0.0, &profile)
}

#[test]
fn issue_2338_version_bumps() {
    assert_eq!(PLAN_VERSION, "machining-geometry-plan-v36");
    assert_eq!(DEFAULT_MACHINING_PLAN_VERSION, "2026-12-17.rc88");
}

/// 1. `PT-014539` anonymized B-Rep: coaxial Ø6.3 blind hole + 118° drill-point cone inside a
///    coaxial Ø54 annular pocket must be 100% `made` (cone matched to the Ø6.3 drill op, never
///    hijacked onto the Ø54 outer pocket wall).
#[test]
fn issue_2338_coaxial_blind_drill_point_cone_inside_wider_pocket_is_made() {
    let shape = build_stepped_plug_with_blind_drill_cone(59.0);
    let (step_bytes, imported, _cq) = roundtrip_step_bytes(&shape, "issue2338_stepped_plug");
    let (_mf, plan, fc) = run_full_plan(
        "issue2338_stepped_plug",
        step_bytes,
        &imported,
        "stainless_304",
        "stainless",
        None,
    );

    assert_eq!(
        fc["status"],
        json!("made"),
        "expected 100% made on coaxial stepped plug with Ø6.3 118° blind hole, not_made={:?}",
        fc["rows"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|r| r["status"] != "made")
            .collect::<Vec<_>>()
    );
    let drill_op_id = plan["operations"]
        .as_array()
        .unwrap()
        .iter()
        .find(|op| op["operation_type"] == "drill")
        .and_then(|op| op["id"].as_str())
        .expect("expected ready drill op for Ø6.3 hole");
    let cone_hole_rows: Vec<&Value> = fc["rows"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|r| r["type"] == "cone" && r["by"] == "hole")
        .collect();
    assert_eq!(cone_hole_rows.len(), 1, "expected 1 drill-point cone row: {cone_hole_rows:?}");
    assert_eq!(cone_hole_rows[0]["status"], json!("made"));
    assert_eq!(cone_hole_rows[0]["operation_id"], json!(drill_op_id));
}

/// 2. `PT-013600` anonymized B-Rep: off-origin (`x = 105 mm`) post with Ø8.3 counterbore, Ø6.8
///    blind drilled hole + 118° drill-point cone intersected by a Ø6.3 transverse cross-hole
///    splitting both cylinder and cone into two symmetric crescent lobes.
#[test]
fn issue_2338_cross_drilled_translated_post_internal_cone_lobes_and_split_blind_drill() {
    let x_off = 105.0_f64;
    let r_bore = 3.4_f64; // Ø6.8
    let z_cyl_bot = -3.75_f64;
    let tip_depth = r_bore / 59.0_f64.to_radians().tan();
    let z_apex = z_cyl_bot - tip_depth;
    let profile = [
        (0.0, -13.0),
        (8.0, -13.0),
        (8.0, 15.0),
        (4.15, 15.0),
        (4.15, 0.0),
        (r_bore, 0.0),
        (r_bore, z_cyl_bot),
        (0.0, z_apex),
    ];
    let blank = revolve_rz_profile(x_off, &profile);
    let cross_ax = gp_Ax2::new(
        &gp_Pnt::new(x_off - 10.0, 0.0, -3.0),
        &gp_Dir::new(1.0, 0.0, 0.0).unwrap(),
    )
    .unwrap();
    let cross_cyl = BRepPrimAPI_MakeCylinder::new(&cross_ax, 3.15, 20.0)
        .unwrap()
        .Shape()
        .unwrap();
    let cut = BRepAlgoAPI_Cut::new(&blank, &cross_cyl)
        .unwrap()
        .Shape()
        .unwrap();

    let (step_bytes, imported, cq) = roundtrip_step_bytes(&cut, "issue2338_cross_drilled_post");
    let frustums = conical_frustum_features(&cq).expect("conical_frustum_features");
    assert!(
        frustums.is_empty(),
        "internal 118° drill-point cone lobes must never be misclassified as external trimmed frustums: {frustums:?}"
    );

    let (_mf, plan, fc) = run_full_plan(
        "issue2338_cross_drilled_post",
        step_bytes,
        &imported,
        "aluminum_6082",
        "aluminum",
        None,
    );

    let lims = plan["limitations"].as_array().cloned().unwrap_or_default();
    assert!(
        !lims.iter().any(|l| l.as_str().unwrap_or("").contains("trimmed boundary")),
        "unexpected trimmed boundary limitation: {lims:?}"
    );
    let drill_op = plan["operations"]
        .as_array()
        .unwrap()
        .iter()
        .find(|op| op["operation_type"] == "drill" && op["status"] == "ready")
        .expect("expected split Ø6.8 blind bore to promote to a ready drill operation");
    let hole0 = &drill_op["params"]["holes"][0];
    assert!((hole0["diameter"].as_f64().unwrap() - 6.8).abs() <= 0.05);
    assert!(
        hole0["cut"]["reach_mm"].as_f64().unwrap() >= 18.7,
        "drill reach must span top face z=15 down to z=-3.75: {hole0}"
    );
    assert_eq!(
        fc["status"],
        json!("made"),
        "expected 100% made on cross-drilled post, not_made={:?}",
        fc["rows"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|r| r["status"] != "made")
            .collect::<Vec<_>>()
    );
    let cone_rows: Vec<&Value> = fc["rows"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|r| r["type"] == "cone")
        .collect();
    assert_eq!(cone_rows.len(), 2, "expected 2 split drill-point cone lobes: {cone_rows:?}");
    for r in cone_rows {
        assert_eq!(r["status"], json!("made"));
        assert_eq!(r["by"], json!("hole"));
        assert_eq!(r["operation_id"], drill_op["id"]);
    }
}

/// 3. `PT-014309` anonymized B-Rep: steel plate with through Ø9 holes + 90° countersinks
///    (`Ø9 -> Ø18.2`) whose cylinder CAD origin sits below the plate (`z = -1.0`).
///    Also verifies that legacy/laser-blank cached `through_countersink` records where
///    `hole_faces[cone] = Null` are handled by a ready `op25_countersinks` without shadowing.
#[test]
fn issue_2338_countersunk_plate_no_duplicate_through_csk_and_no_face_check_shadowing() {
    let plate = BRepPrimAPI_MakeBox::from_pnts(
        &gp_Pnt::new(-40.0, -30.0, 0.0),
        &gp_Pnt::new(40.0, 30.0, 10.0),
    )
    .unwrap()
    .Shape()
    .unwrap();
    // Cut through cylinder starting at z = -1.0 (so CAD axis_origin_mm is below the cone)
    // plus 90° countersink from z = 0..4.6 (minor Ø9 -> major Ø18.2).
    let cyl_ax = gp_Ax2::new(
        &gp_Pnt::new(-20.0, 0.0, -1.0),
        &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
    )
    .unwrap();
    let cyl = BRepPrimAPI_MakeCylinder::new(&cyl_ax, 4.5, 12.0)
        .unwrap()
        .Shape()
        .unwrap();
    let after_cyl = BRepAlgoAPI_Cut::new(&plate, &cyl).unwrap().Shape().unwrap();
    let cone_ax = gp_Ax2::new(
        &gp_Pnt::new(-20.0, 0.0, 0.0),
        &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
    )
    .unwrap();
    let cone = BRepPrimAPI_MakeCone::new(&cone_ax, 9.1, 4.5, 4.6)
        .unwrap()
        .Shape()
        .unwrap();
    let part = BRepAlgoAPI_Cut::new(&after_cyl, &cone).unwrap().Shape().unwrap();

    let (step_bytes, imported, _cq) = roundtrip_step_bytes(&part, "issue2338_csk_plate");
    let (mf, plan, fc) = run_full_plan(
        "issue2338_csk_plate",
        step_bytes,
        &imported,
        "steel_4140",
        "steel",
        None,
    );

    let through_csk_holes: Vec<&Value> = mf["holes"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|h| h["source"] == "through_countersink")
        .collect();
    assert!(
        through_csk_holes.is_empty(),
        "countersink on existing Ø9 cylindrical barrel must not emit duplicate through_countersink hole: {through_csk_holes:?}"
    );
    let csk_op = plan["operations"]
        .as_array()
        .unwrap()
        .iter()
        .find(|op| op["operation_type"] == "countersink" && op["status"] == "ready")
        .expect("expected ready countersink op");
    assert_eq!(
        csk_op["params"]["countersinks"].as_array().unwrap().len(),
        1,
        "expected exactly 1 countersink (no duplication): {csk_op}"
    );
    assert_eq!(fc["status"], json!("made"), "expected 100% made on countersunk plate: {fc}");

    // Legacy / laser-blank cached analysis regression: `part["holes"]` still carries
    // `source: "through_countersink"` on the cone face with NO milling drill op (laser cut the
    // through bore), while `op25_countersinks` IS ready. `face_check` must credit `op25_countersinks`.
    let synthetic_part = json!({
        "bounding_box": {"x_min": -40.0, "x_max": 40.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 10.0},
        "faces": [
            {"id": "F29", "type": "cone", "material_side": "internal", "axis": {"x": 0.0, "y": 0.0, "z": -1.0},
             "center": {"x": -20.0, "y": 0.0, "z": 0.0},
             "analytic_geometry": {"minor_diameter_mm": 9.0, "major_diameter_mm": 18.2, "included_angle_deg": 90.0},
             "bbox": {"x_min": -29.1, "x_max": -10.9, "y_min": -9.1, "y_max": 9.1, "z_min": 0.0, "z_max": 4.6}}
        ],
        "holes": [
            {"id": "F29", "feature_id": "F29", "face_id": "F29", "source_face_ids": ["F29"],
             "diameter": 9.0, "depth": 4.6, "source": "through_countersink",
             "axis": {"x": 0.0, "y": 0.0, "z": -1.0}, "center": {"x": -20.0, "y": 0.0, "z": 2.3}}
        ],
        "countersinks": [
            {"id": "countersink-face-29", "linked_hole_id": "F29", "face_ids": ["F29"],
             "diameter": 9.0, "major_diameter": 18.2, "angle": 90.0}
        ]
    });
    let ready_csk_plan = json!({
        "operations": [{
            "id": "op25_countersinks",
            "operation_type": "countersink",
            "status": "ready",
            "params": {
                "tool": {"id": "spot_drill:20-90", "diameter_mm": 20.0, "angle_deg": 90.0},
                "countersinks": [{"id": "countersink-face-29", "hole_id": "F29", "face_ids": ["F29"],
                                  "diameter": 9.0, "countersink_diameter": 18.2, "countersink_angle": 90.0}]
            }
        }]
    });
    let cached_fc = face_check(&synthetic_part, &ready_csk_plan, None::<&[Value]>, None).unwrap();
    let f29 = &cached_fc["rows"][0];
    assert_eq!(f29["status"], json!("made"), "ready countersink must not be shadowed: {f29}");
    assert_eq!(f29["by"], json!("countersink"));
    assert_eq!(f29["operation_id"], json!("op25_countersinks"));

    // Negative control 4e: if `op25_countersinks` has NO tool / is not ready, MUST still fail!
    let unready_csk_plan = json!({
        "operations": [{
            "id": "op25_countersinks",
            "operation_type": "countersink",
            "status": "unavailable",
            "params": {
                "tool": null,
                "countersinks": [{"id": "countersink-face-29", "hole_id": "F29", "face_ids": ["F29"],
                                  "diameter": 9.0, "countersink_diameter": 18.2, "countersink_angle": 90.0}]
            }
        }]
    });
    let fail_fc = face_check(&synthetic_part, &unready_csk_plan, None::<&[Value]>, None).unwrap();
    assert_eq!(
        fail_fc["rows"][0]["status"],
        json!("not_made"),
        "missing-tool countersink must still fail face_check"
    );
}

/// 4a. Negative safety control: a genuine EXTERNAL trimmed conical frustum (cut by a side slot /
///     cross-hole so its outer wire contains non-circle BSPLINE edges) MUST still have `dot > 0`
///     and MUST still emit `"The conical surface has a trimmed boundary..."` for engineering review.
#[test]
fn issue_2338_negative_external_trimmed_conical_frustum_still_requires_review() {
    let base_ax = gp_Ax2::new(
        &gp_Pnt::new(105.0, 0.0, 0.0),
        &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
    )
    .unwrap();
    let frustum = BRepPrimAPI_MakeCone::new(&base_ax, 15.0, 8.0, 12.0)
        .unwrap()
        .Shape()
        .unwrap();
    let notch = BRepPrimAPI_MakeBox::from_pnts(
        &gp_Pnt::new(108.0, -5.0, 2.0),
        &gp_Pnt::new(125.0, 5.0, 14.0),
    )
    .unwrap()
    .Shape()
    .unwrap();
    let trimmed = BRepAlgoAPI_Cut::new(&frustum, &notch).unwrap().Shape().unwrap();
    let (_bytes, _imported, cq) = roundtrip_step_bytes(&trimmed, "issue2338_ext_trimmed_cone");
    let frustums = conical_frustum_features(&cq).expect("conical_frustum_features");
    assert!(
        frustums.iter().any(|f| {
            f["type"] == "surface_unavailable"
                && f["unavailable_reason"]
                    .as_str()
                    .unwrap_or("")
                    .contains("trimmed boundary")
        }),
        "genuine external trimmed cone MUST still require engineering review: {frustums:?}"
    );
}

/// 4b & 4c. Negative safety controls:
///  - Without a drill/end-mill capable of Ø6.3, BOTH the Ø6.3 blind hole AND its 118° drill-point
///    cone MUST fail `face_check` (`not_made`).
///  - A narrow non-drill 60° tapered internal cone (`half_angle = 30°`) at the bottom of a Ø6.3
///    bore MUST NOT be credited to the twist drill as `"point"`.
#[test]
fn issue_2338_negative_missing_tool_and_non_drill_60deg_cone_still_blocked() {
    // 4b: Remove all Ø6.3 drills and <= Ø5.04 end mills so Ø6.3 blind hole cannot be made.
    let shape_118 = build_stepped_plug_with_blind_drill_cone(59.0);
    let (step_bytes, imported, _cq) = roundtrip_step_bytes(&shape_118, "issue2338_missing_drill");
    let filtered_cutters: Vec<Value> = catalogue_cutters_bt40("stainless_304", "stainless")
        .into_iter()
        .filter(|c| {
            let cat = c["category"].as_str().unwrap_or("");
            let d = c["diameter_mm"].as_f64().unwrap_or(0.0);
            if cat == "drill_bit" && (d - 6.3).abs() < 0.2 {
                return false;
            }
            if cat == "end_mill" && d <= 5.5 {
                return false;
            }
            true
        })
        .collect();
    let (_mf, _plan, fc) = run_full_plan(
        "issue2338_missing_drill",
        step_bytes,
        &imported,
        "stainless_304",
        "stainless",
        Some(filtered_cutters),
    );
    assert_eq!(fc["status"], json!("not_made"));
    let cone_hole = fc["rows"]
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["type"] == "cone" && r["by"] == "hole")
        .expect("expected 118° cone row linked to Ø6.3 hole");
    assert_eq!(
        cone_hole["status"],
        json!("not_made"),
        "118° drill-point cone must fail when Ø6.3 hole has no tool: {cone_hole}"
    );

    // 4c: 60° narrow tapered bottom cone (half-angle = 30°) is NOT a standard drill point.
    let shape_60 = build_stepped_plug_with_blind_drill_cone(30.0);
    let (step_bytes_60, imported_60, _cq_60) =
        roundtrip_step_bytes(&shape_60, "issue2338_60deg_nozzle_cone");
    let (_mf60, _plan60, fc60) = run_full_plan(
        "issue2338_60deg_nozzle_cone",
        step_bytes_60,
        &imported_60,
        "stainless_304",
        "stainless",
        None,
    );
    assert!(
        !fc60["rows"]
            .as_array()
            .unwrap()
            .iter()
            .any(|r| r["type"] == "cone" && r["by"] == "hole" && r["status"] == "made"),
        "60° narrow tapered bottom cone must NEVER be falsely marked made by a twist drill: {:?}",
        fc60["rows"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|r| r["type"] == "cone")
            .collect::<Vec<_>>()
    );
}

/// 4d. Negative safety control: a truncated 118° internal cone (`minor_d = 3.5 mm`) at the bottom
///     of a partial groove WITHOUT any transverse cross-hole removing the apex MUST NOT be
///     promoted to a blind drilled hole.
#[test]
fn issue_2338_negative_truncated_cone_without_cross_hole_not_promoted() {
    init_stock_engine();
    let faces = json!([
        {"id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 15.0, "area": 1000.0,
         "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -10.0, "y_max": 10.0, "z_min": 15.0, "z_max": 15.0}},
        {"id": "F2", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": -10.0, "area": 1000.0,
         "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -10.0, "y_max": 10.0, "z_min": -10.0, "z_max": -10.0}},
        {"id": "F7", "type": "cylinder", "material_side": "internal", "angular_span_deg": 290.0,
         "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -3.75},
         "analytic_geometry": {"radius_mm": 3.4, "axis_origin_mm": [0.0, 0.0, -3.75], "axial_range_mm": [-3.75, 0.0]},
         "bbox": {"x_min": -3.4, "x_max": 3.4, "y_min": -3.4, "y_max": 3.4, "z_min": -3.75, "z_max": 0.0}},
        {"id": "F8", "type": "cone", "material_side": "internal", "angular_span_deg": 290.0,
         "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -5.79},
         "analytic_geometry": {"included_angle_deg": 118.0, "minor_diameter_mm": 3.5, "major_diameter_mm": 6.8, "open_direction": [0.0, 0.0, 1.0]},
         "bbox": {"x_min": -3.4, "x_max": 3.4, "y_min": -3.4, "y_max": 3.4, "z_min": -4.74, "z_max": -3.75}}
    ]);
    let analysis = json!({
        "bounding_box": {"x_min": -10.0, "x_max": 10.0, "y_min": -10.0, "y_max": 10.0, "z_min": -10.0, "z_max": 15.0},
        "faces": faces,
        "holes": [],
        "countersinks": [],
        "machining_features": {
            "faces": faces,
            "holes": [],
            "cylindrical_grooves": [{
                "id": "groove-group-1",
                "source_face_id": "F7",
                "source_face_ids": ["F7"],
                "diameter": 6.8,
                "depth": 3.75,
                "angular_span_deg": 290.0,
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                "center": {"x": 0.0, "y": 0.0, "z": -3.75}
            }]
        }
    });
    let sha = json!("sha-neg-trunc");
    let rec = part_record(&Value::Null, &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let base = json!({"step_sha256": sha, "bounding_box": analysis["bounding_box"]});
    let body = json!({
        "id": "neg-trunc",
        "material": "aluminum_6082",
        "material_family": "aluminum",
        "material_grade": "aluminum_6082",
        "process_type": "cnc_milling",
        "selected_configuration": {"material_family": "aluminum", "material_grade": "aluminum_6082", "process": "cnc_milling"},
        "geometry_data": with_part_record(&base, &rec, Some(true)).unwrap(),
    });
    let cutters = OwnedCutters::__init__(catalogue_cutters_bt40("aluminum_6082", "aluminum"), None, None);
    let plan = MachiningGeometryPlanBuilder
        .build(&body, None, Some(&cutters), "")
        .unwrap();
    assert!(
        !plan.operations.iter().any(|op| op.operation_type == "drill" && op.feature_ids.contains(&"F7".to_string())),
        "truncated 118° cone without an intersecting cross-hole at its apex must NOT promote to a blind drill op: {:?}",
        plan.operations.iter().map(|o| (&o.id, &o.operation_type, &o.feature_ids)).collect::<Vec<_>>()
    );
}
