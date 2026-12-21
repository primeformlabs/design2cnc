//! Unit & SolidCore B-Rep regression tests for:
//! 1. Small near-90° hole entry chamfers (e.g. 88.122° @ 0.30 mm depth and 88.865° @ 0.50 mm depth,
//!    as on PT-014924 / PT-014925 / PT-014926) matching a standard 90° chamfer mill across
//!    `milling_catalogue`, `machining_plan`, `milling_math_program`, and `face_check`, and sharing
//!    one ready 90° chamfer mill batch on the same setup face.
//! 2. Genuinely non-standard cones (73.74° frustum, 82° SAE countersink, or large/deep 85°
//!    countersink with > 0.05 mm deviation) still NOT falsely snapping.
//! 3. Cones already covered by ready 3D `op80_surface_finish` never leaking an orphan blocked
//!    `op25_countersinks`, including when `step_classifier` emits 0-based `face_ids: [idx]` and
//!    `id: "countersink:<idx>"`.
//! 4. `feature_manufacturability` resolving 0-based countersink `face_ids` and keeping genuinely
//!    face-less blockers when Sinker EDM / as-supplied faces are present.

use d2cnc_milling_cam::face_check::{_countersink_fit, _face_number, countersink_face_names};
use d2cnc_milling_cam::feature_manufacturability::{
    build_feature_manufacturability, FeatureManufacturabilityInput,
};
use d2cnc_milling_cam::milling_catalogue::{
    canonical_countersink_angle, countersink_angle_matches, countersink_cutter,
};
use d2cnc_milling_cam::milling_math_program::MathematicalProgram;
use serde_json::{json, Value};

#[test]
fn near_90_small_chamfers_match_90_deg_mill_and_pass_math_program() {
    assert!(countersink_angle_matches(88.122, Some(0.30), 90.0));
    assert!(countersink_angle_matches(88.865, Some(0.50), 90.0));

    let csk_small = json!({
        "id": "countersink:5",
        "face_ids": [5],
        "diameter": 4.0,
        "countersink_diameter": 4.580645,
        "depth": 0.30,
        "countersink_angle": 88.122,
        "cx": -15.0,
        "cy": 0.0,
        "face_selector": ">Z"
    });
    let csk_large = json!({
        "id": "countersink:22",
        "face_ids": [22],
        "diameter": 10.5,
        "countersink_diameter": 11.4804,
        "depth": 0.50,
        "countersink_angle": 88.865,
        "cx": 0.0,
        "cy": 0.0,
        "face_selector": ">Z"
    });
    assert_eq!(canonical_countersink_angle(&csk_small), 90.0);
    assert_eq!(canonical_countersink_angle(&csk_large), 90.0);
    assert_eq!(countersink_face_names(&csk_small), vec!["F6".to_string()]);
    assert_eq!(_face_number(&json!("countersink:0")).as_deref(), Some("F1"));

    let cutters = vec![json!({
        "id": "cm-16-90",
        "category": "chamfer_mill",
        "diameter_mm": 16.0,
        "tip_diameter_mm": 2.0,
        "tip_angle_deg": 90.0,
        "flute_mm": 10.0,
        "reach_mm": 30.0,
        "source": "owned",
        "owned": true
    })];
    let mixed = countersink_cutter(&json!([csk_small.clone(), csk_large.clone()]), Some(&cutters), None)
        .unwrap()
        .expect("mixed 88.122° + 88.865° batch must match 90° chamfer mill");
    assert_eq!(mixed["id"], json!("cm-16-90"));

    // Verify face_check::_countersink_fit accepts small near-90° entry cone.
    let near_90_face = json!({
        "id": "F6",
        "type": "cone",
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "bbox": {"x_min": -2.29, "x_max": 2.29, "y_min": -2.29, "y_max": 2.29, "z_min": 9.7, "z_max": 10.0},
        "analytic_geometry": {"major_diameter_mm": 4.5806, "minor_diameter_mm": 4.0, "included_angle_deg": 88.122}
    });
    assert!(_countersink_fit(&near_90_face, &json!({"diameter": 4.0}), Some(&cutters)).unwrap());

    // Verify MathematicalProgram::countersink accepts both near-90° items in one op.
    let op = json!({
        "id": "op25_countersinks",
        "operation_type": "countersink",
        "params": {
            "face_selector": ">Z",
            "countersinks": [csk_small, csk_large]
        }
    });
    let plan = json!({
        "stock": {"length": 80.0, "width": 80.0, "height": 12.0, "stock_form": "block"},
        "finished_envelope": {"length": 70.0, "width": 70.0, "height": 10.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 5.0}},
        "operations": [op.clone()]
    });
    let snapshot = json!({
        "tools": [{
            "assembly_id": "CM-16-90",
            "tool_type": "chamfer",
            "diameter_mm": 16.0,
            "tip_diameter_mm": 2.0,
            "tip_angle_deg": 90.0,
            "flute_length_mm": 10.0,
            "reach_mm": 30.0,
            "num_flutes": 2,
            "tool_material": "carbide"
        }]
    });
    let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
    let cutting = json!({"end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.005}});
    let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &[], &machine, &cutting)
        .expect("MathematicalProgram::__init__");
    let built = prog.countersink(&op, None).expect("near-90° chamfers must pass math program");
    assert_eq!(built.len(), 2);
}

#[test]
fn non_standard_and_deep_countersinks_rejected_across_catalogue_face_check_and_math_program() {
    assert!(!countersink_angle_matches(73.74, Some(0.30), 90.0));
    assert!(!countersink_angle_matches(73.74, Some(0.30), 60.0));
    assert!(!countersink_angle_matches(82.0, Some(0.30), 90.0));
    assert!(!countersink_angle_matches(85.0, Some(2.0), 90.0));
    assert!(!countersink_angle_matches(85.0, Some(1.0), 90.0));
    assert!(!countersink_angle_matches(88.122, None, 90.0));

    let cutters = vec![
        json!({
            "id": "cm-16-90", "category": "chamfer_mill",
            "diameter_mm": 16.0, "tip_diameter_mm": 2.0, "tip_angle_deg": 90.0,
            "flute_mm": 10.0, "reach_mm": 30.0, "source": "owned", "owned": true
        }),
        json!({
            "id": "cm-16-60", "category": "chamfer_mill",
            "diameter_mm": 16.0, "tip_diameter_mm": 2.0, "tip_angle_deg": 60.0,
            "flute_mm": 10.0, "reach_mm": 30.0, "source": "owned", "owned": true
        }),
    ];
    let cone_73 = json!({
        "diameter": 11.549,
        "countersink_diameter": 12.468,
        "countersink_angle": 73.74
    });
    let deep_85 = json!({
        "diameter": 6.0,
        "countersink_diameter": 9.665,
        "depth": 2.0,
        "countersink_angle": 85.0
    });
    assert_eq!(canonical_countersink_angle(&cone_73), 73.7);
    assert_eq!(canonical_countersink_angle(&deep_85), 85.0);
    assert!(countersink_cutter(&json!([cone_73]), Some(&cutters), None).unwrap().is_none());
    assert!(countersink_cutter(&json!([deep_85]), Some(&cutters), None).unwrap().is_none());

    let deep_85_face = json!({
        "id": "F8", "type": "cone", "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "bbox": {"x_min": -4.83, "x_max": 4.83, "y_min": -4.83, "y_max": 4.83, "z_min": 8.0, "z_max": 10.0},
        "analytic_geometry": {"major_diameter_mm": 9.665, "minor_diameter_mm": 6.0, "included_angle_deg": 85.0}
    });
    assert!(!_countersink_fit(&deep_85_face, &json!({"diameter": 6.0}), Some(&cutters)).unwrap());

    let plan = json!({
        "stock": {"length": 80.0, "width": 80.0, "height": 12.0, "stock_form": "block"},
        "finished_envelope": {"length": 70.0, "width": 70.0, "height": 10.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 5.0}},
        "operations": []
    });
    let snapshot = json!({
        "tools": [{
            "assembly_id": "CM-16-90",
            "tool_type": "chamfer",
            "diameter_mm": 16.0,
            "tip_diameter_mm": 2.0,
            "tip_angle_deg": 90.0,
            "flute_length_mm": 10.0,
            "reach_mm": 30.0,
            "num_flutes": 2,
            "tool_material": "carbide"
        }]
    });
    let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
    let cutting = json!({"end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.005}});
    let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &[], &machine, &cutting)
        .expect("MathematicalProgram::__init__");
    for (angle, depth, major) in [(73.74, 0.50, 6.75), (85.0, 2.0, 9.665)] {
        let bad_op = json!({
            "id": "op25_bad",
            "operation_type": "countersink",
            "params": {
                "face_selector": ">Z",
                "countersinks": [{
                    "id": "csk-bad",
                    "diameter": 6.0,
                    "countersink_diameter": major,
                    "depth": depth,
                    "countersink_angle": angle,
                    "cx": 0.0,
                    "cy": 0.0,
                    "face_selector": ">Z"
                }]
            }
        });
        let err = prog.countersink(&bad_op, None).expect_err("non-standard cone must be rejected");
        assert!(err.message().contains("differs from the countersink angle"), "unexpected error: {err:?}");
    }
}

#[test]
fn feature_manufacturability_keeps_faceless_blockers_and_resolves_countersink_faces() {
    let geom = json!({
        "faces": [
            {"id": "F6", "type": "cone", "area": 10.0, "center": {"x": 0.0, "y": 0.0, "z": 10.0}},
            {"id": "F13", "type": "torus", "area": 220.0, "center": {"x": 5.0, "y": 0.0, "z": 5.0}}
        ]
    });
    let preview = json!({
        "coverage": {
            "setup_plan": {"setups": [{"rank": 1, "face": ">Z"}]},
            "edm_face_methods": {"F13": "sinker_edm"}
        },
        "process_review": {
            "instances": [{
                "process": "cnc_milling",
                "operations": [
                    {
                        "id": "op25_countersinks",
                        "operation_type": "countersink",
                        "status": "unavailable",
                        "label": "Countersink/chamfer 1 top-access feature",
                        "unavailable_reason": "No chamfer mill for these countersinks that we have or can buy.",
                        "feature_ids": ["countersink:5"],
                        "params": {
                            "face_selector": ">Z",
                            "countersinks": [{"id": "countersink:5", "face_ids": [5]}]
                        }
                    },
                    {
                        "id": "op99_setup_blocker",
                        "operation_type": "milling",
                        "status": "unavailable",
                        "label": "Fixture clearance issue",
                        "unavailable_reason": "Workholding clearance check failed.",
                        "feature_ids": [],
                        "params": {"face_selector": ">Z"}
                    }
                ]
            }]
        },
        "preview_verification": {
            "face_check": {
                "rows": [
                    {"id": "F6", "status": "not_made", "by": "countersink", "operation_id": "op25_countersinks"},
                    {"id": "F13", "status": "made", "by": "sinker_edm"}
                ]
            }
        }
    });
    let res = build_feature_manufacturability(&FeatureManufacturabilityInput {
        preview: &preview,
        part_geometry: &geom,
        change_groups: &[],
        accepted_changes: &json!({}),
        sharp_corners: false,
        edm_slots: false,
        placement_evidence: None,
        cannot_make_message: None,
    });
    assert_eq!(res.summary.cannot_make_count, 2);
    let csk = res.features.iter().find(|f| f.id == "blocked-op25_countersinks").expect("blocked-op25_countersinks");
    assert_eq!(csk.face_ids, vec![5]);
    let faceless = res.features.iter().find(|f| f.id == "blocked-op99_setup_blocker").expect("blocked-op99_setup_blocker");
    assert!(faceless.face_ids.is_empty());
}

#[cfg(feature = "solidcore")]
mod solidcore_tests {
    use super::*;
    use d2cnc_cad::sc_occ::BRepAdaptor::BRepAdaptor_Surface;
    use d2cnc_cad::sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut;
    use d2cnc_cad::sc_occ::BRepGProp::brepgprop;
    use d2cnc_cad::sc_occ::BRepPrimAPI::{
        BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeCylinder,
    };
    use d2cnc_cad::sc_occ::GProp::GProp_GProps;
    use d2cnc_cad::sc_occ::GeomAbs::GeomAbs_SurfaceType;
    use d2cnc_cad::sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer};
    use d2cnc_cad::sc_occ::TopAbs::TopAbs_ShapeEnum;
    use d2cnc_cad::sc_occ::TopExp::TopExp_Explorer;
    use d2cnc_cad::sc_occ::TopoDS::{topods, TopoDS_Shape};
    use d2cnc_cad::sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
    use d2cnc_milling_cam::face_check::face_check;
    use d2cnc_milling_cam::machining_feature_recognition::MachiningFeatureRecognizer;
    use d2cnc_milling_cam::machining_plan::MachiningGeometryPlanBuilder;
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    use d2cnc_milling_cam::milling_catalogue::catalogue_options;
    use d2cnc_milling_cam::milling_hole_methods::OwnedCutters;
    use d2cnc_milling_cam::milling_surface_extraction::{with_step_reads, CqShape, StepReads};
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
                {"id": "H-SM22", "name": "BT40 FMB22 shell mill arbor", "holder_type": "Shell mill arbor", "taper": "BT40", "size": "22", "bore_mm": 22.0, "gauge_length_mm": 60.0, "diameter_mm": 48.0, "quantity": 10}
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
                {"engine_material_key": material_key, "family": family, "properties": {"hardness_hrc": 25}}
            ]
        });
        catalogue_options(&rows, &store, &machines, &materials).expect("catalogue_options")
    }

    fn roundtrip_step_bytes(shape: &TopoDS_Shape, label: &str) -> (Vec<u8>, TopoDS_Shape) {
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
        (step_bytes, imported)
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

    fn build_plan_with_classifier_csks(
        label: &str,
        step_bytes: Vec<u8>,
        shape: &TopoDS_Shape,
        classifier_csks: Option<Vec<Value>>,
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
        let mut cfg = json!({
            "material_family": "stainless",
            "material_grade": "stainless_316l",
            "process": "cnc_milling"
        });
        if let Some(list) = classifier_csks {
            cfg["countersink_source"] = json!("step_classifier");
            cfg["countersink_count"] = json!(list.len());
            cfg["countersink_list"] = Value::Array(list);
        }
        let base = json!({
            "step_sha256": sha,
            "bounding_box": bbox,
            "file_key": format!("{label}.step"),
            "volume": volume_mm3,
            "node_configs": {"__body__": cfg.clone()},
        });
        let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
        let body = json!({
            "id": label,
            "material": "stainless_316l",
            "material_family": "stainless",
            "material_grade": "stainless_316l",
            "process_type": "cnc_milling",
            "selected_configuration": cfg,
            "geometry_data": geometry_data,
        });
        let cutters = catalogue_cutters_bt40("stainless_316l", "stainless");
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

    #[test]
    fn near_90_mixed_entry_chamfers_share_one_ready_90_deg_chamfer_mill_op() {
        // Plate 60x60x10 mm with two through holes on >Z:
        // - Ø4.0 mm hole with 88.122° entry chamfer (depth 0.30 mm, major Ø4.5806 mm)
        // - Ø10.5 mm hole with 88.865° entry chamfer (depth 0.50 mm, major Ø11.4804 mm)
        let mut shape = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(-30.0, -30.0, 0.0),
            &gp_Pnt::new(30.0, 30.0, 10.0),
        )
        .unwrap()
        .Shape()
        .unwrap();

        let ax1 = gp_Ax2::new(&gp_Pnt::new(-15.0, 0.0, -1.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
        let cyl1 = BRepPrimAPI_MakeCylinder::new(&ax1, 2.0, 12.0).unwrap().Shape().unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &cyl1).unwrap().Shape().unwrap();
        let cax1 = gp_Ax2::new(&gp_Pnt::new(-15.0, 0.0, 9.7), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
        let cone1 = BRepPrimAPI_MakeCone::new(&cax1, 2.0, 2.2903225, 0.30).unwrap().Shape().unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &cone1).unwrap().Shape().unwrap();

        let ax2 = gp_Ax2::new(&gp_Pnt::new(10.0, 0.0, -1.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
        let cyl2 = BRepPrimAPI_MakeCylinder::new(&ax2, 5.25, 12.0).unwrap().Shape().unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &cyl2).unwrap().Shape().unwrap();
        let cax2 = gp_Ax2::new(&gp_Pnt::new(10.0, 0.0, 9.5), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
        let cone2 = BRepPrimAPI_MakeCone::new(&cax2, 5.25, 5.7402, 0.50).unwrap().Shape().unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &cone2).unwrap().Shape().unwrap();

        let (step_bytes, imported) = roundtrip_step_bytes(&shape, "near90_plate.step");
        let (mf, _, _) = build_plan_with_classifier_csks("near90_probe", step_bytes.clone(), &imported, None);

        let cones: Vec<&Value> = mf["faces"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|f| f["type"] == "cone")
            .collect();
        assert_eq!(cones.len(), 2, "expected 2 entry cones, got {cones:?}");
        let classifier_csks: Vec<Value> = cones
            .iter()
            .map(|f| {
                let fid_str = f["id"].as_str().unwrap();
                let idx0: i64 = fid_str.trim_start_matches('F').parse::<i64>().unwrap() - 1;
                let ag = &f["analytic_geometry"];
                let minor = ag["minor_diameter_mm"].as_f64().unwrap();
                let major = ag["major_diameter_mm"].as_f64().unwrap();
                let angle = ag["included_angle_deg"].as_f64().unwrap();
                let depth = if minor < 6.0 { 0.30 } else { 0.50 };
                json!({
                    "id": format!("countersink:{idx0}"),
                    "type": "countersink",
                    "source": "step_classifier",
                    "confidence": "exact",
                    "face_ids": [idx0],
                    "diameter": minor,
                    "major_diameter": major,
                    "depth": depth,
                    "angle": angle,
                    "open_side": "+Z",
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "center": f["center"],
                })
            })
            .collect();

        let (_, plan, fc) = build_plan_with_classifier_csks(
            "near90_plate",
            step_bytes,
            &imported,
            Some(classifier_csks),
        );
        let ops = plan["operations"].as_array().unwrap();
        let blocked: Vec<&Value> = ops.iter().filter(|op| op["status"] != "ready").collect();
        assert!(blocked.is_empty(), "expected zero blocked ops, got: {blocked:?}");

        let csk_ops: Vec<&Value> = ops
            .iter()
            .filter(|op| {
                op["operation_type"] == "countersink"
                    && !op["params"]["spot_drill"].as_bool().unwrap_or(false)
            })
            .collect();
        assert_eq!(
            csk_ops.len(),
            1,
            "both 88.122° and 88.865° chamfers on >Z must share one ready 90° chamfer mill batch: {csk_ops:?}"
        );
        assert_eq!(csk_ops[0]["status"], json!("ready"));
        assert!(
            csk_ops[0]["params"]["tool"].is_object(),
            "ready countersink op must carry a selected 90° chamfer mill tool: {:?}",
            csk_ops[0]
        );
        assert_eq!(csk_ops[0]["params"]["tool"]["tip_angle_deg"], json!(90.0));
        let csk_items = csk_ops[0]["params"]["countersinks"].as_array().unwrap();
        assert_eq!(csk_items.len(), 2);
        // Verify 0-based classifier face_ids were normalized to 1-based "F{n}" names.
        for item in csk_items {
            let fids = item["face_ids"].as_array().expect("normalized face_ids");
            assert!(
                fids.iter().all(|v| v.as_str().is_some_and(|s| s.starts_with('F'))),
                "expected normalized F-names, got {fids:?}"
            );
        }
        assert_eq!(fc["status"], json!("made"), "expected 100% made in face_check: {fc}");
    }

    #[test]
    fn non_standard_cone_covered_by_3d_surface_finish_never_leaks_orphan_blocked_countersink() {
        // Plate 60x60x10 mm with a Ø6.0 through hole and a genuinely non-standard 73.74° entry cone.
        // Even when `step_classifier` emits a 0-based `countersink:<idx>` / `face_ids: [idx]` record
        // for this cone, it must route to ready `op80_surface_finish` and emit ZERO `op25_countersinks`.
        let mut shape = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(-30.0, -30.0, 0.0),
            &gp_Pnt::new(30.0, 30.0, 10.0),
        )
        .unwrap()
        .Shape()
        .unwrap();

        let ax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, -1.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
        let cyl = BRepPrimAPI_MakeCylinder::new(&ax, 3.0, 12.0).unwrap().Shape().unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &cyl).unwrap().Shape().unwrap();
        let cone_depth = (5.5 - 3.0) / (73.74_f64 / 2.0).to_radians().tan();
        let cax = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 10.0 - cone_depth), &gp_Dir::new(0.0, 0.0, 1.0).unwrap()).unwrap();
        let cone = BRepPrimAPI_MakeCone::new(&cax, 3.0, 5.5, cone_depth).unwrap().Shape().unwrap();
        shape = BRepAlgoAPI_Cut::new(&shape, &cone).unwrap().Shape().unwrap();

        let (step_bytes, imported) = roundtrip_step_bytes(&shape, "nonstd_cone_plate.step");
        let (mf, _, _) = build_plan_with_classifier_csks("nonstd_probe", step_bytes.clone(), &imported, None);

        let cone_face = mf["faces"]
            .as_array()
            .unwrap()
            .iter()
            .find(|f| f["type"] == "cone")
            .expect("expected 73.74° cone face");
        let fid_str = cone_face["id"].as_str().unwrap();
        let idx0: i64 = fid_str.trim_start_matches('F').parse::<i64>().unwrap() - 1;
        let classifier_csks = vec![json!({
            "id": format!("countersink:{idx0}"),
            "type": "countersink",
            "source": "step_classifier",
            "confidence": "exact",
            "face_ids": [idx0],
            "diameter": 6.0,
            "major_diameter": 11.0,
            "depth": cone_depth,
            "angle": 73.74,
            "open_side": "+Z",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": cone_face["center"],
        })];

        let (_, plan, fc) = build_plan_with_classifier_csks(
            "nonstd_cone_plate",
            step_bytes,
            &imported,
            Some(classifier_csks),
        );
        let ops = plan["operations"].as_array().unwrap();
        let csk_ops: Vec<&Value> = ops
            .iter()
            .filter(|op| {
                op["operation_type"] == "countersink"
                    && !op["params"]["spot_drill"].as_bool().unwrap_or(false)
            })
            .collect();
        assert!(
            csk_ops.is_empty(),
            "73.74° cone covered by ready 3D surface finish must NOT leak an orphan op25_countersinks: {csk_ops:?}"
        );
        let surf_ready = ops.iter().any(|op| {
            op["operation_type"] == "surface_finish"
                && op["status"] == "ready"
                && op["params"]["faces"]
                    .as_array()
                    .is_some_and(|arr| arr.iter().any(|f| f["id"] == fid_str))
        });
        assert!(surf_ready, "expected ready op80_surface_finish covering {fid_str}");
        assert_eq!(fc["status"], json!("made"), "expected 100% made in face_check: {fc}");
    }
}
