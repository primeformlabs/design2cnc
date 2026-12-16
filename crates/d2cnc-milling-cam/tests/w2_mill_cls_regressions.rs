//! Regression tests for w2-mill-cls fixes:
//! - #2318 (PT-013009 backing_bar): milling CAM Sinker EDM handoff skips classifier sinker_edm
//!   features whose faces are already covered by ready CNC milling ops.
//! - #2320 (PT-013105 draw_rod): two-sided drilling of deep through-holes (Z and side axes)
//!   with clean midpoint overlap + split coaxial face credit in `face_check`.
//! - #2321 (PT-013120 thread_guard): open semi-cylindrical grooves approached straight down from
//!   their unobstructed open cardinal face (`groove_open_side`) with a ball-nose end mill.
//! - #2322 (PT-013166): two R0.6 external-boss wall-to-floor fillets + 2.43 x 1.30 mm flat-bottomed
//!   face O-ring groove in POM-C pass `face_check` and milling planning cleanly.
//! - #2323 (PT-012618): per-node bounding box fallback (`powder_geometry.nodes[node_id]` even when
//!   `exact == false`, and `part_sizes.parts[node_id]`) for blank/stock sizing while keeping
//!   `server_piece_volume` strictly gated on `exact == true`.

use d2cnc_milling_cam::cutting_data_model::{
    milling_hole_seconds, piece_bounding_box, server_piece_box, server_piece_volume,
};
use d2cnc_milling_cam::face_check::{_cylinder_row_with_dims, face_check};
use d2cnc_milling_cam::hooks::{register_hooks, MillingCamHooks};
use d2cnc_milling_cam::machining_plan::{
    MachiningGeometryPlan, MachiningGeometryPlanBuilder, MachiningPlanOperation, PLAN_VERSION,
};
use d2cnc_milling_cam::machining_route_plan::edm_handover_plan;
use d2cnc_milling_cam::milling_hole_methods::OwnedCutters;
use d2cnc_milling_cam::milling_math_program::MathematicalProgram;
use d2cnc_milling_cam::milling_setup_plan::{groove_open_approach, groove_open_side};
use d2cnc_milling_cam::milling_surface_extraction::CqShape;
use d2cnc_milling_cam::milling_surface_finish::{
    finish_operations, is_horizontal_wall_to_floor_torus_fillet, plan_faces,
    sinker_edm_handoff_features_from_ops, surface_facts, Samples,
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
use sc_py::{IndexMap, ScResult, Value};
use serde_json::json;
use std::collections::HashSet;

struct TestEdmHooks;

impl MillingCamHooks for TestEdmHooks {
    fn route_edm_features(
        &self,
        _geometry: &Value,
        _node_id: Option<&str>,
        config: Option<&Value>,
    ) -> ScResult<Vec<Value>> {
        let Some(cfg) = config else {
            return Ok(vec![]);
        };
        Ok(cfg
            .get("_test_edm_features")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default())
    }

    fn edm_face_methods(&self, features: &[Value]) -> IndexMap<String, String> {
        let mut out = IndexMap::new();
        for feat in features {
            let method = feat
                .get("method")
                .and_then(Value::as_str)
                .unwrap_or("wire_edm")
                .to_string();
            if let Some(fids) = feat.get("face_ids").and_then(Value::as_array) {
                for f in fids {
                    if let Some(id) = f.as_i64().filter(|&n| n >= 0) {
                        out.insert(format!("F{}", id + 1), method.clone());
                    }
                }
            }
        }
        out
    }
}

static TEST_HOOKS: TestEdmHooks = TestEdmHooks;

fn ensure_test_hooks() {
    static INIT: std::sync::Once = std::sync::Once::new();
    INIT.call_once(|| {
        let _ = register_hooks(&TEST_HOOKS);
        d2cnc_milling_cam::cnc_stock::set_planning_engine(Some(std::sync::Arc::new(|_, _, _| Ok(None))));
    });
}

fn body_with_analysis(id: &str, family: &str, grade: &str, analysis: Value) -> Value {
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    let sha = json!("test-sha256");
    let rec = part_record(&json!({}), &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let base = json!({"step_sha256": sha, "bounding_box": analysis["bounding_box"]});
    let geometry_data = with_part_record(&base, &rec, Some(true)).unwrap();
    json!({
        "id": id,
        "material": family,
        "material_family": family,
        "material_grade": grade,
        "process_type": "cnc_milling",
        "selected_configuration": {"material_family": family, "material_grade": grade, "process": "cnc_milling"},
        "geometry_data": geometry_data
    })
}

#[test]
fn plan_version_bumped_to_v33() {
    assert_eq!(PLAN_VERSION, "machining-geometry-plan-v33");
}

#[test]
fn issue_2318_sinker_edm_handoff_skips_feature_covered_by_ready_milling_slot() {
    ensure_test_hooks();

    // Reproduces PT-013009 (backing_bar): op17_structured_slot_01 is ready and mills F9/F10/F11.
    // A stale/classifier sinker_edm `blind_keyway` feature on face_ids [8, 9, 10] (F9/F10/F11)
    // must NOT be copied into `coverage.sinker_edm_handoff_features`.
    let body = json!({
        "id": "pt013009",
        "geometry_data": {
            "machining_part_analysis": {
                "node_id": "0.0",
                "analysis": {
                    "faces": [],
                    "slots": [
                        {
                            "id": "slot-F9",
                            "boundary_check": {
                                "wall_face_ids": ["F10", "F11"]
                            }
                        }
                    ]
                }
            }
        }
    });
    let mut plan = MachiningGeometryPlan::new(
        "ready",
        "Ready",
        "pt013009",
        json!("0.0"),
        json!({"length": 60.0, "width": 20.0, "height": 10.0}),
        json!({"length": 56.0, "width": 16.0, "height": 8.0}),
        vec![],
    );
    let mut slot_op = MachiningPlanOperation::new(
        "op17_structured_slot_01",
        19,
        "slot_mill",
        "Mill 18 x 3 mm slot",
        "Ready structured blind obround slot.",
        json!({
            "face_selector": ">Z",
            "width": 3.0,
            "length": 18.0,
            "depth": 0.976,
            "source_face_ids": ["F9", "F10", "F11"]
        }),
    );
    slot_op.feature_ids = vec!["slot-F9".into()];
    plan.operations = vec![
        MachiningPlanOperation::new(
            "op10_datum_face",
            10,
            "face_mill",
            "Face top",
            "Datum face",
            json!({"face_selector": ">Z", "depth": 0.5}),
        ),
        slot_op,
    ];

    let cfg = json!({
        "process": "cnc_milling",
        "material_family": "steel",
        "material_grade": "EN8",
        "_available_edm_methods": ["sinker_edm", "wire_edm"],
        "_test_edm_features": [
            {
                "feature_id": "edm-1",
                "kind": "keyway",
                "method": "sinker_edm",
                "through": false,
                "burn_volume_mm3": 48.0,
                "face_ids": [8, 9, 10],
                "binding_limit": {"rule": "blind_keyway", "value": 0.976}
            }
        ]
    });

    let handed = edm_handover_plan(&body, Some("0.0"), &cfg, plan.clone()).unwrap();
    assert!(
        handed.coverage.get("sinker_edm_handoff_features").is_none(),
        "ready op17_structured_slot_01 already mills F9/F10/F11 so sinker_edm_handoff_features must be omitted: {:?}",
        handed.coverage
    );
    assert!(
        handed.coverage.get("sinker_edm_burn_volume_mm3").is_none(),
        "no sinker EDM burn volume should be credited when milling covers all feature faces"
    );

    // Contrast: a genuine uncovered blind keyway (face_ids [14, 15] -> F15/F16, NOT covered by ready milling)
    // MUST still be handed off to Sinker EDM.
    let cfg_uncovered = json!({
        "process": "cnc_milling",
        "material_family": "steel",
        "material_grade": "EN8",
        "_available_edm_methods": ["sinker_edm", "wire_edm"],
        "_test_edm_features": [
            {
                "feature_id": "edm-2",
                "kind": "keyway",
                "method": "sinker_edm",
                "through": false,
                "burn_volume_mm3": 120.0,
                "face_ids": [14, 15],
                "binding_limit": {"rule": "blind_keyway", "value": 12.0}
            }
        ]
    });
    let handed_uncovered = edm_handover_plan(&body, Some("0.0"), &cfg_uncovered, plan).unwrap();
    let handoff = handed_uncovered
        .coverage
        .get("sinker_edm_handoff_features")
        .and_then(Value::as_array)
        .expect("uncovered blind_keyway must still hand off to sinker_edm");
    assert_eq!(handoff.len(), 1);
    assert_eq!(handoff[0]["feature_id"], json!("edm-2"));
}

#[test]
fn issue_2320_two_sided_drilling_deep_through_bore_z_and_side_with_split_faces() {
    ensure_test_hooks();

    // Long-series Ø5.0 mm drill: 62 mm flute / 70 mm reach.
    // Cannot reach 105.4 mm in one shot, CAN drill 52.7 + 0.5 + 1.502 = 54.702 mm from each end!
    let cutters = OwnedCutters::__init__(
        vec![
            json!({
                "id": "drill-5-long",
                "category": "drill_bit",
                "name": "Ø5.0 Long Drill",
                "diameter_mm": 5.0,
                "flute_mm": 62.0,
                "reach_mm": 70.0,
                "source": "owned"
            }),
            json!({
                "id": "em-10",
                "category": "end_mill",
                "name": "Ø10 Flat End Mill",
                "diameter_mm": 10.0,
                "flute_mm": 30.0,
                "reach_mm": 40.0,
                "source": "owned"
            }),
        ],
        None,
        None,
    );

    // Case A: Z-axis Ø5.0 x 105.4 mm through bore split into two coaxial B-Rep faces F2 + F9
    // by a radial cross-hole at z = 50..56 mm.
    let z_part = json!({
        "bounding_box": {
            "x_min": -10.0, "x_max": 10.0,
            "y_min": -10.0, "y_max": 10.0,
            "z_min": 0.0, "z_max": 105.4
        },
        "faces": [
            {
                "id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 105.4,
                "normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "area": 380.0,
                "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -10.0, "y_max": 10.0, "z_min": 105.4, "z_max": 105.4}
            },
            {
                "id": "F3", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 0.0,
                "normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "area": 380.0,
                "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -10.0, "y_max": 10.0, "z_min": 0.0, "z_max": 0.0}
            },
            {
                "id": "F2", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 78.0},
                "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 78.0], "radius_mm": 2.5, "axial_range_mm": [56.0, 105.4]},
                "bbox": {"x_min": -2.5, "x_max": 2.5, "y_min": -2.5, "y_max": 2.5, "z_min": 56.0, "z_max": 105.4}
            },
            {
                "id": "F9", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 25.0},
                "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 25.0], "radius_mm": 2.5, "axial_range_mm": [0.0, 50.0]},
                "bbox": {"x_min": -2.5, "x_max": 2.5, "y_min": -2.5, "y_max": 2.5, "z_min": 0.0, "z_max": 50.0}
            }
        ],
        "holes": [
            {
                "id": "hole-F2",
                "feature_id": "hole-F2",
                "face_id": "F2",
                "source_face_ids": ["F2", "F9"],
                "diameter": 5.0,
                "depth": 105.4,
                "through": true,
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                "center": {"x": 0.0, "y": 0.0, "z": 52.7},
                "bbox": {"x_min": -2.5, "x_max": 2.5, "y_min": -2.5, "y_max": 2.5, "z_min": 0.0, "z_max": 105.4}
            }
        ]
    });
    let z_body = body_with_analysis("pt013105-z", "steel", "EN8", z_part.clone());
    let z_plan = MachiningGeometryPlanBuilder
        .build(&z_body, None, Some(&cutters), "")
        .expect("build Z two-sided drill plan");
    let drill_ops: Vec<&MachiningPlanOperation> = z_plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "drill")
        .collect();
    assert_eq!(
        drill_ops.len(),
        2,
        "deep Ø5.0 x 105.4 mm Z bore must emit 2 half-depth drill ops (>Z and <Z), got: {:?}",
        drill_ops.iter().map(|o| (&o.id, &o.params)).collect::<Vec<_>>()
    );
    let faces_used: HashSet<&str> = drill_ops
        .iter()
        .filter_map(|op| op.params.get("face_selector").and_then(Value::as_str))
        .collect();
    assert!(faces_used.contains(">Z") && faces_used.contains("<Z"));
    for op in &drill_ops {
        let hole = &op.params["holes"][0];
        assert_eq!(hole["method"], json!("drill"));
        assert_eq!(hole["two_sided"], json!(true));
        let depth = hole["depth"].as_f64().unwrap();
        assert!(
            depth > 53.0 && depth < 62.0,
            "half-depth drill must overlap cleanly past 52.7 mm midpoint without exceeding flute: {depth}"
        );
        assert!(op.feature_ids.iter().any(|f| f == "F2"), "op must list F2: {:?}", op.feature_ids);
        assert!(op.feature_ids.iter().any(|f| f == "F9"), "op must list F9: {:?}", op.feature_ids);
    }
    let z_check = face_check(&z_part, &z_plan.to_dict(), Some(&cutters), None).expect("z face_check");
    for fid in ["F2", "F9"] {
        let row = z_check["rows"]
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["id"] == json!(fid))
            .expect(fid);
        assert_eq!(row["status"], json!("made"), "split bore cylinder {fid} must be made: {row}");
    }

    // Case B: X-axis Ø5.0 x 105.4 mm through bore (side hole on draw_rod laid flat along X)
    // split by radial cross-holes into F2 (x=56..105.4) and F9 (x=0..50).
    let x_part = json!({
        "bounding_box": {
            "x_min": 0.0, "x_max": 105.4,
            "y_min": -10.0, "y_max": 10.0,
            "z_min": -10.0, "z_max": 10.0
        },
        "faces": [
            {
                "id": "F1", "type": "plane", "axis": "x", "outward_side": "+X", "coordinate": 105.4,
                "normal": {"x": 1.0, "y": 0.0, "z": 0.0}, "area": 380.0,
                "bbox": {"x_min": 105.4, "x_max": 105.4, "y_min": -10.0, "y_max": 10.0, "z_min": -10.0, "z_max": 10.0}
            },
            {
                "id": "F3", "type": "plane", "axis": "x", "outward_side": "-X", "coordinate": 0.0,
                "normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "area": 380.0,
                "bbox": {"x_min": 0.0, "x_max": 0.0, "y_min": -10.0, "y_max": 10.0, "z_min": -10.0, "z_max": 10.0}
            },
            {
                "id": "F2", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 78.0, "y": 0.0, "z": 0.0},
                "analytic_geometry": {"axis_origin_mm": [78.0, 0.0, 0.0], "radius_mm": 2.5, "axial_range_mm": [56.0, 105.4]},
                "bbox": {"x_min": 56.0, "x_max": 105.4, "y_min": -2.5, "y_max": 2.5, "z_min": -2.5, "z_max": 2.5}
            },
            {
                "id": "F9", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 25.0, "y": 0.0, "z": 0.0},
                "analytic_geometry": {"axis_origin_mm": [25.0, 0.0, 0.0], "radius_mm": 2.5, "axial_range_mm": [0.0, 50.0]},
                "bbox": {"x_min": 0.0, "x_max": 50.0, "y_min": -2.5, "y_max": 2.5, "z_min": -2.5, "z_max": 2.5}
            }
        ],
        "holes": [
            {
                "id": "hole-F2",
                "feature_id": "hole-F2",
                "face_id": "F2",
                "source_face_ids": ["F2", "F9"],
                "diameter": 5.0,
                "depth": 105.4,
                "through": true,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "center": {"x": 52.7, "y": 0.0, "z": 0.0},
                "bbox": {"x_min": 0.0, "x_max": 105.4, "y_min": -2.5, "y_max": 2.5, "z_min": -2.5, "z_max": 2.5}
            }
        ]
    });
    let x_body = body_with_analysis("pt013105-x", "steel", "EN8", x_part.clone());
    let x_plan = MachiningGeometryPlanBuilder
        .build(&x_body, None, Some(&cutters), "")
        .expect("build X two-sided side_drill plan");
    let side_drill_ops: Vec<&MachiningPlanOperation> = x_plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "side_drill")
        .collect();
    assert_eq!(
        side_drill_ops.len(),
        2,
        "deep Ø5.0 x 105.4 mm X bore must emit 2 half-depth side_drill ops (>X and <X), got: {:?}",
        side_drill_ops.iter().map(|o| (&o.id, &o.params)).collect::<Vec<_>>()
    );
    let side_faces: HashSet<&str> = side_drill_ops
        .iter()
        .filter_map(|op| op.params.get("face_selector").and_then(Value::as_str))
        .collect();
    assert!(side_faces.contains(">X") && side_faces.contains("<X"));
    for op in &side_drill_ops {
        let hole = &op.params["holes"][0];
        assert_eq!(hole["method"], json!("drill"));
        assert_eq!(hole["two_sided"], json!(true));
        let depth = hole["depth"].as_f64().unwrap();
        assert!(depth > 53.0 && depth < 62.0, "X half-depth drill out of range: {depth}");
        assert!(op.feature_ids.iter().any(|f| f == "F2") && op.feature_ids.iter().any(|f| f == "F9"));
    }
    let x_check = face_check(&x_part, &x_plan.to_dict(), Some(&cutters), None).expect("x face_check");
    for fid in ["F2", "F9"] {
        let row = x_check["rows"]
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["id"] == json!(fid))
            .expect(fid);
        assert_eq!(row["status"], json!("made"), "split X bore cylinder {fid} must be made: {row}");
    }

    // Negative check: short Ø5.0 drill (flute 40 mm < 54.7 mm half+tip) must NOT pass.
    let short_cutters = OwnedCutters::__init__(
        vec![json!({
            "id": "drill-5-short",
            "category": "drill_bit",
            "name": "Ø5.0 Stub Drill",
            "diameter_mm": 5.0,
            "flute_mm": 40.0,
            "reach_mm": 45.0,
            "source": "owned"
        })],
        None,
        None,
    );
    let short_plan = MachiningGeometryPlanBuilder
        .build(&z_body, None, Some(&short_cutters), "")
        .expect("build short drill plan");
    let short_check = face_check(&z_part, &short_plan.to_dict(), Some(&short_cutters), None).expect("short face_check");
    let f2_short = short_check["rows"]
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["id"] == json!("F2"))
        .expect("F2");
    assert_eq!(f2_short["status"], json!("not_made"), "40 mm drill must NOT falsely pass 105.4 mm bore");
}

#[test]
fn issue_2321_open_semicircular_vent_grooves_ball_milled_from_top_face() {
    ensure_test_hooks();

    // Reproduces PT-013120 (thread_guard): 4 x R1.2 (Ø2.4 mm) semicircular vent grooves,
    // 23.1 mm long radially across the flange, open straight UP on the +Z end face (depth = 1.2 mm).
    let make_groove_face = |fid: &str, axis_x: bool, x_min: f64, x_max: f64, y_min: f64, y_max: f64| {
        let (ax, cx, cy) = if axis_x {
            (json!({"x": 1.0, "y": 0.0, "z": 0.0}), (x_min + x_max) / 2.0, (y_min + y_max) / 2.0)
        } else {
            (json!({"x": 0.0, "y": 1.0, "z": 0.0}), (x_min + x_max) / 2.0, (y_min + y_max) / 2.0)
        };
        json!({
            "id": fid,
            "type": "cylinder",
            "material_side": "internal",
            "diameter": 2.4,
            "radius": 1.2,
            "length": 23.1,
            "angular_span_deg": 180.0,
            "axis": ax,
            "center": {"x": cx, "y": cy, "z": 20.0},
            "analytic_geometry": {
                "axis_origin_mm": [cx, cy, 20.0],
                "radius_mm": 1.2
            },
            "bbox": {
                "x_min": x_min, "x_max": x_max,
                "y_min": y_min, "y_max": y_max,
                "z_min": 18.8, "z_max": 20.0
            }
        })
    };

    let f_g1 = make_groove_face("F11", true, 12.0, 35.1, -1.2, 1.2);
    let f_g2 = make_groove_face("F12", true, -35.1, -12.0, -1.2, 1.2);
    let f_g3 = make_groove_face("F13", false, -1.2, 1.2, 12.0, 35.1);
    let f_g4 = make_groove_face("F14", false, -1.2, 1.2, -35.1, -12.0);

    let dims = json!({
        "x_min": -35.1, "x_max": 35.1,
        "y_min": -35.1, "y_max": 35.1,
        "z_min": 0.0, "z_max": 20.0
    });
    assert_eq!(groove_open_side(&f_g1).unwrap().as_deref(), Some(">Z"));
    let (open_face, open_depth) = groove_open_approach(&f_g1, &[], &dims)
        .unwrap()
        .expect("unobstructed +Z semicircular groove must detect open approach");
    assert_eq!(open_face, ">Z");
    assert!((open_depth - 1.2).abs() < 1e-3, "expected 1.2 mm depth from >Z, got {open_depth}");

    // Negative check: a roof plane covering the groove above Z=20 blocks >Z open approach.
    let roof = json!({
        "id": "F_ROOF",
        "type": "plane",
        "axis": "z",
        "coordinate": 25.0,
        "outward_side": "+Z",
        "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
        "bbox": {"x_min": -40.0, "x_max": 40.0, "y_min": -40.0, "y_max": 40.0, "z_min": 25.0, "z_max": 25.0},
        "loops": [{
            "is_outer": true,
            "points_3d": [
                [-40.0, -40.0, 25.0],
                [40.0, -40.0, 25.0],
                [40.0, 40.0, 25.0],
                [-40.0, 40.0, 25.0]
            ]
        }]
    });
    assert!(
        groove_open_approach(&f_g1, &[roof], &dims).unwrap().is_none(),
        "groove covered by a roof plane above it must NOT claim unobstructed >Z approach"
    );

    let make_groove_rec = |fid: &str, f: &Value| {
        json!({
            "id": format!("groove-{fid}"),
            "type": "semi_cylindrical_groove",
            "source_face_id": fid,
            "source_face_ids": [fid],
            "diameter": 2.4,
            "radius": 1.2,
            "length": 23.1,
            "angular_span_deg": 180.0,
            "axis": f["axis"],
            "center": f["center"],
            "bbox": f["bbox"],
            "confidence": "exact"
        })
    };

    let part = json!({
        "bounding_box": dims,
        "faces": [
            f_g1.clone(), f_g2.clone(), f_g3.clone(), f_g4.clone()
        ],
        "cylindrical_grooves": [
            make_groove_rec("F11", &f_g1),
            make_groove_rec("F12", &f_g2),
            make_groove_rec("F13", &f_g3),
            make_groove_rec("F14", &f_g4),
        ],
        "sheet_topology": {
            "edge_faces": {
                "E11": ["F11"], "E12": ["F12"], "E13": ["F13"], "E14": ["F14"]
            }
        }
    });

    // Owned cutters: short Ø2.0 ball end mill (reach 8 mm >> 1.2 mm) + flat end mills that do NOT
    // reach 23.1 mm axially with Ø2.4 mm.
    let cutters = OwnedCutters::__init__(
        vec![
            json!({
                "id": "em-2",
                "category": "end_mill",
                "name": "Ø2.0 Flat End Mill",
                "diameter_mm": 2.0,
                "flute_mm": 6.0,
                "reach_mm": 8.0,
                "source": "owned"
            }),
            json!({
                "id": "ball-2",
                "category": "ball_end_mill",
                "name": "Ø2.0 Ball End Mill",
                "diameter_mm": 2.0,
                "flute_mm": 6.0,
                "reach_mm": 8.0,
                "flutes": 2,
                "source": "owned"
            }),
        ],
        None,
        None,
    );

    // Direct `_cylinder_row_with_dims` check with ball end mill present:
    let cutter_refs: Vec<&Value> = cutters.items.iter().collect();
    let (st_direct, why_direct) = _cylinder_row_with_dims(&f_g1, &dims, &cutter_refs);
    assert_eq!(st_direct, "made", "direct open groove ball check must pass: {why_direct}");

    // Full planning + face_check:
    let body = body_with_analysis("pt013120", "steel", "EN8", part.clone());
    let plan = MachiningGeometryPlanBuilder
        .build(&body, None, Some(&cutters), "")
        .expect("build thread_guard plan");
    let groove_ops: Vec<&MachiningPlanOperation> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "semi_cylindrical_groove")
        .collect();
    assert_eq!(groove_ops.len(), 4, "must emit 4 semi_cylindrical_groove ops");
    for op in &groove_ops {
        assert_eq!(op.params["face_selector"], json!(">Z"), "vent groove must machine from >Z: {:?}", op.params);
        assert_eq!(op.params["approach"], json!("open_face_ball_mill"));
        assert_eq!(op.params["method"], json!("ball_end_mill"));
        assert_eq!(op.params["tool"]["id"], json!("ball-2"));
        let depth = op.params["depth"].as_f64().unwrap();
        assert!((depth - 1.2).abs() < 0.05, "depth from >Z must be ~1.2 mm, not 23.1 mm: {depth}");
    }

    let report = face_check(&part, &plan.to_dict(), Some(&cutters), None).expect("face_check");
    assert_eq!(report["status"], json!("made"), "all 4 vent grooves must pass face_check: {report}");
    for fid in ["F11", "F12", "F13", "F14"] {
        let row = report["rows"]
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["id"] == json!(fid))
            .expect(fid);
        assert_eq!(row["status"], json!("made"), "vent groove {fid} must be made: {row}");
        assert!(
            row["operation_id"]
                .as_str()
                .is_some_and(|id| id.starts_with("op32_semi_cylindrical_groove_")),
            "vent groove {fid} must be credited to op32_semi_cylindrical_groove: {row}"
        );
    }

    // Verify `milling_hole_seconds` prices the ball_end_mill groove op cleanly.
    let timed = milling_hole_seconds(
        &groove_ops[0].params,
        Some(&json!({"end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.006}})),
        &json!({}),
        Some(&json!({"maximum_spindle_speed_rpm": 10000.0, "max_cutting_feed_mm_min": 5000.0, "spindle_power_kw": 7.5})),
        Some("steel"),
    )
    .expect("milling_hole_seconds for ball_end_mill");
    assert!(
        timed["seconds"].as_f64().is_some_and(|s| s > 0.0),
        "ball_end_mill groove must produce positive cutting seconds: {timed}"
    );
}

#[test]
fn issue_2322_pt013166_pom_c_r06_external_boss_fillets_and_face_oring_groove() {
    ensure_test_hooks();

    // Build a real 3D POM-C revolved cap matching PT-013166's geometry pattern:
    // - Outer flange Ø60 mm, base z=0..10 mm
    // - Two stepped external bosses (Ø36 mm and Ø22 mm) with R0.6 horizontal wall-to-floor torus fillets
    // - 2.43 mm wide x 1.30 mm deep flat-bottomed annular face O-ring groove on +Z (r = 22.0 .. 24.43, z = 8.70 .. 10.0)
    let pts = [
        gp_Pnt::new(0.0, 0.0, 0.0),
        gp_Pnt::new(30.0, 0.0, 0.0),
        gp_Pnt::new(30.0, 0.0, 10.0),
        gp_Pnt::new(24.43, 0.0, 10.0),
        gp_Pnt::new(24.43, 0.0, 8.70),
        gp_Pnt::new(22.00, 0.0, 8.70),
        gp_Pnt::new(22.00, 0.0, 10.0),
        gp_Pnt::new(18.6, 0.0, 10.0),
    ];
    let arc1_mid = gp_Pnt::new(
        18.6 - 0.6 * std::f64::consts::FRAC_1_SQRT_2,
        0.0,
        10.6 - 0.6 * std::f64::consts::FRAC_1_SQRT_2,
    );
    let p_boss1_bot = gp_Pnt::new(18.0, 0.0, 10.6);
    let p_boss1_top = gp_Pnt::new(18.0, 0.0, 16.0);
    let p_step2 = gp_Pnt::new(11.6, 0.0, 16.0);
    let arc2_mid = gp_Pnt::new(
        11.6 - 0.6 * std::f64::consts::FRAC_1_SQRT_2,
        0.0,
        16.6 - 0.6 * std::f64::consts::FRAC_1_SQRT_2,
    );
    let p_boss2_bot = gp_Pnt::new(11.0, 0.0, 16.6);
    let p_boss2_top = gp_Pnt::new(11.0, 0.0, 22.0);
    let p_top_ctr = gp_Pnt::new(0.0, 0.0, 22.0);

    let arc1 = GC_MakeArcOfCircle::from_3pnts(&pts[7], &arc1_mid, &p_boss1_bot)
        .unwrap()
        .Value()
        .unwrap();
    let arc2 = GC_MakeArcOfCircle::from_3pnts(&p_step2, &arc2_mid, &p_boss2_bot)
        .unwrap()
        .Value()
        .unwrap();

    let edges = vec![
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[0], &pts[1]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[1], &pts[2]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[2], &pts[3]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[3], &pts[4]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[4], &pts[5]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[5], &pts[6]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&pts[6], &pts[7]).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_curve(&arc1).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_boss1_bot, &p_boss1_top).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_boss1_top, &p_step2).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_curve(&arc2).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_boss2_bot, &p_boss2_top).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_boss2_top, &p_top_ctr).unwrap().Edge().unwrap(),
        BRepBuilderAPI_MakeEdge::from_pnts(&p_top_ctr, &pts[0]).unwrap().Edge().unwrap(),
    ];
    let mut wire_mk = BRepBuilderAPI_MakeWire::new();
    for edge in &edges {
        wire_mk.Add(edge).unwrap();
    }
    let wire = wire_mk.Wire().unwrap();
    let profile_face = BRepBuilderAPI_MakeFace::from_wire(&wire, true).unwrap().Face().unwrap();
    let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
    let solid = BRepPrimAPI_MakeRevol::new(&profile_face, &axis, std::f64::consts::TAU, false)
        .unwrap()
        .Shape()
        .unwrap();

    let mut writer = STEPControl_Writer::new();
    writer.Transfer(&solid, STEPControl_AsIs).unwrap();
    let step_bytes = writer.write_to_bytes("pt013166_pom_c.step").unwrap();
    let mut reader = STEPControl_Reader::new();
    reader.ReadBytes(&step_bytes).unwrap();
    reader.TransferRoots().unwrap();
    let imported = reader.OneShape().unwrap();
    let cq_shape = CqShape {
        wrapped: Some(imported),
        ..Default::default()
    };
    cq_shape.mesh(0.05, 0.2).expect("mesh pt013166 solid");

    // Collect the two R0.6 torus fillet faces from the B-Rep.
    let mut torus_faces: Vec<Value> = Vec::new();
    for (idx, face) in cq_shape.faces().unwrap().iter().enumerate() {
        if face.geom_type().ok().as_deref() == Some("TORUS") {
            let (nodes, _) = face.triangulation().unwrap().unwrap_or_default();
            let mut props = GProp_GProps::new();
            brepgprop::SurfaceProperties(face.wrapped.as_ref().unwrap(), &mut props).unwrap();
            let (mut x_min, mut y_min, mut z_min) = (f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let (mut x_max, mut y_max, mut z_max) = (f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for p in &nodes {
                x_min = x_min.min(p[0]);
                y_min = y_min.min(p[1]);
                z_min = z_min.min(p[2]);
                x_max = x_max.max(p[0]);
                y_max = y_max.max(p[1]);
                z_max = z_max.max(p[2]);
            }
            torus_faces.push(json!({
                "id": format!("F{}", idx + 1),
                "type": "freeform",
                "area": props.Mass(),
                "center": {"x": 0.0, "y": 0.0, "z": (z_min + z_max) / 2.0},
                "bbox": {
                    "x_min": x_min, "x_max": x_max,
                    "y_min": y_min, "y_max": y_max,
                    "z_min": z_min, "z_max": z_max
                }
            }));
        }
    }
    assert_eq!(torus_faces.len(), 2, "PT-013166 solid must have two R0.6 external-boss torus fillets");

    // Direct helper check on synthetic external-boss R0.6 torus samples.
    let mut s_pts = Vec::new();
    let mut s_norms = Vec::new();
    for &th_deg in &[0.0_f64, 90.0, 180.0, 270.0] {
        let th = th_deg.to_radians();
        for &ph_deg in &[15.0_f64, 45.0, 75.0] {
            let ph = ph_deg.to_radians();
            let r = 18.6 - 0.6 * ph.cos();
            let z = 10.6 - 0.6 * ph.sin();
            s_pts.push([r * th.cos(), r * th.sin(), z]);
            s_norms.push([ph.cos() * th.cos(), ph.cos() * th.sin(), ph.sin()]);
        }
    }
    let n_s = s_pts.len();
    assert!(is_horizontal_wall_to_floor_torus_fillet(
        [0.0, 0.0, 10.6],
        [0.0, 0.0, 1.0],
        18.6,
        0.6,
        &Samples {
            points: s_pts,
            normals: s_norms,
            concave: vec![1.0 / 0.6; n_s],
            edge: vec![0.1; n_s],
            min_abs_curvature: vec![Some(1.0 / 18.6); n_s],
        },
        Some([-18.6, -18.6, 10.0, 18.6, 18.6, 10.6]),
    ));

    let sf = surface_facts(
        &cq_shape,
        &torus_faces,
        &[(0.5, 2.0), (1.0, 3.0)],
        None,
        Some("pt013166_pom_c"),
        None,
    )
    .expect("surface_facts");

    let mut surface_kinds = serde_json::Map::new();
    for tf in &torus_faces {
        let fid = tf["id"].as_str().unwrap();
        let fact = sf.faces.get(fid).expect("torus fact");
        assert!(fact.wall_to_floor_fillet, "R0.6 external-boss fillet {fid} must be flagged wall_to_floor_fillet");
        assert!(
            fact.concave_radius_mm.is_some_and(|r| (r - 0.6).abs() < 0.05),
            "expected R0.6 concave radius on {fid}, got {:?}",
            fact.concave_radius_mm
        );
        surface_kinds.insert(fid.to_string(), fact.surface.clone());
    }

    // `plan_faces` must NOT emit 3D ball-surfacing ops or Sinker EDM handoff for the R0.6 fillets in POM-C.
    let cutters = vec![
        json!({"id": "em-2", "category": "end_mill", "diameter_mm": 2.0, "corner_radius_mm": 0.0, "flute_mm": 8.0, "reach_mm": 12.0, "source": "owned"}),
        json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "corner_radius_mm": 0.0, "flute_mm": 25.0, "reach_mm": 35.0, "source": "owned"}),
        json!({"id": "ball-1", "category": "ball_end_mill", "diameter_mm": 1.0, "flute_mm": 4.0, "reach_mm": 6.0, "source": "owned"}),
    ];
    let part_torus = json!({
        "faces": torus_faces.clone(),
        "holes": [],
        "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 22.0}
    });
    let (plans, facts, _) = plan_faces(
        &part_torus,
        &|| Some((cq_shape.clone(), "pt013166_pom_c".to_string())),
        Some(&cutters),
        None,
        None,
        &json!("pom_c"),
        &HashSet::new(),
        &HashSet::new(),
        None,
        None,
    )
    .expect("plan_faces");
    assert!(plans.is_empty(), "R0.6 external-boss wall-to-floor fillets must skip 3D ball surfacing: {plans:?}");
    let surf_ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations");
    assert!(surf_ops.is_empty());
    assert!(sinker_edm_handoff_features_from_ops(&surf_ops, Some("plastic"), Some("POM-C")).is_empty());

    // Combine the two R0.6 fillets + the 2.43 x 1.30 mm flat-bottomed face O-ring groove (floor F20
    // + inner/outer walls F21 / F22) and verify `face_check` passes cleanly.
    let mut full_faces = torus_faces.clone();
    full_faces.push(json!({
        "id": "F20",
        "type": "plane",
        "axis": "z",
        "coordinate": 8.70,
        "outward_side": "+Z",
        "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
        "bbox": {"x_min": -24.43, "x_max": 24.43, "y_min": -24.43, "y_max": 24.43, "z_min": 8.70, "z_max": 8.70},
        "loops": [{"edge_ids": ["E_OG_OUT", "E_OG_IN"]}]
    }));
    full_faces.push(json!({
        "id": "F21",
        "type": "cylinder",
        "material_side": "internal",
        "diameter": 48.86,
        "analytic_geometry": {"radius_mm": 24.43},
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 0.0, "y": 0.0, "z": 9.35},
        "bbox": {"x_min": -24.43, "x_max": 24.43, "y_min": -24.43, "y_max": 24.43, "z_min": 8.70, "z_max": 10.0}
    }));
    full_faces.push(json!({
        "id": "F22",
        "type": "cylinder",
        "material_side": "external",
        "diameter": 44.0,
        "analytic_geometry": {"radius_mm": 22.0},
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 0.0, "y": 0.0, "z": 9.35},
        "bbox": {"x_min": -22.0, "x_max": 22.0, "y_min": -22.0, "y_max": 22.0, "z_min": 8.70, "z_max": 10.0}
    }));

    let full_part = json!({
        "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 22.0},
        "faces": full_faces,
        "sheet_topology": {
            "edge_faces": {
                "E_OG_OUT": ["F20", "F21"],
                "E_OG_IN": ["F20", "F22"]
            }
        }
    });
    let full_plan = json!({
        "stock": {"length": 64.0, "width": 64.0, "height": 26.0, "stock_form": "block", "material": "pom_c"},
        "finished_envelope": {},
        "coverage": {
            "surface_kinds": Value::Object(surface_kinds)
        },
        "operations": [
            {
                "id": "op16_structured_pocket_oring",
                "operation_type": "profile_pocket_exact",
                "status": "ready",
                "feature_ids": ["pocket-F20"],
                "params": {
                    "face_selector": ">Z",
                    "width": 2.43,
                    "length": 48.86,
                    "depth": 1.30,
                    "max_tool_diameter": 2.0
                }
            }
        ]
    });

    let report = face_check(&full_part, &full_plan, Some(cutters.as_slice()), None).expect("pt013166 face_check");
    assert_eq!(report["status"], json!("made"), "PT-013166 POM-C part must pass face_check cleanly: {report}");
    for row in report["rows"].as_array().unwrap() {
        assert_eq!(row["status"], json!("made"), "every face must be made: {row}");
    }
}

#[test]
fn issue_2323_per_node_bbox_fallback_for_stock_sizing_preserves_exact_volume_gate() {
    let body_box = json!({"width": 300.0, "height": 200.0, "depth": 120.0});

    // 1. Assembly node with `machining_part_analysis` absent and `powder_geometry.nodes["0.2"]` having
    //    `exact == false` BUT valid non-zero `bounding_box` -> must use per-node box for blank/stock sizing,
    //    NOT fall back to whole-assembly `body_box`, while `server_piece_volume` STILL returns None!
    let geom_approx_node = json!({
        "step_sha256": "sha-pt012618",
        "powder_geometry": {
            "source_step_sha256": "sha-pt012618",
            "nodes": {
                "0.2": {
                    "exact": false,
                    "volume_mm3": 14500.0,
                    "bounding_box": {"width": 45.0, "height": 30.0, "depth": 12.0}
                }
            }
        }
    });
    let box_approx = server_piece_box(&geom_approx_node, "0.2").expect("exact=false valid bbox must resolve");
    assert_eq!(box_approx, json!({"width": 45.0, "height": 30.0, "depth": 12.0}));
    assert!(
        server_piece_volume(&geom_approx_node, "0.2").is_none(),
        "exact=false must STILL block exact powder-coating volume"
    );
    let (resolved_box, review) = piece_bounding_box(&Value::Null, &body_box, &geom_approx_node, "0.2", 4, "cnc_milling");
    assert_eq!(resolved_box, json!({"width": 45.0, "height": 30.0, "depth": 12.0}));
    assert!(review.is_none(), "valid per-node bbox must not raise size_unknown review: {review:?}");

    // 2. Fallback to `part_sizes.parts["0.2"]` when `powder_geometry` has no valid bbox for the node.
    let geom_part_sizes = json!({
        "step_sha256": "sha-pt012618",
        "part_sizes": {
            "schema": 3,
            "source_sha256": "sha-pt012618",
            "parts": {
                "0.2": [42.0, 28.0, 10.5]
            }
        }
    });
    let (ps_box, ps_review) = piece_bounding_box(&Value::Null, &body_box, &geom_part_sizes, "0.2", 4, "cnc_milling");
    assert_eq!(ps_box, json!({"width": 42.0, "height": 28.0, "depth": 10.5}));
    assert!(ps_review.is_none(), "valid part_sizes entry must not raise size_unknown review: {ps_review:?}");

    // 3. Stale `part_sizes` (mismatched sha) or completely missing node size MUST preserve `size_unknown` review.
    let geom_stale = json!({
        "step_sha256": "sha-new",
        "part_sizes": {
            "schema": 3,
            "source_sha256": "sha-old",
            "parts": {"0.2": [42.0, 28.0, 10.5]}
        }
    });
    let (missing_box, missing_review) = piece_bounding_box(&Value::Null, &body_box, &geom_stale, "0.2", 4, "cnc_milling");
    assert_eq!(missing_box, body_box);
    assert!(
        missing_review.as_deref().is_some_and(|r| r.contains("its own size is not measured")),
        "missing/stale per-node size must preserve assembly size_unknown review: {missing_review:?}"
    );
}

fn issue_2326_cutting_and_machine() -> (Value, Value, Value) {
    let cutting = json!({
        "end_mill": {
            "vc_m_min": 140.0,
            "feed_per_tooth_ratio": 0.006,
            "helix_pitch_ratio": 0.08,
            "ap_ratio": 0.5,
            "ae_ratio": 0.4,
            "carbide_multiplier": 1.0
        }
    });
    let machine = json!({
        "id": "vmc-1",
        "maximum_spindle_speed_rpm": 10000.0,
        "max_cutting_feed_mm_min": 5000.0,
        "spindle_power_kw": 7.5
    });
    let snapshot_tool = json!({
        "assembly_id": "asm-em-6",
        "cutter_tool_item_id": "em-6",
        "source": "owned",
        "owned": true,
        "tool_type": "flat_endmill",
        "name": "Ø6.0 Carbide End Mill",
        "diameter_mm": 6.0,
        "flute_length_mm": 18.0,
        "reach_mm": 25.0,
        "stickout_mm": 25.0,
        "shank_diameter_mm": 6.0,
        "num_flutes": 4,
        "holder_diameter_mm": 32.0,
        "holder_length_mm": 60.0,
        "tool_material": "carbide",
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{"machine_id": "vmc-1"}]
    });
    (cutting, machine, snapshot_tool)
}

/// #2326 (PT-013466 `ST-10 sizing_ring_moving`): Ø6.6 mm side bores circular-milled with an owned
/// Ø6.0 mm end mill must NOT emit an invalid `op35_side_bore_rough_*` (rough Ø5.808 mm < cutter Ø6.0 mm).
/// Instead emit single-pass `op36_side_bore_finish_*` without `rough_diameter`, passing both
/// `milling_hole_seconds` and `MathematicalProgram` from solid with zero refusals.
#[test]
fn issue_2326_pt013466_tight_side_bore_skips_oversized_rough_pass() {
    ensure_test_hooks();

    let dims = json!({
        "x_min": -30.0, "x_max": 30.0,
        "y_min": -25.0, "y_max": 25.0,
        "z_min": -15.0, "z_max": 15.0,
        "width": 60.0, "depth": 50.0, "height": 30.0
    });
    let f24 = json!({
        "id": "F24",
        "type": "cylinder",
        "material_side": "internal",
        "diameter": 6.6,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
        "center": {"x": -25.25, "y": -10.0, "z": 0.0},
        "bbox": {"x_min": -30.0, "x_max": -20.5, "y_min": -13.3, "y_max": -6.7, "z_min": -3.3, "z_max": 3.3},
        "analytic_geometry": {
            "radius_mm": 3.3,
            "axis_origin_mm": [-30.0, -10.0, 0.0],
            "axis_direction": [1.0, 0.0, 0.0],
            "axial_range_mm": [-30.0, -20.5]
        }
    });
    let f28 = json!({
        "id": "F28",
        "type": "cylinder",
        "material_side": "internal",
        "diameter": 6.6,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
        "center": {"x": -24.25, "y": 10.0, "z": 0.0},
        "bbox": {"x_min": -30.0, "x_max": -18.5, "y_min": 6.7, "y_max": 13.3, "z_min": -3.3, "z_max": 3.3},
        "analytic_geometry": {
            "radius_mm": 3.3,
            "axis_origin_mm": [-30.0, 10.0, 0.0],
            "axis_direction": [1.0, 0.0, 0.0],
            "axial_range_mm": [-30.0, -18.5]
        }
    });
    let part = json!({
        "bounding_box": dims,
        "faces": [f24.clone(), f28.clone()],
        "holes": [
            {
                "id": "F24",
                "diameter": 6.6,
                "depth": 9.5,
                "through": false,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "center": {"x": -25.25, "y": -10.0, "z": 0.0},
                "bbox": f24["bbox"]
            },
            {
                "id": "F28",
                "diameter": 6.6,
                "depth": 11.5,
                "through": false,
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "center": {"x": -24.25, "y": 10.0, "z": 0.0},
                "bbox": f28["bbox"]
            }
        ]
    });

    let cutters = OwnedCutters::__init__(
        vec![json!({
            "id": "em-6",
            "assembly_id": "asm-em-6",
            "category": "end_mill",
            "name": "Ø6.0 Carbide End Mill",
            "diameter_mm": 6.0,
            "flute_mm": 18.0,
            "reach_mm": 25.0,
            "flutes": 4,
            "tool_material": "carbide",
            "source": "owned"
        })],
        None,
        None,
    );

    let body = body_with_analysis("pt013466", "steel", "EN8", part.clone());
    let plan = MachiningGeometryPlanBuilder
        .build(&body, None, Some(&cutters), "")
        .expect("build PT-013466 plan");

    let rough_ops: Vec<&MachiningPlanOperation> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "side_bore_rough")
        .collect();
    assert!(
        rough_ops.is_empty(),
        "Ø6.0 mm cutter cannot rough Ø5.808 mm bore; must skip op35_side_bore_rough: {rough_ops:?}"
    );

    let finish_ops: Vec<&MachiningPlanOperation> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "side_bore_finish")
        .collect();
    assert_eq!(finish_ops.len(), 2, "must emit 2 single-pass op36_side_bore_finish ops");

    let (cutting, machine, snapshot_tool) = issue_2326_cutting_and_machine();
    for op in &finish_ops {
        assert_eq!(op.params["diameter"], json!(6.6));
        assert_eq!(op.params["method"], json!("circular_interpolation"));
        assert_eq!(op.params["tool"]["diameter_mm"], json!(6.0));
        assert!(
            op.params.get("rough_diameter").is_none(),
            "single-pass side_bore_finish must omit rough_diameter: {:?}",
            op.params
        );
        let timed = milling_hole_seconds(&op.params, Some(&cutting), &json!({}), Some(&machine), Some("steel"))
            .expect("milling_hole_seconds");
        assert!(
            timed["seconds"].as_f64().is_some_and(|s| s > 0.0),
            "single-pass side_bore_finish must price cleanly: {timed}"
        );
        assert!(timed["reason"].is_null(), "unexpected refusal reason: {timed}");
    }

    let plan_dict = plan.to_dict();
    let snapshot = json!({"selected_machine_id": "vmc-1", "tools": [snapshot_tool]});
    let mut program = MathematicalProgram::__init__(
        &plan_dict,
        part.clone(),
        &snapshot,
        &cutters.items,
        &machine,
        &cutting,
    )
    .expect("MathematicalProgram::__init__");
    for op_val in plan_dict["operations"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|o| o["operation_type"] == json!("side_bore_finish"))
    {
        let native = program.hole(op_val, None).expect("MathematicalProgram::hole must succeed");
        assert_eq!(native.len(), 1);
        let tp = &native[0]["toolpath"];
        let moves = tp["moves"].as_array().expect("moves array");
        let feed_moves = moves.iter().filter(|m| m["type"] == json!("feed")).count();
        assert!(feed_moves > 10, "single-pass bore must emit circular feed moves, got {feed_moves}");
        assert!(
            tp["feed_mm_min"].as_f64().is_some_and(|f| f > 0.0),
            "single-pass bore must have positive feed rate: {tp}"
        );
        assert!(
            tp["spindle_rpm"].as_f64().is_some_and(|r| r > 0.0),
            "single-pass bore must have positive spindle RPM: {tp}"
        );
        // Verify full-solid cutting (not thin-wall finish pass): finish_wall = None and engagement matches R0.30 orbit.
        let wall = program
            .finish_wall(op_val, 6.6, &program.tool(op_val, &["flat_endmill", "end_mill"], Default::default()).unwrap())
            .expect("finish_wall");
        assert!(wall.is_none(), "single-pass side_bore_finish must return finish_wall = None");
        let ae = tp["metadata"]["engagement"]["ae_mm"].as_f64().unwrap_or(0.0);
        assert!((ae - 0.3).abs() < 1e-3, "expected radial engagement 0.30 mm, got {ae}");
    }

    let report = face_check(&part, &plan_dict, Some(&cutters), None).expect("face_check");
    assert_eq!(report["status"], json!("made"), "both Ø6.6 side bores must be made: {report}");
}

/// #2326 guard: a larger Ø12.0 mm side bore circular-milled with a Ø6.0 mm end mill
/// (`rough_diameter = 10.56 mm`, diametral clearance = 4.56 mm >= 0.35 mm) must STILL emit
/// both `op35_side_bore_rough_01` and `op36_side_bore_finish_01` (with `rough_diameter = 10.56`).
#[test]
fn issue_2326_larger_side_bore_keeps_rough_and_finish_passes() {
    ensure_test_hooks();

    let dims = json!({
        "x_min": -30.0, "x_max": 30.0,
        "y_min": -25.0, "y_max": 25.0,
        "z_min": -15.0, "z_max": 15.0,
        "width": 60.0, "depth": 50.0, "height": 30.0
    });
    let f10 = json!({
        "id": "F10",
        "type": "cylinder",
        "material_side": "internal",
        "diameter": 12.0,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
        "center": {"x": -24.0, "y": 0.0, "z": 0.0},
        "bbox": {"x_min": -30.0, "x_max": -18.0, "y_min": -6.0, "y_max": 6.0, "z_min": -6.0, "z_max": 6.0},
        "analytic_geometry": {
            "radius_mm": 6.0,
            "axis_origin_mm": [-30.0, 0.0, 0.0],
            "axis_direction": [1.0, 0.0, 0.0],
            "axial_range_mm": [-30.0, -18.0]
        }
    });
    let part = json!({
        "bounding_box": dims,
        "faces": [f10.clone()],
        "holes": [{
            "id": "F10",
            "diameter": 12.0,
            "depth": 12.0,
            "through": false,
            "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
            "center": {"x": -24.0, "y": 0.0, "z": 0.0},
            "bbox": f10["bbox"]
        }]
    });

    let cutters = OwnedCutters::__init__(
        vec![json!({
            "id": "em-6",
            "assembly_id": "asm-em-6",
            "category": "end_mill",
            "name": "Ø6.0 Carbide End Mill",
            "diameter_mm": 6.0,
            "flute_mm": 18.0,
            "reach_mm": 25.0,
            "flutes": 4,
            "tool_material": "carbide",
            "source": "owned"
        })],
        None,
        None,
    );

    let body = body_with_analysis("side-bore-12mm", "steel", "EN8", part.clone());
    let plan = MachiningGeometryPlanBuilder
        .build(&body, None, Some(&cutters), "")
        .expect("build 12mm side bore plan");

    let rough_ops: Vec<&MachiningPlanOperation> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "side_bore_rough")
        .collect();
    let finish_ops: Vec<&MachiningPlanOperation> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "side_bore_finish")
        .collect();
    assert_eq!(rough_ops.len(), 1, "Ø12.0 mm bore with Ø6.0 mm cutter must keep op35_side_bore_rough");
    assert_eq!(finish_ops.len(), 1, "Ø12.0 mm bore with Ø6.0 mm cutter must keep op36_side_bore_finish");
    assert!((rough_ops[0].params["diameter"].as_f64().unwrap() - 10.56).abs() < 1e-6);
    assert!((finish_ops[0].params["diameter"].as_f64().unwrap() - 12.0).abs() < 1e-6);
    assert!((finish_ops[0].params["rough_diameter"].as_f64().unwrap() - 10.56).abs() < 1e-6);

    let (cutting, machine, snapshot_tool) = issue_2326_cutting_and_machine();
    for op in [rough_ops[0], finish_ops[0]] {
        let timed = milling_hole_seconds(&op.params, Some(&cutting), &json!({}), Some(&machine), Some("steel"))
            .expect("milling_hole_seconds");
        assert!(timed["seconds"].as_f64().is_some_and(|s| s > 0.0), "op {} failed: {timed}", op.id);
    }

    let plan_dict = plan.to_dict();
    let snapshot = json!({"selected_machine_id": "vmc-1", "tools": [snapshot_tool]});
    let mut program = MathematicalProgram::__init__(
        &plan_dict,
        part,
        &snapshot,
        &cutters.items,
        &machine,
        &cutting,
    )
    .expect("MathematicalProgram::__init__");
    for op_val in plan_dict["operations"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|o| matches!(o["operation_type"].as_str(), Some("side_bore_rough" | "side_bore_finish")))
    {
        let native = program.hole(op_val, None).expect("MathematicalProgram::hole");
        assert_eq!(native.len(), 1);
        if op_val["operation_type"] == json!("side_bore_finish") {
            let wall = program
                .finish_wall(op_val, 12.0, &program.tool(op_val, &["flat_endmill", "end_mill"], Default::default()).unwrap())
                .expect("finish_wall");
            assert!(
                wall.is_some_and(|w| (w - 0.72).abs() < 1e-6),
                "two-pass side_bore_finish must keep 0.72 mm finish wall, got {wall:?}"
            );
        }
    }
}

/// #2326 diagnostic clarity: `cutting_data_model::milling_hole_seconds` must report an oversized
/// end mill (`m >= diameter`) with a distinct message instead of blaming missing diameter/flutes.
#[test]
fn issue_2326_cutting_data_model_reports_oversized_end_mill_clearly() {
    let (cutting, machine, _) = issue_2326_cutting_and_machine();
    let oversized = milling_hole_seconds(
        &json!({
            "method": "circular_interpolation",
            "diameter": 5.808,
            "depth": 9.5,
            "through": false,
            "tool": {"diameter_mm": 6.0, "flutes": 4, "tool_material": "carbide"}
        }),
        Some(&cutting),
        &json!({}),
        Some(&machine),
        Some("steel"),
    )
    .expect("milling_hole_seconds oversized");
    assert!(oversized["seconds"].is_null());
    assert_eq!(
        oversized["reason"],
        json!("The end mill diameter is not smaller than the hole diameter.")
    );

    let missing_flutes = milling_hole_seconds(
        &json!({
            "method": "circular_interpolation",
            "diameter": 12.0,
            "depth": 9.5,
            "through": false,
            "tool": {"diameter_mm": 6.0, "tool_material": "carbide"}
        }),
        Some(&cutting),
        &json!({}),
        Some(&machine),
        Some("steel"),
    )
    .expect("milling_hole_seconds missing flutes");
    assert!(missing_flutes["seconds"].is_null());
    assert_eq!(
        missing_flutes["reason"],
        json!("The end mill has no recorded diameter or number of flutes.")
    );
}
