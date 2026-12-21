//! Permanent synthetic regression tests for reopened GitHub Issues #2302 and #2303.
//!
//! Every test uses self-contained synthetic geometry and tool records (zero dependency on `.tmp/`).

use d2cnc_milling_cam::face_check::face_check;
use d2cnc_milling_cam::face_steps::milling_face_steps;
use d2cnc_milling_cam::machining_plan::{_entry_cone_items, MachiningGeometryPlanBuilder};
use d2cnc_milling_cam::milling_hole_methods::OwnedCutters;
use d2cnc_milling_cam::milling_setup_plan::hole_access;
use d2cnc_milling_cam::milling_step_document::{
    build_step_document, fast_review_check, volume_balance_from_document, UNEXPLAINED_MM3_LIMIT,
    UNEXPLAINED_SHARE_LIMIT,
};
use d2cnc_milling_cam::milling_time::formula_program;
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::Once;

fn init_stock_engine() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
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

fn square_loop(face_plane_axis: &str, coord: f64, u0: f64, u1: f64, v0: f64, v1: f64, prefix: &str) -> Value {
    let pt = |u: f64, v: f64| match face_plane_axis {
        "x" => json!([coord, u, v]),
        "y" => json!([u, coord, v]),
        _ => json!([u, v, coord]),
    };
    let p00 = pt(u0, v0);
    let p10 = pt(u1, v0);
    let p11 = pt(u1, v1);
    let p01 = pt(u0, v1);
    json!({
        "is_outer": true,
        "points_3d": [p00, p10, p11, p01],
        "edge_ids": [format!("{prefix}1"), format!("{prefix}2"), format!("{prefix}3"), format!("{prefix}4")],
        "segments": [
            {"type": "line", "edge_id": format!("{prefix}1"), "points_3d": [p00, p10]},
            {"type": "line", "edge_id": format!("{prefix}2"), "points_3d": [p10, p11]},
            {"type": "line", "edge_id": format!("{prefix}3"), "points_3d": [p11, p01]},
            {"type": "line", "edge_id": format!("{prefix}4"), "points_3d": [p01, p00]}
        ]
    })
}

/// #2302 (PT-009862 / PT-009866 / PT-008968): `side_bore_rough`/`side_bore_finish` store their
/// cylinder face id in `row["feature_ids"]`, and fallback centers must shift by `frame.origin`.
#[test]
fn reopen_2302_side_bore_volume_accounting_uses_feature_ids_and_origin_offset() {
    // 40 x 40 x 30 mm block centered at STEP coordinates (100, 50, 20), with an X-axis blind bore
    // Ø16.6 mm x 30 mm deep from +X (x = 90..120, center y=50, z=20). Volume = pi * 8.3^2 * 30 = 6492.7 mm^3.
    let bore_vol = std::f64::consts::PI * 8.3f64.powi(2) * 30.0;
    let part_vol = 40.0 * 40.0 * 30.0 - bore_vol;

    let part_with_face = json!({
        "bounding_box": {"x_min": 80.0, "x_max": 120.0, "y_min": 30.0, "y_max": 70.0, "z_min": 5.0, "z_max": 35.0},
        "volume": part_vol,
        "volume_is_exact": true,
        "faces": [
            {
                "id": "F6",
                "type": "cylinder",
                "axis_name": "x",
                "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                "material_side": "internal",
                "analytic_geometry": {
                    "radius_mm": 8.3,
                    "axis_origin_mm": [90.0, 50.0, 20.0],
                    "axial_range_mm": [90.0, 120.0]
                },
                "bbox": {"x_min": 90.0, "x_max": 120.0, "y_min": 41.7, "y_max": 58.3, "z_min": 11.7, "z_max": 28.3}
            }
        ]
    });

    let review = json!({
        "stock": {"length": 44.0, "width": 44.0, "height": 34.0, "datums": {"stock_center_offset_mm": 0.0}},
        "finished_envelope": {"length": 40.0, "width": 40.0, "height": 30.0, "center_mm": {"x": 100.0, "y": 50.0, "z": 20.0}},
        "operations": [
            {"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": ">Z", "depth": 2.0}},
            {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": "<Z", "depth": 2.0}},
            {
                "id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready", "feature_ids": [],
                "params": {"face_selector": ">Z", "depth": 30.0, "profile": {"type": "rect", "length": 40.0, "width": 40.0, "cx": 0.0, "cy": 0.0}}
            },
            {
                "id": "op35_side_bore_rough_01", "operation_type": "side_bore_rough", "status": "ready", "feature_ids": ["F6"],
                "params": {"face_selector": ">X", "diameter": 15.6, "depth": 30.0, "cx": 0.0, "cy": 0.0, "through": false, "method": "circular_interpolation"}
            },
            {
                "id": "op36_side_bore_finish_01", "operation_type": "side_bore_finish", "status": "ready", "feature_ids": ["F6"],
                "params": {"face_selector": ">X", "diameter": 16.6, "depth": 30.0, "cx": 0.0, "cy": 0.0, "through": false, "method": "circular_interpolation"}
            }
        ]
    });

    // Case 1: With matching B-rep face F6 discovered via row["feature_ids"]
    let fast = fast_review_check(&review, &part_with_face, None).unwrap();
    let doc = build_step_document(&review, &part_with_face, None).unwrap();
    let u_mm3 = fast.volume_balance["unexplained_mm3"].as_f64().unwrap();
    let u_share = fast.volume_balance["unexplained_share"].as_f64().unwrap();
    assert_eq!(fast.volume_balance["unexplained_mm3"], doc["unexplained_mm3"]);
    assert!(
        u_mm3.abs() < 150.0 && u_share.abs() < UNEXPLAINED_SHARE_LIMIT,
        "side_bore via row.feature_ids should remove full bore volume, got u_mm3={u_mm3}, u_share={u_share}"
    );

    // Case 2: Fallback without B-rep face must still shift (cx, cy) by frame.origin (50, 20)
    // (stock matches part on X so fallback `frame.entry - depth` equals exact 30 mm bore depth).
    let mut review_fb = review.clone();
    review_fb["stock"]["length"] = json!(40.0);
    let part_no_face = json!({
        "bounding_box": {"x_min": 80.0, "x_max": 120.0, "y_min": 30.0, "y_max": 70.0, "z_min": 5.0, "z_max": 35.0},
        "volume": part_vol,
        "volume_is_exact": true,
        "faces": []
    });
    let fast_fb = fast_review_check(&review_fb, &part_no_face, None).unwrap();
    let fb_mm3 = fast_fb.volume_balance["unexplained_mm3"].as_f64().unwrap();
    let fb_share = fast_fb.volume_balance["unexplained_share"].as_f64().unwrap();
    assert!(
        fb_mm3.abs() < 150.0 && fb_share.abs() < UNEXPLAINED_SHARE_LIMIT,
        "side_bore fallback center must offset by frame.origin, got fb_mm3={fb_mm3}, fb_share={fb_share}"
    );
}

/// #2302: Sinker EDM burn volume in `coverage` is credited as `sinker_edm_mm3` without weakening
/// the strict 1% / 500 mm^3 unexplained-stock gate for genuine unmachined milling stock.
#[test]
fn reopen_2302_sinker_edm_burn_volume_credited_without_weakening_gate() {
    let cavity_vol = 2000.0;
    let part_vol = 40.0 * 40.0 * 20.0 - cavity_vol;
    let part = json!({
        "bounding_box": {"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": -10.0, "z_max": 10.0},
        "volume": part_vol,
        "volume_is_exact": true,
        "faces": []
    });
    let base_ops = json!([
        {"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": ">Z", "depth": 2.0}},
        {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": "<Z", "depth": 2.0}},
        {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready", "feature_ids": [], "params": {"face_selector": ">Z", "depth": 20.0, "profile": {"type": "rect", "length": 40.0, "width": 40.0, "cx": 0.0, "cy": 0.0}}}
    ]);

    // Without sinker EDM credit, the 2000 mm^3 unmachined cavity MUST trip the gate.
    let review_no_edm = json!({
        "stock": {"length": 44.0, "width": 44.0, "height": 24.0, "datums": {"stock_center_offset_mm": 0.0}},
        "finished_envelope": {"length": 40.0, "width": 40.0, "height": 20.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
        "operations": base_ops,
        "coverage": {}
    });
    let fast_no = fast_review_check(&review_no_edm, &part, None).unwrap();
    assert!(fast_no.volume_balance["unexplained_mm3"].as_f64().unwrap() > UNEXPLAINED_MM3_LIMIT);
    assert!(fast_no.volume_balance["unexplained_share"].as_f64().unwrap() > UNEXPLAINED_SHARE_LIMIT);
    assert_eq!(fast_no.volume_balance["sinker_edm_mm3"], json!(0.0));

    // With sinker EDM handoff credit (2000 mm^3), unexplained drops to ~0 in both fast and full document.
    let review_with_edm = json!({
        "stock": {"length": 44.0, "width": 44.0, "height": 24.0, "datums": {"stock_center_offset_mm": 0.0}},
        "finished_envelope": {"length": 40.0, "width": 40.0, "height": 20.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
        "operations": base_ops,
        "coverage": {"sinker_edm_burn_volume_mm3": cavity_vol}
    });
    let fast_yes = fast_review_check(&review_with_edm, &part, None).unwrap();
    let doc_yes = build_step_document(&review_with_edm, &part, None).unwrap();
    let vb_doc = volume_balance_from_document(&doc_yes);
    assert_eq!(fast_yes.volume_balance["sinker_edm_mm3"], json!(2000.0));
    assert_eq!(vb_doc["sinker_edm_mm3"], json!(2000.0));
    assert!(fast_yes.volume_balance["unexplained_mm3"].as_f64().unwrap().abs() < 1.0);
    assert_eq!(fast_yes.volume_balance["unexplained_mm3"], vb_doc["unexplained_mm3"]);
}

/// #2303 (PT-010095 / PT-010083 / PT-010107): `alloy_steel` + `4140` resolves to shop cutters
/// tagged with `steel_4140` (including owned `VM11-EM10` Ø10 flute=30 reach=45 for 22 mm walls).
#[test]
fn reopen_2303_alloy_steel_4140_matches_steel_4140_vm11_em10_22mm_wall() {
    init_stock_engine();
    let faces = json!([
        {"id": "F3", "type": "cylinder", "material_side": "internal", "angular_span_deg": 360.0,
         "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 25.0, "y": 20.0, "z": 11.0},
         "analytic_geometry": {"radius_mm": 6.3, "axis_origin_mm": [25.0, 20.0, 0.0], "axial_range_mm": [0.0, 22.0]},
         "bbox": {"x_min": 18.7, "x_max": 31.3, "y_min": 13.7, "y_max": 26.3, "z_min": 0.0, "z_max": 22.0}}
    ]);
    let holes = json!([{
        "id": "F3", "face_id": "F3", "source_face_ids": ["F3"],
        "diameter": 12.6, "depth": 22.0, "through": true,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 25.0, "y": 20.0, "z": 11.0}
    }]);
    let body = body_with_analysis(
        "b1",
        "alloy_steel",
        "4140",
        json!({
            "bounding_box": {"x_min": 0.0, "x_max": 50.0, "y_min": 0.0, "y_max": 40.0, "z_min": 0.0, "z_max": 22.0},
            "faces": faces,
            "holes": holes,
            "machining_features": {"faces": faces, "holes": holes}
        }),
    );
    let cutters = OwnedCutters::__init__(
        vec![
            json!({
                "id": "vm11-em10",
                "category": "end_mill",
                "name": "Solid-carbide end mill Ø10 4F 75L, 55 HRC",
                "diameter_mm": 10.0,
                "flute_mm": 30.0,
                "reach_mm": 45.0,
                "source": "owned",
                "materials": ["steel_4140", "stainless_304"]
            }),
            json!({
                "id": "short-unassigned-em6",
                "category": "end_mill",
                "name": "Loose Ø6 short end mill",
                "diameter_mm": 6.0,
                "flute_mm": 12.0,
                "reach_mm": 18.0,
                "source": "owned"
            }),
        ],
        None,
        None,
    );
    let plan = MachiningGeometryPlanBuilder.build(&body, None, Some(&cutters), "").unwrap();
    let bore_op = plan
        .operations
        .iter()
        .find(|op| op.operation_type == "bore" || op.operation_type == "drill")
        .expect("Ø12.6 x 22 mm hole should be planned via VM11-EM10 under steel_4140 alias");
    assert_eq!(bore_op.status, "ready", "bore op should be ready: {:?}", bore_op.coverage_note);
    assert_eq!(bore_op.params["tool"]["id"], json!("vm11-em10"));
}

/// #2303 (PT-009515 / PT-010099): `_entry_cone_items` must ignore steep structural/collet tapers
/// (10.1° included angle) and coaxial cones whose minor diameter is far larger than the hole.
#[test]
fn reopen_2303_entry_cone_items_rejects_steep_collet_taper_and_mismatched_minor_diameter() {
    let dims = json!({
        "x_min": -20.0, "x_max": 20.0, "x_center": 0.0, "length": 40.0,
        "y_min": -20.0, "y_max": 20.0, "y_center": 0.0, "width": 40.0,
        "z_min": -25.0, "z_max": 45.0, "z_center": 10.0, "height": 70.0
    });
    let hole = json!({
        "id": "F26", "face_id": "F26", "source_face_ids": ["F26"],
        "diameter": 9.48, "depth": 60.0,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 0.0, "y": 0.0, "z": 15.0}
    });
    let part_faces = vec![
        json!({
            "id": "F26", "type": "cylinder", "material_side": "internal",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": {"x": 0.0, "y": 0.0, "z": 15.0},
            "analytic_geometry": {"radius_mm": 4.74, "axial_range_mm": [-15.9, 45.0]}
        }),
        // 10.1° collet taper Ø26.6 -> Ø34.4 coaxial with Ø9.48 hole F26 (PT-009515 F6)
        json!({
            "id": "F6", "type": "cone", "material_side": "internal",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": {"x": 0.0, "y": 0.0, "z": -17.3},
            "open_side": "-Z",
            "analytic_geometry": {
                "included_angle_deg": 10.1,
                "minor_diameter_mm": 26.6,
                "major_diameter_mm": 34.4
            },
            "bbox": {"x_min": -17.2, "x_max": 17.2, "y_min": -17.2, "y_max": 17.2, "z_min": -24.1, "z_max": -10.5}
        }),
        // Real 90° entry chamfer on the +Z end of Ø9.48 hole F26 (must STILL be detected!)
        json!({
            "id": "F27", "type": "cone", "material_side": "internal",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": {"x": 0.0, "y": 0.0, "z": 44.5},
            "open_side": "+Z",
            "analytic_geometry": {
                "included_angle_deg": 90.0,
                "minor_diameter_mm": 9.48,
                "major_diameter_mm": 11.48
            },
            "bbox": {"x_min": -5.74, "x_max": 5.74, "y_min": -5.74, "y_max": 5.74, "z_min": 44.0, "z_max": 45.0}
        }),
    ];
    let hole_refs = vec![&hole];
    let mut csks: Vec<Value> = vec![];
    let mut key_of = HashMap::new();
    key_of.insert(&hole as *const Value as usize, "F26".to_string());
    let hole_face = |_: &Value| Some(">Z".to_string());
    let placed = |_: &Value, _: &str| Ok((0.0, 0.0));

    let entries = _entry_cone_items(&part_faces, &hole_refs, &mut csks, &dims, &hole_face, &placed, &key_of).unwrap();
    assert_eq!(entries.len(), 1, "expected only real 90° entry chamfer F27, got {entries:?}");
    assert_eq!(entries[0]["face_ids"], json!(["F27"]));
}

/// #2303 (PT-009979 F15+F16): A >=270° cross-hole-interrupted internal cylinder in
/// `cylindrical_grooves` capped by a coaxial 118° blind drill-point cone is promoted to a drilled
/// blind hole, and `face_check` credits the 118° cone to that hole's drill op (never "The
/// countersink step is not planned yet.").
#[test]
fn reopen_2303_interrupted_blind_hole_with_drill_point_cone_not_countersink() {
    init_stock_engine();
    let faces = json!([
        {"id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 15.0, "area": 1200.0,
         "bbox": {"x_min": 0.0, "x_max": 40.0, "y_min": -15.0, "y_max": 15.0, "z_min": 15.0, "z_max": 15.0}},
        {"id": "F2", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": -15.0, "area": 1200.0,
         "bbox": {"x_min": 0.0, "x_max": 40.0, "y_min": -15.0, "y_max": 15.0, "z_min": -15.0, "z_max": -15.0}},
        {"id": "F15", "type": "cylinder", "material_side": "internal", "angular_span_deg": 328.27,
         "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 35.0, "y": 0.0, "z": 0.0},
         "analytic_geometry": {"radius_mm": 4.4, "axis_origin_mm": [30.0, 0.0, 0.0], "axial_range_mm": [30.0, 40.0]},
         "bbox": {"x_min": 30.0, "x_max": 40.0, "y_min": -4.4, "y_max": 4.4, "z_min": -4.4, "z_max": 4.4}},
        {"id": "F16", "type": "cone", "material_side": "internal", "angular_span_deg": 360.0,
         "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 28.7, "y": 0.0, "z": 0.0},
         "analytic_geometry": {"included_angle_deg": 118.0, "minor_diameter_mm": 0.0, "major_diameter_mm": 8.8},
         "bbox": {"x_min": 27.356, "x_max": 30.0, "y_min": -4.4, "y_max": 4.4, "z_min": -4.4, "z_max": 4.4}}
    ]);
    let part = json!({
        "bounding_box": {"x_min": 0.0, "x_max": 40.0, "y_min": -15.0, "y_max": 15.0, "z_min": -15.0, "z_max": 15.0},
        "faces": faces,
        "holes": [],
        "countersinks": [{"id": "countersink-face-16", "face_id": "F16", "diameter": 8.8, "angle": 118.0}]
    });
    let body = body_with_analysis(
        "b-9979",
        "stainless",
        "316l",
        json!({
            "bounding_box": part["bounding_box"],
            "faces": faces,
            "holes": [],
            "countersinks": part["countersinks"],
            "machining_features": {
                "faces": faces,
                "holes": [],
                "cylindrical_grooves": [
                    {
                        "id": "groove-1", "source_face_id": "F15", "source_face_ids": ["F15"],
                        "diameter": 8.8, "depth": 10.0, "angular_span_deg": 328.27,
                        "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 35.0, "y": 0.0, "z": 0.0}
                    }
                ]
            }
        }),
    );
    let cutters = OwnedCutters::__init__(
        vec![
            json!({"id": "em10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 30.0, "reach_mm": 45.0, "source": "owned", "materials": ["stainless_316l"]}),
            json!({"id": "drill-8-8", "category": "drill_bit", "diameter_mm": 8.8, "flute_mm": 81.0, "reach_mm": 81.0, "source": "owned", "assembly_id": "ASM-D88", "materials": ["stainless_316l"]}),
        ],
        None,
        None,
    );
    let plan = MachiningGeometryPlanBuilder.build(&body, None, Some(&cutters), "").unwrap();
    assert!(
        plan.operations.iter().any(|op| op.operation_type == "side_drill" && op.status == "ready" && op.feature_ids.contains(&"F15".to_string())),
        "expected F15 to be promoted to ready side_drill, ops={:?}",
        plan.operations.iter().map(|o| (&o.id, &o.operation_type, &o.status, &o.feature_ids)).collect::<Vec<_>>()
    );
    assert!(
        !plan.operations.iter().any(|op| op.operation_type == "countersink" && op.status != "ready"),
        "should not emit unavailable countersink for drill-point cone F16"
    );

    let report = face_check(&part, &plan.to_dict(), Some(&cutters), None).unwrap();
    let f16 = report["rows"].as_array().unwrap().iter().find(|r| r["id"] == "F16").unwrap();
    assert_eq!(f16["status"], json!("made"), "F16 drill point should be made: {f16}");
    assert_eq!(f16["by"], json!("hole"));
}

/// #2302 + #2303 (PT-010079 F13/F22/F24 & PT-009515 F20..F23/F9/F24): An open-top annular groove
/// (internal outer cylinder enclosing a coaxial external cylindrical island) is removed from
/// `all_holes`, machined as a `level_rough` on its annular floor, and credited in `face_check`.
#[test]
fn reopen_2302_2303_annular_oring_groove_planned_as_level_not_blocked_hole() {
    init_stock_engine();
    let faces = json!([
        {"id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 10.0, "area": 1000.0,
         "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 10.0, "z_max": 10.0}},
        {"id": "F2", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 0.0, "area": 3600.0,
         "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 0.0}},
        // Annular O-ring groove outer wall (r=20, z=7..10)
        {"id": "F13", "type": "cylinder", "material_side": "internal", "angular_span_deg": 360.0,
         "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 8.5},
         "analytic_geometry": {"radius_mm": 20.0, "axis_origin_mm": [0.0, 0.0, 7.0], "axis_direction": [0.0, 0.0, 1.0], "axial_range_mm": [7.0, 10.0]},
         "bbox": {"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": 7.0, "z_max": 10.0}},
        // Coaxial external island cylinder (r=15, z=7..10) -> 5 mm wide groove
        {"id": "F24", "type": "cylinder", "material_side": "external", "angular_span_deg": 360.0,
         "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 8.5},
         "analytic_geometry": {"radius_mm": 15.0, "axis_origin_mm": [0.0, 0.0, 7.0], "axis_direction": [0.0, 0.0, 1.0], "axial_range_mm": [7.0, 10.0]},
         "bbox": {"x_min": -15.0, "x_max": 15.0, "y_min": -15.0, "y_max": 15.0, "z_min": 7.0, "z_max": 10.0}},
        // Annular groove floor at z=7.0
        {"id": "F22", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 7.0, "area": 549.8,
         "bbox": {"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": 7.0, "z_max": 7.0},
         "loops": [
             {"is_outer": true, "edge_ids": ["E_OUT"], "segments": [{"type": "circle", "edge_id": "E_OUT", "points_3d": [[20.0, 0.0, 7.0], [0.0, 20.0, 7.0], [-20.0, 0.0, 7.0]]}]},
             {"is_outer": false, "edge_ids": ["E_IN"], "segments": [{"type": "circle", "edge_id": "E_IN", "points_3d": [[15.0, 0.0, 7.0], [0.0, 15.0, 7.0], [-15.0, 0.0, 7.0]]}]}
         ]}
    ]);
    let holes = json!([{
        "id": "F13", "face_id": "F13", "source_face_ids": ["F13"],
        "diameter": 40.0, "depth": 3.0, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 8.5}
    }]);
    let part = json!({
        "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 10.0},
        "faces": faces,
        "holes": holes
    });
    let body = body_with_analysis(
        "b-10079",
        "stainless",
        "304",
        json!({
            "bounding_box": part["bounding_box"],
            "faces": faces,
            "holes": holes,
            "machining_features": {"faces": faces, "holes": holes}
        }),
    );
    let cutters = OwnedCutters::__init__(
        vec![json!({"id": "em4", "category": "end_mill", "diameter_mm": 4.0, "flute_mm": 10.0, "reach_mm": 16.0, "source": "owned", "materials": ["stainless_304"]})],
        None,
        None,
    );
    let plan = MachiningGeometryPlanBuilder.build(&body, None, Some(&cutters), "").unwrap();
    assert!(
        plan.operations.iter().any(|op| op.operation_type == "level_rough" && op.feature_ids.contains(&"F22".to_string())),
        "annular floor F22 should be planned as level_rough"
    );
    let report = face_check(&part, &plan.to_dict(), Some(&cutters), None).unwrap();
    for fid in ["F13", "F22", "F24"] {
        let row = report["rows"].as_array().unwrap().iter().find(|r| r["id"] == fid).unwrap();
        assert_eq!(row["status"], json!("made"), "{fid} should be made: {row}");
    }
}

/// #2303 (PT-008951 F22/F25/F26): A vertical hole opening directly into a `+Z` slot floor milled
/// through an external horizontal cylinder is reachable from `>Z` — while a genuine downward-facing
/// overhang roof between the slot floor and the cylinder STILL blocks access.
#[test]
fn reopen_2303_hole_access_unblocks_slotted_cylinder_but_preserves_overhang_gate() {
    let hole = json!({
        "id": "F22", "face_id": "F22", "source_face_ids": ["F22"],
        "diameter": 2.0, "depth": 8.2,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": -48.0, "y": 0.0, "z": 101.6}
    });
    let base_faces = vec![
        json!({
            "id": "F22", "type": "cylinder", "material_side": "internal",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -48.0, "y": 0.0, "z": 101.6},
            "analytic_geometry": {"radius_mm": 1.0, "axial_range_mm": [97.5, 105.7]},
            "bbox": {"x_min": -49.0, "x_max": -47.0, "y_min": -1.0, "y_max": 1.0, "z_min": 97.5, "z_max": 105.7}
        }),
        // Blind floor at z=97.5
        json!({
            "id": "F25", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 97.5, "area": 3.14,
            "bbox": {"x_min": -49.0, "x_max": -47.0, "y_min": -1.0, "y_max": 1.0, "z_min": 97.5, "z_max": 97.5}
        }),
        // Open top slot floor at z=105.7 cut through cylinder F3
        json!({
            "id": "F17", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 105.7, "area": 45.0,
            "bbox": {"x_min": -50.0, "x_max": -35.0, "y_min": -1.5, "y_max": 1.5, "z_min": 105.7, "z_max": 105.7}
        }),
        // External X-axis cylinder whose mathematical surface passes z=106.7 above the slot
        json!({
            "id": "F3", "type": "cylinder", "material_side": "external",
            "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -42.5, "y": 0.0, "z": 86.7},
            "analytic_geometry": {"radius_mm": 20.0, "axis_origin_mm": [-50.0, 0.0, 86.7], "axial_range_mm": [-50.0, -35.0]},
            "bbox": {"x_min": -50.0, "x_max": -35.0, "y_min": -20.0, "y_max": 20.0, "z_min": 66.7, "z_max": 106.7}
        }),
    ];
    let access_open = hole_access(&hole, &base_faces).unwrap();
    assert_eq!(access_open["directions"], json!([">Z"]), "slotted cylinder must not falsely block >Z: {access_open}");

    // Now add a real downward-facing overhang plane at z=106.2 between z=105.7 and z=106.7 -> MUST stay blocked!
    let mut with_overhang = base_faces;
    with_overhang.push(json!({
        "id": "F99", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 106.2, "area": 45.0,
        "bbox": {"x_min": -50.0, "x_max": -35.0, "y_min": -2.0, "y_max": 2.0, "z_min": 106.2, "z_max": 106.2},
        "loops": [square_loop("z", 106.2, -50.0, -35.0, -2.0, 2.0, "E_OVH_")]
    }));
    let access_blocked = hole_access(&hole, &with_overhang).unwrap();
    assert_eq!(access_blocked["directions"], json!([]), "genuine overhang roof must STILL block >Z: {access_blocked}");
}

/// #2303 (PT-010000 & PT-009869): Open-sided `profile_pocket` reliefs do not treat their narrow
/// open relief width as a closed pocket width; and multi-setup `level_rough` steps claim a wall
/// only when their union covers 100% of the wall's surface.
#[test]
fn reopen_2303_open_sided_profile_pocket_and_multi_setup_level_wall() {
    // 1) Open-sided 3.0 mm wide relief pocket cut by Ø10 mm end mill (PT-010000 op15_prismatic_housing_profile)
    let plan = json!({
        "stock": {"length": 44.0, "width": 30.0, "height": 30.0, "material": "stainless_316l"},
        "finished_envelope": {"length": 39.0, "width": 26.0, "height": 26.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
        "operations": [
            {
                "id": "op15_prismatic_housing_profile",
                "operation_type": "profile_pocket",
                "status": "ready",
                "params": {
                    "face_selector": ">Z",
                    "relief_depth": 13.0,
                    "pockets": [
                        {"width": 3.0, "length": 43.0, "depth": 13.0, "cx": 0.0, "cy": 13.5, "open_sides": ["+y", "+x", "-x"]}
                    ]
                }
            }
        ]
    });
    let part = json!({"bounding_box": {"x_min": -19.5, "x_max": 19.5, "y_min": -13.0, "y_max": 13.0, "z_min": -13.0, "z_max": 13.0}, "faces": []});
    let cutters = OwnedCutters::__init__(
        vec![json!({
            "id": "em10",
            "assembly_id": "ASM-EM10",
            "category": "end_mill",
            "diameter_mm": 10.0,
            "flute_mm": 22.0,
            "reach_mm": 35.0,
            "stickout_mm": 35.0,
            "shank_diameter_mm": 10.0,
            "flutes": 4,
            "source": "owned"
        })],
        None,
        None,
    );
    let cutting = json!({
        "end_mill": {
            "vc_m_min": 80.0,
            "fz_mm": 0.05,
            "feed_per_tooth_ratio": 0.005,
            "kc_n_mm2": 2100.0,
            "ap_ratio": 0.5,
            "ae_ratio": 0.3
        },
        "finish": {
            "vc_m_min": 90.0,
            "fz_mm": 0.03,
            "feed_per_tooth_ratio": 0.003
        }
    });
    let rates = json!({
        "roughing_depth_ratio": 0.5,
        "roughing_width_ratio": 0.3,
        "milling_pocket_depth_ratio": 0.5,
        "milling_pocket_stepover_ratio": 0.3,
        "deflection_limit_mm": 0.1,
        "finish_deflection_limit_mm": 0.05
    });
    let machine = json!({
        "code": "VM11",
        "rapid_rate_mm_min": 24000.0,
        "tool_change_seconds": 6.0,
        "maximum_spindle_speed_rpm": 10000.0,
        "max_cutting_feed_mm_min": 8000.0,
        "spindle_power_kw": 11.0
    });
    let prog = formula_program(&plan, &part, Some(&cutters), Some(&cutting), &rates, Some(&machine), Some(1000.0), None, Some("stainless"), Some("M"), 1, Some(0.1)).unwrap();
    assert_eq!(prog["status"], json!("complete"), "open-sided 3mm relief pocket should accept Ø10 end mill: {prog}");
    let step = prog["operations"].as_array().unwrap().iter().find(|o| o["id"] == "op15_prismatic_housing_profile").unwrap();
    assert!(step["cutting_seconds"].as_f64().unwrap_or(0.0) > 0.0, "expected positive cutting_seconds: {step}");

    // 2) Continuous vertical wall F12 covered by opposite >Z (z >= 0) and <Z (z <= 0) level_rough steps
    let wall_part = json!({
        "bounding_box": {"x_min": 0.0, "x_max": 40.0, "y_min": -10.0, "y_max": 10.0, "z_min": -10.0, "z_max": 10.0},
        "faces": [
            {"id": "F7", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 0.0, "area": 400.0,
             "bbox": {"x_min": 0.0, "x_max": 20.0, "y_min": -10.0, "y_max": 10.0, "z_min": 0.0, "z_max": 0.0},
             "loops": [square_loop("z", 0.0, 0.0, 20.0, -10.0, 10.0, "E_TOP_")]},
            {"id": "F9", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 0.0, "area": 400.0,
             "bbox": {"x_min": 0.0, "x_max": 20.0, "y_min": -10.0, "y_max": 10.0, "z_min": 0.0, "z_max": 0.0},
             "loops": [square_loop("z", 0.0, 0.0, 20.0, -10.0, 10.0, "E_BOT_")]},
            // Wall at x=20 spanning z=-10..+10 sharing edges E_TOP_2 and E_BOT_2
            {"id": "F12", "type": "plane", "axis": "x", "outward_side": "-X", "coordinate": 20.0, "area": 400.0,
             "bbox": {"x_min": 20.0, "x_max": 20.0, "y_min": -10.0, "y_max": 10.0, "z_min": -10.0, "z_max": 10.0},
             "loops": [{
                 "is_outer": true,
                 "edge_ids": ["E_TOP_2", "E_BOT_2", "E_W3", "E_W4"],
                 "segments": [
                     {"type": "line", "edge_id": "E_TOP_2", "points_3d": [[20.0, -10.0, 10.0], [20.0, 10.0, 10.0]]},
                     {"type": "line", "edge_id": "E_W3", "points_3d": [[20.0, 10.0, 10.0], [20.0, 10.0, -10.0]]},
                     {"type": "line", "edge_id": "E_BOT_2", "points_3d": [[20.0, 10.0, -10.0], [20.0, -10.0, -10.0]]},
                     {"type": "line", "edge_id": "E_W4", "points_3d": [[20.0, -10.0, -10.0], [20.0, -10.0, 10.0]]}
                 ]
             }]}
        ]
    });
    let both_plan = json!({
        "operations": [
            {"id": "op14_level_rough_1", "operation_type": "level_rough", "status": "ready", "feature_ids": ["F7"], "params": {"face_selector": ">Z", "levels": [{"id": "F7"}]}},
            {"id": "op14_level_rough_2", "operation_type": "level_rough", "status": "ready", "feature_ids": ["F9"], "params": {"face_selector": "<Z", "levels": [{"id": "F9"}]}}
        ]
    });
    let named_both = milling_face_steps(&wall_part, &both_plan).unwrap();
    assert!(named_both.contains_key("F12"), "wall covered 100% by >Z and <Z level_rough must be claimed: {named_both:?}");

    // If ONLY >Z is planned (missing <Z), F12 must remain unclaimed!
    let top_only_plan = json!({
        "operations": [
            {"id": "op14_level_rough_1", "operation_type": "level_rough", "status": "ready", "feature_ids": ["F7"], "params": {"face_selector": ">Z", "levels": [{"id": "F7"}]}}
        ]
    });
    let named_top = milling_face_steps(&wall_part, &top_only_plan).unwrap();
    assert!(!named_top.contains_key("F12"), "partially covered wall must NOT be claimed: {named_top:?}");
}

// =========================================================================
// Issue #2307 permanent synthetic regression tests (Fixes 1, 2, 3, 4, 5, 7)
// =========================================================================

#[test]
fn issue_2307_coaxial_island_without_planar_annular_floor_keeps_hole_planned() {
    // Regression for PT-010367 (F7 Ø12.8 x 1.3 mm enclosing coaxial external boss F11 R3.975):
    // When there is NO reachable planar annular floor for `level_rough` to own the bore,
    // `has_coaxial_island` must NOT drop F7 from `all_holes`.
    init_stock_engine();
    let analysis = json!({
        "bounding_box": {"x_min": -10.0, "x_max": 10.0, "y_min": -9.0, "y_max": 9.0, "z_min": -7.36, "z_max": 7.36},
        "holes": [
            {"id": "hole-F7", "face_id": "F7", "diameter": 12.8, "depth": 1.3,
             "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -6.71},
             "through": false, "source": "cylindrical_surface"}
        ],
        "faces": [
            {"id": "F3", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 7.36, "area": 360.0,
             "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -9.0, "y_max": 9.0, "z_min": 7.36, "z_max": 7.36}},
            {"id": "F12", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": -7.36, "area": 230.0,
             "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -9.0, "y_max": 9.0, "z_min": -7.36, "z_max": -7.36}},
            // Internal cylinder F7 (Ø12.8, z=-7.36..-6.06) with NO flat annular floor at z=-6.06 (joins a fillet/cone)
            {"id": "F7", "type": "cylinder", "material_side": "internal", "diameter": 12.8, "depth": 1.3,
             "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -6.71},
             "bbox": {"x_min": -6.4, "x_max": 6.4, "y_min": -6.4, "y_max": 6.4, "z_min": -7.36, "z_max": -6.06}},
            // Coaxial external boss F11 (Ø7.95, overlapping axially z=-7.36..-1.0)
            {"id": "F11", "type": "cylinder", "material_side": "external", "diameter": 7.95, "depth": 6.36,
             "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -4.18},
             "bbox": {"x_min": -3.975, "x_max": 3.975, "y_min": -3.975, "y_max": 3.975, "z_min": -7.36, "z_max": -1.0}}
        ],
        "machining_features": {
            "source": "pythonocc_topology",
            "holes": [
                {"id": "hole-F7", "face_id": "F7", "diameter": 12.8, "depth": 1.3,
                 "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -6.71},
                 "through": false, "source": "cylindrical_surface"}
            ],
            "faces": [
                {"id": "F3", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 7.36, "area": 360.0,
                 "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -9.0, "y_max": 9.0, "z_min": 7.36, "z_max": 7.36}},
                {"id": "F12", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": -7.36, "area": 230.0,
                 "bbox": {"x_min": -10.0, "x_max": 10.0, "y_min": -9.0, "y_max": 9.0, "z_min": -7.36, "z_max": -7.36}},
                {"id": "F7", "type": "cylinder", "material_side": "internal", "diameter": 12.8, "depth": 1.3,
                 "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -6.71},
                 "bbox": {"x_min": -6.4, "x_max": 6.4, "y_min": -6.4, "y_max": 6.4, "z_min": -7.36, "z_max": -6.06}},
                {"id": "F11", "type": "cylinder", "material_side": "external", "diameter": 7.95, "depth": 6.36,
                 "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": -4.18},
                 "bbox": {"x_min": -3.975, "x_max": 3.975, "y_min": -3.975, "y_max": 3.975, "z_min": -7.36, "z_max": -1.0}}
            ],
            "planar_levels": [], "planar_steps": [], "pockets": [], "slots": [], "profiles": []
        }
    });
    let cutters = OwnedCutters::__init__(
        vec![
            json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 30.0, "source": "owned", "owned": true}),
            json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 40.0, "source": "owned", "owned": true}),
            json!({"id": "d-12.8", "category": "drill_bit", "diameter_mm": 12.8, "flute_mm": 80.0, "reach_mm": 100.0, "source": "catalogue", "owned": false}),
        ],
        None,
        None,
    );
    let body = body_with_analysis("PT-010367-synth", "stainless", "316L", analysis);
    let plan = MachiningGeometryPlanBuilder.build(&body, None, Some(&cutters), "").unwrap().to_dict();
    let ops = plan["operations"].as_array().unwrap();
    let f7_planned = ops.iter().any(|op| {
        op["feature_ids"]
            .as_array()
            .is_some_and(|fs| fs.iter().any(|f| f == "F7" || f == "hole-F7"))
    });
    assert!(f7_planned, "F7 must remain planned when no planar annular floor exists for level_rough: {ops:?}");
}

#[test]
fn issue_2307_silhouette_protruding_horizontal_boss_and_surface_finish_cylinder_volume() {
    // Regression for PT-010277 (hose_carrier):
    // 1) `_silhouette_profile_with_faces` folds protruding horizontal exterior cylinder F17 into
    //    `profile-silhouette` so `finish_envelope` cuts the true stepped outline instead of bbox.
    // 2) Ready `surface_finish` on protruding horizontal cylinder F17 accounts for the exact
    //    air/spandrel volume outside the cylinder without leaving `no_volume_rule` or >1% stock.
    use d2cnc_milling_cam::brep_feature_extractor::BrepFeatureExtractor;

    let bbox = json!({
        "x_min": 0.0, "x_max": 60.0, "y_min": -14.0, "y_max": 14.0, "z_min": 0.0, "z_max": 20.0
    });
    // Z-planar profiles only cover x=0..50 (y=-9..9 for x=0..40, y=-14..14 for x=40..50),
    // leaving horizontal cylinder F17 protruding at x=50..60, y=-7..7, z=3..17 (R=7).
    // Coordinates in profile points are part-centered (cx=30, cy=0).
    let candidates = vec![
        json!({
            "id": "profile-F2",
            "profile": {"points": [[10.0, -14.0], [20.0, -14.0], [20.0, 14.0], [10.0, 14.0]], "area": 280.0}
        }),
        json!({
            "id": "profile-F6",
            "profile": {"points": [[-30.0, -9.0], [10.0, -9.0], [10.0, 9.0], [-30.0, 9.0]], "area": 720.0}
        }),
    ];
    let faces = vec![
        json!({"id": "F2", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 20.0,
               "bbox": {"x_min": 40.0, "x_max": 50.0, "y_min": -14.0, "y_max": 14.0, "z_min": 20.0, "z_max": 20.0}}),
        json!({"id": "F6", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 20.0,
               "bbox": {"x_min": 0.0, "x_max": 40.0, "y_min": -9.0, "y_max": 9.0, "z_min": 20.0, "z_max": 20.0}}),
        json!({"id": "F17", "type": "cylinder", "material_side": "external",
               "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
               "center": {"x": 55.0, "y": 0.0, "z": 10.0},
               "analytic_geometry": {"radius_mm": 7.0, "axis_origin_mm": [55.0, 0.0, 10.0]},
               "bbox": {"x_min": 50.0, "x_max": 60.0, "y_min": -7.0, "y_max": 7.0, "z_min": 3.0, "z_max": 17.0}}),
    ];
    let sil = BrepFeatureExtractor::_silhouette_profile_with_faces(&candidates, &faces, &bbox)
        .unwrap()
        .expect("expected augmented profile-silhouette");
    assert_eq!(sil["id"], json!("profile-silhouette"));
    let sil_len = sil["length"].as_f64().unwrap();
    let sil_wid = sil["width"].as_f64().unwrap();
    assert!((sil_len - 60.0).abs() < 0.2, "silhouette must span full X=60 including F17, got {sil_len}");
    assert!((sil_wid - 28.0).abs() < 0.2, "silhouette must span full Y=28, got {sil_wid}");
    let sil_area = sil["area"].as_f64().unwrap();
    // Exact silhouette area = 40*18 + 10*28 + 10*14 = 1140 mm² (well below 60*28 = 1680 mm² bbox!)
    assert!((sil_area - 1140.0).abs() < 5.0, "expected stepped silhouette area ~1140 mm², got {sil_area}");

    // Now verify volume balance WITH ready surface_finish on F17 vs WITHOUT it:
    let exact_part_vol = 40.0 * 18.0 * 20.0 + 10.0 * 28.0 * 20.0 + std::f64::consts::PI * 7.0 * 7.0 * 10.0;
    let part = json!({
        "bounding_box": bbox,
        "volume": exact_part_vol,
        "volume_is_exact": true,
        "faces": faces,
        "profiles": [sil.clone()]
    });
    let base_ops = vec![
        json!({"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready",
               "params": {"face_selector": ">Z", "depth": 2.0}}),
        json!({"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready",
               "params": {"face_selector": "<Z", "depth": 2.0}}),
        json!({"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready",
               "feature_ids": ["profile-silhouette"],
               "params": {"face_selector": ">Z", "depth": 22.0, "profile": sil["profile"],
                          "tool": {"id": "em-6", "diameter_mm": 6.0}}}),
    ];
    let stock = json!({
        "length": 64.0, "width": 32.0, "height": 24.0, "material": "stainless_420",
        "datums": {"stock_top_mm": 12.0, "stock_bottom_mm": -12.0, "part_top_mm": 10.0, "part_bottom_mm": -10.0}
    });
    let finished_env = json!({"center_mm": {"x": 30.0, "y": 0.0, "z": 10.0}, "length": 60.0, "width": 28.0, "height": 20.0});
    // Without surface_finish on F17: ~1260 mm³ of stock around F17 remains unexplained (>500 mm³ & >1%)!
    let rev_without = json!({"stock": stock, "finished_envelope": finished_env, "operations": base_ops});
    let fast_without = fast_review_check(&rev_without, &part, None).unwrap();
    let u_without = fast_without.volume_balance["unexplained_mm3"].as_f64().unwrap();
    assert!(u_without > UNEXPLAINED_MM3_LIMIT, "unplanned cylinder must still fail unexplained gate: {u_without}");

    // With ready surface_finish on F17: unexplained drops to ~0 (<1% & <500 mm³) and no_volume_rule == []!
    let mut ops_with = base_ops;
    ops_with.push(json!({
        "id": "op80_surface_finish_gap_01", "operation_type": "surface_finish", "status": "ready",
        "feature_ids": ["F17"],
        "params": {"face_selector": ">Z", "faces": [{"id": "F17"}], "tool": {"id": "bm-6", "diameter_mm": 6.0}}
    }));
    let rev_with = json!({"stock": stock, "finished_envelope": finished_env, "operations": ops_with});
    let fast_with = fast_review_check(&rev_with, &part, None).unwrap();
    let doc_with = build_step_document(&rev_with, &part, None).unwrap();
    assert_eq!(fast_with.volume_balance["no_volume_rule"], json!([]));
    let u_with = fast_with.volume_balance["unexplained_mm3"].as_f64().unwrap();
    let share_with = fast_with.volume_balance["unexplained_share"].as_f64().unwrap();
    assert!(u_with.abs() < UNEXPLAINED_MM3_LIMIT && share_with.abs() < UNEXPLAINED_SHARE_LIMIT,
        "expected <1% / <500 mm³ unexplained after F17 surface_finish, got {u_with} mm³ ({share_with})");
    assert!((doc_with["unexplained_mm3"].as_f64().unwrap() - u_with).abs() < 1.0);
}

#[test]
fn issue_2307_turned_profile_side_profile_curved_cylinder_removes_exact_spandrel_without_gouging_planes() {
    // Regression for PT-010138 (backing_bar F3 R47.7 mm external cylinder crown):
    // `turned_profile` with `approach = "side_profile"` must shift part-centered `regions[].box`
    // by `frame.origin` and subtract the cylinder disc so exact spandrel waste is removed without
    // gouging the cylinder, while planar `side_profile` regions return empty cut (no `no_volume_rule`).
    let r: f64 = 47.7;
    let half_w: f64 = 15.0; // y in [-15, 15]
    let crown_h = r - (r * r - half_w * half_w).sqrt(); // ~2.42 mm
    let len_x: f64 = 156.2;
    let base_h: f64 = 20.0;
    let total_h = base_h + crown_h;
    // Shift part bbox away from origin (like PT-010138 at z=82..106.7) to prove frame.origin offset works!
    let z0 = 80.0;
    let z_cyl_center = z0 + total_h - r;
    let half_angle = (half_w / r).asin();
    let seg_area = r * r * half_angle - half_w * (r * r - half_w * half_w).sqrt();
    let exact_spandrel_vol = (2.0 * half_w * crown_h - seg_area) * len_x;
    let exact_part_vol = (2.0 * half_w * base_h + seg_area) * len_x;

    let part = json!({
        "bounding_box": {
            "x_min": 0.0, "x_max": len_x, "y_min": -half_w, "y_max": half_w,
            "z_min": z0, "z_max": z0 + total_h
        },
        "volume": exact_part_vol,
        "volume_is_exact": true,
        "faces": [
            {"id": "F3", "type": "cylinder", "material_side": "external",
             "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
             "center": {"x": len_x / 2.0, "y": 0.0, "z": z_cyl_center},
             "analytic_geometry": {"radius_mm": r, "axis_origin_mm": [len_x / 2.0, 0.0, z_cyl_center]},
             "bbox": {"x_min": 0.0, "x_max": len_x, "y_min": -half_w, "y_max": half_w,
                      "z_min": z0 + base_h, "z_max": z0 + total_h}},
            {"id": "F_SLOPE", "type": "plane", "axis": "y", "outward_side": "+Y", "coordinate": half_w,
             "normal": {"x": 0.0, "y": 0.707, "z": 0.707},
             "bbox": {"x_min": 0.0, "x_max": len_x, "y_min": 0.0, "y_max": half_w,
                      "z_min": z0, "z_max": z0 + base_h}}
        ]
    });
    let stock = json!({
        "length": len_x + 4.0, "width": 2.0 * half_w + 4.0, "height": total_h + 4.0,
        "material": "copper_cucrzr",
        "datums": {
            "stock_top_mm": total_h / 2.0 + 2.0, "stock_bottom_mm": -(total_h / 2.0 + 2.0),
            "part_top_mm": total_h / 2.0, "part_bottom_mm": -total_h / 2.0
        }
    });
    let review = json!({
        "stock": stock,
        "finished_envelope": {
            "center_mm": {"x": len_x / 2.0, "y": 0.0, "z": z0 + total_h / 2.0},
            "length": len_x, "width": 2.0 * half_w, "height": total_h
        },
        "operations": [
            {"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready",
             "params": {"face_selector": ">Z", "depth": 2.0}},
            {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready",
             "params": {"face_selector": "<Z", "depth": 2.0}},
            {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready",
             "params": {"face_selector": ">Z", "depth": total_h + 2.0,
                        "profile": {"type": "rect", "length": len_x, "width": 2.0 * half_w},
                        "tool": {"id": "em-10", "diameter_mm": 10.0}}},
            {"id": "op56_side_profile_01", "operation_type": "turned_profile", "status": "ready",
             "feature_ids": ["F3"],
             "params": {
                 "face_selector": ">X", "approach": "side_profile", "axis": "x",
                 "regions": [{"face": "F3", "box": [-half_w, half_w, total_h / 2.0 - crown_h, total_h / 2.0],
                              "depth_mm": len_x + 2.0}]
             }},
            // Sloped plane side_profile region must NOT gouge solid and must NOT emit no_volume_rule
            {"id": "op56_side_profile_plane", "operation_type": "turned_profile", "status": "ready",
             "feature_ids": ["F_SLOPE"],
             "params": {
                 "face_selector": ">X", "approach": "side_profile", "axis": "x",
                 "regions": [{"face": "F_SLOPE", "box": [0.0, half_w, -total_h / 2.0, total_h / 2.0 - crown_h],
                              "depth_mm": len_x + 2.0}]
             }}
        ]
    });
    let fast = fast_review_check(&review, &part, None).unwrap();
    let doc = build_step_document(&review, &part, None).unwrap();
    assert_eq!(fast.volume_balance["no_volume_rule"], json!([]));
    let u = fast.volume_balance["unexplained_mm3"].as_f64().unwrap();
    let share = fast.volume_balance["unexplained_share"].as_f64().unwrap();
    assert!(exact_spandrel_vol > 3000.0, "sanity: synthetic crown spandrel should be >3000 mm³");
    assert!(u.abs() < UNEXPLAINED_MM3_LIMIT && share.abs() < UNEXPLAINED_SHARE_LIMIT,
        "curved side_profile must remove exact spandrel without gouging planes: u={u}, share={share}");
    assert!((doc["unexplained_mm3"].as_f64().unwrap() - u).abs() < 1.0);
}

#[test]
fn issue_2307_wire_edm_sharp_internal_corner_clears_stays_only_when_conductive_and_active() {
    // Regression for PT-010095 (cover_holder, alloy_steel/4140):
    // An outer notched profile (narrow 6 mm x 12 mm notch on a 60 x 60 x 30 mm block) cut by a
    // Ø16 end mill leaves an unreachable sharp internal notch wedge (~2160 mm³ staying).
    // 1) Without EDM features -> stays_mm3 > 0 and fast.staying_steps non-empty (blocked).
    // 2) With active through `wire_edm` `sharp_internal_corner` + conductive `alloy_steel_4140` -> stays == 0.
    // 3) With non-conductive material (`plastic_delrin`) -> stays STILL > 0 (strictly blocked!).
    let l_pts = json!([
        [-30.0, -30.0], [30.0, -30.0], [30.0, 30.0],
        [2.25, 30.0], [2.25, 14.0], [-2.25, 14.0], [-2.25, 30.0], [-30.0, 30.0]
    ]);
    let part = json!({
        "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": -15.0, "z_max": 15.0},
        "volume": (60.0 * 60.0 - 4.5 * 16.0) * 30.0,
        "volume_is_exact": true,
        "faces": [
            {"id": "F1", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
             "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 15.0,
             "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 15.0, "z_max": 15.0},
             "loops": [{"points": l_pts}]},
            // Notch walls F3 (face_id 2) at y=14, x=-2.25..2.25 and F9 (face_id 8) at x=-2.25, y=14..30
            {"id": "F3", "type": "plane", "axis": "y", "side": "+Y", "outward_side": "+Y", "coordinate": 14.0,
             "bbox": {"x_min": -2.25, "x_max": 2.25, "y_min": 14.0, "y_max": 14.0, "z_min": -15.0, "z_max": 15.0}},
            {"id": "F9", "type": "plane", "axis": "x", "side": "+X", "outward_side": "+X", "coordinate": -2.25,
             "bbox": {"x_min": -2.25, "x_max": -2.25, "y_min": 14.0, "y_max": 30.0, "z_min": -15.0, "z_max": 15.0}}
        ],
        "profiles": [{"id": "profile-F1", "profile": {"points": l_pts}}]
    });
    let make_review = |mat: &str| json!({
        "stock": {
            "length": 64.0, "width": 64.0, "height": 34.0, "material": mat,
            "datums": {"stock_frame": "part_centered_mm", "stock_top_mm": 17.0, "stock_bottom_mm": -17.0, "part_top_mm": 15.0, "part_bottom_mm": -15.0}
        },
        "finished_envelope": {"center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}, "length": 60.0, "width": 60.0, "height": 30.0},
        "operations": [
            {"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready",
             "params": {"face_selector": ">Z", "depth": 2.0}},
            {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready",
             "params": {"face_selector": "<Z", "depth": 2.0}},
            {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready",
             "feature_ids": ["profile-F1"],
             "params": {"face_selector": ">Z", "depth": 32.0,
                        "profile": {"type": "polygon", "points": l_pts},
                        "rest_tools": [{"diameter_mm": 4.0, "reach_mm": 15.0, "label": "D4", "tool": {"catalog_id": "CAT-4", "diameter_mm": 4.0}}]},
             "native_operations": [{"tool": {"diameter_mm": 16.0, "reach_mm": 40.0}}]}
        ]
    });
    let edm_feats = json!([{
        "id": "edm-1", "kind": "sharp_internal_corner", "method": "wire_edm",
        "through": true, "axis": [0.0, 0.0, 1.0], "face_ids": [2, 8]
    }]);

    // 1) Conductive WITHOUT EDM -> stays > 0
    let rev_steel = make_review("alloy_steel_4140");
    let fast_no_edm = fast_review_check(&rev_steel, &part, None).unwrap();
    assert!(fast_no_edm.volume_balance["stays_mm3"].as_f64().unwrap() > 100.0,
        "without wire EDM handoff, sharp internal corner must stay blocked: {:?}", fast_no_edm.volume_balance);
    assert!(!fast_no_edm.staying_steps.is_empty());

    // 2) Conductive WITH active through wire_edm sharp_internal_corner -> stays == 0
    let fast_with_edm = fast_review_check(&rev_steel, &part, Some(&edm_feats)).unwrap();
    let doc_with_edm = build_step_document(&rev_steel, &part, Some(&edm_feats)).unwrap();
    assert_eq!(fast_with_edm.volume_balance["stays_mm3"].as_f64().unwrap(), 0.0,
        "active wire EDM sharp_internal_corner on conductive steel must clear stays: {:?}", fast_with_edm.volume_balance);
    assert!(fast_with_edm.staying_steps.is_empty());
    let doc_stays: f64 = doc_with_edm["steps"].as_array().unwrap().iter().filter_map(|s| s["stays_mm3"].as_f64()).sum();
    assert_eq!(doc_stays, 0.0);

    // 3) Non-conductive material WITH EDM features -> MUST stay blocked!
    let rev_plastic = make_review("plastic_delrin");
    let fast_plastic = fast_review_check(&rev_plastic, &part, Some(&edm_feats)).unwrap();
    assert!(fast_plastic.volume_balance["stays_mm3"].as_f64().unwrap() > 100.0,
        "non-conductive material must NEVER credit wire EDM: {:?}", fast_plastic.volume_balance);
    assert!(!fast_plastic.staying_steps.is_empty());
}

#[test]
fn issue_2307_shadowed_flange_shoulder_side_milled_while_enclosed_undercut_stays_blocked() {
    // Regression for PT-010098 (cover_pad F10):
    // 1) An exterior downward-facing (-Z) flange shoulder shadowed from -Z by a wider lower flange
    //    (floor_reach == "none") but radially open between flanges (axial gap 24 mm >= tool_d)
    //    is planned via two-sided `side_extruded_steps` (>X/<X) and passes `face_check`.
    // 2) A genuinely enclosed blind ceiling surrounded by walls on all 4 sides stays blocked!
    use d2cnc_milling_cam::milling_face_gaps::side_extruded_steps;
    use sc_py::{IndexMap, IndexSet};

    let mut dims = IndexMap::new();
    for (k, v) in [
        ("x_min", -30.0), ("x_max", 30.0), ("x_center", 0.0),
        ("y_min", -30.0), ("y_max", 30.0), ("y_center", 0.0),
        ("z_min", 0.0), ("z_max", 100.0), ("z_center", 50.0),
    ] {
        dims.insert(k.to_string(), v);
    }
    let stock = json!({"length": 64.0, "width": 64.0, "height": 104.0, "material": "steel_4140"});
    let cutters = vec![
        json!({"id": "em-12", "category": "end_mill", "diameter_mm": 12.0, "flute_mm": 35.0, "reach_mm": 45.0, "source": "owned", "owned": true}),
    ];

    // Open-necked flange: lower flange z=0..56 (R=30), neck z=56..80 (R=12), upper flange F10 at z=80 (R=15)
    let open_part = json!({
        "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 100.0},
        "faces": [
            {"id": "F4", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 0.0, "area": 2800.0, "normal": {"x": 0.0, "y": 0.0, "z": -1.0},
             "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 0.0, "z_max": 0.0},
             "loops": [square_loop("z", 0.0, -30.0, 30.0, -30.0, 30.0, "E4_")]},
            {"id": "F6", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 56.0, "area": 2400.0, "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
             "bbox": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": 56.0, "z_max": 56.0},
             "loops": [square_loop("z", 56.0, -30.0, 30.0, -30.0, 30.0, "E6_")]},
            {"id": "F10", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": 80.0, "area": 250.0, "normal": {"x": 0.0, "y": 0.0, "z": -1.0},
             "bbox": {"x_min": -15.0, "x_max": 15.0, "y_min": -15.0, "y_max": 15.0, "z_min": 80.0, "z_max": 80.0},
             "loops": [square_loop("z", 80.0, -15.0, 15.0, -15.0, 15.0, "E10_")]},
            {"id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 100.0, "area": 700.0, "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
             "bbox": {"x_min": -15.0, "x_max": 15.0, "y_min": -15.0, "y_max": 15.0, "z_min": 100.0, "z_max": 100.0},
             "loops": [square_loop("z", 100.0, -15.0, 15.0, -15.0, 15.0, "E1_")]}
        ]
    });
    let empty_setups = IndexSet::new();
    let open_ops = side_extruded_steps(&open_part, &["F10".to_string()], &stock, &dims, Some(&cutters), &json!("steel_4140"), &empty_setups).unwrap();
    assert!(!open_ops.is_empty(), "radially open flange shoulder F10 must be planned via side_extruded_steps");
    assert!(open_ops.iter().all(|o| o["status"] == "ready" && o["feature_ids"].as_array().unwrap().contains(&json!("F10"))));

    // Enclosed blind cavity ceiling: surrounded on +X, -X, +Y, -Y by solid walls spanning z=56..80 -> MUST NOT be planned!
    let mut enclosed_faces = open_part["faces"].as_array().unwrap().clone();
    enclosed_faces.extend([
        json!({"id": "W_PX", "type": "plane", "axis": "x", "outward_side": "+X", "coordinate": 25.0, "normal": {"x": 1.0, "y": 0.0, "z": 0.0},
               "bbox": {"x_min": 25.0, "x_max": 25.0, "y_min": -25.0, "y_max": 25.0, "z_min": 56.0, "z_max": 80.0},
               "loops": [square_loop("x", 25.0, -25.0, 25.0, 56.0, 80.0, "EW1_")]}),
        json!({"id": "W_NX", "type": "plane", "axis": "x", "outward_side": "-X", "coordinate": -25.0, "normal": {"x": -1.0, "y": 0.0, "z": 0.0},
               "bbox": {"x_min": -25.0, "x_max": -25.0, "y_min": -25.0, "y_max": 25.0, "z_min": 56.0, "z_max": 80.0},
               "loops": [square_loop("x", -25.0, -25.0, 25.0, 56.0, 80.0, "EW2_")]}),
        json!({"id": "W_PY", "type": "plane", "axis": "y", "outward_side": "+Y", "coordinate": 25.0, "normal": {"x": 0.0, "y": 1.0, "z": 0.0},
               "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": 25.0, "y_max": 25.0, "z_min": 56.0, "z_max": 80.0},
               "loops": [square_loop("y", 25.0, -25.0, 25.0, 56.0, 80.0, "EW3_")]}),
        json!({"id": "W_NY", "type": "plane", "axis": "y", "outward_side": "-Y", "coordinate": -25.0, "normal": {"x": 0.0, "y": -1.0, "z": 0.0},
               "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": -25.0, "y_max": -25.0, "z_min": 56.0, "z_max": 80.0},
               "loops": [square_loop("y", -25.0, -25.0, 25.0, 56.0, 80.0, "EW4_")]}),
    ]);
    let enclosed_part = json!({"bounding_box": open_part["bounding_box"], "faces": enclosed_faces});
    let enclosed_ops = side_extruded_steps(&enclosed_part, &["F10".to_string()], &stock, &dims, Some(&cutters), &json!("steel_4140"), &empty_setups).unwrap();
    assert!(enclosed_ops.is_empty(), "enclosed blind ceiling surrounded on all 4 sides must stay blocked: {enclosed_ops:?}");
}

#[test]
fn issue_2307_split_coaxial_through_cross_hole_plans_full_depth_and_marks_both_faces_made() {
    // Regression for PT-009010 (seat_punch_body F2 + F5 Ø12 cross-hole split by central bore):
    // Both coaxial halves F2 (x=-58..-41) and F5 (x=-75..-58) share one through axis along X
    // (total span 34 mm). The drill step must plan full through depth (~36 mm), merge both F2 and F5
    // into `feature_ids` / `source_face_ids`, and mark BOTH F2 and F5 `made` in `face_check`.
    init_stock_engine();
    let analysis = json!({
        "bounding_box": {"x_min": -75.0, "x_max": -41.0, "y_min": -17.0, "y_max": 17.0, "z_min": -36.0, "z_max": 0.0},
        "holes": [
            {"id": "F2", "face_id": "F2", "diameter": 12.0, "depth": 12.64,
             "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -49.5, "y": 0.0, "z": -18.0},
             "axial_range_mm": [-58.0, -41.0], "through": true, "source": "cylindrical_surface"},
            {"id": "F5", "face_id": "F5", "diameter": 12.0, "depth": 12.64,
             "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -66.5, "y": 0.0, "z": -18.0},
             "axial_range_mm": [-75.0, -58.0], "through": true, "source": "cylindrical_surface"}
        ],
        "faces": [
            {"id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 0.0, "area": 900.0,
             "bbox": {"x_min": -75.0, "x_max": -41.0, "y_min": -17.0, "y_max": 17.0, "z_min": 0.0, "z_max": 0.0}},
            {"id": "F6", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": -36.0, "area": 900.0,
             "bbox": {"x_min": -75.0, "x_max": -41.0, "y_min": -17.0, "y_max": 17.0, "z_min": -36.0, "z_max": -36.0}},
            {"id": "F2", "type": "cylinder", "material_side": "internal", "diameter": 12.0, "depth": 12.64,
             "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -49.5, "y": 0.0, "z": -18.0},
             "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, -18.0], "axis_direction": [1.0, 0.0, 0.0], "radius_mm": 6.0, "axial_range_mm": [-58.0, -41.0]},
             "bbox": {"x_min": -58.0, "x_max": -41.0, "y_min": -6.0, "y_max": 6.0, "z_min": -24.0, "z_max": -12.0}},
            {"id": "F5", "type": "cylinder", "material_side": "internal", "diameter": 12.0, "depth": 12.64,
             "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -66.5, "y": 0.0, "z": -18.0},
             "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, -18.0], "axis_direction": [1.0, 0.0, 0.0], "radius_mm": 6.0, "axial_range_mm": [-75.0, -58.0]},
             "bbox": {"x_min": -75.0, "x_max": -58.0, "y_min": -6.0, "y_max": 6.0, "z_min": -24.0, "z_max": -12.0}}
        ],
        "machining_features": {
            "source": "pythonocc_topology",
            "holes": [
                {"id": "F2", "face_id": "F2", "diameter": 12.0, "depth": 12.64,
                 "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -49.5, "y": 0.0, "z": -18.0},
                 "axial_range_mm": [-58.0, -41.0], "through": true, "source": "cylindrical_surface"},
                {"id": "F5", "face_id": "F5", "diameter": 12.0, "depth": 12.64,
                 "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -66.5, "y": 0.0, "z": -18.0},
                 "axial_range_mm": [-75.0, -58.0], "through": true, "source": "cylindrical_surface"}
            ],
            "faces": [
                {"id": "F1", "type": "plane", "axis": "z", "outward_side": "+Z", "coordinate": 0.0, "area": 900.0,
                 "bbox": {"x_min": -75.0, "x_max": -41.0, "y_min": -17.0, "y_max": 17.0, "z_min": 0.0, "z_max": 0.0}},
                {"id": "F6", "type": "plane", "axis": "z", "outward_side": "-Z", "coordinate": -36.0, "area": 900.0,
                 "bbox": {"x_min": -75.0, "x_max": -41.0, "y_min": -17.0, "y_max": 17.0, "z_min": -36.0, "z_max": -36.0}},
                {"id": "F2", "type": "cylinder", "material_side": "internal", "diameter": 12.0, "depth": 12.64,
                 "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -49.5, "y": 0.0, "z": -18.0},
                 "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, -18.0], "axis_direction": [1.0, 0.0, 0.0], "radius_mm": 6.0, "axial_range_mm": [-58.0, -41.0]},
                 "bbox": {"x_min": -58.0, "x_max": -41.0, "y_min": -6.0, "y_max": 6.0, "z_min": -24.0, "z_max": -12.0}},
                {"id": "F5", "type": "cylinder", "material_side": "internal", "diameter": 12.0, "depth": 12.64,
                 "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -66.5, "y": 0.0, "z": -18.0},
                 "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, -18.0], "axis_direction": [1.0, 0.0, 0.0], "radius_mm": 6.0, "axial_range_mm": [-75.0, -58.0]},
                 "bbox": {"x_min": -75.0, "x_max": -58.0, "y_min": -6.0, "y_max": 6.0, "z_min": -24.0, "z_max": -12.0}}
            ],
            "planar_levels": [], "planar_steps": [], "pockets": [], "slots": [], "profiles": []
        }
    });
    let cutters = OwnedCutters::__init__(
        vec![
            json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 40.0, "source": "owned", "owned": true}),
            json!({"id": "d-12", "category": "drill_bit", "diameter_mm": 12.0, "flute_mm": 101.0, "reach_mm": 101.0, "source": "catalogue", "owned": false}),
        ],
        None,
        None,
    );
    let body = body_with_analysis("PT-009010-synth", "stainless", "304", analysis);
    let plan = MachiningGeometryPlanBuilder.build(&body, None, Some(&cutters), "").unwrap().to_dict();
    let side_op = plan["operations"]
        .as_array()
        .unwrap()
        .iter()
        .find(|o| o["operation_type"] == "side_drill")
        .expect("expected side_drill for F2+F5");
    let feats = side_op["feature_ids"].as_array().unwrap();
    assert!(feats.contains(&json!("F2")) && feats.contains(&json!("F5")),
        "side_drill must claim both F2 and F5: {side_op}");
    let depth = side_op["params"]["holes"][0]["depth"].as_f64().unwrap();
    assert!(depth >= 34.0, "through cross-hole must drill full span >= 34 mm, got {depth}");

    let part_framed = d2cnc_milling_cam::machining_source_analysis::machining_geometry_for_node(
        &body["geometry_data"], None, None,
    ).unwrap();
    let fc = face_check(&part_framed, &plan, Some(&cutters), None).unwrap();
    for fid in ["F2", "F5"] {
        let row = fc["rows"].as_array().unwrap().iter().find(|r| r["id"] == fid).unwrap();
        assert_eq!(row["status"], json!("made"), "face {fid} must be marked made: {row}");
    }
}

/// Audit Bug #4 (PT-010841): laser-cut blank (`stock.source == "laser_blank"`) credits outer
/// laser profile scrap and full-thickness through-holes, and `profile_pocket` operations carrying
/// `feature_ids` without explicit `cx`/`cy` resolve each residual counterbore at its true B-Rep
/// position — while keeping pure milling's strict 1% / 500 mm^3 guard 100% intact.
#[test]
fn audit_bug4_laser_blank_and_feature_id_residual_pockets_balance_without_weakening_pure_milling() {
    // 50 x 40 x 4 mm plate with a 10 x 10 mm corner cutout (laser-cut outer blank),
    // a through-hole Ø6 at (15, 10), and a Ø10 x 1.5 mm counterbore centered at (15, 10)
    // addressed solely via `feature_ids: ["F_CB"]` (like PT-010841 `op17_laser_residual_01`).
    let outer_area = 50.0 * 40.0 - 10.0 * 10.0; // 1900 mm^2
    let through_area = std::f64::consts::PI * 3.0 * 3.0;
    let cb_annulus_area = std::f64::consts::PI * (5.0 * 5.0 - 3.0 * 3.0);
    let part_vol = (outer_area - through_area) * 4.0 - cb_annulus_area * 1.5;

    let circle_pts = |cx: f64, cy: f64, r: f64| -> Vec<Value> {
        (0..32)
            .map(|k| {
                let th = 2.0 * std::f64::consts::PI * (k as f64) / 32.0;
                json!([cx + r * th.cos(), cy + r * th.sin()])
            })
            .collect()
    };
    let skin_outer = json!([
        [-25.0, -20.0],
        [25.0, -20.0],
        [25.0, 10.0],
        [15.0, 10.0],
        [15.0, 20.0],
        [-25.0, 20.0],
    ]);
    let part = json!({
        "bounding_box": {"x_min": -25.0, "x_max": 25.0, "y_min": -20.0, "y_max": 20.0, "z_min": 0.0, "z_max": 4.0},
        "volume": part_vol,
        "volume_is_exact": true,
        "faces": [
            {
                "id": "F_BOT", "type": "plane", "axis": "z", "side": "-Z", "outward_side": "-Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "coordinate": 0.0,
                "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": -20.0, "y_max": 20.0, "z_min": 0.0, "z_max": 0.0},
                "loops": [
                    {"is_outer": true, "points": skin_outer},
                    {"is_outer": false, "points": circle_pts(15.0, -5.0, 3.0)}
                ]
            },
            {
                "id": "F_TOP", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 4.0,
                "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": -20.0, "y_max": 20.0, "z_min": 4.0, "z_max": 4.0},
                "loops": [
                    {"is_outer": true, "points": skin_outer},
                    {"is_outer": false, "points": circle_pts(15.0, -5.0, 5.0)}
                ]
            },
            {
                "id": "F_CB", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 2.5,
                "bbox": {"x_min": 10.0, "x_max": 20.0, "y_min": -10.0, "y_max": 0.0, "z_min": 2.5, "z_max": 2.5},
                "loops": [
                    {"is_outer": true, "points": circle_pts(15.0, -5.0, 5.0)},
                    {"is_outer": false, "points": circle_pts(15.0, -5.0, 3.0)}
                ]
            }
        ]
    });
    let laser_review = json!({
        "stock": {
            "source": "laser_blank",
            "length": 50.0, "width": 40.0, "height": 4.0,
            "outline_mm": [[-25.0, -20.0], [25.0, -20.0], [25.0, 10.0], [15.0, 10.0], [15.0, 20.0], [-25.0, 20.0]],
            "datums": {"stock_center_offset_mm": 0.0}
        },
        "finished_envelope": {"length": 50.0, "width": 40.0, "height": 4.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 2.0}},
        "operations": [
            {
                "id": "op17_laser_residual_01", "operation_type": "profile_pocket", "status": "ready",
                "feature_ids": ["F_CB"],
                "params": {"face_selector": ">Z", "depth": 1.5, "length": 10.0, "width": 10.0, "source": "through_profile_residual"}
            }
        ]
    });
    let doc = build_step_document(&laser_review, &part, None).unwrap();
    let fast = fast_review_check(&laser_review, &part, None).unwrap();
    let unexp = fast.volume_balance["unexplained_mm3"].as_f64().unwrap();
    let share = fast.volume_balance["unexplained_share"].as_f64().unwrap();
    assert!(
        unexp.abs() < 20.0 && share.abs() < 0.02,
        "laser_blank + feature_ids counterbore must balance cleanly, got unexp={unexp}, share={share}, doc={}",
        doc["unexplained_mm3"]
    );
    assert_eq!(doc["unexplained_mm3"], fast.volume_balance["unexplained_mm3"]);

    // Pure milling review (`source != "laser_blank"`, no `turn_*` ops) on the EXACT SAME part
    // without envelope/hole ops MUST still fail the strict 1% / 500 mm^3 guard!
    let pure_mill_review = json!({
        "stock": {"source": "finished_bbox_allowance", "length": 54.0, "width": 44.0, "height": 6.0, "datums": {"stock_center_offset_mm": 0.0}},
        "finished_envelope": {"length": 50.0, "width": 40.0, "height": 4.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 2.0}},
        "operations": [
            {"id": "op10_face", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": ">Z", "depth": 1.0}},
            {"id": "op12_bot", "operation_type": "face_mill", "status": "ready", "feature_ids": [], "params": {"face_selector": "<Z", "depth": 1.0}}
        ]
    });
    let pure_fast = fast_review_check(&pure_mill_review, &part, None).unwrap();
    assert!(
        pure_fast.volume_balance["unexplained_mm3"].as_f64().unwrap() > UNEXPLAINED_MM3_LIMIT
            && pure_fast.volume_balance["unexplained_share"].as_f64().unwrap() > UNEXPLAINED_SHARE_LIMIT,
        "pure milling strict 1% / 500 mm^3 unexplained-stock guard MUST NOT be weakened: {}",
        pure_fast.volume_balance
    );
}

/// Audit Bug #4 (PT-010822 & PT-010877): `turning_prisms` credits coaxial internal cones,
/// `turned_profile` OD rings over `span`, and preserves coaxial external islands inside face grooves.
#[test]
fn audit_bug4_turn_mill_coaxial_internal_cone_and_turned_profile_balance_volume() {
    // Ø40 x 20 mm turned bar (z = 0..20) with:
    // - Upper boss (z = 10..20) turned to Ø24 (`turned_profile` `turned_radius = 12.0`),
    // - Coaxial internal taper cone (z = 0..10, Ø16 -> Ø12, frustum),
    // - Coaxial face groove (z = 0..2, inner boss Ø20 `F_EXT`, outer groove wall Ø30 `F_INT`).
    let cyl_lo = std::f64::consts::PI * 20.0 * 20.0 * 10.0;
    let cyl_hi = std::f64::consts::PI * 12.0 * 12.0 * 10.0;
    let cone_vol = (std::f64::consts::PI * 10.0 / 3.0) * (8.0 * 8.0 + 8.0 * 6.0 + 6.0 * 6.0);
    let groove_vol = std::f64::consts::PI * (15.0 * 15.0 - 10.0 * 10.0) * 2.0;
    let part_vol = cyl_lo + cyl_hi - cone_vol - groove_vol;

    let part = json!({
        "bounding_box": {"x_min": -20.0, "x_max": 20.0, "y_min": -20.0, "y_max": 20.0, "z_min": 0.0, "z_max": 20.0},
        "volume": part_vol,
        "volume_is_exact": true,
        "faces": [
            {
                "id": "F_CONE", "type": "cone", "material_side": "internal",
                "analytic_geometry": {
                    "axis_direction": [0.0, 0.0, -1.0],
                    "axis_origin_mm": [0.0, 0.0, 10.0],
                    "open_direction": [0.0, 0.0, -1.0],
                    "axial_range_mm": [0.0, 10.0],
                    "major_diameter_mm": 16.0,
                    "minor_diameter_mm": 12.0
                }
            },
            {
                "id": "F_EXT", "type": "cylinder", "material_side": "external",
                "analytic_geometry": {
                    "axis_direction": [0.0, 0.0, 1.0],
                    "axis_origin_mm": [0.0, 0.0, 0.0],
                    "axial_range_mm": [0.0, 2.0],
                    "radius_mm": 10.0
                }
            },
            {
                "id": "F_INT", "type": "cylinder", "material_side": "internal",
                "analytic_geometry": {
                    "axis_direction": [0.0, 0.0, 1.0],
                    "axis_origin_mm": [0.0, 0.0, 0.0],
                    "axial_range_mm": [0.0, 2.0],
                    "radius_mm": 15.0
                }
            }
        ]
    });
    let review = json!({
        "stock": {"axis": "Z", "diameter": 44.0, "length": 44.0, "width": 44.0, "height": 22.0, "stock_form": "round_bar", "datums": {"stock_center_offset_mm": 0.0}},
        "finished_envelope": {"length": 40.0, "width": 40.0, "height": 20.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 10.0}},
        "operations": [
            {
                "id": "op20_turn_finish_profile", "operation_type": "turn_finish_profile", "status": "ready",
                "params": {"axis": "Z", "profile_points": [{"x": -10.0, "radius": 20.0}, {"x": 0.0, "radius": 20.0}, {"x": 10.0, "radius": 12.0}]}
            },
            {
                "id": "op45_turned_profile", "operation_type": "turned_profile", "status": "ready",
                "params": {"axis": "z", "approach": "end", "face_selector": ">Z", "span": [10.0, 20.0], "turned_radius": 12.0}
            }
        ]
    });
    let doc = build_step_document(&review, &part, None).unwrap();
    let fast = fast_review_check(&review, &part, None).unwrap();
    let unexp = fast.volume_balance["unexplained_mm3"].as_f64().unwrap();
    let share = fast.volume_balance["unexplained_share"].as_f64().unwrap();
    assert!(
        unexp.abs() < 250.0 && share.abs() < UNEXPLAINED_SHARE_LIMIT,
        "turn_mill cone + turned_profile + face-groove island must balance within 1% / 250 mm^3, got unexp={unexp}, share={share}"
    );
    assert_eq!(doc["unexplained_mm3"], fast.volume_balance["unexplained_mm3"]);
}

/// Issue #2312 (`PT-011784` `receiver`): radial rim holes at ±45°, ±135°, and ±15° must resolve
/// exact `[95.0, 110.0]` axial spans, `approach_plane = 110.0`, `reach_mm = 15.0`, and zero
/// `"Material covers..."` / `"No open end..."` errors under both `v_range_mm` and legacy `v15`
/// `axial_range_mm` payloads.
#[test]
fn issue_2312_pt011784_angled_rim_holes_resolve_under_v_range_and_legacy_v15() {
    let od_face = json!({
        "id": "F1", "type": "cylinder", "material_side": "external",
        "axis_name": "z", "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
        "center": {"x": 0.0, "y": 0.0, "z": 223.5},
        "diameter": 220.0, "length": 25.0, "angular_span_deg": 360.0,
        "analytic_geometry": {
            "radius_mm": 110.0,
            "axis_origin_mm": [0.0, 0.0, 223.5],
            "axis_direction": [0.0, 0.0, 1.0],
            "axial_range_mm": [223.5, 248.5]
        },
        "bbox": {"x_min": -110.0, "x_max": 110.0, "y_min": -110.0, "y_max": 110.0, "z_min": 223.5, "z_max": 248.5}
    });
    let z_mid = 234.0f64;
    let r_floor = 95.0f64;
    let r_od = 110.0f64;
    let hole_r = 4.0f64;
    let disc_area = std::f64::consts::PI * hole_r * hole_r;
    let cyl_area = std::f64::consts::PI * 8.0 * 15.0;

    let cases: &[(&str, &str, f64, &str)] = &[
        ("F8", "F23", 45.0_f64.to_radians(), "@Z+45"),
        ("F10", "F27", 135.0_f64.to_radians(), "@Z-45"),
        ("F13", "F30", (-45.0_f64).to_radians(), "@Z+135"),
        ("F14", "F31", (-15.0_f64).to_radians(), "@Z+105"),
        ("F15", "F32", 15.0_f64.to_radians(), "@Z+75"),
        ("F16", "F33", (-135.0_f64).to_radians(), "@Z-135"),
    ];

    for &use_v_range in &[true, false] {
        for &(cyl_id, floor_id, theta, expected_sel) in cases {
            let (dx, dy) = (theta.cos(), theta.sin());
            let (ox, oy) = (r_floor * dx, r_floor * dy);
            let (ex, ey) = (r_od * dx, r_od * dy);
            let (ax0, ax1) = if ox <= ex { (ox, ex) } else { (ex, ox) };
            let x_lo = ox.min(ex) - hole_r * dy.abs();
            let x_hi = ox.max(ex) + hole_r * dy.abs();
            let y_lo = oy.min(ey) - hole_r * dx.abs();
            let y_hi = oy.max(ey) + hole_r * dx.abs();

            let mut analytic = json!({
                "radius_mm": hole_r,
                "axis_origin_mm": [ox, oy, z_mid],
                "axis_direction": [dx, dy, 0.0],
                "axial_range_mm": [ax0, ax1]
            });
            if use_v_range {
                analytic["v_range_mm"] = json!([0.0, 15.0]);
            }

            let cyl_face = json!({
                "id": cyl_id, "type": "cylinder", "material_side": "internal",
                "axis_name": "x",
                "axis": {"x": dx, "y": dy, "z": 0.0},
                "center": {"x": ox, "y": oy, "z": z_mid},
                "diameter": 8.0, "length": 16.2, "angular_span_deg": 360.0,
                "area": cyl_area,
                "analytic_geometry": analytic,
                "bbox": {
                    "x_min": x_lo, "x_max": x_hi,
                    "y_min": y_lo, "y_max": y_hi,
                    "z_min": z_mid - hole_r, "z_max": z_mid + hole_r
                }
            });
            let floor_face = json!({
                "id": floor_id, "type": "plane",
                "normal": {"x": dx, "y": dy, "z": 0.0},
                "center": {"x": ox, "y": oy, "z": z_mid},
                "area": disc_area,
                "bbox": {
                    "x_min": ox - hole_r * dy.abs(), "x_max": ox + hole_r * dy.abs(),
                    "y_min": oy - hole_r * dx.abs(), "y_max": oy + hole_r * dx.abs(),
                    "z_min": z_mid - hole_r, "z_max": z_mid + hole_r
                }
            });
            let hole = json!({
                "feature_id": cyl_id, "face_id": cyl_id, "source_face_ids": [cyl_id],
                "diameter": 8.0, "depth": 15.0,
                "axis": {"x": dx, "y": dy, "z": 0.0},
                "center": {"x": ox, "y": oy, "z": z_mid}
            });

            let faces = vec![od_face.clone(), cyl_face, floor_face];
            let access = hole_access(&hole, &faces).unwrap();
            let dirs: Vec<&str> = access["directions"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(Value::as_str)
                .collect();
            assert_eq!(
                dirs,
                vec![expected_sel],
                "{cyl_id} (use_v_range={use_v_range}) expected [{expected_sel}], got {access}"
            );
            assert!(
                access["note"].is_null(),
                "{cyl_id} (use_v_range={use_v_range}) expected null note, got {access}"
            );
            let span = access["axial_range_mm"].as_array().unwrap();
            let lo = span[0].as_f64().unwrap();
            let hi = span[1].as_f64().unwrap();
            assert!(
                (lo - 95.0).abs() < 1e-3 && (hi - 110.0).abs() < 1e-3,
                "{cyl_id} (use_v_range={use_v_range}) expected [95, 110], got [{lo}, {hi}]"
            );
            let approach = access["approach_planes"][expected_sel].as_f64().unwrap();
            assert!(
                (approach - 110.0).abs() < 1e-3 && ((approach - lo) - 15.0).abs() < 1e-3,
                "{cyl_id} (use_v_range={use_v_range}) expected approach=110.0 / reach=15.0, got approach={approach}, lo={lo}"
            );
        }
    }
}

/// Issue #2312: YZ-plane 45° angled blind hole (`dx == 0`) must resolve cleanly both with
/// `v_range_mm` and under legacy `v15` payloads where `axial_range_mm` collapsed to `[x, x]`.
#[test]
fn issue_2312_yz_plane_angled_hole_resolves_for_v_range_and_legacy_v15_fallback() {
    let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
    let x_pos = 10.0f64;
    let r_floor = 95.0f64;
    let r_od = 110.0f64;
    let hole_r = 4.0f64;
    let oy = r_floor * inv_s2;
    let oz = r_floor * inv_s2;
    let ey = r_od * inv_s2;
    let ez = r_od * inv_s2;
    let cyl_area = std::f64::consts::PI * 8.0 * 15.0;
    let disc_area = std::f64::consts::PI * hole_r * hole_r;

    let od_face = json!({
        "id": "F_od", "type": "cylinder", "material_side": "external",
        "axis_name": "x", "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
        "center": {"x": 0.0, "y": 0.0, "z": 0.0},
        "diameter": 220.0, "length": 25.0, "angular_span_deg": 360.0,
        "analytic_geometry": {
            "radius_mm": 110.0,
            "axis_origin_mm": [0.0, 0.0, 0.0],
            "axis_direction": [1.0, 0.0, 0.0],
            "axial_range_mm": [0.0, 25.0]
        },
        "bbox": {"x_min": 0.0, "x_max": 25.0, "y_min": -110.0, "y_max": 110.0, "z_min": -110.0, "z_max": 110.0}
    });
    let floor_face = json!({
        "id": "F_floor", "type": "plane",
        "normal": {"x": 0.0, "y": inv_s2, "z": inv_s2},
        "center": {"x": x_pos, "y": oy, "z": oz},
        "area": disc_area,
        "bbox": {
            "x_min": x_pos - hole_r, "x_max": x_pos + hole_r,
            "y_min": oy - hole_r * inv_s2, "y_max": oy + hole_r * inv_s2,
            "z_min": oz - hole_r * inv_s2, "z_max": oz + hole_r * inv_s2
        }
    });
    let hole = json!({
        "feature_id": "F_yz", "face_id": "F_yz", "source_face_ids": ["F_yz"],
        "diameter": 8.0, "depth": 15.0,
        "axis": {"x": 0.0, "y": inv_s2, "z": inv_s2},
        "center": {"x": x_pos, "y": oy, "z": oz}
    });

    for &use_v_range in &[true, false] {
        let mut analytic = json!({
            "radius_mm": hole_r,
            "axis_origin_mm": [x_pos, oy, oz],
            "axis_direction": [0.0, inv_s2, inv_s2],
            "axial_range_mm": [x_pos, x_pos]
        });
        if use_v_range {
            analytic["v_range_mm"] = json!([0.0, 15.0]);
        }
        let cyl_face = json!({
            "id": "F_yz", "type": "cylinder", "material_side": "internal",
            "axis_name": "x",
            "axis": {"x": 0.0, "y": inv_s2, "z": inv_s2},
            "center": {"x": x_pos, "y": oy, "z": oz},
            "diameter": 8.0, "length": 8.0, "angular_span_deg": 360.0,
            "area": cyl_area,
            "analytic_geometry": analytic,
            "bbox": {
                "x_min": x_pos - hole_r, "x_max": x_pos + hole_r,
                "y_min": oy - hole_r * inv_s2, "y_max": ey + hole_r * inv_s2,
                "z_min": oz - hole_r * inv_s2, "z_max": ez + hole_r * inv_s2
            }
        });

        let faces = vec![od_face.clone(), cyl_face, floor_face.clone()];
        let access = hole_access(&hole, &faces).unwrap();
        let dirs: Vec<&str> = access["directions"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(Value::as_str)
            .collect();
        assert_eq!(dirs.len(), 1, "YZ-plane hole (use_v_range={use_v_range}) expected 1 direction, got {access}");
        assert!(
            access["note"].is_null(),
            "YZ-plane hole (use_v_range={use_v_range}) expected null note, got {access}"
        );
        let span = access["axial_range_mm"].as_array().unwrap();
        let lo = span[0].as_f64().unwrap();
        let hi = span[1].as_f64().unwrap();
        assert!(
            (lo - 95.0).abs() < 0.05 && (hi - 110.0).abs() < 0.05,
            "YZ-plane hole (use_v_range={use_v_range}) expected [95, 110], got [{lo}, {hi}]"
        );
        let approach = access["approach_planes"][dirs[0]].as_f64().unwrap();
        assert!(
            (approach - 110.0).abs() < 0.05 && ((approach - lo) - 15.0).abs() < 0.05,
            "YZ-plane hole (use_v_range={use_v_range}) expected approach=110.0 / reach=15.0, got approach={approach}, lo={lo}"
        );
    }

    // Also verify `face_steps::_on_cylinder` honors `v_range_mm` on non-cardinal cylinders.
    let face_with_v = json!({
        "type": "cylinder",
        "analytic_geometry": {
            "radius_mm": hole_r,
            "axis_origin_mm": [x_pos, oy, oz],
            "axis_direction": [0.0, inv_s2, inv_s2],
            "axial_range_mm": [x_pos, x_pos],
            "v_range_mm": [0.0, 15.0]
        }
    });
    let pt_in_1 = json!([x_pos + hole_r, oy + 5.0 * inv_s2, oz + 5.0 * inv_s2]);
    let pt_in_2 = json!([x_pos - hole_r, oy + 10.0 * inv_s2, oz + 10.0 * inv_s2]);
    let pt_out = json!([x_pos + hole_r, oy + 20.0 * inv_s2, oz + 20.0 * inv_s2]);
    assert!(d2cnc_milling_cam::face_steps::_on_cylinder(&face_with_v, &[pt_in_1.clone(), pt_in_2], Some(true)).unwrap());
    assert!(!d2cnc_milling_cam::face_steps::_on_cylinder(&face_with_v, &[pt_in_1, pt_out], Some(true)).unwrap());
}

struct Issue2314Hooks;

impl d2cnc_milling_cam::hooks::MillingCamHooks for Issue2314Hooks {
    fn sharp_corners_chosen(&self, config: &Value) -> bool {
        config.get("milling_sharp_corners") == Some(&Value::Bool(true))
    }

    fn make_groups(&self, rows: &[Vec<Value>]) -> d2cnc_milling_cam::shared::prelude::ScResult<Vec<Value>> {
        use std::collections::BTreeMap;
        let mut grouped: BTreeMap<(String, String), (String, f64, Vec<String>)> = BTreeMap::new();
        for row in rows {
            let kind = row[0].as_str().unwrap_or_default().to_string();
            let radius = row[1].as_f64().unwrap_or(0.0);
            let feat = row[2].as_str().unwrap_or_default().to_string();
            let key = if radius.fract() == 0.0 {
                format!("{kind}:{}", radius as i64)
            } else {
                format!("{kind}:{radius}")
            };
            grouped
                .entry((kind.clone(), key))
                .or_insert_with(|| (kind, radius, Vec::new()))
                .2
                .push(feat);
        }
        let mut out = Vec::new();
        for ((_k, key), (kind, radius, mut features)) in grouped {
            features.sort();
            let sig = format!("sig:{key}:{}", features.join(","));
            out.push(json!({
                "key": key,
                "kind": kind,
                "made_radius_mm": radius,
                "count": features.len(),
                "features": features,
                "signature": sig,
            }));
        }
        Ok(out)
    }

    fn open_groups(&self, groups: &[Value], config: &Value) -> d2cnc_milling_cam::shared::prelude::ScResult<Vec<Value>> {
        let accepted = config.get("accepted_part_changes").and_then(Value::as_object);
        let mut out = Vec::new();
        for group in groups {
            let key = group["key"].as_str().unwrap_or_default();
            let sig = &group["signature"];
            let is_accepted = accepted.and_then(|m| m.get(key)).is_some_and(|v| v == sig);
            if !is_accepted {
                out.push(group.clone());
            }
        }
        Ok(out)
    }

    fn milling_shape_state(
        &self,
        groups: &[Value],
        corners: Option<&Value>,
        config: &Value,
    ) -> d2cnc_milling_cam::shared::prelude::ScResult<String> {
        let Some(corners) = corners.filter(|c| c.is_object() && !c.as_object().unwrap().is_empty()) else {
            return Ok("preparing".to_string());
        };
        let Some(record) = config.get("accepted_shape").filter(|r| r.is_object()) else {
            return Ok("preparing".to_string());
        };
        let sharp = self.sharp_corners_chosen(config);
        let stored_sharp = record.get("sharp").and_then(Value::as_bool).unwrap_or(false);
        let mut stored: Vec<String> = record["groups"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|g| g["signature"].as_str().map(str::to_string))
            .collect();
        let mut current: Vec<String> = groups
            .iter()
            .filter_map(|g| g["signature"].as_str().map(str::to_string))
            .collect();
        stored.sort();
        current.sort();
        let same = record["source"] == json!("milling")
            && stored_sharp == sharp
            && record["source_step_sha256"] == corners["part_step_sha256"]
            && stored == current;
        if same && record["status"] == json!("ready") {
            return Ok("ready".to_string());
        }
        if same && record["status"] == json!("failed") {
            return Ok("failed".to_string());
        }
        Ok("preparing".to_string())
    }
}

fn init_issue_2314_hooks() {
    static HOOK_INIT: Once = Once::new();
    static HOOKS: Issue2314Hooks = Issue2314Hooks;
    HOOK_INIT.call_once(|| {
        let _ = d2cnc_milling_cam::hooks::register_hooks(&HOOKS);
    });
}

/// #2314 (9 stuck milled parts): Part with `pockets = []`, no concave outline, `corner_record = None`,
/// and `open_cavity_corner_rows` Part 2 fallback rows (no `edge_id`/`face_id`, only `face_ids`)
/// accepted MUST NOT deadlock in `accepted_shape_preparing`.
#[test]
fn issue_2314_open_cavity_part2_rows_without_brep_targets_never_deadlock_in_accepted_shape_preparing() {
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    use d2cnc_milling_cam::milling_corners::{
        groups_from_change_rows, open_cavity_corner_rows, order_blocker_from_groups, shape_groups, VERSION,
    };
    use d2cnc_milling_cam::milling_hole_methods::CutterList;

    init_issue_2314_hooks();

    let sha = json!("sha-2314-open-only");
    let analysis = json!({
        "bounding_box": {"x_min": 0.0, "x_max": 60.0, "y_min": 0.0, "y_max": 60.0, "z_min": 0.0, "z_max": 30.0},
        "pockets": [],
        "profiles": [],
        "faces": []
    });
    let rec = part_record(&json!({}), &sha, "0.0.1", &sha, None, Some(&analysis)).unwrap();
    let analysis_sha = rec["analysis_sha256"].clone();
    let mut geometry = json!({
        "step_sha256": sha,
        "step_part_nodes": {"status": "ready", "source_step_sha256": sha, "node_ids": ["0.0.1", "0.0.2"]},
        "step_sorter_parts": {
            "source_step_sha256": sha,
            "nodes": {
                "0.0.1": {
                    "classification": {
                        "edm_features": {
                            "version": 1,
                            "features": [],
                            "measures": [
                                {"profile_id": "profile:2", "axis": [0.0, 1.0, 0.0], "closed": false, "through": false, "depth_mm": 12.0, "face_ids": [3, 4, 5], "min_corner_radius_mm": 0.0},
                                {"profile_id": "profile:5", "axis": [0.0, 0.0, 1.0], "closed": false, "through": false, "depth_mm": 12.0, "face_ids": [4, 5, 6], "min_corner_radius_mm": 0.0}
                            ]
                        }
                    }
                }
            }
        }
    });
    geometry = with_part_record(&geometry, &rec, Some(false)).unwrap();

    let cutters = vec![
        json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 24.0, "source": "owned"}),
    ];
    let base_cfg = json!({"process": "cnc_milling", "material_family": "steel"});
    let rows = open_cavity_corner_rows(&geometry, "0.0.1", CutterList::Plain(&cutters), &base_cfg).unwrap();
    assert!(!rows.is_empty(), "expected open_cavity_corner_rows Part 2 fallback rows");
    assert!(
        rows.iter().all(|r| r.get("edge_id").is_none() && r.get("face_id").is_none()),
        "Part 2 fallback rows must carry no edge_id/face_id: {rows:?}"
    );

    let groups = groups_from_change_rows(&rows).unwrap();
    assert_eq!(groups.len(), 1);
    assert!(
        shape_groups(&groups).is_empty(),
        "shape_groups must exclude open-cavity fallback groups without B-rep edge_id/face_id targets"
    );

    // Before acceptance: still prompts customer to accept the corner radius change.
    let unaccepted = order_blocker_from_groups(&geometry, "0.0.1", &base_cfg, &groups).unwrap();
    assert_eq!(unaccepted.as_ref().map(|(c, _)| c.as_str()), Some("part_changes_not_accepted"));

    // After acceptance, with corner_record = None: MUST NOT deadlock in `accepted_shape_preparing`!
    let mut accepted_map = serde_json::Map::new();
    for g in &groups {
        accepted_map.insert(g["key"].as_str().unwrap().to_string(), g["signature"].clone());
    }
    let accepted_cfg = json!({
        "process": "cnc_milling",
        "material_family": "steel",
        "accepted_part_changes": accepted_map,
    });
    let blocker = order_blocker_from_groups(&geometry, "0.0.1", &accepted_cfg, &groups).unwrap();
    assert_eq!(
        blocker, None,
        "Part 2 fallback rows with corner_record = None must NOT stall in accepted_shape_preparing"
    );

    // Even after corner extraction writes an empty v7 corner_record (`open_corners: []`), still no deadlock.
    geometry["milling_corners"] = json!({
        "0.0.1": {
            "version": VERSION,
            "source_step_sha256": sha,
            "analysis_sha256": analysis_sha,
            "part_step_sha256": "part-sha-001",
            "pockets": {},
            "outline": null,
            "open_corners": []
        }
    });
    let blocker_with_empty_record = order_blocker_from_groups(&geometry, "0.0.1", &accepted_cfg, &groups).unwrap();
    assert_eq!(
        blocker_with_empty_record, None,
        "Part 2 fallback rows with empty corner_record must NOT stall in accepted_shape_preparing"
    );

    // Mixed case (PT-010139): real B-rep edge group + Part 2 fallback group -> only real edge group
    // requires an accepted STEP and enters `accepted_shape_preparing` when accepted_shape is absent.
    let real_group = json!({
        "key": "milling_corner_radius:5",
        "kind": "milling_corner_radius",
        "made_radius_mm": 5.0,
        "count": 2,
        "features": ["profile-F14:E40", "profile-F14:E47"],
        "signature": "sig:milling_corner_radius:5:profile-F14:E40,profile-F14:E47"
    });
    let mut mixed_groups = groups.clone();
    mixed_groups.push(real_group.clone());
    let filtered = shape_groups(&mixed_groups);
    assert_eq!(filtered.len(), 1);
    assert_eq!(filtered[0]["key"], json!("milling_corner_radius:5"));

    let mut mixed_accepted = accepted_cfg.clone();
    mixed_accepted["accepted_part_changes"]["milling_corner_radius:5"] = real_group["signature"].clone();
    let mixed_blocker = order_blocker_from_groups(&geometry, "0.0.1", &mixed_accepted, &mixed_groups).unwrap();
    assert_eq!(
        mixed_blocker.as_ref().map(|(c, _)| c.as_str()),
        Some("accepted_shape_preparing"),
        "real B-rep edge group without accepted_shape must still wait in accepted_shape_preparing"
    );
}

/// #2314: `accepted_shape_failed` message must only mention `"Choose sharp corners"` when
/// `sharp_option.available == true` (and sharp corners are not already chosen).
#[test]
fn issue_2314_accepted_shape_failed_message_only_mentions_sharp_corners_when_available() {
    use d2cnc_milling_cam::hooks::{SHAPE_FAILED, SHAPE_FAILED_NO_SHARP};
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    use d2cnc_milling_cam::milling_corners::{
        order_blocker_from_groups, order_blocker_from_groups_with_sharp, VERSION,
    };

    init_issue_2314_hooks();

    let sha = json!("sha-2314-clamp-head");
    let analysis = json!({
        "bounding_box": {"x_min": 0.0, "x_max": 50.0, "y_min": 0.0, "y_max": 50.0, "z_min": 0.0, "z_max": 20.0},
        "pockets": [],
        "profiles": []
    });
    let rec = part_record(&json!({}), &sha, "__body__", &sha, None, Some(&analysis)).unwrap();
    let analysis_sha = rec["analysis_sha256"].clone();
    let base_geometry = with_part_record(
        &json!({
            "step_sha256": sha,
            "milling_corners": {
                "__body__": {
                    "version": VERSION,
                    "source_step_sha256": sha,
                    "analysis_sha256": analysis_sha,
                    "part_step_sha256": "part-sha-clamp",
                    "pockets": {
                        "profile-F14": [
                            {"edge_id": 40, "length_mm": 19.816, "turn_deg": 90.0},
                            {"edge_id": 47, "length_mm": 19.816, "turn_deg": 90.0}
                        ]
                    },
                    "outline": {"id": "profile-F14", "depth": 21.35},
                    "open_corners": []
                }
            }
        }),
        &rec,
        Some(true),
    )
    .unwrap();

    let group_sig = "sig:milling_corner_radius:5:profile-F14:E40,profile-F14:E47";
    let groups = vec![json!({
        "key": "milling_corner_radius:5",
        "kind": "milling_corner_radius",
        "made_radius_mm": 5.0,
        "count": 2,
        "features": ["profile-F14:E40", "profile-F14:E47"],
        "signature": group_sig
    })];
    let failed_shape = json!({
        "source": "milling",
        "status": "failed",
        "sharp": false,
        "source_step_sha256": "part-sha-clamp",
        "groups": [{"key": "milling_corner_radius:5", "signature": group_sig}],
        "error": "fillet failed"
    });

    // 1. No EDM sharp-corner option in step_sorter (`sharp_option.available == false`): no "Choose sharp corners".
    let cfg_no_sharp = json!({
        "process": "cnc_milling",
        "accepted_part_changes": {"milling_corner_radius:5": group_sig},
        "accepted_shape": failed_shape
    });
    let (code, msg) = order_blocker_from_groups(&base_geometry, "__body__", &cfg_no_sharp, &groups)
        .unwrap()
        .expect("expected accepted_shape_failed blocker");
    assert_eq!(code, "accepted_shape_failed");
    assert_eq!(msg, SHAPE_FAILED_NO_SHARP);
    assert!(!msg.contains("Choose sharp corners"), "unexpected sharp suggestion: {msg}");

    // 2. Explicit `sharp_option.available == true`: mentions "Choose sharp corners".
    let mut cfg_sharp_true = cfg_no_sharp.clone();
    cfg_sharp_true["sharp_option"] = json!({"available": true, "methods": ["wire_edm"], "corners": 2});
    let (code, msg) = order_blocker_from_groups(&base_geometry, "__body__", &cfg_sharp_true, &groups)
        .unwrap()
        .expect("expected accepted_shape_failed blocker");
    assert_eq!(code, "accepted_shape_failed");
    assert_eq!(msg, SHAPE_FAILED);
    assert!(msg.contains("Choose sharp corners"), "expected sharp suggestion: {msg}");

    // 3. Explicit `sharp_option.available == false` overrides step_sorter EDM features.
    let mut geom_with_edm = base_geometry.clone();
    geom_with_edm["step_sorter"] = json!({
        "classification": {
            "edm_features": {
                "version": 1,
                "features": [{
                    "feature_id": "edm-corner-1",
                    "kind": "sharp_internal_corner",
                    "method": "wire_edm",
                    "face_ids": [12, 13]
                }]
            }
        }
    });
    let (code, msg) = order_blocker_from_groups(&geom_with_edm, "__body__", &cfg_no_sharp, &groups)
        .unwrap()
        .expect("expected accepted_shape_failed blocker");
    assert_eq!(code, "accepted_shape_failed");
    assert_eq!(msg, SHAPE_FAILED, "step_sorter sharp_internal_corner should enable sharp suggestion");

    let mut cfg_sharp_false = cfg_no_sharp.clone();
    cfg_sharp_false["sharp_option"] = json!({"available": false, "methods": [], "corners": 0});
    let (code, msg) = order_blocker_from_groups(&geom_with_edm, "__body__", &cfg_sharp_false, &groups)
        .unwrap()
        .expect("expected accepted_shape_failed blocker");
    assert_eq!(code, "accepted_shape_failed");
    assert_eq!(msg, SHAPE_FAILED_NO_SHARP);
    assert!(!msg.contains("Choose sharp corners"));

    // 4. Direct helper override `order_blocker_from_groups_with_sharp`.
    let (_, msg_yes) =
        order_blocker_from_groups_with_sharp(&base_geometry, "__body__", &cfg_no_sharp, &groups, Some(true))
            .unwrap()
            .unwrap();
    let (_, msg_no) =
        order_blocker_from_groups_with_sharp(&geom_with_edm, "__body__", &cfg_no_sharp, &groups, Some(false))
            .unwrap()
            .unwrap();
    assert!(msg_yes.contains("Choose sharp corners"));
    assert!(!msg_no.contains("Choose sharp corners"));
}

/// #2314: `check_inputs_with_open_corners`, `has_open_sharp_cavity_measures`, `has_corner_check_work`,
/// `corners_pending`, and `unchecked_milled` recognize open sharp cavity measures
/// (`closed == false && min_corner_radius_mm == 0.0`) even when `pockets == []` and outline is convex.
#[test]
fn issue_2314_check_inputs_recognizes_open_sharp_cavity_measures() {
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    use d2cnc_milling_cam::milling_corners::{
        check_inputs, check_inputs_with_open_corners, corners_pending, has_corner_check_work,
        has_open_sharp_cavity_measures, unchecked_milled, VERSION,
    };

    let sha = json!("sha-2314-measures");
    let analysis = json!({
        "bounding_box": {"x_min": 0.0, "x_max": 40.0, "y_min": 0.0, "y_max": 40.0, "z_min": 0.0, "z_max": 20.0},
        "pockets": [],
        "profiles": []
    });
    let rec = part_record(&json!({}), &sha, "0.0.1", &sha, None, Some(&analysis)).unwrap();
    let analysis_sha = rec["analysis_sha256"].clone();

    let mut geom_open_sharp = with_part_record(
        &json!({
            "step_sha256": sha,
            "step_part_nodes": {"status": "ready", "source_step_sha256": sha, "node_ids": ["0.0.1", "0.0.2"]},
            "node_configs": {
                "0.0.1": {"process": "cnc_milling"},
                "0.0.2": {"process": "laser_cutting"}
            },
            "milling_corners_status": {
                "version": VERSION,
                "source_sha256": sha,
                "milled_keys": []
            },
            "step_sorter_parts": {
                "source_step_sha256": sha,
                "nodes": {
                    "0.0.1": {
                        "classification": {
                            "edm_features": {
                                "measures": [
                                    {"profile_id": "profile:2", "axis": [0.0, 0.0, 1.0], "closed": false, "depth_mm": 15.0, "face_ids": [3, 4, 5], "min_corner_radius_mm": 0.0}
                                ]
                            }
                        }
                    }
                }
            }
        }),
        &rec,
        Some(false),
    )
    .unwrap();

    // Backward-compatible 3-tuple `check_inputs` still returns empty pockets/outline + analysis_sha.
    let (pockets, outline, a_sha) = check_inputs(&geom_open_sharp, "0.0.1").unwrap();
    assert!(pockets.is_empty());
    assert!(outline.is_none());
    assert_eq!(a_sha, analysis_sha);

    // Open sharp cavity helpers & pending/unchecked_milled all see the work!
    assert!(has_open_sharp_cavity_measures(&geom_open_sharp, "0.0.1"));
    let (_, _, _, has_open) = check_inputs_with_open_corners(&geom_open_sharp, "0.0.1").unwrap();
    assert!(has_open);
    assert!(has_corner_check_work(&geom_open_sharp, "0.0.1").unwrap());
    assert!(corners_pending(&geom_open_sharp, "0.0.1").unwrap());
    assert!(unchecked_milled(&geom_open_sharp).unwrap());

    // Once a current (or readable v6) corner record exists, `corners_pending` clears to false.
    geom_open_sharp["milling_corners"] = json!({
        "0.0.1": {
            "version": "milling-corners-v6",
            "source_step_sha256": sha,
            "analysis_sha256": analysis_sha,
            "part_step_sha256": "part-sha-001",
            "pockets": {},
            "outline": null,
            "open_corners": []
        }
    });
    assert!(!corners_pending(&geom_open_sharp, "0.0.1").unwrap());
    assert!(!unchecked_milled(&geom_open_sharp).unwrap());

    // Negative cases: `closed: true` or `min_corner_radius_mm > 0.0` must NOT trigger open-cavity work.
    let geom_radiused = with_part_record(
        &json!({
            "step_sha256": sha,
            "step_part_nodes": {"status": "ready", "source_step_sha256": sha, "node_ids": ["0.0.1", "0.0.2"]},
            "step_sorter_parts": {
                "source_step_sha256": sha,
                "nodes": {
                    "0.0.1": {
                        "classification": {
                            "edm_features": {
                                "measures": [
                                    {"profile_id": "profile:2", "axis": [0.0, 0.0, 1.0], "closed": false, "depth_mm": 15.0, "face_ids": [3, 4, 5], "min_corner_radius_mm": 3.0},
                                    {"profile_id": "profile:3", "axis": [0.0, 0.0, 1.0], "closed": true, "depth_mm": 15.0, "face_ids": [6, 7, 8], "min_corner_radius_mm": 0.0}
                                ]
                            }
                        }
                    }
                }
            }
        }),
        &rec,
        Some(false),
    )
    .unwrap();
    assert!(!has_open_sharp_cavity_measures(&geom_radiused, "0.0.1"));
    assert!(!check_inputs_with_open_corners(&geom_radiused, "0.0.1").unwrap().3);
    assert!(!has_corner_check_work(&geom_radiused, "0.0.1").unwrap());
    assert!(!corners_pending(&geom_radiused, "0.0.1").unwrap());
}

/// #2314 / PT-010816: 3-axis open-cavity corners must include ONLY vertical tool-axis (Z)
/// wall-to-wall edges and exclude horizontal X/Y floor/ceiling edges and known pocket floor edges.
#[test]
fn issue_2314_pt010816_open_corners_exclude_horizontal_floor_and_ceiling_edges() {
    use d2cnc_milling_cam::machining_source_analysis::{part_record, with_part_record};
    use d2cnc_milling_cam::milling_corners::{open_cavity_corner_rows, VERSION};
    use d2cnc_milling_cam::milling_hole_methods::CutterList;

    let sha = json!("pt10816sha");
    let analysis = json!({
        "bounding_box": {"x_min": -24.0, "x_max": 24.0, "y_min": -24.0, "y_max": 24.0, "z_min": -10.0, "z_max": 12.2},
        "faces": [],
        "pockets": [
            {"id": "pocket-F17", "source_region_id": "F17", "side": "+Y", "depth": 58.0, "width": 144.4, "length": 348.4}
        ],
        "slots": []
    });
    let rec = part_record(&json!({}), &sha, "0.0.29", &sha, None, Some(&analysis)).unwrap();
    let analysis_sha = rec["analysis_sha256"].clone();

    let geom = with_part_record(
        &json!({
            "step_sha256": sha,
            "step_part_nodes": {"status": "ready", "source_step_sha256": sha, "node_ids": ["0.0.29"]},
            "milling_corners": {
                "0.0.29": {
                    "version": VERSION,
                    "source_step_sha256": sha,
                    "analysis_sha256": analysis_sha,
                    "part_step_sha256": "pt10816part",
                    "pockets": {},
                    "outline": null,
                    "open_corners": [
                        {"axis": "y", "walls": [13, 25], "edge_id": 45, "turn_deg": 90.0, "length_mm": 2.0, "trihedral": true},
                        {"axis": "x", "walls": [13, 24], "edge_id": 46, "turn_deg": 90.0, "length_mm": 4.6029, "trihedral": true},
                        {"axis": "x", "walls": [13, 14], "edge_id": 47, "turn_deg": 90.0, "length_mm": 4.6029, "trihedral": true},
                        {"axis": "x", "walls": [14, 26], "edge_id": 50, "turn_deg": 90.0, "length_mm": 1.5137, "trihedral": true},
                        {"axis": "z", "walls": [14, 25], "edge_id": 51, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": true},
                        {"axis": "z", "walls": [16, 29], "edge_id": 55, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [18, 29], "edge_id": 63, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [20, 31], "edge_id": 67, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [22, 31], "edge_id": 75, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [24, 25], "edge_id": 78, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": true},
                        {"axis": "x", "walls": [24, 26], "edge_id": 79, "turn_deg": 90.0, "length_mm": 1.5137, "trihedral": true},
                        {"axis": "y", "walls": [25, 26], "edge_id": 81, "turn_deg": 90.0, "length_mm": 2.0, "trihedral": true},
                        {"axis": "z", "walls": [9, 17], "edge_id": 30, "turn_deg": 90.0, "length_mm": 144.4, "trihedral": true}
                    ]
                }
            }
        }),
        &rec,
        Some(false),
    )
    .unwrap();

    let cutters = vec![
        json!({"id": "em-2", "category": "end_mill", "diameter_mm": 2.0, "flute_mm": 6.0, "reach_mm": 12.0, "source": "owned"}),
    ];
    let rows = open_cavity_corner_rows(
        &geom,
        "0.0.29",
        CutterList::Plain(&cutters),
        &json!({"material_family": "stainless"}),
    )
    .unwrap();
    let edge_ids: Vec<i64> = rows.iter().filter_map(|r| r["edge_id"].as_i64()).collect();
    assert_eq!(edge_ids, vec![51, 55, 63, 67, 75, 78]);
    assert!(rows.iter().any(|r| r["edge_id"] == json!(51) && r["trihedral"] == json!(true)));
}

/// #2314 / PT-010816: Real B-rep `corner_features` on a 3-axis stepped recess (block with a
/// 2.0 mm wide x 1.4 mm tall radial slot) extracts ONLY the 2 vertical Z wall-to-wall concave
/// corners (with `trihedral: true`) and ZERO horizontal X/Y floor/ceiling edges!
#[cfg(feature = "solidcore")]
#[test]
fn issue_2314_pt010816_brep_corner_features_extracts_only_vertical_z_open_corners() {
    use d2cnc_milling_cam::milling_corners::corner_features;
    use solidcore_ops::{
        boolean::{boolean, BooleanOp},
        prism::extrude_planar_regions,
    };
    use solidcore_record::{Loop2, Plane, Region2, Seg2, Vec2};
    use solidcore_step::write::product::{self, ExportBody, Header};

    let rect = |x0: f64, y0: f64, x1: f64, y1: f64| Region2 {
        outer: Loop2 {
            segs: vec![
                Seg2::Line { a: Vec2::new(x0, y0), b: Vec2::new(x1, y0) },
                Seg2::Line { a: Vec2::new(x1, y0), b: Vec2::new(x1, y1) },
                Seg2::Line { a: Vec2::new(x1, y1), b: Vec2::new(x0, y1) },
                Seg2::Line { a: Vec2::new(x0, y1), b: Vec2::new(x0, y0) },
            ],
        },
        holes: vec![],
    };
    let xy = Plane::XY;
    // Block x in [-10, 10], y in [-10, 10], z in [-5, 5], with a 2.0 mm wide x 1.4 mm tall
    // x 4.6 mm deep radial slot cut into the +X face (exact PT-010816 Slot 1 dimensions).
    let stock = extrude_planar_regions(&xy, &[rect(-10.0, -10.0, 10.0, 10.0)], -5.0, 5.0).unwrap();
    let slot = extrude_planar_regions(&xy, &[rect(5.4, -1.0, 12.0, 1.0)], -0.7, 0.7).unwrap();
    let body = boolean(stock, slot, BooleanOp::Subtract)
        .unwrap()
        .expect("subtracted slot solid");
    let (record, _) = body.to_record().unwrap();
    let step = product::bodies(
        vec![ExportBody {
            name: "slot_test".into(),
            record: &record,
            color: None,
            faces: Vec::new(),
            layer: String::new(),
            material: None,
        }],
        &Header {
            file_name: "slot_test.step".into(),
            originating_system: "D2O".into(),
            ..Header::default()
        },
    )
    .unwrap();

    let found = corner_features(step.as_bytes(), &[], None).unwrap();
    let open_corners = found["open_corners"].as_array().expect("open_corners array");
    assert_eq!(
        open_corners.len(),
        2,
        "expected only 2 vertical Z wall-to-wall open corners (no horizontal X/Y floor/ceiling edges), got: {open_corners:?}"
    );
    for oc in open_corners {
        assert_eq!(oc["axis"], json!("z"), "open_corners={open_corners:?}");
        assert_eq!(oc["trihedral"], json!(true), "open_corners={open_corners:?}");
        assert!(
            (oc["length_mm"].as_f64().unwrap() - 1.4).abs() < 1e-3,
            "open_corners={open_corners:?}"
        );
    }
}

fn pt011908_test_plane_face(
    id: &str,
    axis: &str,
    outward_side: &str,
    coordinate: f64,
    bbox: [f64; 6],
) -> Value {
    let normal = match outward_side {
        "+X" => json!({"x": 1.0, "y": 0.0, "z": 0.0}),
        "-X" => json!({"x": -1.0, "y": 0.0, "z": 0.0}),
        "+Y" => json!({"x": 0.0, "y": 1.0, "z": 0.0}),
        "-Y" => json!({"x": 0.0, "y": -1.0, "z": 0.0}),
        "+Z" => json!({"x": 0.0, "y": 0.0, "z": 1.0}),
        _ => json!({"x": 0.0, "y": 0.0, "z": -1.0}),
    };
    let [x0, x1, y0, y1, z0, z1] = bbox;
    let area = match axis {
        "x" => (y1 - y0).abs() * (z1 - z0).abs(),
        "y" => (x1 - x0).abs() * (z1 - z0).abs(),
        _ => (x1 - x0).abs() * (y1 - y0).abs(),
    };
    json!({
        "id": id,
        "type": "plane",
        "axis": axis,
        "outward_side": outward_side,
        "outward_normal": normal,
        "coordinate": coordinate,
        "area": area.max(1.0),
        "bbox": {
            "x_min": x0, "x_max": x1,
            "y_min": y0, "y_max": y1,
            "z_min": z0, "z_max": z1
        }
    })
}

fn pt011908_standard_corner_cutters() -> Vec<Value> {
    vec![
        json!({"id": "em-2", "category": "end_mill", "diameter_mm": 2.0, "flute_mm": 6.0, "reach_mm": 12.0, "holder_diameter_mm": 20.0, "source": "owned"}),
        json!({"id": "em-4", "category": "end_mill", "diameter_mm": 4.0, "flute_mm": 12.0, "reach_mm": 20.0, "holder_diameter_mm": 24.0, "source": "owned"}),
        json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 30.0, "holder_diameter_mm": 32.0, "source": "owned"}),
        json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 30.0, "reach_mm": 45.0, "holder_diameter_mm": 40.0, "source": "owned"}),
    ]
}

#[test]
fn pt011908_open_sided_side_flat_relief_cut_sharp_from_top_bottom_and_side_no_false_r5() {
    use d2cnc_milling_cam::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION;
    use d2cnc_milling_cam::machining_source_analysis::_analysis_digest;
    use d2cnc_milling_cam::milling_corners::{change_rows, open_cavity_corner_rows, VERSION};
    use d2cnc_milling_cam::milling_hole_methods::CutterList;

    let bbox = json!({
        "x_min": -24.0, "x_max": 24.0,
        "y_min": -24.0, "y_max": 24.0,
        "z_min": 0.0, "z_max": 47.5
    });
    let faces = json!([
        pt011908_test_plane_face("F10", "x", "+X", 21.0, [21.0, 21.0, -10.8, 10.8, 5.0, 42.4]),
        pt011908_test_plane_face("F11", "y", "+Y", -10.8, [21.0, 24.0, -10.8, -10.8, 5.0, 42.4]),
        pt011908_test_plane_face("F12", "y", "-Y", 10.8, [21.0, 24.0, 10.8, 10.8, 5.0, 42.4]),
        pt011908_test_plane_face("F13", "z", "+Z", 5.0, [21.0, 24.0, -10.8, 10.8, 5.0, 5.0]),
        pt011908_test_plane_face("F14", "z", "+Z", 47.5, [-24.0, 19.0, -24.0, 24.0, 47.5, 47.5])
    ]);
    let analysis = json!({
        "bounding_box": bbox,
        "faces": faces,
        "pockets": [
            {
                "id": "pocket-F10",
                "type": "pocket",
                "source_region_id": "F10",
                "side": "+X",
                "face_selector": ">X",
                "length": 37.4,
                "width": 21.6,
                "depth": 3.0,
                "floor_coordinate_mm": 21.0,
                "center": {"x": 21.0, "y": 0.0, "z": 23.7},
                "boundary_check": {
                    "status": "enclosed",
                    "wall_face_ids": ["F11", "F12", "F13"]
                }
            }
        ],
        "slots": []
    });
    let analysis_sha256 = _analysis_digest(&analysis, None).unwrap();
    let geometry = json!({
        "step_sha256": "pt011908sha",
        "bounding_box": bbox,
        "machining_part_analysis": {
            "__body__": {
                "node_id": "__body__",
                "source_sha256": "pt011908sha",
                "extractor_version": BREP_FEATURE_EXTRACTOR_VERSION,
                "analysis_sha256": analysis_sha256,
                "analysis": analysis
            }
        },
        "milling_corners": {
            "__body__": {
                "version": VERSION,
                "source_step_sha256": "pt011908sha",
                "analysis_sha256": analysis_sha256,
                "part_step_sha256": "pt011908part",
                "pockets": {
                    "pocket-F10": [
                        {"edge_id": 101, "length_mm": 3.0, "turn_deg": 90.0, "walls": [11, 13]},
                        {"edge_id": 102, "length_mm": 3.0, "turn_deg": 90.0}
                    ]
                },
                "outline": null,
                "open_corners": [
                    {"axis": "z", "walls": [10, 11], "edge_id": 201, "turn_deg": 90.0, "length_mm": 37.4, "trihedral": false}
                ]
            }
        },
        "step_sorter": {
            "classification": {
                "edm_features": {
                    "version": 1,
                    "features": [],
                    "measures": [
                        {
                            "profile_id": "profile:15",
                            "axis": [0.0, 0.0, 1.0],
                            "closed": false,
                            "through": false,
                            "depth_mm": 37.4,
                            "face_ids": [9, 10, 11],
                            "min_corner_radius_mm": 0.0
                        }
                    ]
                }
            }
        }
    });
    let cutters = pt011908_standard_corner_cutters();
    let cfg = json!({"material_family": "aluminum", "material_grade": "6061"});

    let rows = change_rows(&geometry, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
    assert!(
        rows.is_empty(),
        "open-sided side flat relief cut sharp from Top/Side must emit ZERO false corner rows, got: {rows:?}"
    );

    let mut analysis_no_pad_pocket = analysis.clone();
    analysis_no_pad_pocket["pockets"] = json!([
        {
            "id": "pocket-battery-F20",
            "type": "pocket",
            "source_region_id": "F20",
            "side": "+X",
            "face_selector": ">X",
            "length": 32.0,
            "width": 16.2,
            "depth": 18.0,
            "floor_coordinate_mm": 3.0,
            "center": {"x": 3.0, "y": 0.0, "z": 23.7},
            "boundary_check": {"status": "enclosed", "wall_face_ids": ["F21", "F22"]}
        }
    ]);
    let sha2 = _analysis_digest(&analysis_no_pad_pocket, None).unwrap();
    let mut geom_open = geometry.clone();
    geom_open["machining_part_analysis"]["__body__"]["analysis"] = analysis_no_pad_pocket;
    geom_open["machining_part_analysis"]["__body__"]["analysis_sha256"] = json!(sha2);
    geom_open["milling_corners"]["__body__"]["analysis_sha256"] = json!(sha2);
    geom_open["milling_corners"]["__body__"]["pockets"] = json!({});
    let open_rows = open_cavity_corner_rows(&geom_open, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
    assert!(
        open_rows.is_empty(),
        "unobstructed non-trihedral +X side flat relief must not emit false R5 corner rows, got: {open_rows:?}"
    );
}

#[test]
fn pt011908_long_shallow_concave_edge_uses_true_axial_plunge_depth_not_lateral_length() {
    use d2cnc_milling_cam::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION;
    use d2cnc_milling_cam::machining_source_analysis::_analysis_digest;
    use d2cnc_milling_cam::milling_corners::{open_cavity_corner_rows, VERSION};
    use d2cnc_milling_cam::milling_hole_methods::CutterList;

    let bbox = json!({
        "x_min": -24.0, "x_max": 24.0,
        "y_min": -24.0, "y_max": 24.0,
        "z_min": 0.0, "z_max": 47.5
    });
    let faces = json!([
        pt011908_test_plane_face("F10", "x", "+X", 21.0, [21.0, 21.0, -10.8, 10.8, 5.0, 42.4]),
        pt011908_test_plane_face("F11", "y", "+Y", -10.8, [21.0, 24.0, -10.8, -10.8, 5.0, 42.4]),
        pt011908_test_plane_face("F12", "z", "+Z", 5.0, [21.0, 24.0, -10.8, 10.8, 5.0, 5.0]),
        pt011908_test_plane_face("F30", "x", "-X", -20.0, [-20.0, -20.0, -10.0, 10.0, 0.0, 47.5]),
        pt011908_test_plane_face("F31", "y", "-Y", 10.0, [-24.0, -20.0, 10.0, 10.0, 0.0, 47.5])
    ]);
    let analysis = json!({
        "bounding_box": bbox,
        "faces": faces,
        "pockets": [
            {
                "id": "pocket-battery-F20",
                "type": "pocket",
                "source_region_id": "F20",
                "side": "+X",
                "face_selector": ">X",
                "length": 32.0,
                "width": 16.2,
                "depth": 18.0,
                "floor_coordinate_mm": 3.0,
                "center": {"x": 3.0, "y": 0.0, "z": 23.7},
                "boundary_check": {"status": "enclosed", "wall_face_ids": ["F21", "F22"]}
            }
        ],
        "slots": []
    });
    let analysis_sha256 = _analysis_digest(&analysis, None).unwrap();
    let geometry = json!({
        "step_sha256": "shallowlongsha",
        "bounding_box": bbox,
        "machining_part_analysis": {
            "__body__": {
                "node_id": "__body__",
                "source_sha256": "shallowlongsha",
                "extractor_version": BREP_FEATURE_EXTRACTOR_VERSION,
                "analysis_sha256": analysis_sha256,
                "analysis": analysis
            }
        },
        "milling_corners": {
            "__body__": {
                "version": VERSION,
                "source_step_sha256": "shallowlongsha",
                "analysis_sha256": analysis_sha256,
                "part_step_sha256": "shallowlongpart",
                "pockets": {},
                "outline": null,
                "open_corners": [
                    {"axis": "z", "walls": [10, 11], "edge_id": 301, "turn_deg": 90.0, "length_mm": 37.4, "trihedral": true},
                    {"axis": "z", "walls": [30, 31], "edge_id": 302, "turn_deg": 90.0, "length_mm": 47.5, "trihedral": false}
                ]
            }
        }
    });
    let cutters = pt011908_standard_corner_cutters();
    let cfg = json!({"material_family": "aluminum", "material_grade": "6061"});

    let rows = open_cavity_corner_rows(&geometry, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
    let e301 = rows.iter().find(|r| r["edge_id"] == json!(301)).expect("trihedral shallow edge E301 should remain flagged");
    assert_eq!(e301["made_radius_mm"], json!(1.0), "3.0 mm axial depth should choose Ø2 (R1), not R5: {e301}");
    assert_eq!(e301["trihedral"], json!(true));

    let e302 = rows.iter().find(|r| r["edge_id"] == json!(302)).expect("full-height non-trihedral edge E302 should remain flagged");
    assert_eq!(e302["made_radius_mm"], json!(3.0), "47.5 mm two-sided edge (24.25 mm/side) should choose Ø6 (R3): {e302}");
}

#[test]
fn pt011908_true_closed_blind_pocket_and_trihedral_corner_remain_flagged_accurately() {
    use d2cnc_milling_cam::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION;
    use d2cnc_milling_cam::machining_source_analysis::_analysis_digest;
    use d2cnc_milling_cam::milling_corners::{change_rows, VERSION};
    use d2cnc_milling_cam::milling_hole_methods::CutterList;

    let bbox = json!({
        "x_min": 0.0, "x_max": 60.0,
        "y_min": 0.0, "y_max": 60.0,
        "z_min": 0.0, "z_max": 50.0
    });
    let faces = json!([
        pt011908_test_plane_face("F1", "x", "+X", 54.0, [54.0, 54.0, 20.0, 40.0, 10.0, 40.0]),
        pt011908_test_plane_face("F2", "y", "+Y", 20.0, [54.0, 60.0, 20.0, 20.0, 10.0, 40.0]),
        pt011908_test_plane_face("F3", "y", "-Y", 40.0, [54.0, 60.0, 40.0, 40.0, 10.0, 40.0]),
        pt011908_test_plane_face("F4", "z", "+Z", 10.0, [54.0, 60.0, 20.0, 40.0, 10.0, 10.0]),
        pt011908_test_plane_face("F5", "z", "-Z", 40.0, [54.0, 60.0, 20.0, 40.0, 40.0, 40.0]),
        pt011908_test_plane_face("F6", "x", "+X", 10.0, [10.0, 10.0, 10.0, 50.0, 10.0, 50.0]),
        pt011908_test_plane_face("F7", "y", "+Y", 10.0, [10.0, 50.0, 10.0, 10.0, 10.0, 50.0]),
        pt011908_test_plane_face("F8", "z", "+Z", 10.0, [10.0, 50.0, 10.0, 50.0, 10.0, 10.0])
    ]);
    let analysis = json!({
        "bounding_box": bbox,
        "faces": faces,
        "pockets": [
            {
                "id": "pocket-F1",
                "type": "pocket",
                "source_region_id": "F1",
                "side": "+X",
                "face_selector": ">X",
                "length": 30.0,
                "width": 20.0,
                "depth": 6.0,
                "floor_coordinate_mm": 54.0,
                "center": {"x": 54.0, "y": 30.0, "z": 25.0},
                "boundary_check": {
                    "status": "enclosed",
                    "wall_face_ids": ["F2", "F3", "F4", "F5"]
                }
            }
        ],
        "slots": []
    });
    let analysis_sha256 = _analysis_digest(&analysis, None).unwrap();
    let geometry = json!({
        "step_sha256": "closedpocketsha",
        "bounding_box": bbox,
        "machining_part_analysis": {
            "__body__": {
                "node_id": "__body__",
                "source_sha256": "closedpocketsha",
                "extractor_version": BREP_FEATURE_EXTRACTOR_VERSION,
                "analysis_sha256": analysis_sha256,
                "analysis": analysis
            }
        },
        "milling_corners": {
            "__body__": {
                "version": VERSION,
                "source_step_sha256": "closedpocketsha",
                "analysis_sha256": analysis_sha256,
                "part_step_sha256": "closedpocketpart",
                "pockets": {
                    "pocket-F1": [
                        {"edge_id": 11, "length_mm": 6.0, "turn_deg": 90.0, "walls": [2, 4]},
                        {"edge_id": 12, "length_mm": 6.0, "turn_deg": 90.0, "walls": [2, 5]},
                        {"edge_id": 13, "length_mm": 6.0, "turn_deg": 90.0, "walls": [3, 4]},
                        {"edge_id": 14, "length_mm": 6.0, "turn_deg": 90.0, "walls": [3, 5]}
                    ]
                },
                "outline": null,
                "open_corners": [
                    {"axis": "z", "walls": [6, 7], "edge_id": 90, "turn_deg": 90.0, "length_mm": 40.0, "trihedral": true}
                ]
            }
        }
    });
    let cutters = pt011908_standard_corner_cutters();
    let cfg = json!({"material_family": "stainless", "material_grade": "304"});

    let rows = change_rows(&geometry, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
    let pocket_edges: Vec<i64> = rows
        .iter()
        .filter(|r| r["pocket_id"] == json!("pocket-F1"))
        .filter_map(|r| r["edge_id"].as_i64())
        .collect();
    assert_eq!(
        pocket_edges,
        vec![11, 12, 13, 14],
        "all 4 enclosed blind pocket corners on +X must stay flagged: {rows:?}"
    );
    assert!(
        rows.iter()
            .filter(|r| r["pocket_id"] == json!("pocket-F1"))
            .all(|r| r["made_radius_mm"] == json!(1.0)),
        "6 mm deep closed +X pocket must choose Ø2 (R1 mm): {rows:?}"
    );
    let tri = rows
        .iter()
        .find(|r| r["edge_id"] == json!(90))
        .expect("deep 40 mm trihedral corner E90 must remain flagged");
    assert_eq!(tri["trihedral"], json!(true));
    assert_eq!(tri["made_radius_mm"], json!(5.0), "40 mm deep trihedral corner needs Ø10 (R5 mm): {tri}");
}

#[test]
fn pt012492_boss_rejects_partial_outer_arc_cover_rim_and_keeps_full_boss() {
    use d2cnc_milling_cam::milling_face_gaps::_boss;

    let cover_arc = json!({
        "id": "F1",
        "type": "cylinder",
        "axis": "z",
        "material_side": "external",
        "angular_span_deg": 62.0,
        "area": 24.0 * 62.0_f64.to_radians() * 10.4,
        "analytic_geometry": {"radius_mm": 24.0, "axis_origin_mm": [0.0, 0.0, 0.0]},
        "bbox": {"x_min": -12.35, "x_max": 12.35, "y_min": 20.5, "y_max": 24.0, "z_min": 0.0, "z_max": 10.4},
    });
    assert!(
        _boss(&cover_arc).unwrap().is_none(),
        "partial outer cover arc must not be planned as a 360° Ø48 mm boss"
    );

    let full_boss = json!({
        "id": "F2",
        "type": "cylinder",
        "axis": "x",
        "material_side": "external",
        "angular_span_deg": 360.0,
        "area": 2.0 * std::f64::consts::PI * 7.0 * 10.0,
        "analytic_geometry": {"radius_mm": 7.0, "axis_origin_mm": [55.0, 0.0, 10.0]},
        "bbox": {"x_min": 50.0, "x_max": 60.0, "y_min": -7.0, "y_max": 7.0, "z_min": 3.0, "z_max": 17.0},
    });
    assert!(_boss(&full_boss).unwrap().is_some());
}

/// Issue #2351: smooth stadium battery pocket (R8.1 ends), smooth stadium O-ring groove
/// (parallel straight side + island walls, R8.7+ ends), and open two-wall side flat must NEVER
/// emit false-positive `milling_corner_radius` rows — neither when v6+ B-Rep `open_corners` is
/// present and empty nor in the legacy pre-v6 fallback path.
#[test]
fn issue_2351_smooth_stadium_pocket_oring_groove_and_side_flat_emit_zero_sharp_corners() {
    use d2cnc_milling_cam::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION;
    use d2cnc_milling_cam::machining_source_analysis::_analysis_digest;
    use d2cnc_milling_cam::milling_corners::{open_cavity_corner_rows, VERSION};
    use d2cnc_milling_cam::milling_hole_methods::CutterList;

    let bbox = json!({
        "x_min": -24.0, "x_max": 24.0,
        "y_min": -24.0, "y_max": 24.0,
        "z_min": -47.5, "z_max": 0.0
    });
    let analysis = json!({
        "bounding_box": bbox,
        "faces": [
            // Open +X two-wall side flat (floor +X at x=21.2, single vertical shoulder -Z at z=-12.0)
            pt011908_test_plane_face("F10", "x", "+X", 21.2, [21.2, 21.2, -10.0, 10.0, -40.0, -12.0]),
            pt011908_test_plane_face("F11", "z", "-Z", -12.0, [21.2, 24.0, -10.0, 10.0, -12.0, -12.0]),
            // Stadium O-ring groove on +Y flat: floor +Y at y=18.5, two mutually parallel X-walls
            pt011908_test_plane_face("F29", "y", "+Y", 18.5, [-10.0, 10.0, 18.5, 18.5, -42.0, -14.0]),
            pt011908_test_plane_face("F30", "x", "+X", -8.7, [-8.7, -8.7, 18.5, 20.5, -34.0, -22.0]),
            pt011908_test_plane_face("F31", "x", "-X", -10.5, [-10.5, -10.5, 18.5, 20.5, -34.0, -22.0]),
            // Smooth stadium battery pocket: floor +Y at y=2.0, two mutually parallel X-walls
            pt011908_test_plane_face("F37", "y", "+Y", 2.0, [-8.1, 8.1, 2.0, 2.0, -40.0, -16.0]),
            pt011908_test_plane_face("F38", "x", "+X", -8.1, [-8.1, -8.1, 2.0, 18.5, -34.0, -22.0]),
            pt011908_test_plane_face("F39", "x", "-X", 8.1, [8.1, 8.1, 2.0, 18.5, -34.0, -22.0])
        ],
        "pockets": [],
        "slots": []
    });
    let analysis_sha256 = _analysis_digest(&analysis, None).unwrap();
    let edm_measures = json!([
        {"feature_id": "open:profile:1", "kind": "open", "sharp_corner": true, "trihedral": false, "wall_count": 2, "depth_mm": 12.0, "face_ids": [10, 11]},
        {"feature_id": "open:profile:2", "kind": "open", "sharp_corner": true, "trihedral": false, "wall_count": 3, "depth_mm": 2.0, "face_ids": [29, 30, 31]},
        {"feature_id": "open:profile:3", "kind": "open", "sharp_corner": true, "trihedral": false, "wall_count": 3, "depth_mm": 16.5, "face_ids": [37, 38, 39]}
    ]);
    let cutters = pt011908_standard_corner_cutters();
    let cfg = json!({"material_family": "stainless", "material_grade": "304"});

    // Case 1: v6+ B-Rep corner scan ran and confirmed `open_corners: []`.
    // Must NEVER fall back to 2D `edm_features.measures` ghost rows.
    let geometry_v6 = json!({
        "step_sha256": "batteryblock2351",
        "bounding_box": bbox,
        "machining_part_analysis": {
            "__body__": {
                "node_id": "__body__",
                "source_sha256": "batteryblock2351",
                "extractor_version": BREP_FEATURE_EXTRACTOR_VERSION,
                "analysis_sha256": analysis_sha256,
                "analysis": analysis
            }
        },
        "milling_corners": {
            "__body__": {
                "version": VERSION,
                "source_step_sha256": "batteryblock2351",
                "analysis_sha256": analysis_sha256,
                "part_step_sha256": "batteryblockpart",
                "pockets": {},
                "outline": null,
                "open_corners": []
            }
        },
        "step_sorter": {
            "classification": {
                "edm_features": {
                    "measures": edm_measures
                }
            }
        }
    });
    let rows_v6 = open_cavity_corner_rows(&geometry_v6, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
    assert!(
        rows_v6.is_empty(),
        "v6+ completed B-Rep scan with empty open_corners must emit zero rows, got: {rows_v6:?}"
    );

    // Case 2: legacy pre-v6 fallback (no `open_corners` key at all) with hydrated
    // `machining_part_analysis`: open two-wall flat and parallel-wall stadium grooves/pockets
    // must still emit zero false-positive sharp corners.
    let geometry_legacy = json!({
        "step_sha256": "batteryblock2351",
        "bounding_box": bbox,
        "machining_part_analysis": {
            "__body__": {
                "node_id": "__body__",
                "source_sha256": "batteryblock2351",
                "extractor_version": BREP_FEATURE_EXTRACTOR_VERSION,
                "analysis_sha256": analysis_sha256,
                "analysis": analysis
            }
        },
        "step_sorter": {
            "classification": {
                "edm_features": {
                    "measures": edm_measures
                }
            }
        }
    });
    let rows_legacy = open_cavity_corner_rows(&geometry_legacy, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
    assert!(
        rows_legacy.is_empty(),
        "legacy fallback must skip open two-wall flats and parallel-wall stadium grooves/pockets, got: {rows_legacy:?}"
    );
}




