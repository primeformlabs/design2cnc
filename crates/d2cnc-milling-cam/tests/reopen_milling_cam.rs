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
