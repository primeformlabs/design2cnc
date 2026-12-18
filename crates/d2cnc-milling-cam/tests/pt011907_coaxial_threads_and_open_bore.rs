use d2cnc_milling_cam::machining_plan::{
    MachiningGeometryPlanBuilder, MachiningPlanOperation, _thread_holes, _thread_holes_with_faces,
};
use d2cnc_milling_cam::milling_hole_methods::OwnedCutters;
use d2cnc_milling_cam::milling_setup_plan::hole_access;
use d2cnc_milling_cam::milling_tapping::{blind_tip_refusal, made_thread, tap_refusal, tap_values};
use d2cnc_milling_cam::shared::prelude::*;

#[test]
fn radial_cross_hole_into_internal_bore_sets_far_end_open_while_blind_and_stepped_stay_closed() {
    // PT-011907 geometry: Ø44 outer flange (z in [45, 57]), Ø22 internal bore F19 (z in [49.8, 57]),
    // radial Ø3.3 hole F10 on +X (x in [10.876, 22.0], y=0, z=53.4) breaking into F19.
    let od_face = json!({
        "id": "F1", "type": "cylinder", "material_side": "external", "diameter": 44.0,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 51.0},
        "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 45.0], "radius_mm": 22.0, "axial_range_mm": [45.0, 57.0]},
        "bbox": {"x_min": -22.0, "x_max": 22.0, "y_min": -22.0, "y_max": 22.0, "z_min": 45.0, "z_max": 57.0}
    });
    let bore_face = json!({
        "id": "F19", "type": "cylinder", "material_side": "internal", "diameter": 22.0,
        "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 53.4},
        "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 49.8], "radius_mm": 11.0, "axial_range_mm": [49.8, 57.0]},
        "bbox": {"x_min": -11.0, "x_max": 11.0, "y_min": -11.0, "y_max": 11.0, "z_min": 49.8, "z_max": 57.0}
    });
    let radial_cyl = json!({
        "id": "F10", "type": "cylinder", "material_side": "internal", "diameter": 3.3,
        "axis": {"x": -1.0, "y": 0.0, "z": 0.0}, "center": {"x": 10.5, "y": 0.0, "z": 53.4},
        "analytic_geometry": {"axis_origin_mm": [10.5, 0.0, 53.4], "radius_mm": 1.65, "axial_range_mm": [10.876, 22.0]},
        "bbox": {"x_min": 10.876, "x_max": 22.0, "y_min": -1.65, "y_max": 1.65, "z_min": 51.75, "z_max": 55.05}
    });
    let hole_f10 = json!({
        "id": "F10", "face_id": "F10", "source_face_ids": ["F10"],
        "diameter": 3.3, "depth": 11.03,
        "axis": {"x": -1.0, "y": 0.0, "z": 0.0}, "center": {"x": 10.5, "y": 0.0, "z": 53.4}
    });

    let access = hole_access(&hole_f10, &[od_face.clone(), bore_face.clone(), radial_cyl.clone()]).unwrap();
    let dirs: Vec<String> = as_list(get(&access, "directions")).iter().map(py_str).collect();
    assert_eq!(dirs, vec![">X".to_string()], "radial hole into internal bore is approached from >X only");
    assert_eq!(get(&access, "far_end_open"), &json!(true), "inner end opening into Ø22 bore must set far_end_open=true");
    let clear = get(&access, "far_clearance_mm").as_f64().expect("far_clearance_mm");
    assert!((clear - 21.876).abs() < 0.05, "expected ~21.876 mm clearance across Ø22 bore, got {clear}");

    // Genuine blind radial hole with a planar floor disc at x = 10.876 must keep far_end_open=false.
    let blind_floor = json!({
        "id": "F_floor", "type": "plane", "axis": "x", "coordinate": 10.876, "outward_side": "+X",
        "area": 8.55,
        "bbox": {"x_min": 10.876, "x_max": 10.876, "y_min": -1.65, "y_max": 1.65, "z_min": 51.75, "z_max": 55.05}
    });
    let blind_access = hole_access(&hole_f10, &[od_face.clone(), radial_cyl.clone(), blind_floor]).unwrap();
    assert_eq!(get(&blind_access, "far_end_open"), &json!(false), "blind hole with planar floor must stay far_end_open=false");

    // Stepped counterbore (Ø8 above narrower coaxial Ø5 hole) must NOT set far_end_open=true on the Ø8 step.
    let cb_cyl = json!({
        "id": "F_cb", "type": "cylinder", "material_side": "internal", "diameter": 8.0,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 18.0, "y": 0.0, "z": 53.4},
        "analytic_geometry": {"axis_origin_mm": [18.0, 0.0, 53.4], "radius_mm": 4.0, "axial_range_mm": [16.0, 22.0]},
        "bbox": {"x_min": 16.0, "x_max": 22.0, "y_min": -4.0, "y_max": 4.0, "z_min": 49.4, "z_max": 57.4}
    });
    let pilot_cyl = json!({
        "id": "F_pilot", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 13.0, "y": 0.0, "z": 53.4},
        "analytic_geometry": {"axis_origin_mm": [13.0, 0.0, 53.4], "radius_mm": 2.5, "axial_range_mm": [10.0, 16.0]},
        "bbox": {"x_min": 10.0, "x_max": 16.0, "y_min": -2.5, "y_max": 2.5, "z_min": 50.9, "z_max": 55.9}
    });
    let cb_hole = json!({
        "id": "F_cb", "face_id": "F_cb", "source_face_ids": ["F_cb"],
        "diameter": 8.0, "depth": 6.0,
        "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 18.0, "y": 0.0, "z": 53.4}
    });
    let cb_access = hole_access(&cb_hole, &[od_face, cb_cyl, pilot_cyl]).unwrap();
    assert_eq!(get(&cb_access, "far_end_open"), &json!(false), "counterbore stepping down to narrower hole must stay far_end_open=false");

    // Tapping checks: open-bore cross-hole accepts spiral-point tap and enforces finite cavity clearance.
    let sp_m4 = tap_values(Some(&json!({"thread": "M4", "tap_type": "spiral point"}))).unwrap().unwrap();
    let open_m4 = json!({
        "size": "M4", "hole_depth": 11.03, "depth": 11.0625,
        "through": false, "through_wall": true, "far_end_open": true, "far_clearance_mm": 21.876
    });
    let made_m4 = made_thread(&open_m4, Some(&sp_m4)).unwrap();
    assert!(tap_refusal(&sp_m4, &made_m4, Some("P"), true).unwrap().is_none());
    assert!(blind_tip_refusal(&made_m4, Some(3.15)).is_none());

    let tight_bore = json!({
        "size": "M4", "hole_depth": 10.0, "depth": 9.0,
        "through": false, "through_wall": true, "far_clearance_mm": 0.5
    });
    assert!(blind_tip_refusal(&tight_bore, Some(3.15)).is_some());
}

#[test]
fn pt011907_coaxial_threads_disambiguate_and_radial_open_bore_m4_tapping_succeeds() {
    let bbox = json!({
        "x_min": -22.0, "x_max": 22.0,
        "y_min": -22.0, "y_max": 22.0,
        "z_min": 0.0, "z_max": 57.0,
        "length": 44.0, "width": 44.0, "height": 57.0
    });
    let faces = vec![
        json!({
            "id": "F1", "type": "cylinder", "material_side": "external", "diameter": 44.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 51.0},
            "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 45.0], "radius_mm": 22.0, "axial_range_mm": [45.0, 57.0]},
            "bbox": {"x_min": -22.0, "x_max": 22.0, "y_min": -22.0, "y_max": 22.0, "z_min": 45.0, "z_max": 57.0}
        }),
        json!({
            "id": "F19", "type": "cylinder", "material_side": "internal", "diameter": 22.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": 53.4},
            "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, 49.8], "radius_mm": 11.0, "axial_range_mm": [49.8, 57.0]},
            "bbox": {"x_min": -11.0, "x_max": 11.0, "y_min": -11.0, "y_max": 11.0, "z_min": 49.8, "z_max": 57.0}
        }),
        json!({
            "id": "F10", "type": "cylinder", "material_side": "internal", "diameter": 3.3,
            "axis": {"x": -1.0, "y": 0.0, "z": 0.0}, "center": {"x": 10.5, "y": 0.0, "z": 53.4},
            "analytic_geometry": {"axis_origin_mm": [10.5, 0.0, 53.4], "radius_mm": 1.65, "axial_range_mm": [10.876, 22.0]},
            "bbox": {"x_min": 10.876, "x_max": 22.0, "y_min": -1.65, "y_max": 1.65, "z_min": 51.75, "z_max": 55.05}
        }),
        json!({
            "id": "F14", "type": "cylinder", "material_side": "internal", "diameter": 3.3,
            "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -10.5, "y": 0.0, "z": 53.4},
            "analytic_geometry": {"axis_origin_mm": [-10.5, 0.0, 53.4], "radius_mm": 1.65, "axial_range_mm": [-22.0, -10.876]},
            "bbox": {"x_min": -22.0, "x_max": -10.876, "y_min": -1.65, "y_max": 1.65, "z_min": 51.75, "z_max": 55.05}
        }),
        json!({
            "id": "F12", "type": "cylinder", "material_side": "internal", "diameter": 3.3,
            "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 0.0, "y": -10.5, "z": 53.4},
            "analytic_geometry": {"axis_origin_mm": [0.0, -10.5, 53.4], "radius_mm": 1.65, "axial_range_mm": [-22.0, -10.876]},
            "bbox": {"x_min": -1.65, "x_max": 1.65, "y_min": -22.0, "y_max": -10.876, "z_min": 51.75, "z_max": 55.05}
        }),
        json!({
            "id": "F13", "type": "cylinder", "material_side": "internal", "diameter": 3.3,
            "axis": {"x": 0.0, "y": -1.0, "z": 0.0}, "center": {"x": 0.0, "y": 10.5, "z": 53.4},
            "analytic_geometry": {"axis_origin_mm": [0.0, 10.5, 53.4], "radius_mm": 1.65, "axial_range_mm": [10.876, 22.0]},
            "bbox": {"x_min": -1.65, "x_max": 1.65, "y_min": 10.876, "y_max": 22.0, "z_min": 51.75, "z_max": 55.05}
        }),
        json!({
            "id": "F20", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": 10.607, "z": 52.55},
            "analytic_geometry": {"axis_origin_mm": [10.607, 10.607, 48.1], "radius_mm": 2.5, "axial_range_mm": [48.1, 57.0]},
            "bbox": {"x_min": 8.107, "x_max": 13.107, "y_min": 8.107, "y_max": 13.107, "z_min": 48.1, "z_max": 57.0}
        }),
        json!({
            "id": "F6", "type": "cylinder", "material_side": "internal", "diameter": 8.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": 10.607, "z": 46.55},
            "analytic_geometry": {"axis_origin_mm": [10.607, 10.607, 45.0], "radius_mm": 4.0, "axial_range_mm": [45.0, 48.1]},
            "bbox": {"x_min": 6.607, "x_max": 14.607, "y_min": 6.607, "y_max": 14.607, "z_min": 45.0, "z_max": 48.1}
        }),
        json!({
            "id": "F21", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": 10.607, "z": 52.55},
            "analytic_geometry": {"axis_origin_mm": [-10.607, 10.607, 48.1], "radius_mm": 2.5, "axial_range_mm": [48.1, 57.0]},
            "bbox": {"x_min": -13.107, "x_max": -8.107, "y_min": 8.107, "y_max": 13.107, "z_min": 48.1, "z_max": 57.0}
        }),
        json!({
            "id": "F7", "type": "cylinder", "material_side": "internal", "diameter": 8.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": 10.607, "z": 46.55},
            "analytic_geometry": {"axis_origin_mm": [-10.607, 10.607, 45.0], "radius_mm": 4.0, "axial_range_mm": [45.0, 48.1]},
            "bbox": {"x_min": -14.607, "x_max": -6.607, "y_min": 6.607, "y_max": 14.607, "z_min": 45.0, "z_max": 48.1}
        }),
        json!({
            "id": "F22", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": -10.607, "z": 52.55},
            "analytic_geometry": {"axis_origin_mm": [-10.607, -10.607, 48.1], "radius_mm": 2.5, "axial_range_mm": [48.1, 57.0]},
            "bbox": {"x_min": -13.107, "x_max": -8.107, "y_min": -13.107, "y_max": -8.107, "z_min": 48.1, "z_max": 57.0}
        }),
        json!({
            "id": "F8", "type": "cylinder", "material_side": "internal", "diameter": 8.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": -10.607, "z": 46.55},
            "analytic_geometry": {"axis_origin_mm": [-10.607, -10.607, 45.0], "radius_mm": 4.0, "axial_range_mm": [45.0, 48.1]},
            "bbox": {"x_min": -14.607, "x_max": -6.607, "y_min": -14.607, "y_max": -6.607, "z_min": 45.0, "z_max": 48.1}
        }),
        json!({
            "id": "F23", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": -10.607, "z": 52.55},
            "analytic_geometry": {"axis_origin_mm": [10.607, -10.607, 48.1], "radius_mm": 2.5, "axial_range_mm": [48.1, 57.0]},
            "bbox": {"x_min": 8.107, "x_max": 13.107, "y_min": -13.107, "y_max": -8.107, "z_min": 48.1, "z_max": 57.0}
        }),
        json!({
            "id": "F9", "type": "cylinder", "material_side": "internal", "diameter": 8.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": -10.607, "z": 46.55},
            "analytic_geometry": {"axis_origin_mm": [10.607, -10.607, 45.0], "radius_mm": 4.0, "axial_range_mm": [45.0, 48.1]},
            "bbox": {"x_min": 6.607, "x_max": 14.607, "y_min": -14.607, "y_max": -6.607, "z_min": 45.0, "z_max": 48.1}
        }),
    ];

    let holes = vec![
        json!({"id": "F10", "face_id": "F10", "source_face_ids": ["F10"], "diameter": 3.3, "depth": 11.03, "axis": {"x": -1.0, "y": 0.0, "z": 0.0}, "center": {"x": 10.5, "y": 0.0, "z": 53.4}}),
        json!({"id": "F14", "face_id": "F14", "source_face_ids": ["F14"], "diameter": 3.3, "depth": 11.03, "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -10.5, "y": 0.0, "z": 53.4}}),
        json!({"id": "F12", "face_id": "F12", "source_face_ids": ["F12"], "diameter": 3.3, "depth": 11.03, "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 0.0, "y": -10.5, "z": 53.4}}),
        json!({"id": "F13", "face_id": "F13", "source_face_ids": ["F13"], "diameter": 3.3, "depth": 11.03, "axis": {"x": 0.0, "y": -1.0, "z": 0.0}, "center": {"x": 0.0, "y": 10.5, "z": 53.4}}),
        json!({"id": "F20", "face_id": "F20", "source_face_ids": ["F20"], "diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": 10.607, "z": 52.55}}),
        json!({"id": "F6",  "face_id": "F6",  "source_face_ids": ["F6"],  "diameter": 8.0, "depth": 3.1, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": 10.607, "z": 46.55}}),
        json!({"id": "F21", "face_id": "F21", "source_face_ids": ["F21"], "diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": 10.607, "z": 52.55}}),
        json!({"id": "F7",  "face_id": "F7",  "source_face_ids": ["F7"],  "diameter": 8.0, "depth": 3.1, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": 10.607, "z": 46.55}}),
        json!({"id": "F22", "face_id": "F22", "source_face_ids": ["F22"], "diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": -10.607, "z": 52.55}}),
        json!({"id": "F8",  "face_id": "F8",  "source_face_ids": ["F8"],  "diameter": 8.0, "depth": 3.1, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": -10.607, "z": 46.55}}),
        json!({"id": "F23", "face_id": "F23", "source_face_ids": ["F23"], "diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": -10.607, "z": 52.55}}),
        json!({"id": "F9",  "face_id": "F9",  "source_face_ids": ["F9"],  "diameter": 8.0, "depth": 3.1, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": -10.607, "z": 46.55}}),
    ];

    let threads = vec![
        json!({"id": "thread-hole:9",  "linked_hole_id": "hole:9",  "thread_size": "M4", "pitch": 0.7, "drill_diameter": 3.3, "depth": 11.124454, "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": 16.438, "y": 0.0, "z": 53.4}}),
        json!({"id": "thread-hole:13", "linked_hole_id": "hole:13", "thread_size": "M4", "pitch": 0.7, "drill_diameter": 3.3, "depth": 11.062492, "axis": {"x": 1.0, "y": 0.0, "z": 0.0}, "center": {"x": -16.407, "y": 0.0, "z": 53.4}}),
        json!({"id": "thread-hole:11", "linked_hole_id": "hole:11", "thread_size": "M4", "pitch": 0.7, "drill_diameter": 3.3, "depth": 11.062492, "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 0.0, "y": -16.407, "z": 53.4}}),
        json!({"id": "thread-hole:12", "linked_hole_id": "hole:12", "thread_size": "M4", "pitch": 0.7, "drill_diameter": 3.3, "depth": 11.062492, "axis": {"x": 0.0, "y": 1.0, "z": 0.0}, "center": {"x": 0.0, "y": 16.407, "z": 53.4}}),
        json!({"id": "thread-hole:19", "linked_hole_id": "hole:19", "thread_size": "M6", "pitch": 1.0, "drill_diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": 10.607, "z": 52.55}}),
        json!({"id": "thread-hole:20", "linked_hole_id": "hole:20", "thread_size": "M6", "pitch": 1.0, "drill_diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": 10.607, "z": 52.55}}),
        json!({"id": "thread-hole:21", "linked_hole_id": "hole:21", "thread_size": "M6", "pitch": 1.0, "drill_diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": -10.607, "y": -10.607, "z": 52.55}}),
        json!({"id": "thread-hole:22", "linked_hole_id": "hole:22", "thread_size": "M6", "pitch": 1.0, "drill_diameter": 5.0, "depth": 8.9, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 10.607, "y": -10.607, "z": 52.55}}),
    ];

    let hole_refs: Vec<&Value> = holes.iter().collect();
    let expected_links = [
        ("thread-hole:9", "F10"),
        ("thread-hole:13", "F14"),
        ("thread-hole:11", "F12"),
        ("thread-hole:12", "F13"),
        ("thread-hole:19", "F20"),
        ("thread-hole:20", "F21"),
        ("thread-hole:21", "F22"),
        ("thread-hole:22", "F23"),
    ];
    for (label, pairs) in [
        ("without faces", _thread_holes(&threads, &hole_refs)),
        ("with faces", _thread_holes_with_faces(&threads, &hole_refs, &faces)),
    ] {
        for (tid, expected_hid) in expected_links {
            let linked = pairs
                .iter()
                .find(|(t, _)| get_str(t, "id") == Some(tid))
                .and_then(|(_, h)| *h)
                .and_then(|h| get_str(h, "id"));
            assert_eq!(linked, Some(expected_hid), "{label}: {tid} should link to {expected_hid}");
        }
    }

    let analysis = json!({
        "bounding_box": bbox,
        "volume": 45_000.0,
        "faces": faces,
        "holes": holes,
        "threads": []
    });
    let analysis_sha256 =
        d2cnc_milling_cam::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
    let body = json!({
        "id": "pt-011907-test",
        "process_type": "cnc_milling",
        "material": "steel_4340",
        "bounding_box": bbox,
        "geometry_data": {
            "step_sha256": "pt011907sha",
            "bounding_box": bbox,
            "volume": 45_000.0,
            "node_configs": {
                "0.0": {
                    "process": "cnc_milling",
                    "material": "steel_4340",
                    "thread_list": threads
                }
            },
            "machining_part_analysis": {
                "0.0": {
                    "node_id": "0.0",
                    "source_sha256": "pt011907sha",
                    "extractor_version": d2cnc_milling_cam::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                    "analysis_sha256": analysis_sha256,
                    "analysis": analysis
                }
            }
        }
    });

    let cutter_items = vec![
        json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 24.0, "holder_diameter_mm": 32.0, "source": "owned"}),
        json!({"id": "drill-3.3", "category": "drill", "diameter_mm": 3.3, "flute_mm": 30.0, "reach_mm": 35.0, "holder_diameter_mm": 32.0, "source": "owned"}),
        json!({"id": "drill-5.0", "category": "drill", "diameter_mm": 5.0, "flute_mm": 40.0, "reach_mm": 45.0, "holder_diameter_mm": 32.0, "source": "owned"}),
        json!({"id": "drill-8.0", "category": "drill", "diameter_mm": 8.0, "flute_mm": 40.0, "reach_mm": 45.0, "holder_diameter_mm": 32.0, "source": "owned"}),
        json!({
            "id": "tap:m4-spiral-point", "category": "tap", "source": "catalogue", "owned": false,
            "diameter_mm": 4.0, "pitch_mm": 0.7, "tap_type": "spiral_point", "hand": "right",
            "tap_drill_mm": 3.3, "lead_length_mm": 3.15, "tolerance": "6H",
            "flute_mm": 12.0, "reach_mm": 12.0, "assumed": ["depth_mm"],
            "purchase_price_inr": 650.0, "unit_price_inr": 650.0
        }),
        json!({
            "id": "tap:m4-spiral-flute", "category": "tap", "source": "catalogue", "owned": false,
            "diameter_mm": 4.0, "pitch_mm": 0.7, "tap_type": "spiral_flute", "hand": "right",
            "tap_drill_mm": 3.3, "lead_length_mm": 1.75, "tolerance": "6H",
            "flute_mm": 12.0, "reach_mm": 12.0, "assumed": ["depth_mm"],
            "purchase_price_inr": 750.0, "unit_price_inr": 750.0
        }),
        json!({
            "id": "tap:m6-spiral-point", "category": "tap", "source": "catalogue", "owned": false,
            "diameter_mm": 6.0, "pitch_mm": 1.0, "tap_type": "spiral_point", "hand": "right",
            "tap_drill_mm": 5.0, "lead_length_mm": 4.5, "tolerance": "6H",
            "flute_mm": 18.0, "reach_mm": 18.0, "assumed": ["depth_mm"],
            "purchase_price_inr": 700.0, "unit_price_inr": 700.0
        }),
    ];
    let cutters = OwnedCutters { items: cutter_items, not_assembled: vec![], context: None };
    let engine: d2cnc_milling_cam::cnc_stock::CncStockBlankFn = std::sync::Arc::new(|_, _, _| Ok(None));
    let plan = d2cnc_milling_cam::cnc_stock::with_planning_engine(engine, || {
        MachiningGeometryPlanBuilder.build(&body, Some("0.0"), Some(&cutters), "")
    })
    .expect("build PT-011907 machining plan");

    let threading_ops: Vec<&MachiningPlanOperation> = plan
        .operations
        .iter()
        .filter(|op| op.operation_type == "threading")
        .collect();
    assert!(!threading_ops.is_empty(), "expected threading operations");
    for op in &threading_ops {
        assert!(
            !op.id.contains("unknown") && !op.label.contains("unknown"),
            "no threading op should be on unknown: id={} label={}",
            op.id,
            op.label
        );
        assert!(
            truthy(get(&op.params, "tool")),
            "threading op {} must select a tap tool, got reason={:?}",
            op.id,
            get(&op.params, "tool_reason")
        );
    }

    let mut radial_faces_seen: IndexSet<String> = IndexSet::new();
    let mut axial_m6_holes_seen: IndexSet<String> = IndexSet::new();
    for op in &threading_ops {
        let face = get_str(&op.params, "face_selector").unwrap_or("").to_string();
        for t in as_list(get(&op.params, "threads")) {
            if get_str(t, "size") == Some("M4") {
                radial_faces_seen.insert(face.clone());
                assert_eq!(get(t, "through"), &json!(false));
                assert_eq!(get(t, "through_wall"), &json!(true), "radial M4 into Ø22 bore must set through_wall=true");
                assert_eq!(get(t, "far_end_open"), &json!(true));
                assert!(get_str(t, "hole_id").is_some(), "radial M4 must link to its exact hole_id");
            } else if get_str(t, "size") == Some("M6") {
                assert_eq!(face, ">Z", "M6 axial threads must be on >Z");
                if let Some(hid) = get_str(t, "hole_id") {
                    axial_m6_holes_seen.insert(hid.to_string());
                }
            }
        }
    }
    for expected_face in [">X", "<X", ">Y", "<Y"] {
        assert!(
            radial_faces_seen.contains(expected_face),
            "expected radial M4 tapping on {expected_face}, saw {radial_faces_seen:?}"
        );
    }
    for fid in ["F20", "F21", "F22", "F23"] {
        assert!(
            axial_m6_holes_seen.contains(fid),
            "M6 thread must link to exact tap-drill hole {fid}, saw {axial_m6_holes_seen:?}"
        );
    }

    let tap_drill_ids: IndexSet<String> = plan
        .operations
        .iter()
        .filter(|op| op.id.starts_with("op26_drill_top_tap_group_"))
        .flat_map(|op| op.feature_ids.iter().cloned())
        .collect();
    for fid in ["F20", "F21", "F22", "F23"] {
        assert!(
            tap_drill_ids.contains(fid),
            "M6 pilot hole {fid} must be classified as tap-drill, got {tap_drill_ids:?}"
        );
    }
    let clearance_drill_ids: IndexSet<String> = plan
        .operations
        .iter()
        .filter(|op| op.id.starts_with("op20_drill_top_clearance_group_"))
        .flat_map(|op| op.feature_ids.iter().cloned())
        .collect();
    for fid in ["F20", "F21", "F22", "F23"] {
        assert!(
            !clearance_drill_ids.contains(fid),
            "M6 pilot hole {fid} must NOT be misclassified as clearance drill"
        );
    }
}

#[test]
fn stepped_housing_bore_blocks_narrower_upper_necks_and_flags_recessed_snap_ring_groove() {
    // P09_output_housing (PT-014689) stepped center bore from Z=56 (<Z, Op 2) to Z=130 (>Z, Op 1):
    //   Ø86 (56..74) -> Ø47 lip (74..75) -> Ø49.5 circlip groove (75..76.85) ->
    //   Ø47 bearing bore (76.85..117) -> Ø37 step (117..122.5) -> Ø35 seal bore (122.5..130)
    let cyl = |id: &str, dia: f64, z0: f64, z1: f64| {
        let r = dia * 0.5;
        json!({
            "id": id, "type": "cylinder", "material_side": "internal", "diameter": dia,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": (z0 + z1) * 0.5},
            "analytic_geometry": {"axis_origin_mm": [0.0, 0.0, z0], "radius_mm": r, "axial_range_mm": [z0, z1]},
            "bbox": {"x_min": -r, "x_max": r, "y_min": -r, "y_max": r, "z_min": z0, "z_max": z1}
        })
    };
    let hole_of = |id: &str, dia: f64, z0: f64, z1: f64| {
        json!({
            "id": id, "face_id": id, "source_face_ids": [id],
            "diameter": dia, "depth": z1 - z0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 0.0, "y": 0.0, "z": (z0 + z1) * 0.5}
        })
    };
    let faces = vec![
        cyl("F23", 86.0, 56.0, 74.0),
        cyl("F39", 47.0, 74.0, 75.0),
        cyl("F43", 49.5, 75.0, 76.85),
        cyl("F46", 47.0, 76.85, 117.0),
        cyl("F42", 37.0, 117.0, 122.5),
        cyl("F38", 35.0, 122.5, 130.0),
    ];

    let dirs_of = |h: &Value| -> Vec<String> {
        let acc = hole_access(h, &faces).unwrap();
        as_list(get(&acc, "directions")).iter().map(py_str).collect()
    };

    // Ø35 top seal bore opens cleanly at >Z and can also be reached through wider bores from <Z
    assert_eq!(dirs_of(&hole_of("F38", 35.0, 122.5, 130.0)), vec![">Z", "<Z"]);
    // Ø37 step is blocked on >Z by narrower Ø35 neck -> reachable ONLY from <Z (Op 2)
    assert_eq!(dirs_of(&hole_of("F42", 37.0, 117.0, 122.5)), vec!["<Z"]);
    // Ø47 bearing bore is blocked on >Z by narrower Ø37 & Ø35 necks -> reachable ONLY from <Z (Op 2)
    assert_eq!(dirs_of(&hole_of("F46", 47.0, 76.85, 117.0)), vec!["<Z"]);
    // Ø47 1mm retaining lip is also reachable ONLY from <Z (Op 2)
    assert_eq!(dirs_of(&hole_of("F39", 47.0, 74.0, 75.0)), vec!["<Z"]);
    // Ø86 outer pilot bore is blocked on >Z by narrower bores -> reachable ONLY from <Z (Op 2)
    assert_eq!(dirs_of(&hole_of("F23", 86.0, 56.0, 74.0)), vec!["<Z"]);
    // Ø49.5 recessed internal snap-ring groove is blocked on BOTH ends by Ø47 walls -> unreachable undercut!
    assert!(
        dirs_of(&hole_of("F43", 49.5, 75.0, 76.85)).is_empty(),
        "recessed Ø49.5 snap-ring groove behind Ø47 lip must be unreachable from both Z ends"
    );
}
