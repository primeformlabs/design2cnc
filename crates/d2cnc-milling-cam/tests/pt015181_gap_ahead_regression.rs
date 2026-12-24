//! Regression for PT-015181: `_gap_ahead` must check polygon point overlap when loops are
//! present, so an outer annular rim groove wall (R=26.5..29.6, Z=-5.2) measures the true 2.7 mm
//! gap to the opposing groove wall (Z=-2.5) instead of falsely measuring 0.7 mm to a disjoint
//! inner pocket floor (R=0..23.2, Z=-4.5).

use d2cnc_milling_cam::face_check::_gap_ahead;
use serde_json::{json, Value};

#[test]
fn pt015181_gap_ahead_ignores_disjoint_inner_pocket_on_annular_rim_groove() {
    let circle_loop = |r: f64, z: f64| {
        let pts: Vec<Value> = (0..32)
            .map(|i| {
                let a = 2.0 * std::f64::consts::PI * (i as f64) / 32.0;
                json!([r * a.cos(), r * a.sin(), z])
            })
            .collect();
        json!({"points_3d": pts})
    };
    let f24 = json!({
        "id": "F24", "type": "plane", "axis": "z", "coordinate": -5.2, "outward_side": "+Z",
        "bbox": {"x_min": -29.6, "x_max": 29.6, "y_min": -29.6, "y_max": 29.6, "z_min": -5.2, "z_max": -5.2},
        "loops": [circle_loop(29.6, -5.2), circle_loop(26.5, -5.2)]
    });
    let f22 = json!({
        "id": "F22", "type": "plane", "axis": "z", "coordinate": -2.5, "outward_side": "-Z",
        "bbox": {"x_min": -29.6, "x_max": 29.6, "y_min": -29.6, "y_max": 29.6, "z_min": -2.5, "z_max": -2.5},
        "loops": [circle_loop(29.6, -2.5), circle_loop(26.5, -2.5)]
    });
    let f28 = json!({
        "id": "F28", "type": "plane", "axis": "z", "coordinate": -4.5, "outward_side": "-Z",
        "bbox": {"x_min": -23.2, "x_max": 23.2, "y_min": -23.2, "y_max": 23.2, "z_min": -4.5, "z_max": -4.5},
        "loops": [circle_loop(23.2, -4.5)]
    });
    let planes = [&f24, &f22, &f28];
    let gap_f24 = _gap_ahead(&f24, &planes)
        .unwrap()
        .expect("F24 faces F22 across 2.7 mm groove");
    assert!(
        (gap_f24 - 2.7).abs() < 1e-6,
        "expected true 2.7 mm rim groove gap on F24 (ignoring disjoint inner pocket F28 at 0.7 mm), got {gap_f24}"
    );
    let gap_f22 = _gap_ahead(&f22, &planes)
        .unwrap()
        .expect("F22 faces F24 across 2.7 mm groove");
    assert!((gap_f22 - 2.7).abs() < 1e-6, "expected 2.7 mm gap on F22, got {gap_f22}");

    // Bbox-only fallback (no loops) still works for simple rectangular synthetic planes.
    let a = json!({
        "id": "A", "type": "plane", "axis": "z", "coordinate": 0.0, "outward_side": "+Z",
        "bbox": {"x_min": 0.0, "x_max": 10.0, "y_min": 0.0, "y_max": 10.0, "z_min": 0.0, "z_max": 0.0}
    });
    let b = json!({
        "id": "B", "type": "plane", "axis": "z", "coordinate": 3.0, "outward_side": "-Z",
        "bbox": {"x_min": 0.0, "x_max": 10.0, "y_min": 0.0, "y_max": 10.0, "z_min": 3.0, "z_max": 3.0}
    });
    let gap_ab = _gap_ahead(&a, &[&a, &b]).unwrap().expect("bbox fallback");
    assert!((gap_ab - 3.0).abs() < 1e-6);
}

#[test]
fn pt015181_face_check_marks_modeled_thread_faces_as_made_by_thread() {
    use d2cnc_milling_cam::face_check::face_check;
    let part = json!({
        "bounding_box": {"x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": -7.4, "z_max": 0.0},
        "faces": [
            {"id": "F32", "type": "freeform", "bbox": {"x_min": -21.0, "x_max": -17.0, "y_min": -2.0, "y_max": 2.0, "z_min": -4.5, "z_max": -3.9}},
            {"id": "F33", "type": "plane", "axis": "y", "coordinate": 0.0, "outward_side": "+Y",
             "bbox": {"x_min": -17.3, "x_max": -17.0, "y_min": 0.0, "y_max": 0.0, "z_min": -4.4, "z_max": -3.9}}
        ]
    });
    let plan = json!({
        "stock": {"length": 63.2, "width": 63.2, "height": 15.0, "stock_form": "round_bar"},
        "coverage": {"modeled_thread_faces": ["F32", "F33"]},
        "operations": []
    });
    let report = face_check(&part, &plan, None::<&[Value]>, None).unwrap();
    assert_eq!(report["status"], json!("made"), "report: {report}");
    let rows = report["rows"].as_array().unwrap();
    assert_eq!(rows.len(), 2);
    for row in rows {
        assert_eq!(row["status"], json!("made"));
        assert_eq!(row["by"], json!("thread"));
    }
}
