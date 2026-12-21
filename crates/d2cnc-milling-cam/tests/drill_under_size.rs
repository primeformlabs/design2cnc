//! A drill a little under the size of a hole: which drills the general tolerance accepts, and the check of the
//! finished part for a blind hole with a flat floor that such a drill makes.

use d2cnc_milling_cam::milling_hole_methods::{drills_within_tolerance, OwnedCutters};
use d2cnc_milling_cam::milling_program_check::{check_program, CheckArgs};
use d2cnc_milling_cam::milling_surface_extraction::CqShape;
use indexmap::IndexMap;
use serde_json::{json, Value};

fn cutter(category: &str, diameter: f64) -> Value {
    json!({"id": format!("{category}-{diameter}"), "assembly_id": format!("{category}-{diameter}"), "category": category,
           "name": format!("{category} {diameter}"), "diameter_mm": diameter, "flute_length_mm": 60.0, "reach_mm": 70.0,
           "owned": true, "source": "owned"})
}

fn sizes(hole: f64, class: &str, drills: &[f64]) -> Vec<f64> {
    let mut items: Vec<Value> = drills.iter().map(|d| cutter("drill_bit", *d)).collect();
    items.push(cutter("end_mill", hole - 0.1));
    let owned = OwnedCutters::__init__(items, None, None);
    drills_within_tolerance(hole, class, &owned)
        .iter()
        .map(|(d, _)| *d)
        .collect()
}

#[test]
fn only_smaller_drills_within_the_general_tolerance_are_taken_the_largest_first() {
    // ISO 2768-m: +/-0.2 mm for 6 to 30 mm. The exact size and a larger drill are not in the list.
    assert_eq!(sizes(14.1, "m", &[13.5, 13.95, 14.0, 14.1, 14.15, 14.2]), [14.0, 13.95]);
    // +/-0.1 mm in the fine class and for holes up to 6 mm.
    assert_eq!(sizes(14.1, "f", &[13.95, 14.05]), [14.05]);
    assert_eq!(sizes(6.0, "m", &[5.85, 5.95]), [5.95]);
    // A drill can cut 0.03 mm under its size: the hole must still be in tolerance.
    assert!(sizes(14.2, "m", &[14.0]).is_empty());
}

/// A 40 mm block with a blind hole of radius `r` from the top (z = 0) to a flat floor at `floor`: the floor and the wall.
fn blind_hole(r: f64, floor: f64) -> (Vec<[f64; 3]>, Vec<[usize; 3]>, Vec<Value>) {
    let n = 72;
    let mut vertices = vec![[0.0, 0.0, floor]];
    for z in [floor, 0.0] {
        // The chords stay outside the circle of the hole.
        let out = r / (std::f64::consts::PI / n as f64).cos();
        for k in 0..n {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            vertices.push([out * a.cos(), out * a.sin(), z]);
        }
    }
    let mut triangles: Vec<[usize; 3]> = (0..n).map(|k| [0, 1 + k, 1 + (k + 1) % n]).collect();
    for k in 0..n {
        let (a, b) = (1 + k, 1 + (k + 1) % n);
        triangles.push([a, b, b + n]);
        triangles.push([a, b + n, a + n]);
    }
    let pi = std::f64::consts::PI;
    let faces = vec![
        json!({"start": 0, "end": n, "area": pi * r * r, "centre": [0.0, 0.0, floor]}),
        json!({"start": n, "end": 3 * n, "area": -2.0 * pi * r * floor, "centre": [0.0, 0.0, floor / 2.0],
               "cylinder": [[0.0, 0.0, 0.0], [0.0, 0.0, 1.0], r]}),
    ];
    (vertices, triangles, faces)
}

/// The result of the finished-part check for a drill whose full diameter stops at `stop`.
fn check(hole: f64, drill: f64, floor: f64, stop: f64) -> Value {
    let tip = stop - drill / 2.0 / 59f64.to_radians().tan();
    let path = json!({
        "operation": "drill", "tool_axis": [0, 0, 1],
        "tool": {"catalog_id": "D", "tool_type": "drill", "diameter_mm": drill, "flute_length_mm": 60.0,
                 "tip_angle_deg": 118.0, "reach_mm": 70.0},
        "moves": [{"type": "rapid", "position": [0.0, 0.0, 5.0]}, {"type": "plunge", "position": [0.0, 0.0, tip]},
                  {"type": "retract", "position": [0.0, 0.0, 5.0]}],
    });
    let mesh = blind_hole(hole / 2.0, floor);
    let records = IndexMap::new();
    let mut args = CheckArgs::new(&records, None);
    args.mesh = Some(&mesh);
    args.complete = false;
    let setups = vec![json!({"axis": [0, 0, 1], "toolpaths": [path]})];
    check_program(&CqShape::default(), &setups, args).unwrap()["stock_vs_step"].clone()
}

#[test]
fn the_drill_point_at_a_flat_floor_does_not_depend_on_rounding() {
    for step in 0..40 {
        let drill = 6.9 + 0.005 * step as f64;
        let found = check(7.1, drill, -23.7, -23.7);
        assert_ne!(found["result"], json!("fail"), "D{drill}: {found}");
    }
}

#[test]
fn a_drill_too_deep_or_too_large_still_fails() {
    for (drill, stop) in [(7.0, -23.75), (7.0, -24.7), (7.3, -23.7)] {
        let found = check(7.1, drill, -23.7, stop);
        assert_eq!(found["result"], json!("fail"), "D{drill} to {stop}: {found}");
    }
}
