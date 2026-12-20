//! Holes and pockets that open into another recess, and the sharp corners of an open cutout.
//!
//! The rules looked at the box of the part only: a through hole that starts on the floor of a pocket
//! was a blind hole, a pocket in the floor of a slot was no pocket, and the bottom edge of an open
//! slot asked for wire EDM.

use std::path::PathBuf;
use std::sync::Arc;

use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
use sc_occ::solidcore_ops::{make_box, make_cylinder, Body};
use sc_py::{JsonMap, Value};

use crate::manufacturing::detect_manufacturing_features;
use crate::milled_shapes::{milled_shapes, MilledShapeKind};

fn cut(base: Body, tool: Body) -> Body {
    boolean(base, tool, BooleanOp::Subtract)
        .expect("boolean subtract ok")
        .expect("non-empty subtract result")
}

fn join(base: Body, other: Body) -> Body {
    boolean(base, other, BooleanOp::Union)
        .expect("boolean union ok")
        .expect("non-empty union result")
}

fn block() -> Body {
    make_box([0.0, 0.0, 0.0], [100.0, 80.0, 40.0]).expect("block")
}

fn drill(x: f64, y: f64, z: f64, radius: f64, height: f64) -> Body {
    make_cylinder([x, y, z], radius, height).expect("drill")
}

fn features(body: Body) -> JsonMap<String, Value> {
    let (record, _order) = body.to_record().expect("to_record");
    let geometry =
        crate::load_geometry_from_solidcore_brep(Arc::new(record), "part.step", None, None)
            .expect("load geometry");
    detect_manufacturing_features(&geometry, false)
}

fn list<'a>(features: &'a JsonMap<String, Value>, key: &str) -> &'a Vec<Value> {
    features[key].as_array().expect(key)
}

fn hole_kinds(features: &JsonMap<String, Value>) -> Vec<(f64, String)> {
    let mut kinds: Vec<(f64, String)> = list(features, "holes")
        .iter()
        .map(|hole| {
            (
                hole["radius"].as_f64().expect("radius"),
                hole["kind"].as_str().expect("kind").to_string(),
            )
        })
        .collect();
    kinds.sort_by(|a, b| a.partial_cmp(b).expect("finite"));
    kinds
}

fn kinds(expected: &[(f64, &str)]) -> Vec<(f64, String)> {
    expected.iter().map(|(r, k)| (*r, k.to_string())).collect()
}

#[test]
fn through_hole_from_a_pocket_floor_is_through() {
    let body = cut(block(), make_box([20.0, 20.0, 25.0], [60.0, 40.0, 20.0]).expect("pocket"));
    let found = features(cut(body, drill(50.0, 40.0, -5.0, 5.0, 60.0)));
    assert_eq!(hole_kinds(&found), kinds(&[(5.0, "through_hole")]));
}

#[test]
fn blind_hole_from_a_pocket_floor_stays_blind() {
    let body = cut(block(), make_box([20.0, 20.0, 25.0], [60.0, 40.0, 20.0]).expect("pocket"));
    let found = features(cut(body, drill(50.0, 40.0, 10.0, 5.0, 60.0)));
    assert_eq!(hole_kinds(&found), kinds(&[(5.0, "blind_hole")]));
}

#[test]
fn counterbore_is_blind_and_its_pilot_is_through() {
    let body = cut(block(), drill(50.0, 40.0, -5.0, 4.0, 60.0));
    let found = features(cut(body, drill(50.0, 40.0, 30.0, 8.0, 20.0)));
    assert_eq!(
        hole_kinds(&found),
        kinds(&[(4.0, "through_hole"), (8.0, "blind_hole")])
    );
}

#[test]
fn pocket_in_a_slot_floor_is_a_pocket() {
    let body = cut(block(), make_box([-5.0, 15.0, 30.0], [110.0, 50.0, 20.0]).expect("slot"));
    let found = features(cut(body, make_box([30.0, 25.0, 20.0], [40.0, 30.0, 20.0]).expect("pocket")));
    let pockets = list(&found, "pockets");
    assert_eq!(pockets.len(), 1, "{pockets:?}");
    // From the slot floor (z 30) to the pocket floor (z 20), not from the top of the block.
    assert!((pockets[0]["depth"].as_f64().expect("depth") - 10.0).abs() < 1e-6);
}

#[test]
fn boss_on_a_recess_floor_is_not_a_pocket() {
    let body = cut(block(), make_box([-5.0, 10.0, 20.0], [110.0, 60.0, 30.0]).expect("slot"));
    let found = features(join(body, make_box([40.0, 30.0, 15.0], [20.0, 20.0, 15.0]).expect("boss")));
    assert!(list(&found, "pockets").is_empty(), "{:?}", found["pockets"]);
}

#[test]
fn bosses_around_the_middle_of_a_plate_are_no_pocket() {
    // Four bosses on a plate; a side of each one faces the middle of the plate.
    let mut body = make_box([0.0, 0.0, 0.0], [100.0, 80.0, 10.0]).expect("plate");
    for (x, y) in [(5.0, 35.0), (85.0, 35.0), (45.0, 5.0), (45.0, 65.0)] {
        body = join(body, make_box([x, y, 5.0], [10.0, 10.0, 15.0]).expect("boss"));
    }
    let found = features(body);
    assert!(list(&found, "pockets").is_empty(), "{:?}", found["pockets"]);
}

#[test]
fn open_slot_floor_edges_need_no_edm() {
    let found = features(cut(block(), make_box([-5.0, 25.0, 25.0], [110.0, 30.0, 20.0]).expect("slot")));
    assert_eq!(list(&found, "through_cutouts").len(), 1);
    assert!(list(&found, "sharp_internal_corners").is_empty(), "{:?}", found["sharp_internal_corners"]);
}

#[test]
fn window_corners_still_need_edm() {
    let found = features(cut(block(), make_box([30.0, 25.0, -5.0], [40.0, 30.0, 60.0]).expect("window")));
    assert_eq!(list(&found, "through_cutouts").len(), 1);
    assert_eq!(list(&found, "sharp_internal_corners").len(), 4);
}

#[test]
fn window_closed_by_a_round_wall_keeps_its_sharp_corners() {
    // A D-shaped window: three flat walls and one round wall.
    let body = cut(block(), make_box([30.0, 25.0, -5.0], [30.0, 30.0, 60.0]).expect("window"));
    let found = features(cut(body, drill(60.0, 40.0, -5.0, 15.0, 60.0)));
    assert_eq!(list(&found, "sharp_internal_corners").len(), 2);
}

#[test]
fn two_segments_on_top_of_each_other_make_a_complete_chain() {
    // MachinePlan-10K part 01043 ran past the end of such a chain and crashed the classifier.
    let (a, b) = ([0.0, 0.0], [1.0, 0.0]);
    let (loops, chains, _) = crate::mesh2d::_join(&[[1, 2], [2, 1]], &[[a, b], [b, a]], &[7, 8]);
    assert!(loops.is_empty());
    assert_eq!(chains.len(), 1);
    assert_eq!(chains[0].0, vec![a, b, a]);
    assert_eq!(chains[0].1, vec![7, 8]);
}

/// The slots, steps and chamfers of a body, with the rounded width.
fn shapes(body: Body) -> Vec<(MilledShapeKind, Option<f64>)> {
    let (record, _order) = body.to_record().expect("to_record");
    let geometry =
        crate::load_geometry_from_solidcore_brep(Arc::new(record), "part.step", None, None)
            .expect("load geometry");
    let pockets: Vec<JsonMap<String, Value>> =
        list(&detect_manufacturing_features(&geometry, false), "pockets")
            .iter()
            .filter_map(|pocket| pocket.as_object().cloned())
            .collect();
    milled_shapes(&geometry, &pockets)
        .into_iter()
        .map(|s| (s.kind, s.width.map(|w| (w * 1000.0).round() / 1000.0)))
        .collect()
}

#[test]
fn open_and_half_open_slots_are_slots() {
    let through = cut(block(), make_box([-5.0, 25.0, 25.0], [110.0, 30.0, 20.0]).expect("slot"));
    assert_eq!(shapes(through), vec![(MilledShapeKind::Slot, Some(30.0))]);
    let half = cut(block(), make_box([-5.0, 25.0, 25.0], [60.0, 30.0, 20.0]).expect("slot"));
    assert_eq!(shapes(half), vec![(MilledShapeKind::Slot, Some(30.0))]);
}

#[test]
fn corner_and_side_steps_are_steps() {
    let corner = cut(block(), make_box([70.0, 50.0, 25.0], [40.0, 40.0, 20.0]).expect("notch"));
    assert_eq!(shapes(corner), vec![(MilledShapeKind::Step, None)]);
    let side = cut(block(), make_box([-5.0, 50.0, 25.0], [110.0, 40.0, 20.0]).expect("side"));
    assert_eq!(shapes(side), vec![(MilledShapeKind::Step, None)]);
}

#[test]
fn closed_shapes_and_bosses_are_no_slot_and_no_step() {
    assert!(shapes(block()).is_empty());
    let window = make_box([30.0, 25.0, -5.0], [40.0, 30.0, 60.0]).expect("window");
    assert!(shapes(cut(block(), window)).is_empty());
    let pocket = make_box([30.0, 25.0, 25.0], [40.0, 30.0, 60.0]).expect("pocket");
    assert!(shapes(cut(block(), pocket)).is_empty());
    let boss = make_box([40.0, 30.0, 35.0], [20.0, 20.0, 20.0]).expect("boss");
    assert!(shapes(join(block(), boss)).is_empty());
}

/// Parts of MachinePlan-10K (CC BY 4.0, see tests/fixtures/machineplan/README.md).
fn machineplan(number: &str) -> JsonMap<String, Value> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join(format!("tests/fixtures/machineplan/featured_part_{number}.stp"));
    let geometry = crate::geometry_loader::load_step_geometry(&path, None).expect("load STEP");
    detect_manufacturing_features(&geometry, false)
}

#[test]
fn machineplan_through_holes_from_a_slot_floor() {
    // NX drills six 9.8 mm through holes. One starts on the floor of the slot.
    let found = machineplan("00060");
    assert_eq!(hole_kinds(&found), vec![(4.9, "through_hole".to_string()); 6]);
    assert!(list(&found, "sharp_internal_corners").is_empty());
}

#[test]
fn machineplan_pocket_in_a_recess_floor() {
    // NX mills one closed rectangular pocket; it opens into the floor of another recess.
    assert_eq!(list(&machineplan("00168"), "pockets").len(), 1);
}

#[test]
fn machineplan_register_names_the_slot_the_step_and_the_chamfer() {
    // NX has one slot in part 00060, and one corner notch and one chamfer in part 00168.
    for (number, expected) in [("00060", vec!["slot"]), ("00168", vec!["step", "chamfer"])] {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("tests/fixtures/machineplan/featured_part_{number}.stp"));
        let result = crate::classifier::classify_step_file(&path).to_dict();
        let named: Vec<String> = result["feature_register"]["features"]
            .as_array()
            .expect("features")
            .iter()
            .filter(|f| f["source"] == "classifier.milled_shapes")
            .map(|f| f["kind"].as_str().expect("kind").to_string())
            .collect();
        assert_eq!(named, expected, "part {number}");
    }
}

#[test]
fn machineplan_hole_through_a_chamfer_keeps_the_height_of_the_part() {
    // The edge of a round wall in a chamfer is an arc of an ellipse. It reached above the top face,
    // so the plate had the wrong height and no through profile.
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/machineplan/featured_part_00086.stp");
    let geometry = crate::geometry_loader::load_step_geometry(&path, None).expect("load STEP");
    assert!(geometry.edge_features.iter().any(|edge| edge.curve_type == "ellipse"));
    let (low, high) =
        crate::boundary_extent::boundary_interval(&geometry, (0.0, 0.0, 1.0), None).expect("span");
    let (bottom, top) = (geometry.bounds_min.expect("box").2, geometry.bounds_max.expect("box").2);
    assert!((low - bottom).abs() < 1e-4 && (high - top).abs() < 1e-4, "{low} {high}");
    let unfold = crate::unfold_test::run_unfold_test(&geometry, None);
    assert!(crate::through_profile::through_profile(&geometry, Some(&unfold.details)).is_some());
}
