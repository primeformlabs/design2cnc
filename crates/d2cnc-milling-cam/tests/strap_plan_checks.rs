//! The strap check with the real pad positions of every clamp stage.

use d2cnc_milling_cam::milling_holding_force::{failure_text, strap_plan_checks};
use serde_json::{json, Value};

const SIZE: (f64, f64) = (300.0, 120.0);
const CUT: [f64; 4] = [-150.0, 150.0, -60.0, 60.0];

fn record(side: f64, stages: &[Vec<[f64; 2]>]) -> Value {
    let force = json!({"side_n": side, "lift_n": 100.0, "ap_mm": 2.0, "tool_mm": 12.0});
    let values = json!({"holding_safety_factor": 2.5, "holding_friction": 0.15});
    strap_plan_checks(&force, SIZE, 20.0, stages, CUT, 10_000.0, &values, 7.9, &[]).unwrap()
}
fn check<'a>(r: &'a Value, name: &str) -> &'a Value {
    r["checks"].as_array().unwrap().iter().find(|c| c["check"] == name).unwrap()
}

#[test]
fn clamps_apart_hold_what_clamps_together_do_not() {
    let apart = record(700.0, &[vec![[-140.0, 0.0], [140.0, 0.0]]]);
    let together = record(700.0, &[vec![[-140.0, -15.0], [-140.0, 15.0]]]);
    // the count-only check passes both
    assert_eq!(check(&apart, "sliding")["ok"], true);
    assert_eq!(check(&together, "sliding")["ok"], true);
    assert_eq!(apart["ok"], true, "{apart}");
    assert_eq!(together["ok"], false, "{together}");
    assert_eq!(together["failed"], json!(["twisting"]));
    assert!(failure_text(&together, "strap clamps").unwrap().contains("turns it on the table"));
}

#[test]
fn the_worst_stage_decides() {
    let good = vec![[-140.0, 0.0], [140.0, 0.0]];
    let bad = vec![[100.0, 50.0], [140.0, 50.0]];
    let r = record(700.0, &[good.clone(), bad.clone()]);
    assert_eq!(check(&r, "twisting")["stage"], 2);
    assert_eq!(check(&record(700.0, &[bad, good]), "twisting")["stage"], 1);
}

#[test]
fn allowed_force_passes_the_check() {
    let pads = [vec![[-140.0, -15.0], [-140.0, 15.0]]];
    let allowed = record(700.0, &pads)["allowed_side_n"].as_f64().unwrap();
    assert!(allowed < 700.0);
    assert_eq!(record(allowed * 0.99, &pads)["ok"], true);
}

#[test]
fn clamps_on_one_edge_do_not_stop_tipping_over_that_edge() {
    let one_edge = record(700.0, &[vec![[-60.0, 55.0], [60.0, 55.0]]]);
    let both = record(700.0, &[vec![[-60.0, -55.0], [60.0, 55.0]]]);
    let hold = |r: &Value| check(r, "tipping")["hold"].as_f64().unwrap();
    assert!(hold(&one_edge) < hold(&both) / 5.0);
}
