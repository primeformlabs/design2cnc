//! input_shaft.step: a turned shaft whose two cam lobes sit 1.44 mm off the main axis, 180 degrees
//! apart, with a blind D-bore from the Z -5.9 end. It was Ambiguous ("could not decide the
//! process"): the shaft rule takes one offset disc between two equal journals, and the spin
//! overlap (0.87) is under the Turn + Mill threshold.

use std::path::PathBuf;

use sc_py::Value;

use crate::classifier::classify_step_file;
use crate::eccentric_turning::eccentric_turning_evidence;
use crate::geometry_loader::load_step_geometry;
use crate::models::{ClassificationStatus, ProcessFamily};
use crate::process_routes::build_process_routes;

fn shaft() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("testdata/eccentric_shaft/input_shaft.step")
}

fn f(v: &Value) -> f64 {
    v.as_f64().expect("number")
}

fn ids(v: &Value) -> Vec<i64> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| x.as_i64().expect("id"))
        .collect()
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6, "{a} != {b}");
}

#[test]
fn two_lobes_are_eccentric_setups_180_degrees_apart_and_the_d_bore_is_vmc_milling() {
    let geometry = load_step_geometry(&shaft(), None).expect("load");
    let evidence = eccentric_turning_evidence(&geometry, &[]).expect("eccentric evidence");
    assert_eq!(evidence["face_partition_complete"], Value::Bool(true));
    assert_eq!(evidence["eccentric_setups"].as_i64(), Some(2));
    let ops = evidence["secondary_operations"].as_array().expect("ops");
    assert_eq!(ops.len(), 3);
    let (first, second, bore) = (&ops[0], &ops[1], &ops[2]);
    assert_eq!(first["kind"], "eccentric_turning");
    assert_eq!(second["kind"], "eccentric_turning");
    close(f(&first["offset_mm"]), 1.44);
    close(f(&second["offset_mm"]), 1.44);
    close(f(&first["phase_deg"]), 90.0);
    close(f(&second["phase_deg"]), 270.0);
    close(f(&second["relative_phase_deg"]), 180.0);
    let lobes = first["lobes"].as_array().expect("lobes");
    assert_eq!(lobes.len(), 2);
    close(f(&lobes[0]["diameter_mm"]), 14.65);
    assert_eq!(lobes[0]["full_round"], Value::Bool(false));
    close(f(&lobes[1]["diameter_mm"]), 15.0065);
    close(f(&first["turned_envelope_diameter_mm"]), 15.0065 + 2.0 * 1.44);
    close(f(&evidence["stock_diameter_min_mm"]), 17.8865);

    assert_eq!(bore["kind"], "d_bore");
    assert_eq!(bore["machine_role"], "vmc");
    assert_eq!(ids(&bore["face_ids"]).len(), 3);
    close(f(&bore["bore_diameter_mm"]), 8.05);
    close(f(&bore["flat_distance_mm"]), 3.55);
    close(f(&bore["across_flat_mm"]), 7.575);
    close(f(&bore["depth_mm"]), 19.4);
    assert_eq!(bore["open_end"], "low");
    close(f(&bore["max_predrill_diameter_mm"]), 7.1);
}

#[test]
fn classifier_routes_turning_then_milling_for_the_d_bore_only() {
    crate::solidcore_tests::register_stub_lathe_cam_bridge();
    let result = classify_step_file(&shaft());
    assert_eq!(result.family, Some(ProcessFamily::TURN_MILL));
    assert_eq!(result.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(result.confidence, Some(0.9));
    let dict = result.to_dict();
    let routes = build_process_routes(&dict, None);
    let route = &routes["routes"].as_array().expect("routes")[0];
    let steps = route["steps"].as_array().expect("steps");
    assert_eq!(steps.len(), 2);
    assert_eq!(steps[0]["process"], "cnc_turning");
    assert_eq!(steps[1]["process"], "cnc_milling");
    let milled: Vec<&str> = steps[1]["features"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(Value::as_str)
        .collect();
    assert_eq!(
        milled.len(),
        1,
        "only the D-bore goes to the VMC: {milled:?}"
    );
    let issues = dict["manufacturing_plan"]["issues"]
        .as_array()
        .expect("issues");
    let issue = issues.iter().find(|i| i["id"] == milled[0]).expect("issue");
    assert_eq!(issue["code"], "secondary_milling");

    // Verify feature register carries eccentric phase and D-bore dimensions.
    let features = dict["feature_register"]["features"]
        .as_array()
        .expect("feature register features");
    let eccentric_feats: Vec<&Value> = features
        .iter()
        .filter(|feat| feat["kind"] == "eccentric_turning")
        .collect();
    assert_eq!(eccentric_feats.len(), 2);
    for feat in eccentric_feats {
        assert!(feat["nominal"]["offset_mm"].as_f64().is_some());
        assert!(feat["nominal"]["phase_deg"].as_f64().is_some());
    }
    let d_bore_feat = features
        .iter()
        .find(|feat| feat["kind"] == "d_bore")
        .expect("d_bore feature in feature register");
    close(f(&d_bore_feat["nominal"]["bore_diameter_mm"]), 8.05);
    close(f(&d_bore_feat["nominal"]["flat_distance_mm"]), 3.55);
    close(f(&d_bore_feat["nominal"]["across_flat_mm"]), 7.575);
}

#[test]
fn algorithm_config_and_fingerprints_map_eccentric_turning() {
    assert_eq!(crate::ENGINE_VERSION, "0.8.35");
    let cfg = crate::classifier::algorithm_config();
    assert_eq!(cfg.get("implementation_revision").and_then(Value::as_i64), Some(52));
    assert_eq!(
        cfg.get("eccentric_turning").and_then(Value::as_str),
        Some(crate::eccentric_turning::VERSION)
    );
    let unmapped = crate::family_fingerprints::unmapped_keys(None);
    assert!(
        unmapped.is_empty(),
        "every ALGORITHM_CONFIG key must be mapped in family_fingerprints: {unmapped:?}"
    );
}

#[test]
fn pure_eccentric_shaft_without_d_bore_classifies_as_turning_only() {
    use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
    use sc_occ::solidcore_ops::make_cylinder;
    use std::sync::Arc;

    crate::solidcore_tests::register_stub_lathe_cam_bridge();

    // Two coaxial journals (Ø10, z = 0..20 and z = 30..50) with an offset lobe (Ø16, offset +2mm in Y, z = 20..30).
    // Main axis round area = 2 * (2*pi*5*20) = 400*pi > lobe area (2*pi*8*10 = 160*pi).
    // Offset ratio = 2.0 / 8.0 = 0.25 <= MAX_OFFSET_RATIO (0.5).
    let j1 = make_cylinder([0.0, 0.0, 0.0], 5.0, 22.0).expect("j1");
    let lobe = make_cylinder([0.0, 2.0, 20.0], 8.0, 10.0).expect("lobe");
    let j2 = make_cylinder([0.0, 0.0, 28.0], 5.0, 22.0).expect("j2");
    let body = boolean(j1, lobe, BooleanOp::Union)
        .expect("u1")
        .expect("non-empty u1");
    let body = boolean(body, j2, BooleanOp::Union)
        .expect("u2")
        .expect("non-empty u2");
    let (record, _) = body.to_record().expect("to_record");
    let brep = Arc::new(record);

    let geom = crate::load_geometry_from_solidcore_brep(
        Arc::clone(&brep),
        "pure_eccentric_cam.step",
        None,
        None,
    )
    .expect("load brep");
    let evidence = eccentric_turning_evidence(&geom, &[]).expect("eccentric evidence");
    assert_eq!(evidence["eccentric_setups"].as_i64(), Some(1));
    let ops = evidence["secondary_operations"].as_array().expect("ops");
    assert_eq!(ops.len(), 1);
    assert_eq!(ops[0]["kind"], "eccentric_turning");
    assert_eq!(ops[0]["machine_role"], "lathe");
    close(f(&ops[0]["offset_mm"]), 2.0);
    close(f(&ops[0]["phase_deg"]), 90.0);

    // Note: shaft_routing_evidence handles a single offset disc between two equal journals as
    // TURN_MILL, whereas adding a second offset lobe (180° apart) bypasses shaft_routing and hits
    // eccentric_turning directly as TURNING (no VMC operations).
    let lobe2 = make_cylinder([0.0, -2.0, 50.0], 8.0, 10.0).expect("lobe2");
    let j3 = make_cylinder([0.0, 0.0, 58.0], 5.0, 22.0).expect("j3");
    let twin = boolean(body, lobe2, BooleanOp::Union)
        .expect("u3")
        .expect("non-empty u3");
    let twin = boolean(twin, j3, BooleanOp::Union)
        .expect("u4")
        .expect("non-empty u4");
    let (twin_rec, _) = twin.to_record().expect("twin to_record");
    let twin_brep = Arc::new(twin_rec);
    let res = crate::classify_solidcore_brep(twin_brep, "twin_lobe_eccentric.step", None);
    assert_eq!(res.family, Some(ProcessFamily::TURNING));
    assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
    assert_eq!(res.confidence, Some(0.9));
    let dict = res.to_dict();
    let routes = build_process_routes(&dict, None);
    let route = &routes["routes"].as_array().expect("routes")[0];
    let steps = route["steps"].as_array().expect("steps");
    assert_eq!(steps.len(), 1);
    assert_eq!(steps[0]["process"], "cnc_turning");
}

#[test]
fn eccentric_turning_rejects_excessive_offset_and_off_axis_bores() {
    use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
    use sc_occ::solidcore_ops::make_cylinder;
    use std::sync::Arc;

    // 1. Offset > 0.5 * lobe radius (offset 5mm on R8 lobe => ratio 0.625 > 0.5) must reject.
    let j1 = make_cylinder([0.0, 0.0, 0.0], 5.0, 12.0).expect("j1");
    let far_lobe = make_cylinder([0.0, 5.0, 10.0], 8.0, 15.0).expect("far_lobe");
    let j2 = make_cylinder([0.0, 0.0, 23.0], 5.0, 12.0).expect("j2");
    let body = boolean(j1, far_lobe, BooleanOp::Union)
        .expect("u1")
        .expect("non-empty u1");
    let body = boolean(body, j2, BooleanOp::Union)
        .expect("u2")
        .expect("non-empty u2");
    let (rec, _) = body.to_record().expect("to_record");
    let geom = crate::load_geometry_from_solidcore_brep(Arc::new(rec), "far.step", None, None)
        .expect("load");
    assert!(eccentric_turning_evidence(&geom, &[]).is_none());

    // 2. Stepped shaft with an off-axis drilled hole (concave offset cylinder) must reject.
    let base = make_cylinder([0.0, 0.0, 0.0], 20.0, 20.0).expect("base");
    let neck = make_cylinder([0.0, 0.0, 18.0], 12.0, 15.0).expect("neck");
    let shaft = boolean(base, neck, BooleanOp::Union)
        .expect("u")
        .expect("non-empty u");
    let hole = make_cylinder([6.0, 0.0, -2.0], 3.0, 24.0).expect("hole");
    let drilled = boolean(shaft, hole, BooleanOp::Subtract)
        .expect("sub")
        .expect("non-empty sub");
    let (drec, _) = drilled.to_record().expect("drec");
    let dgeom = crate::load_geometry_from_solidcore_brep(Arc::new(drec), "drilled.step", None, None)
        .expect("load drilled");
    assert!(eccentric_turning_evidence(&dgeom, &[]).is_none());
}

#[test]
fn existing_example_steps_do_not_false_positive_as_eccentric_turning() {
    let examples = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/step");
    for name in [
        "04_flanged_plain_bearing.step",
        "11_poppet_valve.step",
        "hard_jaw_pocket_plate.step",
        "stepped_shaft_20_14.step",
        "turnmill_cross_drilled_sleeve.step",
    ] {
        let path = examples.join(name);
        if !path.exists() {
            continue;
        }
        let geom = load_step_geometry(&path, None)
            .unwrap_or_else(|e| panic!("failed to load {name}: {e}"));
        assert!(
            eccentric_turning_evidence(&geom, &[]).is_none(),
            "{name} should not match eccentric_turning_evidence"
        );
    }
}
