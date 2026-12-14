//! Every recognised feature is cut. A plan that faces and squares the block and drops the pocket, the holes or
//! the raised pads must never come back as a good plan.

use design2cnc::{build_milling_setup, MillingPlanConfig, PresetOverrides, StepSession};

const MILL: &str = "mitsubishi_m80";

fn manifest(rel: &str) -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(rel)
}

/// Plan a part and return its operation ids, after checking that the finished-part check proved every face.
fn planned_operations(step: &str, faces: u64) -> Vec<String> {
    let bytes = std::fs::read(manifest("../../examples").join(step)).unwrap();
    let session = StepSession::from_step_bytes(&bytes, None, Some("part")).unwrap();
    let setup = build_milling_setup(&PresetOverrides {
        material_family: Some("aluminum"),
        controller: Some(MILL),
        ..Default::default()
    });
    let plan = session.plan_milling(&MillingPlanConfig::new(setup)).unwrap();
    let check = &plan.program["program_check"]["stock_vs_step"];
    assert_eq!(check["result"], "pass", "{step}: {check}");
    // `pass` over zero faces is no check at all.
    assert_eq!(check["left"]["faces"].as_u64(), Some(faces), "{step}: {check}");
    let operations = plan.program["operations"].as_array().unwrap();
    operations.iter().map(|o| o["id"].as_str().unwrap().to_string()).collect()
}

#[test]
fn features_the_pocket_and_the_holes_of_the_plate_are_cut() {
    let ids = planned_operations("step/hard_jaw_pocket_plate.step", 15);
    assert!(ids.iter().any(|id| id.contains("pocket")), "{ids:?}");
    assert!(ids.iter().any(|id| id.contains("drill")), "{ids:?}");
}

#[test]
fn features_the_raised_pads_are_cut_from_both_sides() {
    let ids = planned_operations("arc_flip_check/arc_flip_part.step", 24);
    assert_eq!(ids.iter().filter(|id| id.contains("level_rough")).count(), 2, "{ids:?}");
}
