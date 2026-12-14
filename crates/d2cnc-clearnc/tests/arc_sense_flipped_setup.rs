//! Arc sense on flipped (-Z) setups, judged from the emitted G-code text alone.
//!
//! The law: a cutter that is already travelling does not turn back on itself where a line meets an
//! arc. A G02 posted as G03 (or the reverse) does exactly that: its 90 degree corner becomes a
//! 270 degree loop through the part. This reader shares no code with the ClearNC verifier or the
//! milling replay, because both of those take the sense convention from the post they check.

use std::collections::HashMap;

use d2cnc_clearnc::clearnc_milling::{render_milling_clearnc, translate_milling_program, ClearncMillingOp};
use d2cnc_clearnc::clearnc_pipeline::compile_clearnc_source;
use serde_json::{json, Value};

const OUTLINE: &str = include_str!("../../../examples/arc_flip_check/arc_flip_correct.cnc");

/// Each line-to-arc joint: (NC line number, cosine between the line and the arc's first direction).
fn line_to_arc_joints(nc: &str) -> Vec<(usize, f64)> {
    let (mut g, mut x, mut y) = (0i32, 0.0f64, 0.0f64);
    let mut heading: Option<(f64, f64)> = None;
    let mut joints = Vec::new();
    for (n, raw) in nc.lines().enumerate() {
        let code = raw.split('(').next().unwrap_or("");
        let mut words: HashMap<char, f64> = HashMap::new();
        let mut home = false;
        for tok in code.split_whitespace() {
            let mut cs = tok.chars();
            let letter = cs.next().unwrap();
            let Ok(value) = cs.as_str().parse::<f64>() else { continue };
            match letter {
                'G' if (0.0..=3.0).contains(&value) => g = value as i32,
                'G' if value == 28.0 || value == 52.0 => home = true,
                'X' | 'Y' | 'I' | 'J' => {
                    words.insert(letter, value);
                }
                _ => {}
            }
        }
        if home || !(words.contains_key(&'X') || words.contains_key(&'Y')) {
            continue;
        }
        let nx = words.get(&'X').copied().unwrap_or(x);
        let ny = words.get(&'Y').copied().unwrap_or(y);
        match g {
            2 | 3 => {
                // Radius vector from the centre to the start, turned 90 degrees in the arc's sense.
                let (rx, ry) = (-words.get(&'I').unwrap_or(&0.0), -words.get(&'J').unwrap_or(&0.0));
                let r = rx.hypot(ry);
                let tangent = if g == 3 { (-ry / r, rx / r) } else { (ry / r, -rx / r) };
                if let Some(h) = heading {
                    joints.push((n + 1, h.0 * tangent.0 + h.1 * tangent.1));
                }
                heading = None;
            }
            1 => {
                let d = (nx - x).hypot(ny - y);
                heading = (d > 1e-6).then(|| ((nx - x) / d, (ny - y) / d));
            }
            _ => heading = None,
        }
        (x, y) = (nx, ny);
    }
    joints
}

fn assert_no_turn_back(name: &str, nc: &str) {
    let joints = line_to_arc_joints(nc);
    assert!(!joints.is_empty(), "{name}: no line-to-arc joint to judge\n{nc}");
    for (line, cos) in joints {
        assert!(cos > -0.5, "{name} NC line {line}: the arc turns back on the cut (cos {cos:.3})\n{nc}");
    }
}

#[test]
fn contour_corners_keep_their_sense_on_both_sides() {
    for controller in ["mitsubishi_m80", "fanuc_mill", "syntec_21ma_vmc", "haas_vf2ss"] {
        let out = compile_clearnc_source(OUTLINE, Some(controller), None, None, None, Some(false), None);
        assert!(out.ok, "{controller}: {}\n{:?}", out.validation, out.replay);
        let nc = serde_json::to_value(out.gcode.as_ref().unwrap()).unwrap();
        let setups = nc.as_object().expect("one program per setup");
        assert_eq!(setups.len(), 2, "{controller}");
        for (name, text) in setups {
            assert_no_turn_back(&format!("{controller} {name}"), text.as_str().unwrap());
        }
    }
}

/// The mutation: the law must reject the program it exists to reject.
#[test]
fn the_law_rejects_swapped_arcs() {
    let out = compile_clearnc_source(OUTLINE, Some("mitsubishi_m80"), None, None, None, Some(false), None);
    let nc = serde_json::to_value(out.gcode.as_ref().unwrap()).unwrap();
    let good = nc["setup_2"].as_str().unwrap();
    let bad = good.replace("G02 ", "G0# ").replace("G03 ", "G02 ").replace("G0# ", "G03 ");
    assert!(line_to_arc_joints(&bad).iter().any(|(_, cos)| *cos < -0.5));
}

fn verbatim_program(axis_z: i64) -> (Value, Value, Value) {
    // A line along +X, then a 90 degree ccw corner (seen from part +Z) about (30, 0).
    let z = |depth: f64| if axis_z > 0 { -depth } else { -20.0 + depth };
    let program = json!({
        "part_name": "VERBATIM_ARC",
        "material": { "family": "aluminum", "grade": "AL6061-T6" },
        "stock": { "x": 100.0, "y": 80.0, "z": 20.0 },
        "operations": [{
            "operation_type": "profile_contour",
            "toolpaths": [{
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, axis_z],
                "spindle_rpm": 5500,
                "feed_mm_min": 500.0,
                "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 25.0, "stickout_mm": 40.0 },
                "moves": [
                    { "type": "rapid", "position": [10.0, -5.0, z(-5.0)] },
                    { "type": "plunge", "position": [10.0, -5.0, z(2.0)], "feed_mm_min": 200.0 },
                    { "type": "feed", "position": [30.0, -5.0, z(2.0)] },
                    { "type": "arc", "position": [35.0, 0.0, z(2.0)], "arc_center": [30.0, 0.0], "arc_direction": "ccw" },
                    { "type": "retract", "position": [35.0, 0.0, z(-5.0)] }
                ]
            }]
        }]
    });
    let state = json!({
        "magazine": { "mounts": { "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let posted = json!({ "setups": [{
        "work_offset": "G54",
        "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
        "placement": { "method": "vise", "grip_mm": 6.0 }
    }] });
    (program, state, posted)
}

/// Verbatim plan arcs are named from part +Z, so the translator (not the post) owns their flip.
#[test]
fn verbatim_plan_arcs_keep_their_shape_on_both_sides() {
    for axis_z in [1, -1] {
        let (program, state, posted) = verbatim_program(axis_z);
        let plan = translate_milling_program(&program, "VERBATIM_ARC", &state, &posted, None).expect("translate");
        assert!(
            matches!(plan.setups[0].operations[0], ClearncMillingOp::SampledSurface { .. }),
            "the case must take the verbatim path"
        );
        let src = render_milling_clearnc(&plan);
        let out = compile_clearnc_source(&src, Some("mitsubishi_m80"), None, Some(&plan.tool_offsets), None, Some(false), None);
        let gcode = out.gcode.as_ref().unwrap_or_else(|| panic!("axis {axis_z}: {}\n{src}", out.validation));
        let nc = serde_json::to_value(gcode).unwrap();
        assert_no_turn_back(&format!("axis {axis_z}"), nc["setup_1"].as_str().unwrap());
    }
}
