//! Regression tests for L-bracket / multi-ring / partial-arc / side-axis fixes:
//! - Fix B: `side_corner_profile` emits true circular `arc` moves (with 3D `arc_center` and
//!   setup-aware `arc_direction`) instead of dense tessellated polylines, and posts clean G02/G03
//!   through `milling_nc_post::post_setup` on side-axis setups (`<Y`).
//! - Fix C1: `MathematicalProgram::surface` enforces a remaining-stock ball-mill immersion safety
//!   gate so a short-reach ball mill can never plunge deeply through uncut solid stock.
//! - Fix C2: Two-sided open sloped planar walls (e.g. a centered 57° L-bracket gusset whose normal
//!   is perpendicular to `±X`) are recognized as 2.5D side-millable in `face_check` and emitted as
//!   native open-boundary `level_rough` toolpaths by `side_extruded_profile`.

use d2cnc_milling_cam::face_check::face_check;
use d2cnc_milling_cam::milling_math_program::MathematicalProgram;
use d2cnc_milling_cam::milling_nc_post::{post_setup, replay, NcSetup, PostArgs};
use serde_json::{json, Value};

fn aluminum_cutting() -> Value {
    json!({
        "_group": "CN-AL",
        "end_mill": {
            "vc_m_min": 200.0,
            "feed_per_tooth_ratio": 0.008,
            "ap_ratio": 0.5,
            "ae_ratio": 0.4
        },
        "ball_end_mill": {
            "vc_m_min": 180.0,
            "feed_per_tooth_ratio": 0.008,
            "ap_ratio": 0.25,
            "ae_ratio": 0.25
        }
    })
}

fn default_machine() -> Value {
    json!({
        "machine_id": "vmc-1",
        "code": "VMC-1",
        "name": "3-Axis VMC",
        "interface": "BT40",
        "spindle_interface": "BT40",
        "maximum_spindle_speed_rpm": 10000.0,
        "max_cutting_feed_mm_min": 8000.0,
        "rapid_rate_mm_min": 24000.0,
        "tool_change_seconds": 6.0,
        "nc_dialect": "mitsubishi_m80"
    })
}

fn endmill_16_row() -> Value {
    json!({
        "assembly_id": "EM-16",
        "cutter_tool_item_id": "EM-16",
        "label": "16mm 3F Flat End Mill",
        "name": "16mm 3F Flat End Mill",
        "category": "flat_endmill",
        "tool_type": "end_mill",
        "tool_material": "carbide",
        "diameter_mm": 16.0,
        "flutes": 3,
        "num_flutes": 3,
        "flute_mm": 40.0,
        "flute_length_mm": 40.0,
        "cutting_length_mm": 40.0,
        "reach_mm": 65.0,
        "stickout_mm": 75.0,
        "neck_diameter_mm": 15.2,
        "neck_length_mm": 65.0,
        "shank_diameter_mm": 16.0,
        "holder_diameter_mm": 50.0,
        "holder_length_mm": 70.0,
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "source": "owned",
        "owned": true,
        "material_keys": ["aluminum", "aluminum_6061"]
    })
}

fn ball_6_row() -> Value {
    json!({
        "assembly_id": "BM-6",
        "cutter_tool_item_id": "BM-6",
        "label": "6mm 2F Ball End Mill",
        "name": "6mm 2F Ball End Mill",
        "category": "ball_endmill",
        "tool_type": "ball_end_mill",
        "tool_material": "carbide",
        "diameter_mm": 6.0,
        "flutes": 2,
        "num_flutes": 2,
        "flute_mm": 12.0,
        "flute_length_mm": 12.0,
        "cutting_length_mm": 12.0,
        "reach_mm": 30.0,
        "stickout_mm": 40.0,
        "shank_diameter_mm": 6.0,
        "holder_diameter_mm": 34.0,
        "holder_length_mm": 70.0,
        "eligible_for_current_material": true,
        "interface_qualified_machines": [{ "machine_id": "vmc-1" }],
        "source": "owned",
        "owned": true,
        "material_keys": ["aluminum", "aluminum_6061"]
    })
}

/// Fix B: `side_corner_profile` on `<Y` emits exact circular `arc` moves (not 74-segment polylines)
/// and posts clean `G02`/`G03` blocks via `milling_nc_post::post_setup` + `replay`.
#[test]
fn fix_b_side_corner_profile_emits_true_arcs_and_posts_g02_g03_on_side_axis() {
    let plan = json!({
        "stock": { "length": 124.0, "width": 94.0, "height": 144.0, "axis": "x" },
        "finished_envelope": {
            "length": 120.0,
            "width": 90.0,
            "height": 140.0,
            "center_mm": { "x": 60.0, "y": 45.0, "z": 70.0 }
        },
        "operations": []
    });
    let part = json!({
        "bounding_box": {
            "x_min": 0.0, "x_max": 120.0,
            "y_min": 0.0, "y_max": 90.0,
            "z_min": 0.0, "z_max": 140.0
        },
        "faces": []
    });
    let em16 = endmill_16_row();
    let snapshot = json!({ "tools": [em16.clone()] });
    let mut prog = MathematicalProgram::__init__(
        &plan,
        part,
        &snapshot,
        &[em16],
        &default_machine(),
        &aluminum_cutting(),
    )
    .expect("init MathematicalProgram");

    let op = json!({
        "id": "op39_side_corner_profile_neg_y",
        "operation_type": "profile_contour",
        "params": {
            "face_selector": "<Y",
            "approach": "side_corner_profile",
            "depth": 15.0,
            "corners": [
                { "cu": 10.0, "cv": 130.0, "radius_mm": 10.0, "du": -1.0, "dv": 1.0, "span": [0.0, 15.0] },
                { "cu": 110.0, "cv": 130.0, "radius_mm": 10.0, "du": 1.0, "dv": 1.0, "span": [0.0, 15.0] }
            ]
        }
    });

    let natives = prog
        .side_corner_profile(&op, None)
        .expect("side_corner_profile");
    assert_eq!(natives.len(), 1, "expected 1 native toolpath");
    let tp = &natives[0]["toolpath"];
    let moves = tp["moves"].as_array().expect("moves array");

    let arc_moves: Vec<&Value> = moves
        .iter()
        .filter(|m| m["type"] == json!("arc"))
        .collect();
    assert!(
        arc_moves.len() >= 2,
        "expected >= 2 circular arc moves for 2 R10 corners, got {} (total moves={})",
        arc_moves.len(),
        moves.len()
    );
    assert!(
        moves.len() <= 24,
        "expected compact arc toolpath (<= 24 moves vs 162 tessellated), got {}",
        moves.len()
    );
    for a in &arc_moves {
        let ctr = a["arc_center"].as_array().expect("3D arc_center");
        assert_eq!(ctr.len(), 3, "side-axis arc_center must be 3D: {a}");
        let dir = a["arc_direction"].as_str().expect("arc_direction");
        assert!(dir == "cw" || dir == "ccw", "unexpected arc_direction: {dir}");
    }

    // Verify legacy `milling_nc_post::post_setup` + `replay` posts clean G02/G03 on <Y.
    let nc_tp = json!({
        "operation_type": "profile_contour",
        "axis": [0, -1, 0],
        "tool": natives[0]["tool"].clone(),
        "moves": tp["moves"].clone(),
        "spindle_rpm": tp["spindle_rpm"].clone(),
        "feed_mm_min": tp["feed_mm_min"].clone()
    });
    let nc_setup = NcSetup {
        axis: [0, -1, 0],
        rank: 2,
        first: 0,
        toolpaths: vec![nc_tp],
    };
    let posted = post_setup(
        &nc_setup,
        &PostArgs {
            dialect: "mitsubishi_m80".to_string(),
            work_offset: Some("G55".to_string()),
            frame_box: json!({
                "x_min": -62.0, "x_max": 62.0,
                "y_min": -47.0, "y_max": 47.0,
                "z_min": -72.0, "z_max": 72.0
            }),
            mounts: json!({
                "EM-16": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1, "pocket": 1 }
            }),
            min_clearance: Some(5.0),
            ..Default::default()
        },
    )
    .expect("post_setup on <Y side_corner_profile");
    let nc_text = posted["text"].as_str().expect("NC text");
    assert!(
        nc_text.contains("G02 ") && nc_text.contains("G03 "),
        "expected both G02 and G03 for symmetric left/right R10 corners on <Y:\n{nc_text}"
    );
    let replayed = replay(nc_text).expect("replay on <Y arcs");
    assert!(
        replayed["problems"].as_array().map_or(true, |p| p.is_empty()),
        "replay reported problems: {replayed}"
    );
}

/// Fix C1: `MathematicalProgram::surface` must refuse a ball-mill toolpath whose immersion below
/// remaining uncut stock exceeds the ball end mill's physical reach/stickout.
#[test]
fn fix_c1_surface_ball_mill_rejects_deep_remaining_stock_immersion() {
    // 100 x 100 x 120 mm stock (-50..50, -50..50, -60..60).
    // Sloped target face drops from z=+50 at y=-40 down to z=-55 at y=+40 (115mm below stock top z=+60!).
    // Ball mill BM-6 has stickout_mm = 40.0, reach_mm = 30.0 -> must be rejected by Fix C1 gate!
    let plan = json!({
        "stock": { "length": 100.0, "width": 100.0, "height": 120.0, "axis": "x" },
        "finished_envelope": {
            "length": 100.0,
            "width": 100.0,
            "height": 120.0,
            "center_mm": { "x": 0.0, "y": 0.0, "z": 0.0 }
        },
        "operations": []
    });
    let part = json!({
        "bounding_box": {
            "x_min": -50.0, "x_max": 50.0,
            "y_min": -50.0, "y_max": 50.0,
            "z_min": -60.0, "z_max": 60.0
        },
        "faces": [
            {
                "id": "F_SLOPE",
                "type": "plane",
                "area": 2657.0,
                "center": { "x": 0.0, "y": 0.0, "z": -2.5 },
                "normal": { "x": 0.0, "y": 0.795, "z": 0.606 },
                "bbox": {
                    "x_min": -10.0, "x_max": 10.0, "x_center": 0.0,
                    "y_min": -40.0, "y_max": 40.0, "y_center": 0.0,
                    "z_min": -55.0, "z_max": 50.0, "z_center": -2.5
                }
            }
        ]
    });
    let bm6 = ball_6_row();
    let snapshot = json!({ "tools": [bm6.clone()] });
    let mut prog = MathematicalProgram::__init__(
        &plan,
        part,
        &snapshot,
        &[bm6],
        &default_machine(),
        &aluminum_cutting(),
    )
    .expect("init MathematicalProgram");

    // Provide synthetic mesh containing the sloped face F_SLOPE (two triangles from y=-40,z=50 to y=40,z=-55).
    prog.part_mesh = Some(std::rc::Rc::new(|| {
        let verts = vec![
            [-10.0, -40.0, 50.0],
            [10.0, -40.0, 50.0],
            [10.0, 40.0, -55.0],
            [-10.0, 40.0, -55.0],
        ];
        let tris = vec![[0usize, 1, 2], [0, 2, 3]];
        let mesh_faces = vec![json!({
            "first": 0,
            "start": 0,
            "end": 2,
            "count": 2,
            "triangles": [0, 1],
            "type": "plane",
            "area": 2657.0,
            "centre": [0.0, 0.0, -2.5],
            "center": [0.0, 0.0, -2.5],
            "normal": [0.0, 0.795, 0.606],
            "bbox": [-10.0, -40.0, -55.0, 10.0, 40.0, 50.0]
        })];
        Ok((verts, tris, mesh_faces))
    }));

    let op = json!({
        "id": "op70_surface_mill_1",
        "operation_type": "surface_mill",
        "params": {
            "face_selector": ">Z",
            "ball_radius_mm": 3.0,
            "tool_diameter_mm": 6.0,
            "faces": [
                { "id": "F_SLOPE", "depth_mm": 12.0 }
            ]
        }
    });

    let err = prog
        .surface(&op, None)
        .expect_err("ball mill must refuse 115mm remaining-stock immersion with 40mm reach");
    let msg = err.message();
    assert!(
        msg.contains("immersion below remaining uncut stock") && msg.contains("reach"),
        "unexpected error message: {msg}"
    );
}

/// Fix C2: A centered 57° L-bracket gusset (`X ∈ [52.5, 67.5]` in `0..120`, normal perpendicular
/// to `±X`) is accepted as 2.5D side-millable by `face_check` (two-sided open-wall reach check)
/// and `side_extruded_profile` emits a `level_rough` toolpath with explicit 5-vertex open boundary
/// and `open_sides: "auto"`.
#[test]
fn fix_c2_two_sided_sloped_gusset_millable_from_side_axis_and_emits_open_level_rough_boundary() {
    // L-bracket bounding box: X=0..120, Y=0..90, Z=0..140.
    // Back vertical plate: Y=0..15, Z=0..140, X=0..120.
    // Bottom horizontal plate: Y=0..90, Z=0..15, X=0..120.
    // Central triangular gusset rib: X=52.5..67.5, Y=15..90, Z=15..135 with 57° sloped hypotenuse
    // from (Y=15, Z=135) to (Y=90, Z=15), outward normal (0, 0.848, 0.530).
    let gusset_face = json!({
        "id": "F_GUSSET_SLOPE",
        "type": "plane",
        "area": 2122.0,
        "normal": { "x": 0.0, "y": 0.848, "z": 0.530 },
        "outward_normal": { "x": 0.0, "y": 0.848, "z": 0.530 },
        "center": { "x": 60.0, "y": 52.5, "z": 75.0 },
        "bbox": {
            "x_min": 52.5, "x_max": 67.5,
            "y_min": 15.0, "y_max": 90.0,
            "z_min": 15.0, "z_max": 135.0
        },
        "loops": [{
            "is_outer": true,
            "points_3d": [
                [52.5, 15.0, 135.0],
                [67.5, 15.0, 135.0],
                [67.5, 90.0, 15.0],
                [52.5, 90.0, 15.0]
            ]
        }]
    });
    let back_wall_face = json!({
        "id": "F_BACK_INNER",
        "type": "plane",
        "area": 12000.0,
        "normal": { "x": 0.0, "y": 1.0, "z": 0.0 },
        "outward_normal": { "x": 0.0, "y": 1.0, "z": 0.0 },
        "center": { "x": 60.0, "y": 15.0, "z": 77.5 },
        "bbox": {
            "x_min": 0.0, "x_max": 120.0,
            "y_min": 15.0, "y_max": 15.0,
            "z_min": 15.0, "z_max": 140.0
        }
    });
    let base_top_face = json!({
        "id": "F_BASE_TOP",
        "type": "plane",
        "area": 9000.0,
        "normal": { "x": 0.0, "y": 0.0, "z": 1.0 },
        "outward_normal": { "x": 0.0, "y": 0.0, "z": 1.0 },
        "center": { "x": 60.0, "y": 52.5, "z": 15.0 },
        "bbox": {
            "x_min": 0.0, "x_max": 120.0,
            "y_min": 15.0, "y_max": 90.0,
            "z_min": 15.0, "z_max": 15.0
        }
    });
    let part = json!({
        "bounding_box": {
            "x_min": 0.0, "x_max": 120.0,
            "y_min": 0.0, "y_max": 90.0,
            "z_min": 0.0, "z_max": 140.0
        },
        "faces": [gusset_face, back_wall_face, base_top_face],
        "holes": []
    });

    let plan = json!({
        "stock": { "length": 124.0, "width": 94.0, "height": 144.0, "axis": "x" },
        "finished_envelope": {
            "length": 120.0,
            "width": 90.0,
            "height": 140.0,
            "center_mm": { "x": 60.0, "y": 45.0, "z": 70.0 }
        },
        "operations": []
    });

    // 1. Verify `face_check` recognizes F_GUSSET_SLOPE as 2.5D side-millable from ±X with 65mm-reach EM-16.
    let em16 = endmill_16_row();
    let cutters = vec![em16.clone()];
    let check = face_check(&part, &plan, Some(cutters.as_slice()), None)
        .expect("face_check on L-bracket gusset");
    let unmade: Vec<&Value> = check["unmade"]
        .as_array()
        .map(|a| a.iter().filter(|r| r["face_id"] == json!("F_GUSSET_SLOPE")).collect())
        .unwrap_or_default();
    assert!(
        unmade.is_empty(),
        "centered 57° gusset (depth_to_mid=60mm <= 65mm reach, half_h=7.5mm <= 40mm flute) must be 2.5D millable from ±X; unmade={unmade:?}"
    );

    // 2. Verify `side_extruded_profile` on >X (two_sided=true) emits a `level_rough` toolpath
    //    with explicit open-sided waste boundary and `z_top_point`.
    let snapshot = json!({ "tools": [em16.clone()] });
    let mut prog = MathematicalProgram::__init__(
        &plan,
        part,
        &snapshot,
        &[em16],
        &default_machine(),
        &aluminum_cutting(),
    )
    .expect("init MathematicalProgram");

    let op = json!({
        "id": "op46_side_profile_pos_x",
        "operation_type": "level_rough",
        "params": {
            "face_selector": ">X",
            "approach": "side_profile",
            "two_sided": true,
            "faces": [{ "id": "F_GUSSET_SLOPE" }]
        }
    });
    let natives = prog
        .side_extruded_profile(&op, None)
        .expect("side_extruded_profile");
    assert_eq!(natives.len(), 1, "expected 1 native level_rough toolpath");
    assert_eq!(natives[0]["operation"], json!("level_rough"));
    let tp = &natives[0]["toolpath"];
    let meta = &tp["metadata"];
    assert_eq!(meta["open_sides"], json!("auto"), "expected open_sides=auto: {meta}");
    let boundary = meta["boundary"]
        .as_array()
        .expect("expected explicit 3D boundary polygon");
    assert!(
        boundary.len() >= 4,
        "expected >= 4 boundary vertices above 57° gusset, got {}",
        boundary.len()
    );
    assert!(
        meta["z_top_point"].as_array().map_or(false, |a| a.len() == 3),
        "expected 3D z_top_point in metadata: {meta}"
    );
}
