//! End-to-end ClearNC v0.28.0 verification tests for:
//! 1. Priority #1A: Native lowering of single-pass open/straight `edge_break` chamfers onto
//!    `edge_break { path: line from ... to ... }` (including multi-chain open chamfers,
//!    Stage 2 routing when Stage 1 clamps block the edge, and Stage 1 + Stage 2 splitting when
//!    an open chamfer edge crosses clamps in both stages — 0 `raw_toolpath`, 0 `CNC-M17`,
//!    0 `CNC-SIM02`, 0 gouges).
//! 2. Priority #1B: Multi-stage clamp-overlap routing, safe clamp-height rapid lifting, and
//!    stroke-level Stage 1 / Stage 2 splitting for remaining `SampledSurface` / `raw_toolpath`
//!    operations (such as multi-pass stepped open chamfers and multi-region roughing —
//!    0 `CNC-M17`, 0 `CNC-SIM02`).
//! 3. Priority #5A: Native `level_rough` lowering in 2-stage strap-clamp setups (open-sided,
//!    island-bearing, and uniform-footprint bridge-matched `level_rough` lowering to native
//!    ClearNC `pocket` / `level_rough` with multi-stage splitting — 0 `sampled_surface`,
//!    0 `CNC-M17`, 0 `CNC-SIM02`).

use d2cnc_clearnc::clearnc_milling::{
    render_milling_clearnc, translate_milling_program, ClearncMillingOp,
};
use d2cnc_clearnc::clearnc_pipeline::compile_clearnc_source;
use d2cnc_mfg_model::{ClearncContour2D, ClearncMfgBridge, ClearncVertex2D};
use serde_json::{json, Value};

fn rect_verts(hx: f64, hy: f64) -> Vec<ClearncVertex2D> {
    vec![
        ClearncVertex2D { x: -hx, y: -hy, bulge: None },
        ClearncVertex2D { x: hx, y: -hy, bulge: None },
        ClearncVertex2D { x: hx, y: hy, bulge: None },
        ClearncVertex2D { x: -hx, y: hy, bulge: None },
    ]
}

fn rect_verts_at(cx: f64, cy: f64, hx: f64, hy: f64) -> Vec<ClearncVertex2D> {
    vec![
        ClearncVertex2D { x: cx - hx, y: cy - hy, bulge: None },
        ClearncVertex2D { x: cx + hx, y: cy - hy, bulge: None },
        ClearncVertex2D { x: cx + hx, y: cy + hy, bulge: None },
        ClearncVertex2D { x: cx - hx, y: cy + hy, bulge: None },
    ]
}

fn assert_clean_compile_and_sim(
    src: &str,
    tool_offsets: &std::collections::BTreeMap<String, d2cnc_clearnc::clearnc_adapter::ClearncToolOffset>,
    label: &str,
) {
    let outcome = compile_clearnc_source(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    let diags = outcome
        .validation
        .get("diagnostics")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let bad: Vec<&Value> = diags
        .iter()
        .filter(|d| {
            let code = d.get("code").and_then(Value::as_str).unwrap_or("");
            let sev = d.get("severity").and_then(Value::as_str).unwrap_or("");
            let tier = d.get("risk_tier").and_then(Value::as_str).unwrap_or("");
            if code == "CNC-M20" && sev != "error" && tier == "advisory" {
                return false;
            }
            sev == "error"
                || matches!(
                    code,
                    "CNC-M15" | "CNC-M17" | "CNC-M18" | "CNC-M19" | "CNC-M23" | "CNC-U00"
                )
        })
        .collect();
    assert!(
        bad.is_empty(),
        "{label}: unexpected validation diagnostics: {bad:?}\nsrc=\n{src}"
    );
    assert!(
        outcome.ok,
        "{label}: compile failed:\nvalidation={}\nsimulation={:?}\ngv={:?}\nreplay={:?}\nsrc=\n{src}",
        outcome.validation, outcome.simulation, outcome.gcode_verification, outcome.replay
    );
    if let Some(sim) = outcome.simulation.as_ref() {
        let sim_ok = sim.get("ok").and_then(Value::as_bool).unwrap_or(false);
        assert!(sim_ok, "{label}: simulation failed: {sim}\nsrc=\n{src}");
        let sim_diags = sim
            .get("diagnostics")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let sim_errs: Vec<&Value> = sim_diags
            .iter()
            .filter(|d| {
                let code = d.get("code").and_then(Value::as_str).unwrap_or("");
                matches!(code, "CNC-SIM01" | "CNC-SIM02" | "CNC-SIM03" | "CNC-SIM04")
            })
            .collect();
        assert!(
            sim_errs.is_empty(),
            "{label}: simulation collisions/gouges detected: {sim_errs:?}\nsrc=\n{src}"
        );
    }
    if let Some(gv) = outcome.gcode_verification.as_ref() {
        assert!(
            gv.ok,
            "{label}: gcode verification failed: {gv:?}\nsrc=\n{src}"
        );
        assert_eq!(
            gv.error_count, 0,
            "{label}: expected 0 gcode verification errors ({gv:?})\nsrc=\n{src}"
        );
        assert_eq!(
            gv.sim_collisions_total, 0,
            "{label}: expected 0 sim collisions ({gv:?})\nsrc=\n{src}"
        );
    }
}

/// 280 x 332 x 60 mm plate in 2-stage strap clamps with protruding studs:
/// - Stage 1 clamps on ±Y (front left, rear right)
/// - Stage 2 clamps on ±X (left & right sides)
fn two_stage_plate_state_and_posted() -> (Value, Value) {
    let stock_x = 284.0;
    let stock_y = 336.0;
    let stock_z = 60.0;
    let state = json!({
        "material": "EN8",
        "controller": "mitsubishi_m80",
        "magazine": {
            "tools": [
                { "catalog_id": "FM-50", "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                { "catalog_id": "EM-16", "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                { "catalog_id": "CH-10", "tool_number": 12, "length_offset_number": 12, "diameter_offset_number": 12 }
            ]
        },
        "plan_cutters": [
            { "catalog_id": "FM-50", "category": "face_mill", "diameter_mm": 50.0, "flutes": 5, "flute_length_mm": 12.0, "reach_mm": 45.0, "shank_diameter_mm": 20.0, "holder_diameter_mm": 42.0, "center_cutting": false },
            { "catalog_id": "EM-16", "category": "end_mill", "diameter_mm": 16.0, "flutes": 3, "flute_length_mm": 40.0, "reach_mm": 65.0, "shank_diameter_mm": 16.0, "holder_diameter_mm": 38.0, "center_cutting": true },
            { "catalog_id": "CH-10", "category": "chamfer_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 35.0, "shank_diameter_mm": 10.0, "holder_diameter_mm": 32.0, "tip_angle_deg": 90.0, "center_cutting": true }
        ]
    });

    let placement = json!({
        "holding": "clamps",
        "center_mm": [142.0, 168.0],
        "rotation_deg": 0,
        "parallels_mm": 20.0,
        "strap_thickness_mm": 20.0,
        "stud_height_mm": 53.0,
        "stud_dia_mm": 28.0,
        "parallels": [
            { "name": "par_s1_front", "x_mm": -124.0, "y_mm": -148.0, "size_mm": [28.0, 28.0], "z_top_mm": -60.0, "height_mm": 20.0 },
            { "name": "par_s1_back",  "x_mm":  124.0, "y_mm":  148.0, "size_mm": [28.0, 28.0], "z_top_mm": -60.0, "height_mm": 20.0 },
            { "name": "par_s2_left",  "x_mm": -124.0, "y_mm":    0.0, "size_mm": [28.0, 32.0], "z_top_mm": -60.0, "height_mm": 20.0 },
            { "name": "par_s2_right", "x_mm":  124.0, "y_mm":    0.0, "size_mm": [28.0, 32.0], "z_top_mm": -60.0, "height_mm": 20.0 }
        ],
        "clampings": [
            [
                { "label": "s1_front", "edge": "-y", "pad_mm": [0.0, 32.0, -78.0, 18.0], "stud_mm": [16.0, -30.0] },
                { "label": "s1_back",  "edge": "+y", "pad_mm": [252.0, 284.0, 318.0, 414.0], "stud_mm": [268.0, 366.0] }
            ],
            [
                { "label": "s2_left",  "edge": "-x", "pad_mm": [-58.0, 18.0, 152.0, 184.0], "stud_mm": [-20.0, 168.0] },
                { "label": "s2_right", "edge": "+x", "pad_mm": [266.0, 342.0, 152.0, 184.0], "stud_mm": [304.0, 168.0] }
            ]
        ]
    });

    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis": [0, 0, 1],
            "stock_size_mm": [stock_x, stock_y, stock_z],
            "datum_lines": ["X: centre_on_walls", "Y: centre_on_walls", "Z: touch_face (raw)"],
            "placement": placement,
            "safety": { "retract_z_mm": 63.0, "clearance_z_mm": 5.0, "max_spindle_rpm": 12000 }
        }],
        "placements": [placement]
    });
    (state, posted)
}

fn face_tool() -> Value {
    json!({
        "catalog_id": "FM-50",
        "category": "face_mill",
        "diameter_mm": 50.0,
        "flutes": 5,
        "flute_length_mm": 12.0,
        "reach_mm": 45.0,
        "shank_diameter_mm": 20.0,
        "holder_diameter_mm": 42.0,
        "center_cutting": false
    })
}

fn em16_tool() -> Value {
    json!({
        "catalog_id": "EM-16",
        "category": "end_mill",
        "diameter_mm": 16.0,
        "flutes": 3,
        "flute_length_mm": 40.0,
        "reach_mm": 65.0,
        "shank_diameter_mm": 16.0,
        "holder_diameter_mm": 38.0,
        "center_cutting": true
    })
}

fn ch10_tool() -> Value {
    json!({
        "catalog_id": "CH-10",
        "category": "chamfer_mill",
        "diameter_mm": 10.0,
        "flutes": 4,
        "flute_length_mm": 10.0,
        "reach_mm": 35.0,
        "shank_diameter_mm": 10.0,
        "holder_diameter_mm": 32.0,
        "tip_angle_deg": 90.0,
        "center_cutting": true
    })
}

fn base_face_and_profile_ops() -> Vec<Value> {
    let mut face_moves = vec![json!({ "type": "rapid", "position": [-170.0, -150.0, 5.0] })];
    let ys = [-150.0, -110.0, -70.0, -30.0, 10.0, 50.0, 90.0, 130.0, 150.0];
    for (idx, y) in ys.iter().enumerate() {
        let (x0, x1) = if idx % 2 == 0 {
            (-170.0, 170.0)
        } else {
            (170.0, -170.0)
        };
        if idx == 0 {
            face_moves.push(json!({ "type": "linear", "position": [x0, y, -2.0], "feed_mm_min": 400.0 }));
        } else {
            face_moves.push(json!({ "type": "linear", "position": [x0, y, -2.0], "feed_mm_min": 800.0 }));
        }
        face_moves.push(json!({ "type": "linear", "position": [x1, y, -2.0], "feed_mm_min": 800.0 }));
    }
    vec![
        json!({
            "operation_type": "face_mill",
            "setup_rank": 1,
            "toolpaths": [{
                "operation_type": "face_mill",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": face_tool(),
                "spindle_rpm": 1600,
                "feed_mm_min": 800.0,
                "moves": face_moves
            }]
        }),
        json!({
            "operation_type": "profile_contour",
            "setup_rank": 2,
            "toolpaths": [{
                "operation_type": "profile_contour",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": em16_tool(),
                "spindle_rpm": 2200,
                "feed_mm_min": 640.0,
                "moves": [
                    { "type": "rapid", "position": [-148.0, -174.0, 5.0] },
                    { "type": "linear", "position": [-148.0, -174.0, -30.0], "feed_mm_min": 300.0 },
                    { "type": "linear", "position": [148.0, -174.0, -30.0], "feed_mm_min": 640.0 },
                    { "type": "linear", "position": [148.0, 174.0, -30.0], "feed_mm_min": 640.0 },
                    { "type": "linear", "position": [-148.0, 174.0, -30.0], "feed_mm_min": 640.0 },
                    { "type": "linear", "position": [-148.0, -174.0, -30.0], "feed_mm_min": 640.0 }
                ]
            }]
        }),
    ]
}

fn outer_bridge() -> ClearncMfgBridge {
    ClearncMfgBridge {
        contours: vec![ClearncContour2D {
            feature_id: 1,
            kind: "outer_profile".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 58.0,
            floor_z_mm: -58.0,
            outer: rect_verts(140.0, 166.0),
            islands: vec![],
            min_corner_radius_mm: None,
        }],
        ..Default::default()
    }
}

/// Priority #1A: Single-pass open/straight `edge_break` chamfers lower natively to ClearNC
/// `edge_break { path: line from ... to ... }`:
/// - Op A: Rear edge (`y = +166.5`) blocked by Stage 1 rear clamp, clear in Stage 2 -> routed to Stage 2.
/// - Op B: Right edge (`x = +140.5`, `y = -166..+166`) blocked by Stage 1 rear clamp AND Stage 2 right clamp
///   -> automatically split into Stage 1 + Stage 2 native `edge_break` passes with zero collisions!
/// - Op C: Multi-chain open straight chamfer (2 disjoint straight segments on front edge) -> 2 native `edge_break` ops.
#[test]
fn open_straight_edge_break_lowers_natively_and_splits_across_two_stages_cleanly() {
    let (state, posted) = two_stage_plate_state_and_posted();
    let mut ops = base_face_and_profile_ops();

    // Op A: Rear edge chamfer (`y = 166.5`, `x = 135 -> -75`) blocked by Stage 1 back clamp, clear in Stage 2.
    ops.push(json!({
        "operation_type": "edge_break",
        "setup_rank": 3,
        "toolpaths": [{
            "operation_type": "edge_break",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": ch10_tool(),
            "spindle_rpm": 3500,
            "feed_mm_min": 840.0,
            "metadata": {
                "edge_break": {
                    "kind": "chamfer",
                    "side": "outside",
                    "size_mm": 3.0,
                    "closed": false,
                    "pass_count": 1,
                    "depth_mm": 3.5,
                    "tip_offset_mm": 0.5,
                    "z_face_point": [0.0, 0.0, -2.0],
                    "floor_z_point": [0.0, 0.0, -60.0]
                }
            },
            "moves": [
                { "type": "rapid", "position": [135.0, 172.5, 5.0] },
                { "type": "linear", "position": [135.0, 172.5, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [135.0, 166.5, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-75.0, 166.5, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-75.0, 172.5, -5.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [-75.0, 172.5, 5.0] }
            ]
        }]
    }));

    // Op B: Full right edge (`x = 140.5`, `y = -166..166`) crossing BOTH Stage 1 rear clamp AND Stage 2 right clamp!
    ops.push(json!({
        "operation_type": "edge_break",
        "setup_rank": 4,
        "toolpaths": [{
            "operation_type": "edge_break",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": ch10_tool(),
            "spindle_rpm": 3500,
            "feed_mm_min": 840.0,
            "metadata": {
                "edge_break": {
                    "kind": "chamfer",
                    "side": "outside",
                    "size_mm": 3.0,
                    "closed": false,
                    "pass_count": 1,
                    "depth_mm": 3.5,
                    "tip_offset_mm": 0.5,
                    "z_face_point": [0.0, 0.0, -2.0],
                    "floor_z_point": [0.0, 0.0, -60.0]
                }
            },
            "moves": [
                { "type": "rapid", "position": [140.5, -172.0, 5.0] },
                { "type": "linear", "position": [140.5, -172.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.5, -166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.5, 166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [146.5, 166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [146.5, 166.0, 5.0] }
            ]
        }]
    }));

    // Op C: Multi-chain front edge (2 disjoint straight segments on `y = -166.5`).
    ops.push(json!({
        "operation_type": "edge_break",
        "setup_rank": 5,
        "toolpaths": [{
            "operation_type": "edge_break",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": ch10_tool(),
            "spindle_rpm": 3500,
            "feed_mm_min": 840.0,
            "metadata": {
                "edge_break": {
                    "kind": "chamfer",
                    "side": "outside",
                    "size_mm": 2.0,
                    "closed": false,
                    "pass_count": 1,
                    "depth_mm": 2.5,
                    "tip_offset_mm": 0.5,
                    "z_face_point": [0.0, 0.0, -2.0]
                }
            },
            "moves": [
                { "type": "rapid", "position": [-60.0, -172.5, 5.0] },
                { "type": "linear", "position": [-60.0, -172.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-60.0, -166.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-10.0, -166.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-10.0, -172.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [-10.0, -172.5, 5.0] },
                { "type": "rapid", "position": [20.0, -172.5, 5.0] },
                { "type": "linear", "position": [20.0, -172.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [20.0, -166.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [110.0, -166.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [110.0, -172.5, -4.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [110.0, -172.5, 5.0] }
            ]
        }]
    }));

    let program = json!({
        "stock": { "x_min": -142.0, "x_max": 142.0, "y_min": -168.0, "y_max": 168.0, "z_min": -60.0, "z_max": 0.0 },
        "operations": ops
    });
    let bridge = outer_bridge();
    let plan = translate_milling_program(&program, "OPEN_EB_2STAGE", &state, &posted, Some(&bridge))
        .expect("translate open straight edge_break plan");

    let eb_ops: Vec<&ClearncMillingOp> = plan.setups[0]
        .operations
        .iter()
        .filter(|op| matches!(op, ClearncMillingOp::EdgeBreak { path_line: Some(_), .. }))
        .collect();
    assert_eq!(
        eb_ops.len(),
        4,
        "expected 4 open straight EdgeBreak ops (1 rear + 1 right + 2 front chains), got {:?}",
        plan.setups[0].operations
    );

    let src = render_milling_clearnc(&plan);
    assert!(!src.contains("raw_toolpath"), "open straight edge_breaks must NOT fall back to raw_toolpath:\n{src}");
    assert!(!src.contains("sampled_surface"), "unexpected sampled_surface:\n{src}");
    assert!(src.contains("edge_break {"), "expected native edge_break:\n{src}");
    assert!(src.contains("path: line from"), "expected inline line path:\n{src}");
    assert!(src.contains("stages: [\"Stage 2\"]"), "Stage-1-blocked open edge_break must route to Stage 2:\n{src}");

    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "open_straight_edge_break_2stage");
}

/// Priority #1B: Remaining `SampledSurface` / `raw_toolpath` operations in 2-stage strap clamps:
/// - Op 1: Single-stage-2-clear `raw_toolpath` (multi-pass stepped chamfer under Stage 1 front clamp)
///   routes cleanly into `stages: ["Stage 2"]`.
/// - Op 2: Full-edge multi-pass stepped chamfer (`pass_count: 2`, right edge crossing Stage 1 & Stage 2 clamps)
///   splits cleanly into Stage 1 + Stage 2 sub-steps with zero `CNC-M17` & zero `CNC-SIM02`.
/// - Op 3: Multi-region `sampled_surface` with a low-Z (`z = 8mm`) rapid traverse across Stage 1 strap clamps
///   (`z_top = 20mm`, `stud_z_top = 53mm`) lifts the rapid to `retract_z = 63mm` -> zero `CNC-M17` & zero `CNC-SIM02`.
#[test]
fn sampled_surface_and_raw_toolpath_route_lift_rapids_and_split_across_two_stages() {
    let (state, posted) = two_stage_plate_state_and_posted();
    let mut ops = base_face_and_profile_ops();

    // Op 1: Multi-pass stepped chamfer along front edge (`y = -166.0`, `x = -135..135`):
    // blocked by Stage 1 front-left clamp, 100% clear in Stage 2!
    ops.push(json!({
        "operation_type": "edge_break",
        "setup_rank": 3,
        "toolpaths": [{
            "operation_type": "edge_break",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": ch10_tool(),
            "spindle_rpm": 3500,
            "feed_mm_min": 840.0,
            "metadata": {
                "edge_break": {
                    "kind": "chamfer",
                    "side": "outside",
                    "size_mm": 6.5,
                    "closed": false,
                    "pass_count": 2
                }
            },
            "moves": [
                { "type": "rapid", "position": [-135.0, -172.0, 5.0] },
                { "type": "linear", "position": [-135.0, -172.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-135.0, -166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [135.0, -166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [135.0, -172.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [135.0, -172.0, 5.0] },
                { "type": "rapid", "position": [-135.0, -172.0, 5.0] },
                { "type": "linear", "position": [-135.0, -172.0, -9.0], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-135.0, -166.5, -9.0], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [135.0, -166.5, -9.0], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [135.0, -172.0, -9.0], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [135.0, -172.0, 5.0] }
            ]
        }]
    }));

    // Op 2: Multi-pass stepped chamfer along full right edge (`x = 140.0`, `y = -166..166`):
    // crosses Stage 1 back clamp (`y >= 150`) AND Stage 2 right clamp (`y in [-16, 16]`) -> MUST split!
    ops.push(json!({
        "operation_type": "edge_break",
        "setup_rank": 4,
        "toolpaths": [{
            "operation_type": "edge_break",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": ch10_tool(),
            "spindle_rpm": 3500,
            "feed_mm_min": 840.0,
            "metadata": {
                "edge_break": {
                    "kind": "chamfer",
                    "side": "outside",
                    "size_mm": 7.0,
                    "closed": false,
                    "pass_count": 2
                }
            },
            "moves": [
                { "type": "rapid", "position": [140.0, -172.0, 5.0] },
                { "type": "linear", "position": [140.0, -172.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.0, -166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.0, 166.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.0, 172.0, -5.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [140.0, 172.0, 5.0] },
                { "type": "rapid", "position": [140.5, -172.0, 5.0] },
                { "type": "linear", "position": [140.5, -172.0, -9.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.5, -166.0, -9.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.5, 166.0, -9.5], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [140.5, 172.0, -9.5], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [140.5, 172.0, 5.0] }
            ]
        }]
    }));

    // Op 3: Verbatim `sampled_surface` with two clear pockets connected by a low-Z (`z = 8mm`)
    // rapid traverse that would collide with clamps (`z_top = 20mm`, `stud_z_top = 53mm`) if not lifted!
    ops.push(json!({
        "operation_type": "surface_finish",
        "setup_rank": 5,
        "toolpaths": [{
            "operation_type": "surface_finish",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": em16_tool(),
            "spindle_rpm": 2400,
            "feed_mm_min": 640.0,
            "moves": [
                { "type": "rapid", "position": [-60.0, -60.0, 8.0] },
                { "type": "linear", "position": [-60.0, -60.0, -10.0], "feed_mm_min": 400.0 },
                { "type": "linear", "position": [-20.0, -60.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "rapid", "position": [-20.0, -60.0, 8.0] },
                { "type": "rapid", "position": [60.0, 60.0, 8.0] },
                { "type": "linear", "position": [60.0, 60.0, -10.0], "feed_mm_min": 400.0 },
                { "type": "linear", "position": [20.0, 60.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "rapid", "position": [20.0, 60.0, 8.0] }
            ]
        }]
    }));

    let program = json!({
        "stock": { "x_min": -142.0, "x_max": 142.0, "y_min": -168.0, "y_max": 168.0, "z_min": -60.0, "z_max": 0.0 },
        "operations": ops
    });
    let bridge = outer_bridge();
    let plan = translate_milling_program(&program, "RAW_STAGE_ROUTING", &state, &posted, Some(&bridge))
        .expect("translate raw routing/splitting plan");

    let src = render_milling_clearnc(&plan);
    assert!(
        src.contains("stages: [\"Stage 2\"]"),
        "Stage-1-blocked raw_toolpath must route into Stage 2:\n{src}"
    );
    assert!(
        src.contains("(Stage 1)") && src.contains("(Stage 2)"),
        "Dual-stage-blocked stepped chamfer must split into Stage 1 and Stage 2 steps:\n{src}"
    );
    assert!(
        src.contains("rapid(x: 60mm, y: 60mm, z: 63mm)"),
        "Low-Z XY rapid traverse must be lifted to retract_z = 63mm over clamps:\n{src}"
    );

    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "sampled_surface_raw_routing_and_split");
}

/// Priority #5A: Native `level_rough` lowering in 2-stage strap clamps:
/// - Case 1: Open-sided `level_rough` with `metadata.boundary` & `open_sides: "auto"` overlapping
///   Stage 1 clamp -> promotes to native `pocket` so ClearNC natively splits it across Stage 1 & Stage 2!
/// - Case 2: Uniform-footprint `level_rough` WITHOUT `metadata.boundary` matching a verified
///   `mfg_bridge` pocket contour -> lowers natively to `pocket` (0 `sampled_surface`, 0 `CNC-M17`).
#[test]
fn level_rough_lowers_natively_and_splits_in_two_stage_strap_clamps() {
    let (state, posted) = two_stage_plate_state_and_posted();
    let mut ops = base_face_and_profile_ops();

    // Case 1: Open-sided stepped corner relief on `(-X, +Y)` (`x in [-140, -40]`, `y in [60, 166]`)
    // with `metadata.boundary` + `open_sides: "auto"` (clear of Stage 1 back-right clamp and Stage 2 left clamp at y=0!).
    ops.push(json!({
        "operation_type": "level_rough",
        "setup_rank": 3,
        "toolpaths": [{
            "operation_type": "level_rough",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": em16_tool(),
            "spindle_rpm": 2200,
            "feed_mm_min": 640.0,
            "metadata": {
                "boundary": [
                    [-140.0, 60.0, -18.0],
                    [-40.0, 60.0, -18.0],
                    [-40.0, 166.0, -18.0],
                    [-140.0, 166.0, -18.0]
                ],
                "z_top_point": [0.0, 0.0, -2.0],
                "step_over_mm": 7.0,
                "open_sides": "auto"
            },
            "moves": [
                { "type": "rapid", "position": [-148.0, 70.0, 5.0] },
                { "type": "linear", "position": [-148.0, 70.0, -10.0], "feed_mm_min": 320.0 },
                { "type": "linear", "position": [-48.0, 70.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-48.0, 174.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-148.0, 174.0, -18.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-48.0, 70.0, -18.0], "feed_mm_min": 640.0 }
            ]
        }]
    }));

    // Case 2: Uniform-footprint `level_rough` WITHOUT `metadata.boundary`, matching a verified
    // `mfg_bridge` pocket contour at `(0, -40)`, size `60 x 50`, depth `16mm` (`z = -2..-18`).
    ops.push(json!({
        "operation_type": "level_rough",
        "setup_rank": 4,
        "toolpaths": [{
            "operation_type": "level_rough",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": em16_tool(),
            "spindle_rpm": 2200,
            "feed_mm_min": 640.0,
            "moves": [
                { "type": "rapid", "position": [-20.0, -55.0, 5.0] },
                { "type": "linear", "position": [-20.0, -55.0, -10.0], "feed_mm_min": 320.0 },
                { "type": "linear", "position": [20.0, -55.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [20.0, -25.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-20.0, -25.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-20.0, -55.0, -18.0], "feed_mm_min": 320.0 },
                { "type": "linear", "position": [20.0, -55.0, -18.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [20.0, -25.0, -18.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-20.0, -25.0, -18.0], "feed_mm_min": 640.0 }
            ]
        }]
    }));

    let mut bridge = outer_bridge();
    bridge.contours.push(ClearncContour2D {
        feature_id: 2,
        kind: "pocket".to_string(),
        approach_dir: [0.0, 0.0, 1.0],
        origin_mm: [0.0, -40.0, -18.0],
        x_axis: [1.0, 0.0, 0.0],
        y_axis: [0.0, 1.0, 0.0],
        depth_mm: 16.0,
        floor_z_mm: -18.0,
        outer: rect_verts_at(0.0, 0.0, 30.0, 25.0),
        islands: vec![],
        min_corner_radius_mm: Some(9.0),
    });

    let program = json!({
        "stock": { "x_min": -142.0, "x_max": 142.0, "y_min": -168.0, "y_max": 168.0, "z_min": -60.0, "z_max": 0.0 },
        "operations": ops
    });
    let plan = translate_milling_program(&program, "LEVEL_ROUGH_2STAGE", &state, &posted, Some(&bridge))
        .expect("translate level_rough 2-stage plan");

    let pocket_count = plan.setups[0]
        .operations
        .iter()
        .filter(|op| matches!(op, ClearncMillingOp::PolygonPocket { .. }))
        .count();
    assert_eq!(
        pocket_count, 2,
        "both level_rough ops must lower natively to PolygonPocket in 2-stage strap clamps, got {:?}",
        plan.setups[0].operations
    );

    let src = render_milling_clearnc(&plan);
    assert!(
        !src.contains("sampled_surface"),
        "level_rough must NOT fall back to sampled_surface:\n{src}"
    );
    assert!(
        src.contains("open_sides: [\"-x\", \"+y\"]"),
        "open-sided level_rough must resolve exact open_sides:\n{src}"
    );

    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "level_rough_2stage_native");
}

/// Verify that `clearnc_compact` never reverses or rotates open straight `edge_break` line paths,
/// and that closed `level_rough` with `leave_stock` overlapping Stage 1 clamps promotes cleanly
/// to multi-stage-splittable native `pocket` (`leave_wall` + `leave_floor`) with 0 `CNC-M17` & 0 collisions.
#[test]
fn open_edge_break_preserves_direction_and_clamped_leave_stock_level_rough_splits_cleanly() {
    let (state, posted) = two_stage_plate_state_and_posted();
    let mut ops = base_face_and_profile_ops();

    // Closed `level_rough` with `leave_stock_mm: 0.5` spanning across `y = -150..+150`
    // (overlaps Stage 1 clamps at y = ±150 AND Stage 2 clamps at x = ±124 -> must promote to `pocket`
    // so ClearNC splits it natively across Stage 1 & Stage 2!).
    ops.push(json!({
        "operation_type": "level_rough",
        "setup_rank": 3,
        "params": {
            "leave_stock_mm": 0.5
        },
        "toolpaths": [{
            "operation_type": "level_rough",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": em16_tool(),
            "spindle_rpm": 2200,
            "feed_mm_min": 640.0,
            "metadata": {
                "boundary": [
                    [-118.0, -145.0, -14.0],
                    [118.0, -145.0, -14.0],
                    [118.0, 145.0, -14.0],
                    [-118.0, 145.0, -14.0]
                ],
                "z_top_point": [0.0, 0.0, -2.0],
                "step_over_mm": 7.0
            },
            "moves": [
                { "type": "rapid", "position": [-85.0, -120.0, 5.0] },
                { "type": "linear", "position": [-85.0, -120.0, -8.0], "feed_mm_min": 320.0 },
                { "type": "linear", "position": [85.0, -120.0, -8.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [85.0, 120.0, -8.0], "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-85.0, 120.0, -14.0], "feed_mm_min": 640.0 }
            ]
        }]
    }));

    // Directed open straight `edge_break` along front edge: `(100, -166.5) -> (-50, -166.5)`
    // (must preserve exact `from (100mm, -166.5mm) to (-50mm, -166.5mm)` without reversal!).
    ops.push(json!({
        "operation_type": "edge_break",
        "setup_rank": 4,
        "toolpaths": [{
            "operation_type": "edge_break",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": ch10_tool(),
            "spindle_rpm": 3500,
            "feed_mm_min": 840.0,
            "metadata": {
                "edge_break": {
                    "kind": "chamfer",
                    "side": "outside",
                    "size_mm": 4.8,
                    "closed": false,
                    "pass_count": 1,
                    "depth_mm": 5.0,
                    "tip_offset_mm": 0.2,
                    "z_face_point": [0.0, 0.0, -2.0]
                }
            },
            "moves": [
                { "type": "rapid", "position": [100.0, -172.5, 5.0] },
                { "type": "linear", "position": [100.0, -172.5, -7.0], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [100.0, -166.5, -7.0], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-50.0, -166.5, -7.0], "feed_mm_min": 840.0 },
                { "type": "linear", "position": [-50.0, -172.5, -7.0], "feed_mm_min": 840.0 },
                { "type": "rapid", "position": [-50.0, -172.5, 5.0] }
            ]
        }]
    }));

    let program = json!({
        "stock": { "x_min": -142.0, "x_max": 142.0, "y_min": -168.0, "y_max": 168.0, "z_min": -60.0, "z_max": 0.0 },
        "operations": ops
    });
    let bridge = outer_bridge();
    let plan = translate_milling_program(&program, "EB_DIR_AND_LR_LEAVE", &state, &posted, Some(&bridge))
        .expect("translate open edge_break + leave_stock level_rough");

    let src = render_milling_clearnc(&plan);
    assert!(
        src.contains("path: line from (100mm, -166.5mm) to (-50mm, -166.5mm)"),
        "open edge_break direction must never be reversed or rotated:\n{src}"
    );
    assert!(
        src.contains("pocket {") && src.contains("leave_wall: 0.5mm") && src.contains("leave_floor: 0.5mm"),
        "clamped leave_stock level_rough must promote to multi-stage-splittable pocket with wall/floor allowance:\n{src}"
    );
    assert!(!src.contains("raw_toolpath") && !src.contains("sampled_surface"), "zero raw fallbacks:\n{src}");

    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "open_eb_dir_and_clamped_lr_leave");
}

/// Regression test for `split_sampled_moves_across_stages`:
/// 1. 3D sloped linear stroke straddling both Stage 1 and Stage 2 clamps MUST preserve exact
///    linearly interpolated `(za, zb)` along the 3D segment (never flattening Z to `next_z`).
/// 2. When a stroke cuts above `Z=0` (e.g. `z = +4mm -> -12mm`), `wrap_stroke` MUST compute
///    approach Z from `max_cut_z` so rapids never drop below `max_cut_z`.
#[test]
fn sampled_surface_3d_sloped_split_preserves_z_and_safe_approach() {
    let (state, posted) = two_stage_plate_state_and_posted();
    let mut ops = base_face_and_profile_ops();

    // 3D sloped `surface_finish` along right edge (`x = 140.0`, `y = -160.0 -> +160.0`)
    // sloping linearly from `z = +4.0` down to `z = -12.0`: `z(y) = -4.0 - 0.05 * y`.
    // Straddles Stage 1 back clamp (`y >= 150`) AND Stage 2 right clamp (`y in [-16, 16]`).
    // Initial rapid is deliberately low (`z = 2.0 < max_cut_z = 4.0`) to prove `wrap_stroke`
    // clamps approach Z to `>= max_cut_z + clearance_z` (>= 6.0mm).
    ops.push(json!({
        "operation_type": "surface_finish",
        "setup_rank": 3,
        "toolpaths": [{
            "operation_type": "surface_finish",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": em16_tool(),
            "spindle_rpm": 2400,
            "feed_mm_min": 640.0,
            "moves": [
                { "type": "rapid", "position": [140.0, -160.0, 2.0] },
                { "type": "linear", "position": [140.0, -160.0, 4.0], "feed_mm_min": 400.0 },
                { "type": "linear", "position": [140.0, 160.0, -12.0], "feed_mm_min": 640.0 },
                { "type": "rapid", "position": [140.0, 160.0, 5.0] }
            ]
        }]
    }));

    let program = json!({
        "stock": { "x_min": -142.0, "x_max": 142.0, "y_min": -168.0, "y_max": 168.0, "z_min": -60.0, "z_max": 0.0 },
        "operations": ops
    });
    let bridge = outer_bridge();
    let plan = translate_milling_program(&program, "SLOPED_3D_SPLIT", &state, &posted, Some(&bridge))
        .expect("translate 3D sloped sampled_surface split");

    let src = render_milling_clearnc(&plan);
    assert!(
        src.contains("(Stage 1)") && src.contains("(Stage 2)"),
        "Dual-stage-blocked 3D sloped sampled_surface must split into Stage 1 and Stage 2:\n{src}"
    );

    // Inspect the emitted `sampled_surface` moves directly from the rendered ClearNC AST:
    // Every `linear(x: 140mm, y: <y>mm, z: <z>mm, ...)` must lie on `z(y) = -4.0 - 0.05 * y`,
    // and every rapid at `y = -160mm` (where `max_cut_z = 4.0`) must be `>= 6.0mm`!
    let mut checked_linear = 0usize;
    let mut checked_positive_z_rapid = 0usize;
    let mut saw_positive_z_cut = false;
    let mut saw_negative_z_cut = false;
    for line in src.lines().map(str::trim) {
        let is_linear = line.starts_with("line(");
        let is_rapid = line.starts_with("rapid(");
        if !is_linear && !is_rapid {
            continue;
        }
        let parse_coord = |key: &str| -> Option<f64> {
            let start = line.find(key)? + key.len();
            let rest = &line[start..];
            let end = rest.find("mm")?;
            rest[..end].trim().parse::<f64>().ok()
        };
        let (Some(x), Some(y), Some(z)) = (parse_coord("x: "), parse_coord("y: "), parse_coord("z: "))
        else {
            continue;
        };
        if (x - 140.0).abs() > 0.1 {
            continue;
        }
        if is_linear {
            let expected_z = -4.0 - 0.05 * y;
            assert!(
                (z - expected_z).abs() <= 0.02,
                "3D sloped segment Z was flattened/corrupted at y={y}: got z={z}, expected {expected_z}\nline: {line}\n{src}"
            );
            checked_linear += 1;
            if z > 1.0 {
                saw_positive_z_cut = true;
            }
            if z < -6.0 {
                saw_negative_z_cut = true;
            }
        } else if is_rapid && (y + 160.0).abs() <= 0.1 {
            assert!(
                z >= 6.0 - 1e-3,
                "Rapid above positive-Z cut (z=+4mm) dropped below max_cut_z + clearance_z: got z={z}\nline: {line}\n{src}"
            );
            checked_positive_z_rapid += 1;
        }
    }
    assert!(
        checked_linear >= 4 && saw_positive_z_cut && saw_negative_z_cut,
        "Expected split 3D linear slope points across both positive and negative Z (checked={checked_linear}):\n{src}"
    );
    assert!(
        checked_positive_z_rapid >= 1,
        "Expected at least one safe rapid approach above y=-160mm:\n{src}"
    );

    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "sampled_surface_3d_sloped_split");
}

/// Regression test for Stage-1 `face_mill` unfaced top-stock shadows in 2-stage strap clamps:
/// When an earlier Ø50mm `face_mill` (`from_z: 0mm, to_z: -2mm`) leaves unfaced top-stock shadows
/// around Stage 1 strap clamps (especially between closely-spaced clamps and at clamp-adjacent corners),
/// smaller Ø10mm `edge_break { path: line }` / `raw_toolpath` and Ø16mm `sampled_surface` ops MUST
/// NOT pin segments inside that unfaced shadow into `Stage 1` (which causes `CNC-M17` on `raw_toolpath`
/// / `sampled_surface` and `CNC-SIM01` rapid-into-unfaced-stock on `edge_break { path: line }`).
#[test]
fn two_stage_face_mill_unfaced_shadow_defers_edge_break_and_raw_ops_to_stage2() {
    let stock_x = 206.0;
    let stock_y = 500.0;
    let stock_z = 120.0;
    let cx = stock_x * 0.5;
    let cy = stock_y * 0.5;
    let state = json!({
        "material": "EN8",
        "controller": "mitsubishi_m80",
        "magazine": {
            "tools": [
                { "catalog_id": "FM-50", "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                { "catalog_id": "EM-16", "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                { "catalog_id": "CH-10", "tool_number": 12, "length_offset_number": 12, "diameter_offset_number": 12 }
            ]
        },
        "plan_cutters": [
            { "catalog_id": "FM-50", "category": "face_mill", "diameter_mm": 50.0, "flutes": 5, "flute_length_mm": 12.0, "reach_mm": 45.0, "shank_diameter_mm": 20.0, "holder_diameter_mm": 42.0, "center_cutting": false },
            { "catalog_id": "EM-16", "category": "end_mill", "diameter_mm": 16.0, "flutes": 3, "flute_length_mm": 40.0, "reach_mm": 65.0, "shank_diameter_mm": 16.0, "holder_diameter_mm": 38.0, "center_cutting": true },
            { "catalog_id": "CH-10", "category": "chamfer_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 35.0, "shank_diameter_mm": 10.0, "holder_diameter_mm": 32.0, "tip_angle_deg": 90.0, "center_cutting": true }
        ]
    });

    // Exact 4+4 side-clamp layout where Stage 1 clamps at left (-199.4, -99.4) and right (+100.6, +200.6)
    // leave unfaced Ø50mm face-mill shadows between and adjacent to each clamp pair.
    let placement = json!({
        "holding": "clamps",
        "center_mm": [cx, cy],
        "rotation_deg": 0,
        "parallels_mm": 20.0,
        "strap_thickness_mm": 20.0,
        "stud_height_mm": 53.0,
        "stud_dia_mm": 30.0,
        "parallels": [
            { "name": "par_l1", "x_mm": -83.8, "y_mm": -199.4, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_l2", "x_mm": -83.8, "y_mm":  -99.4, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_l3", "x_mm": -83.8, "y_mm":  100.6, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_l4", "x_mm": -83.8, "y_mm":  200.6, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_r1", "x_mm":  83.8, "y_mm": -199.4, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_r2", "x_mm":  83.8, "y_mm":  -99.4, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_r3", "x_mm":  83.8, "y_mm":  100.6, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 },
            { "name": "par_r4", "x_mm":  83.8, "y_mm":  200.6, "size_mm": [28.0, 32.0], "z_top_mm": -120.0, "height_mm": 20.0 }
        ],
        "clampings": [
            [
                { "label": "clamp_s1_left_1",  "edge": "-x", "pad_mm": [cx - 161.8, cx - 85.8, cy - 215.4, cy - 183.4], "stud_mm": [cx - 161.8, cy - 199.4] },
                { "label": "clamp_s1_left_2",  "edge": "-x", "pad_mm": [cx - 161.8, cx - 85.8, cy - 115.4, cy - 83.4],  "stud_mm": [cx - 161.8, cy - 99.4] },
                { "label": "clamp_s1_right_3", "edge": "+x", "pad_mm": [cx + 85.8,  cx + 161.8, cy + 84.6, cy + 116.6], "stud_mm": [cx + 161.8, cy + 100.6] },
                { "label": "clamp_s1_right_4", "edge": "+x", "pad_mm": [cx + 85.8,  cx + 161.8, cy + 184.6, cy + 216.6], "stud_mm": [cx + 161.8, cy + 200.6] }
            ],
            [
                { "label": "clamp_s2_left_1",  "edge": "-x", "pad_mm": [cx - 161.8, cx - 85.8, cy + 84.6, cy + 116.6],  "stud_mm": [cx - 161.8, cy + 100.6] },
                { "label": "clamp_s2_left_2",  "edge": "-x", "pad_mm": [cx - 161.8, cx - 85.8, cy + 184.6, cy + 216.6], "stud_mm": [cx - 161.8, cy + 200.6] },
                { "label": "clamp_s2_right_3", "edge": "+x", "pad_mm": [cx + 85.8,  cx + 161.8, cy - 215.4, cy - 183.4], "stud_mm": [cx + 161.8, cy - 199.4] },
                { "label": "clamp_s2_right_4", "edge": "+x", "pad_mm": [cx + 85.8,  cx + 161.8, cy - 115.4, cy - 83.4],  "stud_mm": [cx + 161.8, cy - 99.4] }
            ]
        ]
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis": [0, 0, 1],
            "stock_size_mm": [stock_x, stock_y, stock_z],
            "datum_lines": ["X: centre_on_walls", "Y: centre_on_walls", "Z: touch_face (raw)"],
            "placement": placement,
            "safety": { "retract_z_mm": 63.0, "clearance_z_mm": 5.0, "max_spindle_rpm": 10000 }
        }],
        "placements": [placement]
    });

    let bridge = ClearncMfgBridge {
        contours: vec![ClearncContour2D {
            feature_id: 1,
            kind: "outer_profile".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 118.0,
            floor_z_mm: -118.0,
            outer: rect_verts(101.0, 248.0),
            islands: vec![],
            min_corner_radius_mm: None,
        }],
        ..Default::default()
    };

    let ops = vec![
        // S1: Ø50mm Face Mill (leaves unfaced shadows around s1_left_1/2 and s1_right_3/4 in Stage 1)
        json!({
            "operation_type": "face_mill",
            "setup_rank": 1,
            "toolpaths": [{
                "operation_type": "face_mill",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": face_tool(),
                "spindle_rpm": 1200,
                "feed_mm_min": 500.0,
                "moves": [
                    { "type": "rapid", "position": [-130.0, -250.0, 5.0] },
                    { "type": "linear", "position": [-130.0, -250.0, -2.0], "feed_mm_min": 500.0 },
                    { "type": "linear", "position": [130.0, -250.0, -2.0], "feed_mm_min": 500.0 },
                    { "type": "linear", "position": [130.0, 250.0, -2.0], "feed_mm_min": 500.0 },
                    { "type": "linear", "position": [-130.0, 250.0, -2.0], "feed_mm_min": 500.0 },
                    { "type": "rapid", "position": [-130.0, 250.0, 5.0] }
                ]
            }]
        }),
        // S2: Single-pass open straight `edge_break` along full left edge (`x = -101.3mm`, `y = 247.4 -> -247.4`)
        // Previously triggered `CNC-SIM01` at `(-101.3, -133.4, -0.50)` and `(-101.3, -233.4, -0.50)`!
        json!({
            "operation_type": "edge_break",
            "setup_rank": 2,
            "toolpaths": [{
                "operation_type": "edge_break",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": ch10_tool(),
                "spindle_rpm": 3500,
                "feed_mm_min": 840.0,
                "metadata": {
                    "edge_break": {
                        "kind": "chamfer",
                        "side": "outside",
                        "size_mm": 3.1,
                        "closed": false,
                        "pass_count": 1,
                        "depth_mm": 3.6,
                        "tip_offset_mm": 0.5,
                        "z_face_point": [0.0, 0.0, -2.0]
                    }
                },
                "moves": [
                    { "type": "rapid", "position": [-107.3, 247.4, 5.0] },
                    { "type": "linear", "position": [-107.3, 247.4, -5.6], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [-101.3, 247.4, -5.6], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [-101.3, -247.4, -5.6], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [-107.3, -247.4, -5.6], "feed_mm_min": 840.0 },
                    { "type": "rapid", "position": [-107.3, -247.4, 5.0] }
                ]
            }]
        }),
        // S3: Multi-pass stepped `edge_break` (`raw_toolpath`) along full right edge (`x = 101.3mm`, `y = -247.4 -> 247.4`)
        // Previously triggered `CNC-M17` because Stage 1 split entered right Stage-1 clamp unfaced shadow!
        json!({
            "operation_type": "edge_break",
            "setup_rank": 3,
            "toolpaths": [{
                "operation_type": "edge_break",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": ch10_tool(),
                "spindle_rpm": 3500,
                "feed_mm_min": 840.0,
                "metadata": {
                    "edge_break": {
                        "kind": "chamfer",
                        "side": "outside",
                        "size_mm": 6.5,
                        "closed": false,
                        "pass_count": 2
                    }
                },
                "moves": [
                    { "type": "rapid", "position": [101.3, -253.4, 5.0] },
                    { "type": "linear", "position": [101.3, -253.4, -5.5], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [101.3, -247.4, -5.5], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [101.3, 247.4, -5.5], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [101.3, 253.4, -5.5], "feed_mm_min": 840.0 },
                    { "type": "rapid", "position": [101.3, 253.4, 5.0] },
                    { "type": "rapid", "position": [101.8, -253.4, 5.0] },
                    { "type": "linear", "position": [101.8, -253.4, -9.0], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [101.8, -247.4, -9.0], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [101.8, 247.4, -9.0], "feed_mm_min": 840.0 },
                    { "type": "linear", "position": [101.8, 253.4, -9.0], "feed_mm_min": 840.0 },
                    { "type": "rapid", "position": [101.8, 253.4, 5.0] }
                ]
            }]
        }),
        // S4: `sampled_surface` with one stroke inside Stage 1 unfaced shadow `(-90, -135)` and
        // another stroke near Stage 2 right clamp `(85, -100)` -> MUST split cleanly across Stage 1 & Stage 2!
        json!({
            "operation_type": "surface_finish",
            "setup_rank": 4,
            "toolpaths": [{
                "operation_type": "surface_finish",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": em16_tool(),
                "spindle_rpm": 2400,
                "feed_mm_min": 640.0,
                "moves": [
                    { "type": "rapid", "position": [-90.0, -135.0, 5.0] },
                    { "type": "linear", "position": [-90.0, -135.0, -10.0], "feed_mm_min": 400.0 },
                    { "type": "linear", "position": [-70.0, -135.0, -10.0], "feed_mm_min": 640.0 },
                    { "type": "rapid", "position": [-70.0, -135.0, 5.0] },
                    { "type": "rapid", "position": [70.0, -100.0, 5.0] },
                    { "type": "linear", "position": [70.0, -100.0, -10.0], "feed_mm_min": 400.0 },
                    { "type": "linear", "position": [90.0, -100.0, -10.0], "feed_mm_min": 640.0 },
                    { "type": "rapid", "position": [90.0, -100.0, 5.0] }
                ]
            }]
        }),
    ];

    let program = json!({
        "stock": { "x_min": -103.0, "x_max": 103.0, "y_min": -250.0, "y_max": 250.0, "z_min": -120.0, "z_max": 0.0 },
        "operations": ops
    });
    let plan = translate_milling_program(&program, "FACE_SHADOW_STAGE2", &state, &posted, Some(&bridge))
        .expect("translate face-mill shadow multi-stage plan");

    let src = render_milling_clearnc(&plan);
    assert!(
        src.contains("edge_break {") && src.contains("path: line from"),
        "Single-pass open edge_break must lower natively:\n{src}"
    );
    assert!(
        src.contains("stages: [\"Stage 1\"]") && src.contains("stages: [\"Stage 2\"]"),
        "Ops must split cleanly across Stage 1 and Stage 2:\n{src}"
    );
    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "two_stage_face_mill_unfaced_shadow");
}

/// Regression test for Fix 1 (`CNC-GC04` `.xxx5` rounding-mode desync on sub-2µm micro-lines):
/// Consecutive linear moves `< 0.002 mm` in `sampled_surface` (e.g. `69.3066 -> 69.3065 -> 69.3051`
/// before an `arc_ccw`) are coalesced cleanly while preserving Z plunges, feed changes, and exact
/// arc center geometry — compiling and verifying G-code with 0 `CNC-GC04` errors.
#[test]
fn sampled_surface_coalesces_sub_2um_micro_lines_and_prevents_cnc_gc04() {
    let state = json!({
        "material": "EN8",
        "controller": "mitsubishi_m80",
        "magazine": {
            "tools": [
                { "catalog_id": "EM-16", "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
            ]
        },
        "plan_cutters": [
            { "catalog_id": "EM-16", "category": "end_mill", "diameter_mm": 16.0, "flutes": 3, "flute_length_mm": 40.0, "reach_mm": 65.0, "shank_diameter_mm": 16.0, "holder_diameter_mm": 38.0, "center_cutting": true }
        ]
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis": [0, 0, 1],
            "stock_size_mm": [200.0, 200.0, 40.0],
            "datum_lines": ["X: centre_on_walls", "Y: centre_on_walls", "Z: touch_face (raw)"],
            "safety": { "retract_z_mm": 30.0, "clearance_z_mm": 5.0, "max_spindle_rpm": 10000 }
        }]
    });
    let program = json!({
        "stock": { "x_min": -100.0, "x_max": 100.0, "y_min": -100.0, "y_max": 100.0, "z_min": -40.0, "z_max": 0.0 },
        "operations": [{
            "operation_type": "surface_finish",
            "setup_rank": 1,
            "toolpaths": [{
                "operation_type": "surface_finish",
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "tool": em16_tool(),
                "spindle_rpm": 2200,
                "feed_mm_min": 643.2,
                "moves": [
                    { "type": "rapid", "position": [69.5163, -40.3554, 5.0] },
                    // True Z plunge must never be dropped
                    { "type": "linear", "position": [69.5163, -40.3554, -8.0], "feed_mm_min": 320.0 },
                    { "type": "linear", "position": [69.3066, -40.4009, -8.0], "feed_mm_min": 643.2 },
                    // 0.1µm `.xxx5` micro-line + 1.4µm micro-line (must be coalesced!)
                    { "type": "linear", "position": [69.3065, -40.4009, -8.0], "feed_mm_min": 643.2 },
                    { "type": "linear", "position": [69.3051, -40.4012, -8.0], "feed_mm_min": 550.0 },
                    // Next linear move (no explicit feed) must inherit pending feed 550.0
                    { "type": "linear", "position": [65.0, -40.4012, -8.0] },
                    // Micro-line right before an arc_ccw must snap/preserve exact arc center
                    { "type": "linear", "position": [64.9999, -40.4012, -8.0], "feed_mm_min": 643.2 },
                    { "type": "arc_ccw", "position": [56.9999, -32.4012, -8.0], "i": 0.0, "j": 8.0, "feed_mm_min": 643.2 },
                    { "type": "rapid", "position": [56.9999, -32.4012, 5.0] }
                ]
            }]
        }]
    });

    let plan = translate_milling_program(&program, "MICRO_LINE_DEDUP", &state, &posted, None)
        .expect("translate micro-line sampled_surface");
    let src = render_milling_clearnc(&plan);
    assert!(
        !src.contains("69.3065mm"),
        "0.1um micro-line at 69.3065mm must be dropped:\n{src}"
    );
    assert!(
        src.contains("z: -8mm"),
        "Z plunge to -8mm must be preserved:\n{src}"
    );
    assert!(
        src.contains("feed: 550 mm/min"),
        "Feed change on dropped micro-line must propagate to next linear move:\n{src}"
    );
    assert!(
        src.contains("arc_ccw("),
        "Arc move following micro-line must be preserved:\n{src}"
    );
    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "micro_line_dedup_gc04");
}

/// Regression test for Fix 2A (`CNC-M17` on arc-bearing strokes in `split_sampled_moves_across_stages`):
/// A single continuous `sampled_surface` stroke straddling BOTH Stage 1 and Stage 2 clamps that
/// contains wholly-clear corner arcs AND an arc crossing directly across a Stage 1 clamp keepout
/// boundary must split cleanly across Stage 1 and Stage 2 (preserving clear arcs intact and
/// chordally tessellating the boundary-crossing arc) with 0 `CNC-M17` and 0 `CNC-SIM02`.
#[test]
fn split_sampled_moves_preserves_clear_arcs_and_tessellates_boundary_crossing_arcs() {
    let (state, posted) = two_stage_plate_state_and_posted();
    let mut ops = base_face_and_profile_ops();
    // Single continuous stroke at Z=-10mm that:
    // - Starts near Stage 1 front clamp (-125, -135) [Stage 2 only]
    // - Rolls through a wholly Stage-2-clear corner arc around (-117, -127)
    // - Sweeps a wide R=25mm arc across Y = -115..-65 entering Stage-1-clear territory
    // - Runs up through X=-110 past Stage 2 left clamp (Y=0) [Stage 1 only]
    // - Finishes with a wholly Stage-1-clear corner arc at (-110, 60) -> (-102, 68)
    ops.push(json!({
        "operation_type": "surface_finish",
        "setup_rank": 3,
        "toolpaths": [{
            "operation_type": "surface_finish",
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "tool": em16_tool(),
            "spindle_rpm": 2400,
            "feed_mm_min": 640.0,
            "moves": [
                { "type": "rapid", "position": [-125.0, -140.0, 5.0] },
                { "type": "linear", "position": [-125.0, -140.0, -10.0], "feed_mm_min": 400.0 },
                { "type": "linear", "position": [-125.0, -132.0, -10.0], "feed_mm_min": 640.0 },
                // Wholly clear in Stage 2 (blocked in Stage 1 by s1_front): preserved as arc_cw
                { "type": "arc_cw", "position": [-117.0, -124.0, -10.0], "i": 8.0, "j": 0.0, "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-110.0, -124.0, -10.0], "feed_mm_min": 640.0 },
                // Large R=30mm arc crossing out of s1_front keepout into Stage 1 clear zone
                { "type": "arc_ccw", "position": [-80.0, -94.0, -10.0], "i": 0.0, "j": 30.0, "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-110.0, -60.0, -10.0], "feed_mm_min": 640.0 },
                // Runs right through s2_left clamp zone (X=-110, Y=-60..+60) -> Stage 1 only
                { "type": "linear", "position": [-110.0, 60.0, -10.0], "feed_mm_min": 640.0 },
                // Wholly clear in Stage 1 (blocked in Stage 2): preserved as arc_cw
                { "type": "arc_cw", "position": [-102.0, 68.0, -10.0], "i": 8.0, "j": 0.0, "feed_mm_min": 640.0 },
                { "type": "linear", "position": [-80.0, 68.0, -10.0], "feed_mm_min": 640.0 },
                { "type": "rapid", "position": [-80.0, 68.0, 5.0] }
            ]
        }]
    }));

    let program = json!({
        "stock": { "x_min": -142.0, "x_max": 142.0, "y_min": -168.0, "y_max": 168.0, "z_min": -60.0, "z_max": 0.0 },
        "operations": ops
    });
    let plan = translate_milling_program(&program, "ARC_STAGE_SPLIT", &state, &posted, None)
        .expect("translate arc-bearing two-stage sampled_surface");
    let src = render_milling_clearnc(&plan);
    assert!(
        src.contains("stages: [\"Stage 1\"]") && src.contains("stages: [\"Stage 2\"]"),
        "Arc-bearing straddling stroke must split across Stage 1 and Stage 2:\n{src}"
    );
    assert!(
        src.contains("arc_cw("),
        "Wholly-clear corner arcs in straddling stroke should be preserved intact:\n{src}"
    );
    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "arc_bearing_stage_split");
}

/// Regression test for Fix 2B (`06756` S9 unfaced-shadow holder reach check):
/// When `profile_outside` cuts to `z_bottom = -66.4mm` with `t02_flat_end_mill_16` (`reach = 65mm`,
/// `holder_dia = 38mm`, `neck_dia = 15.2mm`) after an earlier Stage-1 `face_mill` (`0 -> -2mm`),
/// the holder bottom (`-1.4mm`) clears faced `-2mm` stock but collides with unfaced `Z=0mm` Stage-1
/// clamp shadows (`CNC-SIM03`). Splitting the bottom 1.65mm band across Stage 1 (strictly outside
/// holder-expanded Stage-1 unfaced shadows) and Stage 2 eliminates `CNC-SIM03` with 0 regressions.
#[test]
fn two_stage_deep_profile_outside_avoids_holder_collision_with_unfaced_stage1_shadow() {
    let stock_x = 401.4;
    let stock_y = 330.9;
    let stock_z = 72.4;
    let cx = stock_x * 0.5;
    let cy = stock_y * 0.5;
    let em16_relieved = json!({
        "catalog_id": "EM-16",
        "category": "end_mill",
        "diameter_mm": 16.0,
        "flutes": 3,
        "flute_length_mm": 40.0,
        "reach_mm": 65.0,
        "shank_diameter_mm": 16.0,
        "neck_diameter_mm": 15.2,
        "holder_diameter_mm": 38.0,
        "center_cutting": true
    });
    let state = json!({
        "material": "EN8",
        "controller": "mitsubishi_m80",
        "magazine": {
            "tools": [
                { "catalog_id": "FM-50", "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                { "catalog_id": "EM-16", "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
            ]
        },
        "plan_cutters": [face_tool(), em16_relieved.clone()]
    });
    let placement = json!({
        "holding": "clamps",
        "center_mm": [cx, cy],
        "rotation_deg": 0,
        "parallels_mm": 20.0,
        "strap_thickness_mm": 20.0,
        "stud_height_mm": 53.0,
        "stud_dia_mm": 30.0,
        "parallels": [
            { "name": "par_s1_f1", "x_mm": -182.2, "y_mm": -146.45, "size_mm": [27.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s1_f2", "x_mm": -149.7, "y_mm": -146.45, "size_mm": [32.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s1_b3", "x_mm":   70.3, "y_mm":  146.45, "size_mm": [32.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s1_b4", "x_mm":  182.2, "y_mm":  146.45, "size_mm": [27.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s2_f1", "x_mm":  -44.7, "y_mm": -146.45, "size_mm": [32.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s2_f2", "x_mm":   90.3, "y_mm": -146.45, "size_mm": [32.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s2_b3", "x_mm":  -94.7, "y_mm":  146.45, "size_mm": [32.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 },
            { "name": "par_s2_b4", "x_mm":  -44.7, "y_mm":  146.45, "size_mm": [32.0, 28.0], "z_top_mm": -72.4, "height_mm": 20.0 }
        ],
        "clampings": [
            [
                { "label": "clamp_s1_front_1", "edge": "-y", "pad_mm": [cx - 200.7, cx - 168.7, cy - 250.4, cy - 148.4], "stud_mm": [cx - 184.7, cy - 199.4] },
                { "label": "clamp_s1_front_2", "edge": "-y", "pad_mm": [cx - 165.7, cx - 133.7, cy - 250.4, cy - 148.4], "stud_mm": [cx - 149.7, cy - 199.4] },
                { "label": "clamp_s1_back_3",  "edge": "+y", "pad_mm": [cx + 54.3,  cx + 86.3,  cy + 148.5, cy + 252.7], "stud_mm": [cx + 70.3,  cy + 200.6] },
                { "label": "clamp_s1_back_4",  "edge": "+y", "pad_mm": [cx + 168.7, cx + 200.7, cy + 148.5, cy + 252.7], "stud_mm": [cx + 184.7, cy + 200.6] }
            ],
            [
                { "label": "clamp_s2_front_1", "edge": "-y", "pad_mm": [cx - 60.7,  cx - 28.7,  cy - 250.4, cy - 148.4], "stud_mm": [cx - 44.7, cy - 199.4] },
                { "label": "clamp_s2_front_2", "edge": "-y", "pad_mm": [cx + 74.3,  cx + 106.3, cy - 250.4, cy - 148.4], "stud_mm": [cx + 90.3, cy - 199.4] },
                { "label": "clamp_s2_back_3",  "edge": "+y", "pad_mm": [cx - 110.7, cx - 78.7,  cy + 148.5, cy + 252.7], "stud_mm": [cx - 94.7, cy + 200.6] },
                { "label": "clamp_s2_back_4",  "edge": "+y", "pad_mm": [cx - 60.7,  cx - 28.7,  cy + 148.5, cy + 252.7], "stud_mm": [cx - 44.7, cy + 200.6] }
            ]
        ]
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis": [0, 0, 1],
            "stock_size_mm": [stock_x, stock_y, stock_z],
            "datum_lines": ["X: centre_on_walls", "Y: centre_on_walls", "Z: touch_face (raw)"],
            "placement": placement,
            "safety": { "retract_z_mm": 63.0, "clearance_z_mm": 5.0, "max_spindle_rpm": 12000 }
        }],
        "placements": [placement]
    });
    let bridge = ClearncMfgBridge {
        contours: vec![ClearncContour2D {
            feature_id: 1,
            kind: "outer_profile".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 64.4,
            floor_z_mm: -66.4,
            outer: rect_verts(198.7, 163.45),
            islands: vec![],
            min_corner_radius_mm: None,
        }],
        ..Default::default()
    };
    let program = json!({
        "stock": { "x_min": -cx, "x_max": cx, "y_min": -cy, "y_max": cy, "z_min": -stock_z, "z_max": 0.0 },
        "operations": [
            {
                "operation_type": "face_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "operation_type": "face_mill",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "tool": face_tool(),
                    "spindle_rpm": 1200,
                    "feed_mm_min": 500.0,
                    "moves": [
                        { "type": "rapid", "position": [-230.0, -170.0, 5.0] },
                        { "type": "linear", "position": [-230.0, -170.0, -2.0], "feed_mm_min": 500.0 },
                        { "type": "linear", "position": [230.0, -170.0, -2.0], "feed_mm_min": 500.0 },
                        { "type": "linear", "position": [230.0, 170.0, -2.0], "feed_mm_min": 500.0 },
                        { "type": "linear", "position": [-230.0, 170.0, -2.0], "feed_mm_min": 500.0 },
                        { "type": "rapid", "position": [-230.0, 170.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "profile_outside",
                "setup_rank": 2,
                "params": { "z_top_mm": -2.0, "z_bottom_mm": -66.4 },
                "toolpaths": [{
                    "operation_type": "profile_outside",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "tool": em16_relieved,
                    "spindle_rpm": 2188,
                    "feed_mm_min": 643.2,
                    "moves": [
                        { "type": "rapid", "position": [-206.7, -171.45, 5.0] },
                        { "type": "plunge", "position": [-206.7, -171.45, -66.4], "feed_mm_min": 320.0 },
                        { "type": "feed", "position": [206.7, -171.45, -66.4], "feed_mm_min": 643.2 },
                        { "type": "feed", "position": [206.7, 171.45, -66.4], "feed_mm_min": 643.2 },
                        { "type": "feed", "position": [-206.7, 171.45, -66.4], "feed_mm_min": 643.2 },
                        { "type": "feed", "position": [-206.7, -171.45, -66.4], "feed_mm_min": 643.2 },
                        { "type": "retract", "position": [-206.7, -171.45, 5.0] }
                    ]
                }]
            }
        ]
    });

    let mut plan = translate_milling_program(&program, "UNFACED_HOLDER_REACH", &state, &posted, Some(&bridge))
        .expect("translate deep two-stage profile_outside");
    // Ensure S2 is lowered as native `ClearncMillingOp::PolygonProfile` (exact `06756` S9 IR).
    let tool_key = plan
        .tools
        .iter()
        .find(|t| t.catalog_id == "EM-16")
        .expect("EM-16 tool")
        .key
        .clone();
    plan.setups[0].operations.retain(|op| matches!(op, ClearncMillingOp::FaceMill { .. }));
    plan.setups[0].operations.push(ClearncMillingOp::PolygonProfile {
        tool: tool_key,
        tools: None,
        tools_auto: false,
        optimize: None,
        finish: None,
        rpm: 2188,
        feed_mm_min: 643.2,
        plunge_feed_mm_min: 320.0,
        z_start: -2.0,
        z_end: -66.4,
        step_down_mm: 8.0,
        step_over_mm: None,
        leave_wall_mm: None,
        sides: None,
        strategy: Some("auto".to_string()),
        prev_tool: None,
        prev_tool_dia_mm: None,
        side: "outside".to_string(),
        contour: rect_verts(198.7, 163.45),
        coolant: "flood".to_string(),
    });
    let src = render_milling_clearnc(&plan);
    assert!(
        src.contains("z_bottom: -64.75mm"),
        "Upper native profile_outside must cap at safe holder Z (-64.75mm):\n{src}"
    );
    assert!(
        src.contains("deep pass (Stage 1)") && src.contains("deep pass (Stage 2)"),
        "Deep Z-band must split cleanly across Stage 1 and Stage 2:\n{src}"
    );
    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "deep_profile_unfaced_holder_reach");
}

/// Regression test for Fix 3 (`07043` `bore { tools: auto }` short-flute straight-shank guard):
/// When `plan.tools` contains a smaller non-relieved straight-shank end mill (`EM-8`, `flute=24mm <
/// depth=38mm <= reach=45mm`) alongside a relieved-neck end mill (`EM-8-LN`, `reach=64mm,
/// neck_dia=7.36mm`) and pilot drill (`DR-7.1`), `bore` MUST NOT emit `tools: auto` (which causes
/// ClearNC `plan_multi_tool_bore` to pick `EM-8` and hit `CNC-SIM03`), and instead emits an
/// explicit safe tool pool excluding `EM-8`.
#[test]
fn bore_tools_auto_guards_against_short_flute_straight_shank_end_mills() {
    let em8_straight = json!({
        "catalog_id": "EM-8",
        "category": "end_mill",
        "diameter_mm": 8.0,
        "flutes": 3,
        "flute_length_mm": 24.0,
        "reach_mm": 45.0,
        "shank_diameter_mm": 8.0,
        "holder_diameter_mm": 32.0,
        "center_cutting": true
    });
    let em8_relieved = json!({
        "catalog_id": "EM-8-LN",
        "category": "end_mill",
        "diameter_mm": 8.0,
        "flutes": 2,
        "flute_length_mm": 12.0,
        "reach_mm": 64.0,
        "shank_diameter_mm": 8.0,
        "neck_diameter_mm": 7.36,
        "holder_diameter_mm": 28.0,
        "center_cutting": true
    });
    let dr71 = json!({
        "catalog_id": "DR-7.1",
        "category": "drill",
        "diameter_mm": 7.1,
        "flutes": 2,
        "flute_length_mm": 69.0,
        "reach_mm": 81.0,
        "shank_diameter_mm": 7.1,
        "holder_diameter_mm": 28.0,
        "tip_angle_deg": 135.0,
        "center_cutting": true
    });
    let state = json!({
        "material": "EN8",
        "controller": "mitsubishi_m80",
        "magazine": {
            "tools": [
                { "catalog_id": "EM-8",    "tool_number": 5,  "length_offset_number": 5,  "diameter_offset_number": 5 },
                { "catalog_id": "EM-8-LN", "tool_number": 23, "length_offset_number": 23, "diameter_offset_number": 23 },
                { "catalog_id": "DR-7.1",  "tool_number": 24, "length_offset_number": 24, "diameter_offset_number": 24 }
            ]
        },
        "plan_cutters": [em8_straight.clone(), em8_relieved.clone(), dr71]
    });
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis": [0, 0, 1],
            "stock_size_mm": [100.0, 100.0, 50.0],
            "datum_lines": ["X: centre_on_walls", "Y: centre_on_walls", "Z: touch_face (raw)"],
            "safety": { "retract_z_mm": 30.0, "clearance_z_mm": 5.0, "max_spindle_rpm": 10000 }
        }]
    });
    let program = json!({
        "stock": { "x_min": -50.0, "x_max": 50.0, "y_min": -50.0, "y_max": 50.0, "z_min": -50.0, "z_max": 0.0 },
        "operations": [
            // Shallow slot using straight-shank EM-8 so t05_flat_end_mill_8 stays declared in `tools {}`
            {
                "operation_type": "slot_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "operation_type": "slot_mill",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "tool": em8_straight,
                    "spindle_rpm": 3200,
                    "feed_mm_min": 500.0,
                    "moves": [
                        { "type": "rapid", "position": [-35.0, 30.0, 5.0] },
                        { "type": "plunge", "position": [-35.0, 30.0, -6.0], "feed_mm_min": 250.0 },
                        { "type": "feed", "position": [35.0, 30.0, -6.0], "feed_mm_min": 500.0 },
                        { "type": "retract", "position": [35.0, 30.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "circle_mill",
                "setup_rank": 2,
                "params": { "dia_mm": 11.9, "points": [[0.0, 0.0]] },
                "toolpaths": [{
                    "operation_type": "circle_mill",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "tool": em8_relieved,
                    "spindle_rpm": 3200,
                    "feed_mm_min": 420.0,
                    "moves": [
                        { "type": "rapid", "position": [1.95, 0.0, 5.0] },
                        { "type": "plunge", "position": [1.95, 0.0, -2.0], "feed_mm_min": 420.0 },
                        { "type": "arc_ccw", "position": [1.95, 0.0, -40.0], "i": -1.95, "j": 0.0, "feed_mm_min": 420.0 },
                        { "type": "retract", "position": [1.95, 0.0, 5.0] }
                    ]
                }]
            }
        ]
    });

    let mut plan = translate_milling_program(&program, "BORE_SHORT_FLUTE_GUARD", &state, &posted, None)
        .expect("translate bore with short-flute straight-shank tool in crib");
    // Ensure the CircleMill op is lowered as multi-tool `bore { tools_auto: true }`.
    let mut saw_bore = false;
    for setup in &mut plan.setups {
        for op in &mut setup.operations {
            if let ClearncMillingOp::CircleMill {
                op_kind,
                tools_auto,
                ..
            } = op
            {
                *op_kind = "bore".to_string();
                *tools_auto = true;
                saw_bore = true;
            }
        }
    }
    assert!(saw_bore, "Expected a CircleMill/bore op in plan");

    let src = render_milling_clearnc(&plan);
    assert!(
        !src.contains("tools: auto"),
        "bore must NOT emit `tools: auto` when a short-flute straight-shank end mill is in plan.tools:\n{src}"
    );
    assert!(
        src.contains("t23_flat_end_mill_8") && src.contains("t24_twist_drill_7p1"),
        "Expected relieved-neck EM-8 and pilot drill in safe bore tool pool:\n{src}"
    );
    assert!(
        !src.split("bore {").nth(1).unwrap_or("").contains("t05_flat_end_mill_8"),
        "Short-flute straight-shank t05_flat_end_mill_8 must be excluded from bore tools list:\n{src}"
    );
    assert_clean_compile_and_sim(&src, &plan.tool_offsets, "bore_short_flute_straight_shank_guard");
}
