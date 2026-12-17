//! End-to-end ClearNC v0.27.1 verification tests for:
//! 1. Large plate (`625 x 120 x 20 mm`) in 2-stage strap clamps with protruding studs, 3D parallels,
//!    Stage 1 -> `clamp_swap` -> Stage 2, native `face_mill`/`pocket`/`bore`/`profile_outside`/`edge_break`
//!    (testing BOTH pre-split `milling_clamp_order` toolpaths AND un-split native toolpaths:
//!     0 `raw_toolpath`, 0 `sampled_surface`, 0 `CNC-M17..M24`, 0 `CNC-SIM02`!).
//! 2. Op 2 flipped clamped plate (`625 x 120 x 20 mm`) using 6-DOF `locate_datum` (`two_holes` +
//!    `two_bores` + `parallels` + `method: auto`) tested WITHOUT probe (manual + guided_macro),
//!    WITH `touch_probe` in the tool crib (Renishaw G65 + G68), and WITHOUT `common_features`
//!    (direct Op 1 -> Op 2 frame-transformed feature extraction).
//! 3. Small plate (`96 x 58 x 20 mm`) staying in 150 mm vise with real `jaw_width_mm == 150.0`
//!    and clean Op 2 vise/machined-wall referencing.
//! 4. Defensive fallback guard when `placement` is omitted on an oversized plate (`625 x 120 x 20 mm`).

use d2cnc_clearnc::clearnc_milling::{render_milling_clearnc, translate_milling_program};
use d2cnc_clearnc::clearnc_pipeline::{compile_clearnc_source, ClearncCompileConfig, compile_clearnc_source_with_config};
use d2cnc_mfg_model::{
    ClearncContour2D, ClearncEdgeBreak2D, ClearncMfgBridge, ClearncVertex2D,
};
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

fn assert_no_m17_to_m24_or_sim02(validation: &Value, simulation: Option<&Value>, label: &str, src: &str) {
    let diags = validation
        .get("diagnostics")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let bad_wh: Vec<&Value> = diags
        .iter()
        .filter(|d| {
            let code = d.get("code").and_then(Value::as_str).unwrap_or("");
            let sev = d.get("severity").and_then(Value::as_str).unwrap_or("");
            let tier = d.get("risk_tier").and_then(Value::as_str).unwrap_or("");
            // CNC-M20 with risk_tier == "advisory" is ClearNC's expected informational notice
            // confirming a finish profile was cleanly split across 2 stages with tangent blend overlap.
            if code == "CNC-M20" && sev != "error" && tier == "advisory" {
                return false;
            }
            sev == "error"
                || matches!(
                    code,
                    "CNC-M17"
                        | "CNC-M18"
                        | "CNC-M19"
                        | "CNC-M21"
                        | "CNC-M22"
                        | "CNC-M23"
                        | "CNC-M24"
                        | "CNC-U00"
                        | "CNC-M10"
                        | "CNC-M12"
                        | "CNC-M13"
                        | "CNC-M14"
                )
        })
        .collect();
    assert!(
        bad_wh.is_empty(),
        "{label}: unexpected workholding/datum diagnostics: {bad_wh:?}\nsrc=\n{src}"
    );
    if let Some(sim) = simulation {
        let sim_ok = sim.get("ok").and_then(Value::as_bool).unwrap_or(false);
        assert!(sim_ok, "{label}: simulation failed: {sim}\nsrc=\n{src}");
        let sim_diags = sim
            .get("diagnostics")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let sim02: Vec<&Value> = sim_diags
            .iter()
            .filter(|d| d.get("code").and_then(Value::as_str) == Some("CNC-SIM02"))
            .collect();
        assert!(
            sim02.is_empty(),
            "{label}: CNC-SIM02 collision detected: {sim02:?}\nsrc=\n{src}"
        );
    }
}

/// Build realistic 2-stage strap-clamp placement (`625 x 120 x 20 mm` plate) matching
/// `milling_placement` schema: Stage 1 clamps on ±X short ends, Stage 2 clamps on ±Y long edges,
/// protruding studs (`stud_height_mm: 45`), and explicit 3D `parallels` backing every clamp pad
/// while keeping interior through-holes 100% clear.
fn large_plate_two_stage_placement() -> Value {
    json!({
        "holding": "clamps",
        "center_mm": [312.5, 60.0],
        "rotation_deg": 0,
        "parallels_mm": 25.0,
        "strap_thickness_mm": 18.0,
        "stud_height_mm": 45.0,
        "stud_dia_mm": 22.0,
        "parallels": [
            { "name": "par_left_s1", "x_mm": -297.0, "y_mm": 0.0, "size_mm": [26.0, 112.0], "z_top_mm": -20.0, "height_mm": 25.0 },
            { "name": "par_right_s1", "x_mm": 297.0, "y_mm": 0.0, "size_mm": [26.0, 112.0], "z_top_mm": -20.0, "height_mm": 25.0 },
            { "name": "par_front_s2", "x_mm": 0.0, "y_mm": -49.0, "size_mm": [560.0, 18.0], "z_top_mm": -20.0, "height_mm": 25.0 },
            { "name": "par_rear_s2", "x_mm": 0.0, "y_mm": 49.0, "size_mm": [560.0, 18.0], "z_top_mm": -20.0, "height_mm": 25.0 }
        ],
        "clampings": [
            [
                { "label": "s1_neg_x", "edge": "-x", "pad_mm": [-30.0, 16.0, 44.0, 76.0], "stud_mm": [-22.0, 60.0] },
                { "label": "s1_pos_x", "edge": "+x", "pad_mm": [609.0, 655.0, 44.0, 76.0], "stud_mm": [647.0, 60.0] }
            ],
            [
                { "label": "s2_front_l", "edge": "-y", "pad_mm": [120.0, 152.0, -30.0, 16.0], "stud_mm": [136.0, -22.0] },
                { "label": "s2_rear_l",  "edge": "+y", "pad_mm": [120.0, 152.0, 104.0, 150.0], "stud_mm": [136.0, 142.0] },
                { "label": "s2_front_r", "edge": "-y", "pad_mm": [473.0, 505.0, -30.0, 16.0], "stud_mm": [489.0, -22.0] },
                { "label": "s2_rear_r",  "edge": "+y", "pad_mm": [473.0, 505.0, 104.0, 150.0], "stud_mm": [489.0, 142.0] }
            ]
        ]
    })
}

fn large_plate_bridge() -> ClearncMfgBridge {
    ClearncMfgBridge {
        contours: vec![
            ClearncContour2D {
                feature_id: 1,
                kind: "outer_profile".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 20.0,
                floor_z_mm: -20.0,
                outer: rect_verts(312.5, 60.0),
                islands: vec![],
                min_corner_radius_mm: None,
            },
            ClearncContour2D {
                feature_id: 2,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, -8.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 8.0,
                floor_z_mm: -8.0,
                outer: rect_verts_at(0.0, 0.0, 40.0, 20.0),
                islands: vec![],
                min_corner_radius_mm: Some(6.0),
            },
        ],
        edge_breaks: vec![ClearncEdgeBreak2D {
            feature_id: Some(1),
            break_kind: "chamfer".to_string(),
            side: "outside".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            size_mm: 0.5,
            z_face_mm: 0.0,
            floor_z_mm: Some(-20.0),
            closed: true,
            contour: rect_verts(312.5, 60.0),
        }],
        ..Default::default()
    }
}

fn large_plate_state(with_probe: bool) -> Value {
    let mut mounts = json!({
        "FM-50": { "tool_number": 1, "pocket": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
        "EM-12": { "tool_number": 2, "pocket": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
        "DR-10": { "tool_number": 3, "pocket": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
        "CM-10": { "tool_number": 4, "pocket": 4, "length_offset_number": 4, "diameter_offset_number": 4 }
    });
    if with_probe {
        mounts["PRB-6"] = json!({
            "tool_number": 20,
            "pocket": 20,
            "length_offset_number": 20,
            "diameter_offset_number": 20,
            "tool_type": "touch_probe",
            "tip_dia_mm": 6.0,
            "reach_mm": 55.0
        });
    }
    json!({
        "safety": { "clearance_z_mm": 5.0 },
        "magazine": { "mounts": mounts },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    })
}

fn large_plate_op1_ops(pre_split: bool) -> Vec<Value> {
    let fm_tool = json!({
        "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0,
        "flutes": 5, "flute_length_mm": 10.0, "reach_mm": 40.0
    });
    let em_tool = json!({
        "catalog_id": "EM-12", "tool_type": "flat_end_mill", "diameter_mm": 12.0,
        "flutes": 4, "flute_length_mm": 30.0, "reach_mm": 45.0
    });
    let dr_tool = json!({
        "catalog_id": "DR-10", "tool_type": "twist_drill", "diameter_mm": 10.0,
        "flutes": 2, "flute_length_mm": 55.0, "reach_mm": 70.0
    });
    let cm_tool = json!({
        "catalog_id": "CM-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0,
        "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 35.0, "tip_angle_deg": 90.0
    });

    // Full face mill sweep across 625x120 plate (y = -45, 0, +45)
    let face_s1_moves = json!([
        { "type": "rapid", "position": [-260.0, -45.0, 5.0] },
        { "type": "plunge", "position": [-260.0, -45.0, 0.0] },
        { "type": "linear", "position": [260.0, -45.0, 0.0] },
        { "type": "linear", "position": [260.0, 0.0, 0.0] },
        { "type": "linear", "position": [-260.0, 0.0, 0.0] },
        { "type": "linear", "position": [-260.0, 45.0, 0.0] },
        { "type": "linear", "position": [260.0, 45.0, 0.0] },
        { "type": "retract", "position": [260.0, 45.0, 5.0] }
    ]);
    let face_s2_moves = json!([
        { "type": "rapid", "position": [-320.0, -25.0, 5.0] },
        { "type": "plunge", "position": [-320.0, -25.0, 0.0] },
        { "type": "linear", "position": [-260.0, -25.0, 0.0] },
        { "type": "retract", "position": [-260.0, -25.0, 5.0] },
        { "type": "rapid", "position": [260.0, -25.0, 5.0] },
        { "type": "plunge", "position": [260.0, -25.0, 0.0] },
        { "type": "linear", "position": [320.0, -25.0, 0.0] },
        { "type": "retract", "position": [320.0, -25.0, 5.0] }
    ]);

    // Interior pocket (80x40 centered at origin)
    let pocket_op = json!({
        "operation_type": "pocket",
        "setup_rank": 1,
        "toolpaths": [{
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "spindle_rpm": 6000.0,
            "feed_mm_min": 1200.0,
            "tool": em_tool,
            "metadata": { "engagement": { "ap_mm": 4.0, "ae_mm": 6.0 } },
            "moves": [
                { "type": "rapid", "position": [-34.0, -14.0, 5.0] },
                { "type": "plunge", "position": [-34.0, -14.0, -4.0] },
                { "type": "linear", "position": [34.0, -14.0, -4.0] },
                { "type": "linear", "position": [34.0, 14.0, -4.0] },
                { "type": "linear", "position": [-34.0, 14.0, -4.0] },
                { "type": "linear", "position": [-34.0, -14.0, -4.0] },
                { "type": "plunge", "position": [-34.0, -14.0, -8.0] },
                { "type": "linear", "position": [34.0, -14.0, -8.0] },
                { "type": "linear", "position": [34.0, 14.0, -8.0] },
                { "type": "linear", "position": [-34.0, 14.0, -8.0] },
                { "type": "linear", "position": [-34.0, -14.0, -8.0] },
                { "type": "retract", "position": [-34.0, -14.0, 5.0] }
            ]
        }]
    });

    // 4 interior through-holes (x = -240, -110, +110, +240; y = -20/+20 — well clear of all clamps & parallels!)
    let drill_op = json!({
        "operation_type": "drill",
        "setup_rank": 1,
        "toolpaths": [{
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "spindle_rpm": 3200.0,
            "feed_mm_min": 320.0,
            "tool": dr_tool,
            "moves": [
                { "type": "rapid", "position": [-240.0, -15.0, 5.0] },
                { "type": "plunge", "position": [-240.0, -15.0, -22.5] },
                { "type": "retract", "position": [-240.0, -15.0, 5.0] },
                { "type": "rapid", "position": [-110.0, 0.0, 5.0] },
                { "type": "plunge", "position": [-110.0, 0.0, -22.5] },
                { "type": "retract", "position": [-110.0, 0.0, 5.0] },
                { "type": "rapid", "position": [110.0, 0.0, 5.0] },
                { "type": "plunge", "position": [110.0, 0.0, -22.5] },
                { "type": "retract", "position": [110.0, 0.0, 5.0] },
                { "type": "rapid", "position": [240.0, 15.0, 5.0] },
                { "type": "plunge", "position": [240.0, 15.0, -22.5] },
                { "type": "retract", "position": [240.0, 15.0, 5.0] }
            ]
        }]
    });

    // Helical circular bore D24 at (-180, 0) & (+180, 0) (clear of clamps and parallels)
    let mut bore_moves = Vec::new();
    for &bx in &[-180.0_f64, 180.0_f64] {
        // Radius of tool center for D24 bore with D12 endmill = 6.0 mm
        let r = 6.0_f64;
        bore_moves.push(json!({ "type": "rapid", "position": [bx + r, 0.0, 5.0] }));
        bore_moves.push(json!({ "type": "plunge", "position": [bx + r, 0.0, 0.0] }));
        for z in [-5.0, -10.0, -15.0, -20.5] {
            bore_moves.push(json!({
                "type": "arc_ccw",
                "position": [bx - r, 0.0, z],
                "arc_center": [bx, 0.0, z]
            }));
            bore_moves.push(json!({
                "type": "arc_ccw",
                "position": [bx + r, 0.0, z],
                "arc_center": [bx, 0.0, z]
            }));
        }
        bore_moves.push(json!({ "type": "retract", "position": [bx + r, 0.0, 5.0] }));
    }
    let bore_op = json!({
        "operation_type": "bore",
        "setup_rank": 1,
        "toolpaths": [{
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, 1],
            "spindle_rpm": 5500.0,
            "feed_mm_min": 900.0,
            "tool": em_tool,
            "op_params": { "dia_mm": 24.0, "step_down_mm": 5.0 },
            "moves": bore_moves
        }]
    });

    // Outer profile contour (625x120 offset by R6 => ±318.5 x ±66.0)
    let profile_s1_moves = json!([
        { "type": "rapid", "position": [-260.0, -66.0, 5.0] },
        { "type": "plunge", "position": [-260.0, -66.0, -20.0] },
        { "type": "linear", "position": [260.0, -66.0, -20.0] },
        { "type": "retract", "position": [260.0, -66.0, 5.0] },
        { "type": "rapid", "position": [260.0, 66.0, 5.0] },
        { "type": "plunge", "position": [260.0, 66.0, -20.0] },
        { "type": "linear", "position": [-260.0, 66.0, -20.0] },
        { "type": "retract", "position": [-260.0, 66.0, 5.0] }
    ]);
    let profile_s2_moves = json!([
        { "type": "rapid", "position": [-318.5, -66.0, 5.0] },
        { "type": "plunge", "position": [-318.5, -66.0, -20.0] },
        { "type": "linear", "position": [-318.5, 66.0, -20.0] },
        { "type": "retract", "position": [-318.5, 66.0, 5.0] },
        { "type": "rapid", "position": [318.5, 66.0, 5.0] },
        { "type": "plunge", "position": [318.5, 66.0, -20.0] },
        { "type": "linear", "position": [318.5, -66.0, -20.0] },
        { "type": "retract", "position": [318.5, -66.0, 5.0] }
    ]);
    let profile_full_moves = json!([
        { "type": "rapid", "position": [-318.5, -66.0, 5.0] },
        { "type": "plunge", "position": [-318.5, -66.0, -20.0] },
        { "type": "linear", "position": [318.5, -66.0, -20.0] },
        { "type": "linear", "position": [318.5, 66.0, -20.0] },
        { "type": "linear", "position": [-318.5, 66.0, -20.0] },
        { "type": "linear", "position": [-318.5, -66.0, -20.0] },
        { "type": "retract", "position": [-318.5, -66.0, 5.0] }
    ]);

    // Edge break chamfer around outer 625x120 perimeter
    let eb_s1_moves = json!([
        { "type": "rapid", "position": [-260.0, -62.5, 5.0] },
        { "type": "plunge", "position": [-260.0, -62.5, -2.5] },
        { "type": "linear", "position": [260.0, -62.5, -2.5] },
        { "type": "retract", "position": [260.0, -62.5, 5.0] },
        { "type": "rapid", "position": [260.0, 62.5, 5.0] },
        { "type": "plunge", "position": [260.0, 62.5, -2.5] },
        { "type": "linear", "position": [-260.0, 62.5, -2.5] },
        { "type": "retract", "position": [-260.0, 62.5, 5.0] }
    ]);
    let eb_s2_moves = json!([
        { "type": "rapid", "position": [-315.0, -62.5, 5.0] },
        { "type": "plunge", "position": [-315.0, -62.5, -2.5] },
        { "type": "linear", "position": [-315.0, 62.5, -2.5] },
        { "type": "retract", "position": [-315.0, 62.5, 5.0] },
        { "type": "rapid", "position": [315.0, 62.5, 5.0] },
        { "type": "plunge", "position": [315.0, 62.5, -2.5] },
        { "type": "linear", "position": [315.0, -62.5, -2.5] },
        { "type": "retract", "position": [315.0, -62.5, 5.0] }
    ]);
    let eb_full_moves = json!([
        { "type": "rapid", "position": [-315.0, -62.5, 5.0] },
        { "type": "plunge", "position": [-315.0, -62.5, -2.5] },
        { "type": "linear", "position": [315.0, -62.5, -2.5] },
        { "type": "linear", "position": [315.0, 62.5, -2.5] },
        { "type": "linear", "position": [-315.0, 62.5, -2.5] },
        { "type": "linear", "position": [-315.0, -62.5, -2.5] },
        { "type": "retract", "position": [-315.0, -62.5, 5.0] }
    ]);

    let face_full_moves = json!([
        { "type": "rapid", "position": [-330.0, -45.0, 5.0] },
        { "type": "plunge", "position": [-330.0, -45.0, 0.0] },
        { "type": "linear", "position": [330.0, -45.0, 0.0] },
        { "type": "linear", "position": [330.0, 0.0, 0.0] },
        { "type": "linear", "position": [-330.0, 0.0, 0.0] },
        { "type": "linear", "position": [-330.0, 45.0, 0.0] },
        { "type": "linear", "position": [330.0, 45.0, 0.0] },
        { "type": "retract", "position": [330.0, 45.0, 5.0] }
    ]);

    if pre_split {
        vec![
            json!({
                "operation_type": "face_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3000.0, "feed_mm_min": 1500.0, "clamping": 1,
                    "tool": fm_tool, "moves": face_s1_moves
                }]
            }),
            pocket_op,
            drill_op,
            bore_op,
            json!({
                "operation_type": "profile_outside",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 5500.0, "feed_mm_min": 1000.0, "clamping": 1,
                    "feature_id": "outer_plate",
                    "tool": em_tool, "metadata": { "engagement": { "ap_mm": 5.0, "ae_mm": 3.0 } },
                    "moves": profile_s1_moves
                }]
            }),
            json!({
                "operation_type": "edge_break",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 6000.0, "feed_mm_min": 800.0, "clamping": 1,
                    "feature_id": "outer_plate",
                    "tool": cm_tool, "moves": eb_s1_moves
                }]
            }),
            json!({
                "operation_type": "clamp_change",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "clamp_change": true,
                    "message": "Install Stage 2 Y-edge clamps and remove Stage 1 X-end clamps"
                }]
            }),
            json!({
                "operation_type": "face_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3000.0, "feed_mm_min": 1500.0, "clamping": 2,
                    "tool": fm_tool, "moves": face_s2_moves
                }]
            }),
            json!({
                "operation_type": "profile_outside",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 5500.0, "feed_mm_min": 1000.0, "clamping": 2,
                    "feature_id": "outer_plate",
                    "tool": em_tool, "metadata": { "engagement": { "ap_mm": 5.0, "ae_mm": 3.0 } },
                    "moves": profile_s2_moves
                }]
            }),
            json!({
                "operation_type": "edge_break",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 6000.0, "feed_mm_min": 800.0, "clamping": 2,
                    "feature_id": "outer_plate",
                    "tool": cm_tool, "moves": eb_s2_moves
                }]
            }),
        ]
    } else {
        vec![
            json!({
                "operation_type": "face_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3000.0, "feed_mm_min": 1500.0,
                    "tool": fm_tool, "moves": face_full_moves
                }]
            }),
            pocket_op,
            drill_op,
            bore_op,
            json!({
                "operation_type": "profile_outside",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 5500.0, "feed_mm_min": 1000.0,
                    "tool": em_tool, "metadata": { "engagement": { "ap_mm": 5.0, "ae_mm": 3.0 } },
                    "moves": profile_full_moves
                }]
            }),
            json!({
                "operation_type": "edge_break",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 6000.0, "feed_mm_min": 800.0,
                    "tool": cm_tool, "moves": eb_full_moves
                }]
            }),
        ]
    }
}

#[test]
fn large_plate_two_stage_strap_clamps_native_ops_zero_raw_and_zero_collisions() {
    let bridge = large_plate_bridge();
    let state = large_plate_state(false);
    let posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis_name": "+Z",
            "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 },
            "placement": large_plate_two_stage_placement()
        }]
    });

    for (label, pre_split) in [("pre_split_milling_clamp_order", true), ("unsplit_native", false)] {
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -312.5, "x_max": 312.5, "y_min": -60.0, "y_max": 60.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": large_plate_op1_ops(pre_split)
        });
        let plan = translate_milling_program(&program, "LARGE_PLATE_2STAGE", &state, &posted, Some(&bridge))
            .unwrap_or_else(|e| panic!("{label}: translate failed: {e}"));
        let src = render_milling_clearnc(&plan);

        // Zero raw_toolpath / sampled_surface regressions!
        assert!(!src.contains("raw_toolpath"), "{label}: unexpected raw_toolpath:\n{src}");
        assert!(!src.contains("sampled_surface"), "{label}: unexpected sampled_surface:\n{src}");
        // Must have native workholding + stages + studs + parallels + native ops!
        assert!(src.contains("type: strap_clamps"), "{label}:\n{src}");
        assert!(src.contains("stages: ["), "{label}:\n{src}");
        assert!(src.contains("stud_z_top: 45mm"), "{label}:\n{src}");
        assert!(src.contains("parallels: ["), "{label}:\n{src}");
        assert!(src.contains("face_mill {"), "{label}:\n{src}");
        assert!(src.contains("pocket {"), "{label}:\n{src}");
        assert!(src.contains("profile_outside {"), "{label}:\n{src}");
        assert!(src.contains("edge_break {"), "{label}:\n{src}");
        assert!(src.contains("bore {") || src.contains("circle_mill {"), "{label}:\n{src}");

        let outcome = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "{label}: ClearNC compile failed:\nvalidation={}\nsimulation={:?}\ngv={:?}\nreplay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.simulation, outcome.gcode_verification, outcome.replay
        );
        assert_no_m17_to_m24_or_sim02(&outcome.validation, outcome.simulation.as_ref(), label, &src);
        assert!(
            outcome.gcode_verification.as_ref().is_some_and(|g| g.ok),
            "{label}: gcode_verify failed: {:?}",
            outcome.gcode_verification
        );
    }
}

#[test]
fn op2_flipped_clamped_plate_6dof_locate_datum_manual_guided_and_probed() {
    let bridge = large_plate_bridge();

    // Op 1 ops + Op 2 (-Z) clean-up drill & face mill
    let mut all_ops = large_plate_op1_ops(false);
    all_ops.push(json!({
        "operation_type": "face_mill",
        "setup_rank": 2,
        "toolpaths": [{
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, -1],
            "spindle_rpm": 3000.0,
            "feed_mm_min": 1500.0,
            "tool": {
                "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0,
                "flutes": 5, "flute_length_mm": 10.0, "reach_mm": 40.0
            },
            "moves": [
                { "type": "rapid", "position": [-260.0, -45.0, -25.0] },
                { "type": "plunge", "position": [-260.0, -45.0, -20.0] },
                { "type": "linear", "position": [260.0, -45.0, -20.0] },
                { "type": "linear", "position": [260.0, 45.0, -20.0] },
                { "type": "linear", "position": [-260.0, 45.0, -20.0] },
                { "type": "retract", "position": [-260.0, 45.0, -25.0] }
            ]
        }]
    }));
    all_ops.push(json!({
        "operation_type": "drill",
        "setup_rank": 2,
        "toolpaths": [{
            "coordinate_system": "part_mm",
            "tool_axis": [0, 0, -1],
            "spindle_rpm": 3200.0,
            "feed_mm_min": 320.0,
            "tool": {
                "catalog_id": "DR-10", "tool_type": "twist_drill", "diameter_mm": 10.0,
                "flutes": 2, "flute_length_mm": 55.0, "reach_mm": 70.0
            },
            "moves": [
                { "type": "rapid", "position": [0.0, 0.0, -25.0] },
                { "type": "plunge", "position": [0.0, 0.0, -12.0] },
                { "type": "retract", "position": [0.0, 0.0, -25.0] }
            ]
        }]
    }));

    let program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -312.5, "x_max": 312.5, "y_min": -60.0, "y_max": 60.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": all_ops
    });

    // Op 2 common_features using @workholding-engine's exact schema:
    // Op 1 through-holes (-240, -15) and (+240, +15) flip about X -> (-240, +15) and (+240, -15)!
    let op2_datum_with_cf = json!({
        "references": {
            "x": { "method": "two_holes", "surface": { "state": "machined" }, "rationale": "Widest Op 1 through-hole pair" },
            "y": { "method": "two_holes", "surface": { "state": "machined" }, "rationale": "Widest Op 1 through-hole pair" },
            "z": { "method": "parallels", "surface": { "state": "machined" }, "rationale": "Op 1 faced bottom seated on parallels" }
        },
        "common_features": {
            "holding": "clamps",
            "needs_rotation_lock": true,
            "recommended_strategy": "two_holes",
            "two_holes": {
                "a": { "id": "H1", "kind": "hole", "x_mm": -240.0, "y_mm": 15.0, "dia_mm": 10.0, "depth_mm": 20.0, "is_through": true, "threaded": false, "clear_of_clamps": true, "machined_in_setup": 0, "operation": "drill" },
                "b": { "id": "H4", "kind": "hole", "x_mm": 240.0, "y_mm": -15.0, "dia_mm": 10.0, "depth_mm": 20.0, "is_through": true, "threaded": false, "clear_of_clamps": true, "machined_in_setup": 0, "operation": "drill" },
                "spacing_mm": 480.937,
                "angle_deg": -3.576
            },
            "holes": [],
            "pockets": [],
            "machined_walls": [],
            "z_reference": { "kind": "machined_bottom_face", "coordinate_mm": -20.0, "support": "parallels", "machined_in_setup": 0 }
        }
    });

    let posted_with_cf = json!({
        "setups": [
            {
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 },
                "placement": large_plate_two_stage_placement()
            },
            {
                "work_offset": "G55",
                "tool_axis_name": "-Z",
                "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 },
                "placement": large_plate_two_stage_placement(),
                "datum": op2_datum_with_cf
            }
        ]
    });

    // --- A. Manual (default) + Guided Macro (without touch_probe) ---
    let state_no_probe = large_plate_state(false);
    let plan_no_probe = translate_milling_program(
        &program,
        "CLAMPED_OP2_MANUAL",
        &state_no_probe,
        &posted_with_cf,
        Some(&bridge),
    )
    .expect("translate clamped Op 2 without probe");
    let src_no_probe = render_milling_clearnc(&plan_no_probe);

    assert!(src_no_probe.contains("datum_tag: \"D_HOLE_A\""), "{src_no_probe}");
    assert!(src_no_probe.contains("datum_tag: \"D_HOLE_B\""), "{src_no_probe}");
    assert!(src_no_probe.contains("datum_tag: \"op1_outer_profile\""), "{src_no_probe}");
    assert!(src_no_probe.contains("datum_tag: \"D_POCKET_1\""), "{src_no_probe}");
    assert!(src_no_probe.contains("locate_datum {"), "{src_no_probe}");
    assert!(src_no_probe.contains("two_holes("), "{src_no_probe}");
    assert!(src_no_probe.contains("rotation: two_bores("), "{src_no_probe}");
    assert!(src_no_probe.contains("method: auto"), "{src_no_probe}");
    assert!(!src_no_probe.contains("probe_tool:"), "{src_no_probe}");

    // Default compile (Manual pickup mode: passes ClearNC validate + simulate + gcode_verify + D2O replay)
    let out_manual = compile_clearnc_source(
        &src_no_probe,
        Some("mitsubishi_m80"),
        None,
        Some(&plan_no_probe.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        out_manual.ok,
        "Op 2 manual compile failed:\nvalidation={}\nsimulation={:?}\ngv={:?}\nreplay={:?}\nsrc=\n{src_no_probe}",
        out_manual.validation, out_manual.simulation, out_manual.gcode_verification, out_manual.replay
    );
    assert_no_m17_to_m24_or_sim02(&out_manual.validation, out_manual.simulation.as_ref(), "op2_manual", &src_no_probe);
    assert!(
        !out_manual.referencing_plans.is_empty(),
        "expected referencing_plans populated for 6-DOF locate_datum"
    );

    // Guided macro compile (`pickup_mode: Some("auto"), has_probe: Some(false)`) via ClearNC v0.27.1
    let clearnc_opts = clearnc::CompileOptions {
        controller: Some("mitsubishi_m80".to_string()),
        ..Default::default()
    };
    let guided_res = clearnc::compile_program_with_config_and_pickup(
        &src_no_probe,
        &clearnc_opts,
        Some(false),
        Some("auto"),
    );
    assert!(
        guided_res.ok,
        "Op 2 guided_macro compile failed:\nvalidation={:?}\nsim={:?}\ngv={:?}\nsrc=\n{src_no_probe}",
        guided_res.validation, guided_res.simulation, guided_res.gcode_verification
    );
    assert!(
        guided_res.gcode_verification.as_ref().is_some_and(|g| g.ok),
        "Op 2 guided_macro gcode_verify failed: {:?}",
        guided_res.gcode_verification
    );

    // --- B. Probed (`touch_probe` mounted in tool crib) ---
    let state_with_probe = large_plate_state(true);
    let plan_probed = translate_milling_program(
        &program,
        "CLAMPED_OP2_PROBED",
        &state_with_probe,
        &posted_with_cf,
        Some(&bridge),
    )
    .expect("translate clamped Op 2 with touch_probe");
    let src_probed = render_milling_clearnc(&plan_probed);

    assert!(src_probed.contains("type: touch_probe"), "{src_probed}");
    assert!(src_probed.contains("probe_tool: t20_touch_probe_6"), "{src_probed}");
    assert!(src_probed.contains("locate_datum {"), "{src_probed}");
    assert!(src_probed.contains("method: auto"), "{src_probed}");

    // Compile in automatic probe mode (`pickup_mode: Some("auto"), has_probe: Some(true)`)
    let probed_res = clearnc::compile_program_with_config_and_pickup(
        &src_probed,
        &clearnc_opts,
        Some(true),
        Some("auto"),
    );
    assert!(
        probed_res.ok,
        "Op 2 probed compile failed:\nvalidation={:?}\nsim={:?}\ngv={:?}\nsrc=\n{src_probed}",
        probed_res.validation, probed_res.simulation, probed_res.gcode_verification
    );
    assert!(
        probed_res.gcode_verification.as_ref().is_some_and(|g| g.ok),
        "Op 2 probed gcode_verify failed: {:?}",
        probed_res.gcode_verification
    );
    let probed_nc = serde_json::to_string(&probed_res.gcode).unwrap_or_default();
    assert!(
        probed_nc.contains("G65") && probed_nc.contains("G68"),
        "expected Renishaw G65 probing + G68 coordinate rotation in probed G-code:\n{probed_nc}"
    );

    // --- C. Direct Op 1 -> Op 2 extraction WITHOUT `datum.common_features` ---
    let posted_no_cf = json!({
        "setups": [
            {
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 },
                "placement": large_plate_two_stage_placement()
            },
            {
                "work_offset": "G55",
                "tool_axis_name": "-Z",
                "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 },
                "placement": large_plate_two_stage_placement()
            }
        ]
    });
    let plan_direct = translate_milling_program(
        &program,
        "CLAMPED_OP2_DIRECT",
        &state_no_probe,
        &posted_no_cf,
        Some(&bridge),
    )
    .expect("translate clamped Op 2 direct extraction");
    let src_direct = render_milling_clearnc(&plan_direct);
    assert!(src_direct.contains("locate_datum {"), "{src_direct}");
    assert!(src_direct.contains("two_holes("), "{src_direct}");
    assert!(src_direct.contains("rotation: two_bores("), "{src_direct}");
    let out_direct = compile_clearnc_source(
        &src_direct,
        Some("mitsubishi_m80"),
        None,
        Some(&plan_direct.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        out_direct.ok,
        "Op 2 direct extraction compile failed:\nvalidation={}\nsim={:?}\ngv={:?}\nsrc=\n{src_direct}",
        out_direct.validation, out_direct.simulation, out_direct.gcode_verification
    );
}

#[test]
fn small_plate_stays_in_150mm_vise_with_clean_op2_referencing_and_oversized_unplaced_guard() {
    // 1. Small plate (96 x 58 x 20 mm) staying in real 150 mm vise with Op 2 referencing.
    //    Op 1 profiles above vise jaws (z = -14mm, 6mm grip) + drills 2 through-holes D8 at ±30mm
    //    so Op 2 cleanly locks 6 DOF without hitting CNC-M13 on the un-decked carrier tab!
    let bridge_small = ClearncMfgBridge {
        contours: vec![ClearncContour2D {
            feature_id: 1,
            kind: "outer_profile".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 14.0,
            floor_z_mm: -14.0,
            outer: rect_verts(48.0, 29.0),
            islands: vec![],
            min_corner_radius_mm: None,
        }],
        ..Default::default()
    };
    let em_tool = json!({
        "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0,
        "flutes": 4, "flute_length_mm": 28.0, "reach_mm": 40.0
    });
    let dr8_tool = json!({
        "catalog_id": "DR-8", "tool_type": "twist_drill", "diameter_mm": 8.0,
        "flutes": 2, "flute_length_mm": 45.0, "reach_mm": 60.0
    });
    let small_program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -48.0, "x_max": 48.0, "y_min": -29.0, "y_max": 29.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [
            {
                "operation_type": "profile_outside",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 7000.0, "feed_mm_min": 1200.0,
                    "tool": em_tool,
                    "metadata": { "engagement": { "ap_mm": 4.0, "ae_mm": 2.5 } },
                    "moves": [
                        { "type": "rapid", "position": [-53.0, -34.0, 5.0] },
                        { "type": "plunge", "position": [-53.0, -34.0, -14.0] },
                        { "type": "linear", "position": [53.0, -34.0, -14.0] },
                        { "type": "linear", "position": [53.0, 34.0, -14.0] },
                        { "type": "linear", "position": [-53.0, 34.0, -14.0] },
                        { "type": "linear", "position": [-53.0, -34.0, -14.0] },
                        { "type": "retract", "position": [-53.0, -34.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3600.0, "feed_mm_min": 360.0,
                    "tool": dr8_tool,
                    "moves": [
                        { "type": "rapid", "position": [-30.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [-30.0, 0.0, -22.5] },
                        { "type": "retract", "position": [-30.0, 0.0, 5.0] },
                        { "type": "rapid", "position": [30.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [30.0, 0.0, -22.5] },
                        { "type": "retract", "position": [30.0, 0.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "face_mill",
                "setup_rank": 2,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, -1],
                    "spindle_rpm": 7000.0, "feed_mm_min": 1200.0,
                    "tool": em_tool,
                    "moves": [
                        { "type": "rapid", "position": [-45.0, -24.0, -25.0] },
                        { "type": "plunge", "position": [-45.0, -24.0, -20.0] },
                        { "type": "linear", "position": [45.0, -24.0, -20.0] },
                        { "type": "linear", "position": [45.0, 24.0, -20.0] },
                        { "type": "linear", "position": [-45.0, 24.0, -20.0] },
                        { "type": "retract", "position": [-45.0, 24.0, -25.0] }
                    ]
                }]
            }
        ]
    });
    let small_state = json!({
        "magazine": {
            "mounts": {
                "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "DR-8":  { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let small_posted = json!({
        "setups": [
            {
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 96.0, "y": 58.0, "z": 20.0 },
                "placement": {
                    "holding": "vise",
                    "grip_mm": 6.0,
                    "parallels_mm": 25.0,
                    "view": { "vise": { "jaw_width_mm": 150.0, "jaw_height_mm": 45.0, "max_opening_mm": 200.0 } }
                }
            },
            {
                "work_offset": "G55",
                "tool_axis_name": "-Z",
                "stock_size_mm": { "x": 96.0, "y": 58.0, "z": 20.0 },
                "placement": {
                    "holding": "vise",
                    "grip_mm": 6.0,
                    "parallels_mm": 25.0,
                    "view": { "vise": { "jaw_width_mm": 150.0, "jaw_height_mm": 45.0, "max_opening_mm": 200.0 } }
                },
                "datum": {
                    "common_features": {
                        "holding": "vise",
                        "needs_rotation_lock": false,
                        "recommended_strategy": "machined_walls",
                        "two_holes": {
                            "a": { "id": "H1", "kind": "hole", "x_mm": -30.0, "y_mm": 0.0, "dia_mm": 8.0, "depth_mm": 20.0, "is_through": true, "threaded": false, "clear_of_clamps": true, "machined_in_setup": 0, "operation": "drill" },
                            "b": { "id": "H2", "kind": "hole", "x_mm": 30.0, "y_mm": 0.0, "dia_mm": 8.0, "depth_mm": 20.0, "is_through": true, "threaded": false, "clear_of_clamps": true, "machined_in_setup": 0, "operation": "drill" },
                            "spacing_mm": 60.0,
                            "angle_deg": 0.0
                        },
                        "holes": [],
                        "pockets": [],
                        "machined_walls": [
                            { "axis": "x", "sign": -1, "side": "left", "coordinate_mm": -48.0, "machined_in_setup": 0 },
                            { "axis": "y", "sign": 1, "side": "rear", "coordinate_mm": 29.0, "machined_in_setup": 0 }
                        ],
                        "z_reference": { "kind": "machined_bottom_face", "coordinate_mm": -20.0, "support": "parallels", "machined_in_setup": 0 }
                    }
                }
            }
        ]
    });

    let small_plan = translate_milling_program(
        &small_program,
        "SMALL_PLATE_VISE",
        &small_state,
        &small_posted,
        Some(&bridge_small),
    )
    .expect("translate small plate in 150mm vise");
    assert_eq!(small_plan.setups[0].workholding.kind, "vise");
    assert!(
        (small_plan.setups[0].workholding.vise.as_ref().unwrap().jaw_width_mm - 150.0).abs() < 1e-6
    );
    let small_src = render_milling_clearnc(&small_plan);
    assert!(small_src.contains("type: vise"), "{small_src}");
    assert!(!small_src.contains("jaw_width:"), "must not emit invalid ClearNC key jaw_width:\n{small_src}");
    assert!(small_src.contains("profile_outside {"), "{small_src}");
    assert!(small_src.contains("locate_datum {"), "{small_src}");
    assert!(small_src.contains("two_holes("), "CNC-M13 carrier-tab guard should prefer through-hole pickup:\n{small_src}");

    let small_out = compile_clearnc_source_with_config(
        &small_src,
        &ClearncCompileConfig {
            controller: Some("mitsubishi_m80".to_string()),
            tool_offsets: Some(small_plan.tool_offsets.clone()),
            ..Default::default()
        },
    );
    assert!(
        small_out.ok,
        "small vise plate compile failed:\nvalidation={}\nsim={:?}\ngv={:?}\nreplay={:?}\nsrc=\n{small_src}",
        small_out.validation, small_out.simulation, small_out.gcode_verification, small_out.replay
    );
    assert_no_m17_to_m24_or_sim02(&small_out.validation, small_out.simulation.as_ref(), "small_vise", &small_src);

    // 2. Defensive fallback guard: oversized 625x120x20 plate with NO placement provided at all
    let unplaced_program = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -312.5, "x_max": 312.5, "y_min": -60.0, "y_max": 60.0, "z_min": -20.0, "z_max": 0.0 },
        "operations": [{
            "operation_type": "drill",
            "setup_rank": 1,
            "toolpaths": [{
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "spindle_rpm": 3200.0,
                "feed_mm_min": 320.0,
                "tool": { "catalog_id": "DR-10", "tool_type": "twist_drill", "diameter_mm": 10.0, "flutes": 2, "flute_length_mm": 55.0, "reach_mm": 70.0 },
                "moves": [
                    { "type": "rapid", "position": [-120.0, 0.0, 5.0] },
                    { "type": "plunge", "position": [-120.0, 0.0, -22.0] },
                    { "type": "retract", "position": [-120.0, 0.0, 5.0] },
                    { "type": "rapid", "position": [120.0, 0.0, 5.0] },
                    { "type": "plunge", "position": [120.0, 0.0, -22.0] },
                    { "type": "retract", "position": [120.0, 0.0, 5.0] }
                ]
            }]
        }]
    });
    let unplaced_posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis_name": "+Z",
            "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 20.0 }
        }]
    });
    let unplaced_plan = translate_milling_program(
        &unplaced_program,
        "UNPLACED_LARGE_GUARD",
        &large_plate_state(false),
        &unplaced_posted,
        None,
    )
    .expect("translate oversized unplaced stock");
    assert_eq!(unplaced_plan.setups[0].workholding.kind, "strap_clamps");
    assert!(unplaced_plan.setups[0].workholding.vise.is_none());
    let unplaced_src = render_milling_clearnc(&unplaced_plan);
    assert!(unplaced_src.contains("type: strap_clamps"), "{unplaced_src}");
    assert!(unplaced_src.contains("WARNING:"), "{unplaced_src}");
    let unplaced_out = compile_clearnc_source(
        &unplaced_src,
        Some("mitsubishi_m80"),
        None,
        Some(&unplaced_plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        unplaced_out.ok,
        "oversized unplaced fallback failed:\nvalidation={}\nsim={:?}\ngv={:?}\nsrc=\n{unplaced_src}",
        unplaced_out.validation, unplaced_out.simulation, unplaced_out.gcode_verification
    );
    assert_no_m17_to_m24_or_sim02(&unplaced_out.validation, unplaced_out.simulation.as_ref(), "unplaced_guard", &unplaced_src);
}

#[test]
fn no_placement_status_guard_and_clamped_op1_partial_perimeter_extend_for_op2_6dof_locate_datum() {
    // 1. Verify `placement: {"status": "no_placement", ...}` on oversized stock triggers the
    //    2-stage strap-clamp guard instead of fabricating an imaginary giant vise.
    let no_placement_posted = json!({
        "setups": [{
            "work_offset": "G54",
            "tool_axis_name": "+Z",
            "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 24.0 },
            "placement": { "status": "no_placement", "reason": "all_clamps_obstructed" }
        }]
    });
    let simple_prog = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -312.5, "x_max": 312.5, "y_min": -60.0, "y_max": 60.0, "z_min": -24.0, "z_max": 0.0 },
        "operations": [{
            "operation_type": "drill",
            "setup_rank": 1,
            "toolpaths": [{
                "coordinate_system": "part_mm",
                "tool_axis": [0, 0, 1],
                "spindle_rpm": 3200.0,
                "feed_mm_min": 320.0,
                "tool": { "catalog_id": "DR-10", "tool_type": "twist_drill", "diameter_mm": 10.0, "flutes": 2, "flute_length_mm": 55.0, "reach_mm": 70.0 },
                "moves": [
                    { "type": "rapid", "position": [-120.0, 0.0, 5.0] },
                    { "type": "plunge", "position": [-120.0, 0.0, -25.0] },
                    { "type": "retract", "position": [-120.0, 0.0, 5.0] }
                ]
            }]
        }]
    });
    let np_plan = translate_milling_program(
        &simple_prog,
        "NO_PLACEMENT_GUARD",
        &large_plate_state(false),
        &no_placement_posted,
        None,
    )
    .expect("translate no_placement oversized plate");
    assert_eq!(np_plan.setups[0].workholding.kind, "strap_clamps");
    assert!(np_plan.setups[0].workholding.vise.is_none());
    let np_src = render_milling_clearnc(&np_plan);
    assert!(np_src.contains("type: strap_clamps"), "{np_src}");
    assert!(np_src.contains("WARNING:"), "{np_src}");
    let np_out = compile_clearnc_source(
        &np_src,
        Some("mitsubishi_m80"),
        None,
        Some(&np_plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        np_out.ok,
        "no_placement guard compile failed:\nvalidation={}\nsim={:?}\ngv={:?}\nsrc=\n{np_src}",
        np_out.validation, np_out.simulation, np_out.gcode_verification
    );
    assert_no_m17_to_m24_or_sim02(&np_out.validation, np_out.simulation.as_ref(), "no_placement_guard", &np_src);

    // 2. Real-world clamped plate with 24mm billet (2mm top + 2mm bottom alw -> 20mm part):
    //    - Op 1 (+Z, 2-stage strap clamps on 20mm inset parallels): faces 0 -> -2mm, mills
    //      partial-depth outer profile -2 -> -18mm (with 40mm flute-length end mill), and drills
    //      blind/counterbored holes stopping at -19mm (NOT through 24mm stock).
    //    - Op 2 (-Z, 2-stage strap clamps on explicit parallels): has NO Op 1 through-holes,
    //      PLUS drills a breakthrough hole right over an explicit parallel bar at y = -49mm.
    //    Verify:
    //    (a) Op 1 outer profile extends cleanly to -23.95mm (full billet wall, 0.05mm above -24mm parallels)
    //    (b) Op 2 emits 6-DOF `locate_datum` (`rect_web` + `edge_two_point` + `parallels` + `method: auto`)
    //    (c) Op 2 explicit parallel is auto-trimmed around the breakthrough hole (0 CNC-SIM02!)
    let bridge_24 = ClearncMfgBridge {
        contours: vec![ClearncContour2D {
            feature_id: 1,
            kind: "outer_profile".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, -2.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 16.0,
            floor_z_mm: -18.0,
            outer: rect_verts(312.5, 60.0),
            islands: vec![],
            min_corner_radius_mm: None,
        }],
        ..Default::default()
    };
    let fm_tool = json!({
        "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0,
        "flutes": 5, "flute_length_mm": 10.0, "reach_mm": 40.0
    });
    let em16_tool = json!({
        "catalog_id": "EM-16", "tool_type": "flat_end_mill", "diameter_mm": 16.0,
        "flutes": 4, "flute_length_mm": 40.0, "reach_mm": 55.0
    });
    let dr8_tool = json!({
        "catalog_id": "DR-8", "tool_type": "twist_drill", "diameter_mm": 8.0,
        "flutes": 2, "flute_length_mm": 50.0, "reach_mm": 65.0
    });
    let state_24 = json!({
        "safety": { "clearance_z_mm": 5.0 },
        "magazine": {
            "mounts": {
                "FM-50": { "tool_number": 1, "pocket": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                "EM-16": { "tool_number": 2, "pocket": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                "DR-8":  { "tool_number": 3, "pocket": 3, "length_offset_number": 3, "diameter_offset_number": 3 }
            }
        },
        "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
    });
    let prog_24 = json!({
        "material": "AL6061-T6",
        "stock_box": { "x_min": -312.5, "x_max": 312.5, "y_min": -60.0, "y_max": 60.0, "z_min": -24.0, "z_max": 0.0 },
        "operations": [
            {
                "operation_type": "face_mill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3000.0, "feed_mm_min": 1500.0,
                    "tool": fm_tool,
                    "moves": [
                        { "type": "rapid", "position": [-330.0, -45.0, 5.0] },
                        { "type": "plunge", "position": [-330.0, -45.0, -2.0] },
                        { "type": "linear", "position": [330.0, -45.0, -2.0] },
                        { "type": "linear", "position": [330.0, 0.0, -2.0] },
                        { "type": "linear", "position": [-330.0, 0.0, -2.0] },
                        { "type": "linear", "position": [-330.0, 45.0, -2.0] },
                        { "type": "linear", "position": [330.0, 45.0, -2.0] },
                        { "type": "retract", "position": [330.0, 45.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "profile_outside",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 5000.0, "feed_mm_min": 1100.0,
                    "tool": em16_tool,
                    "metadata": { "engagement": { "ap_mm": 6.0, "ae_mm": 3.0 } },
                    "moves": [
                        { "type": "rapid", "position": [-320.5, -68.0, 5.0] },
                        { "type": "plunge", "position": [-320.5, -68.0, -18.0] },
                        { "type": "linear", "position": [320.5, -68.0, -18.0] },
                        { "type": "linear", "position": [320.5, 68.0, -18.0] },
                        { "type": "linear", "position": [-320.5, 68.0, -18.0] },
                        { "type": "linear", "position": [-320.5, -68.0, -18.0] },
                        { "type": "retract", "position": [-320.5, -68.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 1,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3600.0, "feed_mm_min": 360.0,
                    "tool": dr8_tool,
                    "moves": [
                        { "type": "rapid", "position": [-200.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [-200.0, 0.0, -19.0] },
                        { "type": "retract", "position": [-200.0, 0.0, 5.0] },
                        { "type": "rapid", "position": [200.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [200.0, 0.0, -19.0] },
                        { "type": "retract", "position": [200.0, 0.0, 5.0] }
                    ]
                }]
            },
            {
                "operation_type": "face_mill",
                "setup_rank": 2,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, -1],
                    "spindle_rpm": 3000.0, "feed_mm_min": 1500.0,
                    "tool": fm_tool,
                    "moves": [
                        { "type": "rapid", "position": [-330.0, -45.0, -29.0] },
                        { "type": "plunge", "position": [-330.0, -45.0, -22.0] },
                        { "type": "linear", "position": [330.0, -45.0, -22.0] },
                        { "type": "linear", "position": [330.0, 45.0, -22.0] },
                        { "type": "linear", "position": [-330.0, 45.0, -22.0] },
                        { "type": "retract", "position": [-330.0, 45.0, -29.0] }
                    ]
                }]
            },
            {
                "operation_type": "drill",
                "setup_rank": 2,
                "toolpaths": [{
                    "coordinate_system": "part_mm", "tool_axis": [0, 0, -1],
                    "spindle_rpm": 3600.0, "feed_mm_min": 360.0,
                    "tool": dr8_tool,
                    // Note: in -Z setup (flipped about X), part y=+49 maps to setup y=-49 (right on par_front_s2!)
                    // and part z=0 maps to setup z=-24 (breakthrough into parallel -> must auto-split parallel!)
                    "moves": [
                        { "type": "rapid", "position": [0.0, 49.0, -29.0] },
                        { "type": "plunge", "position": [0.0, 49.0, 1.0] },
                        { "type": "retract", "position": [0.0, 49.0, -29.0] }
                    ]
                }]
            }
        ]
    });

    let mut pl24 = large_plate_two_stage_placement();
    for p in pl24["parallels"].as_array_mut().unwrap() {
        p["z_top_mm"] = json!(-24.0);
    }
    let posted_24 = json!({
        "setups": [
            {
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 24.0 },
                "placement": pl24
            },
            {
                "work_offset": "G55",
                "tool_axis_name": "-Z",
                "stock_size_mm": { "x": 625.0, "y": 120.0, "z": 24.0 },
                "placement": pl24
            }
        ]
    });

    let plan_24 = translate_milling_program(
        &prog_24,
        "CLAMPED_PARTIAL_PERIM_24MM",
        &state_24,
        &posted_24,
        Some(&bridge_24),
    )
    .expect("translate 24mm clamped plate with partial Op 1 profile");
    let src_24 = render_milling_clearnc(&plan_24);

    // Op 1 profile_outside extended to full billet depth (-23.95mm, clearing -24mm parallels)
    assert!(src_24.contains("z_bottom: -23.95mm"), "expected Op 1 profile extended to -23.95mm:\n{src_24}");
    // Op 2 emits full 6-DOF locate_datum via rect_web + edge_two_point + parallels + method: auto
    assert!(src_24.contains("locate_datum {"), "expected Op 2 locate_datum:\n{src_24}");
    assert!(src_24.contains("rect_web(datum: \"op1_outer_profile\""), "{src_24}");
    assert!(src_24.contains("rotation: edge_two_point(datum: \"op1_outer_profile\""), "{src_24}");
    assert!(src_24.contains("method: auto"), "{src_24}");

    let out_24 = compile_clearnc_source(
        &src_24,
        Some("mitsubishi_m80"),
        None,
        Some(&plan_24.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        out_24.ok,
        "24mm clamped Op 1+Op 2 compile failed:\nvalidation={}\nsim={:?}\ngv={:?}\nreplay={:?}\nsrc=\n{src_24}",
        out_24.validation, out_24.simulation, out_24.gcode_verification, out_24.replay
    );
    assert_no_m17_to_m24_or_sim02(&out_24.validation, out_24.simulation.as_ref(), "clamped_24mm_partial_perim", &src_24);
}
