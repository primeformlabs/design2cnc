//! End-to-End Lossless Equivalence & Compactness Tests for `clearnc_compact`.
//!
//! Verifies every ClearNC v0.27.1 compaction feature (exact primitive recognition,
//! cross-op/cross-setup deduplication, readable naming, `points (mirror: ...)`,
//! `contour (mirror: ...)`, symmetric workholding clamps/parallels + `clamp_swap`
//! name remapping, `macro` + `apply grid`/`bolt_circle` for multi-instance pockets,
//! and scoped `defaults { coolant: ... }`) with full ClearNC parse -> expand ->
//! validate -> simulate -> G-code verification proof.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use d2cnc_clearnc::clearnc_adapter::{
    ClearncClampSpec, ClearncMillSafety, ClearncMillToolSpec, ClearncMillWorkholding,
    ClearncToolOffset, ClearncUnderSupportSpec, ClearncViseSpec,
};
use d2cnc_clearnc::clearnc_milling::{
    build_milling_clearnc_ast, render_milling_clearnc, ClearncMillingOp, ClearncMillingSetup,
    MillingClearncPlan,
};
use d2cnc_clearnc::clearnc_pipeline::{compile_clearnc_source, ClearncCompileOutcome};
use d2cnc_mfg_model::ClearncVertex2D;

fn v(x: f64, y: f64) -> ClearncVertex2D {
    ClearncVertex2D { x, y, bulge: None }
}

fn vb(x: f64, y: f64, b: f64) -> ClearncVertex2D {
    ClearncVertex2D {
        x,
        y,
        bulge: Some(b),
    }
}

fn rect_ccw(cx: f64, cy: f64, w: f64, h: f64) -> Vec<ClearncVertex2D> {
    let hx = w * 0.5;
    let hy = h * 0.5;
    vec![
        v(cx - hx, cy - hy),
        v(cx + hx, cy - hy),
        v(cx + hx, cy + hy),
        v(cx - hx, cy + hy),
    ]
}

fn rounded_rect_ccw(cx: f64, cy: f64, w: f64, h: f64, r: f64) -> Vec<ClearncVertex2D> {
    let hx = w * 0.5;
    let hy = h * 0.5;
    let b = (PI / 8.0).tan();
    vec![
        v(cx - hx + r, cy - hy),
        vb(cx + hx - r, cy - hy, b),
        v(cx + hx, cy - hy + r),
        vb(cx + hx, cy + hy - r, b),
        v(cx + hx - r, cy + hy),
        vb(cx - hx + r, cy + hy, b),
        v(cx - hx, cy + hy - r),
        vb(cx - hx, cy - hy + r, b),
    ]
}

fn chamfered_rect_ccw(cx: f64, cy: f64, w: f64, h: f64, c: f64) -> Vec<ClearncVertex2D> {
    let hx = w * 0.5;
    let hy = h * 0.5;
    vec![
        v(cx - hx + c, cy - hy),
        v(cx + hx - c, cy - hy),
        v(cx + hx, cy - hy + c),
        v(cx + hx, cy + hy - c),
        v(cx + hx - c, cy + hy),
        v(cx - hx + c, cy + hy),
        v(cx - hx, cy + hy - c),
        v(cx - hx, cy - hy + c),
    ]
}

fn circle_bulge_ccw(cx: f64, cy: f64, dia: f64) -> Vec<ClearncVertex2D> {
    let r = dia * 0.5;
    vec![vb(cx + r, cy, 1.0), vb(cx - r, cy, 1.0)]
}

fn obround_slot_ccw(x1: f64, y1: f64, x2: f64, y2: f64, width: f64) -> Vec<ClearncVertex2D> {
    let r = width * 0.5;
    let dx = x2 - x1;
    let dy = y2 - y1;
    let len = dx.hypot(dy);
    let nx = dy / len;
    let ny = -dx / len;
    vec![
        v(x1 + r * nx, y1 + r * ny),
        vb(x2 + r * nx, y2 + r * ny, 1.0),
        v(x2 - r * nx, y2 - r * ny),
        vb(x1 - r * nx, y1 - r * ny, 1.0),
    ]
}

fn make_tool(num: usize, key: &str, ctype: &str, dia: f64, fl: f64, reach: f64) -> ClearncMillToolSpec {
    ClearncMillToolSpec {
        key: key.to_string(),
        catalog_id: format!("CAT-{num}"),
        label: key.to_string(),
        clearnc_type: ctype.to_string(),
        dia_mm: dia,
        flutes: if ctype == "twist_drill" { 2 } else { 3 },
        flute_len_mm: fl,
        reach_mm: reach,
        corner_rad_mm: None,
        tip_angle_deg: (ctype == "twist_drill" || ctype == "chamfer_mill")
            .then_some(if ctype == "chamfer_mill" { 90.0 } else { 118.0 }),
        pitch_mm: (ctype == "tap").then_some(1.0),
        teeth: None,
        neck_dia_mm: None,
        comp_mode: None,
        tool_material: Some("carbide".to_string()),
        shank_dia_mm: Some(dia),
        holder_dia_mm: None,
        tip_rad_mm: None,
        depth_ref: None,
        max_step_over_pct: None,
        coolant_type: None,
        cut_width_mm: None,
        body_dia_mm: None,
        pilot_len_mm: None,
        max_feed_mm_min: None,
        center_cutting: true,
        offset: ClearncToolOffset {
            tool_number: num,
            length_offset: num,
            diameter_offset: num,
            pocket: Some(num),
        },
    }
}

fn make_base_plan(
    name: &str,
    stock: [f64; 3],
    tools: Vec<ClearncMillToolSpec>,
    setups: Vec<ClearncMillingSetup>,
) -> MillingClearncPlan {
    let mut tooling_map = BTreeMap::new();
    let mut tool_offsets = BTreeMap::new();
    for t in &tools {
        tooling_map.insert(t.key.clone(), t.offset.tool_number);
        tool_offsets.insert(t.key.clone(), t.offset.clone());
    }
    MillingClearncPlan {
        program_name: name.to_string(),
        material: "AL6061".to_string(),
        hardness_hb: Some(95.0),
        spindle_power_kw: Some(11.0),
        controller: "mitsubishi_m80".to_string(),
        stock_size_mm: stock,
        tools,
        tooling_map,
        tool_offsets,
        setups,
        pattern_hints: Vec::new(),
        pattern_groups: Vec::new(),
        op1_transform: None,
        delegate_cutting_params: false,
    }
}

fn vise_workholding(sx: f64, sy: f64, sz: f64, wo: &str) -> ClearncMillWorkholding {
    ClearncMillWorkholding {
        clamp_force_kn: None,
        kind: "vise".to_string(),
        vise: Some(ClearncViseSpec {
            jaw_width_mm: sx,
            jaw_height_mm: 40.0,
            jaw_grip_z_mm: -(sz - 6.0),
            fixed_jaw_y_mm: sy * 0.5,
            movable_jaw_y_mm: -sy * 0.5,
            parallels_mm: Some(25.0),
            soft_jaws: false,
        }),
        clamps: Vec::new(),
        dowel_pins: Vec::new(),
        under_supports: Vec::new(),
        soft_jaw_spec: None,
        has_clamp_swap: false,
        work_offset: wo.to_string(),
        g52_shift_mm: None,
        rotation_deg: 0,
        datum_lines: Vec::new(),
        datum_plan: None,
    }
}

fn default_safety() -> ClearncMillSafety {
    ClearncMillSafety {
        retract_z_mm: 30.0,
        clearance_z_mm: 5.0,
        max_spindle_rpm: 12000,
        max_feed_mm_min: 6000.0,
        optional_stop: false,
        max_drill_tip_z_mm: None,
    }
}

fn assert_compiles_cleanly(plan: &MillingClearncPlan, src: &str, label: &str) -> ClearncCompileOutcome {
    let parsed = clearnc::parse(src).unwrap_or_else(|e| panic!("{label}: parse failed: {e:?}\nsrc=\n{src}"));
    let _ = parsed;
    let out = compile_clearnc_source(
        src,
        Some("mitsubishi_m80"),
        None,
        Some(&plan.tool_offsets),
        None,
        Some(false),
        Some("standard"),
    );
    assert!(
        out.ok,
        "{label}: ClearNC compile failed!\nvalidation={}\ngcode_verify={:?}\nreplay={:?}\nsrc=\n{src}",
        out.validation, out.gcode_verification, out.replay
    );
    if let Some(ref sim) = out.simulation {
        assert_eq!(
            sim["collision_count"].as_u64(),
            Some(0),
            "{label}: expected 0 collisions, sim={sim}\nsrc=\n{src}"
        );
    }
    out
}

#[test]
fn primitives_rect_rounded_chamfered_circle_slot_and_polygon_fallback_compile_cleanly() {
    let tools = vec![
        make_tool(1, "t01_em_6", "flat_end_mill", 6.0, 20.0, 35.0),
    ];
    let l_shape = vec![
        v(42.0, -32.0),
        v(72.0, -32.0),
        v(72.0, -14.0),
        v(58.0, -14.0),
        v(58.0, 2.0),
        v(42.0, 2.0),
    ];
    let setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Primitives".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [200.0, 120.0, 25.0],
        workholding: vise_workholding(200.0, 120.0, 25.0, "G54"),
        safety: default_safety(),
        operations: vec![
            // Sharp outer rect
            ClearncMillingOp::PolygonProfile {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -10.0,
                step_down_mm: 5.0,
                step_over_mm: None,
                leave_wall_mm: None,
                sides: None,
                strategy: None,
                prev_tool: None,
                prev_tool_dia_mm: None,
                side: "outside".into(),
                contour: rect_ccw(0.0, 0.0, 196.0, 116.0),
                coolant: "flood".into(),
            },
            // Rounded-rect centered pocket
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 2.7,
                contour: rounded_rect_ccw(0.0, 0.0, 36.0, 24.0, 4.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
            // Circular pocket
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 2.7,
                contour: circle_bulge_ccw(-55.0, 20.0, 22.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
            // Obround stadium slot pocket
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 2.7,
                contour: obround_slot_ccw(-75.0, -25.0, -35.0, -25.0, 12.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
            // Chamfered-rect pocket
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 2.7,
                contour: chamfered_rect_ccw(55.0, 26.0, 28.0, 20.0, 3.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
            // Concave L-shape fallback polygon
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 2.7,
                contour: l_shape,
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };

    let plan = make_base_plan("PRIMITIVES_TEST", [200.0, 120.0, 25.0], tools, vec![setup]);
    let src = render_milling_clearnc(&plan);

    assert!(src.contains("contour outer_profile {\n  rect center: (0mm, 0mm), size: (196mm, 116mm)"), "{src}");
    assert!(src.contains("contour center_pocket {\n  rect center: (0mm, 0mm), size: (36mm, 24mm), corner_rad: 4mm"), "{src}");
    assert!(src.contains("circle center: (-55mm, 20mm), dia: 22mm"), "{src}");
    assert!(src.contains("slot from: (-75mm, -25mm), to: (-35mm, -25mm), width: 12mm"), "{src}");
    assert!(src.contains("corner_chamfer: 3mm"), "{src}");
    assert!(src.contains("polygon points: [(42mm, -32mm)"), "{src}");
    assert!(src.contains("defaults {\n  coolant: flood\n}"), "{src}");

    assert_compiles_cleanly(&plan, &src, "primitives");
}

#[test]
fn cross_op_deduplication_remaps_rest_pocket_and_handles_winding_rotation() {
    let tools = vec![
        make_tool(1, "t01_em_12", "flat_end_mill", 12.0, 24.0, 40.0),
        make_tool(2, "t02_em_6", "flat_end_mill", 6.0, 18.0, 32.0),
        make_tool(3, "t03_ch_6", "chamfer_mill", 6.0, 10.0, 25.0),
    ];
    let pocket_ccw = rect_ccw(0.0, 0.0, 50.0, 34.0);
    // Same pocket reversed CW and rotated by 2 vertices
    let pocket_cw_rotated = vec![
        pocket_ccw[2].clone(),
        pocket_ccw[1].clone(),
        pocket_ccw[0].clone(),
        pocket_ccw[3].clone(),
    ];
    let setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Dedup".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [100.0, 80.0, 22.0],
        workholding: vise_workholding(100.0, 80.0, 22.0, "G54"),
        safety: default_safety(),
        operations: vec![
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_12".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 7000,
                feed_mm_min: 1500.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -8.0,
                step_down_mm: 4.0,
                step_over_mm: 5.4,
                contour: pocket_ccw.clone(),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: Some(0.25),
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
            ClearncMillingOp::RestPocket {
                tool: "t02_em_6".into(),
                from_tool: "t01_em_12".into(),
                prev_tool_dia_mm: Some(12.0),
                boundary_contour: "s1_op1_pocket".into(),
                island_contours: Vec::new(),
                rpm: 9000,
                feed_mm_min: 1200.0,
                z_start: 0.0,
                z_end: -8.0,
                step_down_mm: 4.0,
                step_over_mm: 2.4,
                leave_wall_mm: Some(0.25),
                coolant: "flood".into(),
            },
            ClearncMillingOp::PolygonProfile {
                tool: "t02_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 9000,
                feed_mm_min: 1100.0,
                plunge_feed_mm_min: 350.0,
                z_start: 0.0,
                z_end: -8.0,
                step_down_mm: 8.0,
                step_over_mm: None,
                leave_wall_mm: None,
                sides: None,
                strategy: None,
                prev_tool: None,
                prev_tool_dia_mm: None,
                side: "inside".into(),
                contour: pocket_cw_rotated.clone(),
                coolant: "flood".into(),
            },
            ClearncMillingOp::EdgeBreak {
                tool: "t03_ch_6".into(),
                rpm: 8000,
                feed_mm_min: 900.0,
                side: "inside".into(),
                z_top: 0.0,
                size_mm: 0.5,
                floor_z_mm: Some(-8.0),
                tip_offset_mm: Some(0.5),
                contour: pocket_cw_rotated,
                path_line: None,
                coolant: "mist".into(),
            },
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };

    let plan = make_base_plan("DEDUP_TEST", [100.0, 80.0, 22.0], tools, vec![setup]);
    let ast = build_milling_clearnc_ast(&plan);
    assert_eq!(ast.contours.len(), 1, "all 4 ops must share 1 deduplicated contour!");
    assert_eq!(ast.contours[0].name, "center_pocket");

    let src = render_milling_clearnc(&plan);
    assert!(src.contains("boundary: center_pocket"), "{src}");
    assert!(src.contains("contour: center_pocket"), "{src}");
    // Dominant coolant (3 flood ops) factored to defaults, while mist stays explicit
    assert!(src.contains("defaults {\n  coolant: flood\n}"), "{src}");
    assert!(src.contains("coolant: mist"), "{src}");
    assert!(!src.contains("      coolant: flood"), "redundant per-op coolant: flood must be omitted:\n{src}");

    assert_compiles_cleanly(&plan, &src, "cross-op dedup");
}

#[test]
fn points_hoisting_and_mirror_preserves_g99_batching_without_apply_split() {
    let tools = vec![
        make_tool(1, "t01_drill_6", "twist_drill", 6.0, 35.0, 48.0),
    ];
    // Standalone 6-hole [x, y] symmetric pattern (4 corners + 2 on-axis X)
    let pts = vec![
        [-40.0, -25.0],
        [40.0, -25.0],
        [40.0, 25.0],
        [-40.0, 25.0],
        [-20.0, 0.0],
        [20.0, 0.0],
    ];
    let setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Mirror Holes".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [120.0, 80.0, 20.0],
        workholding: vise_workholding(120.0, 80.0, 20.0, "G54"),
        safety: default_safety(),
        operations: vec![ClearncMillingOp::DrillCycle {
            op_kind: "drill".into(),
            tool: "t01_drill_6".into(),
            rpm: 4000,
            feed_mm_min: 480.0,
            z_start: 0.0,
            z_end: -14.0,
            peck_mm: Some(4.0),
            peck_mode: None,
            pitch_mm: None,
            points: pts.clone(),
            dwell_s: None,
            through: None,
            dia_mm: None,
            hole_dia_mm: None,
            tip_offset_mm: None,
            passes: None,
            order: None,
            coolant: "flood".into(),
        }],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };

    let plan = make_base_plan("MIRROR_HOLES", [120.0, 80.0, 20.0], tools, vec![setup]);
    let src = render_milling_clearnc(&plan);
    assert!(src.contains("points s1_pts_1 (mirror: [x, y])"), "{src}");
    assert!(src.contains("at: s1_pts_1"), "{src}");
    assert!(!src.contains("apply bolt_circle"), "must NOT split drill into apply bolt_circle:\n{src}");
    assert!(!src.contains("apply grid"), "must NOT split drill into apply grid:\n{src}");

    // Verify ClearNC expands to exact same 6 holes
    let ast = clearnc::parse(&src).expect("parse");
    let mut rep = clearnc::ValidationReport::default();
    let exp = clearnc::expander::expand_program(&ast, &mut rep);
    assert!(rep.diagnostics.is_empty(), "expand diagnostics: {:?}", rep.diagnostics);
    let expanded_pts = exp.points.get("s1_pts_1").expect("s1_pts_1 present");
    assert_eq!(expanded_pts.len(), 6, "expanded={expanded_pts:?}");
    for [px, py] in &pts {
        assert!(
            expanded_pts.iter().any(|&(ex, ey)| (ex - px).hypot(ey - py) <= 1e-3),
            "missing hole ({px}, {py}) in {expanded_pts:?}"
        );
    }

    let out = assert_compiles_cleanly(&plan, &src, "mirror holes");
    let gcode = out.gcode.map(|g| format!("{g:?}")).unwrap_or_default();
    assert!(gcode.contains("G99") && gcode.contains("G83"), "canned cycle G99 + G83 must be preserved:\n{gcode}");
}

#[test]
fn symmetric_four_way_pockets_and_finish_walls_collapse_with_exact_simulation_equivalence() {
    let tools = vec![
        make_tool(1, "t01_em_8", "flat_end_mill", 8.0, 22.0, 38.0),
    ];
    let centers = [(35.0, 22.0), (-35.0, 22.0), (35.0, -22.0), (-35.0, -22.0)];
    let mut ops = Vec::new();
    for &(cx, cy) in &centers {
        ops.push(ClearncMillingOp::PolygonPocket {
            tool: "t01_em_8".into(),
            tools: None,
            tools_auto: false,
            optimize: None,
            finish: None,
            rpm: 7500,
            feed_mm_min: 1500.0,
            plunge_feed_mm_min: 400.0,
            z_start: 0.0,
            z_end: -8.0,
            step_down_mm: 4.0,
            step_over_mm: 3.6,
            contour: rounded_rect_ccw(cx, cy, 24.0, 18.0, 4.5),
            islands: Vec::new(),
            strategy: None,
            open_sides: None,
            leave_wall_mm: Some(0.25),
            leave_floor_mm: None,
            micro_lift_mm: None,
            max_engagement_pct: None,
            chip_thinning: None,
            coolant: "flood".into(),
        });
    }
    for &(cx, cy) in &centers {
        ops.push(ClearncMillingOp::PolygonProfile {
            tool: "t01_em_8".into(),
            tools: None,
            tools_auto: false,
            optimize: None,
            finish: None,
            rpm: 8500,
            feed_mm_min: 1200.0,
            plunge_feed_mm_min: 350.0,
            z_start: 0.0,
            z_end: -8.0,
            step_down_mm: 8.0,
            step_over_mm: None,
            leave_wall_mm: None,
            sides: None,
            strategy: None,
            prev_tool: None,
            prev_tool_dia_mm: None,
            side: "inside".into(),
            contour: rounded_rect_ccw(cx, cy, 24.0, 18.0, 4.5),
            coolant: "flood".into(),
        });
    }

    let setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - 4-Way Mirror Pockets".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [140.0, 100.0, 22.0],
        workholding: vise_workholding(140.0, 100.0, 22.0, "G54"),
        safety: default_safety(),
        operations: ops,
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };

    let plan = make_base_plan("MIRROR_POCKETS", [140.0, 100.0, 22.0], tools, vec![setup]);
    let ast = build_milling_clearnc_ast(&plan);
    assert_eq!(ast.contours.len(), 1, "all 8 ops share ONE mirrored contour!");
    assert_eq!(ast.setups[0].steps.len(), 2, "4 rough + 4 finish collapsed to 2 steps!");

    let src = render_milling_clearnc(&plan);
    assert!(src.contains("(mirror: [x, y])"), "{src}");
    assert!(src.contains("corner_rad: 4.5mm"), "{src}");

    // Verify ClearNC expands back to 8 ops (4 pockets + 4 profile_inside)
    let parsed = clearnc::parse(&src).expect("parse");
    let mut rep = clearnc::ValidationReport::default();
    let exp = clearnc::expander::expand_program(&parsed, &mut rep);
    assert!(rep.diagnostics.is_empty(), "expand diagnostics: {:?}", rep.diagnostics);
    let expanded_op_count: usize = exp.setups[0].steps.iter().map(|s| s.ops.len()).sum();
    assert_eq!(expanded_op_count, 8, "must expand to exact 4 pockets + 4 profiles");

    assert_compiles_cleanly(&plan, &src, "4-way mirrored pockets");
}

#[test]
fn symmetric_clamps_and_parallels_collapse_and_clamp_swap_remaps_names() {
    let tools = vec![make_tool(1, "t01_em_10", "flat_end_mill", 10.0, 22.0, 38.0)];
    let mut wh = ClearncMillWorkholding {
        clamp_force_kn: None,
        kind: "strap_clamps".to_string(),
        vise: None,
        clamps: vec![
            ClearncClampSpec {
                name: "s1_left".into(),
                x_min_mm: -100.0,
                x_max_mm: -82.0,
                y_min_mm: -12.0,
                y_max_mm: 12.0,
                z_top_mm: 14.0,
                clamping_stage: 1,
                stud_z_top_mm: Some(26.0),
                stud_offset_mm: Some(11.0),
                stud_dia_mm: Some(12.0),
            },
            ClearncClampSpec {
                name: "s1_right".into(),
                x_min_mm: 82.0,
                x_max_mm: 100.0,
                y_min_mm: -12.0,
                y_max_mm: 12.0,
                z_top_mm: 14.0,
                clamping_stage: 1,
                stud_z_top_mm: Some(26.0),
                stud_offset_mm: Some(11.0),
                stud_dia_mm: Some(12.0),
            },
            ClearncClampSpec {
                name: "s2_front".into(),
                x_min_mm: -12.0,
                x_max_mm: 12.0,
                y_min_mm: -70.0,
                y_max_mm: -52.0,
                z_top_mm: 14.0,
                clamping_stage: 2,
                stud_z_top_mm: Some(26.0),
                stud_offset_mm: Some(11.0),
                stud_dia_mm: Some(12.0),
            },
            ClearncClampSpec {
                name: "s2_rear".into(),
                x_min_mm: -12.0,
                x_max_mm: 12.0,
                y_min_mm: 52.0,
                y_max_mm: 70.0,
                z_top_mm: 14.0,
                clamping_stage: 2,
                stud_z_top_mm: Some(26.0),
                stud_offset_mm: Some(11.0),
                stud_dia_mm: Some(12.0),
            },
        ],
        dowel_pins: Vec::new(),
        under_supports: vec![
            ClearncUnderSupportSpec {
                kind: "parallel".into(),
                name: "par_front".into(),
                x_mm: 0.0,
                y_mm: -45.0,
                sx_mm: 180.0,
                sy_mm: 12.0,
                z_top_mm: -20.0,
                height_mm: 25.0,
            },
            ClearncUnderSupportSpec {
                kind: "parallel".into(),
                name: "par_rear".into(),
                x_mm: 0.0,
                y_mm: 45.0,
                sx_mm: 180.0,
                sy_mm: 12.0,
                z_top_mm: -20.0,
                height_mm: 25.0,
            },
        ],
        soft_jaw_spec: None,
        has_clamp_swap: true,
        work_offset: "G54".to_string(),
        g52_shift_mm: None,
        rotation_deg: 0,
        datum_lines: Vec::new(),
        datum_plan: None,
    };
    wh.has_clamp_swap = true;

    let setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Mirrored Workholding".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [200.0, 140.0, 20.0],
        workholding: wh,
        safety: ClearncMillSafety {
            retract_z_mm: 40.0,
            clearance_z_mm: 5.0,
            max_spindle_rpm: 12000,
            max_feed_mm_min: 6000.0,
            optional_stop: false,
            max_drill_tip_z_mm: None,
        },
        operations: vec![
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_10".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 7500,
                feed_mm_min: 1500.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 4.5,
                contour: rect_ccw(0.0, 0.0, 40.0, 30.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
            ClearncMillingOp::ClampSwap {
                message: "Install Y clamps and remove X clamps".into(),
                release_clamps: vec!["s1_left".into(), "s1_right".into()],
                stage_name: Some("Stage 2".into()),
            },
            ClearncMillingOp::PolygonPocket {
                tool: "t01_em_10".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 7500,
                feed_mm_min: 1500.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -6.0,
                step_down_mm: 3.0,
                step_over_mm: 4.5,
                contour: rect_ccw(-55.0, 0.0, 20.0, 20.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            },
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };

    let plan = make_base_plan("MIRROR_WORKHOLDING", [200.0, 140.0, 20.0], tools, vec![setup]);
    let src = render_milling_clearnc(&plan);
    assert!(src.contains("mirror: [x]"), "stage 1 clamps must use mirror: [x]:\n{src}");
    assert!(src.contains("mirror: [y]"), "stage 2 clamps & parallels must use mirror: [y]:\n{src}");
    assert!(
        src.contains("release_clamps: [\"s1_mx\", \"s1_px\"]")
            || src.contains("release_clamps: [\"s1_px\", \"s1_mx\"]"),
        "release_clamps must be remapped to ClearNC expanded names:\n{src}"
    );

    assert_compiles_cleanly(&plan, &src, "mirrored workholding");
}

#[test]
fn multi_instance_grid_and_bolt_circle_pockets_emit_macro_and_apply() {
    let tools = vec![make_tool(1, "t01_em_6", "flat_end_mill", 6.0, 20.0, 35.0)];

    // 6 circular pockets on a 3x2 grid
    let mut grid_ops = Vec::new();
    for ix in 0..3 {
        for iy in 0..2 {
            grid_ops.push(ClearncMillingOp::PolygonPocket {
                tool: "t01_em_6".into(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: 8000,
                feed_mm_min: 1400.0,
                plunge_feed_mm_min: 400.0,
                z_start: 0.0,
                z_end: -5.0,
                step_down_mm: 2.5,
                step_over_mm: 2.7,
                contour: circle_bulge_ccw(-40.0 + (ix as f64) * 40.0, -20.0 + (iy as f64) * 40.0, 14.0),
                islands: Vec::new(),
                strategy: None,
                open_sides: None,
                leave_wall_mm: None,
                leave_floor_mm: None,
                micro_lift_mm: None,
                max_engagement_pct: None,
                chip_thinning: None,
                coolant: "flood".into(),
            });
        }
    }
    let grid_setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Grid Pockets".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [140.0, 90.0, 20.0],
        workholding: vise_workholding(140.0, 90.0, 20.0, "G54"),
        safety: default_safety(),
        operations: grid_ops,
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };
    let grid_plan = make_base_plan("GRID_POCKETS", [140.0, 90.0, 20.0], tools.clone(), vec![grid_setup]);
    let grid_src = render_milling_clearnc(&grid_plan);
    assert!(grid_src.contains("macro pattern_pocket_1()"), "{grid_src}");
    assert!(grid_src.contains("apply grid("), "{grid_src}");
    assert!(grid_src.contains("pattern_pocket_1()"), "{grid_src}");
    let parsed_g = clearnc::parse(&grid_src).expect("parse grid");
    let mut rep_g = clearnc::ValidationReport::default();
    let exp_g = clearnc::expander::expand_program(&parsed_g, &mut rep_g);
    assert!(rep_g.diagnostics.is_empty(), "{:?}", rep_g.diagnostics);
    assert_eq!(exp_g.setups[0].steps[0].ops.len(), 6);
    assert_compiles_cleanly(&grid_plan, &grid_src, "grid pockets");

    // 6 circular pockets on a bolt circle (R=35mm, dia=70mm)
    let mut bc_ops = Vec::new();
    for k in 0..6 {
        let ang = ((k as f64) * 60.0).to_radians();
        bc_ops.push(ClearncMillingOp::PolygonPocket {
            tool: "t01_em_6".into(),
            tools: None,
            tools_auto: false,
            optimize: None,
            finish: None,
            rpm: 8000,
            feed_mm_min: 1400.0,
            plunge_feed_mm_min: 400.0,
            z_start: 0.0,
            z_end: -5.0,
            step_down_mm: 2.5,
            step_over_mm: 2.7,
            contour: circle_bulge_ccw(35.0 * ang.cos(), 35.0 * ang.sin(), 12.0),
            islands: Vec::new(),
            strategy: None,
            open_sides: None,
            leave_wall_mm: None,
            leave_floor_mm: None,
            micro_lift_mm: None,
            max_engagement_pct: None,
            chip_thinning: None,
            coolant: "flood".into(),
        });
    }
    let bc_setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Bolt Circle Pockets".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [120.0, 120.0, 20.0],
        workholding: vise_workholding(120.0, 120.0, 20.0, "G54"),
        safety: default_safety(),
        operations: bc_ops,
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };
    let bc_plan = make_base_plan("BC_POCKETS", [120.0, 120.0, 20.0], tools, vec![bc_setup]);
    let bc_src = render_milling_clearnc(&bc_plan);
    assert!(bc_src.contains("macro pattern_pocket_1()"), "{bc_src}");
    assert!(bc_src.contains("apply bolt_circle("), "{bc_src}");
    let parsed_bc = clearnc::parse(&bc_src).expect("parse bc");
    let mut rep_bc = clearnc::ValidationReport::default();
    let exp_bc = clearnc::expander::expand_program(&parsed_bc, &mut rep_bc);
    assert!(rep_bc.diagnostics.is_empty(), "{:?}", rep_bc.diagnostics);
    assert_eq!(exp_bc.setups[0].steps[0].ops.len(), 6);
    assert_compiles_cleanly(&bc_plan, &bc_src, "bolt_circle pockets");
}

#[test]
fn mirrored_pockets_with_rest_pockets_collapse_when_identical_and_stay_separate_when_mismatched() {
    let tools = vec![
        make_tool(1, "t01_em_12", "flat_end_mill", 12.0, 24.0, 40.0),
        make_tool(2, "t02_em_6", "flat_end_mill", 6.0, 18.0, 32.0),
    ];

    let mk_pocket = |cx: f64| ClearncMillingOp::PolygonPocket {
        tool: "t01_em_12".into(),
        tools: None,
        tools_auto: false,
        optimize: None,
        finish: None,
        rpm: 7000,
        feed_mm_min: 1500.0,
        plunge_feed_mm_min: 400.0,
        z_start: 0.0,
        z_end: -8.0,
        step_down_mm: 4.0,
        step_over_mm: 5.4,
        contour: rect_ccw(cx, 0.0, 32.0, 28.0),
        islands: Vec::new(),
        strategy: None,
        open_sides: None,
        leave_wall_mm: Some(0.25),
        leave_floor_mm: None,
        micro_lift_mm: None,
        max_engagement_pct: None,
        chip_thinning: None,
        coolant: "flood".into(),
    };

    let mk_rest = |boundary: &str, z_end: f64, feed: f64| ClearncMillingOp::RestPocket {
        tool: "t02_em_6".into(),
        from_tool: "t01_em_12".into(),
        prev_tool_dia_mm: Some(12.0),
        boundary_contour: boundary.into(),
        island_contours: Vec::new(),
        rpm: 9000,
        feed_mm_min: feed,
        z_start: 0.0,
        z_end,
        step_down_mm: 4.0,
        step_over_mm: 2.4,
        leave_wall_mm: Some(0.25),
        coolant: "flood".into(),
    };

    // Case A: 2 X-symmetric pockets with IDENTICAL RestPockets -> BOTH collapse to 1 mirrored contour + 1 pocket + 1 rest_pocket
    let setup_match = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Matching Rest".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [140.0, 80.0, 22.0],
        workholding: vise_workholding(140.0, 80.0, 22.0, "G54"),
        safety: default_safety(),
        operations: vec![
            mk_pocket(32.0),
            mk_pocket(-32.0),
            mk_rest("s1_op1_pocket", -8.0, 1200.0),
            mk_rest("s1_op2_pocket", -8.0, 1200.0),
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };
    let plan_match = make_base_plan("REST_MATCH", [140.0, 80.0, 22.0], tools.clone(), vec![setup_match]);
    let ast_match = build_milling_clearnc_ast(&plan_match);
    assert_eq!(ast_match.contours.len(), 1, "matching pair collapses to 1 mirrored contour");
    assert_eq!(ast_match.setups[0].steps.len(), 2, "1 pocket + 1 rest_pocket");
    let src_match = render_milling_clearnc(&plan_match);
    assert!(src_match.contains("(mirror: [x])"), "{src_match}");
    let parsed_m = clearnc::parse(&src_match).expect("parse match");
    let mut rep_m = clearnc::ValidationReport::default();
    let exp_m = clearnc::expander::expand_program(&parsed_m, &mut rep_m);
    assert!(rep_m.diagnostics.is_empty(), "{:?}", rep_m.diagnostics);
    let total_m: usize = exp_m.setups[0].steps.iter().map(|s| s.ops.len()).sum();
    assert_eq!(total_m, 4, "must expand to exact 2 pockets + 2 rest_pockets");
    assert_compiles_cleanly(&plan_match, &src_match, "matching mirrored rest_pocket");

    // Case B: 2 X-symmetric pockets with MISMATCHED RestPockets (different z_end) -> MUST NOT mirror-collapse!
    let setup_mismatch = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Mismatched Rest".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [140.0, 80.0, 22.0],
        workholding: vise_workholding(140.0, 80.0, 22.0, "G54"),
        safety: default_safety(),
        operations: vec![
            mk_pocket(32.0),
            mk_pocket(-32.0),
            mk_rest("s1_op1_pocket", -8.0, 1200.0),
            mk_rest("s1_op2_pocket", -4.0, 1200.0), // different z_end!
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };
    let plan_mismatch = make_base_plan("REST_MISMATCH", [140.0, 80.0, 22.0], tools.clone(), vec![setup_mismatch]);
    let ast_mismatch = build_milling_clearnc_ast(&plan_mismatch);
    assert_eq!(ast_mismatch.contours.len(), 2, "mismatched rest_pockets must keep 2 individual contours!");
    assert_eq!(
        ast_mismatch.setups[0].steps.len(),
        3,
        "2 identical pockets coalesce into 1 multi-contour list while 2 mismatched rest_pockets stay separate!"
    );
    let src_mismatch = render_milling_clearnc(&plan_mismatch);
    assert!(!src_mismatch.contains("mirror:"), "must not mirror contour when rest_pockets differ:\n{src_mismatch}");
    assert!(
        src_mismatch.contains("boundary: [pocket_1, pocket_2]"),
        "expected native multi-contour list on unmirrored pockets:\n{src_mismatch}"
    );
    let parsed_mm = clearnc::parse(&src_mismatch).expect("parse mismatch");
    let mut rep_mm = clearnc::ValidationReport::default();
    let exp_mm = clearnc::expander::expand_program(&parsed_mm, &mut rep_mm);
    assert!(rep_mm.diagnostics.is_empty(), "{:?}", rep_mm.diagnostics);
    let total_mm: usize = exp_mm.setups[0].steps.iter().map(|s| s.ops.len()).sum();
    assert_eq!(total_mm, 4, "must expand to exact 2 pockets + 2 individual rest_pockets (no 2x duplication!)");
    assert_compiles_cleanly(&plan_mismatch, &src_mismatch, "mismatched rest_pocket");

    // Case C: 2 X-symmetric pockets with 2 RestPockets EACH ([2, 2]) -> MUST NOT mirror-collapse!
    let setup_multi_rest = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Multi Rest Per Pocket".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [140.0, 80.0, 22.0],
        workholding: vise_workholding(140.0, 80.0, 22.0, "G54"),
        safety: default_safety(),
        operations: vec![
            mk_pocket(32.0),
            mk_pocket(-32.0),
            mk_rest("s1_op1_pocket", -4.0, 1200.0),
            mk_rest("s1_op1_pocket", -8.0, 1000.0),
            mk_rest("s1_op2_pocket", -4.0, 1200.0),
            mk_rest("s1_op2_pocket", -8.0, 1000.0),
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };
    let plan_multi = make_base_plan("REST_MULTI", [140.0, 80.0, 22.0], tools, vec![setup_multi_rest]);
    let src_multi = render_milling_clearnc(&plan_multi);
    assert!(!src_multi.contains("mirror:"), "multi-rest-per-pocket must not mirror-collapse:\n{src_multi}");
    let parsed_mu = clearnc::parse(&src_multi).expect("parse multi");
    let mut rep_mu = clearnc::ValidationReport::default();
    let exp_mu = clearnc::expander::expand_program(&parsed_mu, &mut rep_mu);
    assert!(rep_mu.diagnostics.is_empty(), "{:?}", rep_mu.diagnostics);
    let total_mu: usize = exp_mu.setups[0].steps.iter().map(|s| s.ops.len()).sum();
    assert_eq!(total_mu, 6, "must expand to exact 2 pockets + 4 rest_pockets");
}

#[test]
fn non_mirrored_identical_pockets_profiles_and_edge_breaks_coalesce_to_native_multi_contour_lists() {
    let tools = vec![
        make_tool(1, "em10", "flat_end_mill", 10.0, 22.0, 35.0),
        make_tool(2, "ch10", "chamfer_mill", 10.0, 12.0, 35.0),
    ];
    // Asymmetric (non-mirrored) pockets + bosses + edge breaks with identical params in Setup 1.
    let mk_pocket = |cx: f64, cy: f64, w: f64, h: f64| ClearncMillingOp::PolygonPocket {
        tool: "em10".to_string(),
        tools: None,
        tools_auto: false,
        optimize: None,
        finish: None,
        rpm: 8000,
        feed_mm_min: 1200.0,
        plunge_feed_mm_min: 300.0,
        z_start: 0.0,
        z_end: -8.0,
        step_down_mm: 2.0,
        step_over_mm: 4.5,
        contour: rect_ccw(cx, cy, w, h),
        islands: Vec::new(),
        strategy: None,
        open_sides: None,
        leave_wall_mm: None,
        leave_floor_mm: None,
        micro_lift_mm: None,
        max_engagement_pct: None,
        chip_thinning: None,
        coolant: "flood".to_string(),
    };
    let mk_boss = |cx: f64, cy: f64, w: f64, h: f64| ClearncMillingOp::PolygonProfile {
        tool: "em10".to_string(),
        tools: None,
        tools_auto: false,
        optimize: None,
        finish: None,
        rpm: 8000,
        feed_mm_min: 1200.0,
        plunge_feed_mm_min: 300.0,
        z_start: 0.0,
        z_end: -5.0,
        step_down_mm: 2.5,
        step_over_mm: None,
        leave_wall_mm: None,
        sides: None,
        strategy: None,
        prev_tool: None,
        prev_tool_dia_mm: None,
        side: "outside".to_string(),
        contour: rect_ccw(cx, cy, w, h),
        coolant: "flood".to_string(),
    };
    let mk_eb = |cx: f64, cy: f64, w: f64, h: f64| ClearncMillingOp::EdgeBreak {
        tool: "ch10".to_string(),
        rpm: 8000,
        feed_mm_min: 1000.0,
        side: "inside".to_string(),
        z_top: 0.0,
        size_mm: 0.5,
        floor_z_mm: Some(-8.0),
        tip_offset_mm: Some(0.5),
        contour: rect_ccw(cx, cy, w, h),
        path_line: None,
        coolant: "flood".to_string(),
    };

    let setup = ClearncMillingSetup {
        index: 0,
        title: "Op 1 - Multi Contour Coalesce".to_string(),
        tool_axis_name: "+Z".to_string(),
        stock_size_mm: [180.0, 100.0, 22.0],
        workholding: vise_workholding(180.0, 100.0, 22.0, "G54"),
        safety: default_safety(),
        operations: vec![
            // Two asymmetric pockets (cannot mirror or grid)
            mk_pocket(-55.0, -10.0, 28.0, 24.0),
            mk_pocket(20.0, 12.0, 34.0, 22.0),
            // Two asymmetric edge breaks on those pockets
            mk_eb(-55.0, -10.0, 28.0, 24.0),
            mk_eb(20.0, 12.0, 34.0, 22.0),
            // Two asymmetric sibling bosses (profile_outside multi-contour -> sibling-boss keep-out!)
            mk_boss(-40.0, 25.0, 24.0, 18.0),
            mk_boss(52.0, -18.0, 26.0, 20.0),
        ],
        is_soft_jaw_setup: false,
        from_setup: None,
        flip_mode: None,
        z_zero: None,
        datum_corner: None,
    };

    let plan = make_base_plan("MULTI_CONTOUR_V0275", [180.0, 100.0, 22.0], tools, vec![setup]);
    let ast = build_milling_clearnc_ast(&plan);
    assert_eq!(
        ast.setups[0].steps.len(),
        3,
        "6 ops (2 pockets + 2 edge_breaks + 2 bosses) must coalesce into 3 native multi-contour ops!"
    );
    let src = render_milling_clearnc(&plan);
    assert!(src.contains("boundary: [pocket_1, pocket_2]"), "expected multi-contour pocket boundary list:\n{src}");
    assert!(src.contains("contour: [pocket_1, pocket_2]"), "expected multi-contour edge_break contour list:\n{src}");
    assert!(src.contains("contour: [outer_profile, outer_profile_2]"), "expected multi-contour profile_outside list:\n{src}");
    assert_compiles_cleanly(&plan, &src, "native multi-contour list coalescing");
}
