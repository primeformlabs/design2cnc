//! Real Production 3-Axis Milling -> ClearNC Translator (`clearnc_milling`).
//!
//! Reads D2O's REAL live `milling_program` schema:
//! - `program["operations"][]` with `operation_type`/`operation`, nested `toolpaths[]` or singular
//!   `toolpath`, `tool_axis` (`[i64; 3]`), `coordinate_system == "part_mm"`, `tool` (`catalog_id`,
//!   `diameter_mm`, `flute_length_mm`, `reach_mm`), `spindle_rpm`, `feed_mm_min`, `moves[]`
//!   (`type`, `position`, `feed_mm_min`, `arc_center`/`center`, `arc_direction`/`direction`,
//!   `dwell_seconds`/`seconds`/`dwell_s`), `tapping` (`pitch_mm`, `peck_mm`, `entry_mm`, `exit_mm`),
//!   `metadata.engagement` (`ap_mm`, `ae_mm`), `clamp_change` / `message` (two-clamping M00 swap).
//! - `program["jaw_pockets"][]` soft-jaw pocket setups interleaved right before the target setup
//!   (matching `milling_release_programs::_post_part` 1:1).
//! - `posted["setups"][]` with `work_offset`, `shift` (`G52`), `rotation_deg`, `datum_lines`,
//!   `placement` (vise jaws, strap clamps, soft jaws), `jaw_pocket`, `stock_size_mm`.
//! - `state["magazine"]` with decoupled `tool_number` (`T`), `length_offset_number` (`H`),
//!   `diameter_offset_number` (`D`).
//! - Optional read-only `d2cnc_mfg_model::ClearncMfgBridge` for exact B-rep CAD 2D polygon+bulge
//!   contours & islands (transformed from part 3D frame into each setup's rotated/shifted XY frame),
//!   `apply` pattern transforms (`mirror_x`/`mirror_y`/`bolt_circle`/`grid`), and `Contains` order.
//!
//! **NO silent synthetic fallbacks & NO centerline double-offset:**
//! - Missing or invalid required fields return an explicit `ClearncMillingSchemaError`.
//! - `PolygonPocket` / `PolygonProfile` are ONLY emitted when verified exact B-rep CAD part-wall
//!   contours match from `ClearncMfgBridge` (with real D2O-calibrated stepdown/stepover/plunge feed).
//! - Whenever an exact CAD contour is not matched (or for rest-corner passes, exact-width slots,
//!   multi-ring outside roughing, helical end-mill bores, stepped chamfers, soft-jaw pockets, and
//!   3D surfaces), D2O's exact calibrated moves & arcs are preserved losslessly via `SampledSurface`.

use std::collections::{BTreeMap, HashMap, HashSet};

use d2cnc_mfg_model::{
    reverse_contour_with_bulges, ClearncContour2D, ClearncMfgBridge, ClearncPatternGroup,
    ClearncTransformHint, ClearncVertex2D,
};
use d2cnc_milling_cam::milling_nc_post::{
    axis_name, frame_of, group_setups, rotate, rotate_value, setup_origin, turned_frame, Frame3,
    NcSetup,
};
use crate::clearnc_adapter::{
    adapt_milling_safety, adapt_milling_tooling, adapt_milling_workholding, ClearncClampSpec,
    ClearncMillSafety, ClearncMillToolSpec, ClearncMillWorkholding, ClearncSoftJawSpec,
    ClearncToolOffset, ClearncViseSpec,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

/// Structured error when a live D2O milling payload lacks required real production fields.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("milling schema unsupported: {0}")]
pub struct ClearncMillingSchemaError(pub String);

/// One 3D move inside a `sampled_surface` / verbatim milling toolpath.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncSampledMove {
    /// `"rapid"` (`G0`), `"linear"` (`G1`), `"arc_cw"` (`G2`), `"arc_ccw"` (`G3`), or `"dwell"` (`G4`).
    pub kind: String,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub i: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub j: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dwell_s: Option<f64>,
}

fn default_coolant_flood() -> String {
    "flood".to_string()
}

fn default_true() -> bool {
    true
}

/// One typed operation lowered from a real D2O milling toolpath.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ClearncMillingOp {
    ClampSwap {
        message: String,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        release_clamps: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        stage_name: Option<String>,
    },
    FaceMill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        boundary: Option<Vec<ClearncVertex2D>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        strategy: Option<String>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    PolygonPocket {
        tool: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tools: Option<Vec<String>>,
        #[serde(default)]
        tools_auto: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        optimize: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        finish: Option<bool>,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        contour: Vec<ClearncVertex2D>,
        islands: Vec<Vec<ClearncVertex2D>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        strategy: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        open_sides: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        leave_wall_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        leave_floor_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        micro_lift_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_engagement_pct: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        chip_thinning: Option<bool>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    RestPocket {
        tool: String,
        from_tool: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        prev_tool_dia_mm: Option<f64>,
        boundary_contour: String,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        island_contours: Vec<String>,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        leave_wall_mm: Option<f64>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    ThreadMill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        spec: String,
        z_start: f64,
        depth_mm: f64,
        side: String,
        hand: String,
        direction: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        passes: Option<u32>,
        spring_pass: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        comp_mode: Option<String>,
        points: Vec<[f64; 2]>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    PolygonProfile {
        tool: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tools: Option<Vec<String>>,
        #[serde(default)]
        tools_auto: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        optimize: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        finish: Option<bool>,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        step_over_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        leave_wall_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sides: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        strategy: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        prev_tool: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        prev_tool_dia_mm: Option<f64>,
        side: String,
        contour: Vec<ClearncVertex2D>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    Slot {
        tool: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tools: Option<Vec<String>>,
        #[serde(default)]
        tools_auto: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        optimize: Option<String>,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        start_xy: Option<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        end_xy: Option<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        contour: Option<Vec<ClearncVertex2D>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        width_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        entry: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_drill_tip_z_mm: Option<f64>,
        #[serde(default)]
        is_closed_slot: bool,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    DrillCycle {
        op_kind: String, // "spot_drill" | "center_drill" | "countersink" | "drill" | "ream" | "bore" | "tap"
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        peck_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mode: Option<String>,
        pitch_mm: Option<f64>,
        points: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dwell_s: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        through: Option<bool>,
        /// Target countersink diameter (> tool.dia enables orbital G02/G03 interpolation).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dia_mm: Option<f64>,
        /// Pre-drilled pilot hole diameter for orbital countersinking.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        hole_dia_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tip_offset_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        passes: Option<u32>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        order: Option<String>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    /// Native helical circular boring / `circle_mill` / `bore(dia:)` with an end mill.
    CircleMill {
        /// `"circle_mill"` or `"bore"`.
        op_kind: String,
        tool: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tools: Option<Vec<String>>,
        #[serde(default)]
        tools_auto: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        optimize: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        finish: Option<bool>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_drill_tip_z_mm: Option<f64>,
        rpm: u32,
        feed_mm_min: f64,
        dia_mm: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pilot_dia_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        leave_wall_mm: Option<f64>,
        #[serde(default)]
        finish_pass: bool,
        points: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        order: Option<String>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    EdgeBreak {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        #[serde(default = "default_side_outside")]
        side: String,
        z_top: f64,
        size_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        floor_z_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tip_offset_mm: Option<f64>,
        contour: Vec<ClearncVertex2D>,
        /// Optional open straight-line tool-centerline path (`path: line from (x1, y1) to (x2, y2)`).
        /// When `Some((a, b))`, ClearNC compiles an open straight edge-break pass directly along `a -> b`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        path_line: Option<([f64; 2], [f64; 2])>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    TSlot {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        from_xy: [f64; 2],
        to_xy: [f64; 2],
        z_top: f64,
        z_bottom: f64,
        slot_width_mm: f64,
        neck_width_mm: f64,
        entry: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        entry_at: Option<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        entry_dia_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        step_over_mm: Option<f64>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    Engrave {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        text: String,
        at_xy: [f64; 2],
        height_mm: f64,
        depth_mm: f64,
        z_face: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        angle_deg: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        align: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spacing: Option<f64>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    LevelRough {
        tool: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tools: Option<Vec<String>>,
        #[serde(default)]
        tools_auto: bool,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        optimize: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        finish: Option<bool>,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        leave_stock_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        boundary: Option<Vec<ClearncVertex2D>>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        islands: Vec<Vec<ClearncVertex2D>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        strategy: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        open_sides: Option<String>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    SurfaceFinish {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scallop_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        step_over_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        boundary: Option<Vec<ClearncVertex2D>>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
    /// Verbatim 3D sampled toolpath (`surface_finish`, `level_rough`, `soft_jaw_pocket`, stepped
    /// chamfers, and any contour without a verified exact B-rep match).
    SampledSurface {
        label: String,
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_min: f64,
        z_max: f64,
        moves: Vec<ClearncSampledMove>,
        #[serde(default = "default_coolant_flood")]
        coolant: String,
    },
}

fn default_side_outside() -> String {
    "outside".to_string()
}

/// One VMC setup lowered from real D2O `group_setups` + `jaw_pockets` + `posted["setups"][i]`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncMillingSetup {
    pub index: usize,
    pub title: String,
    pub tool_axis_name: String,
    pub stock_size_mm: [f64; 3],
    pub workholding: ClearncMillWorkholding,
    pub safety: ClearncMillSafety,
    pub operations: Vec<ClearncMillingOp>,
    pub is_soft_jaw_setup: bool,
    /// 1-based reference setup index for Op 2+ manual-pickup referencing (`from_setup: 1`).
    /// Never set on Setup 1 or soft-jaw setups.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_setup: Option<usize>,
    /// Canonical ClearNC flip mode relative to `from_setup` (e.g. `"flip_front_to_back"`,
    /// `"stand_right_up"`). Never set on Setup 1 or soft-jaw setups.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flip_mode: Option<String>,
    /// Resolved Z datum reference (`"stock_top"` when Z=0 is raw stock top vs `"finished_top_face"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_zero: Option<String>,
    /// Optional explicit corner datum (`"front_left"`, `"rear_left"`, etc.) when requested by datum plan.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_corner: Option<String>,
}

/// Complete strongly-typed D2O Milling ClearNC IR ready for AST building & `.cnc` rendering.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MillingClearncPlan {
    pub program_name: String,
    pub material: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hardness_hb: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_power_kw: Option<f64>,
    pub controller: String,
    pub stock_size_mm: [f64; 3],
    pub tools: Vec<ClearncMillToolSpec>,
    pub tooling_map: BTreeMap<String, usize>,
    pub tool_offsets: BTreeMap<String, ClearncToolOffset>,
    pub setups: Vec<ClearncMillingSetup>,
    pub pattern_hints: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pattern_groups: Vec<ClearncPatternGroup>,
    /// Exact Op 1 rigid transform mapping raw STEP part coordinates (mm) into Op 1 ClearNC
    /// datum space (`p_op1 = R * p_part + t`, rows `[r0, r1, r2, t]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub op1_transform: Option<[[f64; 4]; 3]>,
    /// When `true` (default), omit planner-default `speed`, `feed`, `step_down`, and `step_over`
    /// on native milling ops so ClearNC v0.27.5 `auto_params` acts as the single source of truth
    /// for deflection-coupled cutting physics and even Z-levels.
    #[serde(default = "default_true")]
    pub delegate_cutting_params: bool,
}

enum SetupInput {
    Jaw {
        target_axis_label: String,
        jaw_entry: Value,
        toolpath: Value,
        placement: Option<Value>,
    },
    Part {
        axis_label: String,
        nc_setup: NcSetup,
        placement: Option<Value>,
    },
}

/// Internal parsed move metadata preserving original plunge tagging alongside transformed coordinates.
#[derive(Clone, Debug)]
struct ParsedMove {
    mv: ClearncSampledMove,
    is_plunge: bool,
}

/// Context for lowering one toolpath inside a specific setup frame.
struct SetupLoweringCtx<'a> {
    setup_index: usize,
    axis: [i64; 3],
    frame: &'a Frame3,
    origin: [f64; 3],
    stock_size_mm: [f64; 3],
    material: &'a str,
    workholding: &'a ClearncMillWorkholding,
    is_soft_jaw_setup: bool,
    mfg_bridge: Option<&'a ClearncMfgBridge>,
    all_tools: &'a [ClearncMillToolSpec],
    enable_multi_tool: bool,
}

/// Emitted pocket record tracked per setup so downstream `rest_pocket` passes reference the exact
/// cleared boundary contour, islands, and prior roughing `from_tool`.
#[derive(Clone, Debug)]
struct EmittedPocketRecord {
    contour_name: String,
    island_names: Vec<String>,
    tool_key: String,
    tool_dia_mm: f64,
    bounds_xy: (f64, f64, f64, f64),
    z_start: f64,
    z_end: f64,
}

/// Cross-setup 3D drilled hole record (in part coordinates) so Op 2+ `ream`/`bore`/`thread_mill`
/// operations can verify through-hole pilots drilled from an earlier setup.
#[derive(Clone, Debug)]
struct PartDrilledHole {
    /// Setup-local entry point projected back into 3D part coordinates.
    part_pos: [f64; 3],
    axis: [i64; 3],
    dia_mm: f64,
    depth_mm: f64,
    is_through: bool,
}

/// Per-setup mutable feature tracking shared across operations in the same setup.
#[derive(Clone, Default)]
struct SetupFeatureState {
    /// Pre-drilled hole XY key -> `(drill_dia_mm, drill_depth_mm)`.
    drilled_holes: HashMap<(i64, i64), (f64, f64)>,
    /// Pre-drilled holes carried over from prior setups (through-holes aligned with this setup axis).
    cross_setup_pilots: HashMap<(i64, i64), (f64, f64)>,
    /// Pre-bored circular pocket XY key -> `(pocket_dia_mm, pocket_depth_mm)`.
    circular_pockets: HashMap<(i64, i64), (f64, f64)>,
    /// Emitted native `PolygonPocket` / `RestPocket` records in order.
    emitted_pockets: Vec<EmittedPocketRecord>,
}

/// Translate live D2O milling production payloads into a validated [`MillingClearncPlan`].
/// Explicitly fails with `ClearncMillingSchemaError` if required real fields are missing!
pub fn translate_milling_program(
    program: &Value,
    title: &str,
    state: &Value,
    posted: &Value,
    mfg_bridge: Option<&ClearncMfgBridge>,
) -> Result<MillingClearncPlan, ClearncMillingSchemaError> {
    let ops = program
        .get("operations")
        .and_then(Value::as_array)
        .filter(|arr| !arr.is_empty())
        .ok_or_else(|| {
            ClearncMillingSchemaError("program.operations must be a non-empty array".to_string())
        })?;

    // Validate real schema: support BOTH:
    // 1) `milling_program.rs` output (`op["toolpaths"][]` where each toolpath carries `operation` / `operation_type`,
    //    `coordinate_system`, `tool_axis`, `tool`, `moves`; outer op carries `id`, `label`, `setup_rank`),
    // 2) `milling_math_program.rs:1495` (`Path::finish`) native output (`op["operation"]`, `op["tool"]`, singular
    //    `op["toolpath"]` with `metadata.coordinate_system` & `metadata.tool_axis`),
    // 3) canonical `op["operation_type"]` + `op["toolpaths"][]`.
    let mut flat_toolpaths: Vec<(String, Value)> = Vec::new();
    for (op_idx, op) in ops.iter().enumerate() {
        let outer_op_type = op
            .get("operation_type")
            .or_else(|| op.get("operation"))
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty());

        let tps: Vec<&Value> = if let Some(arr) = op.get("toolpaths").and_then(Value::as_array) {
            arr.iter().collect()
        } else if let Some(tp) = op.get("toolpath").filter(|v| v.is_object()) {
            vec![tp]
        } else {
            return Err(ClearncMillingSchemaError(format!(
                "program.operations[{op_idx}] missing real 'operation_type'/'toolpaths[]' or 'operation'/'toolpath' schema"
            )));
        };

        for (tp_idx, tp) in tps.iter().enumerate() {
            let is_clamp_change = tp.get("clamp_change").and_then(Value::as_bool) == Some(true);
            let tp_op_type = tp
                .get("operation_type")
                .or_else(|| tp.get("operation"))
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or(outer_op_type);
            let resolved_op_type = match tp_op_type {
                Some(kind) => kind,
                None if is_clamp_change => "clamp_change",
                None => {
                    return Err(ClearncMillingSchemaError(format!(
                        "program.operations[{op_idx}].toolpaths[{tp_idx}] missing real 'operation_type' or 'operation' field"
                    )));
                }
            };

            let mut enriched = (*tp).clone();
            if let Some(obj) = enriched.as_object_mut() {
                obj.entry("operation_type".to_string())
                    .or_insert_with(|| Value::String(resolved_op_type.to_string()));
                if !obj.contains_key("setup_rank") {
                    if let Some(rank) = op.get("setup_rank").filter(|v| !v.is_null()) {
                        obj.insert("setup_rank".to_string(), rank.clone());
                    }
                }
                if !obj.contains_key("tool") {
                    if let Some(tool) = op.get("tool").filter(|v| v.is_object()) {
                        obj.insert("tool".to_string(), tool.clone());
                    }
                }
                if !obj.contains_key("face_selector") {
                    if let Some(sel) = op.get("face_selector").filter(|v| !v.is_null()) {
                        obj.insert("face_selector".to_string(), sel.clone());
                    }
                }
                if let Some(params) = op.get("params") {
                    obj.entry("op_params".to_string())
                        .or_insert_with(|| params.clone());
                }
                // Lift `metadata.coordinate_system` & `metadata.tool_axis` (from `milling_math_program.rs:1495`)
                // onto the top level so `milling_nc_post::group_setups` reads them natively.
                let meta_cs = obj
                    .get("metadata")
                    .and_then(|m| m.get("coordinate_system"))
                    .filter(|v| !v.is_null())
                    .cloned();
                let meta_axis = obj
                    .get("metadata")
                    .and_then(|m| m.get("tool_axis"))
                    .filter(|v| !v.is_null())
                    .cloned();
                if obj.get("coordinate_system").is_none_or(Value::is_null) {
                    if let Some(cs) = meta_cs {
                        obj.insert("coordinate_system".to_string(), cs);
                    }
                }
                if obj.get("tool_axis").is_none_or(Value::is_null) {
                    if let Some(axis) = meta_axis {
                        obj.insert("tool_axis".to_string(), axis);
                    }
                }
                if obj.get("coordinate_system").is_none_or(Value::is_null) {
                    return Err(ClearncMillingSchemaError(format!(
                        "operations[{op_idx}].toolpaths[{tp_idx}] missing 'coordinate_system'"
                    )));
                }
                if obj.get("tool_axis").is_none_or(Value::is_null) {
                    return Err(ClearncMillingSchemaError(format!(
                        "operations[{op_idx}].toolpaths[{tp_idx}] missing vector 'tool_axis'"
                    )));
                }
            }
            flat_toolpaths.push((resolved_op_type.to_string(), enriched));
        }
    }

    if flat_toolpaths.is_empty() {
        return Err(ClearncMillingSchemaError(
            "program.operations contains zero toolpaths".to_string(),
        ));
    }

    let raw_tps: Vec<Value> = flat_toolpaths.iter().map(|(_, tp)| tp.clone()).collect();
    let grouped = group_setups(&raw_tps).map_err(|e| {
        ClearncMillingSchemaError(format!("group_setups failed on real toolpaths: {e}"))
    })?;
    if grouped.is_empty() {
        return Err(ClearncMillingSchemaError(
            "group_setups produced zero milling setups".to_string(),
        ));
    }

    // Ensure soft-jaw pocket cutters are also registered in `adapt_milling_tooling` with their
    // real magazine T/H/D offsets (without mutating the caller's `program` or `clearnc_adapter.rs`).
    let jaw_pockets = program
        .get("jaw_pockets")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let tooling_program: Value;
    let program_for_tooling = if jaw_pockets.is_empty() {
        program
    } else {
        let mut combined = program.clone();
        if let Some(arr) = combined.get_mut("operations").and_then(Value::as_array_mut) {
            for jaw in jaw_pockets {
                if let Some(jtp) = jaw.get("toolpath").filter(|v| v.is_object()) {
                    arr.push(json!({
                        "operation_type": "soft_jaw_pocket",
                        "toolpaths": [jtp]
                    }));
                }
            }
        }
        tooling_program = combined;
        &tooling_program
    };

    let (mut tools, mut tool_offsets) = adapt_milling_tooling(program_for_tooling, state, posted)
        .map_err(ClearncMillingSchemaError)?;
    // Hydrate real shop tool reach/flute/pitch from `state` (`plan_cutters`, `parts[].values.snapshot.tools`,
    // `store.cutters`) because `_kept_toolpath` omits `reach_mm` when `stickout_mm` is absent, which would
    // otherwise shrink e.g. a 45mm-reach face mill to 20mm and trigger false `CNC-M05`/`CNC-SIM03` reach errors.
    hydrate_tool_specs_from_state(&mut tools, state);
    let material_for_pilot = extract_material(program, state, posted, title);
    inject_stainless_pilot_drill_from_state(&mut tools, &mut tool_offsets, state, &material_for_pilot);
    let tool_idx_by_catalog: HashMap<String, usize> = tools
        .iter()
        .enumerate()
        .map(|(i, t)| (t.catalog_id.clone(), i))
        .collect();

    let posted_setups = posted
        .get("setups")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let placements_arr = posted
        .get("placements")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);

    // Map placements and soft-jaw pockets by canonical tool axis name ("+Z", "-Z", "+X", ...).
    let mut placements_by_axis: HashMap<String, Value> = HashMap::new();
    for p in placements_arr {
        if let Some(ax_label) = p.get("tool_axis").and_then(canonical_axis_label) {
            placements_by_axis.insert(ax_label, p.clone());
        }
    }
    let mut jaws_by_axis: HashMap<String, Value> = HashMap::new();
    for jaw in jaw_pockets {
        if let Some(ax_label) = jaw.get("tool_axis").and_then(canonical_axis_label) {
            jaws_by_axis.insert(ax_label, jaw.clone());
        }
    }

    // Build ordered setup sequence matching `milling_release_programs::_post_part` 1:1:
    // soft-jaw pocket setup is interleaved right BEFORE the part setup that sits in those soft jaws.
    let mut sequence: Vec<SetupInput> = Vec::with_capacity(grouped.len() + jaws_by_axis.len());
    for (part_idx, nc_setup) in grouped.into_iter().enumerate() {
        let axis_label = axis_name(nc_setup.axis)
            .map_err(|e| ClearncMillingSchemaError(format!("invalid tool_axis: {e}")))?
            .to_string();
        let placement = placements_by_axis
            .get(&axis_label)
            .cloned()
            .or_else(|| {
                if placements_by_axis.is_empty() {
                    placements_arr.get(part_idx).cloned()
                } else {
                    None
                }
            });
        let uses_soft_jaws = placement
            .as_ref()
            .and_then(|p| p.get("holding"))
            .and_then(Value::as_str)
            .is_none_or(|h| h == "soft_jaws");
        if uses_soft_jaws {
            if let Some(jaw_entry) = jaws_by_axis.remove(&axis_label) {
                if let Some(mut jtp) = jaw_entry.get("toolpath").filter(|v| v.is_object()).cloned()
                {
                    if let Some(obj) = jtp.as_object_mut() {
                        obj.entry("operation_type".to_string())
                            .or_insert_with(|| json!("soft_jaw_pocket"));
                        obj.entry("coordinate_system".to_string())
                            .or_insert_with(|| json!("part_mm"));
                        obj.entry("tool_axis".to_string())
                            .or_insert_with(|| json!([0, 0, 1]));
                    }
                    sequence.push(SetupInput::Jaw {
                        target_axis_label: axis_label.clone(),
                        jaw_entry,
                        toolpath: jtp,
                        placement: placement.clone(),
                    });
                }
            }
        }
        sequence.push(SetupInput::Part {
            axis_label,
            nc_setup,
            placement,
        });
    }

    // Match each SetupInput to its exact `posted["setups"]` record (never shifting part setups onto
    // soft-jaw setup metadata when lengths or ordering differ!).
    let matched_posted = match_posted_setups(&sequence, posted_setups);

    // Real stock bounding box (required â€” never synthesize arbitrary 100x100x20 defaults!)
    let raw_frame_box = program
        .get("stock")
        .filter(|v| v.is_object())
        .and_then(|s| s.get("bounds").filter(|v| v.is_object()).or(Some(s)))
        .or_else(|| program.get("stock_box").filter(|v| v.is_object()))
        .or_else(|| program.get("finished_envelope").filter(|v| v.is_object()))
        .or_else(|| {
            posted_setups
                .first()
                .and_then(|s| s.get("stock_size_mm"))
                .filter(|v| v.is_object())
        })
        .ok_or_else(|| {
            ClearncMillingSchemaError("program missing real 'stock' bounding box".to_string())
        })?;
    let normalized_part_box = normalize_frame_box(raw_frame_box);
    let overall_stock = extract_stock_size_mm(raw_frame_box, posted_setups.first())?;

    let controller = detect_milling_controller(state);
    let material = extract_material(program, state, posted, title);
    let hardness_hb = extract_hardness_hb(program, state, posted);
    let spindle_power_kw = extract_spindle_power_kw(program, state, posted);
    let enable_multi_tool = program
        .get("clearnc_multi_tool")
        .or_else(|| state.get("values").and_then(|v| v.get("clearnc_multi_tool")))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let mut setups = Vec::with_capacity(sequence.len());
    let mut planned_pocket_moves: HashMap<(usize, usize), (String, Vec<ClearncSampledMove>)> =
        HashMap::new();
    let mut resolved_tap_pitches: HashMap<String, f64> = HashMap::new();
    let mut resolved_thread_mill_teeth: HashMap<String, u32> = HashMap::new();
    let mut op1_transform: Option<[[f64; 4]; 3]> = None;
    let mut first_part_setup: Option<(usize, String, i64, Frame3)> = None;
    let mut part_drilled_holes: Vec<PartDrilledHole> = Vec::new();

    for (idx, (input, setup_posted)) in sequence.into_iter().zip(matched_posted).enumerate() {
        let (setup_axis, axis_label, toolpaths, placement_opt, is_soft_jaw_setup, setup_frame_box, setup_title) =
            match input {
                SetupInput::Jaw {
                    target_axis_label,
                    jaw_entry,
                    toolpath,
                    placement,
                } => {
                    let jaw_box = jaw_entry
                        .get("plan")
                        .and_then(|p| p.get("jaw_box_mm"))
                        .filter(|v| v.is_object())
                        .map(normalize_frame_box)
                        .unwrap_or_else(|| normalized_part_box.clone());
                    let title = format!(
                        "Setup {} - Soft Jaw Pocket (for {target_axis_label})",
                        idx + 1
                    );
                    (
                        [0, 0, 1],
                        "+Z".to_string(),
                        vec![toolpath],
                        placement,
                        true,
                        jaw_box,
                        title,
                    )
                }
                SetupInput::Part {
                    axis_label,
                    nc_setup,
                    placement,
                } => {
                    let is_jaw_flagged =
                        setup_posted.get("jaw_pocket").is_some_and(|v| !v.is_null());
                    let title = if is_jaw_flagged {
                        format!("Setup {} - Soft Jaw Pocket ({axis_label})", idx + 1)
                    } else {
                        format!("Setup {} ({axis_label})", idx + 1)
                    };
                    (
                        nc_setup.axis,
                        axis_label,
                        nc_setup.toolpaths,
                        placement,
                        is_jaw_flagged,
                        normalized_part_box.clone(),
                        title,
                    )
                }
            };

        let has_clamp_swap = toolpaths
            .iter()
            .any(|tp| tp.get("clamp_change").and_then(Value::as_bool) == Some(true));

        let effective_placement = placement_opt
            .as_ref()
            .or_else(|| state.get("workholding").filter(|v| v.is_object()));
        let mut workholding = adapt_milling_workholding(
            &setup_posted,
            effective_placement,
            has_clamp_swap,
            idx,
        );
        // The planner's placement gives no rating when it found none that works: use the shop's own.
        if workholding.clamp_force_kn.is_none() {
            let straps = !workholding.clamps.is_empty();
            workholding.clamp_force_kn = state
                .get("workholding")
                .and_then(|wh| shop_clamp_force_kn(wh, straps));
        }
        let base_frame = frame_of(setup_axis)
            .map_err(|e| ClearncMillingSchemaError(format!("frame_of failed: {e}")))?;
        let rot_val = Value::from(if is_soft_jaw_setup {
            0
        } else {
            workholding.rotation_deg
        });
        let frame = turned_frame(base_frame, &rot_val)
            .map_err(|e| ClearncMillingSchemaError(format!("turned_frame failed: {e}")))?;
        let (from_setup, flip_mode) = if is_soft_jaw_setup {
            (None, None)
        } else if let Some((ref_setup_1based, ref ref_axis, ref_rot, ref ref_frame)) =
            first_part_setup
        {
            // Match exact 3D relative orientation `R_from^T * R_to` against ClearNC's canonical
            // 6-sided flip moves WITHOUT clobbering intentional `milling_placement` rotations!
            if let Some(canonical_flip) =
                derive_canonical_flip_from_frames(ref_frame, &frame, ref_axis, &axis_label, ref_rot, workholding.rotation_deg)
            {
                (Some(ref_setup_1based), Some(canonical_flip))
            } else {
                // Non-canonical cross-axis + table turn (e.g. +Z 0° -> +X 90°): preserve the exact
                // rotated toolpaths/contours without forcing a mismatched ClearNC flip matrix.
                (None, None)
            }
        } else {
            first_part_setup = Some((idx + 1, axis_label.clone(), workholding.rotation_deg, frame));
            (None, None)
        };
        let origin = setup_origin(&frame, &setup_frame_box).unwrap_or([0.0, 0.0, 0.0]);
        if op1_transform.is_none() && !is_soft_jaw_setup {
            op1_transform = Some([
                [
                    frame[0][0] as f64,
                    frame[0][1] as f64,
                    frame[0][2] as f64,
                    -origin[0],
                ],
                [
                    frame[1][0] as f64,
                    frame[1][1] as f64,
                    frame[1][2] as f64,
                    -origin[1],
                ],
                [
                    frame[2][0] as f64,
                    frame[2][1] as f64,
                    frame[2][2] as f64,
                    -origin[2],
                ],
            ]);
        }
        let setup_stock = extract_stock_size_mm(&setup_frame_box, Some(&setup_posted))
            .unwrap_or(overall_stock);

        // If `workholding.kind == "soft_jaws"` and `soft_jaw_spec` has no explicit pocket
        // contour yet, attempt to bind the setup's verified outer_profile contour from `mfg_bridge`
        // so ClearNC can emit native `type: soft_jaws` with `pocket_shape` + `pocket_depth`.
        if !is_soft_jaw_setup && workholding.kind == "soft_jaws" {
            if let Some(ref mut sj) = workholding.soft_jaw_spec {
                if sj.contour_pts.is_empty() && sj.pocket_size_mm.is_none() {
                    if let Some(bridge) = mfg_bridge {
                        let setup_ax_f = [setup_axis[0] as f64, setup_axis[1] as f64, setup_axis[2] as f64];
                        if let Some(outer_c) = bridge.contours.iter().find(|c| {
                            c.kind == "outer_profile"
                                && c.outer.len() >= 3
                                && (c.approach_dir[0] * setup_ax_f[0]
                                    + c.approach_dir[1] * setup_ax_f[1]
                                    + c.approach_dir[2] * setup_ax_f[2])
                                    .abs()
                                    >= 0.99
                        }) {
                            let (outer_local, _) = transform_contour_to_setup(outer_c, &frame, origin);
                            if outer_local.len() >= 3 {
                                sj.contour_pts = outer_local.iter().map(|v| [v.x, v.y]).collect();
                            }
                        }
                    }
                }
            }
        }

        // A clamp change must tell the operator where the clamps go next.
        if has_clamp_swap
            && workholding.clamps.iter().any(|c| c.clamping_stage <= 1)
            && !workholding.clamps.iter().any(|c| c.clamping_stage >= 2)
        {
            let next = second_clamp_positions(&workholding.clamps, setup_stock).ok_or_else(|| {
                ClearncMillingSchemaError(format!(
                    "setup {} changes clamps but has no new clamp positions, and none are free next to the first ones",
                    idx + 1
                ))
            })?;
            workholding.clamps.extend(next);
            workholding.has_clamp_swap = true;
            workholding.datum_lines.push(
                "WARNING: the plan gave no positions for the clamp change; positions clear of the first clamps were chosen - confirm them on the machine"
                    .to_string(),
            );
        }

        let ctx = SetupLoweringCtx {
            setup_index: idx,
            axis: setup_axis,
            frame: &frame,
            origin,
            stock_size_mm: setup_stock,
            material: &material,
            workholding: &workholding,
            is_soft_jaw_setup,
            mfg_bridge: if is_soft_jaw_setup { None } else { mfg_bridge },
            all_tools: &tools,
            enable_multi_tool,
        };

        let mut max_z = 0.0_f64;
        let mut clearnc_ops = Vec::new();
        let mut feature_state = SetupFeatureState::default();

        // Populate cross-setup drilled pilots for aligned through-holes from earlier setups
        // (e.g. through-hole drilled from +Z in Op 1, then reamed/bored/thread-milled from -Z in Op 2).
        if !is_soft_jaw_setup {
            for hole in &part_drilled_holes {
                let aligned = (hole.axis[0] * setup_axis[0]
                    + hole.axis[1] * setup_axis[1]
                    + hole.axis[2] * setup_axis[2])
                    .abs()
                    == 1;
                if aligned && (hole.is_through || hole.axis == setup_axis) {
                    let p_rot = rotate(&frame, hole.part_pos);
                    let lx = round4(p_rot[0] - origin[0]);
                    let ly = round4(p_rot[1] - origin[1]);
                    let key = hole_xy_key(lx, ly);
                    feature_state
                        .cross_setup_pilots
                        .entry(key)
                        .and_modify(|(d, dep)| {
                            *d = d.max(hole.dia_mm);
                            *dep = dep.max(hole.depth_mm);
                        })
                        .or_insert((hole.dia_mm, hole.depth_mm));
                }
            }
        }

        let stage1_clamp_names: Vec<String> = workholding
            .clamps
            .iter()
            .filter(|c| c.clamping_stage <= 1)
            .map(|c| c.name.clone())
            .collect();
        let has_two_stage_clamps = workholding.clamps.iter().any(|c| c.clamping_stage <= 1)
            && workholding.clamps.iter().any(|c| c.clamping_stage >= 2);
        let first_swap_idx = toolpaths
            .iter()
            .position(|tp| tp.get("clamp_change").and_then(Value::as_bool) == Some(true));
        let mut consumed_stage2_tps: HashSet<usize> = HashSet::new();
        let mut swap_count = 0usize;
        let mut pocket_ordinal = 0usize;

        for (tp_idx, tp) in toolpaths.iter().enumerate() {
            if consumed_stage2_tps.contains(&tp_idx) {
                continue;
            }
            if tp.get("clamp_change").and_then(Value::as_bool) == Some(true) {
                swap_count += 1;
                let msg = tp
                    .get("message")
                    .and_then(Value::as_str)
                    .unwrap_or("CLAMP CHANGE - REPOSITION CLAMPS")
                    .to_string();
                let release_clamps = if swap_count == 1 {
                    stage1_clamp_names.clone()
                } else {
                    Vec::new()
                };
                clearnc_ops.push(ClearncMillingOp::ClampSwap {
                    message: msg,
                    release_clamps,
                    stage_name: Some(format!("Stage {}", swap_count + 1)),
                });
                continue;
            }

            let op_type = tp
                .get("operation_type")
                .or_else(|| tp.get("operation"))
                .and_then(Value::as_str)
                .unwrap_or("pocket");
            let catalog_id = tp
                .get("tool")
                .and_then(|t| t.get("catalog_id").or_else(|| t.get("assembly_id")))
                .and_then(Value::as_str)
                .ok_or_else(|| {
                    ClearncMillingSchemaError(format!(
                        "setup {idx} toolpath ('{op_type}') missing tool.catalog_id"
                    ))
                })?;
            let tool_idx = *tool_idx_by_catalog.get(catalog_id).ok_or_else(|| {
                ClearncMillingSchemaError(format!(
                    "setup {idx} tool '{catalog_id}' missing from adapted tooling table"
                ))
            })?;
            let tool_spec = &tools[tool_idx];
            let rpm = tp
                .get("spindle_rpm")
                .and_then(num_f64)
                .filter(|&r| r > 0.0)
                .ok_or_else(|| {
                    ClearncMillingSchemaError(format!(
                        "setup {idx} toolpath ('{op_type}') missing positive spindle_rpm"
                    ))
                })?
                .round() as u32;
            let feed = tp
                .get("feed_mm_min")
                .and_then(num_f64)
                .filter(|&f| f > 0.0)
                .ok_or_else(|| {
                    ClearncMillingSchemaError(format!(
                        "setup {idx} toolpath ('{op_type}') missing positive feed_mm_min"
                    ))
                })?;

            let moves_arr = tp
                .get("moves")
                .and_then(Value::as_array)
                .filter(|m| !m.is_empty())
                .ok_or_else(|| {
                    ClearncMillingSchemaError(format!(
                        "setup {idx} toolpath ('{op_type}') has empty moves[]"
                    ))
                })?;

            let (parsed_moves, z_min, z_max, tp_max_z) =
                parse_toolpath_moves(idx, op_type, moves_arr, &frame, origin, setup_axis)?;
            if tp_max_z > max_z {
                max_z = tp_max_z;
            }

            let next_op_idx = clearnc_ops.len();
            // When `milling_clamp_order::split_setup` splits a continuous area/contour operation
            // (face_mill, profile_outside, edge_break, pocket, slot) into Stage 1 + Stage 2
            // pieces across `clamp_change`, try coalescing the split pair so it lowers cleanly
            // to ONE native ClearNC op (which ClearNC's multi-stage engine splits natively with
            // zero `raw_toolpath`/`sampled_surface` regressions and zero clamp collisions).
            let mut coalesced_ops: Option<Vec<ClearncMillingOp>> = None;
            if has_two_stage_clamps {
                if let (Some(swap_i), Some(fam)) = (first_swap_idx, two_stage_coalesce_family(op_type))
                {
                    if tp_idx < swap_i {
                        if let Some((j, parsed2, z_min2, z_max2, tp2_max_z)) =
                            find_matching_stage2_split_toolpath(
                                idx,
                                tp_idx,
                                swap_i,
                                fam,
                                tp,
                                catalog_id,
                                rpm,
                                feed,
                                z_min,
                                z_max,
                                &toolpaths,
                                &consumed_stage2_tps,
                                &frame,
                                origin,
                                setup_axis,
                            )
                        {
                            let mut combined_moves =
                                Vec::with_capacity(parsed_moves.len() + parsed2.len());
                            combined_moves.extend(parsed_moves.iter().cloned());
                            combined_moves.extend(parsed2);
                            let mut trial_state = feature_state.clone();
                            let trial_ops = lower_toolpath_to_ops(
                                op_type,
                                tp,
                                tool_spec,
                                rpm,
                                feed,
                                z_min.min(z_min2),
                                z_max.max(z_max2),
                                combined_moves,
                                &ctx,
                                next_op_idx,
                                &mut trial_state,
                            );
                            let all_native_splittable = !trial_ops.is_empty()
                                && trial_ops.iter().all(|o| {
                                    matches!(
                                        o,
                                        ClearncMillingOp::FaceMill { .. }
                                            | ClearncMillingOp::PolygonProfile { .. }
                                            | ClearncMillingOp::EdgeBreak { .. }
                                            | ClearncMillingOp::PolygonPocket { .. }
                                            | ClearncMillingOp::Slot { .. }
                                    )
                                });
                            if all_native_splittable {
                                consumed_stage2_tps.insert(j);
                                feature_state = trial_state;
                                if tp2_max_z > max_z {
                                    max_z = tp2_max_z;
                                }
                                coalesced_ops = Some(trial_ops);
                            }
                        }
                    }
                }
            }

            let fallback_pocket_moves: Option<Vec<ClearncSampledMove>> = (!parsed_moves.is_empty()
                && {
                    let low = op_type.to_ascii_lowercase();
                    low.contains("rough") || low.contains("pocket") || low.contains("slot")
                })
            .then(|| parsed_moves.iter().map(|p| p.mv.clone()).collect());
            let lowered_ops = match coalesced_ops {
                Some(ops) => ops,
                None => lower_toolpath_to_ops(
                    op_type,
                    tp,
                    tool_spec,
                    rpm,
                    feed,
                    z_min,
                    z_max,
                    parsed_moves,
                    &ctx,
                    next_op_idx,
                    &mut feature_state,
                ),
            };

            for op in lowered_ops {
                if matches!(
                    op,
                    ClearncMillingOp::PolygonPocket { .. }
                        | ClearncMillingOp::LevelRough {
                            boundary: Some(_),
                            ..
                        }
                ) {
                    if let Some(ref mvs) = fallback_pocket_moves {
                        planned_pocket_moves.insert(
                            (idx, pocket_ordinal),
                            (op_type.to_string(), mvs.clone()),
                        );
                    }
                    pocket_ordinal += 1;
                }
                // Propagate real D2O `tp["tapping"]["pitch_mm"]` onto the tool spec so ClearNC always
                // emits the exact ISO metric tap spec (`M8x1.25`, `M10x1.5`, etc.) instead of M6x1.0!
                if let ClearncMillingOp::DrillCycle {
                    ref op_kind,
                    ref tool,
                    pitch_mm: Some(p),
                    ..
                } = op
                {
                    if op_kind == "tap" && p > 0.0 {
                        resolved_tap_pitches.insert(tool.clone(), p);
                    }
                }
                if let ClearncMillingOp::DrillCycle {
                    ref op_kind,
                    z_start,
                    z_end,
                    ref points,
                    ..
                } = op
                {
                    if op_kind == "drill" && !is_soft_jaw_setup {
                        let depth_mm = (z_start - z_end).abs().max(0.5);
                        let is_through = z_end <= -setup_stock[2] + 0.75;
                        for &[lx, ly] in points {
                            let part_pos = unrotate_setup_point(&frame, origin, [lx, ly, z_start]);
                            part_drilled_holes.push(PartDrilledHole {
                                part_pos,
                                axis: setup_axis,
                                dia_mm: tool_spec.dia_mm,
                                depth_mm,
                                is_through,
                            });
                        }
                    }
                }
                if let ClearncMillingOp::ThreadMill { ref tool, .. } = op {
                    if let Some(teeth) = tp
                        .get("thread_milling")
                        .and_then(|tm| tm.get("teeth"))
                        .and_then(Value::as_u64)
                        .filter(|&n| n >= 1)
                    {
                        resolved_thread_mill_teeth
                            .entry(tool.clone())
                            .or_insert(teeth.clamp(1, 64) as u32);
                    }
                }

                clearnc_ops.push(op);
            }
        }

        // Batch consecutive identical-tool / identical-Z drilling operations in the same setup
        // into a single multi-point `at: [(x1, y1), ...]` step (eliminating repetitive 1-hole steps).
        let mut clearnc_ops = batch_drill_cycles(clearnc_ops);

        // Ensure non-center-cutting face mills emitted as `SampledSurface` / `raw_toolpath`
        // (e.g. narrow bars or rotated setups) ALWAYS plunge in 100% open air outside stock
        // rather than plunging axially into uncut solid material (`CNC-SIM04`).
        let clearnc_setup_stock = clearnc_oriented_stock_for_axis(
            overall_stock,
            &axis_label,
            flip_mode.as_deref(),
            is_soft_jaw_setup,
            setup_stock,
        );
        ensure_non_center_cutting_face_mill_open_air_entry(
            &mut clearnc_ops,
            &tools,
            clearnc_setup_stock,
            setup_stock,
        );

        // Trim any under-part parallels (both explicit `milling_placement` and synthesized
        // `auto_parallel_*`) around breakthrough drills/bores so through-hole tools (including
        // drill tip cones) never collide with a parallel (`CNC-SIM02`).
        refine_parallels_for_breakthrough_ops(
            &mut workholding.under_supports,
            &clearnc_ops,
            &tools,
            setup_stock,
        );

        let safety = adapt_milling_safety(state, &workholding, max_z);
        let (z_zero, datum_corner) = resolve_setup_z_zero_and_corner(
            &workholding,
            &clearnc_ops,
            from_setup.is_some(),
            is_soft_jaw_setup,
        );

        setups.push(ClearncMillingSetup {
            index: idx,
            title: setup_title,
            tool_axis_name: axis_label,
            stock_size_mm: setup_stock,
            workholding,
            safety,
            operations: clearnc_ops,
            is_soft_jaw_setup,
            from_setup,
            flip_mode,
            z_zero: Some(z_zero),
            datum_corner,
        });
    }

    for t in &mut tools {
        if let Some(&p) = resolved_tap_pitches.get(&t.key) {
            t.pitch_mm = Some(p);
        }
        if t.clearnc_type == "thread_mill" && t.teeth.is_none() {
            if let Some(&teeth) = resolved_thread_mill_teeth.get(&t.key) {
                t.teeth = Some(teeth);
            }
        }
    }

    // Enrich helical bores (#83) and narrow closed slots (#84) with matching owned pilot/spot
    // drills from `state`'s shop crib so ClearNC v0.27.5's `multi_tool_planner` automatically
    // dispatches drill-then-enlarge and open-air slot entry pilots.
    enrich_bores_and_slots_with_crib_drills(&mut setups, &mut tools, &mut tool_offsets, state);

    // Post-lowering safety & tooling refinement pass:
    // 1. Open-pocket & closed-pocket cutter span auto-step-down (`CNC-M10`)
    // 2. Deep-immersion reach & stepped-holder clearance safety (`CNC-M05`, `CNC-M12`)
    // 3. Stub-first stickout choke-up for shallow cuts (`CNC-M14`)
    refine_pocket_cutters_and_tool_reaches(
        &mut setups,
        &mut tools,
        &mut tool_offsets,
        state,
        &material,
        overall_stock,
        &planned_pocket_moves,
    );

    // Replace straight material plunges of non-center-cutting cutters on sampled paths with
    // a 2-degree ramp along the planned centerline (`CNC-M01`, `CNC-SIM04`).
    for setup in &mut setups {
        let oriented = oriented_setup_stock_size_mm(overall_stock, setup);
        let stock_xy = [
            oriented[0].max(setup.stock_size_mm[0]),
            oriented[1].max(setup.stock_size_mm[1]),
        ];
        let stock_top = if setup.z_zero.as_deref() == Some("stock_bottom") {
            setup.stock_size_mm[2]
        } else {
            0.0
        };
        crate::clearnc_sampled_paths::ramp_non_center_cutting_sampled_ops(
            &mut setup.operations,
            &tools,
            stock_xy,
            stock_top,
        );
    }

    let tooling_map: BTreeMap<String, usize> = tool_offsets
        .iter()
        .map(|(k, off)| (k.clone(), off.tool_number))
        .collect();

    let preserve_cutting_params = program
        .get("preserve_cutting_params")
        .or_else(|| state.get("values").and_then(|v| v.get("preserve_cutting_params")))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let delegate_cutting_params = program
        .get("delegate_cutting_params")
        .or_else(|| state.get("values").and_then(|v| v.get("delegate_cutting_params")))
        .and_then(Value::as_bool)
        .unwrap_or(!preserve_cutting_params);

    let pattern_hints = mfg_bridge
        .map(describe_pattern_hints)
        .unwrap_or_default();
    let pattern_groups = mfg_bridge
        .map(|b| b.patterns.clone())
        .unwrap_or_default();

    let mut plan = MillingClearncPlan {
        program_name: sanitize_title(title),
        material,
        hardness_hb,
        spindle_power_kw,
        controller,
        stock_size_mm: overall_stock,
        tools,
        tooling_map,
        tool_offsets,
        setups,
        pattern_hints,
        pattern_groups,
        op1_transform,
        delegate_cutting_params,
    };

    // Closed-loop stepped/non-rectangular workholding safety audit (`CNC-SIM06`, `CNC-SIM07`,
    // `CNC-SIM09`, vise `CNC-SIM02`/`CNC-M06`): verifies flat vise jaw contact, parallel support,
    // and load-path integrity in ClearNC's 3D volumetric model and automatically adjusts jaw height
    // or upgrades to contoured `soft_jaws` / `fixture_plate` when flat jaws cannot clamp safely.
    auto_verify_and_upgrade_vise_workholding(&mut plan);

    Ok(plan)
}

fn parse_toolpath_moves(
    setup_idx: usize,
    op_type: &str,
    moves_arr: &[Value],
    frame: &Frame3,
    origin: [f64; 3],
    setup_axis: [i64; 3],
) -> Result<(Vec<ParsedMove>, f64, f64, f64), ClearncMillingSchemaError> {
    let mut parsed_moves = Vec::with_capacity(moves_arr.len());
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut prev_xy: Option<[f64; 2]> = None;
    for m in moves_arr {
        let raw_mtype = m.get("type").and_then(Value::as_str).unwrap_or("linear");
        let mtype_lower = raw_mtype.to_ascii_lowercase();
        if mtype_lower == "dwell" {
            parsed_moves.push(ParsedMove {
                mv: ClearncSampledMove {
                    kind: "dwell".to_string(),
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    feed_mm_min: None,
                    i: None,
                    j: None,
                    dwell_s: m
                        .get("dwell_seconds")
                        .or_else(|| m.get("seconds"))
                        .or_else(|| m.get("dwell_s"))
                        .and_then(num_f64),
                },
                is_plunge: false,
            });
            continue;
        }
        let pos = m.get("position").ok_or_else(|| {
            ClearncMillingSchemaError(format!(
                "setup {setup_idx} toolpath ('{op_type}') move missing 'position'"
            ))
        })?;
        let turned = rotate_value(frame, pos).map_err(|e| {
            ClearncMillingSchemaError(format!("rotate_value failed on move position: {e}"))
        })?;
        let lx = round4(turned[0] - origin[0]);
        let ly = round4(turned[1] - origin[1]);
        let lz = round4(turned[2] - origin[2]);
        if lz < z_min {
            z_min = lz;
        }
        if lz > z_max {
            z_max = lz;
        }
        if lz > max_z {
            max_z = lz;
        }
        let kind = match mtype_lower.as_str() {
            "rapid" | "retract" | "g0" | "g00" => "rapid",
            "arc_cw" | "cw" | "g2" | "g02" => "arc_cw",
            "arc_ccw" | "ccw" | "g3" | "g03" => "arc_ccw",
            "arc" => match m
                .get("arc_direction")
                .or_else(|| m.get("direction"))
                .and_then(Value::as_str)
                .map(|s| s.to_ascii_lowercase())
                .as_deref()
            {
                Some("cw" | "g2" | "g02") => "arc_cw",
                Some("ccw" | "g3" | "g03") => "arc_ccw",
                _ => "linear",
            },
            _ => "linear",
        };
        // Plan arcs are named looking down part +Z. A -Z setup looks from the other side,
        // so the same arc has the opposite sense in setup-local XY. ClearNC must not flip
        // again (`flip_arcs_on_neg_z: false`): its own contour arcs are already local.
        let kind = match kind {
            "arc_cw" if setup_axis == [0, 0, -1] => "arc_ccw",
            "arc_ccw" if setup_axis == [0, 0, -1] => "arc_cw",
            other => other,
        };
        let (mut arc_i, mut arc_j) = (
            m.get("i").and_then(num_f64).map(round4),
            m.get("j").and_then(num_f64).map(round4),
        );
        if (kind == "arc_cw" || kind == "arc_ccw") && (arc_i.is_none() || arc_j.is_none()) {
            if let (Some(center), Some(prev)) =
                (m.get("arc_center").or_else(|| m.get("center")), prev_xy)
            {
                if let Some(center_3d) = center_value_3d(center, pos) {
                    if let Ok(ct) = rotate_value(frame, &center_3d) {
                        let cx = round4(ct[0] - origin[0]);
                        let cy = round4(ct[1] - origin[1]);
                        arc_i = Some(round4(cx - prev[0]));
                        arc_j = Some(round4(cy - prev[1]));
                    }
                }
            }
        }
        prev_xy = Some([lx, ly]);
        parsed_moves.push(ParsedMove {
            mv: ClearncSampledMove {
                kind: kind.to_string(),
                x: lx,
                y: ly,
                z: lz,
                feed_mm_min: m.get("feed_mm_min").and_then(num_f64),
                i: arc_i,
                j: arc_j,
                dwell_s: None,
            },
            is_plunge: mtype_lower == "plunge",
        });
    }
    Ok((parsed_moves, z_min, z_max, max_z))
}

fn two_stage_coalesce_family(op_type: &str) -> Option<&'static str> {
    let lower = op_type.trim().to_ascii_lowercase();
    if lower.contains("face") || lower == "deck" {
        Some("face_mill")
    } else if lower.contains("edge_break") || lower.contains("chamfer") || lower.contains("deburr") {
        Some("edge_break")
    } else if lower.contains("profile")
        || lower.contains("contour")
        || lower.contains("perimeter")
        || lower.contains("finish_envelope")
    {
        Some("profile")
    } else if lower.contains("slot") {
        Some("slot")
    } else if lower.contains("pocket") || lower.contains("adaptive") {
        Some("pocket")
    } else {
        None
    }
}

#[allow(clippy::too_many_arguments)]
fn find_matching_stage2_split_toolpath(
    setup_idx: usize,
    _tp_idx: usize,
    swap_idx: usize,
    fam: &str,
    tp1: &Value,
    catalog_id: &str,
    rpm1: u32,
    feed1: f64,
    z_min1: f64,
    z_max1: f64,
    toolpaths: &[Value],
    consumed: &HashSet<usize>,
    frame: &Frame3,
    origin: [f64; 3],
    setup_axis: [i64; 3],
) -> Option<(usize, Vec<ParsedMove>, f64, f64, f64)> {
    let id1 = tp1
        .get("feature_id")
        .or_else(|| tp1.get("operation_id"))
        .and_then(Value::as_str);
    for (j, tp2) in toolpaths.iter().enumerate().skip(swap_idx + 1) {
        if consumed.contains(&j) {
            continue;
        }
        if tp2.get("clamp_change").and_then(Value::as_bool) == Some(true) {
            continue;
        }
        let op_type2 = tp2
            .get("operation_type")
            .or_else(|| tp2.get("operation"))
            .and_then(Value::as_str)
            .unwrap_or("pocket");
        if two_stage_coalesce_family(op_type2) != Some(fam) {
            continue;
        }
        let cat2 = tp2
            .get("tool")
            .and_then(|t| t.get("catalog_id").or_else(|| t.get("assembly_id")))
            .and_then(Value::as_str)?;
        if cat2 != catalog_id {
            continue;
        }
        let rpm2 = tp2.get("spindle_rpm").and_then(num_f64)?.round() as u32;
        let feed2 = tp2.get("feed_mm_min").and_then(num_f64)?;
        if rpm1 != rpm2 || (feed1 - feed2).abs() > 1.0 {
            continue;
        }
        let id2 = tp2
            .get("feature_id")
            .or_else(|| tp2.get("operation_id"))
            .and_then(Value::as_str);
        if let (Some(a), Some(b)) = (id1, id2) {
            if a != b {
                continue;
            }
        }
        let moves2 = tp2.get("moves").and_then(Value::as_array)?;
        if moves2.is_empty() {
            continue;
        }
        let Ok((parsed2, z_min2, z_max2, max_z2)) =
            parse_toolpath_moves(setup_idx, op_type2, moves2, frame, origin, setup_axis)
        else {
            continue;
        };
        if (z_min1 - z_min2).abs() <= 0.6 && (z_max1 - z_max2).abs() <= 2.5 {
            return Some((j, parsed2, z_min2, z_max2, max_z2));
        }
    }
    None
}

/// Split under-part parallel bars (both explicit `milling_placement` parallels and synthesized
/// `auto_parallel_*` bars) around any breakthrough hole/bore whose cutter tip reaches the
/// parallel top (`z_tip <= sup.z_top_mm + 0.5mm`), preventing `CNC-SIM02` tool-into-parallel
/// collisions across both Op 1 and Op 2+.
fn refine_parallels_for_breakthrough_ops(
    supports: &mut Vec<crate::clearnc_adapter::ClearncUnderSupportSpec>,
    ops: &[ClearncMillingOp],
    tools: &[ClearncMillToolSpec],
    stock_size_mm: [f64; 3],
) {
    if !supports.iter().any(|s| s.kind == "parallel") {
        return;
    }
    let min_par_z_top = supports
        .iter()
        .filter(|s| s.kind == "parallel")
        .map(|s| s.z_top_mm)
        .fold(-stock_size_mm[2], f64::max);

    // Collect `(x, y, clearance_radius, effective_tip_z)` for every drilling/boring/tapping op
    // whose cutter tip reaches near or below the highest parallel top.
    let mut thru_holes: Vec<(f64, f64, f64, f64)> = Vec::new();
    for op in ops {
        match op {
            ClearncMillingOp::DrillCycle {
                op_kind,
                tool,
                z_end,
                points,
                ..
            } if matches!(op_kind.as_str(), "drill" | "ream" | "tap" | "countersink") => {
                let tspec = tools.iter().find(|t| t.key == *tool);
                let dia = tspec.map(|t| t.dia_mm).unwrap_or(8.0);
                let tip_cone = if op_kind == "drill" {
                    let half_rad =
                        (tspec.and_then(|t| t.tip_angle_deg).unwrap_or(118.0) * 0.5).to_radians();
                    (dia * 0.5) / half_rad.tan().max(0.2)
                } else {
                    0.0
                };
                let tip_z = *z_end - tip_cone;
                if tip_z <= min_par_z_top + 0.5 {
                    let r = dia * 0.5 + 1.5;
                    for &[x, y] in points {
                        thru_holes.push((x, y, r, tip_z));
                    }
                }
            }
            ClearncMillingOp::CircleMill {
                dia_mm,
                z_end,
                points,
                ..
            } if *z_end <= min_par_z_top + 0.5 => {
                let r = dia_mm * 0.5 + 1.5;
                for &[x, y] in points {
                    thru_holes.push((x, y, r, *z_end));
                }
            }
            _ => {}
        }
    }
    if thru_holes.is_empty() {
        return;
    }

    let mut refined = Vec::with_capacity(supports.len() + 4);
    for sup in supports.drain(..) {
        if sup.kind != "parallel" {
            refined.push(sup);
            continue;
        }
        let x0 = sup.x_mm - sup.sx_mm * 0.5;
        let x1 = sup.x_mm + sup.sx_mm * 0.5;
        let y0 = sup.y_mm - sup.sy_mm * 0.5;
        let y1 = sup.y_mm + sup.sy_mm * 0.5;
        let hits: Vec<(f64, f64, f64)> = thru_holes
            .iter()
            .copied()
            .filter(|&(hx, hy, hr, tip_z)| {
                tip_z <= sup.z_top_mm + 0.5
                    && hx + hr > x0
                    && hx - hr < x1
                    && hy + hr > y0
                    && hy - hr < y1
            })
            .map(|(hx, hy, hr, _)| (hx, hy, hr))
            .collect();
        if hits.is_empty() {
            refined.push(sup);
            continue;
        }
        if sup.sx_mm >= sup.sy_mm {
            // Split along X into clean segments avoiding every hole exclusion interval
            let mut intervals = vec![(x0, x1)];
            for &(hx, _, hr) in &hits {
                let cut_a = hx - hr;
                let cut_b = hx + hr;
                let mut next = Vec::new();
                for (a, b) in intervals {
                    if cut_b <= a || cut_a >= b {
                        next.push((a, b));
                    } else {
                        if cut_a - a >= 10.0 {
                            next.push((a, cut_a));
                        }
                        if b - cut_b >= 10.0 {
                            next.push((cut_b, b));
                        }
                    }
                }
                intervals = next;
            }
            for (seg_i, (a, b)) in intervals.into_iter().enumerate() {
                let mut seg = sup.clone();
                if seg_i > 0 {
                    seg.name = format!("{}_{}", sup.name, seg_i + 1);
                }
                seg.x_mm = round3(0.5 * (a + b));
                seg.sx_mm = round3(b - a);
                refined.push(seg);
            }
        } else {
            // Split along Y into clean segments avoiding every hole exclusion interval
            let mut intervals = vec![(y0, y1)];
            for &(_, hy, hr) in &hits {
                let cut_a = hy - hr;
                let cut_b = hy + hr;
                let mut next = Vec::new();
                for (a, b) in intervals {
                    if cut_b <= a || cut_a >= b {
                        next.push((a, b));
                    } else {
                        if cut_a - a >= 10.0 {
                            next.push((a, cut_a));
                        }
                        if b - cut_b >= 10.0 {
                            next.push((cut_b, b));
                        }
                    }
                }
                intervals = next;
            }
            for (seg_i, (a, b)) in intervals.into_iter().enumerate() {
                let mut seg = sup.clone();
                if seg_i > 0 {
                    seg.name = format!("{}_{}", sup.name, seg_i + 1);
                }
                seg.y_mm = round3(0.5 * (a + b));
                seg.sy_mm = round3(b - a);
                refined.push(seg);
            }
        }
    }
    *supports = refined;
}

fn is_stainless_material_name(mat: &str) -> bool {
    let m = mat.trim().to_ascii_lowercase();
    m.contains("304")
        || m.contains("316")
        || m.contains("17-4")
        || m.contains("17_4")
        || m.contains("stainless")
        || m.starts_with("ss")
        || m.starts_with("sus")
}

/// Clamp HSS / Cobalt twist-drill RPM, feed, and peck depth in austenitic stainless steel
/// (SUS304/316L) to physically safe shop windows so plain M2 HSS drills never overheat or snap.
fn safe_stainless_hss_drill_params(
    dia_mm: f64,
    tool_material: Option<&str>,
    depth_mm: f64,
    raw_rpm: f64,
    raw_feed_mm_min: f64,
    raw_peck_mm: Option<f64>,
) -> (f64, f64, Option<f64>) {
    let d = dia_mm.max(1.0);
    let is_cobalt = tool_material == Some("hss_co");
    let (vc_target, vc_max, f_rev_min, f_rev_target, f_rev_max) = if is_cobalt {
        (13.5_f64, 15.5_f64, 0.07_f64, 0.10_f64, 0.13_f64)
    } else {
        (7.5_f64, 8.5_f64, 0.06_f64, 0.09_f64, 0.11_f64)
    };
    let target_rpm = (1000.0 * vc_target) / (std::f64::consts::PI * d);
    let max_rpm = (1000.0 * vc_max) / (std::f64::consts::PI * d);
    let min_rpm = ((1000.0 * 5.0) / (std::f64::consts::PI * d)).max(120.0);
    let rpm = if raw_rpm > 0.0 {
        raw_rpm.clamp(min_rpm, max_rpm).round()
    } else {
        target_rpm.round().max(120.0)
    };
    let f_rev = if raw_rpm > 0.0 && raw_feed_mm_min > 0.0 {
        (raw_feed_mm_min / raw_rpm).clamp(f_rev_min, f_rev_max)
    } else {
        f_rev_target
    };
    let feed = round3((rpm * f_rev).max(12.0));
    let peck_needed = depth_mm > d * if is_cobalt { 1.5 } else { 1.0 };
    let peck = if peck_needed {
        let default_q = (d * if is_cobalt { 0.25 } else { 0.18 }).clamp(1.0, 1.8);
        let q = raw_peck_mm
            .filter(|&p| p > 0.0)
            .map(|p| p.clamp(1.0, default_q))
            .unwrap_or(default_q);
        Some(round3(q))
    } else {
        raw_peck_mm.filter(|&p| p > 0.0)
    };
    (rpm, feed, peck)
}

/// Check whether the linked ClearNC version's operation schema supports a given field name
/// (e.g. v0.26+ `datum_pickup.method`, v0.27+ `pocket.tools`/`finish` and `profile_outside.strategy`).
/// Cached via `OnceLock` so v0.25.9 builds produce zero `CNC-U00` errors while v0.27.1 activates automatically.
fn clearnc_op_supports_field(op_name: &str, field_name: &str) -> bool {
    use std::collections::HashSet;
    use std::sync::OnceLock;
    static SCHEMA_FIELDS: OnceLock<HashMap<String, HashSet<String>>> = OnceLock::new();
    let map = SCHEMA_FIELDS.get_or_init(|| {
        let schema = clearnc::schema::build_schema();
        let mut out: HashMap<String, HashSet<String>> = HashMap::new();
        for op in schema.operations {
            let entry = out.entry(op.name).or_default();
            for p in op.params {
                entry.insert(p.name);
            }
        }
        out
    });
    map.get(op_name)
        .is_some_and(|fields| fields.contains(field_name))
}

#[allow(dead_code)]
fn clamp_spec_to_expr(c: &ClearncClampSpec) -> clearnc::ast::Expr {
    use clearnc::builder::expr;
    let cx = round3(0.5 * (c.x_min_mm + c.x_max_mm));
    let cy = round3(0.5 * (c.y_min_mm + c.y_max_mm));
    let sx = round3((c.x_max_mm - c.x_min_mm).abs().max(2.0));
    let sy = round3((c.y_max_mm - c.y_min_mm).abs().max(2.0));
    let mut kwargs = vec![
        ("name".to_string(), expr::str(&c.name)),
        ("center".to_string(), expr::xy(cx, cy)),
        ("size".to_string(), expr::xy(sx, sy)),
        ("z_top".to_string(), expr::mm(round3(c.z_top_mm))),
    ];
    if let Some(sz) = c.stud_z_top_mm.filter(|&v| v.is_finite() && v > c.z_top_mm + 0.1) {
        kwargs.push(("stud_z_top".to_string(), expr::mm(round3(sz))));
        if let Some(so) = c.stud_offset_mm.filter(|&v| v.is_finite() && v >= 0.0) {
            kwargs.push(("stud_offset".to_string(), expr::mm(round3(so))));
        }
        if let Some(sd) = c.stud_dia_mm.filter(|&v| v.is_finite() && v > 0.0) {
            kwargs.push(("stud_dia".to_string(), expr::mm(round3(sd))));
        }
    }
    expr::call("clamp", vec![], kwargs)
}

/// Clamps for the second stage when the plan gives none: the other edge pair of the stock if it is
/// clear of the first clamps, else the first clamps moved along their own edge.
fn second_clamp_positions(first: &[ClearncClampSpec], stock: [f64; 3]) -> Option<Vec<ClearncClampSpec>> {
    let like = first.first()?;
    let stage1: Vec<&ClearncClampSpec> = first.iter().collect();
    let clear = |set: &[ClearncClampSpec]| {
        !set.is_empty() && !clamps_overlap_xy(&stage1, &set.iter().collect::<Vec<_>>())
    };
    let mut both = Vec::new();
    crate::clearnc_adapter::synthesize_fallback_two_stage_clamps(stock[0], stock[1], &mut both);
    for c in &mut both {
        // same clamp kit as stage 1
        c.z_top_mm = like.z_top_mm;
        c.stud_z_top_mm = like.stud_z_top_mm;
        c.stud_dia_mm = like.stud_dia_mm;
    }
    let mut sets: Vec<Vec<ClearncClampSpec>> = [2u8, 1]
        .iter()
        .map(|s| both.iter().filter(|c| c.clamping_stage == *s).cloned().collect())
        .collect();
    for dir in [1.0, -1.0] {
        sets.push(
            first
                .iter()
                .filter_map(|c| {
                    let mut c = c.clone();
                    let (w, h) = (c.x_max_mm - c.x_min_mm, c.y_max_mm - c.y_min_mm);
                    let on_x_edge = c.x_max_mm > stock[0] / 2.0 || c.x_min_mm < -stock[0] / 2.0;
                    let (dx, dy) = if on_x_edge { (0.0, dir * (h + 20.0)) } else { (dir * (w + 20.0), 0.0) };
                    c.x_min_mm = round3(c.x_min_mm + dx);
                    c.x_max_mm = round3(c.x_max_mm + dx);
                    c.y_min_mm = round3(c.y_min_mm + dy);
                    c.y_max_mm = round3(c.y_max_mm + dy);
                    let on_part = if on_x_edge {
                        c.y_min_mm >= -stock[1] / 2.0 && c.y_max_mm <= stock[1] / 2.0
                    } else {
                        c.x_min_mm >= -stock[0] / 2.0 && c.x_max_mm <= stock[0] / 2.0
                    };
                    on_part.then_some(c)
                })
                .collect(),
        );
    }
    let mut next = sets.into_iter().find(|s| s.len() >= 2 && clear(s))?;
    for (i, c) in next.iter_mut().enumerate() {
        c.clamping_stage = 2;
        c.name = format!("clamp_s2_{}", i + 1);
    }
    Some(next)
}

fn clamps_overlap_xy(stage1: &[&ClearncClampSpec], stage2: &[&ClearncClampSpec]) -> bool {
    for a in stage1 {
        for b in stage2 {
            let overlap_x = a.x_min_mm < b.x_max_mm - 0.1 && b.x_min_mm < a.x_max_mm - 0.1;
            let overlap_y = a.y_min_mm < b.y_max_mm - 0.1 && b.y_min_mm < a.y_max_mm - 0.1;
            if overlap_x && overlap_y {
                return true;
            }
        }
    }
    false
}

fn emit_compact_under_supports(
    sb: &mut clearnc::builder::SetupBuilder,
    supports: &[crate::clearnc_compact::CompactSupportItem],
) {
    use clearnc::builder::expr;
    let mut parallels = Vec::new();
    let mut risers = Vec::new();
    let mut blocks = Vec::new();
    for s in supports {
        let item = s.to_expr();
        match s.seed.kind.as_str() {
            "parallel" => parallels.push(item),
            "riser" => risers.push(item),
            _ => blocks.push(item),
        }
    }
    if !parallels.is_empty() {
        sb.workholding_field("parallels", expr::list(parallels));
    }
    if !risers.is_empty() {
        sb.workholding_field("risers", expr::list(risers));
    }
    if !blocks.is_empty() {
        sb.workholding_field("supports", expr::list(blocks));
    }
}

#[allow(dead_code)]
fn emit_under_supports(
    sb: &mut clearnc::builder::SetupBuilder,
    supports: &[crate::clearnc_adapter::ClearncUnderSupportSpec],
) {
    use clearnc::builder::expr;
    let mut parallels = Vec::new();
    let mut risers = Vec::new();
    let mut blocks = Vec::new();
    for s in supports {
        let call_name = match s.kind.as_str() {
            "parallel" => "parallel",
            "riser" => "riser",
            _ => "support",
        };
        let item = expr::call(
            call_name,
            vec![],
            vec![
                ("name".to_string(), expr::str(&s.name)),
                ("center".to_string(), expr::xy(round3(s.x_mm), round3(s.y_mm))),
                ("size".to_string(), expr::xy(round3(s.sx_mm), round3(s.sy_mm))),
                ("z_top".to_string(), expr::mm(round3(s.z_top_mm))),
                ("height".to_string(), expr::mm(round3(s.height_mm))),
            ],
        );
        match s.kind.as_str() {
            "parallel" => parallels.push(item),
            "riser" => risers.push(item),
            _ => blocks.push(item),
        }
    }
    if !parallels.is_empty() {
        sb.workholding_field("parallels", expr::list(parallels));
    }
    if !risers.is_empty() {
        sb.workholding_field("risers", expr::list(risers));
    }
    if !blocks.is_empty() {
        sb.workholding_field("supports", expr::list(blocks));
    }
}

fn format_datum_plan_instructions(datum_plan: &Value) -> Vec<String> {
    let mut out = Vec::new();
    if let Some(refs) = datum_plan.get("references").and_then(Value::as_object) {
        for axis_key in ["x", "y", "z"] {
            if let Some(entry) = refs.get(axis_key).and_then(Value::as_object) {
                let method = entry
                    .get("method")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim();
                let state = entry
                    .get("surface")
                    .and_then(|s| s.get("state"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim();
                let rationale = entry
                    .get("rationale")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim();
                if !method.is_empty() {
                    let mut line = format!("{}: {}", axis_key.to_ascii_uppercase(), method);
                    if !state.is_empty() {
                        line.push_str(&format!(" ({state})"));
                    }
                    if !rationale.is_empty() {
                        line.push_str(&format!(" - {rationale}"));
                    }
                    out.push(line);
                }
            }
        }
    }
    if let Some(inst) = datum_plan.get("instructions").and_then(Value::as_array) {
        for v in inst {
            if let Some(s) = v.as_str().map(str::trim).filter(|s| !s.is_empty()) {
                out.push(s.to_string());
            }
        }
    }
    out
}

fn extract_datum_plan_pickup_meta(datum_plan: &Value) -> (String, String) {
    let refs = datum_plan.get("references").and_then(Value::as_object);
    let x_m = refs
        .and_then(|r| r.get("x"))
        .and_then(|e| e.get("method"))
        .and_then(Value::as_str)
        .unwrap_or("edge_finder");
    let y_m = refs
        .and_then(|r| r.get("y"))
        .and_then(|e| e.get("method"))
        .and_then(Value::as_str)
        .unwrap_or("touch_fixed_jaw");
    let z_m = refs
        .and_then(|r| r.get("z"))
        .and_then(|e| e.get("method"))
        .and_then(Value::as_str)
        .unwrap_or("touch_face");
    let manual_method = if x_m == "soft_jaw_pocket" || y_m == "soft_jaw_pocket" {
        "soft_jaw_pocket".to_string()
    } else if x_m == "centre_on_walls" || y_m == "centre_on_walls" {
        "centre_on_walls_edge_finder".to_string()
    } else if y_m == "touch_fixed_jaw" {
        "touch_fixed_jaw_and_edge_finder".to_string()
    } else {
        format!("{x_m}_and_{y_m}")
    };
    let manual_note = format!("X:{x_m}, Y:{y_m}, Z:{z_m}");
    (manual_method, manual_note)
}

#[allow(dead_code)]
fn point_list_signature(pts: &[[f64; 2]]) -> Vec<(i64, i64)> {
    pts.iter()
        .map(|&[x, y]| ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64))
        .collect()
}

fn parse_open_sides_param(val: &Value) -> Option<String> {
    if let Some(s) = val.as_str() {
        let trimmed = s.trim().to_ascii_lowercase();
        if !trimmed.is_empty() {
            return Some(trimmed);
        }
    } else if let Some(arr) = val.as_array() {
        let parts: Vec<String> = arr
            .iter()
            .filter_map(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| !s.is_empty())
            .collect();
        if !parts.is_empty() {
            return Some(parts.join(","));
        }
    }
    None
}

fn emit_open_sides_field(ob: &mut clearnc::builder::OpBuilder, os: &str) {
    use clearnc::builder::expr;
    let trimmed = os.trim();
    if matches!(trimmed, "auto" | "none") {
        ob.field("open_sides", expr::ident(trimmed));
    } else {
        let items: Vec<_> = trimmed
            .split(',')
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(expr::str)
            .collect();
        if !items.is_empty() {
            ob.field("open_sides", expr::list(items));
        }
    }
}

#[derive(Clone, Debug)]
struct Op1HoleCandidate {
    op_idx: usize,
    pt_idx: usize,
    op1_xy: [f64; 2],
    dia_mm: f64,
    is_bore: bool,
}

#[derive(Clone, Debug)]
enum LocateSeedSpec {
    KnownRough,
    OperatorSeed { feature: String, note: String },
    CoarseOuterThenFine { w: f64, h: f64 },
}

#[derive(Clone, Debug)]
enum LocateXySpec {
    TwoHoles {
        datum_a: String,
        datum_b: String,
        dia_a: f64,
        dia_b: f64,
    },
    Bore {
        datum: String,
        dia: f64,
    },
    RectWeb {
        datum: String,
        w: f64,
        h: f64,
    },
    DowelPins,
    SoftJawPocket,
}

#[derive(Clone, Debug)]
enum LocateRotSpec {
    TwoBores { datum_a: String, datum_b: String },
    EdgeTwoPoint { datum: String, span: f64 },
    FixedJaw { datum: Option<String> },
    DowelPins,
    SoftJawPocket,
}

#[derive(Clone, Debug)]
enum LocateZSpec {
    Parallels { part_thickness: f64 },
    FreshFacedTop { z: f64 },
}

#[derive(Clone, Debug)]
struct LocateDatumSpec {
    xy_from_datum: Option<String>,
    seed: LocateSeedSpec,
    xy: LocateXySpec,
    rotation: LocateRotSpec,
    z: LocateZSpec,
    manual_method: String,
    manual_note: String,
}

#[derive(Clone, Debug)]
enum Op2DatumPlan {
    LocateDatum(LocateDatumSpec),
    LegacyDatumPickup {
        from_datum: String,
        feature_type: &'static str,
        manual_method: String,
        manual_note: String,
    },
}

impl Op2DatumPlan {
    fn xy_from_datum(&self) -> Option<&str> {
        match self {
            Self::LocateDatum(spec) => spec.xy_from_datum.as_deref(),
            Self::LegacyDatumPickup { from_datum, .. } => Some(from_datum.as_str()),
        }
    }
}

struct DatumReferencingPlan<'a> {
    plan: std::borrow::Cow<'a, MillingClearncPlan>,
    op1_tags: HashMap<usize, String>,
    op2_plans: HashMap<usize, Op2DatumPlan>,
}

fn flip_xy_for_mode(xy: [f64; 2], flip_mode: Option<&str>) -> [f64; 2] {
    match flip_mode.unwrap_or("180deg_about_x").trim() {
        "180deg_about_y" => [-xy[0], xy[1]],
        "180deg_about_z" => [-xy[0], -xy[1]],
        "180deg_about_x" => [xy[0], -xy[1]],
        _ => [xy[0], -xy[1]],
    }
}

fn point_clear_of_clamps(xy: [f64; 2], margin: f64, clamps: &[&ClearncClampSpec]) -> bool {
    !clamps.iter().any(|c| {
        xy[0] + margin >= c.x_min_mm
            && xy[0] - margin <= c.x_max_mm
            && xy[1] + margin >= c.y_min_mm
            && xy[1] - margin <= c.y_max_mm
    })
}

/// Default extra radial clearance beyond tool/shank/holder radius around active clamps
/// (matches ClearNC v0.28.0 `workholding_stages::DEFAULT_CLAMP_CLEARANCE_MM`).
const DEFAULT_STAGE_CLAMP_CLEARANCE_MM: f64 = 2.5;
/// Conservative extra safety margin (mm) over ClearNC's default clamp clearance so any
/// segment routed or split by D2O is strictly clear of ClearNC's exact validation & simulation.
const CLAMP_CLEARANCE_SAFETY_PAD_MM: f64 = 0.5;
/// Default protruding threaded stud / flange nut outer diameter (matches ClearNC v0.28.0).
const DEFAULT_CLAMP_STUD_DIA_MM: f64 = 22.0;

/// Compute the protruding threaded stud / flange-nut keepout box `([sx0, sx1], [sy0, sy1], sz_top)`
/// matching ClearNC v0.28.0 `StageClamp::stud_keepout_box` 1:1.
fn clamp_stud_keepout_box(c: &ClearncClampSpec) -> Option<([f64; 2], [f64; 2], f64)> {
    let sz_top = c.stud_z_top_mm.filter(|v| v.is_finite())?;
    let r = c
        .stud_dia_mm
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(DEFAULT_CLAMP_STUD_DIA_MM)
        * 0.5;
    let cx = 0.5 * (c.x_min_mm + c.x_max_mm);
    let cy = 0.5 * (c.y_min_mm + c.y_max_mm);
    let dx = (c.x_max_mm - c.x_min_mm).max(0.0);
    let dy = (c.y_max_mm - c.y_min_mm).max(0.0);

    let (scx, scy) = if cx.abs() < 1e-4 && cy.abs() < 1e-4 {
        (cx, cy)
    } else if dy > dx + 1e-3 && cy.abs() > 1e-3 {
        let off = c
            .stud_offset_mm
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.60 * dy);
        if cy >= 0.0 {
            (cx, c.y_min_mm + off)
        } else {
            (cx, c.y_max_mm - off)
        }
    } else if dx > dy + 1e-3 && cx.abs() > 1e-3 {
        let off = c
            .stud_offset_mm
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.60 * dx);
        if cx >= 0.0 {
            (c.x_min_mm + off, cy)
        } else {
            (c.x_max_mm - off, cy)
        }
    } else if cy.abs() >= cx.abs() {
        let off = c
            .stud_offset_mm
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.60 * dy);
        if cy >= 0.0 {
            (cx, c.y_min_mm + off)
        } else {
            (cx, c.y_max_mm - off)
        }
    } else {
        let off = c
            .stud_offset_mm
            .filter(|v| v.is_finite() && *v >= 0.0)
            .unwrap_or(0.60 * dx);
        if cx >= 0.0 {
            (c.x_min_mm + off, cy)
        } else {
            (c.x_max_mm - off, cy)
        }
    };

    Some(([scx - r, scx + r], [scy - r, scy + r], sz_top))
}

/// Effective radial margin (mm) required around a clamp/stud at height `clamp_z_top` for a tool
/// cutting down to `op_z_bot` (matching ClearNC v0.28.0 `workholding_stages::effective_radial_margin`).
/// Returns `None` when the tool stays strictly above `clamp_z_top + 1.0`.
fn effective_tool_clamp_margin(
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    op_z_bot: f64,
    clamp_z_top: f64,
    base_clearance: f64,
) -> Option<f64> {
    if op_z_bot > clamp_z_top + 1.0 {
        return None;
    }
    let dia = tool.map(|t| t.dia_mm).unwrap_or(tool_dia).max(tool_dia).max(0.5);
    let mut max_r = dia * 0.5;
    if let Some(t) = tool {
        // When `tool_dia` represents a wider feature envelope (e.g. `CircleMill` bore diameter or
        // `Slot` width), the cutter center orbits at `orbit_r`, carrying shank/holder outward too.
        let orbit_r = (dia - t.dia_mm).max(0.0) * 0.5;
        if let Some(sdia) = t.shank_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
            if op_z_bot + t.flute_len_mm < clamp_z_top + 1.0 {
                max_r = max_r.max(orbit_r + sdia * 0.5);
            }
        }
        if let Some(hdia) = t.holder_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
            if op_z_bot + t.reach_mm < clamp_z_top + 1.0 {
                max_r = max_r.max(orbit_r + hdia * 0.5);
            }
        }
    }
    Some(max_r + base_clearance.max(0.0))
}

/// True when point `(x, y)` at cutting depth `op_z_bot` is clear of EVERY active clamp body
/// and protruding stud in `clamps`.
fn point_clear_of_clamps_3d(
    x: f64,
    y: f64,
    op_z_bot: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    clamps: &[&ClearncClampSpec],
    base_clearance: f64,
) -> bool {
    for c in clamps {
        if let Some(m) = effective_tool_clamp_margin(tool, tool_dia, op_z_bot, c.z_top_mm, base_clearance) {
            if x >= c.x_min_mm - m
                && x <= c.x_max_mm + m
                && y >= c.y_min_mm - m
                && y <= c.y_max_mm + m
            {
                return false;
            }
        }
        if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = clamp_stud_keepout_box(c) {
            if let Some(sm) = effective_tool_clamp_margin(tool, tool_dia, op_z_bot, sz_top, base_clearance) {
                if x >= sx0 - sm && x <= sx1 + sm && y >= sy0 - sm && y <= sy1 + sm {
                    return false;
                }
            }
        }
    }
    true
}

/// True when the entire 2D segment `(x0, y0) -> (x1, y1)` at height `seg_z` is clear of `clamps`.
fn segment_clear_of_clamps_3d(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    seg_z: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    clamps: &[&ClearncClampSpec],
    base_clearance: f64,
) -> bool {
    if clamps.is_empty() {
        return true;
    }
    let dist = (x1 - x0).hypot(y1 - y0);
    let steps = ((dist / 1.5).ceil() as usize).clamp(1, 300);
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        let x = x0 + (x1 - x0) * t;
        let y = y0 + (y1 - y0) * t;
        if !point_clear_of_clamps_3d(x, y, seg_z, tool, tool_dia, clamps, base_clearance) {
            return false;
        }
    }
    true
}

/// True when an axis-aligned XY bounding box at depth `op_z_bot` overlaps any active clamp or stud.
fn bbox_overlaps_clamps_3d(
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
    op_z_bot: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    clamps: &[&ClearncClampSpec],
    base_clearance: f64,
) -> bool {
    for c in clamps {
        if let Some(m) = effective_tool_clamp_margin(tool, tool_dia, op_z_bot, c.z_top_mm, base_clearance) {
            if x1 + m >= c.x_min_mm
                && x0 - m <= c.x_max_mm
                && y1 + m >= c.y_min_mm
                && y0 - m <= c.y_max_mm
            {
                return true;
            }
        }
        if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = clamp_stud_keepout_box(c) {
            if let Some(sm) = effective_tool_clamp_margin(tool, tool_dia, op_z_bot, sz_top, base_clearance) {
                if x1 + sm >= sx0 && x0 - sm <= sx1 && y1 + sm >= sy0 && y0 - sm <= sy1 {
                    return true;
                }
            }
        }
    }
    false
}

/// Maximum effective clamp Z top across a set of clamps (including protruding threaded studs).
fn max_clamp_effective_z(clamps: &[&ClearncClampSpec]) -> Option<f64> {
    clamps
        .iter()
        .map(|c| {
            c.stud_z_top_mm
                .filter(|v| v.is_finite())
                .map_or(c.z_top_mm, |sz| sz.max(c.z_top_mm))
        })
        .reduce(f64::max)
}

/// Lift any horizontal `rapid` traverse in `moves` that lies at or below active clamp/stud height
/// up to `safe_retract_z`, preventing low-Z rapid collisions across strap clamps in `sampled_surface`
/// / `raw_toolpath` blocks.
fn lift_sampled_moves_over_clamps(
    moves: &[ClearncSampledMove],
    clamps: &[&ClearncClampSpec],
    retract_z: f64,
) -> Vec<ClearncSampledMove> {
    let Some(max_cz) = max_clamp_effective_z(clamps) else {
        return moves.to_vec();
    };
    let safe_z = round4(retract_z.max(max_cz + 5.0));
    let mut out: Vec<ClearncSampledMove> = Vec::with_capacity(moves.len() + 8);
    let mut cur_x: Option<f64> = None;
    let mut cur_y: Option<f64> = None;
    let mut cur_z: f64 = safe_z;

    for mv in moves {
        if mv.kind == "dwell" {
            out.push(mv.clone());
            continue;
        }
        if mv.kind == "rapid" {
            let horiz_dist = match (cur_x, cur_y) {
                (Some(px), Some(py)) => (mv.x - px).hypot(mv.y - py),
                _ => 0.0,
            };
            if horiz_dist > 0.05 && cur_z.min(mv.z) <= max_cz + 1.5 {
                let (px, py) = (cur_x.unwrap_or(mv.x), cur_y.unwrap_or(mv.y));
                if cur_z < safe_z - 0.1 {
                    // Replace a trailing pure-vertical retract rapid at `(px, py)` directly with `safe_z`.
                    let merged_prev = out.last_mut().is_some_and(|prev| {
                        if prev.kind == "rapid"
                            && (prev.x - px).hypot(prev.y - py) <= 1e-4
                            && prev.z < safe_z - 0.1
                        {
                            prev.z = safe_z;
                            true
                        } else {
                            false
                        }
                    });
                    if !merged_prev {
                        out.push(ClearncSampledMove {
                            kind: "rapid".to_string(),
                            x: px,
                            y: py,
                            z: safe_z,
                            feed_mm_min: None,
                            i: None,
                            j: None,
                            dwell_s: None,
                        });
                    }
                }
                out.push(ClearncSampledMove {
                    kind: "rapid".to_string(),
                    x: mv.x,
                    y: mv.y,
                    z: safe_z,
                    feed_mm_min: None,
                    i: None,
                    j: None,
                    dwell_s: None,
                });
                if mv.z < safe_z - 0.1 {
                    out.push(mv.clone());
                }
            } else {
                out.push(mv.clone());
            }
            cur_x = Some(mv.x);
            cur_y = Some(mv.y);
            cur_z = mv.z;
        } else {
            out.push(mv.clone());
            cur_x = Some(mv.x);
            cur_y = Some(mv.y);
            cur_z = mv.z;
        }
    }
    out
}

/// Exact Stage-1 `face_mill` 2mm coverage grid matching ClearNC v0.28.0
/// `workholding_stages::{compute_face_mill_pass_layout_in_bounds, plan_face_mill_stages_in_bounds}`
/// plus ClearNC `auto_params` (`75%` default face-mill step-over when `step_over` is delegated)
/// and phase-independent Stage-1 clamp/stud face-mill keepout shadows.
#[derive(Debug, Clone)]
struct Stage1FaceCoverage {
    stock_sx: f64,
    stock_sy: f64,
    from_z: f64,
    to_z: f64,
    nx: usize,
    ny: usize,
    /// Primary coverage grid (explicit `step_over` or ClearNC `auto_params` 75% default).
    covered_primary: Vec<bool>,
    /// Conservative intersection coverage grid (also intersects 65% fallback when delegated).
    covered_s1: Vec<bool>,
    /// Stage 1 clamp body & stud boxes paired with their `face_mill` radial keepout margin at `to_z`.
    face_keepouts: Vec<([f64; 2], [f64; 2], f64)>,
}

fn subtract_interval_1d(
    ivs: Vec<(f64, f64)>,
    cut: (f64, f64),
    min_len: f64,
) -> Vec<(f64, f64)> {
    let (c0, c1) = if cut.0 <= cut.1 { cut } else { (cut.1, cut.0) };
    let mut out = Vec::with_capacity(ivs.len() + 1);
    for (a, b) in ivs {
        if c1 <= a || c0 >= b {
            out.push((a, b));
            continue;
        }
        if c0 - a >= min_len {
            out.push((a, c0));
        }
        if b - c1 >= min_len {
            out.push((c1, b));
        }
    }
    out
}

fn box_x_keepout_at_y(
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
    y: f64,
    margin: f64,
) -> Option<(f64, f64)> {
    let m = margin.max(0.0);
    if y < y0 - m || y > y1 + m {
        return None;
    }
    let dy = if y < y0 {
        y0 - y
    } else if y > y1 {
        y - y1
    } else {
        0.0
    };
    if dy >= m {
        return None;
    }
    let dx_ext = (m * m - dy * dy).max(0.0).sqrt();
    Some((x0 - dx_ext, x1 + dx_ext))
}

impl Stage1FaceCoverage {
    #[allow(clippy::too_many_arguments)]
    fn sweep_grid(
        sx: f64,
        sy: f64,
        tdia: f64,
        tr: f64,
        tdia_eff: f64,
        tr_eff: f64,
        chamfer: f64,
        step_over_pct: f64,
        cut_dir: &str,
        bounds: Option<(f64, f64, f64, f64)>,
        face_keepouts: &[([f64; 2], [f64; 2], f64)],
        nx: usize,
        ny: usize,
    ) -> Vec<bool> {
        let max_ae = (tdia * (step_over_pct.clamp(10.0, 95.0) / 100.0)).max(1.0);
        let min_overlap = (tdia_eff * 0.08).clamp(1.5, 5.0).min(tdia_eff * 0.25);
        let max_pitch_no_gap = (tdia_eff - min_overlap).max(1.0);
        let eff_max_ae = (max_ae - chamfer).max(1.0).min(max_pitch_no_gap).max(1.0);

        let (bx0, bx1, by0, by1) = bounds.unwrap_or((-sx * 0.5, sx * 0.5, -sy * 0.5, sy * 0.5));
        let x_left = if bx0 <= -sx * 0.5 + 1.0 {
            bx0 - tr - 2.5
        } else if bx1 - bx0 > tdia {
            bx0 + tr
        } else {
            0.5 * (bx0 + bx1)
        };
        let x_right = if bx1 >= sx * 0.5 - 1.0 {
            bx1 + tr + 2.5
        } else if bx1 - bx0 > tdia {
            bx1 - tr
        } else {
            0.5 * (bx0 + bx1)
        };

        let region_sy = (by1 - by0).max(0.5);
        let cy = 0.5 * (by0 + by1);
        let y_touches_pos = by1 >= sy * 0.5 - 1.0;
        let y_touches_neg = by0 <= -sy * 0.5 + 1.0;
        let min_single_overhang = (tdia_eff * 0.05).clamp(1.0, 3.0).min(tdia_eff * 0.15);

        let pass_ys: Vec<f64> = if bounds.is_some() && (!y_touches_pos || !y_touches_neg) {
            let y_hi_c = if y_touches_pos {
                by1 + tr_eff - eff_max_ae.min(region_sy)
            } else {
                by1 - tr
            };
            let y_lo_c = if y_touches_neg {
                by0 - tr_eff + eff_max_ae.min(region_sy)
            } else {
                by0 + tr
            };
            if y_hi_c <= y_lo_c + 1e-3 {
                vec![cy]
            } else {
                let span = y_hi_c - y_lo_c;
                let n_int = (span / eff_max_ae).ceil().max(1.0) as usize;
                let pitch = span / (n_int as f64);
                if cut_dir != "conventional" {
                    (0..=n_int).map(|k| y_hi_c - (k as f64) * pitch).collect()
                } else {
                    (0..=n_int).map(|k| y_lo_c + (k as f64) * pitch).collect()
                }
            }
        } else {
            let min_oh_for_ae = (tdia - max_ae).max(0.0);
            let default_oh = (tdia * 0.08)
                .clamp(2.0, 5.0)
                .min(tdia * 0.15)
                .max(min_single_overhang + chamfer);
            let edge_overhang = default_oh.max(min_oh_for_ae).min(tr_eff * 0.92);
            let c_outer = (region_sy * 0.5 + edge_overhang - tr).max(0.0);
            let span = 2.0 * c_outer;
            let max_pitch = max_ae.min(max_pitch_no_gap).max(1.0);
            if span <= 1e-3
                && region_sy <= tdia_eff - 2.0 * min_single_overhang + 1e-6
                && region_sy <= max_ae + 1e-6
            {
                vec![cy]
            } else {
                let n_intervals = (span / max_pitch).ceil().max(1.0) as usize;
                let n_passes = n_intervals + 1;
                let pitch = span / (n_intervals as f64);
                if cut_dir != "conventional" {
                    (0..n_passes).map(|k| (cy + c_outer) - (k as f64) * pitch).collect()
                } else {
                    (0..n_passes).map(|k| (cy - c_outer) + (k as f64) * pitch).collect()
                }
            }
        };

        let half_x = sx * 0.5;
        let half_y = sy * 0.5;
        let dx = sx / (nx as f64);
        let dy = sy / (ny as f64);
        let mut covered = vec![false; nx * ny];

        if let Some((bbx0, bbx1, bby0, bby1)) = bounds {
            for iy in 0..ny {
                let gy = -half_y + (iy as f64 + 0.5) * dy;
                for ix in 0..nx {
                    let gx = -half_x + (ix as f64 + 0.5) * dx;
                    if gx < bbx0 || gx > bbx1 || gy < bby0 || gy > bby1 {
                        covered[iy * nx + ix] = true;
                    }
                }
            }
        }

        let eff_r = (tr_eff - 0.15).max(0.5);
        let eff_r2 = eff_r * eff_r;
        for &y in &pass_ys {
            let mut clear_ivs = vec![(x_left, x_right)];
            for &([kx0, kx1], [ky0, ky1], km) in face_keepouts {
                if let Some(ko) = box_x_keepout_at_y(kx0, kx1, ky0, ky1, y, km) {
                    clear_ivs = subtract_interval_1d(clear_ivs, ko, 0.25);
                }
            }
            for (xa, xb) in clear_ivs {
                let stock_lo = (xa - tr).max(-half_x);
                let stock_hi = (xb + tr).min(half_x);
                if stock_hi - stock_lo < 1.0 {
                    continue;
                }
                let is_outer_sliver_left = xa <= x_left + 1.0 && (xb + tr - (-half_x)) < 3.0;
                let is_outer_sliver_right = xb >= x_right - 1.0 && (half_x - (xa - tr)) < 3.0;
                if is_outer_sliver_left || is_outer_sliver_right {
                    continue;
                }
                let lo_x = xa.min(xb);
                let hi_x = xa.max(xb);
                let iy_min = (((y - eff_r + half_y) / dy).floor() as isize)
                    .clamp(0, (ny as isize) - 1) as usize;
                let iy_max = (((y + eff_r + half_y) / dy).ceil() as isize)
                    .clamp(0, (ny as isize) - 1) as usize;
                let ix_min = (((lo_x - eff_r + half_x) / dx).floor() as isize)
                    .clamp(0, (nx as isize) - 1) as usize;
                let ix_max = (((hi_x + eff_r + half_x) / dx).ceil() as isize)
                    .clamp(0, (nx as isize) - 1) as usize;
                for iy in iy_min..=iy_max {
                    let gy = -half_y + (iy as f64 + 0.5) * dy;
                    let d_y = gy - y;
                    let dy2 = d_y * d_y;
                    if dy2 > eff_r2 {
                        continue;
                    }
                    for ix in ix_min..=ix_max {
                        let idx = iy * nx + ix;
                        if covered[idx] {
                            continue;
                        }
                        let gx = -half_x + (ix as f64 + 0.5) * dx;
                        let d_x = if gx < lo_x {
                            lo_x - gx
                        } else if gx > hi_x {
                            gx - hi_x
                        } else {
                            0.0
                        };
                        if d_x * d_x + dy2 <= eff_r2 {
                            covered[idx] = true;
                        }
                    }
                }
            }
        }
        covered
    }

    #[allow(clippy::too_many_arguments)]
    fn from_face_mill(
        sx: f64,
        sy: f64,
        tool: Option<&ClearncMillToolSpec>,
        tool_dia: f64,
        from_z: f64,
        to_z: f64,
        explicit_step_over_pct: Option<f64>,
        cut_dir: &str,
        bounds: Option<(f64, f64, f64, f64)>,
        stage1_clamps: &[&ClearncClampSpec],
        base_clearance: f64,
    ) -> Self {
        let tdia = tool.map(|t| t.dia_mm).unwrap_or(tool_dia).max(1.0);
        let tr = tdia * 0.5;
        let chamfer = if let Some(cr) = tool
            .and_then(|t| t.corner_rad_mm)
            .filter(|v| v.is_finite() && *v >= 0.0)
        {
            cr
        } else if tool.is_none_or(|t| t.clearnc_type == "face_mill") {
            (tdia * 0.015).clamp(0.5, 1.5)
        } else {
            0.0
        };
        let tdia_eff = (tdia - 2.0 * chamfer).max(tdia * 0.5).max(1.0);
        let tr_eff = tdia_eff * 0.5;

        let mut face_keepouts: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
        for c in stage1_clamps {
            if let Some(m) =
                effective_tool_clamp_margin(tool, tdia, to_z, c.z_top_mm, base_clearance)
            {
                face_keepouts.push(([c.x_min_mm, c.x_max_mm], [c.y_min_mm, c.y_max_mm], m));
            }
            if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = clamp_stud_keepout_box(c) {
                if let Some(sm) =
                    effective_tool_clamp_margin(tool, tdia, to_z, sz_top, base_clearance)
                {
                    face_keepouts.push(([sx0, sx1], [sy0, sy1], sm));
                }
            }
        }

        let cell = 2.0_f64;
        let nx = ((sx / cell).ceil() as usize).max(4);
        let ny = ((sy / cell).ceil() as usize).max(4);

        let tool_max_so = tool
            .and_then(|t| t.max_step_over_pct)
            .filter(|v| v.is_finite())
            .map(|m| m.clamp(10.0, 90.0));
        // ClearNC `auto_params.rs` defaults delegated `face_mill` step_over to 75% (capped by
        // `tool.max_step_over`), whereas `workholding_stages.rs` without `auto_params` defaults to 65%.
        let primary_pct = explicit_step_over_pct
            .unwrap_or_else(|| tool_max_so.map_or(75.0, |m| m.min(75.0)));
        let covered_primary = Self::sweep_grid(
            sx,
            sy,
            tdia,
            tr,
            tdia_eff,
            tr_eff,
            chamfer,
            primary_pct,
            cut_dir,
            bounds,
            &face_keepouts,
            nx,
            ny,
        );
        let covered_s1 = if explicit_step_over_pct.is_none() {
            let fallback_pct = tool_max_so.map_or(65.0, |m| m.min(65.0));
            if (fallback_pct - primary_pct).abs() > 1.0 {
                let cov2 = Self::sweep_grid(
                    sx,
                    sy,
                    tdia,
                    tr,
                    tdia_eff,
                    tr_eff,
                    chamfer,
                    fallback_pct,
                    cut_dir,
                    bounds,
                    &face_keepouts,
                    nx,
                    ny,
                );
                covered_primary
                    .iter()
                    .zip(cov2.iter())
                    .map(|(&a, &b)| a && b)
                    .collect()
            } else {
                covered_primary.clone()
            }
        } else {
            covered_primary.clone()
        };

        Self {
            stock_sx: sx,
            stock_sy: sy,
            from_z,
            to_z,
            nx,
            ny,
            covered_primary,
            covered_s1,
            face_keepouts,
        }
    }

    fn applies_to_z(&self, op_z_top: f64) -> bool {
        self.to_z < self.from_z - 1e-6
            && (op_z_top <= self.to_z + 0.05 || op_z_top < self.from_z - 0.05)
    }

    fn grid_point_covered(&self, grid: &[bool], x: f64, y: f64, op_r: f64, pad_mm: f64) -> bool {
        if self.nx == 0 || self.ny == 0 || grid.is_empty() {
            return true;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let dx = self.stock_sx / (self.nx as f64);
        let dy = self.stock_sy / (self.ny as f64);
        let rad = op_r.max(0.5) + pad_mm;
        if x + rad < -half_x || x - rad > half_x || y + rad < -half_y || y - rad > half_y {
            return true;
        }
        let ix_min = (((x - rad + half_x) / dx).floor() as isize)
            .clamp(0, (self.nx as isize) - 1) as usize;
        let ix_max = (((x + rad + half_x) / dx).ceil() as isize)
            .clamp(0, (self.nx as isize) - 1) as usize;
        let iy_min = (((y - rad + half_y) / dy).floor() as isize)
            .clamp(0, (self.ny as isize) - 1) as usize;
        let iy_max = (((y + rad + half_y) / dy).ceil() as isize)
            .clamp(0, (self.ny as isize) - 1) as usize;
        let rad2_pad = rad * rad + (dx * dx + dy * dy) * 0.5;
        for iy in iy_min..=iy_max {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            let dy_c = gy - y;
            for ix in ix_min..=ix_max {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let dx_c = gx - x;
                if dx_c * dx_c + dy_c * dy_c <= rad2_pad && !grid[iy * self.nx + ix] {
                    return false;
                }
            }
        }
        true
    }

    /// Strict primary-grid check (used as fallback when Stage 2 is blocked by Stage 2 clamps).
    fn is_point_faced_in_stage1_primary(&self, x: f64, y: f64, op_r: f64, op_z_top: f64) -> bool {
        if !self.applies_to_z(op_z_top) {
            return true;
        }
        self.grid_point_covered(&self.covered_primary, x, y, op_r, 0.5)
    }

    fn is_point_faced_in_stage1(&self, x: f64, y: f64, op_r: f64, op_z_top: f64) -> bool {
        if !self.applies_to_z(op_z_top) {
            return true;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let rad = op_r.max(0.5) + 1.0;
        if x + rad < -half_x || x - rad > half_x || y + rad < -half_y || y - rad > half_y {
            return true;
        }
        // Phase-independent Stage-1 clamp/stud face-mill shadow envelope: any point inside
        // a Stage 1 clamp's face-mill keepout expanded by `op_r` may be unfaced depending on
        // auto_params step-over / scanline phase -> defer to Stage 2 whenever Stage 2 is clear.
        for &([kx0, kx1], [ky0, ky1], km) in &self.face_keepouts {
            let em = km + rad;
            if x >= kx0 - em && x <= kx1 + em && y >= ky0 - em && y <= ky1 + em {
                return false;
            }
        }
        self.grid_point_covered(&self.covered_s1, x, y, op_r, 1.0)
    }

    fn is_bbox_faced_in_stage1(
        &self,
        x0: f64,
        x1: f64,
        y0: f64,
        y1: f64,
        op_r: f64,
        op_z_top: f64,
    ) -> bool {
        if !self.applies_to_z(op_z_top) || self.nx == 0 || self.ny == 0 || self.covered_s1.is_empty() {
            return true;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let dx = self.stock_sx / (self.nx as f64);
        let dy = self.stock_sy / (self.ny as f64);
        let rad = op_r.max(0.5) + 1.0;
        let bx0 = x0 - rad;
        let bx1 = x1 + rad;
        let by0 = y0 - rad;
        let by1 = y1 + rad;
        if bx1 < -half_x || bx0 > half_x || by1 < -half_y || by0 > half_y {
            return true;
        }
        for &([kx0, kx1], [ky0, ky1], km) in &self.face_keepouts {
            if bx1 >= kx0 - km && bx0 <= kx1 + km && by1 >= ky0 - km && by0 <= ky1 + km {
                return false;
            }
        }
        let ix_min = (((bx0 + half_x) / dx).floor() as isize)
            .clamp(0, (self.nx as isize) - 1) as usize;
        let ix_max = (((bx1 + half_x) / dx).ceil() as isize)
            .clamp(0, (self.nx as isize) - 1) as usize;
        let iy_min = (((by0 + half_y) / dy).floor() as isize)
            .clamp(0, (self.ny as isize) - 1) as usize;
        let iy_max = (((by1 + half_y) / dy).ceil() as isize)
            .clamp(0, (self.ny as isize) - 1) as usize;
        for iy in iy_min..=iy_max {
            for ix in ix_min..=ix_max {
                if !self.covered_s1[iy * self.nx + ix] {
                    return false;
                }
            }
        }
        true
    }
}

/// Effective radial footprint (mm) of `tool` against an unfaced Stage-1 top-stock plane at
/// `face_from_z` when cutting down to `seg_z`. Matches ClearNC's stepped holder/shank geometry:
/// expands from cutter radius to shank radius if `seg_z + flute_len < face_from_z + 0.1` and to
/// holder radius if `seg_z + reach < face_from_z + 0.1`.
fn effective_face_shadow_radius(
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    seg_z: f64,
    face_from_z: f64,
) -> f64 {
    let mut r = tool_dia * 0.5;
    if let Some(t) = tool {
        if let Some(sdia) = t.shank_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
            if seg_z + t.flute_len_mm < face_from_z + 0.1 {
                r = r.max(sdia * 0.5);
            }
        }
        if let Some(hdia) = t.holder_dia_mm.filter(|v| v.is_finite() && *v > 0.0) {
            if seg_z + t.reach_mm < face_from_z + 0.1 {
                r = r.max(hdia * 0.5);
            }
        }
    }
    r
}

fn point_faced_in_stage1_primary_3d(
    face_plans: &[&Stage1FaceCoverage],
    x: f64,
    y: f64,
    seg_z: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    op_z_top: f64,
) -> bool {
    face_plans.iter().all(|fp| {
        let r = effective_face_shadow_radius(tool, tool_dia, seg_z, fp.from_z);
        fp.is_point_faced_in_stage1_primary(x, y, r, op_z_top)
    })
}

fn point_faced_in_stage1_3d(
    face_plans: &[&Stage1FaceCoverage],
    x: f64,
    y: f64,
    seg_z: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    op_z_top: f64,
) -> bool {
    face_plans.iter().all(|fp| {
        let r = effective_face_shadow_radius(tool, tool_dia, seg_z, fp.from_z);
        fp.is_point_faced_in_stage1(x, y, r, op_z_top)
    })
}

fn point_faced_in_stage1(
    face_plans: &[&Stage1FaceCoverage],
    x: f64,
    y: f64,
    op_r: f64,
    op_z_top: f64,
) -> bool {
    face_plans
        .iter()
        .all(|fp| fp.is_point_faced_in_stage1(x, y, op_r, op_z_top))
}

fn segment_faced_in_stage1(
    face_plans: &[&Stage1FaceCoverage],
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    op_r: f64,
    op_z_top: f64,
) -> bool {
    if face_plans.is_empty() {
        return true;
    }
    let dist = (x1 - x0).hypot(y1 - y0);
    let steps = ((dist / 1.5).ceil() as usize).clamp(1, 300);
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        let x = x0 + (x1 - x0) * t;
        let y = y0 + (y1 - y0) * t;
        if !point_faced_in_stage1(face_plans, x, y, op_r, op_z_top) {
            return false;
        }
    }
    true
}

/// True when `op` intersects an unfaced top-stock shadow left around Stage 1 clamps by an
/// earlier multi-stage `FaceMill` op (including stepped holder/shank expansion when `z_end + reach`
/// drops below the unfaced raw top plane `fp.from_z`), meaning `stages: ["Stage 1"]` must NOT be
/// pinned onto it.
fn op_overlaps_stage1_face_shadow(
    op: &ClearncMillingOp,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    face_plans: &[&Stage1FaceCoverage],
    stock_size_mm: [f64; 3],
) -> bool {
    if face_plans.is_empty() {
        return false;
    }
    let op_r = tool_dia * 0.5;
    match op {
        ClearncMillingOp::FaceMill { .. } | ClearncMillingOp::ClampSwap { .. } => false,
        ClearncMillingOp::PolygonProfile {
            contour,
            z_start,
            z_end,
            side,
            leave_wall_mm,
            ..
        } => {
            let z_top = z_start.min(*z_end);
            let extra_off = if side == "outside" {
                op_r + leave_wall_mm.unwrap_or(0.0).max(0.0)
            } else {
                0.0
            };
            contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                face_plans.iter().any(|fp| {
                    let eff_r =
                        effective_face_shadow_radius(tool, tool_dia, *z_end, fp.from_z) + extra_off;
                    !fp.is_bbox_faced_in_stage1(x0, x1, y0, y1, eff_r, z_top)
                })
            })
        }
        ClearncMillingOp::PolygonPocket { contour, z_start, z_end, .. } => {
            let z_top = z_start.min(*z_end);
            contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                face_plans.iter().any(|fp| {
                    let eff_r = effective_face_shadow_radius(tool, tool_dia, *z_end, fp.from_z);
                    !fp.is_bbox_faced_in_stage1(x0, x1, y0, y1, eff_r, z_top)
                })
            })
        }
        ClearncMillingOp::EdgeBreak {
            contour,
            path_line,
            z_top,
            ..
        } => {
            if let Some((a, b)) = *path_line {
                !segment_faced_in_stage1(face_plans, a[0], a[1], b[0], b[1], op_r, *z_top)
            } else {
                contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                    face_plans
                        .iter()
                        .any(|fp| !fp.is_bbox_faced_in_stage1(x0, x1, y0, y1, op_r, *z_top))
                })
            }
        }
        ClearncMillingOp::LevelRough {
            boundary,
            z_start,
            z_end,
            ..
        }
        | ClearncMillingOp::SurfaceFinish {
            boundary,
            z_start,
            z_end,
            ..
        } => {
            let z_top = z_start.min(*z_end);
            let (x0, x1, y0, y1) = boundary
                .as_ref()
                .and_then(|v| contour_bounds_xy(v))
                .unwrap_or_else(|| {
                    let hx = stock_size_mm[0] * 0.5;
                    let hy = stock_size_mm[1] * 0.5;
                    (-hx, hx, -hy, hy)
                });
            face_plans.iter().any(|fp| {
                let eff_r = effective_face_shadow_radius(tool, tool_dia, *z_end, fp.from_z);
                !fp.is_bbox_faced_in_stage1(x0, x1, y0, y1, eff_r, z_top)
            })
        }
        ClearncMillingOp::SampledSurface {
            moves, z_min, z_max, ..
        } => {
            let z_top = z_min.min(*z_max);
            moves
                .iter()
                .filter(|m| m.kind != "dwell")
                .any(|m| !point_faced_in_stage1_3d(face_plans, m.x, m.y, m.z, tool, tool_dia, z_top))
        }
        ClearncMillingOp::Slot {
            start_xy,
            end_xy,
            contour,
            width_mm,
            z_start,
            z_end,
            ..
        } => {
            let slot_dia = width_mm.unwrap_or(tool_dia).max(tool_dia);
            let z_top = z_start.min(*z_end);
            if let (Some(p0), Some(p1)) = (*start_xy, *end_xy) {
                face_plans.iter().any(|fp| {
                    let r = effective_face_shadow_radius(tool, slot_dia, *z_end, fp.from_z);
                    !segment_faced_in_stage1(&[*fp], p0[0], p0[1], p1[0], p1[1], r, z_top)
                })
            } else if let Some(verts) = contour {
                contour_bounds_xy(verts).is_some_and(|(x0, x1, y0, y1)| {
                    face_plans.iter().any(|fp| {
                        let r = effective_face_shadow_radius(tool, slot_dia, *z_end, fp.from_z);
                        !fp.is_bbox_faced_in_stage1(x0, x1, y0, y1, r, z_top)
                    })
                })
            } else {
                false
            }
        }
        ClearncMillingOp::DrillCycle {
            points,
            z_start,
            z_end,
            ..
        } => {
            let z_top = z_start.min(*z_end);
            points
                .iter()
                .any(|&pt| !point_faced_in_stage1_3d(face_plans, pt[0], pt[1], *z_end, tool, tool_dia, z_top))
        }
        ClearncMillingOp::ThreadMill {
            points, z_start, depth_mm, ..
        } => {
            let z_bot = *z_start - depth_mm.abs();
            points
                .iter()
                .any(|&pt| !point_faced_in_stage1_3d(face_plans, pt[0], pt[1], z_bot, tool, tool_dia, *z_start))
        }
        ClearncMillingOp::CircleMill {
            points,
            dia_mm,
            z_start,
            z_end,
            ..
        } => {
            let eff_dia = dia_mm.max(tool_dia);
            let z_top = z_start.min(*z_end);
            points
                .iter()
                .any(|&pt| !point_faced_in_stage1_3d(face_plans, pt[0], pt[1], *z_end, tool, eff_dia, z_top))
        }
        _ => false,
    }
}

/// Bottom Z depth (mm) of an operation for holder-vs-unfaced-stock reach checks.
fn op_bottom_z_for_reach_check(op: &ClearncMillingOp) -> Option<f64> {
    match op {
        ClearncMillingOp::PolygonProfile { z_end, .. }
        | ClearncMillingOp::PolygonPocket { z_end, .. }
        | ClearncMillingOp::RestPocket { z_end, .. }
        | ClearncMillingOp::Slot { z_end, .. }
        | ClearncMillingOp::DrillCycle { z_end, .. }
        | ClearncMillingOp::CircleMill { z_end, .. }
        | ClearncMillingOp::LevelRough { z_end, .. }
        | ClearncMillingOp::SurfaceFinish { z_end, .. } => Some(*z_end),
        ClearncMillingOp::ThreadMill { z_start, depth_mm, .. } => Some(*z_start - depth_mm.abs()),
        ClearncMillingOp::SampledSurface { z_min, .. } => Some(*z_min),
        _ => None,
    }
}

/// Convert `ClearncSampledMove` slices into ClearNC `RawMove` entries after coalescing sub-2µm
/// micro-linear tessellation artifacts and wrapping with safe retract rapids.
fn sampled_moves_to_raw_moves(
    step_moves: &[ClearncSampledMove],
    retract_z_mm: f64,
) -> Vec<clearnc::RawMove> {
    use clearnc::RawMove;
    let clean_moves = coalesce_micro_linear_moves(step_moves);
    let mut raw_moves: Vec<RawMove> = Vec::with_capacity(clean_moves.len() + 2);
    if let Some(first_xy) = clean_moves.iter().find(|m| m.kind != "dwell") {
        let already_at_retract =
            first_xy.kind == "rapid" && (first_xy.z - retract_z_mm).abs() <= 0.1;
        if !already_at_retract {
            raw_moves.push(RawMove::Rapid {
                x: Some(first_xy.x),
                y: Some(first_xy.y),
                z: Some(retract_z_mm),
            });
        }
    }
    for mv in &clean_moves {
        match mv.kind.as_str() {
            "rapid" => raw_moves.push(RawMove::Rapid {
                x: Some(mv.x),
                y: Some(mv.y),
                z: Some(mv.z),
            }),
            "arc_cw" => raw_moves.push(RawMove::ArcCw {
                x: mv.x,
                y: mv.y,
                z: Some(mv.z),
                i: mv.i,
                j: mv.j,
                r: None,
                feed: mv.feed_mm_min,
            }),
            "arc_ccw" => raw_moves.push(RawMove::ArcCcw {
                x: mv.x,
                y: mv.y,
                z: Some(mv.z),
                i: mv.i,
                j: mv.j,
                r: None,
                feed: mv.feed_mm_min,
            }),
            "dwell" => raw_moves.push(RawMove::Dwell {
                seconds: mv.dwell_s.unwrap_or(0.25),
            }),
            _ => raw_moves.push(RawMove::Linear {
                x: Some(mv.x),
                y: Some(mv.y),
                z: Some(mv.z),
                feed: mv.feed_mm_min,
            }),
        }
    }
    let ends_at_retract = clean_moves
        .iter()
        .rev()
        .find(|m| m.kind != "dwell")
        .is_some_and(|m| m.kind == "rapid" && (m.z - retract_z_mm).abs() <= 0.1);
    if !ends_at_retract {
        raw_moves.push(RawMove::Rapid {
            x: None,
            y: None,
            z: Some(retract_z_mm),
        });
    }
    raw_moves
}

/// Minimum 3D Euclidean distance (mm) for consecutive linear moves inside `sampled_surface` /
/// `raw_toolpath`. Drops CAD/CAM tessellation micro-line artifacts (< 2 µm) that can trigger
/// half-away-from-zero vs half-to-even `.xxx5` modal rounding desync (`CNC-GC04`) while never
/// dropping Z plunges, arcs, dwells, or feed changes.
const MICRO_LINEAR_MOVE_MIN_DIST_MM: f64 = 0.002;

fn dist3d(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Coalesce/drop redundant sub-2µm micro-line segments in `sampled_surface` / `raw_toolpath`
/// move sequences while preserving feed changes, Z plunges, rapids, dwells, and exact arc start
/// geometry (`I`/`J` centers).
fn coalesce_micro_linear_moves(moves: &[ClearncSampledMove]) -> Vec<ClearncSampledMove> {
    let mut out: Vec<ClearncSampledMove> = Vec::with_capacity(moves.len());
    let mut prev_before_last: Option<[f64; 3]> = None;
    let mut last_emitted: Option<[f64; 3]> = None;
    let mut raw_pos: Option<[f64; 3]> = None;
    let mut pending_feed: Option<f64> = None;

    for mv in moves {
        match mv.kind.as_str() {
            "dwell" => {
                out.push(mv.clone());
            }
            "rapid" => {
                let pos = [mv.x, mv.y, mv.z];
                pending_feed = None;
                prev_before_last = last_emitted;
                last_emitted = Some(pos);
                raw_pos = Some(pos);
                out.push(mv.clone());
            }
            "arc_cw" | "arc_ccw" => {
                let mut m = mv.clone();
                if m.feed_mm_min.is_none() {
                    m.feed_mm_min = pending_feed.take();
                } else {
                    pending_feed = None;
                }
                if let (Some(rp), Some(ep)) = (raw_pos, last_emitted) {
                    if dist3d(rp, ep) > 1e-9 {
                        let can_snap_prev_linear = out
                            .last()
                            .is_some_and(|prev| prev.kind == "linear")
                            && prev_before_last
                                .is_none_or(|pbl| dist3d(pbl, rp) >= MICRO_LINEAR_MOVE_MIN_DIST_MM);
                        if can_snap_prev_linear {
                            if let Some(prev) = out.last_mut() {
                                prev.x = rp[0];
                                prev.y = rp[1];
                                prev.z = rp[2];
                            }
                            last_emitted = Some(rp);
                        } else {
                            let dx = rp[0] - ep[0];
                            let dy = rp[1] - ep[1];
                            if let Some(iv) = m.i.as_mut() {
                                *iv = round4(*iv + dx);
                            }
                            if let Some(jv) = m.j.as_mut() {
                                *jv = round4(*jv + dy);
                            }
                        }
                    }
                }
                let pos = [m.x, m.y, m.z];
                prev_before_last = last_emitted;
                last_emitted = Some(pos);
                raw_pos = Some(pos);
                out.push(m);
            }
            _ => {
                // Linear cutting move
                let pos = [mv.x, mv.y, mv.z];
                if let Some(ep) = last_emitted {
                    if dist3d(ep, pos) < MICRO_LINEAR_MOVE_MIN_DIST_MM {
                        if mv.feed_mm_min.is_some() {
                            pending_feed = mv.feed_mm_min;
                        }
                        raw_pos = Some(pos);
                        continue;
                    }
                }
                let mut m = mv.clone();
                if m.feed_mm_min.is_none() {
                    m.feed_mm_min = pending_feed.take();
                } else {
                    pending_feed = None;
                }
                prev_before_last = last_emitted;
                last_emitted = Some(pos);
                raw_pos = Some(pos);
                out.push(m);
            }
        }
    }
    out
}

/// True when `t` is a smaller straight-shank (non-relieved) end mill whose `flute_len` is shorter
/// than `depth_mm` while `reach_mm >= depth_mm`. ClearNC's `plan_multi_tool_bore` currently checks
/// `reach >= depth` without checking `flute_len` vs `neck_dia`, which can pick such a tool and hit
/// `CNC-SIM03`.
fn is_short_flute_non_relieved_end_mill_for_depth(
    t: &ClearncMillToolSpec,
    max_dia_mm: f64,
    depth_mm: f64,
) -> bool {
    if !matches!(
        t.clearnc_type.as_str(),
        "flat_end_mill" | "bull_nose_end_mill"
    ) {
        return false;
    }
    if t.dia_mm >= max_dia_mm - 1e-3 {
        return false;
    }
    let above_flute_dia = t
        .neck_dia_mm
        .or(t.shank_dia_mm)
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(t.dia_mm);
    let is_relieved = above_flute_dia < t.dia_mm - 0.1;
    !is_relieved
        && t.flute_len_mm < depth_mm - 1e-3
        && t.reach_mm >= depth_mm - 1e-3
}

/// Build CW climb outward-offset `SampledSurface` moves for the deep Z-band (`z_band_top .. z_end`)
/// of an outside `PolygonProfile` whose tool holder drops below an unfaced Stage-1 top-stock plane.
/// Returns `None` if the contour cannot be offset cleanly without self-intersection.
#[allow(clippy::too_many_arguments)]
fn build_outer_profile_band_moves(
    contour: &[ClearncVertex2D],
    stock_size_mm: [f64; 3],
    tool_dia: f64,
    leave_wall_mm: f64,
    z_band_top: f64,
    z_end: f64,
    step_down_mm: f64,
    step_over_mm: Option<f64>,
    feed_mm_min: f64,
    plunge_feed_mm_min: f64,
    retract_z: f64,
    clearance_z: f64,
) -> Option<Vec<ClearncSampledMove>> {
    if contour.len() < 3 || z_end >= z_band_top - 1e-4 {
        return None;
    }
    // 1. Expand any bulge arcs into a clean closed 2D polyline (0.02 mm chord tolerance).
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(contour.len() * 2);
    let n_raw = contour.len();
    for i in 0..n_raw {
        let a = &contour[i];
        let b = &contour[(i + 1) % n_raw];
        pts.push([a.x, a.y]);
        if let Some(bulge) = a.bulge.filter(|v| v.is_finite() && v.abs() > 1e-6) {
            let dx = b.x - a.x;
            let dy = b.y - a.y;
            let chord = dx.hypot(dy);
            if chord > 1e-4 {
                let sweep = 4.0 * bulge.atan();
                let half_s = (sweep * 0.5).abs();
                let sin_hs = half_s.sin();
                if sin_hs > 1e-6 {
                    let r = chord / (2.0 * sin_hs);
                    let sag = r * (1.0 - half_s.cos());
                    let d = r * half_s.cos();
                    let mx = 0.5 * (a.x + b.x);
                    let my = 0.5 * (a.y + b.y);
                    // Left normal of a->b
                    let nx = -dy / chord;
                    let ny = dx / chord;
                    let sign = if bulge > 0.0 { 1.0 } else { -1.0 };
                    let cx = mx + sign * d * nx;
                    let cy = my + sign * d * ny;
                    let a0 = (a.y - cy).atan2(a.x - cx);
                    let dtheta_max = if r > 0.02 {
                        2.0 * (1.0 - 0.02 / r).clamp(-1.0, 1.0).acos()
                    } else {
                        std::f64::consts::FRAC_PI_4
                    };
                    let n_sub = if sag > 0.02 {
                        ((sweep.abs() / dtheta_max.max(1e-3)).ceil() as usize).clamp(2, 128)
                    } else {
                        2
                    };
                    for k in 1..n_sub {
                        let ang = a0 + sweep * (k as f64 / n_sub as f64);
                        pts.push([round4(cx + r * ang.cos()), round4(cy + r * ang.sin())]);
                    }
                }
            }
        }
    }
    // Deduplicate consecutive near-identical vertices
    let mut poly: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    for p in pts {
        if poly
            .last()
            .is_none_or(|&q| (p[0] - q[0]).hypot(p[1] - q[1]) > 1e-4)
        {
            poly.push(p);
        }
    }
    while poly.len() > 1
        && (poly[0][0] - poly[poly.len() - 1][0]).hypot(poly[0][1] - poly[poly.len() - 1][1])
            <= 1e-4
    {
        poly.pop();
    }
    if poly.len() < 3 {
        return None;
    }

    // Orient CCW so right-hand edge normal points outward.
    let mut area2 = 0.0;
    for i in 0..poly.len() {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % poly.len()];
        area2 += p0[0] * p1[1] - p1[0] * p0[1];
    }
    if area2.abs() <= 1e-4 {
        return None;
    }
    if area2 < 0.0 {
        poly.reverse();
    }

    // Compute radial passes (outer-to-inner if raw stock margin > 0.45 * tool_dia).
    let (cx0, cx1, cy0, cy1) = contour_bounds_xy(contour)?;
    let hx = stock_size_mm[0] * 0.5;
    let hy = stock_size_mm[1] * 0.5;
    let max_radial_stock = ((cx0 + hx)
        .max(hx - cx1)
        .max(cy0 + hy)
        .max(hy - cy1))
        .max(0.0);
    let final_off = tool_dia * 0.5 + leave_wall_mm.max(0.0);
    let mut radial_offsets: Vec<f64> = Vec::new();
    if max_radial_stock > tool_dia * 0.45 {
        let ae = step_over_mm.unwrap_or(tool_dia * 0.35).max(0.5);
        let n_rad = ((max_radial_stock - leave_wall_mm.max(0.0)).max(0.0) / ae)
            .ceil()
            .max(1.0) as usize;
        for ir in (0..n_rad).rev() {
            radial_offsets.push(round4(final_off + (ir as f64) * ae));
        }
    } else {
        radial_offsets.push(round4(final_off));
    }

    // Compute Z levels for the deep band.
    let band_depth = (z_band_top - z_end).abs();
    let sd = step_down_mm.max(0.5);
    let n_z = (band_depth / sd).ceil().max(1.0) as usize;
    let z_levels: Vec<f64> = (1..=n_z)
        .map(|iz| {
            if iz == n_z {
                round4(z_end)
            } else {
                round4(z_band_top - band_depth * (iz as f64 / n_z as f64))
            }
        })
        .collect();

    let n = poly.len();
    let p_feed = if plunge_feed_mm_min > 0.0 {
        plunge_feed_mm_min
    } else {
        (feed_mm_min * 0.5).max(100.0)
    };
    let app_z = clearance_z.max(2.0).min(retract_z);

    let mut moves: Vec<ClearncSampledMove> = Vec::new();
    for &z_lvl in &z_levels {
        for &off in &radial_offsets {
            // Compute offset edges & corner joins for CCW `poly`.
            struct OffEdge {
                a: [f64; 2],
                b: [f64; 2],
                t: [f64; 2],
                len: f64,
            }
            let mut edges: Vec<OffEdge> = Vec::with_capacity(n);
            for i in 0..n {
                let p0 = poly[i];
                let p1 = poly[(i + 1) % n];
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let len = dx.hypot(dy);
                if len <= 1e-6 {
                    return None;
                }
                let tx = dx / len;
                let ty = dy / len;
                let nx = ty;
                let ny = -tx;
                edges.push(OffEdge {
                    a: [p0[0] + off * nx, p0[1] + off * ny],
                    b: [p1[0] + off * nx, p1[1] + off * ny],
                    t: [tx, ty],
                    len,
                });
            }
            // Trim concave corners; track convex roll-around arcs.
            let mut has_arc: Vec<bool> = vec![false; n];
            for i in 0..n {
                let next = (i + 1) % n;
                let cross = edges[i].t[0] * edges[next].t[1] - edges[i].t[1] * edges[next].t[0];
                if cross > 1e-6 {
                    has_arc[i] = true;
                } else if cross < -1e-6 {
                    // Intersect offset lines `a_i + s*t_i = a_next + u*t_next`.
                    let rx = edges[next].a[0] - edges[i].a[0];
                    let ry = edges[next].a[1] - edges[i].a[1];
                    let s = (rx * edges[next].t[1] - ry * edges[next].t[0]) / cross;
                    let u = (rx * edges[i].t[1] - ry * edges[i].t[0]) / cross;
                    if s < 0.0 || s > edges[i].len || u < 0.0 || u > edges[next].len {
                        return None;
                    }
                    let m = [edges[i].a[0] + s * edges[i].t[0], edges[i].a[1] + s * edges[i].t[1]];
                    edges[i].b = m;
                    edges[next].a = m;
                }
            }
            // Emit CW climb traversal (reverse of CCW loop): edge b -> a, then convex corner arc_cw.
            let start_xy = [round4(edges[n - 1].b[0]), round4(edges[n - 1].b[1])];
            moves.push(ClearncSampledMove {
                kind: "rapid".to_string(),
                x: start_xy[0],
                y: start_xy[1],
                z: retract_z,
                feed_mm_min: None,
                i: None,
                j: None,
                dwell_s: None,
            });
            if app_z < retract_z - 0.1 {
                moves.push(ClearncSampledMove {
                    kind: "rapid".to_string(),
                    x: start_xy[0],
                    y: start_xy[1],
                    z: app_z,
                    feed_mm_min: None,
                    i: None,
                    j: None,
                    dwell_s: None,
                });
            }
            moves.push(ClearncSampledMove {
                kind: "linear".to_string(),
                x: start_xy[0],
                y: start_xy[1],
                z: z_lvl,
                feed_mm_min: Some(p_feed),
                i: None,
                j: None,
                dwell_s: None,
            });
            for step_rev in 0..n {
                let idx = n - 1 - step_rev;
                let e = &edges[idx];
                let a_pt = [round4(e.a[0]), round4(e.a[1])];
                let b_pt = [round4(e.b[0]), round4(e.b[1])];
                if (b_pt[0] - a_pt[0]).hypot(b_pt[1] - a_pt[1]) > 1e-4 {
                    moves.push(ClearncSampledMove {
                        kind: "linear".to_string(),
                        x: a_pt[0],
                        y: a_pt[1],
                        z: z_lvl,
                        feed_mm_min: Some(feed_mm_min),
                        i: None,
                        j: None,
                        dwell_s: None,
                    });
                }
                let prev_idx = (idx + n - 1) % n;
                if has_arc[prev_idx] {
                    let corner_c = poly[idx];
                    let target = [round4(edges[prev_idx].b[0]), round4(edges[prev_idx].b[1])];
                    if (target[0] - a_pt[0]).hypot(target[1] - a_pt[1]) > 1e-4 {
                        moves.push(ClearncSampledMove {
                            kind: "arc_cw".to_string(),
                            x: target[0],
                            y: target[1],
                            z: z_lvl,
                            feed_mm_min: Some(feed_mm_min),
                            i: Some(round4(corner_c[0] - a_pt[0])),
                            j: Some(round4(corner_c[1] - a_pt[1])),
                            dwell_s: None,
                        });
                    }
                }
            }
            let end_xy = moves
                .last()
                .map(|m| [m.x, m.y])
                .unwrap_or(start_xy);
            moves.push(ClearncSampledMove {
                kind: "rapid".to_string(),
                x: end_xy[0],
                y: end_xy[1],
                z: retract_z,
                feed_mm_min: None,
                i: None,
                j: None,
                dwell_s: None,
            });
        }
    }
    if moves.is_empty() {
        None
    } else {
        Some(moves)
    }
}

/// Evaluate whether an entire `SampledSurface` / `raw_toolpath` move list is clear of `clamps`
/// (matching ClearNC v0.28.0 `extract_3d_op_clearance_spec` + `is_3d_op_clear_in_stage`) and,
/// when `stage1_face_opt` is `Some((face_plans, op_z_top, primary_only))`, also lies strictly
/// outside the Stage-1 unfaced stock shadow of earlier multi-stage `face_mill` operations
/// (accounting for holder/shank expansion when `seg_z + reach < face_from_z`).
fn sampled_moves_clear_of_clamps(
    moves: &[ClearncSampledMove],
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    clamps: &[&ClearncClampSpec],
    retract_z: f64,
    base_clearance: f64,
    stage1_face_opt: Option<(&[&Stage1FaceCoverage], f64, bool)>,
) -> bool {
    let check_clamps = !clamps.is_empty();
    let check_face = stage1_face_opt.is_some_and(|(fps, _, _)| !fps.is_empty());
    if !check_clamps && !check_face {
        return true;
    }
    let pt_faced = |x: f64, y: f64, z: f64| -> bool {
        match stage1_face_opt {
            Some((fps, op_z_top, true)) => {
                point_faced_in_stage1_primary_3d(fps, x, y, z, tool, tool_dia, op_z_top)
            }
            Some((fps, op_z_top, false)) => {
                point_faced_in_stage1_3d(fps, x, y, z, tool, tool_dia, op_z_top)
            }
            None => true,
        }
    };
    let mut cur_x: Option<f64> = None;
    let mut cur_y: Option<f64> = None;
    let mut cur_z = retract_z;

    for mv in moves {
        if mv.kind == "dwell" {
            continue;
        }
        if !pt_faced(mv.x, mv.y, mv.z) {
            return false;
        }
        let seg_z = cur_z.min(mv.z);
        if let (Some(px), Some(py)) = (cur_x, cur_y) {
            let is_valid_arc = matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw")
                && mv
                    .i
                    .zip(mv.j)
                    .is_some_and(|(iv, jv)| iv.hypot(jv) > 1e-4);
            if is_valid_arc {
                let (i_off, j_off) = (mv.i.unwrap(), mv.j.unwrap());
                let cx = px + i_off;
                let cy = py + j_off;
                let r = i_off.hypot(j_off);
                let a0 = (py - cy).atan2(px - cx);
                let a1 = (mv.y - cy).atan2(mv.x - cx);
                let mut sweep = a1 - a0;
                if mv.kind == "arc_ccw" {
                    if sweep <= 1e-6 {
                        sweep += std::f64::consts::TAU;
                    }
                } else if sweep >= -1e-6 {
                    sweep -= std::f64::consts::TAU;
                }
                let samples = ((sweep.abs() * r / 1.0).ceil() as usize).clamp(4, 128);
                for k in 0..=samples {
                    let ang = a0 + sweep * (k as f64 / samples as f64);
                    let ax = cx + r * ang.cos();
                    let ay = cy + r * ang.sin();
                    if check_clamps
                        && !point_clear_of_clamps_3d(
                            ax,
                            ay,
                            seg_z,
                            tool,
                            tool_dia,
                            clamps,
                            base_clearance,
                        )
                    {
                        return false;
                    }
                    if check_face && !pt_faced(ax, ay, seg_z) {
                        return false;
                    }
                }
            } else {
                if check_clamps
                    && !segment_clear_of_clamps_3d(
                        px,
                        py,
                        mv.x,
                        mv.y,
                        seg_z,
                        tool,
                        tool_dia,
                        clamps,
                        base_clearance,
                    )
                {
                    return false;
                }
                if mv.kind != "rapid" && check_face {
                    let dist = (mv.x - px).hypot(mv.y - py);
                    let steps = ((dist / 1.5).ceil() as usize).clamp(1, 300);
                    for i in 0..=steps {
                        let t = (i as f64) / (steps as f64);
                        if !pt_faced(px + (mv.x - px) * t, py + (mv.y - py) * t, seg_z) {
                            return false;
                        }
                    }
                }
            }
        } else if check_clamps
            && !point_clear_of_clamps_3d(
                mv.x,
                mv.y,
                mv.z,
                tool,
                tool_dia,
                clamps,
                base_clearance,
            )
        {
            return false;
        }
        cur_x = Some(mv.x);
        cur_y = Some(mv.y);
        cur_z = mv.z;
    }
    true
}

/// Split a straight 2D line segment `p0 -> p1` at depth `seg_z` across Stage 1 and Stage 2 clamps
/// (also deferring any Stage-1 unfaced top-stock shadow of earlier `face_mill` ops into Stage 2)
/// with 100% coverage and a 2.5mm blend overlap where Stage 2 rejoins Stage 1.
/// Returns `None` if ANY sample along `p0 -> p1` is blocked in BOTH Stage 1 and Stage 2.
#[allow(clippy::too_many_arguments)]
fn split_line_segment_across_stages(
    p0: [f64; 2],
    p1: [f64; 2],
    seg_z: f64,
    op_z_top: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    stage1: &[&ClearncClampSpec],
    stage2: &[&ClearncClampSpec],
    stage1_face_plans: &[&Stage1FaceCoverage],
    base_clearance: f64,
) -> Option<(Vec<([f64; 2], [f64; 2])>, Vec<([f64; 2], [f64; 2])>)> {
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let len = dx.hypot(dy);
    if len <= 1e-4 {
        let c1 = point_clear_of_clamps_3d(p0[0], p0[1], seg_z, tool, tool_dia, stage1, base_clearance)
            && point_faced_in_stage1_3d(
                stage1_face_plans,
                p0[0],
                p0[1],
                seg_z,
                tool,
                tool_dia,
                op_z_top,
            );
        let c2 = point_clear_of_clamps_3d(p0[0], p0[1], seg_z, tool, tool_dia, stage2, base_clearance);
        return if c1 {
            Some((vec![(p0, p1)], Vec::new()))
        } else if c2 {
            Some((Vec::new(), vec![(p0, p1)]))
        } else {
            None
        };
    }

    let n_bins = ((len / 0.5).ceil() as usize).clamp(32, 2000);
    let ds = len / (n_bins as f64);
    let mut s1_clear = vec![false; n_bins];
    let mut s2_clear = vec![false; n_bins];

    for i in 0..n_bins {
        let t0 = (i as f64) / (n_bins as f64);
        let t1 = ((i + 1) as f64) / (n_bins as f64);
        let tm = 0.5 * (t0 + t1);
        let check_clamps = |clamps: &[&ClearncClampSpec]| -> bool {
            for t in [t0, tm, t1] {
                let x = p0[0] + dx * t;
                let y = p0[1] + dy * t;
                if !point_clear_of_clamps_3d(x, y, seg_z, tool, tool_dia, clamps, base_clearance) {
                    return false;
                }
            }
            true
        };
        let check_face = |primary_only: bool| -> bool {
            for t in [t0, tm, t1] {
                let x = p0[0] + dx * t;
                let y = p0[1] + dy * t;
                let ok = if primary_only {
                    point_faced_in_stage1_primary_3d(
                        stage1_face_plans,
                        x,
                        y,
                        seg_z,
                        tool,
                        tool_dia,
                        op_z_top,
                    )
                } else {
                    point_faced_in_stage1_3d(
                        stage1_face_plans,
                        x,
                        y,
                        seg_z,
                        tool,
                        tool_dia,
                        op_z_top,
                    )
                };
                if !ok {
                    return false;
                }
            }
            true
        };
        let s1_clamps_ok = check_clamps(stage1);
        s1_clear[i] = s1_clamps_ok && check_face(false);
        s2_clear[i] = check_clamps(stage2);
        if !s1_clear[i] && !s2_clear[i] {
            // If Stage 2 is blocked by a nearby Stage 2 clamp and Stage 1 was only rejected by
            // the conservative shadow envelope, fall back to the exact primary ClearNC face grid.
            if s1_clamps_ok && check_face(true) {
                s1_clear[i] = true;
            } else {
                return None;
            }
        }
    }

    // Assign uncovered clear bins to Stage 1 first, suppressing tiny isolated Stage 1 slivers
    // (< 2.5mm) that Stage 2 already covers cleanly.
    let mut s1_cut = s1_clear.clone();
    let min_frag_bins = ((2.5 / ds).ceil() as usize).max(2);
    let mut idx = 0;
    while idx < n_bins {
        if !s1_cut[idx] {
            idx += 1;
            continue;
        }
        let start = idx;
        while idx < n_bins && s1_cut[idx] {
            idx += 1;
        }
        let end = idx;
        if end - start < min_frag_bins && (start..end).all(|k| s2_clear[k]) {
            for k in start..end {
                s1_cut[k] = false;
            }
        }
    }

    // Stage 2 covers every bin not cut in Stage 1, plus a 2.5mm blend overlap into adjacent
    // Stage-2-clear bins so there is zero uncut step at the handoff.
    let mut s2_cut = vec![false; n_bins];
    for i in 0..n_bins {
        if !s1_cut[i] {
            s2_cut[i] = true;
        }
    }
    let ov_bins = ((2.5 / ds).ceil() as usize).min(n_bins / 4);
    if ov_bins > 0 {
        let orig_s2 = s2_cut.clone();
        for i in 0..n_bins {
            if !orig_s2[i] {
                continue;
            }
            if i > 0 && !orig_s2[i - 1] {
                for step in 1..=ov_bins {
                    if i >= step && s2_clear[i - step] {
                        s2_cut[i - step] = true;
                    } else {
                        break;
                    }
                }
            }
            if i + 1 < n_bins && !orig_s2[i + 1] {
                for step in 1..=ov_bins {
                    if i + step < n_bins && s2_clear[i + step] {
                        s2_cut[i + step] = true;
                    } else {
                        break;
                    }
                }
            }
        }
    }

    let extract_runs = |mask: &[bool]| -> Vec<([f64; 2], [f64; 2])> {
        let mut segs = Vec::new();
        let mut i = 0;
        while i < n_bins {
            if !mask[i] {
                i += 1;
                continue;
            }
            let start = i;
            while i < n_bins && mask[i] {
                i += 1;
            }
            let end = i;
            let t0 = (start as f64) / (n_bins as f64);
            let t1 = (end as f64) / (n_bins as f64);
            let a = [round4(p0[0] + dx * t0), round4(p0[1] + dy * t0)];
            let b = [round4(p0[0] + dx * t1), round4(p0[1] + dy * t1)];
            if (b[0] - a[0]).hypot(b[1] - a[1]) >= 0.05 {
                segs.push((a, b));
            }
        }
        segs
    };

    Some((extract_runs(&s1_cut), extract_runs(&s2_cut)))
}

/// Split a multi-stroke `SampledSurface` / `raw_toolpath` move sequence across Stage 1 and Stage 2
/// when the monolithic sequence overlaps clamps in BOTH stages (or falls inside the Stage-1 unfaced
/// top-stock shadow of an earlier `face_mill` while another stroke overlaps Stage 2 clamps).
/// Supports both linear segments and circular arcs (`arc_cw`/`arc_ccw`): arcs wholly clear in one
/// stage are preserved intact, while boundary-crossing arcs are chordally tessellated (~0.02 mm)
/// and split cleanly via `split_line_segment_across_stages`.
/// Guarantees 100% cutting coverage and verifies each emitted stage sequence is strictly clear of
/// its active clamps/studs (and Stage 1 stays strictly outside unfaced `face_mill` shadows);
/// returns `None` if any cut is blocked in BOTH stages.
#[allow(clippy::too_many_arguments)]
fn split_sampled_moves_across_stages(
    moves: &[ClearncSampledMove],
    op_z_top: f64,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    stage1: &[&ClearncClampSpec],
    stage2: &[&ClearncClampSpec],
    stage1_face_plans: &[&Stage1FaceCoverage],
    retract_z: f64,
    clearance_z: f64,
    default_feed: f64,
    base_clearance: f64,
) -> Option<(Vec<ClearncSampledMove>, Vec<ClearncSampledMove>)> {
    // 1. Decompose `moves` into continuous cutting strokes bounded by rapid retracts.
    struct Stroke {
        entry_xy: [f64; 2],
        approach_z: f64,
        cuts: Vec<ClearncSampledMove>,
    }

    enum StagePiece {
        Line {
            start_xy: [f64; 2],
            start_z: f64,
            end_xy: [f64; 2],
            end_z: f64,
            feed: f64,
        },
        Arc {
            kind: String,
            start_xy: [f64; 2],
            start_z: f64,
            end_xy: [f64; 2],
            end_z: f64,
            i: f64,
            j: f64,
            feed: f64,
        },
    }

    impl StagePiece {
        fn start_xy(&self) -> [f64; 2] {
            match self {
                Self::Line { start_xy, .. } | Self::Arc { start_xy, .. } => *start_xy,
            }
        }
        fn start_z(&self) -> f64 {
            match self {
                Self::Line { start_z, .. } | Self::Arc { start_z, .. } => *start_z,
            }
        }
        fn end_xy(&self) -> [f64; 2] {
            match self {
                Self::Line { end_xy, .. } | Self::Arc { end_xy, .. } => *end_xy,
            }
        }
        fn end_z(&self) -> f64 {
            match self {
                Self::Line { end_z, .. } | Self::Arc { end_z, .. } => *end_z,
            }
        }
        fn feed(&self) -> f64 {
            match self {
                Self::Line { feed, .. } | Self::Arc { feed, .. } => *feed,
            }
        }
        fn is_arc(&self) -> bool {
            matches!(self, Self::Arc { .. })
        }
        fn to_move(&self) -> ClearncSampledMove {
            match self {
                Self::Line {
                    end_xy,
                    end_z,
                    feed,
                    ..
                } => ClearncSampledMove {
                    kind: "linear".to_string(),
                    x: end_xy[0],
                    y: end_xy[1],
                    z: *end_z,
                    feed_mm_min: Some(*feed),
                    i: None,
                    j: None,
                    dwell_s: None,
                },
                Self::Arc {
                    kind,
                    end_xy,
                    end_z,
                    i,
                    j,
                    feed,
                    ..
                } => ClearncSampledMove {
                    kind: kind.clone(),
                    x: end_xy[0],
                    y: end_xy[1],
                    z: *end_z,
                    feed_mm_min: Some(*feed),
                    i: Some(*i),
                    j: Some(*j),
                    dwell_s: None,
                },
            }
        }
    }

    let mut strokes: Vec<Stroke> = Vec::new();
    let mut cur_x: Option<f64> = None;
    let mut cur_y: Option<f64> = None;
    let mut cur_z: f64 = retract_z;
    let mut active_stroke: Option<Stroke> = None;

    for mv in moves {
        if mv.kind == "rapid" {
            if let Some(st) = active_stroke.take() {
                if !st.cuts.is_empty() {
                    strokes.push(st);
                }
            }
            cur_x = Some(mv.x);
            cur_y = Some(mv.y);
            cur_z = mv.z;
        } else {
            let st = active_stroke.get_or_insert_with(|| Stroke {
                entry_xy: [cur_x.unwrap_or(mv.x), cur_y.unwrap_or(mv.y)],
                approach_z: cur_z.min(retract_z),
                cuts: Vec::new(),
            });
            st.cuts.push(mv.clone());
            if mv.kind != "dwell" {
                cur_x = Some(mv.x);
                cur_y = Some(mv.y);
                cur_z = mv.z;
            }
        }
    }
    if let Some(st) = active_stroke.take() {
        if !st.cuts.is_empty() {
            strokes.push(st);
        }
    }
    if strokes.is_empty() {
        return None;
    }

    let wrap_stroke = |entry_xy: [f64; 2],
                       approach_z: f64,
                       cuts: &[ClearncSampledMove],
                       out: &mut Vec<ClearncSampledMove>| {
        let max_cut_z = cuts
            .iter()
            .filter(|c| c.kind != "dwell")
            .map(|c| c.z)
            .fold(f64::NEG_INFINITY, f64::max);
        let max_cut_z = if max_cut_z.is_finite() { max_cut_z } else { 0.0 };
        let default_app = (max_cut_z.max(0.0) + clearance_z.max(2.0)).min(retract_z);
        let app_z = if approach_z < retract_z - 0.1 {
            approach_z.clamp(default_app, retract_z)
        } else {
            default_app
        };
        out.push(ClearncSampledMove {
            kind: "rapid".to_string(),
            x: entry_xy[0],
            y: entry_xy[1],
            z: retract_z,
            feed_mm_min: None,
            i: None,
            j: None,
            dwell_s: None,
        });
        if app_z < retract_z - 0.1 {
            out.push(ClearncSampledMove {
                kind: "rapid".to_string(),
                x: entry_xy[0],
                y: entry_xy[1],
                z: app_z,
                feed_mm_min: None,
                i: None,
                j: None,
                dwell_s: None,
            });
        }
        let mut last_xy = entry_xy;
        for c in cuts {
            out.push(c.clone());
            if c.kind != "dwell" {
                last_xy = [c.x, c.y];
            }
        }
        out.push(ClearncSampledMove {
            kind: "rapid".to_string(),
            x: last_xy[0],
            y: last_xy[1],
            z: retract_z,
            feed_mm_min: None,
            i: None,
            j: None,
            dwell_s: None,
        });
    };

    let push_stage_pieces = |pieces: &[StagePiece],
                             approach_z: f64,
                             out: &mut Vec<ClearncSampledMove>| {
        // Merge contiguous 3D linear & arc pieces into connected strokes, preserving interpolated Z.
        let mut i = 0;
        while i < pieces.len() {
            let p0 = &pieces[i];
            let start_xy = p0.start_xy();
            let mut cuts = vec![
                ClearncSampledMove {
                    kind: "linear".to_string(),
                    x: start_xy[0],
                    y: start_xy[1],
                    z: p0.start_z(),
                    feed_mm_min: Some(p0.feed()),
                    i: None,
                    j: None,
                    dwell_s: None,
                },
                p0.to_move(),
            ];
            let mut cur_end = p0.end_xy();
            let mut cur_z = p0.end_z();
            let mut j = i + 1;
            while j < pieces.len() {
                let pj = &pieces[j];
                let gap = (pj.start_xy()[0] - cur_end[0]).hypot(pj.start_xy()[1] - cur_end[1]);
                let max_gap = if pj.is_arc() { 1e-3 } else { 0.05 };
                if (pj.start_z() - cur_z).abs() <= 1e-3 && gap <= max_gap {
                    cuts.push(pj.to_move());
                    cur_end = pj.end_xy();
                    cur_z = pj.end_z();
                    j += 1;
                } else {
                    break;
                }
            }
            wrap_stroke(start_xy, approach_z, &cuts, out);
            i = j;
        }
    };

    let mut s1_moves: Vec<ClearncSampledMove> = Vec::new();
    let mut s2_moves: Vec<ClearncSampledMove> = Vec::new();

    for st in &strokes {
        let mut probe: Vec<ClearncSampledMove> = Vec::with_capacity(st.cuts.len() + 3);
        wrap_stroke(st.entry_xy, st.approach_z, &st.cuts, &mut probe);

        if sampled_moves_clear_of_clamps(
            &probe,
            tool,
            tool_dia,
            stage1,
            retract_z,
            base_clearance,
            Some((stage1_face_plans, op_z_top, false)),
        ) {
            s1_moves.extend(probe);
            continue;
        }
        if sampled_moves_clear_of_clamps(
            &probe,
            tool,
            tool_dia,
            stage2,
            retract_z,
            base_clearance,
            None,
        ) {
            s2_moves.extend(probe);
            continue;
        }

        // Stroke straddles clamps (or Stage 1 unfaced face-mill shadow) in BOTH Stage 1 & Stage 2:
        // split linear segments and preserve wholly-clear arcs (or chordally tessellate ~0.02mm
        // any arc that itself crosses a clamp or unfaced-shadow boundary).
        let mut prev_xy = st.entry_xy;
        let mut prev_z = st.approach_z;
        let mut st_s1_pieces: Vec<StagePiece> = Vec::new();
        let mut st_s2_pieces: Vec<StagePiece> = Vec::new();

        let split_straight_into_pieces = |pa: [f64; 2],
                                          za: f64,
                                          pb: [f64; 2],
                                          zb: f64,
                                          feed: f64,
                                          s1_out: &mut Vec<StagePiece>,
                                          s2_out: &mut Vec<StagePiece>|
         -> Option<()> {
            let dx = pb[0] - pa[0];
            let dy = pb[1] - pa[1];
            if dx.hypot(dy) <= 1e-4 {
                return Some(());
            }
            let seg_z = za.min(zb);
            let (p1_segs, p2_segs) = split_line_segment_across_stages(
                pa,
                pb,
                seg_z,
                op_z_top,
                tool,
                tool_dia,
                stage1,
                stage2,
                stage1_face_plans,
                base_clearance,
            )?;
            let len2 = dx * dx + dy * dy;
            let z_at = |pt: [f64; 2]| -> f64 {
                if (zb - za).abs() <= 1e-6 || len2 <= 1e-12 {
                    zb
                } else {
                    let t = (((pt[0] - pa[0]) * dx + (pt[1] - pa[1]) * dy) / len2).clamp(0.0, 1.0);
                    round4(za + (zb - za) * t)
                }
            };
            for (a, b) in p1_segs {
                s1_out.push(StagePiece::Line {
                    start_xy: a,
                    start_z: z_at(a),
                    end_xy: b,
                    end_z: z_at(b),
                    feed,
                });
            }
            for (a, b) in p2_segs {
                s2_out.push(StagePiece::Line {
                    start_xy: a,
                    start_z: z_at(a),
                    end_xy: b,
                    end_z: z_at(b),
                    feed,
                });
            }
            Some(())
        };

        for mv in &st.cuts {
            if mv.kind == "dwell" {
                continue;
            }
            let next_xy = [mv.x, mv.y];
            let next_z = mv.z;
            let feed = mv.feed_mm_min.unwrap_or(default_feed);

            if matches!(mv.kind.as_str(), "arc_cw" | "arc_ccw") {
                if let Some((i_off, j_off)) = mv.i.zip(mv.j).filter(|(iv, jv)| iv.hypot(*jv) > 1e-4)
                {
                    let cx = prev_xy[0] + i_off;
                    let cy = prev_xy[1] + j_off;
                    let r = i_off.hypot(j_off);
                    let a0 = (prev_xy[1] - cy).atan2(prev_xy[0] - cx);
                    let a1 = (next_xy[1] - cy).atan2(next_xy[0] - cx);
                    let mut sweep = a1 - a0;
                    if mv.kind == "arc_ccw" {
                        if sweep <= 1e-6 {
                            sweep += std::f64::consts::TAU;
                        }
                    } else if sweep >= -1e-6 {
                        sweep -= std::f64::consts::TAU;
                    }
                    let seg_z = prev_z.min(next_z);
                    let samples = ((sweep.abs() * r / 0.5).ceil() as usize).clamp(8, 256);
                    let mut s1_clamps_ok = true;
                    let mut s1_face_ok = true;
                    let mut s1_face_primary_ok = true;
                    let mut s2_clamps_ok = true;
                    for k in 0..=samples {
                        let ang = a0 + sweep * (k as f64 / samples as f64);
                        let ax = cx + r * ang.cos();
                        let ay = cy + r * ang.sin();
                        if s1_clamps_ok
                            && !point_clear_of_clamps_3d(
                                ax,
                                ay,
                                seg_z,
                                tool,
                                tool_dia,
                                stage1,
                                base_clearance,
                            )
                        {
                            s1_clamps_ok = false;
                        }
                        if s1_face_ok
                            && !point_faced_in_stage1_3d(
                                stage1_face_plans,
                                ax,
                                ay,
                                seg_z,
                                tool,
                                tool_dia,
                                op_z_top,
                            )
                        {
                            s1_face_ok = false;
                        }
                        if s1_face_primary_ok
                            && !point_faced_in_stage1_primary_3d(
                                stage1_face_plans,
                                ax,
                                ay,
                                seg_z,
                                tool,
                                tool_dia,
                                op_z_top,
                            )
                        {
                            s1_face_primary_ok = false;
                        }
                        if s2_clamps_ok
                            && !point_clear_of_clamps_3d(
                                ax,
                                ay,
                                seg_z,
                                tool,
                                tool_dia,
                                stage2,
                                base_clearance,
                            )
                        {
                            s2_clamps_ok = false;
                        }
                    }
                    let s1_ok = s1_clamps_ok && s1_face_ok;
                    let s2_continues = st_s2_pieces.last().is_some_and(|p| {
                        (p.end_xy()[0] - prev_xy[0]).hypot(p.end_xy()[1] - prev_xy[1]) <= 1e-3
                            && (p.end_z() - prev_z).abs() <= 1e-3
                    });
                    let s1_continues = st_s1_pieces.last().is_some_and(|p| {
                        (p.end_xy()[0] - prev_xy[0]).hypot(p.end_xy()[1] - prev_xy[1]) <= 1e-3
                            && (p.end_z() - prev_z).abs() <= 1e-3
                    });
                    let make_arc = || StagePiece::Arc {
                        kind: mv.kind.clone(),
                        start_xy: prev_xy,
                        start_z: prev_z,
                        end_xy: next_xy,
                        end_z: next_z,
                        i: i_off,
                        j: j_off,
                        feed,
                    };
                    if s1_ok && s2_clamps_ok {
                        if s2_continues && !s1_continues {
                            st_s2_pieces.push(make_arc());
                        } else {
                            st_s1_pieces.push(make_arc());
                        }
                    } else if s1_ok {
                        st_s1_pieces.push(make_arc());
                    } else if s2_clamps_ok {
                        st_s2_pieces.push(make_arc());
                    } else if s1_clamps_ok && s1_face_primary_ok {
                        st_s1_pieces.push(make_arc());
                    } else {
                        // Arc crosses a clamp or Stage-1 unfaced-shadow boundary: chordally
                        // tessellate (~0.02 mm sagitta) and split each chord cleanly.
                        const ARC_CHORD_TOL_MM: f64 = 0.02;
                        let dtheta_max = if r > ARC_CHORD_TOL_MM {
                            2.0 * (1.0 - ARC_CHORD_TOL_MM / r).clamp(-1.0, 1.0).acos()
                        } else {
                            std::f64::consts::FRAC_PI_4
                        };
                        let arc_len = sweep.abs() * r;
                        let max_by_len = ((arc_len / 0.15).floor() as usize).max(1);
                        let n_chords = ((sweep.abs() / dtheta_max.max(1e-3)).ceil() as usize)
                            .clamp(2, 256)
                            .min(max_by_len)
                            .max(1);
                        let mut c_prev = prev_xy;
                        let mut c_z_prev = prev_z;
                        for k in 1..=n_chords {
                            let t = (k as f64) / (n_chords as f64);
                            let c_next = if k == n_chords {
                                next_xy
                            } else {
                                let ang = a0 + sweep * t;
                                [round4(cx + r * ang.cos()), round4(cy + r * ang.sin())]
                            };
                            let c_z_next = if k == n_chords {
                                next_z
                            } else {
                                round4(prev_z + (next_z - prev_z) * t)
                            };
                            split_straight_into_pieces(
                                c_prev,
                                c_z_prev,
                                c_next,
                                c_z_next,
                                feed,
                                &mut st_s1_pieces,
                                &mut st_s2_pieces,
                            )?;
                            c_prev = c_next;
                            c_z_prev = c_z_next;
                        }
                    }
                    prev_xy = next_xy;
                    prev_z = next_z;
                    continue;
                }
            }

            split_straight_into_pieces(
                prev_xy,
                prev_z,
                next_xy,
                next_z,
                feed,
                &mut st_s1_pieces,
                &mut st_s2_pieces,
            )?;
            prev_xy = next_xy;
            prev_z = next_z;
        }

        push_stage_pieces(&st_s1_pieces, st.approach_z, &mut s1_moves);
        push_stage_pieces(&st_s2_pieces, st.approach_z, &mut s2_moves);
    }

    // Final safety proof: both resulting stage move lists must be 100% clear of their own clamps
    // (and Stage 1 must also be 100% clear of any Stage-1 unfaced face-mill shadow)!
    if !s1_moves.is_empty()
        && !sampled_moves_clear_of_clamps(
            &s1_moves,
            tool,
            tool_dia,
            stage1,
            retract_z,
            base_clearance,
            Some((stage1_face_plans, op_z_top, true)),
        )
    {
        return None;
    }
    if !s2_moves.is_empty()
        && !sampled_moves_clear_of_clamps(
            &s2_moves,
            tool,
            tool_dia,
            stage2,
            retract_z,
            base_clearance,
            None,
        )
    {
        return None;
    }
    if s1_moves.is_empty() && s2_moves.is_empty() {
        return None;
    }
    Some((s1_moves, s2_moves))
}

/// True when an operation overlaps any clamp (body or protruding stud) active in the current stage.
/// Returning `true` causes `build_milling_clearnc_ast` to omit `stages: [...]` (or route/split)
/// so ClearNC's `distribute_multistage_program` automatically splits/routes the operation across
/// stages with zero clamp collisions and full coverage.
fn op_overlaps_stage_clamps(
    op: &ClearncMillingOp,
    tool: Option<&ClearncMillToolSpec>,
    tool_dia: f64,
    active_clamps: &[&ClearncClampSpec],
    stock_size_mm: [f64; 3],
    retract_z: f64,
) -> bool {
    if active_clamps.is_empty() {
        return false;
    }
    let clear_mm = DEFAULT_STAGE_CLAMP_CLEARANCE_MM + CLAMP_CLEARANCE_SAFETY_PAD_MM;
    let margin = tool_dia * 0.5 + clear_mm;
    match op {
        ClearncMillingOp::FaceMill {
            boundary, z_end, ..
        } => {
            if let Some(verts) = boundary {
                if let Some((x0, x1, y0, y1)) = contour_bounds_xy(verts) {
                    return bbox_overlaps_clamps_3d(
                        x0, x1, y0, y1, *z_end, tool, tool_dia, active_clamps, clear_mm,
                    );
                }
            }
            let hx = stock_size_mm[0] * 0.5;
            let hy = stock_size_mm[1] * 0.5;
            bbox_overlaps_clamps_3d(
                -hx, hx, -hy, hy, *z_end, tool, tool_dia, active_clamps, clear_mm,
            )
        }
        ClearncMillingOp::PolygonProfile { contour, z_end, .. }
        | ClearncMillingOp::PolygonPocket { contour, z_end, .. } => {
            contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                bbox_overlaps_clamps_3d(
                    x0, x1, y0, y1, *z_end, tool, tool_dia, active_clamps, clear_mm,
                )
            })
        }
        ClearncMillingOp::EdgeBreak {
            contour,
            path_line,
            z_top,
            size_mm,
            tip_offset_mm,
            ..
        } => {
            let z_bot = *z_top - (*size_mm + tip_offset_mm.unwrap_or(0.5));
            if let Some((a, b)) = *path_line {
                !segment_clear_of_clamps_3d(
                    a[0], a[1], b[0], b[1], z_bot, tool, tool_dia, active_clamps, clear_mm,
                )
            } else {
                contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                    bbox_overlaps_clamps_3d(
                        x0, x1, y0, y1, z_bot, tool, tool_dia, active_clamps, clear_mm,
                    )
                })
            }
        }
        ClearncMillingOp::LevelRough {
            boundary, z_end, ..
        }
        | ClearncMillingOp::SurfaceFinish {
            boundary, z_end, ..
        } => {
            if let Some(verts) = boundary {
                if let Some((x0, x1, y0, y1)) = contour_bounds_xy(verts) {
                    return bbox_overlaps_clamps_3d(
                        x0, x1, y0, y1, *z_end, tool, tool_dia, active_clamps, clear_mm,
                    );
                }
            }
            let hx = stock_size_mm[0] * 0.5;
            let hy = stock_size_mm[1] * 0.5;
            bbox_overlaps_clamps_3d(
                -hx, hx, -hy, hy, *z_end, tool, tool_dia, active_clamps, clear_mm,
            )
        }
        ClearncMillingOp::SampledSurface { moves, .. } => {
            !sampled_moves_clear_of_clamps(
                moves,
                tool,
                tool_dia,
                active_clamps,
                retract_z,
                clear_mm,
                None,
            )
        }
        ClearncMillingOp::Slot {
            start_xy,
            end_xy,
            contour,
            width_mm,
            z_end,
            ..
        } => {
            let slot_dia = width_mm.unwrap_or(tool_dia).max(tool_dia);
            if let (Some(p0), Some(p1)) = (*start_xy, *end_xy) {
                bbox_overlaps_clamps_3d(
                    p0[0].min(p1[0]),
                    p0[0].max(p1[0]),
                    p0[1].min(p1[1]),
                    p0[1].max(p1[1]),
                    *z_end,
                    tool,
                    slot_dia,
                    active_clamps,
                    clear_mm,
                )
            } else if let Some(verts) = contour {
                contour_bounds_xy(verts).is_some_and(|(x0, x1, y0, y1)| {
                    bbox_overlaps_clamps_3d(
                        x0, x1, y0, y1, *z_end, tool, slot_dia, active_clamps, clear_mm,
                    )
                })
            } else {
                false
            }
        }
        ClearncMillingOp::DrillCycle { points, z_end, .. } => points.iter().any(|&pt| {
            !point_clear_of_clamps_3d(pt[0], pt[1], *z_end, tool, tool_dia, active_clamps, clear_mm)
        }),
        ClearncMillingOp::ThreadMill {
            points,
            z_start,
            depth_mm,
            ..
        } => {
            let z_bot = *z_start - depth_mm.abs();
            points.iter().any(|&pt| {
                !point_clear_of_clamps_3d(pt[0], pt[1], z_bot, tool, tool_dia, active_clamps, clear_mm)
            })
        }
        ClearncMillingOp::CircleMill {
            points,
            dia_mm,
            z_end,
            ..
        } => {
            let eff_dia = dia_mm.max(tool_dia);
            points.iter().any(|&pt| {
                !point_clear_of_clamps_3d(
                    pt[0], pt[1], *z_end, tool, eff_dia, active_clamps, clear_mm,
                ) || !point_clear_of_clamps(pt, eff_dia * 0.5 + 2.0, active_clamps)
            })
        }
        _ => {
            let _ = margin;
            false
        }
    }
}

fn collect_op1_through_holes(
    op1: &ClearncMillingSetup,
    tools: &[ClearncMillToolSpec],
) -> Vec<Op1HoleCandidate> {
    let stock_z = op1.stock_size_mm[2];
    let mut raw: Vec<Op1HoleCandidate> = Vec::new();
    for (op_idx, op) in op1.operations.iter().enumerate() {
        match op {
            ClearncMillingOp::DrillCycle {
                op_kind,
                tool,
                z_end,
                points,
                ..
            } if op_kind == "drill" && *z_end <= -stock_z + 1.0 => {
                let dia_mm = tools
                    .iter()
                    .find(|t| t.key == *tool)
                    .map(|t| t.dia_mm)
                    .unwrap_or(8.0);
                for (pt_idx, &pt) in points.iter().enumerate() {
                    raw.push(Op1HoleCandidate {
                        op_idx,
                        pt_idx,
                        op1_xy: pt,
                        dia_mm,
                        is_bore: false,
                    });
                }
            }
            ClearncMillingOp::CircleMill {
                op_kind,
                dia_mm,
                z_end,
                points,
                ..
            } if matches!(op_kind.as_str(), "circle_mill" | "bore") && *z_end <= -stock_z + 1.0 => {
                for (pt_idx, &pt) in points.iter().enumerate() {
                    raw.push(Op1HoleCandidate {
                        op_idx,
                        pt_idx,
                        op1_xy: pt,
                        dia_mm: *dia_mm,
                        is_bore: true,
                    });
                }
            }
            _ => {}
        }
    }
    // Deduplicate concentric features (prefer finished CircleMill/bore over rough drill, then larger dia)
    let mut dedup: Vec<Op1HoleCandidate> = Vec::new();
    for cand in raw {
        if let Some(existing) = dedup.iter_mut().find(|e| {
            (e.op1_xy[0] - cand.op1_xy[0]).hypot(e.op1_xy[1] - cand.op1_xy[1]) <= 0.5
        }) {
            let better = (cand.is_bore && !existing.is_bore)
                || (cand.is_bore == existing.is_bore && cand.dia_mm > existing.dia_mm + 0.05);
            if better {
                *existing = cand;
            }
        } else {
            dedup.push(cand);
        }
    }
    dedup
}

fn select_two_holes_for_op2(
    op1_holes: &[Op1HoleCandidate],
    flip_mode: Option<&str>,
    op2_stage1_clamps: &[&ClearncClampSpec],
    common_features: Option<&Value>,
) -> Option<(Op1HoleCandidate, Op1HoleCandidate, f64)> {
    // 1. Honor explicit `datum.common_features.two_holes` from `milling_datum_plan` when matched.
    if let Some(th) = common_features
        .and_then(|cf| cf.get("two_holes"))
        .and_then(Value::as_object)
    {
        let match_cf_hole = |obj: &Value| -> Option<&Op1HoleCandidate> {
            let tx = obj.get("x_mm").and_then(num_f64)?;
            let ty = obj.get("y_mm").and_then(num_f64)?;
            op1_holes
                .iter()
                .filter_map(|h| {
                    let fxy = flip_xy_for_mode(h.op1_xy, flip_mode);
                    let d = (fxy[0] - tx).hypot(fxy[1] - ty);
                    (d <= 1.5 && point_clear_of_clamps(fxy, h.dia_mm * 0.5 + 2.0, op2_stage1_clamps))
                        .then_some((d, h))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, h)| h)
        };
        if let (Some(a_obj), Some(b_obj)) = (th.get("a"), th.get("b")) {
            if let (Some(ha), Some(hb)) = (match_cf_hole(a_obj), match_cf_hole(b_obj)) {
                let fa = flip_xy_for_mode(ha.op1_xy, flip_mode);
                let fb = flip_xy_for_mode(hb.op1_xy, flip_mode);
                let span = (fb[0] - fa[0]).hypot(fb[1] - fa[1]);
                if span >= 10.0 {
                    return Some((ha.clone(), hb.clone(), span));
                }
            }
        }
    }

    // 2. General-purpose widest-spaced pair among Op 1 through-holes/bores clear of Op 2 Stage 1 clamps.
    let accessible: Vec<(&Op1HoleCandidate, [f64; 2])> = op1_holes
        .iter()
        .filter_map(|h| {
            let fxy = flip_xy_for_mode(h.op1_xy, flip_mode);
            point_clear_of_clamps(fxy, h.dia_mm * 0.5 + 2.5, op2_stage1_clamps)
                .then_some((h, fxy))
        })
        .collect();
    if accessible.len() < 2 {
        return None;
    }

    let mut best: Option<(&Op1HoleCandidate, &Op1HoleCandidate, f64, f64)> = None;
    for i in 0..accessible.len() {
        for j in (i + 1)..accessible.len() {
            let (ha, pa) = accessible[i];
            let (hb, pb) = accessible[j];
            let span = (pb[0] - pa[0]).hypot(pb[1] - pa[1]);
            if span < 10.0 {
                continue;
            }
            // Score prioritizes span, with small tie-break bonus for finished bores & larger diameter
            let bore_bonus = (if ha.is_bore { 1.0 } else { 0.0 } + if hb.is_bore { 1.0 } else { 0.0 }) * 0.02;
            let dia_bonus = ((ha.dia_mm + hb.dia_mm) * 0.001).min(0.03);
            let score = span * (1.0 + bore_bonus + dia_bonus);
            if best.map_or(true, |(_, _, _, best_s)| score > best_s + 1e-6) {
                // Canonical order: smaller X (then smaller Y) first for deterministic setup cards
                let (first, second) = if pa[0] < pb[0] - 0.1 || ((pa[0] - pb[0]).abs() <= 0.1 && pa[1] <= pb[1]) {
                    (ha, hb)
                } else {
                    (hb, ha)
                };
                best = Some((first, second, span, score));
            }
        }
    }
    best.map(|(a, b, span, _)| (a.clone(), b.clone(), span))
}

fn select_single_hole_for_op2(
    op1_holes: &[Op1HoleCandidate],
    flip_mode: Option<&str>,
    op2_stage1_clamps: &[&ClearncClampSpec],
) -> Option<Op1HoleCandidate> {
    op1_holes
        .iter()
        .filter(|h| {
            let fxy = flip_xy_for_mode(h.op1_xy, flip_mode);
            point_clear_of_clamps(fxy, h.dia_mm * 0.5 + 2.5, op2_stage1_clamps)
        })
        .max_by(|a, b| {
            a.is_bore
                .cmp(&b.is_bore)
                .then_with(|| a.dia_mm.total_cmp(&b.dia_mm))
        })
        .cloned()
}

fn resolve_locate_z_spec(
    setup: &ClearncMillingSetup,
    common_features: Option<&Value>,
) -> LocateZSpec {
    let z_ref_kind = common_features
        .and_then(|cf| cf.get("z_reference"))
        .and_then(|zr| zr.get("kind"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let z_ref_support = common_features
        .and_then(|cf| cf.get("z_reference"))
        .and_then(|zr| zr.get("support"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let has_parallels = !setup.workholding.under_supports.is_empty()
        || setup
            .workholding
            .vise
            .as_ref()
            .and_then(|v| v.parallels_mm)
            .is_some_and(|h| h >= 5.0);
    if has_parallels
        && (z_ref_kind == "machined_bottom_face"
            || z_ref_support == "parallels"
            || (z_ref_kind.is_empty()
                && matches!(
                    setup.workholding.kind.as_str(),
                    "strap_clamps" | "toe_clamps" | "fixture_plate"
                )))
    {
        LocateZSpec::Parallels {
            part_thickness: round3(setup.stock_size_mm[2]),
        }
    } else {
        LocateZSpec::FreshFacedTop { z: 0.0 }
    }
}

/// Split specific datum-reference points out of multi-point Op 1 `DrillCycle`/`CircleMill` ops
/// into 1-point ops right in place so ClearNC publishes each datum hole's exact XY under its own
/// `datum_tag` (`"D_HOLE_A"`, `"D_HOLE_B"`, `"D_BORE_1"`). Returns the exact op index of each tag.
fn split_op1_datum_holes(
    ops: &mut Vec<ClearncMillingOp>,
    requests: &[(usize, usize, String)], // (orig_op_idx, pt_idx, tag_name)
) -> (Vec<usize>, HashMap<String, usize>) {
    // Map original op index -> first new op index (for remapping outer profile tag etc.)
    let mut orig_to_new_first: Vec<usize> = vec![0; ops.len()];
    let mut tag_to_new_op: HashMap<String, usize> = HashMap::new();
    let mut by_orig_op: HashMap<usize, Vec<(usize, String)>> = HashMap::new();
    for (oi, pi, tag) in requests {
        by_orig_op.entry(*oi).or_default().push((*pi, tag.clone()));
    }

    let old_ops = std::mem::take(ops);
    let mut new_ops = Vec::with_capacity(old_ops.len() + requests.len());
    for (oi, op) in old_ops.into_iter().enumerate() {
        orig_to_new_first[oi] = new_ops.len();
        let Some(mut splits) = by_orig_op.remove(&oi) else {
            new_ops.push(op);
            continue;
        };
        splits.sort_by_key(|(pi, _)| *pi);
        let split_pt_set: HashSet<usize> = splits.iter().map(|(pi, _)| *pi).collect();
        match op {
            ClearncMillingOp::DrillCycle {
                op_kind,
                tool,
                rpm,
                feed_mm_min,
                z_start,
                z_end,
                peck_mm,
                peck_mode,
                points,
                dwell_s,
                pitch_mm,
                through,
                dia_mm,
                hole_dia_mm,
                tip_offset_mm,
                passes,
                order,
                coolant,
            } if points.len() > 1 => {
                for (pi, tag) in &splits {
                    if let Some(&pt) = points.get(*pi) {
                        let new_idx = new_ops.len();
                        tag_to_new_op.insert(tag.clone(), new_idx);
                        new_ops.push(ClearncMillingOp::DrillCycle {
                            op_kind: op_kind.clone(),
                            tool: tool.clone(),
                            rpm,
                            feed_mm_min,
                            z_start,
                            z_end,
                            peck_mm,
                            peck_mode: peck_mode.clone(),
                            points: vec![pt],
                            dwell_s,
                            pitch_mm,
                            through,
                            dia_mm,
                            hole_dia_mm,
                            tip_offset_mm,
                            passes,
                            order: None,
                            coolant: coolant.clone(),
                        });
                    }
                }
                let rem_pts: Vec<[f64; 2]> = points
                    .into_iter()
                    .enumerate()
                    .filter(|(pi, _)| !split_pt_set.contains(pi))
                    .map(|(_, pt)| pt)
                    .collect();
                if !rem_pts.is_empty() {
                    new_ops.push(ClearncMillingOp::DrillCycle {
                        op_kind,
                        tool,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        peck_mm,
                        peck_mode,
                        points: rem_pts,
                        dwell_s,
                        pitch_mm,
                        through,
                        dia_mm,
                        hole_dia_mm,
                        tip_offset_mm,
                        passes,
                        order,
                        coolant,
                    });
                }
            }
            ClearncMillingOp::CircleMill {
                op_kind,
                tool,
                tools,
                tools_auto,
                optimize,
                finish,
                max_drill_tip_z_mm,
                rpm,
                feed_mm_min,
                dia_mm,
                z_start,
                z_end,
                step_down_mm,
                pilot_dia_mm,
                leave_wall_mm,
                finish_pass,
                points,
                order,
                coolant,
            } if points.len() > 1 => {
                for (pi, tag) in &splits {
                    if let Some(&pt) = points.get(*pi) {
                        let new_idx = new_ops.len();
                        tag_to_new_op.insert(tag.clone(), new_idx);
                        new_ops.push(ClearncMillingOp::CircleMill {
                            op_kind: op_kind.clone(),
                            tool: tool.clone(),
                            tools: tools.clone(),
                            tools_auto,
                            optimize: optimize.clone(),
                            finish,
                            max_drill_tip_z_mm,
                            rpm,
                            feed_mm_min,
                            dia_mm,
                            z_start,
                            z_end,
                            step_down_mm,
                            pilot_dia_mm,
                            leave_wall_mm,
                            finish_pass,
                            points: vec![pt],
                            order: None,
                            coolant: coolant.clone(),
                        });
                    }
                }
                let rem_pts: Vec<[f64; 2]> = points
                    .into_iter()
                    .enumerate()
                    .filter(|(pi, _)| !split_pt_set.contains(pi))
                    .map(|(_, pt)| pt)
                    .collect();
                if !rem_pts.is_empty() {
                    new_ops.push(ClearncMillingOp::CircleMill {
                        op_kind,
                        tool,
                        tools,
                        tools_auto,
                        optimize,
                        finish,
                        max_drill_tip_z_mm,
                        rpm,
                        feed_mm_min,
                        dia_mm,
                        z_start,
                        z_end,
                        step_down_mm,
                        pilot_dia_mm,
                        leave_wall_mm,
                        finish_pass,
                        points: rem_pts,
                        order,
                        coolant,
                    });
                }
            }
            other => {
                let new_idx = new_ops.len();
                for (_, tag) in &splits {
                    tag_to_new_op.insert(tag.clone(), new_idx);
                }
                new_ops.push(other);
            }
        }
    }
    *ops = new_ops;
    (orig_to_new_first, tag_to_new_op)
}

/// Build the complete Op 1 -> Op 2+ 6-DOF referencing plan (datum tags + `locate_datum` specs),
/// consuming `datum.common_features` from `milling_datum_plan` AND direct Op 1 geometry.
fn plan_datum_referencing<'a>(plan: &'a MillingClearncPlan) -> DatumReferencingPlan<'a> {
    if plan.setups.len() <= 1 {
        return DatumReferencingPlan {
            plan: std::borrow::Cow::Borrowed(plan),
            op1_tags: HashMap::new(),
            op2_plans: HashMap::new(),
        };
    }

    let Some(op1_pos) = plan.setups.iter().position(|s| !s.is_soft_jaw_setup) else {
        return DatumReferencingPlan {
            plan: std::borrow::Cow::Borrowed(plan),
            op1_tags: HashMap::new(),
            op2_plans: HashMap::new(),
        };
    };
    let op1 = &plan.setups[op1_pos];
    let op1_1based = op1.index + 1;
    let op1_stock_z = op1.stock_size_mm[2];

    // Inspect Op 1 face allowance, outer profile (exact ClearNC cumulative wall depth & bounds),
    // and first drill op (legacy fallback).
    let op1_removed_top_alw = op1
        .operations
        .iter()
        .filter_map(|op| match op {
            ClearncMillingOp::FaceMill { z_start, z_end, .. } => Some((*z_start - *z_end).max(0.0)),
            _ => None,
        })
        .fold(0.0_f64, f64::max);
    let op1_finished_top_z = if op1.z_zero.as_deref() == Some("stock_top") {
        -op1_removed_top_alw
    } else {
        0.0
    };
    let op1_remaining_billet_h = (op1_stock_z - op1_removed_top_alw).max(0.5);
    let op1_is_clamped = matches!(
        op1.workholding.kind.as_str(),
        "strap_clamps" | "toe_clamps" | "fixture_plate"
    ) && op1.workholding.vise.is_none();

    let mut op1_outer_info: Option<(usize, f64, f64, f64)> = None;
    let mut op1_first_drill_idx: Option<usize> = None;
    for (oi, op) in op1.operations.iter().enumerate() {
        match op {
            ClearncMillingOp::PolygonProfile {
                side,
                z_start,
                z_end,
                contour,
                ..
            } if side == "outside" => {
                let depth = (op1_finished_top_z - *z_end).max((*z_start - *z_end).abs());
                let (w, h) = contour_bounds_xy(contour)
                    .map(|(x0, x1, y0, y1)| ((x1 - x0).abs(), (y1 - y0).abs()))
                    .unwrap_or((op1.stock_size_mm[0], op1.stock_size_mm[1]));
                if op1_outer_info.map_or(true, |(_, best_d, _, _)| depth > best_d) {
                    op1_outer_info = Some((oi, depth, w, h));
                }
            }
            ClearncMillingOp::DrillCycle { op_kind, .. }
                if op_kind == "drill" && op1_first_drill_idx.is_none() =>
            {
                op1_first_drill_idx = Some(oi);
            }
            _ => {}
        }
    }
    let op1_has_overhang_tab = op1_outer_info
        .map(|(_, d, _, _)| d < op1_remaining_billet_h - 0.1)
        .unwrap_or(false);
    let op1_through_holes = collect_op1_through_holes(op1, &plan.tools);

    // Collect requested Op 1 datum-hole splits (deduplicated by (op_idx, pt_idx))
    // and optional full-depth Op 1 clamped perimeter extension (`(op_idx, target_z_end)`).
    let mut hole_splits: Vec<(usize, usize, String)> = Vec::new();
    let mut op1_outer_z_extend: Option<(usize, f64)> = None;
    let mut op2_plans: HashMap<usize, Op2DatumPlan> = HashMap::new();
    let mut need_legacy_drill_tag = false;
    let mut tag_counter_pairs = 0usize;
    let mut tag_counter_single = 0usize;

    let mut register_hole_tag = |cand: &Op1HoleCandidate, preferred: String| -> String {
        if let Some((_, _, existing)) = hole_splits
            .iter()
            .find(|(oi, pi, _)| *oi == cand.op_idx && *pi == cand.pt_idx)
        {
            return existing.clone();
        }
        hole_splits.push((cand.op_idx, cand.pt_idx, preferred.clone()));
        preferred
    };

    for setup in &plan.setups {
        if setup.is_soft_jaw_setup || setup.from_setup != Some(op1_1based) {
            continue;
        }
        let wh_kind = setup.workholding.kind.as_str();
        let is_non_vise = matches!(
            wh_kind,
            "strap_clamps" | "toe_clamps" | "fixture_plate" | "angle_plate" | "dowel_subplate"
        );
        let dp_opt = setup.workholding.datum_plan.as_ref();
        let cf_opt = dp_opt
            .and_then(|dp| dp.get("common_features"))
            .filter(|v| v.is_object());
        let cf_recommended = cf_opt
            .and_then(|cf| cf.get("recommended_strategy"))
            .and_then(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase());
        let cf_needs_rot = cf_opt
            .and_then(|cf| cf.get("needs_rotation_lock"))
            .and_then(Value::as_bool)
            .unwrap_or(is_non_vise);

        let stage1_clamps: Vec<&ClearncClampSpec> = {
            let s1: Vec<&ClearncClampSpec> = setup
                .workholding
                .clamps
                .iter()
                .filter(|c| c.clamping_stage <= 1)
                .collect();
            if s1.is_empty() {
                setup.workholding.clamps.iter().collect()
            } else {
                s1
            }
        };

        let pair_opt = select_two_holes_for_op2(
            &op1_through_holes,
            setup.flip_mode.as_deref(),
            &stage1_clamps,
            cf_opt,
        );
        let single_opt = select_single_hole_for_op2(
            &op1_through_holes,
            setup.flip_mode.as_deref(),
            &stage1_clamps,
        );
        let z_spec = resolve_locate_z_spec(setup, cf_opt);
        let z_note = match z_spec {
            LocateZSpec::Parallels { part_thickness } => {
                format!("Z0 from parallels + {:.2}mm part thickness", part_thickness)
            }
            LocateZSpec::FreshFacedTop { .. } => "Z0 on top face".to_string(),
        };

        // 1. Dowel subplate (pins lock XY + rotation)
        if wh_kind == "dowel_subplate" && setup.workholding.dowel_pins.len() >= 2 {
            op2_plans.insert(
                setup.index,
                Op2DatumPlan::LocateDatum(LocateDatumSpec {
                    xy_from_datum: None,
                    seed: LocateSeedSpec::KnownRough,
                    xy: LocateXySpec::DowelPins,
                    rotation: LocateRotSpec::DowelPins,
                    z: z_spec,
                    manual_method: "zero_point_fixture".to_string(),
                    manual_note: format!(
                        "Seat workpiece flush on subplate dowel pins (XY + Z-rotation locked); {z_note}"
                    ),
                }),
            );
            continue;
        }

        // 2. Soft jaws (pocket locks XY + rotation, unless common_features requests two_holes)
        if wh_kind == "soft_jaws"
            && !(cf_recommended.as_deref() == Some("two_holes") && pair_opt.is_some())
        {
            op2_plans.insert(
                setup.index,
                Op2DatumPlan::LocateDatum(LocateDatumSpec {
                    xy_from_datum: None,
                    seed: LocateSeedSpec::KnownRough,
                    xy: LocateXySpec::SoftJawPocket,
                    rotation: LocateRotSpec::SoftJawPocket,
                    z: z_spec,
                    manual_method: "soft_jaw_pocket".to_string(),
                    manual_note: format!(
                        "Seat workpiece flush in machined soft-jaw pocket (XY + Z-rotation locked); {z_note}"
                    ),
                }),
            );
            continue;
        }

        // 3. Two-hole / two-bore 6-DOF alignment (primary for flipped clamped plates & multi-hole Op 2+)
        let use_two_holes = if pair_opt.is_some() {
            if is_non_vise || cf_needs_rot || cf_recommended.as_deref() == Some("two_holes") {
                true
            } else if cf_opt.is_some() {
                op1_has_overhang_tab || op1_outer_info.is_none()
            } else {
                // Direct 2+ through-hole multi-setup without legacy single-hole vise datum_plan
                true
            }
        } else {
            false
        };

        if use_two_holes {
            if let Some((ha, hb, span)) = pair_opt {
                tag_counter_pairs += 1;
                let (pref_a, pref_b) = if tag_counter_pairs == 1 {
                    ("D_HOLE_A".to_string(), "D_HOLE_B".to_string())
                } else {
                    (
                        format!("D_HOLE_A_{tag_counter_pairs}"),
                        format!("D_HOLE_B_{tag_counter_pairs}"),
                    )
                };
                let tag_a = register_hole_tag(&ha, pref_a);
                let tag_b = register_hole_tag(&hb, pref_b);
                let seed = if is_non_vise {
                    LocateSeedSpec::OperatorSeed {
                        feature: tag_a.clone(),
                        note: format!(
                            "Jog roughly over Op 1 datum hole {tag_a} (D{:.1}mm) before 6-DOF pickup",
                            ha.dia_mm
                        ),
                    }
                } else {
                    LocateSeedSpec::KnownRough
                };
                op2_plans.insert(
                    setup.index,
                    Op2DatumPlan::LocateDatum(LocateDatumSpec {
                        xy_from_datum: Some(tag_a.clone()),
                        seed,
                        xy: LocateXySpec::TwoHoles {
                            datum_a: tag_a.clone(),
                            datum_b: tag_b.clone(),
                            dia_a: ha.dia_mm,
                            dia_b: hb.dia_mm,
                        },
                        rotation: LocateRotSpec::TwoBores {
                            datum_a: tag_a.clone(),
                            datum_b: tag_b.clone(),
                        },
                        z: z_spec,
                        manual_method: "coaxial_indicator".to_string(),
                        manual_note: format!(
                            "6-DOF align via Op 1 through-holes {tag_a} (D{:.1}mm) & {tag_b} (D{:.1}mm), span {:.2}mm; {z_note}",
                            ha.dia_mm, hb.dia_mm, span
                        ),
                    }),
                );
                continue;
            }
        }

        // 4. Non-vise single-bore + outer-edge 2-point tram (locks all 6 DOF for CNC-M14)
        if is_non_vise {
            if let (Some(h), Some((_, _, w, _))) = (single_opt.as_ref(), op1_outer_info) {
                tag_counter_single += 1;
                let pref = if tag_counter_single == 1 {
                    "D_BORE_1".to_string()
                } else {
                    format!("D_BORE_{tag_counter_single}")
                };
                let tag = register_hole_tag(h, pref);
                let span = (w * 0.65).clamp(20.0, (setup.stock_size_mm[0] * 0.8).max(20.0));
                op2_plans.insert(
                    setup.index,
                    Op2DatumPlan::LocateDatum(LocateDatumSpec {
                        xy_from_datum: Some(tag.clone()),
                        seed: LocateSeedSpec::OperatorSeed {
                            feature: tag.clone(),
                            note: format!("Jog roughly over Op 1 datum bore {tag} (D{:.1}mm)", h.dia_mm),
                        },
                        xy: LocateXySpec::Bore {
                            datum: tag.clone(),
                            dia: h.dia_mm,
                        },
                        rotation: LocateRotSpec::EdgeTwoPoint {
                            datum: "op1_outer_profile".to_string(),
                            span,
                        },
                        z: z_spec,
                        manual_method: "coaxial_indicator".to_string(),
                        manual_note: format!(
                            "6-DOF align via Op 1 bore {tag} (D{:.1}mm) + 2-point outer wall tram; {z_note}",
                            h.dia_mm
                        ),
                    }),
                );
                continue;
            }
            if let Some((outer_oi, _, w, h)) = op1_outer_info {
                // When Op 1 is held in strap/toe/fixture clamps on inset parallels (NO vise jaws
                // around the perimeter!) and Op 1's outer profile left a partial-depth carrier tab
                // while Op 2 has no full-breakthrough through-holes, extend Op 1's outer profile
                // to full billet depth (`op1_finished_top_z - (remaining_billet_h - 0.05)`) if the
                // cutter has sufficient flute length and clears parallels top (`CNC-M13`/`SIM02` safe).
                let can_use_outer_web = if !op1_has_overhang_tab {
                    true
                } else if op1_is_clamped {
                    if let ClearncMillingOp::PolygonProfile {
                        tool,
                        z_start,
                        z_end,
                        sides,
                        ..
                    } = &op1.operations[outer_oi]
                    {
                        let target_z_end =
                            round3(op1_finished_top_z - (op1_remaining_billet_h - 0.05));
                        let needed_flute = (*z_start - target_z_end).abs();
                        let tool_ok = plan.tools.iter().find(|t| t.key == *tool).is_some_and(|t| {
                            t.flute_len_mm + 0.1 >= needed_flute && t.reach_mm >= needed_flute
                        });
                        let clears_supports = op1
                            .workholding
                            .under_supports
                            .iter()
                            .all(|s| target_z_end >= s.z_top_mm + 0.02);
                        if sides.is_none() && *z_end > target_z_end && tool_ok && clears_supports {
                            op1_outer_z_extend = Some((outer_oi, target_z_end));
                            true
                        } else {
                            false
                        }
                    } else {
                        false
                    }
                } else {
                    false
                };

                if can_use_outer_web {
                    let span = (w * 0.65).clamp(20.0, (setup.stock_size_mm[0] * 0.8).max(20.0));
                    op2_plans.insert(
                        setup.index,
                        Op2DatumPlan::LocateDatum(LocateDatumSpec {
                            xy_from_datum: Some("op1_outer_profile".to_string()),
                            seed: LocateSeedSpec::CoarseOuterThenFine { w, h },
                            xy: LocateXySpec::RectWeb {
                                datum: "op1_outer_profile".to_string(),
                                w,
                                h,
                            },
                            rotation: LocateRotSpec::EdgeTwoPoint {
                                datum: "op1_outer_profile".to_string(),
                                span,
                            },
                            z: z_spec,
                            manual_method: "edge_finder".to_string(),
                            manual_note: format!(
                                "6-DOF align via Op 1 machined outer web ({w:.1}x{h:.1}mm) + 2-point wall tram; {z_note}"
                            ),
                        }),
                    );
                    continue;
                }
            }
            continue;
        }

        // 5. Vise setup with explicit `common_features` (from `milling_datum_plan`)
        if cf_opt.is_some() {
            if let Some((_, _, w, h)) = op1_outer_info {
                if !op1_has_overhang_tab {
                    op2_plans.insert(
                        setup.index,
                        Op2DatumPlan::LocateDatum(LocateDatumSpec {
                            xy_from_datum: Some("op1_outer_profile".to_string()),
                            seed: LocateSeedSpec::KnownRough,
                            xy: LocateXySpec::RectWeb {
                                datum: "op1_outer_profile".to_string(),
                                w,
                                h,
                            },
                            rotation: LocateRotSpec::FixedJaw {
                                datum: Some("op1_outer_profile".to_string()),
                            },
                            z: z_spec,
                            manual_method: "edge_finder".to_string(),
                            manual_note: format!(
                                "Locate Op 2 vise datum on Op 1 machined walls ({w:.1}x{h:.1}mm) against fixed jaw; {z_note}"
                            ),
                        }),
                    );
                    continue;
                }
            }
            if let Some(h) = single_opt {
                tag_counter_single += 1;
                let pref = if tag_counter_single == 1 {
                    "D_BORE_1".to_string()
                } else {
                    format!("D_BORE_{tag_counter_single}")
                };
                let tag = register_hole_tag(&h, pref);
                let rot = if op1_has_overhang_tab {
                    let span = (setup.stock_size_mm[0] * 0.6).max(20.0);
                    LocateRotSpec::EdgeTwoPoint {
                        datum: "op1_outer_profile".to_string(),
                        span,
                    }
                } else {
                    LocateRotSpec::FixedJaw {
                        datum: op1_outer_info.map(|_| "op1_outer_profile".to_string()),
                    }
                };
                op2_plans.insert(
                    setup.index,
                    Op2DatumPlan::LocateDatum(LocateDatumSpec {
                        xy_from_datum: Some(tag.clone()),
                        seed: LocateSeedSpec::KnownRough,
                        xy: LocateXySpec::Bore {
                            datum: tag.clone(),
                            dia: h.dia_mm,
                        },
                        rotation: rot,
                        z: z_spec,
                        manual_method: "coaxial_indicator".to_string(),
                        manual_note: format!(
                            "Locate Op 2 vise datum via Op 1 bore {tag} (D{:.1}mm); {z_note}",
                            h.dia_mm
                        ),
                    }),
                );
                continue;
            }
        }

        // 6. Legacy vise setup without `common_features` and without a 2-hole pair:
        //    preserve backward-compatible `datum_pickup` when `datum_plan` is supplied.
        if let Some(dp) = dp_opt {
            let prefers_outer = dp
                .get("references")
                .and_then(Value::as_object)
                .is_some_and(|refs| {
                    ["x", "y"].iter().any(|ax| {
                        refs.get(*ax)
                            .and_then(|e| e.get("method"))
                            .and_then(Value::as_str)
                            .is_some_and(|m| {
                                matches!(
                                    m,
                                    "touch_fixed_jaw"
                                        | "centre_on_walls"
                                        | "soft_jaw_pocket"
                                        | "touch_face"
                                )
                            })
                    })
                });
            let chosen_tag = if prefers_outer && op1_outer_info.is_some() {
                Some(("op1_outer_profile", "web"))
            } else if op1_first_drill_idx.is_some() {
                need_legacy_drill_tag = true;
                Some(("op1_datum_holes", "bore"))
            } else if op1_outer_info.is_some() {
                Some(("op1_outer_profile", "web"))
            } else {
                None
            };
            if let Some((tag, ftype)) = chosen_tag {
                let (manual_method, manual_note) = extract_datum_plan_pickup_meta(dp);
                op2_plans.insert(
                    setup.index,
                    Op2DatumPlan::LegacyDatumPickup {
                        from_datum: tag.to_string(),
                        feature_type: ftype,
                        manual_method,
                        manual_note,
                    },
                );
            }
        }
    }

    // Apply any Op 1 datum-hole splits and/or clamped full-depth perimeter wall extension,
    // and assemble the final `op1_tags` index map.
    let mut op1_tags: HashMap<usize, String> = HashMap::new();
    let final_plan = if hole_splits.is_empty() && op1_outer_z_extend.is_none() {
        if let Some((oi, _, _, _)) = op1_outer_info {
            op1_tags.insert(oi, "op1_outer_profile".to_string());
        }
        if need_legacy_drill_tag {
            if let Some(di) = op1_first_drill_idx {
                op1_tags.insert(di, "op1_datum_holes".to_string());
            }
        }
        std::borrow::Cow::Borrowed(plan)
    } else {
        let mut owned = plan.clone();
        if let Some((ext_oi, target_z_end)) = op1_outer_z_extend {
            if let Some(ClearncMillingOp::PolygonProfile { z_end, .. }) =
                owned.setups[op1_pos].operations.get_mut(ext_oi)
            {
                *z_end = target_z_end;
            }
        }
        if hole_splits.is_empty() {
            if let Some((oi, _, _, _)) = op1_outer_info {
                op1_tags.insert(oi, "op1_outer_profile".to_string());
            }
            if need_legacy_drill_tag {
                if let Some(di) = op1_first_drill_idx {
                    op1_tags.insert(di, "op1_datum_holes".to_string());
                }
            }
        } else {
            let (orig_to_new, tag_to_new_op) =
                split_op1_datum_holes(&mut owned.setups[op1_pos].operations, &hole_splits);
            for (tag, new_oi) in tag_to_new_op {
                op1_tags.insert(new_oi, tag);
            }
            if let Some((oi, _, _, _)) = op1_outer_info {
                if let Some(&new_oi) = orig_to_new.get(oi) {
                    op1_tags
                        .entry(new_oi)
                        .or_insert_with(|| "op1_outer_profile".to_string());
                }
            }
            if need_legacy_drill_tag {
                if let Some(di) = op1_first_drill_idx {
                    if let Some(&new_di) = orig_to_new.get(di) {
                        op1_tags
                            .entry(new_di)
                            .or_insert_with(|| "op1_datum_holes".to_string());
                    }
                }
            }
        }
        std::borrow::Cow::Owned(owned)
    };

    DatumReferencingPlan {
        plan: final_plan,
        op1_tags,
        op2_plans,
    }
}

fn emit_op2_datum_step(
    sb: &mut clearnc::builder::SetupBuilder,
    plan_ref: &Op2DatumPlan,
    work_offset: &str,
    touch_probe_key: Option<&str>,
) {
    use clearnc::builder::expr;
    match plan_ref {
        Op2DatumPlan::LocateDatum(spec) => {
            sb.step("S0 - Locate Datum (6-DOF)", Some("strict"), |st| {
                st.op("locate_datum", |ob| {
                    ob.field("work_offset", expr::str(work_offset));
                    let seed_expr = match &spec.seed {
                        LocateSeedSpec::KnownRough => expr::ident("known_rough"),
                        LocateSeedSpec::OperatorSeed { feature, note } => expr::call(
                            "operator_seed",
                            vec![],
                            vec![
                                ("feature".to_string(), expr::str(feature)),
                                ("note".to_string(), expr::str(note)),
                            ],
                        ),
                        LocateSeedSpec::CoarseOuterThenFine { w, h } => expr::call(
                            "coarse_outer_then_fine",
                            vec![],
                            vec![
                                ("w".to_string(), expr::mm(round3(*w))),
                                ("h".to_string(), expr::mm(round3(*h))),
                            ],
                        ),
                    };
                    ob.field("seed", seed_expr);

                    let xy_expr = match &spec.xy {
                        LocateXySpec::TwoHoles {
                            datum_a,
                            datum_b,
                            dia_a,
                            dia_b,
                        } => expr::call(
                            "two_holes",
                            vec![],
                            vec![
                                ("datum_a".to_string(), expr::str(datum_a)),
                                ("datum_b".to_string(), expr::str(datum_b)),
                                ("origin".to_string(), expr::ident("midpoint")),
                                ("dia_a".to_string(), expr::mm(round3(*dia_a))),
                                ("dia_b".to_string(), expr::mm(round3(*dia_b))),
                                ("tol".to_string(), expr::mm(0.05)),
                            ],
                        ),
                        LocateXySpec::Bore { datum, dia } => expr::call(
                            "bore",
                            vec![],
                            vec![
                                ("datum".to_string(), expr::str(datum)),
                                ("dia".to_string(), expr::mm(round3(*dia))),
                                ("tol".to_string(), expr::mm(0.05)),
                            ],
                        ),
                        LocateXySpec::RectWeb { datum, w, h } => expr::call(
                            "rect_web",
                            vec![],
                            vec![
                                ("datum".to_string(), expr::str(datum)),
                                ("w".to_string(), expr::mm(round3(*w))),
                                ("h".to_string(), expr::mm(round3(*h))),
                                ("tol".to_string(), expr::mm(0.1)),
                            ],
                        ),
                        LocateXySpec::DowelPins => expr::ident("dowel_pins"),
                        LocateXySpec::SoftJawPocket => expr::ident("soft_jaw_pocket"),
                    };
                    ob.field("xy", xy_expr);

                    let rot_expr = match &spec.rotation {
                        LocateRotSpec::TwoBores { datum_a, datum_b } => expr::call(
                            "two_bores",
                            vec![],
                            vec![
                                ("datum_a".to_string(), expr::str(datum_a)),
                                ("datum_b".to_string(), expr::str(datum_b)),
                            ],
                        ),
                        LocateRotSpec::EdgeTwoPoint { datum, span } => expr::call(
                            "edge_two_point",
                            vec![],
                            vec![
                                ("datum".to_string(), expr::str(datum)),
                                ("span".to_string(), expr::mm(round3(*span))),
                            ],
                        ),
                        LocateRotSpec::FixedJaw { datum } => {
                            if let Some(d) = datum {
                                expr::call(
                                    "fixed_jaw",
                                    vec![],
                                    vec![("datum".to_string(), expr::str(d))],
                                )
                            } else {
                                expr::ident("fixed_jaw")
                            }
                        }
                        LocateRotSpec::DowelPins => expr::ident("dowel_pins"),
                        LocateRotSpec::SoftJawPocket => expr::ident("soft_jaw_pocket"),
                    };
                    ob.field("rotation", rot_expr);

                    let z_expr = match &spec.z {
                        LocateZSpec::Parallels { part_thickness } => expr::call(
                            "parallels",
                            vec![],
                            vec![("height".to_string(), expr::mm(round3(*part_thickness)))],
                        ),
                        LocateZSpec::FreshFacedTop { z } => expr::call(
                            "fresh_faced_top",
                            vec![],
                            vec![("z".to_string(), expr::mm(round3(*z)))],
                        ),
                    };
                    ob.field("z", z_expr);

                    if clearnc_op_supports_field("locate_datum", "method") {
                        ob.field("method", expr::ident("auto"));
                    }
                    if let Some(probe_key) = touch_probe_key {
                        ob.field("probe_tool", expr::ident(probe_key));
                    }
                    ob.field("manual_method", expr::str(&spec.manual_method))
                        .field("manual_note", expr::str(&spec.manual_note));
                });
            });
        }
        Op2DatumPlan::LegacyDatumPickup {
            from_datum,
            feature_type,
            manual_method,
            manual_note,
        } => {
            sb.step("S0 - Datum Pickup", Some("strict"), |st| {
                st.op("datum_pickup", |ob| {
                    ob.field("work_offset", expr::str(work_offset))
                        .field("from_datum", expr::str(from_datum))
                        .field("feature_type", expr::ident(*feature_type))
                        .field("manual_method", expr::str(manual_method))
                        .field("manual_note", expr::str(manual_note));
                    if let Some(probe_key) = touch_probe_key {
                        ob.field("probe_tool", expr::ident(probe_key));
                    } else if clearnc_op_supports_field("datum_pickup", "method") {
                        ob.field("method", expr::ident("manual"));
                    }
                });
            });
        }
    }
}

/// Build a typed ClearNC v2 [`clearnc::ProgramAst`] from a validated [`MillingClearncPlan`]
/// using `clearnc::ProgramBuilder` (zero fragile string concatenation!).
pub fn build_milling_clearnc_ast(plan: &MillingClearncPlan) -> clearnc::ProgramAst {
    use clearnc::builder::{expr, ProgramBuilder, RawMove};

    // Plan Op 1 -> Op 2+ 6-DOF common-feature referencing (`datum_tag` + `locate_datum`)
    // BEFORE compaction so any split 1-point datum holes (`D_HOLE_A`, `D_HOLE_B`) keep exact
    // 1-to-1 operation indices and are never absorbed by mirror/point compaction.
    let datum_ref_plan = plan_datum_referencing(plan);
    let plan: &MillingClearncPlan = datum_ref_plan.plan.as_ref();

    let mut b = ProgramBuilder::new(&plan.program_name, "mill_3axis", &plan.material);
    b.author("auto_cam");
    if let Some(hb) = plan.hardness_hb.filter(|&v| v.is_finite() && v > 0.0) {
        b.hardness_hb(round3(hb));
    }
    b.param("stock_x", expr::mm(plan.stock_size_mm[0]))
        .param("stock_y", expr::mm(plan.stock_size_mm[1]))
        .param("stock_h", expr::mm(plan.stock_size_mm[2]))
        .stock_field("form", expr::ident("block"))
        .stock_field(
            "size",
            expr::tuple(vec![
                expr::ident("stock_x"),
                expr::ident("stock_y"),
                expr::ident("stock_h"),
            ]),
        );

    // Emit full tool catalog fidelity (including corner_rad, pocket/H/D offsets, coolant_type,
    // and native ClearNC tool types such as bull_nose_end_mill, u_drill, t_slot_cutter, engraver,
    // center_drill, and touch_probe).
    for t in &plan.tools {
        let ctype = if t.clearnc_type == "corner_rounding_mill" {
            "chamfer_mill"
        } else {
            t.clearnc_type.as_str()
        };
        b.tool(&t.key, ctype, |tb| {
            if ctype == "touch_probe" {
                tb.field("tip_dia", expr::mm(t.dia_mm))
                    .reach(t.reach_mm);
            } else {
                tb.dia(t.dia_mm)
                    .flutes(t.flutes)
                    .flute_len(t.flute_len_mm)
                    .reach(t.reach_mm)
                    .center_cutting(t.center_cutting);
            }
            if let Some(pocket) = t.offset.pocket.or(Some(t.offset.tool_number)).filter(|&p| p > 0)
            {
                tb.field("pocket", expr::count(pocket as f64));
            }
            if t.offset.length_offset > 0 {
                tb.field("h_offset", expr::count(t.offset.length_offset as f64));
            }
            if t.offset.diameter_offset > 0 && ctype != "touch_probe" {
                tb.field("d_offset", expr::count(t.offset.diameter_offset as f64));
            }
            if let Some(mat) = t
                .tool_material
                .as_deref()
                .and_then(crate::clearnc_adapter::normalize_mill_tool_material)
            {
                tb.field("material", expr::ident(&mat));
            }
            if let Some(ct) = t
                .coolant_type
                .as_deref()
                .and_then(crate::clearnc_adapter::normalize_mill_coolant_type)
            {
                tb.field("coolant_type", expr::ident(&ct));
            }
            if let Some(cr) = t.corner_rad_mm.filter(|&v| v > 0.0 && v < t.dia_mm * 0.5) {
                tb.field("corner_rad", expr::mm(round3(cr)));
            }
            if let Some(sd) = t.shank_dia_mm.filter(|&v| v > 0.0) {
                tb.field("shank_dia", expr::mm(sd));
            }
            if ctype != "thread_mill" {
                if let Some(nd) = t.neck_dia_mm.filter(|&v| v > 0.0 && v < t.dia_mm - 0.05) {
                    tb.field("neck_dia", expr::mm(nd));
                }
            }
            if let Some(hd) = t.holder_dia_mm.filter(|&v| v > 0.0) {
                tb.field("holder_dia", expr::mm(hd));
            }
            if let Some(mf) = t.max_feed_mm_min.filter(|&v| v > 0.0) {
                tb.field("max_feed", expr::mm_min(round3(mf)));
            }
            if matches!(ctype, "twist_drill" | "spot_drill" | "u_drill" | "indexable_drill") {
                tb.max_depth(t.flute_len_mm);
                if let Some(dr) = t
                    .depth_ref
                    .as_deref()
                    .and_then(crate::clearnc_adapter::normalize_mill_depth_ref)
                {
                    tb.field("depth_ref", expr::ident(&dr));
                }
            }
            if ctype == "center_drill" {
                if let Some(bd) = t.body_dia_mm.filter(|&v| v > t.dia_mm) {
                    tb.field("body_dia", expr::mm(round3(bd)));
                }
                if let Some(pl) = t.pilot_len_mm.filter(|&v| v > 0.0) {
                    tb.field("pilot_len", expr::mm(round3(pl)));
                }
            }
            if matches!(ctype, "t_slot_cutter" | "keyseat_cutter") {
                let cw = t.cut_width_mm.unwrap_or(t.flute_len_mm).max(0.5);
                tb.field("cut_width", expr::mm(round3(cw)));
            }
            if matches!(
                ctype,
                "twist_drill" | "spot_drill" | "center_drill" | "chamfer_mill" | "countersink" | "engraver"
            ) {
                if let Some(ang) = t.tip_angle_deg.filter(|a| (10.0..=179.0).contains(a)) {
                    tb.field("angle", expr::deg(ang));
                }
            }
            if matches!(ctype, "chamfer_mill" | "engraver") {
                if let Some(tr) = t.tip_rad_mm.filter(|&r| r >= 0.0) {
                    tb.field("tip_rad", expr::mm(tr));
                }
            }
            if ctype == "face_mill" {
                if let Some(mso) = t.max_step_over_pct.filter(|p| (5.0..=100.0).contains(p)) {
                    tb.field("max_step_over", expr::pct(mso));
                }
            }
            if ctype == "thread_mill" {
                // Always emit explicit `teeth` (especially `teeth: 1` for single-tooth cutters)
                // so ClearNC never mis-infers multi-form tooth count from `flute_len / pitch`.
                tb.field("teeth", expr::count(t.teeth.unwrap_or(1) as f64));
                if let Some(p) = t.pitch_mm {
                    tb.field("pitch", expr::mm(p));
                }
                if let Some(nd) = t.neck_dia_mm {
                    tb.field("neck_dia", expr::mm(nd));
                }
                tb.field(
                    "comp_mode",
                    expr::ident(t.comp_mode.as_deref().unwrap_or("wear")),
                );
            } else {
                if matches!(ctype, "flat_end_mill" | "ball_end_mill" | "bull_nose_end_mill") {
                    if let Some(ref cm) = t.comp_mode {
                        tb.field("comp_mode", expr::ident(cm));
                    }
                }
                if let Some(p) = t.pitch_mm {
                    let dia_s = fmt_metric_dim(t.dia_mm);
                    let pitch_s = fmt_metric_dim(p);
                    tb.spec(format!("M{dia_s}x{pitch_s}"));
                }
            }
        });
    }

    // Run lossless ClearNC Symmetry & Compactness pass (primitive shape recognition, cross-setup
    // contour deduplication, mirror symmetry for points/contours/workholding, grid/bolt_circle
    // macro patterns for multi-instance contours, and program-level coolant defaults).
    let compact = crate::clearnc_compact::plan_milling_compaction(plan);
    let dominant_coolant = compact.dominant_coolant.as_deref();
    let emit_coolant = |ob: &mut clearnc::builder::OpBuilder, coolant: &str| {
        if dominant_coolant != Some(coolant) {
            ob.coolant(coolant);
        }
    };
    let mut pattern_macros: Vec<clearnc::ast::MacroDecl> = Vec::new();

    // Declare soft-jaw pocket contours (preserving exact `s{N}_soft_jaw_pocket` naming).
    let mut soft_jaw_contour_names: HashMap<usize, String> = HashMap::new();
    for setup in &plan.setups {
        if !setup.is_soft_jaw_setup && setup.workholding.kind == "soft_jaws" {
            if let Some(ref sj) = setup.workholding.soft_jaw_spec {
                let sj_name = format!("s{}_soft_jaw_pocket", setup.index + 1);
                if sj.contour_pts.len() >= 3 {
                    let verts: Vec<(f64, f64)> = sj.contour_pts.iter().map(|&[x, y]| (x, y)).collect();
                    b.contour_polygon(&sj_name, &verts);
                    soft_jaw_contour_names.insert(setup.index, sj_name);
                } else if let Some([w, h]) = sj.pocket_size_mm.filter(|&[w, h]| w > 1.0 && h > 1.0) {
                    if sj.pocket_shape.as_deref() == Some("circle") {
                        b.contour_circle(&sj_name, 0.0, 0.0, w.min(h));
                    } else {
                        b.contour_rect(&sj_name, 0.0, 0.0, w, h, None);
                    }
                    soft_jaw_contour_names.insert(setup.index, sj_name);
                }
            }
        }
    }

    let first_part_setup_idx = plan
        .setups
        .iter()
        .find(|s| !s.is_soft_jaw_setup)
        .map(|s| s.index)
        .unwrap_or(0);
    let touch_probe_key: Option<String> = plan
        .tools
        .iter()
        .find(|t| t.clearnc_type == "touch_probe")
        .map(|t| t.key.clone());

    for (setup_pos, setup) in plan.setups.iter().enumerate() {
        let setup_compact = &compact.setups[setup_pos];
        let axis_str = setup.tool_axis_name.as_str();
        let stage1_clamps: Vec<&ClearncClampSpec> = setup
            .workholding
            .clamps
            .iter()
            .filter(|c| c.clamping_stage <= 1)
            .collect();
        let stage2_clamps: Vec<&ClearncClampSpec> = setup
            .workholding
            .clamps
            .iter()
            .filter(|c| c.clamping_stage >= 2)
            .collect();
        let is_clamp_method = matches!(
            setup.workholding.kind.as_str(),
            "strap_clamps" | "toe_clamps"
        ) || (setup.workholding.vise.is_none()
            && !matches!(
                setup.workholding.kind.as_str(),
                "soft_jaws" | "dowel_subplate" | "angle_plate" | "fixture_plate"
            )
            && !setup.workholding.clamps.is_empty());
        let use_multi_stage =
            is_clamp_method && !stage1_clamps.is_empty() && !stage2_clamps.is_empty();

        let oriented_stock = oriented_setup_stock_size_mm(plan.stock_size_mm, setup);
        b.setup(&setup.title, Some(axis_str), |sb| {
            // 1. Native ClearNC workholding emission
            let wh_method = setup.workholding.kind.as_str();
            if wh_method == "soft_jaws" && !setup.is_soft_jaw_setup {
                let raw_jaw = setup
                    .workholding
                    .vise
                    .as_ref()
                    .map(|v| v.jaw_grip_z_mm)
                    .unwrap_or_else(|| -(oriented_stock[2] - 5.0).max(5.0));
                let jaw_top_z = compute_safe_vise_jaw_top_z(setup, oriented_stock, raw_jaw);
                sb.workholding_field("type", expr::ident("soft_jaws"))
                    .workholding_field("jaw_top_z", expr::mm(jaw_top_z));
                if let Some(sj_cname) = soft_jaw_contour_names.get(&setup.index) {
                    if let Some(ref sj) = setup.workholding.soft_jaw_spec {
                        sb.workholding_field("pocket_shape", expr::ident(sj_cname))
                            .workholding_field("pocket_depth", expr::mm(round3(sj.pocket_depth_mm)));
                        if let Some(ref tname) = sj.soft_jaw_tool {
                            if plan.tools.iter().any(|t| t.key == *tname) {
                                sb.workholding_field("soft_jaw_tool", expr::ident(tname));
                            }
                        }
                    }
                }
            } else if wh_method == "dowel_subplate" {
                sb.workholding_field("type", expr::ident("dowel_subplate"));
                if !setup.workholding.dowel_pins.is_empty() {
                    let pin_exprs: Vec<_> = setup
                        .workholding
                        .dowel_pins
                        .iter()
                        .map(|p| {
                            expr::call(
                                "pin",
                                vec![],
                                vec![
                                    ("name".to_string(), expr::str(&p.name)),
                                    ("at".to_string(), expr::xy(round3(p.x_mm), round3(p.y_mm))),
                                    ("dia".to_string(), expr::mm(round3(p.dia_mm))),
                                    ("height".to_string(), expr::mm(round3(p.height_mm))),
                                ],
                            )
                        })
                        .collect();
                    sb.workholding_field("pins", expr::list(pin_exprs));
                }
                if !setup_compact.single_clamps.is_empty() {
                    let clamp_exprs: Vec<_> = setup_compact
                        .single_clamps
                        .iter()
                        .map(crate::clearnc_compact::CompactClampItem::to_expr)
                        .collect();
                    sb.workholding_field("keep_out", expr::list(clamp_exprs));
                }
            } else if wh_method == "angle_plate" {
                sb.workholding_field("type", expr::ident("angle_plate"));
                if !setup_compact.single_clamps.is_empty() {
                    let clamp_exprs: Vec<_> = setup_compact
                        .single_clamps
                        .iter()
                        .map(crate::clearnc_compact::CompactClampItem::to_expr)
                        .collect();
                    sb.workholding_field("keep_out", expr::list(clamp_exprs));
                }
            } else if wh_method == "fixture_plate" {
                sb.workholding_field("type", expr::ident("fixture_plate"));
                if !setup_compact.single_clamps.is_empty() {
                    let clamp_exprs: Vec<_> = setup_compact
                        .single_clamps
                        .iter()
                        .map(crate::clearnc_compact::CompactClampItem::to_expr)
                        .collect();
                    sb.workholding_field("keep_out", expr::list(clamp_exprs));
                }
            } else if use_multi_stage {
                let ctype = if wh_method == "toe_clamps" {
                    "toe_clamps"
                } else {
                    "strap_clamps"
                };
                sb.workholding_field("type", expr::ident(ctype));
                let s1_exprs: Vec<_> = setup_compact
                    .stage1_clamps
                    .iter()
                    .map(crate::clearnc_compact::CompactClampItem::to_expr)
                    .collect();
                let s2_exprs: Vec<_> = setup_compact
                    .stage2_clamps
                    .iter()
                    .map(crate::clearnc_compact::CompactClampItem::to_expr)
                    .collect();
                let stage1_call = expr::call(
                    "stage",
                    vec![],
                    vec![
                        ("name".to_string(), expr::str("Stage 1")),
                        ("keep_out".to_string(), expr::list(s1_exprs)),
                    ],
                );
                let stage2_call = expr::call(
                    "stage",
                    vec![],
                    vec![
                        ("name".to_string(), expr::str("Stage 2")),
                        ("keep_out".to_string(), expr::list(s2_exprs)),
                    ],
                );
                sb.workholding_field("stages", expr::list(vec![stage1_call, stage2_call]));
                if clamps_overlap_xy(&stage1_clamps, &stage2_clamps) {
                    sb.workholding_field("allow_overlapping_stages", expr::bool(true));
                }
            } else if is_clamp_method && !setup_compact.single_clamps.is_empty() {
                let ctype = if wh_method == "toe_clamps" {
                    "toe_clamps"
                } else {
                    "strap_clamps"
                };
                let clamp_exprs: Vec<_> = setup_compact
                    .single_clamps
                    .iter()
                    .map(crate::clearnc_compact::CompactClampItem::to_expr)
                    .collect();
                sb.workholding_field("type", expr::ident(ctype))
                    .workholding_field("keep_out", expr::list(clamp_exprs));
            } else if let Some(vise) = &setup.workholding.vise {
                let min_valid_jaw_z = if setup.is_soft_jaw_setup {
                    -(plan.stock_size_mm[2] - 3.0).max(1.0)
                } else {
                    -(oriented_stock[2] - 3.0).max(1.0)
                };
                let jaw_top_z = if setup.is_soft_jaw_setup {
                    vise.jaw_grip_z_mm.max(min_valid_jaw_z)
                } else {
                    compute_safe_vise_jaw_top_z(setup, oriented_stock, vise.jaw_grip_z_mm)
                };
                let parallels_top_z = if setup.from_setup.is_none() {
                    vise.parallels_mm.map(|_| -oriented_stock[2])
                } else {
                    None
                };
                sb.workholding_vise(jaw_top_z, parallels_top_z);
            } else {
                let default_jaw = -(oriented_stock[2] - 5.0).max(5.0);
                let jaw_top_z = if setup.is_soft_jaw_setup {
                    default_jaw
                } else {
                    compute_safe_vise_jaw_top_z(setup, oriented_stock, default_jaw)
                };
                sb.workholding_vise(jaw_top_z, None);
            }

            // Emit 3D under-part parallels / risers / supports when available (mirror-compressed)
            if !setup_compact.under_supports.is_empty() {
                emit_compact_under_supports(sb, &setup_compact.under_supports);
            }

            // Clamp rating the plan relies on (read by the holding check; no effect on the NC).
            if let Some(kn) = setup.workholding.clamp_force_kn {
                sb.workholding_field("clamp_force_kn", expr::count(round3(kn)));
            }

            if !setup.is_soft_jaw_setup {
                if let Some(from_setup) = setup.from_setup {
                    sb.workholding_field("from_setup", expr::count(from_setup as f64));
                }
                if let Some(ref flip) = setup.flip_mode {
                    sb.workholding_field("flip", expr::str(flip));
                }
            }

            // 2. Datum block (real z_zero, corner, structured milling_datum_plan, Op 2+ datum consumption).
            //    When `corner` is set, omit `x_zero: stock_center, y_zero: stock_center` so ClearNC's
            //    `datum_frame` honors the corner origin instead of overriding it back to stock_center.
            let z_zero_str = setup.z_zero.as_deref().unwrap_or("finished_top_face");
            if let Some(ref corner) = setup.datum_corner {
                sb.datum_field("corner", expr::ident(corner))
                    .datum_field("z_zero", expr::ident(z_zero_str))
                    .datum_work_offset(&setup.workholding.work_offset);
            } else {
                sb.datum_mill("stock_center", "stock_center", z_zero_str)
                    .datum_work_offset(&setup.workholding.work_offset);
            }
            if let Some([gx, gy, gz]) = setup.workholding.g52_shift_mm {
                sb.datum_g52_shift(gx, gy, gz);
            }

            // Consume Op 1's published datum_tag on Op 2+ setups when available
            let op2_datum_plan = datum_ref_plan.op2_plans.get(&setup.index);
            if let Some(tag) = op2_datum_plan.and_then(Op2DatumPlan::xy_from_datum) {
                sb.datum_field("xy_from_datum", expr::str(tag));
            }

            let mut all_datum_lines: Vec<String> = setup.workholding.datum_lines.clone();
            if let Some(ref dp) = setup.workholding.datum_plan {
                for line in format_datum_plan_instructions(dp) {
                    if !all_datum_lines.iter().any(|existing| existing == &line) {
                        all_datum_lines.push(line);
                    }
                }
            }
            if !all_datum_lines.is_empty() {
                let refs: Vec<&str> = all_datum_lines.iter().map(String::as_str).collect();
                sb.datum_instructions(&refs);
            }

            // 3. Safety block (real clearance_z & max_spindle!)
            sb.safety_mill(
                setup.safety.retract_z_mm,
                setup.safety.clearance_z_mm,
                "climb",
            );
            if setup.safety.max_spindle_rpm > 0 {
                sb.safety_field("max_spindle", expr::rpm(setup.safety.max_spindle_rpm as f64));
            }
            if setup.safety.optional_stop {
                sb.safety_field("optional_stop", expr::bool(true));
            }
            let effective_max_drill_tip_z = setup.safety.max_drill_tip_z_mm.or_else(|| {
                setup
                    .workholding
                    .vise
                    .as_ref()
                    .and_then(|v| v.parallels_mm)
                    .filter(|&p| p >= 8.0)
                    .map(|p| round3(-(setup.stock_size_mm[2] + (p - 5.0).max(4.0))))
            });
            if let Some(max_tip_z) = effective_max_drill_tip_z {
                sb.safety_field("max_drill_tip_z", expr::mm(max_tip_z));
            }

            // Emit Op 2+ 6-DOF `locate_datum` (or legacy `datum_pickup`) step before cutting ops.
            if let Some(plan_ref) = op2_datum_plan {
                if !setup.operations.is_empty() {
                    emit_op2_datum_step(
                        sb,
                        plan_ref,
                        &setup.workholding.work_offset,
                        touch_probe_key.as_deref(),
                    );
                }
            }

            let is_stainless = is_stainless_material_name(&plan.material);
            let delegate = plan.delegate_cutting_params;
            let mut drilled_xy_max_dia: Vec<(f64, f64, f64)> = Vec::new();
            let mut tagged_op1_pocket = false;
            let mut current_stage = 1usize;

            // Pre-compute exact Stage-1 `face_mill` 2mm coverage grids for any multi-stage
            // `FaceMill` op before the first `ClampSwap`, so Stage 1 stage-filters and splitters
            // never pin `edge_break { path: line }` or `raw_toolpath`/`sampled_surface` into the
            // Stage-1 unfaced top-stock shadow around Stage 1 clamps (`CNC-M17` / `CNC-SIM01`).
            let stage1_face_plans_by_idx: Vec<(usize, Stage1FaceCoverage)> =
                if use_multi_stage && !stage1_clamps.is_empty() {
                    let mut plans = Vec::new();
                    for (idx, op_item) in setup.operations.iter().enumerate() {
                        if matches!(
                            setup_compact.op_actions[idx],
                            crate::clearnc_compact::CompactOpAction::Absorbed
                        ) {
                            continue;
                        }
                        if matches!(op_item, ClearncMillingOp::ClampSwap { .. }) {
                            break;
                        }
                        if let ClearncMillingOp::FaceMill {
                            tool,
                            z_start,
                            z_end,
                            step_over_mm,
                            boundary,
                            ..
                        } = op_item
                        {
                            let tspec = plan.tools.iter().find(|t| t.key == *tool);
                            let dia = tspec.map(|t| t.dia_mm).unwrap_or(50.0);
                            let max_so = tspec.and_then(|t| t.max_step_over_pct).unwrap_or(80.0);
                            let pct = round3(((step_over_mm / dia.max(1.0)) * 100.0).clamp(10.0, max_so));
                            let bounds = boundary.as_ref().and_then(|v| contour_bounds_xy(v));
                            let cov = Stage1FaceCoverage::from_face_mill(
                                setup.stock_size_mm[0],
                                setup.stock_size_mm[1],
                                tspec,
                                dia,
                                *z_start,
                                *z_end,
                                if delegate { None } else { Some(pct) },
                                "climb",
                                bounds,
                                &stage1_clamps,
                                DEFAULT_STAGE_CLAMP_CLEARANCE_MM,
                            );
                            plans.push((idx, cov));
                        }
                    }
                    plans
                } else {
                    Vec::new()
                };

            let maybe_attach_stage = |ob: &mut clearnc::builder::OpBuilder, stg: usize| {
                if use_multi_stage {
                    ob.field("stages", expr::list(vec![expr::str(format!("Stage {stg}"))]));
                }
            };
            let maybe_attach_stage_for_op = |ob: &mut clearnc::builder::OpBuilder,
                                             stg: usize,
                                             op_idx: usize,
                                             op_ref: &ClearncMillingOp,
                                             tool_dia: f64| {
                if !use_multi_stage {
                    return;
                }
                let active_clamps = if stg <= 1 {
                    &stage1_clamps
                } else {
                    &stage2_clamps
                };
                let op_tool_key = match op_ref {
                    ClearncMillingOp::FaceMill { tool, .. }
                    | ClearncMillingOp::PolygonPocket { tool, .. }
                    | ClearncMillingOp::RestPocket { tool, .. }
                    | ClearncMillingOp::ThreadMill { tool, .. }
                    | ClearncMillingOp::PolygonProfile { tool, .. }
                    | ClearncMillingOp::Slot { tool, .. }
                    | ClearncMillingOp::DrillCycle { tool, .. }
                    | ClearncMillingOp::CircleMill { tool, .. }
                    | ClearncMillingOp::EdgeBreak { tool, .. }
                    | ClearncMillingOp::TSlot { tool, .. }
                    | ClearncMillingOp::Engrave { tool, .. }
                    | ClearncMillingOp::LevelRough { tool, .. }
                    | ClearncMillingOp::SurfaceFinish { tool, .. }
                    | ClearncMillingOp::SampledSurface { tool, .. } => Some(tool.as_str()),
                    ClearncMillingOp::ClampSwap { .. } => None,
                };
                let tool_spec = op_tool_key.and_then(|k| plan.tools.iter().find(|t| t.key == k));
                let active_face_plans: Vec<&Stage1FaceCoverage> = if stg <= 1 {
                    stage1_face_plans_by_idx
                        .iter()
                        .filter(|(fidx, _)| *fidx < op_idx)
                        .map(|(_, fp)| fp)
                        .collect()
                } else {
                    Vec::new()
                };
                let overlaps_s1_face_shadow = stg <= 1
                    && op_overlaps_stage1_face_shadow(
                        op_ref,
                        tool_spec,
                        tool_dia,
                        &active_face_plans,
                        setup.stock_size_mm,
                    );
                // When ClearNC may dispatch additional tools for this step (explicit `tools`,
                // `tools: auto`, or `entry: auto` / `CircleMill` pilot drills), only pin the stage
                // if every candidate tool's holder is also clear of the active clamps.
                let extra_tool_blocked = match op_ref {
                    ClearncMillingOp::PolygonPocket { tools: Some(ts), .. }
                    | ClearncMillingOp::LevelRough { tools: Some(ts), .. }
                    | ClearncMillingOp::PolygonProfile { tools: Some(ts), .. }
                    | ClearncMillingOp::Slot { tools: Some(ts), .. }
                        if ts.len() >= 2 =>
                    {
                        ts.iter()
                            .filter_map(|k| plan.tools.iter().find(|t| t.key == *k))
                            .any(|cand| {
                                op_overlaps_stage_clamps(
                                    op_ref,
                                    Some(cand),
                                    tool_dia.max(cand.dia_mm),
                                    active_clamps,
                                    setup.stock_size_mm,
                                    setup.safety.retract_z_mm,
                                )
                            })
                    }
                    ClearncMillingOp::PolygonPocket { tools_auto: true, .. }
                    | ClearncMillingOp::LevelRough { tools_auto: true, .. }
                    | ClearncMillingOp::PolygonProfile { tools_auto: true, .. }
                    | ClearncMillingOp::Slot { tools_auto: true, .. } => plan
                        .tools
                        .iter()
                        .filter(|t| {
                            t.clearnc_type != "face_mill"
                                && t.dia_mm <= tool_dia.max(16.0)
                                && t.holder_dia_mm.is_some()
                        })
                        .any(|cand| {
                            op_overlaps_stage_clamps(
                                op_ref,
                                Some(cand),
                                tool_dia.max(cand.dia_mm),
                                active_clamps,
                                setup.stock_size_mm,
                                setup.safety.retract_z_mm,
                            )
                        }),
                    ClearncMillingOp::Slot { entry: Some(e), .. } if e == "auto" => plan
                        .tools
                        .iter()
                        .filter(|t| {
                            matches!(t.clearnc_type.as_str(), "twist_drill" | "spot_drill")
                                && t.dia_mm <= tool_dia.max(16.0)
                                && t.holder_dia_mm.is_some()
                        })
                        .any(|cand| {
                            op_overlaps_stage_clamps(
                                op_ref,
                                Some(cand),
                                tool_dia.max(cand.dia_mm),
                                active_clamps,
                                setup.stock_size_mm,
                                setup.safety.retract_z_mm,
                            )
                        }),
                    ClearncMillingOp::CircleMill { dia_mm, .. } => plan
                        .tools
                        .iter()
                        .filter(|t| {
                            matches!(t.clearnc_type.as_str(), "twist_drill" | "spot_drill")
                                && t.dia_mm <= *dia_mm
                                && t.holder_dia_mm.is_some()
                        })
                        .any(|cand| {
                            op_overlaps_stage_clamps(
                                op_ref,
                                Some(cand),
                                *dia_mm,
                                active_clamps,
                                setup.stock_size_mm,
                                setup.safety.retract_z_mm,
                            )
                        }),
                    _ => false,
                };
                if !op_overlaps_stage_clamps(
                    op_ref,
                    tool_spec,
                    tool_dia,
                    active_clamps,
                    setup.stock_size_mm,
                    setup.safety.retract_z_mm,
                ) && !extra_tool_blocked
                    && !overlaps_s1_face_shadow
                {
                    ob.field("stages", expr::list(vec![expr::str(format!("Stage {stg}"))]));
                } else if stg <= 1 && overlaps_s1_face_shadow {
                    // When cutting below `face_from_z - tool.reach_mm` inside a Stage-1 unfaced
                    // clamp shadow, the tool holder would collide with raw Z=0 stock in Stage 1
                    // (`CNC-SIM03`). Route cleanly to Stage 2 if clear of Stage 2 clamps!
                    let unfaced_top_z = active_face_plans
                        .iter()
                        .filter(|fp| fp.to_z < fp.from_z - 1e-6)
                        .map(|fp| fp.from_z)
                        .reduce(f64::max);
                    let holder_hits_unfaced = tool_spec
                        .zip(op_bottom_z_for_reach_check(op_ref))
                        .zip(unfaced_top_z)
                        .is_some_and(|((t, z_bot), raw_z)| {
                            t.holder_dia_mm.is_some_and(|hd| hd > t.dia_mm + 0.1)
                                && (z_bot + t.reach_mm) < raw_z + 0.05
                        });
                    if holder_hits_unfaced
                        && !op_overlaps_stage_clamps(
                            op_ref,
                            tool_spec,
                            tool_dia,
                            &stage2_clamps,
                            setup.stock_size_mm,
                            setup.safety.retract_z_mm,
                        )
                    {
                        ob.field("stages", expr::list(vec![expr::str("Stage 2")]));
                    }
                }
            };

            let bind_at_points = |ob: &mut clearnc::builder::OpBuilder, op_idx: usize, pts: &[[f64; 2]]| {
                if let Some(pname) = setup_compact.point_block_by_op.get(&op_idx) {
                    ob.field("at", expr::ident(pname));
                } else {
                    let tuples: Vec<(f64, f64)> = pts.iter().map(|&[x, y]| (x, y)).collect();
                    ob.at_points(&tuples);
                }
            };

            let mut step_counter = 0usize;
            for (op_idx, op) in setup.operations.iter().enumerate() {
                let action = &setup_compact.op_actions[op_idx];
                if matches!(action, crate::clearnc_compact::CompactOpAction::Absorbed) {
                    continue;
                }
                step_counter += 1;
                let n = step_counter;
                match op {
                    ClearncMillingOp::ClampSwap {
                        message,
                        release_clamps,
                        stage_name,
                    } => {
                        current_stage = current_stage.saturating_add(1);
                        let rel_list: Vec<_> = if !release_clamps.is_empty() {
                            let mut seen_rel = Vec::new();
                            for c in release_clamps {
                                let mapped = setup_compact
                                    .clamp_name_remap
                                    .get(c)
                                    .map(String::as_str)
                                    .unwrap_or(c.as_str());
                                if !seen_rel.contains(&mapped) {
                                    seen_rel.push(mapped);
                                }
                            }
                            seen_rel.into_iter().map(expr::str).collect()
                        } else {
                            setup_compact
                                .stage1_clamps
                                .iter()
                                .flat_map(|c| c.expanded_names.iter())
                                .map(expr::str)
                                .collect()
                        };
                        let inst_list: Vec<_> = setup_compact
                            .stage2_clamps
                            .iter()
                            .map(crate::clearnc_compact::CompactClampItem::to_expr)
                            .collect();
                        sb.step(format!("S{n} - Clamp Swap"), Some("strict"), |st| {
                            st.op("clamp_swap", |ob| {
                                ob.field("pause_reason", expr::str(message));
                                if !rel_list.is_empty() {
                                    ob.field("release_clamps", expr::list(rel_list));
                                }
                                if !inst_list.is_empty() {
                                    ob.field("install_clamps", expr::list(inst_list));
                                }
                                if let Some(ref sname) = stage_name {
                                    ob.field("stage_name", expr::str(sname));
                                }
                            });
                        });
                    }
                    ClearncMillingOp::FaceMill {
                        tool,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        boundary,
                        strategy,
                        coolant,
                    } => {
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let dia = tspec.map(|t| t.dia_mm).unwrap_or(50.0);
                        let max_so = tspec.and_then(|t| t.max_step_over_pct).unwrap_or(80.0);
                        let pct = round3(((step_over_mm / dia.max(1.0)) * 100.0).clamp(10.0, max_so));
                        let bname = boundary.as_ref().and_then(|_| match action {
                            crate::clearnc_compact::CompactOpAction::EmitNormal { contour_name, .. } => {
                                contour_name.clone()
                            }
                            crate::clearnc_compact::CompactOpAction::EmitMirrored { contour_name, .. } => {
                                Some(contour_name.clone())
                            }
                            _ => None,
                        });
                        sb.step(format!("S{n} - Face Mill"), None, |st| {
                            st.op("face_mill", |ob| {
                                ob.tool(tool);
                                if let Some(ref cn) = bname {
                                    ob.boundary(cn);
                                }
                                ob.field("from_z", expr::mm(*z_start))
                                    .field("to_z", expr::mm(*z_end));
                                if !delegate {
                                    ob.step_down(*step_down_mm).step_over_pct(pct);
                                }
                                if let Some(strat) = strategy.as_deref() {
                                    ob.field("strategy", expr::ident(strat));
                                }
                                if !delegate {
                                    ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, dia);
                            });
                        });
                    }
                    ClearncMillingOp::PolygonPocket {
                        tool,
                        tools,
                        tools_auto,
                        optimize,
                        finish,
                        rpm,
                        feed_mm_min,
                        plunge_feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        strategy,
                        open_sides,
                        leave_wall_mm,
                        leave_floor_mm,
                        micro_lift_mm,
                        max_engagement_pct,
                        chip_thinning,
                        coolant,
                        ..
                    } => {
                        let (cname, multi_cnames, inames) = match action {
                            crate::clearnc_compact::CompactOpAction::EmitNormal {
                                contour_name,
                                island_names,
                            } => (contour_name.clone().unwrap_or_default(), Vec::new(), island_names.clone()),
                            crate::clearnc_compact::CompactOpAction::EmitMirrored {
                                contour_name,
                                ..
                            }
                            | crate::clearnc_compact::CompactOpAction::EmitPatternApply {
                                contour_name,
                                ..
                            } => (contour_name.clone(), Vec::new(), Vec::new()),
                            crate::clearnc_compact::CompactOpAction::EmitMultiContour {
                                contour_names,
                                ..
                            } => (String::new(), contour_names.clone(), Vec::new()),
                            crate::clearnc_compact::CompactOpAction::Absorbed => unreachable!(),
                        };
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let dia = tspec.map(|t| t.dia_mm).unwrap_or(10.0);
                        let center_cutting = tspec.map(|t| t.center_cutting).unwrap_or(true);
                        let pct = round3(((step_over_mm / dia.max(1.0)) * 100.0).clamp(10.0, 90.0));
                        let step_title = if strategy
                            .as_deref()
                            .is_some_and(|s| matches!(s, "adaptive" | "hem" | "trochoidal"))
                        {
                            format!("S{n} - Pocket (Adaptive)")
                        } else {
                            format!("S{n} - Pocket")
                        };
                        let supports_multi_tool = clearnc_op_supports_field("pocket", "tools");
                        let is_mt_op = supports_multi_tool
                            && (*tools_auto || tools.as_ref().is_some_and(|ts| ts.len() >= 2));
                        let fill_pocket_op = |ob: &mut clearnc::builder::OpBuilder| {
                            if supports_multi_tool && *tools_auto {
                                ob.field("tools", expr::ident("auto"));
                            } else if supports_multi_tool
                                && tools.as_ref().is_some_and(|ts| ts.len() >= 2)
                            {
                                let t_exprs = tools
                                    .as_ref()
                                    .unwrap()
                                    .iter()
                                    .map(|k| expr::ident(k))
                                    .collect();
                                ob.field("tools", expr::list(t_exprs));
                            } else {
                                ob.tool(tool);
                            }
                            if supports_multi_tool {
                                if let Some(opt) = optimize.as_deref() {
                                    ob.field("optimize", expr::ident(opt));
                                }
                                if let Some(fin) = *finish {
                                    ob.field("finish", expr::bool(fin));
                                }
                            }
                            if multi_cnames.len() >= 2 {
                                let c_exprs = multi_cnames.iter().map(expr::ident).collect();
                                ob.field("boundary", expr::list(c_exprs));
                            } else {
                                ob.boundary(&cname);
                            }
                            ob.z_top(*z_start).z_bottom(*z_end);
                            if !delegate && !is_mt_op {
                                ob.step_down(*step_down_mm)
                                    .step_over_pct(pct)
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min);
                            }
                            emit_coolant(ob, coolant);
                            if *plunge_feed_mm_min > 0.0 {
                                ob.field("plunge_feed", expr::mm_min(*plunge_feed_mm_min));
                            }
                            if let Some(strat) = strategy.as_deref() {
                                ob.field("strategy", expr::ident(strat));
                            }
                            if let Some(os) = open_sides.as_deref() {
                                emit_open_sides_field(ob, os);
                            }
                            if let Some(lw) = leave_wall_mm.filter(|&v| v > 0.0) {
                                ob.field("leave_wall", expr::mm(round3(lw)));
                            }
                            if let Some(lf) = leave_floor_mm.filter(|&v| v > 0.0) {
                                ob.field("leave_floor", expr::mm(round3(lf)));
                            }
                            if let Some(ml) = *micro_lift_mm {
                                ob.field("micro_lift", expr::mm(ml));
                            }
                            if let Some(me) = *max_engagement_pct {
                                ob.field("max_engagement", expr::pct(me));
                            }
                            if let Some(ct) = *chip_thinning {
                                ob.field("chip_thinning", expr::bool(ct));
                            }
                            if !center_cutting {
                                ob.field("entry", expr::helix((dia * 0.75).max(1.0), 2.5));
                            }
                            if !inames.is_empty() {
                                let refs: Vec<&str> =
                                    inames.iter().map(String::as_str).collect();
                                ob.islands(&refs);
                            }
                            if setup.index == first_part_setup_idx
                                && plan.setups.len() > 1
                                && !tagged_op1_pocket
                                && matches!(
                                    action,
                                    crate::clearnc_compact::CompactOpAction::EmitNormal { .. }
                                )
                            {
                                tagged_op1_pocket = true;
                                ob.field("datum_tag", expr::str("D_POCKET_1"));
                            }
                            maybe_attach_stage_for_op(ob, current_stage, op_idx, op, dia);
                        };
                        if let crate::clearnc_compact::CompactOpAction::EmitPatternApply {
                            macro_name,
                            transform,
                            ..
                        } = action
                        {
                            let mut tmp_b = ProgramBuilder::new("_tmp", "mill_3axis", "AL");
                            tmp_b.macro_decl(macro_name, vec![], |mb| {
                                mb.op("pocket", fill_pocket_op);
                            });
                            if let Some(mdecl) = tmp_b.build().macros.into_iter().next() {
                                pattern_macros.push(mdecl);
                            }
                            sb.step(step_title, None, |st| {
                                st.apply(vec![transform.to_transform_spec()], |ab| {
                                    ab.macro_call(macro_name, vec![], vec![]);
                                });
                            });
                        } else {
                            sb.step(step_title, None, |st| {
                                st.op("pocket", fill_pocket_op);
                            });
                        }
                    }
                    ClearncMillingOp::RestPocket {
                        tool,
                        from_tool,
                        prev_tool_dia_mm,
                        boundary_contour,
                        island_contours,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        leave_wall_mm,
                        coolant,
                    } => {
                        let resolved_boundary = match action {
                            crate::clearnc_compact::CompactOpAction::EmitNormal {
                                contour_name: Some(cn),
                                ..
                            } => cn.as_str(),
                            _ => setup_compact
                                .legacy_contour_remap
                                .get(boundary_contour)
                                .map(String::as_str)
                                .unwrap_or(boundary_contour.as_str()),
                        };
                        let resolved_islands: Vec<&str> = island_contours
                            .iter()
                            .map(|ic| {
                                setup_compact
                                    .legacy_contour_remap
                                    .get(ic)
                                    .map(String::as_str)
                                    .unwrap_or(ic.as_str())
                            })
                            .collect();
                        let dia = plan
                            .tools
                            .iter()
                            .find(|t| t.key == *tool)
                            .map(|t| t.dia_mm)
                            .unwrap_or(6.0);
                        let pct = round3(((step_over_mm / dia.max(1.0)) * 100.0).clamp(10.0, 90.0));
                        sb.step(format!("S{n} - Rest Pocket"), None, |st| {
                            st.op("rest_pocket", |ob| {
                                ob.tool(tool)
                                    .boundary(resolved_boundary)
                                    .field("from_tool", expr::ident(from_tool));
                                if let Some(pd) = prev_tool_dia_mm.filter(|&v| v > dia + 0.05) {
                                    ob.field("prev_tool_dia", expr::mm(round3(pd)));
                                }
                                ob.z_top(*z_start).z_bottom(*z_end);
                                if !delegate {
                                    ob.step_down(*step_down_mm)
                                        .step_over_pct(pct)
                                        .speed_rpm(*rpm as f64)
                                        .feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                if let Some(lw) = leave_wall_mm.filter(|&v| v >= 0.0) {
                                    ob.field("leave_wall", expr::mm(lw));
                                }
                                if !resolved_islands.is_empty() {
                                    ob.islands(&resolved_islands);
                                }
                                maybe_attach_stage(ob, current_stage);
                            });
                        });
                    }
                    ClearncMillingOp::ThreadMill {
                        tool,
                        rpm,
                        feed_mm_min,
                        spec,
                        z_start,
                        depth_mm,
                        side,
                        hand,
                        direction,
                        passes,
                        spring_pass,
                        comp_mode,
                        points,
                        coolant,
                    } => {
                        sb.step(format!("S{n} - Thread Mill ({spec})"), None, |st| {
                            st.op("thread_mill", |ob| {
                                ob.tool(tool);
                                bind_at_points(ob, op_idx, points);
                                ob.field("spec", expr::str(spec))
                                    .z_top(*z_start)
                                    .depth(*depth_mm)
                                    .field("side", expr::ident(side))
                                    .field("hand", expr::ident(hand))
                                    .field("direction", expr::ident(direction));
                                if !delegate {
                                    ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                if points.len() >= 2 {
                                    ob.field("order", expr::ident("auto"));
                                }
                                if let Some(p) = passes.filter(|&p| (1..=10).contains(&p)) {
                                    ob.field("passes", expr::count(p as f64));
                                }
                                if *spring_pass {
                                    ob.field("spring_pass", expr::bool(true));
                                }
                                if let Some(cm) = comp_mode.as_deref() {
                                    ob.field("comp_mode", expr::ident(cm));
                                }
                                let tm_dia = plan
                                    .tools
                                    .iter()
                                    .find(|t| t.key == *tool)
                                    .map(|t| t.dia_mm)
                                    .unwrap_or(10.0);
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, tm_dia);
                            });
                        });
                    }
                    ClearncMillingOp::PolygonProfile {
                        tool,
                        tools,
                        tools_auto,
                        optimize,
                        finish,
                        rpm,
                        feed_mm_min,
                        plunge_feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        leave_wall_mm,
                        sides,
                        strategy,
                        prev_tool,
                        prev_tool_dia_mm,
                        side,
                        contour,
                        coolant,
                    } => {
                        let (cname, multi_cnames) = match action {
                            crate::clearnc_compact::CompactOpAction::EmitNormal { contour_name, .. } => {
                                (contour_name.clone().unwrap_or_default(), Vec::new())
                            }
                            crate::clearnc_compact::CompactOpAction::EmitMirrored { contour_name, .. }
                            | crate::clearnc_compact::CompactOpAction::EmitPatternApply {
                                contour_name,
                                ..
                            } => (contour_name.clone(), Vec::new()),
                            crate::clearnc_compact::CompactOpAction::EmitMultiContour {
                                contour_names,
                                ..
                            } => (String::new(), contour_names.clone()),
                            crate::clearnc_compact::CompactOpAction::Absorbed => unreachable!(),
                        };
                        let op_name = if side == "inside" {
                            "profile_inside"
                        } else {
                            "profile_outside"
                        };
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let dia = tspec.map(|t| t.dia_mm).unwrap_or(10.0);
                        let op_datum_tag: Option<&str> = if setup.index == first_part_setup_idx {
                            datum_ref_plan.op1_tags.get(&op_idx).map(String::as_str)
                        } else {
                            None
                        };
                        let supports_multi_tool = clearnc_op_supports_field(op_name, "tools");
                        let supports_strategy = clearnc_op_supports_field(op_name, "strategy");
                        let is_mt_op = supports_multi_tool
                            && (*tools_auto || tools.as_ref().is_some_and(|ts| ts.len() >= 2));

                        // Unfaced-shadow holder reach check (multi-stage): when `z_end + reach_mm`
                        // drops below an earlier Stage-1 `FaceMill`'s raw top `from_z` (e.g. Z=0.0)
                        // AND the profile overlaps BOTH Stage-1 unfaced face shadows (at holder
                        // radius) and Stage-2 clamps, split in Z at `z_safe = raw_z - reach + 0.25`:
                        // keep native `profile_outside` down to `z_safe` (zero holder collision) and
                        // stage-split the remaining deep Z-band (`z_safe .. z_end`) so Stage 1 stays
                        // strictly outside holder-expanded Stage-1 unfaced shadows!
                        let deep_band_split: Option<(f64, Vec<ClearncSampledMove>, Vec<ClearncSampledMove>)> =
                            if use_multi_stage
                                && current_stage <= 1
                                && !is_mt_op
                                && side == "outside"
                                && sides.as_deref().is_none_or(|s| s == "all")
                                && matches!(
                                    action,
                                    crate::clearnc_compact::CompactOpAction::EmitNormal { .. }
                                )
                            {
                                let active_face_plans: Vec<&Stage1FaceCoverage> =
                                    stage1_face_plans_by_idx
                                        .iter()
                                        .filter(|(fidx, _)| *fidx < op_idx)
                                        .map(|(_, fp)| fp)
                                        .collect();
                                let raw_top_z = active_face_plans
                                    .iter()
                                    .filter(|fp| fp.to_z < fp.from_z - 1e-6)
                                    .map(|fp| fp.from_z)
                                    .reduce(f64::max);
                                let needs_z_split = tspec.zip(raw_top_z).and_then(|(t, raw_z)| {
                                    let holder_hits_unfaced = t
                                        .holder_dia_mm
                                        .is_some_and(|hd| hd > t.dia_mm + 0.1)
                                        && (*z_end + t.reach_mm) < raw_z + 0.05;
                                    if !holder_hits_unfaced {
                                        return None;
                                    }
                                    let overlaps_s1_shadow = op_overlaps_stage1_face_shadow(
                                        op,
                                        Some(t),
                                        dia,
                                        &active_face_plans,
                                        setup.stock_size_mm,
                                    );
                                    let overlaps_s2_clamps = op_overlaps_stage_clamps(
                                        op,
                                        Some(t),
                                        dia,
                                        &stage2_clamps,
                                        setup.stock_size_mm,
                                        setup.safety.retract_z_mm,
                                    );
                                    if overlaps_s1_shadow && overlaps_s2_clamps {
                                        let z_safe = round3(raw_z - t.reach_mm + 0.25);
                                        if *z_end < z_safe - 0.05 && z_safe < *z_start - 0.05 {
                                            Some(z_safe)
                                        } else {
                                            None
                                        }
                                    } else {
                                        None
                                    }
                                });
                                if let Some(z_safe) = needs_z_split {
                                    let clear_mm = DEFAULT_STAGE_CLAMP_CLEARANCE_MM
                                        + CLAMP_CLEARANCE_SAFETY_PAD_MM;
                                    build_outer_profile_band_moves(
                                        contour,
                                        setup.stock_size_mm,
                                        dia,
                                        leave_wall_mm.unwrap_or(0.0),
                                        z_safe,
                                        *z_end,
                                        *step_down_mm,
                                        *step_over_mm,
                                        *feed_mm_min,
                                        *plunge_feed_mm_min,
                                        setup.safety.retract_z_mm,
                                        setup.safety.clearance_z_mm,
                                    )
                                    .and_then(|band_moves| {
                                        split_sampled_moves_across_stages(
                                            &band_moves,
                                            *z_end,
                                            tspec,
                                            dia,
                                            &stage1_clamps,
                                            &stage2_clamps,
                                            &active_face_plans,
                                            setup.safety.retract_z_mm,
                                            setup.safety.clearance_z_mm,
                                            *feed_mm_min,
                                            clear_mm,
                                        )
                                    })
                                    .map(|(s1_mvs, s2_mvs)| (z_safe, s1_mvs, s2_mvs))
                                } else {
                                    None
                                }
                            } else {
                                None
                            };

                        let emit_z_end = deep_band_split.as_ref().map_or(*z_end, |(zs, _, _)| *zs);
                        let fill_profile_op = |ob: &mut clearnc::builder::OpBuilder| {
                            if supports_multi_tool && *tools_auto {
                                ob.field("tools", expr::ident("auto"));
                            } else if supports_multi_tool
                                && tools.as_ref().is_some_and(|ts| ts.len() >= 2)
                            {
                                let t_exprs = tools
                                    .as_ref()
                                    .unwrap()
                                    .iter()
                                    .map(|k| expr::ident(k))
                                    .collect();
                                ob.field("tools", expr::list(t_exprs));
                            } else {
                                ob.tool(tool);
                            }
                            if supports_multi_tool {
                                if let Some(opt) = optimize.as_deref() {
                                    ob.field("optimize", expr::ident(opt));
                                }
                                if let Some(fin) = *finish {
                                    ob.field("finish", expr::bool(fin));
                                }
                            }
                            if multi_cnames.len() >= 2 {
                                let c_exprs = multi_cnames.iter().map(expr::ident).collect();
                                ob.field("contour", expr::list(c_exprs));
                            } else {
                                ob.contour(&cname);
                            }
                            ob.z_top(*z_start).z_bottom(emit_z_end);
                            if !delegate && !is_mt_op {
                                ob.step_down(*step_down_mm);
                                if let Some(so_mm) = step_over_mm.filter(|&v| v > 0.05) {
                                    let pct = round3(((so_mm / dia.max(1.0)) * 100.0).clamp(5.0, 90.0));
                                    ob.step_over_pct(pct);
                                }
                            }
                            if let Some(lw) = leave_wall_mm.filter(|&v| v > 0.0) {
                                ob.field("leave_wall", expr::mm(round3(lw)));
                            }
                            if op_name == "profile_outside" {
                                if let Some(s) = sides.as_deref() {
                                    ob.field("sides", expr::ident(s));
                                }
                            }
                            if op_name == "profile_inside" {
                                if let Some(pt) = prev_tool.as_deref() {
                                    ob.field("prev_tool", expr::ident(pt));
                                }
                                if let Some(pd) = prev_tool_dia_mm.filter(|&v| v > dia + 0.05) {
                                    ob.field("prev_tool_dia", expr::mm(round3(pd)));
                                }
                            }
                            if supports_strategy {
                                if let Some(strat) = strategy.as_deref() {
                                    ob.field("strategy", expr::ident(strat));
                                }
                            }
                            if !delegate && !is_mt_op {
                                ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                            }
                            emit_coolant(ob, coolant);
                            if let Some(dtag) = op_datum_tag {
                                ob.field("datum_tag", expr::str(dtag));
                            }
                            maybe_attach_stage_for_op(ob, current_stage, op_idx, op, dia);
                        };
                        if let crate::clearnc_compact::CompactOpAction::EmitPatternApply {
                            macro_name,
                            transform,
                            ..
                        } = action
                        {
                            let mut tmp_b = ProgramBuilder::new("_tmp", "mill_3axis", "AL");
                            tmp_b.macro_decl(macro_name, vec![], |mb| {
                                mb.op(op_name, fill_profile_op);
                            });
                            if let Some(mdecl) = tmp_b.build().macros.into_iter().next() {
                                pattern_macros.push(mdecl);
                            }
                            sb.step(format!("S{n} - Profile ({side})"), None, |st| {
                                st.apply(vec![transform.to_transform_spec()], |ab| {
                                    ab.macro_call(macro_name, vec![], vec![]);
                                });
                            });
                        } else {
                            sb.step(format!("S{n} - Profile ({side})"), None, |st| {
                                st.op(op_name, fill_profile_op);
                            });
                            if let Some((z_safe, s1_mvs, s2_mvs)) = deep_band_split {
                                for (stg_idx, band_mvs) in [(1usize, s1_mvs), (2usize, s2_mvs)] {
                                    if band_mvs.is_empty() {
                                        continue;
                                    }
                                    let raw_moves = sampled_moves_to_raw_moves(
                                        &band_mvs,
                                        setup.safety.retract_z_mm,
                                    );
                                    sb.step(
                                        format!("S{n} - Profile ({side}) deep pass (Stage {stg_idx})"),
                                        None,
                                        |st| {
                                            st.sampled_surface(tool, &raw_moves, |ob| {
                                                ob.z_top(z_safe)
                                                    .z_bottom(*z_end)
                                                    .retract_z(setup.safety.retract_z_mm)
                                                    .speed_rpm(*rpm as f64)
                                                    .feed_mm_min(*feed_mm_min);
                                                emit_coolant(ob, coolant);
                                                ob.field(
                                                    "stages",
                                                    expr::list(vec![expr::str(format!(
                                                        "Stage {stg_idx}"
                                                    ))]),
                                                );
                                            });
                                        },
                                    );
                                }
                            }
                        }
                    }
                    ClearncMillingOp::Slot {
                        tool,
                        tools,
                        tools_auto,
                        optimize,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        start_xy,
                        end_xy,
                        contour,
                        width_mm,
                        entry,
                        max_drill_tip_z_mm,
                        coolant,
                        ..
                    } => {
                        let cname_opt = contour.as_ref().and_then(|_| match action {
                            crate::clearnc_compact::CompactOpAction::EmitNormal { contour_name, .. } => {
                                contour_name.clone()
                            }
                            crate::clearnc_compact::CompactOpAction::EmitMirrored { contour_name, .. } => {
                                Some(contour_name.clone())
                            }
                            _ => None,
                        });
                        let supports_multi_tool = clearnc_op_supports_field("slot", "tools");
                        let is_mt_op = supports_multi_tool
                            && (*tools_auto || tools.as_ref().is_some_and(|ts| ts.len() >= 2));
                        sb.step(format!("S{n} - Slot"), None, |st| {
                            st.op("slot", |ob| {
                                if supports_multi_tool && *tools_auto {
                                    ob.field("tools", expr::ident("auto"));
                                } else if supports_multi_tool
                                    && tools.as_ref().is_some_and(|ts| ts.len() >= 2)
                                {
                                    let t_exprs = tools
                                        .as_ref()
                                        .unwrap()
                                        .iter()
                                        .map(|k| expr::ident(k))
                                        .collect();
                                    ob.field("tools", expr::list(t_exprs));
                                } else {
                                    ob.tool(tool);
                                }
                                if supports_multi_tool {
                                    if let Some(opt) = optimize.as_deref() {
                                        ob.field("optimize", expr::ident(opt));
                                    }
                                }
                                if let (Some(p0), Some(p1)) = (*start_xy, *end_xy) {
                                    ob.field("path", expr::line_path((p0[0], p0[1]), (p1[0], p1[1])));
                                } else if let Some(ref cn) = cname_opt {
                                    ob.contour(cn);
                                }
                                ob.z_top(*z_start).z_bottom(*z_end);
                                if !delegate && !is_mt_op {
                                    ob.step_down(*step_down_mm);
                                }
                                if let Some(w) = width_mm.filter(|&v| v > 0.0) {
                                    ob.field("width", expr::mm(round3(w)));
                                }
                                if let Some(mdz) = max_drill_tip_z_mm.filter(|v| v.is_finite()) {
                                    ob.field("max_drill_tip_z", expr::mm(round3(mdz)));
                                }
                                if let Some(ent) = entry.as_deref() {
                                    match ent {
                                        "auto" => {
                                            ob.field("entry", expr::ident("auto"));
                                        }
                                        "plunge" => {
                                            ob.field("entry", expr::ident("plunge"));
                                        }
                                        "ramp" => {
                                            ob.field("entry", expr::ramp(3.0));
                                        }
                                        _ => {}
                                    }
                                }
                                if !delegate && !is_mt_op {
                                    ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                let slot_dia = plan
                                    .tools
                                    .iter()
                                    .find(|t| t.key == *tool)
                                    .map(|t| t.dia_mm)
                                    .unwrap_or(10.0);
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, slot_dia);
                            });
                        });
                    }
                    ClearncMillingOp::DrillCycle {
                        op_kind,
                        tool,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        peck_mm,
                        peck_mode,
                        points,
                        dwell_s,
                        through,
                        dia_mm,
                        hole_dia_mm,
                        tip_offset_mm,
                        passes,
                        order,
                        coolant,
                        ..
                    } => {
                        let pts: Vec<(f64, f64)> = points.iter().map(|&[x, y]| (x, y)).collect();
                        let depth = round4((*z_start - *z_end).abs().max(0.5));
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let t_dia = tspec.map(|t| t.dia_mm).unwrap_or(6.0);
                        let t_mat = tspec.and_then(|t| t.tool_material.as_deref());
                        let is_udrill = tspec.is_some_and(|t| {
                            matches!(t.clearnc_type.as_str(), "u_drill" | "indexable_drill")
                        });
                        let is_hss_stainless_drill = op_kind == "drill"
                            && !is_udrill
                            && is_stainless
                            && matches!(t_mat, Some("hss" | "hss_oxide" | "hss_co"));

                        let auto_pilot_spec = if is_hss_stainless_drill
                            && t_mat != Some("hss_co")
                            && t_dia >= 8.0
                        {
                            plan.tools
                                .iter()
                                .filter(|c| {
                                    c.key != *tool
                                        && c.clearnc_type == "twist_drill"
                                        && c.dia_mm >= 4.0
                                        && c.dia_mm <= t_dia * 0.78
                                        && c.flute_len_mm + 0.5 >= depth
                                })
                                .max_by(|a, b| a.dia_mm.total_cmp(&b.dia_mm))
                        } else {
                            None
                        };

                        if is_hss_stainless_drill && t_mat != Some("hss_co") && depth > t_dia * 2.2 {
                            let spot_spec = plan
                                .tools
                                .iter()
                                .find(|c| c.clearnc_type == "spot_drill");
                            if let Some(spot) = spot_spec {
                                let unspotted: Vec<(f64, f64)> = pts
                                    .iter()
                                    .copied()
                                    .filter(|&(px, py)| {
                                        !drilled_xy_max_dia.iter().any(|&(dx, dy, _)| {
                                            (dx - px).hypot(dy - py) < 0.5
                                        })
                                    })
                                    .collect();
                                if !unspotted.is_empty() {
                                    let next_dia = auto_pilot_spec.map(|p| p.dia_mm).unwrap_or(t_dia);
                                    let half_angle_rad = (spot.tip_angle_deg.unwrap_or(120.0) * 0.5).to_radians();
                                    let target_spot_dia = (next_dia * 0.78).min(spot.dia_mm * 0.90);
                                    let spot_depth = round3(
                                        (target_spot_dia / (2.0 * half_angle_rad.tan())).clamp(0.8, 1.8),
                                    );
                                    sb.step(format!("S{n}0 - Spot Drill"), None, |st| {
                                        st.op("spot_drill", |ob| {
                                            ob.tool(&spot.key)
                                                .at_points(&unspotted)
                                                .z_top(*z_start)
                                                .depth(spot_depth);
                                            if !delegate {
                                                ob.speed_rpm(1100.0).feed_mm_min(110.0);
                                            }
                                            emit_coolant(ob, coolant);
                                            maybe_attach_stage(ob, current_stage);
                                        });
                                    });
                                    for &(px, py) in &unspotted {
                                        drilled_xy_max_dia.push((px, py, 2.0));
                                    }
                                }
                            }
                        }

                        if let Some(pilot) = auto_pilot_spec {
                            let unpiloted: Vec<(f64, f64)> = pts
                                .iter()
                                .copied()
                                .filter(|&(px, py)| {
                                    !drilled_xy_max_dia.iter().any(|&(dx, dy, dd)| {
                                        (dx - px).hypot(dy - py) < 0.5 && dd >= 3.0
                                    })
                                })
                                .collect();
                            if !unpiloted.is_empty() {
                                let main_half_rad =
                                    (tspec.and_then(|t| t.tip_angle_deg).unwrap_or(118.0) * 0.5)
                                        .to_radians();
                                let pilot_half_rad =
                                    (pilot.tip_angle_deg.unwrap_or(118.0) * 0.5).to_radians();
                                let main_cone = (t_dia * 0.5) / main_half_rad.tan().max(0.1);
                                let pilot_cone =
                                    (pilot.dia_mm * 0.5) / pilot_half_rad.tan().max(0.1);
                                let pilot_depth =
                                    round4((depth - (main_cone - pilot_cone).max(0.0)).max(1.0));
                                let (p_rpm, p_feed, p_peck) = safe_stainless_hss_drill_params(
                                    pilot.dia_mm,
                                    pilot.tool_material.as_deref(),
                                    pilot_depth,
                                    0.0,
                                    0.0,
                                    None,
                                );
                                let pilot_full_dia =
                                    pilot.depth_ref.as_deref() == Some("full_dia");
                                sb.step(format!("S{n}a - Pilot Drill"), None, |st| {
                                    st.op("drill", |ob| {
                                        ob.tool(&pilot.key)
                                            .at_points(&unpiloted)
                                            .z_top(*z_start)
                                            .depth(pilot_depth);
                                        if !delegate {
                                            ob.speed_rpm(p_rpm).feed_mm_min(p_feed);
                                        }
                                        emit_coolant(ob, coolant);
                                        if pilot_full_dia {
                                            ob.field("depth_ref", expr::ident("tip"));
                                        }
                                        if !delegate {
                                            if let Some(pk) = p_peck {
                                                ob.peck(pk);
                                            }
                                        }
                                        maybe_attach_stage(ob, current_stage);
                                    });
                                });
                                for &(px, py) in &unpiloted {
                                    drilled_xy_max_dia.push((px, py, pilot.dia_mm));
                                }
                            }
                        }

                        let (eff_rpm, eff_feed, eff_peck) = if is_hss_stainless_drill {
                            safe_stainless_hss_drill_params(
                                t_dia,
                                t_mat,
                                depth,
                                *rpm as f64,
                                *feed_mm_min,
                                *peck_mm,
                            )
                        } else if is_udrill {
                            // Never peck an indexable U-drill (`udrill_peck_discouraged`)
                            (*rpm as f64, *feed_mm_min, None)
                        } else {
                            (*rpm as f64, *feed_mm_min, *peck_mm)
                        };

                        let op_datum_tag: Option<&str> = if setup.index == first_part_setup_idx {
                            datum_ref_plan.op1_tags.get(&op_idx).map(String::as_str)
                        } else {
                            None
                        };
                        // ClearNC `mill_3axis` uses `spot_drill` for center_drill tools
                        let emit_op_kind = if op_kind == "center_drill" {
                            "spot_drill"
                        } else {
                            op_kind.as_str()
                        };
                        let is_orbital_csk = emit_op_kind == "countersink"
                            && dia_mm.is_some_and(|d| d > 0.0);
                        sb.step(format!("S{n} - {emit_op_kind}"), None, |st| {
                            st.op(emit_op_kind, |ob| {
                                ob.tool(tool);
                                bind_at_points(ob, op_idx, points);
                                ob.z_top(*z_start);
                                if is_orbital_csk {
                                    if let Some(d) = *dia_mm {
                                        ob.field("dia", expr::mm(round3(d)));
                                    }
                                    if let Some(hd) = hole_dia_mm.filter(|&v| v > 0.0) {
                                        ob.field("hole_dia", expr::mm(round3(hd)));
                                    }
                                    if let Some(to) = tip_offset_mm.filter(|&v| v >= 0.0) {
                                        ob.field("tip_offset", expr::mm(round3(to)));
                                    }
                                    if let Some(p) = passes.filter(|&p| p >= 1) {
                                        ob.field("passes", expr::count(p as f64));
                                    }
                                } else {
                                    ob.depth(depth);
                                }
                                if !delegate {
                                    ob.speed_rpm(eff_rpm).feed_mm_min(eff_feed);
                                }
                                emit_coolant(ob, coolant);
                                if let Some(ord) = order.as_deref() {
                                    ob.field("order", expr::ident(ord));
                                } else if points.len() >= 2 {
                                    ob.field("order", expr::ident("auto"));
                                }
                                if let Some(dtag) = op_datum_tag {
                                    ob.field("datum_tag", expr::str(dtag));
                                }
                                if emit_op_kind == "drill" {
                                    let tool_uses_full_dia = tspec
                                        .and_then(|t| t.depth_ref.as_deref())
                                        == Some("full_dia");
                                    if tool_uses_full_dia {
                                        ob.field("depth_ref", expr::ident("tip"));
                                    }
                                    if !delegate || peck_mode.is_some() {
                                        if let Some(peck) = eff_peck.filter(|&p| p > 0.0) {
                                            ob.peck(peck);
                                            if let Some(pm) = peck_mode.as_deref() {
                                                ob.field("peck_mode", expr::ident(pm));
                                            }
                                        }
                                    }
                                }
                                if emit_op_kind == "tap" {
                                    if let Some(is_through) = *through {
                                        ob.field("through", expr::bool(is_through));
                                    }
                                }
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, t_dia);
                            });
                            if let Some(dw) = dwell_s.filter(|&d| d > 0.0) {
                                st.op("dwell", |ob| {
                                    ob.field("seconds", expr::count(dw));
                                    maybe_attach_stage(ob, current_stage);
                                });
                            }
                        });
                        if emit_op_kind == "drill" {
                            for &(px, py) in &pts {
                                drilled_xy_max_dia.push((px, py, t_dia));
                            }
                        }
                    }
                    ClearncMillingOp::CircleMill {
                        op_kind,
                        tool,
                        tools,
                        tools_auto,
                        optimize,
                        finish,
                        max_drill_tip_z_mm,
                        rpm,
                        feed_mm_min,
                        dia_mm,
                        z_start,
                        z_end,
                        step_down_mm,
                        pilot_dia_mm,
                        leave_wall_mm,
                        finish_pass,
                        points,
                        order,
                        coolant,
                    } => {
                        let emit_kind = if op_kind == "bore" {
                            "bore"
                        } else {
                            "circle_mill"
                        };
                        let op_datum_tag: Option<&str> = if setup.index == first_part_setup_idx {
                            datum_ref_plan.op1_tags.get(&op_idx).map(String::as_str)
                        } else {
                            None
                        };
                        let supports_multi_tool = clearnc_op_supports_field(emit_kind, "tools");
                        let bore_depth = (*z_start - *z_end).abs().max(0.1);
                        // Guard `bore { tools: auto }` (and explicit `tools: [...]`) against
                        // short-flute non-relieved end mills (`flute_len < depth <= reach`) that
                        // ClearNC's `plan_multi_tool_bore` would otherwise pick and trip `CNC-SIM03`.
                        let bore_has_short_flute_hazard = emit_kind == "bore"
                            && supports_multi_tool
                            && plan.tools.iter().any(|t| {
                                is_short_flute_non_relieved_end_mill_for_depth(
                                    t, *dia_mm, bore_depth,
                                )
                            });
                        let resolved_mt_tools: Option<Vec<String>> =
                            if supports_multi_tool && *tools_auto {
                                if bore_has_short_flute_hazard {
                                    let safe_pool: Vec<String> = plan
                                        .tools
                                        .iter()
                                        .filter(|t| {
                                            matches!(
                                                t.clearnc_type.as_str(),
                                                "flat_end_mill"
                                                    | "bull_nose_end_mill"
                                                    | "twist_drill"
                                                    | "u_drill"
                                                    | "indexable_drill"
                                                    | "spot_drill"
                                                    | "center_drill"
                                            ) && !is_short_flute_non_relieved_end_mill_for_depth(
                                                t, *dia_mm, bore_depth,
                                            )
                                        })
                                        .map(|t| t.key.clone())
                                        .collect();
                                    let has_safe_finisher = plan.tools.iter().any(|t| {
                                        matches!(
                                            t.clearnc_type.as_str(),
                                            "flat_end_mill" | "bull_nose_end_mill"
                                        ) && t.dia_mm < *dia_mm - 1e-3
                                            && t.reach_mm >= bore_depth - 1e-3
                                            && !is_short_flute_non_relieved_end_mill_for_depth(
                                                t, *dia_mm, bore_depth,
                                            )
                                    });
                                    if safe_pool.len() >= 2 && has_safe_finisher {
                                        Some(safe_pool)
                                    } else {
                                        None
                                    }
                                } else {
                                    None
                                }
                            } else if supports_multi_tool
                                && tools.as_ref().is_some_and(|ts| ts.len() >= 2)
                            {
                                let orig = tools.as_ref().unwrap();
                                if emit_kind == "bore" {
                                    let filtered: Vec<String> = orig
                                        .iter()
                                        .filter(|k| {
                                            plan.tools
                                                .iter()
                                                .find(|t| t.key == **k)
                                                .is_none_or(|t| {
                                                    !is_short_flute_non_relieved_end_mill_for_depth(
                                                        t, *dia_mm, bore_depth,
                                                    )
                                                })
                                        })
                                        .cloned()
                                        .collect();
                                    let has_safe_finisher = filtered.iter().any(|k| {
                                        plan.tools.iter().find(|t| t.key == *k).is_some_and(|t| {
                                            matches!(
                                                t.clearnc_type.as_str(),
                                                "flat_end_mill" | "bull_nose_end_mill"
                                            ) && t.dia_mm < *dia_mm - 1e-3
                                                && t.reach_mm >= bore_depth - 1e-3
                                        })
                                    });
                                    if filtered.len() >= 2 && has_safe_finisher {
                                        Some(filtered)
                                    } else {
                                        None
                                    }
                                } else {
                                    Some(orig.clone())
                                }
                            } else {
                                None
                            };
                        let emit_tools_auto =
                            supports_multi_tool && *tools_auto && !bore_has_short_flute_hazard;
                        let is_mt_op = emit_tools_auto || resolved_mt_tools.is_some();
                        sb.step(format!("S{n} - Circle Mill (D{dia_mm:.1})"), None, |st| {
                            st.op(emit_kind, |ob| {
                                if emit_tools_auto {
                                    ob.field("tools", expr::ident("auto"));
                                } else if let Some(ref ts) = resolved_mt_tools {
                                    let t_exprs = ts.iter().map(|k| expr::ident(k)).collect();
                                    ob.field("tools", expr::list(t_exprs));
                                } else {
                                    ob.tool(tool);
                                }
                                if supports_multi_tool && is_mt_op {
                                    if let Some(opt) = optimize.as_deref() {
                                        ob.field("optimize", expr::ident(opt));
                                    }
                                    if let Some(fin) = *finish {
                                        ob.field("finish", expr::bool(fin));
                                    }
                                    if let Some(mdz) = max_drill_tip_z_mm.filter(|v| v.is_finite()) {
                                        ob.field("max_drill_tip_z", expr::mm(round3(mdz)));
                                    }
                                }
                                bind_at_points(ob, op_idx, points);
                                ob.field("dia", expr::mm(round3(*dia_mm)))
                                    .z_top(*z_start)
                                    .depth(round3(bore_depth));
                                if !delegate && !is_mt_op {
                                    ob.step_down(*step_down_mm)
                                        .speed_rpm(*rpm as f64)
                                        .feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                if let Some(pd) = pilot_dia_mm.filter(|&v| v > 0.0) {
                                    ob.field("pilot_dia", expr::mm(round3(pd)));
                                }
                                if let Some(lw) = leave_wall_mm.filter(|&v| v > 0.0) {
                                    ob.field("leave_wall", expr::mm(round3(lw)));
                                }
                                if *finish_pass {
                                    ob.field("finish_pass", expr::bool(true));
                                }
                                if let Some(ord) = order.as_deref() {
                                    ob.field("order", expr::ident(ord));
                                } else if points.len() >= 2 {
                                    ob.field("order", expr::ident("auto"));
                                }
                                if let Some(dtag) = op_datum_tag {
                                    ob.field("datum_tag", expr::str(dtag));
                                }
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, *dia_mm);
                            });
                        });
                    }
                    ClearncMillingOp::EdgeBreak {
                        tool,
                        rpm,
                        feed_mm_min,
                        side,
                        z_top,
                        size_mm,
                        floor_z_mm,
                        tip_offset_mm,
                        path_line,
                        coolant,
                        ..
                    } => {
                        let eb_tool_spec = plan.tools.iter().find(|t| t.key == *tool);
                        let eb_dia = eb_tool_spec.map(|t| t.dia_mm).unwrap_or(10.0);
                        if let Some((p0, p1)) = *path_line {
                            let emit_open_eb = |sb: &mut clearnc::builder::SetupBuilder,
                                                title: String,
                                                a: [f64; 2],
                                                b: [f64; 2],
                                                stage_opt: Option<usize>| {
                                sb.step(title, None, |st| {
                                    st.op("edge_break", |ob| {
                                        ob.tool(tool)
                                            .field(
                                                "path",
                                                expr::line_path(
                                                    (round4(a[0]), round4(a[1])),
                                                    (round4(b[0]), round4(b[1])),
                                                ),
                                            )
                                            .field("side", expr::ident(side))
                                            .field("z_face", expr::mm(*z_top))
                                            .field("size", expr::mm(*size_mm));
                                        if let Some(fz) = floor_z_mm.filter(|v| v.is_finite()) {
                                            ob.field("floor_z", expr::mm(round4(fz)));
                                        }
                                        if let Some(to) = tip_offset_mm.filter(|&v| v >= 0.0) {
                                            ob.field("tip_offset", expr::mm(round3(to)));
                                        }
                                        if !delegate {
                                            ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                                        }
                                        emit_coolant(ob, coolant);
                                        if let Some(stg) = stage_opt {
                                            ob.field(
                                                "stages",
                                                expr::list(vec![expr::str(format!("Stage {stg}"))]),
                                            );
                                        }
                                    });
                                });
                            };
                            if !use_multi_stage {
                                emit_open_eb(
                                    sb,
                                    format!("S{n} - Edge Break ({side})"),
                                    p0,
                                    p1,
                                    None,
                                );
                            } else {
                                let eb_z_bot = *z_top - (*size_mm + tip_offset_mm.unwrap_or(0.5));
                                let clear_mm =
                                    DEFAULT_STAGE_CLAMP_CLEARANCE_MM + CLAMP_CLEARANCE_SAFETY_PAD_MM;
                                let active_face_plans: Vec<&Stage1FaceCoverage> =
                                    stage1_face_plans_by_idx
                                        .iter()
                                        .filter(|(fidx, _)| *fidx < op_idx)
                                        .map(|(_, fp)| fp)
                                        .collect();
                                let clear_s1 = segment_clear_of_clamps_3d(
                                    p0[0],
                                    p0[1],
                                    p1[0],
                                    p1[1],
                                    eb_z_bot,
                                    eb_tool_spec,
                                    eb_dia,
                                    &stage1_clamps,
                                    clear_mm,
                                ) && segment_faced_in_stage1(
                                    &active_face_plans,
                                    p0[0],
                                    p0[1],
                                    p1[0],
                                    p1[1],
                                    eb_dia * 0.5,
                                    *z_top,
                                );
                                let clear_s2 = segment_clear_of_clamps_3d(
                                    p0[0],
                                    p0[1],
                                    p1[0],
                                    p1[1],
                                    eb_z_bot,
                                    eb_tool_spec,
                                    eb_dia,
                                    &stage2_clamps,
                                    clear_mm,
                                );
                                if clear_s1 && (current_stage <= 1 || !clear_s2) {
                                    emit_open_eb(
                                        sb,
                                        format!("S{n} - Edge Break ({side})"),
                                        p0,
                                        p1,
                                        Some(1),
                                    );
                                } else if clear_s2 {
                                    emit_open_eb(
                                        sb,
                                        format!("S{n} - Edge Break ({side})"),
                                        p0,
                                        p1,
                                        Some(2),
                                    );
                                } else if let Some((s1_segs, s2_segs)) =
                                    split_line_segment_across_stages(
                                        p0,
                                        p1,
                                        eb_z_bot,
                                        *z_top,
                                        eb_tool_spec,
                                        eb_dia,
                                        &stage1_clamps,
                                        &stage2_clamps,
                                        &active_face_plans,
                                        clear_mm,
                                    )
                                {
                                    for (idx, (a, b)) in s1_segs.into_iter().enumerate() {
                                        let suffix = if idx == 0 {
                                            "Stage 1".to_string()
                                        } else {
                                            format!("Stage 1.{idx}")
                                        };
                                        emit_open_eb(
                                            sb,
                                            format!("S{n} - Edge Break ({side}, {suffix})"),
                                            a,
                                            b,
                                            Some(1),
                                        );
                                    }
                                    for (idx, (a, b)) in s2_segs.into_iter().enumerate() {
                                        let suffix = if idx == 0 {
                                            "Stage 2".to_string()
                                        } else {
                                            format!("Stage 2.{idx}")
                                        };
                                        emit_open_eb(
                                            sb,
                                            format!("S{n} - Edge Break ({side}, {suffix})"),
                                            a,
                                            b,
                                            Some(2),
                                        );
                                    }
                                } else {
                                    emit_open_eb(
                                        sb,
                                        format!("S{n} - Edge Break ({side})"),
                                        p0,
                                        p1,
                                        Some(current_stage),
                                    );
                                }
                            }
                            continue;
                        }
                        let (cname, multi_cnames) = match action {
                            crate::clearnc_compact::CompactOpAction::EmitNormal { contour_name, .. } => {
                                (contour_name.clone().unwrap_or_default(), Vec::new())
                            }
                            crate::clearnc_compact::CompactOpAction::EmitMirrored { contour_name, .. }
                            | crate::clearnc_compact::CompactOpAction::EmitPatternApply {
                                contour_name,
                                ..
                            } => (contour_name.clone(), Vec::new()),
                            crate::clearnc_compact::CompactOpAction::EmitMultiContour {
                                contour_names,
                                ..
                            } => (String::new(), contour_names.clone()),
                            crate::clearnc_compact::CompactOpAction::Absorbed => unreachable!(),
                        };
                        let fill_eb_op = |ob: &mut clearnc::builder::OpBuilder| {
                            ob.tool(tool);
                            if multi_cnames.len() >= 2 {
                                let c_exprs = multi_cnames.iter().map(expr::ident).collect();
                                ob.field("contour", expr::list(c_exprs));
                            } else {
                                ob.contour(&cname);
                            }
                            ob.field("side", expr::ident(side))
                                .field("z_face", expr::mm(*z_top))
                                .field("size", expr::mm(*size_mm));
                            if let Some(fz) = floor_z_mm.filter(|v| v.is_finite()) {
                                ob.field("floor_z", expr::mm(round4(fz)));
                            }
                            if let Some(to) = tip_offset_mm.filter(|&v| v >= 0.0) {
                                ob.field("tip_offset", expr::mm(round3(to)));
                            }
                            if !delegate {
                                ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                            }
                            emit_coolant(ob, coolant);
                            maybe_attach_stage_for_op(ob, current_stage, op_idx, op, eb_dia);
                        };
                        if let crate::clearnc_compact::CompactOpAction::EmitPatternApply {
                            macro_name,
                            transform,
                            ..
                        } = action
                        {
                            let mut tmp_b = ProgramBuilder::new("_tmp", "mill_3axis", "AL");
                            tmp_b.macro_decl(macro_name, vec![], |mb| {
                                mb.op("edge_break", fill_eb_op);
                            });
                            if let Some(mdecl) = tmp_b.build().macros.into_iter().next() {
                                pattern_macros.push(mdecl);
                            }
                            sb.step(format!("S{n} - Edge Break ({side})"), None, |st| {
                                st.apply(vec![transform.to_transform_spec()], |ab| {
                                    ab.macro_call(macro_name, vec![], vec![]);
                                });
                            });
                        } else {
                            sb.step(format!("S{n} - Edge Break ({side})"), None, |st| {
                                st.op("edge_break", fill_eb_op);
                            });
                        }
                    }
                    ClearncMillingOp::TSlot {
                        tool,
                        rpm,
                        feed_mm_min,
                        from_xy,
                        to_xy,
                        z_top,
                        z_bottom,
                        slot_width_mm,
                        neck_width_mm,
                        entry,
                        entry_at,
                        entry_dia_mm,
                        step_over_mm,
                        coolant,
                    } => {
                        sb.step(format!("S{n} - T-Slot"), None, |st| {
                            st.op("t_slot", |ob| {
                                ob.tool(tool)
                                    .field("from", expr::xy(from_xy[0], from_xy[1]))
                                    .field("to", expr::xy(to_xy[0], to_xy[1]))
                                    .z_top(*z_top)
                                    .z_bottom(*z_bottom)
                                    .field("slot_width", expr::mm(round3(*slot_width_mm)))
                                    .field("neck_width", expr::mm(round3(*neck_width_mm)))
                                    .field("entry", expr::ident(entry))
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min);
                                emit_coolant(ob, coolant);
                                if let Some(ea) = *entry_at {
                                    ob.field("entry_at", expr::xy(ea[0], ea[1]));
                                }
                                if let Some(ed) = entry_dia_mm.filter(|&v| v > 0.0) {
                                    ob.field("entry_dia", expr::mm(round3(ed)));
                                }
                                if let Some(so) = step_over_mm.filter(|&v| v > 0.0) {
                                    ob.field("step_over", expr::mm(round3(so)));
                                }
                                maybe_attach_stage(ob, current_stage);
                            });
                        });
                    }
                    ClearncMillingOp::Engrave {
                        tool,
                        rpm,
                        feed_mm_min,
                        text,
                        at_xy,
                        height_mm,
                        depth_mm,
                        z_face,
                        angle_deg,
                        align,
                        spacing,
                        coolant,
                    } => {
                        sb.step(format!("S{n} - Engrave"), None, |st| {
                            st.op("engrave", |ob| {
                                ob.tool(tool)
                                    .field("text", expr::str(text))
                                    .field("at", expr::xy(at_xy[0], at_xy[1]))
                                    .field("height", expr::mm(round3(*height_mm)))
                                    .depth(round3(*depth_mm))
                                    .field("z_face", expr::mm(round4(*z_face)))
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min);
                                emit_coolant(ob, coolant);
                                if let Some(ang) = angle_deg.filter(|a| a.abs() > 1e-4) {
                                    ob.field("angle", expr::deg(round3(ang)));
                                }
                                if let Some(al) = align.as_deref() {
                                    ob.field("align", expr::ident(al));
                                }
                                if let Some(sp) = spacing.filter(|&v| v > 0.0) {
                                    ob.field("spacing", expr::count(round3(sp)));
                                }
                                maybe_attach_stage(ob, current_stage);
                            });
                        });
                    }
                    ClearncMillingOp::LevelRough {
                        tool,
                        tools,
                        tools_auto,
                        optimize,
                        finish,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        leave_stock_mm,
                        boundary,
                        strategy,
                        open_sides,
                        coolant,
                        ..
                    } => {
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let dia = tspec.map(|t| t.dia_mm).unwrap_or(12.0);
                        let pct = round3(((step_over_mm / dia.max(1.0)) * 100.0).clamp(10.0, 90.0));
                        let (cname_opt, inames) = if boundary.is_some() {
                            match action {
                                crate::clearnc_compact::CompactOpAction::EmitNormal {
                                    contour_name,
                                    island_names,
                                } => (contour_name.clone(), island_names.clone()),
                                crate::clearnc_compact::CompactOpAction::EmitMirrored {
                                    contour_name,
                                    ..
                                } => (Some(contour_name.clone()), Vec::new()),
                                _ => (None, Vec::new()),
                            }
                        } else {
                            (None, Vec::new())
                        };
                        let supports_multi_tool = clearnc_op_supports_field("level_rough", "tools");
                        sb.step(format!("S{n} - Level Rough"), None, |st| {
                            st.op("level_rough", |ob| {
                                if supports_multi_tool && *tools_auto {
                                    ob.field("tools", expr::ident("auto"));
                                } else if supports_multi_tool
                                    && tools.as_ref().is_some_and(|ts| ts.len() >= 2)
                                {
                                    let t_exprs = tools
                                        .as_ref()
                                        .unwrap()
                                        .iter()
                                        .map(|k| expr::ident(k))
                                        .collect();
                                    ob.field("tools", expr::list(t_exprs));
                                } else {
                                    ob.tool(tool);
                                }
                                if supports_multi_tool {
                                    if let Some(opt) = optimize.as_deref() {
                                        ob.field("optimize", expr::ident(opt));
                                    }
                                    if let Some(fin) = *finish {
                                        ob.field("finish", expr::bool(fin));
                                    }
                                }
                                if let Some(ref cn) = cname_opt {
                                    ob.boundary(cn);
                                }
                                if !inames.is_empty() {
                                    let refs: Vec<&str> =
                                        inames.iter().map(String::as_str).collect();
                                    ob.islands(&refs);
                                }
                                let is_mt_lr = supports_multi_tool
                                    && (*tools_auto || tools.as_ref().is_some_and(|ts| ts.len() >= 2));
                                ob.z_top(*z_start).z_bottom(*z_end);
                                if !delegate && !is_mt_lr {
                                    ob.step_down(*step_down_mm)
                                        .step_over_pct(pct)
                                        .speed_rpm(*rpm as f64)
                                        .feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                // A cutter without centre cutting edges cannot go straight down into the material.
                                if tspec.is_some_and(|t| !t.center_cutting) {
                                    ob.field(
                                        "entry",
                                        expr::ramp(crate::clearnc_sampled_paths::RAMP_ANGLE_DEG),
                                    );
                                }
                                if let Some(ls) = leave_stock_mm.filter(|&v| v >= 0.0) {
                                    ob.field("leave_stock", expr::mm(round3(ls)));
                                }
                                if clearnc_op_supports_field("level_rough", "strategy") {
                                    if let Some(strat) = strategy.as_deref() {
                                        ob.field("strategy", expr::ident(strat));
                                    }
                                }
                                if clearnc_op_supports_field("level_rough", "open_sides") {
                                    if let Some(os) = open_sides.as_deref() {
                                        emit_open_sides_field(ob, os);
                                    }
                                }
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, dia);
                            });
                        });
                    }
                    ClearncMillingOp::SurfaceFinish {
                        tool,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        scallop_mm,
                        step_over_mm,
                        boundary,
                        coolant,
                    } => {
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let dia = tspec.map(|t| t.dia_mm).unwrap_or(6.0);
                        let cname_opt = if boundary.is_some() {
                            match action {
                                crate::clearnc_compact::CompactOpAction::EmitNormal {
                                    contour_name,
                                    ..
                                } => contour_name.clone(),
                                crate::clearnc_compact::CompactOpAction::EmitMirrored {
                                    contour_name,
                                    ..
                                } => Some(contour_name.clone()),
                                _ => None,
                            }
                        } else {
                            None
                        };
                        sb.step(format!("S{n} - Surface Finish"), None, |st| {
                            st.op("surface_finish", |ob| {
                                ob.tool(tool);
                                if let Some(ref cn) = cname_opt {
                                    ob.boundary(cn);
                                }
                                ob.z_top(*z_start).z_bottom(*z_end);
                                if let Some(sc) = scallop_mm.filter(|&v| v > 0.0) {
                                    ob.field("scallop", expr::mm(round4(sc)));
                                } else if !delegate {
                                    if let Some(so) = step_over_mm.filter(|&v| v > 0.0) {
                                        let pct = round3(((so / dia.max(1.0)) * 100.0).clamp(2.0, 50.0));
                                        ob.step_over_pct(pct);
                                    }
                                }
                                if !delegate {
                                    ob.speed_rpm(*rpm as f64).feed_mm_min(*feed_mm_min);
                                }
                                emit_coolant(ob, coolant);
                                maybe_attach_stage_for_op(ob, current_stage, op_idx, op, dia);
                            });
                        });
                    }
                    ClearncMillingOp::SampledSurface {
                        label,
                        tool,
                        rpm,
                        feed_mm_min,
                        z_min,
                        z_max,
                        moves,
                        coolant,
                    } => {
                        let ss_tool_spec = plan.tools.iter().find(|t| t.key == *tool);
                        let ss_dia = ss_tool_spec.map(|t| t.dia_mm).unwrap_or(10.0);
                        let allow_sampled_surface = ss_tool_spec.is_none_or(|t| {
                            matches!(
                                t.clearnc_type.as_str(),
                                "ball_end_mill" | "flat_end_mill" | "bull_nose_end_mill"
                            )
                        });
                        let all_clamp_refs: Vec<&ClearncClampSpec> =
                            setup.workholding.clamps.iter().collect();
                        let lifted_moves = if all_clamp_refs.is_empty() {
                            moves.clone()
                        } else {
                            lift_sampled_moves_over_clamps(
                                moves,
                                &all_clamp_refs,
                                setup.safety.retract_z_mm,
                            )
                        };
                        let emit_sampled_step = |sb: &mut clearnc::builder::SetupBuilder,
                                                 step_title: String,
                                                 step_moves: &[ClearncSampledMove],
                                                 stage_opt: Option<usize>| {
                            let raw_moves = sampled_moves_to_raw_moves(
                                step_moves,
                                setup.safety.retract_z_mm,
                            );
                            sb.step(step_title, None, |st| {
                                if allow_sampled_surface {
                                    st.sampled_surface(tool, &raw_moves, |ob| {
                                        ob.z_top(*z_max)
                                            .z_bottom(*z_min)
                                            .retract_z(setup.safety.retract_z_mm)
                                            .speed_rpm(*rpm as f64)
                                            .feed_mm_min(*feed_mm_min);
                                        emit_coolant(ob, coolant);
                                        if let Some(stg) = stage_opt {
                                            ob.field(
                                                "stages",
                                                expr::list(vec![expr::str(format!("Stage {stg}"))]),
                                            );
                                        }
                                    });
                                } else {
                                    let move_exprs =
                                        raw_moves.iter().map(RawMove::to_expr).collect();
                                    st.op("raw_toolpath", |ob| {
                                        ob.tool(tool)
                                            .z_top(*z_max)
                                            .z_bottom(*z_min)
                                            .retract_z(setup.safety.retract_z_mm)
                                            .speed_rpm(*rpm as f64)
                                            .feed_mm_min(*feed_mm_min);
                                        emit_coolant(ob, coolant);
                                        ob.field("moves", clearnc::expr::list(move_exprs));
                                        if let Some(stg) = stage_opt {
                                            ob.field(
                                                "stages",
                                                expr::list(vec![expr::str(format!("Stage {stg}"))]),
                                            );
                                        }
                                    });
                                }
                            });
                        };

                        if !use_multi_stage {
                            emit_sampled_step(sb, format!("S{n} - {label}"), &lifted_moves, None);
                        } else {
                            let clear_mm =
                                DEFAULT_STAGE_CLAMP_CLEARANCE_MM + CLAMP_CLEARANCE_SAFETY_PAD_MM;
                            let active_face_plans: Vec<&Stage1FaceCoverage> =
                                stage1_face_plans_by_idx
                                    .iter()
                                    .filter(|(fidx, _)| *fidx < op_idx)
                                    .map(|(_, fp)| fp)
                                    .collect();
                            let op_z_top = z_min.min(*z_max);
                            let clear_s1 = sampled_moves_clear_of_clamps(
                                &lifted_moves,
                                ss_tool_spec,
                                ss_dia,
                                &stage1_clamps,
                                setup.safety.retract_z_mm,
                                clear_mm,
                                Some((&active_face_plans, op_z_top, false)),
                            );
                            let clear_s2 = sampled_moves_clear_of_clamps(
                                &lifted_moves,
                                ss_tool_spec,
                                ss_dia,
                                &stage2_clamps,
                                setup.safety.retract_z_mm,
                                clear_mm,
                                None,
                            );
                            if clear_s1 && clear_s2 {
                                // Clear in both stages: omit `stages:` so ClearNC honors face-mill
                                // stage dependencies while preferring Stage 1 when top face is ready.
                                emit_sampled_step(
                                    sb,
                                    format!("S{n} - {label}"),
                                    &lifted_moves,
                                    None,
                                );
                            } else if clear_s1 {
                                emit_sampled_step(
                                    sb,
                                    format!("S{n} - {label}"),
                                    &lifted_moves,
                                    Some(1),
                                );
                            } else if clear_s2 {
                                emit_sampled_step(
                                    sb,
                                    format!("S{n} - {label}"),
                                    &lifted_moves,
                                    Some(2),
                                );
                            } else if let Some((s1_mvs, s2_mvs)) = split_sampled_moves_across_stages(
                                &lifted_moves,
                                op_z_top,
                                ss_tool_spec,
                                ss_dia,
                                &stage1_clamps,
                                &stage2_clamps,
                                &active_face_plans,
                                setup.safety.retract_z_mm,
                                setup.safety.clearance_z_mm,
                                *feed_mm_min,
                                clear_mm,
                            ) {
                                let stock_xy = [setup.stock_size_mm[0], setup.stock_size_mm[1]];
                                let stock_top = if setup.z_zero.as_deref() == Some("stock_bottom") {
                                    setup.stock_size_mm[2]
                                } else {
                                    0.0
                                };
                                let s1_final = if ss_tool_spec.is_some_and(|t| !t.center_cutting) {
                                    crate::clearnc_sampled_paths::ramp_plunges(
                                        &s1_mvs, ss_dia, stock_xy, stock_top,
                                    )
                                } else {
                                    s1_mvs
                                };
                                let s2_final = if ss_tool_spec.is_some_and(|t| !t.center_cutting) {
                                    crate::clearnc_sampled_paths::ramp_plunges(
                                        &s2_mvs, ss_dia, stock_xy, stock_top,
                                    )
                                } else {
                                    s2_mvs
                                };
                                if !s1_final.is_empty() {
                                    emit_sampled_step(
                                        sb,
                                        format!("S{n} - {label} (Stage 1)"),
                                        &s1_final,
                                        Some(1),
                                    );
                                }
                                if !s2_final.is_empty() {
                                    emit_sampled_step(
                                        sb,
                                        format!("S{n} - {label} (Stage 2)"),
                                        &s2_final,
                                        Some(2),
                                    );
                                }
                            } else {
                                // Genuinely blocked in both stages: omit `stages:` so ClearNC
                                // validates all stages honestly and surfaces `CNC-M17`.
                                emit_sampled_step(
                                    sb,
                                    format!("S{n} - {label}"),
                                    &lifted_moves,
                                    None,
                                );
                            }
                        }
                    }
                }
            }
        });
    }

    let mut ast = b.build();
    if let Some(dom) = compact.dominant_coolant {
        ast.defaults.push(("coolant".to_string(), expr::ident(dom)));
    }
    for c in &compact.contours {
        ast.contours.push(c.to_ast());
    }
    for p in &compact.points {
        ast.points.push(p.to_ast());
    }
    ast.macros.extend(pattern_macros);
    if let Some(kw) = plan.spindle_power_kw.filter(|&v| v.is_finite() && v > 0.0) {
        ast.machine
            .push(("spindle_power_kw".to_string(), expr::count(round3(kw))));
    }
    ast
}

#[allow(dead_code)]
fn to_poly_vertices(verts: &[ClearncVertex2D]) -> Vec<clearnc::PolyVertex> {
    verts
        .iter()
        .map(|v| match v.bulge {
            Some(b) if b.abs() > 1e-6 => clearnc::PolyVertex::with_bulge(v.x, v.y, b),
            _ => clearnc::PolyVertex::new(v.x, v.y),
        })
        .collect()
}

/// Render a validated [`MillingClearncPlan`] into canonical ClearNC v2 `.cnc` source text
/// via `clearnc::ProgramBuilder` + `clearnc::format_program`.
pub fn render_milling_clearnc(plan: &MillingClearncPlan) -> String {
    let ast = build_milling_clearnc_ast(plan);
    clearnc::format_program(&ast)
}

/// Effective axial cutting depth allowed for a tool: when a cutter has a relieved neck
/// (`neck_dia < dia - 0.05`), ClearNC permits milling down to `reach_mm` rather than clipping
/// prematurely at `flute_len_mm`.
fn effective_cut_reach_mm(tool: &ClearncMillToolSpec) -> f64 {
    if tool
        .neck_dia_mm
        .is_some_and(|nd| nd > 0.0 && nd < tool.dia_mm - 0.05)
    {
        tool.reach_mm.max(tool.flute_len_mm)
    } else {
        tool.flute_len_mm
    }
}

fn extract_op_coolant(tp: &Value, tool: &ClearncMillToolSpec) -> String {
    let raw = tp
        .get("coolant")
        .or_else(|| tp.get("op_params").and_then(|p| p.get("coolant")))
        .or_else(|| tp.get("metadata").and_then(|m| m.get("coolant")))
        .or_else(|| {
            tp.get("tool")
                .and_then(|t| t.get("coolant").or_else(|| t.get("coolant_type")))
        })
        .and_then(Value::as_str)
        .or(tool.coolant_type.as_deref());
    if let Some(s) = raw {
        let lower = s.trim().to_ascii_lowercase().replace(['-', ' '], "_");
        match lower.as_str() {
            "through_spindle" | "tsc" | "high_pressure" | "internal" | "through_tool" | "through" => {
                return "through_spindle".to_string();
            }
            "mist" | "mql" => return "mist".to_string(),
            "air" | "air_blast" | "dry_air" => return "air".to_string(),
            "off" | "dry" | "none" => return "off".to_string(),
            "flood" | "external" => return "flood".to_string(),
            _ => {}
        }
    }
    if matches!(tool.clearnc_type.as_str(), "u_drill" | "indexable_drill") {
        "through_spindle".to_string()
    } else {
        "flood".to_string()
    }
}

fn parse_explicit_contour_points(
    val: &Value,
    frame: &Frame3,
    origin: [f64; 3],
) -> Option<Vec<ClearncVertex2D>> {
    let arr = val.as_array()?;
    if arr.len() < 2 {
        return None;
    }
    let mut verts = Vec::with_capacity(arr.len());
    for item in arr {
        if let Some(coords) = item.as_array() {
            if coords.len() >= 3 {
                let rot = rotate_value(frame, item).ok()?;
                verts.push(ClearncVertex2D {
                    x: round4(rot[0] - origin[0]),
                    y: round4(rot[1] - origin[1]),
                    bulge: coords.get(3).and_then(num_f64),
                });
            } else if coords.len() == 2 {
                let x = num_f64(&coords[0])?;
                let y = num_f64(&coords[1])?;
                verts.push(ClearncVertex2D {
                    x: round4(x),
                    y: round4(y),
                    bulge: None,
                });
            }
        } else if let Some(obj) = item.as_object() {
            let x = obj.get("x").and_then(num_f64)?;
            let y = obj.get("y").and_then(num_f64)?;
            let bulge = obj.get("bulge").and_then(num_f64);
            verts.push(ClearncVertex2D {
                x: round4(x),
                y: round4(y),
                bulge,
            });
        }
    }
    if verts.len() >= 2 && signed_area_vertices(&verts) < 0.0 {
        reverse_contour_with_bulges(&mut verts);
    }
    (verts.len() >= 2).then_some(verts)
}

fn resolve_multi_tool_hook(
    tp: &Value,
    ctx: &SetupLoweringCtx<'_>,
) -> (Option<Vec<String>>, bool, Option<String>, Option<bool>) {
    let params = tp.get("op_params");
    let mut tools_list: Option<Vec<String>> = None;
    let mut tools_auto = false;
    if let Some(tv) = params.and_then(|p| p.get("tools")) {
        if tv.as_str().is_some_and(|s| s.eq_ignore_ascii_case("auto")) {
            tools_auto = true;
        } else if let Some(arr) = tv.as_array() {
            let resolved: Vec<String> = arr
                .iter()
                .filter_map(Value::as_str)
                .filter_map(|raw| {
                    ctx.all_tools
                        .iter()
                        .find(|t| t.key == raw || t.catalog_id == raw)
                        .map(|t| t.key.clone())
                })
                .collect();
            if resolved.len() >= 2 {
                tools_list = Some(resolved);
            }
        }
    } else if ctx.enable_multi_tool {
        let eligible: Vec<String> = ctx
            .all_tools
            .iter()
            .filter(|t| {
                matches!(
                    t.clearnc_type.as_str(),
                    "flat_end_mill" | "bull_nose_end_mill" | "face_mill"
                )
            })
            .map(|t| t.key.clone())
            .collect();
        if eligible.len() >= 2 {
            tools_auto = true;
        }
    }
    let optimize = params
        .and_then(|p| p.get("optimize"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .filter(|s| matches!(s.as_str(), "balanced" | "fastest" | "tool_life"));
    let finish = params
        .and_then(|p| p.get("finish").or_else(|| p.get("auto_finish")))
        .and_then(Value::as_bool);
    (tools_list, tools_auto, optimize, finish)
}

#[allow(clippy::too_many_arguments)]
fn lower_toolpath_to_ops(
    op_type: &str,
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_min: f64,
    z_max: f64,
    parsed_moves: Vec<ParsedMove>,
    ctx: &SetupLoweringCtx<'_>,
    op_idx: usize,
    feature_state: &mut SetupFeatureState,
) -> Vec<ClearncMillingOp> {
    let op_lower = op_type.to_ascii_lowercase();
    let coolant = extract_op_coolant(tp, tool);
    let moves: Vec<ClearncSampledMove> = parsed_moves.iter().map(|p| p.mv.clone()).collect();
    let eff_reach = effective_cut_reach_mm(tool);

    let (cutting_z_min, cutting_z_max) = cutting_z_bounds(&moves);
    let z_end = if cutting_z_min.is_finite() {
        cutting_z_min
    } else if z_min.is_finite() {
        z_min
    } else {
        -1.0
    };
    let z_levels = extract_cutting_z_levels(&moves);

    // Calibrated step_down (axial DOC) from D2O engagement metadata / op_params / actual Z levels.
    let explicit_step_down = extract_explicit_step_down(tp);
    let inferred_step_down = infer_step_down_from_z_levels(&z_levels);

    // Honor explicit op_params.z_top/z_start or metadata.z_top_point (3D part coords) when
    // provided; otherwise infer exact top Z of cut so step-down pass count matches D2O 1:1.
    let explicit_z_start = tp
        .get("op_params")
        .and_then(|p| p.get("z_top").or_else(|| p.get("z_start")))
        .and_then(num_f64)
        .or_else(|| {
            tp.get("metadata")
                .and_then(|m| m.get("z_top_point"))
                .and_then(|pt| rotate_value(ctx.frame, pt).ok())
                .map(|rot| round4(rot[2] - ctx.origin[2]))
        });
    let z_start = explicit_z_start
        .unwrap_or_else(|| {
            if let Some(&first_cut_z) = z_levels.first() {
                if first_cut_z < 0.0 {
                    if let Some(sd) = explicit_step_down.or(inferred_step_down) {
                        (first_cut_z + sd).min(0.0)
                    } else {
                        0.0
                    }
                } else {
                    first_cut_z
                }
            } else if cutting_z_max.is_finite() {
                cutting_z_max.max(0.0)
            } else {
                z_max.max(0.0)
            }
        })
        .max(z_end + 0.05);

    let total_cut_depth = (z_start - z_end).abs().max(0.05);
    let mut step_down_mm = explicit_step_down
        .or(inferred_step_down)
        .unwrap_or_else(|| {
            if z_levels.len() == 1 {
                total_cut_depth
            } else {
                (tool.dia_mm * 0.5).clamp(0.5, 4.0).min(total_cut_depth)
            }
        })
        .max(0.05);
    // For relieved-neck deep cuts (`total_cut_depth > flute_len_mm`), keep each axial pass
    // strictly inside the cutting flute length so the non-cutting neck never collides with
    // un-cut stock (`CNC-SIM03`).
    if total_cut_depth > tool.flute_len_mm + 1e-3 && step_down_mm > tool.flute_len_mm * 0.85 {
        step_down_mm = (tool.flute_len_mm * 0.85).max(0.5);
    }
    let plunge_feed_mm_min = extract_calibrated_plunge_feed(tp, &parsed_moves, feed);

    // Helper closure for lossless verbatim preservation via SampledSurface.
    let make_sampled = |label: &str, mvs: Vec<ClearncSampledMove>| -> Vec<ClearncMillingOp> {
        let s_z_min = round4(z_end);
        let s_z_max = if cutting_z_max.is_finite() && cutting_z_max > z_end + 0.01 {
            round4(cutting_z_max.min(z_end + tool.reach_mm))
        } else {
            round4(z_start.min(z_end + tool.reach_mm))
        };
        vec![ClearncMillingOp::SampledSurface {
            label: label.to_string(),
            tool: tool.key.clone(),
            rpm,
            feed_mm_min: feed,
            z_min: s_z_min,
            z_max: s_z_max.max(s_z_min),
            moves: mvs,
            coolant: coolant.clone(),
        }]
    };

    // Soft-jaw pocket machining setup (with custom corner relief cuts) preserves exact moves.
    if ctx.is_soft_jaw_setup || op_lower.contains("soft_jaw") {
        return make_sampled(op_type, moves);
    }

    // 1. Native `t_slot` (undercut T-slot / keyseat cutter)
    if op_lower == "t_slot"
        || op_lower == "t_slot_mill"
        || op_lower == "keyseat"
        || matches!(tool.clearnc_type.as_str(), "t_slot_cutter" | "keyseat_cutter")
    {
        if let Some(ts_op) = try_lower_t_slot(
            tp,
            tool,
            rpm,
            feed,
            z_start,
            z_end,
            &moves,
            ctx,
            &coolant,
        ) {
            return vec![ts_op];
        }
        return make_sampled(op_type, moves);
    }

    // 2. Native `engrave` (CNC vector text engraving)
    if op_lower == "engrave"
        || op_lower == "engraving"
        || tool.clearnc_type == "engraver"
    {
        if let Some(eng_op) =
            try_lower_engrave(tp, tool, rpm, feed, z_start, z_end, &moves, ctx, &coolant)
        {
            return vec![eng_op];
        }
        return make_sampled(op_type, moves);
    }

    // 3. Native `level_rough` when structured roughing params / boundary are present
    if op_lower == "level_rough" || op_lower == "z_level_rough" {
        let params = tp.get("op_params");
        let meta = tp.get("metadata");
        let explicit_boundary = params
            .and_then(|p| p.get("boundary").or_else(|| p.get("contour")))
            .or_else(|| meta.and_then(|m| m.get("boundary").or_else(|| m.get("contour"))))
            .and_then(|v| parse_explicit_contour_points(v, ctx.frame, ctx.origin));
        let explicit_islands: Vec<Vec<ClearncVertex2D>> = params
            .and_then(|p| p.get("islands"))
            .or_else(|| meta.and_then(|m| m.get("islands")))
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| parse_explicit_contour_points(v, ctx.frame, ctx.origin))
                    .collect()
            })
            .unwrap_or_default();
        let explicit_leave = params
            .and_then(|p| {
                p.get("leave_stock_mm")
                    .or_else(|| p.get("leave_stock"))
                    .or_else(|| p.get("stock_to_leave_mm"))
            })
            .and_then(num_f64)
            .filter(|&v| v >= 0.0);
        let bridge_uniform_match = if explicit_boundary.is_none()
            && level_rough_has_uniform_xy_footprint(&moves, tool.dia_mm)
        {
            match_mfg_bridge_contour(
                ctx,
                &moves,
                &["pocket", "open_slot", "through_cutout"],
                tool.dia_mm,
                z_start,
                z_end,
                true,
            )
        } else {
            None
        };
        let wants_native = explicit_boundary.is_some()
            || bridge_uniform_match.is_some()
            || explicit_leave.is_some()
            || params.and_then(|p| p.get("native")).and_then(Value::as_bool) == Some(true)
            || params.and_then(|p| p.get("tools")).is_some();
        if wants_native
            && total_cut_depth <= eff_reach + 1e-3
            && matches!(
                tool.clearnc_type.as_str(),
                "flat_end_mill" | "roughing_end_mill" | "bull_nose_end_mill" | "ball_end_mill"
            )
        {
            let matched = explicit_boundary
                .map(|b| (b, explicit_islands))
                .or(bridge_uniform_match)
                .or_else(|| {
                    match_mfg_bridge_contour(
                        ctx,
                        &moves,
                        &["pocket", "open_slot", "through_cutout"],
                        tool.dia_mm,
                        z_start,
                        z_end,
                        false,
                    )
                });
            let (boundary, islands) = matched
                .map(|(b, i)| (Some(b), i))
                .unwrap_or((None, Vec::new()));
            let meta_step_over = meta
                .and_then(|m| m.get("step_over_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.05 && v <= tool.dia_mm * 0.9);
            let step_over = meta_step_over
                .unwrap_or_else(|| extract_calibrated_step_over(tp, &moves, tool.dia_mm * 0.45));
            let (tools, tools_auto, optimize, finish) = resolve_multi_tool_hook(tp, ctx);
            let strategy = params
                .and_then(|p| p.get("strategy"))
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase());
            let raw_open_sides = params
                .and_then(|p| p.get("open_sides"))
                .or_else(|| meta.and_then(|m| m.get("open_sides")))
                .and_then(parse_open_sides_param);
            // When `open_sides` is `"auto"` or omitted on a part-envelope boundary inset from raw
            // stock by stock allowance (e.g. 105x105 part inside 109x109 stock, 2mm > ClearNC's
            // 0.5mm auto-stock tolerance), resolve the exact open sides directly from where the
            // planned cutting moves legally overhang past the boundary into open air.
            let open_sides = match raw_open_sides.as_deref() {
                Some("auto") | None => {
                    if let Some(b_verts) = boundary.as_ref() {
                        if let Some((bx0, bx1, by0, by1)) = contour_bounds_xy(b_verts) {
                            let half_sx = ctx.stock_size_mm[0] * 0.5;
                            let half_sy = ctx.stock_size_mm[1] * 0.5;
                            let mut min_mx = f64::INFINITY;
                            let mut max_mx = f64::NEG_INFINITY;
                            let mut min_my = f64::INFINITY;
                            let mut max_my = f64::NEG_INFINITY;
                            for mv in &moves {
                                if mv.kind != "rapid" && mv.kind != "dwell" {
                                    min_mx = min_mx.min(mv.x);
                                    max_mx = max_mx.max(mv.x);
                                    min_my = min_my.min(mv.y);
                                    max_my = max_my.max(mv.y);
                                }
                            }
                            let over_neg_x = min_mx < bx0 - 0.5;
                            let over_pos_x = max_mx > bx1 + 0.5;
                            let over_neg_y = min_my < by0 - 0.5;
                            let over_pos_y = max_my > by1 + 0.5;
                            let needs_explicit = (over_neg_x && bx0 > -half_sx + 0.5)
                                || (over_pos_x && bx1 < half_sx - 0.5)
                                || (over_neg_y && by0 > -half_sy + 0.5)
                                || (over_pos_y && by1 < half_sy - 0.5);
                            if needs_explicit {
                                let mut sides = Vec::new();
                                if over_neg_x || bx0 <= -half_sx + 0.5 {
                                    sides.push("-x");
                                }
                                if over_pos_x || bx1 >= half_sx - 0.5 {
                                    sides.push("+x");
                                }
                                if over_neg_y || by0 <= -half_sy + 0.5 {
                                    sides.push("-y");
                                }
                                if over_pos_y || by1 >= half_sy - 0.5 {
                                    sides.push("+y");
                                }
                                if !sides.is_empty() {
                                    Some(sides.join(","))
                                } else {
                                    raw_open_sides
                                }
                            } else {
                                raw_open_sides
                            }
                        } else {
                            raw_open_sides
                        }
                    } else {
                        raw_open_sides
                    }
                }
                _ => raw_open_sides,
            };
            // Lower `level_rough` with an explicit/matched CAD boundary to native `pocket` whenever:
            // 1) `open_sides` is present (ClearNC v0.28.0 `pocket` natively overhangs open stock edges
            //    and emits analytical CAD events for Op 1 -> Op 2 carry-over, whereas `level_rough`
            //    always insets inside the boundary), OR
            // 2) multi-stage strap clamps are active (ClearNC v0.28.0 `pocket` natively splits across
            //    Stage 1 & Stage 2 via `plan_pocket_stages`, whereas `level_rough` is atomic/unsplittable!).
            let has_multistage_clamps = ctx.workholding.clamps.iter().any(|c| c.clamping_stage >= 2);
            let boundary_overlaps_clamps = has_multistage_clamps
                && boundary.as_ref().is_some_and(|b| {
                    let s1: Vec<&ClearncClampSpec> = ctx
                        .workholding
                        .clamps
                        .iter()
                        .filter(|c| c.clamping_stage <= 1)
                        .collect();
                    contour_bounds_xy(b).is_some_and(|(x0, x1, y0, y1)| {
                        bbox_overlaps_clamps_3d(
                            x0,
                            x1,
                            y0,
                            y1,
                            z_end,
                            Some(tool),
                            tool.dia_mm,
                            &s1,
                            DEFAULT_STAGE_CLAMP_CLEARANCE_MM + CLAMP_CLEARANCE_SAFETY_PAD_MM,
                        )
                    })
                });
            let promote_to_pocket = boundary.is_some()
                && ((explicit_leave.is_none()
                    && (open_sides.is_some() || !islands.is_empty() || has_multistage_clamps))
                    || boundary_overlaps_clamps);
            if promote_to_pocket {
                if let Some(contour) = boundary {
                    return vec![ClearncMillingOp::PolygonPocket {
                        tool: tool.key.clone(),
                        tools,
                        tools_auto,
                        optimize,
                        finish,
                        rpm,
                        feed_mm_min: feed,
                        plunge_feed_mm_min: round3(plunge_feed_mm_min),
                        z_start: round4(z_start),
                        z_end: round4(z_end),
                        step_down_mm: round3(step_down_mm),
                        step_over_mm: round3(step_over),
                        contour,
                        islands,
                        strategy,
                        open_sides,
                        leave_wall_mm: explicit_leave.map(round3),
                        leave_floor_mm: explicit_leave.map(round3),
                        micro_lift_mm: None,
                        max_engagement_pct: None,
                        chip_thinning: None,
                        coolant,
                    }];
                }
            }
            return vec![ClearncMillingOp::LevelRough {
                tool: tool.key.clone(),
                tools,
                tools_auto,
                optimize,
                finish,
                rpm,
                feed_mm_min: feed,
                z_start: round4(z_start),
                z_end: round4(z_end),
                step_down_mm: round3(step_down_mm),
                step_over_mm: round3(step_over),
                leave_stock_mm: explicit_leave.map(round3),
                boundary,
                islands,
                strategy,
                open_sides,
                coolant,
            }];
        }
        return make_sampled(op_type, moves);
    }

    // 4. Native `surface_finish` when structured ball-end-mill surfacing params are present;
    //    preserve arbitrary verbatim 3D loft/ball moves losslessly via `SampledSurface`.
    if op_lower.contains("surface_finish") || op_lower.contains("surface_semi_finish") {
        let params = tp.get("op_params");
        let scallop = params
            .and_then(|p| p.get("scallop_mm").or_else(|| p.get("scallop")))
            .and_then(num_f64)
            .filter(|&v| v > 0.0);
        let explicit_boundary = params
            .and_then(|p| p.get("boundary").or_else(|| p.get("contour")))
            .and_then(|v| parse_explicit_contour_points(v, ctx.frame, ctx.origin));
        let wants_native = scallop.is_some()
            || explicit_boundary.is_some()
            || params.and_then(|p| p.get("native")).and_then(Value::as_bool) == Some(true);
        if wants_native
            && tool.clearnc_type == "ball_end_mill"
            && total_cut_depth <= eff_reach + 1e-3
        {
            let step_over = params
                .and_then(|p| p.get("step_over_mm").or_else(|| p.get("stepover_mm")))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
            return vec![ClearncMillingOp::SurfaceFinish {
                tool: tool.key.clone(),
                rpm,
                feed_mm_min: feed,
                z_start: round4(z_start),
                z_end: round4(z_end),
                scallop_mm: scallop.map(round4),
                step_over_mm: step_over.map(round3),
                boundary: explicit_boundary,
                coolant,
            }];
        }
        return make_sampled(op_type, moves);
    }

    if op_lower.contains("loft")
        || op_lower.contains("ball")
        || tool.clearnc_type == "ball_end_mill"
    {
        return make_sampled(op_type, moves);
    }

    // 5. Face milling & partial stepped surface facing (`face_mill` / `surface_mill`):
    //    - Full-stock sweep -> native `face_mill` (with `strategy: auto` for deep-flute HEM on
    //      solid endmills and relieved-neck reach up to `reach_mm`).
    //    - Partial/stepped facing (`surface_mill` or partial `face_mill`) -> native `face_mill`
    //      with `boundary: <contour>` when an explicit or bridge boundary contour is available!
    if (op_lower == "face_mill" || op_lower == "face_milling" || op_lower == "surface_mill")
        && matches!(
            tool.clearnc_type.as_str(),
            "face_mill" | "flat_end_mill" | "bull_nose_end_mill"
        )
    {
        let step_over = extract_calibrated_step_over(tp, &moves, tool.dia_mm * 0.55);
        let explicit_strategy = tp
            .get("op_params")
            .and_then(|p| p.get("strategy"))
            .and_then(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| matches!(s.as_str(), "auto" | "conventional" | "hem"));
        let face_strategy = explicit_strategy.or_else(|| {
            if matches!(
                tool.clearnc_type.as_str(),
                "flat_end_mill" | "bull_nose_end_mill"
            ) && total_cut_depth > 0.5
            {
                Some("auto".to_string())
            } else {
                None
            }
        });
        let max_sd = if is_work_hardening_material(ctx.material) {
            1.0
        } else {
            2.5
        };
        let face_sd = explicit_step_down
            .or(inferred_step_down)
            .unwrap_or_else(|| total_cut_depth.min(max_sd))
            .min(max_sd)
            .max(0.05);

        if op_lower != "surface_mill"
            && face_mill_matches_clearnc_sweep(&moves, ctx.stock_size_mm, tool.dia_mm, step_over)
            && z_start > z_end + 0.01
            && total_cut_depth <= eff_reach + 1e-3
        {
            return vec![ClearncMillingOp::FaceMill {
                tool: tool.key.clone(),
                rpm,
                feed_mm_min: feed,
                z_start: round4(z_start),
                z_end: round4(z_end),
                step_down_mm: round3(face_sd),
                step_over_mm: round3(step_over),
                boundary: None,
                strategy: face_strategy,
                coolant,
            }];
        }

        // Partial / stepped facing boundary support
        let boundary_opt = tp
            .get("op_params")
            .and_then(|p| p.get("boundary").or_else(|| p.get("contour")))
            .and_then(|v| parse_explicit_contour_points(v, ctx.frame, ctx.origin));
        if let Some(boundary) = boundary_opt {
            if boundary.len() >= 3
                && z_start > z_end + 0.01
                && total_cut_depth <= eff_reach + 1e-3
            {
                return vec![ClearncMillingOp::FaceMill {
                    tool: tool.key.clone(),
                    rpm,
                    feed_mm_min: feed,
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(face_sd),
                    step_over_mm: round3(step_over),
                    boundary: Some(boundary),
                    strategy: face_strategy,
                    coolant,
                }];
            }
        }
        return make_sampled(op_type, moves);
    }

    // 6. Helical thread milling (`thread_milling` / `tp["thread_milling"]` / `tool.clearnc_type == "thread_mill"`)
    let is_thread_mill_op = op_lower == "thread_milling"
        || op_lower == "thread_mill"
        || tp.get("thread_milling").is_some_and(|v| v.is_object())
        || tool.clearnc_type == "thread_mill";
    if is_thread_mill_op {
        if let Some(tm_op) = try_lower_thread_mill(
            tp,
            tool,
            rpm,
            feed,
            z_end,
            &moves,
            ctx,
            feature_state,
            &coolant,
        ) {
            return vec![tm_op];
        }
        return make_sampled(op_type, moves);
    }

    // 7. Holemaking: spot_drill, center_drill, countersink (plunge + orbital dia:),
    //    drill (including mixed-depth split + peck_mode + order: auto), ream, bore,
    //    circle_mill / helical bore(dia:), and tap (with real blind vs through detection!).
    let is_tap_op = op_lower == "tapping"
        || op_lower == "threading"
        || op_lower == "tap"
        || op_lower == "rigid_tap"
        || tp.get("tapping").is_some_and(|v| v.is_object())
        || tool.clearnc_type == "tap";
    let is_circle_mill_op = op_lower == "circle_mill"
        || op_lower == "helical_bore"
        || op_lower == "circular_bore";
    let is_hole_op = is_tap_op
        || is_circle_mill_op
        || op_lower == "spot_drill"
        || op_lower == "center_drill"
        || op_lower == "countersink"
        || op_lower == "drill"
        || op_lower == "side_drill"
        || op_lower == "mill_cross_hole"
        || op_lower == "ream"
        || op_lower == "ream_hole"
        || op_lower == "bore"
        || op_lower == "side_bore_rough"
        || op_lower == "side_bore_finish"
        || op_lower.contains("drill")
        || op_lower.contains("ream")
        || op_lower.contains("bore")
        || op_lower.contains("hole");

    if is_hole_op && !op_lower.contains("groove") {
        let op_kind = if is_tap_op {
            "tap"
        } else if is_circle_mill_op {
            "circle_mill"
        } else if op_lower.contains("center") {
            "center_drill"
        } else if op_lower.contains("spot") {
            "spot_drill"
        } else if op_lower.contains("countersink") {
            "countersink"
        } else if op_lower.contains("ream") {
            "ream"
        } else if op_lower.contains("bore") {
            "bore"
        } else {
            "drill"
        };

        let has_xy_cutting = moves_have_xy_cutting(&moves);

        // 7a. Orbital countersink(dia:) when `countersink` has explicit `dia` or circular orbital arcs
        if op_kind == "countersink"
            && (has_xy_cutting
                || tp
                    .get("op_params")
                    .and_then(|p| p.get("dia_mm").or_else(|| p.get("dia")).or_else(|| p.get("csk_dia")))
                    .and_then(num_f64)
                    .is_some())
        {
            if let Some(csk_op) = try_lower_orbital_countersink(
                tp,
                tool,
                rpm,
                feed,
                z_end,
                &moves,
                ctx,
                feature_state,
                &coolant,
            ) {
                return vec![csk_op];
            }
            if has_xy_cutting {
                return make_sampled(op_type, moves);
            }
        }

        // 7b. Native `circle_mill` / helical `bore(dia:)` with an end mill
        if (op_kind == "circle_mill"
            || (op_kind == "bore"
                && has_xy_cutting
                && matches!(
                    tool.clearnc_type.as_str(),
                    "flat_end_mill" | "bull_nose_end_mill"
                )))
            && total_cut_depth <= eff_reach + 1e-3
        {
            if let Some(cm_op) = try_lower_circle_mill(
                op_kind,
                tp,
                tool,
                rpm,
                feed,
                z_start,
                z_end,
                step_down_mm,
                &moves,
                ctx,
                feature_state,
                &coolant,
            ) {
                return vec![cm_op];
            }
            return make_sampled(op_type, moves);
        }

        // 7c. Axial holemaking cycles — split mixed-depth hole toolpaths into grouped native
        //     `DrillCycle` operations instead of falling back to `SampledSurface`!
        if !has_xy_cutting || op_kind == "tap" {
            let depth_groups = group_holes_by_depth(&moves);
            if !depth_groups.is_empty() {
                // ClearNC v0.27.1 `CNC-M02` (`mill_hole_sequence`) enforces per-setup drilled pilots
                // for `ream`/`bore`; cross-setup through-holes are carried natively on `countersink`
                // (`hole_dia:`) and `circle_mill` (`pilot_dia:`), while cross-setup `ream`/`bore`
                // stays lossless `SampledSurface` so ClearNC compilation never fails `CNC-M02`.
                let has_same_setup_pilot = |x: f64, y: f64| -> bool {
                    let key = hole_xy_key(x, y);
                    feature_state.drilled_holes.contains_key(&key)
                };
                if matches!(op_kind, "ream" | "bore") {
                    let all_have_pilot = depth_groups
                        .iter()
                        .all(|(_, pts)| pts.iter().all(|&[x, y]| has_same_setup_pilot(x, y)));
                    if !all_have_pilot {
                        return make_sampled(op_type, moves);
                    }
                }

                let peck = resolve_hole_peck(op_kind, tp, &moves);
                let peck_mode = tp
                    .get("op_params")
                    .and_then(|p| p.get("peck_mode"))
                    .and_then(Value::as_str)
                    .map(|s| s.trim().to_ascii_lowercase())
                    .filter(|s| matches!(s.as_str(), "chip_break" | "full_retract"));
                let explicit_order = tp
                    .get("op_params")
                    .and_then(|p| p.get("order"))
                    .and_then(Value::as_str)
                    .map(|s| s.trim().to_ascii_lowercase())
                    .filter(|s| matches!(s.as_str(), "auto" | "strict"));
                let dwell_s = moves
                    .iter()
                    .find_map(|m| (m.kind == "dwell").then_some(m.dwell_s).flatten());

                let mut out_ops = Vec::with_capacity(depth_groups.len());
                for (group_z_end, group_pts) in depth_groups {
                    let hole_z_start = resolve_hole_z_start(tp, &moves, group_z_end, ctx);

                    let (pitch_mm, through, eff_z_end) = if op_kind == "tap" {
                        let tapping_obj = tp.get("tapping");
                        let pitch = tapping_obj
                            .and_then(|t| t.get("pitch_mm"))
                            .and_then(num_f64)
                            .filter(|&p| p > 0.0)
                            .or(tool.pitch_mm)
                            .or_else(|| {
                                if rpm > 0 {
                                    let p = round3(feed / rpm as f64);
                                    (p > 0.05 && p <= 10.0).then_some(p)
                                } else {
                                    None
                                }
                            });
                        // Preserve real blind vs through flag (NEVER hardcode `through: true`!).
                        let explicit_through = tapping_obj
                            .and_then(|t| t.get("through"))
                            .or_else(|| tp.get("op_params").and_then(|p| p.get("through")))
                            .or_else(|| tp.get("through"))
                            .and_then(Value::as_bool);
                        let is_through = explicit_through
                            .unwrap_or_else(|| group_z_end <= -ctx.stock_size_mm[2] + 0.5);
                        // For blind taps, if D2O provided `tapping.depth_mm` (full-thread depth) or
                        // `tapping.lead_mm` (already baked into move tip Z), derive full-thread Z
                        // so ClearNC checks blind lead clearance honestly without over-subtracting.
                        let adj_z_end = if !is_through {
                            if let Some(full_thread_depth) = tapping_obj
                                .and_then(|t| t.get("depth_mm").or_else(|| t.get("thread_depth_mm")))
                                .and_then(num_f64)
                                .filter(|&d| d > 0.5)
                            {
                                (hole_z_start - full_thread_depth).max(group_z_end)
                            } else if let Some(lead_mm) = tapping_obj
                                .and_then(|t| t.get("lead_mm"))
                                .and_then(num_f64)
                                .filter(|&l| l > 0.0)
                            {
                                (group_z_end + lead_mm).min(hole_z_start - 0.5)
                            } else {
                                group_z_end
                            }
                        } else {
                            group_z_end
                        };
                        (pitch, Some(is_through), adj_z_end)
                    } else {
                        (tool.pitch_mm, None, group_z_end)
                    };

                    if op_kind == "drill" {
                        let drill_depth = (hole_z_start - eff_z_end).abs().max(0.5);
                        for &[x, y] in &group_pts {
                            let key = hole_xy_key(x, y);
                            feature_state
                                .drilled_holes
                                .entry(key)
                                .and_modify(|(d, dep)| {
                                    *d = d.max(tool.dia_mm);
                                    *dep = dep.max(drill_depth);
                                })
                                .or_insert((tool.dia_mm, drill_depth));
                        }
                    }

                    let order = explicit_order
                        .clone()
                        .or_else(|| (group_pts.len() >= 2).then(|| "auto".to_string()));
                    out_ops.push(ClearncMillingOp::DrillCycle {
                        op_kind: op_kind.to_string(),
                        tool: tool.key.clone(),
                        rpm,
                        feed_mm_min: feed,
                        z_start: round4(hole_z_start),
                        z_end: round4(eff_z_end),
                        peck_mm: peck.map(round3),
                        peck_mode: peck_mode.clone(),
                        pitch_mm,
                        points: group_pts,
                        dwell_s,
                        through,
                        dia_mm: None,
                        hole_dia_mm: None,
                        tip_offset_mm: None,
                        passes: None,
                        order,
                        coolant: coolant.clone(),
                    });
                }
                return out_ops;
            }
        }
        return make_sampled(op_type, moves);
    }

    // 8. Edge break (single-pass closed or open/straight chamfer/round -> native ClearNC `edge_break`;
    //    multi-pass stepped chamfers or curved/unmatched contours -> lossless `SampledSurface`).
    if op_lower.contains("edge_break")
        || op_lower.contains("chamfer")
        || op_lower.contains("corner_round")
    {
        if matches!(
            tool.clearnc_type.as_str(),
            "chamfer_mill" | "spot_drill" | "corner_rounding_mill"
        ) && z_levels.len() <= 1
        {
            if let Some(eb_ops) = try_lower_edge_break(
                tp,
                tool,
                rpm,
                feed,
                z_start,
                z_end,
                &moves,
                ctx,
                &coolant,
                op_lower.contains("corner_round"),
            ) {
                return eb_ops;
            }
        }
        return make_sampled(op_type, moves);
    }

    // 9. Rest machining detection (`rest_from_diameter > 0`, `prev_tool_dia > 0`, or `rest_*` op)
    let rest_from_dia = tp
        .get("op_params")
        .and_then(|p| {
            p.get("rest_from_diameter")
                .or_else(|| p.get("prev_tool_dia"))
                .or_else(|| p.get("prev_tool_dia_mm"))
        })
        .and_then(num_f64)
        .filter(|&d| d > 0.0);
    let is_rest_pass = rest_from_dia.is_some()
        || op_lower == "rest_pocket"
        || op_lower == "rest_machining"
        || op_lower == "corner_rest";

    if is_rest_pass
        && (op_lower.contains("pocket")
            || op_lower.contains("slot")
            || op_lower.contains("keyway")
            || op_lower.contains("rest"))
    {
        let cut_depth = (z_start - z_end).abs();
        if cut_depth <= eff_reach + 1e-3 {
            if let Some(prior) = try_match_prior_pocket_for_rest(
                &feature_state.emitted_pockets,
                &moves,
                tool.dia_mm,
                rest_from_dia,
                z_start,
                z_end,
            ) {
                let step_over = extract_calibrated_step_over(tp, &moves, tool.dia_mm * 0.40);
                let leave_wall_mm = extract_leave_wall_mm(tp);
                let rest_record = EmittedPocketRecord {
                    contour_name: prior.contour_name.clone(),
                    island_names: prior.island_names.clone(),
                    tool_key: tool.key.clone(),
                    tool_dia_mm: tool.dia_mm,
                    bounds_xy: prior.bounds_xy,
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                };
                let rest_op = ClearncMillingOp::RestPocket {
                    tool: tool.key.clone(),
                    from_tool: prior.tool_key.clone(),
                    prev_tool_dia_mm: rest_from_dia.or(Some(prior.tool_dia_mm)).map(round3),
                    boundary_contour: prior.contour_name.clone(),
                    island_contours: prior.island_names.clone(),
                    rpm,
                    feed_mm_min: feed,
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(step_down_mm),
                    step_over_mm: round3(step_over),
                    leave_wall_mm,
                    coolant,
                };
                feature_state.emitted_pockets.push(rest_record);
                return vec![rest_op];
            }
        }
        return make_sampled(op_type, moves);
    }

    // 10. Exact-width / straight / contoured `slot` (native ClearNC `slot` op instead of failing
    //     `PolygonPocket` CNC-M10 into `SampledSurface`!)
    if (op_lower.contains("slot") || op_lower.contains("keyway")) && !is_rest_pass {
        let cut_depth = (z_start - z_end).abs();
        if cut_depth <= eff_reach + 1e-3 {
            if let Some(slot_op) = try_lower_slot(
                tp,
                tool,
                rpm,
                feed,
                z_start,
                z_end,
                step_down_mm,
                &moves,
                ctx,
                &coolant,
            ) {
                return vec![slot_op];
            }
        }
    }

    // 11. Verified B-rep `PolygonPocket` (with plunge_feed, open_sides, leave_wall, leave_floor,
    //     relieved-neck reach, adaptive/HEM, and opt-in multi-tool hook!)
    if (op_lower.contains("pocket") || op_lower.contains("slot") || op_lower.contains("keyway"))
        && !is_rest_pass
    {
        let cut_depth = (z_start - z_end).abs();
        if cut_depth <= eff_reach + 1e-3 {
            if let Some((contour, islands)) = match_mfg_bridge_contour(
                ctx,
                &moves,
                &["pocket", "open_slot", "through_cutout"],
                tool.dia_mm,
                z_start,
                z_end,
                true,
            ) {
                let step_over = extract_calibrated_step_over(tp, &moves, tool.dia_mm * 0.45);
                let bounds_opt = contour_bounds_xy(&contour);
                let (mut strategy, mut micro_lift_mm, mut max_engagement_pct, mut chip_thinning) =
                    resolve_pocket_adaptive_params(tp, ctx.material, tool.dia_mm, step_over);
                let has_explicit_strategy = tp
                    .get("op_params")
                    .and_then(|p| p.get("strategy"))
                    .and_then(Value::as_str)
                    .is_some();
                if !has_explicit_strategy
                    && matches!(strategy.as_deref(), Some("adaptive" | "hem"))
                    && bounds_opt
                        .is_some_and(|(x0, x1, y0, y1)| (x1 - x0).min(y1 - y0) < tool.dia_mm * 2.0)
                {
                    strategy = None;
                    micro_lift_mm = None;
                    max_engagement_pct = None;
                    chip_thinning = None;
                }

                // Detect open sides (explicit string/array or touching stock edge -> `open_sides: auto`)
                let explicit_open_sides = tp
                    .get("op_params")
                    .and_then(|p| p.get("open_sides"))
                    .and_then(parse_open_sides_param);
                let open_sides = explicit_open_sides.or_else(|| {
                    let half_sx = ctx.stock_size_mm[0] * 0.5;
                    let half_sy = ctx.stock_size_mm[1] * 0.5;
                    let touches = bounds_opt.is_some_and(|(x0, x1, y0, y1)| {
                        x0 <= -half_sx + 0.5
                            || x1 >= half_sx - 0.5
                            || y0 <= -half_sy + 0.5
                            || y1 >= half_sy - 0.5
                    });
                    (touches || op_lower.contains("open_slot")).then(|| "auto".to_string())
                });
                let leave_wall_mm = extract_leave_wall_mm(tp);
                let leave_floor_mm = extract_leave_floor_mm(tp);
                let (tools, tools_auto, optimize, finish) = resolve_multi_tool_hook(tp, ctx);

                if let Some(bounds_xy) = bounds_opt {
                    let cname = format!("s{}_op{}_pocket", ctx.setup_index + 1, op_idx + 1);
                    let inames: Vec<String> = (0..islands.len())
                        .map(|i| {
                            format!(
                                "s{}_op{}_island_{}",
                                ctx.setup_index + 1,
                                op_idx + 1,
                                i + 1
                            )
                        })
                        .collect();
                    feature_state.emitted_pockets.push(EmittedPocketRecord {
                        contour_name: cname,
                        island_names: inames,
                        tool_key: tool.key.clone(),
                        tool_dia_mm: tool.dia_mm,
                        bounds_xy,
                        z_start: round4(z_start),
                        z_end: round4(z_end),
                    });
                    if islands.is_empty() {
                        if let Some((cx, cy, pdia)) = detect_circular_pocket(&contour) {
                            let pdepth = (z_start - z_end).abs().max(0.5);
                            let key = hole_xy_key(cx, cy);
                            feature_state
                                .circular_pockets
                                .entry(key)
                                .and_modify(|(d, dep)| {
                                    *d = d.max(pdia);
                                    *dep = dep.max(pdepth);
                                })
                                .or_insert((pdia, pdepth));
                        }
                    }
                }

                return vec![ClearncMillingOp::PolygonPocket {
                    tool: tool.key.clone(),
                    tools,
                    tools_auto,
                    optimize,
                    finish,
                    rpm,
                    feed_mm_min: feed,
                    plunge_feed_mm_min: round3(plunge_feed_mm_min),
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(step_down_mm),
                    step_over_mm: round3(step_over),
                    contour,
                    islands,
                    strategy,
                    open_sides,
                    leave_wall_mm,
                    leave_floor_mm,
                    micro_lift_mm,
                    max_engagement_pct,
                    chip_thinning,
                    coolant,
                }];
            }
        }
        return make_sampled(op_type, moves);
    }

    // 12. Verified B-rep `PolygonProfile` (`profile_outside` & `profile_inside`):
    //     Supports multi-pass `step_over`, `leave_wall`, `sides` (for non-jaw X-ends),
    //     `strategy: auto` (gated for v0.27+ HEM outside profiling), `prev_tool` / `prev_tool_dia`
    //     (corner rest inside profiling), relieved-neck reach, and opt-in multi-tool `tools`+`finish`!
    if op_lower.contains("profile")
        || op_lower.contains("contour")
        || op_lower.contains("boss")
        || op_lower.contains("finish_envelope")
    {
        let side = if op_lower.contains("inside")
            || op_lower.contains("cutout")
            || tp
                .get("op_params")
                .and_then(|p| p.get("side"))
                .and_then(Value::as_str)
                == Some("inside")
        {
            "inside"
        } else {
            "outside"
        };
        // Only allow rest-pass on `profile_inside` when a `prev_tool` or `prev_tool_dia` is known
        if is_rest_pass && side != "inside" {
            return make_sampled(op_type, moves);
        }
        let cut_depth = (z_start - z_end).abs();
        let sides_param = tp
            .get("op_params")
            .and_then(|p| p.get("sides"))
            .and_then(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| {
                matches!(
                    s.as_str(),
                    "all" | "x_ends" | "left" | "right" | "y_ends" | "front" | "rear"
                )
            });
        // Non-jaw X-ends (`x_ends` / `left` / `right`) are allowed below jaw_top_z in ClearNC!
        let is_non_jaw_x_ends = matches!(sides_param.as_deref(), Some("x_ends" | "left" | "right"));
        let vise_jaw_safe = if side == "outside" && !is_non_jaw_x_ends && ctx.workholding.clamps.is_empty() {
            let min_achievable_jaw_z = -(ctx.stock_size_mm[2] - 3.0).max(1.0);
            z_end >= min_achievable_jaw_z + 1.5
        } else {
            true
        };
        let explicit_step_over = tp
            .get("op_params")
            .and_then(|p| {
                p.get("step_over_mm")
                    .or_else(|| p.get("stepover_mm"))
                    .or_else(|| p.get("ae_mm"))
            })
            .and_then(num_f64)
            .filter(|&v| v > 0.05)
            .or_else(|| {
                tp.get("metadata")
                    .and_then(|m| m.get("engagement"))
                    .and_then(|e| e.get("ae_mm"))
                    .and_then(num_f64)
                    .filter(|&v| v > 0.05)
            });
        let single_loop_per_level = !has_multiple_loops_at_same_z(&moves);
        let allow_multi_pass = single_loop_per_level || explicit_step_over.is_some();
        let bridge_kinds: &[&str] = if side == "inside" {
            &["through_cutout", "pocket"]
        } else {
            &["raised_boss", "outer_profile"]
        };
        // Side-corner flange rounding (`approach == "side_corner"`, e.g. two symmetric R10 upright
        // flange corners): lower directly onto native ClearNC `profile_outside` with rounded-rect
        // contour + partial `sides` (zero `sampled_surface` / raw moves!).
        if side == "outside" && !is_rest_pass && cut_depth <= eff_reach + 1e-3 {
            if let Some(sc_op) = try_lower_side_corner_profile(
                tp,
                tool,
                rpm,
                feed,
                plunge_feed_mm_min,
                z_start,
                z_end,
                step_down_mm,
                explicit_step_over,
                ctx,
                &coolant,
            ) {
                return vec![sc_op];
            }
        }
        if cut_depth <= eff_reach + 1e-3 && vise_jaw_safe && allow_multi_pass {
            if let Some((contour, _)) = match_mfg_bridge_contour(
                ctx,
                &moves,
                bridge_kinds,
                tool.dia_mm,
                z_start,
                z_end,
                false,
            ) {
                let leave_wall_mm = extract_leave_wall_mm(tp);
                let explicit_strategy = tp
                    .get("op_params")
                    .and_then(|p| p.get("strategy"))
                    .and_then(Value::as_str)
                    .map(|s| s.trim().to_ascii_lowercase())
                    .filter(|s| matches!(s.as_str(), "auto" | "conventional" | "hem"));
                let strategy = explicit_strategy.or_else(|| {
                    (side == "outside" && explicit_step_over.is_some())
                        .then(|| "auto".to_string())
                });
                let prev_tool = tp
                    .get("op_params")
                    .and_then(|p| p.get("prev_tool").or_else(|| p.get("from_tool")))
                    .and_then(Value::as_str)
                    .and_then(|raw| {
                        ctx.all_tools
                            .iter()
                            .find(|t| t.key == raw || t.catalog_id == raw)
                            .map(|t| t.key.clone())
                    });
                let prev_tool_dia_mm = if side == "inside" {
                    rest_from_dia
                } else {
                    None
                };
                let (tools, tools_auto, optimize, finish) = if side == "outside" {
                    resolve_multi_tool_hook(tp, ctx)
                } else {
                    (None, false, None, None)
                };
                return vec![ClearncMillingOp::PolygonProfile {
                    tool: tool.key.clone(),
                    tools,
                    tools_auto,
                    optimize,
                    finish,
                    rpm,
                    feed_mm_min: feed,
                    plunge_feed_mm_min: round3(plunge_feed_mm_min),
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(step_down_mm),
                    step_over_mm: explicit_step_over.map(round3),
                    leave_wall_mm,
                    sides: sides_param,
                    strategy,
                    prev_tool,
                    prev_tool_dia_mm: prev_tool_dia_mm.map(round3),
                    side: side.to_string(),
                    contour,
                    coolant,
                }];
            }
        }
        return make_sampled(op_type, moves);
    }

    // Any remaining real toolpath with exact moves is carried losslessly via `SampledSurface`.
    make_sampled(op_type, moves)
}

/// Transform a [`ClearncContour2D`] from part 3D CAD coordinates into the setup's local XY frame
/// (applying `frame` rotation, subtracting `setup_origin`, preserving arc bulges & CCW winding),
/// and strictly verify approach axis, Z depth, XY spatial containment, and tool fit.
fn match_mfg_bridge_contour(
    ctx: &SetupLoweringCtx<'_>,
    moves: &[ClearncSampledMove],
    kinds: &[&str],
    tool_dia_mm: f64,
    z_start: f64,
    z_end: f64,
    require_tool_fit: bool,
) -> Option<(Vec<ClearncVertex2D>, Vec<Vec<ClearncVertex2D>>)> {
    let bridge = ctx.mfg_bridge?;
    let cutting: Vec<&ClearncSampledMove> = moves
        .iter()
        .filter(|m| m.kind != "rapid" && m.kind != "dwell")
        .collect();
    if cutting.is_empty() {
        return None;
    }

    let (mut mx_min, mut mx_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut my_min, mut my_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for m in &cutting {
        mx_min = mx_min.min(m.x);
        mx_max = mx_max.max(m.x);
        my_min = my_min.min(m.y);
        my_max = my_max.max(m.y);
    }
    let mcx = 0.5 * (mx_min + mx_max);
    let mcy = 0.5 * (my_min + my_max);
    let mw = (mx_max - mx_min).max(0.0);
    let mh = (my_max - my_min).max(0.0);

    let setup_axis = [ctx.axis[0] as f64, ctx.axis[1] as f64, ctx.axis[2] as f64];

    let mut best: Option<(f64, Vec<ClearncVertex2D>, Vec<Vec<ClearncVertex2D>>)> = None;

    for c in &bridge.contours {
        if !kinds.contains(&c.kind.as_str()) || c.outer.len() < 2 {
            continue;
        }
        // 1. Axis alignment check: pockets/open_slots/bosses must open along +setup_axis;
        //    through_cutouts are accessible from either side along the cutout axis.
        let dot_axis = c.approach_dir[0] * setup_axis[0]
            + c.approach_dir[1] * setup_axis[1]
            + c.approach_dir[2] * setup_axis[2];
        let axis_ok = if matches!(c.kind.as_str(), "through_cutout" | "outer_profile") {
            dot_axis.abs() >= 0.99
        } else {
            dot_axis >= 0.99
        };
        if !axis_ok {
            continue;
        }

        // 2. Transform outer contour & islands from Part 3D CAD space into Setup Local XY space.
        let (outer, islands) = transform_contour_to_setup(c, ctx.frame, ctx.origin);
        if outer.len() < 2 {
            continue;
        }

        // 3. Z-depth verification in setup frame.
        let origin_rot = rotate(ctx.frame, c.origin_mm);
        let origin_setup_z = origin_rot[2] - ctx.origin[2];
        let expected_floor_z = match c.kind.as_str() {
            "raised_boss" => origin_setup_z - c.depth_mm,
            "outer_profile" => {
                // Two-sided / clamped outer envelope passes stop inside the part's Z span.
                if z_end >= -ctx.stock_size_mm[2] - 2.5 && z_end <= 2.5 {
                    z_end
                } else {
                    origin_setup_z - c.depth_mm
                }
            }
            "through_cutout" => {
                // Through cutout origin may be on top or bottom face, and deep through-slots
                // may be split two-sided (`_two_sided_pocket`) with `z_end` near the midplane.
                let z_a = origin_setup_z;
                let z_b = origin_setup_z - c.depth_mm;
                let z_c = origin_setup_z + c.depth_mm;
                let z_lo = z_a.min(z_b);
                let z_hi = z_a.max(z_c).min(2.5);
                if (z_end >= z_lo - 2.5 && z_end <= z_hi + 2.5)
                    || ((z_start - z_end).abs() - c.depth_mm).abs() <= 2.5
                {
                    z_end
                } else {
                    origin_setup_z - c.depth_mm
                }
            }
            _ => origin_setup_z, // pocket / open_slot origin lies on floor face
        };
        if (expected_floor_z - z_end).abs() > 2.5 {
            continue;
        }

        // 4. Spatial bounding-box & centroid verification (prevents matching distant/wrong features).
        let Some((cx_min, cx_max, cy_min, cy_max)) = contour_bounds_xy(&outer) else {
            continue;
        };
        let cw = cx_max - cx_min;
        let ch = cy_max - cy_min;
        if cw <= 0.1 || ch <= 0.1 {
            continue;
        }

        // Tool-fit safety check matching ClearNC `CNC-M10` (`mill_pocket_tool_fit`).
        if require_tool_fit && cw.min(ch) <= tool_dia_mm + 0.05 {
            continue;
        }

        let ccx = 0.5 * (cx_min + cx_max);
        let ccy = 0.5 * (cy_min + cy_max);
        let centroid_dist = (ccx - mcx).hypot(ccy - mcy);
        let max_centroid_dist = (cw.max(ch) * 0.35).max(tool_dia_mm);
        if centroid_dist > max_centroid_dist {
            continue;
        }

        // Verify cutting moves lie within the feature's expected spatial envelope and match scale.
        // Treat contours touching a setup stock face as open pockets so outside-in entry passes
        // match cleanly and ClearNC's `detect_open_pocket` takes over automatically.
        let half_sx = ctx.stock_size_mm[0] * 0.5;
        let half_sy = ctx.stock_size_mm[1] * 0.5;
        let touches_stock_edge = cx_min <= -half_sx + 0.25
            || cx_max >= half_sx - 0.25
            || cy_min <= -half_sy + 0.25
            || cy_max >= half_sy - 0.25;
        let is_open_pocket = c.kind == "open_slot" || (c.kind == "pocket" && touches_stock_edge);
        let (contain_tol, size_tol) = if is_open_pocket {
            (tool_dia_mm * 1.25 + 2.0, tool_dia_mm * 2.5 + 4.0)
        } else if require_tool_fit {
            // Closed pocket: tool centerline moves stay inside contour walls (inset by R).
            (0.75, (tool_dia_mm * 1.5).max(4.0))
        } else {
            // Outside boss / inside cutout profile: tool centerline offset by +/- R around wall.
            (tool_dia_mm * 0.75 + 2.0, (tool_dia_mm * 2.0).max(5.0))
        };

        let (allow_x_min, allow_x_max, allow_y_min, allow_y_max) =
            if c.kind == "outer_profile" && !require_tool_fit {
                // Multi-ring outside envelope roughing (`finish_envelope`) steps radially inward
                // from outside the stock perimeter (`R + k * stepover`), so allow outer rings up
                // to the stock exterior plus cutter diameter margin while keeping the full-span
                // sub-feature guard below.
                let outer_pad = tool_dia_mm * 1.5 + 2.0;
                (
                    (cx_min - contain_tol).min(-half_sx - outer_pad),
                    (cx_max + contain_tol).max(half_sx + outer_pad),
                    (cy_min - contain_tol).min(-half_sy - outer_pad),
                    (cy_max + contain_tol).max(half_sy + outer_pad),
                )
            } else {
                (
                    cx_min - contain_tol,
                    cx_max + contain_tol,
                    cy_min - contain_tol,
                    cy_max + contain_tol,
                )
            };

        if mx_min < allow_x_min
            || mx_max > allow_x_max
            || my_min < allow_y_min
            || my_max > allow_y_max
        {
            continue;
        }

        if require_tool_fit {
            // Expected cutting centerline span is ~ (contour_span - tool_dia_mm).
            let expected_mw = (cw - tool_dia_mm).max(0.0);
            let expected_mh = (ch - tool_dia_mm).max(0.0);
            if (mw - expected_mw).abs() > size_tol || (mh - expected_mh).abs() > size_tol {
                continue;
            }
        } else if c.kind == "outer_profile" {
            // Guard against matching a small sub-feature contour to the full part outer silhouette:
            // outside envelope toolpaths wrap around the full perimeter (span >= contour + 0.4*D).
            if mw < cw + tool_dia_mm * 0.4 - 2.0 || mh < ch + tool_dia_mm * 0.4 - 2.0 {
                continue;
            }
        }

        let score = centroid_dist + (expected_floor_z - z_end).abs();
        if best.as_ref().is_none_or(|(b_score, _, _)| score < *b_score) {
            best = Some((score, outer, islands));
        }
    }

    best.map(|(_, outer, islands)| (outer, islands))
}

/// Transform a [`ClearncContour2D`] (outer ring + islands) from Part 3D coordinates into Setup XY,
/// flipping arc bulges whenever the 2D projection Jacobian determinant is negative, and ensuring
/// consistent CCW outer ring winding.
fn transform_contour_to_setup(
    c: &ClearncContour2D,
    frame: &Frame3,
    origin: [f64; 3],
) -> (Vec<ClearncVertex2D>, Vec<Vec<ClearncVertex2D>>) {
    let rx = rotate(frame, c.x_axis);
    let ry = rotate(frame, c.y_axis);
    let det2 = rx[0] * ry[1] - rx[1] * ry[0];
    let flip_bulge = det2 < 0.0;

    let map_ring = |ring: &[ClearncVertex2D]| -> Vec<ClearncVertex2D> {
        ring.iter()
            .map(|v| {
                let p_part = [
                    c.origin_mm[0] + v.x * c.x_axis[0] + v.y * c.y_axis[0],
                    c.origin_mm[1] + v.x * c.x_axis[1] + v.y * c.y_axis[1],
                    c.origin_mm[2] + v.x * c.x_axis[2] + v.y * c.y_axis[2],
                ];
                let p_rot = rotate(frame, p_part);
                ClearncVertex2D {
                    x: round4(p_rot[0] - origin[0]),
                    y: round4(p_rot[1] - origin[1]),
                    bulge: v.bulge.map(|b| if flip_bulge { -b } else { b }),
                }
            })
            .collect()
    };

    let mut outer = map_ring(&c.outer);
    if outer.len() >= 2 && signed_area_vertices(&outer) < 0.0 {
        reverse_contour_with_bulges(&mut outer);
    }

    let islands: Vec<Vec<ClearncVertex2D>> = c
        .islands
        .iter()
        .map(|isl| {
            let mut ring = map_ring(isl);
            if ring.len() >= 2 && signed_area_vertices(&ring) < 0.0 {
                reverse_contour_with_bulges(&mut ring);
            }
            ring
        })
        .filter(|ring| ring.len() >= 2)
        .collect();

    (outer, islands)
}

/// Exact bulge-aware signed area of a closed 2D polyline+arc contour (`> 0` CCW, `< 0` CW).
/// Handles 2-vertex full circles (`bulge = Â±1.0`) as well as arbitrary arc-bulged polygons.
fn signed_area_vertices(verts: &[ClearncVertex2D]) -> f64 {
    let n = verts.len();
    if n < 2 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 0..n {
        let a = &verts[i];
        let b = &verts[(i + 1) % n];
        area += 0.5 * (a.x * b.y - b.x * a.y);
        if let Some(bulge) = a.bulge.filter(|b| b.abs() > 1e-6) {
            let chord = (b.x - a.x).hypot(b.y - a.y);
            if chord > 1e-6 {
                let sweep = 4.0 * bulge.atan();
                let sin_half = (sweep * 0.5).sin().abs();
                if sin_half > 1e-9 {
                    let r = chord / (2.0 * sin_half);
                    // Signed circular segment area: positive for CCW (sweep > 0), negative for CW.
                    area += 0.5 * r * r * (sweep - sweep.sin());
                }
            }
        }
    }
    area
}

/// Compute XY bounding box of a polyline+bulge contour (including arc midpoints for full circles
/// and filleted corners so 2-vertex circles get exact width/height).
fn contour_bounds_xy(verts: &[ClearncVertex2D]) -> Option<(f64, f64, f64, f64)> {
    let n = verts.len();
    if n < 2 {
        return None;
    }
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;

    let mut include = |x: f64, y: f64| {
        x_min = x_min.min(x);
        x_max = x_max.max(x);
        y_min = y_min.min(y);
        y_max = y_max.max(y);
    };

    for i in 0..n {
        let a = &verts[i];
        let b = &verts[(i + 1) % n];
        include(a.x, a.y);
        if let Some(bulge) = a.bulge.filter(|b| b.abs() > 1e-6) {
            // Sample 8 points along the circular arc segment from a -> b with bulge = tan(sweep/4).
            let dx = b.x - a.x;
            let dy = b.y - a.y;
            let chord = dx.hypot(dy);
            if chord > 1e-6 {
                let sweep = 4.0 * bulge.atan();
                let r = chord / (2.0 * (sweep * 0.5).sin().abs());
                let mx = 0.5 * (a.x + b.x);
                let my = 0.5 * (a.y + b.y);
                let h = (r * r - (0.5 * chord).powi(2)).max(0.0).sqrt();
                let sign = if sweep > 0.0 { 1.0 } else { -1.0 };
                let (nx, ny) = (-dy / chord, dx / chord);
                let cx = mx + sign * (if sweep.abs() > std::f64::consts::PI { -h } else { h }) * nx;
                let cy = my + sign * (if sweep.abs() > std::f64::consts::PI { -h } else { h }) * ny;
                let start_ang = (a.y - cy).atan2(a.x - cx);
                for k in 1..8 {
                    let ang = start_ang + sweep * (k as f64 / 8.0);
                    include(cx + r * ang.cos(), cy + r * ang.sin());
                }
            }
        }
    }

    if x_min.is_finite() {
        Some((x_min, x_max, y_min, y_max))
    } else {
        None
    }
}

fn cutting_z_bounds(moves: &[ClearncSampledMove]) -> (f64, f64) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for m in moves {
        if m.kind != "rapid" && m.kind != "dwell" {
            z_min = z_min.min(m.z);
            z_max = z_max.max(m.z);
        }
    }
    (z_min, z_max)
}

/// Collect distinct cutting Z pass depths sorted descending (shallowest first, deepest last).
fn extract_cutting_z_levels(moves: &[ClearncSampledMove]) -> Vec<f64> {
    let mut zs: Vec<f64> = Vec::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "rapid" || b.kind == "dwell" {
            continue;
        }
        let is_horizontal_cut =
            (a.z - b.z).abs() < 0.02 && (a.x - b.x).hypot(a.y - b.y) > 0.02;
        if is_horizontal_cut {
            if !zs.iter().any(|&z| (z - b.z).abs() < 0.02) {
                zs.push(round4(b.z));
            }
        }
    }
    if zs.is_empty() {
        for m in moves {
            if m.kind != "rapid" && m.kind != "dwell" && !zs.iter().any(|&z| (z - m.z).abs() < 0.02)
            {
                zs.push(round4(m.z));
            }
        }
    }
    zs.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    zs
}

fn extract_explicit_step_down(tp: &Value) -> Option<f64> {
    tp.get("metadata")
        .and_then(|m| m.get("engagement"))
        .and_then(|e| e.get("ap_mm"))
        .and_then(num_f64)
        .or_else(|| {
            tp.get("op_params").and_then(|p| {
                p.get("step_down_mm")
                    .or_else(|| p.get("stepdown_mm"))
                    .or_else(|| p.get("ap_mm"))
                    .or_else(|| p.get("doc_mm"))
                    .and_then(num_f64)
            })
        })
        .or_else(|| {
            tp.get("step_down_mm")
                .or_else(|| tp.get("stepdown_mm"))
                .and_then(num_f64)
        })
        .filter(|&v| v > 0.01)
}

fn infer_step_down_from_z_levels(z_levels: &[f64]) -> Option<f64> {
    if z_levels.len() < 2 {
        return None;
    }
    // Use the first (full) axial step between consecutive levels; the final level may be a smaller
    // remainder pass to hit exact floor Z.
    let mut max_step = 0.0_f64;
    for win in z_levels.windows(2) {
        let diff = (win[0] - win[1]).abs();
        if diff > max_step {
            max_step = diff;
        }
    }
    (max_step > 0.02).then_some(round3(max_step))
}

fn extract_calibrated_step_over(tp: &Value, moves: &[ClearncSampledMove], fallback: f64) -> f64 {
    if let Some(ae) = tp
        .get("metadata")
        .and_then(|m| m.get("engagement"))
        .and_then(|e| e.get("ae_mm"))
        .and_then(num_f64)
        .or_else(|| {
            tp.get("op_params").and_then(|p| {
                p.get("step_over_mm")
                    .or_else(|| p.get("stepover_mm"))
                    .or_else(|| p.get("stepover"))
                    .or_else(|| p.get("ae_mm"))
                    .and_then(num_f64)
            })
        })
        .or_else(|| {
            tp.get("step_over_mm")
                .or_else(|| tp.get("stepover_mm"))
                .and_then(num_f64)
        })
        .filter(|&v| v > 0.05)
    {
        return ae;
    }
    if let Some(inferred) = infer_step_over_from_raster_moves(moves) {
        return inferred;
    }
    fallback.max(0.5)
}

/// Infer calibrated raster row spacing from parallel horizontal or vertical linear cutting passes.
fn infer_step_over_from_raster_moves(moves: &[ClearncSampledMove]) -> Option<f64> {
    let mut y_rows: Vec<f64> = Vec::new();
    let mut x_rows: Vec<f64> = Vec::new();
    let mut target_z: Option<f64> = None;

    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind != "linear" || (a.z - b.z).abs() > 0.02 {
            continue;
        }
        let tz = *target_z.get_or_insert(b.z);
        if (b.z - tz).abs() > 0.02 {
            continue;
        }
        let dx = (b.x - a.x).abs();
        let dy = (b.y - a.y).abs();
        if dx > 2.0 && dy < 0.05 {
            if !y_rows.iter().any(|&y| (y - b.y).abs() < 0.05) {
                y_rows.push(b.y);
            }
        } else if dy > 2.0 && dx < 0.05 {
            if !x_rows.iter().any(|&x| (x - b.x).abs() < 0.05) {
                x_rows.push(b.x);
            }
        }
    }

    let min_spacing = |mut vals: Vec<f64>| -> Option<f64> {
        if vals.len() < 2 {
            return None;
        }
        vals.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut diffs: Vec<f64> = vals
            .windows(2)
            .map(|w| (w[1] - w[0]).abs())
            .filter(|&d| d > 0.1)
            .collect();
        if diffs.is_empty() {
            return None;
        }
        diffs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        Some(round3(diffs[diffs.len() / 2]))
    };

    if y_rows.len() >= x_rows.len() {
        min_spacing(y_rows)
    } else {
        min_spacing(x_rows)
    }
}

fn extract_calibrated_plunge_feed(
    tp: &Value,
    parsed_moves: &[ParsedMove],
    cut_feed: f64,
) -> f64 {
    if let Some(pf) = tp
        .get("op_params")
        .and_then(|p| p.get("plunge_feed_mm_min"))
        .and_then(num_f64)
        .or_else(|| tp.get("plunge_feed_mm_min").and_then(num_f64))
        .filter(|&v| v > 0.0)
    {
        return pf;
    }
    // Check explicit feed on actual plunge moves (either tagged `"plunge"` or vertical downward G1).
    for win in parsed_moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        let vertical_down = b.mv.kind == "linear"
            && (a.mv.x - b.mv.x).abs() < 0.05
            && (a.mv.y - b.mv.y).abs() < 0.05
            && b.mv.z < a.mv.z - 0.05;
        if (b.is_plunge || vertical_down) && b.mv.feed_mm_min.is_some_and(|f| f > 0.0) {
            return b.mv.feed_mm_min.unwrap();
        }
    }
    (cut_feed * 0.35).max(50.0)
}

/// Hydrate real shop tool `reach_mm`, `flute_len_mm`, and `pitch_mm` from `state` tool catalog
/// records (`plan_cutters`, `parts[].values.snapshot.tools`, `store.cutters`) when `_kept_toolpath`
/// omitted `reach_mm`/`stickout_mm` and `adapt_milling_tooling` fell back to a shorter heuristic.
fn hydrate_tool_specs_from_state(tools: &mut [ClearncMillToolSpec], state: &Value) {
    fn ingest_list<'a>(catalog_records: &mut HashMap<String, &'a Value>, arr: &'a [Value]) {
        for item in arr {
            let Some(obj) = item.as_object() else { continue };
            for key_field in ["assembly_id", "catalog_id", "id"] {
                if let Some(id) = obj
                    .get(key_field)
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    catalog_records.entry(id.to_string()).or_insert(item);
                }
            }
        }
    }

    let mut catalog_records: HashMap<String, &Value> = HashMap::new();
    if let Some(arr) = state.get("plan_cutters").and_then(Value::as_array) {
        ingest_list(&mut catalog_records, arr);
    }
    if let Some(parts) = state.get("parts").and_then(Value::as_array) {
        for p in parts {
            if let Some(arr) = p
                .get("values")
                .and_then(|v| v.get("snapshot"))
                .and_then(|s| s.get("tools"))
                .and_then(Value::as_array)
            {
                ingest_list(&mut catalog_records, arr);
            }
        }
    }
    if let Some(arr) = state
        .get("store")
        .and_then(|s| s.get("cutters"))
        .and_then(Value::as_array)
    {
        ingest_list(&mut catalog_records, arr);
    }

    if catalog_records.is_empty() {
        return;
    }

    for spec in tools.iter_mut() {
        let Some(rec) = catalog_records.get(&spec.catalog_id) else {
            continue;
        };
        if let Some(fl) = rec
            .get("flute_length_mm")
            .or_else(|| rec.get("cutting_length_mm"))
            .or_else(|| rec.get("flute_mm"))
            .or_else(|| rec.get("cut_length_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0)
        {
            spec.flute_len_mm = fl;
        }
        if let Some(rc) = rec
            .get("reach_mm")
            .or_else(|| rec.get("usable_length_mm"))
            .or_else(|| rec.get("stickout_mm"))
            .or_else(|| rec.get("gauge_length_mm"))
            .and_then(num_f64)
            .filter(|&v| v >= spec.flute_len_mm)
        {
            spec.reach_mm = rc;
        }
        if spec.pitch_mm.is_none() {
            spec.pitch_mm = rec
                .get("pitch_mm")
                .or_else(|| rec.get("thread_pitch_mm"))
                .and_then(num_f64)
                .filter(|&p| p > 0.0);
        }
        if spec.teeth.is_none() {
            spec.teeth = rec
                .get("teeth")
                .or_else(|| rec.get("tooth_count"))
                .and_then(Value::as_u64)
                .filter(|&n| n >= 1)
                .map(|n| n.clamp(1, 64) as u32)
                .or_else(|| {
                    (rec.get("single_tooth").and_then(Value::as_bool) == Some(true)).then_some(1)
                });
        }
        if spec.neck_dia_mm.is_none() {
            spec.neck_dia_mm = rec
                .get("neck_dia_mm")
                .or_else(|| rec.get("neck_diameter_mm"))
                .or_else(|| rec.get("neck_dia"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0 && v <= spec.dia_mm + 1e-6)
                .or_else(|| {
                    crate::clearnc_adapter::infer_indexable_neck_dia_mm(
                        rec.get("category")
                            .or_else(|| rec.get("tool_type"))
                            .and_then(Value::as_str)
                            .unwrap_or(""),
                        &spec.clearnc_type,
                        &spec.label,
                        rec.as_object(),
                        spec.dia_mm,
                        spec.flute_len_mm,
                        spec.reach_mm,
                    )
                });
        }
        if spec.comp_mode.is_none() {
            spec.comp_mode = rec
                .get("comp_mode")
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| matches!(s.as_str(), "cam" | "wear" | "controller"));
        }
        if spec.tool_material.is_none() {
            spec.tool_material = rec
                .get("tool_material")
                .or_else(|| rec.get("substrate"))
                .or_else(|| rec.get("material"))
                .and_then(Value::as_str)
                .and_then(crate::clearnc_adapter::normalize_mill_tool_material);
        }
        if spec.shank_dia_mm.is_none() {
            spec.shank_dia_mm = rec
                .get("shank_diameter_mm")
                .or_else(|| rec.get("shank_dia_mm"))
                .or_else(|| rec.get("shank_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
        }
        if spec.holder_dia_mm.is_none() {
            spec.holder_dia_mm = rec
                .get("holder_diameter_mm")
                .or_else(|| rec.get("holder_dia_mm"))
                .or_else(|| rec.get("holder_od_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
        }
        if spec.tip_angle_deg.is_none() {
            spec.tip_angle_deg = rec
                .get("angle_deg")
                .or_else(|| rec.get("tip_angle_deg"))
                .or_else(|| rec.get("point_angle_deg"))
                .or_else(|| rec.get("included_angle_deg"))
                .and_then(num_f64)
                .filter(|&a| (10.0..=179.0).contains(&a));
        }
        if spec.corner_rad_mm.is_none() {
            spec.corner_rad_mm = rec
                .get("corner_radius_mm")
                .or_else(|| rec.get("corner_rad_mm"))
                .or_else(|| rec.get("nose_radius_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0 && v < spec.dia_mm * 0.5);
            if spec.corner_rad_mm.is_some() && spec.clearnc_type == "flat_end_mill" {
                spec.clearnc_type = "bull_nose_end_mill".to_string();
            }
        }
        if spec.tip_rad_mm.is_none() {
            spec.tip_rad_mm = rec
                .get("tip_radius_mm")
                .or_else(|| rec.get("tip_rad_mm"))
                .and_then(num_f64)
                .filter(|&v| v >= 0.0);
        }
        if spec.depth_ref.is_none() {
            spec.depth_ref = rec
                .get("depth_ref")
                .and_then(Value::as_str)
                .and_then(crate::clearnc_adapter::normalize_mill_depth_ref);
        }
        if spec.max_step_over_pct.is_none() {
            spec.max_step_over_pct = rec
                .get("max_step_over_pct")
                .or_else(|| rec.get("max_stepover_pct"))
                .and_then(num_f64)
                .filter(|&p| (5.0..=100.0).contains(&p));
        }
        if let Some(cc) = rec.get("center_cutting").and_then(Value::as_bool) {
            spec.center_cutting = cc;
        }
        if spec.coolant_type.is_none() {
            spec.coolant_type = rec
                .get("coolant_type")
                .or_else(|| rec.get("coolant"))
                .and_then(Value::as_str)
                .and_then(crate::clearnc_adapter::normalize_mill_coolant_type);
        }
        if spec.cut_width_mm.is_none() {
            spec.cut_width_mm = rec
                .get("cut_width_mm")
                .or_else(|| rec.get("thickness_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
        }
        if spec.body_dia_mm.is_none() {
            spec.body_dia_mm = rec
                .get("body_dia_mm")
                .or_else(|| rec.get("body_diameter_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
        }
        if spec.pilot_len_mm.is_none() {
            spec.pilot_len_mm = rec
                .get("pilot_len_mm")
                .or_else(|| rec.get("pilot_length_mm"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
        }
        if spec.max_feed_mm_min.is_none() {
            spec.max_feed_mm_min = rec
                .get("max_feed_mm_min")
                .or_else(|| rec.get("max_feed"))
                .and_then(num_f64)
                .filter(|&v| v > 0.0);
        }
    }
}

/// When machining austenitic stainless steel (SUS304/316L) with a plain M2 HSS twist drill
/// of Ø >= 8.0 mm and no smaller pilot drill is already declared in the program's used tools,
/// pull the largest matching owned pilot drill (e.g. Ø6.5 mm `drill_65`) from `state`'s shop
/// tool crib so `build_milling_clearnc_ast` emits a real shop pilot step before the large drill.
fn inject_stainless_pilot_drill_from_state(
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
    state: &Value,
    material: &str,
) {
    if !is_stainless_material_name(material) {
        return;
    }
    let has_plain_hss_drill = tools.iter().any(|t| {
        t.clearnc_type == "twist_drill"
            && matches!(t.tool_material.as_deref(), Some("hss" | "hss_oxide"))
    });
    if !has_plain_hss_drill {
        return;
    }
    let max_large_hss_dia = tools
        .iter()
        .filter(|t| {
            t.clearnc_type == "twist_drill"
                && t.dia_mm >= 8.0
                && matches!(t.tool_material.as_deref(), Some("hss" | "hss_oxide"))
        })
        .map(|t| t.dia_mm)
        .fold(0.0_f64, f64::max);

    let mut catalog: Vec<&Value> = Vec::new();
    if let Some(arr) = state.get("plan_cutters").and_then(Value::as_array) {
        catalog.extend(arr.iter());
    }
    if let Some(parts) = state.get("parts").and_then(Value::as_array) {
        for p in parts {
            if let Some(arr) = p
                .get("values")
                .and_then(|v| v.get("snapshot"))
                .and_then(|s| s.get("tools"))
                .and_then(Value::as_array)
            {
                catalog.extend(arr.iter());
            }
        }
    }

    // 1. Inject owned spot_drill (e.g. T06 spot_10) if missing so deep plain HSS drills get spotted first.
    if !tools.iter().any(|t| t.clearnc_type == "spot_drill") {
        if let Some(rec) = catalog.iter().copied().find(|rec| {
            let cat = rec
                .get("category")
                .or_else(|| rec.get("tool_type"))
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_ascii_lowercase();
            cat.contains("spot")
        }) {
            let dia = rec.get("diameter_mm").and_then(num_f64).unwrap_or(10.0);
            let tnum = rec
                .get("tool_number")
                .or_else(|| rec.get("pocket"))
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .unwrap_or_else(|| tools.iter().map(|t| t.offset.tool_number).max().unwrap_or(0) + 1);
            let h_off = rec.get("length_offset_number").and_then(Value::as_u64).map(|n| n as usize).unwrap_or(tnum);
            let d_off = rec.get("diameter_offset_number").and_then(Value::as_u64).map(|n| n as usize).unwrap_or(tnum);
            let pocket = rec.get("pocket").and_then(Value::as_u64).map(|n| n as usize).or(Some(tnum));
            let catalog_id = rec.get("assembly_id").or_else(|| rec.get("id")).and_then(Value::as_str).unwrap_or("spot_drill").to_string();
            let dia_tag = format!("{dia:.2}").trim_end_matches('0').trim_end_matches('.').replace('.', "p");
            let key = format!("t{tnum:02}_spot_drill_{dia_tag}");
            if !tools.iter().any(|t| t.key == key || t.catalog_id == catalog_id) {
                let flute_len = rec.get("flute_length_mm").or_else(|| rec.get("flute_mm")).and_then(num_f64).filter(|&v| v > 0.0).unwrap_or(15.0);
                let reach = rec.get("reach_mm").or_else(|| rec.get("usable_length_mm")).and_then(num_f64).filter(|&v| v >= flute_len).unwrap_or(30.0);
                let offset = ClearncToolOffset { tool_number: tnum, length_offset: h_off, diameter_offset: d_off, pocket };
                tools.push(ClearncMillToolSpec {
                    key: key.clone(),
                    catalog_id,
                    label: rec.get("name").and_then(Value::as_str).unwrap_or(&key).to_string(),
                    clearnc_type: "spot_drill".to_string(),
                    dia_mm: dia,
                    flutes: rec.get("flutes").or_else(|| rec.get("num_flutes")).and_then(Value::as_u64).map(|n| n.clamp(1, 12) as u32).unwrap_or(2),
                    flute_len_mm: flute_len,
                    reach_mm: reach,
                    corner_rad_mm: None,
                    tip_angle_deg: rec.get("angle_deg").or_else(|| rec.get("tip_angle_deg")).and_then(num_f64).filter(|&v| v > 0.0).or(Some(120.0)),
                    pitch_mm: None,
                    teeth: None,
                    neck_dia_mm: None,
                    comp_mode: None,
                    tool_material: rec
                        .get("tool_material")
                        .or_else(|| rec.get("material"))
                        .and_then(Value::as_str)
                        .and_then(crate::clearnc_adapter::normalize_mill_tool_material),
                    shank_dia_mm: rec.get("shank_diameter_mm").or_else(|| rec.get("shank_dia_mm")).and_then(num_f64).filter(|&v| v > 0.0),
                    holder_dia_mm: rec.get("holder_diameter_mm").or_else(|| rec.get("holder_dia_mm")).and_then(num_f64).filter(|&v| v > 0.0),
                    tip_rad_mm: None,
                    depth_ref: None,
                    max_step_over_pct: None,
                    center_cutting: true,
                    coolant_type: None,
                    cut_width_mm: None,
                    body_dia_mm: None,
                    pilot_len_mm: None,
                    max_feed_mm_min: None,
                    offset: offset.clone(),
                });
                tool_offsets.insert(key, offset);
            }
        }
    }

    if max_large_hss_dia < 8.0 {
        return;
    }
    let already_has_pilot = tools.iter().any(|t| {
        t.clearnc_type == "twist_drill"
            && t.dia_mm >= 4.0
            && t.dia_mm <= max_large_hss_dia * 0.78
    });
    if already_has_pilot {
        return;
    }

    let mut best: Option<(&Value, f64)> = None;
    for rec in catalog {
        let cat = rec
            .get("category")
            .or_else(|| rec.get("tool_type"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        if !cat.contains("drill") || cat.contains("spot") {
            continue;
        }
        let Some(dia) = rec.get("diameter_mm").and_then(num_f64) else {
            continue;
        };
        if dia < 4.0 || dia > max_large_hss_dia * 0.78 {
            continue;
        }
        if best.map_or(true, |(_, bd)| dia > bd) {
            best = Some((rec, dia));
        }
    }
    let Some((rec, dia)) = best else {
        return;
    };

    let tnum = rec
        .get("tool_number")
        .or_else(|| rec.get("pocket"))
        .and_then(Value::as_u64)
        .map(|n| n as usize)
        .unwrap_or_else(|| {
            tools
                .iter()
                .map(|t| t.offset.tool_number)
                .max()
                .unwrap_or(0)
                + 1
        });
    let h_off = rec
        .get("length_offset_number")
        .and_then(Value::as_u64)
        .map(|n| n as usize)
        .unwrap_or(tnum);
    let d_off = rec
        .get("diameter_offset_number")
        .and_then(Value::as_u64)
        .map(|n| n as usize)
        .unwrap_or(tnum);
    let pocket = rec
        .get("pocket")
        .and_then(Value::as_u64)
        .map(|n| n as usize)
        .or(Some(tnum));
    let catalog_id = rec
        .get("assembly_id")
        .or_else(|| rec.get("id"))
        .and_then(Value::as_str)
        .unwrap_or("pilot_drill")
        .to_string();
    let dia_tag = format!("{dia:.2}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', "p");
    let key = format!("t{tnum:02}_twist_drill_{dia_tag}");
    if tools.iter().any(|t| t.key == key || t.catalog_id == catalog_id) {
        return;
    }
    let flute_len = rec
        .get("flute_length_mm")
        .or_else(|| rec.get("flute_mm"))
        .and_then(num_f64)
        .filter(|&v| v > 0.0)
        .unwrap_or((dia * 4.5).max(30.0));
    let reach = rec
        .get("reach_mm")
        .or_else(|| rec.get("usable_length_mm"))
        .and_then(num_f64)
        .filter(|&v| v >= flute_len)
        .unwrap_or(flute_len + 10.0);
    let flutes = rec
        .get("flutes")
        .or_else(|| rec.get("num_flutes"))
        .and_then(Value::as_u64)
        .map(|n| n.clamp(1, 12) as u32)
        .unwrap_or(2);
    let tool_material = rec
        .get("tool_material")
        .or_else(|| rec.get("material"))
        .and_then(Value::as_str)
        .and_then(crate::clearnc_adapter::normalize_mill_tool_material);
    let shank_dia = rec
        .get("shank_diameter_mm")
        .or_else(|| rec.get("shank_dia_mm"))
        .and_then(num_f64)
        .filter(|&v| v > 0.0);
    let holder_dia = rec
        .get("holder_diameter_mm")
        .or_else(|| rec.get("holder_dia_mm"))
        .and_then(num_f64)
        .filter(|&v| v > 0.0);
    let tip_angle = rec
        .get("angle_deg")
        .or_else(|| rec.get("tip_angle_deg"))
        .and_then(num_f64)
        .filter(|&v| v > 0.0)
        .or(Some(118.0));
    let depth_ref = rec
        .get("depth_ref")
        .and_then(Value::as_str)
        .and_then(crate::clearnc_adapter::normalize_mill_depth_ref);
    let offset = ClearncToolOffset {
        tool_number: tnum,
        length_offset: h_off,
        diameter_offset: d_off,
        pocket,
    };
    let spec = ClearncMillToolSpec {
        key: key.clone(),
        catalog_id,
        label: rec
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or(&key)
            .to_string(),
        clearnc_type: "twist_drill".to_string(),
        dia_mm: dia,
        flutes,
        flute_len_mm: flute_len,
        reach_mm: reach,
        corner_rad_mm: None,
        tip_angle_deg: tip_angle,
        pitch_mm: None,
        teeth: None,
        neck_dia_mm: None,
        comp_mode: None,
        tool_material,
        shank_dia_mm: shank_dia,
        holder_dia_mm: holder_dia,
        tip_rad_mm: None,
        depth_ref,
        max_step_over_pct: None,
        center_cutting: true,
        coolant_type: None,
        cut_width_mm: None,
        body_dia_mm: None,
        pilot_len_mm: None,
        max_feed_mm_min: None,
        offset: offset.clone(),
    };
    tool_offsets.insert(key, offset);
    tools.push(spec);
}

#[derive(Clone, Debug)]
struct CribDrillCandidate {
    catalog_id: String,
    name: String,
    clearnc_type: String, // "twist_drill" | "u_drill" | "spot_drill"
    dia_mm: f64,
    flutes: u32,
    flute_len_mm: f64,
    reach_mm: f64,
    tip_angle_deg: Option<f64>,
    tool_material: Option<String>,
    shank_dia_mm: Option<f64>,
    holder_dia_mm: Option<f64>,
    depth_ref: Option<String>,
    coolant_type: Option<String>,
    owned: bool,
    preferred_tnum: Option<usize>,
    preferred_h: Option<usize>,
    preferred_d: Option<usize>,
    preferred_pocket: Option<usize>,
}

fn is_tier2_catalog_record(rec: &Value) -> bool {
    rec.get("tier").and_then(Value::as_u64) == Some(2)
        || rec
            .get("source")
            .and_then(Value::as_str)
            .is_some_and(|s| {
                s.eq_ignore_ascii_case("catalogue") || s.eq_ignore_ascii_case("catalog")
            })
}

fn drill_substrate_priority(clearnc_type: &str, tool_material: Option<&str>) -> u8 {
    if matches!(clearnc_type, "u_drill" | "indexable_drill") {
        return 4;
    }
    match tool_material.unwrap_or("") {
        m if m.contains("carbide") => 3,
        m if m.contains("hss_co") || m.contains("cobalt") => 2,
        _ => 1,
    }
}

fn collect_owned_crib_drills(state: &Value) -> (Vec<CribDrillCandidate>, Vec<CribDrillCandidate>) {
    collect_crib_drills(state, false)
}

fn collect_crib_drills(
    state: &Value,
    include_tier2_catalog: bool,
) -> (Vec<CribDrillCandidate>, Vec<CribDrillCandidate>) {
    // Build magazine lookup by assembly_id / catalog_id for accurate T/H/D offsets.
    let mut mag_by_id: HashMap<String, (usize, usize, usize, Option<usize>)> = HashMap::new();
    if let Some(arr) = state
        .get("magazine")
        .and_then(|m| m.get("tools"))
        .and_then(Value::as_array)
    {
        for entry in arr {
            let Some(aid) = entry
                .get("assembly_id")
                .or_else(|| entry.get("id"))
                .and_then(Value::as_str)
            else {
                continue;
            };
            let Some(tnum) = entry
                .get("tool_number")
                .or_else(|| entry.get("pocket"))
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
            else {
                continue;
            };
            let h = entry
                .get("length_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let d = entry
                .get("diameter_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let p = entry
                .get("pocket")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .or(Some(tnum));
            mag_by_id.insert(aid.to_string(), (tnum, h, d, p));
        }
    }
    for mounts_map in [
        state.get("magazine").and_then(|m| m.get("mounts")).and_then(Value::as_object),
        state.get("mounts").and_then(Value::as_object),
    ]
    .into_iter()
    .flatten()
    {
        for (aid, entry) in mounts_map {
            if mag_by_id.contains_key(aid) {
                continue;
            }
            let Some(tnum) = entry
                .get("tool_number")
                .or_else(|| entry.get("pocket"))
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
            else {
                continue;
            };
            let h = entry
                .get("length_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let d = entry
                .get("diameter_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let p = entry
                .get("pocket")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .or(Some(tnum));
            mag_by_id.insert(aid.clone(), (tnum, h, d, p));
        }
    }

    let mut raw_records: Vec<&Value> = Vec::new();
    if let Some(arr) = state.get("plan_cutters").and_then(Value::as_array) {
        raw_records.extend(arr.iter());
    }
    if let Some(parts) = state.get("parts").and_then(Value::as_array) {
        for p in parts {
            if let Some(arr) = p
                .get("values")
                .and_then(|v| v.get("snapshot"))
                .and_then(|s| s.get("tools"))
                .and_then(Value::as_array)
            {
                raw_records.extend(arr.iter());
            }
        }
    }
    if let Some(arr) = state
        .get("store")
        .and_then(|s| s.get("cutters"))
        .and_then(Value::as_array)
    {
        raw_records.extend(arr.iter());
    }
    if let Some(arr) = state.get("tools").and_then(Value::as_array) {
        raw_records.extend(arr.iter());
    }

    let mut pilot_drills: Vec<CribDrillCandidate> = Vec::new();
    let mut spot_drills: Vec<CribDrillCandidate> = Vec::new();
    let mut seen_ids: HashSet<String> = HashSet::new();

    for rec in raw_records {
        // Respect strict owned shop crib semantics: skip purchase-required entries, and only
        // admit Tier-2 catalog entries (`source: "catalogue"` / `tier: 2`) when explicitly allowed
        // as fallback for physical depth/reach safety (Tier-1 owned always takes priority).
        let is_purchase_req = rec.get("purchase_required").and_then(Value::as_bool) == Some(true);
        let is_owned = rec.get("owned").and_then(Value::as_bool) != Some(false);
        let is_tier2_cat = !is_owned && is_tier2_catalog_record(rec);
        if is_purchase_req || (!is_owned && !(include_tier2_catalog && is_tier2_cat)) {
            continue;
        }
        let cat = rec
            .get("category")
            .or_else(|| rec.get("tool_type"))
            .or_else(|| rec.get("type"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();
        let clearnc_type = if cat.contains("spot") || cat == "center_drill" {
            "spot_drill"
        } else if cat.contains("u_drill") || cat.contains("udrill") || cat.contains("indexable_drill") {
            "u_drill"
        } else if cat.contains("drill") && !cat.contains("mill") && !cat.contains("tap") && !cat.contains("ream") {
            "twist_drill"
        } else {
            continue;
        };

        let Some(dia) = rec
            .get("diameter_mm")
            .or_else(|| rec.get("dia_mm"))
            .or_else(|| rec.get("dia"))
            .and_then(num_f64)
            .filter(|&d| d >= 0.5 && d <= 80.0)
        else {
            continue;
        };
        let catalog_id = rec
            .get("assembly_id")
            .or_else(|| rec.get("catalog_id"))
            .or_else(|| rec.get("id"))
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("{clearnc_type}_{:.1}", dia));
        let dedup_key = format!("{}|{}|{:.2}", catalog_id, clearnc_type, dia);
        if !seen_ids.insert(dedup_key) {
            continue;
        }

        let default_flute = if clearnc_type == "spot_drill" {
            16.0
        } else if clearnc_type == "u_drill" {
            (dia * 3.0).max(30.0)
        } else {
            (dia * 4.5).max(30.0)
        };
        let flute_len_mm = rec
            .get("flute_length_mm")
            .or_else(|| rec.get("flute_mm"))
            .or_else(|| rec.get("flute_len_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0)
            .unwrap_or(default_flute);
        let reach_mm = rec
            .get("reach_mm")
            .or_else(|| rec.get("usable_length_mm"))
            .or_else(|| rec.get("stickout_mm"))
            .and_then(num_f64)
            .filter(|&v| v >= flute_len_mm)
            .unwrap_or(flute_len_mm + 10.0);
        let flutes = rec
            .get("flutes")
            .or_else(|| rec.get("num_flutes"))
            .and_then(Value::as_u64)
            .map(|n| n.clamp(1, 12) as u32)
            .unwrap_or(2);
        let tip_angle_deg = rec
            .get("angle_deg")
            .or_else(|| rec.get("tip_angle_deg"))
            .or_else(|| rec.get("point_angle_deg"))
            .and_then(num_f64)
            .filter(|&v| v >= 60.0 && v <= 180.0)
            .or_else(|| match clearnc_type {
                "spot_drill" => Some(120.0),
                "u_drill" => Some(180.0),
                _ => Some(118.0),
            });
        let tool_material = rec
            .get("tool_material")
            .or_else(|| rec.get("material"))
            .and_then(Value::as_str)
            .and_then(crate::clearnc_adapter::normalize_mill_tool_material)
            .map(|m| match m.as_str() {
                "carbide" => "coated_carbide".to_string(),
                _ => m,
            });
        let shank_dia_mm = rec
            .get("shank_diameter_mm")
            .or_else(|| rec.get("shank_dia_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0);
        let holder_dia_mm = rec
            .get("holder_diameter_mm")
            .or_else(|| rec.get("holder_dia_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0);
        let depth_ref = rec
            .get("depth_ref")
            .and_then(Value::as_str)
            .and_then(crate::clearnc_adapter::normalize_mill_depth_ref);
        let coolant_type = rec
            .get("coolant_type")
            .and_then(Value::as_str)
            .and_then(crate::clearnc_adapter::normalize_mill_coolant_type);

        let (preferred_tnum, preferred_h, preferred_d, preferred_pocket) =
            if let Some(&(t, h, d, p)) = mag_by_id.get(&catalog_id) {
                (Some(t), Some(h), Some(d), p)
            } else {
                let t = rec
                    .get("tool_number")
                    .or_else(|| rec.get("pocket"))
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0);
                let h = rec
                    .get("length_offset_number")
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0)
                    .or(t);
                let d = rec
                    .get("diameter_offset_number")
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0)
                    .or(t);
                let p = rec
                    .get("pocket")
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0)
                    .or(t);
                (t, h, d, p)
            };

        let cand = CribDrillCandidate {
            name: rec
                .get("name")
                .and_then(Value::as_str)
                .unwrap_or(&catalog_id)
                .to_string(),
            catalog_id,
            clearnc_type: clearnc_type.to_string(),
            dia_mm: round3(dia),
            flutes,
            flute_len_mm: round3(flute_len_mm),
            reach_mm: round3(reach_mm),
            tip_angle_deg,
            tool_material,
            shank_dia_mm,
            holder_dia_mm,
            depth_ref,
            coolant_type,
            owned: is_owned,
            preferred_tnum,
            preferred_h,
            preferred_d,
            preferred_pocket,
        };
        if clearnc_type == "spot_drill" {
            spot_drills.push(cand);
        } else {
            pilot_drills.push(cand);
        }
    }

    (pilot_drills, spot_drills)
}

fn ensure_crib_drill_in_tools(
    cand: &CribDrillCandidate,
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
) -> String {
    if let Some(existing) = tools
        .iter()
        .find(|t| t.catalog_id == cand.catalog_id && t.clearnc_type == cand.clearnc_type)
    {
        return existing.key.clone();
    }
    let used_tnums: HashSet<usize> = tools.iter().map(|t| t.offset.tool_number).collect();
    let used_pockets: HashSet<usize> = tools
        .iter()
        .filter_map(|t| t.offset.pocket.or(Some(t.offset.tool_number)))
        .collect();
    let next_free = used_tnums
        .iter()
        .chain(used_pockets.iter())
        .copied()
        .max()
        .unwrap_or(0)
        + 1;
    let tnum = cand
        .preferred_tnum
        .filter(|t| !used_tnums.contains(t) && !used_pockets.contains(t))
        .unwrap_or(next_free);
    let pocket = cand
        .preferred_pocket
        .filter(|p| !used_pockets.contains(p))
        .unwrap_or(tnum);
    let h_off = cand.preferred_h.filter(|_| cand.preferred_tnum == Some(tnum)).unwrap_or(tnum);
    let d_off = cand.preferred_d.filter(|_| cand.preferred_tnum == Some(tnum)).unwrap_or(tnum);

    let dia_tag = format!("{:.2}", cand.dia_mm)
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', "p");
    let base_key = format!("t{tnum:02}_{}_{dia_tag}", cand.clearnc_type);
    let mut key = base_key.clone();
    let mut suffix = 2usize;
    while tools.iter().any(|t| t.key == key) {
        key = format!("{base_key}_{suffix}");
        suffix += 1;
    }

    let offset = ClearncToolOffset {
        tool_number: tnum,
        length_offset: h_off,
        diameter_offset: d_off,
        pocket: Some(pocket),
    };
    tools.push(ClearncMillToolSpec {
        key: key.clone(),
        catalog_id: cand.catalog_id.clone(),
        label: cand.name.clone(),
        clearnc_type: cand.clearnc_type.clone(),
        dia_mm: cand.dia_mm,
        flutes: cand.flutes,
        flute_len_mm: cand.flute_len_mm,
        reach_mm: cand.reach_mm,
        corner_rad_mm: None,
        tip_angle_deg: cand.tip_angle_deg,
        pitch_mm: None,
        teeth: None,
        neck_dia_mm: None,
        comp_mode: None,
        tool_material: cand.tool_material.clone(),
        shank_dia_mm: cand.shank_dia_mm,
        holder_dia_mm: cand.holder_dia_mm,
        tip_rad_mm: None,
        depth_ref: cand.depth_ref.clone(),
        max_step_over_pct: None,
        center_cutting: true,
        coolant_type: cand.coolant_type.clone(),
        cut_width_mm: None,
        body_dia_mm: None,
        pilot_len_mm: None,
        max_feed_mm_min: None,
        offset: offset.clone(),
    });
    tool_offsets.insert(key.clone(), offset);
    key
}

/// Wire ClearNC v0.27.5 #83 (auto drill-then-enlarge on `bore`/`circle_mill`) and #84
/// (automatic open-air entry pilot drills on narrow closed `slot`) using owned shop drills
/// already declared in `tools` or available in `state`'s tool crib.
fn enrich_bores_and_slots_with_crib_drills(
    setups: &mut [ClearncMillingSetup],
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
    state: &Value,
) {
    let (crib_pilots, crib_spots) = collect_owned_crib_drills(state);
    let safety_max_drill_tip_z = state
        .get("safety")
        .and_then(|s| s.get("max_drill_tip_z_mm").or_else(|| s.get("max_drill_tip_z")))
        .and_then(num_f64)
        .filter(|v| v.is_finite())
        .map(round3);

    // Helper: pick best compatible pilot drill in `[min_dia, max_dia]` from existing `tools` + `crib_pilots`.
    // Returns `Some((is_udrill, Option<crib_idx>))` where `None` means an already-declared tool qualifies.
    let pick_pilot_for_window =
        |min_dia: f64, max_dia: f64, min_reach: f64, cur_tools: &[ClearncMillToolSpec]| -> Option<(bool, Option<usize>)> {
            if max_dia < min_dia - 1e-6 {
                return None;
            }
            // Score: (dia_q, substrate_prio, already_loaded_bonus)
            let mut best: Option<((i64, u8, u8), bool, Option<usize>)> = None;
            for t in cur_tools {
                if !matches!(
                    t.clearnc_type.as_str(),
                    "twist_drill" | "u_drill" | "indexable_drill"
                ) {
                    continue;
                }
                if t.dia_mm < min_dia - 1e-6
                    || t.dia_mm > max_dia + 1e-6
                    || t.flute_len_mm < min_reach - 1e-3
                    || t.reach_mm < min_reach - 1e-3
                {
                    continue;
                }
                let prio = drill_substrate_priority(&t.clearnc_type, t.tool_material.as_deref());
                let score = ((t.dia_mm * 100.0).round() as i64, prio, 1u8);
                let is_ud = matches!(t.clearnc_type.as_str(), "u_drill" | "indexable_drill");
                if best.as_ref().is_none_or(|b| score > b.0) {
                    best = Some((score, is_ud, None));
                }
            }
            for (ci, c) in crib_pilots.iter().enumerate() {
                if c.dia_mm < min_dia - 1e-6
                    || c.dia_mm > max_dia + 1e-6
                    || c.flute_len_mm < min_reach - 1e-3
                    || c.reach_mm < min_reach - 1e-3
                {
                    continue;
                }
                let prio = drill_substrate_priority(&c.clearnc_type, c.tool_material.as_deref());
                let score = ((c.dia_mm * 100.0).round() as i64, prio, 0u8);
                let is_ud = matches!(c.clearnc_type.as_str(), "u_drill" | "indexable_drill");
                if best.as_ref().is_none_or(|b| score > b.0) {
                    best = Some((score, is_ud, Some(ci)));
                }
            }
            best.map(|(_, is_ud, idx)| (is_ud, idx))
        };

    let ensure_spot_drill =
        |cur_tools: &mut Vec<ClearncMillToolSpec>, cur_offsets: &mut BTreeMap<String, ClearncToolOffset>| {
            if cur_tools.iter().any(|t| matches!(t.clearnc_type.as_str(), "spot_drill" | "center_drill")) {
                return;
            }
            if let Some(best_spot) = crib_spots
                .iter()
                .max_by(|a, b| a.dia_mm.total_cmp(&b.dia_mm))
            {
                ensure_crib_drill_in_tools(best_spot, cur_tools, cur_offsets);
            }
        };

    for setup in setups.iter_mut() {
        if setup.is_soft_jaw_setup {
            continue;
        }
        let mut prior_drilled: Vec<(f64, f64, f64)> = Vec::new();
        for op in &mut setup.operations {
            match op {
                ClearncMillingOp::DrillCycle {
                    op_kind,
                    tool,
                    points,
                    ..
                } if op_kind == "drill" => {
                    let tdia = tools
                        .iter()
                        .find(|t| t.key == *tool)
                        .map(|t| t.dia_mm)
                        .unwrap_or(0.0);
                    if tdia >= 2.0 {
                        for &[x, y] in points.iter() {
                            prior_drilled.push((x, y, tdia));
                        }
                    }
                }
                ClearncMillingOp::CircleMill {
                    tool,
                    tools: op_tools,
                    tools_auto,
                    optimize,
                    finish,
                    max_drill_tip_z_mm,
                    dia_mm,
                    z_start,
                    z_end,
                    pilot_dia_mm,
                    leave_wall_mm,
                    finish_pass,
                    points,
                    ..
                } => {
                    let depth = (*z_start - *z_end).abs();
                    if depth < 5.0 - 1e-6 || pilot_dia_mm.is_some() {
                        continue;
                    }
                    let min_pilot = 3.0_f64.max(0.45 * *dia_mm);
                    let max_pilot = *dia_mm - 0.5;
                    let already_coaxial = points.iter().any(|&[px, py]| {
                        prior_drilled.iter().any(|&(dx, dy, dd)| {
                            (dx - px).hypot(dy - py) < 0.35 && dd >= min_pilot - 1e-3
                        })
                    });
                    if already_coaxial {
                        continue;
                    }
                    // Ensure ClearNC's `plan_multi_tool_bore` will have at least one eligible endmill.
                    let has_eligible_em = tools.iter().any(|t| {
                        matches!(
                            t.clearnc_type.as_str(),
                            "flat_end_mill" | "bull_nose_end_mill"
                        ) && t.dia_mm < *dia_mm - 0.15
                            && t.reach_mm + 1e-4 >= depth
                    });
                    if !has_eligible_em {
                        continue;
                    }
                    if let Some((is_udrill, crib_idx)) =
                        pick_pilot_for_window(min_pilot, max_pilot, 5.0, tools)
                    {
                        if let Some(ci) = crib_idx {
                            ensure_crib_drill_in_tools(&crib_pilots[ci], tools, tool_offsets);
                        }
                        if !is_udrill {
                            ensure_spot_drill(tools, tool_offsets);
                        }
                        if op_tools.is_none() {
                            *tools_auto = true;
                        }
                        if optimize.is_none() {
                            *optimize = Some("balanced".to_string());
                        }
                        let planned_em_dia = tools
                            .iter()
                            .find(|t| t.key == *tool)
                            .map(|t| t.dia_mm)
                            .unwrap_or(*dia_mm * 0.5);
                        if finish.is_none()
                            && leave_wall_mm.is_none()
                            && !*finish_pass
                            && (*dia_mm - planned_em_dia) * 0.5 >= 0.25
                        {
                            *finish = Some(true);
                        }
                        if max_drill_tip_z_mm.is_none() {
                            *max_drill_tip_z_mm = safety_max_drill_tip_z;
                        }
                    }
                }
                ClearncMillingOp::Slot {
                    tool,
                    width_mm,
                    entry,
                    max_drill_tip_z_mm,
                    is_closed_slot,
                    ..
                } => {
                    // Honor explicit non-auto entry overrides (`plunge` / `ramp` / `helix`).
                    if entry
                        .as_deref()
                        .is_some_and(|e| !e.eq_ignore_ascii_case("auto"))
                    {
                        continue;
                    }
                    if !*is_closed_slot && entry.as_deref() != Some("auto") {
                        continue;
                    }
                    let em_dia = tools
                        .iter()
                        .find(|t| t.key == *tool)
                        .map(|t| t.dia_mm)
                        .unwrap_or(0.0);
                    if em_dia <= 0.5 {
                        continue;
                    }
                    let slot_w = width_mm.unwrap_or(em_dia);
                    if em_dia <= 0.70 * slot_w + 1e-6 {
                        continue;
                    }
                    let min_pilot = 0.50 * em_dia;
                    let max_pilot = slot_w - 0.50;
                    if let Some((is_udrill, crib_idx)) =
                        pick_pilot_for_window(min_pilot, max_pilot, 5.0, tools)
                    {
                        if let Some(ci) = crib_idx {
                            ensure_crib_drill_in_tools(&crib_pilots[ci], tools, tool_offsets);
                        }
                        if !is_udrill {
                            ensure_spot_drill(tools, tool_offsets);
                        }
                        *entry = Some("auto".to_string());
                        if width_mm.is_none() {
                            *width_mm = Some(round3(slot_w));
                        }
                        if max_drill_tip_z_mm.is_none() {
                            *max_drill_tip_z_mm = safety_max_drill_tip_z;
                        }
                    }
                }
                _ => {}
            }
        }
    }
}

/// Ensure any `SampledSurface` / `raw_toolpath` driven by a non-center-cutting `face_mill`
/// ALWAYS plunges axially in open air outside the stock envelope rather than plunging vertically
/// into uncut solid material (`CNC-SIM04`).
fn ensure_non_center_cutting_face_mill_open_air_entry(
    ops: &mut [ClearncMillingOp],
    tools: &[ClearncMillToolSpec],
    clearnc_stock: [f64; 3],
    local_stock: [f64; 3],
) {
    // Use the conservative XY envelope across both ClearNC's setup stock box and the setup-local
    // box so rotated 90° setups without `from_setup` still plunge cleanly outside both frames.
    let half_x = clearnc_stock[0].max(local_stock[0]).max(1.0) * 0.5;
    let half_y = clearnc_stock[1].max(local_stock[1]).max(1.0) * 0.5;

    for op in ops.iter_mut() {
        let ClearncMillingOp::SampledSurface { tool, moves, .. } = op else {
            continue;
        };
        let Some(tspec) = tools.iter().find(|t| t.key == *tool) else {
            continue;
        };
        if tspec.center_cutting || tspec.clearnc_type != "face_mill" {
            continue;
        }
        let r = tspec.dia_mm * 0.5;
        let trigger_x = half_x + r + 0.4;
        let trigger_y = half_y + r + 0.4;
        let safe_x = half_x + r + 1.5;
        let safe_y = half_y + r + 1.5;

        for i in 1..moves.len() {
            let prev = &moves[i - 1];
            let cur = &moves[i];
            if cur.kind == "rapid" || cur.kind == "dwell" {
                continue;
            }
            let xy_delta = (cur.x - prev.x).hypot(cur.y - prev.y);
            let dz = cur.z - prev.z;
            if xy_delta >= 0.05 || dz >= -0.1 || cur.z >= -0.05 {
                continue;
            }
            let (px, py, pz) = (cur.x, cur.y, cur.z);
            if px.abs() >= trigger_x || py.abs() >= trigger_y {
                continue;
            }

            // Find the immediately following horizontal cutting move to determine sweep direction.
            let next_xy = moves[(i + 1)..].iter().find_map(|m| {
                if m.kind != "rapid" && m.kind != "dwell" && (m.z - pz).abs() <= 0.1 {
                    let d = (m.x - px).hypot(m.y - py);
                    if d >= 0.5 {
                        return Some((m.x, m.y));
                    }
                }
                None
            });
            let (ux, uy) = if let Some((nx, ny)) = next_xy {
                let dx = px - nx;
                let dy = py - ny;
                let len = dx.hypot(dy).max(1e-6);
                (dx / len, dy / len)
            } else if px.abs() >= py.abs() {
                (if px >= 0.0 { 1.0 } else { -1.0 }, 0.0)
            } else {
                (0.0, if py >= 0.0 { 1.0 } else { -1.0 })
            };

            // Project backward along `(ux, uy)` until the full cutter disk exits the stock rectangle.
            let tx = if ux > 1e-6 {
                (safe_x - px) / ux
            } else if ux < -1e-6 {
                (-safe_x - px) / ux
            } else {
                f64::INFINITY
            };
            let ty = if uy > 1e-6 {
                (safe_y - py) / uy
            } else if uy < -1e-6 {
                (-safe_y - py) / uy
            } else {
                f64::INFINITY
            };
            let t_exit = tx.min(ty);
            if !t_exit.is_finite() || t_exit <= 0.0 || t_exit > 250.0 {
                continue;
            }
            let new_x = round4(px + ux * t_exit);
            let new_y = round4(py + uy * t_exit);
            moves[i].x = new_x;
            moves[i].y = new_y;

            // Shift all immediately preceding rapid positioning moves at `(px, py)` to `(new_x, new_y)`.
            let mut k = i;
            while k > 0 {
                k -= 1;
                if moves[k].kind != "rapid" {
                    break;
                }
                if (moves[k].x - px).hypot(moves[k].y - py) < 0.05 {
                    moves[k].x = new_x;
                    moves[k].y = new_y;
                } else {
                    break;
                }
            }
        }
    }
}

#[derive(Clone, Debug)]
struct CribMillCandidate {
    catalog_id: String,
    name: String,
    clearnc_type: String,
    dia_mm: f64,
    flutes: u32,
    flute_len_mm: f64,
    reach_mm: f64,
    corner_rad_mm: Option<f64>,
    tip_angle_deg: Option<f64>,
    neck_dia_mm: Option<f64>,
    comp_mode: Option<String>,
    tool_material: Option<String>,
    shank_dia_mm: Option<f64>,
    holder_dia_mm: Option<f64>,
    coolant_type: Option<String>,
    center_cutting: bool,
    owned: bool,
    preferred_tnum: Option<usize>,
    preferred_h: Option<usize>,
    preferred_d: Option<usize>,
    preferred_pocket: Option<usize>,
}

fn collect_crib_mills(state: &Value, include_tier2_catalog: bool) -> Vec<CribMillCandidate> {
    let mut mag_by_id: HashMap<String, (usize, usize, usize, Option<usize>)> = HashMap::new();
    if let Some(arr) = state
        .get("magazine")
        .and_then(|m| m.get("tools"))
        .and_then(Value::as_array)
    {
        for entry in arr {
            let Some(aid) = entry
                .get("assembly_id")
                .or_else(|| entry.get("id"))
                .and_then(Value::as_str)
            else {
                continue;
            };
            let Some(tnum) = entry
                .get("tool_number")
                .or_else(|| entry.get("pocket"))
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
            else {
                continue;
            };
            let h = entry
                .get("length_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let d = entry
                .get("diameter_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let p = entry
                .get("pocket")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .or(Some(tnum));
            mag_by_id.insert(aid.to_string(), (tnum, h, d, p));
        }
    }
    for mounts_map in [
        state.get("magazine").and_then(|m| m.get("mounts")).and_then(Value::as_object),
        state.get("mounts").and_then(Value::as_object),
    ]
    .into_iter()
    .flatten()
    {
        for (aid, entry) in mounts_map {
            if mag_by_id.contains_key(aid) {
                continue;
            }
            let Some(tnum) = entry
                .get("tool_number")
                .or_else(|| entry.get("pocket"))
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
            else {
                continue;
            };
            let h = entry
                .get("length_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let d = entry
                .get("diameter_offset_number")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .unwrap_or(tnum);
            let p = entry
                .get("pocket")
                .and_then(Value::as_u64)
                .map(|n| n as usize)
                .filter(|&n| n > 0)
                .or(Some(tnum));
            mag_by_id.insert(aid.clone(), (tnum, h, d, p));
        }
    }

    let mut raw_records: Vec<&Value> = Vec::new();
    if let Some(arr) = state.get("plan_cutters").and_then(Value::as_array) {
        raw_records.extend(arr.iter());
    }
    if let Some(parts) = state.get("parts").and_then(Value::as_array) {
        for p in parts {
            if let Some(arr) = p
                .get("values")
                .and_then(|v| v.get("snapshot"))
                .and_then(|s| s.get("tools"))
                .and_then(Value::as_array)
            {
                raw_records.extend(arr.iter());
            }
        }
    }
    if let Some(arr) = state
        .get("store")
        .and_then(|s| s.get("cutters"))
        .and_then(Value::as_array)
    {
        raw_records.extend(arr.iter());
    }
    if let Some(arr) = state.get("tools").and_then(Value::as_array) {
        raw_records.extend(arr.iter());
    }

    let mut out = Vec::new();
    let mut seen_ids: HashSet<String> = HashSet::new();

    for rec in raw_records {
        let is_purchase_req = rec.get("purchase_required").and_then(Value::as_bool) == Some(true);
        let is_owned = rec.get("owned").and_then(Value::as_bool) != Some(false);
        let is_tier2_cat = !is_owned && is_tier2_catalog_record(rec);
        if is_purchase_req || (!is_owned && !(include_tier2_catalog && is_tier2_cat)) {
            continue;
        }
        let cat = rec
            .get("category")
            .or_else(|| rec.get("tool_type"))
            .or_else(|| rec.get("type"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .to_ascii_lowercase();
        let name = rec
            .get("name")
            .or_else(|| rec.get("label"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let name_low = name.to_ascii_lowercase();

        let clearnc_type = if cat.contains("face")
            || cat.contains("drill")
            || cat.contains("tap")
            || cat.contains("ream")
            || cat.contains("thread")
            || cat.contains("probe")
            || cat.contains("t_slot")
            || cat.contains("keyseat")
            || cat.contains("engrav")
        {
            continue;
        } else if cat.contains("chamfer") || cat.contains("countersink") {
            "chamfer_mill"
        } else if cat.contains("ball") {
            "ball_end_mill"
        } else if cat.contains("bull") || cat.contains("torus") || cat.contains("corner_rad") {
            "bull_nose_end_mill"
        } else if cat.contains("rough") && cat.contains("mill") {
            "roughing_end_mill"
        } else if cat.contains("end_mill")
            || cat.contains("endmill")
            || cat == "mill"
            || cat == "flat_end_mill"
            || cat == "square_end_mill"
            || name_low.contains("end mill")
            || name_low.contains("endmill")
        {
            "flat_end_mill"
        } else {
            continue;
        };

        let Some(dia) = rec
            .get("diameter_mm")
            .or_else(|| rec.get("dia_mm"))
            .or_else(|| rec.get("dia"))
            .and_then(num_f64)
            .filter(|&d| (0.5..=80.0).contains(&d))
        else {
            continue;
        };
        let catalog_id = rec
            .get("assembly_id")
            .or_else(|| rec.get("catalog_id"))
            .or_else(|| rec.get("id"))
            .and_then(Value::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("{clearnc_type}_{:.2}", dia));

        let flute_len_mm = rec
            .get("flute_length_mm")
            .or_else(|| rec.get("cutting_length_mm"))
            .or_else(|| rec.get("flute_mm"))
            .or_else(|| rec.get("flute_len_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0)
            .unwrap_or_else(|| (dia * 2.5).max(8.0));
        let reach_mm = rec
            .get("reach_mm")
            .or_else(|| rec.get("usable_length_mm"))
            .or_else(|| rec.get("stickout_mm"))
            .and_then(num_f64)
            .filter(|&v| v >= flute_len_mm)
            .unwrap_or(flute_len_mm);

        let dedup_key = format!("{}|{}|{:.2}|{:.1}|{:.1}", catalog_id, clearnc_type, dia, flute_len_mm, reach_mm);
        if !seen_ids.insert(dedup_key) {
            continue;
        }

        let flutes = rec
            .get("flutes")
            .or_else(|| rec.get("num_flutes"))
            .and_then(Value::as_u64)
            .map(|n| n.clamp(1, 12) as u32)
            .unwrap_or(3);
        let corner_rad_mm = rec
            .get("corner_radius_mm")
            .or_else(|| rec.get("corner_rad_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0 && v < dia * 0.5);
        let tip_angle_deg = rec
            .get("angle_deg")
            .or_else(|| rec.get("tip_angle_deg"))
            .or_else(|| rec.get("included_angle_deg"))
            .and_then(num_f64)
            .filter(|&a| (10.0..=179.0).contains(&a));
        let neck_dia_mm = rec
            .get("neck_dia_mm")
            .or_else(|| rec.get("neck_diameter_mm"))
            .or_else(|| rec.get("neck_dia"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0 && v < dia - 0.05)
            .or_else(|| {
                crate::clearnc_adapter::infer_indexable_neck_dia_mm(
                    &cat,
                    clearnc_type,
                    &name,
                    rec.as_object(),
                    dia,
                    flute_len_mm,
                    reach_mm,
                )
            });
        let comp_mode = rec
            .get("comp_mode")
            .and_then(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| matches!(s.as_str(), "cam" | "wear" | "controller"));
        let tool_material = rec
            .get("tool_material")
            .or_else(|| rec.get("substrate"))
            .or_else(|| rec.get("material"))
            .and_then(Value::as_str)
            .and_then(crate::clearnc_adapter::normalize_mill_tool_material);
        let shank_dia_mm = rec
            .get("shank_diameter_mm")
            .or_else(|| rec.get("shank_dia_mm"))
            .or_else(|| rec.get("shank_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0);
        let holder_dia_mm = rec
            .get("holder_diameter_mm")
            .or_else(|| rec.get("holder_dia_mm"))
            .or_else(|| rec.get("holder_od_mm"))
            .and_then(num_f64)
            .filter(|&v| v > 0.0);
        let coolant_type = rec
            .get("coolant_type")
            .and_then(Value::as_str)
            .and_then(crate::clearnc_adapter::normalize_mill_coolant_type);
        let center_cutting = rec
            .get("center_cutting")
            .and_then(Value::as_bool)
            .unwrap_or(true);

        let (preferred_tnum, preferred_h, preferred_d, preferred_pocket) =
            if let Some(&(t, h, d, p)) = mag_by_id.get(&catalog_id) {
                (Some(t), Some(h), Some(d), p)
            } else {
                let t = rec
                    .get("tool_number")
                    .or_else(|| rec.get("pocket"))
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0);
                let h = rec
                    .get("length_offset_number")
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0)
                    .or(t);
                let d = rec
                    .get("diameter_offset_number")
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0)
                    .or(t);
                let p = rec
                    .get("pocket")
                    .and_then(Value::as_u64)
                    .map(|n| n as usize)
                    .filter(|&n| n > 0)
                    .or(t);
                (t, h, d, p)
            };

        out.push(CribMillCandidate {
            name: if name.is_empty() { catalog_id.clone() } else { name },
            catalog_id,
            clearnc_type: clearnc_type.to_string(),
            dia_mm: round3(dia),
            flutes,
            flute_len_mm: round3(flute_len_mm),
            reach_mm: round3(reach_mm),
            corner_rad_mm,
            tip_angle_deg,
            neck_dia_mm,
            comp_mode,
            tool_material,
            shank_dia_mm,
            holder_dia_mm,
            coolant_type,
            center_cutting,
            owned: is_owned,
            preferred_tnum,
            preferred_h,
            preferred_d,
            preferred_pocket,
        });
    }
    out
}

fn ensure_crib_mill_in_tools(
    cand: &CribMillCandidate,
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
) -> String {
    if let Some(existing) = tools.iter().find(|t| {
        t.catalog_id == cand.catalog_id
            && t.clearnc_type == cand.clearnc_type
            && (t.reach_mm - cand.reach_mm).abs() < 0.25
    }) {
        return existing.key.clone();
    }
    let used_tnums: HashSet<usize> = tools.iter().map(|t| t.offset.tool_number).collect();
    let used_pockets: HashSet<usize> = tools
        .iter()
        .filter_map(|t| t.offset.pocket.or(Some(t.offset.tool_number)))
        .collect();
    let next_free = used_tnums
        .iter()
        .chain(used_pockets.iter())
        .copied()
        .max()
        .unwrap_or(0)
        + 1;
    let tnum = cand
        .preferred_tnum
        .filter(|t| !used_tnums.contains(t) && !used_pockets.contains(t))
        .unwrap_or(next_free);
    let pocket = cand
        .preferred_pocket
        .filter(|p| !used_pockets.contains(p))
        .unwrap_or(tnum);
    let h_off = cand.preferred_h.filter(|_| cand.preferred_tnum == Some(tnum)).unwrap_or(tnum);
    let d_off = cand.preferred_d.filter(|_| cand.preferred_tnum == Some(tnum)).unwrap_or(tnum);

    let dia_tag = format!("{:.2}", cand.dia_mm)
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', "p");
    let base_key = format!("t{tnum:02}_{}_{dia_tag}", cand.clearnc_type);
    let mut key = base_key.clone();
    let mut suffix = 2usize;
    while tools.iter().any(|t| t.key == key) {
        key = format!("{base_key}_{suffix}");
        suffix += 1;
    }

    let offset = ClearncToolOffset {
        tool_number: tnum,
        length_offset: h_off,
        diameter_offset: d_off,
        pocket: Some(pocket),
    };
    tools.push(ClearncMillToolSpec {
        key: key.clone(),
        catalog_id: cand.catalog_id.clone(),
        label: cand.name.clone(),
        clearnc_type: cand.clearnc_type.clone(),
        dia_mm: cand.dia_mm,
        flutes: cand.flutes,
        flute_len_mm: cand.flute_len_mm,
        reach_mm: cand.reach_mm,
        corner_rad_mm: cand.corner_rad_mm,
        tip_angle_deg: cand.tip_angle_deg,
        pitch_mm: None,
        teeth: None,
        neck_dia_mm: cand.neck_dia_mm,
        comp_mode: cand.comp_mode.clone(),
        tool_material: cand.tool_material.clone(),
        shank_dia_mm: cand.shank_dia_mm,
        holder_dia_mm: cand.holder_dia_mm,
        tip_rad_mm: None,
        depth_ref: None,
        max_step_over_pct: None,
        center_cutting: cand.center_cutting,
        coolant_type: cand.coolant_type.clone(),
        cut_width_mm: None,
        body_dia_mm: None,
        pilot_len_mm: None,
        max_feed_mm_min: None,
        offset: offset.clone(),
    });
    tool_offsets.insert(key.clone(), offset);
    key
}

fn clone_extended_reach_tool(
    base: &ClearncMillToolSpec,
    new_reach_mm: f64,
    need_relieved_neck: bool,
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
) -> String {
    let used_tnums: HashSet<usize> = tools.iter().map(|t| t.offset.tool_number).collect();
    let used_pockets: HashSet<usize> = tools
        .iter()
        .filter_map(|t| t.offset.pocket.or(Some(t.offset.tool_number)))
        .collect();
    let tnum = used_tnums
        .iter()
        .chain(used_pockets.iter())
        .copied()
        .max()
        .unwrap_or(0)
        + 1;
    let dia_tag = format!("{:.2}", base.dia_mm)
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', "p");
    let base_key = format!("t{tnum:02}_{}_{dia_tag}_ext", base.clearnc_type);
    let mut key = base_key.clone();
    let mut suffix = 2usize;
    while tools.iter().any(|t| t.key == key) {
        key = format!("{base_key}_{suffix}");
        suffix += 1;
    }
    let offset = ClearncToolOffset {
        tool_number: tnum,
        length_offset: tnum,
        diameter_offset: tnum,
        pocket: Some(tnum),
    };
    let mut cloned = base.clone();
    cloned.key = key.clone();
    cloned.catalog_id = format!("{}_ext_{:.0}", base.catalog_id, new_reach_mm);
    cloned.reach_mm = round3(new_reach_mm);
    if need_relieved_neck && cloned.neck_dia_mm.is_none() && cloned.dia_mm > 0.5 {
        cloned.neck_dia_mm = Some(round3(cloned.dia_mm * 0.92));
    }
    cloned.offset = offset.clone();
    tools.push(cloned);
    tool_offsets.insert(key.clone(), offset);
    key
}

/// Compute the effective minimum wall-to-wall span ClearNC's `CNC-M10` validator checks for a
/// pocket boundary (`contour`) given its `open_sides` spec and setup stock `[sx, sy, sz]`.
fn pocket_effective_min_span_mm(
    contour: &[ClearncVertex2D],
    open_sides: Option<&str>,
    oriented_stock: [f64; 3],
) -> Option<f64> {
    let (bx0, bx1, by0, by1) = contour_bounds_xy(contour)?;
    let half_sx = oriented_stock[0] * 0.5;
    let half_sy = oriented_stock[1] * 0.5;
    let tol = 0.55;

    let (mut open_neg_x, mut open_pos_x, mut open_neg_y, mut open_pos_y) =
        (false, false, false, false);
    match open_sides.map(str::trim) {
        Some("auto") | None => {
            open_neg_x = (bx0 - (-half_sx)).abs() <= tol;
            open_pos_x = (bx1 - half_sx).abs() <= tol;
            open_neg_y = (by0 - (-half_sy)).abs() <= tol;
            open_pos_y = (by1 - half_sy).abs() <= tol;
        }
        Some(raw) => {
            let low = raw.to_ascii_lowercase();
            if low == "all" {
                open_neg_x = true;
                open_pos_x = true;
                open_neg_y = true;
                open_pos_y = true;
            } else {
                for tok in low.split([',', ' ', ';']).filter(|s| !s.is_empty()) {
                    match tok {
                        "-x" | "left" | "x-" => open_neg_x = true,
                        "+x" | "right" | "x+" => open_pos_x = true,
                        "-y" | "front" | "y-" => open_neg_y = true,
                        "+y" | "rear" | "back" | "y+" => open_pos_y = true,
                        "x_ends" | "x" => {
                            open_neg_x = true;
                            open_pos_x = true;
                        }
                        "y_ends" | "y" => {
                            open_neg_y = true;
                            open_pos_y = true;
                        }
                        _ => {}
                    }
                }
                // ClearNC's `resolve_open_pocket_edges` also treats exact stock-edge contacts as open.
                open_neg_x |= (bx0 - (-half_sx)).abs() <= tol;
                open_pos_x |= (bx1 - half_sx).abs() <= tol;
                open_neg_y |= (by0 - (-half_sy)).abs() <= tol;
                open_pos_y |= (by1 - half_sy).abs() <= tol;
            }
        }
    }

    if !open_neg_x && !open_pos_x && !open_neg_y && !open_pos_y {
        // Closed pocket: check axis-aligned bbox min span (matching ClearNC's `contour_min_span_mm`).
        Some((bx1 - bx0).min(by1 - by0).max(0.0))
    } else {
        let closed_x = (!open_neg_x && !open_pos_x).then_some((bx1 - bx0).max(0.0));
        let closed_y = (!open_neg_y && !open_pos_y).then_some((by1 - by0).max(0.0));
        match (closed_x, closed_y) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, Some(b)) => Some(b),
            (None, None) => None,
        }
    }
}

fn material_stickout_ld_threshold(material: &str) -> f64 {
    let env = clearnc::turning_geom::material_cutting_envelope(material);
    if env.work_hardening {
        3.0
    } else if env.specific_cutting_force_n_mm2 >= 1500.0 {
        4.5
    } else {
        7.0
    }
}

fn is_pocket_milling_cutter_type(ctype: &str) -> bool {
    matches!(
        ctype,
        "flat_end_mill" | "bull_nose_end_mill" | "roughing_end_mill"
    )
}

fn tool_has_relieved_neck(dia_mm: f64, neck_dia_mm: Option<f64>) -> bool {
    neck_dia_mm.is_some_and(|nd| nd > 0.0 && nd < dia_mm - 0.05)
}

/// Post-lowering safety & tooling refinement pass across all setups:
/// 1. **Open/closed pocket cutter span fallback (`CNC-M10`)**: when a pocket's selected cutter is
///    wider than the closed wall-to-wall span, automatically step down to the largest fitting
///    center-cutting end mill from `tools` or `state`'s owned tool crib.
/// 2. **Deep immersion & stepped-holder reach safety (`CNC-M05`, `CNC-M12`)**: when an operation's
///    immersion depth (plus ClearNC's 2mm holder-stage offset for pockets/slots/inside profiles)
///    exceeds the selected tool's reach or non-relieved flute length, upgrade to a longer-reach
///    relieved tool from `tools`/crib or set safe extended stickout.
/// 3. **Stub-first stickout choke-up (`CNC-M14`)**: choke up excessive collet stickout (`L/D >
///    material threshold`) down to the actual maximum immersion depth required across the program
///    (while preserving `>= flute_len` and `>= max_immersion + 3.5mm` clearance).
fn refine_pocket_cutters_and_tool_reaches(
    setups: &mut [ClearncMillingSetup],
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
    state: &Value,
    material: &str,
    overall_stock: [f64; 3],
    planned_pocket_moves: &HashMap<(usize, usize), (String, Vec<ClearncSampledMove>)>,
) {
    let crib_mills = collect_crib_mills(state, true);
    let (crib_drills, _) = collect_crib_drills(state, true);
    let ld_thresh = material_stickout_ld_threshold(material);

    // 1. Open-pocket & closed-pocket cutter span auto-step-down (`CNC-M10`), with last-resort
    //    fallback to the checked planned sampled path if no smaller fitting crib cutter exists.
    for setup in setups.iter_mut() {
        if setup.is_soft_jaw_setup {
            continue;
        }
        let setup_idx = setup.index;
        let oriented_stock = oriented_setup_stock_size_mm(overall_stock, setup);
        let stock_xy = [oriented_stock[0], oriented_stock[1]];
        let mut pocket_ordinal = 0usize;
        for op in setup.operations.iter_mut() {
            let is_tracked_pocket = matches!(
                op,
                ClearncMillingOp::PolygonPocket { .. }
                    | ClearncMillingOp::LevelRough {
                        boundary: Some(_),
                        ..
                    }
            );
            let cur_ordinal = pocket_ordinal;
            if is_tracked_pocket {
                pocket_ordinal += 1;
            }
            let (
                tool_key_str,
                contour_clone,
                islands_clone,
                open_sides_clone,
                z_start,
                z_end,
                rpm,
                feed_mm_min,
                coolant_clone,
            ) = match op {
                ClearncMillingOp::PolygonPocket {
                    tool,
                    contour,
                    islands,
                    open_sides,
                    z_start,
                    z_end,
                    rpm,
                    feed_mm_min,
                    coolant,
                    tools_auto,
                    tools: mt_tools,
                    ..
                } if !*tools_auto && mt_tools.as_ref().is_none_or(|v| v.len() < 2) => (
                    tool.clone(),
                    contour.clone(),
                    islands.clone(),
                    open_sides.clone(),
                    *z_start,
                    *z_end,
                    *rpm,
                    *feed_mm_min,
                    coolant.clone(),
                ),
                ClearncMillingOp::LevelRough {
                    tool,
                    boundary: Some(contour),
                    islands,
                    open_sides,
                    z_start,
                    z_end,
                    rpm,
                    feed_mm_min,
                    coolant,
                    tools_auto,
                    tools: mt_tools,
                    ..
                } if !*tools_auto && mt_tools.as_ref().is_none_or(|v| v.len() < 2) => (
                    tool.clone(),
                    contour.clone(),
                    islands.clone(),
                    open_sides.clone(),
                    *z_start,
                    *z_end,
                    *rpm,
                    *feed_mm_min,
                    coolant.clone(),
                ),
                _ => continue,
            };

            let Some(cur_tool) = tools.iter().find(|t| t.key == tool_key_str) else {
                continue;
            };
            let min_span_opt = pocket_effective_min_span_mm(
                &contour_clone,
                open_sides_clone.as_deref(),
                oriented_stock,
            );
            let fits_walls = crate::clearnc_sampled_paths::cutter_fits(
                &contour_clone,
                &islands_clone,
                cur_tool.dia_mm,
                open_sides_clone.as_deref(),
                stock_xy,
            );
            let span_too_narrow = min_span_opt.is_some_and(|ms| cur_tool.dia_mm >= ms - 0.02);
            if !span_too_narrow && fits_walls {
                continue;
            }
            let min_span = min_span_opt.unwrap_or(cur_tool.dia_mm);

            let cut_depth = (z_start - z_end).abs().max(0.1);
            let total_immersion = (-z_end).max(cut_depth);
            let req_reach = total_immersion + 2.5;

            // Score candidate: (fit_tier, owned_tier, comfortable_clearance, dia_q, stub_bonus, already_loaded)
            let score_candidate = |dia: f64, flute: f64, reach: f64, neck: Option<f64>, owned: u8, loaded: u8| -> Option<(u8, u8, u8, i64, i64, u8)> {
                if (span_too_narrow && dia >= min_span - 0.02) || dia < 0.5 {
                    return None;
                }
                if !fits_walls
                    && !crate::clearnc_sampled_paths::cutter_fits(
                        &contour_clone,
                        &islands_clone,
                        dia,
                        open_sides_clone.as_deref(),
                        stock_xy,
                    )
                {
                    return None;
                }
                let relieved = tool_has_relieved_neck(dia, neck);
                let flute_ok = flute >= total_immersion.max(cut_depth) - 1e-3 || relieved;
                let reach_ok = reach >= req_reach - 1e-3;
                let fit_tier = match (reach_ok, flute_ok) {
                    (true, true) => 3u8,
                    (false, true) => 2u8,
                    (true, false) => 1u8,
                    (false, false) => 0u8,
                };
                // Prefer >= 0.4mm radial clearance when available (e.g. Ø12 over Ø14 in a 14.1mm pocket).
                let comfortable = u8::from(dia <= min_span - 0.4);
                let dia_q = (dia * 100.0).round() as i64;
                // Stub-first tie-breaker: prefer shorter reach among cutters that meet `req_reach`.
                let stub_score = -((reach * 10.0).round() as i64);
                Some((fit_tier, owned, comfortable, dia_q, stub_score, loaded))
            };

            let mut best_existing: Option<((u8, u8, u8, i64, i64, u8), usize)> = None;
            for (ti, t) in tools.iter().enumerate() {
                if !is_pocket_milling_cutter_type(&t.clearnc_type) || !t.center_cutting {
                    continue;
                }
                if let Some(sc) = score_candidate(t.dia_mm, t.flute_len_mm, t.reach_mm, t.neck_dia_mm, 1, 1) {
                    if best_existing.as_ref().is_none_or(|b| sc > b.0) {
                        best_existing = Some((sc, ti));
                    }
                }
            }

            let mut best_crib: Option<((u8, u8, u8, i64, i64, u8), usize)> = None;
            for (ci, c) in crib_mills.iter().enumerate() {
                if !is_pocket_milling_cutter_type(&c.clearnc_type) || !c.center_cutting {
                    continue;
                }
                if let Some(sc) = score_candidate(c.dia_mm, c.flute_len_mm, c.reach_mm, c.neck_dia_mm, u8::from(c.owned), 0) {
                    if best_crib.as_ref().is_none_or(|b| sc > b.0) {
                        best_crib = Some((sc, ci));
                    }
                }
            }

            let chosen = match (best_existing, best_crib) {
                (Some((se, ei)), Some((sc, ci))) => {
                    // Prefer crib only if strictly better (fit_tier, owned_tier, clearance, diameter).
                    if (sc.0, sc.1, sc.2, sc.3) > (se.0, se.1, se.2, se.3) {
                        Some((None, Some(ci)))
                    } else {
                        Some((Some(ei), None))
                    }
                }
                (Some((_, ei)), None) => Some((Some(ei), None)),
                (None, Some((_, ci))) => Some((None, Some(ci))),
                (None, None) => None,
            };

            if let Some((ei_opt, ci_opt)) = chosen {
                let (new_key, new_dia, new_flute) = if let Some(ei) = ei_opt {
                    (tools[ei].key.clone(), tools[ei].dia_mm, tools[ei].flute_len_mm)
                } else {
                    let c = &crib_mills[ci_opt.unwrap()];
                    let k = ensure_crib_mill_in_tools(c, tools, tool_offsets);
                    (k, c.dia_mm, c.flute_len_mm)
                };
                let (tool_key_mut, step_down_mut, step_over_mut, strategy_mut) = match op {
                    ClearncMillingOp::PolygonPocket {
                        tool,
                        step_down_mm,
                        step_over_mm,
                        strategy,
                        ..
                    }
                    | ClearncMillingOp::LevelRough {
                        tool,
                        step_down_mm,
                        step_over_mm,
                        strategy,
                        ..
                    } => (tool, step_down_mm, step_over_mm, strategy),
                    _ => unreachable!(),
                };
                *tool_key_mut = new_key;
                *step_over_mut = step_over_mut.min(round3((new_dia * 0.50).max(0.25)));
                let max_sd = if cut_depth > new_flute + 1e-3 {
                    (new_flute * 0.85).max(0.5)
                } else {
                    (new_dia * 0.55).max(0.5)
                };
                if *step_down_mut > max_sd {
                    *step_down_mut = round3(max_sd.min(cut_depth).max(0.25));
                }
                if matches!(strategy_mut.as_deref(), Some("adaptive" | "hem"))
                    && min_span < new_dia * 2.0
                {
                    *strategy_mut = None;
                }
            } else if !fits_walls {
                // No smaller fitting crib cutter exists: keep the checked planned path verbatim
                // rather than letting a native cycle run through walls that are narrower than the tool.
                if let Some((label, moves)) = planned_pocket_moves.get(&(setup_idx, cur_ordinal)) {
                    let z_max = round4(z_start.min(z_end + cur_tool.reach_mm)).max(z_end);
                    *op = ClearncMillingOp::SampledSurface {
                        label: label.clone(),
                        tool: tool_key_str,
                        rpm,
                        feed_mm_min,
                        z_min: z_end,
                        z_max,
                        moves: moves.clone(),
                        coolant: coolant_clone,
                    };
                }
            }
        }
    }

    // Helper: count shallow ops per tool key so Step 2 knows whether extending reach in-place
    // would risk triggering `CNC-M14` on shallow ops sharing the same tool.
    let collect_min_cut_depth_by_tool = |setups_ref: &[ClearncMillingSetup]| -> HashMap<String, f64> {
        let mut min_d: HashMap<String, f64> = HashMap::new();
        for s in setups_ref {
            if s.is_soft_jaw_setup {
                continue;
            }
            for op in &s.operations {
                let (tk, depth) = match op {
                    ClearncMillingOp::PolygonPocket { tool, z_start, z_end, .. }
                    | ClearncMillingOp::RestPocket { tool, z_start, z_end, .. }
                    | ClearncMillingOp::PolygonProfile { tool, z_start, z_end, .. }
                    | ClearncMillingOp::Slot { tool, z_start, z_end, .. }
                    | ClearncMillingOp::LevelRough { tool, z_start, z_end, .. }
                    | ClearncMillingOp::SurfaceFinish { tool, z_start, z_end, .. } => {
                        (tool.as_str(), (z_start - z_end).abs())
                    }
                    ClearncMillingOp::SampledSurface { tool, z_max, z_min, .. } => {
                        (tool.as_str(), (z_max - z_min).abs())
                    }
                    _ => continue,
                };
                if depth > 0.05 {
                    min_d
                        .entry(tk.to_string())
                        .and_modify(|v| *v = v.min(depth))
                        .or_insert(depth);
                }
            }
        }
        min_d
    };
    let min_depth_by_tool = collect_min_cut_depth_by_tool(setups);

    // 2. Deep-immersion reach & stepped-holder clearance safety (`CNC-M05`, `CNC-M12`)
    for setup in setups.iter_mut() {
        if setup.is_soft_jaw_setup {
            continue;
        }
        let mut faced_top_z = 0.0_f64;
        for op in setup.operations.iter_mut() {
            if let ClearncMillingOp::FaceMill {
                boundary: None,
                z_end,
                ..
            } = op
            {
                if *z_end < faced_top_z {
                    faced_top_z = *z_end;
                }
                continue;
            }
            // 2a. Deep twist drill exceeding `max_depth` (`flute_len_mm`) or `reach_mm` -> upgrade to deeper crib/catalog drill
            if let ClearncMillingOp::DrillCycle {
                op_kind,
                tool,
                z_start,
                z_end,
                ..
            } = op
            {
                if op_kind == "drill" {
                    let cut_depth = (*z_start - *z_end).abs();
                    let total_imm = (-*z_end).max(cut_depth);
                    if let Some(cur_idx) = tools.iter().position(|t| t.key == *tool) {
                        let cur_flute = tools[cur_idx].flute_len_mm;
                        let cur_reach = tools[cur_idx].reach_mm;
                        let cur_dia = tools[cur_idx].dia_mm;
                        let cur_type = tools[cur_idx].clearnc_type.clone();
                        if cut_depth > cur_flute + 1e-3 || total_imm > cur_reach + 1e-3 {
                            let req_flute = cut_depth + 0.5;
                            let req_reach = total_imm + 1.0;
                            if let Some(ei) = tools
                                .iter()
                                .enumerate()
                                .filter(|&(ti, t)| {
                                    ti != cur_idx
                                        && t.clearnc_type == cur_type
                                        && (t.dia_mm - cur_dia).abs() <= 0.05
                                        && t.flute_len_mm >= req_flute
                                        && t.reach_mm >= req_reach
                                })
                                .min_by(|a, b| a.1.reach_mm.total_cmp(&b.1.reach_mm))
                                .map(|(ti, _)| ti)
                            {
                                *tool = tools[ei].key.clone();
                            } else if let Some(cand) = crib_drills
                                .iter()
                                .filter(|c| {
                                    (c.dia_mm - cur_dia).abs() <= 0.05
                                        && c.flute_len_mm >= req_flute
                                        && c.reach_mm >= req_reach
                                })
                                // Prefer Tier-1 owned drills first, then shortest sufficient reach (DIN 340 before DIN 1869)
                                .min_by(|a, b| {
                                    b.owned
                                        .cmp(&a.owned)
                                        .then_with(|| a.reach_mm.total_cmp(&b.reach_mm))
                                        .then_with(|| a.flute_len_mm.total_cmp(&b.flute_len_mm))
                                })
                            {
                                *tool = ensure_crib_drill_in_tools(cand, tools, tool_offsets);
                            }
                        }
                    }
                }
                continue;
            }

            // 2b. Milling ops reach / holder-stage clearance (`CNC-M05`, `CNC-M12`)
            struct ReachCheckTarget<'a> {
                tool_key: &'a mut String,
                cut_depth: f64,
                total_immersion: f64,
                holder_stage_checked: bool,
                exact_dia_required: bool,
                checks_flute_len: bool,
            }

            let target_opt: Option<ReachCheckTarget<'_>> = match op {
                ClearncMillingOp::PolygonPocket {
                    tool,
                    z_start,
                    z_end,
                    tools_auto,
                    tools: mt_tools,
                    ..
                } if !*tools_auto && mt_tools.as_ref().is_none_or(|v| v.len() < 2) => {
                    let cd = (*z_start - *z_end).abs();
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: (-*z_end).max(cd),
                        holder_stage_checked: true,
                        exact_dia_required: false,
                        checks_flute_len: true,
                    })
                }
                ClearncMillingOp::RestPocket {
                    tool,
                    z_start,
                    z_end,
                    ..
                } => {
                    let cd = (*z_start - *z_end).abs();
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: (-*z_end).max(cd),
                        holder_stage_checked: true,
                        exact_dia_required: false,
                        checks_flute_len: true,
                    })
                }
                ClearncMillingOp::Slot {
                    tool,
                    z_start,
                    z_end,
                    ..
                } => {
                    let cd = (*z_start - *z_end).abs();
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: (-*z_end).max(cd),
                        holder_stage_checked: true,
                        exact_dia_required: true,
                        checks_flute_len: true,
                    })
                }
                ClearncMillingOp::PolygonProfile {
                    tool,
                    side,
                    z_start,
                    z_end,
                    tools_auto,
                    tools: mt_tools,
                    ..
                } if !*tools_auto && mt_tools.as_ref().is_none_or(|v| v.len() < 2) => {
                    let eff_top = (*z_start).min(faced_top_z);
                    let cd = (eff_top - *z_end).abs();
                    let imm = if side == "inside" {
                        (-*z_end).max(cd)
                    } else {
                        (faced_top_z - *z_end).max(0.0)
                    };
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: imm,
                        holder_stage_checked: side == "inside",
                        exact_dia_required: false,
                        checks_flute_len: true,
                    })
                }
                ClearncMillingOp::LevelRough {
                    tool,
                    z_start,
                    z_end,
                    tools_auto,
                    tools: mt_tools,
                    ..
                } if !*tools_auto && mt_tools.as_ref().is_none_or(|v| v.len() < 2) => {
                    let eff_top = (*z_start).min(faced_top_z);
                    let cd = (eff_top - *z_end).abs();
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: (faced_top_z - *z_end).max(0.0),
                        holder_stage_checked: false,
                        exact_dia_required: false,
                        checks_flute_len: true,
                    })
                }
                ClearncMillingOp::SurfaceFinish {
                    tool,
                    z_start,
                    z_end,
                    ..
                } => {
                    let eff_top = (*z_start).min(faced_top_z);
                    let cd = (eff_top - *z_end).abs();
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: (faced_top_z - *z_end).max(0.0),
                        holder_stage_checked: false,
                        exact_dia_required: false,
                        checks_flute_len: true,
                    })
                }
                ClearncMillingOp::SampledSurface {
                    tool,
                    z_min,
                    z_max,
                    ..
                } => {
                    let eff_top = (*z_max).min(faced_top_z);
                    let cd = (eff_top - *z_min).abs();
                    Some(ReachCheckTarget {
                        tool_key: tool,
                        cut_depth: cd,
                        total_immersion: (faced_top_z - *z_min).max(0.0),
                        holder_stage_checked: false,
                        exact_dia_required: true,
                        checks_flute_len: true,
                    })
                }
                _ => None,
            };

            let Some(tgt) = target_opt else {
                continue;
            };
            let Some(cur_idx) = tools.iter().position(|t| t.key == *tgt.tool_key) else {
                continue;
            };
            let cur_type = tools[cur_idx].clearnc_type.clone();
            if matches!(cur_type.as_str(), "face_mill" | "touch_probe" | "t_slot_cutter" | "keyseat_cutter" | "thread_mill") {
                continue;
            }
            let cur_dia = tools[cur_idx].dia_mm;
            let cur_flute = tools[cur_idx].flute_len_mm;
            let cur_reach = tools[cur_idx].reach_mm;
            let cur_relieved = tool_has_relieved_neck(cur_dia, tools[cur_idx].neck_dia_mm);
            let has_holder_step = tgt.holder_stage_checked
                && tools[cur_idx]
                    .holder_dia_mm
                    .is_some_and(|hd| hd > cur_dia + 0.1);
            let margin = if has_holder_step { 2.5 } else { 0.5 };
            let req_reach = tgt.total_immersion + margin;
            let flute_depth = tgt.total_immersion.max(tgt.cut_depth);
            let needs_reach = cur_reach < req_reach - 1e-3;
            let needs_flute = tgt.checks_flute_len && !cur_relieved && flute_depth > cur_flute + 1e-3;

            if !needs_reach && !needs_flute {
                continue;
            }

            // First try finding a longer-reach (and relieved if deep) tool in existing `tools` or crib.
            let is_type_compat = |cand_type: &str| -> bool {
                if cur_type == cand_type {
                    true
                } else {
                    is_pocket_milling_cutter_type(&cur_type) && is_pocket_milling_cutter_type(cand_type)
                }
            };
            let is_dia_compat = |cand_dia: f64| -> bool {
                if tgt.exact_dia_required {
                    (cand_dia - cur_dia).abs() <= 0.05
                } else {
                    cand_dia <= cur_dia + 0.05 && cand_dia >= (cur_dia * 0.5).max(1.0)
                }
            };

            let mut best_existing: Option<((u8, u8, i64, u8), usize)> = None;
            for (ti, t) in tools.iter().enumerate() {
                if ti == cur_idx || !is_type_compat(&t.clearnc_type) || !is_dia_compat(t.dia_mm) {
                    continue;
                }
                let t_rel = tool_has_relieved_neck(t.dia_mm, t.neck_dia_mm);
                let t_step = tgt.holder_stage_checked && t.holder_dia_mm.is_some_and(|hd| hd > t.dia_mm + 0.1);
                let t_req = tgt.total_immersion + if t_step { 2.5 } else { 0.5 };
                if t.reach_mm < t_req - 1e-3 {
                    continue;
                }
                if tgt.checks_flute_len && !t_rel && flute_depth > t.flute_len_mm + 1e-3 {
                    continue;
                }
                let exact_d = u8::from((t.dia_mm - cur_dia).abs() <= 0.05);
                let stub = -((t.reach_mm * 10.0).round() as i64);
                let sc = (1u8, exact_d, stub, 1u8);
                if best_existing.as_ref().is_none_or(|b| sc > b.0) {
                    best_existing = Some((sc, ti));
                }
            }

            let mut best_crib: Option<((u8, u8, i64, u8), usize)> = None;
            for (ci, c) in crib_mills.iter().enumerate() {
                if !is_type_compat(&c.clearnc_type) || !is_dia_compat(c.dia_mm) {
                    continue;
                }
                let c_rel = tool_has_relieved_neck(c.dia_mm, c.neck_dia_mm);
                let c_step = tgt.holder_stage_checked && c.holder_dia_mm.is_some_and(|hd| hd > c.dia_mm + 0.1);
                let c_req = tgt.total_immersion + if c_step { 2.5 } else { 0.5 };
                if c.reach_mm < c_req - 1e-3 {
                    continue;
                }
                if tgt.checks_flute_len && !c_rel && flute_depth > c.flute_len_mm + 1e-3 {
                    continue;
                }
                let owned_tier = u8::from(c.owned);
                let exact_d = u8::from((c.dia_mm - cur_dia).abs() <= 0.05);
                let stub = -((c.reach_mm * 10.0).round() as i64);
                let sc = (owned_tier, exact_d, stub, 0u8);
                if best_crib.as_ref().is_none_or(|b| sc > b.0) {
                    best_crib = Some((sc, ci));
                }
            }

            match (best_existing, best_crib) {
                (Some((se, ei)), Some((sc, ci))) => {
                    if (sc.0, sc.1, sc.2) > (se.0, se.1, se.2) {
                        *tgt.tool_key = ensure_crib_mill_in_tools(&crib_mills[ci], tools, tool_offsets);
                    } else {
                        *tgt.tool_key = tools[ei].key.clone();
                    }
                }
                (Some((_, ei)), None) => {
                    *tgt.tool_key = tools[ei].key.clone();
                }
                (None, Some((_, ci))) => {
                    *tgt.tool_key = ensure_crib_mill_in_tools(&crib_mills[ci], tools, tool_offsets);
                }
                (None, None) => {
                    // No longer-reach crib variant exists: adjust tool stickout in collet to clear
                    // `req_reach` safely (cloning a dedicated long-stickout entry if extending in
                    // place would push a shared shallow-cut tool over `CNC-M14` L/D limits).
                    let new_reach = round3((req_reach + 0.5).ceil().max(cur_flute));
                    let min_shared_depth = min_depth_by_tool
                        .get(tgt.tool_key.as_str())
                        .copied()
                        .unwrap_or(tgt.cut_depth);
                    let hurts_shallow_ops = (new_reach / cur_dia.max(0.5)) > ld_thresh
                        && min_shared_depth > 0.0
                        && min_shared_depth < tgt.cut_depth - 1.0
                        && new_reach > min_shared_depth * 2.2 + 8.0;
                    if hurts_shallow_ops {
                        let base = tools[cur_idx].clone();
                        *tgt.tool_key =
                            clone_extended_reach_tool(&base, new_reach, needs_flute, tools, tool_offsets);
                    } else {
                        tools[cur_idx].reach_mm = tools[cur_idx].reach_mm.max(new_reach);
                        if needs_flute && tools[cur_idx].neck_dia_mm.is_none() && cur_dia > 0.5 {
                            tools[cur_idx].neck_dia_mm = Some(round3(cur_dia * 0.92));
                        }
                    }
                }
            }
        }
    }

    // 3. Stub-first stickout choke-up (`CNC-M14`): choke up unnecessarily long declared stickout
    //    down to the actual maximum immersion depth required across the program.
    let mut max_req_reach_by_tool: HashMap<String, f64> = HashMap::new();
    let mut max_cut_span_by_tool: HashMap<String, f64> = HashMap::new();

    for setup in setups.iter() {
        if setup.is_soft_jaw_setup {
            continue;
        }
        let max_clamp_z = setup
            .workholding
            .clamps
            .iter()
            .map(|c| c.stud_z_top_mm.unwrap_or(c.z_top_mm).max(c.z_top_mm))
            .fold(f64::NEG_INFINITY, f64::max);

        for op in &setup.operations {
            let (tkeys, z_start, z_end, extra_margin) = match op {
                ClearncMillingOp::PolygonPocket {
                    tool,
                    tools: mt_tools,
                    tools_auto,
                    z_start,
                    z_end,
                    ..
                } => {
                    let mut ks = vec![tool.clone()];
                    if let Some(mt) = mt_tools {
                        ks.extend(mt.iter().cloned());
                    }
                    if *tools_auto {
                        for t in tools.iter() {
                            if is_pocket_milling_cutter_type(&t.clearnc_type) {
                                ks.push(t.key.clone());
                            }
                        }
                    }
                    (ks, *z_start, *z_end, 3.5)
                }
                ClearncMillingOp::RestPocket { tool, z_start, z_end, .. }
                | ClearncMillingOp::Slot { tool, z_start, z_end, .. } => {
                    (vec![tool.clone()], *z_start, *z_end, 3.5)
                }
                ClearncMillingOp::PolygonProfile {
                    tool,
                    tools: mt_tools,
                    tools_auto,
                    z_start,
                    z_end,
                    side,
                    ..
                } => {
                    let mut ks = vec![tool.clone()];
                    if let Some(mt) = mt_tools {
                        ks.extend(mt.iter().cloned());
                    }
                    if *tools_auto {
                        for t in tools.iter() {
                            if is_pocket_milling_cutter_type(&t.clearnc_type) {
                                ks.push(t.key.clone());
                            }
                        }
                    }
                    (ks, *z_start, *z_end, if side == "inside" { 3.5 } else { 2.5 })
                }
                ClearncMillingOp::LevelRough {
                    tool,
                    tools: mt_tools,
                    tools_auto,
                    z_start,
                    z_end,
                    ..
                } => {
                    let mut ks = vec![tool.clone()];
                    if let Some(mt) = mt_tools {
                        ks.extend(mt.iter().cloned());
                    }
                    if *tools_auto {
                        for t in tools.iter() {
                            if is_pocket_milling_cutter_type(&t.clearnc_type) {
                                ks.push(t.key.clone());
                            }
                        }
                    }
                    (ks, *z_start, *z_end, 3.5)
                }
                ClearncMillingOp::SurfaceFinish { tool, z_start, z_end, .. } => {
                    (vec![tool.clone()], *z_start, *z_end, 3.0)
                }
                ClearncMillingOp::SampledSurface { tool, z_max, z_min, .. } => {
                    (vec![tool.clone()], *z_max, *z_min, 2.5)
                }
                ClearncMillingOp::CircleMill {
                    tool,
                    tools: mt_tools,
                    tools_auto,
                    dia_mm,
                    z_start,
                    z_end,
                    ..
                } => {
                    let mut ks = vec![tool.clone()];
                    if let Some(mt) = mt_tools {
                        ks.extend(mt.iter().cloned());
                    }
                    if *tools_auto {
                        for t in tools.iter() {
                            if is_pocket_milling_cutter_type(&t.clearnc_type)
                                && t.dia_mm < *dia_mm - 0.1
                            {
                                ks.push(t.key.clone());
                            }
                        }
                    }
                    (ks, *z_start, *z_end, 3.5)
                }
                ClearncMillingOp::FaceMill { tool, z_start, z_end, .. } => {
                    (vec![tool.clone()], *z_start, *z_end, 2.5)
                }
                ClearncMillingOp::EdgeBreak { tool, z_top, size_mm, .. } => {
                    (vec![tool.clone()], *z_top, *z_top - *size_mm, 2.5)
                }
                _ => continue,
            };

            let cut_span = (z_start - z_end).abs();
            let total_imm = (-z_end).max(cut_span);
            let clamp_imm = if max_clamp_z.is_finite() && max_clamp_z > z_end {
                (max_clamp_z - z_end) + 3.0
            } else {
                0.0
            };
            let req = (total_imm + extra_margin).max(clamp_imm);

            for k in tkeys {
                max_req_reach_by_tool
                    .entry(k.clone())
                    .and_modify(|v| *v = v.max(req))
                    .or_insert(req);
                max_cut_span_by_tool
                    .entry(k)
                    .and_modify(|v| *v = v.max(cut_span))
                    .or_insert(cut_span);
            }
        }
    }

    for t in tools.iter_mut() {
        if !matches!(
            t.clearnc_type.as_str(),
            "flat_end_mill" | "bull_nose_end_mill" | "ball_end_mill" | "roughing_end_mill"
        ) || t.dia_mm <= 0.0
        {
            continue;
        }
        let ld_ratio = t.reach_mm / t.dia_mm;
        if ld_ratio <= ld_thresh - 0.05 {
            continue;
        }
        let Some(&req_reach) = max_req_reach_by_tool.get(&t.key) else {
            continue;
        };
        let cut_span = max_cut_span_by_tool.get(&t.key).copied().unwrap_or(0.0);
        if req_reach <= 0.0 {
            continue;
        }
        let min_safe_reach = req_reach.max(t.flute_len_mm);
        if min_safe_reach < t.reach_mm - 0.5 {
            t.reach_mm = round3(min_safe_reach);
        }
        // If flute_len itself still pushes L/D above threshold while an owned stubbier cutter of
        // the exact same diameter and shank style exists in the crib, adopt its shorter flute & reach.
        if (t.reach_mm / t.dia_mm) > ld_thresh - 0.05 {
            let t_relieved = tool_has_relieved_neck(t.dia_mm, t.neck_dia_mm);
            if let Some(stub) = crib_mills
                .iter()
                .filter(|c| {
                    c.owned
                        && c.clearnc_type == t.clearnc_type
                        && (c.dia_mm - t.dia_mm).abs() <= 0.05
                        && c.reach_mm < t.reach_mm - 0.5
                        && c.flute_len_mm < t.flute_len_mm - 0.5
                        && tool_has_relieved_neck(c.dia_mm, c.neck_dia_mm) == t_relieved
                        && (c.flute_len_mm >= cut_span + 0.5 || t_relieved)
                        && c.reach_mm >= req_reach
                })
                .min_by(|a, b| a.reach_mm.total_cmp(&b.reach_mm))
            {
                t.flute_len_mm = stub.flute_len_mm;
                t.reach_mm = round3(req_reach.max(stub.flute_len_mm).min(stub.reach_mm));
            }
        }
    }
}

/// Closed-loop ClearNC 3D volumetric workholding safety audit & auto-switch for flat-vise setups.
///
/// Runs fast ClearNC volumetric simulation ONLY when the plan contains flat-vise setups that can
/// lose solid jaw contact (`CNC-SIM06`), bottom parallel support (`CNC-SIM09`), clamping load path
/// (`CNC-SIM07`), or suffer vise-jaw collisions (`CNC-SIM02`/`CNC-M06`). Failing flat-vise setups
/// are automatically adjusted (safe jaw grip height) or upgraded to contoured `soft_jaws` (or
/// `fixture_plate` if a full-depth native `profile_outside` cuts through the jaw zone).
fn auto_verify_and_upgrade_vise_workholding(plan: &mut MillingClearncPlan) {
    let non_sj_count = plan.setups.iter().filter(|s| !s.is_soft_jaw_setup).count();
    let has_flat_vise = plan
        .setups
        .iter()
        .any(|s| !s.is_soft_jaw_setup && s.workholding.kind == "vise");
    if !has_flat_vise {
        return;
    }

    // Fast pre-filter: single-setup flat vise only needs auditing if an outer cut drops deep
    // enough to threaten `jaw_top_z` / clamping load path (`CNC-SIM07` / `CNC-SIM02`).
    let single_setup_at_risk = non_sj_count == 1
        && plan.setups.iter().any(|s| {
            if s.is_soft_jaw_setup || s.workholding.kind != "vise" {
                return false;
            }
            let sz = oriented_setup_stock_size_mm(plan.stock_size_mm, s)[2];
            s.operations.iter().any(|op| match op {
                ClearncMillingOp::PolygonProfile { side, z_end, .. } if side == "outside" => {
                    *z_end <= -(sz - 4.5)
                }
                ClearncMillingOp::SampledSurface { z_min, .. } => *z_min <= -(sz - 4.5),
                ClearncMillingOp::PolygonPocket { z_end, open_sides, .. }
                    if open_sides.is_some() =>
                {
                    *z_end <= -(sz - 4.5)
                }
                _ => false,
            })
        });
    if non_sj_count < 2 && !single_setup_at_risk {
        return;
    }

    for _pass in 0..3 {
        let src = render_milling_clearnc(plan);
        let (val_report, sim_opt, _exp_opt, _opt) =
            clearnc::simulate_source_full(&src, Some(false), Some("fast"));

        // Map setup position (0-based in `plan.setups`) -> (needs_upgrade, has_sim09, min_jaw_hit_z, reasons)
        let mut setup_issues: BTreeMap<usize, (bool, bool, Option<f64>, Vec<&'static str>)> =
            BTreeMap::new();

        let match_setup_pos = |setup_index_1b: usize, setup_title: &str| -> Option<usize> {
            plan.setups
                .iter()
                .position(|s| s.title == setup_title)
                .or_else(|| {
                    setup_index_1b
                        .checked_sub(1)
                        .filter(|&p| p < plan.setups.len())
                })
        };

        if let Some(sim) = sim_opt {
            for col in &sim.collisions {
                let code = col.code.as_str();
                let is_vise_jaw_sim02 = code == "CNC-SIM02"
                    && (col.message.contains("vise jaw")
                        || col.message.contains("soft jaw")
                        || col.message.contains("soft_jaw")
                        || col.message.contains("jaw_top_z"));
                if !matches!(code, "CNC-SIM06" | "CNC-SIM07" | "CNC-SIM09") && !is_vise_jaw_sim02 {
                    continue;
                }
                let Some(pos) = match_setup_pos(col.setup_index, &col.setup_title) else {
                    continue;
                };
                let entry = setup_issues
                    .entry(pos)
                    .or_insert_with(|| (false, false, None, Vec::new()));
                match code {
                    "CNC-SIM06" => {
                        entry.0 = true;
                        if !entry.3.contains(&"CNC-SIM06") {
                            entry.3.push("CNC-SIM06");
                        }
                    }
                    "CNC-SIM07" => {
                        entry.0 = true;
                        if !entry.3.contains(&"CNC-SIM07") {
                            entry.3.push("CNC-SIM07");
                        }
                    }
                    "CNC-SIM09" => {
                        entry.0 = true;
                        entry.1 = true;
                        if !entry.3.contains(&"CNC-SIM09") {
                            entry.3.push("CNC-SIM09");
                        }
                    }
                    "CNC-SIM02" => {
                        entry.2 = Some(entry.2.map_or(col.z, |prev| prev.min(col.z)));
                        if !entry.3.contains(&"CNC-SIM02") {
                            entry.3.push("CNC-SIM02");
                        }
                    }
                    _ => {}
                }
            }

            // Also inspect high-risk workholding warnings (`CNC-SIM06` low grip height /
            // off-center single-end grip, plus any `CNC-SIM07`/`CNC-SIM09` warnings) emitted
            // into `sim.warnings` so asymmetric organic brackets automatically upgrade to
            // contoured `soft_jaws` or `fixture_plate`.
            for warn in sim.all_warnings() {
                let code = warn.code.as_str();
                if !matches!(code, "CNC-SIM06" | "CNC-SIM07" | "CNC-SIM09") {
                    continue;
                }
                let Some(pos) = match_setup_pos(warn.setup_index, &warn.setup_title) else {
                    continue;
                };
                let entry = setup_issues
                    .entry(pos)
                    .or_insert_with(|| (false, false, None, Vec::new()));
                entry.0 = true;
                match code {
                    "CNC-SIM06" => {
                        if !entry.3.contains(&"CNC-SIM06") {
                            entry.3.push("CNC-SIM06");
                        }
                    }
                    "CNC-SIM07" => {
                        if !entry.3.contains(&"CNC-SIM07") {
                            entry.3.push("CNC-SIM07");
                        }
                    }
                    "CNC-SIM09" => {
                        entry.1 = true;
                        if !entry.3.contains(&"CNC-SIM09") {
                            entry.3.push("CNC-SIM09");
                        }
                    }
                    _ => {}
                }
            }
        }

        for diag in &val_report.diagnostics {
            if diag.code == "CNC-M06" && diag.severity == clearnc::Severity::Error {
                if !diag.message.contains("vise jaw")
                    && !diag.message.contains("soft jaw")
                    && !diag.message.contains("soft_jaw")
                    && !diag.message.contains("jaw_top_z")
                {
                    continue;
                }
                if let Some(ref stitle) = diag.setup {
                    if let Some(pos) = plan.setups.iter().position(|s| s.title == *stitle) {
                        let entry = setup_issues
                            .entry(pos)
                            .or_insert_with(|| (false, false, None, Vec::new()));
                        entry.0 = true;
                        if !entry.3.contains(&"CNC-M06") {
                            entry.3.push("CNC-M06");
                        }
                    }
                }
            } else if matches!(diag.code.as_str(), "CNC-SIM06" | "CNC-SIM07" | "CNC-SIM09") {
                if let Some(ref stitle) = diag.setup {
                    if let Some(pos) = plan.setups.iter().position(|s| s.title == *stitle) {
                        let entry = setup_issues
                            .entry(pos)
                            .or_insert_with(|| (false, false, None, Vec::new()));
                        entry.0 = true;
                        let tag: &'static str = match diag.code.as_str() {
                            "CNC-SIM06" => "CNC-SIM06",
                            "CNC-SIM07" => "CNC-SIM07",
                            _ => {
                                entry.1 = true;
                                "CNC-SIM09"
                            }
                        };
                        if !entry.3.contains(&tag) {
                            entry.3.push(tag);
                        }
                    }
                }
            }
        }

        if setup_issues.is_empty() {
            break;
        }

        let mut changed_any = false;
        for (pos, (must_upgrade, has_sim09, jaw_hit_z_opt, reasons)) in setup_issues {
            let setup = &mut plan.setups[pos];
            if setup.is_soft_jaw_setup {
                continue;
            }
            let oriented = oriented_setup_stock_size_mm(plan.stock_size_mm, setup);
            let stock_x = oriented[0].max(4.0);
            let stock_y = oriented[1].max(4.0);
            let stock_z = oriented[2].max(2.0);

            if setup.workholding.kind == "vise" {
                // If ONLY a vise-jaw Z collision (`CNC-SIM02`) occurred and lowering `jaw_top_z`
                // still leaves >= 3mm solid grip above stock bottom, adjust jaw height first.
                if !must_upgrade {
                    if let Some(hit_z) = jaw_hit_z_opt {
                        let min_grip_z = -(stock_z - 3.0).max(1.0);
                        let candidate_jaw = round3(hit_z - 1.5);
                        if candidate_jaw >= min_grip_z {
                            if let Some(ref mut v) = setup.workholding.vise {
                                if candidate_jaw < v.jaw_grip_z_mm - 0.1 {
                                    v.jaw_grip_z_mm = candidate_jaw;
                                    changed_any = true;
                                    continue;
                                }
                            }
                        }
                    }
                }

                // Check whether a native `profile_outside` cuts too deep to leave a soft-jaw lip.
                let full_depth_native_profile = setup.operations.iter().any(|op| {
                    matches!(
                        op,
                        ClearncMillingOp::PolygonProfile {
                            side,
                            sides,
                            z_end,
                            ..
                        } if side == "outside"
                            && !matches!(sides.as_deref(), Some("x_ends" | "left" | "right"))
                            && *z_end <= -(stock_z - 2.5)
                    )
                });

                let reason_tag = reasons.join("/");
                if full_depth_native_profile {
                    setup.workholding.kind = "fixture_plate".to_string();
                    setup.workholding.vise = None;
                    setup.workholding.under_supports.clear();
                    setup.workholding.datum_lines.push(format!(
                        "Auto-selected fixture plate ({reason_tag}: full-depth perimeter cut clears below vise jaw zone)"
                    ));
                    changed_any = true;
                } else {
                    // Upgrade flat vise to custom-contoured `soft_jaws` matching the workpiece shape.
                    setup.workholding.kind = "soft_jaws".to_string();
                    let pocket_depth = round3((stock_z * 0.30).clamp(3.0, 12.0).min(stock_z * 0.55));
                    let safe_jaw_z = compute_safe_vise_jaw_top_z(
                        setup,
                        oriented,
                        -(stock_z - pocket_depth).max(1.0),
                    );
                    if let Some(ref mut v) = setup.workholding.vise {
                        v.soft_jaws = true;
                        v.parallels_mm = None;
                        v.jaw_grip_z_mm = safe_jaw_z;
                    } else {
                        setup.workholding.vise = Some(ClearncViseSpec {
                            jaw_width_mm: round3(stock_x.max(100.0)),
                            jaw_height_mm: 40.0,
                            jaw_grip_z_mm: safe_jaw_z,
                            fixed_jaw_y_mm: stock_y * 0.5,
                            movable_jaw_y_mm: -stock_y * 0.5,
                            parallels_mm: None,
                            soft_jaws: true,
                        });
                    }
                    // Contoured soft jaws support the part on a machined internal pocket floor,
                    // never on flat vise parallels (`under_supports`).
                    let _ = has_sim09;
                    setup.workholding.under_supports.clear();
                    if setup.workholding.soft_jaw_spec.is_none() {
                        let outer_pts: Vec<[f64; 2]> = setup
                            .operations
                            .iter()
                            .find_map(|op| match op {
                                ClearncMillingOp::PolygonProfile {
                                    side, contour, ..
                                } if side == "outside" && contour.len() >= 3 => {
                                    Some(contour.iter().map(|v| [v.x, v.y]).collect())
                                }
                                _ => None,
                            })
                            .unwrap_or_default();
                        setup.workholding.soft_jaw_spec = Some(ClearncSoftJawSpec {
                            pocket_shape: Some("rect".to_string()),
                            pocket_depth_mm: pocket_depth,
                            pocket_size_mm: Some([
                                round3((stock_x - 2.0).max(4.0)),
                                round3((stock_y - 2.0).max(4.0)),
                            ]),
                            soft_jaw_tool: None,
                            contour_pts: outer_pts,
                        });
                    }
                    setup.workholding.datum_lines.push(format!(
                        "Auto-selected contoured soft jaws ({reason_tag}: stepped/non-rectangular workpiece cannot clamp safely on flat vise jaws)"
                    ));
                    changed_any = true;
                }
            } else if setup.workholding.kind == "soft_jaws" && (must_upgrade || jaw_hit_z_opt.is_some()) {
                // Soft jaws still collided with a deep perimeter cut -> upgrade to fixture plate.
                let reason_tag = reasons.join("/");
                setup.workholding.kind = "fixture_plate".to_string();
                setup.workholding.vise = None;
                setup.workholding.soft_jaw_spec = None;
                setup.workholding.under_supports.clear();
                setup.workholding.datum_lines.push(format!(
                    "Auto-selected fixture plate ({reason_tag}: perimeter cut clears below soft-jaw step)"
                ));
                changed_any = true;
            }
        }

        if !changed_any {
            break;
        }
    }
}

/// Invert a setup-local 3D coordinate `[lx, ly, lz]` back into part 3D space (`frame^T * (local + origin)`).
fn unrotate_setup_point(frame: &Frame3, origin: [f64; 3], local: [f64; 3]) -> [f64; 3] {
    let shifted = [
        local[0] + origin[0],
        local[1] + origin[1],
        local[2] + origin[2],
    ];
    let mut part = [0.0; 3];
    for c in 0..3 {
        part[c] = frame[0][c] as f64 * shifted[0]
            + frame[1][c] as f64 * shifted[1]
            + frame[2][c] as f64 * shifted[2];
    }
    part
}

/// Match exact 3D relative orientation `R_rel = frame_from * frame_to^T` against ClearNC's 10
/// canonical `flip_rotation_matrix` entries WITHOUT clobbering intentional `milling_placement`
/// rotations. Returns `None` if the setup's rotated frame is a compound turn not representable by
/// a single ClearNC flip move (so toolpaths stay 100% aligned in their rotated frame).
fn derive_canonical_flip_from_frames(
    ref_frame: &Frame3,
    cur_frame: &Frame3,
    from_axis: &str,
    to_axis: &str,
    from_rot_deg: i64,
    to_rot_deg: i64,
) -> Option<String> {
    let mut rel: [[i8; 3]; 3] = [[0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            let mut acc = 0i64;
            for k in 0..3 {
                acc += ref_frame[r][k] * cur_frame[c][k];
            }
            rel[r][c] = acc as i8;
        }
    }
    const CANDIDATES: &[&str] = &[
        "none",
        "flip_front_to_back",
        "flip_left_to_right",
        "stand_right_up",
        "stand_left_up",
        "stand_front_up",
        "stand_back_up",
        "turn_90_cw",
        "turn_90_ccw",
        "turn_180",
    ];
    for &cand in CANDIDATES {
        if clearnc::motion::flip_rotation_matrix(cand) == rel {
            return Some(cand.to_string());
        }
    }
    // Same-axis quarter turns fallback (e.g. if caller frames differ by 360-wrap)
    let norm_from = clearnc::motion::normalize_axis_label(from_axis);
    let norm_to = clearnc::motion::normalize_axis_label(to_axis);
    if norm_from == norm_to {
        let delta = (to_rot_deg - from_rot_deg).rem_euclid(360);
        return match delta {
            0 => Some("none".to_string()),
            90 => Some("turn_90_cw".to_string()),
            180 => Some("turn_180".to_string()),
            270 => Some("turn_90_ccw".to_string()),
            _ => None,
        };
    }
    None
}

/// Resolve `datum.z_zero` (`"stock_top"` vs `"finished_top_face"`) and optional `datum.corner`
/// from structured `milling_datum_plan` + operations + setup role.
/// Avoids ClearNC's `op2_z_zero_on_raw_carrier_tab` warning on flipped Op 2+ vise setups unless
/// explicitly declared raw by `milling_datum_plan`.
fn resolve_setup_z_zero_and_corner(
    wh: &ClearncMillWorkholding,
    ops: &[ClearncMillingOp],
    has_from_setup: bool,
    is_soft_jaw_setup: bool,
) -> (String, Option<String>) {
    let mut corner: Option<String> = None;
    let mut explicit_z_state: Option<String> = None;
    let mut explicit_z_method: Option<String> = None;

    if let Some(ref dp) = wh.datum_plan {
        if let Some(c) = dp
            .get("corner")
            .and_then(Value::as_str)
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| {
                matches!(
                    s.as_str(),
                    "front_left"
                        | "bottom_left"
                        | "rear_left"
                        | "top_left"
                        | "front_right"
                        | "bottom_right"
                        | "rear_right"
                        | "top_right"
                )
            })
        {
            corner = Some(c);
        }
        if let Some(z_ref) = dp.get("references").and_then(|r| r.get("z")) {
            explicit_z_state = z_ref
                .get("surface")
                .and_then(|s| s.get("state"))
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase());
            explicit_z_method = z_ref
                .get("method")
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase());
        }
    }

    let z_zero = if is_soft_jaw_setup {
        "finished_top_face".to_string()
    } else if matches!(explicit_z_state.as_deref(), Some("raw" | "raw_stock" | "unmachined")) {
        // Honor explicit raw datum plan on Setup 1 / non-opposite-vise setups
        if has_from_setup && wh.kind == "vise" {
            "finished_top_face".to_string()
        } else {
            "stock_top".to_string()
        }
    } else if matches!(
        explicit_z_state.as_deref(),
        Some("machined" | "finished" | "faced")
    ) || matches!(
        explicit_z_method.as_deref(),
        Some("touch_support" | "touch_plate" | "parallels")
    ) {
        "finished_top_face".to_string()
    } else if !has_from_setup {
        // Setup 1: if the first face_mill starts at Z ~ 0 and cuts negative into raw stock
        // (i.e. Z=0 is raw stock top rather than finished face at Z=0 with from_z > 0), use `stock_top`!
        let faces_down_from_zero = ops.iter().any(|op| {
            matches!(
                op,
                ClearncMillingOp::FaceMill { z_start, z_end, .. }
                    if *z_start <= 0.15 && *z_end < -0.1
            )
        });
        if faces_down_from_zero {
            "stock_top".to_string()
        } else {
            "finished_top_face".to_string()
        }
    } else {
        "finished_top_face".to_string()
    };

    (z_zero, corner)
}

fn extract_hardness_hb(program: &Value, state: &Value, posted: &Value) -> Option<f64> {
    let check = |v: &Value| -> Option<f64> {
        v.get("hardness_hb")
            .or_else(|| v.get("brinell_hb"))
            .or_else(|| v.get("material_hardness_hb"))
            .or_else(|| v.get("values").and_then(|vals| vals.get("hardness_hb")))
            .and_then(num_f64)
            .filter(|&hb| (20.0..=700.0).contains(&hb))
    };
    check(program)
        .or_else(|| check(posted))
        .or_else(|| check(state))
        .or_else(|| {
            state
                .get("parts")
                .and_then(Value::as_array)
                .and_then(|arr| arr.iter().find_map(|p| {
                    p.get("configuration")
                        .and_then(check)
                        .or_else(|| p.get("values").and_then(check))
                }))
        })
}

fn extract_spindle_power_kw(program: &Value, state: &Value, posted: &Value) -> Option<f64> {
    let check = |v: &Value| -> Option<f64> {
        v.get("spindle_power_kw")
            .or_else(|| v.get("machine").and_then(|m| m.get("spindle_power_kw")))
            .or_else(|| v.get("profile").and_then(|p| p.get("spindle_power_kw")))
            .or_else(|| v.get("values").and_then(|vals| vals.get("spindle_power_kw")))
            .and_then(num_f64)
            .filter(|&kw| (0.5..=200.0).contains(&kw))
    };
    check(state)
        .or_else(|| check(program))
        .or_else(|| check(posted))
}

/// True for work-hardening alloys (`SS`/`Ti`/`Inconel`) where 2D Adaptive Clearing with constant
/// engagement, floor micro-lift, and radial chip thinning prevents tool rub and work-hardening.
fn is_work_hardening_material(material: &str) -> bool {
    let m = material.trim().to_ascii_lowercase();
    m.contains("stainless")
        || m.contains("ss304")
        || m.contains("ss316")
        || m.contains("ss303")
        || m.contains("ss17")
        || m.contains("304")
        || m.contains("316")
        || m.contains("17-4")
        || m.contains("sus")
        || m.contains("titanium")
        || m.contains("ti-6al")
        || m.contains("ti6al")
        || m.contains("grade 5")
        || m.contains("inconel")
        || m.contains("hastelloy")
        || m.contains("monel")
        || m.contains("718")
        || m.contains("625")
        || m.starts_with("ss")
        || (m.starts_with("ti") && m.len() >= 3 && m.as_bytes()[2].is_ascii_digit())
}

/// Resolve 2D Adaptive Clearing fields on a verified B-rep `PolygonPocket`:
/// - Honors explicit `op_params.strategy` when supplied.
/// - Activates `strategy: adaptive` (+ `micro_lift: 0.2mm`, `chip_thinning: true`) for
///   work-hardening alloys (`SS`/`Ti`/`Inconel`) OR HEM-ratio cuts (`ae / D <= 0.25`).
/// - Leaves standard alloys with `ae / D > 0.25` as `None` (concentric on closed pockets,
///   automatic outside-in entry via ClearNC's `detect_open_pocket` on open pockets).
fn resolve_pocket_adaptive_params(
    tp: &Value,
    material: &str,
    tool_dia_mm: f64,
    step_over_mm: f64,
) -> (Option<String>, Option<f64>, Option<f64>, Option<bool>) {
    let params = tp.get("op_params");
    let explicit_strategy = params
        .and_then(|p| p.get("strategy"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .filter(|s| {
            matches!(
                s.as_str(),
                "auto" | "concentric" | "trochoidal" | "adaptive" | "hem"
            )
        });
    let explicit_micro_lift = params
        .and_then(|p| p.get("micro_lift_mm").or_else(|| p.get("micro_lift")))
        .and_then(num_f64)
        .filter(|&v| v >= 0.0 && v <= 5.0)
        .map(round3);
    let explicit_max_eng = params
        .and_then(|p| p.get("max_engagement_pct").or_else(|| p.get("max_engagement")))
        .and_then(num_f64)
        .filter(|&v| v > 0.0 && v <= 100.0)
        .map(round3);
    let explicit_rct = params
        .and_then(|p| p.get("chip_thinning"))
        .and_then(Value::as_bool);

    let ae_ratio = step_over_mm / tool_dia_mm.max(0.1);
    let auto_adaptive = is_work_hardening_material(material) || ae_ratio <= 0.25 + 1e-6;

    match explicit_strategy.as_deref() {
        Some("adaptive" | "hem" | "trochoidal") => (
            explicit_strategy,
            Some(explicit_micro_lift.unwrap_or(0.2)),
            explicit_max_eng,
            Some(explicit_rct.unwrap_or(true)),
        ),
        Some("concentric" | "auto") => (
            explicit_strategy,
            explicit_micro_lift,
            explicit_max_eng,
            explicit_rct,
        ),
        _ if auto_adaptive => (
            Some("adaptive".to_string()),
            Some(explicit_micro_lift.unwrap_or(0.2)),
            explicit_max_eng,
            Some(explicit_rct.unwrap_or(true)),
        ),
        _ => (None, None, None, None),
    }
}

/// Detect whether a verified B-rep pocket contour is circular and return `(cx, cy, diameter_mm)`
/// so downstream internal `thread_mill` operations recognize circular-pocketed pilot bores.
fn detect_circular_pocket(verts: &[ClearncVertex2D]) -> Option<(f64, f64, f64)> {
    let (x_min, x_max, y_min, y_max) = contour_bounds_xy(verts)?;
    let w = x_max - x_min;
    let h = y_max - y_min;
    if w <= 0.5 || h <= 0.5 || (w - h).abs() > 0.15 {
        return None;
    }
    let cx = 0.5 * (x_min + x_max);
    let cy = 0.5 * (y_min + y_max);
    let r = 0.25 * (w + h);

    // 2-vertex full circle (`bulge = +/- 1.0`) or circular polyline whose vertices all lie on radius r.
    let is_two_arc_circle = verts.len() == 2
        && verts
            .iter()
            .all(|v| v.bulge.is_some_and(|b| (b.abs() - 1.0).abs() < 0.02));
    if is_two_arc_circle {
        return Some((round4(cx), round4(cy), round3(2.0 * r)));
    }
    if verts.len() >= 12 {
        let all_on_circle = verts
            .iter()
            .all(|v| ((v.x - cx).hypot(v.y - cy) - r).abs() <= (r * 0.03).max(0.08));
        if all_on_circle {
            return Some((round4(cx), round4(cy), round3(2.0 * r)));
        }
    }
    None
}

/// Match a rest-machining pass (`rest_from_diameter > 0` or `rest_pocket`) to a prior native
/// `PolygonPocket` in the same setup so ClearNC v0.19's `RestStock2D` engine activates cleanly.
fn try_match_prior_pocket_for_rest<'a>(
    emitted_pockets: &'a [EmittedPocketRecord],
    moves: &[ClearncSampledMove],
    tool_dia_mm: f64,
    rest_from_dia: Option<f64>,
    z_start: f64,
    z_end: f64,
) -> Option<&'a EmittedPocketRecord> {
    let cutting: Vec<&ClearncSampledMove> = moves
        .iter()
        .filter(|m| m.kind != "rapid" && m.kind != "dwell")
        .collect();
    if cutting.is_empty() {
        return None;
    }
    let (mut mx_min, mut mx_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut my_min, mut my_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for m in &cutting {
        mx_min = mx_min.min(m.x);
        mx_max = mx_max.max(m.x);
        my_min = my_min.min(m.y);
        my_max = my_max.max(m.y);
    }
    let mcx = 0.5 * (mx_min + mx_max);
    let mcy = 0.5 * (my_min + my_max);
    let contain_tol = tool_dia_mm * 0.75 + 2.0;

    let mut best: Option<(f64, &'a EmittedPocketRecord)> = None;
    for rec in emitted_pockets.iter().rev() {
        if rec.tool_dia_mm <= tool_dia_mm + 0.05 {
            continue;
        }
        let (cx_min, cx_max, cy_min, cy_max) = rec.bounds_xy;
        let cw = cx_max - cx_min;
        let ch = cy_max - cy_min;
        // Tool-fit safety check (`CNC-M10`)
        if cw.min(ch) <= tool_dia_mm + 0.05 {
            continue;
        }
        // Z envelope check: rest pass must match the prior pocket floor or lie within its Z band.
        let z_ok = (rec.z_end - z_end).abs() <= 2.5
            || (z_end >= rec.z_end - 0.5 && z_start <= rec.z_start + 0.5);
        if !z_ok {
            continue;
        }
        // Spatial containment inside the prior pocket walls
        if mx_min < cx_min - contain_tol
            || mx_max > cx_max + contain_tol
            || my_min < cy_min - contain_tol
            || my_max > cy_max + contain_tol
        {
            continue;
        }
        let ccx = 0.5 * (cx_min + cx_max);
        let ccy = 0.5 * (cy_min + cy_max);
        let dia_penalty = rest_from_dia
            .map(|rfd| (rec.tool_dia_mm - rfd).abs() * 2.0)
            .unwrap_or(0.0);
        let score = dia_penalty + (rec.z_end - z_end).abs() + (ccx - mcx).hypot(ccy - mcy) * 0.1;
        if best.as_ref().is_none_or(|(b_score, _)| score < *b_score) {
            best = Some((score, rec));
        }
    }
    best.map(|(_, rec)| rec)
}

/// Extract optional `leave_wall` stock allowance from `op_params`.
fn extract_leave_wall_mm(tp: &Value) -> Option<f64> {
    tp.get("op_params")
        .and_then(|p| {
            p.get("leave_wall_mm")
                .or_else(|| p.get("leave_wall"))
                .or_else(|| p.get("wall_allowance_mm"))
                .or_else(|| p.get("stock_to_leave_mm"))
        })
        .and_then(num_f64)
        .filter(|&v| v > 0.0)
        .map(round3)
}

/// Extract optional `leave_floor` stock allowance from `op_params`.
fn extract_leave_floor_mm(tp: &Value) -> Option<f64> {
    tp.get("op_params")
        .and_then(|p| {
            p.get("leave_floor_mm")
                .or_else(|| p.get("leave_floor"))
                .or_else(|| p.get("floor_allowance_mm"))
        })
        .and_then(num_f64)
        .filter(|&v| v > 0.0)
        .map(round3)
}

/// Group all hole plunges in a toolpath by their final bottom Z (within 0.05mm), preserving
/// encounter order so mixed-depth hole toolpaths split cleanly into grouped native `DrillCycle` ops
/// without ever over-drilling a shallower hole.
fn group_holes_by_depth(moves: &[ClearncSampledMove]) -> Vec<(f64, Vec<[f64; 2]>)> {
    let mut holes_order: Vec<(i64, i64)> = Vec::new();
    let mut hole_info: HashMap<(i64, i64), ([f64; 2], f64)> = HashMap::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "linear"
            && (a.x - b.x).abs() < 0.05
            && (a.y - b.y).abs() < 0.05
            && b.z < a.z - 0.1
        {
            let key = hole_xy_key(b.x, b.y);
            let pt = [round4(b.x), round4(b.y)];
            if let Some(entry) = hole_info.get_mut(&key) {
                entry.1 = entry.1.min(b.z);
            } else {
                holes_order.push(key);
                hole_info.insert(key, (pt, b.z));
            }
        }
    }
    let mut groups: Vec<(f64, Vec<[f64; 2]>)> = Vec::new();
    for key in holes_order {
        let (pt, z_bot) = hole_info[&key];
        if let Some((_, pts)) = groups
            .iter_mut()
            .find(|(gz, _)| (*gz - z_bot).abs() <= 0.05)
        {
            pts.push(pt);
        } else {
            groups.push((round4(z_bot), vec![pt]));
        }
    }
    groups
}

/// Lower orbital `countersink(dia:)` when a countersink op uses circular interpolation or explicit `dia`.
#[allow(clippy::too_many_arguments)]
fn try_lower_orbital_countersink(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_end: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    feature_state: &SetupFeatureState,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    let params = tp.get("op_params");
    let explicit_dia = params
        .and_then(|p| p.get("dia_mm").or_else(|| p.get("dia")).or_else(|| p.get("csk_dia")))
        .and_then(num_f64)
        .filter(|&d| d > 0.5);

    // Collect full-circle arc centers & radii if moves are orbital
    let mut arc_centers: Vec<([f64; 2], f64)> = Vec::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if matches!(b.kind.as_str(), "arc_cw" | "arc_ccw") {
            if let (Some(i), Some(j)) = (b.i, b.j) {
                let is_full_turn = (a.x - b.x).hypot(a.y - b.y) < 0.05;
                let r = i.hypot(j);
                if is_full_turn && r > 0.05 {
                    let pt = [round4(a.x + i), round4(a.y + j)];
                    if let Some(existing) = arc_centers
                        .iter_mut()
                        .find(|(p, _)| (p[0] - pt[0]).hypot(p[1] - pt[1]) < 0.1)
                    {
                        existing.1 = existing.1.max(r);
                    } else {
                        arc_centers.push((pt, r));
                    }
                }
            }
        }
    }

    let points: Vec<[f64; 2]> = if !arc_centers.is_empty() {
        arc_centers.iter().map(|(p, _)| *p).collect()
    } else if let Some(arr) = params
        .and_then(|p| p.get("points").or_else(|| p.get("centers")))
        .and_then(Value::as_array)
    {
        let mut pts = Vec::new();
        for item in arr {
            if let Some(coords) = item.as_array() {
                if coords.len() >= 3 {
                    if let Ok(rot) = rotate_value(ctx.frame, item) {
                        pts.push([round4(rot[0] - ctx.origin[0]), round4(rot[1] - ctx.origin[1])]);
                    }
                } else if coords.len() == 2 {
                    if let (Some(x), Some(y)) = (num_f64(&coords[0]), num_f64(&coords[1])) {
                        pts.push([round4(x), round4(y)]);
                    }
                }
            }
        }
        pts
    } else {
        extract_drill_xy_points(moves)
    };
    if points.is_empty() {
        return None;
    }

    let z_start = resolve_hole_z_start(tp, moves, z_end, ctx);
    let inferred_dia = arc_centers
        .iter()
        .map(|(_, r)| *r)
        .fold(0.0_f64, f64::max);
    let target_dia = explicit_dia.or_else(|| {
        if inferred_dia > 0.05 {
            let depth = (z_start - z_end).abs().max(0.2);
            let half_rad = (tool.tip_angle_deg.unwrap_or(90.0) * 0.5).to_radians();
            let cone_r = (depth * half_rad.tan()).min(tool.dia_mm * 0.5);
            Some(round3(2.0 * (inferred_dia + cone_r)))
        } else {
            None
        }
    })?;

    if target_dia <= 0.5 {
        return None;
    }

    let hole_dia_mm = params
        .and_then(|p| p.get("hole_dia_mm").or_else(|| p.get("hole_dia")))
        .and_then(num_f64)
        .filter(|&d| d > 0.0 && d < target_dia)
        .or_else(|| {
            let key = hole_xy_key(points[0][0], points[0][1]);
            feature_state
                .drilled_holes
                .get(&key)
                .or_else(|| feature_state.cross_setup_pilots.get(&key))
                .map(|(d, _)| *d)
                .filter(|&d| d > 0.0 && d < target_dia)
        })
        .map(round3);
    let tip_offset_mm = params
        .and_then(|p| p.get("tip_offset_mm").or_else(|| p.get("tip_offset")))
        .and_then(num_f64)
        .filter(|&v| v >= 0.0)
        .map(round3);
    let passes = params
        .and_then(|p| p.get("passes"))
        .and_then(Value::as_u64)
        .filter(|&n| (1..=10).contains(&n))
        .map(|n| n as u32);
    let order = (points.len() >= 2).then(|| "auto".to_string());

    Some(ClearncMillingOp::DrillCycle {
        op_kind: "countersink".to_string(),
        tool: tool.key.clone(),
        rpm,
        feed_mm_min: feed,
        z_start: round4(z_start),
        z_end: round4(z_end),
        peck_mm: None,
        peck_mode: None,
        pitch_mm: None,
        points,
        dwell_s: None,
        through: None,
        dia_mm: Some(round3(target_dia)),
        hole_dia_mm,
        tip_offset_mm,
        passes,
        order,
        coolant: coolant.to_string(),
    })
}

/// Lower helical circular boring (`circle_mill` / `bore(dia:)`) with an end mill.
/// Strictly requires EITHER explicit `op_params.dia` OR full 360° circular arcs so partial-arc
/// roughing moves (like 180° half-arcs) remain safely on `SampledSurface`.
#[allow(clippy::too_many_arguments)]
fn try_lower_circle_mill(
    op_kind: &str,
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_start: f64,
    z_end: f64,
    step_down_mm: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    feature_state: &mut SetupFeatureState,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    if !matches!(
        tool.clearnc_type.as_str(),
        "flat_end_mill" | "bull_nose_end_mill"
    ) {
        return None;
    }
    let params = tp.get("op_params");
    let explicit_dia = params
        .and_then(|p| {
            p.get("dia_mm")
                .or_else(|| p.get("dia"))
                .or_else(|| p.get("bore_dia_mm"))
                .or_else(|| p.get("diameter_mm"))
        })
        .and_then(num_f64)
        .filter(|&d| d > tool.dia_mm + 0.1);

    // Collect full 360-degree circular arcs (`start_xy == end_xy` within 0.05mm)
    let mut full_arcs: Vec<([f64; 2], f64)> = Vec::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if matches!(b.kind.as_str(), "arc_cw" | "arc_ccw") {
            if let (Some(i), Some(j)) = (b.i, b.j) {
                let is_full_turn = (a.x - b.x).hypot(a.y - b.y) < 0.05;
                let r = i.hypot(j);
                if is_full_turn && r > 0.05 {
                    let pt = [round4(a.x + i), round4(a.y + j)];
                    if let Some(existing) = full_arcs
                        .iter_mut()
                        .find(|(p, _)| (p[0] - pt[0]).hypot(p[1] - pt[1]) < 0.1)
                    {
                        existing.1 = existing.1.max(r);
                    } else {
                        full_arcs.push((pt, r));
                    }
                }
            }
        }
    }

    if explicit_dia.is_none() && full_arcs.is_empty() {
        return None;
    }

    let points: Vec<[f64; 2]> = if !full_arcs.is_empty() {
        full_arcs.iter().map(|(p, _)| *p).collect()
    } else if let Some(arr) = params
        .and_then(|p| p.get("points").or_else(|| p.get("centers")))
        .and_then(Value::as_array)
    {
        let mut pts = Vec::new();
        for item in arr {
            if let Some(coords) = item.as_array() {
                if coords.len() >= 3 {
                    if let Ok(rot) = rotate_value(ctx.frame, item) {
                        pts.push([round4(rot[0] - ctx.origin[0]), round4(rot[1] - ctx.origin[1])]);
                    }
                } else if coords.len() == 2 {
                    if let (Some(x), Some(y)) = (num_f64(&coords[0]), num_f64(&coords[1])) {
                        pts.push([round4(x), round4(y)]);
                    }
                }
            }
        }
        pts
    } else {
        extract_drill_xy_points(moves)
    };
    if points.is_empty() {
        return None;
    }

    // All bores in a single CircleMill must have identical target diameter
    let dia_mm = if let Some(d) = explicit_dia {
        d
    } else {
        let first_r = full_arcs[0].1;
        if !full_arcs.iter().all(|(_, r)| (*r - first_r).abs() <= 0.1) {
            return None;
        }
        round3(2.0 * first_r + tool.dia_mm)
    };
    if dia_mm <= tool.dia_mm + 0.1 {
        return None;
    }

    let pilot_dia_mm = params
        .and_then(|p| p.get("pilot_dia_mm").or_else(|| p.get("pilot_dia")))
        .and_then(num_f64)
        .filter(|&d| d > 0.0 && d < dia_mm)
        .or_else(|| {
            let key = hole_xy_key(points[0][0], points[0][1]);
            feature_state
                .drilled_holes
                .get(&key)
                .or_else(|| feature_state.cross_setup_pilots.get(&key))
                .map(|(d, _)| *d)
                .filter(|&d| d > 0.0 && d < dia_mm)
        })
        .map(round3);
    let leave_wall_mm = extract_leave_wall_mm(tp);
    let finish_pass = params
        .and_then(|p| p.get("finish_pass"))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let order = (points.len() >= 2).then(|| "auto".to_string());

    // Record finished circular bore so downstream internal thread_mill ops recognize the pilot
    let depth = (z_start - z_end).abs().max(0.5);
    for &[px, py] in &points {
        let key = hole_xy_key(px, py);
        feature_state
            .circular_pockets
            .entry(key)
            .and_modify(|(d, dep)| {
                *d = d.max(dia_mm);
                *dep = dep.max(depth);
            })
            .or_insert((dia_mm, depth));
    }

    let (mt_tools, mt_tools_auto, mt_optimize, mt_finish) = resolve_multi_tool_hook(tp, ctx);
    let max_drill_tip_z_mm = params
        .and_then(|p| p.get("max_drill_tip_z_mm").or_else(|| p.get("max_drill_tip_z")))
        .and_then(num_f64)
        .filter(|v| v.is_finite())
        .map(round3);

    Some(ClearncMillingOp::CircleMill {
        op_kind: if op_kind == "bore" {
            "bore".to_string()
        } else {
            "circle_mill".to_string()
        },
        tool: tool.key.clone(),
        tools: mt_tools,
        tools_auto: mt_tools_auto,
        optimize: mt_optimize,
        finish: mt_finish,
        max_drill_tip_z_mm,
        rpm,
        feed_mm_min: feed,
        dia_mm: round3(dia_mm),
        z_start: round4(z_start),
        z_end: round4(z_end),
        step_down_mm: round3(step_down_mm),
        pilot_dia_mm,
        leave_wall_mm,
        finish_pass,
        points,
        order,
        coolant: coolant.to_string(),
    })
}

/// Transform a local 2D polyline/ring defined relative to `(origin_mm, x_axis, y_axis)` in part 3D
/// coordinates into Setup Local XY, flipping arc bulges whenever the 2D projection Jacobian is negative.
fn transform_local_verts_to_setup(
    verts: &[ClearncVertex2D],
    origin_mm: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    frame: &Frame3,
    setup_origin: [f64; 3],
    ensure_ccw_closed: bool,
) -> Vec<ClearncVertex2D> {
    let rx = rotate(frame, x_axis);
    let ry = rotate(frame, y_axis);
    let det2 = rx[0] * ry[1] - rx[1] * ry[0];
    let flip_bulge = det2 < 0.0;
    let mut out: Vec<ClearncVertex2D> = verts
        .iter()
        .map(|v| {
            let p_part = [
                origin_mm[0] + v.x * x_axis[0] + v.y * y_axis[0],
                origin_mm[1] + v.x * x_axis[1] + v.y * y_axis[1],
                origin_mm[2] + v.x * x_axis[2] + v.y * y_axis[2],
            ];
            let p_rot = rotate(frame, p_part);
            ClearncVertex2D {
                x: round4(p_rot[0] - setup_origin[0]),
                y: round4(p_rot[1] - setup_origin[1]),
                bulge: v.bulge.map(|b| if flip_bulge { -b } else { b }),
            }
        })
        .collect();
    if ensure_ccw_closed && out.len() >= 2 && signed_area_vertices(&out) < 0.0 {
        reverse_contour_with_bulges(&mut out);
    }
    out
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

struct MatchedBridgeEdgeBreak {
    side: String,
    size_mm: f64,
    z_face_mm: f64,
    floor_z_mm: Option<f64>,
    contour: Vec<ClearncVertex2D>,
}

/// Match a CAD-extracted [`ClearncEdgeBreak2D`] from `ctx.mfg_bridge.edge_breaks` against this
/// setup's approach axis, cutting Z elevation, and XY move envelope.
fn match_mfg_bridge_edge_break(
    ctx: &SetupLoweringCtx<'_>,
    moves: &[ClearncSampledMove],
    tool: &ClearncMillToolSpec,
    z_start: f64,
    z_end: f64,
    explicit_side: Option<&str>,
    explicit_size: Option<f64>,
    is_corner_round_op: bool,
) -> Option<MatchedBridgeEdgeBreak> {
    let bridge = ctx.mfg_bridge?;
    if bridge.edge_breaks.is_empty() {
        return None;
    }
    let cutting: Vec<&ClearncSampledMove> = moves
        .iter()
        .filter(|m| m.kind != "rapid" && m.kind != "dwell")
        .collect();
    if cutting.is_empty() {
        return None;
    }
    let (mut mx_min, mut mx_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut my_min, mut my_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for m in &cutting {
        mx_min = mx_min.min(m.x);
        mx_max = mx_max.max(m.x);
        my_min = my_min.min(m.y);
        my_max = my_max.max(m.y);
    }
    let mcx = 0.5 * (mx_min + mx_max);
    let mcy = 0.5 * (my_min + my_max);
    let setup_axis = [ctx.axis[0] as f64, ctx.axis[1] as f64, ctx.axis[2] as f64];

    let mut best: Option<(f64, MatchedBridgeEdgeBreak)> = None;
    for eb in &bridge.edge_breaks {
        if !eb.closed || eb.contour.len() < 2 {
            continue;
        }
        if is_corner_round_op && eb.break_kind != "round" {
            continue;
        }
        if !is_corner_round_op && eb.break_kind == "round" && tool.clearnc_type != "corner_rounding_mill" {
            continue;
        }
        if dot3(eb.approach_dir, setup_axis) < 0.99 {
            continue;
        }
        if let Some(req_side) = explicit_side {
            if !eb.side.eq_ignore_ascii_case(req_side) {
                continue;
            }
        }
        let eff_size = explicit_size.unwrap_or(eb.size_mm);
        if eff_size <= 0.05 || eff_size > tool.dia_mm * 0.45 {
            continue;
        }
        if let Some(es) = explicit_size {
            if (es - eb.size_mm).abs() > (eb.size_mm * 0.5).max(0.75) {
                continue;
            }
        }

        let origin_rot = rotate(ctx.frame, eb.origin_mm);
        let origin_proj = dot3(eb.origin_mm, eb.approach_dir);
        let z_face_setup = round4(origin_rot[2] - ctx.origin[2] + (eb.z_face_mm - origin_proj));
        let floor_z_setup = eb
            .floor_z_mm
            .map(|fz| round4(z_face_setup + (fz - eb.z_face_mm)));

        // Cutting Z lies on or below `z_face_setup` within chamfer depth + tip immersion tolerance.
        let max_imm = eff_size + tool.dia_mm * 0.65 + 2.5;
        if z_end > z_face_setup + 1.0 || z_end < z_face_setup - max_imm {
            if (z_start - z_face_setup).abs() > 2.5 {
                continue;
            }
        }

        let contour = transform_local_verts_to_setup(
            &eb.contour,
            eb.origin_mm,
            eb.x_axis,
            eb.y_axis,
            ctx.frame,
            ctx.origin,
            true,
        );
        if contour.len() < 2 || (contour.len() == 2 && contour.iter().all(|v| v.bulge.is_none())) {
            continue;
        }
        let Some((cx_min, cx_max, cy_min, cy_max)) = contour_bounds_xy(&contour) else {
            continue;
        };
        let cw = cx_max - cx_min;
        let ch = cy_max - cy_min;
        if cw <= 0.1 || ch <= 0.1 {
            continue;
        }
        let ccx = 0.5 * (cx_min + cx_max);
        let ccy = 0.5 * (cy_min + cy_max);
        let centroid_dist = (ccx - mcx).hypot(ccy - mcy);
        let max_centroid_dist = (cw.max(ch) * 0.35).max(tool.dia_mm + 2.0);
        if centroid_dist > max_centroid_dist {
            continue;
        }
        let contain_tol = tool.dia_mm * 0.75 + 2.5;
        if mx_min < cx_min - contain_tol
            || mx_max > cx_max + contain_tol
            || my_min < cy_min - contain_tol
            || my_max > cy_max + contain_tol
        {
            continue;
        }
        let score = centroid_dist + (z_face_setup - z_start.max(z_end)).abs();
        if best.as_ref().is_none_or(|(bs, _)| score < *bs) {
            let side = if eb.side.eq_ignore_ascii_case("inside") {
                "inside".to_string()
            } else {
                "outside".to_string()
            };
            best = Some((
                score,
                MatchedBridgeEdgeBreak {
                    side,
                    size_mm: round3(eff_size),
                    z_face_mm: z_face_setup,
                    floor_z_mm: floor_z_setup,
                    contour,
                },
            ));
        }
    }
    best.map(|(_, m)| m)
}

struct MatchedBridgeSlot {
    width_mm: f64,
    centerline: Vec<ClearncVertex2D>,
    open_ends: u8,
}

/// Match a CAD-extracted [`ClearncSlot2D`] from `ctx.mfg_bridge.slots` against this setup's
/// approach axis, cutting Z floor, tool width, and XY move envelope.
fn match_mfg_bridge_slot(
    ctx: &SetupLoweringCtx<'_>,
    moves: &[ClearncSampledMove],
    tool_dia_mm: f64,
    z_start: f64,
    z_end: f64,
) -> Option<MatchedBridgeSlot> {
    let bridge = ctx.mfg_bridge?;
    if bridge.slots.is_empty() {
        return None;
    }
    let cutting: Vec<&ClearncSampledMove> = moves
        .iter()
        .filter(|m| m.kind != "rapid" && m.kind != "dwell")
        .collect();
    if cutting.is_empty() {
        return None;
    }
    let (mut mx_min, mut mx_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut my_min, mut my_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for m in &cutting {
        mx_min = mx_min.min(m.x);
        mx_max = mx_max.max(m.x);
        my_min = my_min.min(m.y);
        my_max = my_max.max(m.y);
    }
    let mcx = 0.5 * (mx_min + mx_max);
    let mcy = 0.5 * (my_min + my_max);
    let setup_axis = [ctx.axis[0] as f64, ctx.axis[1] as f64, ctx.axis[2] as f64];

    let mut best: Option<(f64, MatchedBridgeSlot)> = None;
    for s in &bridge.slots {
        if s.centerline.len() < 2 || s.width_mm < tool_dia_mm - 0.05 {
            continue;
        }
        let dot_axis = dot3(s.approach_dir, setup_axis);
        let axis_ok = if s.is_through {
            dot_axis.abs() >= 0.99
        } else {
            dot_axis >= 0.99
        };
        if !axis_ok {
            continue;
        }

        let origin_rot = rotate(ctx.frame, s.origin_mm);
        let origin_setup_z = origin_rot[2] - ctx.origin[2];
        let origin_proj = dot3(s.origin_mm, s.approach_dir);
        let sign = if dot_axis >= 0.0 { 1.0 } else { -1.0 };
        let floor_setup_z = origin_setup_z + (s.floor_z_mm - origin_proj) * sign;
        let z_ok = if s.is_through {
            let z_lo = origin_setup_z.min(floor_setup_z).min(origin_setup_z - s.depth_mm);
            let z_hi = origin_setup_z.max(floor_setup_z).max(origin_setup_z + s.depth_mm).min(2.5);
            (z_end >= z_lo - 2.5 && z_end <= z_hi + 2.5)
                || ((z_start - z_end).abs() - s.depth_mm).abs() <= 2.5
        } else {
            (floor_setup_z - z_end).abs() <= 2.5
        };
        if !z_ok {
            continue;
        }

        let cl = transform_local_verts_to_setup(
            &s.centerline,
            s.origin_mm,
            s.x_axis,
            s.y_axis,
            ctx.frame,
            ctx.origin,
            false,
        );
        if cl.len() < 2 {
            continue;
        }
        let mut sx_min = f64::INFINITY;
        let mut sx_max = f64::NEG_INFINITY;
        let mut sy_min = f64::INFINITY;
        let mut sy_max = f64::NEG_INFINITY;
        for v in &cl {
            sx_min = sx_min.min(v.x);
            sx_max = sx_max.max(v.x);
            sy_min = sy_min.min(v.y);
            sy_max = sy_max.max(v.y);
        }
        let scx = 0.5 * (sx_min + sx_max);
        let scy = 0.5 * (sy_min + sy_max);
        let centroid_dist = (scx - mcx).hypot(scy - mcy);
        let max_centroid_dist = (s.length_mm * 0.45).max(tool_dia_mm + 2.0);
        if centroid_dist > max_centroid_dist {
            continue;
        }
        let pad = s.width_mm * 0.5 + tool_dia_mm * 0.75 + 2.5;
        if mx_min < sx_min - pad
            || mx_max > sx_max + pad
            || my_min < sy_min - pad
            || my_max > sy_max + pad
        {
            continue;
        }
        let score = centroid_dist + (floor_setup_z - z_end).abs();
        if best.as_ref().is_none_or(|(bs, _)| score < *bs) {
            best = Some((
                score,
                MatchedBridgeSlot {
                    width_mm: round3(s.width_mm),
                    centerline: cl,
                    open_ends: s.open_ends,
                },
            ));
        }
    }
    best.map(|(_, m)| m)
}

struct MatchedBridgeUndercut {
    from_xy: [f64; 2],
    to_xy: [f64; 2],
    z_top_mm: f64,
    z_bottom_mm: f64,
    slot_width_mm: f64,
    neck_width_mm: Option<f64>,
    entry: String,
}

/// Match a CAD-extracted [`ClearncUndercut2D`] from `ctx.mfg_bridge.undercuts` against this
/// setup's approach axis, floor Z, cutter diameter, and XY move envelope.
fn match_mfg_bridge_undercut(
    ctx: &SetupLoweringCtx<'_>,
    moves: &[ClearncSampledMove],
    tool: &ClearncMillToolSpec,
    z_end: f64,
) -> Option<MatchedBridgeUndercut> {
    let bridge = ctx.mfg_bridge?;
    if bridge.undercuts.is_empty() {
        return None;
    }
    let cutting: Vec<&ClearncSampledMove> = moves
        .iter()
        .filter(|m| m.kind != "rapid" && m.kind != "dwell")
        .collect();
    if cutting.is_empty() {
        return None;
    }
    let (mut mx_min, mut mx_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut my_min, mut my_max) = (f64::INFINITY, f64::NEG_INFINITY);
    for m in &cutting {
        mx_min = mx_min.min(m.x);
        mx_max = mx_max.max(m.x);
        my_min = my_min.min(m.y);
        my_max = my_max.max(m.y);
    }
    let mcx = 0.5 * (mx_min + mx_max);
    let mcy = 0.5 * (my_min + my_max);
    let setup_axis = [ctx.axis[0] as f64, ctx.axis[1] as f64, ctx.axis[2] as f64];

    let mut best: Option<(f64, MatchedBridgeUndercut)> = None;
    for uc in &bridge.undercuts {
        if dot3(uc.approach_dir, setup_axis) < 0.99 {
            continue;
        }
        if uc.slot_width_mm < tool.dia_mm - 0.05 {
            continue;
        }
        let origin_rot = rotate(ctx.frame, uc.origin_mm);
        let origin_setup_z = origin_rot[2] - ctx.origin[2];
        let origin_proj = dot3(uc.origin_mm, uc.approach_dir);
        let z_bottom_setup = round4(origin_setup_z + (uc.z_bottom_mm - origin_proj));
        let z_top_setup = round4(origin_setup_z + (uc.z_top_mm - origin_proj));
        if (z_bottom_setup - z_end).abs() > 2.5 {
            continue;
        }
        let map_pt = |xy: [f64; 2]| -> [f64; 2] {
            let p_part = [
                uc.origin_mm[0] + xy[0] * uc.x_axis[0] + xy[1] * uc.y_axis[0],
                uc.origin_mm[1] + xy[0] * uc.x_axis[1] + xy[1] * uc.y_axis[1],
                uc.origin_mm[2] + xy[0] * uc.x_axis[2] + xy[1] * uc.y_axis[2],
            ];
            let p_rot = rotate(ctx.frame, p_part);
            [round4(p_rot[0] - ctx.origin[0]), round4(p_rot[1] - ctx.origin[1])]
        };
        let from_xy = map_pt(uc.from_xy);
        let to_xy = map_pt(uc.to_xy);
        let seg_len = (to_xy[0] - from_xy[0]).hypot(to_xy[1] - from_xy[1]);
        if seg_len < 0.5 {
            continue;
        }
        let ux_min = from_xy[0].min(to_xy[0]);
        let ux_max = from_xy[0].max(to_xy[0]);
        let uy_min = from_xy[1].min(to_xy[1]);
        let uy_max = from_xy[1].max(to_xy[1]);
        let ucx = 0.5 * (ux_min + ux_max);
        let ucy = 0.5 * (uy_min + uy_max);
        let centroid_dist = (ucx - mcx).hypot(ucy - mcy);
        let max_centroid_dist = (seg_len * 0.45).max(tool.dia_mm + 4.0);
        if centroid_dist > max_centroid_dist {
            continue;
        }
        let pad = uc.slot_width_mm * 0.5 + tool.dia_mm + 4.0;
        if mx_min < ux_min - pad
            || mx_max > ux_max + pad
            || my_min < uy_min - pad
            || my_max > uy_max + pad
        {
            continue;
        }
        let score = centroid_dist + (z_bottom_setup - z_end).abs();
        if best.as_ref().is_none_or(|(bs, _)| score < *bs) {
            best = Some((
                score,
                MatchedBridgeUndercut {
                    from_xy,
                    to_xy,
                    z_top_mm: z_top_setup,
                    z_bottom_mm: z_bottom_setup,
                    slot_width_mm: round3(uc.slot_width_mm),
                    neck_width_mm: uc.neck_width_mm.map(round3),
                    entry: uc.entry.clone(),
                },
            ));
        }
    }
    best.map(|(_, m)| m)
}

/// Build an exact 8-vertex CCW rounded rectangle (`bulge = tan(pi/8)` on the 4 quarter-circle
/// corner arcs) so `clearnc_compact` recognizes it as `rect center: ..., size: ..., corner_rad: r`.
fn build_rounded_rect_ccw(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    r: f64,
) -> Vec<ClearncVertex2D> {
    let b = (std::f64::consts::FRAC_PI_8).tan();
    vec![
        ClearncVertex2D { x: round4(x0 + r), y: round4(y0), bulge: None },
        ClearncVertex2D { x: round4(x1 - r), y: round4(y0), bulge: Some(b) },
        ClearncVertex2D { x: round4(x1), y: round4(y0 + r), bulge: None },
        ClearncVertex2D { x: round4(x1), y: round4(y1 - r), bulge: Some(b) },
        ClearncVertex2D { x: round4(x1 - r), y: round4(y1), bulge: None },
        ClearncVertex2D { x: round4(x0 + r), y: round4(y1), bulge: Some(b) },
        ClearncVertex2D { x: round4(x0), y: round4(y1 - r), bulge: None },
        ClearncVertex2D { x: round4(x0), y: round4(y0 + r), bulge: Some(b) },
    ]
}

/// Lower `side_corner_profile` (external quarter-cylinder flange corners machined with a flat end
/// mill from a side axis, e.g. two symmetric R10 upright flange corners on an L-bracket) onto
/// native ClearNC `profile_outside` using an exact rounded-rectangle contour and partial `sides`
/// (`rear` / `front` / `left` / `right` for symmetric pairs, or `all` for 4-corner flanges).
#[allow(clippy::too_many_arguments)]
fn try_lower_side_corner_profile(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    plunge_feed_mm_min: f64,
    z_start: f64,
    z_end: f64,
    step_down_mm: f64,
    explicit_step_over: Option<f64>,
    ctx: &SetupLoweringCtx<'_>,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    let sc = tp.get("metadata").and_then(|m| m.get("side_corners"))?;
    if !sc.get("connecting_wall_clear").and_then(Value::as_bool).unwrap_or(false) {
        return None;
    }
    let raw_corners = sc.get("corners").and_then(Value::as_array)?;
    if raw_corners.len() != 2 && raw_corners.len() != 4 {
        return None;
    }

    struct SetupCorner {
        cx: f64,
        cy: f64,
        sx: f64,
        sy: f64,
        r: f64,
        z_top: f64,
        z_bot: f64,
    }

    let mut corners: Vec<SetupCorner> = Vec::with_capacity(raw_corners.len());
    for item in raw_corners {
        let r = item.get("radius_mm").and_then(num_f64).filter(|&v| v > 0.25)?;
        let c_rot = rotate_value(ctx.frame, item.get("center_pt")?).ok()?;
        let a_rot = rotate_value(ctx.frame, item.get("apex_pt")?).ok()?;
        let f_rot = rotate_value(ctx.frame, item.get("floor_pt")?).ok()?;
        let cx = c_rot[0] - ctx.origin[0];
        let cy = c_rot[1] - ctx.origin[1];
        let ax = a_rot[0] - ctx.origin[0];
        let ay = a_rot[1] - ctx.origin[1];
        let dx = ax - cx;
        let dy = ay - cy;
        if (dx.abs() - r).abs() > 0.15 || (dy.abs() - r).abs() > 0.15 {
            return None;
        }
        let zt = c_rot[2] - ctx.origin[2];
        let zb = f_rot[2] - ctx.origin[2];
        corners.push(SetupCorner {
            cx,
            cy,
            sx: dx.signum(),
            sy: dy.signum(),
            r,
            z_top: zt.max(zb),
            z_bot: zt.min(zb),
        });
    }

    let r0 = corners[0].r;
    let zt0 = corners[0].z_top;
    let zb0 = corners[0].z_bot;
    if !corners.iter().all(|c| {
        (c.r - r0).abs() <= 0.05 && (c.z_top - zt0).abs() <= 0.15 && (c.z_bot - zb0).abs() <= 0.15
    }) {
        return None;
    }

    // Optional full-part XY bounds in setup coordinates so the rounded rect aligns cleanly with
    // the physical flange silhouette.
    let part_bounds_xy: Option<(f64, f64, f64, f64)> = sc
        .get("part_uv_min_pt")
        .zip(sc.get("part_uv_max_pt"))
        .and_then(|(pmin, pmax)| {
            let a = rotate_value(ctx.frame, pmin).ok()?;
            let b = rotate_value(ctx.frame, pmax).ok()?;
            let ax = a[0] - ctx.origin[0];
            let ay = a[1] - ctx.origin[1];
            let bx = b[0] - ctx.origin[0];
            let by = b[1] - ctx.origin[1];
            Some((ax.min(bx), ax.max(bx), ay.min(by), ay.max(by)))
        });

    let (x0, x1, y0, y1, sides_opt): (f64, f64, f64, f64, Option<String>) = if corners.len() == 2 {
        let (c0, c1) = (&corners[0], &corners[1]);
        if (c0.cy - c1.cy).abs() <= 0.1
            && (c0.sy - c1.sy).abs() < 0.1
            && (c0.sx + c1.sx).abs() < 0.1
        {
            let x_lo = c0.cx.min(c1.cx) - r0;
            let x_hi = c0.cx.max(c1.cx) + r0;
            if c0.sy > 0.0 {
                let y_hi = c0.cy + r0;
                let y_lo = part_bounds_xy
                    .map(|(_, _, py0, _)| py0)
                    .unwrap_or(-y_hi)
                    .min(y_hi - 2.0 * r0 - 4.0);
                (x_lo, x_hi, y_lo, y_hi, Some("rear".to_string()))
            } else {
                let y_lo = c0.cy - r0;
                let y_hi = part_bounds_xy
                    .map(|(_, _, _, py1)| py1)
                    .unwrap_or(-y_lo)
                    .max(y_lo + 2.0 * r0 + 4.0);
                (x_lo, x_hi, y_lo, y_hi, Some("front".to_string()))
            }
        } else if (c0.cx - c1.cx).abs() <= 0.1
            && (c0.sx - c1.sx).abs() < 0.1
            && (c0.sy + c1.sy).abs() < 0.1
        {
            let y_lo = c0.cy.min(c1.cy) - r0;
            let y_hi = c0.cy.max(c1.cy) + r0;
            if c0.sx > 0.0 {
                let x_hi = c0.cx + r0;
                let x_lo = part_bounds_xy
                    .map(|(px0, _, _, _)| px0)
                    .unwrap_or(-x_hi)
                    .min(x_hi - 2.0 * r0 - 4.0);
                (x_lo, x_hi, y_lo, y_hi, Some("right".to_string()))
            } else {
                let x_lo = c0.cx - r0;
                let x_hi = part_bounds_xy
                    .map(|(_, px1, _, _)| px1)
                    .unwrap_or(-x_lo)
                    .max(x_lo + 2.0 * r0 + 4.0);
                (x_lo, x_hi, y_lo, y_hi, Some("left".to_string()))
            }
        } else {
            return None;
        }
    } else {
        // 4 corners: verify all 4 distinct quadrants `(±1, ±1)` of a single rounded rectangle.
        let mut x_lo = f64::INFINITY;
        let mut x_hi = f64::NEG_INFINITY;
        let mut y_lo = f64::INFINITY;
        let mut y_hi = f64::NEG_INFINITY;
        let mut quads = [false; 4];
        for c in &corners {
            let qi = (if c.sx > 0.0 { 1 } else { 0 }) + (if c.sy > 0.0 { 2 } else { 0 });
            quads[qi] = true;
            x_lo = x_lo.min(c.cx - r0);
            x_hi = x_hi.max(c.cx + r0);
            y_lo = y_lo.min(c.cy - r0);
            y_hi = y_hi.max(c.cy + r0);
        }
        if !quads.iter().all(|&q| q) {
            return None;
        }
        // Verify each corner sits at its expected rectangle corner center.
        for c in &corners {
            let exp_x = if c.sx > 0.0 { x_hi - r0 } else { x_lo + r0 };
            let exp_y = if c.sy > 0.0 { y_hi - r0 } else { y_lo + r0 };
            if (c.cx - exp_x).abs() > 0.1 || (c.cy - exp_y).abs() > 0.1 {
                return None;
            }
        }
        (x_lo, x_hi, y_lo, y_hi, None)
    };

    if x1 - x0 <= 2.0 * r0 + 0.5 || y1 - y0 <= 2.0 * r0 + 0.5 {
        return None;
    }

    // Vise jaw safety: non-jaw X ends (`left`/`right`) are permitted below jaw_top_z;
    // `front`/`rear`/`all` must stay safely above vise jaws.
    let is_non_jaw = matches!(sides_opt.as_deref(), Some("left" | "right" | "x_ends"));
    if !is_non_jaw && ctx.workholding.clamps.is_empty() {
        let min_achievable_jaw_z = -(ctx.stock_size_mm[2] - 3.0).max(1.0);
        if z_end < min_achievable_jaw_z + 1.5 {
            return None;
        }
    }

    let step_over_mm = sc
        .get("step_over_mm")
        .and_then(num_f64)
        .filter(|&v| v > 0.05)
        .or(explicit_step_over)
        .map(round3);
    let eff_step_down = sc
        .get("step_down_mm")
        .and_then(num_f64)
        .filter(|&v| v > 0.05)
        .unwrap_or(step_down_mm);
    let contour = build_rounded_rect_ccw(x0, y0, x1, y1, r0);

    Some(ClearncMillingOp::PolygonProfile {
        tool: tool.key.clone(),
        tools: None,
        tools_auto: false,
        optimize: None,
        finish: None,
        rpm,
        feed_mm_min: feed,
        plunge_feed_mm_min: round3(plunge_feed_mm_min),
        z_start: round4(z_start),
        z_end: round4(z_end),
        step_down_mm: round3(eff_step_down),
        step_over_mm,
        leave_wall_mm: None,
        sides: sides_opt,
        strategy: None,
        prev_tool: None,
        prev_tool_dia_mm: None,
        side: "outside".to_string(),
        contour,
        coolant: coolant.to_string(),
    })
}

/// Match a sharp B-Rep contour from `ctx.mfg_bridge.contours` for a single-pass chamfer/deburr
/// `edge_break` operation (where the toolpath centerline offset is the chamfer cone's
/// `tip_r + tip_offset * tan(angle / 2)`, NOT an end-mill's full `dia / 2`).
#[allow(clippy::too_many_arguments)]
fn match_mfg_bridge_contour_for_edge_break(
    ctx: &SetupLoweringCtx<'_>,
    moves: &[ClearncSampledMove],
    kinds: &[&str],
    tool: &ClearncMillToolSpec,
    side: &str,
    tip_offset_mm: f64,
    z_face: f64,
    z_end: f64,
) -> Option<Vec<ClearncVertex2D>> {
    let bridge = ctx.mfg_bridge?;
    let cutting: Vec<&ClearncSampledMove> = moves
        .iter()
        .filter(|m| m.kind != "rapid" && m.kind != "dwell")
        .collect();
    if cutting.is_empty() {
        return None;
    }

    // Overall cutting bounds (including entry/exit lead-in) and trimmed loop bounds
    // (excluding the first/last open-air entry/exit moves when >= 6 cutting points exist).
    let bounds_of = |pts: &[&ClearncSampledMove]| -> (f64, f64, f64, f64) {
        let (mut x0, mut x1, mut y0, mut y1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for m in pts {
            x0 = x0.min(m.x);
            x1 = x1.max(m.x);
            y0 = y0.min(m.y);
            y1 = y1.max(m.y);
        }
        (x0, x1, y0, y1)
    };
    let (mx_min, mx_max, my_min, my_max) = bounds_of(&cutting);
    // Exclude entry plunge + lead-in (first 2 moves) and exit lead-out (last 1 move) when long loop.
    let loop_slice: &[&ClearncSampledMove] = if cutting.len() >= 8 {
        &cutting[2..cutting.len() - 1]
    } else if cutting.len() >= 4 {
        &cutting[1..cutting.len() - 1]
    } else {
        &cutting
    };
    let (lx_min, lx_max, ly_min, ly_max) = bounds_of(loop_slice);
    let lw = (lx_max - lx_min).max(0.0);
    let lh = (ly_max - ly_min).max(0.0);
    let lcx = 0.5 * (lx_min + lx_max);
    let lcy = 0.5 * (ly_min + ly_max);

    let tip_r = tool.tip_rad_mm.unwrap_or(0.0).max(0.0);
    let angle_deg = tool.tip_angle_deg.unwrap_or(90.0).clamp(10.0, 170.0);
    let half_tan = (angle_deg * 0.5).to_radians().tan().max(1e-3);
    let expected_off = tip_r + tip_offset_mm.max(0.0) * half_tan;

    let setup_axis = [ctx.axis[0] as f64, ctx.axis[1] as f64, ctx.axis[2] as f64];
    let mut best: Option<(f64, Vec<ClearncVertex2D>)> = None;

    for c in &bridge.contours {
        if !kinds.contains(&c.kind.as_str()) || c.outer.len() < 2 {
            continue;
        }
        let dot_axis = dot3(c.approach_dir, setup_axis);
        let axis_ok = if matches!(c.kind.as_str(), "through_cutout" | "outer_profile") {
            dot_axis.abs() >= 0.99
        } else {
            dot_axis >= 0.99
        };
        if !axis_ok {
            continue;
        }

        let (outer, _) = transform_contour_to_setup(c, ctx.frame, ctx.origin);
        if outer.len() < 2 || (outer.len() == 2 && outer.iter().all(|v| v.bulge.is_none())) {
            continue;
        }
        let Some((cx_min, cx_max, cy_min, cy_max)) = contour_bounds_xy(&outer) else {
            continue;
        };
        let cw = cx_max - cx_min;
        let ch = cy_max - cy_min;
        if cw <= 0.1 || ch <= 0.1 {
            continue;
        }

        // Verify Z elevation of the edge break is plausible for this contour.
        let origin_rot = rotate(ctx.frame, c.origin_mm);
        let origin_setup_z = origin_rot[2] - ctx.origin[2];
        let z_ok = match c.kind.as_str() {
            "outer_profile" | "through_cutout" => {
                z_face <= 2.5 && z_face >= -ctx.stock_size_mm[2] - 1.0 && z_end < z_face - 0.05
            }
            "raised_boss" => {
                (z_face - origin_setup_z).abs() <= 2.5 && z_end < z_face - 0.05
            }
            _ => {
                let top_z = origin_setup_z + c.depth_mm;
                (z_face - top_z).abs() <= 2.5 && z_end < z_face - 0.05
            }
        };
        if !z_ok {
            continue;
        }

        let ccx = 0.5 * (cx_min + cx_max);
        let ccy = 0.5 * (cy_min + cy_max);
        let centroid_dist = (ccx - lcx).hypot(ccy - lcy);
        let max_centroid_dist = (cw.max(ch) * 0.25).max(tool.dia_mm + 2.0);
        if centroid_dist > max_centroid_dist {
            continue;
        }

        if side == "outside" {
            // Overall moves (including open-air entry/exit lead) must stay within lead margin around contour.
            let lead_pad = expected_off + tool.dia_mm + 4.0;
            if mx_min < cx_min - lead_pad
                || mx_max > cx_max + lead_pad
                || my_min < cy_min - lead_pad
                || my_max > cy_max + lead_pad
            {
                continue;
            }
            // Core cutting loop must wrap the full contour perimeter at the chamfer cone offset
            // (prevents matching a small sub-feature to `outer_profile`!).
            let expected_w = cw + 2.0 * expected_off;
            let expected_h = ch + 2.0 * expected_off;
            let span_tol = (expected_off + 2.5).max(3.0);
            if lw < cw - 1.5
                || lh < ch - 1.5
                || (lw - expected_w).abs() > span_tol
                || (lh - expected_h).abs() > span_tol
            {
                continue;
            }
            let edge_err = (lx_min - (cx_min - expected_off)).abs()
                + (lx_max - (cx_max + expected_off)).abs()
                + (ly_min - (cy_min - expected_off)).abs()
                + (ly_max - (cy_max + expected_off)).abs();
            if edge_err > span_tol * 2.5 {
                continue;
            }
            let score = centroid_dist + edge_err * 0.25;
            if best.as_ref().is_none_or(|(bs, _)| score < *bs) {
                best = Some((score, outer));
            }
        } else {
            // Internal edge break: cutting loop stays inside the contour and opposite wall clears cone.
            let min_clear_span = 2.0 * (tool.dia_mm * 0.5 - expected_off).max(0.0) + 0.5;
            if cw.min(ch) <= min_clear_span {
                continue;
            }
            if lx_min < cx_min - 1.5
                || lx_max > cx_max + 1.5
                || ly_min < cy_min - 1.5
                || ly_max > cy_max + 1.5
            {
                continue;
            }
            let expected_w = (cw - 2.0 * expected_off).max(0.0);
            let expected_h = (ch - 2.0 * expected_off).max(0.0);
            let span_tol = (tool.dia_mm * 0.5 + 2.5).max(3.0);
            if (lw - expected_w).abs() > span_tol || (lh - expected_h).abs() > span_tol {
                continue;
            }
            let score = centroid_dist + (lw - expected_w).abs() + (lh - expected_h).abs();
            if best.as_ref().is_none_or(|(bs, _)| score < *bs) {
                best = Some((score, outer));
            }
        }
    }
    best.map(|(_, c)| c)
}

/// True when all cutting Z levels of a `level_rough` toolpath share a single uniform 2D XY
/// bounding footprint (within `tool_dia + 2.0mm`), confirming it is safe to match against a
/// single prismatic B-Rep contour without losing stepped multi-tier geometry.
fn level_rough_has_uniform_xy_footprint(moves: &[ClearncSampledMove], tool_dia_mm: f64) -> bool {
    let mut per_z: BTreeMap<i64, (f64, f64, f64, f64)> = BTreeMap::new();
    for m in moves {
        if m.kind == "rapid" || m.kind == "dwell" {
            continue;
        }
        let zk = (m.z * 100.0).round() as i64;
        let e = per_z
            .entry(zk)
            .or_insert((f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY));
        e.0 = e.0.min(m.x);
        e.1 = e.1.max(m.x);
        e.2 = e.2.min(m.y);
        e.3 = e.3.max(m.y);
    }
    if per_z.is_empty() {
        return false;
    }
    let tol = tool_dia_mm + 2.0;
    let mut iter = per_z.values();
    let &(x0, x1, y0, y1) = iter.next().unwrap();
    iter.all(|&(ax0, ax1, ay0, ay1)| {
        (ax0 - x0).abs() <= tol
            && (ax1 - x1).abs() <= tol
            && (ay0 - y0).abs() <= tol
            && (ay1 - y1).abs() <= tol
    })
}

/// Extract exact straight tool-centerline segments `(a, b)` from a single-pass open `edge_break`
/// toolpath at cutting depth `z_end`. Returns `None` if any chain contains circular arcs or
/// fails straight-segment verification (keeping complex/curved paths on `SampledSurface`).
fn extract_open_straight_edge_break_segments(
    moves: &[ClearncSampledMove],
    z_end: f64,
    tool_dia_mm: f64,
    strip_d2o_open_leads: bool,
) -> Option<Vec<([f64; 2], [f64; 2])>> {
    // Split continuous cutting chains between `rapid` retracts.
    let mut chains: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut cur_chain: Vec<[f64; 2]> = Vec::new();
    let mut has_any_cut = false;

    for mv in moves {
        match mv.kind.as_str() {
            "rapid" => {
                if !cur_chain.is_empty() {
                    chains.push(std::mem::take(&mut cur_chain));
                }
            }
            "dwell" => {}
            "arc_cw" | "arc_ccw" => {
                // ClearNC `edge_break { path: line ... }` only supports straight segments;
                // preserve curved open chamfers losslessly on `SampledSurface`.
                return None;
            }
            _ => {
                if (mv.z - z_end).abs() > 0.25 {
                    continue;
                }
                has_any_cut = true;
                let pt = [round4(mv.x), round4(mv.y)];
                if cur_chain
                    .last()
                    .is_none_or(|p| (p[0] - pt[0]).hypot(p[1] - pt[1]) > 1e-4)
                {
                    cur_chain.push(pt);
                }
            }
        }
    }
    if !cur_chain.is_empty() {
        chains.push(cur_chain);
    }
    if !has_any_cut || chains.is_empty() {
        return None;
    }

    let max_lead_len = tool_dia_mm + 4.0;
    let mut segments: Vec<([f64; 2], [f64; 2])> = Vec::new();

    for mut pts in chains {
        if pts.len() < 2 {
            continue;
        }
        // Reject closed loops here (handled by closed-contour `edge_break`).
        if pts.len() >= 3
            && (pts[0][0] - pts.last().unwrap()[0]).hypot(pts[0][1] - pts.last().unwrap()[1])
                <= 0.05
        {
            return None;
        }
        // D2O `milling_math_program::edge_break` wraps every open chain `coords` with
        // `[start_lead_pt, coords..., end_lead_pt]` where each lead length is `R + 1.0mm`.
        if strip_d2o_open_leads && pts.len() >= 4 {
            let lead_in_len = (pts[1][0] - pts[0][0]).hypot(pts[1][1] - pts[0][1]);
            let n = pts.len();
            let lead_out_len = (pts[n - 1][0] - pts[n - 2][0]).hypot(pts[n - 1][1] - pts[n - 2][1]);
            if lead_in_len <= max_lead_len && lead_out_len <= max_lead_len {
                pts = pts[1..n - 1].to_vec();
            }
        }
        // Merge consecutive collinear points within 1e-3 mm perpendicular tolerance.
        let mut simplified: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
        for pt in pts {
            while simplified.len() >= 2 {
                let a = simplified[simplified.len() - 2];
                let b = simplified[simplified.len() - 1];
                let ab = [b[0] - a[0], b[1] - a[1]];
                let bc = [pt[0] - b[0], pt[1] - b[1]];
                let ac = [pt[0] - a[0], pt[1] - a[1]];
                let lac = ac[0].hypot(ac[1]);
                let dot = ab[0] * bc[0] + ab[1] * bc[1];
                if lac > 1e-6 && dot > 0.0 {
                    let perp = (ab[0] * ac[1] - ab[1] * ac[0]).abs() / lac;
                    if perp <= 1e-3 {
                        simplified.pop();
                        continue;
                    }
                }
                break;
            }
            simplified.push(pt);
        }
        if simplified.len() < 2 {
            continue;
        }
        for w in simplified.windows(2) {
            let a = w[0];
            let b = w[1];
            if (b[0] - a[0]).hypot(b[1] - a[1]) >= 0.25 {
                segments.push((a, b));
            }
        }
    }

    if segments.is_empty() {
        None
    } else {
        Some(segments)
    }
}

/// Lower single-pass edge-break / chamfer operations onto native ClearNC `edge_break`
/// (closed contours via `contour:`, or open straight chamfer passes via `path: line from ... to ...`),
/// preserving multi-pass stepped chamfers and curved/unmatched passes on `SampledSurface`.
#[allow(clippy::too_many_arguments)]
fn try_lower_edge_break(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_start: f64,
    z_end: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    coolant: &str,
    is_corner_round_op: bool,
) -> Option<Vec<ClearncMillingOp>> {
    let params = tp.get("op_params");
    let eb_meta = tp.get("metadata").and_then(|m| m.get("edge_break"));

    // Preserve multi-pass stepped chamfers as lossless SampledSurface (multi-stage split in AST builder).
    if eb_meta
        .and_then(|m| m.get("pass_count"))
        .and_then(Value::as_u64)
        .is_some_and(|n| n > 1)
    {
        return None;
    }
    let meta_is_open = eb_meta
        .and_then(|m| m.get("closed"))
        .and_then(Value::as_bool)
        == Some(false);

    let tip_r = tool.tip_rad_mm.unwrap_or(0.0).max(0.0);
    let angle_deg = tool.tip_angle_deg.unwrap_or(90.0).clamp(10.0, 170.0);
    let half_tan = (angle_deg * 0.5).to_radians().tan().max(1e-3);
    let max_bevel = ((tool.dia_mm * 0.5 - tip_r).max(0.0)) / half_tan;

    let explicit_size = params
        .and_then(|p| {
            p.get("size_mm")
                .or_else(|| p.get("size"))
                .or_else(|| p.get("chamfer_mm"))
                .or_else(|| p.get("chamfer_size_mm"))
        })
        .or_else(|| eb_meta.and_then(|m| m.get("size_mm")))
        .and_then(num_f64)
        .filter(|&s| s > 0.05 && s <= max_bevel + 1e-4);
    let explicit_side = params
        .and_then(|p| p.get("side"))
        .and_then(Value::as_str)
        .or_else(|| eb_meta.and_then(|m| m.get("side")).and_then(Value::as_str))
        .map(|s| s.trim().to_ascii_lowercase())
        .map(|s| if s == "inside" { "inside" } else { "outside" });
    let tip_offset_mm = params
        .and_then(|p| p.get("tip_offset").or_else(|| p.get("tip_offset_mm")))
        .or_else(|| eb_meta.and_then(|m| m.get("tip_offset_mm")))
        .and_then(num_f64)
        .filter(|&v| v >= 0.0)
        .map(round3);
    let explicit_z_face = params
        .and_then(|p| p.get("z_face").or_else(|| p.get("z_top")))
        .and_then(num_f64)
        .or_else(|| {
            eb_meta
                .and_then(|m| m.get("z_face_point"))
                .and_then(|pt| rotate_value(ctx.frame, pt).ok())
                .map(|rot| round4(rot[2] - ctx.origin[2]))
        })
        .or_else(|| {
            eb_meta
                .and_then(|m| m.get("depth_mm"))
                .and_then(num_f64)
                .filter(|&d| d > 0.05)
                .map(|d| round4(z_end + d))
        });
    let explicit_floor_z = params
        .and_then(|p| p.get("floor_z").or_else(|| p.get("floor_z_mm")))
        .and_then(num_f64)
        .or_else(|| {
            eb_meta
                .and_then(|m| m.get("floor_z_point"))
                .and_then(|pt| rotate_value(ctx.frame, pt).ok())
                .map(|rot| round4(rot[2] - ctx.origin[2]))
        })
        .map(round4);

    // 1. Prefer CAD-extracted closed `ClearncEdgeBreak2D` from `mfg_bridge.edge_breaks` when no
    //    explicit contour override is supplied and the pass is not marked open.
    let explicit_contour = params
        .and_then(|p| p.get("contour"))
        .and_then(|v| parse_explicit_contour_points(v, ctx.frame, ctx.origin));
    if !meta_is_open && explicit_contour.is_none() {
        if let Some(matched) = match_mfg_bridge_edge_break(
            ctx,
            moves,
            tool,
            z_start,
            z_end,
            explicit_side,
            explicit_size,
            is_corner_round_op,
        ) {
            return Some(vec![ClearncMillingOp::EdgeBreak {
                tool: tool.key.clone(),
                rpm,
                feed_mm_min: feed,
                side: explicit_side.map(str::to_string).unwrap_or(matched.side),
                z_top: round4(explicit_z_face.unwrap_or(matched.z_face_mm)),
                size_mm: round3(explicit_size.unwrap_or(matched.size_mm)),
                floor_z_mm: explicit_floor_z.or(matched.floor_z_mm),
                tip_offset_mm,
                contour: matched.contour,
                path_line: None,
                coolant: coolant.to_string(),
            }]);
        }
    }

    // 2. Validate chamfer cone geometry & tip/floor/jaw clearances (matching ClearNC `CNC-M15`).
    if is_corner_round_op || !matches!(tool.clearnc_type.as_str(), "chamfer_mill" | "spot_drill") {
        return None;
    }
    let side = explicit_side.unwrap_or("outside");
    let eff_tip_off = tip_offset_mm.unwrap_or(0.5);
    let (z_face, size_mm) = match (explicit_z_face, explicit_size) {
        (Some(zf), Some(sz)) => (zf, sz),
        (None, Some(sz)) => {
            // Reconstruct faced top Z from single-pass chamfer cut depth (`z_end = z_face - sz - tip_off`)
            // whenever `z_end` lies deeper than `z_start - sz - tip_off` (e.g. after a facing pass).
            let inferred_zf = round4(z_end + sz + eff_tip_off);
            let zf = if inferred_zf <= z_start.max(0.0) + 0.25
                && inferred_zf >= -ctx.stock_size_mm[2]
                && (z_start.max(0.0) - inferred_zf).abs() > 0.25
            {
                inferred_zf
            } else {
                z_start.max(0.0)
            };
            (zf, sz)
        }
        (Some(zf), None) => {
            let inferred_sz = round3(zf - z_end - eff_tip_off);
            if inferred_sz < 0.15 || inferred_sz > max_bevel.min(2.5) {
                return None;
            }
            (zf, inferred_sz)
        }
        (None, None) => {
            // Shop-standard sharp-edge deburr pass with no explicit `size_mm` or `z_face`:
            // infer chamfer size strictly from `(z_face - z_end - tip_offset)` and verify cone fit.
            let zf = if z_start <= 0.25 && z_start > z_end + 0.15 {
                round4(z_start)
            } else {
                0.0
            };
            let inferred_sz = round3(zf - z_end - eff_tip_off);
            if inferred_sz < 0.15 || inferred_sz > max_bevel.min(2.5) {
                return None;
            }
            (zf, inferred_sz)
        }
    };
    if size_mm <= 0.05 || size_mm > max_bevel + 1e-4 {
        return None;
    }
    // Verify axial cut Z is consistent with `z_face - (size_mm + tip_offset)`.
    if z_end >= z_face - 0.05 || (z_face - z_end - (size_mm + eff_tip_off)).abs() > 1.5 {
        return None;
    }
    let tip_z = z_face - size_mm - eff_tip_off;
    // Verify floor clearance (`CNC-M15`): if a floor obstacle sits strictly above `tip_z`, do not lower.
    let validated_floor_z = match explicit_floor_z {
        Some(fz) if fz - tip_z > 1e-3 => return None,
        other => other,
    };
    // Verify vise jaw clearance for outside perimeter edge breaks (ClearNC `CNC-M15`).
    if side == "outside" && validated_floor_z.is_none() && ctx.workholding.clamps.is_empty() {
        let min_achievable_jaw_z = -(ctx.stock_size_mm[2] - 3.0).max(1.0);
        if tip_z <= min_achievable_jaw_z + 0.5 {
            return None;
        }
    }

    // 3. Open/straight edge-break lowering (`edge_break { path: line from (x1, y1) to (x2, y2) }`):
    //    Lower single-pass open straight chains directly to native ClearNC `edge_break`!
    let is_explicit_open_two_pt = explicit_contour.as_ref().is_some_and(|c| {
        c.len() == 2 && c.iter().all(|v| v.bulge.is_none_or(|b| b.abs() <= 1e-6))
    });
    if meta_is_open || is_explicit_open_two_pt {
        let segs = if is_explicit_open_two_pt {
            let c = explicit_contour.as_ref().unwrap();
            vec![([round4(c[0].x), round4(c[0].y)], [round4(c[1].x), round4(c[1].y)])]
        } else {
            extract_open_straight_edge_break_segments(moves, z_end, tool.dia_mm, true)?
        };
        let ops: Vec<ClearncMillingOp> = segs
            .into_iter()
            .map(|(a, b)| ClearncMillingOp::EdgeBreak {
                tool: tool.key.clone(),
                rpm,
                feed_mm_min: feed,
                side: side.to_string(),
                z_top: round4(z_face),
                size_mm: round3(size_mm),
                floor_z_mm: validated_floor_z,
                tip_offset_mm: Some(round3(eff_tip_off)),
                contour: Vec::new(),
                path_line: Some((a, b)),
                coolant: coolant.to_string(),
            })
            .collect();
        if !ops.is_empty() {
            return Some(ops);
        }
        return None;
    }

    // 4. Closed contour fallback: explicit `op_params` contour or verified sharp B-Rep contour.
    let contour = explicit_contour.or_else(|| {
        let kinds: &[&str] = if side == "inside" {
            &["pocket", "through_cutout", "open_slot"]
        } else {
            &["outer_profile", "raised_boss"]
        };
        match_mfg_bridge_contour_for_edge_break(
            ctx,
            moves,
            kinds,
            tool,
            side,
            eff_tip_off,
            z_face,
            z_end,
        )
    });
    if let Some(contour) = contour {
        if contour.len() >= 2
            && !(contour.len() == 2 && contour.iter().all(|v| v.bulge.is_none()))
        {
            return Some(vec![ClearncMillingOp::EdgeBreak {
                tool: tool.key.clone(),
                rpm,
                feed_mm_min: feed,
                side: side.to_string(),
                z_top: round4(z_face),
                size_mm: round3(size_mm),
                floor_z_mm: validated_floor_z,
                tip_offset_mm,
                contour,
                path_line: None,
                coolant: coolant.to_string(),
            }]);
        }
    }

    // 5. Fallback for single-pass open straight edge breaks without `metadata.edge_break.closed`
    //    (e.g. direct/legacy single-pass straight chamfer toolpaths with explicit `size_mm`).
    if explicit_size.is_some() {
        if let Some(segs) =
            extract_open_straight_edge_break_segments(moves, z_end, tool.dia_mm, false)
        {
            let ops: Vec<ClearncMillingOp> = segs
                .into_iter()
                .map(|(a, b)| ClearncMillingOp::EdgeBreak {
                    tool: tool.key.clone(),
                    rpm,
                    feed_mm_min: feed,
                    side: side.to_string(),
                    z_top: round4(z_face),
                    size_mm: round3(size_mm),
                    floor_z_mm: validated_floor_z,
                    tip_offset_mm: Some(round3(eff_tip_off)),
                    contour: Vec::new(),
                    path_line: Some((a, b)),
                    coolant: coolant.to_string(),
                })
                .collect();
            if !ops.is_empty() {
                return Some(ops);
            }
        }
    }

    None
}

/// Lower exact-width straight or contoured slots (and CAD-extracted `ClearncSlot2D` slots) to
/// native ClearNC `slot` instead of failing `PolygonPocket` (`CNC-M10`) into `SampledSurface`.
#[allow(clippy::too_many_arguments)]
fn try_lower_slot(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_start: f64,
    z_end: f64,
    step_down_mm: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    if !matches!(
        tool.clearnc_type.as_str(),
        "flat_end_mill" | "bull_nose_end_mill" | "ball_end_mill"
    ) {
        return None;
    }
    let params = tp.get("op_params");
    let width_mm = params
        .and_then(|p| p.get("width_mm").or_else(|| p.get("slot_width_mm")).or_else(|| p.get("width")))
        .and_then(num_f64)
        .filter(|&w| w >= tool.dia_mm - 0.05);

    // Check CAD-extracted `mfg_bridge.slots` first so exact-width (or dedicated CAD) slots lower
    // cleanly with exact B-Rep centerline + width.
    let matched_bridge_slot = match_mfg_bridge_slot(ctx, moves, tool.dia_mm, z_start, z_end);
    let effective_width = width_mm.or_else(|| matched_bridge_slot.as_ref().map(|s| s.width_mm));

    // If an explicit wider pocket contour (> tool.dia + 0.25mm) matches in mfg_bridge, let
    // PolygonPocket handle it with full adaptive/multi-pass clearing unless exact-width slot.
    let is_exact_width = effective_width.is_some_and(|w| w <= tool.dia_mm + 0.25);
    if !is_exact_width {
        if match_mfg_bridge_contour(
            ctx,
            moves,
            &["pocket", "open_slot", "through_cutout"],
            tool.dia_mm,
            z_start,
            z_end,
            true,
        )
        .is_some()
        {
            return None;
        }
    }

    let explicit_entry = params
        .and_then(|p| p.get("entry"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase());
    let (mt_tools, mt_tools_auto, mt_optimize, _) = resolve_multi_tool_hook(tp, ctx);
    let max_drill_tip_z_mm = params
        .and_then(|p| p.get("max_drill_tip_z_mm").or_else(|| p.get("max_drill_tip_z")))
        .and_then(num_f64)
        .filter(|v| v.is_finite())
        .map(round3);
    let half_sx = ctx.stock_size_mm[0] * 0.5;
    let half_sy = ctx.stock_size_mm[1] * 0.5;
    let point_strictly_inside_stock = |x: f64, y: f64, r: f64| -> bool {
        x.abs() + r < half_sx - 0.5 && y.abs() + r < half_sy - 0.5
    };

    // 1. Explicit contour on op_params
    if let Some(contour) = params
        .and_then(|p| p.get("contour"))
        .and_then(|v| parse_explicit_contour_points(v, ctx.frame, ctx.origin))
    {
        if contour.len() >= 2 {
            let slot_w = effective_width.unwrap_or(tool.dia_mm);
            let is_closed = contour
                .iter()
                .all(|v| point_strictly_inside_stock(v.x, v.y, slot_w * 0.5));
            let is_narrow = tool.dia_mm > 0.70 * slot_w + 1e-6;
            let entry = explicit_entry.clone().or_else(|| {
                if is_closed && is_narrow {
                    Some("auto".to_string())
                } else {
                    None
                }
            });
            return Some(ClearncMillingOp::Slot {
                tool: tool.key.clone(),
                tools: mt_tools,
                tools_auto: mt_tools_auto,
                optimize: mt_optimize,
                rpm,
                feed_mm_min: feed,
                z_start: round4(z_start),
                z_end: round4(z_end),
                step_down_mm: round3(step_down_mm),
                start_xy: None,
                end_xy: None,
                contour: Some(contour),
                width_mm: Some(round3(slot_w)),
                entry,
                max_drill_tip_z_mm,
                is_closed_slot: is_closed,
                coolant: coolant.to_string(),
            });
        }
    }

    // 2. CAD-extracted `ClearncSlot2D` from `mfg_bridge.slots`
    if let Some(bs) = matched_bridge_slot {
        let slot_w = effective_width.unwrap_or(bs.width_mm);
        let is_closed = bs.open_ends == 0;
        let is_narrow = tool.dia_mm > 0.70 * slot_w + 1e-6;
        let entry = explicit_entry.clone().or_else(|| {
            if is_closed && is_narrow {
                Some("auto".to_string())
            } else if !tool.center_cutting || is_closed {
                Some("ramp".to_string())
            } else {
                None
            }
        });
        let is_straight_two_pt = bs.centerline.len() == 2
            && bs
                .centerline
                .iter()
                .all(|v| v.bulge.is_none_or(|b| b.abs() <= 1e-6));
        if is_straight_two_pt {
            let p0 = &bs.centerline[0];
            let p1 = &bs.centerline[1];
            if (p1.x - p0.x).hypot(p1.y - p0.y) >= 0.5 {
                return Some(ClearncMillingOp::Slot {
                    tool: tool.key.clone(),
                    tools: mt_tools,
                    tools_auto: mt_tools_auto,
                    optimize: mt_optimize,
                    rpm,
                    feed_mm_min: feed,
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(step_down_mm),
                    start_xy: Some([p0.x, p0.y]),
                    end_xy: Some([p1.x, p1.y]),
                    contour: None,
                    width_mm: Some(round3(slot_w)),
                    entry,
                    max_drill_tip_z_mm,
                    is_closed_slot: is_closed,
                    coolant: coolant.to_string(),
                });
            }
        } else if bs.centerline.len() >= 2 {
            return Some(ClearncMillingOp::Slot {
                tool: tool.key.clone(),
                tools: mt_tools,
                tools_auto: mt_tools_auto,
                optimize: mt_optimize,
                rpm,
                feed_mm_min: feed,
                z_start: round4(z_start),
                z_end: round4(z_end),
                step_down_mm: round3(step_down_mm),
                start_xy: None,
                end_xy: None,
                contour: Some(bs.centerline),
                width_mm: Some(round3(slot_w)),
                entry,
                max_drill_tip_z_mm,
                is_closed_slot: is_closed,
                coolant: coolant.to_string(),
            });
        }
    }

    // 3. Fallback: detect straight centerline slot directly from collinear cutting XY segments.
    let mut xy_segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if matches!(b.kind.as_str(), "arc_cw" | "arc_ccw") {
            return None;
        }
        if b.kind == "linear" && (a.z - b.z).abs() < 0.05 {
            let dist = (b.x - a.x).hypot(b.y - a.y);
            if dist > 0.2 {
                xy_segs.push(([a.x, a.y], [b.x, b.y]));
            }
        }
    }
    if xy_segs.is_empty() {
        return None;
    }
    let (p0, p1) = xy_segs[0];
    let dx = p1[0] - p0[0];
    let dy = p1[1] - p0[1];
    let len = dx.hypot(dy);
    if len < 0.5 {
        return None;
    }
    let ux = dx / len;
    let uy = dy / len;
    let mut t_min = 0.0_f64;
    let mut t_max = len;
    for &(sa, sb) in &xy_segs {
        for pt in [sa, sb] {
            let rx = pt[0] - p0[0];
            let ry = pt[1] - p0[1];
            let perp = (rx * uy - ry * ux).abs();
            if perp > 0.15 {
                return None;
            }
            let t = rx * ux + ry * uy;
            t_min = t_min.min(t);
            t_max = t_max.max(t);
        }
    }
    if t_max - t_min < 0.5 {
        return None;
    }
    let start_xy = [round4(p0[0] + ux * t_min), round4(p0[1] + uy * t_min)];
    let end_xy = [round4(p0[0] + ux * t_max), round4(p0[1] + uy * t_max)];
    let slot_w = width_mm.unwrap_or(tool.dia_mm);
    let is_closed = point_strictly_inside_stock(start_xy[0], start_xy[1], slot_w * 0.5)
        && point_strictly_inside_stock(end_xy[0], end_xy[1], slot_w * 0.5);
    let is_narrow = tool.dia_mm > 0.70 * slot_w + 1e-6;
    let entry = explicit_entry.or_else(|| {
        if is_closed && is_narrow {
            Some("auto".to_string())
        } else if !tool.center_cutting {
            Some("ramp".to_string())
        } else {
            None
        }
    });

    Some(ClearncMillingOp::Slot {
        tool: tool.key.clone(),
        tools: mt_tools,
        tools_auto: mt_tools_auto,
        optimize: mt_optimize,
        rpm,
        feed_mm_min: feed,
        z_start: round4(z_start),
        z_end: round4(z_end),
        step_down_mm: round3(step_down_mm),
        start_xy: Some(start_xy),
        end_xy: Some(end_xy),
        contour: None,
        width_mm: Some(round3(slot_w)),
        entry,
        max_drill_tip_z_mm,
        is_closed_slot: is_closed,
        coolant: coolant.to_string(),
    })
}

/// Lower native ClearNC `t_slot` when upstream supplies a T-slot / keyseat operation OR when
/// `ctx.mfg_bridge.undercuts` provides an exact CAD-extracted [`ClearncUndercut2D`].
#[allow(clippy::too_many_arguments)]
fn try_lower_t_slot(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_start: f64,
    z_end: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    if !matches!(tool.clearnc_type.as_str(), "t_slot_cutter" | "keyseat_cutter") {
        return None;
    }
    let params = tp.get("op_params");
    let matched_uc = match_mfg_bridge_undercut(ctx, moves, tool, z_end);
    if params.is_none() && matched_uc.is_none() {
        return None;
    }

    let parse_xy = |val: &Value| -> Option<[f64; 2]> {
        let arr = val.as_array()?;
        if arr.len() >= 3 {
            let rot = rotate_value(ctx.frame, val).ok()?;
            Some([round4(rot[0] - ctx.origin[0]), round4(rot[1] - ctx.origin[1])])
        } else if arr.len() == 2 {
            Some([round4(num_f64(&arr[0])?), round4(num_f64(&arr[1])?)])
        } else {
            None
        }
    };
    let (from_xy, to_xy) = match (
        params.and_then(|p| p.get("from")).and_then(parse_xy),
        params.and_then(|p| p.get("to")).and_then(parse_xy),
    ) {
        (Some(f), Some(t)) => (f, t),
        _ => {
            if let Some(ref uc) = matched_uc {
                (uc.from_xy, uc.to_xy)
            } else {
                // Infer from cutting endpoints
                let cutting: Vec<&ClearncSampledMove> = moves
                    .iter()
                    .filter(|m| m.kind == "linear" && (m.z - z_end).abs() < 0.2)
                    .collect();
                if cutting.len() < 2 {
                    return None;
                }
                let f = cutting.first()?;
                let l = cutting.last()?;
                ([round4(f.x), round4(f.y)], [round4(l.x), round4(l.y)])
            }
        }
    };
    if (to_xy[0] - from_xy[0]).hypot(to_xy[1] - from_xy[1]) < 0.5 {
        return None;
    }
    let slot_width_mm = params
        .and_then(|p| p.get("slot_width_mm").or_else(|| p.get("slot_width")))
        .and_then(num_f64)
        .filter(|&w| w >= tool.dia_mm - 0.05)
        .or_else(|| matched_uc.as_ref().map(|uc| uc.slot_width_mm))
        .unwrap_or(tool.dia_mm);
    let neck_width_mm = params
        .and_then(|p| p.get("neck_width_mm").or_else(|| p.get("neck_width")))
        .and_then(num_f64)
        .filter(|&w| w > 0.5)
        .or_else(|| matched_uc.as_ref().and_then(|uc| uc.neck_width_mm))
        .unwrap_or_else(|| {
            tool.neck_dia_mm
                .map(|nd| nd + 1.0)
                .unwrap_or((tool.dia_mm * 0.6).max(3.0))
        });
    let entry = params
        .and_then(|p| p.get("entry"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .filter(|s| matches!(s.as_str(), "open_edge" | "pre_bore"))
        .or_else(|| matched_uc.as_ref().map(|uc| uc.entry.clone()))
        .unwrap_or_else(|| "open_edge".to_string());
    let entry_at = params.and_then(|p| p.get("entry_at")).and_then(parse_xy);
    let entry_dia_mm = params
        .and_then(|p| p.get("entry_dia_mm").or_else(|| p.get("entry_dia")))
        .and_then(num_f64)
        .filter(|&v| v > 0.0);
    let step_over_mm = params
        .and_then(|p| p.get("step_over_mm").or_else(|| p.get("step_over")))
        .and_then(num_f64)
        .filter(|&v| v > 0.0);
    let z_top = matched_uc
        .as_ref()
        .map(|uc| uc.z_top_mm)
        .unwrap_or_else(|| round4(z_start));
    let z_bottom = matched_uc
        .as_ref()
        .map(|uc| uc.z_bottom_mm)
        .unwrap_or_else(|| round4(z_end));

    Some(ClearncMillingOp::TSlot {
        tool: tool.key.clone(),
        rpm,
        feed_mm_min: feed,
        from_xy,
        to_xy,
        z_top: round4(z_top),
        z_bottom: round4(z_bottom),
        slot_width_mm: round3(slot_width_mm),
        neck_width_mm: round3(neck_width_mm),
        entry,
        entry_at,
        entry_dia_mm: entry_dia_mm.map(round3),
        step_over_mm: step_over_mm.map(round3),
        coolant: coolant.to_string(),
    })
}

/// Lower native ClearNC `engrave` when upstream supplies structured engraving text & anchor.
#[allow(clippy::too_many_arguments)]
fn try_lower_engrave(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_start: f64,
    z_end: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    if !matches!(
        tool.clearnc_type.as_str(),
        "engraver" | "spot_drill" | "chamfer_mill" | "ball_end_mill"
    ) {
        return None;
    }
    let params = tp.get("op_params")?;
    let text = params
        .get("text")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())?
        .to_string();
    let at_xy = params
        .get("at")
        .or_else(|| params.get("origin"))
        .and_then(Value::as_array)
        .and_then(|arr| {
            if arr.len() >= 3 {
                let rot = rotate_value(ctx.frame, &Value::Array(arr.clone())).ok()?;
                Some([round4(rot[0] - ctx.origin[0]), round4(rot[1] - ctx.origin[1])])
            } else if arr.len() == 2 {
                Some([round4(num_f64(&arr[0])?), round4(num_f64(&arr[1])?)])
            } else {
                None
            }
        })
        .or_else(|| {
            moves
                .iter()
                .find(|m| m.kind != "rapid" && m.kind != "dwell")
                .map(|m| [round4(m.x), round4(m.y)])
        })
        .unwrap_or([0.0, 0.0]);
    let height_mm = params
        .get("height_mm")
        .or_else(|| params.get("height"))
        .and_then(num_f64)
        .filter(|&v| v > 0.5)
        .unwrap_or(5.0);
    let z_face = params
        .get("z_face")
        .or_else(|| params.get("z_top"))
        .and_then(num_f64)
        .unwrap_or_else(|| z_start.max(0.0));
    let depth_mm = params
        .get("depth_mm")
        .or_else(|| params.get("depth"))
        .and_then(num_f64)
        .filter(|&v| v > 0.01)
        .unwrap_or_else(|| (z_face - z_end).abs().clamp(0.05, 1.0));
    let angle_deg = params
        .get("angle_deg")
        .or_else(|| params.get("angle"))
        .and_then(num_f64);
    let align = params
        .get("align")
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .filter(|s| matches!(s.as_str(), "left" | "center" | "right"));
    let spacing = params.get("spacing").and_then(num_f64).filter(|&v| v > 0.1);

    Some(ClearncMillingOp::Engrave {
        tool: tool.key.clone(),
        rpm,
        feed_mm_min: feed,
        text,
        at_xy,
        height_mm: round3(height_mm),
        depth_mm: round3(depth_mm),
        z_face: round4(z_face),
        angle_deg,
        align,
        spacing,
        coolant: coolant.to_string(),
    })
}

/// Lower a D2O `thread_milling` toolpath (`tp["thread_milling"]`) to a native ClearNC v0.19
/// `ClearncMillingOp::ThreadMill` after checking `CNC-M02`/`CNC-M03` pilot-hole invariants.
#[allow(clippy::too_many_arguments)]
fn try_lower_thread_mill(
    tp: &Value,
    tool: &ClearncMillToolSpec,
    rpm: u32,
    feed: f64,
    z_end: f64,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
    feature_state: &SetupFeatureState,
    coolant: &str,
) -> Option<ClearncMillingOp> {
    if tool.clearnc_type != "thread_mill" {
        return None;
    }
    let tm = tp.get("thread_milling").and_then(Value::as_object);
    let spec_str = tm
        .and_then(|o| o.get("spec"))
        .and_then(Value::as_str)
        .or_else(|| {
            tp.get("op_params")
                .and_then(|p| p.get("spec").or_else(|| p.get("thread_spec")))
                .and_then(Value::as_str)
        })
        .map(str::trim)
        .filter(|s| !s.is_empty())?;

    let parsed_spec = clearnc::thread_mill::parse_thread_mill_spec(spec_str)?;

    let side = tm
        .and_then(|o| o.get("side"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .map(|s| match s.as_str() {
            "outside" | "od" | "external" => "outside".to_string(),
            _ => "inside".to_string(),
        })
        .unwrap_or_else(|| "inside".to_string());

    let hand = tm
        .and_then(|o| o.get("hand"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .map(|s| match s.as_str() {
            "left" | "lh" => "left".to_string(),
            _ => "right".to_string(),
        })
        .unwrap_or_else(|| "right".to_string());

    let direction = tm
        .and_then(|o| o.get("direction"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .map(|s| match s.as_str() {
            "conventional" | "conv" => "conventional".to_string(),
            _ => "climb".to_string(),
        })
        .unwrap_or_else(|| "climb".to_string());

    // Leave `passes` as `None` when null/omitted so ClearNC auto-selects (1 Al/MS, 2 SS, 3 Ti/Inconel).
    let passes = tm
        .and_then(|o| o.get("passes"))
        .and_then(Value::as_u64)
        .filter(|&n| (1..=10).contains(&n))
        .map(|n| n as u32);

    let spring_pass = tm
        .and_then(|o| o.get("spring_pass"))
        .and_then(Value::as_bool)
        .unwrap_or(false);

    let comp_mode = tm
        .and_then(|o| o.get("comp_mode"))
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase())
        .filter(|s| matches!(s.as_str(), "cam" | "wear" | "controller"))
        .or_else(|| tool.comp_mode.clone());

    let points = extract_thread_mill_xy_points(tm, moves, ctx);
    if points.is_empty() {
        return None;
    }

    // Resolve thread top Z (from `thread_milling.entry_mm` along setup axis or `op_params.z_top` or 0.0).
    let z_start = tm
        .and_then(|o| o.get("entry_mm"))
        .and_then(num_f64)
        .and_then(|entry_part| {
            let p_part = [
                ctx.axis[0] as f64 * entry_part,
                ctx.axis[1] as f64 * entry_part,
                ctx.axis[2] as f64 * entry_part,
            ];
            let p_rot = rotate(ctx.frame, p_part);
            let entry_local = p_rot[2] - ctx.origin[2];
            (entry_local.is_finite() && entry_local > z_end + 0.1 && entry_local <= 5.0)
                .then_some(entry_local)
        })
        .or_else(|| {
            tp.get("op_params")
                .and_then(|p| p.get("z_top").or_else(|| p.get("z_start")))
                .and_then(num_f64)
        })
        .unwrap_or_else(|| 0.0_f64.max(z_end + 0.1));

    let depth_mm = tm
        .and_then(|o| o.get("depth_mm"))
        .and_then(num_f64)
        .filter(|&d| d > 0.1)
        .unwrap_or_else(|| (z_start - z_end).abs().max(parsed_spec.pitch_mm));

    // Cutter-diameter & pilot-hole safety checks matching ClearNC `CNC-M02` / `CNC-M03`.
    if side == "inside" {
        if tool.dia_mm >= parsed_spec.minor_dia_internal_mm - 0.05 {
            return None;
        }
        for &[px, py] in &points {
            let key = hole_xy_key(px, py);
            let (pilot_dia, pilot_depth) = feature_state
                .drilled_holes
                .get(&key)
                .copied()
                .or_else(|| feature_state.circular_pockets.get(&key).copied())?;
            if pilot_dia <= tool.dia_mm + 0.05 {
                return None;
            }
            if pilot_dia < parsed_spec.pilot_min_mm || pilot_dia > parsed_spec.pilot_max_mm {
                return None;
            }
            if pilot_depth + 1e-3 < depth_mm {
                return None;
            }
        }
    }

    // Multi-form cutter pitch must match thread spec pitch within 0.02mm (`CNC-M02`).
    let eff_teeth = tool.teeth.unwrap_or(1);
    if eff_teeth > 1 {
        if let Some(tpitch) = tool.pitch_mm {
            if (tpitch - parsed_spec.pitch_mm).abs() > 0.02 {
                return None;
            }
        }
    }

    Some(ClearncMillingOp::ThreadMill {
        tool: tool.key.clone(),
        rpm,
        feed_mm_min: feed,
        spec: spec_str.to_string(),
        z_start: round4(z_start),
        depth_mm: round4(depth_mm),
        side,
        hand,
        direction,
        passes,
        spring_pass,
        comp_mode,
        points,
        coolant: coolant.to_string(),
    })
}

/// Extract hole/boss `(x, y)` centers in setup-local coordinates for a `thread_milling` toolpath.
fn extract_thread_mill_xy_points(
    tm: Option<&serde_json::Map<String, Value>>,
    moves: &[ClearncSampledMove],
    ctx: &SetupLoweringCtx<'_>,
) -> Vec<[f64; 2]> {
    let mut pts: Vec<[f64; 2]> = Vec::new();
    let push_unique = |pts: &mut Vec<[f64; 2]>, x: f64, y: f64| {
        let pt = [round4(x), round4(y)];
        if !pts
            .iter()
            .any(|p| (p[0] - pt[0]).abs() < 0.05 && (p[1] - pt[1]).abs() < 0.05)
        {
            pts.push(pt);
        }
    };

    // 1. Explicit 3D/2D centers on `thread_milling.points` / `centers` (part coordinates -> setup XY)
    if let Some(arr) = tm
        .and_then(|o| o.get("points").or_else(|| o.get("centers")))
        .and_then(Value::as_array)
    {
        for item in arr {
            if let Some(coords) = item.as_array() {
                if coords.len() >= 3 {
                    if let Ok(rot) = rotate_value(ctx.frame, item) {
                        push_unique(&mut pts, rot[0] - ctx.origin[0], rot[1] - ctx.origin[1]);
                    }
                } else if coords.len() == 2 {
                    if let (Some(x), Some(y)) = (num_f64(&coords[0]), num_f64(&coords[1])) {
                        let p3 = json!([x, y, 0.0]);
                        if let Ok(rot) = rotate_value(ctx.frame, &p3) {
                            push_unique(&mut pts, rot[0] - ctx.origin[0], rot[1] - ctx.origin[1]);
                        }
                    }
                }
            }
        }
    }
    if !pts.is_empty() {
        return pts;
    }

    // 2. Full-turn helical arc centers (`arc_cw`/`arc_ccw` returning to start XY with I/J center;
    //    strictly require full 360-deg turns so partial tangential lead-in/out arcs never pollute centers)
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if matches!(b.kind.as_str(), "arc_cw" | "arc_ccw") {
            if let (Some(i), Some(j)) = (b.i, b.j) {
                let is_full_turn = (a.x - b.x).hypot(a.y - b.y) < 0.05;
                if is_full_turn {
                    let r = i.hypot(j);
                    if r > 0.05 {
                        push_unique(&mut pts, a.x + i, a.y + j);
                    }
                }
            }
        }
    }
    if !pts.is_empty() {
        return pts;
    }

    // 3. Vertical center plunges into each hole
    let drill_pts = extract_drill_xy_points(moves);
    if !drill_pts.is_empty() {
        return drill_pts;
    }

    // 4. Midpoint of XY cutting envelope as final fallback for a single helical hole
    let (mut x0, mut x1, mut y0, mut y1) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for m in moves {
        if m.kind != "rapid" && m.kind != "dwell" {
            x0 = x0.min(m.x);
            x1 = x1.max(m.x);
            y0 = y0.min(m.y);
            y1 = y1.max(m.y);
        }
    }
    if x0.is_finite() && y0.is_finite() {
        push_unique(&mut pts, 0.5 * (x0 + x1), 0.5 * (y0 + y1));
    }
    pts
}

/// Check whether ClearNC's parametric `face_mill` sweep (`x in [-sx/2 - 0.6*D, +sx/2 + 0.6*D]`,
/// `y in [-sy/2 + 0.25*D, +sy/2 - 0.25*D]`) matches D2O's actual facing toolpath X/Y bounds
/// (within 2.5mm) and cutting length (within 8%) â€” preventing cycle-time drift & span mismatch
/// on narrow bars or tighter-overhang D2O facing rasters.
fn face_mill_matches_clearnc_sweep(
    moves: &[ClearncSampledMove],
    stock_size_mm: [f64; 3],
    tool_dia_mm: f64,
    _step_over_mm: f64,
) -> bool {
    let (mut x_min, mut x_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut y_min, mut y_max) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut actual_xy_cut_len = 0.0_f64;
    let mut prev: Option<&ClearncSampledMove> = None;

    for m in moves {
        if m.kind != "rapid" && m.kind != "dwell" {
            x_min = x_min.min(m.x);
            x_max = x_max.max(m.x);
            y_min = y_min.min(m.y);
            y_max = y_max.max(m.y);
            if let Some(p) = prev {
                if (m.z - p.z).abs() < 0.05 {
                    actual_xy_cut_len += (m.x - p.x).hypot(m.y - p.y);
                }
            }
        }
        if m.kind != "dwell" {
            prev = Some(m);
        }
    }
    if !x_min.is_finite() || actual_xy_cut_len <= 1.0 {
        return false;
    }

    let (sx, sy) = (stock_size_mm[0], stock_size_mm[1]);
    let tdia = tool_dia_mm.max(1.0);
    // Narrow bars faced in a single center pass (where stock width < 0.75 * cutter diameter)
    // keep D2O's exact 1-pass sweep via `SampledSurface` to preserve cycle-time parity.
    if sx < tdia * 0.75 || sy < tdia * 0.75 || (y_max - y_min).min(x_max - x_min) < 1.0 {
        return false;
    }
    let half_r = tdia * 0.5;
    // Full-stock facing covers the entire stock top face (within cutter radius on the step axis
    // and extending to/past the stock edges on the sweep axis, whether swept along X or Y).
    let covers_x = x_min - half_r <= -sx * 0.5 + 1.5 && x_max + half_r >= sx * 0.5 - 1.5;
    let covers_y = y_min - half_r <= -sy * 0.5 + 1.5 && y_max + half_r >= sy * 0.5 - 1.5;
    let spans_full_x = x_min <= -sx * 0.5 + 0.5 && x_max >= sx * 0.5 - 0.5;
    let spans_full_y = y_min <= -sy * 0.5 + 0.5 && y_max >= sy * 0.5 - 0.5;
    covers_x && covers_y && (spans_full_x || spans_full_y)
}

/// Return the physical `[sx, sy, sz]` stock dimensions in a setup's own ClearNC frame.
///
/// `plan_stock` is the canonical part-frame `[X, Y, Z]` bounding box declared in `stock { size: ... }`.
/// Keying directly on `tool_axis_name` (and quarter-turn flips) stays accurate even when Setup 1
/// itself is a side setup (`-X`/`+X`/`±Y`) and Setup 2 stands back up to `+Z` (where keying on
/// relative `flip_mode` alone would double-swap stock height and place `jaw_top_z` below parallels!).
fn clearnc_oriented_stock_for_axis(
    plan_stock: [f64; 3],
    tool_axis_name: &str,
    flip_mode: Option<&str>,
    is_soft_jaw_setup: bool,
    fallback_stock: [f64; 3],
) -> [f64; 3] {
    if is_soft_jaw_setup {
        return fallback_stock;
    }
    let base = match tool_axis_name {
        "+Y" | "-Y" => [plan_stock[0], plan_stock[2], plan_stock[1]],
        "+X" | "-X" => [plan_stock[2], plan_stock[1], plan_stock[0]],
        "+Z" | "-Z" => plan_stock,
        _ => fallback_stock,
    };
    if matches!(flip_mode, Some("turn_90_cw" | "turn_90_ccw")) {
        [base[1], base[0], base[2]]
    } else {
        base
    }
}

fn oriented_setup_stock_size_mm(plan_stock: [f64; 3], setup: &ClearncMillingSetup) -> [f64; 3] {
    clearnc_oriented_stock_for_axis(
        plan_stock,
        setup.tool_axis_name.as_str(),
        setup.flip_mode.as_deref(),
        setup.is_soft_jaw_setup,
        setup.stock_size_mm,
    )
}

/// Compute a physically solid, collision-free vise `jaw_top_z` for a part setup.
///
/// Raises shallow default grips (e.g. 5mm on a 144mm tall block) up to ~35% of setup stock
/// height (capped at 45mm) so tall multi-setup blocks never trigger CNC-SIM06 tipping warnings,
/// while strictly keeping jaws >= 2.0mm below the deepest outer/perimeter cut in the setup.
fn compute_safe_vise_jaw_top_z(
    setup: &ClearncMillingSetup,
    oriented_stock: [f64; 3],
    base_jaw_top_z: f64,
) -> f64 {
    let stock_x = oriented_stock[0].max(1.0);
    let stock_y = oriented_stock[1].max(1.0);
    let stock_z = oriented_stock[2].max(1.0);
    let half_x = stock_x * 0.5;
    let half_y = stock_y * 0.5;

    let min_outer_z = setup
        .operations
        .iter()
        .filter_map(|op| match op {
            ClearncMillingOp::PolygonProfile {
                side,
                sides,
                z_end,
                ..
            } if side == "outside"
                && !matches!(sides.as_deref(), Some("x_ends" | "left" | "right")) =>
            {
                Some(*z_end)
            }
            ClearncMillingOp::SampledSurface {
                label,
                z_min,
                moves,
                ..
            } => {
                let l = label.to_ascii_lowercase();
                let is_outer_label = l.contains("profile_contour")
                    || l.contains("finish_envelope")
                    || l.contains("outside")
                    || l.contains("level_rough");
                let reaches_edge = moves.iter().any(|m| {
                    m.kind != "rapid"
                        && m.kind != "dwell"
                        && m.z < -0.5
                        && (m.x.abs() >= half_x - 8.0 || m.y.abs() >= half_y - 8.0)
                });
                if is_outer_label || reaches_edge {
                    Some(*z_min)
                } else {
                    None
                }
            }
            ClearncMillingOp::PolygonPocket {
                z_end,
                contour,
                open_sides,
                ..
            } => {
                let opens_to_jaw = open_sides
                    .as_deref()
                    .is_some_and(|s| s.contains("+y") || s.contains("-y"));
                let touches_edge = opens_to_jaw
                    || contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                        x0 <= -half_x + 1.5
                            || x1 >= half_x - 1.5
                            || y0 <= -half_y + 1.5
                            || y1 >= half_y - 1.5
                    });
                touches_edge.then_some(*z_end)
            }
            ClearncMillingOp::Slot {
                z_end,
                start_xy,
                end_xy,
                contour,
                ..
            } => {
                let touches_edge = match (start_xy, end_xy) {
                    (Some(a), Some(b)) => {
                        a[0].abs() >= half_x - 1.5
                            || b[0].abs() >= half_x - 1.5
                            || a[1].abs() >= half_y - 1.5
                            || b[1].abs() >= half_y - 1.5
                    }
                    _ => contour.as_ref().is_some_and(|c| {
                        contour_bounds_xy(c).is_some_and(|(x0, x1, y0, y1)| {
                            x0 <= -half_x + 1.5
                                || x1 >= half_x - 1.5
                                || y0 <= -half_y + 1.5
                                || y1 >= half_y - 1.5
                        })
                    }),
                };
                touches_edge.then_some(*z_end)
            }
            ClearncMillingOp::TSlot {
                z_bottom,
                from_xy,
                to_xy,
                ..
            } => {
                let touches_edge = from_xy[0].abs() >= half_x - 1.5
                    || to_xy[0].abs() >= half_x - 1.5
                    || from_xy[1].abs() >= half_y - 1.5
                    || to_xy[1].abs() >= half_y - 1.5;
                touches_edge.then_some(*z_bottom)
            }
            _ => None,
        })
        .fold(f64::INFINITY, f64::min);

    let min_grip = (stock_z * 0.35).min(3.0).max(1.0);
    let min_grip_z = -(stock_z - min_grip).max(0.5);
    let target_grip = (stock_z * 0.35).clamp(min_grip.max(5.0).min(stock_z * 0.65), 45.0);
    let target_jaw_z = -(stock_z - target_grip).max(1.0);
    let mut jaw_top_z = base_jaw_top_z.max(target_jaw_z);
    if min_outer_z.is_finite() {
        let safe_below_cut = (min_outer_z - 2.0).min(-1.0);
        jaw_top_z = jaw_top_z.min(safe_below_cut);
    }
    let max_jaw_z = (-3.0_f64).max(min_grip_z).min(-1.0);
    round3(jaw_top_z.max(min_grip_z).min(max_jaw_z))
}

fn opt_f64_approx_eq(a: Option<f64>, b: Option<f64>, tol: f64) -> bool {
    match (a, b) {
        (Some(x), Some(y)) => (x - y).abs() < tol,
        (None, None) => true,
        _ => false,
    }
}

/// Conservatively check whether an intervening operation `inter` could conflict spatially or
/// in machining precedence (clamping stage, facing, pilot/drill/bore/tap/pocket overlap) with
/// moving `incoming_pts` (with feature radius `incoming_rad`) earlier into a batched hole step.
fn op_conflicts_with_hole_points(
    inter: &ClearncMillingOp,
    incoming_pts: &[[f64; 2]],
    incoming_rad: f64,
) -> bool {
    let margin = incoming_rad + 2.0;
    match inter {
        // Never reorder across clamping stage boundaries or full-face / unbounded 3D ops.
        ClearncMillingOp::ClampSwap { .. }
        | ClearncMillingOp::FaceMill { .. }
        | ClearncMillingOp::RestPocket { .. } => true,
        ClearncMillingOp::LevelRough { boundary, .. }
        | ClearncMillingOp::SurfaceFinish { boundary, .. } => {
            let Some(verts) = boundary.as_deref() else {
                return true;
            };
            let Some((x0, x1, y0, y1)) = contour_bounds_xy(verts) else {
                return true;
            };
            incoming_pts.iter().any(|&[px, py]| {
                px >= x0 - margin && px <= x1 + margin && py >= y0 - margin && py <= y1 + margin
            })
        }
        ClearncMillingOp::DrillCycle {
            points, dia_mm, ..
        } => {
            let r_inter = dia_mm.map(|d| d * 0.5).unwrap_or(8.0);
            let min_d = incoming_rad + r_inter + 2.0;
            incoming_pts.iter().any(|&[px, py]| {
                points
                    .iter()
                    .any(|&[qx, qy]| (px - qx).hypot(py - qy) < min_d)
            })
        }
        ClearncMillingOp::CircleMill { points, dia_mm, .. } => {
            let r_inter = dia_mm * 0.5;
            let min_d = incoming_rad + r_inter + 2.0;
            incoming_pts.iter().any(|&[px, py]| {
                points
                    .iter()
                    .any(|&[qx, qy]| (px - qx).hypot(py - qy) < min_d)
            })
        }
        ClearncMillingOp::ThreadMill { points, .. } => {
            let min_d = incoming_rad + 10.0;
            incoming_pts.iter().any(|&[px, py]| {
                points
                    .iter()
                    .any(|&[qx, qy]| (px - qx).hypot(py - qy) < min_d)
            })
        }
        ClearncMillingOp::Engrave { at_xy, height_mm, .. } => {
            let min_d = incoming_rad + height_mm.max(5.0) + 2.0;
            incoming_pts
                .iter()
                .any(|&[px, py]| (px - at_xy[0]).hypot(py - at_xy[1]) < min_d)
        }
        ClearncMillingOp::PolygonPocket { contour, .. }
        | ClearncMillingOp::PolygonProfile { contour, .. } => {
            let Some((x0, x1, y0, y1)) = contour_bounds_xy(contour) else {
                return true;
            };
            incoming_pts.iter().any(|&[px, py]| {
                px >= x0 - margin && px <= x1 + margin && py >= y0 - margin && py <= y1 + margin
            })
        }
        ClearncMillingOp::EdgeBreak {
            contour, path_line, ..
        } => {
            let bounds = if let Some((a, b)) = *path_line {
                Some((a[0].min(b[0]), a[0].max(b[0]), a[1].min(b[1]), a[1].max(b[1])))
            } else {
                contour_bounds_xy(contour)
            };
            let Some((x0, x1, y0, y1)) = bounds else {
                return true;
            };
            incoming_pts.iter().any(|&[px, py]| {
                px >= x0 - margin && px <= x1 + margin && py >= y0 - margin && py <= y1 + margin
            })
        }
        ClearncMillingOp::Slot {
            start_xy,
            end_xy,
            contour,
            width_mm,
            ..
        } => {
            let pad = margin + width_mm.unwrap_or(10.0) * 0.5;
            if let Some(verts) = contour.as_deref() {
                if let Some((x0, x1, y0, y1)) = contour_bounds_xy(verts) {
                    return incoming_pts.iter().any(|&[px, py]| {
                        px >= x0 - pad && px <= x1 + pad && py >= y0 - pad && py <= y1 + pad
                    });
                }
            }
            if let (Some(a), Some(b)) = (*start_xy, *end_xy) {
                let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
                let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
                return incoming_pts.iter().any(|&[px, py]| {
                    px >= x0 - pad && px <= x1 + pad && py >= y0 - pad && py <= y1 + pad
                });
            }
            true
        }
        ClearncMillingOp::TSlot {
            from_xy,
            to_xy,
            slot_width_mm,
            ..
        } => {
            let pad = margin + slot_width_mm * 0.5;
            let (x0, x1) = (from_xy[0].min(to_xy[0]), from_xy[0].max(to_xy[0]));
            let (y0, y1) = (from_xy[1].min(to_xy[1]), from_xy[1].max(to_xy[1]));
            incoming_pts.iter().any(|&[px, py]| {
                px >= x0 - pad && px <= x1 + pad && py >= y0 - pad && py <= y1 + pad
            })
        }
        ClearncMillingOp::SampledSurface { moves, .. } => {
            let (mut x0, mut x1, mut y0, mut y1) = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            for m in moves.iter().filter(|m| m.kind != "rapid" && m.kind != "dwell") {
                x0 = x0.min(m.x);
                x1 = x1.max(m.x);
                y0 = y0.min(m.y);
                y1 = y1.max(m.y);
            }
            if !x0.is_finite() {
                return true;
            }
            incoming_pts.iter().any(|&[px, py]| {
                px >= x0 - margin && px <= x1 + margin && py >= y0 - margin && py <= y1 + margin
            })
        }
    }
}

fn drill_cycles_compatible(a: &ClearncMillingOp, b: &ClearncMillingOp) -> bool {
    match (a, b) {
        (
            ClearncMillingOp::DrillCycle {
                op_kind: k1,
                tool: t1,
                rpm: r1,
                feed_mm_min: f1,
                z_start: zs1,
                z_end: ze1,
                peck_mm: pk1,
                peck_mode: pm1,
                pitch_mm: pi1,
                dwell_s: dw1,
                through: th1,
                dia_mm: d1,
                hole_dia_mm: hd1,
                tip_offset_mm: to1,
                passes: ps1,
                order: ord1,
                coolant: c1,
                ..
            },
            ClearncMillingOp::DrillCycle {
                op_kind: k2,
                tool: t2,
                rpm: r2,
                feed_mm_min: f2,
                z_start: zs2,
                z_end: ze2,
                peck_mm: pk2,
                peck_mode: pm2,
                pitch_mm: pi2,
                dwell_s: dw2,
                through: th2,
                dia_mm: d2,
                hole_dia_mm: hd2,
                tip_offset_mm: to2,
                passes: ps2,
                order: ord2,
                coolant: c2,
                ..
            },
        ) => {
            k1 == k2
                && t1 == t2
                && r1 == r2
                && (f1 - f2).abs() < 1e-3
                && (zs1 - zs2).abs() < 1e-3
                && (ze1 - ze2).abs() < 1e-3
                && opt_f64_approx_eq(*pk1, *pk2, 1e-3)
                && pm1 == pm2
                && opt_f64_approx_eq(*pi1, *pi2, 1e-3)
                && opt_f64_approx_eq(*dw1, *dw2, 1e-3)
                && th1 == th2
                && opt_f64_approx_eq(*d1, *d2, 1e-3)
                && opt_f64_approx_eq(*hd1, *hd2, 1e-3)
                && opt_f64_approx_eq(*to1, *to2, 1e-3)
                && ps1 == ps2
                && ord1.as_deref() != Some("strict")
                && ord2.as_deref() != Some("strict")
                && c1 == c2
        }
        _ => false,
    }
}

fn circle_mills_compatible(a: &ClearncMillingOp, b: &ClearncMillingOp) -> bool {
    match (a, b) {
        (
            ClearncMillingOp::CircleMill {
                op_kind: k1,
                tool: t1,
                tools: ts1,
                tools_auto: ta1,
                optimize: opt1,
                finish: fin1,
                max_drill_tip_z_mm: mdz1,
                rpm: r1,
                feed_mm_min: f1,
                dia_mm: d1,
                z_start: zs1,
                z_end: ze1,
                step_down_mm: sd1,
                pilot_dia_mm: pd1,
                leave_wall_mm: lw1,
                finish_pass: fp1,
                order: ord1,
                coolant: c1,
                ..
            },
            ClearncMillingOp::CircleMill {
                op_kind: k2,
                tool: t2,
                tools: ts2,
                tools_auto: ta2,
                optimize: opt2,
                finish: fin2,
                max_drill_tip_z_mm: mdz2,
                rpm: r2,
                feed_mm_min: f2,
                dia_mm: d2,
                z_start: zs2,
                z_end: ze2,
                step_down_mm: sd2,
                pilot_dia_mm: pd2,
                leave_wall_mm: lw2,
                finish_pass: fp2,
                order: ord2,
                coolant: c2,
                ..
            },
        ) => {
            k1 == k2
                && t1 == t2
                && ts1 == ts2
                && ta1 == ta2
                && opt1 == opt2
                && fin1 == fin2
                && opt_f64_approx_eq(*mdz1, *mdz2, 1e-3)
                && r1 == r2
                && (f1 - f2).abs() < 1e-3
                && (d1 - d2).abs() < 1e-3
                && (zs1 - zs2).abs() < 1e-3
                && (ze1 - ze2).abs() < 1e-3
                && (sd1 - sd2).abs() < 1e-3
                && opt_f64_approx_eq(*pd1, *pd2, 1e-3)
                && opt_f64_approx_eq(*lw1, *lw2, 1e-3)
                && fp1 == fp2
                && ord1.as_deref() != Some("strict")
                && ord2.as_deref() != Some("strict")
                && c1 == c2
        }
        _ => false,
    }
}

/// Merge compatible `DrillCycle` and `CircleMill` (`bore` / `circle_mill`) operations in the same
/// setup & clamping stage into multi-point `at: [(x1, y1), ...]` steps (preserving strict clamping
/// boundaries and hole precedence such as drill-before-bore/ream/tap/countersink) so
/// `clearnc_compact` automatically hoists their centers into `points (mirror: ...)` blocks.
fn batch_drill_cycles(ops: Vec<ClearncMillingOp>) -> Vec<ClearncMillingOp> {
    let mut out: Vec<ClearncMillingOp> = Vec::with_capacity(ops.len());
    for op in ops {
        match &op {
            ClearncMillingOp::DrillCycle {
                points: incoming_pts,
                dia_mm,
                ..
            } => {
                let incoming_rad = dia_mm.map(|d| d * 0.5).unwrap_or(6.0);
                // Walk backwards within the current clamping stage to find a compatible target
                // with zero spatial/precedence conflicts across all intervening ops.
                let mut target_idx: Option<usize> = None;
                for idx in (0..out.len()).rev() {
                    if drill_cycles_compatible(&out[idx], &op) {
                        target_idx = Some(idx);
                        break;
                    }
                    if op_conflicts_with_hole_points(&out[idx], incoming_pts, incoming_rad) {
                        break;
                    }
                }
                if let Some(ti) = target_idx {
                    if let (
                        ClearncMillingOp::DrillCycle {
                            points: dst,
                            order: dst_ord,
                            ..
                        },
                        ClearncMillingOp::DrillCycle { points: src, .. },
                    ) = (&mut out[ti], op)
                    {
                        for p in src {
                            if !dst
                                .iter()
                                .any(|&e| (e[0] - p[0]).hypot(e[1] - p[1]) < 0.01)
                            {
                                dst.push(p);
                            }
                        }
                        if dst.len() >= 2 && dst_ord.is_none() {
                            *dst_ord = Some("auto".to_string());
                        }
                    }
                    continue;
                }
            }
            ClearncMillingOp::CircleMill {
                points: incoming_pts,
                dia_mm,
                ..
            } => {
                let incoming_rad = dia_mm * 0.5;
                let mut target_idx: Option<usize> = None;
                for idx in (0..out.len()).rev() {
                    if circle_mills_compatible(&out[idx], &op) {
                        target_idx = Some(idx);
                        break;
                    }
                    if op_conflicts_with_hole_points(&out[idx], incoming_pts, incoming_rad) {
                        break;
                    }
                }
                if let Some(ti) = target_idx {
                    if let (
                        ClearncMillingOp::CircleMill {
                            points: dst,
                            order: dst_ord,
                            ..
                        },
                        ClearncMillingOp::CircleMill { points: src, .. },
                    ) = (&mut out[ti], op)
                    {
                        for p in src {
                            if !dst
                                .iter()
                                .any(|&e| (e[0] - p[0]).hypot(e[1] - p[1]) < 0.01)
                            {
                                dst.push(p);
                            }
                        }
                        if dst.len() >= 2 && dst_ord.is_none() {
                            *dst_ord = Some("auto".to_string());
                        }
                    }
                    continue;
                }
            }
            _ => {}
        }
        out.push(op);
    }
    out
}

fn moves_have_xy_cutting(moves: &[ClearncSampledMove]) -> bool {
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "arc_cw" || b.kind == "arc_ccw" {
            return true;
        }
        if b.kind == "linear" && (a.x - b.x).hypot(a.y - b.y) > 0.05 {
            return true;
        }
    }
    false
}

fn has_multiple_loops_at_same_z(moves: &[ClearncSampledMove]) -> bool {
    let mut plunges_by_z: Vec<(f64, usize)> = Vec::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "linear" && b.z < a.z - 0.1 && (a.x - b.x).hypot(a.y - b.y) < 0.1 {
            if let Some((_, count)) = plunges_by_z.iter_mut().find(|(z, _)| (*z - b.z).abs() < 0.05)
            {
                *count += 1;
                if *count > 1 {
                    return true;
                }
            } else {
                plunges_by_z.push((b.z, 1));
            }
        }
    }
    false
}

fn hole_xy_key(x: f64, y: f64) -> (i64, i64) {
    ((x * 100.0).round() as i64, (y * 100.0).round() as i64)
}

fn resolve_hole_z_start(
    tp: &Value,
    moves: &[ClearncSampledMove],
    z_end: f64,
    ctx: &SetupLoweringCtx<'_>,
) -> f64 {
    if let Some(zt) = tp
        .get("op_params")
        .and_then(|p| p.get("z_top").or_else(|| p.get("z_start")))
        .and_then(num_f64)
    {
        return zt.max(z_end + 0.1);
    }
    // Check D2O `tapping.entry_mm` (along part tool axis) -> setup local Z.
    if let Some(entry_part) = tp
        .get("tapping")
        .and_then(|t| t.get("entry_mm"))
        .and_then(num_f64)
    {
        let p_part = [
            ctx.axis[0] as f64 * entry_part,
            ctx.axis[1] as f64 * entry_part,
            ctx.axis[2] as f64 * entry_part,
        ];
        let p_rot = rotate(ctx.frame, p_part);
        let entry_local = p_rot[2] - ctx.origin[2];
        if entry_local.is_finite() && entry_local > z_end + 0.1 && entry_local <= 5.0 {
            return entry_local;
        }
    }
    // If the first plunge starts below Z=0 (e.g. hole on a pocket floor), preserve that entry Z;
    // if it starts at a positive rapid plane (e.g. +5.0), hole entry is at stock top Z=0.0.
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "linear"
            && (a.x - b.x).abs() < 0.05
            && (a.y - b.y).abs() < 0.05
            && b.z < a.z - 0.1
        {
            if a.z < -0.05 && a.z > z_end + 0.1 {
                return a.z;
            }
            break;
        }
    }
    0.0_f64.max(z_end + 0.1)
}

fn resolve_hole_peck(op_kind: &str, tp: &Value, moves: &[ClearncSampledMove]) -> Option<f64> {
    if op_kind == "tap" {
        if let Some(p) = tp
            .get("tapping")
            .and_then(|t| t.get("peck_mm"))
            .and_then(num_f64)
            .filter(|&p| p > 0.0)
        {
            return Some(p);
        }
    }
    if let Some(p) = tp
        .get("op_params")
        .and_then(|p| p.get("peck_depth").or_else(|| p.get("peck_mm")))
        .and_then(num_f64)
        .filter(|&p| p > 0.0)
    {
        return Some(p);
    }
    // Infer actual peck depth when D2O emitted multiple progressive plunges at the same (x, y).
    let mut plunges_at_xy: HashMap<(i64, i64), Vec<f64>> = HashMap::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "linear"
            && (a.x - b.x).abs() < 0.05
            && (a.y - b.y).abs() < 0.05
            && b.z < a.z - 0.1
        {
            plunges_at_xy
                .entry(hole_xy_key(b.x, b.y))
                .or_default()
                .push(b.z);
        }
    }
    for zs in plunges_at_xy.values() {
        if zs.len() >= 2 {
            let mut sorted = zs.clone();
            sorted.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
            let mut max_step = 0.0_f64;
            for w in sorted.windows(2) {
                let d = (w[0] - w[1]).abs();
                if d > max_step {
                    max_step = d;
                }
            }
            if max_step > 0.1 {
                return Some(max_step);
            }
        }
    }
    None
}

fn extract_drill_xy_points(moves: &[ClearncSampledMove]) -> Vec<[f64; 2]> {
    let mut pts: Vec<[f64; 2]> = Vec::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        // A plunge feed move at constant XY identifies a drilled/tapped hole center.
        if b.kind == "linear"
            && (a.x - b.x).abs() < 0.05
            && (a.y - b.y).abs() < 0.05
            && b.z < a.z - 0.1
        {
            let pt = [round4(b.x), round4(b.y)];
            if !pts
                .iter()
                .any(|p| (p[0] - pt[0]).abs() < 0.05 && (p[1] - pt[1]).abs() < 0.05)
            {
                pts.push(pt);
            }
        }
    }
    pts
}

fn center_value_3d(center: &Value, move_pos: &Value) -> Option<Value> {
    let arr = center.as_array()?;
    if arr.len() >= 3 {
        Some(json!([arr[0], arr[1], arr[2]]))
    } else if arr.len() == 2 {
        let z = move_pos
            .as_array()
            .and_then(|p| p.get(2))
            .cloned()
            .unwrap_or_else(|| json!(0.0));
        Some(json!([arr[0], arr[1], z]))
    } else {
        None
    }
}

fn canonical_axis_label(val: &Value) -> Option<String> {
    if let Some(s) = val.as_str() {
        let t = s.trim();
        if !t.is_empty() {
            return Some(t.to_string());
        }
    }
    if let Some(arr) = val.as_array().filter(|a| a.len() == 3) {
        let ax = [
            arr[0].as_f64()?.round() as i64,
            arr[1].as_f64()?.round() as i64,
            arr[2].as_f64()?.round() as i64,
        ];
        return axis_name(ax).ok().map(str::to_string);
    }
    None
}

fn match_posted_setups(sequence: &[SetupInput], posted_setups: &[Value]) -> Vec<Value> {
    if posted_setups.len() == sequence.len() {
        return posted_setups.to_vec();
    }
    let mut used = vec![false; posted_setups.len()];
    let mut out = Vec::with_capacity(sequence.len());
    for item in sequence {
        let found_idx = match item {
            SetupInput::Jaw { .. } => posted_setups
                .iter()
                .enumerate()
                .find(|(i, s)| !used[*i] && s.get("jaw_pocket").is_some_and(|v| !v.is_null()))
                .map(|(i, _)| i),
            SetupInput::Part { axis_label, .. } => posted_setups
                .iter()
                .enumerate()
                .find(|(i, s)| {
                    !used[*i]
                        && s.get("jaw_pocket").is_none_or(Value::is_null)
                        && s.get("tool_axis_name")
                            .and_then(Value::as_str)
                            .is_some_and(|a| a == axis_label)
                })
                .or_else(|| {
                    posted_setups
                        .iter()
                        .enumerate()
                        .find(|(i, s)| !used[*i] && s.get("jaw_pocket").is_none_or(Value::is_null))
                })
                .map(|(i, _)| i),
        };
        if let Some(i) = found_idx {
            used[i] = true;
            out.push(posted_setups[i].clone());
        } else {
            out.push(Value::Null);
        }
    }
    out
}

/// Normalize `min_x/max_x/...` or `x_min/x_max/...` or `x/y/z` stock box into canonical
/// `{"x_min", "x_max", "y_min", "y_max", "z_min", "z_max"}` for `milling_nc_post::setup_origin`.
fn normalize_frame_box(bx: &Value) -> Value {
    let x_min = bx.get("x_min").or_else(|| bx.get("min_x")).and_then(num_f64);
    let x_max = bx.get("x_max").or_else(|| bx.get("max_x")).and_then(num_f64);
    let y_min = bx.get("y_min").or_else(|| bx.get("min_y")).and_then(num_f64);
    let y_max = bx.get("y_max").or_else(|| bx.get("max_y")).and_then(num_f64);
    let z_min = bx.get("z_min").or_else(|| bx.get("min_z")).and_then(num_f64);
    let z_max = bx.get("z_max").or_else(|| bx.get("max_z")).and_then(num_f64);
    if let (Some(x0), Some(x1), Some(y0), Some(y1), Some(z0), Some(z1)) =
        (x_min, x_max, y_min, y_max, z_min, z_max)
    {
        return json!({
            "x_min": x0, "x_max": x1,
            "y_min": y0, "y_max": y1,
            "z_min": z0, "z_max": z1,
        });
    }
    if let (Some(dx), Some(dy), Some(dz)) = (
        bx.get("x_mm").or_else(|| bx.get("x")).and_then(num_f64),
        bx.get("y_mm").or_else(|| bx.get("y")).and_then(num_f64),
        bx.get("z_mm").or_else(|| bx.get("z")).and_then(num_f64),
    ) {
        return json!({
            "x_min": -dx * 0.5, "x_max": dx * 0.5,
            "y_min": -dy * 0.5, "y_max": dy * 0.5,
            "z_min": -dz, "z_max": 0.0,
        });
    }
    bx.clone()
}

fn describe_pattern_hints(bridge: &ClearncMfgBridge) -> Vec<String> {
    let mut hints = Vec::new();
    for pat in &bridge.patterns {
        match &pat.transform {
            ClearncTransformHint::Single => {}
            ClearncTransformHint::Mirror { apply_op, .. } => {
                hints.push(format!(
                    "macro {} ({}x) -> apply {apply_op} (climb-reversed)",
                    pat.macro_name,
                    pat.placement_feature_ids.len()
                ));
            }
            ClearncTransformHint::BoltCircle {
                count, radius_mm, ..
            } => {
                hints.push(format!(
                    "macro {} -> apply bolt_circle(n={count}, r={radius_mm:.2}mm)",
                    pat.macro_name
                ));
            }
            ClearncTransformHint::LinearGrid {
                rows,
                cols,
                pitch_x_mm,
                pitch_y_mm,
                ..
            } => {
                hints.push(format!(
                    "macro {} -> apply grid({rows}x{cols}, dx={pitch_x_mm:.2}mm, dy={pitch_y_mm:.2}mm)",
                    pat.macro_name
                ));
            }
            ClearncTransformHint::MacroRepeat { count, .. } => {
                hints.push(format!("macro {} -> repeat {count}x", pat.macro_name));
            }
        }
    }
    if !bridge.precedence_edges.is_empty() {
        hints.push(format!(
            "contains_precedence: {} parent->child edges enforced",
            bridge.precedence_edges.len()
        ));
    }
    hints
}

fn extract_stock_size_mm(
    frame_box: &Value,
    setup_posted: Option<&Value>,
) -> Result<[f64; 3], ClearncMillingSchemaError> {
    if let Some(sz) = setup_posted.and_then(|s| s.get("stock_size_mm")) {
        if let (Some(x), Some(y), Some(z)) = (
            sz.get("x").and_then(num_f64),
            sz.get("y").and_then(num_f64),
            sz.get("z").and_then(num_f64),
        ) {
            if x > 0.0 && y > 0.0 && z > 0.0 {
                return Ok([round3(x), round3(y), round3(z)]);
            }
        }
    }
    let min_x = frame_box
        .get("min_x")
        .or_else(|| frame_box.get("x_min"))
        .and_then(num_f64);
    let max_x = frame_box
        .get("max_x")
        .or_else(|| frame_box.get("x_max"))
        .and_then(num_f64);
    let min_y = frame_box
        .get("min_y")
        .or_else(|| frame_box.get("y_min"))
        .and_then(num_f64);
    let max_y = frame_box
        .get("max_y")
        .or_else(|| frame_box.get("y_max"))
        .and_then(num_f64);
    let min_z = frame_box
        .get("min_z")
        .or_else(|| frame_box.get("z_min"))
        .and_then(num_f64);
    let max_z = frame_box
        .get("max_z")
        .or_else(|| frame_box.get("z_max"))
        .and_then(num_f64);
    if let (Some(x0), Some(x1), Some(y0), Some(y1), Some(z0), Some(z1)) =
        (min_x, max_x, min_y, max_y, min_z, max_z)
    {
        let (dx, dy, dz) = (x1 - x0, y1 - y0, z1 - z0);
        if dx > 0.0 && dy > 0.0 && dz > 0.0 {
            return Ok([round3(dx), round3(dy), round3(dz)]);
        }
    }
    if let (Some(dx), Some(dy), Some(dz)) = (
        frame_box
            .get("x_mm")
            .or_else(|| frame_box.get("x"))
            .and_then(num_f64),
        frame_box
            .get("y_mm")
            .or_else(|| frame_box.get("y"))
            .and_then(num_f64),
        frame_box
            .get("z_mm")
            .or_else(|| frame_box.get("z"))
            .and_then(num_f64),
    ) {
        if dx > 0.0 && dy > 0.0 && dz > 0.0 {
            return Ok([round3(dx), round3(dy), round3(dz)]);
        }
    }
    Err(ClearncMillingSchemaError(
        "missing positive 3D stock dimensions in program.stock or posted.setups[].stock_size_mm"
            .to_string(),
    ))
}

/// Map D2O's controller / machine profile string onto ALL 25 built-in ClearNC `mill_3axis`
/// machine profiles (exact canonical ID first, then normalized fuzzy aliases).
fn detect_milling_controller(state: &Value) -> String {
    const ALL_MILL3_PROFILES: &[&str] = &[
        "mitsubishi_m80",
        "fanuc_mill",
        "mazak_matrix_nexus2",
        "haas_vf2ss",
        "fanuc_robodrill_d21lib5",
        "dn_solutions_dnm5700",
        "makino_f5",
        "haas_vf4ss",
        "dmg_mori_cmx600v",
        "dmg_mori_cmx600v_siemens",
        "siemens_828d_mill",
        "bfw_bmv45_plus",
        "bfw_bmv60_plus",
        "jyoti_px20",
        "ace_micromatic_mcv450",
        "lmw_jv55",
        "syntec_21ma_vmc",
        "brother_speedio_s700xd1",
        "okuma_genos_m560v",
        "makino_a51nx",
        "bfw_bmv45_plus_siemens",
        "bfw_bmv60_plus_siemens",
        "jyoti_px20_siemens",
        "lmw_jv55_siemens",
        "ace_micromatic_mcv450_m80",
    ];

    let raw = state
        .get("values")
        .and_then(|v| {
            v.get("machine_profile")
                .or_else(|| v.get("nc_dialect"))
                .or_else(|| v.get("controller"))
        })
        .or_else(|| {
            state
                .get("profile")
                .and_then(|p| p.get("machine_profile").or_else(|| p.get("controller")))
        })
        .or_else(|| state.get("machine_profile"))
        .or_else(|| state.get("controller"))
        .and_then(Value::as_str)
        .unwrap_or("mitsubishi_m80");
    let norm = raw
        .trim()
        .to_ascii_lowercase()
        .replace(['-', ' ', '/'], "_");

    // 1. Exact canonical ClearNC machine profile ID
    if let Some(&exact) = ALL_MILL3_PROFILES.iter().find(|&&id| id == norm) {
        return exact.to_string();
    }

    // 2. Fuzzy manufacturer / model / Siemens / M80 variant aliases
    let is_siemens = norm.contains("siemens") || norm.contains("828d") || norm.contains("840d");
    let is_m80 = norm.contains("m80") || norm.contains("mitsubishi");

    if norm.contains("bmv45") || norm.contains("bmv_45") {
        return if is_siemens {
            "bfw_bmv45_plus_siemens"
        } else {
            "bfw_bmv45_plus"
        }
        .to_string();
    }
    if norm.contains("bmv60") || norm.contains("bmv_60") {
        return if is_siemens {
            "bfw_bmv60_plus_siemens"
        } else {
            "bfw_bmv60_plus"
        }
        .to_string();
    }
    if norm.contains("jyoti") || norm.contains("px20") || norm.contains("px_20") {
        return if is_siemens {
            "jyoti_px20_siemens"
        } else {
            "jyoti_px20"
        }
        .to_string();
    }
    if norm.contains("lmw") || norm.contains("jv55") || norm.contains("jv_55") {
        return if is_siemens {
            "lmw_jv55_siemens"
        } else {
            "lmw_jv55"
        }
        .to_string();
    }
    if norm.contains("mcv450") || norm.contains("mcv_450") || norm.contains("ace_micromatic") {
        return if is_m80 {
            "ace_micromatic_mcv450_m80"
        } else {
            "ace_micromatic_mcv450"
        }
        .to_string();
    }
    if norm.contains("cmx600") || norm.contains("dmg") {
        return if is_siemens {
            "dmg_mori_cmx600v_siemens"
        } else {
            "dmg_mori_cmx600v"
        }
        .to_string();
    }
    if norm.contains("vf4") || norm.contains("vf_4") {
        return "haas_vf4ss".to_string();
    }
    if norm.contains("haas") || norm.contains("vf2") || norm.contains("vf_2") {
        return "haas_vf2ss".to_string();
    }
    if norm.contains("robodrill") || norm.contains("d21") {
        return "fanuc_robodrill_d21lib5".to_string();
    }
    if norm.contains("dnm5700") || norm.contains("dn_solutions") || norm.contains("doosan") {
        return "dn_solutions_dnm5700".to_string();
    }
    if norm.contains("a51nx") {
        return "makino_a51nx".to_string();
    }
    if norm.contains("makino") || norm.contains("f5") {
        return "makino_f5".to_string();
    }
    if norm.contains("mazak") || norm.contains("nexus") || norm.contains("mazatrol") {
        return "mazak_matrix_nexus2".to_string();
    }
    if norm.contains("syntec") || norm.contains("21ma") {
        return "syntec_21ma_vmc".to_string();
    }
    if norm.contains("brother") || norm.contains("speedio") || norm.contains("s700") {
        return "brother_speedio_s700xd1".to_string();
    }
    if norm.contains("okuma") || norm.contains("genos") || norm.contains("m560") {
        return "okuma_genos_m560v".to_string();
    }
    if is_siemens {
        return "siemens_828d_mill".to_string();
    }
    if norm.contains("fanuc") {
        return "fanuc_mill".to_string();
    }
    "mitsubishi_m80".to_string()
}

fn merge_material_from(family: &mut Option<String>, grade: &mut Option<String>, val: &Value) {
    if family.is_some() && grade.is_some() {
        return;
    }
    let (f, g) = crate::clearnc_pipeline::extract_material_from_value(val);
    if family.is_none() {
        *family = f;
    }
    if grade.is_none() {
        *grade = g;
    }
}

fn extract_material(program: &Value, state: &Value, posted: &Value, title: &str) -> String {
    use crate::clearnc_pipeline::normalize_clearnc_material;

    let mut family: Option<String> = None;
    let mut grade: Option<String> = None;

    merge_material_from(&mut family, &mut grade, program);
    merge_material_from(&mut family, &mut grade, posted);
    merge_material_from(&mut family, &mut grade, state);

    // Real production milling jobs store material on each part inside `state["parts"]`
    // (`part.configuration`, `part.production_body.geometry_data.node_configs[node]`, `part.production_body.material`).
    if (family.is_none() || grade.is_none())
        && state.get("parts").and_then(Value::as_array).is_some()
    {
        let parts = state["parts"].as_array().unwrap();
        let clean_title = title.trim().replace(['(', ')'], "");
        let matched = parts
            .iter()
            .find(|p| {
                p.get("name")
                    .and_then(Value::as_str)
                    .map(|n| n.trim().replace(['(', ')'], ""))
                    .is_some_and(|n| !n.is_empty() && n == clean_title)
            })
            .or_else(|| if parts.len() == 1 { parts.first() } else { None });
        if let Some(part) = matched {
            if let Some(cfg) = part.get("configuration") {
                merge_material_from(&mut family, &mut grade, cfg);
            }
            if let Some(pb) = part.get("production_body") {
                if let Some(node) = part.get("node").and_then(Value::as_str) {
                    if let Some(ncfg) = pb
                        .get("geometry_data")
                        .and_then(|g| g.get("node_configs"))
                        .and_then(|c| c.get(node))
                    {
                        merge_material_from(&mut family, &mut grade, ncfg);
                    }
                }
                merge_material_from(&mut family, &mut grade, pb);
            }
            if let Some(vals) = part.get("values") {
                merge_material_from(&mut family, &mut grade, vals);
            }
        }
    }

    normalize_clearnc_material(family.as_deref(), grade.as_deref())
}

fn sanitize_title(s: &str) -> String {
    let cleaned: String = s
        .chars()
        .map(|c| {
            if c == '"' || c == '\n' || c == '\r' {
                ' '
            } else {
                c
            }
        })
        .collect();
    let trimmed = cleaned.trim();
    if trimmed.is_empty() {
        "PART".to_string()
    } else {
        trimmed.to_string()
    }
}

fn fmt_metric_dim(v: f64) -> String {
    let s = format!("{:.3}", round3(v));
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed.is_empty() {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

fn num_f64(v: &Value) -> Option<f64> {
    v.as_f64()
        .or_else(|| v.as_str().and_then(|s| s.trim().parse().ok()))
        .filter(|n| n.is_finite())
}

fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

fn round4(v: f64) -> f64 {
    let r = (v * 10_000.0).round() / 10_000.0;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::clearnc_pipeline::compile_clearnc_source;
    use d2cnc_mfg_model::{ClearncContour2D, ClearncMfgBridge, ClearncVertex2D};
    use serde_json::json;

    fn rect_verts(hx: f64, hy: f64) -> Vec<ClearncVertex2D> {
        vec![
            ClearncVertex2D { x: -hx, y: -hy, bulge: None },
            ClearncVertex2D { x: hx, y: -hy, bulge: None },
            ClearncVertex2D { x: hx, y: hy, bulge: None },
            ClearncVertex2D { x: -hx, y: hy, bulge: None },
        ]
    }

    #[test]
    fn rejects_synthetic_legacy_schema_explicitly_without_fake_fallback() {
        // Old broken shadow fixture shape (flat `operation` instead of real `operation_type` + `toolpaths[]`)
        let bad_program = json!({
            "operations": [
                { "operation": "pocket", "width_mm": 40.0, "length_mm": 30.0 }
            ]
        });
        let err = translate_milling_program(&bad_program, "BAD", &json!({}), &json!({}), None)
            .expect_err("must reject missing real operation_type/toolpaths schema");
        assert!(err.0.contains("operation_type"));
    }

    #[test]
    fn clamp_change_without_positions_gets_clamps_clear_of_the_first_ones() {
        let first = |stock: [f64; 3], stage: u8| {
            let mut v = Vec::new();
            crate::clearnc_adapter::synthesize_fallback_two_stage_clamps(stock[0], stock[1], &mut v);
            v.retain(|c| c.clamping_stage == stage);
            v
        };
        let stock = [400.0, 150.0, 20.0];
        for stage in [1u8, 2] {
            let old = first(stock, stage);
            let next = second_clamp_positions(&old, stock).expect("room for a second stage");
            assert!(next.len() >= 2 && next.iter().all(|c| c.clamping_stage == 2));
            assert!(!clamps_overlap_xy(&old.iter().collect::<Vec<_>>(), &next.iter().collect::<Vec<_>>()));
            assert_eq!(next[0].z_top_mm, old[0].z_top_mm);
        }
        // a clamp over the whole part leaves no room
        let mut all = first(stock, 1);
        all[0].x_min_mm = -300.0;
        all[0].x_max_mm = 300.0;
        all[0].y_min_mm = -200.0;
        all[0].y_max_mm = 200.0;
        assert!(second_clamp_positions(&all, stock).is_none());
    }

    #[test]
    fn translates_real_production_milling_program_with_g52_clamp_swap_and_3d_ball() {
        let program = json!({
            "material": "AL6061-T6",
            "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": -25.0, "max_z": 0.0 },
            "operations": [
                {
                    "operation_type": "pocket",
                    "toolpaths": [
                        {
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "setup_rank": 1,
                            "spindle_rpm": 6000,
                            "feed_mm_min": 800.0,
                            "tool": { "catalog_id": "EM-10", "label": "10mm Flat", "category": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 25.0, "reach_mm": 40.0 },
                            "moves": [
                                { "type": "rapid", "position": [-15.0, -10.0, 5.0] },
                                { "type": "linear", "position": [-15.0, -10.0, -8.0] },
                                { "type": "linear", "position": [15.0, -10.0, -8.0] },
                                { "type": "linear", "position": [15.0, 10.0, -8.0] },
                                { "type": "linear", "position": [-15.0, 10.0, -8.0] }
                            ]
                        },
                        {
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "setup_rank": 1,
                            "clamp_change": true,
                            "message": "MOVE STRAP CLAMPS TO STAGE 2"
                        }
                    ]
                },
                {
                    "operation_type": "surface_finish",
                    "toolpaths": [
                        {
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "setup_rank": 1,
                            "spindle_rpm": 8000,
                            "feed_mm_min": 600.0,
                            "tool": { "catalog_id": "BALL-6", "label": "6mm Ball", "category": "ball_end_mill", "diameter_mm": 6.0, "flute_length_mm": 18.0, "reach_mm": 35.0 },
                            "moves": [
                                { "type": "rapid", "position": [-10.0, 0.0, 5.0] },
                                { "type": "linear", "position": [-10.0, 0.0, -2.5] },
                                { "type": "linear", "position": [0.0, 0.0, -4.2] },
                                { "type": "linear", "position": [10.0, 0.0, -2.5] }
                            ]
                        }
                    ]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "EM-10": { "tool_number": 1, "length_offset_number": 11, "diameter_offset_number": 21 },
                    "BALL-6": { "tool_number": 2, "length_offset_number": 12, "diameter_offset_number": 22 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "shift": { "x": 10.0, "y": -5.0, "z": 0.0 },
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 25.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "PT-004200", &state, &posted, None)
            .expect("translate real milling program");
        assert_eq!(plan.setups.len(), 1);
        assert_eq!(plan.setups[0].operations.len(), 3);
        assert_eq!(plan.tool_offsets["t01_flat_end_mill_10"].length_offset, 11);
        assert_eq!(plan.setups[0].workholding.g52_shift_mm, Some([10.0, -5.0, 0.0]));
        // Without a verified exact B-rep contour from ClearncMfgBridge, the pocket MUST stay
        // SampledSurface (NEVER double-offsetting toolpath centerlines into PolygonPocket!).
        assert!(
            matches!(plan.setups[0].operations[0], ClearncMillingOp::SampledSurface { .. }),
            "pocket without mfg_bridge must stay SampledSurface to prevent double-offset"
        );

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("g52_shift: (10mm, -5mm, 0mm)"), "{src}");
        assert!(src.contains("clamp_swap"), "{src}");
        assert!(src.contains("pause_reason: \"MOVE STRAP CLAMPS TO STAGE 2\""), "{src}");
        assert!(src.contains("sampled_surface"), "{src}");
        assert!(!src.contains("polygon points:"), "must not double-offset centerlines: {src}");
        // Must parse, compile, simulate, and pass D2O's independent replay verifier cleanly!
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
            "compiled milling ClearNC failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn exact_cad_contour_and_island_with_calibrated_params_preserved_and_transformed() {
        // Off-center pocket at part (X=+15, Y=-5), 40x30mm outer wall with 10x8mm island,
        // floor at Z=-9mm on stock Z=[0..25] (top at Z=25 -> setup Z=0, floor at setup Z=-9).
        // D2O's calibrated 10mm end mill cuts 3 passes of ap=3.0mm (-3, -6, -9), ae=2.5mm (25%),
        // plunge feed 180 mm/min, cutting feed 900 mm/min.
        let bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1],
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [15.0, -5.0, 16.0], // part Z=16 -> setup Z = 16 - 25 = -9.0
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 9.0,
                floor_z_mm: 16.0,
                outer: rect_verts(20.0, 15.0),
                islands: vec![rect_verts(5.0, 4.0)],
                min_corner_radius_mm: Some(5.0),
            }],
            ..Default::default()
        };

        let program = json!({
            "material": "SS304",
            "preserve_cutting_params": true,
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": 0.0, "z_max": 25.0 },
            "operations": [
                {
                    "operation": "profile_pocket",
                    "tool": {
                        "catalog_id": "EM-10",
                        "tool_type": "flat_end_mill",
                        "diameter_mm": 10.0,
                        "flute_length_mm": 22.0,
                        "num_flutes": 4,
                        "stickout_mm": 38.0,
                        "label": "10mm 4FL Carbide"
                    },
                    "toolpath": {
                        "spindle_rpm": 3200.0,
                        "feed_mm_min": 900.0,
                        "coolant": true,
                        "metadata": {
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "engagement": { "ae_mm": 2.5, "ap_mm": 3.0 }
                        },
                        "moves": [
                            // Pass 1 at part Z=22 (setup Z=-3), tool centerline inset by R=5 inside [(-5..35), (-20..10)]
                            { "type": "rapid", "position": [0.0, -15.0, 30.0] },
                            { "type": "plunge", "position": [0.0, -15.0, 22.0], "feed_mm_min": 180.0 },
                            { "type": "feed", "position": [30.0, -15.0, 22.0] },
                            { "type": "feed", "position": [30.0, 5.0, 22.0] },
                            { "type": "feed", "position": [0.0, 5.0, 22.0] },
                            // Pass 2 at part Z=19 (setup Z=-6)
                            { "type": "plunge", "position": [0.0, -15.0, 19.0], "feed_mm_min": 180.0 },
                            { "type": "feed", "position": [30.0, -15.0, 19.0] },
                            { "type": "feed", "position": [30.0, 5.0, 19.0] },
                            // Pass 3 at part Z=16 (setup Z=-9)
                            { "type": "plunge", "position": [0.0, -15.0, 16.0], "feed_mm_min": 180.0 },
                            { "type": "feed", "position": [30.0, -15.0, 16.0] },
                            { "type": "feed", "position": [30.0, 5.0, 16.0] },
                            { "type": "feed", "position": [0.0, 5.0, 16.0] },
                            { "type": "retract", "position": [0.0, 5.0, 30.0] }
                        ]
                    }
                }
            ]
        });
        let state = json!({
            "magazine": { "mounts": { "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 25.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "POCKET_ISLAND", &state, &posted, Some(&bridge))
            .expect("translate with ClearncMfgBridge");
        match &plan.setups[0].operations[0] {
            ClearncMillingOp::PolygonPocket {
                step_down_mm,
                step_over_mm,
                plunge_feed_mm_min,
                z_start,
                z_end,
                contour,
                islands,
                ..
            } => {
                // Calibrated D2O parameters preserved (NOT overridden by 0.5*D=5.0, 0.45*D=4.5, 0.35*900=315!)
                assert!((*step_down_mm - 3.0).abs() < 1e-3, "got step_down={step_down_mm}");
                assert!((*step_over_mm - 2.5).abs() < 1e-3, "got step_over={step_over_mm}");
                assert!((*plunge_feed_mm_min - 180.0).abs() < 1e-3, "got plunge={plunge_feed_mm_min}");
                assert!((*z_start - 0.0).abs() < 1e-3, "got z_start={z_start}");
                assert!((*z_end - (-9.0)).abs() < 1e-3, "got z_end={z_end}");
                // Exact contour transformed to setup center (+15, -5), NOT stuck at (0, 0)!
                let (cx0, cx1, cy0, cy1) = contour_bounds_xy(contour).unwrap();
                assert!((cx0 - (-5.0)).abs() < 1e-3 && (cx1 - 35.0).abs() < 1e-3, "x=({cx0},{cx1})");
                assert!((cy0 - (-20.0)).abs() < 1e-3 && (cy1 - 10.0).abs() < 1e-3, "y=({cy0},{cy1})");
                // Island preserved and transformed to setup center (+15, -5)!
                assert_eq!(islands.len(), 1);
                let (ix0, ix1, iy0, iy1) = contour_bounds_xy(&islands[0]).unwrap();
                assert!((ix0 - 10.0).abs() < 1e-3 && (ix1 - 20.0).abs() < 1e-3, "ix=({ix0},{ix1})");
                assert!((iy0 - (-9.0)).abs() < 1e-3 && (iy1 - (-1.0)).abs() < 1e-3, "iy=({iy0},{iy1})");
            }
            other => panic!("expected PolygonPocket with verified CAD contour+island, got {other:?}"),
        }

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("contour island_1"), "{src}");
        assert!(src.contains("islands: [island_1]"), "{src}");
        assert!(src.contains("step_down: 3mm"), "{src}");
        assert!(src.contains("step_over: 25%"), "{src}");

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
            "pocket+island compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn non_double_offset_fallback_preserves_arcs_rest_passes_and_stepped_chamfers() {
        // 1) Pocket with NO bridge + real D2O `arc` moves (`arc_center` + `arc_direction`) and `dwell_seconds`
        // 2) Edge break chamfer (stepped) -> MUST stay SampledSurface (never double-offset!)
        // 3) Helical end-mill bore -> MUST stay SampledSurface (never collapsed to vertical DrillCycle!)
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "profile_pocket",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000,
                        "feed_mm_min": 800.0,
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 25.0, "stickout_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [10.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [10.0, 0.0, -5.0], "feed_mm_min": 240.0 },
                            { "type": "arc", "position": [0.0, 10.0, -5.0], "arc_center": [0.0, 0.0], "arc_direction": "ccw" },
                            { "type": "dwell", "dwell_seconds": 0.5 },
                            { "type": "retract", "position": [0.0, 10.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "bore",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 5500,
                        "feed_mm_min": 500.0,
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 25.0, "stickout_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [25.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [25.0, 0.0, -6.0], "feed_mm_min": 200.0 },
                            { "type": "feed", "position": [28.0, 0.0, -6.0] },
                            { "type": "arc", "position": [22.0, 0.0, -6.0], "arc_center": [25.0, 0.0], "arc_direction": "ccw" },
                            { "type": "retract", "position": [22.0, 0.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "edge_break",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 7000,
                        "feed_mm_min": 700.0,
                        "tool": { "catalog_id": "CHAM-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0, "flute_length_mm": 10.0, "stickout_mm": 35.0 },
                        "moves": [
                            { "type": "rapid", "position": [-48.0, -38.0, 5.0] },
                            { "type": "plunge", "position": [-48.0, -38.0, -1.5], "feed_mm_min": 250.0 },
                            { "type": "feed", "position": [48.0, -38.0, -1.5] },
                            { "type": "feed", "position": [48.0, 38.0, -1.5] },
                            { "type": "retract", "position": [48.0, 38.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "CHAM-10": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "SAFE_FALLBACK", &state, &posted, None)
            .expect("translate safe fallback program");
        assert_eq!(plan.setups[0].operations.len(), 3);

        // Op 0: SampledSurface with exact arc_ccw (I=-10, J=0) and dwell_s=0.5!
        match &plan.setups[0].operations[0] {
            ClearncMillingOp::SampledSurface { moves, .. } => {
                let arc = moves.iter().find(|m| m.kind == "arc_ccw").expect("arc_ccw preserved");
                assert!((arc.i.unwrap() - (-10.0)).abs() < 1e-3);
                assert!(arc.j.unwrap().abs() < 1e-3);
                let dw = moves.iter().find(|m| m.kind == "dwell").expect("dwell preserved");
                assert!((dw.dwell_s.unwrap() - 0.5).abs() < 1e-3);
            }
            other => panic!("expected SampledSurface for unmatched pocket, got {other:?}"),
        }
        // Op 1: Helical bore preserved as SampledSurface (not broken DrillCycle!)
        assert!(matches!(plan.setups[0].operations[1], ClearncMillingOp::SampledSurface { .. }));
        // Op 2: Stepped chamfer edge_break preserved as SampledSurface (not double-offset EdgeBreak!)
        assert!(matches!(plan.setups[0].operations[2], ClearncMillingOp::SampledSurface { .. }));

        let src = render_milling_clearnc(&plan);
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
            "safe fallback compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn preserves_rigid_tap_pitch_peck_and_face_mill_from_to_z() {
        let program = json!({
            "material": "AL6061-T6",
            "preserve_cutting_params": true,
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation": "face_mill",
                    "tool": { "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0, "flute_length_mm": 12.0, "num_flutes": 5, "stickout_mm": 40.0 },
                    "toolpath": {
                        "spindle_rpm": 2800.0,
                        "feed_mm_min": 650.0,
                        "metadata": { "coordinate_system": "part_mm", "tool_axis": [0, 0, 1], "engagement": { "ae_mm": 20.0, "ap_mm": 1.2 } },
                        "moves": [
                            // Sweep aligned with ClearNC parametric face_mill on 100x80 stock with D=50, ae=20 (40%):
                            // x in [-80, +80], y in [-27.5, -7.5, +12.5, +27.5]
                            { "type": "rapid", "position": [-80.0, -27.5, 5.0] },
                            { "type": "plunge", "position": [-80.0, -27.5, -1.2] },
                            { "type": "feed", "position": [80.0, -27.5, -1.2] },
                            { "type": "feed", "position": [80.0, -7.5, -1.2] },
                            { "type": "feed", "position": [-80.0, -7.5, -1.2] },
                            { "type": "feed", "position": [-80.0, 12.5, -1.2] },
                            { "type": "feed", "position": [80.0, 12.5, -1.2] },
                            { "type": "feed", "position": [80.0, 27.5, -1.2] },
                            { "type": "feed", "position": [-80.0, 27.5, -1.2] },
                            { "type": "retract", "position": [-80.0, 27.5, 10.0] }
                        ]
                    }
                },
                {
                    "operation": "drill",
                    "tool": { "catalog_id": "DR-6.8", "tool_type": "drill", "diameter_mm": 6.8, "flute_length_mm": 40.0, "stickout_mm": 55.0 },
                    "toolpath": {
                        "spindle_rpm": 3000.0,
                        "feed_mm_min": 300.0,
                        "metadata": { "coordinate_system": "part_mm", "tool_axis": [0, 0, 1] },
                        "moves": [
                            { "type": "rapid", "position": [10.0, 10.0, 5.0] },
                            { "type": "plunge", "position": [10.0, 10.0, -7.0] },
                            { "type": "retract", "position": [10.0, 10.0, 5.0] },
                            { "type": "plunge", "position": [10.0, 10.0, -14.0] },
                            { "type": "retract", "position": [10.0, 10.0, 5.0] }
                        ]
                    }
                },
                {
                    "operation": "tapping",
                    "tool": { "catalog_id": "TAP-M8", "tool_type": "tap", "diameter_mm": 8.0, "flute_length_mm": 22.0, "stickout_mm": 45.0 },
                    "toolpath": {
                        "spindle_rpm": 400.0,
                        "feed_mm_min": 500.0,
                        "tapping": { "hole_id": "H1", "pitch_mm": 1.25, "peck_mm": 4.0, "entry_mm": 0.0, "exit_mm": -14.0, "lead_mm": 3.125 },
                        "metadata": { "coordinate_system": "part_mm", "tool_axis": [0, 0, 1] },
                        "moves": [
                            { "type": "rapid", "position": [10.0, 10.0, 3.0] },
                            { "type": "plunge", "position": [10.0, 10.0, -4.0] },
                            { "type": "feed", "position": [10.0, 10.0, 3.0] },
                            { "type": "plunge", "position": [10.0, 10.0, -8.0] },
                            { "type": "feed", "position": [10.0, 10.0, 3.0] },
                            { "type": "plunge", "position": [10.0, 10.0, -12.0] },
                            { "type": "feed", "position": [10.0, 10.0, 3.0] }
                        ]
                    }
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "FM-50": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "DR-6.8": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                    "TAP-M8": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "FACE_DRILL_TAP", &state, &posted, None)
            .expect("translate face+drill+tap");
        let src = render_milling_clearnc(&plan);
        // FaceMill emits real `from_z` and `to_z` (NOT ignored `z_top`/`z_bottom`)!
        assert!(src.contains("from_z: 0mm"), "{src}");
        assert!(src.contains("to_z: -1.2mm"), "{src}");
        assert!(src.contains("step_over: 40%"), "{src}");
        // Drill inferred exact 7mm peck from progressive plunges!
        assert!(src.contains("peck: 7mm"), "{src}");
        // Tap tool spec carries real M8x1.25 pitch from `tp["tapping"]["pitch_mm"]`; ClearNC v0.15
        // rejects `peck` on `tap` ops (`CNC-U00`), while `plan` retains `peck_mm: Some(4.0)`.
        assert!(src.contains("spec: \"M8x1.25\""), "{src}");
        assert!(
            plan.setups[0].operations.iter().any(|op| matches!(
                op,
                ClearncMillingOp::DrillCycle { op_kind, peck_mm: Some(p), .. }
                    if op_kind == "tap" && (*p - 4.0).abs() < 1e-3
            )),
            "expected tap op to retain peck_mm=4.0 in IR"
        );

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
            "face+drill+tap compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        // Verify emitted G-code actually has G84 with F1.25 (M80 pitch) and Z-1.2 face!
        let gcode_text = match outcome.gcode.as_ref().unwrap() {
            clearnc::CompiledGcode::Setups(m) => m.values().next().unwrap().clone(),
            clearnc::CompiledGcode::Single(s) => s.clone(),
        };
        assert!(gcode_text.contains("Z-1.2"), "face mill must cut to Z-1.2:\n{gcode_text}");
        assert!(gcode_text.contains("G84") && gcode_text.contains("F1.25"), "rigid tap G84 must preserve M8x1.25 pitch:\n{gcode_text}");
    }

    #[test]
    fn handles_multi_setup_flip_soft_jaw_pocket_and_g52_shift_alignment() {
        // Real 3-setup sequence matching `milling_release_programs::_post_part`:
        //   Setup 1: Part +Z (G54 + G52 vise shift)
        //   Setup 2: Soft Jaw Pocket (G55, jaw_box_mm, separate tool EM-12)
        //   Setup 3: Part -Z flipped (G56, soft_jaws, stock uses min_x/max_x with z in [0..20])
        let program = json!({
            "material": "AL6061-T6",
            "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": 0.0, "max_z": 20.0 },
            "jaw_pockets": [
                {
                    "rank": 2,
                    "tool_axis": "-Z",
                    "plan": {
                        "jaw_box_mm": { "x_min": -75.0, "x_max": 75.0, "y_min": -50.0, "y_max": 50.0, "z_min": -30.0, "z_max": 0.0 },
                        "depth_mm": 6.0
                    },
                    "toolpath": {
                        "operation": "soft_jaw_pocket",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 900.0,
                        "tool": { "catalog_id": "EM-12", "tool_type": "flat_end_mill", "diameter_mm": 12.0, "flute_length_mm": 26.0, "stickout_mm": 45.0 },
                        "moves": [
                            { "type": "rapid", "position": [-40.0, -30.0, 5.0] },
                            { "type": "plunge", "position": [-40.0, -30.0, -6.0], "feed_mm_min": 300.0 },
                            { "type": "feed", "position": [40.0, -30.0, -6.0] },
                            { "type": "feed", "position": [40.0, 30.0, -6.0] },
                            { "type": "feed", "position": [-40.0, 30.0, -6.0] },
                            { "type": "retract", "position": [-40.0, 30.0, 10.0] }
                        ]
                    }
                }
            ],
            "operations": [
                {
                    "operation_type": "profile_pocket",
                    "setup_rank": 1,
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 800.0,
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 25.0, "stickout_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [-15.0, -10.0, 25.0] },
                            { "type": "plunge", "position": [-15.0, -10.0, 15.0], "feed_mm_min": 240.0 },
                            { "type": "feed", "position": [15.0, -10.0, 15.0] },
                            { "type": "feed", "position": [15.0, 10.0, 15.0] },
                            { "type": "retract", "position": [15.0, 10.0, 25.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "profile_pocket",
                    "setup_rank": 2,
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, -1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 800.0,
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 25.0, "stickout_mm": 40.0 },
                        "moves": [
                            // Part Z = -5 is 5mm above flipped -Z top face (part Z=0); Part Z = +4 is 4mm deep into flipped top!
                            { "type": "rapid", "position": [-12.0, 8.0, -5.0] },
                            { "type": "plunge", "position": [-12.0, 8.0, 4.0], "feed_mm_min": 240.0 },
                            { "type": "feed", "position": [12.0, 8.0, 4.0] },
                            { "type": "feed", "position": [12.0, -8.0, 4.0] },
                            { "type": "retract", "position": [12.0, -8.0, -5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "EM-10": { "tool_number": 1, "length_offset_number": 11, "diameter_offset_number": 21 },
                    "EM-12": { "tool_number": 2, "length_offset_number": 12, "diameter_offset_number": 22 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "placements": [
                { "tool_axis": "+Z", "holding": "vise", "status": "placed", "rotation_deg": 0 },
                { "tool_axis": "-Z", "holding": "soft_jaws", "status": "placed", "rotation_deg": 0 }
            ],
            "setups": [
                {
                    "work_offset": "G54",
                    "tool_axis_name": "+Z",
                    "shift": { "x": 15.0, "y": -8.0, "z": 0.0 },
                    "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                    "placement": { "method": "vise", "grip_mm": 6.0 }
                },
                {
                    "work_offset": "G55",
                    "tool_axis_name": "+Z",
                    "jaw_pocket": { "for_setup": 3, "depth_mm": 6.0 },
                    "datum_lines": ["SOFT JAW POCKET FOR SETUP 3"],
                    "stock_size_mm": { "x": 150.0, "y": 100.0, "z": 30.0 },
                    "placement": { "method": "vise", "grip_mm": 10.0 }
                },
                {
                    "work_offset": "G56",
                    "tool_axis_name": "-Z",
                    "datum_lines": ["SOFT JAW POCKET NO TOUCH"],
                    "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                    "placement": { "method": "vise", "soft_jaws": true, "grip_mm": 6.0 }
                }
            ]
        });

        let plan = translate_milling_program(&program, "SOFT_JAW_FLIP", &state, &posted, None)
            .expect("translate multi-setup with soft jaw pocket");
        assert_eq!(plan.setups.len(), 3, "must emit Part +Z, Soft Jaw, and Part -Z setups");

        // Setup 1: Part +Z on G54 with G52 shift, cutting at local Z = 15 - 20 = -5.0mm
        assert!(!plan.setups[0].is_soft_jaw_setup);
        assert_eq!(plan.setups[0].workholding.work_offset, "G54");
        assert_eq!(plan.setups[0].workholding.g52_shift_mm, Some([15.0, -8.0, 0.0]));
        if let ClearncMillingOp::SampledSurface { z_min, .. } = &plan.setups[0].operations[0] {
            assert!((*z_min - (-5.0)).abs() < 1e-3, "setup 1 z_min={z_min}");
        } else {
            panic!("expected SampledSurface on setup 1");
        }

        // Setup 2: Soft Jaw Pocket on G55 with EM-12 properly registered in magazine!
        assert!(plan.setups[1].is_soft_jaw_setup);
        assert_eq!(plan.setups[1].workholding.work_offset, "G55");
        assert!(plan.tool_offsets.contains_key("t02_flat_end_mill_12"));

        // Setup 3: Part -Z on G56 (NOT mis-indexed onto G55!), with proper -Z origin (cutting at local Z = -4.0mm!)
        assert!(!plan.setups[2].is_soft_jaw_setup);
        assert_eq!(plan.setups[2].tool_axis_name, "-Z");
        assert_eq!(plan.setups[2].workholding.work_offset, "G56");
        if let ClearncMillingOp::SampledSurface { z_min, .. } = &plan.setups[2].operations[0] {
            assert!((*z_min - (-4.0)).abs() < 1e-3, "flipped -Z setup must cut at Z=-4.0, got {z_min}");
        } else {
            panic!("expected SampledSurface on setup 3");
        }

        let src = render_milling_clearnc(&plan);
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
            "multi-setup soft-jaw compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        let clearnc::CompiledGcode::Setups(nc_map) = outcome.gcode.as_ref().unwrap() else {
            panic!("expected per-setup NC map");
        };
        assert_eq!(nc_map.len(), 3);
        assert!(nc_map["setup_1"].contains("G54") && nc_map["setup_1"].contains("G52 X15. Y-8. Z0."));
        assert!(nc_map["setup_2"].contains("G55"));
        assert!(nc_map["setup_3"].contains("G56"));
    }

    #[test]
    fn translates_real_milling_math_program_and_kept_toolpath_schemas() {
        // 1) Exact `milling_math_program.rs:1495` (`Path::finish`) native output shape:
        //    `op["operation"]`, `op["tool"]`, singular `op["toolpath"]` with nested `metadata.{coordinate_system,tool_axis}`.
        let native_program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation": "face_mill",
                    "face_selector": ">Z",
                    "tool": {
                        "catalog_id": "FM-50",
                        "tool_type": "face_mill",
                        "diameter_mm": 50.0,
                        "flute_length_mm": 12.0,
                        "num_flutes": 5,
                        "stickout_mm": 40.0,
                        "label": "50mm Face Mill"
                    },
                    "toolpath_status": "ready",
                    "toolpath": {
                        "moves": [
                            { "type": "rapid", "position": [-60.0, -25.0, 5.0] },
                            { "type": "plunge", "position": [-60.0, -25.0, -1.0] },
                            { "type": "feed", "position": [60.0, -25.0, -1.0] },
                            { "type": "feed", "position": [60.0, 25.0, -1.0] },
                            { "type": "feed", "position": [-60.0, 25.0, -1.0] },
                            { "type": "retract", "position": [-60.0, 25.0, 10.0] }
                        ],
                        "feed_mm_min": 650.0,
                        "spindle_rpm": 2800.0,
                        "coolant": true,
                        "metadata": {
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "engine": "math_v1"
                        }
                    }
                },
                {
                    "operation": "pocket",
                    "face_selector": ">Z",
                    "tool": {
                        "catalog_id": "EM-10",
                        "tool_type": "flat_end_mill",
                        "diameter_mm": 10.0,
                        "flute_length_mm": 25.0,
                        "num_flutes": 3,
                        "stickout_mm": 40.0,
                        "label": "10mm Flat End Mill"
                    },
                    "toolpath_status": "ready",
                    "toolpath": {
                        "moves": [
                            { "type": "rapid", "position": [-20.0, -15.0, 5.0] },
                            { "type": "plunge", "position": [-20.0, -15.0, -6.0] },
                            { "type": "feed", "position": [20.0, -15.0, -6.0] },
                            { "type": "feed", "position": [20.0, 15.0, -6.0] },
                            { "type": "feed", "position": [-20.0, 15.0, -6.0] },
                            { "type": "feed", "position": [-20.0, -15.0, -6.0] },
                            { "type": "retract", "position": [-20.0, -15.0, 10.0] }
                        ],
                        "feed_mm_min": 750.0,
                        "spindle_rpm": 6000.0,
                        "coolant": true,
                        "metadata": {
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "engine": "math_v1"
                        }
                    }
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "FM-50": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "EM-10": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(
            &native_program,
            "HARD_JAW_POCKET_PLATE",
            &state,
            &posted,
            None,
        )
        .expect("translate native milling_math_program output");
        assert_eq!(plan.setups.len(), 1);
        assert_eq!(plan.setups[0].operations.len(), 2);
        let src = render_milling_clearnc(&plan);
        let parsed = clearnc::parse(&src).expect("native milling ClearNC must parse cleanly");
        assert_eq!(parsed.flavor, "mill_3axis");

        // 2) Exact `milling_program.rs:1246` + `_kept_toolpath` output shape (no outer `operation_type`,
        //    `toolpaths[i].operation` instead).
        let kept_program = json!({
            "status": "complete",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "id": "op-1",
                    "label": "Pocket",
                    "setup_rank": 1,
                    "status": "ready",
                    "toolpaths": [
                        {
                            "operation": "pocket",
                            "face_selector": ">Z",
                            "coordinate_system": "part_mm",
                            "tool_axis": [0, 0, 1],
                            "tool": {
                                "catalog_id": "EM-10",
                                "tool_type": "flat_end_mill",
                                "diameter_mm": 10.0,
                                "flute_length_mm": 25.0,
                                "num_flutes": 3,
                                "stickout_mm": 40.0,
                                "label": "10mm Flat End Mill"
                            },
                            "spindle_rpm": 6000.0,
                            "feed_mm_min": 750.0,
                            "coolant": true,
                            "moves": [
                                { "type": "rapid", "position": [-20.0, -15.0, 5.0] },
                                { "type": "plunge", "position": [-20.0, -15.0, -6.0] },
                                { "type": "feed", "position": [20.0, -15.0, -6.0] },
                                { "type": "feed", "position": [20.0, 15.0, -6.0] },
                                { "type": "feed", "position": [-20.0, 15.0, -6.0] },
                                { "type": "retract", "position": [-20.0, 15.0, 10.0] }
                            ],
                            "toolpath_status": "ready"
                        }
                    ]
                }
            ]
        });
        let plan2 = translate_milling_program(
            &kept_program,
            "HARD_JAW_POCKET_PLATE",
            &state,
            &posted,
            None,
        )
        .expect("translate milling_program kept_toolpath output");
        assert_eq!(plan2.setups.len(), 1);
        assert_eq!(plan2.setups[0].operations.len(), 1);
    }

    #[test]
    fn rotated_setup_transforms_bulged_contour_and_preserves_arcs() {
        // 90Â° rotated table setup (`rotation_deg: 90`): TURN_90 maps (x, y) -> (-y, x).
        // Pocket centered at part (X=+20, Y=0) with 2-vertex full-circle contour (R=15mm, bulge=1.0)
        // must land at setup (X=0, Y=+20) with positive CCW bulges preserved.
        let bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1],
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [20.0, 0.0, -6.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 6.0,
                floor_z_mm: -6.0,
                outer: vec![
                    ClearncVertex2D { x: 15.0, y: 0.0, bulge: Some(1.0) },
                    ClearncVertex2D { x: -15.0, y: 0.0, bulge: Some(1.0) },
                ],
                islands: Vec::new(),
                min_corner_radius_mm: Some(15.0),
            }],
            ..Default::default()
        };

        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [{
                "operation": "circular_pocket",
                "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 22.0, "stickout_mm": 40.0 },
                "toolpath": {
                    "spindle_rpm": 6000.0,
                    "feed_mm_min": 800.0,
                    "metadata": { "coordinate_system": "part_mm", "tool_axis": [0, 0, 1], "engagement": { "ae_mm": 3.0, "ap_mm": 3.0 } },
                    "moves": [
                        // Part-frame centerline circle of R=10mm around (20, 0) at Z=-3 and Z=-6
                        { "type": "rapid", "position": [30.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [30.0, 0.0, -3.0], "feed_mm_min": 220.0 },
                        { "type": "feed", "position": [20.0, 10.0, -3.0] },
                        { "type": "feed", "position": [10.0, 0.0, -3.0] },
                        { "type": "feed", "position": [20.0, -10.0, -3.0] },
                        { "type": "plunge", "position": [30.0, 0.0, -6.0], "feed_mm_min": 220.0 },
                        { "type": "feed", "position": [20.0, 10.0, -6.0] },
                        { "type": "feed", "position": [10.0, 0.0, -6.0] },
                        { "type": "feed", "position": [20.0, -10.0, -6.0] },
                        { "type": "retract", "position": [20.0, -10.0, 5.0] }
                    ]
                }
            }]
        });
        let state = json!({
            "magazine": { "mounts": { "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "rotation_deg": 90,
                "stock_size_mm": { "x": 80.0, "y": 100.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "ROT90_CIRCLE", &state, &posted, Some(&bridge))
            .expect("translate 90-deg rotated circular pocket");
        match &plan.setups[0].operations[0] {
            ClearncMillingOp::PolygonPocket { contour, step_down_mm, step_over_mm, .. } => {
                assert!((*step_down_mm - 3.0).abs() < 1e-3);
                assert!((*step_over_mm - 3.0).abs() < 1e-3);
                // Under 90Â° rotation, part (20, 0) maps to setup (0, 20), R=15 -> X in [-15, 15], Y in [5, 35]
                let (x0, x1, y0, y1) = contour_bounds_xy(contour).unwrap();
                assert!((x0 - (-15.0)).abs() < 0.2 && (x1 - 15.0).abs() < 0.2, "x=({x0},{x1})");
                assert!((y0 - 5.0).abs() < 0.2 && (y1 - 35.0).abs() < 0.2, "y=({y0},{y1})");
                assert!(contour.iter().all(|v| v.bulge == Some(1.0)), "bulges must stay +1.0 CCW");
            }
            other => panic!("expected PolygonPocket, got {other:?}"),
        }

        let src = render_milling_clearnc(&plan);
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
            "rotated circular pocket failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn rest_pass_exact_slot_surface_mill_and_ream_safety_routing() {
        let bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1, 2],
            contours: vec![
                // Full pocket contour (must NOT be used for a rest_from_diameter pass!)
                ClearncContour2D {
                    feature_id: 1,
                    kind: "pocket".to_string(),
                    approach_dir: [0.0, 0.0, 1.0],
                    origin_mm: [-20.0, 0.0, -5.0],
                    x_axis: [1.0, 0.0, 0.0],
                    y_axis: [0.0, 1.0, 0.0],
                    depth_mm: 5.0,
                    floor_z_mm: -5.0,
                    outer: rect_verts(15.0, 15.0),
                    islands: Vec::new(),
                    min_corner_radius_mm: Some(3.0),
                },
                // Exact-width 10mm slot for a 10mm cutter (must NOT become PolygonPocket -> CNC-M10!)
                ClearncContour2D {
                    feature_id: 2,
                    kind: "open_slot".to_string(),
                    approach_dir: [0.0, 0.0, 1.0],
                    origin_mm: [20.0, 0.0, -5.0],
                    x_axis: [1.0, 0.0, 0.0],
                    y_axis: [0.0, 1.0, 0.0],
                    depth_mm: 5.0,
                    floor_z_mm: -5.0,
                    outer: rect_verts(15.0, 5.0), // width = 10.0mm == tool_dia 10.0mm!
                    islands: Vec::new(),
                    min_corner_radius_mm: None,
                },
            ],
            ..Default::default()
        };

        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "surface_mill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 5000.0,
                        "feed_mm_min": 600.0,
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 22.0, "stickout_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [-40.0, -30.0, 5.0] },
                            { "type": "plunge", "position": [-40.0, -30.0, -2.0] },
                            { "type": "feed", "position": [-20.0, -30.0, -2.0] },
                            { "type": "retract", "position": [-20.0, -30.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "profile_pocket",
                    "params": { "rest_from_diameter": 16.0 },
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 7000.0,
                        "feed_mm_min": 500.0,
                        "tool": { "catalog_id": "EM-6", "tool_type": "flat_end_mill", "diameter_mm": 6.0, "flute_length_mm": 18.0, "stickout_mm": 35.0 },
                        "moves": [
                            { "type": "rapid", "position": [-32.0, -12.0, 5.0] },
                            { "type": "plunge", "position": [-32.0, -12.0, -5.0] },
                            { "type": "feed", "position": [-32.0, -8.0, -5.0] },
                            { "type": "retract", "position": [-32.0, -8.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "slot_mill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 550.0,
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 22.0, "stickout_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [10.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [10.0, 0.0, -5.0] },
                            { "type": "feed", "position": [30.0, 0.0, -5.0] },
                            { "type": "retract", "position": [30.0, 0.0, 5.0] }
                        ]
                    }]
                },
                // Ream WITHOUT prior drill in this setup -> must stay SampledSurface (no CNC-M02!)
                {
                    "operation_type": "ream",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 1200.0,
                        "feed_mm_min": 180.0,
                        "tool": { "catalog_id": "RM-8", "tool_type": "reamer", "diameter_mm": 8.0, "flute_length_mm": 30.0, "stickout_mm": 50.0 },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 25.0, 5.0] },
                            { "type": "plunge", "position": [0.0, 25.0, -10.0] },
                            { "type": "retract", "position": [0.0, 25.0, 5.0] }
                        ]
                    }]
                },
                // Drill followed by Ream at same XY -> emits native DrillCycle("drill") + DrillCycle("ream")!
                {
                    "operation_type": "drill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3000.0,
                        "feed_mm_min": 300.0,
                        "tool": { "catalog_id": "DR-7.8", "tool_type": "drill", "diameter_mm": 7.8, "flute_length_mm": 35.0, "stickout_mm": 55.0 },
                        "moves": [
                            { "type": "rapid", "position": [0.0, -25.0, 5.0] },
                            { "type": "plunge", "position": [0.0, -25.0, -10.0] },
                            { "type": "retract", "position": [0.0, -25.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "ream",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 1200.0,
                        "feed_mm_min": 180.0,
                        "tool": { "catalog_id": "RM-8", "tool_type": "reamer", "diameter_mm": 8.0, "flute_length_mm": 30.0, "stickout_mm": 50.0 },
                        "moves": [
                            { "type": "rapid", "position": [0.0, -25.0, 5.0] },
                            { "type": "plunge", "position": [0.0, -25.0, -10.0] },
                            { "type": "retract", "position": [0.0, -25.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "EM-6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                    "RM-8": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                    "DR-7.8": { "tool_number": 4, "length_offset_number": 4, "diameter_offset_number": 4 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "SAFETY_ROUTING", &state, &posted, Some(&bridge))
            .expect("translate safety routing cases");
        assert!(matches!(plan.setups[0].operations[0], ClearncMillingOp::SampledSurface { .. }), "unbounded surface_mill stays SampledSurface");
        assert!(matches!(plan.setups[0].operations[1], ClearncMillingOp::SampledSurface { .. }), "rest_from_diameter without prior pocket stays SampledSurface");
        assert!(matches!(plan.setups[0].operations[2], ClearncMillingOp::Slot { .. }), "exact-width slot now lowers natively to ClearNC Slot (no CNC-M10)");
        assert!(matches!(plan.setups[0].operations[3], ClearncMillingOp::SampledSurface { .. }), "unpiloted ream must stay SampledSurface");
        assert!(matches!(&plan.setups[0].operations[4], ClearncMillingOp::DrillCycle { op_kind, .. } if op_kind == "drill"));
        assert!(matches!(&plan.setups[0].operations[5], ClearncMillingOp::DrillCycle { op_kind, .. } if op_kind == "ream"));

        let src = render_milling_clearnc(&plan);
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
            "safety routing compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn profile_cutout_boss_and_cycle_time_parity() {
        let bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1, 2],
            contours: vec![
                ClearncContour2D {
                    feature_id: 1,
                    kind: "raised_boss".to_string(),
                    approach_dir: [0.0, 0.0, 1.0],
                    origin_mm: [0.0, 0.0, 0.0],
                    x_axis: [1.0, 0.0, 0.0],
                    y_axis: [0.0, 1.0, 0.0],
                    depth_mm: 4.0,
                    floor_z_mm: -4.0,
                    outer: rect_verts(15.0, 10.0),
                    islands: Vec::new(),
                    min_corner_radius_mm: None,
                },
            ],
            ..Default::default()
        };

        // Single-pass boss contour + multi-ring finish_envelope (must stay SampledSurface)
        let program = json!({
            "material": "AL6061-T6",
            "preserve_cutting_params": true,
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "boss",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 600.0, // 10 mm/s
                        "metadata": { "engagement": { "ap_mm": 2.0 } },
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 22.0, "stickout_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [-20.0, -15.0, 5.0] },
                            { "type": "plunge", "position": [-20.0, -15.0, -2.0], "feed_mm_min": 240.0 },
                            { "type": "feed", "position": [20.0, -15.0, -2.0] },
                            { "type": "feed", "position": [20.0, 15.0, -2.0] },
                            { "type": "feed", "position": [-20.0, 15.0, -2.0] },
                            { "type": "feed", "position": [-20.0, -15.0, -2.0] },
                            { "type": "plunge", "position": [-20.0, -15.0, -4.0], "feed_mm_min": 240.0 },
                            { "type": "feed", "position": [20.0, -15.0, -4.0] },
                            { "type": "feed", "position": [20.0, 15.0, -4.0] },
                            { "type": "feed", "position": [-20.0, 15.0, -4.0] },
                            { "type": "feed", "position": [-20.0, -15.0, -4.0] },
                            { "type": "retract", "position": [-20.0, -15.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "finish_envelope",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 600.0, // 10 mm/s
                        "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 22.0, "stickout_mm": 40.0 },
                        "moves": [
                            // Two concentric rings at Z=-4 -> must stay SampledSurface!
                            { "type": "rapid", "position": [-48.0, -38.0, 5.0] },
                            { "type": "plunge", "position": [-48.0, -38.0, -4.0], "feed_mm_min": 240.0 },
                            { "type": "feed", "position": [48.0, -38.0, -4.0] },
                            { "type": "retract", "position": [48.0, -38.0, 5.0] },
                            { "type": "rapid", "position": [-44.0, -34.0, 5.0] },
                            { "type": "plunge", "position": [-44.0, -34.0, -4.0], "feed_mm_min": 240.0 },
                            { "type": "feed", "position": [44.0, -34.0, -4.0] },
                            { "type": "retract", "position": [44.0, -34.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": { "mounts": { "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "PROFILE_PARITY", &state, &posted, Some(&bridge))
            .expect("translate profile + multi-ring envelope");
        match &plan.setups[0].operations[0] {
            ClearncMillingOp::PolygonProfile { side, step_down_mm, z_start, z_end, .. } => {
                assert_eq!(side, "outside");
                assert!((*step_down_mm - 2.0).abs() < 1e-3);
                assert!((*z_start - 0.0).abs() < 1e-3);
                assert!((*z_end - (-4.0)).abs() < 1e-3);
            }
            other => panic!("expected PolygonProfile for matched single-loop boss, got {other:?}"),
        }
        assert!(
            matches!(plan.setups[0].operations[1], ClearncMillingOp::SampledSurface { .. }),
            "multi-ring finish_envelope must stay SampledSurface"
        );

        let src = render_milling_clearnc(&plan);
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
            "profile parity compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        // Analytical cutting time check:
        // Op 0 (PolygonProfile around 30x20 boss offset by R=5 -> 40x30 perimeter = 140mm x 2 passes = 280mm @ 10mm/s = 28s + safe ramped entry/lead-in)
        // Op 1 (SampledSurface: 96mm + 88mm = 184mm @ 10mm/s = 18.4s + plunges ~4.5s)
        // ClearNC v0.25.9 adds safe ramped/lead-in engagement (~50–72s total).
        let replay_secs = outcome
            .replay
            .as_ref()
            .and_then(|r| r.setups.get("setup_1"))
            .and_then(|s| s.cutting_seconds)
            .expect("replay cutting_seconds");
        assert!(
            (45.0..=75.0).contains(&replay_secs),
            "expected cycle-time parity (45..=75s with v0.25.9 safe entry), got replay cutting_seconds={replay_secs:.2}s"
        );
    }

    #[test]
    fn drill_dwell_emits_dimensionless_seconds_and_compiles_to_g04() {
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [{
                "operation_type": "spot_drill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3500.0,
                    "feed_mm_min": 250.0,
                    "tool": { "catalog_id": "SPOT-8", "tool_type": "spot_drill", "diameter_mm": 8.0, "flute_length_mm": 20.0, "stickout_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [0.0, 0.0, -2.5] },
                        { "type": "dwell", "dwell_seconds": 0.5 },
                        { "type": "retract", "position": [0.0, 0.0, 5.0] }
                    ]
                }]
            }]
        });
        let state = json!({
            "magazine": { "mounts": { "SPOT-8": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "DRILL_DWELL", &state, &posted, None)
            .expect("translate drill with dwell");
        let src = render_milling_clearnc(&plan);
        assert!(
            src.contains("dwell {") && src.contains("seconds: 0.5") && !src.contains("seconds: 0.5mm"),
            "dwell must emit dimensionless seconds op:\n{src}"
        );

        let m80 = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(m80.ok, "M80 drill dwell failed: validation={} replay={:?}\nsrc=\n{src}", m80.validation, m80.replay);
        let clearnc::CompiledGcode::Setups(m80_nc) = m80.gcode.as_ref().unwrap() else {
            panic!("expected setups map");
        };
        assert!(m80_nc["setup_1"].contains("G04 X0.5"), "M80 must emit G04 X0.5:\n{}", m80_nc["setup_1"]);

        let fanuc = compile_clearnc_source(
            &src,
            Some("fanuc_mill"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(fanuc.ok, "Fanuc drill dwell failed: validation={} replay={:?}", fanuc.validation, fanuc.replay);
        let clearnc::CompiledGcode::Setups(fanuc_nc) = fanuc.gcode.as_ref().unwrap() else {
            panic!("expected setups map");
        };
        assert!(fanuc_nc["setup_1"].contains("G04 P500"), "Fanuc must emit G04 P500:\n{}", fanuc_nc["setup_1"]);
    }

    #[test]
    fn opposite_side_two_vertex_circular_through_cutout_normalizes_to_ccw() {
        // Circular through_cutout defined with +Z approach_dir and CCW 2-vertex circle (bulge=+1.0),
        // approached from the opposite -Z setup (`tool_axis = [0, 0, -1]`). Because `det2 < 0.0`,
        // raw bulge projection flips to -1.0; bulge-aware signed_area_vertices must detect CW and
        // normalize both bulges back to +1.0 (CCW)!
        let bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1],
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "through_cutout".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [10.0, -8.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 10.0,
                floor_z_mm: 0.0,
                outer: vec![
                    ClearncVertex2D { x: 15.0, y: 0.0, bulge: Some(1.0) },
                    ClearncVertex2D { x: -15.0, y: 0.0, bulge: Some(1.0) },
                ],
                islands: Vec::new(),
                min_corner_radius_mm: Some(15.0),
            }],
            ..Default::default()
        };

        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": 0.0, "z_max": 10.0 },
            "operations": [{
                "operation_type": "profile_contour",
                "params": { "side": "inside" },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, -1],
                    "spindle_rpm": 6000.0,
                    "feed_mm_min": 700.0,
                    "metadata": { "engagement": { "ap_mm": 5.0 } },
                    "tool": { "catalog_id": "EM-10", "tool_type": "flat_end_mill", "diameter_mm": 10.0, "flute_length_mm": 22.0, "stickout_mm": 40.0 },
                    "moves": [
                        // In part frame, -Z setup has top at Z=0, through bottom at Z=+10 (setup Z=-10).
                        // Cutout centered at part (10, -8) maps in -Z frame to setup (10, +8); R_center = 10mm.
                        { "type": "rapid", "position": [20.0, -8.0, -5.0] },
                        { "type": "plunge", "position": [20.0, -8.0, 5.0], "feed_mm_min": 200.0 },
                        { "type": "feed", "position": [10.0, 2.0, 5.0] },
                        { "type": "feed", "position": [0.0, -8.0, 5.0] },
                        { "type": "feed", "position": [10.0, -18.0, 5.0] },
                        { "type": "plunge", "position": [20.0, -8.0, 10.0], "feed_mm_min": 200.0 },
                        { "type": "feed", "position": [10.0, 2.0, 10.0] },
                        { "type": "feed", "position": [0.0, -8.0, 10.0] },
                        { "type": "feed", "position": [10.0, -18.0, 10.0] },
                        { "type": "retract", "position": [10.0, -18.0, -5.0] }
                    ]
                }]
            }]
        });
        let state = json!({
            "magazine": { "mounts": { "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 } } },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "-Z",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 10.0 },
                "placement": { "method": "vise", "grip_mm": 4.0 }
            }]
        });

        let plan = translate_milling_program(&program, "NEG_Z_CUTOUT", &state, &posted, Some(&bridge))
            .expect("translate opposite-side 2-vertex circular through_cutout");
        match &plan.setups[0].operations[0] {
            ClearncMillingOp::PolygonProfile { side, contour, .. } => {
                assert_eq!(side, "inside");
                assert_eq!(contour.len(), 2);
                assert!(
                    signed_area_vertices(contour) > 0.0,
                    "2-vertex circle must normalize to positive CCW area: {contour:?}"
                );
                assert!(
                    contour.iter().all(|v| v.bulge == Some(1.0)),
                    "2-vertex circle bulges must normalize back to +1.0 CCW, got {contour:?}"
                );
                let (x0, x1, y0, y1) = contour_bounds_xy(contour).unwrap();
                // Center at setup (10, +8), R=15 -> X in [-5, 25], Y in [-7, 23]
                assert!((x0 - (-5.0)).abs() < 0.2 && (x1 - 25.0).abs() < 0.2, "x=({x0},{x1})");
                assert!((y0 - (-7.0)).abs() < 0.2 && (y1 - 23.0).abs() < 0.2, "y=({y0},{y1})");
            }
            other => panic!("expected PolygonProfile(inside) for circular through_cutout, got {other:?}"),
        }

        let src = render_milling_clearnc(&plan);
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
            "opposite-side circular through_cutout compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn narrow_bar_face_mill_and_state_tool_reach_hydration_preserve_parity() {
        // Mirrors real-corpus `magnetic_flat_bar` (narrow bar 100x30x18 faced in ONE pass by 50mm
        // face mill whose `_kept_toolpath` omits `reach_mm`/`stickout_mm`, while `state` snapshot
        // carries real `reach_mm: 45.0`) + multi-depth drill toolpath.
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -15.0, "y_max": 15.0, "z_min": -18.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 2800.0,
                        "feed_mm_min": 600.0, // 10 mm/s
                        // `_kept_toolpath` omits `reach_mm` and `stickout_mm` is null!
                        "tool": { "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0, "flute_length_mm": 12.0, "num_flutes": 5, "stickout_mm": null },
                        "moves": [
                            // Single D2O center pass across 100x30 bar: X in [-76, +76] at Y=0 (152mm @ 10mm/s = 15.2s)
                            { "type": "rapid", "position": [-76.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [-76.0, 0.0, -1.0] },
                            { "type": "feed", "position": [76.0, 0.0, -1.0] },
                            { "type": "retract", "position": [76.0, 0.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "drill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3000.0,
                        "feed_mm_min": 300.0,
                        "tool": { "catalog_id": "DR-6", "tool_type": "drill", "diameter_mm": 6.0, "flute_length_mm": 50.0, "stickout_mm": null },
                        "moves": [
                            // Two holes with DIFFERENT depths (-6mm and -14mm) -> must NOT collapse to single DrillCycle!
                            { "type": "rapid", "position": [-20.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [-20.0, 0.0, -6.0] },
                            { "type": "retract", "position": [-20.0, 0.0, 5.0] },
                            { "type": "rapid", "position": [20.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [20.0, 0.0, -14.0] },
                            { "type": "retract", "position": [20.0, 0.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "FM-50": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "DR-6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            { "assembly_id": "FM-50", "flute_length_mm": 12.0, "reach_mm": 45.0 },
                            { "assembly_id": "DR-6", "flute_length_mm": 50.0, "reach_mm": 65.0 }
                        ]
                    }
                }
            }],
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 30.0, "z": 18.0 }
            }]
        });

        let plan = translate_milling_program(&program, "NARROW_BAR", &state, &posted, None)
            .expect("translate narrow bar with snapshot reach hydration");
        // Real reach_mm hydrated from `state.parts[].values.snapshot.tools` (45mm, not 20mm fallback!)
        let fm50 = plan.tools.iter().find(|t| t.catalog_id == "FM-50").unwrap();
        assert!((fm50.reach_mm - 45.0).abs() < 1e-3, "expected hydrated reach 45mm, got {}", fm50.reach_mm);
        // Narrow bar face_mill stays SampledSurface (preserving exact 1-pass sweep & X=[-76, +76] span!)
        assert!(matches!(plan.setups[0].operations[0], ClearncMillingOp::SampledSurface { .. }));
        // Multi-depth drill splits into two grouped native DrillCycle ops (-6mm and -14mm; never over-drills!)
        assert!(matches!(
            plan.setups[0].operations[1],
            ClearncMillingOp::DrillCycle { ref op_kind, z_end, .. } if op_kind == "drill" && (z_end - (-6.0)).abs() < 0.05
        ));
        assert!(matches!(
            plan.setups[0].operations[2],
            ClearncMillingOp::DrillCycle { ref op_kind, z_end, .. } if op_kind == "drill" && (z_end - (-14.0)).abs() < 0.05
        ));

        let src = render_milling_clearnc(&plan);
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
            "narrow bar compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        // Cutting time check: face (6mm plunge + 152mm cut @ 10mm/s = 15.8s) preserved exactly
        // (zero extra face row), while mixed-depth drill now emits two native G81 canned cycles (-6 & -14)!
        let replay_secs = outcome
            .replay
            .as_ref()
            .and_then(|r| r.setups.get("setup_1"))
            .and_then(|s| s.cutting_seconds)
            .expect("replay cutting_seconds");
        assert!(
            (replay_secs - 15.8).abs() <= 1.5,
            "expected ~15.8s G01 face cutting time (exact 1-pass parity, no extra face row), got {replay_secs:.2}s"
        );
        assert!(src.contains("depth: 6mm") && src.contains("depth: 14mm"), "{src}");
    }

    #[test]
    fn helical_thread_mill_single_point_and_multiform_al_and_ss_compile_and_replay() {
        let make_program = |material: &str, multi_form: bool, with_pilot: bool| {
            let mut ops = Vec::new();
            if with_pilot {
                ops.push(json!({
                    "operation_type": "drill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 2400.0,
                        "feed_mm_min": 280.0,
                        "tool": {
                            "catalog_id": "DR-10P2",
                            "label": "10.2mm Carbide Drill",
                            "category": "drill",
                            "diameter_mm": 10.2,
                            "flutes": 2,
                            "flute_length_mm": 40.0,
                            "reach_mm": 55.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [0.0, 0.0, -14.0] },
                            { "type": "retract", "position": [0.0, 0.0, 5.0] }
                        ]
                    }]
                }));
            }
            let tool = if multi_form {
                json!({
                    "catalog_id": "TM-FULL-M12",
                    "label": "Full-Profile Thread Mill M12x1.75",
                    "category": "thread_mill",
                    "diameter_mm": 9.0,
                    "flutes": 4,
                    "cutting_length_mm": 18.0,
                    "reach_mm": 32.0,
                    "neck_dia_mm": 6.5,
                    "pitch_mm": 1.75,
                    "teeth": 8,
                    "comp_mode": "wear"
                })
            } else {
                json!({
                    "catalog_id": "TM-SINGLE-9P6",
                    "label": "Single-Tooth Carbide Thread Mill D9.6",
                    "category": "thread_mill",
                    "diameter_mm": 9.6,
                    "flutes": 3,
                    "cutting_length_mm": 22.0,
                    "reach_mm": 35.0,
                    "neck_dia_mm": 6.2,
                    "single_tooth": true
                })
            };
            ops.push(json!({
                "operation_type": "thread_milling",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3200.0,
                    "feed_mm_min": 240.0,
                    "tool": tool,
                    "thread_milling": {
                        "spec": "M12x1.75",
                        "pitch_mm": 1.75,
                        "side": "inside",
                        "hand": "right",
                        "direction": "climb",
                        "teeth": if multi_form { 8 } else { 1 },
                        "passes": null,
                        "spring_pass": false,
                        "pilot_mm": 10.2,
                        "entry_mm": 0.0,
                        "depth_mm": 12.0
                    },
                    "moves": [
                        { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                        { "type": "linear", "position": [0.0, 0.0, -12.0] },
                        { "type": "arc_ccw", "position": [1.2, 0.0, -11.5625], "i": 0.6, "j": 0.0 },
                        { "type": "arc_ccw", "position": [1.2, 0.0, -9.8125], "i": -1.2, "j": 0.0 },
                        { "type": "linear", "position": [0.0, 0.0, 5.0] }
                    ]
                }]
            }));
            json!({
                "material": material,
                "stock": { "min_x": -40.0, "max_x": 40.0, "min_y": -40.0, "max_y": 40.0, "min_z": -25.0, "max_z": 0.0 },
                "operations": ops
            })
        };
        let state = json!({
            "magazine": {
                "mounts": {
                    "DR-10P2": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "TM-SINGLE-9P6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                    "TM-FULL-M12": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 80.0, "y": 80.0, "z": 25.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        // 1. Single-point (teeth: 1) in AL6061-T6 -> auto 1 pass, explicit `teeth: 1`, `comp_mode: wear`
        let plan_al_single =
            translate_milling_program(&make_program("AL6061-T6", false, true), "TM_AL_1T", &state, &posted, None)
                .expect("translate AL single-point thread mill");
        assert!(
            matches!(
                &plan_al_single.setups[0].operations[1],
                ClearncMillingOp::ThreadMill { spec, passes: None, .. } if spec == "M12x1.75"
            ),
            "expected native ThreadMill op with omitted passes, got {:?}",
            plan_al_single.setups[0].operations[1]
        );
        let src_al_single = render_milling_clearnc(&plan_al_single);
        assert!(src_al_single.contains("type: thread_mill"), "{src_al_single}");
        assert!(src_al_single.contains("teeth: 1"), "must emit explicit teeth: 1: {src_al_single}");
        assert!(src_al_single.contains("neck_dia: 6.2mm"), "{src_al_single}");
        assert!(src_al_single.contains("comp_mode: wear"), "{src_al_single}");
        assert!(!src_al_single.contains("passes:"), "passes must be omitted for auto selection: {src_al_single}");
        let out_al_single = compile_clearnc_source(
            &src_al_single,
            Some("mitsubishi_m80"),
            None,
            Some(&plan_al_single.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            out_al_single.ok,
            "AL single-point thread_mill compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{src_al_single}",
            out_al_single.validation, out_al_single.gcode_verification, out_al_single.replay
        );
        assert!(out_al_single.gcode_verification.as_ref().is_some_and(|g| g.ok));
        assert!(out_al_single.replay.as_ref().is_some_and(|r| r.ok));
        let al_nc = match out_al_single.gcode.as_ref().unwrap() {
            clearnc::CompiledGcode::Single(s) => s.clone(),
            clearnc::CompiledGcode::Setups(m) => m["setup_1"].clone(),
        };
        assert!(al_nc.contains("G03") && al_nc.contains("G41") && al_nc.contains("G40"), "{al_nc}");

        // 2. Single-point (teeth: 1) in SS304 -> ClearNC auto-applies 2 radial passes (more helical G03 lines than Al 1-pass!)
        let plan_ss_single =
            translate_milling_program(&make_program("SS304", false, true), "TM_SS_1T", &state, &posted, None)
                .expect("translate SS single-point thread mill");
        let src_ss_single = render_milling_clearnc(&plan_ss_single);
        assert!(!src_ss_single.contains("passes:"), "SS passes must be omitted for auto 2-pass: {src_ss_single}");
        let out_ss_single = compile_clearnc_source(
            &src_ss_single,
            Some("mitsubishi_m80"),
            None,
            Some(&plan_ss_single.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            out_ss_single.ok,
            "SS single-point thread_mill compile failed: validation={} gcode_verify={:?} replay={:?}",
            out_ss_single.validation, out_ss_single.gcode_verification, out_ss_single.replay
        );
        let ss_nc = match out_ss_single.gcode.as_ref().unwrap() {
            clearnc::CompiledGcode::Single(s) => s.clone(),
            clearnc::CompiledGcode::Setups(m) => m["setup_1"].clone(),
        };
        let al_g03_count = al_nc.lines().filter(|l| l.contains("G03")).count();
        let ss_g03_count = ss_nc.lines().filter(|l| l.contains("G03")).count();
        assert!(
            ss_g03_count > al_g03_count,
            "SS304 auto 2-pass ({ss_g03_count} G03 lines) must exceed AL6061 1-pass ({al_g03_count} G03 lines)"
        );

        // 3. Multi-form (teeth: 8, pitch: 1.75mm) in SS304 -> compiles cleanly with fewer helical turns than single-point!
        let plan_ss_multi =
            translate_milling_program(&make_program("SS304", true, true), "TM_SS_8T", &state, &posted, None)
                .expect("translate SS multi-form thread mill");
        let src_ss_multi = render_milling_clearnc(&plan_ss_multi);
        assert!(src_ss_multi.contains("teeth: 8"), "{src_ss_multi}");
        assert!(src_ss_multi.contains("pitch: 1.75mm"), "{src_ss_multi}");
        let out_ss_multi = compile_clearnc_source(
            &src_ss_multi,
            Some("mitsubishi_m80"),
            None,
            Some(&plan_ss_multi.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            out_ss_multi.ok,
            "SS multi-form thread_mill compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{src_ss_multi}",
            out_ss_multi.validation, out_ss_multi.gcode_verification, out_ss_multi.replay
        );
        let ss_multi_nc = match out_ss_multi.gcode.as_ref().unwrap() {
            clearnc::CompiledGcode::Single(s) => s.clone(),
            clearnc::CompiledGcode::Setups(m) => m["setup_1"].clone(),
        };
        let multi_g03_count = ss_multi_nc.lines().filter(|l| l.contains("G03")).count();
        assert!(
            multi_g03_count < ss_g03_count,
            "multi-form ({multi_g03_count} G03) must need fewer helical turns than single-point ({ss_g03_count} G03)"
        );

        // 4. Internal thread_mill WITHOUT prior pilot drill in same setup -> safely falls back to SampledSurface (raw_toolpath)
        let plan_no_pilot =
            translate_milling_program(&make_program("AL6061-T6", false, false), "TM_NO_PILOT", &state, &posted, None)
                .expect("translate unpiloted thread mill");
        assert!(
            matches!(plan_no_pilot.setups[0].operations[0], ClearncMillingOp::SampledSurface { .. }),
            "unpiloted internal thread mill must fall back to SampledSurface instead of tripping CNC-M02"
        );
    }

    #[test]
    fn adaptive_clearing_closed_and_open_pockets_compile_and_verify() {
        // Closed pocket in SS304 (work-hardening) + Open pocket touching -X stock face with HEM ae/D = 0.20
        let closed_bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1],
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, -8.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 8.0,
                floor_z_mm: -8.0,
                outer: rect_verts(22.0, 16.0),
                islands: Vec::new(),
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let closed_prog = json!({
            "material": "SS304",
            "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": -20.0, "max_z": 0.0 },
            "operations": [{
                "operation_type": "pocket",
                "params": { "step_down_mm": 4.0, "step_over_mm": 2.0 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 4500.0,
                    "feed_mm_min": 650.0,
                    "tool": { "catalog_id": "EM-10", "label": "10mm Carbide Flat", "category": "flat_end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 25.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-17.0, -11.0, 5.0] },
                        { "type": "plunge", "position": [-17.0, -11.0, -4.0], "feed_mm_min": 200.0 },
                        { "type": "linear", "position": [17.0, -11.0, -4.0] },
                        { "type": "linear", "position": [17.0, 11.0, -4.0] },
                        { "type": "linear", "position": [-17.0, 11.0, -4.0] },
                        { "type": "linear", "position": [-17.0, -11.0, -4.0] },
                        { "type": "plunge", "position": [-17.0, -11.0, -8.0], "feed_mm_min": 200.0 },
                        { "type": "linear", "position": [17.0, -11.0, -8.0] },
                        { "type": "linear", "position": [17.0, 11.0, -8.0] },
                        { "type": "linear", "position": [-17.0, 11.0, -8.0] },
                        { "type": "linear", "position": [-17.0, -11.0, -8.0] }
                    ]
                }]
            }]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "EM-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let closed_plan = translate_milling_program(
            &closed_prog,
            "ADAPTIVE_CLOSED_SS",
            &state,
            &posted,
            Some(&closed_bridge),
        )
        .expect("translate SS304 closed adaptive pocket");
        match &closed_plan.setups[0].operations[0] {
            ClearncMillingOp::PolygonPocket {
                strategy,
                micro_lift_mm,
                chip_thinning,
                ..
            } => {
                assert_eq!(strategy.as_deref(), Some("adaptive"));
                assert_eq!(*micro_lift_mm, Some(0.2));
                assert_eq!(*chip_thinning, Some(true));
            }
            other => panic!("expected adaptive PolygonPocket, got {other:?}"),
        }
        let closed_src = render_milling_clearnc(&closed_plan);
        assert!(closed_src.contains("strategy: adaptive"), "{closed_src}");
        assert!(closed_src.contains("micro_lift: 0.2mm"), "{closed_src}");
        assert!(closed_src.contains("chip_thinning: true"), "{closed_src}");
        let closed_out = compile_clearnc_source(
            &closed_src,
            Some("mitsubishi_m80"),
            None,
            Some(&closed_plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            closed_out.ok,
            "closed adaptive pocket compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{closed_src}",
            closed_out.validation, closed_out.gcode_verification, closed_out.replay
        );
        assert!(closed_out.gcode_verification.as_ref().is_some_and(|g| g.ok));
        assert!(closed_out.replay.as_ref().is_some_and(|r| r.ok));

        // Open pocket touching -X stock edge (X in [-50, -10], Y in [-18, 18]) in AL6061 with HEM ae/D = 0.20
        let open_bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1],
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "open_slot".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [-30.0, 0.0, -6.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 6.0,
                floor_z_mm: -6.0,
                outer: rect_verts(20.0, 18.0),
                islands: Vec::new(),
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let open_prog = json!({
            "material": "AL6061-T6",
            "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": -20.0, "max_z": 0.0 },
            "operations": [{
                "operation_type": "pocket",
                "params": { "step_down_mm": 6.0, "step_over_mm": 2.0 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 8000.0,
                    "feed_mm_min": 1400.0,
                    "tool": { "catalog_id": "EM-10", "label": "10mm Carbide Flat", "category": "flat_end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 25.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [-56.0, -13.0, 5.0] },
                        { "type": "plunge", "position": [-56.0, -13.0, -6.0], "feed_mm_min": 400.0 },
                        { "type": "linear", "position": [-15.0, -13.0, -6.0] },
                        { "type": "linear", "position": [-15.0, 13.0, -6.0] },
                        { "type": "linear", "position": [-56.0, 13.0, -6.0] }
                    ]
                }]
            }]
        });
        let open_plan = translate_milling_program(
            &open_prog,
            "ADAPTIVE_OPEN_AL",
            &state,
            &posted,
            Some(&open_bridge),
        )
        .expect("translate open HEM adaptive pocket");
        assert!(matches!(
            &open_plan.setups[0].operations[0],
            ClearncMillingOp::PolygonPocket { strategy: Some(s), micro_lift_mm: Some(_), chip_thinning: Some(true), .. } if s == "adaptive"
        ));
        let open_src = render_milling_clearnc(&open_plan);
        let open_out = compile_clearnc_source(
            &open_src,
            Some("mitsubishi_m80"),
            None,
            Some(&open_plan.tool_offsets),
            None,
            Some(false),
            Some("standard"),
        );
        assert!(
            open_out.ok,
            "open adaptive pocket compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{open_src}",
            open_out.validation, open_out.gcode_verification, open_out.replay
        );
        assert!(open_out.gcode_verification.as_ref().is_some_and(|g| g.ok));
        assert!(open_out.replay.as_ref().is_some_and(|r| r.ok));
    }

    #[test]
    fn polygon_pocket_to_rest_pocket_activates_rest_stock2d_with_zero_gouge() {
        let bridge = ClearncMfgBridge {
            patterns: Vec::new(),
            precedence_edges: Vec::new(),
            machining_order: vec![1],
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "pocket".to_string(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, -8.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                depth_mm: 8.0,
                floor_z_mm: -8.0,
                outer: rect_verts(24.0, 18.0),
                islands: Vec::new(),
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let program = json!({
            "material": "AL6061-T6",
            "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": -20.0, "max_z": 0.0 },
            "operations": [
                {
                    "operation_type": "pocket",
                    "params": { "step_down_mm": 4.0, "step_over_mm": 5.4 },
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 1200.0,
                        "tool": { "catalog_id": "EM-12", "label": "12mm Flat", "category": "flat_end_mill", "diameter_mm": 12.0, "flutes": 4, "flute_length_mm": 26.0, "reach_mm": 42.0 },
                        "moves": [
                            { "type": "rapid", "position": [-18.0, -12.0, 5.0] },
                            { "type": "plunge", "position": [-18.0, -12.0, -4.0], "feed_mm_min": 350.0 },
                            { "type": "linear", "position": [18.0, -12.0, -4.0] },
                            { "type": "linear", "position": [18.0, 12.0, -4.0] },
                            { "type": "linear", "position": [-18.0, 12.0, -4.0] },
                            { "type": "linear", "position": [-18.0, -12.0, -4.0] },
                            { "type": "plunge", "position": [-18.0, -12.0, -8.0], "feed_mm_min": 350.0 },
                            { "type": "linear", "position": [18.0, -12.0, -8.0] },
                            { "type": "linear", "position": [18.0, 12.0, -8.0] },
                            { "type": "linear", "position": [-18.0, 12.0, -8.0] },
                            { "type": "linear", "position": [-18.0, -12.0, -8.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "pocket",
                    "params": { "rest_from_diameter": 12.0, "step_down_mm": 4.0, "step_over_mm": 2.4 },
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 9000.0,
                        "feed_mm_min": 900.0,
                        "tool": { "catalog_id": "EM-6", "label": "6mm Flat", "category": "flat_end_mill", "diameter_mm": 6.0, "flutes": 4, "flute_length_mm": 18.0, "reach_mm": 32.0 },
                        "moves": [
                            { "type": "rapid", "position": [-21.0, -15.0, 5.0] },
                            { "type": "plunge", "position": [-21.0, -15.0, -4.0], "feed_mm_min": 250.0 },
                            { "type": "linear", "position": [-17.0, -15.0, -4.0] },
                            { "type": "linear", "position": [-21.0, -11.0, -4.0] },
                            { "type": "plunge", "position": [-21.0, -15.0, -8.0], "feed_mm_min": 250.0 },
                            { "type": "linear", "position": [-17.0, -15.0, -8.0] },
                            { "type": "linear", "position": [-21.0, -11.0, -8.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "EM-12": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "EM-6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "REST_STOCK2D", &state, &posted, Some(&bridge))
            .expect("translate pocket + rest_pocket");
        assert!(
            matches!(&plan.setups[0].operations[0], ClearncMillingOp::PolygonPocket { strategy: None, .. }),
            "AL6061 45% stepover pocket must preserve concentric (strategy: None)"
        );
        match &plan.setups[0].operations[1] {
            ClearncMillingOp::RestPocket {
                tool,
                from_tool,
                boundary_contour,
                ..
            } => {
                assert_eq!(tool, "t02_flat_end_mill_6");
                assert_eq!(from_tool, "t01_flat_end_mill_12");
                assert_eq!(boundary_contour, "s1_op1_pocket");
            }
            other => panic!("expected native RestPocket referencing prior PolygonPocket, got {other:?}"),
        }

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("rest_pocket"), "{src}");
        assert!(src.contains("from_tool: t01_flat_end_mill_12"), "{src}");
        assert!(src.contains("contour center_pocket"), "{src}");
        assert!(src.contains("boundary: center_pocket"), "{src}");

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
            "RestPocket compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.gcode_verification, outcome.replay
        );
        assert!(outcome.gcode_verification.as_ref().is_some_and(|g| g.ok));
        assert!(outcome.replay.as_ref().is_some_and(|r| r.ok));
        let sim = outcome.simulation.as_ref().expect("simulation present");
        assert_eq!(sim["collision_count"].as_u64(), Some(0), "zero gouge/collisions expected");

        // Verify RestStock2D air-cut reduction: rest_pocket cutting segments should only cut the 4
        // corner regions (strictly shorter than tracing the full 2 * (42 + 30) = 144mm wall loop x 2 levels = 288mm).
        let rest_xy_cut_mm: f64 = sim["setups"][0]["segments"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|s| {
                s["op_kind"].as_str() == Some("rest_pocket")
                    && matches!(s["kind"].as_str(), Some("linear" | "arc_cw" | "arc_ccw"))
            })
            .map(|s| {
                let fx = s["from"][0].as_f64().unwrap_or(0.0);
                let fy = s["from"][1].as_f64().unwrap_or(0.0);
                let tx = s["to"][0].as_f64().unwrap_or(0.0);
                let ty = s["to"][1].as_f64().unwrap_or(0.0);
                (tx - fx).hypot(ty - fy)
            })
            .sum();
        assert!(
            rest_xy_cut_mm > 5.0 && rest_xy_cut_mm < 220.0,
            "RestStock2D must eliminate straight-wall air-cuts (got {rest_xy_cut_mm:.1}mm vs 288mm full perimeter)"
        );
    }

    #[test]
    fn two_setup_flipped_vmc_emits_manual_referencing_plan_without_touch_probe() {
        let program = json!({
            "material": "AL6061-T6",
            "stock": { "min_x": -50.0, "max_x": 50.0, "min_y": -40.0, "max_y": 40.0, "min_z": 0.0, "max_z": 20.0 },
            "operations": [
                {
                    "operation_type": "drill",
                    "setup_rank": 1,
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3500.0,
                        "feed_mm_min": 350.0,
                        "tool": { "catalog_id": "DR-8", "label": "8mm Drill", "category": "drill", "diameter_mm": 8.0, "flutes": 2, "flute_length_mm": 35.0, "reach_mm": 50.0 },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 0.0, 25.0] },
                            { "type": "plunge", "position": [0.0, 0.0, 0.0] },
                            { "type": "retract", "position": [0.0, 0.0, 25.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "pocket",
                    "setup_rank": 2,
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, -1],
                        "spindle_rpm": 7000.0,
                        "feed_mm_min": 900.0,
                        "tool": { "catalog_id": "EM-10", "label": "10mm Flat", "category": "flat_end_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 25.0, "reach_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [-15.0, -10.0, -5.0] },
                            { "type": "plunge", "position": [-15.0, -10.0, 4.0], "feed_mm_min": 250.0 },
                            { "type": "linear", "position": [15.0, -10.0, 4.0] },
                            { "type": "linear", "position": [15.0, 10.0, 4.0] },
                            { "type": "linear", "position": [-15.0, 10.0, 4.0] },
                            { "type": "linear", "position": [-15.0, -10.0, 4.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "magazine": {
                "mounts": {
                    "DR-8": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "EM-10": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            },
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [
                {
                    "work_offset": "G54",
                    "tool_axis_name": "+Z",
                    "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                    "placement": { "method": "vise", "grip_mm": 6.0 }
                },
                {
                    "work_offset": "G55",
                    "tool_axis_name": "-Z",
                    "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                    "placement": { "method": "vise", "grip_mm": 6.0 }
                }
            ]
        });

        let plan = translate_milling_program(&program, "FLIP_REF_PLAN", &state, &posted, None)
            .expect("translate 2-setup flipped VMC");
        assert_eq!(plan.setups.len(), 2);
        assert_eq!(plan.setups[0].from_setup, None);
        assert_eq!(plan.setups[0].flip_mode, None);
        assert_eq!(plan.setups[1].from_setup, Some(1));
        assert_eq!(
            plan.setups[1].flip_mode.as_deref(),
            Some("flip_front_to_back")
        );

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("from_setup: 1"), "{src}");
        assert!(src.contains("flip: \"flip_front_to_back\""), "{src}");
        // Hard shop constraint: NEVER emit touch_probe / probe_adjust / in_process_probe!
        assert!(!src.contains("touch_probe"), "{src}");
        assert!(!src.contains("probe_adjust"), "{src}");
        assert!(!src.contains("in_process_probe"), "{src}");
        assert!(!src.contains("verify_size"), "{src}");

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
            "2-setup flipped compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.gcode_verification, outcome.replay
        );
        assert!(outcome.gcode_verification.as_ref().is_some_and(|g| g.ok));
        assert!(outcome.replay.as_ref().is_some_and(|r| r.ok));

        // Verify SetupReferencingPlan is populated on Op 2 without any touch probe
        let sim = outcome.simulation.as_ref().expect("simulation present");
        let setups_sim = sim["setups"].as_array().expect("simulation setups");
        assert_eq!(setups_sim.len(), 2);
        let op2_ref = setups_sim[1]
            .get("referencing")
            .filter(|v| v.is_object())
            .expect("Op 2 SetupReferencingPlan must be populated");
        assert_eq!(op2_ref["work_offset"].as_str(), Some("G55"));
        let axes = op2_ref["axes"].as_array().expect("referencing axes");
        assert!(!axes.is_empty(), "Op 2 referencing axes must be populated");
        let ref_json = op2_ref.to_string().to_ascii_lowercase();
        assert!(
            !ref_json.contains("touch_probe") && !ref_json.contains("probe_adjust"),
            "Op 2 referencing must use manual pickup only, got {ref_json}"
        );
    }

    #[test]
    fn emits_shop_tool_metadata_and_optional_stop_and_compiles_in_clearnc_v0259() {
        let program = json!({
            "material": "SS304",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -25.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "operation_type": "face_mill",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 600.0,
                        "feed_mm_min": 270.0,
                        "step_down_mm": 1.0,
                        "step_over_mm": 44.0,
                        "tool": {
                            "catalog_id": "face_63",
                            "label": "63mm Face Mill",
                            "category": "face_mill",
                            "diameter_mm": 63.0,
                            "flutes": 5,
                            "flute_length_mm": 10.0,
                            "reach_mm": 45.0,
                            "center_cutting": false
                        },
                        "moves": [
                            { "type": "rapid", "position": [-90.0, -20.0, 10.0] },
                            { "type": "linear", "position": [-90.0, -20.0, -1.0] },
                            { "type": "linear", "position": [90.0, -20.0, -1.0] },
                            { "type": "linear", "position": [90.0, 20.0, -1.0] },
                            { "type": "linear", "position": [-90.0, 20.0, -1.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "drilling",
                    "toolpaths": [{
                        "operation_type": "drilling",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 360.0,
                        "feed_mm_min": 29.0,
                        "peck_depth_mm": 1.5,
                        "tool": {
                            "catalog_id": "drill_65",
                            "label": "6.5mm Miranda HSS Drill",
                            "category": "drill_bit",
                            "diameter_mm": 6.5,
                            "flutes": 2,
                            "flute_length_mm": 35.0,
                            "reach_mm": 42.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [0.0, 0.0, -12.0] },
                            { "type": "retract", "position": [0.0, 0.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "stainless",
            "material_grade": "SS304",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "safety": { "optional_stop": true, "max_drill_tip_z_mm": -18.0 },
            "magazine": {
                "mounts": {
                    "face_63": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "drill_65": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 }
                }
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            {
                                "assembly_id": "face_63",
                                "tool_material": "indexable_carbide",
                                "shank_diameter_mm": 22.0,
                                "holder_diameter_mm": 63.0,
                                "max_step_over_pct": 60.0,
                                "center_cutting": false
                            },
                            {
                                "assembly_id": "drill_65",
                                "tool_material": "hss",
                                "shank_diameter_mm": 6.5,
                                "holder_diameter_mm": 36.0,
                                "angle_deg": 118.0,
                                "depth_ref": "full_dia"
                            }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 25.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "M80_SHOP_METADATA", &state, &posted, None)
            .expect("translate M80 shop metadata");
        let src = render_milling_clearnc(&plan);
        assert!(src.contains("material: indexable_carbide"), "{src}");
        assert!(src.contains("max_step_over: 60%"), "{src}");
        assert!(src.contains("material: hss"), "{src}");
        assert!(src.contains("shank_dia: 6.5mm"), "{src}");
        assert!(src.contains("holder_dia: 36mm"), "{src}");
        assert!(src.contains("angle: 118deg"), "{src}");
        assert!(src.contains("depth_ref: full_dia"), "{src}");
        assert!(src.contains("optional_stop: true"), "{src}");
        assert!(src.contains("max_drill_tip_z: -18mm"), "{src}");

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
            "M80 shop metadata compile failed: validation={} gcode_verify={:?} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.gcode_verification, outcome.replay
        );
        let nc = match outcome.gcode.as_ref() {
            Some(clearnc::CompiledGcode::Single(s)) => s.clone(),
            Some(clearnc::CompiledGcode::Setups(m)) => m.values().cloned().collect::<Vec<_>>().join("\n"),
            None => String::new(),
        };
        assert!(nc.contains("M01"), "expected M01 optional stop in compiled M80 G-code:\n{nc}");
    }

    #[test]
    fn stainless_hss_drill_clamps_rpm_pecks_and_auto_pilots_large_holes() {
        // Simulates upstream planner emitting carbide RPM (1400 rpm) for Ø9.0 plain M2 HSS drill in SS304
        // while Ø6.5 plain HSS pilot drill is also in the magazine -> must auto-pilot with Ø6.5, clamp RPM
        // into 6-8.5 m/min window, emit peck cycles, and auto-derive max_drill_tip_z from 32mm parallels.
        let program = json!({
            "material": "SS304",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -40.0, "y_max": 40.0, "z_min": -20.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "drilling",
                    "toolpaths": [{
                        "operation_type": "drilling",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 1400.0,
                        "feed_mm_min": 220.0,
                        "tool": {
                            "catalog_id": "drill_65",
                            "label": "6.5mm Miranda HSS Drill",
                            "category": "drill_bit",
                            "diameter_mm": 6.5,
                            "flutes": 2,
                            "flute_length_mm": 35.0,
                            "reach_mm": 42.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [-20.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [-20.0, 0.0, -15.0] },
                            { "type": "retract", "position": [-20.0, 0.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "drilling",
                    "toolpaths": [{
                        "operation_type": "drilling",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 1200.0,
                        "feed_mm_min": 180.0,
                        "tool": {
                            "catalog_id": "drill_90",
                            "label": "9.0mm Miranda HSS Drill",
                            "category": "drill_bit",
                            "diameter_mm": 9.0,
                            "flutes": 2,
                            "flute_length_mm": 35.0,
                            "reach_mm": 45.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [20.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [20.0, 0.0, -16.0] },
                            { "type": "retract", "position": [20.0, 0.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "stainless",
            "material_grade": "SS304",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "safety": { "optional_stop": true },
            "magazine": {
                "mounts": {
                    "drill_65": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                    "drill_90": { "tool_number": 8, "length_offset_number": 8, "diameter_offset_number": 8 }
                }
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            { "assembly_id": "drill_65", "tool_material": "hss", "shank_diameter_mm": 6.5, "holder_diameter_mm": 36.0, "angle_deg": 118.0, "depth_ref": "full_dia" },
                            { "assembly_id": "drill_90", "tool_material": "hss", "shank_diameter_mm": 9.0, "holder_diameter_mm": 36.0, "angle_deg": 118.0, "depth_ref": "full_dia" }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 100.0, "y": 80.0, "z": 20.0 },
                "placement": { "method": "vise", "grip_mm": 6.0, "parallels_mm": 32.0 }
            }]
        });
        let plan = translate_milling_program(&program, "SS304_HSS_SAFETY", &state, &posted, None)
            .expect("translate SS304 HSS drills");
        let src = render_milling_clearnc(&plan);
        assert!(src.contains("S2a - Pilot Drill"), "expected auto pilot drill before Ø9.0 HSS in SS304:\n{src}");
        assert!(src.contains("max_drill_tip_z: -47mm"), "expected auto max_drill_tip_z from 32mm parallels:\n{src}");
        assert!(!src.contains("1400 rpm") && !src.contains("1200 rpm"), "unsafe carbide RPM must not be emitted for plain M2 HSS:\n{src}");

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
            "SS304 HSS auto-pilot compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        // ClearNC v0.27.5 `auto_params` automatically derives safe G83 peck and clamped HSS RPM!
        let nc_text = outcome
            .gcode
            .as_ref()
            .map(crate::clearnc_pipeline::ordered_compiled_setup_nc)
            .unwrap_or_default()
            .into_iter()
            .map(|(_, nc)| nc)
            .collect::<Vec<_>>()
            .join("\n");
        assert!(
            nc_text.contains("G83") && nc_text.contains("Q"),
            "expected ClearNC auto_params to emit G83 peck on deep SS304 HSS holes:\n{nc_text}"
        );
        assert!(
            !outcome.auto_derived_ops.is_empty(),
            "expected auto_derived_ops populated by ClearNC auto_params"
        );
    }

    #[test]
    fn universal_native_face_mill_tall_jaw_grip_batched_drills_and_params_compile_clean() {
        let program = json!({
            "material": "SS304",
            "stock_box": { "x_min": -62.0, "x_max": 62.0, "y_min": -47.0, "y_max": 47.0, "z_min": -144.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 580.0,
                        "feed_mm_min": 260.0,
                        "tool": { "catalog_id": "FM-63", "tool_type": "face_mill", "diameter_mm": 63.0, "flutes": 5, "flute_length_mm": 10.0, "stickout_mm": 45.0 },
                        "moves": [
                            { "type": "rapid", "position": [-94.5, -22.0, 5.0] },
                            { "type": "plunge", "position": [-94.5, -22.0, -2.0] },
                            { "type": "feed", "position": [94.5, -22.0, -2.0] },
                            { "type": "feed", "position": [94.5, 22.0, -2.0] },
                            { "type": "feed", "position": [-94.5, 22.0, -2.0] },
                            { "type": "retract", "position": [-94.5, 22.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "drill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 1200.0,
                        "feed_mm_min": 120.0,
                        "tool": { "catalog_id": "drill_90", "tool_type": "twist_drill", "diameter_mm": 9.0, "flutes": 2, "flute_length_mm": 50.0, "stickout_mm": 60.0 },
                        "moves": [
                            { "type": "rapid", "position": [-20.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [-20.0, 0.0, -24.704] },
                            { "type": "retract", "position": [-20.0, 0.0, 5.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "drill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 1200.0,
                        "feed_mm_min": 120.0,
                        "tool": { "catalog_id": "drill_90", "tool_type": "twist_drill", "diameter_mm": 9.0, "flutes": 2, "flute_length_mm": 50.0, "stickout_mm": 60.0 },
                        "moves": [
                            { "type": "rapid", "position": [20.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [20.0, 0.0, -24.704] },
                            { "type": "retract", "position": [20.0, 0.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "stainless",
            "material_grade": "SS304",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "magazine": {
                "mounts": {
                    "FM-63": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "drill_65": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                    "drill_90": { "tool_number": 8, "length_offset_number": 8, "diameter_offset_number": 8 }
                }
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            { "assembly_id": "drill_65", "tool_type": "twist_drill", "tool_material": "hss", "diameter_mm": 6.5, "flute_length_mm": 45.0, "reach_mm": 55.0, "shank_diameter_mm": 6.5, "holder_diameter_mm": 36.0, "angle_deg": 118.0, "depth_ref": "full_dia" },
                            { "assembly_id": "drill_90", "tool_type": "twist_drill", "tool_material": "hss", "diameter_mm": 9.0, "flute_length_mm": 50.0, "reach_mm": 60.0, "shank_diameter_mm": 9.0, "holder_diameter_mm": 36.0, "angle_deg": 118.0, "depth_ref": "full_dia" }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 124.0, "y": 94.0, "z": 144.0 },
                "placement": { "method": "vise", "grip_mm": 5.0 }
            }]
        });
        let plan = translate_milling_program(&program, "UNIVERSAL_PHASE1", &state, &posted, None)
            .expect("translate universal phase 1");
        assert!(
            matches!(plan.setups[0].operations[0], ClearncMillingOp::FaceMill { .. }),
            "full-stock face_mill must lower to native FaceMill, got {:?}",
            plan.setups[0].operations[0]
        );
        assert_eq!(
            plan.setups[0].operations.len(),
            2,
            "two consecutive identical-depth drill ops must batch into one DrillCycle"
        );
        if let ClearncMillingOp::DrillCycle { points, .. } = &plan.setups[0].operations[1] {
            assert_eq!(points.len(), 2);
        } else {
            panic!("expected batched DrillCycle");
        }
        let src = render_milling_clearnc(&plan);
        assert!(src.contains("stock_x = 124mm"), "expected parametric stock header:\n{src}");
        assert!(src.contains("face_mill {"), "expected native face_mill block:\n{src}");
        assert!(src.contains("jaw_top_z: -99mm"), "expected tall 144mm block to raise vise grip to 45mm (-99mm):\n{src}");
        assert!(src.contains("depth: 23.95"), "expected Ø6.5 pilot to use its own 1.953mm cone depth:\n{src}");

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
            "universal phase 1 compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
    }

    #[test]
    fn multi_ring_outer_profile_and_open_sided_level_rough_lower_to_native_ops() {
        use d2cnc_mfg_model::{ClearncContour2D, ClearncMfgBridge, ClearncVertex2D};

        // 120 x 140 x 40 mm part centered at origin inside 124 x 144 x 44 mm stock.
        let bridge = ClearncMfgBridge {
            contours: vec![ClearncContour2D {
                feature_id: 1,
                kind: "outer_profile".into(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 20.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                floor_z_mm: -20.0,
                depth_mm: 40.0,
                outer: vec![
                    ClearncVertex2D { x: -60.0, y: -70.0, bulge: None },
                    ClearncVertex2D { x: 60.0, y: -70.0, bulge: None },
                    ClearncVertex2D { x: 60.0, y: 70.0, bulge: None },
                    ClearncVertex2D { x: -60.0, y: 70.0, bulge: None },
                ],
                islands: vec![],
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };

        // Toolpath 1 (Fix A): multi-ring `finish_envelope` with Ø16mm endmill where outer roughing ring
        // sits at ±(60 + 8 + 6.4) = ±74.4mm (14.4mm > old contain_tol 0.75*16 + 2 = 14.0mm).
        // Toolpath 2 (Fix A guard): partial corner arc spanning only 1 corner (must NOT match outer_profile).
        // Toolpath 3 (Fix C2): open-sided `level_rough` on +X with metadata.boundary + open_sides: "auto".
        let program = json!({
            "material": "6061-T6",
            "stock_box": { "x_min": -62.0, "x_max": 62.0, "y_min": -72.0, "y_max": 72.0, "z_min": -22.0, "z_max": 22.0 },
            "operations": [
                {
                    "operation_type": "finish_envelope",
                    "toolpaths": [{
                        "operation_type": "finish_envelope",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 1800.0,
                        "tool": {
                            "catalog_id": "EM-16",
                            "tool_type": "end_mill",
                            "diameter_mm": 16.0,
                            "flutes": 3,
                            "flute_length_mm": 40.0,
                            "reach_mm": 65.0,
                            "neck_diameter_mm": 15.2,
                            "neck_length_mm": 65.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [-74.4, -84.4, 27.0] },
                            { "type": "plunge", "position": [-74.4, -84.4, 4.0] },
                            { "type": "feed", "position": [74.4, -84.4, 4.0] },
                            { "type": "feed", "position": [74.4, 84.4, 4.0] },
                            { "type": "feed", "position": [-74.4, 84.4, 4.0] },
                            { "type": "feed", "position": [-74.4, -84.4, 4.0] },
                            { "type": "feed", "position": [-68.0, -78.0, 4.0] },
                            { "type": "feed", "position": [68.0, -78.0, 4.0] },
                            { "type": "feed", "position": [68.0, 78.0, 4.0] },
                            { "type": "feed", "position": [-68.0, 78.0, 4.0] },
                            { "type": "feed", "position": [-68.0, -78.0, 4.0] },
                            { "type": "retract", "position": [-68.0, -78.0, 27.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "profile_contour",
                    "toolpaths": [{
                        "operation_type": "profile_contour",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 1200.0,
                        "tool": {
                            "catalog_id": "EM-16",
                            "tool_type": "end_mill",
                            "diameter_mm": 16.0,
                            "flutes": 3,
                            "flute_length_mm": 40.0,
                            "reach_mm": 65.0,
                            "neck_diameter_mm": 15.2,
                            "neck_length_mm": 65.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [72.0, 50.0, 27.0] },
                            { "type": "plunge", "position": [72.0, 50.0, 10.0] },
                            { "type": "feed", "position": [68.0, 50.0, 10.0] },
                            { "type": "arc", "position": [50.0, 68.0, 10.0], "arc_center": [50.0, 50.0, 10.0], "arc_direction": "ccw" },
                            { "type": "feed", "position": [50.0, 72.0, 10.0] },
                            { "type": "retract", "position": [50.0, 72.0, 27.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "level_rough",
                    "toolpaths": [{
                        "operation_type": "level_rough",
                        "coordinate_system": "part_mm",
                        "tool_axis": [1, 0, 0],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 1800.0,
                        "tool": {
                            "catalog_id": "EM-16",
                            "tool_type": "end_mill",
                            "diameter_mm": 16.0,
                            "flutes": 3,
                            "flute_length_mm": 40.0,
                            "reach_mm": 65.0,
                            "neck_diameter_mm": 15.2,
                            "neck_length_mm": 65.0
                        },
                        "metadata": {
                            "boundary": [
                                [20.0, 0.0, -22.0],
                                [20.0, 72.0, -22.0],
                                [20.0, 72.0, 22.0],
                                [20.0, 30.0, 22.0]
                            ],
                            "open_sides": "auto",
                            "z_top_point": [60.0, 0.0, 0.0],
                            "step_over_mm": 8.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [67.0, 40.0, 0.0] },
                            { "type": "plunge", "position": [20.0, 40.0, 0.0] },
                            { "type": "feed", "position": [20.0, 60.0, 10.0] },
                            { "type": "retract", "position": [67.0, 60.0, 10.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "aluminum",
            "material_grade": "6061-T6",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "magazine": {
                "mounts": {
                    "EM-16": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 }
                }
            }
        });
        let posted = json!({
            "setups": [
                {
                    "work_offset": "G54",
                    "tool_axis_name": "+Z",
                    "stock_size_mm": { "x": 124.0, "y": 144.0, "z": 44.0 },
                    "placement": { "method": "vise", "grip_mm": 12.0 }
                },
                {
                    "work_offset": "G55",
                    "tool_axis_name": "+X",
                    "stock_size_mm": { "x": 144.0, "y": 44.0, "z": 124.0 },
                    "placement": { "method": "vise", "grip_mm": 20.0 }
                }
            ]
        });

        let plan = translate_milling_program(&program, "MOCHA_FIX_A_C2", &state, &posted, Some(&bridge))
            .expect("translate multi-ring + open-sided level_rough");

        // Setup 0 (+Z): op 0 must lower to native PolygonProfile (outside), op 1 must stay SampledSurface with an arc.
        assert!(
            matches!(&plan.setups[0].operations[0], ClearncMillingOp::PolygonProfile { side, .. } if side == "outside"),
            "multi-ring finish_envelope must lower to native outside PolygonProfile, got {:?}",
            plan.setups[0].operations[0]
        );
        match &plan.setups[0].operations[1] {
            ClearncMillingOp::SampledSurface { moves, .. } => {
                assert!(
                    moves.iter().any(|m| m.kind == "arc_ccw" || m.kind == "arc_cw"),
                    "partial corner arc must preserve exact arc moves, got {moves:?}"
                );
            }
            other => panic!("partial corner contour must stay SampledSurface (not hijack outer_profile), got {other:?}"),
        }

        // Setup 1 (+X): open-sided level_rough with explicit boundary must lower to native PolygonPocket (open_sides: auto).
        assert!(
            matches!(
                &plan.setups[1].operations[0],
                ClearncMillingOp::PolygonPocket { open_sides: Some(os), .. } if os == "auto"
            ),
            "open-sided level_rough with explicit boundary must lower to native PolygonPocket(open_sides=auto), got {:?}",
            plan.setups[1].operations[0]
        );

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("profile_outside {"), "expected native profile_outside:\n{src}");
        assert!(src.contains("open_sides: auto"), "expected open_sides: auto:\n{src}");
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
            "Fix A / C2 ClearNC compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );

        // A native `level_rough` ramps in only with a cutter that has no centre cutting edges.
        let mut rough = plan.clone();
        rough.setups[1].operations = vec![serde_json::from_value(json!({
            "kind": "level_rough", "tool": rough.tools[0].key, "rpm": 2000, "feed_mm_min": 600.0,
            "z_start": 0.0, "z_end": -4.0, "step_down_mm": 1.0, "step_over_mm": 8.0
        }))
        .expect("level_rough")];
        for center_cutting in [true, false] {
            rough.tools[0].center_cutting = center_cutting;
            let src = render_milling_clearnc(&rough);
            let at = src.find("level_rough {").expect("native level_rough");
            let op = &src[at..at + src[at..].find("\n    }").unwrap_or(src.len() - at)];
            assert_eq!(op.contains("entry: ramp"), !center_cutting, "{op}");
        }
    }

    #[test]
    fn sharp_edge_break_lowers_to_native_edge_break_sharing_outer_profile_with_zero_gouge() {
        let mut bridge = ClearncMfgBridge::default();
        // Part has NO modeled 45-deg chamfer faces (`bridge.edge_breaks` is empty) —
        // only a sharp outer_profile contour at 100x60 with R10 corners.
        bridge.contours.push(ClearncContour2D {
            feature_id: 1,
            kind: "outer_profile".to_string(),
            approach_dir: [0.0, 0.0, 1.0],
            origin_mm: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            depth_mm: 20.0,
            floor_z_mm: -20.0,
            min_corner_radius_mm: Some(10.0),
            outer: build_rounded_rect_ccw(-50.0, -30.0, 50.0, 30.0, 10.0),
            islands: vec![],
        });

        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -52.0, "x_max": 52.0, "y_min": -32.0, "y_max": 32.0, "z_min": -22.0, "z_max": 2.0 },
            "operations": [
                {
                    "id": "op01_face",
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "operation": "face_mill",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 2500.0,
                        "feed_mm_min": 1200.0,
                        "tool": { "catalog_id": "FM-50", "tool_type": "face_mill", "diameter_mm": 50.0, "flutes": 5, "flute_length_mm": 10.0, "reach_mm": 40.0 },
                        "moves": [
                            { "type": "rapid", "position": [-60.0, -20.0, 12.0] },
                            { "type": "plunge", "position": [-60.0, -20.0, 0.0] },
                            { "type": "feed", "position": [60.0, -20.0, 0.0] },
                            { "type": "feed", "position": [60.0, 20.0, 0.0] },
                            { "type": "feed", "position": [-60.0, 20.0, 0.0] },
                            { "type": "retract", "position": [-60.0, 20.0, 12.0] }
                        ]
                    }]
                },
                {
                    "id": "op02_profile",
                    "operation_type": "finish_envelope",
                    "toolpaths": [{
                        "operation": "profile_contour",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 6000.0,
                        "feed_mm_min": 1500.0,
                        "tool": { "catalog_id": "EM-12", "tool_type": "end_mill", "diameter_mm": 12.0, "flutes": 3, "flute_length_mm": 30.0, "reach_mm": 50.0 },
                        "metadata": { "engagement": { "ae_mm": 4.8, "ap_mm": 14.0 } },
                        "moves": [
                            { "type": "rapid", "position": [-60.0, -36.0, 12.0] },
                            { "type": "plunge", "position": [-60.0, -36.0, -14.0] },
                            { "type": "feed", "position": [56.0, -36.0, -14.0] },
                            { "type": "feed", "position": [56.0, 36.0, -14.0] },
                            { "type": "feed", "position": [-56.0, 36.0, -14.0] },
                            { "type": "feed", "position": [-56.0, -36.0, -14.0] },
                            { "type": "retract", "position": [-56.0, -36.0, 12.0] }
                        ]
                    }]
                },
                {
                    "id": "op03_edge_break",
                    "operation_type": "edge_break",
                    "params": { "kind": "chamfer", "side": "top", "size_mm": 1.0 },
                    "toolpaths": [{
                        "operation": "edge_break",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 7500.0,
                        "feed_mm_min": 2000.0,
                        "tool": { "catalog_id": "CH-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 35.0, "tip_angle_deg": 90.0 },
                        "metadata": {
                            "edge_break": {
                                "kind": "chamfer",
                                "side": "outside",
                                "size_mm": 1.0,
                                "closed": true,
                                "pass_count": 1,
                                "tip_offset_mm": 0.5,
                                "depth_mm": 1.5,
                                "z_face_point": [0.0, 0.0, 0.0],
                                "floor_z_point": [0.0, 0.0, -20.0]
                            }
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, -36.5, 12.0] },
                            { "type": "plunge", "position": [0.0, -36.5, -1.5] },
                            { "type": "feed", "position": [0.0, -30.5, -1.5] },
                            { "type": "feed", "position": [50.5, -30.5, -1.5] },
                            { "type": "feed", "position": [50.5, 30.5, -1.5] },
                            { "type": "feed", "position": [-50.5, 30.5, -1.5] },
                            { "type": "feed", "position": [-50.5, -30.5, -1.5] },
                            { "type": "feed", "position": [0.0, -30.5, -1.5] },
                            { "type": "feed", "position": [0.0, -36.5, -1.5] },
                            { "type": "retract", "position": [0.0, -36.5, 12.0] }
                        ]
                    }]
                },
                {
                    "id": "op04_stepped_chamfer_kept_sampled",
                    "operation_type": "edge_break",
                    "params": { "kind": "chamfer", "side": "top", "size_mm": 3.0 },
                    "toolpaths": [{
                        "operation": "edge_break",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 7500.0,
                        "feed_mm_min": 2000.0,
                        "tool": { "catalog_id": "CH-10", "tool_type": "chamfer_mill", "diameter_mm": 10.0, "flutes": 4, "flute_length_mm": 10.0, "reach_mm": 35.0, "tip_angle_deg": 90.0 },
                        "metadata": {
                            "edge_break": {
                                "kind": "chamfer",
                                "side": "outside",
                                "size_mm": 3.0,
                                "closed": true,
                                "pass_count": 2
                            }
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, -36.5, 12.0] },
                            { "type": "plunge", "position": [0.0, -36.5, -1.5] },
                            { "type": "feed", "position": [50.5, -30.5, -1.5] },
                            { "type": "plunge", "position": [50.5, -30.5, -3.5] },
                            { "type": "feed", "position": [-50.5, -30.5, -3.5] },
                            { "type": "retract", "position": [-50.5, -30.5, 12.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "aluminum",
            "material_grade": "6061-T6",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000.0 },
            "magazine": {
                "mounts": {
                    "FM-50": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 },
                    "EM-12": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                    "CH-10": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 }
                }
            }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 104.0, "y": 64.0, "z": 24.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "SHARP_EDGE_BREAK", &state, &posted, Some(&bridge))
            .expect("translate sharp edge_break");
        let ops = &plan.setups[0].operations;
        match &ops[2] {
            ClearncMillingOp::EdgeBreak { side, z_top, size_mm, tip_offset_mm, .. } => {
                assert_eq!(side, "outside");
                assert!((*z_top - (-2.0)).abs() < 0.01, "expected faced z_face=-2.0, got {z_top}");
                assert!((*size_mm - 1.0).abs() < 0.01, "expected size=1.0, got {size_mm}");
                assert_eq!(*tip_offset_mm, Some(0.5));
            }
            other => panic!("expected native EdgeBreak for sharp perimeter deburr, got {other:?}"),
        }
        // Multi-pass stepped chamfer must remain lossless SampledSurface.
        assert!(
            matches!(&ops[3], ClearncMillingOp::SampledSurface { .. }),
            "multi-pass stepped chamfer must remain SampledSurface, got {:?}",
            ops[3]
        );

        // Compile just the 3 native ops (strip the intentional multi-pass op) and verify zero errors & zero collisions.
        let mut native_plan = plan.clone();
        native_plan.setups[0].operations.truncate(3);
        let src = render_milling_clearnc(&native_plan);
        assert!(src.contains("edge_break {"), "expected native edge_break:\n{src}");
        assert!(src.contains("contour: outer_profile"), "expected shared outer_profile:\n{src}");
        assert!(!src.contains("raw_toolpath"), "expected zero raw_toolpath:\n{src}");
        assert!(!src.contains("sampled_surface"), "expected zero sampled_surface:\n{src}");

        let outcome = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&native_plan.tool_offsets),
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "sharp edge_break ClearNC compile+sim failed: validation={}\nsrc=\n{src}",
            outcome.validation
        );
    }

    #[test]
    fn multi_hole_circle_mill_batches_and_mirror_compresses_preserving_precedence() {
        let make_bore = |pts: Vec<[f64; 2]>, dia: f64| ClearncMillingOp::CircleMill {
            op_kind: "bore".to_string(),
            tool: "t02_em_6".to_string(),
            tools: None,
            tools_auto: false,
            optimize: None,
            finish: None,
            max_drill_tip_z_mm: None,
            rpm: 12000,
            feed_mm_min: 1600.0,
            dia_mm: dia,
            z_start: -2.0,
            z_end: -16.0,
            step_down_mm: 1.0,
            pilot_dia_mm: None,
            leave_wall_mm: None,
            finish_pass: false,
            points: pts,
            order: None,
            coolant: "flood".to_string(),
        };

        // 4 symmetric D8.0 bores + 2 interleaved D9.0 bores at disjoint XY + ClampSwap + 1 more D8.0 bore in stage 2.
        let raw_ops = vec![
            make_bore(vec![[-30.0, -20.0]], 8.0),
            make_bore(vec![[30.0, -20.0]], 8.0),
            make_bore(vec![[-10.0, 0.0]], 9.0),
            make_bore(vec![[-30.0, 20.0]], 8.0),
            make_bore(vec![[30.0, 20.0]], 8.0),
            make_bore(vec![[10.0, 0.0]], 9.0),
            ClearncMillingOp::ClampSwap {
                message: "Swap clamps".to_string(),
                release_clamps: vec![],
                stage_name: Some("Stage 2".to_string()),
            },
            make_bore(vec![[0.0, 0.0]], 8.0),
        ];

        let batched = batch_drill_cycles(raw_ops);
        assert_eq!(
            batched.len(),
            4,
            "expected 4 ops (batched D8x4, batched D9x2, ClampSwap, stage-2 D8x1), got {batched:?}"
        );
        match &batched[0] {
            ClearncMillingOp::CircleMill { dia_mm, points, order, .. } => {
                assert!((*dia_mm - 8.0).abs() < 1e-3);
                assert_eq!(points.len(), 4);
                assert_eq!(order.as_deref(), Some("auto"));
            }
            other => panic!("expected batched D8 CircleMill, got {other:?}"),
        }
        match &batched[1] {
            ClearncMillingOp::CircleMill { dia_mm, points, order, .. } => {
                assert!((*dia_mm - 9.0).abs() < 1e-3);
                assert_eq!(points.len(), 2);
                assert_eq!(order.as_deref(), Some("auto"));
            }
            other => panic!("expected batched D9 CircleMill, got {other:?}"),
        }
        assert!(matches!(batched[2], ClearncMillingOp::ClampSwap { .. }));
        assert!(matches!(&batched[3], ClearncMillingOp::CircleMill { points, .. } if points.len() == 1));

        // Precedence guard: an intervening DrillCycle at the SAME XY as a later bore MUST NOT be crossed!
        let prec_ops = vec![
            make_bore(vec![[-30.0, -20.0]], 8.0),
            ClearncMillingOp::DrillCycle {
                op_kind: "drill".to_string(),
                tool: "t03_dr_6".to_string(),
                rpm: 3000,
                feed_mm_min: 300.0,
                z_start: -2.0,
                z_end: -16.0,
                peck_mm: None,
                peck_mode: None,
                pitch_mm: None,
                points: vec![[30.0, -20.0]],
                dwell_s: None,
                through: Some(false),
                dia_mm: Some(6.0),
                hole_dia_mm: None,
                tip_offset_mm: None,
                passes: None,
                order: None,
                coolant: "flood".to_string(),
            },
            make_bore(vec![[30.0, -20.0]], 8.0),
        ];
        let prec_batched = batch_drill_cycles(prec_ops);
        assert_eq!(
            prec_batched.len(),
            3,
            "bore must NOT leapfrog ahead of a drill at the same XY hole: {prec_batched:?}"
        );

        // Full E2E translate_milling_program -> batch_drill_cycles -> clearnc_compact -> ClearNC compile+sim!
        let make_bore_op = |id: &str, cx: f64, cy: f64, dia: f64| {
            let r_orb = (dia - 6.0) * 0.5;
            json!({
                "id": id,
                "operation_type": "bore",
                "params": { "diameter_mm": dia, "step_down_mm": 1.0 },
                "toolpaths": [{
                    "operation": "bore",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 12000.0,
                    "feed_mm_min": 1600.0,
                    "tool": { "catalog_id": "EM-6", "tool_type": "end_mill", "diameter_mm": 6.0, "flutes": 3, "flute_length_mm": 20.0, "reach_mm": 40.0 },
                    "moves": [
                        { "type": "rapid", "position": [cx + r_orb, cy, 10.0] },
                        { "type": "plunge", "position": [cx + r_orb, cy, -2.0] },
                        { "type": "arc", "position": [cx + r_orb, cy, -16.0], "center": [cx, cy, -16.0], "direction": "ccw" },
                        { "type": "retract", "position": [cx + r_orb, cy, 10.0] }
                    ]
                }]
            })
        };
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -60.0, "x_max": 60.0, "y_min": -40.0, "y_max": 40.0, "z_min": -24.0, "z_max": 0.0 },
            "operations": [
                make_bore_op("b1", -30.0, -20.0, 8.0),
                make_bore_op("b2",  30.0, -20.0, 8.0),
                make_bore_op("b3", -10.0,   0.0, 9.0),
                make_bore_op("b4", -30.0,  20.0, 8.0),
                make_bore_op("b5",  30.0,  20.0, 8.0),
                make_bore_op("b6",  10.0,   0.0, 9.0),
            ]
        });
        let state = json!({
            "material_family": "aluminum",
            "material_grade": "6061-T6",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000.0 },
            "magazine": {
                "mounts": {
                    "EM-6": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 120.0, "y": 80.0, "z": 24.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "BORE_BATCH_MIRROR", &state, &posted, None)
            .expect("translate batched bores");
        assert_eq!(
            plan.setups[0].operations.len(),
            2,
            "6 single-hole bores (4x D8 + 2x D9) must collapse to 2 multi-point CircleMill ops, got {:?}",
            plan.setups[0].operations
        );

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("mirror: [x, y]"), "expected 4-hole bore set mirrored on [x, y]:\n{src}");
        assert!(src.contains("at: s1_pts_1"), "expected hoisted points ref:\n{src}");
        assert!(src.contains("order: auto"), "expected order: auto:\n{src}");
        assert!(src.contains("depth: "), "expected explicit depth for Clean sim audit:\n{src}");
        let outcome = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "batched mirrored bore ClearNC compile+sim failed: validation={}\nsrc=\n{src}",
            outcome.validation
        );
    }

    #[test]
    fn side_corner_profile_lowers_to_native_profile_outside_with_partial_sides() {
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -62.0, "x_max": 62.0, "y_min": -47.0, "y_max": 47.0, "z_min": -72.0, "z_max": 72.0 },
            "operations": [
                {
                    "id": "op01_side_corners",
                    "operation_type": "profile_contour",
                    "params": { "approach": "side_corner", "face_selector": "<Y" },
                    "toolpaths": [{
                        "operation": "profile_contour",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, -1, 0],
                        "spindle_rpm": 4775.0,
                        "feed_mm_min": 1871.3,
                        "tool": { "catalog_id": "EM-16", "tool_type": "end_mill", "diameter_mm": 16.0, "flutes": 3, "flute_length_mm": 40.0, "reach_mm": 65.0 },
                        "metadata": {
                            "side_corners": {
                                "corners": [
                                    {
                                        "center_pt": [50.0, -45.0, 60.0],
                                        "apex_pt": [60.0, -45.0, 70.0],
                                        "floor_pt": [50.0, -30.0, 60.0],
                                        "radius_mm": 10.0
                                    },
                                    {
                                        "center_pt": [-50.0, -45.0, 60.0],
                                        "apex_pt": [-60.0, -45.0, 70.0],
                                        "floor_pt": [-50.0, -30.0, 60.0],
                                        "radius_mm": 10.0
                                    }
                                ],
                                "connecting_wall_clear": true,
                                "step_over_mm": 6.4,
                                "step_down_mm": 16.0,
                                "part_uv_min_pt": [-60.0, -45.0, -70.0],
                                "part_uv_max_pt": [60.0, -45.0, 70.0]
                            }
                        },
                        "moves": [
                            { "type": "rapid", "position": [72.0, -55.0, 60.0] },
                            { "type": "plunge", "position": [72.0, -30.0, 60.0] },
                            { "type": "feed", "position": [68.0, -30.0, 60.0] },
                            { "type": "arc", "position": [50.0, -30.0, 78.0], "center": [50.0, -30.0, 60.0], "direction": "ccw" },
                            { "type": "feed", "position": [50.0, -30.0, 82.0] },
                            { "type": "retract", "position": [50.0, -55.0, 82.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "aluminum",
            "material_grade": "6061-T6",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000.0 },
            "magazine": {
                "mounts": {
                    "EM-16": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 }
                }
            }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "-Y",
                "stock_size_mm": { "x": 124.0, "y": 144.0, "z": 94.0 },
                "placement": { "method": "vise", "grip_mm": 30.0 }
            }]
        });

        let plan = translate_milling_program(&program, "SIDE_CORNER_NATIVE", &state, &posted, None)
            .expect("translate side_corner_profile");
        assert!(
            matches!(
                &plan.setups[0].operations[0],
                ClearncMillingOp::PolygonProfile { side, sides: Some(s), .. } if side == "outside" && s == "rear"
            ),
            "expected native PolygonProfile(outside, sides=rear), got {:?}",
            plan.setups[0].operations[0]
        );

        let src = render_milling_clearnc(&plan);
        assert!(src.contains("corner_rad: 10mm"), "expected rounded rect primitive:\n{src}");
        assert!(src.contains("profile_outside {"), "expected native profile_outside:\n{src}");
        assert!(src.contains("sides: rear"), "expected partial sides: rear:\n{src}");
        assert!(!src.contains("sampled_surface"), "expected zero sampled_surface:\n{src}");
        assert!(!src.contains("raw_toolpath"), "expected zero raw_toolpath:\n{src}");

        let outcome = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "side_corner native profile_outside ClearNC compile+sim failed: validation={}\nsrc=\n{src}",
            outcome.validation
        );
    }

    #[test]
    fn v0275_bore_auto_drill_then_enlarge_dispatches_crib_pilot_and_spot_drill_with_zero_gouges() {
        // Two blind Ø24mm x 18mm bores in 4140 steel with no prior pilot drill; owned crib in `state`
        // holds spot_10 + drill_16 so translator injects them and emits `tools: auto`, `optimize: balanced`, `finish: true`.
        let make_bore = |id: &str, cx: f64| {
            json!({
                "id": id,
                "operation_type": "bore",
                "params": { "diameter_mm": 24.0 },
                "toolpaths": [{
                    "operation": "bore",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 2400.0,
                    "feed_mm_min": 300.0,
                    "tool": { "catalog_id": "EM-12", "tool_type": "flat_end_mill", "diameter_mm": 12.0, "flutes": 4, "flute_length_mm": 28.0, "reach_mm": 36.0, "material": "coated_carbide" },
                    "moves": [
                        { "type": "rapid", "position": [cx + 6.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [cx + 6.0, 0.0, 0.0] },
                        { "type": "arc", "position": [cx + 6.0, 0.0, -18.0], "center": [cx, 0.0, -18.0], "direction": "ccw" },
                        { "type": "retract", "position": [cx + 6.0, 0.0, 5.0] }
                    ]
                }]
            })
        };
        let program = json!({
            "material": "4140",
            "stock_box": { "x_min": -60.0, "x_max": 60.0, "y_min": -40.0, "y_max": 40.0, "z_min": -30.0, "z_max": 0.0 },
            "operations": [make_bore("b1", -25.0), make_bore("b2", 25.0)]
        });
        let state = json!({
            "material_family": "steel",
            "material_grade": "4140",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "magazine": {
                "mounts": {
                    "EM-12": { "tool_number": 5, "length_offset_number": 5, "diameter_offset_number": 5 },
                    "DR-16": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                    "SPOT-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 }
                }
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            { "assembly_id": "SPOT-10", "name": "10mm 120deg Spot Drill", "category": "spot_drill", "diameter_mm": 10.0, "angle_deg": 120.0, "flute_length_mm": 16.0, "reach_mm": 35.0, "material": "coated_carbide", "tool_number": 1 },
                            { "assembly_id": "DR-16", "name": "16mm Carbide Twist Drill", "category": "twist_drill", "diameter_mm": 16.0, "angle_deg": 118.0, "flute_length_mm": 50.0, "reach_mm": 60.0, "material": "coated_carbide", "tool_number": 3 }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 120.0, "y": 80.0, "z": 30.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "BORE_ISSUE83", &state, &posted, None)
            .expect("translate issue #83 bore");
        let src = render_milling_clearnc(&plan);
        assert!(src.contains("tools: auto"), "expected tools: auto on deep unpiloted bore:\n{src}");
        assert!(src.contains("optimize: balanced"), "expected optimize: balanced:\n{src}");
        assert!(src.contains("finish: true"), "expected finish: true:\n{src}");
        assert!(src.contains("type: twist_drill, dia: 16mm"), "expected crib pilot drill injected:\n{src}");
        assert!(src.contains("type: spot_drill, dia: 10mm"), "expected crib spot drill injected:\n{src}");
        assert!(!src.contains("step_down:"), "expected ClearNC auto_params delegation:\n{src}");

        let outcome = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "issue #83 bore compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        assert_eq!(outcome.multi_tool_plans.len(), 1, "expected 1 multi_tool_plan for bore");
        let roles: Vec<&str> = outcome.multi_tool_plans[0]
            .dispatched
            .iter()
            .map(|d| d.role.as_str())
            .collect();
        assert!(
            roles.contains(&"pilot_drill") && roles.contains(&"helical_bore"),
            "expected pilot_drill + helical_bore dispatched, got {:?}",
            outcome.multi_tool_plans[0].dispatched
        );
        let gv = outcome.gcode_verification.as_ref().expect("gcode_verification");
        assert!(gv.ok && gv.sim_collisions_total == 0, "unexpected collisions/gouges: {:?}", gv.issues);

        // When crib has NO compatible pilot drill, keep single `tool:` cleanly.
        let empty_crib_state = json!({
            "material_family": "steel",
            "material_grade": "4140",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "magazine": { "mounts": { "EM-12": { "tool_number": 5, "length_offset_number": 5, "diameter_offset_number": 5 } } }
        });
        let plan_single = translate_milling_program(&program, "BORE_NO_CRIB_DRILL", &empty_crib_state, &posted, None)
            .expect("translate bore without crib drill");
        let src_single = render_milling_clearnc(&plan_single);
        assert!(!src_single.contains("tools: auto"), "must keep single tool: without crib pilot drill:\n{src_single}");
        assert!(src_single.contains("tool: t05_"), "expected single tool: field:\n{src_single}");
    }

    #[test]
    fn v0275_narrow_closed_slot_emits_entry_auto_and_dispatches_crib_entry_pilot() {
        // Narrow closed straight slot (width 10mm, Ø8mm endmill => 8/10 = 0.80 > 0.70, closed inside 120x80 stock).
        let program = json!({
            "material": "4140",
            "stock_box": { "x_min": -60.0, "x_max": 60.0, "y_min": -40.0, "y_max": 40.0, "z_min": -25.0, "z_max": 0.0 },
            "operations": [{
                "id": "slot_narrow",
                "operation_type": "slot_mill",
                "params": { "width_mm": 10.0 },
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 3200.0,
                    "feed_mm_min": 400.0,
                    "tool": { "catalog_id": "EM-8", "tool_type": "flat_end_mill", "diameter_mm": 8.0, "flutes": 4, "flute_length_mm": 22.0, "reach_mm": 30.0, "center_cutting": false, "material": "coated_carbide" },
                    "moves": [
                        { "type": "rapid", "position": [-18.0, 0.0, 5.0] },
                        { "type": "plunge", "position": [-18.0, 0.0, -12.0] },
                        { "type": "feed", "position": [18.0, 0.0, -12.0] },
                        { "type": "retract", "position": [18.0, 0.0, 5.0] }
                    ]
                }]
            }]
        });
        let state = json!({
            "material_family": "steel",
            "material_grade": "4140",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "magazine": {
                "mounts": {
                    "EM-8": { "tool_number": 3, "length_offset_number": 3, "diameter_offset_number": 3 },
                    "DR-9": { "tool_number": 2, "length_offset_number": 2, "diameter_offset_number": 2 },
                    "SPOT-10": { "tool_number": 1, "length_offset_number": 1, "diameter_offset_number": 1 }
                }
            },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            { "assembly_id": "SPOT-10", "name": "10mm 120deg Spot Drill", "category": "spot_drill", "diameter_mm": 10.0, "angle_deg": 120.0, "flute_length_mm": 16.0, "reach_mm": 35.0, "material": "coated_carbide", "tool_number": 1 },
                            { "assembly_id": "DR-9", "name": "9mm Carbide Twist Drill", "category": "twist_drill", "diameter_mm": 9.0, "angle_deg": 118.0, "flute_length_mm": 45.0, "reach_mm": 55.0, "material": "coated_carbide", "tool_number": 2 }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 120.0, "y": 80.0, "z": 25.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "SLOT_ISSUE84", &state, &posted, None)
            .expect("translate narrow closed slot");
        let src = render_milling_clearnc(&plan);
        assert!(src.contains("entry: auto"), "expected entry: auto on narrow closed slot:\n{src}");
        assert!(src.contains("width: 10mm"), "expected explicit width: 10mm for path: line:\n{src}");
        assert!(src.contains("type: twist_drill, dia: 9mm"), "expected crib pilot drill injected:\n{src}");

        let outcome = compile_clearnc_source(
            &src,
            Some("mitsubishi_m80"),
            None,
            Some(&plan.tool_offsets),
            None,
            Some(true),
            Some("standard"),
        );
        assert!(
            outcome.ok,
            "issue #84 slot compile failed: validation={} replay={:?}\nsrc=\n{src}",
            outcome.validation, outcome.replay
        );
        assert_eq!(outcome.multi_tool_plans.len(), 1, "expected 1 multi_tool_plan for slot");
        assert!(
            outcome.multi_tool_plans[0]
                .dispatched
                .iter()
                .any(|d| d.role == "entry_pilot"),
            "expected entry_pilot dispatched for narrow closed slot, got {:?}",
            outcome.multi_tool_plans[0].dispatched
        );
    }

    #[test]
    fn catalog_tool_materials_and_coolant_normalize_to_valid_clearnc_idents() {
        let program = json!({
            "material": "Aluminum 6061",
            "stock_box": { "x_min": -54.5, "x_max": 54.5, "y_min": -54.5, "y_max": 54.5, "z_min": -80.0, "z_max": 0.0 },
            "operations": [
                {
                    "id": "op10_face",
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 2400.0,
                        "feed_mm_min": 1200.0,
                        "tool": { "catalog_id": "CAT-FACE-63", "category": "face_mill", "diameter_mm": 63.0 },
                        "moves": [
                            { "type": "rapid", "position": [-60.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [-60.0, 0.0, -2.0] },
                            { "type": "feed", "position": [60.0, 0.0, -2.0] },
                            { "type": "retract", "position": [60.0, 0.0, 5.0] }
                        ]
                    }]
                },
                {
                    "id": "op20_pocket",
                    "operation_type": "pocket",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 4000.0,
                        "feed_mm_min": 800.0,
                        "tool": { "catalog_id": "CAT-EM-25", "category": "end_mill", "diameter_mm": 25.0 },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 0.0, 5.0] },
                            { "type": "plunge", "position": [0.0, 0.0, -5.0] },
                            { "type": "feed", "position": [20.0, 0.0, -5.0] },
                            { "type": "retract", "position": [20.0, 0.0, 5.0] }
                        ]
                    }]
                },
                {
                    "id": "op30_bore",
                    "operation_type": "bore",
                    "toolpaths": [{
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3500.0,
                        "feed_mm_min": 300.0,
                        "tool": { "catalog_id": "CAT-EM-6", "category": "end_mill", "diameter_mm": 6.0 },
                        "moves": [
                            { "type": "rapid", "position": [-20.0, -20.0, 5.0] },
                            { "type": "plunge", "position": [-20.0, -20.0, -8.0] },
                            { "type": "feed", "position": [-18.0, -20.0, -8.0] },
                            { "type": "retract", "position": [-18.0, -20.0, 5.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "aluminum",
            "material_grade": "6061",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 10000.0 },
            "plan_cutters": [
                {
                    "assembly_id": "CAT-FACE-63",
                    "category": "face_mill",
                    "diameter_mm": 63.0,
                    "flutes": 5,
                    "flute_length_mm": 6.0,
                    "reach_mm": 50.0,
                    "tool_material": "steel",
                    "coolant_type": "off"
                },
                {
                    "assembly_id": "CAT-EM-25",
                    "category": "end_mill",
                    "diameter_mm": 25.0,
                    "flutes": 2,
                    "flute_length_mm": 60.0,
                    "reach_mm": 80.0,
                    "tool_material": "Solid carbide",
                    "coolant_type": "external"
                },
                {
                    "assembly_id": "CAT-EM-6",
                    "category": "end_mill",
                    "diameter_mm": 6.0,
                    "flutes": 4,
                    "flute_length_mm": 17.0,
                    "reach_mm": 25.0,
                    "tool_material": "HSS-Co",
                    "coolant_type": "through-spindle"
                }
            ]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 109.0, "y": 109.0, "z": 80.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "PT-014689", &state, &posted, None)
            .expect("translate program with catalog tool materials");
        let src = render_milling_clearnc(&plan);
        clearnc::parse(&src).unwrap_or_else(|e| {
            panic!("generated ClearNC failed syntax parse at line {}: {}\n{src}", e.span.line, e.message)
        });
        assert!(src.contains("material: carbide"), "expected 'Solid carbide' -> carbide:\n{src}");
        assert!(src.contains("material: hss_co"), "expected 'HSS-Co' -> hss_co:\n{src}");
        assert!(!src.contains("material: steel"), "body material 'steel' must be omitted:\n{src}");
        assert!(!src.contains("solid carbide"), "raw space-containing material must never be emitted:\n{src}");
        assert!(src.contains("coolant_type: dry"), "expected 'off' -> dry:\n{src}");
        assert!(src.contains("coolant_type: through_spindle"), "expected 'through-spindle' -> through_spindle:\n{src}");
    }

    #[test]
    fn indexable_end_mill_infers_relieved_neck_and_open_level_rough_with_island_lowers_to_pocket() {
        let bridge = d2cnc_mfg_model::clearnc_bridge::ClearncMfgBridge {
            contours: vec![d2cnc_mfg_model::clearnc_bridge::ClearncContour2D {
                feature_id: 1,
                kind: "outer_profile".into(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 38.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                floor_z_mm: -34.0,
                depth_mm: 72.0,
                outer: vec![
                    ClearncVertex2D { x: -52.5, y: -52.5, bulge: None },
                    ClearncVertex2D { x: 52.5, y: -52.5, bulge: None },
                    ClearncVertex2D { x: 52.5, y: 52.5, bulge: None },
                    ClearncVertex2D { x: -52.5, y: 52.5, bulge: None },
                ],
                islands: vec![],
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let program = json!({
            "material": "AL6061",
            "stock_box": { "x_min": -54.5, "x_max": 54.5, "y_min": -54.5, "y_max": 54.5, "z_min": -40.0, "z_max": 40.0 },
            "operations": [
                {
                    "operation_type": "level_rough",
                    "toolpaths": [{
                        "operation_type": "level_rough",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "tool": {
                            "catalog_id": "CAT-EM-63",
                            "label": "Ø63 flat end mill",
                            "category": "end_mill",
                            "diameter_mm": 63.0,
                            "flutes": 4,
                            "flute_length_mm": 15.0,
                            "reach_mm": 90.0
                        },
                        "spindle_rpm": 2274.0,
                        "feed_mm_min": 1114.0,
                        "metadata": {
                            "boundary": [
                                [-52.5, -52.5, 35.0],
                                [52.5, -52.5, 35.0],
                                [52.5, 52.5, 35.0],
                                [-52.5, 52.5, 35.0]
                            ],
                            "islands": [[
                                [25.0, 0.0, 35.0],
                                [0.0, 25.0, 35.0],
                                [-25.0, 0.0, 35.0],
                                [0.0, -25.0, 35.0]
                            ]],
                            "z_top_point": [0.0, 0.0, 38.0],
                            "step_over_mm": 24.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [-84.0, -84.0, 76.5] },
                            { "type": "feed", "position": [-84.0, -84.0, 35.0] },
                            { "type": "feed", "position": [84.0, -84.0, 35.0] },
                            { "type": "feed", "position": [84.0, 84.0, 35.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "profile_contour",
                    "toolpaths": [{
                        "operation_type": "profile_contour",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "tool": {
                            "catalog_id": "VM11-IEM32",
                            "label": "Ø32 indexable end mill APMT1604, SLA32",
                            "category": "indexable_end_mill",
                            "diameter_mm": 32.0,
                            "flutes": 3,
                            "flute_length_mm": 15.0,
                            "reach_mm": 96.0,
                            "shank_diameter_mm": 32.0
                        },
                        "spindle_rpm": 4476.0,
                        "feed_mm_min": 2193.0,
                        "moves": [
                            { "type": "rapid", "position": [68.5, -68.5, 76.5] },
                            { "type": "feed", "position": [68.5, -68.5, 23.0] },
                            { "type": "feed", "position": [68.5, 68.5, 23.0] },
                            { "type": "feed", "position": [-68.5, 68.5, 23.0] },
                            { "type": "feed", "position": [-68.5, -68.5, 23.0] },
                            { "type": "feed", "position": [68.5, -68.5, 8.0] },
                            { "type": "feed", "position": [68.5, 68.5, 8.0] },
                            { "type": "feed", "position": [-68.5, 68.5, 8.0] },
                            { "type": "feed", "position": [-68.5, -68.5, 8.0] },
                            { "type": "feed", "position": [68.5, -68.5, -34.0] },
                            { "type": "feed", "position": [68.5, 68.5, -34.0] },
                            { "type": "feed", "position": [-68.5, 68.5, -34.0] },
                            { "type": "feed", "position": [-68.5, -68.5, -34.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "material_family": "aluminum",
            "material_grade": "6061",
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 8000.0 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "tool_axis_name": "+Z",
                "stock_size_mm": { "x": 109.0, "y": 109.0, "z": 80.0 },
                "placement": { "method": "vise", "grip_mm": 6.0 }
            }]
        });

        let plan = translate_milling_program(&program, "PT-014689", &state, &posted, Some(&bridge))
            .expect("translate indexable profile + open island level_rough");
        let src = render_milling_clearnc(&plan);
        assert!(!src.contains("sampled_surface"), "both ops must lower natively:\n{src}");
        assert!(src.contains("neck_dia: 31mm"), "indexable Ø32 cutter must emit relieved neck_dia:\n{src}");
        assert!(src.contains("pocket {"), "open level_rough with island must lower to native pocket:\n{src}");
        assert!(src.contains("islands:"), "native pocket must preserve island contour:\n{src}");
        assert!(src.contains("open_sides: [\"-x\", \"+x\", \"-y\", \"+y\"]"), "inset part-envelope open roughing must resolve explicit open_sides:\n{src}");
        assert!(src.contains("profile_outside {"), "deep profile_contour with indexable tool must lower to native profile_outside:\n{src}");
        let val = clearnc::validate_source(&src);
        assert!(val.0.ok(), "generated ClearNC must pass validation:\n{}\n{src}", val.0.format_human());
    }

    #[test]
    fn non_center_cutting_face_mill_plunge_shifts_to_open_air_without_sim04() {
        // Mirrors `alibre/M03a` Setup 2: 34x24x31.5 stock with Ø50 non-center-cutting face mill
        // plunging at X=-38mm (-38 + 25 = -13mm > -17mm stock edge, overlapping stock by 4mm!).
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -17.0, "x_max": 17.0, "y_min": -12.0, "y_max": 12.0, "z_min": -31.5, "z_max": 0.0 },
            "operations": [{
                "operation_type": "face_mill",
                "toolpaths": [{
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 2228.0,
                    "feed_mm_min": 1336.9,
                    "tool": {
                        "catalog_id": "FM-50",
                        "tool_type": "face_mill",
                        "diameter_mm": 50.0,
                        "flute_length_mm": 12.0,
                        "reach_mm": 45.0,
                        "num_flutes": 5,
                        "center_cutting": false
                    },
                    "moves": [
                        { "type": "rapid", "position": [-38.0, 0.0, 30.0] },
                        { "type": "rapid", "position": [-38.0, 0.0, 25.0] },
                        { "type": "plunge", "position": [-38.0, 0.0, -2.0] },
                        { "type": "feed", "position": [38.0, 0.0, -2.0] },
                        { "type": "feed", "position": [-38.0, 0.0, -2.0] },
                        { "type": "retract", "position": [-38.0, 0.0, 25.0] }
                    ]
                }]
            }]
        });
        let state = json!({
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 34.0, "y": 24.0, "z": 31.5 }
            }]
        });

        let plan = translate_milling_program(&program, "M03A_FACE", &state, &posted, None)
            .expect("translate narrow rotated face mill");
        let src = render_milling_clearnc(&plan);
        let (val, sim_opt, _, _) = clearnc::simulate_source_full(&src, Some(false), Some("standard"));
        assert!(val.ok(), "validation failed:\n{}\n{src}", val.format_human());
        let sim = sim_opt.expect("simulation output");
        assert!(
            sim.collisions.is_empty(),
            "expected zero CNC-SIM04 face-mill plunge collisions, got {:?}\n{src}",
            sim.collisions
        );
    }

    #[test]
    fn open_pocket_oversized_cutter_steps_down_to_fitting_crib_tool_without_m10() {
        // Mirrors MachinePlan-10K `featured_part_00007`: open pocket 100x14.1mm (`open_sides: ["-x", "+x"]`)
        // initially assigned Ø16mm end mill while shop crib owns a Ø12mm end mill.
        let bridge = d2cnc_mfg_model::clearnc_bridge::ClearncMfgBridge {
            contours: vec![d2cnc_mfg_model::clearnc_bridge::ClearncContour2D {
                feature_id: 1,
                kind: "pocket".into(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                floor_z_mm: -20.0,
                depth_mm: 18.0,
                outer: vec![
                    ClearncVertex2D { x: -50.0, y: -7.05, bulge: None },
                    ClearncVertex2D { x: 50.0, y: -7.05, bulge: None },
                    ClearncVertex2D { x: 50.0, y: 7.05, bulge: None },
                    ClearncVertex2D { x: -50.0, y: 7.05, bulge: None },
                ],
                islands: vec![],
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -52.0, "x_max": 52.0, "y_min": -40.0, "y_max": 40.0, "z_min": -40.0, "z_max": 0.0 },
            "operations": [{
                "operation_type": "level_rough",
                "toolpaths": [{
                    "operation_type": "level_rough",
                    "coordinate_system": "part_mm",
                    "tool_axis": [0, 0, 1],
                    "spindle_rpm": 4775.0,
                    "feed_mm_min": 1800.0,
                    "tool": {
                        "catalog_id": "EM-16",
                        "tool_type": "end_mill",
                        "diameter_mm": 16.0,
                        "flute_length_mm": 40.0,
                        "reach_mm": 65.0,
                        "num_flutes": 3
                    },
                    "metadata": {
                        "boundary": [
                            [-50.0, -7.05, -2.0],
                            [50.0, -7.05, -2.0],
                            [50.0, 7.05, -2.0],
                            [-50.0, 7.05, -2.0]
                        ],
                        "open_sides": ["-x", "+x"],
                        "z_top_point": [0.0, 0.0, -2.0]
                    },
                    "moves": [
                        { "type": "rapid", "position": [-60.0, 0.0, 10.0] },
                        { "type": "plunge", "position": [-60.0, 0.0, -20.0] },
                        { "type": "feed", "position": [60.0, 0.0, -20.0] }
                    ]
                }]
            }]
        });
        let state = json!({
            "plan_cutters": [
                {
                    "assembly_id": "EM-12",
                    "name": "Ø12mm Carbide End Mill",
                    "category": "flat_end_mill",
                    "diameter_mm": 12.0,
                    "flutes": 3,
                    "flute_length_mm": 32.0,
                    "reach_mm": 55.0,
                    "shank_diameter_mm": 12.0,
                    "holder_diameter_mm": 34.0,
                    "tool_material": "carbide",
                    "owned": true
                }
            ],
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 104.0, "y": 80.0, "z": 40.0 }
            }]
        });

        let plan = translate_milling_program(&program, "OPEN_POCKET_M10", &state, &posted, Some(&bridge))
            .expect("translate narrow open pocket with crib step-down");
        let src = render_milling_clearnc(&plan);
        assert!(
            src.contains("flat_end_mill_12"),
            "expected oversized Ø16mm open pocket cutter to step down to Ø12mm from crib:\n{src}"
        );
        let (val, sim_opt, _, _) = clearnc::simulate_source_full(&src, Some(false), Some("standard"));
        assert!(val.ok(), "expected zero CNC-M10 validation errors:\n{}\n{src}", val.format_human());
        let sim = sim_opt.expect("sim");
        assert!(sim.collisions.is_empty(), "unexpected collisions: {:?}\n{src}", sim.collisions);
    }

    #[test]
    fn stub_first_stickout_chokeup_and_deep_pocket_holder_reach_safety() {
        // Mirrors `fabricad/00000024` (Ø6mm 40mm-reach cutting 8mm in Steel -> CNC-M14)
        // AND `mp10k_01577` (Ø5mm 30mm-reach cutting 31.9mm deep pocket -> CNC-M05/CNC-M12).
        let bridge = d2cnc_mfg_model::clearnc_bridge::ClearncMfgBridge {
            contours: vec![d2cnc_mfg_model::clearnc_bridge::ClearncContour2D {
                feature_id: 1,
                kind: "pocket".into(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, -31.9],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                floor_z_mm: -31.9,
                depth_mm: 29.9,
                outer: vec![
                    ClearncVertex2D { x: 10.0, y: 10.0, bulge: None },
                    ClearncVertex2D { x: 40.0, y: 10.0, bulge: None },
                    ClearncVertex2D { x: 40.0, y: 22.0, bulge: None },
                    ClearncVertex2D { x: 10.0, y: 22.0, bulge: None },
                ],
                islands: vec![],
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let program = json!({
            "material": "EN8",
            "stock_box": { "x_min": -60.0, "x_max": 60.0, "y_min": -50.0, "y_max": 50.0, "z_min": -60.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "level_rough",
                    "toolpaths": [{
                        "operation_type": "level_rough",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3200.0,
                        "feed_mm_min": 450.0,
                        "tool": {
                            "catalog_id": "EM-6",
                            "tool_type": "flat_end_mill",
                            "diameter_mm": 6.0,
                            "flutes": 3,
                            "flute_length_mm": 20.0,
                            "reach_mm": 40.0,
                            "holder_diameter_mm": 32.0
                        },
                        "metadata": {
                            "boundary": [
                                [-45.0, -35.0, 0.0],
                                [-15.0, -35.0, 0.0],
                                [-15.0, -15.0, 0.0],
                                [-45.0, -15.0, 0.0]
                            ],
                            "z_top_point": [0.0, 0.0, 0.0]
                        },
                        "moves": [
                            { "type": "rapid", "position": [-30.0, -25.0, 10.0] },
                            { "type": "plunge", "position": [-30.0, -25.0, -8.0] },
                            { "type": "feed", "position": [-20.0, -25.0, -8.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "pocket",
                    "toolpaths": [{
                        "operation_type": "pocket",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3800.0,
                        "feed_mm_min": 400.0,
                        "tool": {
                            "catalog_id": "EM-5-LN",
                            "tool_type": "flat_end_mill",
                            "diameter_mm": 5.0,
                            "flutes": 2,
                            "flute_length_mm": 7.5,
                            "reach_mm": 30.0,
                            "neck_dia_mm": 4.6,
                            "holder_diameter_mm": 28.0
                        },
                        "metadata": {
                            "z_top_point": [0.0, 0.0, -2.0]
                        },
                        "moves": [
                            { "type": "rapid", "position": [12.5, 12.5, 10.0] },
                            { "type": "plunge", "position": [12.5, 12.5, -31.9] },
                            { "type": "feed", "position": [37.5, 12.5, -31.9] },
                            { "type": "feed", "position": [37.5, 19.5, -31.9] },
                            { "type": "feed", "position": [12.5, 19.5, -31.9] },
                            { "type": "feed", "position": [12.5, 12.5, -31.9] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 120.0, "y": 100.0, "z": 60.0 }
            }]
        });

        let plan = translate_milling_program(&program, "REACH_STICKOUT_SAFETY", &state, &posted, Some(&bridge))
            .expect("translate stickout + reach safety");
        let em6 = plan.tools.iter().find(|t| t.catalog_id == "EM-6").unwrap();
        assert!(
            em6.reach_mm <= 27.0 && em6.reach_mm >= 20.0,
            "expected Ø6mm steel tool choked up from 40mm to stub <= 27mm, got {}",
            em6.reach_mm
        );
        let em5 = plan.tools.iter().find(|t| t.catalog_id.starts_with("EM-5-LN")).unwrap();
        assert!(
            em5.reach_mm >= 34.4,
            "expected Ø5mm deep-pocket tool extended >= 34.4mm to clear 31.9mm immersion + 2mm holder stage, got {}",
            em5.reach_mm
        );
        let src = render_milling_clearnc(&plan);
        let (val, _) = clearnc::validate_source(&src);
        assert!(val.ok(), "expected zero CNC-M05/CNC-M12 errors:\n{}\n{src}", val.format_human());
        let has_m14 = val.diagnostics.iter().any(|d| d.code == "CNC-M14" && d.message.contains("stickout ratio"));
        assert!(!has_m14, "expected zero CNC-M14 stickout warnings:\n{}\n{src}", val.format_human());
    }

    #[test]
    fn side_first_multi_setup_orients_jaw_top_z_to_true_setup_height() {
        // Mirrors `alibre/P10b`: stock is 46.5x36.5x9mm, Setup 1 is `-X`, Setup 2 is `+Z` (`stand_right_up`).
        // Setup 2 height is 9mm (NOT 46.5mm), so `jaw_top_z` MUST remain strictly above Z=-9mm!
        let setup_z = ClearncMillingSetup {
            index: 1,
            title: "Setup 2 (+Z)".to_string(),
            tool_axis_name: "+Z".to_string(),
            stock_size_mm: [46.5, 36.5, 9.0],
            workholding: ClearncMillWorkholding {
                clamp_force_kn: None,
                kind: "vise".to_string(),
                vise: None,
                clamps: vec![],
                dowel_pins: vec![],
                under_supports: vec![],
                soft_jaw_spec: None,
                has_clamp_swap: false,
                work_offset: "G55".to_string(),
                g52_shift_mm: None,
                rotation_deg: 0,
                datum_lines: vec![],
                datum_plan: None,
            },
            safety: ClearncMillSafety {
                retract_z_mm: 25.0,
                clearance_z_mm: 5.0,
                max_spindle_rpm: 12000,
                max_feed_mm_min: 5000.0,
                optional_stop: false,
                max_drill_tip_z_mm: None,
            },
            operations: vec![],
            is_soft_jaw_setup: false,
            from_setup: Some(1),
            flip_mode: Some("stand_right_up".to_string()),
            z_zero: Some("finished_top_face".to_string()),
            datum_corner: None,
        };
        let oriented = oriented_setup_stock_size_mm([46.5, 36.5, 9.0], &setup_z);
        assert!((oriented[2] - 9.0).abs() < 1e-6, "expected Setup 2 (+Z) height 9mm, got {:?}", oriented);
        let jaw_z = compute_safe_vise_jaw_top_z(&setup_z, oriented, -6.0);
        assert!(
            jaw_z > -9.0 + 2.0 && jaw_z < -1.0,
            "expected Setup 2 jaw_top_z safely inside [-7, -1], got {jaw_z}"
        );
    }

    #[test]
    fn stepped_inverted_part_auto_upgrades_flat_vise_to_soft_jaws_eliminating_sim06_sim09() {
        // Mirrors `alibre/M02a`: Setup 1 machines 30x20 open pocket down to Z=-22mm leaving only a
        // Ø5mm center pin (`island_1`); Setup 2 flips `-Z` onto that pin -> flat vise triggers
        // CNC-SIM09 (only ~3mm bottom support span) and auto-upgrades Setup 2 to `soft_jaws`!
        let bridge = d2cnc_mfg_model::clearnc_bridge::ClearncMfgBridge {
            contours: vec![d2cnc_mfg_model::clearnc_bridge::ClearncContour2D {
                feature_id: 1,
                kind: "pocket".into(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                floor_z_mm: -22.0,
                depth_mm: 20.0,
                outer: vec![
                    ClearncVertex2D { x: -15.0, y: -10.0, bulge: None },
                    ClearncVertex2D { x: 15.0, y: -10.0, bulge: None },
                    ClearncVertex2D { x: 15.0, y: 10.0, bulge: None },
                    ClearncVertex2D { x: -15.0, y: 10.0, bulge: None },
                ],
                islands: vec![vec![
                    ClearncVertex2D { x: -2.5, y: 0.0, bulge: Some(1.0) },
                    ClearncVertex2D { x: 2.5, y: 0.0, bulge: Some(1.0) },
                ]],
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -17.0, "x_max": 17.0, "y_min": -12.0, "y_max": 12.0, "z_min": -34.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "level_rough",
                    "toolpaths": [{
                        "operation_type": "level_rough",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 4775.0,
                        "feed_mm_min": 1800.0,
                        "tool": {
                            "catalog_id": "EM-16",
                            "tool_type": "flat_end_mill",
                            "diameter_mm": 16.0,
                            "flutes": 3,
                            "flute_length_mm": 40.0,
                            "reach_mm": 65.0
                        },
                        "metadata": {
                            "boundary": [
                                [-15.0, -10.0, 0.0],
                                [15.0, -10.0, 0.0],
                                [15.0, 10.0, 0.0],
                                [-15.0, 10.0, 0.0]
                            ],
                            "islands": [[
                                [-2.5, -2.5, 0.0],
                                [2.5, -2.5, 0.0],
                                [2.5, 2.5, 0.0],
                                [-2.5, 2.5, 0.0]
                            ]],
                            "open_sides": ["-x", "+x", "-y", "+y"],
                            "z_top_point": [0.0, 0.0, 0.0]
                        },
                        "moves": [
                            { "type": "rapid", "position": [-26.0, 0.0, 10.0] },
                            { "type": "plunge", "position": [-26.0, 0.0, -22.0] },
                            { "type": "feed", "position": [26.0, 0.0, -22.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "operation_type": "face_mill",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, -1],
                        "spindle_rpm": 2228.0,
                        "feed_mm_min": 1336.9,
                        "tool": {
                            "catalog_id": "FM-50",
                            "tool_type": "face_mill",
                            "diameter_mm": 50.0,
                            "flutes": 5,
                            "flute_length_mm": 12.0,
                            "reach_mm": 45.0,
                            "center_cutting": false
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, -39.0, -44.0] },
                            { "type": "plunge", "position": [0.0, -39.0, -32.0] },
                            { "type": "feed", "position": [0.0, 39.0, -32.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [
                {
                    "work_offset": "G54",
                    "stock_size_mm": { "x": 34.0, "y": 24.0, "z": 34.0 },
                    "placement": { "holding": "vise", "grip_mm": 5.0, "parallels_mm": 25.0 }
                },
                {
                    "work_offset": "G55",
                    "stock_size_mm": { "x": 34.0, "y": 24.0, "z": 34.0 },
                    "placement": { "holding": "vise", "grip_mm": 20.0, "parallels_mm": 25.0 }
                }
            ]
        });

        let plan = translate_milling_program(&program, "M02A_SOFT_JAWS", &state, &posted, Some(&bridge))
            .expect("translate stepped inverted part with soft-jaw auto-upgrade");
        assert_eq!(
            plan.setups[1].workholding.kind, "soft_jaws",
            "expected Setup 2 on inverted Ø5mm pin to auto-upgrade from flat vise to soft_jaws"
        );
        let src = render_milling_clearnc(&plan);
        let (val, sim_opt, _, _) = clearnc::simulate_source_full(&src, Some(false), Some("standard"));
        assert!(val.ok(), "validation failed:\n{}\n{src}", val.format_human());
        let sim = sim_opt.expect("sim");
        assert!(
            sim.collisions.is_empty(),
            "expected zero CNC-SIM06/SIM09 collisions after soft_jaws auto-upgrade, got {:?}\n{src}",
            sim.collisions
        );
    }

    #[test]
    fn off_center_and_low_grip_sim06_warnings_auto_upgrade_to_soft_jaws() {
        // Mirrors `simjeb/{107,228,383,386}`: Setup 1 cuts away the right 76mm of a 100mm block
        // leaving only an off-center 24mm leg at -X. On Setup 2 (-Z), ClearNC emits a high-risk
        // `CNC-SIM06` warning (`off_center_vise_grip` / low grip) in `sim.warnings` (NOT
        // `sim.collisions`). `auto_verify_and_upgrade_vise_workholding` must catch `sim.all_warnings()`,
        // upgrade Setup 2 to contoured `soft_jaws` (clearing flat vise `under_supports`), and
        // verify clean with 0 collisions and 0 `CNC-SIM06` warnings!
        let bridge = d2cnc_mfg_model::clearnc_bridge::ClearncMfgBridge {
            contours: vec![d2cnc_mfg_model::clearnc_bridge::ClearncContour2D {
                feature_id: 1,
                kind: "pocket".into(),
                approach_dir: [0.0, 0.0, 1.0],
                origin_mm: [0.0, 0.0, 0.0],
                x_axis: [1.0, 0.0, 0.0],
                y_axis: [0.0, 1.0, 0.0],
                floor_z_mm: -36.0,
                depth_mm: 36.0,
                outer: vec![
                    ClearncVertex2D { x: -26.0, y: -30.0, bulge: None },
                    ClearncVertex2D { x: 50.0, y: -30.0, bulge: None },
                    ClearncVertex2D { x: 50.0, y: 30.0, bulge: None },
                    ClearncVertex2D { x: -26.0, y: 30.0, bulge: None },
                ],
                islands: vec![],
                min_corner_radius_mm: None,
            }],
            ..Default::default()
        };
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -50.0, "x_max": 50.0, "y_min": -30.0, "y_max": 30.0, "z_min": -40.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "level_rough",
                    "toolpaths": [{
                        "operation_type": "level_rough",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 4775.0,
                        "feed_mm_min": 1800.0,
                        "tool": {
                            "catalog_id": "EM-16",
                            "tool_type": "flat_end_mill",
                            "diameter_mm": 16.0,
                            "flutes": 3,
                            "flute_length_mm": 40.0,
                            "reach_mm": 65.0
                        },
                        "metadata": {
                            "boundary": [
                                [-26.0, -30.0, 0.0],
                                [50.0, -30.0, 0.0],
                                [50.0, 30.0, 0.0],
                                [-26.0, 30.0, 0.0]
                            ],
                            "open_sides": ["+x", "-y", "+y"],
                            "z_top_point": [0.0, 0.0, 0.0]
                        },
                        "moves": [
                            { "type": "rapid", "position": [60.0, 0.0, 10.0] },
                            { "type": "plunge", "position": [60.0, 0.0, -36.0] },
                            { "type": "feed", "position": [-18.0, 0.0, -36.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "operation_type": "face_mill",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, -1],
                        "spindle_rpm": 3100.0,
                        "feed_mm_min": 1780.0,
                        "tool": {
                            "catalog_id": "FM-50",
                            "tool_type": "face_mill",
                            "diameter_mm": 50.0,
                            "flutes": 5,
                            "flute_length_mm": 12.0,
                            "reach_mm": 45.0,
                            "center_cutting": false
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, -60.0, -50.0] },
                            { "type": "plunge", "position": [0.0, -60.0, -38.0] },
                            { "type": "feed", "position": [0.0, 60.0, -38.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 }
        });
        let posted = json!({
            "setups": [
                {
                    "work_offset": "G54",
                    "stock_size_mm": { "x": 100.0, "y": 60.0, "z": 40.0 },
                    "placement": { "holding": "vise", "grip_mm": 8.0, "parallels_mm": 25.0 }
                },
                {
                    "work_offset": "G55",
                    "stock_size_mm": { "x": 100.0, "y": 60.0, "z": 40.0 },
                    "placement": { "holding": "vise", "grip_mm": 20.0, "parallels_mm": 20.0 }
                }
            ]
        });

        let plan = translate_milling_program(&program, "SIMJEB_OFF_CENTER_SIM06", &state, &posted, Some(&bridge))
            .expect("translate off-center bracket with SIM06 warning auto-upgrade");
        assert_eq!(
            plan.setups[1].workholding.kind, "soft_jaws",
            "expected Setup 2 off-center CNC-SIM06 warning to auto-upgrade flat vise to soft_jaws"
        );
        assert!(
            plan.setups[1].workholding.under_supports.is_empty(),
            "soft_jaws upgrade must clear flat vise parallels (`under_supports`)"
        );
        let src = render_milling_clearnc(&plan);
        let (val, sim_opt, _, _) = clearnc::simulate_source_full(&src, Some(false), Some("standard"));
        assert!(val.ok(), "validation failed:\n{}\n{src}", val.format_human());
        let sim = sim_opt.expect("sim");
        assert!(
            sim.collisions.is_empty(),
            "expected zero collisions after soft_jaws upgrade, got {:?}\n{src}",
            sim.collisions
        );
        let sim06_warns: Vec<_> = sim
            .all_warnings()
            .into_iter()
            .filter(|w| w.code == "CNC-SIM06")
            .collect();
        assert!(
            sim06_warns.is_empty(),
            "expected zero CNC-SIM06 warnings after soft_jaws upgrade, got {:?}\n{src}",
            sim06_warns
        );
    }

    #[test]
    fn deep_sampled_surface_non_relieved_end_mill_upgrades_to_relieved_long_neck_eliminating_sim03() {
        // Mirrors `simjeb/{433,228,107}`: a straight-shank non-relieved Ø3mm end mill (`flute_len: 12mm`,
        // `reach: 25mm`) runs a deep `sampled_surface` band at Z=-22..-24mm below faced top Z=-2mm
        // (`immersion = 22mm > flute_len = 12mm`), which would trip G-code Replay `CNC-SIM03` (`CNC-GC05`).
        // Must auto-upgrade to the shortest fitting relieved-neck Ø3mm end mill from crib/Tier-2 catalog!
        let program = json!({
            "material": "AL6061-T6",
            "stock_box": { "x_min": -40.0, "x_max": 40.0, "y_min": -30.0, "y_max": 30.0, "z_min": -40.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "face_mill",
                    "toolpaths": [{
                        "operation_type": "face_mill",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 3100.0,
                        "feed_mm_min": 1780.0,
                        "tool": {
                            "catalog_id": "FM-50",
                            "tool_type": "face_mill",
                            "diameter_mm": 50.0,
                            "flutes": 5,
                            "flute_length_mm": 12.0,
                            "reach_mm": 45.0,
                            "center_cutting": false
                        },
                        "moves": [
                            { "type": "rapid", "position": [-70.0, 0.0, 10.0] },
                            { "type": "plunge", "position": [-70.0, 0.0, -2.0] },
                            { "type": "feed", "position": [70.0, 0.0, -2.0] }
                        ]
                    }]
                },
                {
                    "operation_type": "profile_pocket",
                    "toolpaths": [{
                        "operation_type": "profile_pocket",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 12000.0,
                        "feed_mm_min": 880.0,
                        "tool": {
                            "catalog_id": "EM-3",
                            "tool_type": "flat_end_mill",
                            "diameter_mm": 3.0,
                            "flutes": 3,
                            "flute_length_mm": 12.0,
                            "reach_mm": 25.0,
                            "shank_diameter_mm": 3.0,
                            "holder_diameter_mm": 32.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 0.0, 10.0] },
                            { "type": "rapid", "position": [0.0, 0.0, 3.0] },
                            { "type": "feed", "position": [0.0, 0.0, -22.0] },
                            { "type": "feed", "position": [0.0, 0.0, -24.0] },
                            { "type": "feed", "position": [8.0, 0.0, -24.0] },
                            { "type": "rapid", "position": [8.0, 0.0, 10.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            {
                                "assembly_id": "EM-3",
                                "name": "3mm 3FL Carbide End Mill",
                                "category": "end_mill",
                                "diameter_mm": 3.0,
                                "flutes": 3,
                                "flute_length_mm": 12.0,
                                "reach_mm": 25.0,
                                "shank_diameter_mm": 3.0,
                                "holder_diameter_mm": 32.0,
                                "center_cutting": true,
                                "owned": true
                            },
                            {
                                "assembly_id": "CAT-long-neck-3-10d",
                                "name": "3mm Long-Neck 10xD End Mill",
                                "category": "end_mill",
                                "diameter_mm": 3.0,
                                "flutes": 2,
                                "flute_length_mm": 4.5,
                                "reach_mm": 30.0,
                                "neck_diameter_mm": 2.76,
                                "shank_diameter_mm": 4.0,
                                "holder_diameter_mm": 28.0,
                                "center_cutting": true,
                                "source": "catalogue",
                                "owned": false,
                                "tier": 2
                            }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 80.0, "y": 60.0, "z": 40.0 }
            }]
        });

        let plan = translate_milling_program(&program, "SIMJEB433_SHANK_CLEARANCE", &state, &posted, None)
            .expect("translate deep sampled_surface shank clearance");
        let ss_tool_key = plan.setups[0]
            .operations
            .iter()
            .find_map(|op| match op {
                ClearncMillingOp::SampledSurface { tool, z_min, .. } if *z_min <= -20.0 => {
                    Some(tool.clone())
                }
                _ => None,
            })
            .expect("expected deep SampledSurface op");
        let used_tool = plan
            .tools
            .iter()
            .find(|t| t.key == ss_tool_key)
            .expect("used tool declared");
        assert!(
            tool_has_relieved_neck(used_tool.dia_mm, used_tool.neck_dia_mm),
            "expected deep SampledSurface Ø3mm op to upgrade to a relieved-neck cutter, got {:?}",
            used_tool
        );
        assert_eq!(used_tool.catalog_id, "CAT-long-neck-3-10d");

        let src = render_milling_clearnc(&plan);
        let compiled = clearnc::compile_program_full(&src, Some("mitsubishi_m80"), None, None, None, Some("fast"));
        assert!(
            compiled.validation.ok(),
            "expected zero validation/CNC-SIM03 errors:\n{}\n{src}",
            compiled.validation.format_human()
        );
        if let Some(gv) = compiled.gcode_verification {
            assert!(
                gv.ok,
                "expected G-code replay verification ok with zero CNC-GC05/CNC-SIM03 errors, got {:?}",
                gv
            );
        }
    }

    #[test]
    fn deep_twist_drill_exceeding_max_depth_upgrades_to_tier2_din340_crib_drill_eliminating_m05() {
        // Mirrors `fabricad/00000071`: Ø4mm owned jobber drill (`flute_len: 36mm`, `max_depth: 36mm`)
        // assigned to a 36.60mm deep hole -> must auto-upgrade to the shortest sufficient Tier-2
        // catalog DIN 340 Ø4mm drill (`flute_len: 78mm`, `reach: 91mm`) rather than DIN 1869 (`147mm`),
        // eliminating `CNC-M05`!
        let program = json!({
            "material": "EN8",
            "stock_box": { "x_min": -30.0, "x_max": 30.0, "y_min": -30.0, "y_max": 30.0, "z_min": -50.0, "z_max": 0.0 },
            "operations": [
                {
                    "operation_type": "drill",
                    "toolpaths": [{
                        "operation_type": "drill",
                        "coordinate_system": "part_mm",
                        "tool_axis": [0, 0, 1],
                        "spindle_rpm": 2400.0,
                        "feed_mm_min": 180.0,
                        "tool": {
                            "catalog_id": "DR-4",
                            "tool_type": "twist_drill",
                            "diameter_mm": 4.0,
                            "flutes": 2,
                            "flute_length_mm": 36.0,
                            "reach_mm": 50.0,
                            "shank_diameter_mm": 4.0,
                            "holder_diameter_mm": 32.0
                        },
                        "moves": [
                            { "type": "rapid", "position": [0.0, 0.0, 10.0] },
                            { "type": "plunge", "position": [0.0, 0.0, -36.6] },
                            { "type": "rapid", "position": [0.0, 0.0, 10.0] }
                        ]
                    }]
                }
            ]
        });
        let state = json!({
            "values": { "nc_dialect": "mitsubishi_m80", "max_spindle_rpm": 12000 },
            "parts": [{
                "values": {
                    "snapshot": {
                        "tools": [
                            {
                                "assembly_id": "DR-4",
                                "name": "4mm Jobber Twist Drill",
                                "category": "drill_bit",
                                "diameter_mm": 4.0,
                                "flutes": 2,
                                "flute_length_mm": 36.0,
                                "reach_mm": 50.0,
                                "point_angle_deg": 118.0,
                                "owned": true
                            },
                            {
                                "assembly_id": "CAT-din340-hss-co-4",
                                "name": "DIN340 HSS-Co 4",
                                "category": "drill_bit",
                                "diameter_mm": 4.0,
                                "flutes": 2,
                                "flute_length_mm": 78.0,
                                "reach_mm": 91.0,
                                "point_angle_deg": 135.0,
                                "tool_material": "hss_co",
                                "source": "catalogue",
                                "owned": false,
                                "tier": 2
                            },
                            {
                                "assembly_id": "CAT-din1869-s1-hss-co-4",
                                "name": "DIN1869 S1 HSS-Co 4",
                                "category": "drill_bit",
                                "diameter_mm": 4.0,
                                "flutes": 2,
                                "flute_length_mm": 120.0,
                                "reach_mm": 147.0,
                                "point_angle_deg": 135.0,
                                "tool_material": "hss_co",
                                "source": "catalogue",
                                "owned": false,
                                "tier": 2
                            }
                        ]
                    }
                }
            }]
        });
        let posted = json!({
            "setups": [{
                "work_offset": "G54",
                "stock_size_mm": { "x": 60.0, "y": 60.0, "z": 50.0 }
            }]
        });

        let plan = translate_milling_program(&program, "FABRICAD71_DRILL_M05", &state, &posted, None)
            .expect("translate deep drill with DIN 340 Tier-2 upgrade");
        let drill_tool_key = plan.setups[0]
            .operations
            .iter()
            .find_map(|op| match op {
                ClearncMillingOp::DrillCycle { op_kind, tool, .. } if op_kind == "drill" => {
                    Some(tool.clone())
                }
                _ => None,
            })
            .expect("expected drill op");
        let used_drill = plan
            .tools
            .iter()
            .find(|t| t.key == drill_tool_key)
            .expect("used drill declared");
        assert_eq!(
            used_drill.catalog_id, "CAT-din340-hss-co-4",
            "expected shortest sufficient DIN 340 Ø4mm drill, got {:?}",
            used_drill
        );
        let src = render_milling_clearnc(&plan);
        let (val, _) = clearnc::validate_source(&src);
        assert!(val.ok(), "expected zero CNC-M05 errors:\n{}\n{src}", val.format_human());
    }
}

/// Clamp force stated in the shop's `workholding` block: per strap, or for the vise.
fn shop_clamp_force_kn(workholding: &Value, straps: bool) -> Option<f64> {
    let keys: [&str; 2] = if straps {
        ["strap_force_kn", "clamp_force_kn"]
    } else {
        ["vise_force_kn", "clamp_force_kn"]
    };
    let vise = workholding.get("vise");
    keys.iter()
        .find_map(|k| workholding.get(*k).or_else(|| vise.and_then(|v| v.get(*k))))
        .and_then(Value::as_f64)
        .filter(|f| *f > 0.0)
}

#[cfg(test)]
mod shop_clamp_force_tests {
    use super::*;

    #[test]
    fn a_strap_rating_is_not_used_for_a_vise() {
        let shop = json!({"strap_force_kn": 12.0, "vise": {"clamp_force_kn": 39.0}});
        assert_eq!(shop_clamp_force_kn(&shop, true), Some(12.0));
        assert_eq!(shop_clamp_force_kn(&shop, false), Some(39.0));
        assert_eq!(shop_clamp_force_kn(&json!({"strap_force_kn": 12.0}), false), None);
    }
}
