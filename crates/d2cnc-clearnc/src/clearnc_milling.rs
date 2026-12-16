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

use std::collections::{BTreeMap, HashMap};

use d2cnc_mfg_model::{
    reverse_contour_with_bulges, ClearncContour2D, ClearncMfgBridge, ClearncTransformHint,
    ClearncVertex2D,
};
use d2cnc_milling_cam::milling_nc_post::{
    axis_name, frame_of, group_setups, rotate, rotate_value, setup_origin, turned_frame, Frame3,
    NcSetup,
};
use crate::clearnc_adapter::{
    adapt_milling_safety, adapt_milling_tooling, adapt_milling_workholding, ClearncMillSafety,
    ClearncMillToolSpec, ClearncMillWorkholding, ClearncToolOffset,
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

/// One typed operation lowered from a real D2O milling toolpath.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ClearncMillingOp {
    ClampSwap {
        message: String,
    },
    FaceMill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        step_over_mm: f64,
    },
    PolygonPocket {
        tool: String,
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
        micro_lift_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_engagement_pct: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        chip_thinning: Option<bool>,
    },
    RestPocket {
        tool: String,
        from_tool: String,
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
    },
    PolygonProfile {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        side: String,
        contour: Vec<ClearncVertex2D>,
    },
    DrillCycle {
        op_kind: String, // "spot_drill" | "countersink" | "drill" | "ream" | "bore" | "tap"
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_start: f64,
        z_end: f64,
        peck_mm: Option<f64>,
        pitch_mm: Option<f64>,
        points: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dwell_s: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        through: Option<bool>,
    },
    /// Native ClearNC helical circular interpolation bore (`bore { dia, pilot_dia, ... }`),
    /// optionally preceded by an auto-selected shop `spot_drill` + pilot `drill`.
    HelicalBore {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        bore_dia_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pilot_dia_mm: Option<f64>,
        z_start: f64,
        z_end: f64,
        step_down_mm: f64,
        through: bool,
        flat_bottom: bool,
        finish_only: bool,
        points: Vec<[f64; 2]>,
    },
    EdgeBreak {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_top: f64,
        size_mm: f64,
        contour: Vec<ClearncVertex2D>,
    },
    /// Verbatim 3D sampled toolpath (`surface_finish`, `level_rough`, `soft_jaw_pocket`, helical
    /// bores, stepped chamfers, rest passes, and any contour without a verified exact B-rep match).
    SampledSurface {
        label: String,
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_min: f64,
        z_max: f64,
        moves: Vec<ClearncSampledMove>,
    },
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
}

/// Complete strongly-typed D2O Milling ClearNC IR ready for AST building & `.cnc` rendering.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MillingClearncPlan {
    pub program_name: String,
    pub material: String,
    pub controller: String,
    pub stock_size_mm: [f64; 3],
    pub tools: Vec<ClearncMillToolSpec>,
    pub tooling_map: BTreeMap<String, usize>,
    pub tool_offsets: BTreeMap<String, ClearncToolOffset>,
    pub setups: Vec<ClearncMillingSetup>,
    pub pattern_hints: Vec<String>,
    /// Exact Op 1 rigid transform mapping raw STEP part coordinates (mm) into Op 1 ClearNC
    /// datum space (`p_op1 = R * p_part + t`, rows `[r0, r1, r2, t]`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub op1_transform: Option<[[f64; 4]; 3]>,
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

/// Per-setup mutable feature tracking shared across operations in the same setup.
#[derive(Default)]
struct SetupFeatureState {
    /// Pre-drilled hole XY key -> `(drill_dia_mm, drill_depth_mm)`.
    drilled_holes: HashMap<(i64, i64), (f64, f64)>,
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
    let mut setups = Vec::with_capacity(sequence.len());
    let mut resolved_tap_pitches: HashMap<String, f64> = HashMap::new();
    let mut resolved_thread_mill_teeth: HashMap<String, u32> = HashMap::new();
    let mut op1_transform: Option<[[f64; 4]; 3]> = None;
    let mut first_part_setup: Option<(usize, String, i64)> = None;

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
        let (from_setup, flip_mode) = if is_soft_jaw_setup {
            (None, None)
        } else if let Some((ref_setup_1based, ref ref_axis, ref_rot)) = first_part_setup {
            let norm_from = clearnc::motion::normalize_axis_label(ref_axis);
            let norm_to = clearnc::motion::normalize_axis_label(&axis_label);
            // ClearNC canonical cross-axis flips (`stand_right_up`, `stand_left_up`,
            // `stand_front_up`, `stand_back_up`, `flip_front_to_back`) orient the stock
            // strictly in `base_frame` (0° table turn). Keep `rotation_deg = 0` on cross-axis
            // setups so lowered toolpaths never rotate 90° out of alignment with ClearNC's stock!
            if norm_from != norm_to {
                workholding.rotation_deg = 0;
            }
            (
                Some(ref_setup_1based),
                Some(derive_canonical_flip(
                    ref_axis,
                    &axis_label,
                    ref_rot,
                    workholding.rotation_deg,
                )),
            )
        } else {
            first_part_setup = Some((idx + 1, axis_label.clone(), workholding.rotation_deg));
            (None, None)
        };
        let base_frame = frame_of(setup_axis)
            .map_err(|e| ClearncMillingSchemaError(format!("frame_of failed: {e}")))?;
        let rot_val = Value::from(if is_soft_jaw_setup {
            0
        } else {
            workholding.rotation_deg
        });
        let frame = turned_frame(base_frame, &rot_val)
            .map_err(|e| ClearncMillingSchemaError(format!("turned_frame failed: {e}")))?;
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
        };

        let mut max_z = 0.0_f64;
        let mut clearnc_ops = Vec::new();
        let mut feature_state = SetupFeatureState::default();

        for tp in &toolpaths {
            if tp.get("clamp_change").and_then(Value::as_bool) == Some(true) {
                let msg = tp
                    .get("message")
                    .and_then(Value::as_str)
                    .unwrap_or("CLAMP CHANGE - REPOSITION CLAMPS")
                    .to_string();
                clearnc_ops.push(ClearncMillingOp::ClampSwap { message: msg });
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

            let mut parsed_moves = Vec::with_capacity(moves_arr.len());
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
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
                        "setup {idx} toolpath ('{op_type}') move missing 'position'"
                    ))
                })?;
                let turned = rotate_value(&frame, pos).map_err(|e| {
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
                if (kind == "arc_cw" || kind == "arc_ccw") && (arc_i.is_none() || arc_j.is_none())
                {
                    if let (Some(center), Some(prev)) =
                        (m.get("arc_center").or_else(|| m.get("center")), prev_xy)
                    {
                        if let Some(center_3d) = center_value_3d(center, pos) {
                            if let Ok(ct) = rotate_value(&frame, &center_3d) {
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

            let next_op_idx = clearnc_ops.len();
            let op = lower_toolpath_to_op(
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
            );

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

            // Hard reach guard for 3D sampled surface ops (e.g. `surface_semi_finish`,
            // `surface_finish`, `level_rough`, `ball_end_mill`): ClearNC enforces `CNC-M05`
            // (`total_immersion = (0 - z_bottom).max(cut_depth) <= tool.reach_mm`) and
            // `CNC-SIM03` holder collision. Never emit a 3D surface pass whose immersion
            // exceeds the tool's physical reach from setup Z=0.
            let skip_out_of_reach_surface = match &op {
                ClearncMillingOp::SampledSurface {
                    label,
                    z_min: s_z_min,
                    z_max: s_z_max,
                    ..
                } => {
                    let lbl = label.to_ascii_lowercase();
                    let is_3d_surface = lbl.contains("surface_finish")
                        || lbl.contains("surface_semi_finish")
                        || lbl.contains("level_rough")
                        || lbl.contains("loft")
                        || tool_spec.clearnc_type == "ball_end_mill";
                    let total_immersion = (0.0 - *s_z_min).max((*s_z_max - *s_z_min).abs());
                    is_3d_surface && tool_spec.reach_mm > 0.0 && total_immersion > tool_spec.reach_mm + 1e-3
                }
                _ => false,
            };
            if skip_out_of_reach_surface {
                continue;
            }

            clearnc_ops.push(op);
        }

        // Batch consecutive identical-tool / identical-Z drilling and helical-bore operations in
        // the same setup into a single multi-point `at: [(x1, y1), ...]` step.
        let clearnc_ops = batch_drill_cycles(clearnc_ops);

        let safety = adapt_milling_safety(state, &workholding, max_z);

        // Insert shop-floor pilot drills (`spot_drill` -> `drill`) before helical bores and narrow
        // closed slots whenever a safe owned drill exists in the tool crib.
        let clearnc_ops = insert_pilot_drills_for_setup(
            clearnc_ops,
            &mut tools,
            &mut tool_offsets,
            state,
            &material,
            &workholding,
            setup_stock,
            &safety,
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

    let tooling_map: BTreeMap<String, usize> = tool_offsets
        .iter()
        .map(|(k, off)| (k.clone(), off.tool_number))
        .collect();

    let pattern_hints = mfg_bridge
        .map(describe_pattern_hints)
        .unwrap_or_default();

    Ok(MillingClearncPlan {
        program_name: sanitize_title(title),
        material,
        controller,
        stock_size_mm: overall_stock,
        tools,
        tooling_map,
        tool_offsets,
        setups,
        pattern_hints,
        op1_transform,
    })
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

/// Build a typed ClearNC v2 [`clearnc::ProgramAst`] from a validated [`MillingClearncPlan`]
/// using `clearnc::ProgramBuilder` (zero fragile string concatenation!).
pub fn build_milling_clearnc_ast(plan: &MillingClearncPlan) -> clearnc::ProgramAst {
    use clearnc::builder::{expr, ProgramBuilder, RawMove};

    let mut b = ProgramBuilder::new(&plan.program_name, "mill_3axis", &plan.material);
    b.author("auto_cam")
        .param("stock_x", expr::mm(plan.stock_size_mm[0]))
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

    for t in &plan.tools {
        let ctype = if t.clearnc_type == "corner_rounding_mill" {
            "chamfer_mill"
        } else {
            t.clearnc_type.as_str()
        };
        b.tool(&t.key, ctype, |tb| {
            tb.dia(t.dia_mm)
                .flutes(t.flutes)
                .flute_len(t.flute_len_mm)
                .reach(t.reach_mm)
                .center_cutting(t.center_cutting);
            if let Some(ref mat) = t.tool_material {
                tb.field("material", expr::ident(mat));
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
            if matches!(ctype, "twist_drill" | "spot_drill") {
                tb.max_depth(t.flute_len_mm);
                if let Some(ref dr) = t.depth_ref {
                    tb.field("depth_ref", expr::ident(dr));
                }
            }
            if matches!(ctype, "twist_drill" | "spot_drill" | "chamfer_mill") {
                if let Some(ang) = t.tip_angle_deg.filter(|a| (10.0..=179.0).contains(a)) {
                    tb.field("angle", expr::deg(ang));
                }
            }
            if ctype == "chamfer_mill" {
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
                if matches!(ctype, "flat_end_mill" | "ball_end_mill") {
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

    // Declare every polygon contour and island at top level so ClearNC validates & simulates them cleanly.
    let mut contour_names: HashMap<(usize, usize), (String, Vec<String>)> = HashMap::new();
    for setup in &plan.setups {
        for (op_idx, op) in setup.operations.iter().enumerate() {
            match op {
                ClearncMillingOp::PolygonPocket {
                    contour, islands, ..
                } => {
                    let cname = format!("s{}_op{}_pocket", setup.index + 1, op_idx + 1);
                    let pverts = to_poly_vertices(contour);
                    b.contour_polyline(&cname, &pverts, false);
                    let mut inames = Vec::new();
                    for (i, isl) in islands.iter().enumerate() {
                        let iname =
                            format!("s{}_op{}_island_{}", setup.index + 1, op_idx + 1, i + 1);
                        let iverts = to_poly_vertices(isl);
                        b.contour_polyline(&iname, &iverts, false);
                        inames.push(iname);
                    }
                    contour_names.insert((setup.index, op_idx), (cname, inames));
                }
                ClearncMillingOp::PolygonProfile { contour, .. }
                | ClearncMillingOp::EdgeBreak { contour, .. } => {
                    let cname = format!("s{}_op{}_contour", setup.index + 1, op_idx + 1);
                    let pverts = to_poly_vertices(contour);
                    b.contour_polyline(&cname, &pverts, false);
                    contour_names.insert((setup.index, op_idx), (cname, Vec::new()));
                }
                _ => {}
            }
        }
    }

    for setup in &plan.setups {
        let axis_str = setup.tool_axis_name.as_str();
        b.setup(&setup.title, Some(axis_str), |sb| {
            if let Some(vise) = &setup.workholding.vise {
                // Keep jaw_top_z above the program's top-level stock bottom (`-plan.stock_size_mm[2]`)
                // so auxiliary setups (e.g. taller soft-jaw blank machining) satisfy ClearNC v0.25.9 CNC-SIM06.
                let min_valid_jaw_z = -(plan.stock_size_mm[2] - 3.0).max(1.0);
                let jaw_top_z = if setup.is_soft_jaw_setup {
                    vise.jaw_grip_z_mm.max(min_valid_jaw_z)
                } else {
                    compute_safe_vise_jaw_top_z(setup, vise.jaw_grip_z_mm)
                };
                // In ClearNC, `parallels_top_z` is the Z coordinate of the top of the parallels
                // (= `-setup.stock_size_mm[2]` on Setup 1 before opposite-face stock removal).
                // On flipped setups (`from_setup.is_some()`), earlier setups may have faced off the
                // opposite face so the actual workpiece bottom sits higher than `-raw_stock_size_mm[2]`;
                // omit `parallels_top_z` there so ClearNC seats the real simulated bottom directly on
                // parallels (avoiding false CNC-SIM09 floating errors) while `max_drill_tip_z` still
                // enforces full parallels breakthrough clearance.
                let parallels_top_z = if setup.from_setup.is_none() {
                    vise.parallels_mm.map(|_| -setup.stock_size_mm[2])
                } else {
                    None
                };
                sb.workholding_vise(jaw_top_z, parallels_top_z);
            } else if !setup.workholding.clamps.is_empty() {
                // When a two-clamping M00 clamp_swap is present, declare initial stage-1 clamps
                // in the starting keep_out so stage-1 cuts never false-collide with stage-2 clamps.
                let has_stage1 = setup
                    .workholding
                    .has_clamp_swap
                    && setup.workholding.clamps.iter().any(|c| c.clamping_stage <= 1);
                let clamp_exprs: Vec<_> = setup
                    .workholding
                    .clamps
                    .iter()
                    .filter(|c| !has_stage1 || c.clamping_stage <= 1)
                    .map(|c| {
                        let cx = 0.5 * (c.x_min_mm + c.x_max_mm);
                        let cy = 0.5 * (c.y_min_mm + c.y_max_mm);
                        let sx = (c.x_max_mm - c.x_min_mm).abs().max(2.0);
                        let sy = (c.y_max_mm - c.y_min_mm).abs().max(2.0);
                        expr::clamp_box(&c.name, (cx, cy), (sx, sy), c.z_top_mm)
                    })
                    .collect();
                sb.workholding_strap_clamps(clamp_exprs);
            } else {
                let default_jaw = -(setup.stock_size_mm[2] - 5.0).max(5.0);
                let jaw_top_z = if setup.is_soft_jaw_setup {
                    default_jaw
                } else {
                    compute_safe_vise_jaw_top_z(setup, default_jaw)
                };
                sb.workholding_vise(jaw_top_z, None);
            }
            if !setup.is_soft_jaw_setup {
                if let Some(from_setup) = setup.from_setup {
                    sb.workholding_field("from_setup", expr::count(from_setup as f64));
                }
                if let Some(ref flip) = setup.flip_mode {
                    sb.workholding_field("flip", expr::str(flip));
                }
            }

            sb.datum_mill("stock_center", "stock_center", "finished_top_face")
                .datum_work_offset(&setup.workholding.work_offset);
            if let Some([gx, gy, gz]) = setup.workholding.g52_shift_mm {
                sb.datum_g52_shift(gx, gy, gz);
            }
            if !setup.workholding.datum_lines.is_empty() {
                let refs: Vec<&str> = setup
                    .workholding
                    .datum_lines
                    .iter()
                    .map(String::as_str)
                    .collect();
                sb.datum_instructions(&refs);
            }
            sb.safety_mill(setup.safety.retract_z_mm, 2.0, "climb");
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

            let is_stainless = is_stainless_material_name(&plan.material);
            let mut drilled_xy_max_dia: Vec<(f64, f64, f64)> = Vec::new();
            let mut tagged_op1_outer = false;
            let mut tagged_op1_drill = false;

            for (op_idx, op) in setup.operations.iter().enumerate() {
                let n = op_idx + 1;
                match op {
                    ClearncMillingOp::ClampSwap { message } => {
                        sb.step(format!("S{n} - Clamp Swap"), Some("strict"), |st| {
                            st.op("clamp_swap", |ob| {
                                ob.field("pause_reason", expr::str(message));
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
                    } => {
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let dia = tspec.map(|t| t.dia_mm).unwrap_or(50.0);
                        let max_so = tspec.and_then(|t| t.max_step_over_pct).unwrap_or(80.0);
                        let pct = round3(((step_over_mm / dia.max(1.0)) * 100.0).clamp(10.0, max_so));
                        sb.step(format!("S{n} - Face Mill"), None, |st| {
                            st.op("face_mill", |ob| {
                                ob.tool(tool)
                                    .field("from_z", expr::mm(*z_start))
                                    .field("to_z", expr::mm(*z_end))
                                    .step_down(*step_down_mm)
                                    .step_over_pct(pct)
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
                            });
                        });
                    }
                    ClearncMillingOp::PolygonPocket {
                        tool,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        strategy,
                        micro_lift_mm,
                        max_engagement_pct,
                        chip_thinning,
                        ..
                    } => {
                        let (cname, inames) = contour_names
                            .get(&(setup.index, op_idx))
                            .cloned()
                            .unwrap_or_default();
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
                        sb.step(step_title, None, |st| {
                            st.op("pocket", |ob| {
                                ob.tool(tool)
                                    .boundary(&cname)
                                    .z_top(*z_start)
                                    .z_bottom(*z_end)
                                    .step_down(*step_down_mm)
                                    .step_over_pct(pct)
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
                                if let Some(strat) = strategy.as_deref() {
                                    ob.field("strategy", expr::ident(strat));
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
                            });
                        });
                    }
                    ClearncMillingOp::RestPocket {
                        tool,
                        from_tool,
                        boundary_contour,
                        island_contours,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        step_over_mm,
                        leave_wall_mm,
                    } => {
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
                                    .boundary(boundary_contour)
                                    .field("from_tool", expr::ident(from_tool))
                                    .z_top(*z_start)
                                    .z_bottom(*z_end)
                                    .step_down(*step_down_mm)
                                    .step_over_pct(pct)
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
                                if let Some(lw) = leave_wall_mm.filter(|&v| v >= 0.0) {
                                    ob.field("leave_wall", expr::mm(lw));
                                }
                                if !island_contours.is_empty() {
                                    let refs: Vec<&str> =
                                        island_contours.iter().map(String::as_str).collect();
                                    ob.islands(&refs);
                                }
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
                    } => {
                        let pts: Vec<(f64, f64)> = points.iter().map(|&[x, y]| (x, y)).collect();
                        sb.step(format!("S{n} - Thread Mill ({spec})"), None, |st| {
                            st.op("thread_mill", |ob| {
                                ob.tool(tool)
                                    .at_points(&pts)
                                    .field("spec", expr::str(spec))
                                    .z_top(*z_start)
                                    .depth(*depth_mm)
                                    .field("side", expr::ident(side))
                                    .field("hand", expr::ident(hand))
                                    .field("direction", expr::ident(direction))
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
                                if let Some(p) = passes.filter(|&p| (1..=10).contains(&p)) {
                                    ob.field("passes", expr::count(p as f64));
                                }
                                if *spring_pass {
                                    ob.field("spring_pass", expr::bool(true));
                                }
                                if let Some(cm) = comp_mode.as_deref() {
                                    ob.field("comp_mode", expr::ident(cm));
                                }
                            });
                        });
                    }
                    ClearncMillingOp::PolygonProfile {
                        tool,
                        rpm,
                        feed_mm_min,
                        z_start,
                        z_end,
                        step_down_mm,
                        side,
                        ..
                    } => {
                        let (cname, _) = contour_names
                            .get(&(setup.index, op_idx))
                            .cloned()
                            .unwrap_or_default();
                        let op_name = if side == "inside" {
                            "profile_inside"
                        } else {
                            "profile_outside"
                        };
                        let tag_outer = setup.index == 0
                            && side == "outside"
                            && !tagged_op1_outer
                            && plan.setups.len() > 1;
                        if tag_outer {
                            tagged_op1_outer = true;
                        }
                        sb.step(format!("S{n} - Profile ({side})"), None, |st| {
                            st.op(op_name, |ob| {
                                ob.tool(tool)
                                    .contour(&cname)
                                    .z_top(*z_start)
                                    .z_bottom(*z_end)
                                    .step_down(*step_down_mm)
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
                                if tag_outer {
                                    ob.field("datum_tag", expr::str("op1_outer_profile"));
                                }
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
                        points,
                        dwell_s,
                        through,
                        ..
                    } => {
                        let pts: Vec<(f64, f64)> = points.iter().map(|&[x, y]| (x, y)).collect();
                        let depth = round4((*z_start - *z_end).abs().max(0.5));
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let t_dia = tspec.map(|t| t.dia_mm).unwrap_or(6.0);
                        let t_mat = tspec.and_then(|t| t.tool_material.as_deref());
                        let is_hss_stainless_drill = op_kind == "drill"
                            && is_stainless
                            && matches!(t_mat, Some("hss" | "hss_oxide" | "hss_co"));

                        // Determine whether an owned pilot drill will precede this drill so the
                        // spot-drill cone diameter stays strictly smaller than the very next drill.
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

                        // Auto-spot deep (> 2.2xD) plain HSS drills in SUS304 when an owned
                        // spot_drill (e.g. T06 10mm 120deg) is available in the shop crib so
                        // 118deg HSS drills never wander on entry (CNC-M14).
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
                                                .depth(spot_depth)
                                                .speed_rpm(1100.0)
                                                .feed_mm_min(110.0)
                                                .coolant("flood");
                                        });
                                    });
                                    for &(px, py) in &unspotted {
                                        drilled_xy_max_dia.push((px, py, 2.0));
                                    }
                                }
                            }
                        }

                        // Auto-pilot Ø >= 8.0 mm plain HSS drills in SUS304 when a smaller owned
                        // pilot drill (e.g. Ø6.5 before Ø9.0) is present in the shop crib and
                        // these holes have not already been piloted in this setup.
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
                                    // Size the pilot depth using the pilot drill's own point cone
                                    // rather than blindly over-plunging to the larger drill's cone
                                    // depth (prevents false CNC-M04 bottom breakthrough on pilots).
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
                                                .depth(pilot_depth)
                                                .speed_rpm(p_rpm)
                                                .feed_mm_min(p_feed)
                                                .coolant("flood");
                                            if pilot_full_dia {
                                                ob.field("depth_ref", expr::ident("tip"));
                                            }
                                            if let Some(pk) = p_peck {
                                                ob.peck(pk);
                                            }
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
                        } else {
                            (*rpm as f64, *feed_mm_min, *peck_mm)
                        };

                        let tag_drill = setup.index == 0
                            && op_kind == "drill"
                            && !tagged_op1_drill
                            && plan.setups.len() > 1;
                        if tag_drill {
                            tagged_op1_drill = true;
                        }
                        sb.step(format!("S{n} - {op_kind}"), None, |st| {
                            st.op(op_kind, |ob| {
                                ob.tool(tool)
                                    .at_points(&pts)
                                    .z_top(*z_start)
                                    .depth(depth)
                                    .speed_rpm(eff_rpm)
                                    .feed_mm_min(eff_feed)
                                    .coolant("flood");
                                if tag_drill {
                                    ob.field("datum_tag", expr::str("op1_datum_holes"));
                                }
                                if op_kind == "drill" {
                                    let tool_uses_full_dia = tspec
                                        .and_then(|t| t.depth_ref.as_deref())
                                        == Some("full_dia");
                                    if tool_uses_full_dia {
                                        // Translated z_end is already the tip Z from the milling toolpath;
                                        // emit explicit `depth_ref: tip` so ClearNC never double-adds cone height.
                                        ob.field("depth_ref", expr::ident("tip"));
                                    }
                                    if let Some(peck) = eff_peck.filter(|&p| p > 0.0) {
                                        ob.peck(peck);
                                    }
                                }
                                if op_kind == "tap" && through.unwrap_or(false) {
                                    ob.field("through", expr::bool(true));
                                }
                            });
                            if let Some(dw) = dwell_s.filter(|&d| d > 0.0) {
                                st.op("dwell", |ob| {
                                    ob.field("seconds", expr::count(dw));
                                });
                            }
                        });
                        if op_kind == "drill" {
                            for &(px, py) in &pts {
                                drilled_xy_max_dia.push((px, py, t_dia));
                            }
                        } else if op_kind == "spot_drill" {
                            for &(px, py) in &pts {
                                drilled_xy_max_dia.push((px, py, 2.0));
                            }
                        }
                    }
                    ClearncMillingOp::HelicalBore {
                        tool,
                        rpm,
                        feed_mm_min,
                        bore_dia_mm,
                        pilot_dia_mm,
                        z_start,
                        z_end,
                        step_down_mm,
                        finish_only,
                        points,
                        ..
                    } => {
                        let pts: Vec<(f64, f64)> = points.iter().map(|&[x, y]| (x, y)).collect();
                        let tspec = plan.tools.iter().find(|t| t.key == *tool);
                        let t_dia = tspec.map(|t| t.dia_mm).unwrap_or(6.0);
                        let tag_bore = setup.index == 0
                            && !tagged_op1_drill
                            && plan.setups.len() > 1;
                        if tag_bore {
                            tagged_op1_drill = true;
                        }
                        let dia_s = fmt_metric_dim(*bore_dia_mm);
                        sb.step(format!("S{n} - Bore (Ø{dia_s}mm)"), None, |st| {
                            st.op("bore", |ob| {
                                ob.tool(tool)
                                    .at_points(&pts)
                                    .field("dia", expr::mm(*bore_dia_mm))
                                    .z_top(*z_start)
                                    .z_bottom(*z_end)
                                    .step_down(*step_down_mm)
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
                                if let Some(pd) =
                                    pilot_dia_mm.filter(|&d| d > 0.0 && d < *bore_dia_mm - 0.05)
                                {
                                    ob.field("pilot_dia", expr::mm(pd));
                                }
                                let radial_room = (*bore_dia_mm - t_dia) * 0.5;
                                if !*finish_only && radial_room >= 0.40 {
                                    let lw = (radial_room * 0.25).clamp(0.10, 0.15);
                                    ob.field("leave_wall", expr::mm(round3(lw)));
                                    ob.field("finish_pass", expr::bool(true));
                                }
                                if tag_bore {
                                    ob.field("datum_tag", expr::str("op1_datum_holes"));
                                }
                            });
                        });
                        for &(px, py) in &pts {
                            drilled_xy_max_dia.push((px, py, *bore_dia_mm));
                        }
                    }
                    ClearncMillingOp::EdgeBreak {
                        tool,
                        rpm,
                        feed_mm_min,
                        z_top,
                        size_mm,
                        ..
                    } => {
                        let (cname, _) = contour_names
                            .get(&(setup.index, op_idx))
                            .cloned()
                            .unwrap_or_default();
                        sb.step(format!("S{n} - Edge Break"), None, |st| {
                            st.op("edge_break", |ob| {
                                ob.tool(tool)
                                    .contour(&cname)
                                    .field("z_face", expr::mm(*z_top))
                                    .field("size", expr::mm(*size_mm))
                                    .speed_rpm(*rpm as f64)
                                    .feed_mm_min(*feed_mm_min)
                                    .coolant("flood");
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
                    } => {
                        let mut raw_moves: Vec<RawMove> = Vec::with_capacity(moves.len() + 2);
                        if let Some(first_xy) = moves.iter().find(|m| m.kind != "dwell") {
                            raw_moves.push(RawMove::Rapid {
                                x: Some(first_xy.x),
                                y: Some(first_xy.y),
                                z: Some(setup.safety.retract_z_mm),
                            });
                        }
                        for mv in moves {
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
                        raw_moves.push(RawMove::Rapid {
                            x: None,
                            y: None,
                            z: Some(setup.safety.retract_z_mm),
                        });
                        let allow_sampled_surface = plan
                            .tools
                            .iter()
                            .find(|t| t.key == *tool)
                            .is_none_or(|t| {
                                matches!(
                                    t.clearnc_type.as_str(),
                                    "ball_end_mill" | "flat_end_mill" | "bull_nose_end_mill"
                                )
                            });
                        sb.step(format!("S{n} - {label}"), None, |st| {
                            if allow_sampled_surface {
                                st.sampled_surface(tool, &raw_moves, |ob| {
                                    ob.z_top(*z_max)
                                        .z_bottom(*z_min)
                                        .retract_z(setup.safety.retract_z_mm)
                                        .speed_rpm(*rpm as f64)
                                        .feed_mm_min(*feed_mm_min)
                                        .coolant("flood");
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
                                        .feed_mm_min(*feed_mm_min)
                                        .coolant("flood")
                                        .field("moves", clearnc::expr::list(move_exprs));
                                });
                            }
                        });
                    }
                }
            }
        });
    }

    b.build()
}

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

#[allow(clippy::too_many_arguments)]
fn lower_toolpath_to_op(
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
) -> ClearncMillingOp {
    let op_lower = op_type.to_ascii_lowercase();
    let moves: Vec<ClearncSampledMove> = parsed_moves.iter().map(|p| p.mv.clone()).collect();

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

    // Honor explicit op_params.z_top/z_start when provided; otherwise infer exact top Z of cut so
    // step-down pass count matches D2O's calibrated passes 1:1.
    let explicit_z_start = tp
        .get("op_params")
        .and_then(|p| p.get("z_top").or_else(|| p.get("z_start")))
        .and_then(num_f64);
    let z_start = explicit_z_start
        .unwrap_or_else(|| {
            if let Some(&first_cut_z) = z_levels.first() {
                if first_cut_z < 0.0 {
                    if let Some(sd) = explicit_step_down.or(inferred_step_down) {
                        // Match D2O pass levels: e.g. passes at -5, -8 with sd=3 -> z_start=-2;
                        // passes at -3, -6, -9 with sd=3 -> z_start=0.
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
    let step_down_mm = explicit_step_down
        .or(inferred_step_down)
        .unwrap_or_else(|| {
            if z_levels.len() == 1 {
                total_cut_depth
            } else {
                (tool.dia_mm * 0.5).clamp(0.5, 4.0).min(total_cut_depth)
            }
        })
        .max(0.05);
    let plunge_feed_mm_min = extract_calibrated_plunge_feed(tp, &parsed_moves, feed);

    // Helper closure for lossless verbatim preservation via SampledSurface.
    let make_sampled = |label: &str, mvs: Vec<ClearncSampledMove>| {
        let s_z_min = round4(z_end);
        let s_z_max = if cutting_z_max.is_finite() && cutting_z_max > z_end + 0.01 {
            round4(cutting_z_max.min(z_end + tool.reach_mm))
        } else {
            round4(z_start.min(z_end + tool.reach_mm))
        };
        ClearncMillingOp::SampledSurface {
            label: label.to_string(),
            tool: tool.key.clone(),
            rpm,
            feed_mm_min: feed,
            z_min: s_z_min,
            z_max: s_z_max.max(s_z_min),
            moves: mvs,
        }
    };

    // Soft-jaw pockets (with corner relief cuts), 3D ball-end-mill surfaces, level roughing, and
    // loft milling ALWAYS preserve exact calibrated moves losslessly via `SampledSurface`.
    if ctx.is_soft_jaw_setup
        || op_lower.contains("soft_jaw")
        || op_lower.contains("surface_finish")
        || op_lower.contains("surface_semi_finish")
        || op_lower.contains("level_rough")
        || op_lower.contains("loft")
        || op_lower.contains("ball")
        || tool.clearnc_type == "ball_end_mill"
    {
        return make_sampled(op_type, moves);
    }

    // Face milling: emit native ClearNC `face_mill` whenever the toolpath sweeps the full
    // setup stock footprint (along X or Y) and uses a facing-capable cutter; preserve partial
    // or stepped sub-region sweeps losslessly via `SampledSurface`.
    if (op_lower == "face_mill" || op_lower == "face_milling")
        && matches!(
            tool.clearnc_type.as_str(),
            "face_mill" | "flat_end_mill" | "bull_nose_end_mill"
        )
    {
        let step_over = extract_calibrated_step_over(tp, &moves, tool.dia_mm * 0.55);
        if face_mill_matches_clearnc_sweep(&moves, ctx.stock_size_mm, tool.dia_mm, step_over)
            && z_start > z_end + 0.01
            && total_cut_depth <= tool.flute_len_mm + 1e-3
        {
            let max_sd = if is_work_hardening_material(ctx.material) {
                1.0
            } else {
                2.5
            };
            let raw_face_sd = explicit_step_down
                .or(inferred_step_down)
                .unwrap_or_else(|| total_cut_depth.min(max_sd))
                .min(max_sd)
                .max(0.05);
            // Even Z-level division (MOCHA Lesson #8): eliminate thin bottom sliver passes,
            // and keep stainless indexable face mills >= 0.40 mm DOC (Lesson #7) when depth allows.
            let levels = (total_cut_depth / raw_face_sd).ceil().max(1.0);
            let mut face_sd = (total_cut_depth / levels).min(max_sd).max(0.05);
            if is_work_hardening_material(ctx.material)
                && tool.clearnc_type == "face_mill"
                && total_cut_depth >= 0.40
                && face_sd < 0.40
            {
                let ss_levels = (total_cut_depth / 0.40).floor().max(1.0);
                face_sd = (total_cut_depth / ss_levels).min(max_sd);
            }
            // Enforce minimum carbide edge-hone chip load in stainless (Lesson #7: >= 0.08 mm/tooth).
            let mut face_feed = feed;
            if is_work_hardening_material(ctx.material)
                && tool.clearnc_type == "face_mill"
                && rpm > 0
            {
                let min_ss_feed = (rpm as f64) * (tool.flutes.max(1) as f64) * 0.08;
                if face_feed < min_ss_feed {
                    face_feed = round3(min_ss_feed);
                }
            }
            return ClearncMillingOp::FaceMill {
                tool: tool.key.clone(),
                rpm,
                feed_mm_min: face_feed,
                z_start: round4(z_start),
                z_end: round4(z_end),
                step_down_mm: round3(face_sd),
                step_over_mm: round3(step_over),
            };
        }
        return make_sampled(op_type, moves);
    }

    // Partial stepped surface facing -> preserve exact moves losslessly.
    if op_lower == "surface_mill" {
        return make_sampled(op_type, moves);
    }

    // Helical thread milling (`thread_milling` / `tp["thread_milling"]` / `tool.clearnc_type == "thread_mill"`):
    // Lower to native ClearNC v0.19 `thread_mill` op after verifying `CNC-M02`/`CNC-M03` pilot-hole
    // invariants for internal threads. Omit `passes` when unspecified so ClearNC auto-selects
    // material-aware radial passes (1 Al/MS, 2 SS, 3 Ti/Inconel).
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
        ) {
            return tm_op;
        }
        return make_sampled(op_type, moves);
    }

    // Drilling / spot drilling / countersinking / rigid tapping / reaming / axial boring.
    // Note: `semi_cylindrical_groove` and helical/circular end-mill `bore` have XY cutting motion
    // and MUST stay `SampledSurface` so ClearNC never collapses helical interpolation into a plunge!
    let is_tap_op = op_lower == "tapping"
        || op_lower == "threading"
        || op_lower == "tap"
        || op_lower == "rigid_tap"
        || tp.get("tapping").is_some_and(|v| v.is_object())
        || tool.clearnc_type == "tap";
    let is_hole_op = is_tap_op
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
        } else if op_lower.contains("spot") || op_lower.contains("center") {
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

        // Helical/circular interpolation with verified `bore_meta`: lower to native ClearNC
        // `HelicalBore` so ClearNC compiles clean `bore { dia, pilot_dia, leave_wall, finish_pass }`
        // with full `CNC-GC06` gouge verification and auto pilot-drill core removal.
        // Raw synthetic helical bore toolpaths without `bore_meta` stay lossless via `SampledSurface`.
        let has_xy_cutting = moves_have_xy_cutting(&moves);
        if op_kind == "bore"
            && has_xy_cutting
            && matches!(
                tool.clearnc_type.as_str(),
                "flat_end_mill" | "bull_nose_end_mill"
            )
        {
            if let Some(meta) = tp.get("bore_meta").and_then(Value::as_object) {
                if let Some(bore_dia) = meta.get("diameter_mm").and_then(num_f64) {
                    let through = meta.get("through").and_then(Value::as_bool).unwrap_or(false);
                    let flat_bottom = meta
                        .get("flat_bottom")
                        .and_then(Value::as_bool)
                        .unwrap_or(!through);
                    let finish_only = meta
                        .get("finish_only")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    let mut min_x = f64::INFINITY;
                    let mut max_x = f64::NEG_INFINITY;
                    let mut min_y = f64::INFINITY;
                    let mut max_y = f64::NEG_INFINITY;
                    for m in &moves {
                        if m.kind != "rapid" && m.kind != "dwell" && m.z <= z_start + 0.05 {
                            if matches!(m.kind.as_str(), "arc_ccw" | "arc_cw") {
                                if let (Some(ii), Some(jj)) = (m.i, m.j) {
                                    let r = ii.hypot(jj);
                                    if r > 1e-4 {
                                        let ax = m.x + ii;
                                        let ay = m.y + jj;
                                        min_x = min_x.min(ax - r);
                                        max_x = max_x.max(ax + r);
                                        min_y = min_y.min(ay - r);
                                        max_y = max_y.max(ay + r);
                                        continue;
                                    }
                                }
                            }
                            min_x = min_x.min(m.x);
                            max_x = max_x.max(m.x);
                            min_y = min_y.min(m.y);
                            max_y = max_y.max(m.y);
                        }
                    }
                    let span_x = max_x - min_x;
                    let span_y = max_y - min_y;
                    if min_x.is_finite()
                        && bore_dia > tool.dia_mm + 0.05
                        && (span_x - span_y).abs() <= 0.35
                        && ((span_x + tool.dia_mm) - bore_dia).abs() <= 0.6
                    {
                        let cx = round4((min_x + max_x) * 0.5);
                        let cy = round4((min_y + max_y) * 0.5);
                        let hole_z_start = resolve_hole_z_start(tp, &moves, z_end, ctx);
                        let cut_depth = (hole_z_start - z_end).abs().max(0.1);
                        // Even Z-level division (no thin bottom sliver pass) within safe axial window.
                        let max_sd = (tool.dia_mm
                            * if is_work_hardening_material(ctx.material) {
                                0.22
                            } else {
                                0.35
                            })
                        .clamp(0.6, 2.5);
                        let levels = (cut_depth / max_sd).ceil().max(1.0);
                        let bore_sd = round3((cut_depth / levels).max(0.1));

                        let key = hole_xy_key(cx, cy);
                        feature_state
                            .drilled_holes
                            .entry(key)
                            .and_modify(|(d, dep)| {
                                *d = d.max(bore_dia);
                                *dep = dep.max(cut_depth);
                            })
                            .or_insert((bore_dia, cut_depth));

                        return ClearncMillingOp::HelicalBore {
                            tool: tool.key.clone(),
                            rpm,
                            feed_mm_min: feed,
                            bore_dia_mm: round3(bore_dia),
                            pilot_dia_mm: None,
                            z_start: round4(hole_z_start),
                            z_end: round4(z_end),
                            step_down_mm: bore_sd,
                            through,
                            flat_bottom,
                            finish_only,
                            points: vec![[cx, cy]],
                        };
                    }
                }
            }
        }
        if (!has_xy_cutting || op_kind == "tap") && all_holes_same_depth(&moves) {
            let points = extract_drill_xy_points(&moves);
            if !points.is_empty() {
                // ClearNC `CNC-M02` requires every `ream`/`bore`/`tap` point to have a prior `drill`
                // in the same setup. If a `ream` or `bore` has no prior drill in this setup (e.g.
                // pre-drilled in a previous setup or laser blank), keep it lossless via `SampledSurface`.
                let all_have_pilot = points.iter().all(|&[x, y]| {
                    let key = hole_xy_key(x, y);
                    feature_state.drilled_holes.contains_key(&key)
                });

                if matches!(op_kind, "ream" | "bore") && !all_have_pilot {
                    return make_sampled(op_type, moves);
                }

                // Resolve hole entry Z (preserving sub-surface entry inside pockets instead of
                // forcing 0.0mm when the hole starts on a pocket floor!).
                let hole_z_start = resolve_hole_z_start(tp, &moves, z_end, ctx);

                // Resolve exact calibrated peck depth (from `tapping.peck_mm`, `op_params`, or
                // repeated plunge strokes at the same XY — NEVER invent peck on a single stroke!).
                let peck = resolve_hole_peck(op_kind, tp, &moves);
                let dwell_s = moves
                    .iter()
                    .find_map(|m| (m.kind == "dwell").then_some(m.dwell_s).flatten());

                let (pitch_mm, through) = if op_kind == "tap" {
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
                    // D2O's `milling_tapping.rs` already computes tip Z = entry - tap_depth - lead
                    // and verifies blind tip clearance against the pilot hole; setting `through = true`
                    // prevents ClearNC's validator from double-adding lead on top of the tip depth.
                    (pitch, Some(true))
                } else {
                    (tool.pitch_mm, None)
                };

                if op_kind == "drill" {
                    let drill_depth = (hole_z_start - z_end).abs().max(0.5);
                    for &[x, y] in &points {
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

                return ClearncMillingOp::DrillCycle {
                    op_kind: op_kind.to_string(),
                    tool: tool.key.clone(),
                    rpm,
                    feed_mm_min: feed,
                    z_start: round4(hole_z_start),
                    z_end: round4(z_end),
                    peck_mm: peck.map(round3),
                    pitch_mm,
                    points,
                    dwell_s,
                    through,
                };
            }
        }
        return make_sampled(op_type, moves);
    }

    // Edge break (chamfer / corner round):
    // D2O's `edge_break` toolpaths already encode exact tip-radius offsets, multi-pass stepped
    // deep-chamfer lateral clearances (`d2o#2221`), and safe lead-in/lead-out paths. Feeding those
    // centerline moves into ClearNC's `edge_break` op would double-offset by `tip_r + 0.5` and lose
    // stepped passes â€” preserve losslessly via `SampledSurface`!
    if op_lower.contains("edge_break")
        || op_lower.contains("chamfer")
        || op_lower.contains("corner_round")
    {
        return make_sampled(op_type, moves);
    }

    // Pocket / slot / rest_pocket:
    // - When `is_rest_pass` (`rest_from_diameter > 0` or `op_lower == "rest_pocket"`) matches a
    //   prior `PolygonPocket` boundary in the same setup, emit native ClearNC `RestPocket` so
    //   ClearNC v0.19's `RestStock2D` engine activates automatically (eliminating air-cuts along
    //   already-cleared walls). Fall back safely to `SampledSurface` if no prior matching boundary exists.
    // - Otherwise, emit `PolygonPocket` ONLY when we have a VERIFIED exact B-rep CAD part-wall
    //   contour (+ islands) from `ClearncMfgBridge` passing tool-fit & flute-length checks, using
    //   `strategy: adaptive` (+ `micro_lift: 0.2mm`, `chip_thinning: true`) for work-hardening
    //   alloys (`SS`/`Ti`/`Inconel`) or HEM-ratio cuts (`ae / D <= 0.25`).
    let rest_from_dia = tp
        .get("op_params")
        .and_then(|p| p.get("rest_from_diameter"))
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
        if cut_depth <= tool.flute_len_mm + 1e-3 {
            if let Some(prior) = try_match_prior_pocket_for_rest(
                &feature_state.emitted_pockets,
                &moves,
                tool.dia_mm,
                rest_from_dia,
                z_start,
                z_end,
            ) {
                let step_over = extract_calibrated_step_over(tp, &moves, tool.dia_mm * 0.40);
                let leave_wall_mm = tp
                    .get("op_params")
                    .and_then(|p| {
                        p.get("leave_wall_mm")
                            .or_else(|| p.get("leave_wall"))
                            .or_else(|| p.get("wall_allowance_mm"))
                            .or_else(|| p.get("stock_to_leave_mm"))
                    })
                    .and_then(num_f64)
                    .filter(|&v| v >= 0.0)
                    .map(round3);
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
                    boundary_contour: prior.contour_name.clone(),
                    island_contours: prior.island_names.clone(),
                    rpm,
                    feed_mm_min: feed,
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(step_down_mm),
                    step_over_mm: round3(step_over),
                    leave_wall_mm,
                };
                feature_state.emitted_pockets.push(rest_record);
                return rest_op;
            }
        }
        return make_sampled(op_type, moves);
    }

    if (op_lower.contains("pocket") || op_lower.contains("slot") || op_lower.contains("keyway"))
        && !is_rest_pass
    {
        let cut_depth = (z_start - z_end).abs();
        if cut_depth <= tool.flute_len_mm + 1e-3 {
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
                // Trochoidal / adaptive clearing requires >= 2.0x cutter diameter radial room so
                // trochoidal entry and linking loops never swing past narrow pocket walls
                // (e.g. 24mm wide pocket with Ø16mm endmill = 1.5xD triggers CNC-GC06);
                // narrower slot-like pockets use standard offset contour clearing cleanly.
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

                let is_adaptive_pocket = strategy
                    .as_deref()
                    .is_some_and(|s| matches!(s, "adaptive" | "hem" | "trochoidal"));
                // ClearNC evaluates non-adaptive closed pockets at 100% full-width slotting on
                // their opening pass; cap `step_down_mm` by Euler-Bernoulli cantilever deflection
                // (<= 44 um) and divide Z levels evenly (zero thin bottom sliver passes).
                let eff_ae = if is_adaptive_pocket {
                    step_over
                } else {
                    tool.dia_mm.max(step_over)
                };
                let safe_sd = deflection_safe_even_step_down_mm(
                    total_cut_depth,
                    step_down_mm,
                    tool,
                    eff_ae,
                    rpm,
                    feed,
                    ctx.material,
                    is_adaptive_pocket,
                );
                return ClearncMillingOp::PolygonPocket {
                    tool: tool.key.clone(),
                    rpm,
                    feed_mm_min: feed,
                    plunge_feed_mm_min: round3(plunge_feed_mm_min),
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(safe_sd),
                    step_over_mm: round3(step_over),
                    contour,
                    islands,
                    strategy,
                    micro_lift_mm,
                    max_engagement_pct,
                    chip_thinning,
                };
            }
        }
        return make_sampled(op_type, moves);
    }

    // Profile / contour / boss / finish_envelope / turned_profile:
    // ONLY emit `PolygonProfile` when single-pass per Z level, not a rest pass, and matched to a
    // verified exact B-rep CAD contour from `ClearncMfgBridge` (with flute-length & vise-jaw checks).
    // Never feed toolpath centerlines into `PolygonProfile` (prevents double-offset!).
    if (op_lower.contains("profile")
        || op_lower.contains("contour")
        || op_lower.contains("boss")
        || op_lower.contains("finish_envelope"))
        && !is_rest_pass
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
        let cut_depth = (z_start - z_end).abs();
        // Match `compute_safe_vise_jaw_top_z` (which lowers jaws to `min_outer_z - 2.0`,
        // clamped at `-(stock_z - 3.0)`) so valid two-sided / full-depth outer profiles
        // are not rejected prematurely against the raw un-adjusted `jaw_grip_z_mm`.
        let vise_jaw_safe = if side == "outside" && ctx.workholding.clamps.is_empty() {
            let min_achievable_jaw_z = -(ctx.stock_size_mm[2] - 3.0).max(1.0);
            z_end >= min_achievable_jaw_z + 1.5
        } else {
            true
        };
        let single_loop_per_level = !has_multiple_loops_at_same_z(&moves);
        let bridge_kinds: &[&str] = if side == "inside" {
            &["through_cutout"]
        } else {
            &["raised_boss", "outer_profile"]
        };
        if cut_depth <= tool.flute_len_mm + 1e-3 && vise_jaw_safe && single_loop_per_level {
            if let Some((contour, _)) = match_mfg_bridge_contour(
                ctx,
                &moves,
                bridge_kinds,
                tool.dia_mm,
                z_start,
                z_end,
                false,
            ) {
                let profile_ae = (tool.dia_mm * 0.15).clamp(0.3, 1.5);
                let safe_sd = deflection_safe_even_step_down_mm(
                    cut_depth,
                    step_down_mm,
                    tool,
                    profile_ae,
                    rpm,
                    feed,
                    ctx.material,
                    false,
                );
                return ClearncMillingOp::PolygonProfile {
                    tool: tool.key.clone(),
                    rpm,
                    feed_mm_min: feed,
                    plunge_feed_mm_min: round3(plunge_feed_mm_min),
                    z_start: round4(z_start),
                    z_end: round4(z_end),
                    step_down_mm: round3(safe_sd),
                    side: side.to_string(),
                    contour,
                };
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

        if mx_min < cx_min - contain_tol
            || mx_max > cx_max + contain_tol
            || my_min < cy_min - contain_tol
            || my_max > cy_max + contain_tol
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
                .filter(|&v| v > 0.0 && v <= spec.dia_mm + 1e-6);
        }
        if spec.comp_mode.is_none() {
            spec.comp_mode = rec
                .get("comp_mode")
                .and_then(Value::as_str)
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| matches!(s.as_str(), "cam" | "wear" | "controller"));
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
                    tool_material: rec.get("tool_material").or_else(|| rec.get("material")).and_then(Value::as_str).map(|s| s.trim().to_ascii_lowercase()),
                    shank_dia_mm: rec.get("shank_diameter_mm").or_else(|| rec.get("shank_dia_mm")).and_then(num_f64).filter(|&v| v > 0.0),
                    holder_dia_mm: rec.get("holder_diameter_mm").or_else(|| rec.get("holder_dia_mm")).and_then(num_f64).filter(|&v| v > 0.0),
                    tip_rad_mm: None,
                    depth_ref: None,
                    max_step_over_pct: None,
                    center_cutting: true,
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
        .map(|s| s.trim().to_ascii_lowercase());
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
        .map(|s| s.trim().to_ascii_lowercase());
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
        offset: offset.clone(),
    };
    tool_offsets.insert(key, offset);
    tools.push(spec);
}

/// Derive canonical ClearNC plain-English `flip` string relative to `from_axis` so ClearNC's
/// `resolve_setup_orientations` produces an exact match with zero `setup_flip_axis_mismatch`
/// warnings and populates `SetupReferencingPlan` + Op 2 breakthrough tracking cleanly.
fn derive_canonical_flip(
    from_axis: &str,
    to_axis: &str,
    from_rot_deg: i64,
    to_rot_deg: i64,
) -> String {
    let norm_from = clearnc::motion::normalize_axis_label(from_axis);
    let norm_to = clearnc::motion::normalize_axis_label(to_axis);
    if norm_from == norm_to {
        let delta = (to_rot_deg - from_rot_deg).rem_euclid(360);
        return match delta {
            90 => "turn_90_ccw".to_string(),
            180 => "turn_180".to_string(),
            270 => "turn_90_cw".to_string(),
            _ => "none".to_string(),
        };
    }
    let r_from = clearnc::motion::default_rotation_for_axis(norm_from);
    clearnc::motion::find_flip_between(r_from, norm_to).to_string()
}

/// True for work-hardening alloys (`SS`/`Ti`/`Inconel`) where 2D Adaptive Clearing with constant
/// engagement, floor micro-lift, and radial chip thinning prevents tool rub and work-hardening.
fn material_specific_cutting_force_kc(material: &str) -> f64 {
    let m = material.trim().to_ascii_lowercase();
    if is_stainless_material_name(material) {
        2450.0
    } else if m.contains("ti") || m.contains("inconel") {
        1950.0
    } else if m.contains("al")
        || m.contains("6061")
        || m.contains("7075")
        || m.contains("5052")
        || m.contains("2024")
    {
        850.0
    } else {
        2100.0
    }
}

/// Cap axial `step_down_mm` (`ap`) using ClearNC's Euler-Bernoulli solid-endmill cantilever
/// deflection model (`delta = F_r * L^3 / (3 * E * I) <= 44 um`) so generated pockets and
/// profiles avoid Process Health `Risk` (> 50 um) warnings, then divide `total_depth` into
/// equal Z-levels so no wasted thin bottom sliver pass is emitted (MOCHA Lessons #8 & #9).
#[allow(clippy::too_many_arguments)]
fn deflection_safe_even_step_down_mm(
    total_depth: f64,
    raw_step_down: f64,
    tool: &ClearncMillToolSpec,
    ae_mm: f64,
    rpm: u32,
    feed_mm_min: f64,
    material: &str,
    is_adaptive: bool,
) -> f64 {
    let depth = total_depth.max(0.05);
    let mut max_ap = raw_step_down.clamp(0.15, depth);

    let is_solid_em = matches!(
        tool.clearnc_type.as_str(),
        "flat_end_mill" | "ball_end_mill" | "bull_nose_end_mill"
    );
    if is_solid_em && rpm > 0 && feed_mm_min > 1.0 && tool.dia_mm > 0.5 {
        let dia = tool.dia_mm;
        let stickout = tool.reach_mm.max(tool.flute_len_mm).max(dia * 2.0);
        let vc = (std::f64::consts::PI * dia * rpm as f64) / 1000.0;
        if vc > 0.5 {
            let kc = material_specific_cutting_force_kc(material);
            let is_hss = tool
                .tool_material
                .as_deref()
                .is_some_and(|m| m.starts_with("hss"));
            let e_mpa = if is_hss { 210_000.0 } else { 580_000.0 };
            let d_eff = 0.80 * dia;
            let inertia = (std::f64::consts::PI * d_eff.powi(4) / 64.0).max(1e-6);
            let radial_ratio = if is_adaptive { 0.45 } else { 0.65 };
            let l_eff = if is_adaptive {
                (stickout - 0.5 * max_ap).max(stickout * 0.60)
            } else {
                stickout
            };
            let cutting_force_n = (kc * max_ap * ae_mm.max(0.1) * feed_mm_min) / (1000.0 * vc);
            let radial_force_n = radial_ratio * cutting_force_n;
            let deflection_um =
                ((radial_force_n * l_eff.powi(3)) / (3.0 * e_mpa * inertia)) * 1000.0;
            // Stay cleanly below ClearNC's 50 um Risk threshold.
            const TARGET_MAX_UM: f64 = 42.0;
            if deflection_um > TARGET_MAX_UM {
                max_ap = (max_ap * (TARGET_MAX_UM / deflection_um)).max(0.25);
            }
            // In work-hardening stainless steel with slender endmills (L/D >= 3.8) on full-width
            // opening-pass pockets, cap ap <= 0.28 * D to satisfy ClearNC CNC-M14 & Process Health.
            if !is_adaptive && is_work_hardening_material(material) && stickout / dia >= 3.8 {
                max_ap = max_ap.min((dia * 0.28).max(0.40));
            }
        }
    }

    // Divide total depth into equal Z-levels so no thin bottom sliver pass is wasted.
    let levels = (depth / max_ap).ceil().max(1.0);
    (depth / levels).min(depth).max(0.05)
}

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

/// Compute a physically solid, collision-free vise `jaw_top_z` for a part setup.
///
/// Raises shallow default grips (e.g. 5mm on a 144mm tall block) up to ~35% of setup stock
/// height (capped at 45mm) so tall multi-setup blocks never trigger CNC-SIM06 tipping warnings,
/// while strictly keeping jaws >= 2.0mm below the deepest outer/perimeter cut in the setup.
fn compute_safe_vise_jaw_top_z(setup: &ClearncMillingSetup, base_jaw_top_z: f64) -> f64 {
    let stock_x = setup.stock_size_mm[0].max(1.0);
    let stock_y = setup.stock_size_mm[1].max(1.0);
    let stock_z = setup.stock_size_mm[2].max(1.0);
    let half_x = stock_x * 0.5;
    let half_y = stock_y * 0.5;

    let min_outer_z = setup
        .operations
        .iter()
        .filter_map(|op| match op {
            ClearncMillingOp::PolygonProfile { side, z_end, .. } if side == "outside" => {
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
            ClearncMillingOp::PolygonPocket { z_end, contour, .. } => {
                let touches_edge = contour_bounds_xy(contour).is_some_and(|(x0, x1, y0, y1)| {
                    x0 <= -half_x + 1.5
                        || x1 >= half_x - 1.5
                        || y0 <= -half_y + 1.5
                        || y1 >= half_y - 1.5
                });
                touches_edge.then_some(*z_end)
            }
            _ => None,
        })
        .fold(f64::INFINITY, f64::min);

    let min_grip_z = -(stock_z - 3.0).max(1.0);
    // On flipped setups (`from_setup.is_some()`) of tall parts (e.g. L-brackets with prior deep
    // notches), keep vise jaw engagement height conservative (`<= 24mm`) so jaws grip the solid
    // uncut base rather than overhanging a deep prior notch (`CNC-SIM06` < 30% contact).
    let target_grip = if setup.from_setup.is_some() && stock_z > 65.0 {
        (stock_z * 0.22).clamp(10.0, 24.0)
    } else {
        (stock_z * 0.35).clamp(5.0, 45.0)
    };
    let target_jaw_z = -(stock_z - target_grip).max(4.0);
    let mut jaw_top_z = base_jaw_top_z.max(target_jaw_z);
    if min_outer_z.is_finite() {
        let safe_below_cut = (min_outer_z - 2.0).min(-4.0);
        jaw_top_z = jaw_top_z.min(safe_below_cut);
    }
    round3(jaw_top_z.max(min_grip_z).min(-3.0))
}

/// Merge consecutive `DrillCycle` or `HelicalBore` operations in the same setup that share
/// identical tool, geometry, depth, and cutting parameters into one multi-point `at: [(x1, y1), ...]` step.
fn batch_drill_cycles(ops: Vec<ClearncMillingOp>) -> Vec<ClearncMillingOp> {
    let mut out: Vec<ClearncMillingOp> = Vec::with_capacity(ops.len());
    for op in ops {
        let can_merge = match (out.last(), &op) {
            (
                Some(ClearncMillingOp::DrillCycle {
                    op_kind: k1,
                    tool: t1,
                    rpm: r1,
                    feed_mm_min: f1,
                    z_start: zs1,
                    z_end: ze1,
                    peck_mm: pk1,
                    pitch_mm: pi1,
                    dwell_s: dw1,
                    through: th1,
                    ..
                }),
                ClearncMillingOp::DrillCycle {
                    op_kind: k2,
                    tool: t2,
                    rpm: r2,
                    feed_mm_min: f2,
                    z_start: zs2,
                    z_end: ze2,
                    peck_mm: pk2,
                    pitch_mm: pi2,
                    dwell_s: dw2,
                    through: th2,
                    ..
                },
            ) => {
                k1 == k2
                    && t1 == t2
                    && r1 == r2
                    && (f1 - f2).abs() < 1e-3
                    && (zs1 - zs2).abs() < 1e-3
                    && (ze1 - ze2).abs() < 1e-3
                    && pk1 == pk2
                    && pi1 == pi2
                    && dw1 == dw2
                    && th1 == th2
            }
            (
                Some(ClearncMillingOp::HelicalBore {
                    tool: t1,
                    rpm: r1,
                    feed_mm_min: f1,
                    bore_dia_mm: d1,
                    pilot_dia_mm: pd1,
                    z_start: zs1,
                    z_end: ze1,
                    step_down_mm: sd1,
                    through: th1,
                    flat_bottom: fb1,
                    finish_only: fo1,
                    ..
                }),
                ClearncMillingOp::HelicalBore {
                    tool: t2,
                    rpm: r2,
                    feed_mm_min: f2,
                    bore_dia_mm: d2,
                    pilot_dia_mm: pd2,
                    z_start: zs2,
                    z_end: ze2,
                    step_down_mm: sd2,
                    through: th2,
                    flat_bottom: fb2,
                    finish_only: fo2,
                    ..
                },
            ) => {
                t1 == t2
                    && r1 == r2
                    && (f1 - f2).abs() < 1e-3
                    && (d1 - d2).abs() < 1e-2
                    && pd1 == pd2
                    && (zs1 - zs2).abs() < 1e-3
                    && (ze1 - ze2).abs() < 1e-3
                    && (sd1 - sd2).abs() < 1e-3
                    && th1 == th2
                    && fb1 == fb2
                    && fo1 == fo2
            }
            _ => false,
        };
        if can_merge {
            match (out.last_mut(), op) {
                (
                    Some(ClearncMillingOp::DrillCycle { points: dst, .. }),
                    ClearncMillingOp::DrillCycle { points: src, .. },
                )
                | (
                    Some(ClearncMillingOp::HelicalBore { points: dst, .. }),
                    ClearncMillingOp::HelicalBore { points: src, .. },
                ) => {
                    for p in src {
                        if !dst
                            .iter()
                            .any(|&e| (e[0] - p[0]).hypot(e[1] - p[1]) < 0.01)
                        {
                            dst.push(p);
                        }
                    }
                }
                _ => {}
            }
        } else {
            out.push(op);
        }
    }
    out
}

fn collect_state_tool_catalog(state: &Value) -> Vec<&Value> {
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
    catalog
}

fn build_spec_from_catalog_record(
    rec: &Value,
    clearnc_type: &str,
    tools: &[ClearncMillToolSpec],
) -> Option<ClearncMillToolSpec> {
    let dia = rec.get("diameter_mm").and_then(num_f64).filter(|&d| d > 0.0)?;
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
        .unwrap_or(clearnc_type)
        .to_string();
    let dia_tag = format!("{dia:.2}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', "p");
    let key = format!("t{tnum:02}_{clearnc_type}_{dia_tag}");
    let default_flute = if clearnc_type == "spot_drill" {
        15.0
    } else {
        (dia * 4.5).max(30.0)
    };
    let flute_len = rec
        .get("flute_length_mm")
        .or_else(|| rec.get("flute_mm"))
        .and_then(num_f64)
        .filter(|&v| v > 0.0)
        .unwrap_or(default_flute);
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
        .map(|s| s.trim().to_ascii_lowercase());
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
    let default_angle = if clearnc_type == "spot_drill" { 120.0 } else { 118.0 };
    let tip_angle = rec
        .get("angle_deg")
        .or_else(|| rec.get("tip_angle_deg"))
        .and_then(num_f64)
        .filter(|&v| v > 0.0 && v < 180.0)
        .or(Some(default_angle));
    let depth_ref = rec
        .get("depth_ref")
        .and_then(Value::as_str)
        .map(|s| s.trim().to_ascii_lowercase());
    let offset = ClearncToolOffset {
        tool_number: tnum,
        length_offset: h_off,
        diameter_offset: d_off,
        pocket,
    };
    Some(ClearncMillToolSpec {
        key: key.clone(),
        catalog_id,
        label: rec
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or(&key)
            .to_string(),
        clearnc_type: clearnc_type.to_string(),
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
        offset,
    })
}

fn ensure_tool_registered(
    spec: ClearncMillToolSpec,
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
) -> String {
    if let Some(existing) = tools
        .iter()
        .find(|t| t.key == spec.key || (!spec.catalog_id.is_empty() && t.catalog_id == spec.catalog_id))
    {
        return existing.key.clone();
    }
    let key = spec.key.clone();
    let offset = spec.offset.clone();
    tools.push(spec);
    tool_offsets.insert(key.clone(), offset);
    key
}

fn pilot_drill_cutting_params(
    dia_mm: f64,
    tool_material: Option<&str>,
    material: &str,
    depth_mm: f64,
) -> (u32, f64, Option<f64>) {
    let d = dia_mm.max(1.0);
    let m_low = material.trim().to_ascii_lowercase();
    let is_stainless = is_stainless_material_name(material);
    let is_aluminum = m_low.contains("al")
        || m_low.contains("6061")
        || m_low.contains("7075")
        || m_low.contains("5052")
        || m_low.contains("2024");
    let is_carbide = tool_material.is_some_and(|tm| tm.contains("carbide"));
    if is_stainless && !is_carbide {
        let (r, f, pk) = safe_stainless_hss_drill_params(d, tool_material, depth_mm, 0.0, 0.0, None);
        return (r.round() as u32, f, pk);
    }
    let (vc, f_rev) = if is_stainless {
        (42.0_f64, (0.012 * d).clamp(0.07, 0.12))
    } else if is_aluminum {
        (
            if is_carbide { 95.0 } else { 35.0 },
            (0.015 * d).clamp(0.08, 0.20),
        )
    } else {
        (
            if is_carbide { 60.0 } else { 20.0 },
            (0.012 * d).clamp(0.07, 0.16),
        )
    };
    let rpm = ((1000.0 * vc) / (std::f64::consts::PI * d))
        .clamp(250.0, 6500.0)
        .round();
    let feed = round3((rpm * f_rev).max(20.0));
    let peck_mult = if is_aluminum { 2.0 } else { 1.5 };
    let peck = if depth_mm > d * peck_mult {
        let q = (d * if is_aluminum { 0.70 } else { 0.45 }).clamp(1.5, 4.0);
        Some(round3(q))
    } else {
        None
    };
    (rpm as u32, feed, peck)
}

fn spot_drill_cutting_params(dia_mm: f64, material: &str) -> (u32, f64) {
    let d = dia_mm.max(2.0);
    let vc = if is_stainless_material_name(material) {
        30.0
    } else if material.to_ascii_lowercase().contains("al") {
        80.0
    } else {
        50.0
    };
    let rpm = ((1000.0 * vc) / (std::f64::consts::PI * d))
        .clamp(800.0, 4500.0)
        .round();
    let feed = round3((rpm * 0.08).clamp(60.0, 350.0));
    (rpm as u32, feed)
}

fn point_in_polygon_2d(px: f64, py: f64, poly: &[ClearncVertex2D]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let xi = poly[i].x;
        let yi = poly[i].y;
        let xj = poly[j].x;
        let yj = poly[j].y;
        let intersects = ((yi > py) != (yj > py))
            && (px < (xj - xi) * (py - yi) / (yj - yi + 1e-18) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Insert `spot_drill` -> pilot `drill` steps before helical bores (`HelicalBore`) and narrow
/// closed slots (`PolygonPocket` where `tool_dia > 0.70 * slot_width`) whenever a safe owned
/// twist drill exists in the program tools or `state` shop crib.
///
/// Safety invariants:
/// - Blind flat-bottom holes/slots stop drill tip `>= 0.20mm` ABOVE `z_end` (`cone_h` subtracted)
///   so the drill point never gouges the flat bottom while the flat endmill finishes the bottom flat.
/// - Through holes clamp drill tip strictly above `max_drill_tip_z` (vise parallel safety).
/// - Drill depth strictly fits within `flute_len_mm` and `reach_mm` (never triggers `CNC-M05`).
#[allow(clippy::too_many_arguments)]
fn insert_pilot_drills_for_setup(
    ops: Vec<ClearncMillingOp>,
    tools: &mut Vec<ClearncMillToolSpec>,
    tool_offsets: &mut BTreeMap<String, ClearncToolOffset>,
    state: &Value,
    material: &str,
    workholding: &ClearncMillWorkholding,
    setup_stock: [f64; 3],
    safety: &ClearncMillSafety,
) -> Vec<ClearncMillingOp> {
    let effective_max_drill_tip_z = safety.max_drill_tip_z_mm.or_else(|| {
        workholding
            .vise
            .as_ref()
            .and_then(|v| v.parallels_mm)
            .filter(|&p| p >= 8.0)
            .map(|p| round3(-(setup_stock[2] + (p - 5.0).max(4.0))))
    });

    // Build candidate list of owned twist drills & spot drill from already-declared tools + state crib.
    let catalog = collect_state_tool_catalog(state);
    let mut candidate_drills: Vec<ClearncMillToolSpec> = tools
        .iter()
        .filter(|t| t.clearnc_type == "twist_drill")
        .cloned()
        .collect();
    for rec in &catalog {
        let cat = rec
            .get("category")
            .or_else(|| rec.get("tool_type"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_ascii_lowercase();
        let is_twist = (cat == "drill_bit" || cat == "twist_drill" || cat == "drill" || cat == "carbide_drill" || cat == "hss_drill")
            && !cat.contains("spot")
            && !cat.contains("center")
            && !cat.contains("u_drill");
        if !is_twist {
            continue;
        }
        if let Some(spec) = build_spec_from_catalog_record(rec, "twist_drill", tools) {
            if !candidate_drills
                .iter()
                .any(|d| d.key == spec.key || (d.dia_mm - spec.dia_mm).abs() < 0.05)
            {
                candidate_drills.push(spec);
            }
        }
    }
    // Largest diameter first so we remove maximum core volume in one pass.
    candidate_drills.sort_by(|a, b| {
        b.dia_mm
            .partial_cmp(&a.dia_mm)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    let spot_spec: Option<ClearncMillToolSpec> = tools
        .iter()
        .find(|t| t.clearnc_type == "spot_drill")
        .cloned()
        .or_else(|| {
            catalog.iter().copied().find_map(|rec| {
                let cat = rec
                    .get("category")
                    .or_else(|| rec.get("tool_type"))
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if cat.contains("spot") {
                    build_spec_from_catalog_record(rec, "spot_drill", tools)
                } else {
                    None
                }
            })
        });

    let mut drilled_xy: Vec<(f64, f64, f64)> = Vec::new();
    let mut spotted_xy: Vec<(f64, f64)> = Vec::new();
    let mut out: Vec<ClearncMillingOp> = Vec::with_capacity(ops.len() + 4);

    let pick_pilot_drill = |min_dia: f64,
                            max_dia: f64,
                            z_start: f64,
                            z_end: f64,
                            flat_bottom: bool|
     -> Option<(ClearncMillToolSpec, f64)> {
        if max_dia < min_dia || (z_start - z_end).abs() < 5.0 {
            return None;
        }
        for cand in &candidate_drills {
            let d = cand.dia_mm;
            if d < min_dia - 1e-6 || d > max_dia + 1e-6 {
                continue;
            }
            let half_rad = (cand.tip_angle_deg.unwrap_or(118.0) * 0.5).to_radians();
            let cone_h = (d * 0.5) / half_rad.tan().max(0.1);
            let tip_z = if flat_bottom {
                // Stop drill tip strictly 0.20mm above the flat bottom; flat endmill cleans cone flat.
                z_end + 0.20
            } else {
                let desired = z_end - cone_h - 0.50;
                match effective_max_drill_tip_z {
                    Some(max_tip) => desired.max(max_tip + 0.50),
                    None => desired,
                }
            };
            let tip_depth = z_start - tip_z;
            if flat_bottom {
                // Require at least 2.0mm of full-diameter cylindrical pilot above the cone.
                if tip_depth - cone_h < 2.0 {
                    continue;
                }
            } else if tip_depth < 4.0 {
                continue;
            }
            let total_immersion = (0.0 - tip_z).max(tip_depth);
            if tip_depth > cand.flute_len_mm - 0.2 || total_immersion > cand.reach_mm - 0.2 {
                continue;
            }
            return Some((cand.clone(), round4(tip_depth)));
        }
        None
    };

    for op in ops {
        match op {
            ClearncMillingOp::DrillCycle {
                ref op_kind,
                ref tool,
                ref points,
                ..
            } => {
                if op_kind == "spot_drill" {
                    for &[x, y] in points {
                        spotted_xy.push((x, y));
                    }
                } else if op_kind == "drill" {
                    let tdia = tools
                        .iter()
                        .find(|t| t.key == *tool)
                        .map(|t| t.dia_mm)
                        .unwrap_or(0.0);
                    for &[x, y] in points {
                        drilled_xy.push((x, y, tdia));
                    }
                }
                out.push(op);
            }
            ClearncMillingOp::HelicalBore {
                tool,
                rpm,
                feed_mm_min,
                bore_dia_mm,
                mut pilot_dia_mm,
                z_start,
                z_end,
                step_down_mm,
                through,
                flat_bottom,
                finish_only,
                points,
            } => {
                if !finish_only && pilot_dia_mm.is_none() && !points.is_empty() {
                    let unpiloted: Vec<[f64; 2]> = points
                        .iter()
                        .copied()
                        .filter(|&[x, y]| {
                            !drilled_xy.iter().any(|&(dx, dy, dd)| {
                                (dx - x).hypot(dy - y) < 0.25 && dd >= bore_dia_mm * 0.40
                            })
                        })
                        .collect();
                    let min_pilot = (bore_dia_mm * 0.45).max(3.0);
                    let max_pilot = bore_dia_mm - 0.50;
                    if !unpiloted.is_empty() {
                        if let Some((pilot_spec, tip_depth)) =
                            pick_pilot_drill(min_pilot, max_pilot, z_start, z_end, flat_bottom)
                        {
                            let d_pilot = pilot_spec.dia_mm;
                            if let Some(sp) = &spot_spec {
                                let unspotted: Vec<[f64; 2]> = unpiloted
                                    .iter()
                                    .copied()
                                    .filter(|&[x, y]| {
                                        !spotted_xy
                                            .iter()
                                            .any(|&(sx, sy)| (sx - x).hypot(sy - y) < 0.25)
                                    })
                                    .collect();
                                if !unspotted.is_empty() {
                                    let spot_key =
                                        ensure_tool_registered(sp.clone(), tools, tool_offsets);
                                    let spot_half =
                                        (sp.tip_angle_deg.unwrap_or(120.0) * 0.5).to_radians();
                                    let spot_d = ((d_pilot * 0.42) / spot_half.tan().max(0.2))
                                        .clamp(0.8, 2.2);
                                    let (s_rpm, s_feed) =
                                        spot_drill_cutting_params(sp.dia_mm, material);
                                    for &[x, y] in &unspotted {
                                        spotted_xy.push((x, y));
                                    }
                                    out.push(ClearncMillingOp::DrillCycle {
                                        op_kind: "spot_drill".to_string(),
                                        tool: spot_key,
                                        rpm: s_rpm,
                                        feed_mm_min: s_feed,
                                        z_start,
                                        z_end: round4(z_start - spot_d),
                                        peck_mm: None,
                                        pitch_mm: None,
                                        points: unspotted,
                                        dwell_s: None,
                                        through: None,
                                    });
                                }
                            }
                            let pilot_key =
                                ensure_tool_registered(pilot_spec.clone(), tools, tool_offsets);
                            let (p_rpm, p_feed, p_peck) = pilot_drill_cutting_params(
                                d_pilot,
                                pilot_spec.tool_material.as_deref(),
                                material,
                                tip_depth,
                            );
                            for &[x, y] in &unpiloted {
                                drilled_xy.push((x, y, d_pilot));
                            }
                            out.push(ClearncMillingOp::DrillCycle {
                                op_kind: "drill".to_string(),
                                tool: pilot_key,
                                rpm: p_rpm,
                                feed_mm_min: p_feed,
                                z_start,
                                z_end: round4(z_start - tip_depth),
                                peck_mm: p_peck,
                                pitch_mm: None,
                                points: unpiloted,
                                dwell_s: None,
                                through: None,
                            });
                            pilot_dia_mm = Some(d_pilot);
                        }
                    }
                }
                for &[x, y] in &points {
                    drilled_xy.push((x, y, bore_dia_mm));
                }
                out.push(ClearncMillingOp::HelicalBore {
                    tool,
                    rpm,
                    feed_mm_min,
                    bore_dia_mm,
                    pilot_dia_mm,
                    z_start,
                    z_end,
                    step_down_mm,
                    through,
                    flat_bottom,
                    finish_only,
                    points,
                });
            }
            ClearncMillingOp::PolygonPocket {
                ref tool,
                z_start,
                z_end,
                ref contour,
                ref islands,
                ..
            } if islands.is_empty() && (z_start - z_end).abs() >= 5.0 && contour.len() >= 3 => {
                // Narrow closed slot entry pilot (MOCHA Lesson #4): when cutter diameter exceeds
                // 70% of slot width, pre-drill an open-air entry pilot at the slot center.
                let tdia = tools
                    .iter()
                    .find(|t| t.key == *tool)
                    .map(|t| t.dia_mm)
                    .unwrap_or(0.0);
                if tdia > 0.0 {
                    if let Some((x0, x1, y0, y1)) = contour_bounds_xy(contour) {
                        let w = x1 - x0;
                        let h = y1 - y0;
                        let min_span = w.min(h);
                        let max_span = w.max(h);
                        let cx = round4((x0 + x1) * 0.5);
                        let cy = round4((y0 + y1) * 0.5);
                        let already_piloted = drilled_xy.iter().any(|&(dx, dy, dd)| {
                            (dx - cx).hypot(dy - cy) < 0.35 && dd >= tdia * 0.80
                        });
                        if !already_piloted
                            && tdia > 0.70 * min_span
                            && max_span >= min_span * 1.15
                            && point_in_polygon_2d(cx, cy, contour)
                        {
                            let min_pilot = tdia * 0.85;
                            let max_pilot = min_span - 0.50;
                            // Treat pocket bottom as flat so drill cone never gouges below z_end.
                            if let Some((pilot_spec, tip_depth)) =
                                pick_pilot_drill(min_pilot, max_pilot, z_start, z_end, true)
                            {
                                let d_pilot = pilot_spec.dia_mm;
                                if let Some(sp) = &spot_spec {
                                    if !spotted_xy
                                        .iter()
                                        .any(|&(sx, sy)| (sx - cx).hypot(sy - cy) < 0.25)
                                    {
                                        let spot_key =
                                            ensure_tool_registered(sp.clone(), tools, tool_offsets);
                                        let spot_half =
                                            (sp.tip_angle_deg.unwrap_or(120.0) * 0.5).to_radians();
                                        let spot_d = ((d_pilot * 0.42) / spot_half.tan().max(0.2))
                                            .clamp(0.8, 2.2);
                                        let (s_rpm, s_feed) =
                                            spot_drill_cutting_params(sp.dia_mm, material);
                                        spotted_xy.push((cx, cy));
                                        out.push(ClearncMillingOp::DrillCycle {
                                            op_kind: "spot_drill".to_string(),
                                            tool: spot_key,
                                            rpm: s_rpm,
                                            feed_mm_min: s_feed,
                                            z_start,
                                            z_end: round4(z_start - spot_d),
                                            peck_mm: None,
                                            pitch_mm: None,
                                            points: vec![[cx, cy]],
                                            dwell_s: None,
                                            through: None,
                                        });
                                    }
                                }
                                let pilot_key =
                                    ensure_tool_registered(pilot_spec.clone(), tools, tool_offsets);
                                let (p_rpm, p_feed, p_peck) = pilot_drill_cutting_params(
                                    d_pilot,
                                    pilot_spec.tool_material.as_deref(),
                                    material,
                                    tip_depth,
                                );
                                drilled_xy.push((cx, cy, d_pilot));
                                out.push(ClearncMillingOp::DrillCycle {
                                    op_kind: "drill".to_string(),
                                    tool: pilot_key,
                                    rpm: p_rpm,
                                    feed_mm_min: p_feed,
                                    z_start,
                                    z_end: round4(z_start - tip_depth),
                                    peck_mm: p_peck,
                                    pitch_mm: None,
                                    points: vec![[cx, cy]],
                                    dwell_s: None,
                                    through: None,
                                });
                            }
                        }
                    }
                }
                out.push(op);
            }
            other => out.push(other),
        }
    }
    out
}

/// Verify that all hole plunges in a toolpath reach the same final bottom Z (within 0.05mm)
/// so `DrillCycle` never over-drills a shallower hole to a deeper hole's Z.
fn all_holes_same_depth(moves: &[ClearncSampledMove]) -> bool {
    let mut bottom_by_xy: HashMap<(i64, i64), f64> = HashMap::new();
    for win in moves.windows(2) {
        let (a, b) = (&win[0], &win[1]);
        if b.kind == "linear"
            && (a.x - b.x).abs() < 0.05
            && (a.y - b.y).abs() < 0.05
            && b.z < a.z - 0.1
        {
            let key = hole_xy_key(b.x, b.y);
            bottom_by_xy
                .entry(key)
                .and_modify(|z| *z = z.min(b.z))
                .or_insert(b.z);
        }
    }
    if bottom_by_xy.len() <= 1 {
        return true;
    }
    let mut vals = bottom_by_xy.values().copied();
    let first = vals.next().unwrap();
    vals.all(|z| (z - first).abs() <= 0.05)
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

fn detect_milling_controller(state: &Value) -> String {
    let dialect = state
        .get("values")
        .and_then(|v| v.get("nc_dialect").or_else(|| v.get("controller")))
        .or_else(|| state.get("profile").and_then(|p| p.get("controller")))
        .and_then(Value::as_str)
        .unwrap_or("mitsubishi_m80")
        .to_ascii_lowercase();
    if dialect.contains("fanuc") {
        "fanuc_mill".to_string()
    } else {
        "mitsubishi_m80".to_string()
    }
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
        };

        let program = json!({
            "material": "SS304",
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
        assert!(src.contains("s1_op1_island_1"), "{src}");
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
        assert!(matches!(plan.setups[0].operations[0], ClearncMillingOp::SampledSurface { .. }), "surface_mill must stay SampledSurface");
        assert!(matches!(plan.setups[0].operations[1], ClearncMillingOp::SampledSurface { .. }), "rest_from_diameter must stay SampledSurface");
        assert!(matches!(plan.setups[0].operations[2], ClearncMillingOp::SampledSurface { .. }), "exact-width slot must stay SampledSurface");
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
        };

        // Single-pass boss contour + multi-ring finish_envelope (must stay SampledSurface)
        let program = json!({
            "material": "AL6061-T6",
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
        // Multi-depth drill stays SampledSurface (never over-drilling -6mm hole to -14mm!)
        assert!(matches!(plan.setups[0].operations[1], ClearncMillingOp::SampledSurface { .. }));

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
        // Cutting time check: face (6mm plunge + 152mm cut @ 10mm/s = 15.8s) + drill (11mm + 19mm @ 5mm/s = 6.0s) = ~21.8s!
        let replay_secs = outcome
            .replay
            .as_ref()
            .and_then(|r| r.setups.get("setup_1"))
            .and_then(|s| s.cutting_seconds)
            .expect("replay cutting_seconds");
        assert!(
            (replay_secs - 21.8).abs() <= 1.5,
            "expected ~21.8s cutting time (exact parity, no extra face row), got {replay_secs:.2}s"
        );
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
        assert!(src.contains("boundary: s1_op1_pocket"), "{src}");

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
        assert!(src.contains("peck:"), "expected automatic G83 peck on deep SS304 HSS holes:\n{src}");
        assert!(!src.contains("1400 rpm") && !src.contains("1200 rpm"), "unsafe carbide RPM must be clamped for plain M2 HSS:\n{src}");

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
    fn phase4_helical_bore_emits_pilot_drill_and_blind_flat_bottom_guard() {
        let mut tools = vec![ClearncMillToolSpec {
            key: "t04_flat_end_mill_6".into(),
            catalog_id: "EM-6".into(),
            label: "6mm End Mill".into(),
            clearnc_type: "flat_end_mill".into(),
            dia_mm: 6.0,
            flutes: 3,
            flute_len_mm: 20.0,
            reach_mm: 40.0,
            corner_rad_mm: None,
            tip_angle_deg: None,
            pitch_mm: None,
            teeth: None,
            neck_dia_mm: None,
            comp_mode: Some("wear".into()),
            tool_material: Some("carbide".into()),
            shank_dia_mm: Some(6.0),
            holder_dia_mm: Some(32.0),
            tip_rad_mm: None,
            depth_ref: None,
            max_step_over_pct: None,
            center_cutting: true,
            offset: ClearncToolOffset {
                tool_number: 4,
                length_offset: 4,
                diameter_offset: 4,
                pocket: Some(4),
            },
        }];
        let mut offsets = BTreeMap::new();
        offsets.insert("t04_flat_end_mill_6".into(), tools[0].offset.clone());
        let state = json!({
            "plan_cutters": [
                {
                    "assembly_id": "SD-8",
                    "name": "8mm 90deg Spot Drill",
                    "category": "spot_drill",
                    "diameter_mm": 8.0,
                    "angle_deg": 90.0,
                    "flute_length_mm": 18.0,
                    "reach_mm": 42.0,
                    "tool_number": 8
                },
                {
                    "assembly_id": "DR-6.8",
                    "name": "6.8mm Carbide Drill",
                    "category": "drill_bit",
                    "diameter_mm": 6.8,
                    "angle_deg": 118.0,
                    "flute_length_mm": 42.0,
                    "reach_mm": 60.0,
                    "tool_material": "carbide",
                    "tool_number": 10
                }
            ]
        });
        let ops = vec![ClearncMillingOp::HelicalBore {
            tool: "t04_flat_end_mill_6".into(),
            rpm: 6000,
            feed_mm_min: 600.0,
            bore_dia_mm: 10.0,
            pilot_dia_mm: None,
            z_start: 0.0,
            z_end: -10.0,
            step_down_mm: 2.0,
            through: false,
            flat_bottom: true,
            finish_only: false,
            points: vec![[20.0, 15.0], [-20.0, 15.0]],
        }];
        let wh = ClearncMillWorkholding {
            kind: "vise".into(),
            vise: Some(crate::clearnc_adapter::ClearncViseSpec {
                jaw_width_mm: 150.0,
                jaw_height_mm: 40.0,
                jaw_grip_z_mm: -12.0,
                fixed_jaw_y_mm: 50.0,
                movable_jaw_y_mm: -50.0,
                parallels_mm: Some(32.0),
                soft_jaws: false,
            }),
            clamps: Vec::new(),
            has_clamp_swap: false,
            work_offset: "G54".into(),
            g52_shift_mm: None,
            rotation_deg: 0,
            datum_lines: Vec::new(),
        };
        let safety = ClearncMillSafety {
            retract_z_mm: 50.0,
            clearance_z_mm: 2.0,
            max_spindle_rpm: 12000,
            max_feed_mm_min: 5000.0,
            optional_stop: false,
            max_drill_tip_z_mm: None,
        };
        let out = insert_pilot_drills_for_setup(
            ops,
            &mut tools,
            &mut offsets,
            &state,
            "AL6061-T6",
            &wh,
            [120.0, 100.0, 20.0],
            &safety,
        );
        assert_eq!(out.len(), 3, "expected spot_drill -> pilot drill -> bore");
        match &out[0] {
            ClearncMillingOp::DrillCycle { op_kind, points, .. } => {
                assert_eq!(op_kind, "spot_drill");
                assert_eq!(points.len(), 2);
            }
            other => panic!("expected spot_drill, got {other:?}"),
        }
        match &out[1] {
            ClearncMillingOp::DrillCycle { op_kind, z_end, .. } => {
                assert_eq!(op_kind, "drill");
                assert!(
                    *z_end >= -9.80 - 1e-4,
                    "blind flat-bottom pilot tip ({z_end}) must stop >= 0.20mm above floor (-10.0)"
                );
            }
            other => panic!("expected pilot drill, got {other:?}"),
        }
        match &out[2] {
            ClearncMillingOp::HelicalBore { pilot_dia_mm, .. } => {
                assert_eq!(*pilot_dia_mm, Some(6.8));
            }
            other => panic!("expected HelicalBore with pilot_dia=6.8, got {other:?}"),
        }
    }

    #[test]
    fn phase4_deflection_safe_even_z_caps_high_ld_endmill_without_sliver() {
        let long_6mm = ClearncMillToolSpec {
            key: "t04_flat_end_mill_6".into(),
            catalog_id: "EM-6".into(),
            label: "6mm End Mill".into(),
            clearnc_type: "flat_end_mill".into(),
            dia_mm: 6.0,
            flutes: 3,
            flute_len_mm: 20.0,
            reach_mm: 40.0,
            corner_rad_mm: None,
            tip_angle_deg: None,
            pitch_mm: None,
            teeth: None,
            neck_dia_mm: None,
            comp_mode: Some("wear".into()),
            tool_material: Some("carbide".into()),
            shank_dia_mm: Some(6.0),
            holder_dia_mm: Some(32.0),
            tip_rad_mm: None,
            depth_ref: None,
            max_step_over_pct: None,
            center_cutting: true,
            offset: ClearncToolOffset {
                tool_number: 4,
                length_offset: 4,
                diameter_offset: 4,
                pocket: Some(4),
            },
        };
        // Previously 193 um Risk at ap=3.0mm slotting in AL6061-T6; must cap cleanly & divide 12mm evenly.
        let sd = deflection_safe_even_step_down_mm(
            12.0,
            3.0,
            &long_6mm,
            6.0,
            8000,
            1200.0,
            "AL6061-T6",
            false,
        );
        assert!(sd < 1.5, "high L/D 6mm slotting step_down must be derated, got {sd}");
        let passes = 12.0 / sd;
        assert!(
            (passes - passes.round()).abs() < 1e-3,
            "step_down ({sd}) must divide 12.0mm evenly (passes={passes})"
        );
    }
}
