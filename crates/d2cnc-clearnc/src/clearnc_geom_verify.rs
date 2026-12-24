//! Stage 2 Geometric Equivalence & Parameter/Cycle-Time Parity Verifier for ClearNC vs Legacy D2O NC.
//!
//! Verifies FAR more than syntax/crashes:
//! 1. **Parameter & Cycle-Time Parity (`ParitySummary`)**:
//!    Compares ClearNC-compiled G-code against legacy D2O post-processed G-code on:
//!    - Setup count & work offsets (`G54..G59`, `G52` shifts)
//!    - Tool list / turret stations (`T` numbers)
//!    - Cutting axis bounding spans (X/Y/Z for 3-axis VMC; Dia/Z for CNC Lathe)
//!    - Spindle speed & feed rate ranges
//!    - Estimated cycle time (flagging drift > 10% by default)
//! 2. **Geometric / Dimensional Material-Removal Equivalence (`GeometrySummary`)**:
//!    - **3-Axis Milling**: Independently replays BOTH legacy NC and ClearNC NC into 2.5D Z-heightmap
//!      material-removal grids (capsule-swept by active tool diameters + canned drill/tap cycles)
//!      and compares ClearNC vs Legacy AND ClearNC vs target part/stock bounds to flag:
//!      - Overcuts / gouges beyond tolerance
//!      - Double-offset pocket shrinkage (centerline fed as part wall contour)
//!      - Missed features / undercuts / missed holes
//!      - Axis-span mismatches & ClearNC simulator collisions (`CNC-SIM01/02/03`)
//!    - **CNC Lathe**: Independently replays BOTH legacy Syntec NC and ClearNC NC into 1D/2D
//!      axisymmetric OD/ID radial stock profiles (`0.25 mm` axial bins) and compares against BOTH
//!      Legacy swept profile AND the part's target `section_profile` meridian to flag:
//!      - OD/ID overcuts / gouges into target part
//!      - Undercuts / missed grooves / missed threads / missed axial bores / missed part-off
//!      - Curved arc/fillet profile flattening
//!      - Op 1 / Op 2 multi-setup unsplit profile duplication

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use serde::{Deserialize, Serialize};
use serde_json::Value;

// -------------------------------------------------------------------------------------------------
// Public configuration & report types
// -------------------------------------------------------------------------------------------------

/// Configurable verification tolerances for Stage 2 parity & geometric equivalence checks.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GeomVerifyTolerances {
    /// Maximum allowed relative cycle-time drift in percent before flagging (default: 10.0%).
    pub cycle_time_drift_pct_limit: f64,
    /// Maximum allowed cutting axis-span mismatch in mm before flagging (default: 1.5 mm).
    pub axis_span_tol_mm: f64,
    /// Maximum allowed Z overcut / gouge of ClearNC deeper than Legacy in mm (default: 0.15 mm).
    pub mill_z_overcut_tol_mm: f64,
    /// Maximum allowed Z undercut (uncut stock left relative to Legacy) in mm (default: 0.30 mm).
    pub mill_z_undercut_tol_mm: f64,
    /// Maximum allowed fraction of cut area with overcut (default: 0.02 = 2%).
    pub mill_max_overcut_area_ratio: f64,
    /// Maximum allowed fraction of cut area with undercut (default: 0.08 = 8%).
    pub mill_max_undercut_area_ratio: f64,
    /// Minimum acceptable 2D swept cut-envelope IoU between ClearNC and Legacy (default: 0.80).
    pub mill_min_envelope_iou: f64,
    /// Positional tolerance when matching canned/drilled hole XY centers (default: 0.20 mm).
    pub mill_hole_pos_tol_mm: f64,
    /// Depth tolerance when matching canned/drilled hole bottoms (default: 0.60 mm).
    pub mill_hole_depth_tol_mm: f64,
    /// Minimum XY inset (as multiple of dominant tool diameter) to flag suspected double-offsetting.
    pub mill_double_offset_dia_fraction: f64,
    /// Maximum allowed radial gouge on lathe OD/ID in mm (default: 0.15 mm radial = 0.30 mm dia).
    pub lathe_radial_gouge_tol_mm: f64,
    /// Maximum allowed radial undercut on lathe OD/ID in mm (default: 0.35 mm radial).
    pub lathe_radial_undercut_tol_mm: f64,
    /// Maximum allowed axial Z span drift on lathe in mm (default: 1.0 mm).
    pub lathe_z_tol_mm: f64,
    /// Maximum allowed spindle/feed range drift % before flagging warning (default: 25.0%).
    pub spindle_feed_drift_pct_limit: f64,
    /// Heightmap grid resolution per axis for 3-axis milling comparison (default: 128).
    pub mill_grid_cells: usize,
    /// Axial bin width in mm for lathe axisymmetric radial profile comparison (default: 0.25 mm).
    pub lathe_bin_mm: f64,
}

impl Default for GeomVerifyTolerances {
    fn default() -> Self {
        Self {
            cycle_time_drift_pct_limit: 10.0,
            axis_span_tol_mm: 1.5,
            mill_z_overcut_tol_mm: 0.15,
            mill_z_undercut_tol_mm: 0.30,
            mill_max_overcut_area_ratio: 0.02,
            mill_max_undercut_area_ratio: 0.08,
            mill_min_envelope_iou: 0.80,
            mill_hole_pos_tol_mm: 0.20,
            mill_hole_depth_tol_mm: 0.60,
            mill_double_offset_dia_fraction: 0.65,
            lathe_radial_gouge_tol_mm: 0.15,
            lathe_radial_undercut_tol_mm: 0.35,
            lathe_z_tol_mm: 1.0,
            spindle_feed_drift_pct_limit: 25.0,
            mill_grid_cells: 128,
            lathe_bin_mm: 0.25,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FindingSeverity {
    Error,
    Warning,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GeomVerifyFinding {
    pub severity: FindingSeverity,
    pub category: String,
    pub code: String,
    pub message: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AxisBounds3D {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_min: f64,
    pub z_max: f64,
}

impl AxisBounds3D {
    pub fn dx(&self) -> f64 {
        (self.x_max - self.x_min).max(0.0)
    }
    pub fn dy(&self) -> f64 {
        (self.y_max - self.y_min).max(0.0)
    }
    pub fn dz(&self) -> f64 {
        (self.z_max - self.z_min).max(0.0)
    }
    fn include(&mut self, p: [f64; 3]) {
        self.x_min = self.x_min.min(p[0]);
        self.x_max = self.x_max.max(p[0]);
        self.y_min = self.y_min.min(p[1]);
        self.y_max = self.y_max.max(p[1]);
        self.z_min = self.z_min.min(p[2]);
        self.z_max = self.z_max.max(p[2]);
    }
    fn empty() -> Self {
        Self {
            x_min: f64::INFINITY,
            x_max: f64::NEG_INFINITY,
            y_min: f64::INFINITY,
            y_max: f64::NEG_INFINITY,
            z_min: f64::INFINITY,
            z_max: f64::NEG_INFINITY,
        }
    }
    fn is_valid(&self) -> bool {
        self.x_min.is_finite()
            && self.x_max.is_finite()
            && self.y_min.is_finite()
            && self.y_max.is_finite()
            && self.z_min.is_finite()
            && self.z_max.is_finite()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AxisBoundsLathe {
    pub dia_min: f64,
    pub dia_max: f64,
    pub z_min: f64,
    pub z_max: f64,
}

impl AxisBoundsLathe {
    pub fn d_dia(&self) -> f64 {
        (self.dia_max - self.dia_min).max(0.0)
    }
    pub fn dz(&self) -> f64 {
        (self.z_max - self.z_min).max(0.0)
    }
    fn empty() -> Self {
        Self {
            dia_min: f64::INFINITY,
            dia_max: f64::NEG_INFINITY,
            z_min: f64::INFINITY,
            z_max: f64::NEG_INFINITY,
        }
    }
    fn include(&mut self, dia: f64, z: f64) {
        self.dia_min = self.dia_min.min(dia);
        self.dia_max = self.dia_max.max(dia);
        self.z_min = self.z_min.min(z);
        self.z_max = self.z_max.max(z);
    }
    fn is_valid(&self) -> bool {
        self.dia_min.is_finite()
            && self.dia_max.is_finite()
            && self.z_min.is_finite()
            && self.z_max.is_finite()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CycleTimeParity {
    pub legacy_seconds: f64,
    pub clearnc_seconds: f64,
    pub drift_pct: f64,
    pub within_limit: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParitySummary {
    pub legacy_setup_count: usize,
    pub clearnc_setup_count: usize,
    pub setup_count_match: bool,
    pub legacy_tools: Vec<usize>,
    pub clearnc_tools: Vec<usize>,
    pub tool_set_match: bool,
    pub legacy_work_offsets: Vec<String>,
    pub clearnc_work_offsets: Vec<String>,
    pub work_offset_match: bool,
    pub max_axis_span_delta_mm: f64,
    pub spindle_max_drift_pct: Option<f64>,
    pub feed_max_drift_pct: Option<f64>,
    pub cycle_time: Option<CycleTimeParity>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GeometrySummary {
    /// 2D cut-footprint Intersection-over-Union (milling) or axial overlap IoU (lathe), in [0, 1].
    pub envelope_iou: f64,
    /// Mean absolute material-removal depth/radius error over active cut domain (mm).
    pub mae_mm: f64,
    /// Maximum overcut / gouge of ClearNC deeper than Legacy or into target part (mm).
    pub max_overcut_mm: f64,
    /// Maximum undercut / uncut stock left relative to Legacy (mm).
    pub max_undercut_mm: f64,
    /// Fraction of cut footprint with overcut beyond tolerance.
    pub overcut_area_ratio: f64,
    /// Fraction of cut footprint with undercut beyond tolerance.
    pub undercut_area_ratio: f64,
    /// Milling-specific: true if ClearNC XY cut span is symmetrically shrunk by ~1×D (double offset).
    pub double_offset_suspected: bool,
    /// Count of legacy drilled/tapped holes missing from ClearNC (milling) or missing axial holes (lathe).
    pub missed_holes_count: usize,
    /// True if ClearNC cut bounds are consistent with target part/stock bounds.
    pub target_bounds_ok: bool,
    /// Number of ClearNC simulator collisions (`CNC-SIM01/02/03`) reported in `simulation`.
    pub sim_collision_count: usize,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClearncGeomVerifyReport {
    pub flavor: String,
    pub overall_ok: bool,
    pub parity_ok: bool,
    pub cycle_time_ok: bool,
    pub geometry_ok: bool,
    pub sim_ok: bool,
    pub parity: ParitySummary,
    pub geometry: GeometrySummary,
    pub findings: Vec<GeomVerifyFinding>,
}

// -------------------------------------------------------------------------------------------------
// Milling input & extracted NC metrics
// -------------------------------------------------------------------------------------------------

/// Input bundle for Stage 2 Milling verification (ClearNC vs Legacy D2O NC + target stock/part).
#[derive(Clone, Debug)]
pub struct MillingGeomVerifyInput {
    /// Legacy D2O posted setup NC texts (ordered Setup 1..N).
    pub legacy_setups_nc: Vec<(String, String)>,
    /// ClearNC compiled setup NC texts (ordered Setup 1..N).
    pub clearnc_setups_nc: Vec<(String, String)>,
    /// Tool diameters in mm keyed by tool magazine/T number (shared by both Legacy and ClearNC).
    pub tool_diameters_mm: BTreeMap<usize, f64>,
    /// Optional stock size `[sx, sy, sz]` in mm (setup frame: X in `[-sx/2, sx/2]`, Y in `[-sy/2, sy/2]`, Z in `[-sz, 0]`).
    pub stock_size_mm: Option<[f64; 3]>,
    /// Optional target part bounding box in setup frame (for target Z-floor & bounds checks).
    pub target_part_bounds: Option<AxisBounds3D>,
    /// Optional ClearNC `SimulationResult` JSON from `ClearncCompileOutcome.simulation`.
    pub clearnc_simulation: Option<Value>,
    /// Optional ClearNC `estimated_cycle_seconds` (used as fallback if G-code replay cutting time is 0).
    pub clearnc_estimated_seconds: Option<f64>,
    /// Optional legacy cycle time in seconds (if provided by planner/post; falls back to NC replay).
    pub legacy_estimated_seconds: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct MillingCutSegment {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub tool_number: Option<usize>,
    pub feed_mm_min: f64,
    pub is_arc: bool,
}

#[derive(Clone, Debug)]
pub struct MillingHoleEvent {
    pub x: f64,
    pub y: f64,
    pub z_top: f64,
    pub z_bottom: f64,
    pub cycle: String,
    pub tool_number: Option<usize>,
}

#[derive(Clone, Debug)]
pub struct MillingSetupMetrics {
    pub name: String,
    pub replay_problems: Vec<String>,
    pub tools: BTreeSet<usize>,
    pub work_offsets: Vec<String>,
    pub g52_shifts: Vec<[f64; 3]>,
    pub cut_bounds: Option<AxisBounds3D>,
    pub all_bounds: Option<AxisBounds3D>,
    pub spindle_min_rpm: Option<f64>,
    pub spindle_max_rpm: Option<f64>,
    pub feed_min_mm_min: Option<f64>,
    pub feed_max_mm_min: Option<f64>,
    pub cutting_seconds: f64,
    pub rapid_seconds: f64,
    pub tool_change_count: usize,
    pub estimated_total_seconds: f64,
    pub cut_segments: Vec<MillingCutSegment>,
    pub holes: Vec<MillingHoleEvent>,
}

// -------------------------------------------------------------------------------------------------
// Lathe input & extracted NC metrics
// -------------------------------------------------------------------------------------------------

/// One target meridian segment (from `result_v1["section_profile"]`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LatheTargetSegment {
    pub z_from_mm: f64,
    pub z_to_mm: f64,
    pub dia_from_mm: f64,
    pub dia_to_mm: f64,
    pub kind: String,
    pub is_curved: bool,
}

/// Input bundle for Stage 2 Lathe verification (ClearNC vs Legacy Syntec NC + target section_profile).
#[derive(Clone, Debug)]
pub struct LatheGeomVerifyInput {
    pub legacy_nc: String,
    pub clearnc_nc: String,
    pub controller: String,
    pub bar_dia_mm: f64,
    pub bar_length_mm: f64,
    pub expected_setup_count: usize,
    /// Tool roles keyed by turret station number (e.g. `1 -> "od_rough"`, `7 -> "id_bore"`).
    pub tool_roles_by_station: BTreeMap<usize, String>,
    /// Insert nose radii in mm keyed by turret station number (tip directions 1, 2, 3, 4, 8 —
    /// OD RH/LH/neutral turning inserts + ID boring bars), used to simulate the physical circular
    /// nose envelope for `G40` imaginary-tip turning/boring paths.
    pub tool_nose_radii_by_station: BTreeMap<usize, f64>,
    pub target_outside_profile: Vec<LatheTargetSegment>,
    pub target_inside_profile: Vec<LatheTargetSegment>,
    pub clearnc_simulation: Option<Value>,
    pub clearnc_estimated_seconds: Option<f64>,
    pub legacy_estimated_seconds: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct LatheCutSegment {
    pub setup_idx: usize,
    pub from_dia: f64,
    pub from_z: f64,
    pub to_dia: f64,
    pub to_z: f64,
    pub station: Option<usize>,
    pub is_id: bool,
    pub is_axial_hole: bool,
    pub is_thread: bool,
    pub is_arc: bool,
    pub arc_cw: bool,
    pub arc_r: Option<f64>,
    pub arc_i: Option<f64>,
    pub arc_k: Option<f64>,
    pub is_part_off: bool,
    pub is_groove: bool,
}

#[derive(Clone, Debug)]
pub struct LatheNcMetrics {
    pub parse_ok: bool,
    pub parse_error: Option<String>,
    pub setup_count: usize,
    pub tools: BTreeSet<usize>,
    pub work_offsets: Vec<String>,
    pub cut_bounds: Option<AxisBoundsLathe>,
    pub turning_cut_bounds: Option<AxisBoundsLathe>,
    pub axial_hole_z_min: Option<f64>,
    pub part_off_z: Option<f64>,
    pub per_setup_z_spans: Vec<(f64, f64)>,
    pub spindle_css_min: Option<f64>,
    pub spindle_css_max: Option<f64>,
    pub spindle_rpm_min: Option<f64>,
    pub spindle_rpm_max: Option<f64>,
    pub g50_max_rpm: Option<f64>,
    pub feed_min: Option<f64>,
    pub feed_max: Option<f64>,
    pub cutting_seconds: f64,
    pub rapid_seconds: f64,
    pub estimated_total_seconds: f64,
    pub cut_segments: Vec<LatheCutSegment>,
    pub thread_count: usize,
    pub arc_move_count: usize,
    pub axial_hole_count: usize,
}

// -------------------------------------------------------------------------------------------------
// Public Milling G-code Replay & Verification
// -------------------------------------------------------------------------------------------------

/// Independently replay a 3-axis VMC NC program to extract modal cutting segments, bounds,
/// canned holes, tool numbers, work offsets, spindle/feed ranges, and cycle time.
pub fn extract_milling_nc_metrics(name: &str, nc_text: &str) -> MillingSetupMetrics {
    let mut replay_problems = Vec::new();
    let mut replay_cutting_s = None;
    let mut replay_offsets = Vec::new();
    let mut replay_tools = BTreeSet::new();

    match d2cnc_milling_cam::milling_nc_post::replay(nc_text) {
        Ok(val) => {
            if let Some(probs) = val.get("problems").and_then(Value::as_array) {
                for p in probs {
                    replay_problems.push(p.as_str().map(str::to_string).unwrap_or_else(|| p.to_string()));
                }
            }
            replay_cutting_s = val.get("cutting_seconds").and_then(Value::as_f64);
            if let Some(offs) = val.get("work_offsets").and_then(Value::as_array) {
                for o in offs {
                    if let Some(s) = o.as_str() {
                        replay_offsets.push(s.to_string());
                    }
                }
            }
            if let Some(ts) = val.get("tools").and_then(Value::as_array) {
                for t in ts {
                    if let Some(n) = t.as_u64() {
                        replay_tools.insert(n as usize);
                    }
                }
            }
        }
        Err(err) => {
            replay_problems.push(format!("replay_error: {err}"));
        }
    }

    let mut pos = [0.0_f64, 0.0, 50.0];
    let mut has_pos = [false, false, false];
    let mut motion_mode = 0_i32; // 0=G00, 1=G01, 2=G02, 3=G03
    let mut abs_mode = true; // G90
    let mut scale = 1.0_f64; // G21=1.0, G20=25.4
    let mut active_tool: Option<usize> = None;
    let mut pending_tool: Option<usize> = None;
    let mut active_feed: Option<f64> = None;
    let mut spindle_min: Option<f64> = None;
    let mut spindle_max: Option<f64> = None;
    let mut feed_min: Option<f64> = None;
    let mut feed_max: Option<f64> = None;
    let mut tools = replay_tools;
    let mut work_offsets = replay_offsets;
    let mut g52_shifts: Vec<[f64; 3]> = Vec::new();
    let mut active_cycle: Option<(String, f64, f64)> = None; // (cycle_code, r_plane, z_bottom)

    let mut cut_bounds = AxisBounds3D::empty();
    let mut all_bounds = AxisBounds3D::empty();
    let mut cut_segments = Vec::new();
    let mut holes = Vec::new();
    let mut cutting_s = 0.0_f64;
    let mut rapid_s = 0.0_f64;
    let mut tool_changes = 0usize;

    const DEFAULT_RAPID_MM_MIN: f64 = 15_000.0;
    const TOOL_CHANGE_S: f64 = 6.0;

    for raw in nc_text.lines() {
        let stripped = strip_comments(raw);
        let upper = stripped.trim().to_ascii_uppercase();
        if upper.is_empty() || upper == "%" || upper.starts_with('O') {
            continue;
        }
        let words = parse_gcode_words(&upper);
        if words.is_empty() {
            continue;
        }

        let mut is_g28 = false;
        let mut is_g52 = false;
        let mut is_g53 = false;
        let mut is_g04 = false;
        let mut is_m06 = false;
        let mut new_cycle: Option<String> = None;

        for (letter, val) in &words {
            match *letter {
                'G' => {
                    let g = val.round() as i32;
                    match g {
                        0 => {
                            motion_mode = 0;
                            active_cycle = None;
                        }
                        1 => {
                            motion_mode = 1;
                            active_cycle = None;
                        }
                        2 => {
                            motion_mode = 2;
                            active_cycle = None;
                        }
                        3 => {
                            motion_mode = 3;
                            active_cycle = None;
                        }
                        4 => is_g04 = true,
                        20 => scale = 25.4,
                        21 => scale = 1.0,
                        28 => is_g28 = true,
                        52 => is_g52 = true,
                        53 => is_g53 = true,
                        54..=59 => {
                            let w = format!("G{g}");
                            if !work_offsets.contains(&w) {
                                work_offsets.push(w);
                            }
                        }
                        73 | 81 | 82 | 83 | 84 | 85 => {
                            new_cycle = Some(format!("G{g}"));
                        }
                        80 => active_cycle = None,
                        90 => abs_mode = true,
                        91 => abs_mode = false,
                        _ => {}
                    }
                }
                'M' => {
                    let m = val.round() as i32;
                    if m == 6 {
                        is_m06 = true;
                    }
                }
                'T' => {
                    let t = val.round() as usize;
                    if t > 0 {
                        pending_tool = Some(t);
                        tools.insert(t);
                    }
                }
                'S' => {
                    if *val > 0.0 {
                        update_min_max(&mut spindle_min, &mut spindle_max, *val);
                    }
                }
                'F' => {
                    let f = *val * scale;
                    if f > 0.0 {
                        active_feed = Some(f);
                        update_min_max(&mut feed_min, &mut feed_max, f);
                    }
                }
                _ => {}
            }
        }

        if is_m06 {
            if let Some(t) = pending_tool {
                if active_tool != Some(t) {
                    tool_changes += 1;
                    active_tool = Some(t);
                }
            }
        } else if active_tool.is_none() && pending_tool.is_some() {
            active_tool = pending_tool;
        }

        if is_g52 {
            let sx = word_val(&words, 'X').unwrap_or(0.0) * scale;
            let sy = word_val(&words, 'Y').unwrap_or(0.0) * scale;
            let sz = word_val(&words, 'Z').unwrap_or(0.0) * scale;
            if sx.abs() > 1e-4 || sy.abs() > 1e-4 || sz.abs() > 1e-4 {
                g52_shifts.push([sx, sy, sz]);
            }
            continue;
        }
        if is_g28 || is_g53 || is_g04 {
            if is_g04 {
                if let Some(p) = word_val(&words, 'P') {
                    // Fanuc/M80 P in ms if >= 10 else seconds
                    cutting_s += if p >= 10.0 { p / 1000.0 } else { p };
                } else if let Some(x) = word_val(&words, 'X') {
                    cutting_s += x;
                }
            }
            continue;
        }

        let wx = word_val(&words, 'X').map(|v| v * scale);
        let wy = word_val(&words, 'Y').map(|v| v * scale);
        let wz = word_val(&words, 'Z').map(|v| v * scale);
        let wr = word_val(&words, 'R').map(|v| v * scale);
        let wi = word_val(&words, 'I').map(|v| v * scale);
        let wj = word_val(&words, 'J').map(|v| v * scale);

        // Canned drill/tap cycle activation or subsequent hole coordinate
        if let Some(cyc) = new_cycle {
            let hx = wx.map(|v| if abs_mode { v } else { pos[0] + v }).unwrap_or(pos[0]);
            let hy = wy.map(|v| if abs_mode { v } else { pos[1] + v }).unwrap_or(pos[1]);
            let r_plane = wr.unwrap_or(pos[2].min(5.0));
            let z_bot = wz.map(|v| if abs_mode { v } else { pos[2] + v }).unwrap_or(pos[2]);
            active_cycle = Some((cyc.clone(), r_plane, z_bot));
            if wz.is_some() || wx.is_some() || wy.is_some() {
                pos = [hx, hy, r_plane];
                has_pos = [true, true, true];
                let z_top = r_plane.min(0.0).max(z_bot);
                holes.push(MillingHoleEvent {
                    x: hx,
                    y: hy,
                    z_top,
                    z_bottom: z_bot,
                    cycle: cyc,
                    tool_number: active_tool,
                });
                let seg_from = [hx, hy, r_plane];
                let seg_to = [hx, hy, z_bot];
                cut_bounds.include(seg_from);
                cut_bounds.include(seg_to);
                all_bounds.include(seg_from);
                all_bounds.include(seg_to);
                let dist = (r_plane - z_bot).abs();
                let f = active_feed.unwrap_or(200.0).max(1.0);
                cutting_s += dist / f * 60.0;
                cut_segments.push(MillingCutSegment {
                    from: seg_from,
                    to: seg_to,
                    tool_number: active_tool,
                    feed_mm_min: f,
                    is_arc: false,
                });
            }
            continue;
        } else if let Some((cyc, r_plane, z_bot)) = active_cycle.clone() {
            if wx.is_some() || wy.is_some() {
                let hx = wx.map(|v| if abs_mode { v } else { pos[0] + v }).unwrap_or(pos[0]);
                let hy = wy.map(|v| if abs_mode { v } else { pos[1] + v }).unwrap_or(pos[1]);
                let rapid_d = hypot2(hx - pos[0], hy - pos[1]);
                rapid_s += rapid_d / DEFAULT_RAPID_MM_MIN * 60.0;
                pos = [hx, hy, r_plane];
                let z_top = r_plane.min(0.0).max(z_bot);
                holes.push(MillingHoleEvent {
                    x: hx,
                    y: hy,
                    z_top,
                    z_bottom: z_bot,
                    cycle: cyc,
                    tool_number: active_tool,
                });
                let seg_from = [hx, hy, r_plane];
                let seg_to = [hx, hy, z_bot];
                cut_bounds.include(seg_from);
                cut_bounds.include(seg_to);
                all_bounds.include(seg_from);
                all_bounds.include(seg_to);
                let dist = (r_plane - z_bot).abs();
                let f = active_feed.unwrap_or(200.0).max(1.0);
                cutting_s += dist / f * 60.0;
                cut_segments.push(MillingCutSegment {
                    from: seg_from,
                    to: seg_to,
                    tool_number: active_tool,
                    feed_mm_min: f,
                    is_arc: false,
                });
                continue;
            }
        }

        if wx.is_none() && wy.is_none() && wz.is_none() {
            continue;
        }

        let target = [
            match wx {
                Some(v) => {
                    has_pos[0] = true;
                    if abs_mode { v } else { pos[0] + v }
                }
                None => pos[0],
            },
            match wy {
                Some(v) => {
                    has_pos[1] = true;
                    if abs_mode { v } else { pos[1] + v }
                }
                None => pos[1],
            },
            match wz {
                Some(v) => {
                    has_pos[2] = true;
                    if abs_mode { v } else { pos[2] + v }
                }
                None => pos[2],
            },
        ];

        if has_pos[0] && has_pos[1] && has_pos[2] {
            all_bounds.include(target);
        }

        let dist = dist3(pos, target);
        if motion_mode == 0 {
            rapid_s += dist / DEFAULT_RAPID_MM_MIN * 60.0;
        } else if motion_mode == 1 {
            let f = active_feed.unwrap_or(300.0).max(1.0);
            cutting_s += dist / f * 60.0;
            if dist > 1e-6 && (pos[2] <= 0.5 || target[2] <= 0.5) {
                cut_bounds.include(pos);
                cut_bounds.include(target);
                cut_segments.push(MillingCutSegment {
                    from: pos,
                    to: target,
                    tool_number: active_tool,
                    feed_mm_min: f,
                    is_arc: false,
                });
            }
        } else if motion_mode == 2 || motion_mode == 3 {
            let cw = motion_mode == 2;
            let f = active_feed.unwrap_or(300.0).max(1.0);
            let pts = tessellate_mill_arc(pos, target, wi, wj, wr, cw);
            let mut arc_len = 0.0;
            for pair in pts.windows(2) {
                let a = pair[0];
                let b = pair[1];
                arc_len += dist3(a, b);
                if a[2] <= 0.5 || b[2] <= 0.5 {
                    cut_bounds.include(a);
                    cut_bounds.include(b);
                    all_bounds.include(b);
                    cut_segments.push(MillingCutSegment {
                        from: a,
                        to: b,
                        tool_number: active_tool,
                        feed_mm_min: f,
                        is_arc: true,
                    });
                }
            }
            cutting_s += arc_len / f * 60.0;
        }

        pos = target;
    }

    let final_cutting_s = replay_cutting_s
        .filter(|&s| s.is_finite() && s > 0.0)
        .unwrap_or(cutting_s);
    let estimated_total_seconds = final_cutting_s + rapid_s + (tool_changes as f64) * TOOL_CHANGE_S;

    MillingSetupMetrics {
        name: name.to_string(),
        replay_problems,
        tools,
        work_offsets,
        g52_shifts,
        cut_bounds: cut_bounds.is_valid().then_some(cut_bounds),
        all_bounds: all_bounds.is_valid().then_some(all_bounds),
        spindle_min_rpm: spindle_min,
        spindle_max_rpm: spindle_max,
        feed_min_mm_min: feed_min,
        feed_max_mm_min: feed_max,
        cutting_seconds: round3(final_cutting_s),
        rapid_seconds: round3(rapid_s),
        tool_change_count: tool_changes,
        estimated_total_seconds: round3(estimated_total_seconds),
        cut_segments,
        holes,
    }
}

/// Run full Stage 2 parameter, cycle-time, and 2.5D material-removal geometric equivalence
/// verification for a 3-axis VMC part (ClearNC vs Legacy D2O NC + target part/stock bounds).
pub fn verify_milling_parity_and_geometry(
    input: &MillingGeomVerifyInput,
    tol: &GeomVerifyTolerances,
) -> ClearncGeomVerifyReport {
    let mut findings: Vec<GeomVerifyFinding> = Vec::new();

    let legacy_setups: Vec<MillingSetupMetrics> = input
        .legacy_setups_nc
        .iter()
        .map(|(n, nc)| extract_milling_nc_metrics(n, nc))
        .collect();
    let clearnc_setups: Vec<MillingSetupMetrics> = input
        .clearnc_setups_nc
        .iter()
        .map(|(n, nc)| extract_milling_nc_metrics(n, nc))
        .collect();

    // 1. Setup count parity
    let setup_count_match = legacy_setups.len() == clearnc_setups.len() && !legacy_setups.is_empty();
    if !setup_count_match {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "parity".into(),
            code: "setup_count_mismatch".into(),
            message: format!(
                "Setup count mismatch: legacy={}, clearnc={}",
                legacy_setups.len(),
                clearnc_setups.len()
            ),
        });
    }

    // 2. Tool set parity
    let legacy_tools: BTreeSet<usize> = legacy_setups.iter().flat_map(|s| s.tools.iter().copied()).collect();
    let clearnc_tools: BTreeSet<usize> = clearnc_setups.iter().flat_map(|s| s.tools.iter().copied()).collect();
    let tool_set_match = legacy_tools == clearnc_tools;
    if !tool_set_match {
        let missing: Vec<usize> = legacy_tools.difference(&clearnc_tools).copied().collect();
        let extra: Vec<usize> = clearnc_tools.difference(&legacy_tools).copied().collect();
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "parity".into(),
            code: "tool_set_mismatch".into(),
            message: format!(
                "Tool numbers differ: legacy={legacy_tools:?}, clearnc={clearnc_tools:?}, missing={missing:?}, extra={extra:?}"
            ),
        });
    }

    // 3. Work offset parity
    let legacy_offsets: Vec<String> = dedupe_vec(
        legacy_setups
            .iter()
            .flat_map(|s| s.work_offsets.iter().cloned())
            .collect(),
    );
    let clearnc_offsets: Vec<String> = dedupe_vec(
        clearnc_setups
            .iter()
            .flat_map(|s| s.work_offsets.iter().cloned())
            .collect(),
    );
    let work_offset_match = legacy_offsets == clearnc_offsets;
    if !work_offset_match {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Warning,
            category: "parity".into(),
            code: "work_offset_mismatch".into(),
            message: format!(
                "Work offsets differ: legacy={legacy_offsets:?}, clearnc={clearnc_offsets:?}"
            ),
        });
    }

    // 4. Spindle & feed range parity
    let leg_rpm_max = legacy_setups.iter().filter_map(|s| s.spindle_max_rpm).reduce(f64::max);
    let clr_rpm_max = clearnc_setups.iter().filter_map(|s| s.spindle_max_rpm).reduce(f64::max);
    let spindle_max_drift_pct = rel_drift_pct(leg_rpm_max, clr_rpm_max);
    if let Some(drift) = spindle_max_drift_pct {
        if drift > tol.spindle_feed_drift_pct_limit {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Warning,
                category: "parity".into(),
                code: "spindle_range_drift".into(),
                message: format!(
                    "Max spindle RPM drift {:.1}% (legacy={:.0}, clearnc={:.0})",
                    drift,
                    leg_rpm_max.unwrap_or(0.0),
                    clr_rpm_max.unwrap_or(0.0)
                ),
            });
        }
    }

    let leg_feed_max = legacy_setups.iter().filter_map(|s| s.feed_max_mm_min).reduce(f64::max);
    let clr_feed_max = clearnc_setups.iter().filter_map(|s| s.feed_max_mm_min).reduce(f64::max);
    let feed_max_drift_pct = rel_drift_pct(leg_feed_max, clr_feed_max);
    if let Some(drift) = feed_max_drift_pct {
        if drift > tol.spindle_feed_drift_pct_limit {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Warning,
                category: "parity".into(),
                code: "feed_range_drift".into(),
                message: format!(
                    "Max feed rate drift {:.1}% (legacy={:.1}, clearnc={:.1} mm/min)",
                    drift,
                    leg_feed_max.unwrap_or(0.0),
                    clr_feed_max.unwrap_or(0.0)
                ),
            });
        }
    }

    // 5. Cycle time inputs (evaluated after geometry & simulator verification below so faster-only
    //    drift is only downgraded to Warning when geometry_ok && sim_ok && v0.19 optimization active).
    let leg_replay_s: f64 = legacy_setups.iter().map(|s| s.estimated_total_seconds).sum();
    let clr_replay_s: f64 = clearnc_setups.iter().map(|s| s.estimated_total_seconds).sum();
    let leg_s = input
        .legacy_estimated_seconds
        .filter(|&v| v > 0.0 && leg_replay_s <= 0.0)
        .unwrap_or(leg_replay_s);
    let clr_s = input
        .clearnc_estimated_seconds
        .filter(|&v| v > 0.0 && clr_replay_s <= 0.0)
        .unwrap_or(clr_replay_s);

    // 6. Per-setup axis-span & 2.5D heightmap material-removal equivalence
    let default_dia = input
        .tool_diameters_mm
        .values()
        .copied()
        .fold(0.0_f64, f64::max);
    let fallback_dia = if default_dia > 0.0 { default_dia } else { 8.0 };

    let mut max_axis_span_delta_mm = 0.0_f64;
    let mut worst_iou = 1.0_f64;
    let mut worst_mae_mm = 0.0_f64;
    let mut worst_overcut_mm = 0.0_f64;
    let mut worst_undercut_mm = 0.0_f64;
    let mut worst_overcut_ratio = 0.0_f64;
    let mut worst_undercut_ratio = 0.0_f64;
    let mut double_offset_suspected = false;
    let mut missed_holes_total = 0usize;
    let mut target_bounds_ok = true;

    let paired = legacy_setups.len().min(clearnc_setups.len());
    if paired == 0 {
        worst_iou = 0.0;
        target_bounds_ok = false;
    }

    for i in 0..paired {
        let leg = &legacy_setups[i];
        let clr = &clearnc_setups[i];
        let setup_lbl = format!("setup_{}", i + 1);

        // Axis span deltas:
        // - Clamp cutting `z_max` to the stock-top band <= 2.0mm so air-approach retract heights
        //   (like `prove_mode` DTG checkpoints at Z=2mm vs legacy plunges from Z=25mm) do not
        //   trigger false mismatches.
        // - When the physical raw stock XY footprint is known, clamp XY bounds to the stock
        //   footprint so air-only overhang (face-mill approach clearance or tangential lead-in/out
        //   arcs strictly outside raw stock) does not trigger false mismatches, while keeping
        //   all in-stock cutting extents and cutting floor `z_min` strictly exact.
        let stock_xy = resolve_milling_stock_xy_footprint(
            input.stock_size_mm,
            leg,
            input.target_part_bounds.as_ref(),
        );
        match (&leg.cut_bounds, &clr.cut_bounds) {
            (Some(lb), Some(cb)) => {
                let (lb_x0, lb_x1, lb_y0, lb_y1, cb_x0, cb_x1, cb_y0, cb_y1) =
                    if let Some((sx0, sx1, sy0, sy1)) = stock_xy {
                        (
                            lb.x_min.clamp(sx0, sx1),
                            lb.x_max.clamp(sx0, sx1),
                            lb.y_min.clamp(sy0, sy1),
                            lb.y_max.clamp(sy0, sy1),
                            cb.x_min.clamp(sx0, sx1),
                            cb.x_max.clamp(sx0, sx1),
                            cb.y_min.clamp(sy0, sy1),
                            cb.y_max.clamp(sy0, sy1),
                        )
                    } else {
                        (
                            lb.x_min, lb.x_max, lb.y_min, lb.y_max, cb.x_min, cb.x_max, cb.y_min,
                            cb.y_max,
                        )
                    };
                let lb_z_top = lb.z_max.min(2.0);
                let cb_z_top = cb.z_max.min(2.0);
                let deltas = [
                    (lb_x0 - cb_x0).abs(),
                    (lb_x1 - cb_x1).abs(),
                    (lb_y0 - cb_y0).abs(),
                    (lb_y1 - cb_y1).abs(),
                    (lb.z_min - cb.z_min).abs(),
                    (lb_z_top - cb_z_top).abs(),
                ];
                let dmax = deltas.into_iter().fold(0.0_f64, f64::max);
                max_axis_span_delta_mm = max_axis_span_delta_mm.max(dmax);
                if dmax > tol.axis_span_tol_mm {
                    findings.push(GeomVerifyFinding {
                        severity: FindingSeverity::Error,
                        category: "geometry".into(),
                        code: "axis_span_mismatch".into(),
                        message: format!(
                            "{setup_lbl}: cutting axis span differs by {:.3} mm (legacy X[{:.2},{:.2}] Y[{:.2},{:.2}] Z[{:.2},{:.2}] vs clearnc X[{:.2},{:.2}] Y[{:.2},{:.2}] Z[{:.2},{:.2}])",
                            dmax,
                            lb_x0, lb_x1, lb_y0, lb_y1, lb.z_min, lb_z_top,
                            cb_x0, cb_x1, cb_y0, cb_y1, cb.z_min, cb_z_top,
                        ),
                    });
                }

                // Double-offset detection: ClearNC XY box is symmetrically inset from Legacy XY box
                // by ~1xD on each axis (total span smaller by ~1xD..2xD while Z bottom matches!)
                let dominant_dia = dominant_tool_dia(leg, &input.tool_diameters_mm, fallback_dia);
                let inset_left = cb.x_min - lb.x_min;
                let inset_right = lb.x_max - cb.x_max;
                let inset_bottom = cb.y_min - lb.y_min;
                let inset_top = lb.y_max - cb.y_max;
                let min_inset_each = 0.30 * dominant_dia;
                let dx_shrink = lb.dx() - cb.dx();
                let dy_shrink = lb.dy() - cb.dy();
                let sym_x = inset_left > min_inset_each && inset_right > min_inset_each;
                let sym_y = inset_bottom > min_inset_each && inset_top > min_inset_each;
                if (sym_x && dx_shrink >= tol.mill_double_offset_dia_fraction * dominant_dia)
                    || (sym_y && dy_shrink >= tol.mill_double_offset_dia_fraction * dominant_dia)
                {
                    double_offset_suspected = true;
                    findings.push(GeomVerifyFinding {
                        severity: FindingSeverity::Error,
                        category: "geometry".into(),
                        code: "double_offset_pocket_shrinkage".into(),
                        message: format!(
                            "{setup_lbl}: suspected double-offset shrinkage (dX=-{dx_shrink:.2}mm, dY=-{dy_shrink:.2}mm vs dominant tool Ø{dominant_dia:.1}mm)"
                        ),
                    });
                }

                // Target part/stock Z-floor & XY bounds sanity check
                if let Some(tb) = &input.target_part_bounds {
                    let allowed_z_floor = lb.z_min.min(tb.z_min) - tol.mill_z_overcut_tol_mm - 0.5;
                    if cb.z_min < allowed_z_floor {
                        target_bounds_ok = false;
                        findings.push(GeomVerifyFinding {
                            severity: FindingSeverity::Error,
                            category: "geometry".into(),
                            code: "target_z_floor_overcut".into(),
                            message: format!(
                                "{setup_lbl}: ClearNC cut Z_min ({:.2} mm) overcuts below target/legacy floor ({:.2} mm)",
                                cb.z_min, allowed_z_floor
                            ),
                        });
                    }
                }
            }
            (Some(_), None) => {
                worst_iou = 0.0;
                target_bounds_ok = false;
                findings.push(GeomVerifyFinding {
                    severity: FindingSeverity::Error,
                    category: "geometry".into(),
                    code: "clearnc_zero_cutting_moves".into(),
                    message: format!("{setup_lbl}: ClearNC emitted zero cutting moves while legacy cut material"),
                });
            }
            _ => {}
        }

        // 2.5D Heightmap comparison (evaluated over physical stock material when stock footprint is known)
        let cmp = compare_milling_heightmaps(
            leg,
            clr,
            &input.tool_diameters_mm,
            fallback_dia,
            input.stock_size_mm,
            stock_xy,
            tol,
        );
        worst_iou = worst_iou.min(cmp.iou);
        worst_mae_mm = worst_mae_mm.max(cmp.mae_mm);
        worst_overcut_mm = worst_overcut_mm.max(cmp.max_overcut_mm);
        worst_undercut_mm = worst_undercut_mm.max(cmp.max_undercut_mm);
        worst_overcut_ratio = worst_overcut_ratio.max(cmp.overcut_area_ratio);
        worst_undercut_ratio = worst_undercut_ratio.max(cmp.undercut_area_ratio);

        if cmp.max_overcut_mm > tol.mill_z_overcut_tol_mm
            && cmp.overcut_area_ratio > tol.mill_max_overcut_area_ratio
        {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "material_overcut_gouge".into(),
                message: format!(
                    "{setup_lbl}: ClearNC overcuts legacy envelope by max {:.3} mm across {:.1}% of cut area",
                    cmp.max_overcut_mm,
                    cmp.overcut_area_ratio * 100.0
                ),
            });
        }
        if cmp.max_undercut_mm > tol.mill_z_undercut_tol_mm
            && cmp.undercut_area_ratio > tol.mill_max_undercut_area_ratio
        {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "material_undercut_missed_feature".into(),
                message: format!(
                    "{setup_lbl}: ClearNC leaves uncut stock up to {:.3} mm across {:.1}% of cut area",
                    cmp.max_undercut_mm,
                    cmp.undercut_area_ratio * 100.0
                ),
            });
        }
        if cmp.iou < tol.mill_min_envelope_iou {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "cut_envelope_iou_low".into(),
                message: format!(
                    "{setup_lbl}: 2D swept cut-envelope IoU {:.3} is below {:.2} threshold",
                    cmp.iou, tol.mill_min_envelope_iou
                ),
            });
        }

        // Canned hole matching (checking ClearNC holes OR vertical plunge cuts at the same XY)
        let missed = count_missed_milling_holes(leg, clr, tol);
        missed_holes_total += missed;
        if missed > 0 {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "missed_drilled_or_tapped_holes".into(),
                message: format!(
                    "{setup_lbl}: {missed} of {} legacy drilled/tapped holes missing or mismatched in ClearNC",
                    leg.holes.len()
                ),
            });
        }
    }

    // 7. ClearNC Simulator cross-check
    let (sim_ok, sim_collision_count) = inspect_clearnc_simulation(input.clearnc_simulation.as_ref(), &mut findings);

    let has_parity_err = findings
        .iter()
        .any(|f| f.severity == FindingSeverity::Error && f.category == "parity");
    let has_geom_err = findings
        .iter()
        .any(|f| f.severity == FindingSeverity::Error && f.category == "geometry");

    let parity_ok = !has_parity_err && setup_count_match && tool_set_match;
    let geometry_ok = !has_geom_err && !double_offset_suspected && missed_holes_total == 0 && target_bounds_ok;

    // 8. Cycle time parity:
    //    Keep ALL slower regressions and unoptimized/defective faster drifts strictly as Error.
    //    Only downgrade faster-only drift (`clr_s < leg_s`) to Warning when `geometry_ok && sim_ok`
    //    AND ClearNC v0.19 cycle optimization (`adaptive`, `rest_pocket`, or `thread_mill`) is active.
    let optimization_active = milling_uses_v019_cycle_optimization(input);
    let cycle_time = if leg_s > 0.0 && clr_s > 0.0 {
        let drift_pct = ((clr_s - leg_s).abs() / leg_s) * 100.0;
        let within_strict_limit = drift_pct <= tol.cycle_time_drift_pct_limit;
        let faster_with_verified_opt = !within_strict_limit
            && clr_s < leg_s
            && geometry_ok
            && sim_ok
            && optimization_active;
        if faster_with_verified_opt {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Warning,
                category: "cycle_time".into(),
                code: "cycle_time_faster_with_optimization".into(),
                message: format!(
                    "ClearNC is {:.1}% faster than legacy (legacy={:.2}s, clearnc={:.2}s) with v0.19 optimization active and geometry/sim verified",
                    drift_pct, leg_s, clr_s
                ),
            });
        } else if !within_strict_limit {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "cycle_time".into(),
                code: "cycle_time_drift_exceeded".into(),
                message: format!(
                    "Cycle time drift {:.1}% exceeds {:.1}% limit (legacy={:.2}s, clearnc={:.2}s)",
                    drift_pct, tol.cycle_time_drift_pct_limit, leg_s, clr_s
                ),
            });
        }
        Some(CycleTimeParity {
            legacy_seconds: round3(leg_s),
            clearnc_seconds: round3(clr_s),
            drift_pct: round3(drift_pct),
            within_limit: within_strict_limit || faster_with_verified_opt,
        })
    } else {
        None
    };

    let cycle_time_ok = cycle_time.as_ref().is_none_or(|c| c.within_limit);
    let overall_ok = parity_ok && cycle_time_ok && geometry_ok && sim_ok;

    ClearncGeomVerifyReport {
        flavor: "mill_3axis".into(),
        overall_ok,
        parity_ok,
        cycle_time_ok,
        geometry_ok,
        sim_ok,
        parity: ParitySummary {
            legacy_setup_count: legacy_setups.len(),
            clearnc_setup_count: clearnc_setups.len(),
            setup_count_match,
            legacy_tools: legacy_tools.into_iter().collect(),
            clearnc_tools: clearnc_tools.into_iter().collect(),
            tool_set_match,
            legacy_work_offsets: legacy_offsets,
            clearnc_work_offsets: clearnc_offsets,
            work_offset_match,
            max_axis_span_delta_mm: round3(max_axis_span_delta_mm),
            spindle_max_drift_pct: spindle_max_drift_pct.map(round3),
            feed_max_drift_pct: feed_max_drift_pct.map(round3),
            cycle_time,
        },
        geometry: GeometrySummary {
            envelope_iou: round3(worst_iou),
            mae_mm: round3(worst_mae_mm),
            max_overcut_mm: round3(worst_overcut_mm),
            max_undercut_mm: round3(worst_undercut_mm),
            overcut_area_ratio: round3(worst_overcut_ratio),
            undercut_area_ratio: round3(worst_undercut_ratio),
            double_offset_suspected,
            missed_holes_count: missed_holes_total,
            target_bounds_ok,
            sim_collision_count,
        },
        findings,
    }
}

// -------------------------------------------------------------------------------------------------
// Public Lathe G-code Replay & Verification
// -------------------------------------------------------------------------------------------------

/// Independently replay a Syntec 22TA / Fanuc CNC lathe NC program to extract modal cutting moves,
/// OD/ID classification, turret stations, work offsets, Dia/Z spans, thread/hole counts, and cycle time.
pub fn extract_lathe_nc_metrics(
    nc_text: &str,
    controller: &str,
    bar_dia_mm: f64,
    tool_roles_by_station: &BTreeMap<usize, String>,
) -> LatheNcMetrics {
    let (parse_ok, parse_error) = if crate::clearnc_verify::supports_legacy_lathe_interpreter(Some(controller)) {
        let dialect = if crate::clearnc_verify::resolve_controller_dialect(Some(controller), true)
            == clearnc::ControllerDialect::SyntecTurn
            || controller.eq_ignore_ascii_case("syntec_22ta")
        {
            Some("syntec_22ta_lathe")
        } else {
            None
        };
        match d2cnc_lathe_cam::nc_interpreter::parse_program(nc_text, dialect) {
            Ok(p) if !p.blocks.is_empty() => (true, None),
            Ok(_) => (false, Some("zero executable blocks".to_string())),
            Err(e) => (false, Some(e.to_string())),
        }
    } else if nc_text.trim().is_empty() {
        (false, Some("empty program".to_string()))
    } else {
        (true, None)
    };

    let mut cur_dia = bar_dia_mm + 20.0;
    let mut cur_z = 50.0_f64;
    let mut motion_mode = 0_i32; // 0=G00, 1=G01, 2=G02, 3=G03
    let mut css_mode = false; // G96=true, G97=false
    let mut feed_per_rev = true; // G99=true, G98=false
    let mut active_station: Option<usize> = None;
    let mut active_rpm = 1200.0_f64;
    let mut active_css = 150.0_f64;
    let mut g50_max_rpm: Option<f64> = None;
    let mut active_feed = 0.15_f64;

    let mut spindle_css_min: Option<f64> = None;
    let mut spindle_css_max: Option<f64> = None;
    let mut spindle_rpm_min: Option<f64> = None;
    let mut spindle_rpm_max: Option<f64> = None;
    let mut feed_min: Option<f64> = None;
    let mut feed_max: Option<f64> = None;

    let mut tools = BTreeSet::new();
    let mut work_offsets: Vec<String> = Vec::new();
    let mut current_setup_idx = 0usize;
    let mut seen_any_cut_in_setup = false;
    let mut per_setup_z_bounds: Vec<(f64, f64)> = vec![(f64::INFINITY, f64::NEG_INFINITY)];

    let mut cut_bounds = AxisBoundsLathe::empty();
    let mut turning_cut_bounds = AxisBoundsLathe::empty();
    let mut axial_hole_z_min: Option<f64> = None;
    let mut part_off_z: Option<f64> = None;
    let mut cut_segments = Vec::new();
    let mut thread_count = 0usize;
    let mut arc_move_count = 0usize;
    let mut axial_hole_count = 0usize;
    let mut cutting_s = 0.0_f64;
    let mut rapid_s = 0.0_f64;
    let mut tool_changes = 0usize;
    let mut g74_retract_mm = 1.0_f64;

    const LATHE_RAPID_MM_MIN: f64 = 12_000.0;
    const TURRET_INDEX_S: f64 = 2.0;

    for raw in nc_text.lines() {
        let stripped = strip_comments(raw);
        let upper = stripped.trim().to_ascii_uppercase();
        if upper.is_empty() || upper == "%" || upper.starts_with('O') {
            continue;
        }
        let words = parse_gcode_words(&upper);
        if words.is_empty() {
            continue;
        }

        let mut is_g28 = false;
        let mut is_g50 = false;
        let mut is_g76 = false;
        let mut is_g92 = false;
        let mut is_g32 = false;
        let mut is_g74 = false;
        let mut is_g75 = false;
        let mut is_g83 = false;
        let mut is_g84 = false;
        let mut is_m00 = false;

        for (letter, val) in &words {
            match *letter {
                'G' => {
                    let g = val.round() as i32;
                    match g {
                        0 => motion_mode = 0,
                        1 => motion_mode = 1,
                        2 => motion_mode = 2,
                        3 => motion_mode = 3,
                        28 => is_g28 = true,
                        32 => is_g32 = true,
                        50 => is_g50 = true,
                        54..=59 => {
                            let w = format!("G{g}");
                            if !work_offsets.contains(&w) {
                                if !work_offsets.is_empty() && seen_any_cut_in_setup {
                                    current_setup_idx += 1;
                                    per_setup_z_bounds.push((f64::INFINITY, f64::NEG_INFINITY));
                                    seen_any_cut_in_setup = false;
                                }
                                work_offsets.push(w);
                            }
                        }
                        74 => is_g74 = true,
                        75 => is_g75 = true,
                        76 => is_g76 = true,
                        83 => is_g83 = true,
                        84 => is_g84 = true,
                        92 => is_g92 = true,
                        96 => css_mode = true,
                        97 => css_mode = false,
                        98 => feed_per_rev = false,
                        99 => feed_per_rev = true,
                        _ => {}
                    }
                }
                'M' => {
                    if val.round() as i32 == 0 {
                        is_m00 = true;
                    }
                }
                'T' => {
                    let raw_t = val.round() as usize;
                    let station = if raw_t >= 100 { raw_t / 100 } else { raw_t };
                    if station > 0 {
                        if active_station != Some(station) {
                            tool_changes += 1;
                            active_station = Some(station);
                        }
                        tools.insert(station);
                    }
                }
                'S' => {
                    if *val > 0.0 {
                        if is_g50 {
                            g50_max_rpm = Some(g50_max_rpm.map_or(*val, |m| m.max(*val)));
                        } else if css_mode {
                            active_css = *val;
                            update_min_max(&mut spindle_css_min, &mut spindle_css_max, *val);
                        } else {
                            active_rpm = *val;
                            update_min_max(&mut spindle_rpm_min, &mut spindle_rpm_max, *val);
                        }
                    }
                }
                'F' => {
                    if *val > 0.0 {
                        active_feed = *val;
                        update_min_max(&mut feed_min, &mut feed_max, *val);
                    }
                }
                _ => {}
            }
        }

        if is_m00 && seen_any_cut_in_setup {
            // Op1 -> Op2 manual flip pause if next block doesn't also bump G55
            current_setup_idx += 1;
            per_setup_z_bounds.push((f64::INFINITY, f64::NEG_INFINITY));
            seen_any_cut_in_setup = false;
            continue;
        }
        if is_g28 || is_g50 {
            continue;
        }

        let role = active_station
            .and_then(|st| tool_roles_by_station.get(&st))
            .map(String::as_str)
            .unwrap_or("");
        let role_is_id = role.contains("id") || role.contains("bore") || role.contains("internal");
        let role_is_hole = role.contains("drill") || role.contains("ream") || role.contains("tap");
        let role_is_part_off =
            role.contains("part_off") || role.contains("partoff") || role.contains("cutoff");
        let role_is_groove = role.contains("groove");

        let next_dia = match (word_val(&words, 'X'), word_val(&words, 'U')) {
            (Some(x), _) => x,
            (None, Some(u)) => cur_dia + u,
            (None, None) => cur_dia,
        };
        let next_z = match (word_val(&words, 'Z'), word_val(&words, 'W')) {
            (Some(z), _) => z,
            (None, Some(w)) => cur_z + w,
            (None, None) => cur_z,
        };

        // Threading canned cycles (G76 second line with X/Z, G92 with X/Z, or G32)
        if (is_g76 || is_g92 || is_g32) && (word_val(&words, 'X').is_some() || word_val(&words, 'Z').is_some()) {
            thread_count += 1;
            let z0 = cur_z;
            let z1 = next_z;
            let d1 = next_dia.abs();
            cut_bounds.include(d1, z0);
            cut_bounds.include(d1, z1);
            turning_cut_bounds.include(d1, z0);
            turning_cut_bounds.include(d1, z1);
            record_setup_z(&mut per_setup_z_bounds, current_setup_idx, z0.min(z1), z0.max(z1));
            seen_any_cut_in_setup = true;
            cut_segments.push(LatheCutSegment {
                setup_idx: current_setup_idx,
                from_dia: d1,
                from_z: z0,
                to_dia: d1,
                to_z: z1,
                station: active_station,
                is_id: role_is_id,
                is_axial_hole: false,
                is_thread: true,
                is_arc: false,
                arc_cw: false,
                arc_r: None,
                arc_i: None,
                arc_k: None,
                is_part_off: false,
                is_groove: false,
            });
            let pass_len = (z1 - z0).abs();
            let passes = if is_g76 { 8.0 } else { 1.0 };
            let rpm = active_rpm.max(200.0);
            let f_mm_min = (active_feed * rpm).max(50.0);
            cutting_s += (pass_len * passes) / f_mm_min * 60.0;
            continue;
        }

        // Syntec 22TA two-block G74 first line: `G74 R<retract_mm>`
        if is_g74 && word_val(&words, 'Z').is_none() {
            if let Some(r) = word_val(&words, 'R').filter(|&v| v >= 0.0) {
                g74_retract_mm = r;
            }
            continue;
        }

        // Axial peck drill / rigid tap cycles (G74 / G83 / G84)
        if (is_g74 || is_g83 || is_g84) && word_val(&words, 'Z').is_some() {
            axial_hole_count += 1;
            let z0 = cur_z.min(1.0);
            let z1 = next_z;
            cut_bounds.include(0.0, z0);
            cut_bounds.include(0.0, z1);
            axial_hole_z_min = Some(axial_hole_z_min.map_or(z1.min(z0), |prev| prev.min(z1.min(z0))));
            record_setup_z(&mut per_setup_z_bounds, current_setup_idx, z0.min(z1), z0.max(z1));
            seen_any_cut_in_setup = true;
            cut_segments.push(LatheCutSegment {
                setup_idx: current_setup_idx,
                from_dia: 0.0,
                from_z: z0,
                to_dia: 0.0,
                to_z: z1,
                station: active_station,
                is_id: true,
                is_axial_hole: true,
                is_thread: false,
                is_arc: false,
                arc_cw: false,
                arc_r: None,
                arc_i: None,
                arc_k: None,
                is_part_off: false,
                is_groove: false,
            });
            let dist = (z1 - z0).abs();
            let f_mm_min = effective_lathe_feed_mm_min(
                active_feed,
                feed_per_rev,
                css_mode,
                active_css,
                active_rpm,
                g50_max_rpm,
                10.0,
            );
            if is_g84 {
                // Rigid tapping feeds both in and out at pitch*RPM
                cutting_s += (2.0 * dist) / f_mm_min * 60.0;
            } else {
                cutting_s += dist / f_mm_min * 60.0;
                // Account for peck chip-break retracts and final retract rapid
                let peck_mm = word_val(&words, 'Q')
                    .filter(|&q| q > 0.0)
                    .map(|q| if is_g74 && q >= 50.0 { q / 1000.0 } else { q })
                    .unwrap_or(dist.max(1.0));
                let n_pecks = (dist / peck_mm.max(0.5)).ceil().max(1.0);
                let retract_dist = (n_pecks - 1.0) * 2.0 * g74_retract_mm.max(0.5) + dist;
                rapid_s += retract_dist / LATHE_RAPID_MM_MIN * 60.0;
            }
            continue;
        }

        // Radial grooving cycle (G75)
        if is_g75 && (word_val(&words, 'X').is_some() || word_val(&words, 'Z').is_some()) {
            let d0 = cur_dia.abs();
            let d1 = next_dia.abs();
            let z0 = cur_z;
            let z1 = next_z;
            cut_bounds.include(d0.min(bar_dia_mm), z0);
            cut_bounds.include(d1, z1);
            turning_cut_bounds.include(d0.min(bar_dia_mm), z0);
            turning_cut_bounds.include(d1, z1);
            record_setup_z(&mut per_setup_z_bounds, current_setup_idx, z0.min(z1), z0.max(z1));
            seen_any_cut_in_setup = true;
            cut_segments.push(LatheCutSegment {
                setup_idx: current_setup_idx,
                from_dia: d0.min(bar_dia_mm),
                from_z: z0,
                to_dia: d1,
                to_z: z1,
                station: active_station,
                is_id: role_is_id,
                is_axial_hole: false,
                is_thread: false,
                is_arc: false,
                arc_cw: false,
                arc_r: None,
                arc_i: None,
                arc_k: None,
                is_part_off: false,
                is_groove: true,
            });
            let dist = hypot2((d1 - d0) * 0.5, z1 - z0);
            let f_mm_min = effective_lathe_feed_mm_min(
                active_feed,
                feed_per_rev,
                css_mode,
                active_css,
                active_rpm,
                g50_max_rpm,
                d1.max(5.0),
            );
            cutting_s += dist / f_mm_min * 60.0;
            continue;
        }

        if word_val(&words, 'X').is_none()
            && word_val(&words, 'U').is_none()
            && word_val(&words, 'Z').is_none()
            && word_val(&words, 'W').is_none()
        {
            continue;
        }

        let dr = (next_dia - cur_dia) * 0.5;
        let dz = next_z - cur_z;
        let dist = hypot2(dr, dz);

        if motion_mode == 0 {
            rapid_s += dist / LATHE_RAPID_MM_MIN * 60.0;
        } else if motion_mode == 1 || motion_mode == 2 || motion_mode == 3 {
            let is_arc = motion_mode == 2 || motion_mode == 3;
            if is_arc {
                arc_move_count += 1;
            }
            let avg_dia = (cur_dia.abs() + next_dia.abs()) * 0.5;
            let f_mm_min = effective_lathe_feed_mm_min(
                active_feed,
                feed_per_rev,
                css_mode,
                active_css,
                active_rpm,
                g50_max_rpm,
                avg_dia.max(5.0),
            );
            cutting_s += dist / f_mm_min * 60.0;

            // Count as stock-removing cut if inside bar envelope (+2mm clearance)
            let inside_stock_envelope = cur_dia.abs() <= bar_dia_mm + 4.0
                || next_dia.abs() <= bar_dia_mm + 4.0;
            if dist > 1e-5 && inside_stock_envelope {
                let d0 = cur_dia.abs();
                let d1 = next_dia.abs();
                let is_axial_hole =
                    role_is_hole || (d0 <= 0.5 && d1 <= 0.5 && (next_z - cur_z).abs() > 0.1);
                if is_axial_hole && next_z < cur_z {
                    axial_hole_count += 1;
                    axial_hole_z_min = Some(axial_hole_z_min.map_or(next_z, |prev| prev.min(next_z)));
                }
                if role_is_part_off && d1 <= 2.0 && (next_z - cur_z).abs() <= 0.2 {
                    part_off_z = Some(part_off_z.map_or(next_z, |prev| prev.min(next_z)));
                }
                if !role_is_part_off {
                    cut_bounds.include(d0.min(bar_dia_mm + 2.0), cur_z);
                    cut_bounds.include(d1.min(bar_dia_mm + 2.0), next_z);
                    if !is_axial_hole {
                        turning_cut_bounds.include(d0.min(bar_dia_mm + 2.0), cur_z);
                        turning_cut_bounds.include(d1.min(bar_dia_mm + 2.0), next_z);
                    }
                    record_setup_z(
                        &mut per_setup_z_bounds,
                        current_setup_idx,
                        cur_z.min(next_z),
                        cur_z.max(next_z),
                    );
                }
                seen_any_cut_in_setup = true;
                cut_segments.push(LatheCutSegment {
                    setup_idx: current_setup_idx,
                    from_dia: d0,
                    from_z: cur_z,
                    to_dia: d1,
                    to_z: next_z,
                    station: active_station,
                    is_id: role_is_id || is_axial_hole,
                    is_axial_hole,
                    is_thread: false,
                    is_arc,
                    arc_cw: motion_mode == 2,
                    arc_r: if is_arc { word_val(&words, 'R').map(f64::abs) } else { None },
                    arc_i: if is_arc { word_val(&words, 'I') } else { None },
                    arc_k: if is_arc { word_val(&words, 'K') } else { None },
                    is_part_off: role_is_part_off,
                    is_groove: role_is_groove && (next_z - cur_z).abs() <= 0.1,
                });
            }
        }

        cur_dia = next_dia;
        cur_z = next_z;
    }

    let active_setups: Vec<(f64, f64)> = per_setup_z_bounds
        .into_iter()
        .filter(|(lo, hi)| lo.is_finite() && hi.is_finite())
        .collect();
    let setup_count = active_setups.len().max(work_offsets.len()).max(if cut_segments.is_empty() { 0 } else { 1 });
    let estimated_total_seconds = cutting_s + rapid_s + (tool_changes as f64) * TURRET_INDEX_S;

    LatheNcMetrics {
        parse_ok,
        parse_error,
        setup_count,
        tools,
        work_offsets,
        cut_bounds: cut_bounds.is_valid().then_some(cut_bounds),
        turning_cut_bounds: turning_cut_bounds.is_valid().then_some(turning_cut_bounds),
        axial_hole_z_min,
        part_off_z,
        per_setup_z_spans: active_setups,
        spindle_css_min,
        spindle_css_max,
        spindle_rpm_min,
        spindle_rpm_max,
        g50_max_rpm,
        feed_min,
        feed_max,
        cutting_seconds: round3(cutting_s),
        rapid_seconds: round3(rapid_s),
        estimated_total_seconds: round3(estimated_total_seconds),
        cut_segments,
        thread_count,
        arc_move_count,
        axial_hole_count,
    }
}

/// Run full Stage 2 parameter, cycle-time, and axisymmetric radial-profile material-removal
/// verification for a CNC Lathe part (ClearNC vs Legacy Syntec NC + target `section_profile`).
pub fn verify_lathe_parity_and_geometry(
    input: &LatheGeomVerifyInput,
    tol: &GeomVerifyTolerances,
) -> ClearncGeomVerifyReport {
    let mut findings: Vec<GeomVerifyFinding> = Vec::new();

    let leg = extract_lathe_nc_metrics(
        &input.legacy_nc,
        &input.controller,
        input.bar_dia_mm,
        &input.tool_roles_by_station,
    );
    let clr = extract_lathe_nc_metrics(
        &input.clearnc_nc,
        &input.controller,
        input.bar_dia_mm,
        &input.tool_roles_by_station,
    );

    if !clr.parse_ok {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "parity".into(),
            code: "clearnc_lathe_nc_parse_error".into(),
            message: format!(
                "ClearNC lathe NC failed nc_interpreter: {}",
                clr.parse_error.as_deref().unwrap_or("unknown")
            ),
        });
    }

    // 1. Setup count parity
    let expected_setups = input.expected_setup_count.max(leg.setup_count).max(1);
    let setup_count_match = clr.setup_count == expected_setups;
    if !setup_count_match {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "parity".into(),
            code: "lathe_setup_count_mismatch".into(),
            message: format!(
                "Lathe setup count mismatch: expected/legacy={}, clearnc={}",
                expected_setups, clr.setup_count
            ),
        });
    }

    // 2. Tool station parity
    let tool_set_match = leg.tools == clr.tools || leg.tools.is_empty();
    if !tool_set_match {
        let missing: Vec<usize> = leg.tools.difference(&clr.tools).copied().collect();
        let extra: Vec<usize> = clr.tools.difference(&leg.tools).copied().collect();
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "parity".into(),
            code: "lathe_tool_station_mismatch".into(),
            message: format!(
                "Turret stations differ: legacy={:?}, clearnc={:?}, missing={missing:?}, extra={extra:?}",
                leg.tools, clr.tools
            ),
        });
    }

    // 3. Work offset parity
    let work_offset_match = leg.work_offsets == clr.work_offsets || leg.work_offsets.is_empty();
    if !work_offset_match {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Warning,
            category: "parity".into(),
            code: "lathe_work_offset_mismatch".into(),
            message: format!(
                "Lathe work offsets differ: legacy={:?}, clearnc={:?}",
                leg.work_offsets, clr.work_offsets
            ),
        });
    }

    // 4. Spindle CSS / RPM & feed parity
    let spindle_max_drift_pct = rel_drift_pct(
        leg.spindle_css_max.or(leg.spindle_rpm_max),
        clr.spindle_css_max.or(clr.spindle_rpm_max),
    );
    if let Some(drift) = spindle_max_drift_pct {
        if drift > tol.spindle_feed_drift_pct_limit {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Warning,
                category: "parity".into(),
                code: "lathe_spindle_drift".into(),
                message: format!("Lathe spindle speed range drift {:.1}%", drift),
            });
        }
    }
    let feed_max_drift_pct = rel_drift_pct(leg.feed_max, clr.feed_max);
    if let Some(drift) = feed_max_drift_pct {
        if drift > tol.spindle_feed_drift_pct_limit {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Warning,
                category: "parity".into(),
                code: "lathe_feed_drift".into(),
                message: format!(
                    "Lathe feed range drift {:.1}% (legacy={:.3}, clearnc={:.3})",
                    drift,
                    leg.feed_max.unwrap_or(0.0),
                    clr.feed_max.unwrap_or(0.0)
                ),
            });
        }
    }

    // 5. Cycle time parity (apples-to-apples replayed cutting+rapid+turret-index motion time;
    // falls back to planner estimates only when NC replay time is zero, mirroring milling parity).
    //
    // Unlike milling (where both engines execute the same pocket/contour geometry), legacy
    // `d2o-lathe-engine` uses a 75-deg MCBNR roughing holder that cannot reach close to shoulders
    // and compensates with dozens of 0.5mm-DOC finishing-insert rest-roughing passes plus G01
    // feed-rate retracts, whereas ClearNC roughs cleanly with CNMG at Sandvik `doc` and G00
    // retracts. Consequently ClearNC is legitimately 1.3x-3.8x faster at IDENTICAL cutting speeds,
    // feeds, and finished geometry.
    //
    // Fail-closed rule:
    // - ClearNC SLOWER than legacy by `> cycle_time_drift_pct_limit` (10%) => ALWAYS Error.
    // - ClearNC FASTER than legacy by `> cycle_time_drift_pct_limit`: allowed ONLY when
    //   (a) spindle CSS/RPM and feedrate match within strict cutting-parameter parity (`<= 15%`),
    //   (b) `clr.feed_min` does not overfeed legacy (`<= 1.15 * leg.feed_min`), and
    //   (c) ClearNC still performs plausible real cutting (`clr_s >= 0.20 * leg_s`, `cutting_s > 0`).
    //   Otherwise => Error (`lathe_cycle_time_drift_exceeded`).
    let leg_s = if leg.estimated_total_seconds > 0.0 {
        leg.estimated_total_seconds
    } else {
        input.legacy_estimated_seconds.unwrap_or(0.0)
    };
    let clr_s = if clr.estimated_total_seconds > 0.0 {
        clr.estimated_total_seconds
    } else {
        input.clearnc_estimated_seconds.unwrap_or(0.0)
    };
    let cycle_time = if leg_s > 0.0 && clr_s > 0.0 {
        let drift_pct = ((clr_s - leg_s).abs() / leg_s) * 100.0;
        let slower_pct = ((clr_s - leg_s) / leg_s) * 100.0;
        let param_tol = tol.spindle_feed_drift_pct_limit.min(15.0);
        let css_ok = rel_drift_pct(leg.spindle_css_max, clr.spindle_css_max)
            .is_none_or(|d| d <= param_tol);
        let rpm_ok = rel_drift_pct(leg.spindle_rpm_max, clr.spindle_rpm_max)
            .is_none_or(|d| d <= param_tol);
        let spindle_ok = spindle_max_drift_pct.is_none_or(|d| d <= param_tol) && css_ok && rpm_ok;
        let feed_max_ok = feed_max_drift_pct.is_none_or(|d| d <= param_tol);
        let feed_min_not_overfed = match (leg.feed_min, clr.feed_min) {
            (Some(lf), Some(cf)) if lf > 1e-6 => cf <= lf * (1.0 + param_tol / 100.0),
            _ => true,
        };
        let plausible_cutting = clr_s >= leg_s * 0.20
            && (clr.cutting_seconds > 0.0 || leg.cutting_seconds <= 0.0);

        let within_symmetric = drift_pct <= tol.cycle_time_drift_pct_limit;
        let valid_faster_roughing = clr_s < leg_s
            && spindle_ok
            && feed_max_ok
            && feed_min_not_overfed
            && plausible_cutting;
        let within_limit = within_symmetric || valid_faster_roughing;

        if !within_limit {
            let detail = if slower_pct > tol.cycle_time_drift_pct_limit {
                format!(
                    "Lathe cycle time slower by {:.1}% (exceeds {:.1}% limit; legacy={:.2}s, clearnc={:.2}s)",
                    slower_pct, tol.cycle_time_drift_pct_limit, leg_s, clr_s
                )
            } else if !spindle_ok || !feed_max_ok || !feed_min_not_overfed {
                format!(
                    "Lathe cycle time drift {:.1}% exceeds {:.1}% limit with mismatched cutting speeds/feeds (legacy={:.2}s, clearnc={:.2}s)",
                    drift_pct, tol.cycle_time_drift_pct_limit, leg_s, clr_s
                )
            } else {
                format!(
                    "Lathe cycle time drift {:.1}% exceeds {:.1}% limit and falls below plausible machining floor (legacy={:.2}s, clearnc={:.2}s)",
                    drift_pct, tol.cycle_time_drift_pct_limit, leg_s, clr_s
                )
            };
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "cycle_time".into(),
                code: "lathe_cycle_time_drift_exceeded".into(),
                message: detail,
            });
        } else if !within_symmetric {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Warning,
                category: "cycle_time".into(),
                code: "lathe_cycle_time_faster_than_legacy".into(),
                message: format!(
                    "ClearNC lathe cycle is {:.1}% faster than legacy at matched cutting speeds/feeds (legacy={:.2}s, clearnc={:.2}s)",
                    drift_pct, leg_s, clr_s
                ),
            });
        }
        Some(CycleTimeParity {
            legacy_seconds: round3(leg_s),
            clearnc_seconds: round3(clr_s),
            drift_pct: round3(drift_pct),
            within_limit,
        })
    } else {
        None
    };

    // 6. Axis-span parity (Dia / Z over finished part region Z <= 0, excluding air/face-allowance
    // lead-ins; compare turned/bored Z span separately from through-drill breakthrough depth so
    // chuck-jaw safety clamping of through-drill breakthrough does not mask or falsify turning Z).
    let mut max_axis_span_delta_mm = 0.0_f64;
    let leg_z_bounds = leg.turning_cut_bounds.as_ref().or(leg.cut_bounds.as_ref());
    let clr_z_bounds = clr.turning_cut_bounds.as_ref().or(clr.cut_bounds.as_ref());
    if let (Some(lb), Some(cb)) = (leg_z_bounds, clr_z_bounds) {
        let d_dia_min = (lb.dia_min - cb.dia_min).abs();
        let d_dia_max = (lb.dia_max - cb.dia_max).abs();
        let lb_z_front = lb.z_max.min(0.0);
        let cb_z_front = cb.z_max.min(0.0);
        let d_z_min = (lb.z_min - cb.z_min).abs();
        let d_z_max = (lb_z_front - cb_z_front).abs();
        max_axis_span_delta_mm = d_dia_min.max(d_dia_max).max(d_z_min).max(d_z_max);
        if d_z_min > tol.lathe_z_tol_mm || d_z_max > tol.lathe_z_tol_mm {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "lathe_z_span_mismatch".into(),
                message: format!(
                    "Lathe Z cut span differs (legacy Z[{:.2},{:.2}] vs clearnc Z[{:.2},{:.2}])",
                    lb.z_min, lb_z_front, cb.z_min, cb_z_front
                ),
            });
        }
        if d_dia_min > tol.lathe_radial_undercut_tol_mm * 2.0 + 0.5 {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "lathe_dia_span_mismatch".into(),
                message: format!(
                    "Lathe min cut diameter differs (legacy Ø{:.2} vs clearnc Ø{:.2})",
                    lb.dia_min, cb.dia_min
                ),
            });
        }
    }

    // 6a. Axial hole depth parity: strict `lathe_z_tol_mm` for blind holes; for through-holes
    // breaking past the finished part back face, verify ClearNC also breaks cleanly past the part
    // back face (allowing chuck-jaw clearance clamping in the sacrificial stub zone).
    if let (Some(leg_hz), Some(clr_hz)) = (leg.axial_hole_z_min, clr.axial_hole_z_min) {
        let part_z_min = input
            .target_outside_profile
            .iter()
            .chain(input.target_inside_profile.iter())
            .map(|s| s.z_from_mm.min(s.z_to_mm))
            .fold(f64::INFINITY, f64::min);
        let is_through_breakthrough =
            part_z_min.is_finite() && leg_hz < part_z_min - 0.5;
        let hole_z_ok = if is_through_breakthrough {
            clr_hz <= part_z_min - 0.5 && (leg_hz - clr_hz).abs() <= 5.0
        } else {
            (leg_hz - clr_hz).abs() <= tol.lathe_z_tol_mm
        };
        if !hole_z_ok {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "lathe_z_span_mismatch".into(),
                message: format!(
                    "Lathe axial hole depth differs (legacy Z={leg_hz:.2} vs clearnc Z={clr_hz:.2})"
                ),
            });
        }
    }

    // 6b. Explicit part-off presence & Z alignment check.
    // Legacy D2O references the back (-Z) corner of the parting blade (`Z = -L - blade_width`),
    // whereas ClearNC references the front (+Z) edge (`Z = -L`) and extends the blade in `-Z`.
    // Both separate the identical finished part length `L` when `clr_po - leg_po` is in
    // `[-tol.lathe_z_tol_mm, 4.0 + tol.lathe_z_tol_mm]` and `clr_po` never cuts into the part.
    if let Some(leg_po) = leg.part_off_z {
        match clr.part_off_z {
            None => {
                findings.push(GeomVerifyFinding {
                    severity: FindingSeverity::Error,
                    category: "geometry".into(),
                    code: "lathe_missing_part_off".into(),
                    message: format!(
                        "Legacy NC parts off at Z={leg_po:.2}, but ClearNC emitted no part-off cut"
                    ),
                });
            }
            Some(clr_po) => {
                let target_z_min = input
                    .target_outside_profile
                    .iter()
                    .map(|s| s.z_from_mm.min(s.z_to_mm))
                    .fold(f64::INFINITY, f64::min);
                let cuts_into_part =
                    target_z_min.is_finite() && clr_po > target_z_min + tol.lathe_z_tol_mm;
                let blade_delta = clr_po - leg_po;
                let outside_blade_window =
                    blade_delta < -tol.lathe_z_tol_mm || blade_delta > 4.0 + tol.lathe_z_tol_mm;
                if cuts_into_part || outside_blade_window {
                    findings.push(GeomVerifyFinding {
                        severity: FindingSeverity::Error,
                        category: "geometry".into(),
                        code: "lathe_part_off_z_mismatch".into(),
                        message: format!(
                            "Part-off Z mismatch: legacy Z={leg_po:.2} vs clearnc Z={clr_po:.2}"
                        ),
                    });
                }
            }
        }
    }

    // 7. Axisymmetric radial profile material-removal equivalence (ClearNC vs Legacy AND vs Target)
    let prof_cmp = compare_lathe_profiles(
        &leg,
        &clr,
        input.bar_dia_mm,
        input.bar_length_mm,
        &input.tool_nose_radii_by_station,
        &input.target_outside_profile,
        &input.target_inside_profile,
        tol,
    );

    if prof_cmp.max_gouge_mm > tol.lathe_radial_gouge_tol_mm {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "lathe_radial_overcut_gouge".into(),
            message: format!(
                "ClearNC lathe profile gouges target/legacy by max {:.3} mm radial ({:.1}% of axial length)",
                prof_cmp.max_gouge_mm,
                prof_cmp.overcut_ratio * 100.0
            ),
        });
    }
    if prof_cmp.max_undercut_mm > tol.lathe_radial_undercut_tol_mm
        && prof_cmp.undercut_ratio > 0.05
    {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "lathe_radial_undercut_missed_feature".into(),
            message: format!(
                "ClearNC lathe profile leaves uncut stock up to {:.3} mm radial across {:.1}% of axial length",
                prof_cmp.max_undercut_mm,
                prof_cmp.undercut_ratio * 100.0
            ),
        });
    }

    // 8. Feature-level lathe checks: threading, axial holes, curved profiles, Op1/Op2 isolation
    if leg.thread_count > 0 && clr.thread_count == 0 {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "lathe_missing_thread_cycle".into(),
            message: format!(
                "Legacy NC emits {} threading block(s), but ClearNC emitted 0",
                leg.thread_count
            ),
        });
    }
    let missed_holes_count = if leg.axial_hole_count > 0 && clr.axial_hole_count == 0 {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "lathe_missing_axial_hole".into(),
            message: format!(
                "Legacy NC has {} axial drill/hole cycle(s), but ClearNC emitted 0",
                leg.axial_hole_count
            ),
        });
        leg.axial_hole_count
    } else {
        0
    };

    let target_has_curves = input
        .target_outside_profile
        .iter()
        .chain(input.target_inside_profile.iter())
        .any(|s| s.is_curved);
    if target_has_curves && clr.arc_move_count == 0 {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "lathe_curved_profile_flattened".into(),
            message: "Target section_profile contains curved arc/fillet segments, but ClearNC emitted zero G02/G03 arc moves".into(),
        });
    }

    // Op1 / Op2 unsplit profile duplication check
    if clr.per_setup_z_spans.len() >= 2 {
        let (lo0, hi0) = clr.per_setup_z_spans[0];
        let (lo1, hi1) = clr.per_setup_z_spans[1];
        let span0 = (hi0 - lo0).abs();
        let span1 = (hi1 - lo1).abs();
        if span0 > 5.0
            && span1 > 5.0
            && (lo0 - lo1).abs() < 0.5
            && (hi0 - hi1).abs() < 0.5
        {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "lathe_op1_op2_unsplit_profile".into(),
                message: format!(
                    "Multi-setup Op1 Z[{lo0:.2},{hi0:.2}] and Op2 Z[{lo1:.2},{hi1:.2}] cut identical unsplit Z range"
                ),
            });
        }
    }

    // 9. ClearNC Simulator cross-check
    let (sim_ok, sim_collision_count) = inspect_clearnc_simulation(input.clearnc_simulation.as_ref(), &mut findings);

    let has_parity_err = findings
        .iter()
        .any(|f| f.severity == FindingSeverity::Error && f.category == "parity");
    let cycle_time_ok = cycle_time.as_ref().is_none_or(|c| c.within_limit);
    let has_geom_err = findings
        .iter()
        .any(|f| f.severity == FindingSeverity::Error && f.category == "geometry");

    let parity_ok = !has_parity_err && setup_count_match && tool_set_match;
    let target_bounds_ok = prof_cmp.max_target_gouge_mm <= tol.lathe_radial_gouge_tol_mm;
    let geometry_ok = !has_geom_err && target_bounds_ok && missed_holes_count == 0;
    let overall_ok = parity_ok && cycle_time_ok && geometry_ok && sim_ok;

    ClearncGeomVerifyReport {
        flavor: "lathe".into(),
        overall_ok,
        parity_ok,
        cycle_time_ok,
        geometry_ok,
        sim_ok,
        parity: ParitySummary {
            legacy_setup_count: leg.setup_count,
            clearnc_setup_count: clr.setup_count,
            setup_count_match,
            legacy_tools: leg.tools.into_iter().collect(),
            clearnc_tools: clr.tools.into_iter().collect(),
            tool_set_match,
            legacy_work_offsets: leg.work_offsets,
            clearnc_work_offsets: clr.work_offsets,
            work_offset_match,
            max_axis_span_delta_mm: round3(max_axis_span_delta_mm),
            spindle_max_drift_pct: spindle_max_drift_pct.map(round3),
            feed_max_drift_pct: feed_max_drift_pct.map(round3),
            cycle_time,
        },
        geometry: GeometrySummary {
            envelope_iou: round3(prof_cmp.axial_iou),
            mae_mm: round3(prof_cmp.mae_mm),
            max_overcut_mm: round3(prof_cmp.max_gouge_mm),
            max_undercut_mm: round3(prof_cmp.max_undercut_mm),
            overcut_area_ratio: round3(prof_cmp.overcut_ratio),
            undercut_area_ratio: round3(prof_cmp.undercut_ratio),
            double_offset_suspected: false,
            missed_holes_count,
            target_bounds_ok,
            sim_collision_count,
        },
        findings,
    }
}

// -------------------------------------------------------------------------------------------------
// Internal 2.5D Milling Heightmap Comparator
// -------------------------------------------------------------------------------------------------

struct HeightmapComparison {
    iou: f64,
    mae_mm: f64,
    max_overcut_mm: f64,
    max_undercut_mm: f64,
    overcut_area_ratio: f64,
    undercut_area_ratio: f64,
}

fn resolve_milling_stock_xy_footprint(
    stock_size_mm: Option<[f64; 3]>,
    leg: &MillingSetupMetrics,
    target_part_bounds: Option<&AxisBounds3D>,
) -> Option<(f64, f64, f64, f64)> {
    let [sx, sy, _] = stock_size_mm?;
    if !sx.is_finite() || !sy.is_finite() || sx <= 0.0 || sy <= 0.0 {
        return None;
    }
    let hx = sx * 0.5;
    let hy = sy * 0.5;
    let corner_zeroed = target_part_bounds.is_none()
        && leg.cut_bounds.as_ref().is_some_and(|lb| {
            lb.x_min >= -0.5 && lb.x_max > hx + 1.0 && lb.y_min >= -0.5 && lb.y_max > hy + 1.0
        });
    if corner_zeroed {
        Some((0.0, sx, 0.0, sy))
    } else {
        Some((-hx, hx, -hy, hy))
    }
}

fn compare_milling_heightmaps(
    leg: &MillingSetupMetrics,
    clr: &MillingSetupMetrics,
    tool_diameters: &BTreeMap<usize, f64>,
    fallback_dia: f64,
    stock_size_mm: Option<[f64; 3]>,
    stock_xy: Option<(f64, f64, f64, f64)>,
    tol: &GeomVerifyTolerances,
) -> HeightmapComparison {
    let mut b = AxisBounds3D::empty();
    if let Some(lb) = &leg.cut_bounds {
        b.include([lb.x_min, lb.y_min, lb.z_min]);
        b.include([lb.x_max, lb.y_max, lb.z_max]);
    }
    if let Some(cb) = &clr.cut_bounds {
        b.include([cb.x_min, cb.y_min, cb.z_min]);
        b.include([cb.x_max, cb.y_max, cb.z_max]);
    }
    if let Some([sx, sy, sz]) = stock_size_mm {
        if sx > 0.0 && sy > 0.0 {
            let (sx0, sx1, sy0, sy1) = stock_xy.unwrap_or((-sx * 0.5, sx * 0.5, -sy * 0.5, sy * 0.5));
            b.include([sx0, sy0, -sz.abs()]);
            b.include([sx1, sy1, 0.0]);
        }
    }
    if !b.is_valid() {
        return HeightmapComparison {
            iou: if leg.cut_segments.is_empty() && clr.cut_segments.is_empty() { 1.0 } else { 0.0 },
            mae_mm: 0.0,
            max_overcut_mm: 0.0,
            max_undercut_mm: 0.0,
            overcut_area_ratio: 0.0,
            undercut_area_ratio: 0.0,
        };
    }

    // When the raw stock XY footprint is known, restrict material-removal evaluation to the
    // physical stock block so air-only lead-ins, lead-outs, and face-mill overhangs strictly
    // outside raw stock cannot produce false gouges in thin air (while giving higher spatial
    // resolution across the real part & stock).
    let (x0, x1, y0, y1) = if let Some((sx0, sx1, sy0, sy1)) = stock_xy {
        (sx0, sx1, sy0, sy1)
    } else {
        let max_rad = tool_diameters
            .values()
            .copied()
            .fold(fallback_dia, f64::max)
            * 0.5;
        let pad = max_rad + 2.0;
        (b.x_min - pad, b.x_max + pad, b.y_min - pad, b.y_max + pad)
    };
    let nx = tol.mill_grid_cells.clamp(32, 256);
    let ny = tol.mill_grid_cells.clamp(32, 256);
    let dx = ((x1 - x0) / nx as f64).max(1e-3);
    let dy = ((y1 - y0) / ny as f64).max(1e-3);

    // Stock top Z = 0.0 (or higher if cutting moves start slightly above 0)
    let z_top = b.z_max.max(0.0).min(2.0);
    let mut leg_z = vec![z_top; nx * ny];
    let mut clr_z = vec![z_top; nx * ny];

    carve_milling_grid(leg, &mut leg_z, nx, ny, x0, y0, dx, dy, tool_diameters, fallback_dia);
    carve_milling_grid(clr, &mut clr_z, nx, ny, x0, y0, dx, dy, tool_diameters, fallback_dia);

    let cut_eps = 0.05;
    let mut inter_cells = 0usize;
    let mut union_cells = 0usize;
    let mut leg_cut_cells = 0usize;
    let mut overcut_cells = 0usize;
    let mut undercut_cells = 0usize;
    let mut sum_abs_err = 0.0_f64;
    let mut max_overcut = 0.0_f64;
    let mut max_undercut = 0.0_f64;

    for idx in 0..(nx * ny) {
        let lz = leg_z[idx];
        let cz = clr_z[idx];
        let l_cut = lz < z_top - cut_eps;
        let c_cut = cz < z_top - cut_eps;
        if l_cut {
            leg_cut_cells += 1;
        }
        if l_cut || c_cut {
            union_cells += 1;
            if l_cut && c_cut {
                inter_cells += 1;
            }
            let diff = lz - cz; // positive => ClearNC cut DEEPER (overcut); negative => undercut
            sum_abs_err += diff.abs();
            if diff > tol.mill_z_overcut_tol_mm {
                overcut_cells += 1;
                max_overcut = max_overcut.max(diff);
            } else if -diff > tol.mill_z_undercut_tol_mm && l_cut {
                undercut_cells += 1;
                max_undercut = max_undercut.max(-diff);
            }
        }
    }

    let iou = if union_cells > 0 {
        inter_cells as f64 / union_cells as f64
    } else {
        1.0
    };
    let mae_mm = if union_cells > 0 {
        sum_abs_err / union_cells as f64
    } else {
        0.0
    };
    let denom = union_cells.max(1) as f64;
    let leg_denom = leg_cut_cells.max(1) as f64;

    HeightmapComparison {
        iou,
        mae_mm,
        max_overcut_mm: max_overcut,
        max_undercut_mm: max_undercut,
        overcut_area_ratio: overcut_cells as f64 / denom,
        undercut_area_ratio: undercut_cells as f64 / leg_denom,
    }
}

#[allow(clippy::too_many_arguments)]
fn carve_milling_grid(
    setup: &MillingSetupMetrics,
    grid: &mut [f64],
    nx: usize,
    ny: usize,
    x0: f64,
    y0: f64,
    dx: f64,
    dy: f64,
    tool_diameters: &BTreeMap<usize, f64>,
    fallback_dia: f64,
) {
    for seg in &setup.cut_segments {
        let dia = seg
            .tool_number
            .and_then(|t| tool_diameters.get(&t).copied())
            .filter(|&d| d > 0.0)
            .unwrap_or(fallback_dia);
        let r = dia * 0.5;
        let r2 = r * r;

        let min_x = seg.from[0].min(seg.to[0]) - r;
        let max_x = seg.from[0].max(seg.to[0]) + r;
        let min_y = seg.from[1].min(seg.to[1]) - r;
        let max_y = seg.from[1].max(seg.to[1]) + r;

        let ix0 = (((min_x - x0) / dx).floor() as isize).clamp(0, nx as isize - 1) as usize;
        let ix1 = (((max_x - x0) / dx).ceil() as isize).clamp(0, nx as isize - 1) as usize;
        let iy0 = (((min_y - y0) / dy).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let iy1 = (((max_y - y0) / dy).ceil() as isize).clamp(0, ny as isize - 1) as usize;

        let vx = seg.to[0] - seg.from[0];
        let vy = seg.to[1] - seg.from[1];
        let seg_len2 = vx * vx + vy * vy;

        for iy in iy0..=iy1 {
            let cy = y0 + (iy as f64 + 0.5) * dy;
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let cx = x0 + (ix as f64 + 0.5) * dx;
                let t = if seg_len2 > 1e-10 {
                    (((cx - seg.from[0]) * vx + (cy - seg.from[1]) * vy) / seg_len2).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let px = seg.from[0] + t * vx;
                let py = seg.from[1] + t * vy;
                let d2 = (cx - px) * (cx - px) + (cy - py) * (cy - py);
                if d2 <= r2 {
                    let z_cut = if seg_len2 > 1e-10 {
                        seg.from[2] + t * (seg.to[2] - seg.from[2])
                    } else {
                        seg.from[2].min(seg.to[2])
                    };
                    let cell = &mut grid[row + ix];
                    if z_cut < *cell {
                        *cell = z_cut;
                    }
                }
            }
        }
    }
}

fn dominant_tool_dia(
    setup: &MillingSetupMetrics,
    tool_diameters: &BTreeMap<usize, f64>,
    fallback_dia: f64,
) -> f64 {
    let mut counts: BTreeMap<usize, usize> = BTreeMap::new();
    for seg in &setup.cut_segments {
        if let Some(t) = seg.tool_number {
            *counts.entry(t).or_default() += 1;
        }
    }
    counts
        .into_iter()
        .max_by_key(|(_, c)| *c)
        .and_then(|(t, _)| tool_diameters.get(&t).copied())
        .filter(|&d| d > 0.0)
        .unwrap_or(fallback_dia)
}

fn count_missed_milling_holes(
    leg: &MillingSetupMetrics,
    clr: &MillingSetupMetrics,
    tol: &GeomVerifyTolerances,
) -> usize {
    let mut missed = 0usize;
    for lh in &leg.holes {
        let matched_cycle = clr.holes.iter().any(|ch| {
            hypot2(ch.x - lh.x, ch.y - lh.y) <= tol.mill_hole_pos_tol_mm
                && (ch.z_bottom - lh.z_bottom).abs() <= tol.mill_hole_depth_tol_mm
        });
        if matched_cycle {
            continue;
        }
        // Also allow expanded G01 vertical plunge / helical interpolation at the same XY & depth
        let matched_plunge = clr.cut_segments.iter().any(|seg| {
            hypot2(seg.to[0] - lh.x, seg.to[1] - lh.y) <= tol.mill_hole_pos_tol_mm + 0.25
                && (seg.to[2] - lh.z_bottom).abs() <= tol.mill_hole_depth_tol_mm
        });
        if !matched_plunge {
            missed += 1;
        }
    }
    missed
}

// -------------------------------------------------------------------------------------------------
// Internal Lathe Axisymmetric Radial Profile Comparator
// -------------------------------------------------------------------------------------------------

struct LatheProfileComparison {
    axial_iou: f64,
    mae_mm: f64,
    max_gouge_mm: f64,
    max_target_gouge_mm: f64,
    max_undercut_mm: f64,
    overcut_ratio: f64,
    undercut_ratio: f64,
}

#[allow(clippy::too_many_arguments)]
fn compare_lathe_profiles(
    leg: &LatheNcMetrics,
    clr: &LatheNcMetrics,
    bar_dia_mm: f64,
    bar_length_mm: f64,
    station_nose_radii: &BTreeMap<usize, f64>,
    target_outside: &[LatheTargetSegment],
    target_inside: &[LatheTargetSegment],
    tol: &GeomVerifyTolerances,
) -> LatheProfileComparison {
    let bar_rad = (bar_dia_mm * 0.5).max(1.0);
    let mut z_lo = -bar_length_mm.abs().max(20.0);
    // Finished workpiece axial domain is `[z_lo, 0.0]`:
    // - Material at `Z > 0.0` is sacrificial face-allowance stock and air lead-in space
    //   (already faced off to `Z = 0.0`).
    // - When the part is parted off at `part_off_z` (verified separately in Section 6b),
    //   material strictly behind `part_off_z` is the sacrificial bar stub / parting kerf
    //   left in the chuck, so we restrict profile comparison to the finished parted-off body
    //   `[part_off_z, 0.0]` (never letting overtravel into the kerf create false gouges).
    let z_hi = 0.0_f64;

    if let Some(lb) = leg.turning_cut_bounds.as_ref().or(leg.cut_bounds.as_ref()) {
        z_lo = z_lo.min(lb.z_min);
    }
    if let Some(cb) = clr.turning_cut_bounds.as_ref().or(clr.cut_bounds.as_ref()) {
        z_lo = z_lo.min(cb.z_min);
    }
    let target_z_min = target_outside
        .iter()
        .chain(target_inside.iter())
        .map(|s| s.z_from_mm.min(s.z_to_mm))
        .fold(f64::INFINITY, f64::min);
    if target_z_min.is_finite() {
        z_lo = z_lo.min(target_z_min);
    }
    if let Some(clr_po) = clr.part_off_z {
        if leg.part_off_z.is_some()
            && (!target_z_min.is_finite() || clr_po <= target_z_min + tol.lathe_z_tol_mm)
        {
            z_lo = z_lo.max(clr_po);
        }
    }

    let bin = tol.lathe_bin_mm.max(0.1);
    let span = (z_hi - z_lo).max(1.0);
    let n_bins = ((span / bin).ceil() as usize).clamp(32, 4000);
    let dz = span / n_bins as f64;

    let mut leg_od = vec![bar_rad; n_bins];
    let mut clr_od = vec![bar_rad; n_bins];
    let mut leg_id = vec![0.0_f64; n_bins];
    let mut clr_id = vec![0.0_f64; n_bins];

    // Optional target OD/ID profile per bin
    let mut tgt_od: Vec<Option<f64>> = vec![None; n_bins];
    let mut tgt_id: Vec<Option<f64>> = vec![None; n_bins];
    rasterize_lathe_target(target_outside, &mut tgt_od, z_lo, dz);
    rasterize_lathe_target(target_inside, &mut tgt_id, z_lo, dz);

    // Legacy `d2o-lathe-engine` references grooving blades at the `-Z` back corner (`[z, z + w]`),
    // whereas ClearNC references grooving blades at the `+Z` front corner (`[z - w, z]`).
    carve_lathe_bins(
        &leg.cut_segments,
        &mut leg_od,
        &mut leg_id,
        z_lo,
        z_hi,
        dz,
        bar_rad,
        true,
        station_nose_radii,
        target_outside,
        target_inside,
    );
    carve_lathe_bins(
        &clr.cut_segments,
        &mut clr_od,
        &mut clr_id,
        z_lo,
        z_hi,
        dz,
        bar_rad,
        false,
        station_nose_radii,
        target_outside,
        target_inside,
    );

    let eps = 0.05;
    let mut inter_bins = 0usize;
    let mut union_bins = 0usize;
    let mut overcut_bins = 0usize;
    let mut undercut_bins = 0usize;
    let mut sum_err = 0.0_f64;
    let mut max_gouge = 0.0_f64;
    let mut max_target_gouge = 0.0_f64;
    let mut max_undercut = 0.0_f64;

    // Allow a small ±0.45mm axial nose-radius neighborhood when comparing ClearNC against Legacy
    // at sharp Z-step / front-face corners (a standard R0.4mm turning insert's circular nose
    // tangent point is axially offset by up to 0.4mm from its imaginary tip), while keeping
    // direct target-meridian gouge checks strictly per-bin with zero axial relaxation.
    let nose_z_bins = (0.45 / dz).ceil() as usize;

    for i in 0..n_bins {
        let l_cut = leg_od[i] < bar_rad - eps || leg_id[i] > eps;
        let c_cut = clr_od[i] < bar_rad - eps || clr_id[i] > eps;
        if l_cut || c_cut {
            union_bins += 1;
            if l_cut && c_cut {
                inter_bins += 1;
            }
            let nb_lo = i.saturating_sub(nose_z_bins);
            let nb_hi = (i + nose_z_bins).min(n_bins - 1);
            let leg_od_min_nb = leg_od[nb_lo..=nb_hi]
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
            let clr_od_min_nb = clr_od[nb_lo..=nb_hi]
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
            let leg_id_max_nb = leg_id[nb_lo..=nb_hi]
                .iter()
                .copied()
                .fold(0.0_f64, f64::max);
            let clr_id_max_nb = clr_id[nb_lo..=nb_hi]
                .iter()
                .copied()
                .fold(0.0_f64, f64::max);

            // Compare ClearNC vs Legacy on OD (using nose-radius Z neighborhood at step corners)
            let od_gouge = (leg_od_min_nb - clr_od[i]).max(0.0);
            let od_undercut = (clr_od_min_nb - leg_od[i]).max(0.0);
            // Compare ClearNC vs Legacy on ID
            let id_gouge = (clr_id[i] - leg_id_max_nb).max(0.0);
            let id_undercut = (leg_id[i] - clr_id_max_nb).max(0.0);

            let bin_gouge = od_gouge.max(id_gouge);
            let bin_undercut = od_undercut.max(id_undercut);
            sum_err += (leg_od[i] - clr_od[i]).abs() + (leg_id[i] - clr_id[i]).abs();

            // Also check ClearNC against target finished meridian directly!
            if let Some(t_od) = tgt_od[i] {
                let tg = (t_od - clr_od[i]).max(0.0);
                max_target_gouge = max_target_gouge.max(tg);
            }
            if let Some(t_id) = tgt_id[i] {
                let tg = (clr_id[i] - t_id).max(0.0);
                max_target_gouge = max_target_gouge.max(tg);
            }

            if bin_gouge > tol.lathe_radial_gouge_tol_mm {
                overcut_bins += 1;
                max_gouge = max_gouge.max(bin_gouge);
            }
            if bin_undercut > tol.lathe_radial_undercut_tol_mm {
                undercut_bins += 1;
                max_undercut = max_undercut.max(bin_undercut);
            }
        }
    }

    max_gouge = max_gouge.max(max_target_gouge);
    let denom = union_bins.max(1) as f64;
    LatheProfileComparison {
        axial_iou: if union_bins > 0 { inter_bins as f64 / denom } else { 1.0 },
        mae_mm: sum_err / denom,
        max_gouge_mm: max_gouge,
        max_target_gouge_mm: max_target_gouge,
        max_undercut_mm: max_undercut,
        overcut_ratio: overcut_bins as f64 / denom,
        undercut_ratio: undercut_bins as f64 / denom,
    }
}

#[allow(clippy::too_many_arguments)]
fn carve_lathe_bins(
    segments: &[LatheCutSegment],
    od_rad: &mut [f64],
    id_rad: &mut [f64],
    z_lo: f64,
    z_hi: f64,
    dz: f64,
    bar_rad: f64,
    legacy_groove_back_corner: bool,
    station_nose_radii: &BTreeMap<usize, f64>,
    target_outside: &[LatheTargetSegment],
    target_inside: &[LatheTargetSegment],
) {
    let n = od_rad.len();
    // Collect all radial groove plunge Z coordinates per `(station, is_id)` so multi-groove
    // parts sharing one grooving tool (e.g. `pin` with 2 OD grooves or `03_valve_spool_12` with
    // 4 OD grooves on T03) compute each groove's local plunge span independently rather than
    // pooling plunges across distant grooves.
    let mut groove_plunges: BTreeMap<(usize, bool), Vec<f64>> = BTreeMap::new();
    for seg in segments {
        if seg.setup_idx == 0 && seg.is_groove && (seg.to_z - seg.from_z).abs() <= 0.1 {
            if let Some(st) = seg.station {
                let z = 0.5 * (seg.from_z + seg.to_z);
                groove_plunges.entry((st, seg.is_id)).or_default().push(z);
            }
        }
    }
    for zs in groove_plunges.values_mut() {
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        zs.dedup_by(|a, b| (*a - *b).abs() <= 0.02);
    }

    let groove_blade_width = |seg: &LatheCutSegment| -> f64 {
        let z = 0.5 * (seg.from_z + seg.to_z);
        let d_bottom = if seg.is_id {
            seg.from_dia.max(seg.to_dia)
        } else {
            seg.from_dia.min(seg.to_dia)
        };
        let targets = if seg.is_id { target_inside } else { target_outside };
        let station_zs = seg
            .station
            .and_then(|st| groove_plunges.get(&(st, seg.is_id)));
        for t in targets {
            let t_lo = t.z_from_mm.min(t.z_to_mm);
            let t_hi = t.z_from_mm.max(t.z_to_mm);
            let t_dia = if seg.is_id {
                t.dia_from_mm.max(t.dia_to_mm)
            } else {
                t.dia_from_mm.min(t.dia_to_mm)
            };
            let t_w = t_hi - t_lo;
            if t_w >= 1.0 && t_w <= 12.0 && (t_dia - d_bottom).abs() <= 0.5 && z >= t_lo - 0.25 && z <= t_hi + 0.25 {
                let (c_lo, c_hi) = if let Some(zs) = station_zs {
                    let mut lo = f64::INFINITY;
                    let mut hi = f64::NEG_INFINITY;
                    for &pz in zs {
                        if pz >= t_lo - 0.25 && pz <= t_hi + 0.25 {
                            lo = lo.min(pz);
                            hi = hi.max(pz);
                        }
                    }
                    if lo.is_finite() && hi.is_finite() {
                        (lo, hi)
                    } else {
                        (z, z)
                    }
                } else {
                    (z, z)
                };
                // Require strict alignment of the groove's reference corner (`t_lo` for legacy
                // back-corner convention, `t_hi` for ClearNC front-corner convention) so a
                // misplaced groove never gets masked by blade-width inference.
                let corner_aligned = if legacy_groove_back_corner {
                    (c_lo - t_lo).abs() <= 0.25
                } else {
                    (c_hi - t_hi).abs() <= 0.25
                };
                if corner_aligned {
                    let inferred = t_w - (c_hi - c_lo).abs();
                    if (1.0..=4.0).contains(&inferred) {
                        return inferred;
                    }
                }
            }
        }
        2.0
    };

    for seg in segments {
        // Focus on Op 1 frame (or single-setup frame) for profile comparison
        if seg.setup_idx > 0 {
            continue;
        }
        // Skip pure front-facing passes at Z >= -0.05 (facing removes stock at Z > 0 down to X=0,
        // it must not carve the finished OD cylinder at Z <= 0), threads, axial centerline holes
        // (verified separately via hole count/depth), and radial part-off separation cuts
        // (verified separately via `part_off_z`).
        let is_front_face = (seg.to_z - seg.from_z).abs() <= 0.1 && seg.from_z.min(seg.to_z) >= -0.05;
        if is_front_face || seg.is_thread || seg.is_part_off || seg.is_axial_hole {
            continue;
        }
        let z0 = seg.from_z;
        let z1 = seg.to_z;
        let r0_raw = (seg.from_dia * 0.5).max(0.0);
        let r1_raw = (seg.to_dia * 0.5).max(0.0);

        // Grooving plunges carve a rectangular blade-width slot across `[zlo_seg, zhi_seg]`.
        if seg.is_groove && (z1 - z0).abs() <= 0.1 {
            let z = 0.5 * (z0 + z1);
            let bw = groove_blade_width(seg);
            let (zlo_seg, zhi_seg) = if legacy_groove_back_corner {
                (z, z + bw)
            } else {
                (z - bw, z)
            };
            if zhi_seg <= z_lo + 1e-4 || zlo_seg >= z_hi - 0.05 {
                continue;
            }
            let r0 = r0_raw.clamp(0.0, bar_rad);
            let r1 = r1_raw.clamp(0.0, bar_rad);
            let b0_raw = ((zlo_seg.max(z_lo) - z_lo) / dz).floor() as isize;
            let b1_raw = ((zhi_seg.min(z_hi) - z_lo) / dz).ceil() as isize;
            if b1_raw < 0 || b0_raw >= n as isize {
                continue;
            }
            let b0 = b0_raw.clamp(0, n as isize - 1) as usize;
            let b1 = b1_raw.clamp(0, n as isize - 1) as usize;
            let r = if seg.is_id { r0.max(r1) } else { r0.min(r1) };
            for b in b0..=b1 {
                let zc = z_lo + (b as f64 + 0.5) * dz;
                if zc < zlo_seg - 0.5 * dz || zc > zhi_seg + 0.5 * dz {
                    continue;
                }
                if seg.is_id {
                    if r > id_rad[b] {
                        id_rad[b] = r;
                    }
                } else if r < od_rad[b] {
                    od_rad[b] = r;
                }
            }
            continue;
        }

        // Tessellate G02/G03 circular arcs accurately in the (Z, R) half-plane rather than
        // flattening arcs to straight chords.
        let pts: Vec<(f64, f64)> = if seg.is_arc {
            tessellate_lathe_arc(z0, r0_raw, z1, r1_raw, seg.arc_cw, seg.arc_r, seg.arc_i, seg.arc_k)
        } else {
            vec![(z0, r0_raw), (z1, r1_raw)]
        };

        // For turning/boring stations with a known insert nose radius, simulate the physical
        // circular nose envelope so G40 nose-compensated corner-roll arcs carve the true machined
        // part without false imaginary-tip gouges while strictly catching genuine overcuts.
        let nose_r = if !seg.is_groove {
            seg.station
                .and_then(|st| station_nose_radii.get(&st).copied())
                .filter(|&nr| nr.is_finite() && nr > 1e-4)
        } else {
            None
        };

        for win in pts.windows(2) {
            let (za, ra_raw) = win[0];
            let (zb, rb_raw) = win[1];
            if let Some(nr) = nose_r {
                if seg.is_id {
                    carve_id_segment_with_nose(id_rad, z_lo, z_hi, dz, bar_rad, za, ra_raw, zb, rb_raw, nr);
                } else {
                    carve_od_segment_with_nose(od_rad, z_lo, z_hi, dz, bar_rad, za, ra_raw, zb, rb_raw, nr);
                }
                continue;
            }
            let zlo_seg = za.min(zb);
            let zhi_seg = za.max(zb);
            // Skip segments strictly outside `[z_lo, z_hi]` (e.g. diagonal air lead-in moves from
            // `Z=+2.0` down to `Z=0.0` before the front face, which never enter the finished part
            // `Z < 0.0`).
            if zhi_seg <= z_lo + 1e-4 || zlo_seg >= z_hi - 0.05 {
                continue;
            }
            let ra = ra_raw.clamp(0.0, bar_rad);
            let rb = rb_raw.clamp(0.0, bar_rad);
            let b0_raw = ((zlo_seg.max(z_lo) - z_lo) / dz).floor() as isize;
            let b1_raw = ((zhi_seg.min(z_hi) - z_lo) / dz).ceil() as isize;
            if b1_raw < 0 || b0_raw >= n as isize {
                continue;
            }
            let b0 = b0_raw.clamp(0, n as isize - 1) as usize;
            let b1 = b1_raw.clamp(0, n as isize - 1) as usize;
            let span = zb - za;
            for b in b0..=b1 {
                let zc = z_lo + (b as f64 + 0.5) * dz;
                if zc < zlo_seg - 0.5 * dz || zc > zhi_seg + 0.5 * dz {
                    continue;
                }
                let r = if span.abs() > 1e-6 {
                    let t = ((zc - za) / span).clamp(0.0, 1.0);
                    ra + t * (rb - ra)
                } else if seg.is_id {
                    ra.max(rb)
                } else {
                    ra.min(rb)
                };
                if seg.is_id {
                    if r > id_rad[b] {
                        id_rad[b] = r;
                    }
                } else if r < od_rad[b] {
                    od_rad[b] = r;
                }
            }
        }
    }
}

/// Tessellate a lathe G02 (CW) / G03 (CCW) arc in the `(Z, R)` half-plane (`Z` right, `R` up).
#[allow(clippy::too_many_arguments)]
fn tessellate_lathe_arc(
    z0: f64,
    r0: f64,
    z1: f64,
    r1: f64,
    cw: bool,
    arc_r: Option<f64>,
    arc_i: Option<f64>,
    arc_k: Option<f64>,
) -> Vec<(f64, f64)> {
    let center = if arc_i.is_some() || arc_k.is_some() {
        let cr = r0 + arc_i.unwrap_or(0.0);
        let cz = z0 + arc_k.unwrap_or(0.0);
        let rad = hypot2(r0 - cr, z0 - cz);
        if rad > 1e-6 {
            Some((cz, cr, rad))
        } else {
            None
        }
    } else if let Some(rad) = arc_r.filter(|&r| r > 1e-6) {
        let dz = z1 - z0;
        let dr = r1 - r0;
        let len = hypot2(dr, dz);
        if len > 1e-9 && rad >= len * 0.5 - 1e-4 {
            let h = (rad * rad - 0.25 * len * len).max(0.0).sqrt();
            let mz = 0.5 * (z0 + z1);
            let mr = 0.5 * (r0 + r1);
            // Right normal of unit chord `(uz, ur)` in `(Z, R)` is `(ur, -uz)`.
            let uz = dz / len;
            let ur = dr / len;
            let (sz, sr) = if cw { (ur, -uz) } else { (-ur, uz) };
            Some((mz + sz * h, mr + sr * h, rad))
        } else {
            None
        }
    } else {
        None
    };

    let Some((cz, cr, rad)) = center else {
        return vec![(z0, r0), (z1, r1)];
    };

    let a0 = (r0 - cr).atan2(z0 - cz);
    let a1 = (r1 - cr).atan2(z1 - cz);
    let tau = 2.0 * PI;
    let sweep = if cw {
        -(a0 - a1).rem_euclid(tau)
    } else {
        (a1 - a0).rem_euclid(tau)
    };
    if sweep.abs() < 1e-6 || sweep.abs() > tau - 1e-6 {
        return vec![(z0, r0), (z1, r1)];
    }
    let steps = (sweep.abs() / 5.0_f64.to_radians()).ceil().clamp(2.0, 72.0) as usize;
    let mut pts = Vec::with_capacity(steps + 1);
    pts.push((z0, r0));
    for k in 1..steps {
        let ang = a0 + sweep * (k as f64) / (steps as f64);
        pts.push((cz + rad * ang.cos(), (cr + rad * ang.sin()).max(0.0)));
    }
    pts.push((z1, r1));
    pts
}

/// Carve OD radial heightmap bins using the exact closed-form lower envelope of a circular
/// right-hand OD (`tip_direction = 3`) insert nose of radius `nr` moving along imaginary-tip
/// segment `(za, ra) -> (zb, rb)`.
#[allow(clippy::too_many_arguments)]
fn carve_od_segment_with_nose(
    od_rad: &mut [f64],
    z_lo: f64,
    z_hi: f64,
    dz: f64,
    bar_rad: f64,
    za: f64,
    ra: f64,
    zb: f64,
    rb: f64,
    nr: f64,
) {
    let n = od_rad.len();
    let z_c0 = za + nr;
    let r_c0 = ra + nr;
    let z_c1 = zb + nr;
    let r_c1 = rb + nr;

    let zlo_cov = z_c0.min(z_c1) - nr;
    let zhi_cov = z_c0.max(z_c1) + nr;
    if zhi_cov <= z_lo + 1e-4 || zlo_cov >= z_hi - 1e-4 {
        return;
    }
    let b0_raw = ((zlo_cov.max(z_lo) - z_lo) / dz).floor() as isize;
    let b1_raw = ((zhi_cov.min(z_hi) - z_lo) / dz).ceil() as isize;
    if b1_raw < 0 || b0_raw >= n as isize {
        return;
    }
    let b0 = b0_raw.clamp(0, n as isize - 1) as usize;
    let b1 = b1_raw.clamp(0, n as isize - 1) as usize;

    let dz_s = z_c1 - z_c0;
    let dr_s = r_c1 - r_c0;
    let nr2 = nr * nr;

    for b in b0..=b1 {
        let zc = z_lo + (b as f64 + 0.5) * dz;
        if zc < zlo_cov || zc > zhi_cov {
            continue;
        }
        let r_min = if dz_s.abs() <= 1e-9 {
            let du = (zc - z_c0).abs();
            if du > nr {
                continue;
            }
            r_c0.min(r_c1) - (nr2 - du * du).max(0.0).sqrt()
        } else {
            let u0 = z_c0 - zc;
            let u1 = z_c1 - zc;
            let u_lo = u0.min(u1).max(-nr);
            let u_hi = u0.max(u1).min(nr);
            if u_lo > u_hi {
                continue;
            }
            let slope = dr_s / dz_s;
            let u_star = -nr * slope / (1.0 + slope * slope).sqrt();
            let u_opt = u_star.clamp(u_lo, u_hi);
            let t = ((zc + u_opt - z_c0) / dz_s).clamp(0.0, 1.0);
            let r_center = r_c0 + t * dr_s;
            r_center - (nr2 - u_opt * u_opt).max(0.0).sqrt()
        };
        let clamped = r_min.clamp(0.0, bar_rad);
        if clamped < od_rad[b] {
            od_rad[b] = clamped;
        }
    }
}

/// Carve ID radial heightmap bins using the exact closed-form upper envelope of a circular
/// boring-bar (`tip_direction = 2`) insert nose of radius `nr` moving along imaginary-tip
/// segment `(za, ra) -> (zb, rb)`.
#[allow(clippy::too_many_arguments)]
fn carve_id_segment_with_nose(
    id_rad: &mut [f64],
    z_lo: f64,
    z_hi: f64,
    dz: f64,
    bar_rad: f64,
    za: f64,
    ra: f64,
    zb: f64,
    rb: f64,
    nr: f64,
) {
    let n = id_rad.len();
    let z_c0 = za + nr;
    let r_c0 = ra - nr;
    let z_c1 = zb + nr;
    let r_c1 = rb - nr;

    let zlo_cov = z_c0.min(z_c1) - nr;
    let zhi_cov = z_c0.max(z_c1) + nr;
    if zhi_cov <= z_lo + 1e-4 || zlo_cov >= z_hi - 1e-4 {
        return;
    }
    let b0_raw = ((zlo_cov.max(z_lo) - z_lo) / dz).floor() as isize;
    let b1_raw = ((zhi_cov.min(z_hi) - z_lo) / dz).ceil() as isize;
    if b1_raw < 0 || b0_raw >= n as isize {
        return;
    }
    let b0 = b0_raw.clamp(0, n as isize - 1) as usize;
    let b1 = b1_raw.clamp(0, n as isize - 1) as usize;

    let dz_s = z_c1 - z_c0;
    let dr_s = r_c1 - r_c0;
    let nr2 = nr * nr;

    for b in b0..=b1 {
        let zc = z_lo + (b as f64 + 0.5) * dz;
        if zc < zlo_cov || zc > zhi_cov {
            continue;
        }
        let r_max = if dz_s.abs() <= 1e-9 {
            let du = (zc - z_c0).abs();
            if du > nr {
                continue;
            }
            r_c0.max(r_c1) + (nr2 - du * du).max(0.0).sqrt()
        } else {
            let u0 = z_c0 - zc;
            let u1 = z_c1 - zc;
            let u_lo = u0.min(u1).max(-nr);
            let u_hi = u0.max(u1).min(nr);
            if u_lo > u_hi {
                continue;
            }
            let slope = dr_s / dz_s;
            let u_star = nr * slope / (1.0 + slope * slope).sqrt();
            let u_opt = u_star.clamp(u_lo, u_hi);
            let t = ((zc + u_opt - z_c0) / dz_s).clamp(0.0, 1.0);
            let r_center = r_c0 + t * dr_s;
            r_center + (nr2 - u_opt * u_opt).max(0.0).sqrt()
        };
        let clamped = r_max.clamp(0.0, bar_rad);
        if clamped > id_rad[b] {
            id_rad[b] = clamped;
        }
    }
}

fn rasterize_lathe_target(
    segs: &[LatheTargetSegment],
    bins: &mut [Option<f64>],
    z_lo: f64,
    dz: f64,
) {
    let n = bins.len();
    let end_margin = 0.35;
    for s in segs {
        let z_min_s = s.z_from_mm.min(s.z_to_mm);
        let z_max_s = s.z_from_mm.max(s.z_to_mm);
        if (z_max_s - z_min_s) < end_margin * 2.0 {
            continue;
        }
        let z0 = s.z_from_mm;
        let z1 = s.z_to_mm;
        let r0 = s.dia_from_mm * 0.5;
        let r1 = s.dia_to_mm * 0.5;
        let b0 = (((z_min_s + end_margin - z_lo) / dz).ceil() as isize).clamp(0, n as isize - 1) as usize;
        let b1 = (((z_max_s - end_margin - z_lo) / dz).floor() as isize).clamp(0, n as isize - 1) as usize;
        if b0 > b1 {
            continue;
        }
        let span = z1 - z0;
        for b in b0..=b1 {
            let zc = z_lo + (b as f64 + 0.5) * dz;
            let r = if span.abs() > 1e-6 {
                let t = ((zc - z0) / span).clamp(0.0, 1.0);
                r0 + t * (r1 - r0)
            } else {
                r0.min(r1)
            };
            bins[b] = Some(bins[b].map_or(r, |prev| prev.min(r)));
        }
    }
}

// -------------------------------------------------------------------------------------------------
// Shared helpers
// -------------------------------------------------------------------------------------------------

fn inspect_clearnc_simulation(
    sim: Option<&Value>,
    findings: &mut Vec<GeomVerifyFinding>,
) -> (bool, usize) {
    let Some(s) = sim else {
        return (true, 0);
    };
    let ok = s.get("ok").and_then(Value::as_bool).unwrap_or(true);
    let collisions = s
        .get("collisions")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    for c in collisions.iter().take(5) {
        let code = c.get("code").and_then(Value::as_str).unwrap_or("CNC-SIM");
        let msg = c.get("message").and_then(Value::as_str).unwrap_or("simulation collision");
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "simulation".into(),
            code: code.to_string(),
            message: format!("ClearNC simulator collision: {msg}"),
        });
    }
    (ok && collisions.is_empty(), collisions.len())
}

/// Detect whether a ClearNC milling program uses native v0.19–v0.27.1 cycle-time optimizations
/// (`adaptive`/HEM clearing, `rest_pocket` RestStock2D air-cut elimination, helical `thread_mill`,
/// or native helical-ramp/HEM `profile_outside`/`profile_inside`/`pocket`/`slot`/`level_rough`/`circle_mill`)
/// by inspecting ClearNC simulation metadata and compiled G-code step/tool comments.
fn milling_uses_v019_cycle_optimization(input: &MillingGeomVerifyInput) -> bool {
    let text_has_marker = |s: &str| {
        let lower = s.to_ascii_lowercase();
        lower.contains("adaptive")
            || lower.contains("rest_pocket")
            || lower.contains("rest pocket")
            || lower.contains("thread_mill")
            || lower.contains("thread mill")
    };

    if let Some(sim) = input.clearnc_simulation.as_ref() {
        if let Some(setups) = sim.get("setups").and_then(Value::as_array) {
            for setup in setups {
                if let Some(segments) = setup.get("segments").and_then(Value::as_array) {
                    for seg in segments {
                        if let Some(op_kind) = seg.get("op_kind").and_then(Value::as_str) {
                            if matches!(
                                op_kind,
                                "rest_pocket"
                                    | "thread_mill"
                                    | "profile_outside"
                                    | "profile_inside"
                                    | "pocket"
                                    | "slot"
                                    | "level_rough"
                                    | "circle_mill"
                            ) {
                                return true;
                            }
                        }
                        if let Some(st) = seg.get("step_title").and_then(Value::as_str) {
                            if text_has_marker(st) {
                                return true;
                            }
                        }
                    }
                }
                if let Some(profiles) = setup.get("profiles").and_then(Value::as_array) {
                    for prof in profiles {
                        if let Some(used_by) = prof.get("used_by").and_then(Value::as_array) {
                            if used_by
                                .iter()
                                .filter_map(Value::as_str)
                                .any(|u| u == "rest_pocket")
                            {
                                return true;
                            }
                        }
                    }
                }
                if let Some(tools) = setup.get("tools").and_then(Value::as_object) {
                    for t in tools.values() {
                        if t.get("tool_type").and_then(Value::as_str) == Some("thread_mill") {
                            return true;
                        }
                    }
                }
            }
        }
    }

    for (_, nc) in &input.clearnc_setups_nc {
        for raw in nc.lines() {
            // Only scan comments (`(...)` or `;...`) so executable G-code words are never misread.
            if let Some(idx) = raw.find('(') {
                if text_has_marker(&raw[idx..]) {
                    return true;
                }
            }
            if let Some(idx) = raw.find(';') {
                if text_has_marker(&raw[idx..]) {
                    return true;
                }
            }
        }
    }

    false
}

fn strip_comments(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut depth = 0usize;
    for ch in line.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            ';' if depth == 0 => break,
            _ if depth == 0 => out.push(ch),
            _ => {}
        }
    }
    out
}

fn parse_gcode_words(upper: &str) -> Vec<(char, f64)> {
    let mut out = Vec::new();
    let bytes = upper.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_uppercase() {
            let letter = b as char;
            i += 1;
            let start = i;
            if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                i += 1;
            }
            let mut saw_digit = false;
            while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                if bytes[i].is_ascii_digit() {
                    saw_digit = true;
                }
                i += 1;
            }
            if saw_digit {
                if let Ok(v) = upper[start..i].parse::<f64>() {
                    if v.is_finite() {
                        out.push((letter, v));
                    }
                }
            }
        } else {
            i += 1;
        }
    }
    out
}

fn word_val(words: &[(char, f64)], key: char) -> Option<f64> {
    words.iter().rev().find(|(k, _)| *k == key).map(|(_, v)| *v)
}

fn update_min_max(min_v: &mut Option<f64>, max_v: &mut Option<f64>, v: f64) {
    *min_v = Some(min_v.map_or(v, |m| m.min(v)));
    *max_v = Some(max_v.map_or(v, |m| m.max(v)));
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn hypot2(dx: f64, dy: f64) -> f64 {
    (dx * dx + dy * dy).sqrt()
}

fn tessellate_mill_arc(
    start: [f64; 3],
    end: [f64; 3],
    i_off: Option<f64>,
    j_off: Option<f64>,
    r_word: Option<f64>,
    cw: bool,
) -> Vec<[f64; 3]> {
    let center = if i_off.is_some() || j_off.is_some() {
        Some((start[0] + i_off.unwrap_or(0.0), start[1] + j_off.unwrap_or(0.0)))
    } else if let Some(r_raw) = r_word {
        let dx = end[0] - start[0];
        let dy = end[1] - start[1];
        let d = hypot2(dx, dy);
        let r = r_raw.abs();
        if d > 1e-6 && d <= 2.0 * r + 1e-4 {
            let h = (r * r - (d * 0.5).powi(2)).max(0.0).sqrt();
            let mx = (start[0] + end[0]) * 0.5;
            let my = (start[1] + end[1]) * 0.5;
            let ux = -dy / d;
            let uy = dx / d;
            let sign = if (cw && r_raw > 0.0) || (!cw && r_raw < 0.0) { -1.0 } else { 1.0 };
            Some((mx + sign * h * ux, my + sign * h * uy))
        } else {
            None
        }
    } else {
        None
    };

    let Some((cx, cy)) = center else {
        return vec![start, end];
    };
    let radius = hypot2(start[0] - cx, start[1] - cy);
    if radius < 1e-6 {
        return vec![start, end];
    }

    let a0 = (start[1] - cy).atan2(start[0] - cx);
    let a1 = (end[1] - cy).atan2(end[0] - cx);
    let mut sweep = if cw { a0 - a1 } else { a1 - a0 };
    if sweep <= 1e-6 {
        sweep += 2.0 * PI;
    }
    let steps = ((sweep / (PI / 16.0)).ceil() as usize).clamp(4, 64);
    let mut pts = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let t = k as f64 / steps as f64;
        let ang = if cw { a0 - t * sweep } else { a0 + t * sweep };
        pts.push([
            cx + radius * ang.cos(),
            cy + radius * ang.sin(),
            start[2] + t * (end[2] - start[2]),
        ]);
    }
    pts
}

fn effective_lathe_feed_mm_min(
    feed: f64,
    feed_per_rev: bool,
    css_mode: bool,
    css_m_min: f64,
    rpm: f64,
    g50_max_rpm: Option<f64>,
    dia_mm: f64,
) -> f64 {
    if !feed_per_rev {
        return feed.max(10.0);
    }
    let eff_rpm = if css_mode {
        let raw = (1000.0 * css_m_min) / (PI * dia_mm.max(4.0));
        match g50_max_rpm {
            Some(cap) if cap > 0.0 => raw.min(cap),
            _ => raw.min(3500.0),
        }
    } else {
        rpm
    };
    (feed * eff_rpm.max(50.0)).max(10.0)
}

fn record_setup_z(bounds: &mut [(f64, f64)], setup_idx: usize, zlo: f64, zhi: f64) {
    if let Some(slot) = bounds.get_mut(setup_idx) {
        slot.0 = slot.0.min(zlo);
        slot.1 = slot.1.max(zhi);
    }
}

fn rel_drift_pct(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    let (va, vb) = (a?, b?);
    if va.abs() <= 1e-9 {
        return None;
    }
    Some(((vb - va).abs() / va.abs()) * 100.0)
}

fn dedupe_vec(items: Vec<String>) -> Vec<String> {
    let mut out = Vec::new();
    for item in items {
        if !out.contains(&item) {
            out.push(item);
        }
    }
    out
}

fn round3(v: f64) -> f64 {
    if !v.is_finite() {
        return 0.0;
    }
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 { 0.0 } else { r }
}

// -------------------------------------------------------------------------------------------------
// 5-Axis Milling (`mill_5axis`) Geometric & Simulation Verification
// -------------------------------------------------------------------------------------------------

/// Input bundle for Stage 2 5-Axis Milling (`mill_5axis`) geometric & simulation verification.
///
/// Unlike 3-axis milling and lathe (which compare ClearNC against legacy D2O NC), 5-axis milling
/// is ClearNC-native. This verifier checks:
/// - ClearNC 3D volumetric `simulate_mill5` zero collisions (`CNC-SIM01..05`)
/// - Positive stock material removal (bit-packed initial vs final voxel occupancy)
/// - Part-in-stock bounding containment (`target_part_bounds` inside stock envelope)
/// - Expected tools, expected 3+2 tilted work planes, and RTCP/TCPC blocks across all 15
///   ClearNC 5-axis controllers (Fanuc/M80/Mazak, Siemens 840D, Haas NGC, Okuma OSP).
#[derive(Clone, Debug, Default)]
pub struct Mill5GeomVerifyInput {
    /// Compiled ClearNC 5-axis setup NC texts (ordered Setup 1..N).
    pub clearnc_setups_nc: Vec<(String, String)>,
    /// Target controller ID (defaults to `"fanuc_5axis"` when omitted).
    pub controller: Option<String>,
    /// Optional ClearNC `SimulationResult` JSON from `ClearncCompileOutcome.simulation`.
    pub clearnc_simulation: Option<Value>,
    /// Expected tool magazine/pocket numbers (if empty, verifies at least one tool is called).
    pub expected_tools: Vec<usize>,
    /// Minimum expected tilted 3+2 work planes (0 if pure +Z or pure simultaneous 5-axis).
    pub expected_work_plane_count: usize,
    /// When `true`, requires at least one RTCP/TCPC activation block (`G43.4`/`TRAORI`/`G234`/`G169`).
    pub expect_rtcp: bool,
    /// Optional target part bounding box in Op 1 workpiece/stock frame (`X/Y` centered at 0, `Z <= 0`).
    pub target_part_bounds: Option<AxisBounds3D>,
    /// Optional fallback stock bounding box in Op 1 workpiece/stock frame when simulation lacks `mill5.stock_min`/`stock_max`.
    pub stock_bounds: Option<AxisBounds3D>,
    /// Optional ClearNC `estimated_cycle_seconds`.
    pub clearnc_estimated_seconds: Option<f64>,
}

/// Run Stage 2 geometric, simulation, and structural 5-axis verification for a ClearNC
/// `flavor: mill_5axis` program.
pub fn verify_mill5_geometry(
    input: &Mill5GeomVerifyInput,
    tol: &GeomVerifyTolerances,
) -> ClearncGeomVerifyReport {
    let mut findings: Vec<GeomVerifyFinding> = Vec::new();
    let effective_ctrl = input
        .controller
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let dialect = crate::clearnc_verify::resolve_controller_dialect(
        effective_ctrl.or(Some("fanuc_5axis")),
        false,
    );

    if input.clearnc_setups_nc.is_empty() {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "parity".into(),
            code: "no_nc_setups_emitted".into(),
            message: "No compiled 5-axis NC setups provided for geometric verification.".into(),
        });
    }

    // 1. Scan compiled 5-axis NC across all setups for tools, work offsets, TWP, and RTCP blocks.
    let mut observed_tools: BTreeSet<usize> = BTreeSet::new();
    let mut observed_offsets: Vec<String> = Vec::new();
    let mut nc_twp_count = 0usize;
    let mut nc_rtcp_count = 0usize;

    for (_setup_name, nc_text) in &input.clearnc_setups_nc {
        for raw in nc_text.lines() {
            let cleaned = if dialect == clearnc::ControllerDialect::Siemens840d {
                raw.split(';').next().unwrap_or(raw).to_string()
            } else {
                strip_comments(raw)
            };
            let upper = cleaned.trim().to_ascii_uppercase();
            if upper.is_empty() || upper == "%" || upper.starts_with('$') {
                continue;
            }
            if upper.starts_with('O')
                && upper.len() > 1
                && upper[1..].bytes().all(|b| b.is_ascii_digit())
            {
                continue;
            }

            let tokens: Vec<&str> = upper.split_whitespace().collect();

            // Tool numbers (T<digits>, skipping Siemens T="..." if any)
            for tok in &tokens {
                if let Some(rest) = tok.strip_prefix('T') {
                    if !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit()) {
                        if let Ok(t) = rest.parse::<usize>() {
                            if t > 0 {
                                observed_tools.insert(t);
                            }
                        }
                    }
                }
            }

            // Work offsets (G54..G59, or Okuma G15 H<n>)
            if dialect == clearnc::ControllerDialect::OkumaOsp && tokens.contains(&"G15") {
                if let Some(h_tok) = tokens.iter().find(|t| t.starts_with('H')) {
                    let w = format!("G15 {h_tok}");
                    if !observed_offsets.contains(&w) {
                        observed_offsets.push(w);
                    }
                }
            } else {
                for tok in &tokens {
                    if matches!(*tok, "G54" | "G55" | "G56" | "G57" | "G58" | "G59") {
                        let w = (*tok).to_string();
                        if !observed_offsets.contains(&w) {
                            observed_offsets.push(w);
                        }
                    }
                }
            }

            // TWP / RTCP activation counts
            match dialect {
                clearnc::ControllerDialect::Siemens840d => {
                    if let Some(idx) = upper.find("CYCLE800(") {
                        let rest = &upper[idx + "CYCLE800(".len()..];
                        if let Some(end) = rest.find(')') {
                            if !rest[..end].trim().is_empty() {
                                nc_twp_count += 1;
                            }
                        }
                    }
                    if tokens
                        .iter()
                        .any(|t| *t == "TRAORI" || t.starts_with("TRAORI("))
                    {
                        nc_rtcp_count += 1;
                    }
                }
                clearnc::ControllerDialect::HaasNgc => {
                    if tokens.contains(&"G254") {
                        nc_twp_count += 1;
                    }
                    if tokens.contains(&"G234") {
                        nc_rtcp_count += 1;
                    }
                }
                clearnc::ControllerDialect::OkumaOsp => {
                    if let Some(pos) = tokens
                        .windows(2)
                        .position(|w| w[0] == "CALL" && w[1] == "OO88")
                    {
                        if tokens[pos + 2..].iter().any(|t| t.contains('=')) {
                            nc_twp_count += 1;
                        }
                    }
                    if tokens.contains(&"G169") {
                        nc_rtcp_count += 1;
                    }
                }
                _ => {
                    if tokens.contains(&"G68.2") {
                        nc_twp_count += 1;
                    }
                    if tokens.contains(&"G43.4") || tokens.contains(&"G43.5") {
                        nc_rtcp_count += 1;
                    }
                }
            }
        }
    }

    // 2. Inspect ClearNC 3D volumetric `simulate_mill5` payload
    let (sim_ok, sim_collision_count) =
        inspect_clearnc_simulation(input.clearnc_simulation.as_ref(), &mut findings);

    let mut total_initial_voxels = 0u64;
    let mut total_removed_voxels = 0u64;
    let mut saw_mill5_voxels = false;
    let mut sim_stock_bounds: Option<AxisBounds3D> = None;
    let mut sim_tilted_planes = 0usize;
    let mut sim_has_rtcp = false;
    let mut sim_tool_count = 0usize;

    if let Some(sim) = input.clearnc_simulation.as_ref() {
        if let Some(setups) = sim.get("setups").and_then(Value::as_array) {
            for setup in setups {
                if let Some(tools_obj) = setup.get("tools").and_then(Value::as_object) {
                    sim_tool_count = sim_tool_count.max(tools_obj.len());
                }
                if let Some(segs) = setup.get("segments").and_then(Value::as_array) {
                    for seg in segs {
                        let kind = seg.get("kind").and_then(Value::as_str).unwrap_or("");
                        let op_kind = seg.get("op_kind").and_then(Value::as_str).unwrap_or("");
                        if kind == "rtcp_on" || op_kind == "sampled_5axis" {
                            sim_has_rtcp = true;
                        }
                    }
                }
                if let Some(m5) = setup.get("mill5").and_then(Value::as_object) {
                    if let (Some(init_b64), Some(final_b64)) = (
                        m5.get("initial_voxels_b64").and_then(Value::as_str),
                        m5.get("final_voxels_b64").and_then(Value::as_str),
                    ) {
                        saw_mill5_voxels = true;
                        let init_bits = clearnc::simulate_mill5::decode_voxels_bitpacked_b64(init_b64);
                        let final_bits = clearnc::simulate_mill5::decode_voxels_bitpacked_b64(final_b64);
                        let init_ones: u64 = init_bits.iter().map(|b| b.count_ones() as u64).sum();
                        let final_ones: u64 = final_bits.iter().map(|b| b.count_ones() as u64).sum();
                        total_initial_voxels += init_ones;
                        total_removed_voxels += init_ones.saturating_sub(final_ones);
                    }
                    if let (Some(smin), Some(smax)) = (
                        m5.get("stock_min").and_then(Value::as_array),
                        m5.get("stock_max").and_then(Value::as_array),
                    ) {
                        if smin.len() == 3 && smax.len() == 3 {
                            if let (
                                Some(x0),
                                Some(y0),
                                Some(z0),
                                Some(x1),
                                Some(y1),
                                Some(z1),
                            ) = (
                                smin[0].as_f64(),
                                smin[1].as_f64(),
                                smin[2].as_f64(),
                                smax[0].as_f64(),
                                smax[1].as_f64(),
                                smax[2].as_f64(),
                            ) {
                                let sb = AxisBounds3D {
                                    x_min: x0,
                                    x_max: x1,
                                    y_min: y0,
                                    y_max: y1,
                                    z_min: z0,
                                    z_max: z1,
                                };
                                if sb.is_valid() {
                                    sim_stock_bounds = Some(sb);
                                }
                            }
                        }
                    }
                    if let Some(wps) = m5.get("work_planes").and_then(Value::as_array) {
                        for wp in wps {
                            let a = wp.get("tilt_a_deg").and_then(Value::as_f64).unwrap_or(0.0);
                            let b = wp.get("tilt_b_deg").and_then(Value::as_f64).unwrap_or(0.0);
                            let c = wp.get("rotate_c_deg").and_then(Value::as_f64).unwrap_or(0.0);
                            if a.abs() > 1e-3 || b.abs() > 1e-3 || c.abs() > 1e-3 {
                                sim_tilted_planes += 1;
                            }
                        }
                    }
                }
            }
        }
    }

    // 3. Positive stock material removal check
    if saw_mill5_voxels && total_initial_voxels > 0 && total_removed_voxels == 0 {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "zero_stock_removal".into(),
            message: format!(
                "ClearNC 3D mill_5axis voxel simulation removed 0 of {total_initial_voxels} stock voxels."
            ),
        });
    }

    // 4. Part-in-stock bounding containment check
    let mut target_bounds_ok = true;
    let effective_stock = sim_stock_bounds.or_else(|| input.stock_bounds.clone());
    if let (Some(part), Some(stock)) = (&input.target_part_bounds, &effective_stock) {
        let margin = tol.axis_span_tol_mm.max(0.5);
        let exceeds = part.x_min < stock.x_min - margin
            || part.x_max > stock.x_max + margin
            || part.y_min < stock.y_min - margin
            || part.y_max > stock.y_max + margin
            || part.z_min < stock.z_min - margin
            || part.z_max > stock.z_max + margin;
        if exceeds {
            target_bounds_ok = false;
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "geometry".into(),
                code: "part_exceeds_stock_bounds".into(),
                message: format!(
                    "Target part bounds X[{:.2},{:.2}] Y[{:.2},{:.2}] Z[{:.2},{:.2}] exceed stock bounds X[{:.2},{:.2}] Y[{:.2},{:.2}] Z[{:.2},{:.2}] (tol {:.2}mm).",
                    part.x_min,
                    part.x_max,
                    part.y_min,
                    part.y_max,
                    part.z_min,
                    part.z_max,
                    stock.x_min,
                    stock.x_max,
                    stock.y_min,
                    stock.y_max,
                    stock.z_min,
                    stock.z_max,
                    margin
                ),
            });
        }
    }

    // 5. Expected tools check
    let expected_tool_set: BTreeSet<usize> = input.expected_tools.iter().copied().collect();
    let tool_set_match = if expected_tool_set.is_empty() {
        !observed_tools.is_empty() || sim_tool_count > 0
    } else {
        expected_tool_set.is_subset(&observed_tools)
    };
    if !tool_set_match {
        if expected_tool_set.is_empty() {
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "parity".into(),
                code: "no_tools_found".into(),
                message: "No tool calls found in compiled 5-axis NC.".into(),
            });
        } else {
            let missing: Vec<usize> = expected_tool_set
                .difference(&observed_tools)
                .copied()
                .collect();
            findings.push(GeomVerifyFinding {
                severity: FindingSeverity::Error,
                category: "parity".into(),
                code: "missing_expected_tools".into(),
                message: format!(
                    "Expected 5-axis tools {expected_tool_set:?} missing from NC {observed_tools:?} (missing={missing:?})."
                ),
            });
        }
    }

    // 6. Expected 3+2 tilted work planes check
    let observed_twp = nc_twp_count.max(sim_tilted_planes);
    if input.expected_work_plane_count > 0 && observed_twp < input.expected_work_plane_count {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "missing_expected_work_planes".into(),
            message: format!(
                "Expected at least {} tilted work planes, found {} (nc_twp={}, sim_tilted={}).",
                input.expected_work_plane_count, observed_twp, nc_twp_count, sim_tilted_planes
            ),
        });
    }

    // 7. Expected simultaneous 5-axis RTCP/TCPC blocks check
    if input.expect_rtcp && nc_rtcp_count == 0 {
        findings.push(GeomVerifyFinding {
            severity: FindingSeverity::Error,
            category: "geometry".into(),
            code: "missing_expected_rtcp_blocks".into(),
            message: format!(
                "Expected simultaneous 5-axis RTCP/TCPC activation block for dialect {:?}, found none (sim_has_rtcp={sim_has_rtcp}).",
                dialect
            ),
        });
    }

    let has_parity_err = findings
        .iter()
        .any(|f| f.severity == FindingSeverity::Error && f.category == "parity");
    let has_geom_err = findings
        .iter()
        .any(|f| f.severity == FindingSeverity::Error && f.category == "geometry");

    let setup_count = input.clearnc_setups_nc.len();
    let parity_ok = !has_parity_err && setup_count > 0 && tool_set_match;
    let geometry_ok = !has_geom_err && target_bounds_ok;
    let cycle_time_ok = true;
    let overall_ok = parity_ok && cycle_time_ok && geometry_ok && sim_ok;

    let envelope_iou = if saw_mill5_voxels {
        if total_removed_voxels > 0 { 1.0 } else { 0.0 }
    } else if geometry_ok {
        1.0
    } else {
        0.0
    };

    ClearncGeomVerifyReport {
        flavor: "mill_5axis".into(),
        overall_ok,
        parity_ok,
        cycle_time_ok,
        geometry_ok,
        sim_ok,
        parity: ParitySummary {
            legacy_setup_count: setup_count,
            clearnc_setup_count: setup_count,
            setup_count_match: setup_count > 0,
            legacy_tools: if expected_tool_set.is_empty() {
                observed_tools.iter().copied().collect()
            } else {
                expected_tool_set.into_iter().collect()
            },
            clearnc_tools: observed_tools.into_iter().collect(),
            tool_set_match,
            legacy_work_offsets: observed_offsets.clone(),
            clearnc_work_offsets: observed_offsets,
            work_offset_match: true,
            max_axis_span_delta_mm: 0.0,
            spindle_max_drift_pct: None,
            feed_max_drift_pct: None,
            cycle_time: input.clearnc_estimated_seconds.map(|s| CycleTimeParity {
                legacy_seconds: round3(s),
                clearnc_seconds: round3(s),
                drift_pct: 0.0,
                within_limit: true,
            }),
        },
        geometry: GeometrySummary {
            envelope_iou,
            mae_mm: 0.0,
            max_overcut_mm: 0.0,
            max_undercut_mm: 0.0,
            overcut_area_ratio: 0.0,
            undercut_area_ratio: 0.0,
            double_offset_suspected: false,
            missed_holes_count: 0,
            target_bounds_ok,
            sim_collision_count,
        },
        findings,
    }
}

// -------------------------------------------------------------------------------------------------
// Unit tests
// -------------------------------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_pocket_nc(x_half: f64, y_half: f64, z_bot: f64, feed: f64, with_hole: bool) -> String {
        let mut s = format!(
            "%\n\
             O1001 (POCKET)\n\
             G21 G17 G40 G49 G80 G90\n\
             G52 X0 Y0 Z0\n\
             G54\n\
             T01 M06\n\
             S6000 M03\n\
             G00 G43 H01 Z25.0\n\
             M08\n\
             G00 X{:.3} Y{:.3}\n\
             G00 Z2.0\n\
             G01 Z{:.3} F300.0\n\
             G01 X{:.3} Y{:.3} F{:.1}\n\
             G01 X{:.3} Y{:.3}\n\
             G01 X{:.3} Y{:.3}\n\
             G01 X{:.3} Y{:.3}\n\
             G00 Z25.0\n",
            -x_half, -y_half, z_bot, x_half, -y_half, feed, x_half, y_half, -x_half, y_half, -x_half, -y_half
        );
        if with_hole {
            s.push_str(
                "T02 M06\n\
                 S3000 M03\n\
                 G00 G43 H02 Z25.0\n\
                 G98 G81 X30.0 Y0.0 Z-12.0 R2.0 F250.0\n\
                 G80\n\
                 G00 Z25.0\n",
            );
        }
        s.push_str("M09\nM05\nG91 G28 Z0\nG90\nG52 X0 Y0 Z0\nM30\n%");
        s
    }

    #[test]
    fn milling_identical_nc_passes_all_parity_and_geometry_checks() {
        let nc = sample_pocket_nc(20.0, 12.0, -5.0, 1000.0, true);
        let mut dias = BTreeMap::new();
        dias.insert(1, 10.0);
        dias.insert(2, 6.0);

        let report = verify_milling_parity_and_geometry(
            &MillingGeomVerifyInput {
                legacy_setups_nc: vec![("Setup 1".into(), nc.clone())],
                clearnc_setups_nc: vec![("Setup 1".into(), nc)],
                tool_diameters_mm: dias,
                stock_size_mm: Some([100.0, 60.0, 20.0]),
                target_part_bounds: Some(AxisBounds3D {
                    x_min: -48.0,
                    x_max: 48.0,
                    y_min: -29.0,
                    y_max: 29.0,
                    z_min: -20.0,
                    z_max: 0.0,
                }),
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );

        assert!(report.overall_ok, "expected clean match to pass: {:?}", report.findings);
        assert!(report.parity_ok);
        assert!(report.cycle_time_ok);
        assert!(report.geometry_ok);
        assert!((report.geometry.envelope_iou - 1.0).abs() < 1e-6);
        assert_eq!(report.geometry.max_overcut_mm, 0.0);
        assert_eq!(report.geometry.max_undercut_mm, 0.0);
        assert!(!report.geometry.double_offset_suspected);
    }

    #[test]
    fn milling_verifier_catches_double_offset_pocket_shrinkage_and_cycle_drift() {
        // Legacy cuts pocket centerline X[-20, 20] Y[-12, 12] with Ø10 endmill.
        // Buggy ClearNC double-offsets by tool radius (5 mm on every side) -> X[-15, 15] Y[-7, 7]!
        let legacy_nc = sample_pocket_nc(20.0, 12.0, -5.0, 1000.0, true);
        let shrunk_nc = sample_pocket_nc(15.0, 7.0, -5.0, 600.0, false);
        let mut dias = BTreeMap::new();
        dias.insert(1, 10.0);
        dias.insert(2, 6.0);

        let report = verify_milling_parity_and_geometry(
            &MillingGeomVerifyInput {
                legacy_setups_nc: vec![("Setup 1".into(), legacy_nc)],
                clearnc_setups_nc: vec![("Setup 1".into(), shrunk_nc)],
                tool_diameters_mm: dias,
                stock_size_mm: Some([100.0, 60.0, 20.0]),
                target_part_bounds: None,
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );

        assert!(!report.overall_ok);
        assert!(report.geometry.double_offset_suspected, "must flag double-offset shrinkage");
        assert_eq!(report.geometry.missed_holes_count, 1, "must flag missed hole");
        assert!(!report.parity.tool_set_match, "must flag missing T02");
        assert!(!report.cycle_time_ok, "must flag >10% cycle-time drift");
    }

    #[test]
    fn milling_verifier_catches_z_gouge_overcut() {
        let legacy_nc = sample_pocket_nc(20.0, 12.0, -5.0, 1000.0, false);
        let gouge_nc = sample_pocket_nc(20.0, 12.0, -8.5, 1000.0, false);
        let mut dias = BTreeMap::new();
        dias.insert(1, 10.0);

        let report = verify_milling_parity_and_geometry(
            &MillingGeomVerifyInput {
                legacy_setups_nc: vec![("Setup 1".into(), legacy_nc)],
                clearnc_setups_nc: vec![("Setup 1".into(), gouge_nc)],
                tool_diameters_mm: dias,
                stock_size_mm: Some([100.0, 60.0, 20.0]),
                target_part_bounds: None,
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );

        assert!(!report.geometry_ok);
        assert!(report.geometry.max_overcut_mm >= 3.4);
        assert!(report.findings.iter().any(|f| f.code == "material_overcut_gouge"));
    }

    #[test]
    fn lathe_verifier_passes_matching_nc_and_catches_gouge_and_missing_thread() {
        let legacy_lathe = "\
%\n\
O5001\n\
G21 G18 G40 G80 G99\n\
G54\n\
G50 S2500\n\
T0101\n\
G96 S180 M03\n\
G00 X42.0 Z2.0\n\
G01 X-0.5 Z0.0 F0.18\n\
G00 X32.0 Z1.0\n\
G01 Z-30.0 F0.20\n\
G01 X40.0 Z-30.0\n\
G00 X100.0 Z50.0\n\
T0505\n\
G97 S800 M03\n\
G00 X24.0 Z2.0\n\
G76 P020060 Q50 R0.05\n\
G76 X22.05 Z-18.0 R0 P975 Q250 F1.5\n\
G00 X100.0 Z50.0\n\
M05\n\
M30\n\
%";
        let mut roles = BTreeMap::new();
        roles.insert(1, "od_rough".into());
        roles.insert(5, "od_thread".into());
        let target_od = vec![LatheTargetSegment {
            z_from_mm: 0.0,
            z_to_mm: -30.0,
            dia_from_mm: 32.0,
            dia_to_mm: 32.0,
            kind: "cylinder".into(),
            is_curved: false,
        }];

        let pass_rep = verify_lathe_parity_and_geometry(
            &LatheGeomVerifyInput {
                legacy_nc: legacy_lathe.into(),
                clearnc_nc: legacy_lathe.into(),
                controller: "syntec_22ta".into(),
                bar_dia_mm: 42.0,
                bar_length_mm: 60.0,
                expected_setup_count: 1,
                tool_roles_by_station: roles.clone(),
                tool_nose_radii_by_station: BTreeMap::new(),
                target_outside_profile: target_od.clone(),
                target_inside_profile: vec![],
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(pass_rep.overall_ok, "expected matching lathe NC to pass: {:?}", pass_rep.findings);

        // Now gouge OD to Ø26 instead of Ø32 and drop G76 thread!
        let bad_clearnc = "\
%\n\
O5001\n\
G21 G18 G40 G80 G99\n\
G54\n\
G50 S2500\n\
T0101\n\
G96 S180 M03\n\
G00 X42.0 Z2.0\n\
G01 X-0.5 Z0.0 F0.18\n\
G00 X26.0 Z1.0\n\
G01 Z-30.0 F0.20\n\
G01 X40.0 Z-30.0\n\
G00 X100.0 Z50.0\n\
M05\n\
M30\n\
%";
        let fail_rep = verify_lathe_parity_and_geometry(
            &LatheGeomVerifyInput {
                legacy_nc: legacy_lathe.into(),
                clearnc_nc: bad_clearnc.into(),
                controller: "syntec_22ta".into(),
                bar_dia_mm: 42.0,
                bar_length_mm: 60.0,
                expected_setup_count: 1,
                tool_roles_by_station: roles,
                tool_nose_radii_by_station: BTreeMap::new(),
                target_outside_profile: target_od,
                target_inside_profile: vec![],
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(!fail_rep.overall_ok);
        assert!(fail_rep.geometry.max_overcut_mm >= 2.9, "must detect 3mm radial gouge");
        assert!(fail_rep.findings.iter().any(|f| f.code == "lathe_missing_thread_cycle"));
        assert!(!fail_rep.parity.tool_set_match);
    }

    #[test]
    fn lathe_verifier_handles_front_leadin_groove_width_and_partoff_while_catching_real_gouges() {
        let legacy_nc = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S3500\n\
T0101\n\
G96 S215 M03\n\
G00 X44.0 Z3.3\n\
G01 X-1.0 Z3.3 F0.25\n\
G00 X32.0 Z0.0\n\
G01 X32.0 Z-40.0 F0.25\n\
T0303\n\
G96 S115 M03\n\
G00 X34.0 Z-18.8\n\
G01 X26.0 Z-18.8 F0.085\n\
G00 X34.0 Z-18.6\n\
G01 X26.0 Z-18.6 F0.085\n\
T0505\n\
G96 S100 M03\n\
G00 X44.0 Z-43.0\n\
G01 X0.0 Z-43.0 F0.085\n\
G00 X44.0 Z-43.0\n\
M05\n\
M30\n\
%";
        // ClearNC: diagonal Z=+2->0 lead-in, front-edge 2mm groove at -16.6/-16.8, front-edge part-off at -40.0
        let clean_clearnc = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S3500\n\
T0101\n\
G96 S215 M03\n\
G00 X3.2 Z2.0\n\
G01 X-0.8 Z0.0 F0.25\n\
G01 X32.0 Z0.0 F0.25\n\
G01 X32.0 Z-40.0 F0.25\n\
T0303\n\
G96 S115 M03\n\
G00 X34.0 Z-16.6\n\
G01 X26.0 Z-16.6 F0.085\n\
G00 X34.0 Z-16.8\n\
G01 X26.0 Z-16.8 F0.085\n\
T0505\n\
G96 S100 M03\n\
G00 X44.0 Z-40.0\n\
G01 X0.0 Z-40.0 F0.085\n\
G00 X44.0 Z-40.0\n\
M05\n\
M30\n\
%";
        let mut roles = BTreeMap::new();
        roles.insert(1, "od_rough".into());
        roles.insert(3, "od_groove".into());
        roles.insert(5, "part_off".into());
        let target_od = vec![
            LatheTargetSegment {
                z_from_mm: -16.6,
                z_to_mm: 0.0,
                dia_from_mm: 32.0,
                dia_to_mm: 32.0,
                kind: "od_cylinder".into(),
                is_curved: false,
            },
            LatheTargetSegment {
                z_from_mm: -18.8,
                z_to_mm: -16.6,
                dia_from_mm: 26.0,
                dia_to_mm: 26.0,
                kind: "od_cylinder".into(),
                is_curved: false,
            },
            LatheTargetSegment {
                z_from_mm: -40.0,
                z_to_mm: -18.8,
                dia_from_mm: 32.0,
                dia_to_mm: 32.0,
                kind: "od_cylinder".into(),
                is_curved: false,
            },
        ];

        let mk_input = |clr: &str| LatheGeomVerifyInput {
            legacy_nc: legacy_nc.into(),
            clearnc_nc: clr.into(),
            controller: "syntec_22ta".into(),
            bar_dia_mm: 40.0,
            bar_length_mm: 65.0,
            expected_setup_count: 1,
            tool_roles_by_station: roles.clone(),
            tool_nose_radii_by_station: BTreeMap::new(),
            target_outside_profile: target_od.clone(),
            target_inside_profile: vec![],
            clearnc_simulation: None,
            clearnc_estimated_seconds: None,
            legacy_estimated_seconds: None,
        };

        let pass = verify_lathe_parity_and_geometry(&mk_input(clean_clearnc), &GeomVerifyTolerances::default());
        assert!(pass.overall_ok, "expected geometrically equivalent groove+part-off to pass: {:?}", pass.findings);

        // Real 0.25mm radial OD gouge inside Z <= 0 (Ø31.5 vs Ø32.0) MUST still fail loudly.
        let od_gouge = clean_clearnc.replace("G01 X32.0 Z-40.0 F0.25", "G01 X31.5 Z-40.0 F0.25");
        let rep_gouge = verify_lathe_parity_and_geometry(&mk_input(&od_gouge), &GeomVerifyTolerances::default());
        assert!(!rep_gouge.geometry_ok);
        assert!(rep_gouge.findings.iter().any(|f| f.code == "lathe_radial_overcut_gouge"));

        // Misplaced groove (Z=-12.0 instead of -16.6) MUST fail loudly.
        let bad_groove = clean_clearnc
            .replace("Z-16.6", "Z-12.0")
            .replace("Z-16.8", "Z-12.2");
        let rep_grv = verify_lathe_parity_and_geometry(&mk_input(&bad_groove), &GeomVerifyTolerances::default());
        assert!(!rep_grv.geometry_ok);
        assert!(rep_grv.findings.iter().any(|f| f.code == "lathe_radial_overcut_gouge"));

        // Part-off cutting into the finished part (Z=-35.0 instead of -40.0) MUST fail loudly.
        let bad_partoff = clean_clearnc.replace("Z-40.0\nG01 X0.0 Z-40.0", "Z-35.0\nG01 X0.0 Z-35.0");
        let rep_po = verify_lathe_parity_and_geometry(&mk_input(&bad_partoff), &GeomVerifyTolerances::default());
        assert!(!rep_po.geometry_ok);
        assert!(rep_po.findings.iter().any(|f| f.code == "lathe_part_off_z_mismatch"));
    }

    #[test]
    fn lathe_verifier_cycle_time_catches_slow_overfeed_and_overspeed_regressions() {
        // Legacy does 4 roughing passes at G96 S180 F0.20; ClearNC does 2 cleaner passes.
        let legacy_nc = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S2500\n\
T0101\n\
G96 S180 M03\n\
G00 X38.0 Z2.0\n\
G01 X38.0 Z-40.0 F0.20\n\
G00 X36.0 Z2.0\n\
G01 X36.0 Z-40.0 F0.20\n\
G00 X34.0 Z2.0\n\
G01 X34.0 Z-40.0 F0.20\n\
G00 X32.0 Z2.0\n\
G01 X32.0 Z-40.0 F0.20\n\
M05\n\
M30\n\
%";
        let faster_matched_params = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S2500\n\
T0101\n\
G96 S180 M03\n\
G00 X36.0 Z2.0\n\
G01 X36.0 Z-40.0 F0.20\n\
G00 X32.0 Z2.0\n\
G01 X32.0 Z-40.0 F0.20\n\
M05\n\
M30\n\
%";
        let slower_bad_feed = legacy_nc.replace("F0.20", "F0.10");
        let faster_overfeed = faster_matched_params.replace("F0.20", "F0.45");
        let faster_overspeed = faster_matched_params.replace("G96 S180", "G96 S320");

        let mut roles = BTreeMap::new();
        roles.insert(1, "od_rough".into());
        let mk = |clr: &str| LatheGeomVerifyInput {
            legacy_nc: legacy_nc.into(),
            clearnc_nc: clr.into(),
            controller: "syntec_22ta".into(),
            bar_dia_mm: 40.0,
            bar_length_mm: 60.0,
            expected_setup_count: 1,
            tool_roles_by_station: roles.clone(),
            tool_nose_radii_by_station: BTreeMap::new(),
            target_outside_profile: vec![],
            target_inside_profile: vec![],
            clearnc_simulation: None,
            clearnc_estimated_seconds: None,
            legacy_estimated_seconds: None,
        };

        let ok_fast = verify_lathe_parity_and_geometry(&mk(faster_matched_params), &GeomVerifyTolerances::default());
        assert!(ok_fast.cycle_time_ok, "faster roughing at identical Vc/F should pass: {:?}", ok_fast.findings);
        assert!(ok_fast.findings.iter().any(|f| f.code == "lathe_cycle_time_faster_than_legacy"));

        let err_slow = verify_lathe_parity_and_geometry(&mk(&slower_bad_feed), &GeomVerifyTolerances::default());
        assert!(!err_slow.cycle_time_ok, "slower regression must fail");
        assert!(err_slow.findings.iter().any(|f| f.code == "lathe_cycle_time_drift_exceeded"));

        let err_overfeed = verify_lathe_parity_and_geometry(&mk(&faster_overfeed), &GeomVerifyTolerances::default());
        assert!(!err_overfeed.cycle_time_ok, "overfeed speedup must fail");
        assert!(err_overfeed.findings.iter().any(|f| f.code == "lathe_cycle_time_drift_exceeded"));

        let err_overspeed = verify_lathe_parity_and_geometry(&mk(&faster_overspeed), &GeomVerifyTolerances::default());
        assert!(!err_overspeed.cycle_time_ok, "overspeed speedup must fail");
        assert!(err_overspeed.findings.iter().any(|f| f.code == "lathe_cycle_time_drift_exceeded"));
    }

    #[test]
    fn lathe_verifier_multi_groove_same_station_infers_blade_width_per_groove_and_catches_misplaced() {
        // Two separate OD grooves on the same turret station T03 (1.5mm blade):
        // Groove 1: Z=[-14.0, -12.5] (1.5mm wide, Ø27.9); Groove 2: Z=[-107.0, -105.0] (2.0mm wide, Ø37.0).
        let legacy_nc = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S3500\n\
T0101\n\
G96 S215 M03\n\
G00 X40.0 Z2.0\n\
G01 X30.0 Z0.0 F0.25\n\
G01 X30.0 Z-30.0 F0.25\n\
G01 X40.0 Z-30.0 F0.25\n\
G01 X40.0 Z-115.0 F0.25\n\
T0303\n\
G96 S115 M03\n\
G00 X34.0 Z-14.0\n\
G01 X27.9 Z-14.0 F0.085\n\
G00 X34.0 Z-14.0\n\
G00 X44.0 Z-107.0\n\
G01 X37.0 Z-107.0 F0.085\n\
G00 X44.0 Z-107.0\n\
G00 X44.0 Z-106.5\n\
G01 X37.0 Z-106.5 F0.085\n\
G00 X44.0 Z-106.5\n\
M05\n\
M30\n\
%";
        let clean_clearnc = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S3500\n\
T0101\n\
G96 S215 M03\n\
G00 X40.0 Z2.0\n\
G01 X30.0 Z0.0 F0.25\n\
G01 X30.0 Z-30.0 F0.25\n\
G01 X40.0 Z-30.0 F0.25\n\
G01 X40.0 Z-115.0 F0.25\n\
T0303\n\
G96 S115 M03\n\
G00 X34.0 Z-12.5\n\
G01 X27.9 Z-12.5 F0.085\n\
G00 X34.0 Z-12.5\n\
G00 X44.0 Z-105.0\n\
G01 X37.0 Z-105.0 F0.085\n\
G00 X44.0 Z-105.0\n\
G00 X44.0 Z-105.5\n\
G01 X37.0 Z-105.5 F0.085\n\
G00 X44.0 Z-105.5\n\
M05\n\
M30\n\
%";
        let mut roles = BTreeMap::new();
        roles.insert(1, "od_finish".into());
        roles.insert(3, "groove_external".into());
        let target_od = vec![
            LatheTargetSegment { z_from_mm: 0.0, z_to_mm: -12.5, dia_from_mm: 30.0, dia_to_mm: 30.0, kind: "od_cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -12.5, z_to_mm: -14.0, dia_from_mm: 27.9, dia_to_mm: 27.9, kind: "od_cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -14.0, z_to_mm: -30.0, dia_from_mm: 30.0, dia_to_mm: 30.0, kind: "od_cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -30.0, z_to_mm: -105.0, dia_from_mm: 40.0, dia_to_mm: 40.0, kind: "od_cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -105.0, z_to_mm: -107.0, dia_from_mm: 37.0, dia_to_mm: 37.0, kind: "od_cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -107.0, z_to_mm: -115.0, dia_from_mm: 40.0, dia_to_mm: 40.0, kind: "od_cylinder".into(), is_curved: false },
        ];
        let mk = |clr: &str| LatheGeomVerifyInput {
            legacy_nc: legacy_nc.into(),
            clearnc_nc: clr.into(),
            controller: "syntec_22ta".into(),
            bar_dia_mm: 50.0,
            bar_length_mm: 120.0,
            expected_setup_count: 1,
            tool_roles_by_station: roles.clone(),
            tool_nose_radii_by_station: BTreeMap::new(),
            target_outside_profile: target_od.clone(),
            target_inside_profile: vec![],
            clearnc_simulation: None,
            clearnc_estimated_seconds: None,
            legacy_estimated_seconds: None,
        };

        let ok_rep = verify_lathe_parity_and_geometry(&mk(clean_clearnc), &GeomVerifyTolerances::default());
        assert!(ok_rep.overall_ok, "Aligned multi-groove T03 should pass: {:?}", ok_rep.findings);

        // Shifting Groove 2 by 1.0mm into the Ø40 wall MUST still fail loudly!
        let shifted = clean_clearnc
            .replace("Z-105.0", "Z-106.0")
            .replace("Z-105.5", "Z-106.5");
        let err_rep = verify_lathe_parity_and_geometry(&mk(&shifted), &GeomVerifyTolerances::default());
        assert!(!err_rep.geometry_ok, "Shifted multi-groove must fail geometry");
        assert!(err_rep.findings.iter().any(|f| f.code == "lathe_radial_overcut_gouge"));
    }

    #[test]
    fn lathe_verifier_circular_nose_roll_passes_and_still_catches_real_od_gouge() {
        // Legacy uses mitered sharp 90deg step corners; ClearNC rolls the R0.8mm insert nose
        // around the convex 90deg step corner via G03 X32.0 Z-20.8 R0.8 (imaginary tip arc).
        let legacy_nc = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S2500\n\
T0101\n\
G96 S180 M03\n\
G00 X24.0 Z2.0\n\
G01 X24.0 Z0.0 F0.20\n\
G01 X24.0 Z-20.0 F0.20\n\
G01 X32.0 Z-20.0 F0.20\n\
G01 X32.0 Z-40.0 F0.20\n\
G01 X40.0 Z-40.0 F0.20\n\
G01 X40.0 Z-55.0 F0.20\n\
M05\n\
M30\n\
%";
        let clearnc_roll = "\
%\n\
O5001\n\
G21 G18 G40 G99\n\
G54\n\
G50 S2500\n\
T0101\n\
G96 S180 M03\n\
G00 X24.0 Z2.0\n\
G01 X24.0 Z0.0 F0.20\n\
G01 X24.0 Z-20.0 F0.20\n\
G01 X30.4 Z-20.0 F0.20\n\
G03 X32.0 Z-20.8 R0.8 F0.20\n\
G01 X32.0 Z-40.0 F0.20\n\
G01 X38.4 Z-40.0 F0.20\n\
G03 X40.0 Z-40.8 R0.8 F0.20\n\
G01 X40.0 Z-55.0 F0.20\n\
M05\n\
M30\n\
%";
        let mut roles = BTreeMap::new();
        roles.insert(1, "od_finish".into());
        let mut nose_radii = BTreeMap::new();
        nose_radii.insert(1, 0.8);
        let target_od = vec![
            LatheTargetSegment { z_from_mm: 0.0, z_to_mm: -20.0, dia_from_mm: 24.0, dia_to_mm: 24.0, kind: "cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -20.0, z_to_mm: -40.0, dia_from_mm: 32.0, dia_to_mm: 32.0, kind: "cylinder".into(), is_curved: false },
            LatheTargetSegment { z_from_mm: -40.0, z_to_mm: -55.0, dia_from_mm: 40.0, dia_to_mm: 40.0, kind: "cylinder".into(), is_curved: false },
        ];
        let mk = |clr: &str| LatheGeomVerifyInput {
            legacy_nc: legacy_nc.into(),
            clearnc_nc: clr.into(),
            controller: "syntec_22ta".into(),
            bar_dia_mm: 45.0,
            bar_length_mm: 75.0,
            expected_setup_count: 1,
            tool_roles_by_station: roles.clone(),
            tool_nose_radii_by_station: nose_radii.clone(),
            target_outside_profile: target_od.clone(),
            target_inside_profile: vec![],
            clearnc_simulation: None,
            clearnc_estimated_seconds: None,
            legacy_estimated_seconds: None,
        };

        let ok_rep = verify_lathe_parity_and_geometry(&mk(clearnc_roll), &GeomVerifyTolerances::default());
        assert!(ok_rep.overall_ok, "G03 R0.8 nose-compensated corner roll must pass cleanly: {:?}", ok_rep.findings);
        assert!(ok_rep.geometry.max_overcut_mm <= 0.02, "expected ~0 gouge, got {}", ok_rep.geometry.max_overcut_mm);

        // Genuine 0.5mm radial OD gouge (X31.0 instead of X32.0) MUST still be caught strictly!
        let real_gouge = clearnc_roll.replace("G01 X32.0 Z-40.0", "G01 X31.0 Z-40.0");
        let err_rep = verify_lathe_parity_and_geometry(&mk(&real_gouge), &GeomVerifyTolerances::default());
        assert!(!err_rep.geometry_ok, "Genuine OD gouge must still fail with circular nose simulation");
        assert!(err_rep.findings.iter().any(|f| f.code == "lathe_radial_overcut_gouge"));
    }

    #[test]
    fn milling_faster_cycle_time_downgrades_to_warning_only_with_opt_and_clean_geom_sim() {
        let legacy_nc = sample_pocket_nc(20.0, 12.0, -5.0, 800.0, false);
        // Same exact geometry cut 40% faster (F1400 vs F800) with adaptive step comment
        let faster_opt_nc = sample_pocket_nc(20.0, 12.0, -5.0, 1400.0, false)
            .replace("G54\n", "G54\n(STEP 1: S1 - Pocket (Adaptive))\n");
        let faster_plain_nc = sample_pocket_nc(20.0, 12.0, -5.0, 1400.0, false);
        let slower_opt_nc = sample_pocket_nc(20.0, 12.0, -5.0, 500.0, false)
            .replace("G54\n", "G54\n(STEP 1: S1 - Pocket (Adaptive))\n");
        let faster_gouge_opt_nc = sample_pocket_nc(20.0, 12.0, -8.5, 1400.0, false)
            .replace("G54\n", "G54\n(STEP 1: S1 - Pocket (Adaptive))\n");

        let mut dias = BTreeMap::new();
        dias.insert(1, 10.0);

        let clean_sim = serde_json::json!({
            "ok": true,
            "collisions": [],
            "setups": [{
                "segments": [{ "op_kind": "rest_pocket", "step_title": "S2 - Rest Pocket" }]
            }]
        });
        let collision_sim = serde_json::json!({
            "ok": false,
            "collisions": [{ "code": "CNC-SIM01", "message": "rapid into stock" }],
            "setups": [{
                "segments": [{ "op_kind": "rest_pocket", "step_title": "S2 - Rest Pocket" }]
            }]
        });

        let run = |clr_nc: String, sim: Option<Value>| {
            verify_milling_parity_and_geometry(
                &MillingGeomVerifyInput {
                    legacy_setups_nc: vec![("Setup 1".into(), legacy_nc.clone())],
                    clearnc_setups_nc: vec![("Setup 1".into(), clr_nc)],
                    tool_diameters_mm: dias.clone(),
                    stock_size_mm: Some([100.0, 60.0, 20.0]),
                    target_part_bounds: None,
                    clearnc_simulation: sim,
                    clearnc_estimated_seconds: None,
                    legacy_estimated_seconds: None,
                },
                &GeomVerifyTolerances::default(),
            )
        };

        // 1. Faster + geometry_ok + sim_ok + adaptive comment -> Warning (passes overall_ok!)
        let rep_ok_comment = run(faster_opt_nc.clone(), None);
        assert!(rep_ok_comment.overall_ok, "faster + opt + clean geom/sim must pass: {:?}", rep_ok_comment.findings);
        assert!(rep_ok_comment.cycle_time_ok);
        assert!(rep_ok_comment.geometry_ok);
        assert!(rep_ok_comment.sim_ok);
        assert!(
            rep_ok_comment.findings.iter().any(|f| {
                f.category == "cycle_time"
                    && f.severity == FindingSeverity::Warning
                    && f.code == "cycle_time_faster_with_optimization"
            }),
            "expected Warning finding for faster optimization: {:?}",
            rep_ok_comment.findings
        );

        // 1b. Faster + clean simulation containing `rest_pocket` op_kind (even without comment) -> Warning & pass!
        let rep_ok_sim = run(faster_plain_nc.clone(), Some(clean_sim));
        assert!(rep_ok_sim.overall_ok, "faster + rest_pocket sim + clean geom must pass: {:?}", rep_ok_sim.findings);
        assert!(rep_ok_sim.cycle_time_ok);
        assert!(rep_ok_sim.findings.iter().any(|f| f.category == "cycle_time" && f.severity == FindingSeverity::Warning));

        // 2. Faster WITHOUT any v0.19 optimization -> MUST stay Error!
        let rep_no_opt = run(faster_plain_nc, None);
        assert!(!rep_no_opt.overall_ok);
        assert!(!rep_no_opt.cycle_time_ok);
        assert!(rep_no_opt.findings.iter().any(|f| f.category == "cycle_time" && f.severity == FindingSeverity::Error));

        // 3. Slower WITH optimization -> MUST stay Error!
        let rep_slower = run(slower_opt_nc, None);
        assert!(!rep_slower.overall_ok);
        assert!(!rep_slower.cycle_time_ok);
        assert!(rep_slower.findings.iter().any(|f| f.category == "cycle_time" && f.severity == FindingSeverity::Error));

        // 4. Faster WITH optimization BUT geometry gouge defect -> MUST stay Error!
        let rep_gouge = run(faster_gouge_opt_nc, None);
        assert!(!rep_gouge.overall_ok);
        assert!(!rep_gouge.geometry_ok);
        assert!(!rep_gouge.cycle_time_ok);
        assert!(rep_gouge.findings.iter().any(|f| f.category == "geometry" && f.severity == FindingSeverity::Error));
        assert!(rep_gouge.findings.iter().any(|f| f.category == "cycle_time" && f.severity == FindingSeverity::Error));

        // 5. Faster WITH optimization BUT simulation collision -> MUST stay Error!
        let rep_sim_err = run(faster_opt_nc, Some(collision_sim));
        assert!(!rep_sim_err.overall_ok);
        assert!(!rep_sim_err.sim_ok);
        assert!(!rep_sim_err.cycle_time_ok);
        assert!(rep_sim_err.findings.iter().any(|f| f.category == "simulation" && f.severity == FindingSeverity::Error));
        assert!(rep_sim_err.findings.iter().any(|f| f.category == "cycle_time" && f.severity == FindingSeverity::Error));
    }

    #[test]
    fn milling_verifier_ignores_air_leadin_outside_stock_while_catching_in_stock_gouge() {
        // Stock is 100x60x20 (X[-50,50], Y[-30,30]); Ø16 endmill (R=8) cuts outer profile 96x58
        // (centerline X[-56,56], Y[-37,37]). ClearNC adds a 4mm tangential lead-in arc at Y=+41
        // strictly in air outside raw stock (41 - 8 = 33 > 30).
        let legacy_nc = "\
%\nO1001\nG21 G17 G40 G49 G80 G90 G94\nG54\n\
T01 M06\nS6000 M03\nG00 X0.0 Y37.0\nG00 G43 H01 Z25.0\n\
G01 Z-10.0 F500.0\nG01 X56.0 F1500.0\nY-37.0\nX-56.0\nY37.0\nX0.0\n\
G00 Z25.0\nM05\nM30\n%";
        let clearnc_air_leadin_nc = "\
%\nO1001\nG21 G17 G40 G49 G80 G90 G94\nG54\n\
T01 M06\nS6000 M03\nG00 X-4.0 Y41.0\nG00 G43 H01 Z25.0\n\
G01 Z-10.0 F500.0\nG03 X0.0 Y37.0 I4.0 J0.0 F1500.0\n\
G01 X56.0\nY-37.0\nX-56.0\nY37.0\nX0.0\nG03 X4.0 Y41.0 I0.0 J4.0\n\
G00 Z25.0\nM05\nM30\n%";
        let clearnc_in_stock_gouge_nc = "\
%\nO1001\nG21 G17 G40 G49 G80 G90 G94\nG54\n\
T01 M06\nS6000 M03\nG00 X0.0 Y32.0\nG00 G43 H01 Z25.0\n\
G01 Z-10.0 F500.0\nG01 X51.0 F1500.0\nY-32.0\nX-51.0\nY32.0\nX0.0\n\
G00 Z25.0\nM05\nM30\n%";

        let mut dias = BTreeMap::new();
        dias.insert(1, 16.0);

        let ok_rep = verify_milling_parity_and_geometry(
            &MillingGeomVerifyInput {
                legacy_setups_nc: vec![("Setup 1".into(), legacy_nc.into())],
                clearnc_setups_nc: vec![("Setup 1".into(), clearnc_air_leadin_nc.into())],
                tool_diameters_mm: dias.clone(),
                stock_size_mm: Some([100.0, 60.0, 20.0]),
                target_part_bounds: None,
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(ok_rep.overall_ok, "air-only lead-in outside raw stock must pass: {:?}", ok_rep.findings);
        assert!(ok_rep.geometry_ok);

        let gouge_rep = verify_milling_parity_and_geometry(
            &MillingGeomVerifyInput {
                legacy_setups_nc: vec![("Setup 1".into(), legacy_nc.into())],
                clearnc_setups_nc: vec![("Setup 1".into(), clearnc_in_stock_gouge_nc.into())],
                tool_diameters_mm: dias,
                stock_size_mm: Some([100.0, 60.0, 20.0]),
                target_part_bounds: None,
                clearnc_simulation: None,
                clearnc_estimated_seconds: None,
                legacy_estimated_seconds: None,
            },
            &GeomVerifyTolerances::default(),
        );
        assert!(!gouge_rep.geometry_ok, "in-stock wall overcut must still fail");
        assert!(gouge_rep.findings.iter().any(|f| f.code == "material_overcut_gouge"));
    }
}
