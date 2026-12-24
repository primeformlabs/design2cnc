//! Public serializable IR types for 5-axis (3+2 indexed + simultaneous RTCP) CAM planning.
//!
//! Designed to map cleanly to ClearNC v0.29.0 `flavor: mill_5axis` DSL without coupling
//! `d2cnc-5axis-cam` to `clearnc` or `sc-occ`.

use d2cnc_mfg_model::ClearncVertex2D;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Errors returned by [`crate::plan_mill5_part`].
#[derive(Clone, Debug, PartialEq, Error)]
pub enum Mill5PlanError {
    #[error("part model has no faces to plan")]
    EmptyModel,
    #[error("invalid 5-axis plan request: {0}")]
    InvalidRequest(String),
    #[error("unsupported 5-axis kinematics: {0}")]
    UnsupportedKinematics(String),
    #[error("no accessible machining faces within machine rotary/workholding limits: {0}")]
    NoAccessibleFaces(String),
    #[error("required 5-axis tooling unavailable: {0}")]
    ToolingUnavailable(String),
    #[error("tilted stock + riser exceeds machine travel limits: {0}")]
    TravelExceeded(String),
    #[error("geometry evaluation error: {0}")]
    Geometry(String),
}

/// Supported ClearNC `mill_5axis` kinematic archetypes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Mill5Kinematics {
    #[default]
    TrunnionAc,
    TrunnionBc,
    HeadTableBc,
}

impl Mill5Kinematics {
    /// Exact ClearNC `machine { kinematics: ... }` identifier.
    #[inline]
    pub const fn as_clearnc_str(self) -> &'static str {
        match self {
            Self::TrunnionAc => "trunnion_ac",
            Self::TrunnionBc => "trunnion_bc",
            Self::HeadTableBc => "head_table_bc",
        }
    }

    /// Parse from ClearNC / user string (case-insensitive).
    pub fn from_str_lossy(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "trunnion_ac" | "ac" | "table_table_ac" => Some(Self::TrunnionAc),
            "trunnion_bc" | "bc" | "table_table_bc" => Some(Self::TrunnionBc),
            "head_table_bc" | "head_bc" => Some(Self::HeadTableBc),
            _ => None,
        }
    }

    /// True when the primary tilting rotary axis is `B` (rather than `A`).
    #[inline]
    pub const fn uses_b_axis(self) -> bool {
        matches!(self, Self::TrunnionBc | Self::HeadTableBc)
    }
}

/// 5-axis CNC machine envelope, rotary limits, and spindle capabilities.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5MachineSpec {
    #[serde(default = "default_controller")]
    pub controller: String,
    #[serde(default)]
    pub kinematics: Mill5Kinematics,
    /// `[min_deg, max_deg]` for rotary A-axis.
    #[serde(default = "default_a_limits")]
    pub a_limits_deg: [f64; 2],
    /// `[min_deg, max_deg]` for rotary B-axis.
    #[serde(default = "default_b_limits")]
    pub b_limits_deg: [f64; 2],
    /// `[min_deg, max_deg]` for rotary C-axis.
    #[serde(default = "default_c_limits")]
    pub c_limits_deg: [f64; 2],
    /// Linear travels `[X, Y, Z]` in millimetres.
    #[serde(default = "default_travels")]
    pub travels_mm: [f64; 3],
    #[serde(default = "default_max_rpm")]
    pub max_rpm: f64,
    #[serde(default = "default_max_feed")]
    pub max_feed_mm_min: f64,
    #[serde(default = "default_spindle_power_kw")]
    pub spindle_power_kw: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_torque_nm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub trunnion_dia_mm: Option<f64>,
    /// Mirrors ClearNC machine profile's `remap_rotary_to_limits`.
    #[serde(default)]
    pub remap_rotary_to_limits: bool,
}

impl Default for Mill5MachineSpec {
    fn default() -> Self {
        Self {
            controller: default_controller(),
            kinematics: Mill5Kinematics::TrunnionAc,
            a_limits_deg: default_a_limits(),
            b_limits_deg: default_b_limits(),
            c_limits_deg: default_c_limits(),
            travels_mm: default_travels(),
            max_rpm: default_max_rpm(),
            max_feed_mm_min: default_max_feed(),
            spindle_power_kw: default_spindle_power_kw(),
            base_rpm: Some(1500.0),
            max_torque_nm: Some(95.0),
            trunnion_dia_mm: Some(500.0),
            remap_rotary_to_limits: false,
        }
    }
}

impl Mill5MachineSpec {
    /// Active tilt axis `[min_deg, max_deg]` according to [`Self::kinematics`].
    #[inline]
    pub fn primary_tilt_limits_deg(&self) -> [f64; 2] {
        if self.kinematics.uses_b_axis() {
            self.b_limits_deg
        } else {
            self.a_limits_deg
        }
    }
}

/// ClearNC `mill_5axis` cutting tool family.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mill5ToolKind {
    FaceMill,
    FlatEndMill,
    BullNoseEndMill,
    BallEndMill,
    ChamferMill,
    SpotDrill,
    CenterDrill,
    TwistDrill,
    Reamer,
    BoreHead,
    RigidTap,
    ThreadMill,
}

impl Mill5ToolKind {
    /// Exact ClearNC `tool <id> { type: ... }` keyword.
    #[inline]
    pub const fn as_clearnc_str(self) -> &'static str {
        match self {
            Self::FaceMill => "face_mill",
            Self::FlatEndMill => "flat_end_mill",
            Self::BullNoseEndMill => "bull_nose_end_mill",
            Self::BallEndMill => "ball_end_mill",
            Self::ChamferMill => "chamfer_mill",
            Self::SpotDrill => "spot_drill",
            Self::CenterDrill => "center_drill",
            Self::TwistDrill => "twist_drill",
            Self::Reamer => "reamer",
            Self::BoreHead => "bore_head",
            Self::RigidTap => "rigid_tap",
            Self::ThreadMill => "thread_mill",
        }
    }
}

/// One 5-axis tool definition (input crib entry or emitted plan tool).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5ToolCribEntry {
    pub id: String,
    pub kind: Mill5ToolKind,
    pub diameter_mm: f64,
    #[serde(default = "default_flutes")]
    pub flutes: u32,
    pub flute_len_mm: f64,
    pub reach_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shank_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gauge_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub corner_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle_deg: Option<f64>,
    #[serde(default = "default_true")]
    pub center_cutting: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_depth_mm: Option<f64>,
    #[serde(default = "default_tool_material")]
    pub material: String,
    #[serde(default = "default_coolant")]
    pub coolant_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pocket: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub h_offset: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub d_offset: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub catalog_id: Option<String>,
    #[serde(default = "default_true")]
    pub owned: bool,
}

/// Requested stock form preference.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Mill5StockForm {
    #[default]
    Auto,
    Block,
    DovetailBlock,
    Cylinder,
    Tube,
}

/// Resolved stock specification in Op 1 stock-top-center coordinates (`Z in [-H, 0]`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "form", rename_all = "snake_case")]
pub enum Mill5StockSpec {
    Block {
        size_mm: [f64; 3],
    },
    DovetailBlock {
        size_mm: [f64; 3],
        dovetail_height_mm: f64,
        dovetail_angle_deg: f64,
    },
    Cylinder {
        dia_mm: f64,
        height_mm: f64,
        axis: String,
    },
    Tube {
        od_mm: f64,
        id_mm: f64,
        length_mm: f64,
        axis: String,
    },
}

impl Mill5StockSpec {
    /// Axis-aligned bounding extents `[X, Y, Z]` in millimetres.
    pub fn bounding_size_mm(&self) -> [f64; 3] {
        match *self {
            Self::Block { size_mm } | Self::DovetailBlock { size_mm, .. } => size_mm,
            Self::Cylinder {
                dia_mm, height_mm, ..
            } => [dia_mm, dia_mm, height_mm],
            Self::Tube {
                od_mm, length_mm, ..
            } => [od_mm, od_mm, length_mm],
        }
    }

    /// Stock total height along Z in millimetres.
    pub fn height_mm(&self) -> f64 {
        self.bounding_size_mm()[2]
    }

    /// Space diagonal of stock bounding box in millimetres.
    pub fn diagonal_mm(&self) -> f64 {
        let [x, y, z] = self.bounding_size_mm();
        (x * x + y * y + z * z).sqrt()
    }

    /// Bounding radius measured from stock top-center `(0, 0, 0)` (matches ClearNC `CNC-5X02` `stock_rad`).
    pub fn bounding_radius_mm(&self) -> f64 {
        match *self {
            Self::Block { size_mm } | Self::DovetailBlock { size_mm, .. } => {
                ((size_mm[0] * 0.5).powi(2) + (size_mm[1] * 0.5).powi(2) + size_mm[2].powi(2))
                    .sqrt()
            }
            Self::Cylinder {
                dia_mm, height_mm, ..
            } => (0.5 * dia_mm).hypot(height_mm),
            Self::Tube {
                od_mm, length_mm, ..
            } => (0.5 * od_mm).hypot(length_mm),
        }
    }
}

/// 5-axis workholding device type matching ClearNC `mill_5axis`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Mill5WorkholdingKind {
    #[default]
    DovetailVise,
    FiveAxisVise,
    ZeroPointChuck,
    Riser,
}

impl Mill5WorkholdingKind {
    #[inline]
    pub const fn as_clearnc_str(self) -> &'static str {
        match self {
            Self::DovetailVise => "dovetail_vise",
            Self::FiveAxisVise => "five_axis_vise",
            Self::ZeroPointChuck => "zero_point_chuck",
            Self::Riser => "riser",
        }
    }
}

/// Resolved 5-axis workholding envelope in Op 1 stock-top-center coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5WorkholdingSpec {
    pub kind: Mill5WorkholdingKind,
    /// Negative Z coordinate (mm) where jaws/dovetail grip starts below `Z = 0`.
    pub grip_z_mm: f64,
    /// Negative Z coordinate (mm) of the top of the vise/chuck body (keep-out ceiling).
    pub vise_top_z_mm: f64,
    /// Riser elevation height (mm) above the trunnion platter.
    pub riser_height_mm: f64,
}

/// Op 1 datum declaration (`x_zero: stock_center, y_zero: stock_center, z_zero: stock_top`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Mill5DatumSpec {
    pub work_offset: String,
    pub x_zero: String,
    pub y_zero: String,
    pub z_zero: String,
}

/// 5-axis safety planes and clearance sphere (`CNC-5X02`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5SafetySpec {
    pub retract_z_mm: f64,
    pub clearance_z_mm: f64,
    pub clearance_sphere_rad_mm: f64,
    pub cut_direction: String,
}

/// Input planning request for [`crate::plan_mill5_part`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5PlanRequest {
    #[serde(default = "default_program_name")]
    pub program_name: String,
    #[serde(default = "default_material")]
    pub material: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material_group: Option<String>,
    #[serde(default)]
    pub machine: Mill5MachineSpec,
    /// Optional user-owned tool crib. When empty (or `!strict_owned_tools`), standard
    /// catalogue tools from `d2cnc-toolcat` are selected automatically.
    #[serde(default)]
    pub tools: Vec<Mill5ToolCribEntry>,
    #[serde(default)]
    pub strict_owned_tools: bool,
    #[serde(default)]
    pub stock_form: Mill5StockForm,
    /// Radial / XY stock allowance per side (mm).
    #[serde(default = "default_stock_allowance")]
    pub stock_allowance_mm: f64,
    /// Top Z facing allowance (mm).
    #[serde(default = "default_top_allowance")]
    pub top_allowance_mm: f64,
    /// Bottom Z workholding grip stub (mm).
    #[serde(default = "default_grip_stub")]
    pub grip_stub_mm: f64,
    #[serde(default = "default_work_offset")]
    pub work_offset: String,
    /// Target scallop height for simultaneous 5-axis ball-nose finishing (mm).
    #[serde(default = "default_scallop_height")]
    pub scallop_height_mm: f64,
    /// Enable simultaneous 5-axis (`sampled_5axis` RTCP) planning for sculpted/freeform faces.
    #[serde(default = "default_true")]
    pub enable_simultaneous_5x: bool,
    /// Upper bound on 3+2 indexed work planes (keeps cycle plans concise on 2,500+ face parts).
    #[serde(default = "default_max_workplanes")]
    pub max_workplanes: usize,
    /// Total point budget across all simultaneous 5-axis `sampled_5axis` ops.
    #[serde(default = "default_max_sim_moves")]
    pub max_simultaneous_moves: usize,
}

impl Default for Mill5PlanRequest {
    fn default() -> Self {
        Self {
            program_name: default_program_name(),
            material: default_material(),
            material_group: None,
            machine: Mill5MachineSpec::default(),
            tools: Vec::new(),
            strict_owned_tools: false,
            stock_form: Mill5StockForm::Auto,
            stock_allowance_mm: default_stock_allowance(),
            top_allowance_mm: default_top_allowance(),
            grip_stub_mm: default_grip_stub(),
            work_offset: default_work_offset(),
            scallop_height_mm: default_scallop_height(),
            enable_simultaneous_5x: true,
            max_workplanes: default_max_workplanes(),
            max_simultaneous_moves: default_max_sim_moves(),
        }
    }
}

/// Named closed 2D contour declared at ClearNC program top level (in local work-plane XY).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5Contour2D {
    pub id: String,
    pub vertices: Vec<ClearncVertex2D>,
}

/// Named 2D hole-center point set declared at ClearNC program top level (in local work-plane XY).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5Points2D {
    pub id: String,
    pub points: Vec<[f64; 2]>,
}

/// Move kind for simultaneous 5-axis `sampled_5axis` paths.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Mill5MoveKind {
    Rapid,
    Line,
}

/// One simultaneous 5-axis RTCP move in Op 1 global workpiece coordinates with explicit rotary angles.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5SampledMove {
    pub kind: Mill5MoveKind,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_axis: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_mm_min: Option<f64>,
}

/// Typed 5-axis machining operation (3+2 indexed native ClearNC ops + simultaneous `sampled_5axis`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Mill5Op {
    FaceMill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        boundary_contour: Option<String>,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    LevelRough {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        stock_to_leave_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        boundary_contour: Option<String>,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    Pocket {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        step_over_mm: f64,
        contour_id: String,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        island_contour_ids: Vec<String>,
        #[serde(default)]
        finish_allowance_mm: f64,
        #[serde(default = "default_entry_helix")]
        entry: String,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    ProfileOutside {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        contour_id: String,
        #[serde(default)]
        finish_allowance_mm: f64,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    ProfileInside {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        contour_id: String,
        #[serde(default)]
        finish_allowance_mm: f64,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    Slot {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        contour_id: String,
        width_mm: f64,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    SpotDrill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_top: f64,
        depth_mm: f64,
        points_id: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        dwell_s: Option<f64>,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    Drill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_top: f64,
        depth_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        peck_mm: Option<f64>,
        #[serde(default)]
        through: bool,
        points_id: String,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    CircleMill {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        plunge_feed_mm_min: f64,
        center: [f64; 2],
        diameter_mm: f64,
        z_top: f64,
        z_bottom: f64,
        step_down_mm: f64,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    EdgeBreak {
        tool: String,
        rpm: u32,
        feed_mm_min: f64,
        z_face: f64,
        size_mm: f64,
        /// `"inside"` or `"outside"`.
        side: String,
        contour_id: String,
        #[serde(default = "default_coolant")]
        coolant: String,
    },
    Sampled5Axis {
        label: String,
        tool: String,
        #[serde(default = "default_true")]
        rtcp: bool,
        /// `"inverse_time"` (G93) or `"mm_min"`.
        #[serde(default = "default_feed_mode_inverse")]
        feed_mode: String,
        rpm: u32,
        feed_mm_min: f64,
        #[serde(default = "default_coolant")]
        coolant: String,
        /// `"swarf"` or `"freeform_ball"` or `"contour_5x"`.
        strategy: String,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        target_faces: Vec<u32>,
        moves: Vec<Mill5SampledMove>,
    },
}

impl Mill5Op {
    /// Identifier of the tool used by this operation.
    pub fn tool_id(&self) -> &str {
        match self {
            Self::FaceMill { tool, .. }
            | Self::LevelRough { tool, .. }
            | Self::Pocket { tool, .. }
            | Self::ProfileOutside { tool, .. }
            | Self::ProfileInside { tool, .. }
            | Self::Slot { tool, .. }
            | Self::SpotDrill { tool, .. }
            | Self::Drill { tool, .. }
            | Self::CircleMill { tool, .. }
            | Self::EdgeBreak { tool, .. }
            | Self::Sampled5Axis { tool, .. } => tool.as_str(),
        }
    }
}

/// One 3+2 indexed work plane (`work_plane "<label>" (tilt_a, tilt_b, rotate_c, origin)`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5WorkPlane {
    pub label: String,
    pub tilt_a_deg: f64,
    pub tilt_b_deg: f64,
    pub rotate_c_deg: f64,
    /// Work-plane origin in Op 1 global stock-top-center coordinates (mm).
    pub origin_mm: [f64; 3],
    /// Unit tool axis `w` in Op 1 global coordinates (tip -> spindle).
    pub tool_axis: [f64; 3],
    /// Unit local X axis `u` in Op 1 global coordinates.
    pub u_axis: [f64; 3],
    /// Unit local Y axis `v` in Op 1 global coordinates.
    pub v_axis: [f64; 3],
    /// True when this is the primary `+Z` top plane (`tilt_a == 0 && tilt_b == 0`).
    pub is_top_plane: bool,
    /// Canonical `FaceId` indices covered by this work plane.
    #[serde(default)]
    pub source_face_ids: Vec<u32>,
    pub operations: Vec<Mill5Op>,
}

/// Diagnostic coverage summary emitted alongside [`Mill5ProgramPlan`].
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Mill5CoverageSummary {
    pub total_faces: usize,
    pub indexed_3plus2_faces: usize,
    pub simultaneous_5x_faces: usize,
    pub bottom_clamped_faces: usize,
    pub unassigned_faces: usize,
    pub workplane_count: usize,
    pub indexed_op_count: usize,
    pub simultaneous_op_count: usize,
    pub total_sampled_5x_moves: usize,
}

/// Complete planned 5-axis program ready for ClearNC `mill_5axis` translation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mill5ProgramPlan {
    pub program_name: String,
    pub material: String,
    pub machine: Mill5MachineSpec,
    pub stock: Mill5StockSpec,
    pub workholding: Mill5WorkholdingSpec,
    pub datum: Mill5DatumSpec,
    pub safety: Mill5SafetySpec,
    /// Row-major 3x4 affine transform mapping part-local CAD coords -> Op 1 stock-top-center coords
    /// (for `cad_mesh` / UI alignment).
    pub op1_transform: [[f64; 4]; 3],
    /// Finished part `[min, max]` AABB in Op 1 coordinates (mm).
    pub part_bounds_op1_mm: [[f64; 3]; 2],
    /// Only tools actually referenced by operations, with sequential pocket / H / D indices.
    pub tools: Vec<Mill5ToolCribEntry>,
    /// Top-level ClearNC `contour` definitions referenced by 3+2 operations.
    pub contours: Vec<Mill5Contour2D>,
    /// Top-level ClearNC `points` definitions referenced by drilling operations.
    pub point_sets: Vec<Mill5Points2D>,
    /// Ordered 3+2 indexed work planes (`+Z` top plane first, then ascending tilt / C).
    pub work_planes: Vec<Mill5WorkPlane>,
    /// Simultaneous 5-axis RTCP operations (`Mill5Op::Sampled5Axis`).
    pub simultaneous_ops: Vec<Mill5Op>,
    pub coverage_summary: Mill5CoverageSummary,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

fn default_controller() -> String {
    "fanuc_5axis".to_string()
}

fn default_a_limits() -> [f64; 2] {
    [-120.0, 30.0]
}

fn default_b_limits() -> [f64; 2] {
    [0.0, 0.0]
}

fn default_c_limits() -> [f64; 2] {
    [-360.0, 360.0]
}

fn default_travels() -> [f64; 3] {
    [650.0, 500.0, 450.0]
}

fn default_max_rpm() -> f64 {
    15_000.0
}

fn default_max_feed() -> f64 {
    8_000.0
}

fn default_spindle_power_kw() -> f64 {
    15.0
}

fn default_flutes() -> u32 {
    3
}

fn default_true() -> bool {
    true
}

fn default_tool_material() -> String {
    "carbide".to_string()
}

fn default_coolant() -> String {
    "flood".to_string()
}

fn default_program_name() -> String {
    "Part_5Axis".to_string()
}

fn default_material() -> String {
    "6061-T6".to_string()
}

fn default_stock_allowance() -> f64 {
    2.0
}

fn default_top_allowance() -> f64 {
    1.0
}

fn default_grip_stub() -> f64 {
    12.0
}

fn default_work_offset() -> String {
    "G54".to_string()
}

fn default_scallop_height() -> f64 {
    0.025
}

fn default_max_workplanes() -> usize {
    12
}

fn default_max_sim_moves() -> usize {
    320
}

fn default_entry_helix() -> String {
    "helix".to_string()
}

fn default_feed_mode_inverse() -> String {
    "inverse_time".to_string()
}
