use serde::{Deserialize, Serialize};

use sc_py::{py_round, JsonMap, Value};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ProfileSchemaVersion {
    #[serde(rename = "lathe-profile/v1")]
    V1,
}

impl ProfileSchemaVersion {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::V1 => "lathe-profile/v1",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FeasibilityStatus {
    #[serde(rename = "doable")]
    DOABLE,
    #[serde(rename = "conditional")]
    CONDITIONAL,
    #[serde(rename = "not_doable")]
    NOT_DOABLE,
    #[serde(rename = "indeterminate")]
    INDETERMINATE,
    #[serde(rename = "envelope_unverified")]
    ENVELOPE_UNVERIFIED,
    #[serde(rename = "unresolved")]
    UNRESOLVED,
    #[serde(rename = "unsupported")]
    UNSUPPORTED,
}

impl FeasibilityStatus {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::DOABLE => "doable",
            Self::CONDITIONAL => "conditional",
            Self::NOT_DOABLE => "not_doable",
            Self::INDETERMINATE => "indeterminate",
            Self::ENVELOPE_UNVERIFIED => "envelope_unverified",
            Self::UNRESOLVED => "unresolved",
            Self::UNSUPPORTED => "unsupported",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FeatureLifecycle {
    #[serde(rename = "recognized")]
    RECOGNIZED,
    #[serde(rename = "supported")]
    SUPPORTED,
    #[serde(rename = "planned")]
    PLANNED,
    #[serde(rename = "verified")]
    VERIFIED,
    #[serde(rename = "unsupported")]
    UNSUPPORTED,
    #[serde(rename = "unresolved")]
    UNRESOLVED,
}

impl FeatureLifecycle {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::RECOGNIZED => "recognized",
            Self::SUPPORTED => "supported",
            Self::PLANNED => "planned",
            Self::VERIFIED => "verified",
            Self::UNSUPPORTED => "unsupported",
            Self::UNRESOLVED => "unresolved",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SegmentKind {
    #[serde(rename = "cylinder")]
    CYLINDER,
    #[serde(rename = "cone")]
    CONE,
    #[serde(rename = "fillet")]
    FILLET,
    #[serde(rename = "chamfer")]
    CHAMFER,
    #[serde(rename = "groove")]
    GROOVE,
    #[serde(rename = "undercut")]
    UNDERCUT,
    #[serde(rename = "face")]
    FACE,
    #[serde(rename = "unknown")]
    UNKNOWN,
}

impl SegmentKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::CYLINDER => "cylinder",
            Self::CONE => "cone",
            Self::FILLET => "fillet",
            Self::CHAMFER => "chamfer",
            Self::GROOVE => "groove",
            Self::UNDERCUT => "undercut",
            Self::FACE => "face",
            Self::UNKNOWN => "unknown",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Side {
    #[serde(rename = "od")]
    OD,
    #[serde(rename = "id")]
    ID,
}

impl Side {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::OD => "od",
            Self::ID => "id",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum OutputClass {
    #[serde(rename = "plan_preview")]
    PLAN_PREVIEW,
    #[serde(rename = "teaching_nc_preview")]
    TEACHING_NC_PREVIEW,
    #[serde(rename = "validated_machine_ready")]
    VALIDATED_MACHINE_READY,
    #[serde(rename = "blocked")]
    BLOCKED,
}

impl OutputClass {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::PLAN_PREVIEW => "plan_preview",
            Self::TEACHING_NC_PREVIEW => "teaching_nc_preview",
            Self::VALIDATED_MACHINE_READY => "validated_machine_ready",
            Self::BLOCKED => "blocked",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProfilePoint {
    pub z_mm: f64,
    pub radius_mm: f64,
    pub side: String,
}

impl ProfilePoint {
    // py: lathe_cam/models.py::ProfilePoint.to_dict @ 373c258bd60f
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert("z_mm".to_string(), Value::from(py_round(self.z_mm, 4)));
        out.insert(
            "radius_mm".to_string(),
            Value::from(py_round(self.radius_mm, 4)),
        );
        out.insert("side".to_string(), Value::String(self.side.clone()));
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProfileSegment {
    pub kind: String,
    pub side: String,
    pub z0_mm: f64,
    pub z1_mm: f64,
    pub r0_mm: f64,
    pub r1_mm: f64,
    pub face_ids: Vec<i64>,
    pub notes: Vec<String>,
}

impl ProfileSegment {
    // py: lathe_cam/models.py::ProfileSegment.length_mm @ 8fcbba5f40e8
    pub fn length_mm(&self) -> f64 {
        (self.z1_mm - self.z0_mm).abs()
    }

    // py: lathe_cam/models.py::ProfileSegment.max_radius_mm @ 2566d0e080f8
    pub fn max_radius_mm(&self) -> f64 {
        if self.r0_mm >= self.r1_mm {
            self.r0_mm
        } else {
            self.r1_mm
        }
    }

    // py: lathe_cam/models.py::ProfileSegment.min_radius_mm @ bfc302a70af0
    pub fn min_radius_mm(&self) -> f64 {
        if self.r0_mm <= self.r1_mm {
            self.r0_mm
        } else {
            self.r1_mm
        }
    }

    // py: lathe_cam/models.py::ProfileSegment.to_dict @ d2c5485ac68a
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert("kind".to_string(), Value::String(self.kind.clone()));
        out.insert("side".to_string(), Value::String(self.side.clone()));
        out.insert("z0_mm".to_string(), Value::from(py_round(self.z0_mm, 4)));
        out.insert("z1_mm".to_string(), Value::from(py_round(self.z1_mm, 4)));
        out.insert("r0_mm".to_string(), Value::from(py_round(self.r0_mm, 4)));
        out.insert("r1_mm".to_string(), Value::from(py_round(self.r1_mm, 4)));
        out.insert(
            "length_mm".to_string(),
            Value::from(py_round(self.length_mm(), 4)),
        );
        out.insert(
            "face_ids".to_string(),
            Value::Array(self.face_ids.iter().map(|&id| Value::from(id)).collect()),
        );
        out.insert(
            "notes".to_string(),
            Value::Array(self.notes.iter().cloned().map(Value::String).collect()),
        );
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExcludedGeometry {
    pub face_id: i64,
    pub surface_type: String,
    pub category: String,
    pub reason: String,
    pub area_mm2: f64,
}

impl ExcludedGeometry {
    // py: lathe_cam/models.py::ExcludedGeometry.to_dict @ 7cfed6f3456f
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert("face_id".to_string(), Value::from(self.face_id));
        out.insert(
            "surface_type".to_string(),
            Value::String(self.surface_type.clone()),
        );
        out.insert("category".to_string(), Value::String(self.category.clone()));
        out.insert("reason".to_string(), Value::String(self.reason.clone()));
        out.insert("area_mm2".to_string(), Value::from(self.area_mm2));
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TurningProfile {
    pub schema_version: String,
    pub axis_origin: (f64, f64, f64),
    pub axis_direction: (f64, f64, f64),
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub overall_length_mm: f64,
    pub max_od_mm: f64,
    pub min_od_mm: f64,
    pub max_id_mm: f64,
    pub has_bore: bool,
    pub od_polyline: Vec<ProfilePoint>,
    pub id_polyline: Vec<ProfilePoint>,
    pub segments: Vec<ProfileSegment>,
    pub confidence: f64,
    pub quality_flags: Vec<String>,
    pub issues: Vec<JsonMap<String, Value>>,
    pub excluded_geometry: Vec<ExcludedGeometry>,
    pub unresolved_geometry: Vec<ExcludedGeometry>,
    pub solid_compare: JsonMap<String, Value>,
    pub coverage_status: String,
    pub coverage_method: String,
    pub complete_part_geometry_verified: bool,
    pub verified_profile_representation_id: String,
    pub extraction_method: String,
    pub acceptance_budgets: JsonMap<String, Value>,
    pub thread_geometry: Vec<JsonMap<String, Value>>,
    pub turning_surface_candidates: Vec<JsonMap<String, Value>>,
}

impl Default for TurningProfile {
    fn default() -> Self {
        Self {
            schema_version: ProfileSchemaVersion::V1.as_str().to_string(),
            axis_origin: (0.0, 0.0, 0.0),
            axis_direction: (0.0, 0.0, 1.0),
            z_min_mm: 0.0,
            z_max_mm: 0.0,
            overall_length_mm: 0.0,
            max_od_mm: 0.0,
            min_od_mm: 0.0,
            max_id_mm: 0.0,
            has_bore: false,
            od_polyline: Vec::new(),
            id_polyline: Vec::new(),
            segments: Vec::new(),
            confidence: 0.0,
            quality_flags: Vec::new(),
            issues: Vec::new(),
            excluded_geometry: Vec::new(),
            unresolved_geometry: Vec::new(),
            solid_compare: JsonMap::new(),
            coverage_status: "unknown".to_string(),
            coverage_method: "unknown".to_string(),
            complete_part_geometry_verified: false,
            verified_profile_representation_id: String::new(),
            extraction_method: "unknown".to_string(),
            acceptance_budgets: JsonMap::new(),
            thread_geometry: Vec::new(),
            turning_surface_candidates: Vec::new(),
        }
    }
}

impl TurningProfile {
    // py: lathe_cam/models.py::TurningProfile.to_dict @ 1f30053ed3ac
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert(
            "schema_version".to_string(),
            Value::String(self.schema_version.clone()),
        );
        out.insert(
            "axis_origin".to_string(),
            Value::Array(vec![
                Value::from(self.axis_origin.0),
                Value::from(self.axis_origin.1),
                Value::from(self.axis_origin.2),
            ]),
        );
        out.insert(
            "axis_direction".to_string(),
            Value::Array(vec![
                Value::from(self.axis_direction.0),
                Value::from(self.axis_direction.1),
                Value::from(self.axis_direction.2),
            ]),
        );
        out.insert(
            "z_min_mm".to_string(),
            Value::from(py_round(self.z_min_mm, 4)),
        );
        out.insert(
            "z_max_mm".to_string(),
            Value::from(py_round(self.z_max_mm, 4)),
        );
        out.insert(
            "overall_length_mm".to_string(),
            Value::from(py_round(self.overall_length_mm, 4)),
        );
        out.insert(
            "max_od_mm".to_string(),
            Value::from(py_round(self.max_od_mm, 4)),
        );
        out.insert(
            "min_od_mm".to_string(),
            Value::from(py_round(self.min_od_mm, 4)),
        );
        out.insert(
            "max_id_mm".to_string(),
            Value::from(py_round(self.max_id_mm, 4)),
        );
        out.insert("has_bore".to_string(), Value::Bool(self.has_bore));
        out.insert(
            "od_polyline".to_string(),
            Value::Array(
                self.od_polyline
                    .iter()
                    .map(|p| Value::Object(p.to_dict()))
                    .collect(),
            ),
        );
        out.insert(
            "id_polyline".to_string(),
            Value::Array(
                self.id_polyline
                    .iter()
                    .map(|p| Value::Object(p.to_dict()))
                    .collect(),
            ),
        );
        out.insert(
            "segments".to_string(),
            Value::Array(
                self.segments
                    .iter()
                    .map(|s| Value::Object(s.to_dict()))
                    .collect(),
            ),
        );
        out.insert(
            "confidence".to_string(),
            Value::from(py_round(self.confidence, 4)),
        );
        out.insert(
            "quality_flags".to_string(),
            Value::Array(
                self.quality_flags
                    .iter()
                    .cloned()
                    .map(Value::String)
                    .collect(),
            ),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(self.issues.iter().cloned().map(Value::Object).collect()),
        );
        out.insert(
            "excluded_geometry".to_string(),
            Value::Array(
                self.excluded_geometry
                    .iter()
                    .map(|r| Value::Object(r.to_dict()))
                    .collect(),
            ),
        );
        out.insert(
            "unresolved_geometry".to_string(),
            Value::Array(
                self.unresolved_geometry
                    .iter()
                    .map(|r| Value::Object(r.to_dict()))
                    .collect(),
            ),
        );
        out.insert(
            "solid_compare".to_string(),
            Value::Object(self.solid_compare.clone()),
        );
        out.insert(
            "coverage_status".to_string(),
            Value::String(self.coverage_status.clone()),
        );
        out.insert(
            "coverage_method".to_string(),
            Value::String(self.coverage_method.clone()),
        );
        out.insert(
            "complete_part_geometry_verified".to_string(),
            Value::Bool(self.complete_part_geometry_verified),
        );
        out.insert(
            "verified_profile_representation_id".to_string(),
            Value::String(self.verified_profile_representation_id.clone()),
        );
        out.insert(
            "extraction_method".to_string(),
            Value::String(self.extraction_method.clone()),
        );
        out.insert(
            "acceptance_budgets".to_string(),
            Value::Object(self.acceptance_budgets.clone()),
        );
        out.insert(
            "thread_geometry".to_string(),
            Value::Array(
                self.thread_geometry
                    .iter()
                    .cloned()
                    .map(Value::Object)
                    .collect(),
            ),
        );
        out.insert(
            "turning_surface_candidates".to_string(),
            Value::Array(
                self.turning_surface_candidates
                    .iter()
                    .cloned()
                    .map(Value::Object)
                    .collect(),
            ),
        );
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachiningFeature {
    pub feature_id: String,
    pub kind: String,
    pub side: String,
    pub z0_mm: f64,
    pub z1_mm: f64,
    pub diameter_mm: Option<f64>,
    pub depth_mm: Option<f64>,
    pub width_mm: Option<f64>,
    pub segment_indices: Vec<i64>,
    pub source_face_ids: Vec<i64>,
    pub status: String,
    pub metadata: JsonMap<String, Value>,
}

impl MachiningFeature {
    // py: lathe_cam/models.py::MachiningFeature.to_dict @ 7cfed6f3456f
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        match serde_json::to_value(self) {
            Ok(Value::Object(m)) => m,
            _ => JsonMap::new(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolAssembly {
    pub assembly_id: String,
    pub role: String,
    pub holder_id: String,
    pub holder_sku: String,
    pub insert_id: String,
    pub insert_code: String,
    pub station_hint: String,
    pub socket: Option<String>,
    pub orientation: String,
    pub materials: Vec<String>,
    pub bar_od_mm: Option<f64>,
    pub drill_dia_mm: Option<f64>,
    pub max_depth_mm: Option<f64>,
    pub min_bore_mm: Option<f64>,
    pub nose_radius_mm: Option<f64>,
    pub groove_width_mm: Option<f64>,
    pub cutting_width_source: JsonMap<String, Value>,
    pub mounting: Option<String>,
    pub turret_station: Option<i64>,
    pub z_program_reference: Option<String>,
    pub crosses_centerline: Option<bool>,
    pub past_center_x_mm: Option<f64>,
    pub tip_radius_mm: Option<f64>,
    pub kerf_free_edge_at_finished_face: Option<bool>,
    pub ir_reference: Option<String>,
    pub cutting_boundary_reference: Option<String>,
    pub posted_offset_reference: Option<String>,
    pub source_pages: Vec<i64>,
    pub guide_note: Option<String>,
    pub selection_reason: Option<String>,
    pub limitations: Vec<String>,
    pub missing_specifications: Vec<String>,
    pub rejected_candidates: Vec<JsonMap<String, Value>>,
    pub inventory_scope: String,
    pub suitability: Option<JsonMap<String, Value>>,
}

impl ToolAssembly {
    // py: lathe_cam/models.py::ToolAssembly.to_dict @ 314cebf25566
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut data = match serde_json::to_value(self) {
            Ok(Value::Object(m)) => m,
            _ => JsonMap::new(),
        };
        for key in [
            "bar_od_mm",
            "drill_dia_mm",
            "max_depth_mm",
            "min_bore_mm",
            "nose_radius_mm",
            "groove_width_mm",
            "turret_station",
            "z_program_reference",
            "crosses_centerline",
            "past_center_x_mm",
            "tip_radius_mm",
            "kerf_free_edge_at_finished_face",
            "guide_note",
            "selection_reason",
            "suitability",
        ] {
            if matches!(data.get(key), None | Some(Value::Null)) {
                data.shift_remove(key);
            }
        }
        let mounting_empty = match data.get("mounting") {
            None | Some(Value::Null) => true,
            Some(Value::String(s)) => s.is_empty(),
            _ => false,
        };
        if mounting_empty {
            let hint = data.get("station_hint").cloned().unwrap_or(Value::Null);
            data.insert("mounting".to_string(), hint);
        }
        for list_key in [
            "source_pages",
            "limitations",
            "missing_specifications",
            "rejected_candidates",
        ] {
            let is_empty = data
                .get(list_key)
                .and_then(|v| v.as_array())
                .map(|a| a.is_empty())
                .unwrap_or(true);
            if is_empty {
                data.shift_remove(list_key);
            }
        }
        data
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannedOperation {
    pub op_id: String,
    pub operation: String,
    pub feature_ids: Vec<String>,
    pub assembly: Option<ToolAssembly>,
    pub notes: String,
    pub status: String,
    pub prerequisites: Vec<String>,
    pub stock_before_id: Option<String>,
    pub stock_after_id: Option<String>,
}

impl PlannedOperation {
    // py: lathe_cam/models.py::PlannedOperation.to_dict @ e5d5fe474421
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut out = JsonMap::new();
        out.insert("op_id".to_string(), Value::String(self.op_id.clone()));
        out.insert(
            "operation".to_string(),
            Value::String(self.operation.clone()),
        );
        out.insert(
            "feature_ids".to_string(),
            Value::Array(
                self.feature_ids
                    .iter()
                    .cloned()
                    .map(Value::String)
                    .collect(),
            ),
        );
        out.insert(
            "assembly".to_string(),
            match &self.assembly {
                Some(a) => Value::Object(a.to_dict()),
                None => Value::Null,
            },
        );
        out.insert("notes".to_string(), Value::String(self.notes.clone()));
        out.insert("status".to_string(), Value::String(self.status.clone()));
        out.insert(
            "prerequisites".to_string(),
            Value::Array(
                self.prerequisites
                    .iter()
                    .cloned()
                    .map(Value::String)
                    .collect(),
            ),
        );
        out.insert(
            "stock_before_id".to_string(),
            self.stock_before_id
                .as_ref()
                .map(|s| Value::String(s.clone()))
                .unwrap_or(Value::Null),
        );
        out.insert(
            "stock_after_id".to_string(),
            self.stock_after_id
                .as_ref()
                .map(|s| Value::String(s.clone()))
                .unwrap_or(Value::Null),
        );
        out
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolpathMove {
    pub move_type: String,
    pub x_mm: f64,
    pub z_mm: f64,
    pub feed_mm_rev: Option<f64>,
    pub i_mm: Option<f64>,
    pub k_mm: Option<f64>,
    pub tool_id: Option<String>,
    pub spindle_rpm: Option<f64>,
    pub comment: Option<String>,
    pub phase: Option<String>,
    pub coordinate_frame: String,
}

impl ToolpathMove {
    // py: lathe_cam/models.py::ToolpathMove.to_dict @ 2847477ee177
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut data = JsonMap::new();
        data.insert(
            "move_type".to_string(),
            Value::String(self.move_type.clone()),
        );
        data.insert("x_mm".to_string(), Value::from(py_round(self.x_mm, 4)));
        data.insert("z_mm".to_string(), Value::from(py_round(self.z_mm, 4)));
        data.insert(
            "coordinate_frame".to_string(),
            Value::String(self.coordinate_frame.clone()),
        );
        if let Some(feed) = self.feed_mm_rev {
            data.insert("feed_mm_rev".to_string(), Value::from(py_round(feed, 5)));
        }
        if let Some(i_val) = self.i_mm {
            data.insert("i_mm".to_string(), Value::from(py_round(i_val, 4)));
        }
        if let Some(k_val) = self.k_mm {
            data.insert("k_mm".to_string(), Value::from(py_round(k_val, 4)));
        }
        if let Some(ref tid) = self.tool_id {
            data.insert("tool_id".to_string(), Value::String(tid.clone()));
        }
        if let Some(rpm) = self.spindle_rpm {
            data.insert("spindle_rpm".to_string(), Value::from(py_round(rpm, 1)));
        }
        if let Some(ref comment) = self.comment {
            if !comment.is_empty() {
                data.insert("comment".to_string(), Value::String(comment.clone()));
            }
        }
        if let Some(ref phase) = self.phase {
            if !phase.is_empty() {
                data.insert("phase".to_string(), Value::String(phase.clone()));
            }
        }
        data
    }
}
