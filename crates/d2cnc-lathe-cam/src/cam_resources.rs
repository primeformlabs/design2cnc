//! Common, advisory tool/machine/frame/motion contracts (no CAM execution).
//!
//! Linear coordinates use mm, canonical turning coordinates use signed radius,
//! and angles use degrees. Spindle phase is distinct from a commanded rotary axis.
//! Native legacy records are preserved for lossless, unedited round trips.
//! Ported 1:1 from `lathe_cam/cam_resources.py`.

use std::collections::BTreeSet;

use sc_py::{py_json_dumps, py_sha256_hex, IndexMap, ScError, ScResult, Value};
use serde::{Deserialize, Serialize};

pub const RESOURCE_SCHEMA: &str = "manufacturing-resources/v1";

// py: lathe_cam/cam_resources.py::identity @ 133ce8de6e42
pub fn identity(value: &Value) -> String {
    let serialized = py_json_dumps(value, true, None, true);
    py_sha256_hex(serialized.as_bytes())
}

// py: lathe_cam/cam_resources.py::finite @ 71f9950145e0
pub fn finite(value: &Value) -> bool {
    match value {
        Value::Number(n) => n.as_f64().is_some_and(f64::is_finite),
        _ => false,
    }
}

/// Typed convenience equivalent of `finite(v)` for `Option<f64>`.
pub fn finite_opt(value: Option<f64>) -> bool {
    value.is_some_and(f64::is_finite)
}

/// Typed convenience equivalent of `finite(v)` for `f64`.
pub fn finite_f64(value: f64) -> bool {
    value.is_finite()
}

// py: lathe_cam/cam_resources.py::finite_tree @ 49a48becdbee
pub fn finite_tree(value: &Value) -> bool {
    match value {
        Value::Number(n) => n.as_f64().is_some_and(f64::is_finite),
        Value::Object(map) => map.values().all(finite_tree),
        Value::Array(arr) => arr.iter().all(finite_tree),
        _ => true,
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SourceRecord {
    pub path: String,
    pub schema: Option<String>,
    pub sha256: String,
    pub native_json: String,
    #[serde(default)]
    pub tuple_paths: Vec<Vec<Value>>,
}

impl SourceRecord {
    // py: lathe_cam/cam_resources.py::SourceRecord.capture @ e129423977de
    pub fn capture(value: &Value, path: &str) -> Self {
        let mut tuples: Vec<Vec<Value>> = Vec::new();
        fn visit(item: &Value, location: &[Value], tuples: &mut Vec<Vec<Value>>) {
            match item {
                Value::Object(map) => {
                    for (key, child) in map {
                        let mut next = location.to_vec();
                        next.push(Value::String(key.clone()));
                        visit(child, &next, tuples);
                    }
                }
                Value::Array(arr) => {
                    for (index, child) in arr.iter().enumerate() {
                        let mut next = location.to_vec();
                        next.push(Value::from(index as i64));
                        visit(child, &next, tuples);
                    }
                }
                _ => {
                    let _ = tuples;
                }
            }
        }
        visit(value, &[], &mut tuples);
        let schema = value
            .as_object()
            .and_then(|m| m.get("schema_version"))
            .and_then(Value::as_str)
            .map(ToString::to_string);
        let native_json = py_json_dumps(value, false, None, true);
        Self {
            path: path.to_string(),
            schema,
            sha256: identity(value),
            native_json,
            tuple_paths: tuples,
        }
    }

    // py: lathe_cam/cam_resources.py::SourceRecord.restore @ b5e8e7bb556e
    pub fn restore(&self) -> ScResult<Value> {
        let value: Value = serde_json::from_str(&self.native_json)?;
        if identity(&value) != self.sha256 {
            return Err(ScError::ValueError(
                "Native source identity mismatch".to_string(),
            ));
        }
        // OCC-derived legacy payloads contain tuples inside ordinary JSON arrays.
        // Validate container path manifest just like Python's tuple restoration.
        let mut paths = self.tuple_paths.clone();
        paths.sort_by(|a, b| b.len().cmp(&a.len()));
        for path in &paths {
            if path.is_empty() {
                if !value.is_array() {
                    return Err(ScError::ValueError(
                        "Invalid native container manifest".to_string(),
                    ));
                }
                continue;
            }
            let mut cursor = &value;
            for key in &path[..path.len() - 1] {
                cursor = match (cursor, key) {
                    (Value::Object(map), Value::String(k)) => map.get(k).ok_or_else(|| {
                        ScError::ValueError("Invalid native container manifest".to_string())
                    })?,
                    (Value::Array(arr), Value::Number(n)) => {
                        let idx = n.as_u64().ok_or_else(|| {
                            ScError::ValueError("Invalid native container manifest".to_string())
                        })? as usize;
                        arr.get(idx).ok_or_else(|| {
                            ScError::ValueError("Invalid native container manifest".to_string())
                        })?
                    }
                    _ => {
                        return Err(ScError::ValueError(
                            "Invalid native container manifest".to_string(),
                        ))
                    }
                };
            }
            let last = &path[path.len() - 1];
            let target = match (cursor, last) {
                (Value::Object(map), Value::String(k)) => map.get(k),
                (Value::Array(arr), Value::Number(n)) => {
                    n.as_u64().and_then(|idx| arr.get(idx as usize))
                }
                _ => None,
            };
            match target {
                Some(Value::Array(_)) => {}
                _ => {
                    return Err(ScError::ValueError(
                        "Invalid native container manifest".to_string(),
                    ))
                }
            }
        }
        Ok(value)
    }
}

fn default_unknown() -> String {
    "unknown".to_string()
}

fn default_unavailable() -> String {
    "unavailable".to_string()
}

fn default_unresolved() -> String {
    "unresolved".to_string()
}

fn default_mm() -> String {
    "mm".to_string()
}

fn default_deg() -> String {
    "deg".to_string()
}

fn default_resource_schema() -> String {
    RESOURCE_SCHEMA.to_string()
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DeclaredValue {
    #[serde(default)]
    pub value: Value,
    #[serde(default)]
    pub unit: Option<String>,
    #[serde(default = "default_unknown")]
    pub state: String,
    #[serde(default = "default_unavailable")]
    pub basis: String,
    #[serde(default)]
    pub source_path: String,
}

impl Default for DeclaredValue {
    fn default() -> Self {
        Self {
            value: Value::Null,
            unit: None,
            state: "unknown".to_string(),
            basis: "unavailable".to_string(),
            source_path: String::new(),
        }
    }
}

// py: lathe_cam/cam_resources.py::declared @ 8df6e1ab6194
pub fn declared(
    value: Option<Value>,
    unit: Option<&str>,
    basis: Option<&str>,
    source: Option<&str>,
    state: Option<&str>,
) -> DeclaredValue {
    let basis_str = basis.unwrap_or("legacy_declaration").to_string();
    let source_str = source.unwrap_or("").to_string();
    let unit_opt = unit.map(ToString::to_string);
    let inner = value.unwrap_or(Value::Null);
    let status = if inner.is_null() {
        "unknown"
    } else {
        "declared"
    };
    if !inner.is_null() && !finite_tree(&inner) {
        return DeclaredValue {
            value: Value::Null,
            unit: unit_opt,
            state: "invalid".to_string(),
            basis: "nonfinite legacy value; retained in source record".to_string(),
            source_path: source_str,
        };
    }
    DeclaredValue {
        value: inner,
        unit: unit_opt,
        state: state.unwrap_or(status).to_string(),
        basis: basis_str,
        source_path: source_str,
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GeometryDescription {
    pub representation: String,
    pub frame_id: String,
    #[serde(default)]
    pub parameters: IndexMap<String, DeclaredValue>,
    #[serde(default)]
    pub artifact_ref: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolInstallation {
    pub machine_id: Option<String>,
    pub station: DeclaredValue,
    pub projection: DeclaredValue,
    pub geometry_offset: DeclaredValue,
    pub wear_offset: DeclaredValue,
    pub status: DeclaredValue,
    pub source: SourceRecord,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ToolContract {
    pub tool_id: String,
    pub assembly_id: Option<String>,
    pub role: Option<String>,
    pub cutting: GeometryDescription,
    pub noncutting: GeometryDescription,
    pub mounting: IndexMap<String, DeclaredValue>,
    pub limits: IndexMap<String, DeclaredValue>,
    pub materials: DeclaredValue,
    pub reference_point: DeclaredValue,
    pub physical_evidence: DeclaredValue,
    pub source: SourceRecord,
    #[serde(default)]
    pub installations: Vec<ToolInstallation>,
    #[serde(default)]
    pub missing: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineAxis {
    pub name: String,
    pub kind: String,
    pub unit: String,
    pub travel: DeclaredValue,
    #[serde(default)]
    pub minimum: DeclaredValue,
    #[serde(default)]
    pub maximum: DeclaredValue,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineContract {
    pub machine_id: Option<String>,
    pub axes: Vec<MachineAxis>,
    pub capabilities: IndexMap<String, DeclaredValue>,
    pub envelope: IndexMap<String, DeclaredValue>,
    pub spindles: IndexMap<String, IndexMap<String, DeclaredValue>>,
    pub turret: IndexMap<String, DeclaredValue>,
    pub controller: IndexMap<String, DeclaredValue>,
    pub source: SourceRecord,
    #[serde(default)]
    pub kinematics: DeclaredValue,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameRelation {
    pub kind: String,
    #[serde(default = "default_unresolved")]
    pub state: String,
    #[serde(default)]
    pub matrix: Option<Vec<Vec<f64>>>,
    #[serde(default)]
    pub parameters: IndexMap<String, DeclaredValue>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameContract {
    pub frame_id: String,
    pub coordinate_system: String,
    #[serde(default)]
    pub parent_id: Option<String>,
    #[serde(default)]
    pub to_parent: Option<FrameRelation>,
    #[serde(default = "default_mm")]
    pub linear_unit: String,
    #[serde(default = "default_deg")]
    pub angular_unit: String,
    #[serde(default)]
    pub source: Option<SourceRecord>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FrameRegistration {
    pub registration_id: String,
    pub source_frame_id: String,
    pub target_frame_id: String,
    pub relation: FrameRelation,
    pub application_boundary: String,
    pub source: SourceRecord,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionPoint {
    pub frame_id: String,
    pub linear_mm: IndexMap<String, Option<f64>>,
    #[serde(default)]
    pub rotary_deg: IndexMap<String, Option<f64>>,
    #[serde(default)]
    pub spindle_phase_deg: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeedContract {
    #[serde(default = "default_unknown")]
    pub mode: String, // per_minute | per_revolution | inverse_time | synchronized_lead
    #[serde(default)]
    pub value: Option<f64>,
    #[serde(default)]
    pub unit: Option<String>,
}

impl Default for FeedContract {
    fn default() -> Self {
        Self {
            mode: "unknown".to_string(),
            value: None,
            unit: None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpindleSynchronization {
    pub spindle_id: String,
    pub lead_mm: Option<f64>,
    pub signed_lead_mm: Option<f64>,
    #[serde(default)]
    pub start_index: Option<i64>,
    #[serde(default)]
    pub pass_index: Option<i64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionEvent {
    pub event_id: String,
    pub kind: String,
    pub operation_id: Option<String>,
    pub tool_id: Option<String>,
    pub setup_id: Option<String>,
    pub start: Option<MotionPoint>,
    pub end: Option<MotionPoint>,
    #[serde(default)]
    pub feed: FeedContract,
    #[serde(default)]
    pub spindle_rpm: Option<f64>,
    #[serde(default)]
    pub synchronization: Option<SpindleSynchronization>,
    #[serde(default = "default_unresolved")]
    pub reference_point: String,
    #[serde(default)]
    pub compensation: DeclaredValue,
    #[serde(default)]
    pub arc_center_offset_mm: IndexMap<String, Option<f64>>,
    #[serde(default)]
    pub plane: Option<String>,
    #[serde(default)]
    pub requirement_ids: Vec<String>,
    #[serde(default)]
    pub source_path: String,
    #[serde(default)]
    pub native_kind: Option<String>,
    #[serde(default)]
    pub parameters: IndexMap<String, DeclaredValue>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotionStream {
    pub stream_id: String,
    pub events: Vec<MotionEvent>,
    pub source: SourceRecord,
    pub native_convention: String,
    #[serde(default)]
    pub initial_position: Option<MotionPoint>,
    #[serde(default)]
    pub offset_applications: i64,
    #[serde(default)]
    pub limitations: Vec<String>,
    #[serde(default)]
    pub content_sha256: String,
}

impl MotionStream {
    // py: lathe_cam/cam_resources.py::MotionStream.seal @ da9e4b6bcfdb
    pub fn seal(&mut self) -> ScResult<&mut Self> {
        self.content_sha256 = self.current_identity()?;
        Ok(self)
    }

    // py: lathe_cam/cam_resources.py::MotionStream.current_identity @ cc6cc9af1680
    pub fn current_identity(&self) -> ScResult<String> {
        let mut value = serde_json::to_value(self)?;
        if let Some(obj) = value.as_object_mut() {
            obj.shift_remove("content_sha256");
        }
        Ok(identity(&value))
    }

    // py: lathe_cam/cam_resources.py::MotionStream.restore_legacy @ b91676ce49ea
    pub fn restore_legacy(&self) -> ScResult<Value> {
        if self.current_identity()? != self.content_sha256 {
            return Err(ScError::ValueError(
                "Modified common motion cannot be exported by a legacy snapshot adapter"
                    .to_string(),
            ));
        }
        self.source.restore()
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OperationResources {
    pub operation_id: String,
    #[serde(default)]
    pub tool_ids: Vec<String>,
    #[serde(default)]
    pub motion_stream_ids: Vec<String>,
    #[serde(default)]
    pub legacy_tool_refs: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ManufacturingResources {
    #[serde(default)]
    pub machine: Option<MachineContract>,
    #[serde(default)]
    pub tools: Vec<ToolContract>,
    #[serde(default)]
    pub frames: Vec<FrameContract>,
    #[serde(default)]
    pub registrations: Vec<FrameRegistration>,
    #[serde(default)]
    pub motions: Vec<MotionStream>,
    #[serde(default)]
    pub operations: Vec<OperationResources>,
    #[serde(default)]
    pub setup_frames: IndexMap<String, String>,
    #[serde(default)]
    pub offsets: Option<SourceRecord>,
    #[serde(default)]
    pub limitations: Vec<String>,
    #[serde(default = "default_resource_schema")]
    pub schema_version: String,
    #[serde(default)]
    pub authorizes_output: bool,
}

impl Default for ManufacturingResources {
    fn default() -> Self {
        Self {
            machine: None,
            tools: Vec::new(),
            frames: Vec::new(),
            registrations: Vec::new(),
            motions: Vec::new(),
            operations: Vec::new(),
            setup_frames: IndexMap::new(),
            offsets: None,
            limitations: Vec::new(),
            schema_version: RESOURCE_SCHEMA.to_string(),
            authorizes_output: false,
        }
    }
}

impl ManufacturingResources {
    // py: lathe_cam/cam_resources.py::ManufacturingResources.from_dict @ 6bd1c545885a
    pub fn from_dict(value: &Value) -> ScResult<Self> {
        let obj = value.as_object().ok_or_else(|| {
            ScError::ValueError("Unsupported manufacturing resources schema".to_string())
        })?;
        if obj.get("schema_version").and_then(Value::as_str) != Some(RESOURCE_SCHEMA) {
            return Err(ScError::ValueError(
                "Unsupported manufacturing resources schema".to_string(),
            ));
        }
        if obj.get("authorizes_output") != Some(&Value::Bool(false)) {
            return Err(ScError::ValueError(
                "Manufacturing resources cannot authorize output".to_string(),
            ));
        }
        let validated = _load("ManufacturingResources", value)?;
        serde_json::from_value(validated)
            .map_err(|e| ScError::ValueError(format!("Invalid manufacturing resources: {e}")))
    }
}

fn check_allowed_fields(obj: &serde_json::Map<String, Value>, allowed: &[&str]) -> ScResult<()> {
    let mut unknown = BTreeSet::new();
    for k in obj.keys() {
        if !allowed.contains(&k.as_str()) {
            unknown.insert(k.clone());
        }
    }
    if !unknown.is_empty() {
        let joined: Vec<&str> = unknown.iter().map(String::as_str).collect();
        return Err(ScError::ValueError(format!(
            "Unknown contract fields: {}",
            joined.join(", ")
        )));
    }
    Ok(())
}

// py: lathe_cam/cam_resources.py::_load @ 208ae1feeaf0
pub fn _load(kind: &str, value: &Value) -> ScResult<Value> {
    if value.is_null() || kind == "Any" {
        return Ok(value.clone());
    }
    if let Some(obj) = value.as_object() {
        match kind {
            "ManufacturingResources" => {
                check_allowed_fields(
                    obj,
                    &[
                        "machine",
                        "tools",
                        "frames",
                        "registrations",
                        "motions",
                        "operations",
                        "setup_frames",
                        "offsets",
                        "limitations",
                        "schema_version",
                        "authorizes_output",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "machine" => "MachineContract",
                        "tools" => "list[ToolContract]",
                        "frames" => "list[FrameContract]",
                        "registrations" => "list[FrameRegistration]",
                        "motions" => "list[MotionStream]",
                        "operations" => "list[OperationResources]",
                        "offsets" => "SourceRecord",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "SourceRecord" => {
                check_allowed_fields(
                    obj,
                    &["path", "schema", "sha256", "native_json", "tuple_paths"],
                )?;
                return Ok(value.clone());
            }
            "DeclaredValue" => {
                check_allowed_fields(obj, &["value", "unit", "state", "basis", "source_path"])?;
                return Ok(value.clone());
            }
            "GeometryDescription" => {
                check_allowed_fields(
                    obj,
                    &["representation", "frame_id", "parameters", "artifact_ref"],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = if k == "parameters" {
                        "dict[DeclaredValue]"
                    } else {
                        "Any"
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "ToolInstallation" => {
                check_allowed_fields(
                    obj,
                    &[
                        "machine_id",
                        "station",
                        "projection",
                        "geometry_offset",
                        "wear_offset",
                        "status",
                        "source",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "station" | "projection" | "geometry_offset" | "wear_offset" | "status" => {
                            "DeclaredValue"
                        }
                        "source" => "SourceRecord",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "ToolContract" => {
                check_allowed_fields(
                    obj,
                    &[
                        "tool_id",
                        "assembly_id",
                        "role",
                        "cutting",
                        "noncutting",
                        "mounting",
                        "limits",
                        "materials",
                        "reference_point",
                        "physical_evidence",
                        "source",
                        "installations",
                        "missing",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "cutting" | "noncutting" => "GeometryDescription",
                        "mounting" | "limits" => "dict[DeclaredValue]",
                        "materials" | "reference_point" | "physical_evidence" => "DeclaredValue",
                        "source" => "SourceRecord",
                        "installations" => "list[ToolInstallation]",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "MachineAxis" => {
                check_allowed_fields(
                    obj,
                    &["name", "kind", "unit", "travel", "minimum", "maximum"],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "travel" | "minimum" | "maximum" => "DeclaredValue",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "MachineContract" => {
                check_allowed_fields(
                    obj,
                    &[
                        "machine_id",
                        "axes",
                        "capabilities",
                        "envelope",
                        "spindles",
                        "turret",
                        "controller",
                        "source",
                        "kinematics",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "axes" => "list[MachineAxis]",
                        "capabilities" | "envelope" | "turret" | "controller" => {
                            "dict[DeclaredValue]"
                        }
                        "spindles" => "dict[dict[DeclaredValue]]",
                        "source" => "SourceRecord",
                        "kinematics" => "DeclaredValue",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "FrameRelation" => {
                check_allowed_fields(obj, &["kind", "state", "matrix", "parameters"])?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = if k == "parameters" {
                        "dict[DeclaredValue]"
                    } else {
                        "Any"
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "FrameContract" => {
                check_allowed_fields(
                    obj,
                    &[
                        "frame_id",
                        "coordinate_system",
                        "parent_id",
                        "to_parent",
                        "linear_unit",
                        "angular_unit",
                        "source",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "to_parent" => "FrameRelation",
                        "source" => "SourceRecord",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "FrameRegistration" => {
                check_allowed_fields(
                    obj,
                    &[
                        "registration_id",
                        "source_frame_id",
                        "target_frame_id",
                        "relation",
                        "application_boundary",
                        "source",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "relation" => "FrameRelation",
                        "source" => "SourceRecord",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "MotionPoint" => {
                check_allowed_fields(
                    obj,
                    &["frame_id", "linear_mm", "rotary_deg", "spindle_phase_deg"],
                )?;
                return Ok(value.clone());
            }
            "FeedContract" => {
                check_allowed_fields(obj, &["mode", "value", "unit"])?;
                return Ok(value.clone());
            }
            "SpindleSynchronization" => {
                check_allowed_fields(
                    obj,
                    &[
                        "spindle_id",
                        "lead_mm",
                        "signed_lead_mm",
                        "start_index",
                        "pass_index",
                    ],
                )?;
                return Ok(value.clone());
            }
            "MotionEvent" => {
                check_allowed_fields(
                    obj,
                    &[
                        "event_id",
                        "kind",
                        "operation_id",
                        "tool_id",
                        "setup_id",
                        "start",
                        "end",
                        "feed",
                        "spindle_rpm",
                        "synchronization",
                        "reference_point",
                        "compensation",
                        "arc_center_offset_mm",
                        "plane",
                        "requirement_ids",
                        "source_path",
                        "native_kind",
                        "parameters",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "start" | "end" => "MotionPoint",
                        "feed" => "FeedContract",
                        "synchronization" => "SpindleSynchronization",
                        "compensation" => "DeclaredValue",
                        "parameters" => "dict[DeclaredValue]",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "MotionStream" => {
                check_allowed_fields(
                    obj,
                    &[
                        "stream_id",
                        "events",
                        "source",
                        "native_convention",
                        "initial_position",
                        "offset_applications",
                        "limitations",
                        "content_sha256",
                    ],
                )?;
                let mut out = serde_json::Map::new();
                for (k, v) in obj {
                    let child_kind = match k.as_str() {
                        "events" => "list[MotionEvent]",
                        "source" => "SourceRecord",
                        "initial_position" => "MotionPoint",
                        _ => "Any",
                    };
                    out.insert(k.clone(), _load(child_kind, v)?);
                }
                return Ok(Value::Object(out));
            }
            "OperationResources" => {
                check_allowed_fields(
                    obj,
                    &[
                        "operation_id",
                        "tool_ids",
                        "motion_stream_ids",
                        "legacy_tool_refs",
                    ],
                )?;
                return Ok(value.clone());
            }
            _ => {}
        }
    }
    if let Some(inner) = kind.strip_prefix("list[").and_then(|s| s.strip_suffix(']')) {
        if let Some(arr) = value.as_array() {
            let mut out = Vec::with_capacity(arr.len());
            for v in arr {
                out.push(_load(inner, v)?);
            }
            return Ok(Value::Array(out));
        }
    }
    if let Some(inner) = kind.strip_prefix("dict[").and_then(|s| s.strip_suffix(']')) {
        if let Some(map) = value.as_object() {
            let mut out = serde_json::Map::new();
            for (k, v) in map {
                out.insert(k.clone(), _load(inner, v)?);
            }
            return Ok(Value::Object(out));
        }
    }
    Ok(value.clone())
}
