//! Additive CAM accounting contracts; none authorizes machining or NC export.
//!
//! Legacy identifiers are namespaced by adapters. Geometry is referenced, not copied
//! or reconstructed here. A digest of a replay record is not a B-rep checksum.
//! Ported 1:1 from `lathe_cam/cam_contracts.py`.

use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};
use serde::{Deserialize, Serialize};

use crate::cam_resources::ManufacturingResources;

pub const SCHEMA_VERSION: &str = "manufacturing-job/v1";

fn default_one() -> i64 {
    1
}

fn default_recognized() -> String {
    "recognized".to_string()
}

fn default_true() -> bool {
    true
}

fn default_legacy_declared_setup() -> String {
    "legacy_declared_setup".to_string()
}

fn default_unavailable() -> String {
    "unavailable".to_string()
}

fn default_unresolved() -> String {
    "unresolved".to_string()
}

fn default_candidate() -> String {
    "candidate".to_string()
}

fn default_selected() -> String {
    "selected".to_string()
}

fn default_existing_verifier_result() -> String {
    "existing_verifier_result".to_string()
}

fn default_schema_version() -> String {
    SCHEMA_VERSION.to_string()
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TargetRef {
    pub source_sha256: String,
    pub body_id: Option<String>,
    pub frame_id: String,
    #[serde(default)]
    pub source_face_ids: Vec<i64>,
    #[serde(default = "default_one")]
    pub body_count: i64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkRequirement {
    pub requirement_id: String,
    pub kind: String,
    pub capability: String,
    pub scope: String,
    #[serde(default)]
    pub source_face_ids: Vec<i64>,
    #[serde(default = "default_recognized")]
    pub recognition: String,
    #[serde(default)]
    pub reason: String,
    #[serde(default = "default_true")]
    pub required_for_complete_part: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SetupRef {
    pub setup_id: String,
    pub frame_id: String,
    pub definition_sha256: String,
    pub source_path: String,
    #[serde(default = "default_legacy_declared_setup")]
    pub basis: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StockRef {
    pub stock_id: String,
    pub representation: String,
    pub frame_id: String,
    #[serde(default)]
    pub producer_id: Option<String>,
    #[serde(default)]
    pub identity_sha256: Option<String>,
    #[serde(default = "default_unavailable")]
    pub identity_basis: String,
    #[serde(default)]
    pub committed: bool,
    #[serde(default = "default_unresolved")]
    pub retained_component: String,
    #[serde(default)]
    pub source_path: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OperationNode {
    pub operation_id: String,
    pub strategy_id: String,
    pub stage_id: String,
    #[serde(default)]
    pub requirement_ids: Vec<String>,
    #[serde(default)]
    pub prerequisites: Vec<String>,
    #[serde(default)]
    pub setup_ids: Vec<String>,
    #[serde(default)]
    pub tool_refs: Vec<String>,
    #[serde(default)]
    pub stock_before_id: Option<String>,
    #[serde(default)]
    pub stock_after_id: Option<String>,
    #[serde(default = "default_candidate")]
    pub status: String,
    #[serde(default = "default_selected")]
    pub branch_id: String,
    #[serde(default)]
    pub evidence_ids: Vec<String>,
    #[serde(default)]
    pub source_path: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VerificationEvidence {
    pub evidence_id: String,
    pub kind: String,
    pub scope: String,
    pub scope_id: String,
    pub status: String,
    pub bindings: IndexMap<String, String>,
    #[serde(default)]
    pub requirement_ids: Vec<String>,
    #[serde(default)]
    pub operation_ids: Vec<String>,
    #[serde(default)]
    pub source_path: String,
    #[serde(default)]
    pub source_record_sha256: String,
    #[serde(default = "default_existing_verifier_result")]
    pub basis: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ManufacturingJob {
    pub target: TargetRef,
    #[serde(default)]
    pub requirements: Vec<WorkRequirement>,
    #[serde(default)]
    pub setups: Vec<SetupRef>,
    #[serde(default)]
    pub stocks: Vec<StockRef>,
    #[serde(default)]
    pub operations: Vec<OperationNode>,
    #[serde(default)]
    pub evidence: Vec<VerificationEvidence>,
    #[serde(default)]
    pub bindings: IndexMap<String, String>,
    #[serde(default)]
    pub selected_sequence: Vec<String>,
    #[serde(default)]
    pub face_accounting: JsonMap<String, Value>,
    #[serde(default)]
    pub limitations: Vec<String>,
    #[serde(default = "default_schema_version")]
    pub schema_version: String,
    #[serde(default)]
    pub authorizes_output: bool,
    #[serde(default)]
    pub resources: Option<ManufacturingResources>,
}

impl ManufacturingJob {
    // py: lathe_cam/cam_contracts.py::ManufacturingJob.to_dict @ 7cfed6f3456f
    pub fn to_dict(&self) -> ScResult<Value> {
        Ok(serde_json::to_value(self)?)
    }

    // py: lathe_cam/cam_contracts.py::ManufacturingJob.from_dict @ 775392408aec
    pub fn from_dict(value: &Value) -> ScResult<Self> {
        // Load the contract, ignoring derived summaries that must be recomputed.
        let obj = value.as_object().ok_or_else(|| {
            ScError::ValueError("Unsupported ManufacturingJob schema".to_string())
        })?;
        if obj.get("schema_version").and_then(Value::as_str) != Some(SCHEMA_VERSION) {
            return Err(ScError::ValueError(
                "Unsupported ManufacturingJob schema".to_string(),
            ));
        }
        if obj.get("authorizes_output") != Some(&Value::Bool(false)) {
            return Err(ScError::ValueError(
                "ManufacturingJob v1 cannot authorize output".to_string(),
            ));
        }
        let target_val = obj
            .get("target")
            .ok_or_else(|| ScError::KeyError("target".to_string()))?;
        let target: TargetRef = serde_json::from_value(target_val.clone())
            .map_err(|e| ScError::TypeError(format!("Invalid TargetRef: {e}")))?;
        let requirements: Vec<WorkRequirement> = match obj.get("requirements") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid WorkRequirement: {e}")))?,
            None => Vec::new(),
        };
        let setups: Vec<SetupRef> = match obj.get("setups") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid SetupRef: {e}")))?,
            None => Vec::new(),
        };
        let stocks: Vec<StockRef> = match obj.get("stocks") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid StockRef: {e}")))?,
            None => Vec::new(),
        };
        let operations: Vec<OperationNode> = match obj.get("operations") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid OperationNode: {e}")))?,
            None => Vec::new(),
        };
        let evidence: Vec<VerificationEvidence> = match obj.get("evidence") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid VerificationEvidence: {e}")))?,
            None => Vec::new(),
        };
        let bindings: IndexMap<String, String> = match obj.get("bindings") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid bindings: {e}")))?,
            None => IndexMap::new(),
        };
        let selected_sequence: Vec<String> = match obj.get("selected_sequence") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid selected_sequence: {e}")))?,
            None => Vec::new(),
        };
        let face_accounting: JsonMap<String, Value> = match obj.get("face_accounting") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid face_accounting: {e}")))?,
            None => JsonMap::new(),
        };
        let limitations: Vec<String> = match obj.get("limitations") {
            Some(v) => serde_json::from_value(v.clone())
                .map_err(|e| ScError::TypeError(format!("Invalid limitations: {e}")))?,
            None => Vec::new(),
        };
        let resources = match obj.get("resources") {
            Some(v) if !v.is_null() => Some(ManufacturingResources::from_dict(v)?),
            _ => None,
        };
        Ok(Self {
            target,
            requirements,
            setups,
            stocks,
            operations,
            evidence,
            bindings,
            selected_sequence,
            face_accounting,
            limitations,
            schema_version: SCHEMA_VERSION.to_string(),
            authorizes_output: false,
            resources,
        })
    }
}
