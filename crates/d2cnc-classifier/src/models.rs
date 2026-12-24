use std::any::Any;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use serde::{Deserialize, Serialize};

use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ProcessFamily {
    #[serde(rename = "turning")]
    TURNING,
    #[serde(rename = "turn_mill")]
    TURN_MILL,
    #[serde(rename = "section")]
    SECTION,
    #[serde(rename = "sheet_metal")]
    SHEET_METAL,
    #[serde(rename = "milling")]
    MILLING,
    #[serde(rename = "mill_5axis")]
    MILL_5AXIS,
    #[serde(rename = "ambiguous")]
    AMBIGUOUS,
}

impl ProcessFamily {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::TURNING => "turning",
            Self::TURN_MILL => "turn_mill",
            Self::SECTION => "section",
            Self::SHEET_METAL => "sheet_metal",
            Self::MILLING => "milling",
            Self::MILL_5AXIS => "mill_5axis",
            Self::AMBIGUOUS => "ambiguous",
        }
    }

    pub fn from_value(value: &str) -> ScResult<Self> {
        match value {
            "turning" => Ok(Self::TURNING),
            "turn_mill" => Ok(Self::TURN_MILL),
            "section" => Ok(Self::SECTION),
            "sheet_metal" => Ok(Self::SHEET_METAL),
            "milling" => Ok(Self::MILLING),
            "mill_5axis" | "five_axis" | "5axis" => Ok(Self::MILL_5AXIS),
            "ambiguous" => Ok(Self::AMBIGUOUS),
            other => Err(ScError::ValueError(format!(
                "'{other}' is not a valid ProcessFamily"
            ))),
        }
    }
}

impl std::fmt::Display for ProcessFamily {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ClassificationStatus {
    #[serde(rename = "classified")]
    CLASSIFIED,
    #[serde(rename = "ambiguous")]
    AMBIGUOUS,
    #[serde(rename = "unsupported")]
    UNSUPPORTED,
    #[serde(rename = "error")]
    ERROR,
    #[serde(rename = "timeout")]
    TIMEOUT,
}

impl ClassificationStatus {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::CLASSIFIED => "classified",
            Self::AMBIGUOUS => "ambiguous",
            Self::UNSUPPORTED => "unsupported",
            Self::ERROR => "error",
            Self::TIMEOUT => "timeout",
        }
    }

    pub fn from_value(value: &str) -> ScResult<Self> {
        match value {
            "classified" => Ok(Self::CLASSIFIED),
            "ambiguous" => Ok(Self::AMBIGUOUS),
            "unsupported" => Ok(Self::UNSUPPORTED),
            "error" => Ok(Self::ERROR),
            "timeout" => Ok(Self::TIMEOUT),
            other => Err(ScError::ValueError(format!(
                "'{other}' is not a valid ClassificationStatus"
            ))),
        }
    }
}

impl std::fmt::Display for ClassificationStatus {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AxisCandidate {
    pub label: String,
    pub score: f64,
    pub origin: Option<(f64, f64, f64)>,
    pub direction: Option<(f64, f64, f64)>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FaceFeature {
    pub index: i64,
    pub surface_type: String,
    pub area: f64,
    pub center: (f64, f64, f64),
    pub orientation: i64,
    pub normal: Option<(f64, f64, f64)>,
    pub oriented_normal: Option<(f64, f64, f64)>,
    pub axis_origin: Option<(f64, f64, f64)>,
    pub axis_direction: Option<(f64, f64, f64)>,
    pub radius: Option<f64>,
    pub angular_span: Option<f64>,
    pub body_id: i64,
    pub concave: Option<bool>,
    pub extrusion_direction: Option<(f64, f64, f64)>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeFeature {
    pub index: i64,
    pub curve_type: String,
    pub length: f64,
    pub center: (f64, f64, f64),
    pub orientation: i64,
    pub vertex_ids: Vec<i64>,
    pub face_ids: Vec<i64>,
    pub radius: Option<f64>,
    pub body_ids: Vec<i64>,
    pub curve_origin: Option<(f64, f64, f64)>,
    pub curve_x_direction: Option<(f64, f64, f64)>,
    pub curve_y_direction: Option<(f64, f64, f64)>,
    pub parameter_range: Option<(f64, f64)>,
    pub minor_radius: Option<f64>,
    pub convexity: Option<String>,
    pub dihedral_deg: Option<f64>,
}

#[derive(Clone)]
pub struct OpaqueShape(pub Arc<dyn Any + Send + Sync>);

impl std::fmt::Debug for OpaqueShape {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("OpaqueShape(..)")
    }
}

#[derive(Debug)]
pub struct StepGeometry {
    pub source_sha256: Option<String>,
    pub path: PathBuf,
    pub filename: String,
    pub shape: Option<OpaqueShape>,
    pub body_count: i64,
    pub loose_face_count: i64,
    pub ignored_loose_face_count: i64,
    pub flat_face_count: i64,
    pub volume: Option<f64>,
    pub surface_area: Option<f64>,
    pub face_count: i64,
    pub edge_count: i64,
    pub cylindrical_face_count: i64,
    pub planar_face_count: i64,
    pub bounds_min: Option<(f64, f64, f64)>,
    pub bounds_max: Option<(f64, f64, f64)>,
    pub center_of_mass: Option<(f64, f64, f64)>,
    pub principal_moments: Option<(f64, f64, f64)>,
    pub principal_axes: Option<Vec<(f64, f64, f64)>>,
    pub face_features: Vec<FaceFeature>,
    pub edge_features: Vec<EdgeFeature>,
    pub vertex_points: IndexMap<i64, (f64, f64, f64)>,
    pub face_edges: IndexMap<i64, Vec<i64>>,
    pub face_adjacency: Vec<(i64, i64)>,
    pub boundary_intervals: IndexMap<String, (f64, f64)>,
    pub backend_name: Option<String>,
    pub backend_version: Option<String>,
    pub load_warnings: Vec<String>,
    pub text_sample: String,
    pub runtime_cache: Mutex<IndexMap<String, OpaqueShape>>,
}

impl Clone for StepGeometry {
    fn clone(&self) -> Self {
        Self {
            source_sha256: self.source_sha256.clone(),
            path: self.path.clone(),
            filename: self.filename.clone(),
            shape: self.shape.clone(),
            body_count: self.body_count,
            loose_face_count: self.loose_face_count,
            ignored_loose_face_count: self.ignored_loose_face_count,
            flat_face_count: self.flat_face_count,
            volume: self.volume,
            surface_area: self.surface_area,
            face_count: self.face_count,
            edge_count: self.edge_count,
            cylindrical_face_count: self.cylindrical_face_count,
            planar_face_count: self.planar_face_count,
            bounds_min: self.bounds_min,
            bounds_max: self.bounds_max,
            center_of_mass: self.center_of_mass,
            principal_moments: self.principal_moments,
            principal_axes: self.principal_axes.clone(),
            face_features: self.face_features.clone(),
            edge_features: self.edge_features.clone(),
            vertex_points: self.vertex_points.clone(),
            face_edges: self.face_edges.clone(),
            face_adjacency: self.face_adjacency.clone(),
            boundary_intervals: self.boundary_intervals.clone(),
            backend_name: self.backend_name.clone(),
            backend_version: self.backend_version.clone(),
            load_warnings: self.load_warnings.clone(),
            text_sample: self.text_sample.clone(),
            runtime_cache: {
                let mut cloned_cache = IndexMap::new();
                if let Ok(guard) = self.runtime_cache.lock() {
                    if let Some(st) = guard.get("section_target") {
                        cloned_cache.insert("section_target".to_string(), st.clone());
                    }
                }
                Mutex::new(cloned_cache)
            },
        }
    }
}

impl StepGeometry {
    pub fn new(path: PathBuf, filename: String) -> Self {
        Self {
            source_sha256: None,
            path,
            filename,
            shape: None,
            body_count: 0,
            loose_face_count: 0,
            ignored_loose_face_count: 0,
            flat_face_count: 0,
            volume: None,
            surface_area: None,
            face_count: 0,
            edge_count: 0,
            cylindrical_face_count: 0,
            planar_face_count: 0,
            bounds_min: None,
            bounds_max: None,
            center_of_mass: None,
            principal_moments: None,
            principal_axes: None,
            face_features: Vec::new(),
            edge_features: Vec::new(),
            vertex_points: IndexMap::new(),
            face_edges: IndexMap::new(),
            face_adjacency: Vec::new(),
            boundary_intervals: IndexMap::new(),
            backend_name: None,
            backend_version: None,
            load_warnings: Vec::new(),
            text_sample: String::new(),
            runtime_cache: Mutex::new(IndexMap::new()),
        }
    }

    pub fn shape_ref(&self) -> Option<&TopoDS_Shape> {
        self.shape
            .as_ref()
            .and_then(|s| s.0.downcast_ref::<TopoDS_Shape>())
    }

    pub fn set_shape(&mut self, shape: TopoDS_Shape) {
        self.shape = Some(OpaqueShape(Arc::new(shape)));
    }

    pub fn shape_ptr_eq(&self, other: Option<&OpaqueShape>) -> bool {
        match (self.shape.as_ref(), other) {
            (Some(a), Some(b)) => Arc::ptr_eq(&a.0, &b.0),
            (None, None) => true,
            _ => false,
        }
    }

    pub fn cache_get<T: Any + Send + Sync + 'static>(&self, key: &str) -> Option<Arc<T>> {
        let guard = self.runtime_cache.lock().ok()?;
        let item = guard.get(key)?;
        Arc::clone(&item.0).downcast::<T>().ok()
    }

    pub fn cache_set<T: Any + Send + Sync + 'static>(&self, key: &str, value: Arc<T>) {
        if let Ok(mut guard) = self.runtime_cache.lock() {
            guard.insert(key.to_string(), OpaqueShape(value));
        }
    }

    // py: classifier/models.py::StepGeometry.is_single_solid @ ab4f869301e1
    pub fn is_single_solid(&self) -> bool {
        self.body_count == 1
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TestResult {
    pub passed: bool,
    pub confidence: f64,
    pub details: JsonMap<String, Value>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ClassificationResult {
    pub family: Option<ProcessFamily>,
    pub confidence: Option<f64>,
    pub candidates: Vec<Value>,
    pub spin_test: Option<Value>,
    pub unfold_test: Option<Value>,
    pub milling_evidence: Option<Value>,
    pub debug_log: Vec<Value>,
    pub engine_version: String,
    pub manufacturing_plan: Option<Value>,
    pub sheet_metal_analysis: Option<Value>,
    pub status: ClassificationStatus,
    pub backend_name: String,
    pub backend_version: String,
    pub algorithm_fingerprint: String,
    pub runtime_seconds: Option<f64>,
    pub error_code: Option<String>,
    pub error_message: Option<String>,
    pub feature_register: Option<Value>,
    pub pmi: Option<Value>,
    pub tolerances: Option<Value>,
    pub flat_cut_fallback: Option<Value>,
    pub edm_geometry: Option<Value>,
    pub through_profile: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mfg_model: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feature_patterns: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub five_axis_evidence: Option<Value>,
}

impl ClassificationResult {
    // py: classifier/models.py::ClassificationResult.__post_init__ @ 7a7b2ac8780d
    pub fn __post_init__(&mut self) {
        self.manufacturing_plan = normalize_routing_plan(self.manufacturing_plan.take());
    }

    // py: classifier/models.py::ClassificationResult.to_dict @ 8db7d9ace5a2
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let raw = serde_json::to_value(self).unwrap_or(Value::Object(JsonMap::new()));
        let Value::Object(mut data) = _asdict(&raw) else {
            return JsonMap::new();
        };
        let plan = data
            .get("manufacturing_plan")
            .cloned()
            .filter(|v| !v.is_null());
        let normalized_plan = normalize_routing_plan(plan);
        data.insert(
            "manufacturing_plan".to_string(),
            normalized_plan.unwrap_or(Value::Null),
        );
        data.insert(
            "family".to_string(),
            match self.family {
                Some(f) => Value::String(f.as_str().to_string()),
                None => Value::Null,
            },
        );
        data.insert(
            "status".to_string(),
            Value::String(self.status.as_str().to_string()),
        );
        if self.family == Some(ProcessFamily::SECTION) {
            let section_val = data
                .get("manufacturing_plan")
                .and_then(|v| v.as_object())
                .and_then(|m| m.get("section"))
                .cloned()
                .unwrap_or(Value::Null);
            data.insert("section".to_string(), section_val);
        }
        data
    }
}

// py: classifier/models.py::_asdict @ 50d6c9fb5104
pub fn _asdict(obj: &Value) -> Value {
    match obj {
        Value::Null | Value::Bool(_) | Value::Number(_) | Value::String(_) => obj.clone(),
        Value::Array(items) => {
            let mut out = Vec::with_capacity(items.len());
            for item in items {
                out.push(_asdict(item));
            }
            Value::Array(out)
        }
        Value::Object(map) => {
            let mut out = JsonMap::with_capacity(map.len());
            for (key, value) in map {
                out.insert(key.clone(), _asdict(value));
            }
            Value::Object(out)
        }
    }
}

// py: classifier/models.py::normalize_routing_plan @ 384fbce329be
pub fn normalize_routing_plan(plan: Option<Value>) -> Option<Value> {
    let Some(Value::Object(map)) = plan else {
        return plan;
    };
    if map.is_empty() || !map.contains_key("feasibility") {
        return Some(Value::Object(map));
    }
    let mut converted = map;
    let previous = converted.shift_remove("feasibility");
    if !converted.contains_key("routing_evidence") {
        let mapped = match previous.as_ref().and_then(|v| v.as_str()) {
            Some("primary_process_capable") => "strong",
            Some("conditional") => "partial",
            _ => "weak",
        };
        converted.insert(
            "routing_evidence".to_string(),
            Value::String(mapped.to_string()),
        );
    }
    let family = match converted.get("selected_family").and_then(|v| v.as_str()) {
        Some("turning") => "Turning",
        Some("turn_mill") => "Turn + Mill",
        Some("sheet_metal") => "Sheet Metal",
        Some("milling") => "Milling",
        Some("mill_5axis") => "5-Axis Milling",
        Some("section") => "Section",
        Some("ambiguous") => "Ambiguous",
        _ => "selected",
    };
    converted.insert(
        "summary".to_string(),
        Value::String(format!(
            "Routing evidence for the {family} flow; machinability is decided by that flow's CAM."
        )),
    );
    let assumptions: Vec<Value> = converted
        .get("assumptions")
        .and_then(|v| v.as_array())
        .map(|items| {
            items
                .iter()
                .map(|value| {
                    let text = match value {
                        Value::String(s) => s.clone(),
                        other => other.to_string(),
                    };
                    if text.to_lowercase().contains("feasibility") {
                        Value::String(
                            "Routing evidence covers nominal STEP topology only; the flow's CAM decides machinability."
                                .to_string(),
                        )
                    } else {
                        value.clone()
                    }
                })
                .collect()
        })
        .unwrap_or_default();
    converted.insert("assumptions".to_string(), Value::Array(assumptions));
    Some(Value::Object(converted))
}
