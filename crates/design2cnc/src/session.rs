//! Staged zero-overhead API for in-process D2O reuse (`StepSession`).
//!
//! Parses STEP geometry ONCE via `d2cnc_cad::cached_solidcore_node_brep_arc` + `MfgModelCache`,
//! then shares `Arc<MfgPartModel>` directly across classification, lathe planning, milling
//! planning, ClearNC translation (`ClearncMfgBridge`), and ClearNC compilation/verification.

use std::collections::HashSet;
#[cfg(feature = "clearnc-compile")]
use std::collections::{BTreeMap, HashMap};
use std::rc::Rc;
use std::sync::{Arc, Once};

#[cfg(feature = "clearnc-compile")]
use clearnc::{LathePostOptions, Mill3PostOptions, Mill5PostOptions, ToolSetupOptions};
use d2cnc_5axis_cam::{plan_mill5_part, Mill5PlanRequest, Mill5ProgramPlan};
use d2cnc_classifier::models::ClassificationResult;
use d2cnc_classifier::pmi::{has_pmi_tokens, read_pmi};
#[cfg(feature = "clearnc-compile")]
use d2cnc_clearnc::clearnc_adapter::ClearncToolOffset;
use d2cnc_clearnc::clearnc_lathe::{translate_lathe_result, LatheClearncPlan};
use d2cnc_clearnc::clearnc_mill5::{translate_mill5_program, Mill5ClearncPlan};
use d2cnc_clearnc::clearnc_milling::{translate_milling_program, MillingClearncPlan};
#[cfg(feature = "clearnc-compile")]
use d2cnc_clearnc::clearnc_pipeline::{
    compile_clearnc_source_with_config, ClearncCompileConfig, ClearncCompileOutcome,
};
use d2cnc_mfg_model::{ClearncMfgBridge, MfgPartModel};
use d2cnc_milling_cam::feature_intents::parse_metric_thread_spec;
use d2cnc_milling_cam::machining_feature_recognition::MachiningFeatureRecognizer;
use d2cnc_milling_cam::machining_target::SnapshotRead;
use d2cnc_milling_cam::mfg_model_bridge::mfg_model_from_step_bytes;
use d2cnc_milling_cam::milling_program::{build_program, BuildProgramArgs, StorageRead};
use d2cnc_milling_cam::milling_release_programs::post_part;
use d2cnc_milling_cam::milling_surface_extraction::{with_step_reads, StepReads};
use sc_occ::GeomAbs::GeomAbs_SurfaceType;
use sc_occ::TopAbs::TopAbs_ShapeEnum;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::JsonMap;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};

use crate::presets::{Mill5MachineSetup, MillingMachineSetup};
use crate::{Result, StepToNcError};

static MILLING_STOCK_ENGINE_INIT: Once = Once::new();

fn ensure_milling_stock_engine() {
    MILLING_STOCK_ENGINE_INIT.call_once(|| {
        d2cnc_milling_cam::cnc_stock::set_planning_engine(Some(Arc::new(
            |_cfg, _bbox, _proc| Ok(None),
        )));
    });
}

/// Configuration for [`StepSession::plan_milling`].
#[derive(Clone, Debug)]
pub struct MillingPlanConfig {
    pub setup: MillingMachineSetup,
    pub part_check: bool,
    pub run_post_part: bool,
    /// Optional explicit/PMI thread specifications to preserve into `MachiningFeatureRecognizer`
    /// alongside any threads automatically extracted from STEP PMI annotations.
    pub threads: Vec<Value>,
    /// When `false` (default), [`StepSession::plan_milling`] runs a fast (<10 ms) Tier-0 5-axis
    /// pre-flight check and fails immediately with `mill3axis_unsupported_5axis_geometry` on
    /// genuine 5-axis parts instead of stalling the 3-axis recognizer. Set `true` to opt in to
    /// best-effort 3-axis planning anyway.
    pub allow_3axis_best_effort: bool,
}

impl MillingPlanConfig {
    pub fn new(setup: MillingMachineSetup) -> Self {
        Self {
            setup,
            part_check: false,
            run_post_part: true,
            threads: Vec::new(),
            allow_3axis_best_effort: false,
        }
    }
}

/// Output of [`StepSession::plan_milling`].
#[derive(Clone, Debug)]
pub struct MillingPlanOutput {
    pub geometry_data: Value,
    pub program: Value,
    pub posted: Value,
    pub state: Value,
}

/// Configuration for [`StepSession::plan_mill5`].
#[derive(Clone, Debug)]
pub struct Mill5PlanConfig {
    pub setup: Mill5MachineSetup,
    pub scallop_height_mm: f64,
    pub enable_simultaneous_5x: bool,
    pub max_workplanes: usize,
    pub max_simultaneous_moves: usize,
}

impl Mill5PlanConfig {
    pub fn new(setup: Mill5MachineSetup) -> Self {
        let defaults = Mill5PlanRequest::default();
        Self {
            setup,
            scallop_height_mm: defaults.scallop_height_mm,
            enable_simultaneous_5x: defaults.enable_simultaneous_5x,
            max_workplanes: defaults.max_workplanes,
            max_simultaneous_moves: defaults.max_simultaneous_moves,
        }
    }
}

/// Output of [`StepSession::plan_mill5`].
#[derive(Clone, Debug)]
pub struct Mill5PlanOutput {
    pub request: Mill5PlanRequest,
    pub plan: Mill5ProgramPlan,
}

/// Options for [`compile_and_verify`].
#[cfg(feature = "clearnc-compile")]
#[derive(Clone, Debug, Default)]
pub struct CompileAndVerifyOptions {
    pub controller: Option<String>,
    pub tooling_map: Option<HashMap<String, usize>>,
    pub tool_offsets: Option<BTreeMap<String, ClearncToolOffset>>,
    pub program_number: Option<u32>,
    pub optimize_tool_changes: Option<bool>,
    pub resolution: Option<String>,
    pub mill3_post: Mill3PostOptions,
    pub mill5_post: Mill5PostOptions,
    pub lathe_post: LathePostOptions,
    pub tool_setup: ToolSetupOptions,
    pub has_probe: Option<bool>,
    pub pickup_mode: Option<String>,
    pub certify: bool,
    pub normalize_crlf: bool,
}

/// Reusable, zero-copy STEP manufacturing session backed by Layer 2 [`MfgPartModel`].
#[derive(Clone)]
pub struct StepSession {
    model: Arc<MfgPartModel>,
    step_bytes: Option<Arc<[u8]>>,
    label: String,
    source_sha256: String,
}

impl StepSession {
    /// Parse STEP bytes ONCE via SolidCore + `MfgModelCache::global()`.
    pub fn from_step_bytes(
        bytes: &[u8],
        node_id: Option<&str>,
        label: Option<&str>,
    ) -> Result<Self> {
        let model = mfg_model_from_step_bytes(bytes, node_id)
            .map_err(|e| StepToNcError::StepLoad(e.to_string()))?;
        let sha = hex::encode(Sha256::digest(bytes));
        let owned: Arc<[u8]> = Arc::from(bytes);
        Ok(Self {
            model,
            step_bytes: Some(owned),
            label: label.unwrap_or("part.step").to_string(),
            source_sha256: sha,
        })
    }

    /// Wrap an already-built `Arc<MfgPartModel>` with zero STEP parsing and zero copies.
    pub fn from_mfg_model(
        model: Arc<MfgPartModel>,
        step_bytes: Option<Arc<[u8]>>,
        label: Option<&str>,
    ) -> Self {
        let sha = step_bytes
            .as_deref()
            .map(|b| hex::encode(Sha256::digest(b)))
            .unwrap_or_else(|| format!("mfg-ptr:{:p}", Arc::as_ptr(&model)));
        Self {
            model,
            step_bytes,
            label: label.unwrap_or("part.step").to_string(),
            source_sha256: sha,
        }
    }

    pub fn mfg_model(&self) -> &Arc<MfgPartModel> {
        &self.model
    }

    /// Bounding-box center `[cx, cy, cz]` (mm) of the raw STEP B-Rep geometry before milling
    /// centering (`p_centered = p_raw - c_raw`).
    pub fn raw_part_center_mm(&self) -> Option<[f64; 3]> {
        let shape = TopoDS_Shape::from_solidcore_brep(Arc::clone(self.model.brep()));
        if shape.IsNull() {
            return None;
        }
        let mut bnd = sc_occ::Bnd::Bnd_Box::new();
        sc_occ::BRepBndLib::brepbndlib::AddOptimal_with(&shape, &mut bnd, false, false).ok()?;
        let (x_min, y_min, z_min, x_max, y_max, z_max) = bnd.Get().ok()?;
        if [x_min, y_min, z_min, x_max, y_max, z_max]
            .iter()
            .all(|v| v.is_finite())
        {
            Some([
                0.5 * (x_min + x_max),
                0.5 * (y_min + y_max),
                0.5 * (z_min + z_max),
            ])
        } else {
            None
        }
    }

    pub fn step_bytes(&self) -> Option<&[u8]> {
        self.step_bytes.as_deref()
    }

    pub fn label(&self) -> &str {
        &self.label
    }

    pub fn source_sha256(&self) -> &str {
        &self.source_sha256
    }

    /// Build the read-only Layer 2 ClearNC bridge (patterns, contours, precedence).
    pub fn clearnc_mfg_bridge(&self) -> ClearncMfgBridge {
        self.model.clearnc_bridge()
    }

    /// Stage 2: Classify manufacturing process family reusing `Arc<MfgPartModel>`.
    pub fn classify(&self) -> Result<ClassificationResult> {
        d2cnc_lathe_cam::init_runtime_hooks();
        let res = d2cnc_classifier::classify_with_mfg_model(
            Arc::clone(&self.model),
            &self.label,
            Some(self.source_sha256.clone()),
            self.step_bytes.as_deref(),
        );
        Ok(res)
    }

    /// Fast Stage 2: Classify manufacturing process family only (`status`, `family`, `confidence`)
    /// without building the full feature register or running modeled-thread section ray-casting.
    pub fn classify_family(&self) -> Result<ClassificationResult> {
        d2cnc_lathe_cam::init_runtime_hooks();
        let res = d2cnc_classifier::classify_family_with_mfg_model(
            Arc::clone(&self.model),
            &self.label,
            Some(self.source_sha256.clone()),
        );
        Ok(res)
    }

    /// Stage 3a: Run in-memory CNC lathe planning (`v1_engine::run_v1_job_with_mfg_model`).
    pub fn plan_lathe(&self, request: &JsonMap<String, Value>) -> Result<Value> {
        self.plan_lathe_with_output_dir(request, None)
    }

    /// Stage 3a: Run CNC lathe planning, optionally writing reference legacy NC artifacts into
    /// `output_dir` (used by `include_geom_verify` for apples-to-apples lathe parity checking).
    pub fn plan_lathe_with_output_dir(
        &self,
        request: &JsonMap<String, Value>,
        output_dir: Option<&std::path::Path>,
    ) -> Result<Value> {
        d2cnc_lathe_cam::init_runtime_hooks();
        let map = d2cnc_lathe_cam::v1_engine::run_v1_job_with_mfg_model(
            Arc::clone(&self.model),
            &self.label,
            Some(self.source_sha256.clone()),
            request,
            None,
            output_dir,
            None,
            None,
        );
        Ok(Value::Object(map))
    }

    /// Stage 3b: Run in-memory 3-axis CNC milling planning (`milling_program::build_program` + `post_part`).
    pub fn plan_milling(&self, cfg: &MillingPlanConfig) -> Result<MillingPlanOutput> {
        if !cfg.allow_3axis_best_effort {
            let assessment = d2cnc_classifier::detect_five_axis_from_mfg_model(&self.model);
            if assessment.is_five_axis {
                return Err(StepToNcError::MillingPlan(format!(
                    "mill3axis_unsupported_5axis_geometry: {} Re-run with --process auto or --process mill5axis.",
                    assessment.summary
                )));
            }
        }
        ensure_milling_stock_engine();
        let geom_data = self.extract_milling_geometry_data(
            &cfg.setup.material_family,
            &cfg.setup.material_grade,
            cfg.setup.stock_override.as_ref(),
            &cfg.threads,
        )?;
        let body_bbox = geom_data.get("bounding_box").cloned().unwrap_or(json!({}));
        let body = json!({
            "id": format!("body-{}", self.label),
            "material": cfg.setup.material_grade,
            "material_family": cfg.setup.material_family,
            "material_grade": cfg.setup.material_grade,
            "process_type": "cnc_milling",
            "bounding_box": body_bbox,
            "geometry_data": with_stored_analysis(&geom_data)?,
        });

        let step_arc: Arc<[u8]> = match &self.step_bytes {
            Some(b) => Arc::clone(b),
            None => {
                // Export STEP bytes in memory from the B-Rep if session was built from MfgPartModel alone.
                let shape = TopoDS_Shape::from_solidcore_brep(Arc::clone(self.model.brep()));
                let mut writer = sc_occ::STEPControl::STEPControl_Writer::new();
                writer
                    .Transfer(&shape, sc_occ::STEPControl::STEPControl_AsIs)
                    .map_err(|e| StepToNcError::MillingPlan(format!("STEP transfer failed: {e}")))?;
                let bytes = writer
                    .write_to_bytes(&self.label)
                    .map_err(|e| StepToNcError::MillingPlan(format!("STEP export failed: {e}")))?;
                Arc::from(bytes)
            }
        };

        let bytes_a = Arc::clone(&step_arc);
        let bytes_b = Arc::clone(&step_arc);
        let bytes_c = Arc::clone(&step_arc);
        let read: StorageRead = Rc::new(move |_key: &str| SnapshotRead::Contents(bytes_a.to_vec()));
        let step_reads = StepReads {
            private_artifact: Rc::new(move |_key: &str, _root: &str| Ok(bytes_b.to_vec())),
            part_step_contents: Rc::new(move |_facts: &Value, _node: &str| Ok(bytes_c.to_vec())),
        };
        let not_needed: HashSet<String> = HashSet::new();

        let program = build_program(
            &body,
            None,
            BuildProgramArgs {
                tool_snapshot: &cfg.setup.tool_snapshot,
                milling_cutters: cfg.setup.cutters.as_slice().into(),
                machine: &cfg.setup.machine,
                cutting: Some(&cfg.setup.cutting),
                keep_toolpaths: true,
                on_operation: None,
                plan_tools: None,
                part_check: cfg.part_check,
                not_needed: &not_needed,
                plan: None,
                replace_tools: false,
                holder_tools: None,
                force_limits: None,
                read,
                step_reads: Some(step_reads.clone()),
            },
        )
        .map_err(|e| StepToNcError::MillingPlan(e.to_string()))?;

        if program.get("status").and_then(Value::as_str) != Some("complete") {
            let st = program
                .get("status")
                .and_then(Value::as_str)
                .unwrap_or("incomplete");
            let mut details: Vec<String> = Vec::new();
            if let Some(ops) = program.get("operations").and_then(Value::as_array) {
                for op in ops {
                    let op_status = op.get("status").and_then(Value::as_str).unwrap_or("");
                    if op_status != "ready" {
                        let id = op.get("id").and_then(Value::as_str).unwrap_or("op");
                        let kind = op
                            .get("operation_type")
                            .or_else(|| op.get("operation"))
                            .and_then(Value::as_str)
                            .unwrap_or("unknown");
                        let label = op.get("label").and_then(Value::as_str).unwrap_or("");
                        let reason = op
                            .get("reason")
                            .or_else(|| op.get("error"))
                            .or_else(|| op.get("message"))
                            .and_then(Value::as_str)
                            .unwrap_or("no reason recorded");
                        if label.is_empty() {
                            details.push(format!("{id} [{kind}] ({op_status}): {reason}"));
                        } else {
                            details.push(format!("{id} [{kind} - {label}] ({op_status}): {reason}"));
                        }
                    }
                }
            }
            let rsn = if !details.is_empty() {
                details.join(" | ")
            } else {
                program
                    .get("reason")
                    .or_else(|| program.get("message"))
                    .and_then(Value::as_str)
                    .unwrap_or("milling program did not reach complete status")
                    .to_string()
            };
            return Err(StepToNcError::MillingPlan(format!("{st}: {rsn}")));
        }

        let posted = if cfg.run_post_part {
            with_step_reads(Some(step_reads), || {
                post_part(&program, &self.label, &cfg.setup.state, None)
            })
            .map_err(|e| StepToNcError::MillingPlan(format!("post_part: {e}")))?
        } else {
            json!({})
        };

        Ok(MillingPlanOutput {
            geometry_data: geom_data,
            program,
            posted,
            state: cfg.setup.state.clone(),
        })
    }

    /// Stage 3c: Run pure-Rust 5-axis (3+2 indexed + simultaneous RTCP) CAM planning directly on
    /// `Arc<MfgPartModel>` without triggering heavy Tier-1 feature recognition.
    pub fn plan_mill5(&self, cfg: &Mill5PlanConfig) -> Result<Mill5PlanOutput> {
        let iso_group = match cfg.setup.material_family.to_ascii_lowercase().as_str() {
            "steel" | "mild_steel" | "mild steel" | "carbon_steel" | "carbon steel"
            | "alloy_steel" => Some("P".to_string()),
            "stainless" | "stainless_steel" | "stainless steel" => Some("M".to_string()),
            "cast_iron" | "cast iron" => Some("K".to_string()),
            "titanium" | "inconel" | "superalloy" => Some("S".to_string()),
            "aluminum" | "aluminium" | "brass" | "copper" | "plastic" => Some("N".to_string()),
            _ => None,
        };
        let request = Mill5PlanRequest {
            program_name: self.label.clone(),
            material: cfg.setup.material_grade.clone(),
            material_group: iso_group,
            machine: cfg.setup.machine.clone(),
            tools: cfg.setup.tools.clone(),
            strict_owned_tools: cfg.setup.strict_owned_tools,
            stock_form: cfg.setup.stock_form,
            stock_allowance_mm: cfg.setup.stock_allowance_mm,
            top_allowance_mm: cfg.setup.top_allowance_mm,
            grip_stub_mm: cfg.setup.grip_stub_mm,
            work_offset: cfg.setup.work_offset.clone(),
            scallop_height_mm: cfg.scallop_height_mm,
            enable_simultaneous_5x: cfg.enable_simultaneous_5x,
            max_workplanes: cfg.max_workplanes,
            max_simultaneous_moves: cfg.max_simultaneous_moves,
        };
        let plan = plan_mill5_part(&self.model, &request)
            .map_err(|e| StepToNcError::Mill5Plan(e.to_string()))?;
        Ok(Mill5PlanOutput { request, plan })
    }

    fn extract_milling_geometry_data(
        &self,
        material_family: &str,
        material_grade: &str,
        stock_override: Option<&Value>,
        extra_threads: &[Value],
    ) -> Result<Value> {
        let shape = TopoDS_Shape::from_solidcore_brep(Arc::clone(self.model.brep()));
        if shape.IsNull() {
            return Err(StepToNcError::StepLoad(
                "STEP B-Rep produced null shape".to_string(),
            ));
        }

        let mut bnd = sc_occ::Bnd::Bnd_Box::new();
        sc_occ::BRepBndLib::brepbndlib::AddOptimal_with(&shape, &mut bnd, false, false)
            .map_err(|e| StepToNcError::MillingPlan(format!("bbox: {e}")))?;
        let (x_min, y_min, z_min, x_max, y_max, z_max) = bnd
            .Get()
            .map_err(|e| StepToNcError::MillingPlan(format!("bbox.Get: {e}")))?;
        let bbox = json!({
            "x_min": x_min, "y_min": y_min, "z_min": z_min,
            "x_max": x_max, "y_max": y_max, "z_max": z_max,
            "width": x_max - x_min,
            "height": y_max - y_min,
            "depth": z_max - z_min,
        });

        let mut sprops = sc_occ::GProp::GProp_GProps::new();
        let _ = sc_occ::BRepGProp::brepgprop::SurfaceProperties(&shape, &mut sprops);
        let surface_area = sprops.Mass();

        let mut vprops = sc_occ::GProp::GProp_GProps::new();
        let volume = match sc_occ::BRepGProp::brepgprop::VolumeProperties(&shape, &mut vprops) {
            Ok(()) => vprops.Mass(),
            Err(_) => 0.0,
        };

        let mut raw_holes = Vec::new();
        if let Ok(mut faces) =
            sc_occ::TopExp::TopExp_Explorer::new(&shape, TopAbs_ShapeEnum::TopAbs_FACE)
        {
            let mut idx = 0i64;
            while faces.More() {
                if let Ok(cur) = faces.Current() {
                    if let Ok(face) = sc_occ::TopoDS::topods::Face(&cur) {
                        if let Ok(surf) = sc_occ::BRepAdaptor::BRepAdaptor_Surface::new(&face) {
                            if surf.GetType() == GeomAbs_SurfaceType::GeomAbs_Cylinder {
                                if let Ok(cyl) = surf.Cylinder() {
                                    let radius = cyl.Radius();
                                    let center = cyl.Location();
                                    let dir = cyl.Axis().Direction();
                                    let mut fp = sc_occ::GProp::GProp_GProps::new();
                                    let _ = sc_occ::BRepGProp::brepgprop::SurfaceProperties(
                                        &face, &mut fp,
                                    );
                                    let depth = if radius > 0.0 {
                                        fp.Mass() / (2.0 * std::f64::consts::PI * radius)
                                    } else {
                                        0.0
                                    };
                                    raw_holes.push(json!({
                                        "face_id": format!("F{}", idx + 1),
                                        "diameter": ((radius * 2.0) * 100.0).round() / 100.0,
                                        "depth": if depth > 0.0 { json!((depth * 100.0).round() / 100.0) } else { Value::Null },
                                        "center": { "x": center.X(), "y": center.Y(), "z": center.Z() },
                                        "axis": { "x": dir.X(), "y": dir.Y(), "z": dir.Z() },
                                        "source": "cylindrical_surface",
                                    }));
                                }
                            }
                        }
                    }
                }
                faces.Next();
                idx += 1;
            }
        }

        let detected_threads = self.extract_pmi_threads(&raw_holes, extra_threads);

        let mf = MachiningFeatureRecognizer
            .recognize_from_shape(&shape, &bbox, &raw_holes, Some(&detected_threads))
            .map_err(|e| StepToNcError::MillingPlan(format!("MachiningFeatureRecognizer: {e}")))?;

        let get_or = |k: &str, d: Value| mf.get(k).cloned().filter(|v| !v.is_null()).unwrap_or(d);
        let merged_threads = match mf.get("threads").and_then(Value::as_array) {
            Some(arr) if !arr.is_empty() => Value::Array(arr.clone()),
            _ => Value::Array(detected_threads),
        };

        let mut body_node_cfg = json!({
            "process": "cnc_milling",
            "process_route": [{ "process": "cnc_milling", "sequence": 1 }],
            "material_family": material_family,
            "material_grade": material_grade,
            "tolerance_class": "standard"
        });
        if let Some(so) = stock_override.and_then(Value::as_object) {
            let sx = so
                .get("x_mm")
                .or_else(|| so.get("length_mm"))
                .or_else(|| so.get("length"))
                .and_then(Value::as_f64)
                .filter(|&v| v > 0.0);
            let sy = so
                .get("y_mm")
                .or_else(|| so.get("width_mm"))
                .or_else(|| so.get("width"))
                .and_then(Value::as_f64)
                .filter(|&v| v > 0.0);
            let sz = so
                .get("z_mm")
                .or_else(|| so.get("height_mm"))
                .or_else(|| so.get("height"))
                .and_then(Value::as_f64)
                .filter(|&v| v > 0.0);
            if let (Some(lx), Some(wy), Some(hz)) = (sx, sy, sz) {
                body_node_cfg["stock_size_mm"] = json!({
                    "length": lx,
                    "width": wy,
                    "height": hz
                });
            }
        }

        Ok(json!({
            "status": "success",
            "parse_source": "solidcore",
            "geometry_trusted": true,
            "file_name": self.label,
            "step_sha256": self.source_sha256,
            "file_key": "part.step",
            "bounding_box": bbox,
            "surface_area": surface_area,
            "volume": volume,
            "volume_is_exact": volume > 0.0,
            "solid_count": 1,
            "holes": get_or("holes", json!([])),
            "excluded_hole_candidates": get_or("excluded_hole_candidates", json!([])),
            "hole_classification": get_or("hole_classification", json!({})),
            "threads": merged_threads,
            "machining_features": mf,
            "countersinks": get_or("countersinks", json!([])),
            "counterbores": get_or("counterbores", json!([])),
            "planar_regions": get_or("planar_regions", json!([])),
            "planar_levels": get_or("planar_levels", json!([])),
            "planar_steps": get_or("planar_steps", json!([])),
            "raised_profiles": get_or("raised_profiles", json!([])),
            "pockets": get_or("pockets", json!([])),
            "slots": get_or("slots", json!([])),
            "profiles": get_or("profiles", json!([])),
            "cylindrical_grooves": get_or("cylindrical_grooves", json!([])),
            "sheet_topology": get_or("sheet_topology", json!({})),
            "feature_ledger": get_or("feature_ledger", json!([])),
            "faces": get_or("faces", json!([])),
            "node_configs": {
                "__body__": body_node_cfg
            }
        }))
    }

    /// Extract any metric thread callouts present in STEP AP242/AP214 PMI annotations linked to
    /// cylindrical holes, merged with any caller-supplied explicit thread metadata.
    fn extract_pmi_threads(&self, raw_holes: &[Value], extra_threads: &[Value]) -> Vec<Value> {
        let mut threads: Vec<Value> = extra_threads
            .iter()
            .filter(|v| v.is_object())
            .cloned()
            .collect();
        let mut linked_seen: HashSet<String> = threads
            .iter()
            .filter_map(|t| {
                t.get("linked_hole_id")
                    .and_then(Value::as_str)
                    .map(str::to_string)
            })
            .collect();

        let Some(bytes) = self.step_bytes.as_deref() else {
            return threads;
        };
        let (has_sem, has_gfx) = has_pmi_tokens(bytes);
        if !has_sem && !has_gfx {
            return threads;
        }

        let holes_by_face: std::collections::HashMap<String, &Value> = raw_holes
            .iter()
            .filter_map(|h| {
                let fid = h.get("face_id").and_then(Value::as_str)?;
                Some((fid.to_string(), h))
            })
            .collect();

        let pmi = read_pmi(std::path::Path::new(&self.label), Some(bytes), true);
        let mut candidates: Vec<&Value> = Vec::new();
        for key in ["dimensions", "geometric_tolerances", "unresolved"] {
            if let Some(arr) = pmi.get(key).and_then(Value::as_array) {
                candidates.extend(arr.iter());
            }
        }

        for item in candidates {
            let Some(obj) = item.as_object() else {
                continue;
            };
            let text_candidates = [
                obj.get("designation").and_then(Value::as_str),
                obj.get("thread_size").and_then(Value::as_str),
                obj.get("name").and_then(Value::as_str),
                obj.get("label").and_then(Value::as_str),
                obj.get("text").and_then(Value::as_str),
                obj.get("description").and_then(Value::as_str),
            ];
            let parsed_spec = text_candidates.into_iter().flatten().find_map(|raw| {
                raw.split(|c: char| {
                    c.is_whitespace() || matches!(c, ',' | ';' | '(' | ')' | '[' | ']' | '_' | '-')
                })
                .filter(|tok| !tok.is_empty())
                .find_map(|tok| parse_metric_thread_spec(tok, None))
                .or_else(|| parse_metric_thread_spec(raw, None))
            });
            let Some((designation, major_mm, pitch_mm, tap_drill_mm)) = parsed_spec else {
                continue;
            };

            let face_ids: Vec<i64> = obj
                .get("face_ids")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();

            for fid0 in face_ids {
                let face_name = format!("F{}", fid0 + 1);
                let Some(hole) = holes_by_face.get(&face_name) else {
                    continue;
                };
                if !linked_seen.insert(face_name.clone()) {
                    continue;
                }
                let hole_depth = hole.get("depth").cloned().unwrap_or(Value::Null);
                threads.push(json!({
                    "id": format!("pmi-thread-{face_name}"),
                    "linked_hole_id": face_name,
                    "thread_size": designation,
                    "size": designation,
                    "pitch": pitch_mm,
                    "diameter": major_mm,
                    "drill_diameter": tap_drill_mm,
                    "depth": hole_depth,
                    "thread_type": "internal",
                    "confirmed": true,
                    "source": "step_pmi",
                }));
            }
        }

        threads
    }
}

/// The planner reads the features of a part only from its stored part analysis and drops the ones on the body
/// document itself (`machining_source_analysis::without_file_features`). Without this record every recognised hole,
/// pocket and slot is lost, and the plan is only the faced and squared block.
fn with_stored_analysis(geometry: &Value) -> Result<Value> {
    use d2cnc_milling_cam::machining_source_analysis as analysis;
    let failed = |e| StepToNcError::MillingPlan(format!("part analysis record: {e}"));
    let sha = &geometry["step_sha256"];
    let fields: serde_json::Map<String, Value> = geometry
        .as_object()
        .into_iter()
        .flatten()
        .filter(|(key, _)| {
            *key == "bounding_box" || analysis::PART_FEATURE_FIELDS.contains(&key.as_str())
        })
        .map(|(key, value)| (key.clone(), value.clone()))
        .collect();
    let key = analysis::part_key(geometry, None);
    let record =
        analysis::part_record(&Value::Null, sha, &key, sha, None, Some(&Value::Object(fields)))
            .map_err(failed)?;
    analysis::with_part_record(geometry, &record, Some(true)).map_err(failed)
}

/// Stage 4a: Translate a D2O lathe `result_v1` payload into a typed [`LatheClearncPlan`].
pub fn translate_lathe_to_clearnc(
    result: &Value,
    request: &Value,
    title: &str,
) -> Result<LatheClearncPlan> {
    translate_lathe_result(result, request, title)
        .map_err(|e| StepToNcError::Translation(e.to_string()))
}

/// Stage 4b: Translate a D2O milling `program` payload into a typed [`MillingClearncPlan`].
pub fn translate_milling_to_clearnc(
    program: &Value,
    title: &str,
    state: &Value,
    posted: &Value,
    mfg_bridge: Option<&ClearncMfgBridge>,
) -> Result<MillingClearncPlan> {
    translate_milling_program(program, title, state, posted, mfg_bridge)
        .map_err(|e| StepToNcError::Translation(e.to_string()))
}

/// Stage 4c: Translate a [`Mill5ProgramPlan`] into a typed [`Mill5ClearncPlan`].
pub fn translate_mill5_to_clearnc(
    plan: &Mill5ProgramPlan,
    title: &str,
) -> Result<Mill5ClearncPlan> {
    translate_mill5_program(plan, title).map_err(|e| StepToNcError::Translation(e.to_string()))
}

/// Stage 5: Compile ClearNC source via embedded `clearnc` + run independent D2O safety replay.
#[cfg(feature = "clearnc-compile")]
pub fn compile_and_verify(source: &str, opts: &CompileAndVerifyOptions) -> ClearncCompileOutcome {
    compile_clearnc_source_with_config(
        source,
        &ClearncCompileConfig {
            controller: opts.controller.clone(),
            tooling_map: opts.tooling_map.clone(),
            tool_offsets: opts.tool_offsets.clone(),
            program_number: opts.program_number,
            optimize_tool_changes: opts.optimize_tool_changes,
            resolution: opts.resolution.clone(),
            mill3_post: opts.mill3_post.clone(),
            mill5_post: opts.mill5_post.clone(),
            lathe_post: opts.lathe_post.clone(),
            tool_setup: opts.tool_setup.clone(),
            has_probe: opts.has_probe,
            pickup_mode: opts.pickup_mode.clone(),
            certify: opts.certify,
            normalize_crlf: opts.normalize_crlf,
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn session_preserves_explicit_threads_in_milling_geometry_data() {
        let step_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/step/hard_jaw_pocket_plate.step");
        let step_bytes = std::fs::read(&step_path).expect("read hard_jaw_pocket_plate.step");
        let session =
            StepSession::from_step_bytes(&step_bytes, None, Some("plate")).expect("session");

        let explicit_thread = json!({
            "id": "pmi-m6-1",
            "linked_hole_id": "F1",
            "thread_size": "M6",
            "size": "M6",
            "pitch": 1.0,
            "diameter": 6.0,
            "drill_diameter": 5.0,
            "thread_type": "internal",
            "confirmed": true,
            "source": "step_pmi"
        });
        let geom = session
            .extract_milling_geometry_data("aluminum", "AL6061-T6", None, &[explicit_thread])
            .expect("extract_milling_geometry_data");

        let threads = geom
            .get("threads")
            .and_then(Value::as_array)
            .expect("threads array");
        assert!(
            threads
                .iter()
                .any(|t| t.get("thread_size").and_then(Value::as_str) == Some("M6")),
            "expected preserved M6 thread in geometry_data.threads: {threads:?}"
        );
    }
}
