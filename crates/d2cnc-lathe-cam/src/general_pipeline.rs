//! STEP -> common resources -> scoped machining -> independently verified teaching NC.
//!
//! The optional common route is for explicitly declared stock, fixtures, frames and
//! finite tools. Feature identifiers are recovered from STEP. User requests choose
//! strategies/cutting data, never supply replacement target geometry or cut volumes.
//!
//! Ported 1:1 from `lathe_cam/general_pipeline.py`.

use std::collections::{BTreeSet, HashMap};
use std::path::PathBuf;

use d2cnc_classifier::models::StepGeometry;
#[cfg(feature = "full-3d-sim")]
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
#[cfg(feature = "full-3d-sim")]
use sc_occ::BRepPrimAPI::{BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder};
#[cfg(feature = "full-3d-sim")]
use sc_occ::BRepTools::breptools;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};
#[cfg(feature = "full-3d-sim")]
use sha2::{Digest, Sha256};

use crate::axial_holes::{
    plan_centre_drilling, plan_flat_bottom_drilling, plan_taper_reaming, plan_through_reaming,
    validate_pilot_drilling,
};
#[cfg(feature = "full-3d-sim")]
use crate::cam_contracts::{
    ManufacturingJob, OperationNode, SetupRef, TargetRef, VerificationEvidence, WorkRequirement,
};
#[cfg(not(feature = "full-3d-sim"))]
use crate::cam_contracts::{ManufacturingJob, SetupRef, TargetRef, WorkRequirement};
use crate::cam_resources::{
    finite, finite_f64, identity, FrameContract, ManufacturingResources, MotionPoint, MotionStream,
    SourceRecord, ToolContract,
};
#[cfg(feature = "full-3d-sim")]
use crate::common_route_planner::plan_common_request;
#[cfg(feature = "full-3d-sim")]
use crate::corner_deviations::compare_corner_deviations;
use crate::corner_deviations::validate_corner_specs;
#[cfg(feature = "full-3d-sim")]
use crate::geometry_service::compare_solids;
use crate::groove_fit::{blade_fits, groove_mouth_feature};
use crate::helical_contact::bound_imported_screw;
#[cfg(feature = "full-3d-sim")]
use crate::helical_replay::replay as helical_replay;
use crate::helical_replay::measured_thread_stream;
#[cfg(feature = "full-3d-sim")]
use crate::hex_stock::make_hex_stock;
#[cfg(feature = "full-3d-sim")]
use crate::job_checkpoint::{persist_program, save_checkpoint};
#[cfg(feature = "full-3d-sim")]
use crate::job_execution::{execute_operation, ReplayOutcome};
#[cfg(feature = "full-3d-sim")]
use crate::job_verifier::{_precut_chips, verify_complete_part};
#[cfg(feature = "full-3d-sim")]
use crate::knurl_features::knurl_blank_shape;
use crate::knurl_features::knurl_blank_section;
#[cfg(feature = "full-3d-sim")]
use crate::knurl_strategy::replay_form_knurl;
use crate::knurl_strategy::{plan_form_knurl, plan_knurl_clearance};
use crate::machine_capabilities::evaluate_machine_support;
use crate::machine_kinematics::{solve_axes, validate_axis_motion, validate_turning_motion};
use crate::manufacturing_job::implementation_bindings;
#[cfg(feature = "full-3d-sim")]
use crate::material_regions::{canonical_section, revolve_section};
use crate::material_regions::{
    extract_section_loops, section_in_stock, validate_region_reconstruction,
};
#[cfg(feature = "full-3d-sim")]
use crate::meridian_replay::{register as meridian_register, register_cylinder, remember_read};
use crate::milling_features::{recognize_flats_slots_pockets, recognize_holes};
use crate::milling_strategies::{plan_face_slot_pocket, plan_indexed_drilling, source_boundary_uv};
#[cfg(feature = "full-3d-sim")]
use crate::milling_sweep::{boolean, replay as mill_replay};
#[cfg(feature = "full-3d-sim")]
use crate::nc_equivalence::verify_nc_stock;
use crate::nc_interpreter::NCInitialState;
use crate::physical_setup::validate_collision_reach;
use crate::post_syntec::{post_syntec_lathe, PostHeader, PostStage};
use crate::process_planner::{
    plan_external_turning_operations, plan_groove_operations, plan_internal_turning_operations,
    plan_mixed_turning_operations, plan_parting_operations,
};
use crate::procurable_tools::tool_rows;
#[cfg(feature = "full-3d-sim")]
use crate::production_threads::{protected_thread_target, replay_g76};
use crate::production_threads::{
    g76_stage_request, missing_reliefs, planned_g76_stream, resolve_threads,
    thread_access_requirements, thread_profile,
};
#[cfg(feature = "full-3d-sim")]
use crate::retained_components::select_component;
use crate::section_target::{same_section, SectionTarget};
#[cfg(feature = "full-3d-sim")]
use crate::setup_transition::verify_manual_transition;
#[cfg(feature = "full-3d-sim")]
use crate::stock_artifacts::StockArtifacts;
#[cfg(feature = "full-3d-sim")]
use crate::tailstock::live_centre_shape;
use crate::tailstock::{align_features, EXTRA_PREFIX};
#[cfg(feature = "full-3d-sim")]
use crate::tapping::replay_tapping;
use crate::tapping::{hole_limits, plan_tapping, planned_tapping_stream};
#[cfg(feature = "full-3d-sim")]
use crate::teaching_program::{assemble_stages, post_motion, InitialTeachingState};
#[cfg(feature = "full-3d-sim")]
use crate::teaching_replay::rectangle;
use crate::thread_cycle::{
    external_axial_limit_declared, plan_g76, G76Options, SpecOrStr, ToolOrRow,
};
use crate::thread_geometry::{
    apply_measured_configuration, detect_modeled_threads, thread_recognition_contract,
};
use crate::tooling::{evaluate_tool_requirements, known};
use crate::turning_features::{
    drill_cylinder, recognize_bores, recognize_profile_features, recognize_recesses,
    require_drillable_hole,
};
#[cfg(feature = "full-3d-sim")]
use crate::turning_solid_replay::{replay as solid_turn_replay, replay_axisymmetric as rz_replay};
use crate::turning_arcs::{circular_nose_radius, rounded_insert_geometry};
use crate::turning_strategies::{
    cutting_polygon, plan_drilling, plan_face_groove, plan_groove, plan_parting, plan_profile,
    PlanProfileOptions,
};
use crate::verification_evidence::assess_completion;
#[cfg(feature = "full-3d-sim")]
use crate::volume_check::{boolean_op, unique_solids, ACCEPTANCE_MM3};
#[cfg(feature = "full-3d-sim")]
use crate::work_dir::area;

fn with_progress<R>(
    progress: &mut Option<&mut dyn FnMut(&str)>,
    f: impl FnOnce(Option<&mut dyn FnMut(&str)>) -> R,
) -> R {
    if let Some(cb) = progress.as_deref_mut() {
        let mut fwd = |msg: &str| cb(msg);
        f(Some(&mut fwd))
    } else {
        f(None)
    }
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64().filter(|f| f.is_finite())
}

fn req_f64(m: &JsonMap<String, Value>, key: &str) -> ScResult<f64> {
    opt_f64(m.get(key)).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn req_str<'a>(m: &'a JsonMap<String, Value>, key: &str) -> ScResult<&'a str> {
    m.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn req_obj<'a>(m: &'a JsonMap<String, Value>, key: &str) -> ScResult<&'a JsonMap<String, Value>> {
    m.get(key)
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn vec3_from_value(v: Option<&Value>) -> ScResult<(f64, f64, f64)> {
    let arr = v
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::TypeError("expected 3-element vector".to_string()))?;
    if arr.len() != 3 {
        return Err(ScError::ValueError("expected 3-element vector".to_string()));
    }
    let a = opt_f64(arr.first())
        .ok_or_else(|| ScError::ValueError("non-finite vector element".to_string()))?;
    let b = opt_f64(arr.get(1))
        .ok_or_else(|| ScError::ValueError("non-finite vector element".to_string()))?;
    let c = opt_f64(arr.get(2))
        .ok_or_else(|| ScError::ValueError("non-finite vector element".to_string()))?;
    Ok((a, b, c))
}

fn pair_f64(v: Option<&Value>) -> ScResult<(f64, f64)> {
    let arr = v
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::TypeError("expected 2-element pair".to_string()))?;
    if arr.len() != 2 {
        return Err(ScError::ValueError("expected 2-element pair".to_string()));
    }
    let a = opt_f64(arr.first())
        .ok_or_else(|| ScError::ValueError("non-finite pair element".to_string()))?;
    let b = opt_f64(arr.get(1))
        .ok_or_else(|| ScError::ValueError("non-finite pair element".to_string()))?;
    Ok((a, b))
}

fn points_zr(m: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    let Some(arr) = m.get("points_zr").and_then(Value::as_array) else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(arr.len());
    for item in arr {
        if let Some(pair) = item.as_array() {
            if pair.len() == 2 {
                if let (Some(z), Some(r)) = (opt_f64(pair.first()), opt_f64(pair.get(1))) {
                    out.push((z, r));
                }
            }
        }
    }
    out
}

fn val_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|f| f != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

#[cfg(feature = "full-3d-sim")]
fn to_teaching_initial(initial: &NCInitialState) -> InitialTeachingState {
    let work_frames: IndexMap<i64, Value> = initial
        .work_frames
        .iter()
        .map(|(&k, v)| (k, Value::Object(v.clone())))
        .collect();
    let tools: IndexMap<String, ToolContract> = initial
        .tools
        .iter()
        .map(|(k, v)| (k.to_string(), v.clone()))
        .collect();
    InitialTeachingState {
        dialect: initial.dialect.clone(),
        position: Some(initial.position.clone()),
        default_work_offset: initial.default_work_offset,
        work_frames,
        tools,
        spindle_direction: initial.spindle_direction,
    }
}

#[allow(dead_code)]
enum BackendKind {
    Rz,
    SolidTurn,
    Parting {
        is_rz: bool,
        retained_point: Vec<Value>,
    },
    Helical,
    G76,
    FormKnurl(JsonMap<String, Value>),
    Tapping,
    Mill,
}

#[cfg(feature = "full-3d-sim")]
impl BackendKind {
    #[allow(clippy::too_many_arguments)]
    fn run(
        &self,
        stream: &MotionStream,
        stock: &TopoDS_Shape,
        tools: &IndexMap<String, ToolContract>,
        protected: Option<&TopoDS_Shape>,
        fixtures: &[&TopoDS_Shape],
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radial: (f64, f64, f64),
    ) -> ScResult<ReplayOutcome> {
        match self {
            BackendKind::Rz => {
                let res = rz_replay(stream, stock, tools, protected, fixtures, true);
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
            BackendKind::SolidTurn => {
                let res = solid_turn_replay(
                    stream, stock, tools, protected, fixtures, origin, axis, radial,
                );
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
            BackendKind::Parting {
                is_rz,
                retained_point,
            } => {
                let mut out = if *is_rz {
                    let res = rz_replay(stream, stock, tools, protected, fixtures, true);
                    ReplayOutcome {
                        report: res.report,
                        shape: Some(res.shape),
                        all_components_shape: None,
                        discarded_shapes: Vec::new(),
                    }
                } else {
                    let res = solid_turn_replay(
                        stream, stock, tools, protected, fixtures, origin, axis, radial,
                    );
                    ReplayOutcome {
                        report: res.report,
                        shape: Some(res.shape),
                        all_components_shape: None,
                        discarded_shapes: Vec::new(),
                    }
                };
                if out.report.get("ok").and_then(Value::as_bool) != Some(true) {
                    return Ok(out);
                }
                let Some(ref orig_shape) = out.shape else {
                    out.report.insert("ok".to_string(), Value::from(false));
                    out.report.insert(
                        "status".to_string(),
                        Value::String("unresolved".to_string()),
                    );
                    let mut iss = JsonMap::new();
                    iss.insert(
                        "code".to_string(),
                        Value::String("separation_unverified".to_string()),
                    );
                    iss.insert(
                        "detail".to_string(),
                        Value::String("missing shape".to_string()),
                    );
                    out.report
                        .insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                    return Ok(out);
                };
                match select_component(orig_shape, retained_point) {
                    Ok((kept, scrap)) => {
                        let discard_count = scrap.len() as i64;
                        let mut sep = JsonMap::new();
                        sep.insert("ok".to_string(), Value::from(true));
                        sep.insert(
                            "retained_point_mm".to_string(),
                            Value::Array(retained_point.clone()),
                        );
                        sep.insert(
                            "discarded_component_count".to_string(),
                            Value::from(discard_count),
                        );
                        out.all_components_shape = out.shape.take();
                        out.shape = Some(kept);
                        out.discarded_shapes = scrap;
                        out.report
                            .insert("separation".to_string(), Value::Object(sep));
                    }
                    Err(exc) => {
                        let detail = exc.message().to_string();
                        out.report.insert("ok".to_string(), Value::from(false));
                        out.report.insert(
                            "status".to_string(),
                            Value::String("unresolved".to_string()),
                        );
                        let mut iss = JsonMap::new();
                        iss.insert(
                            "code".to_string(),
                            Value::String("separation_unverified".to_string()),
                        );
                        iss.insert("detail".to_string(), Value::String(detail));
                        out.report
                            .insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                    }
                }
                Ok(out)
            }
            BackendKind::Helical => {
                let owned_fixtures: Vec<TopoDS_Shape> =
                    fixtures.iter().map(|&f| f.clone()).collect();
                let res = helical_replay(
                    stream,
                    stock,
                    tools,
                    protected,
                    &owned_fixtures,
                    origin,
                    axis,
                    radial,
                );
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
            BackendKind::G76 => {
                let res = replay_g76(
                    stream, stock, tools, protected, fixtures, origin, axis, radial,
                )?;
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
            BackendKind::FormKnurl(knurl) => {
                let res = replay_form_knurl(
                    stream, stock, tools, knurl, protected, fixtures, origin, axis, radial,
                )?;
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
            BackendKind::Tapping => {
                let res = replay_tapping(
                    stream,
                    stock,
                    tools,
                    protected,
                    fixtures,
                    Some(origin),
                    Some(axis),
                    Some(radial),
                )?;
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
            BackendKind::Mill => {
                let res = mill_replay(stream, stock, tools, protected, fixtures);
                Ok(ReplayOutcome {
                    report: res.report,
                    shape: Some(res.shape),
                    all_components_shape: None,
                    discarded_shapes: Vec::new(),
                })
            }
        }
    }
}

// py: lathe_cam/general_pipeline.py::clip_profile_front @ ccc5ba5d4ff7
pub fn clip_profile_front(points: &[(f64, f64)], z_min: f64) -> ScResult<Vec<(f64, f64)>> {
    // The front part of a directed OD profile down to `z_min` (a face groove collar, step-classifier#211).
    // The profile must run from the front to the back; behind `z_min` it must not come forward again.
    if !finite_f64(z_min) {
        return Err(ScError::ValueError(
            "profile Z limit must be finite".to_string(),
        ));
    }
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (i, pair) in points.windows(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        if out.is_empty() {
            if a.0 < z_min - 1e-9 {
                return Err(ScError::ValueError(
                    "profile Z limit is in front of the profile start".to_string(),
                ));
            }
            out.push(a);
        }
        if b.0 >= z_min - 1e-9 {
            out.push(b);
            continue;
        }
        if a.0 > z_min + 1e-9 {
            let t = (a.0 - z_min) / (a.0 - b.0);
            out.push((z_min, a.1 + t * (b.1 - a.1)));
        }
        if points[i + 1..].iter().any(|p| p.0 > z_min + 1e-9) {
            return Err(ScError::ValueError(
                "profile comes forward behind its Z limit".to_string(),
            ));
        }
        break;
    }
    if out.len() < 2 {
        return Err(ScError::ValueError(
            "profile Z limit leaves no profile".to_string(),
        ));
    }
    Ok(out)
}

// py: lathe_cam/general_pipeline.py::_initial_stock @ 5fb53d01cc00
#[cfg(feature = "full-3d-sim")]
pub fn _initial_stock(spec: &JsonMap<String, Value>) -> ScResult<(TopoDS_Shape, &'static str)> {
    // Only explicit stock primitives; every dimension is required and finite.
    let kind = spec.get("kind").and_then(Value::as_str);
    if kind == Some("hex_bar") {
        return Ok((make_hex_stock(spec)?, "brep_3d"));
    }
    if kind == Some("brep") {
        // A verified earlier part (second_setup_v1), stored as B-rep text with its checksum.
        let path_str = spec.get("path").and_then(Value::as_str).unwrap_or("");
        let text = crate::work_dir::fs_read_to_string(std::path::Path::new(path_str))
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut hasher = Sha256::new();
        hasher.update(text.as_bytes());
        let digest = format!("{:x}", hasher.finalize());
        let expected = spec.get("sha256").and_then(Value::as_str).unwrap_or("");
        if digest != expected {
            return Err(ScError::ValueError(
                "B-rep stock checksum differs".to_string(),
            ));
        }
        let shape = breptools::ReadFromString(&text)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        remember_read(&shape, expected);
        return Ok((shape, "brep_3d"));
    }
    if kind == Some("axisymmetric_blank") {
        let keys = ["z_min_mm", "z_max_mm", "inner_radius_mm", "outer_radius_mm"];
        let vals: Vec<Option<f64>> = keys.iter().map(|k| opt_f64(spec.get(*k))).collect();
        if vals.iter().any(Option::is_none) {
            return Err(ScError::ValueError(
                "finite stock dimensions required".to_string(),
            ));
        }
        let (a, b, lo, hi) = (
            vals[0].unwrap(),
            vals[1].unwrap(),
            vals[2].unwrap(),
            vals[3].unwrap(),
        );
        if a >= b || lo < 0.0 || lo >= hi {
            return Err(ScError::ValueError(
                "invalid axisymmetric blank".to_string(),
            ));
        }
        return Ok((rectangle(a, b, lo, hi)?, "rz_brep"));
    }
    if kind == Some("box") {
        let base = spec.get("origin").and_then(Value::as_array);
        let size = spec.get("size_mm").and_then(Value::as_array);
        let (Some(base_arr), Some(size_arr)) = (base, size) else {
            return Err(ScError::ValueError(
                "finite box origin and positive dimensions required".to_string(),
            ));
        };
        if base_arr.len() != 3 || size_arr.len() != 3 {
            return Err(ScError::ValueError(
                "finite box origin and positive dimensions required".to_string(),
            ));
        }
        let b_vals: Vec<Option<f64>> = base_arr.iter().map(|v| opt_f64(Some(v))).collect();
        let s_vals: Vec<Option<f64>> = size_arr.iter().map(|v| opt_f64(Some(v))).collect();
        if b_vals.iter().any(Option::is_none)
            || s_vals.iter().any(Option::is_none)
            || s_vals
                .iter()
                .filter_map(|v| *v)
                .reduce(f64::min)
                .unwrap_or(0.0)
                <= 0.0
        {
            return Err(ScError::ValueError(
                "finite box origin and positive dimensions required".to_string(),
            ));
        }
        let (bx, by, bz) = (b_vals[0].unwrap(), b_vals[1].unwrap(), b_vals[2].unwrap());
        let (sx, sy, sz) = (s_vals[0].unwrap(), s_vals[1].unwrap(), s_vals[2].unwrap());
        let shape = BRepPrimAPI_MakeBox::from_pnts(
            &gp_Pnt::new(bx, by, bz),
            &gp_Pnt::new(bx + sx, by + sy, bz + sz),
        )
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        return Ok((shape, "brep_3d"));
    }
    if matches!(kind, Some("cylinder" | "stepped_cylinder")) {
        let a = opt_f64(spec.get("z_min_mm"));
        let b = opt_f64(spec.get("z_max_mm"));
        let r = opt_f64(spec.get("radius_mm"));
        let (Some(a), Some(b), Some(r)) = (a, b, r) else {
            return Err(ScError::ValueError(
                "finite cylinder dimensions required".to_string(),
            ));
        };
        if a >= b || r <= 0.0 {
            return Err(ScError::ValueError(
                "finite cylinder dimensions required".to_string(),
            ));
        }
        let dir =
            gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, a), &dir)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut shape = BRepPrimAPI_MakeCylinder::new(&ax2, r, b - a)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if kind == Some("cylinder") {
            // The bar is exactly the revolution of this section (meridian replay, step-classifier#52).
            register_cylinder(&shape, a, b, r, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0))?;
        }
        if kind == Some("stepped_cylinder") {
            let step = opt_f64(spec.get("z_step_mm"));
            let inner = opt_f64(spec.get("inner_radius_mm"));
            let (Some(step), Some(inner)) = (step, inner) else {
                return Err(ScError::ValueError(
                    "finite stepped cylinder dimensions required".to_string(),
                ));
            };
            if !(a < step && step < b) || !(0.0 < inner && inner < r) {
                return Err(ScError::ValueError(
                    "finite stepped cylinder dimensions required".to_string(),
                ));
            }
            let opening = BRepPrimAPI_MakeCylinder::new(&ax2, inner, step - a)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Shape()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            shape = boolean("cut", &shape, &opening)?;
            if let Ok(sec) = crate::teaching_replay::face(&[
                (a, inner),
                (step, inner),
                (step, 0.0),
                (b, 0.0),
                (b, r),
                (a, r),
            ]) {
                let _ = meridian_register(
                    &shape,
                    &sec,
                    (0.0, 0.0, 0.0),
                    (0.0, 0.0, 1.0),
                    "stock",
                );
            }
        }
        return Ok((shape, "brep_3d"));
    }
    Err(ScError::ValueError(
        "unsupported or undeclared initial stock".to_string(),
    ))
}

#[cfg(not(feature = "full-3d-sim"))]
pub fn _initial_stock(spec: &JsonMap<String, Value>) -> ScResult<(TopoDS_Shape, &'static str)> {
    // Plan-only stock spec validation without 3D solid construction.
    let kind = spec.get("kind").and_then(Value::as_str);
    match kind {
        Some("hex_bar") | Some("brep") => Ok((TopoDS_Shape::new(), "brep_3d")),
        Some("axisymmetric_blank") => {
            let keys = ["z_min_mm", "z_max_mm", "inner_radius_mm", "outer_radius_mm"];
            let vals: Vec<Option<f64>> = keys.iter().map(|k| opt_f64(spec.get(*k))).collect();
            if vals.iter().any(Option::is_none) {
                return Err(ScError::ValueError(
                    "finite stock dimensions required".to_string(),
                ));
            }
            let (a, b, lo, hi) = (
                vals[0].unwrap(),
                vals[1].unwrap(),
                vals[2].unwrap(),
                vals[3].unwrap(),
            );
            if a >= b || lo < 0.0 || lo >= hi {
                return Err(ScError::ValueError(
                    "invalid axisymmetric blank".to_string(),
                ));
            }
            Ok((TopoDS_Shape::new(), "rz_brep"))
        }
        Some("box") => {
            let base = spec.get("origin").and_then(Value::as_array);
            let size = spec.get("size_mm").and_then(Value::as_array);
            let (Some(base_arr), Some(size_arr)) = (base, size) else {
                return Err(ScError::ValueError(
                    "finite box origin and positive dimensions required".to_string(),
                ));
            };
            if base_arr.len() != 3 || size_arr.len() != 3 {
                return Err(ScError::ValueError(
                    "finite box origin and positive dimensions required".to_string(),
                ));
            }
            let b_vals: Vec<Option<f64>> = base_arr.iter().map(|v| opt_f64(Some(v))).collect();
            let s_vals: Vec<Option<f64>> = size_arr.iter().map(|v| opt_f64(Some(v))).collect();
            if b_vals.iter().any(Option::is_none)
                || s_vals.iter().any(Option::is_none)
                || s_vals
                    .iter()
                    .filter_map(|v| *v)
                    .reduce(f64::min)
                    .unwrap_or(0.0)
                    <= 0.0
            {
                return Err(ScError::ValueError(
                    "finite box origin and positive dimensions required".to_string(),
                ));
            }
            Ok((TopoDS_Shape::new(), "brep_3d"))
        }
        Some("cylinder" | "stepped_cylinder") => {
            let a = opt_f64(spec.get("z_min_mm"));
            let b = opt_f64(spec.get("z_max_mm"));
            let r = opt_f64(spec.get("radius_mm"));
            let (Some(a), Some(b), Some(r)) = (a, b, r) else {
                return Err(ScError::ValueError(
                    "finite cylinder dimensions required".to_string(),
                ));
            };
            if a >= b || r <= 0.0 {
                return Err(ScError::ValueError(
                    "finite cylinder dimensions required".to_string(),
                ));
            }
            if kind == Some("stepped_cylinder") {
                let step = opt_f64(spec.get("z_step_mm"));
                let inner = opt_f64(spec.get("inner_radius_mm"));
                let (Some(step), Some(inner)) = (step, inner) else {
                    return Err(ScError::ValueError(
                        "finite stepped cylinder dimensions required".to_string(),
                    ));
                };
                if !(a < step && step < b) || !(0.0 < inner && inner < r) {
                    return Err(ScError::ValueError(
                        "finite stepped cylinder dimensions required".to_string(),
                    ));
                }
            }
            Ok((TopoDS_Shape::new(), "brep_3d"))
        }
        _ => Err(ScError::ValueError(
            "unsupported or undeclared initial stock".to_string(),
        )),
    }
}

// py: lathe_cam/general_pipeline.py::_face_indices @ 3126ee4f3f36
pub fn _face_indices(geometry: &StepGeometry) -> Vec<i64> {
    // The face indices of the target. A 2D target that has not built its 3D solid names the faces
    // of its revolution: one face for each section edge off the axis.
    if let Some(target) = geometry.cache_get::<SectionTarget>("section_target") {
        if !target.materialized() {
            let count = target
                .edge_loops
                .iter()
                .flat_map(|loop_edges| loop_edges.iter())
                .filter(|e| !e.axis)
                .count();
            return (0..count as i64).collect();
        }
        // A built target: `geometry.face_features` forwards to the 3D geometry (SectionTarget.__getattr__).
        // The 3D geometry is kept (materialized), so `geometry()` returns it without a new build.
        if let Ok(g3d) = target.geometry() {
            return g3d.face_features.iter().map(|f| f.index as i64).collect();
        }
    }
    geometry
        .face_features
        .iter()
        .map(|f| f.index as i64)
        .collect()
}

// py: lathe_cam/general_pipeline.py::run_common_pipeline @ 7ca3cc3ee815
pub fn run_common_pipeline(
    geometry: &StepGeometry,
    request: &JsonMap<String, Value>,
    emit_nc: bool,
    mut progress: Option<&mut dyn FnMut(&str)>,
    plan_only: bool,
    planning_geometry: Option<&StepGeometry>,
) -> ScResult<JsonMap<String, Value>> {
    // `plan_only` builds each operation's motion stream and stops: no stock replay,
    // NC proof, transition proof or whole-part check. Its streams are unverified.
    let mut output = JsonMap::new();
    output.insert(
        "schema_version".to_string(),
        Value::String("common-cam-result/v1".to_string()),
    );
    output.insert(
        "analysis_state".to_string(),
        Value::String("blocked".to_string()),
    );
    output.insert(
        "output_class".to_string(),
        Value::String("blocked".to_string()),
    );
    output.insert("physical_machine_ready".to_string(), Value::from(false));
    output.insert("gcode".to_string(), Value::Null);
    output.insert("issues".to_string(), Value::Array(Vec::new()));
    output.insert(
        "execution_records".to_string(),
        Value::Object(JsonMap::new()),
    );
    output.insert("nc_verification".to_string(), Value::Array(Vec::new()));

    if request.get("schema_version").and_then(Value::as_str) != Some("common-cam-request/v1")
        || geometry.body_count != 1
    {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::String("common_request_or_body_unsupported".to_string()),
        );
        output.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
        return Ok(output);
    }

    let mut job_holder: Option<ManufacturingJob> = None;

    let body_res: ScResult<Option<JsonMap<String, Value>>> = (|| {
        #[cfg(not(feature = "full-3d-sim"))]
        if !plan_only {
            return Err(ScError::RuntimeError(
                "common pipeline 3D verification requires the full-3d-sim feature".to_string(),
            ));
        }

        if val_is_truthy(request.get("candidate_operations")) {
            #[cfg(not(feature = "full-3d-sim"))]
            {
                return Err(ScError::RuntimeError(
                    "candidate operation search requires the full-3d-sim feature".to_string(),
                ));
            }
            #[cfg(feature = "full-3d-sim")]
            {
                let planned =
                    with_progress(&mut progress, |p| plan_common_request(geometry, request, p))?;
                if planned.get("ok").and_then(Value::as_bool) != Some(true) {
                    if let Some(search) = planned.get("search") {
                        output.insert("process_search".to_string(), search.clone());
                    }
                    let mut iss = JsonMap::new();
                    iss.insert(
                        "code".to_string(),
                        Value::String("no_verified_common_route".to_string()),
                    );
                    output.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                    return Ok(Some(output.clone()));
                }
                let planned_req = req_obj(&planned, "request")?;
                let mut selected = with_progress(&mut progress, |p| {
                    run_common_pipeline(
                        geometry,
                        planned_req,
                        emit_nc,
                        p,
                        plan_only,
                        planning_geometry,
                    )
                })?;
                if let Some(search) = planned.get("search") {
                    selected.insert("process_search".to_string(), search.clone());
                }
                return Ok(Some(selected));
            }
        }

        let resources_obj = req_obj(request, "resources")?;
        let mut resources =
            ManufacturingResources::from_dict(&Value::Object(resources_obj.clone()))?;
        if !resources.motions.is_empty() || !resources.operations.is_empty() {
            return Err(ScError::ValueError(
                "request resources must not carry prior execution evidence".to_string(),
            ));
        }
        let stock_spec = req_obj(request, "stock")?;
        let (stock_shape, representation) = _initial_stock(stock_spec)?;
        let frame_id = req_str(stock_spec, "frame_id")?.to_string();
        let spindle_frame_req = req_obj(request, "spindle_frame")?;
        let origin = vec3_from_value(spindle_frame_req.get("origin"))?;
        let axis = vec3_from_value(spindle_frame_req.get("axis"))?;
        let radial = vec3_from_value(spindle_frame_req.get("radial"))?;

        if let Some(cb) = progress.as_deref_mut() {
            cb("Common CAM: extracting ordered source geometry");
        }
        let mut section = extract_section_loops(geometry, origin, axis, Some(radial), None)?;
        validate_region_reconstruction(&mut section, geometry)?;
        let mut features = recognize_bores(&section);
        features.extend(recognize_recesses(&section));
        features.extend(recognize_profile_features(&section));
        let mut final_section = section.clone();
        if let Some(pg) = planning_geometry {
            section = extract_section_loops(pg, origin, axis, Some(radial), None)?;
            validate_region_reconstruction(&mut section, pg)?;
            let mut planning_feats = recognize_bores(&section);
            planning_feats.extend(recognize_recesses(&section));
            planning_feats.extend(recognize_profile_features(&section));
            let (aligned, missing) = align_features(&planning_feats, &features);
            features = aligned;
            features.extend(missing);
        }
        features.extend(recognize_holes(geometry, origin, axis));
        features.extend(recognize_flats_slots_pockets(
            geometry,
            axis,
            origin,
            &BTreeSet::new(),
        )?);

        let knurls: Vec<JsonMap<String, Value>> = request
            .get("knurl_zones")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
            .unwrap_or_default();
        if !knurls.is_empty() {
            // The request describes a verification exception, never replacement
            // stock. Require the recovered target to have exactly this blank.
            if representation != "brep_3d" || origin != (0.0, 0.0, 0.0) || axis != (0.0, 0.0, 1.0) {
                return Err(ScError::ValueError(
                    "Form knurl requires canonical 3D stock".to_string(),
                ));
            }
            if let Some(sec_target) = geometry.cache_get::<SectionTarget>("section_target") {
                let blank_sec = knurl_blank_section(geometry, &knurls, Some(&sec_target))?;
                if !same_section(&blank_sec, &sec_target.edge_loops, 1e-6) {
                    return Err(ScError::ValueError(
                        "The recovered target does not contain the declared knurl blank"
                            .to_string(),
                    ));
                }
            } else {
                #[cfg(feature = "full-3d-sim")]
                {
                    let geom_3d = crate::section_target::geometry_3d(geometry)?;
                    let geom_shape = geom_3d
                        .shape_ref()
                        .ok_or_else(|| ScError::ValueError("geometry has no shape".to_string()))?;
                    let blank_shape = knurl_blank_shape(geom_shape, &knurls)?;
                    if compare_solids(Some(geom_shape), Some(&blank_shape), None).status != "ok" {
                        return Err(ScError::ValueError(
                            "The recovered target does not contain the declared knurl blank"
                                .to_string(),
                        ));
                    }
                }
                #[cfg(not(feature = "full-3d-sim"))]
                {
                    return Err(ScError::RuntimeError(
                        "3D knurl blank verification requires the full-3d-sim feature".to_string(),
                    ));
                }
            }
            let op_knurls: Vec<Value> = request
                .get("operations")
                .and_then(Value::as_array)
                .map(|ops| {
                    ops.iter()
                        .filter(|t| {
                            t.as_object()
                                .and_then(|m| m.get("strategy"))
                                .and_then(Value::as_str)
                                == Some("form_knurl")
                        })
                        .filter_map(|t| t.as_object()?.get("knurl").cloned())
                        .collect()
                })
                .unwrap_or_default();
            let knurl_vals: Vec<Value> = knurls.iter().cloned().map(Value::Object).collect();
            if op_knurls != knurl_vals {
                return Err(ScError::ValueError(
                    "Every knurl zone requires one forming operation".to_string(),
                ));
            }
            features.extend(knurls);
        }

        let mut screws = detect_modeled_threads(geometry, true)?;
        apply_measured_configuration(geometry, &mut screws);
        for screw in &screws {
            let bound = match bound_imported_screw(geometry, screw) {
                Ok(b) => b,
                Err(exc) => {
                    let mut b = JsonMap::new();
                    b.insert(
                        "status".to_string(),
                        Value::String("unresolved".to_string()),
                    );
                    b.insert("exact_contact".to_string(), Value::from(false));
                    b.insert("continuous_error_bound_mm".to_string(), Value::Null);
                    b.insert("possible_volume_mm3".to_string(), Value::Null);
                    b.insert(
                        "reason".to_string(),
                        Value::String(format!(
                            "helical_contact_bound_unresolved:{}",
                            exc.message()
                        )),
                    );
                    b.insert("elements".to_string(), Value::Object(JsonMap::new()));
                    b
                }
            };
            let contract = thread_recognition_contract(screw, Some(&bound));
            let mut feat = screw.clone();
            for (k, v) in contract {
                feat.insert(k, v);
            }
            let edge_id_str = screw
                .get("edge_id")
                .map(|v| match v {
                    Value::String(s) => s.clone(),
                    other => other.to_string(),
                })
                .unwrap_or_default();
            let accepted = bound.get("status").and_then(Value::as_str) == Some("accepted");
            feat.insert(
                "feature_id".to_string(),
                Value::String(format!("screw:edge:{edge_id_str}")),
            );
            feat.insert(
                "kind".to_string(),
                Value::String("screw_evidence".to_string()),
            );
            feat.insert(
                "capability".to_string(),
                Value::String("synchronized_thread".to_string()),
            );
            feat.insert(
                "recognition".to_string(),
                Value::String(if accepted { "recognized" } else { "unresolved" }.to_string()),
            );
            let reason_val = if accepted {
                Value::Null
            } else {
                bound.get("reason").cloned().unwrap_or(Value::Null)
            };
            feat.insert("contact_bound".to_string(), Value::Object(bound));
            feat.insert("unsupported_reason".to_string(), reason_val);
            features.push(feat);
        }

        output.insert(
            "recognized_features".to_string(),
            Value::Array(features.iter().cloned().map(Value::Object).collect()),
        );
        output.insert(
            "material_regions".to_string(),
            Value::Object(section.to_dict()),
        );
        output.insert(
            "target_regions".to_string(),
            Value::Object(final_section.to_dict()),
        );
        let final_recon_ok = final_section
            .reconstruction
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if representation == "rz_brep" && !final_recon_ok {
            return Err(ScError::ValueError(
                "axisymmetric stock route requires verified source symmetry".to_string(),
            ));
        }

        #[cfg(feature = "full-3d-sim")]
        let target: Option<TopoDS_Shape> = if plan_only {
            None
        } else if representation == "rz_brep" {
            Some(canonical_section(&mut final_section)?)
        } else {
            let geom_3d = crate::section_target::geometry_3d(geometry)?;
            let sh = geom_3d
                .shape_ref()
                .ok_or_else(|| ScError::ValueError("geometry has no shape".to_string()))?;
            Some(sh.clone())
        };
        #[cfg(feature = "full-3d-sim")]
        if representation == "brep_3d" && final_recon_ok && !plan_only {
            let geom_3d = crate::section_target::geometry_3d(geometry)?;
            let geom_shape = geom_3d
                .shape_ref()
                .ok_or_else(|| ScError::ValueError("geometry has no shape".to_string()))?;
            let can_sec = canonical_section(&mut final_section)?;
            meridian_register(geom_shape, &can_sec, origin, axis, "target")?;
        }

        let ops_val: Vec<JsonMap<String, Value>> = request
            .get("operations")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
            .unwrap_or_default();

        #[cfg(feature = "full-3d-sim")]
        let mut centre: Option<TopoDS_Shape> = None;
        if ops_val
            .iter()
            .any(|task| val_is_truthy(task.get("tailstock_engaged")))
        {
            #[cfg(feature = "full-3d-sim")]
            let spec = request
                .get("tailstock_centre")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            if representation != "brep_3d" || origin != (0.0, 0.0, 0.0) || axis != (0.0, 0.0, 1.0) {
                return Err(ScError::ValueError(
                    "The live centre check requires canonical 3D stock".to_string(),
                ));
            }
            #[cfg(feature = "full-3d-sim")]
            if !plan_only {
                let apex = req_f64(&spec, "apex_z_mm")?;
                let z_end = req_f64(&spec, "z_end_mm")?;
                centre = Some(live_centre_shape(apex, &spec, z_end, origin, axis, radial)?);
            }
        }

        let corner_specs: Vec<JsonMap<String, Value>> = request
            .get("corner_specs")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
            .unwrap_or_default();
        let corner_options: JsonMap<String, Value> = request
            .get("corner_options")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let scope: Option<BTreeSet<String>> = request
            .get("corner_feature_ids")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Value::as_str)
                    .map(String::from)
                    .collect()
            });
        let corner_features_vec: Vec<JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                let fid = f.get("feature_id").and_then(Value::as_str).unwrap_or("");
                if let Some(ref sc) = scope {
                    sc.contains(fid)
                } else {
                    !fid.starts_with(EXTRA_PREFIX)
                }
            })
            .cloned()
            .collect();
        let tools_map_for_corners: IndexMap<String, ToolContract> = resources
            .tools
            .iter()
            .map(|t| (t.tool_id.clone(), t.clone()))
            .collect();
        validate_corner_specs(
            &corner_features_vec,
            &corner_specs,
            &tools_map_for_corners,
            &corner_options,
        )?;
        let corner_features_opt: Option<&[JsonMap<String, Value>]> =
            if planning_geometry.is_some() && scope.is_some() {
                Some(&corner_features_vec)
            } else {
                None
            };

        let thread_zones: Vec<JsonMap<String, Value>> = request
            .get("thread_zones")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
            .unwrap_or_default();
        if !thread_zones.is_empty() {
            if representation != "brep_3d" || origin != (0.0, 0.0, 0.0) || axis != (0.0, 0.0, 1.0) {
                return Err(ScError::ValueError(
                    "Production G76 zones require canonical 3D stock".to_string(),
                ));
            }
            let mut req_items: Vec<Value> = Vec::with_capacity(thread_zones.len());
            for t in &thread_zones {
                let mut item = JsonMap::new();
                if let Some(v) = t.get("side") {
                    item.insert("side".to_string(), v.clone());
                }
                if let Some(desig) = t
                    .get("spec")
                    .and_then(Value::as_object)
                    .and_then(|s| s.get("designation"))
                {
                    item.insert("designation".to_string(), desig.clone());
                }
                if let Some(v) = t.get("z_start") {
                    item.insert("z_from_mm".to_string(), v.clone());
                }
                if let Some(v) = t.get("z_end") {
                    item.insert("z_to_mm".to_string(), v.clone());
                }
                item.insert("confirmed".to_string(), Value::from(true));
                for k in [
                    "lead_in_groove",
                    "g76_runout_groove",
                    "requested_z_mm",
                    "hand",
                ] {
                    if let Some(v) = t.get(k) {
                        item.insert(k.to_string(), v.clone());
                    }
                }
                if let Some(v) = t.get("requested_thread_depth_mm") {
                    item.insert("thread_depth_mm".to_string(), v.clone());
                }
                req_items.push(Value::Object(item));
            }
            let (recovered, issues) = resolve_threads(&req_items, &features);
            let strip_meta = |list: &[JsonMap<String, Value>]| -> Vec<JsonMap<String, Value>> {
                list.iter()
                    .map(|t| {
                        t.iter()
                            .filter(|(k, _)| {
                                k.as_str() != "request_item" && k.as_str() != "tapping"
                            })
                            .map(|(k, v)| (k.clone(), v.clone()))
                            .collect()
                    })
                    .collect()
            };
            if !issues.is_empty()
                || !py_maps_eq(&strip_meta(&recovered), &strip_meta(&thread_zones))
            {
                return Err(ScError::ValueError(
                    "Confirmed thread zones do not match recovered source features".to_string(),
                ));
            }
            let cycles: Vec<JsonMap<String, Value>> = ops_val
                .iter()
                .filter(|t| {
                    matches!(
                        t.get("strategy").and_then(Value::as_str),
                        Some("g76" | "tapping")
                    )
                })
                .filter_map(|t| t.get("thread").and_then(Value::as_object).cloned())
                .collect();
            if !py_maps_eq(&cycles, &thread_zones) {
                return Err(ScError::ValueError(
                    "Every confirmed thread zone requires a G76 or tapping operation".to_string(),
                ));
            }
            for task in &ops_val {
                let strat = task.get("strategy").and_then(Value::as_str);
                if strat == Some("g76")
                    && task
                        .get("thread")
                        .and_then(Value::as_object)
                        .is_some_and(|th| val_is_truthy(th.get("tapping")))
                {
                    return Err(ScError::ValueError(
                        "A G76 zone cannot contain a tapping envelope".to_string(),
                    ));
                }
                if strat != Some("tapping") {
                    continue;
                }
                let thread_machine = req_obj(request, "thread_machine")?;
                let rows_list = tool_rows(thread_machine)?;
                let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
                    .into_iter()
                    .filter_map(|r| {
                        let aid = r.get("assembly_id")?.as_str()?.to_string();
                        Some((aid, r))
                    })
                    .collect();
                let tid = req_str(task, "tool_id")?;
                let tap = resources
                    .tools
                    .iter()
                    .find(|t| t.tool_id == tid)
                    .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
                let tap_src = tap.source.restore()?;
                let row = tap_src
                    .as_object()
                    .and_then(|m| m.get("iso_assembly"))
                    .and_then(Value::as_object)
                    .ok_or_else(|| ScError::KeyError("iso_assembly".to_string()))?;
                let holder_id = req_str(row, "holder_id")?;
                let holder = rows
                    .get(holder_id)
                    .ok_or_else(|| ScError::KeyError(holder_id.to_string()))?;
                let th_obj = req_obj(task, "thread")?;
                let hole =
                    hole_limits(th_obj, &features).map_err(|e| ScError::ValueError(e.message))?;
                let cut_mat = request
                    .get("cutting_material")
                    .or_else(|| request.get("material"))
                    .ok_or_else(|| ScError::KeyError("material".to_string()))?;
                let cycle = plan_tapping(
                    th_obj,
                    &hole,
                    &ToolOrRow::Contract(tap),
                    holder,
                    thread_machine,
                    cut_mat,
                )
                .map_err(|e| ScError::ValueError(e.message))?;
                let mut zone = JsonMap::new();
                for k in ["chamfer_length_mm", "overrun_allowance_mm", "tap_drill_mm"] {
                    if let Some(v) = cycle.get(k) {
                        zone.insert(k.to_string(), v.clone());
                    }
                }
                let same_zone = th_obj
                    .get("tapping")
                    .is_some_and(|t| py_json_eq(t, &Value::Object(zone.clone())));
                if !same_zone {
                    return Err(ScError::ValueError(
                        "Tapping thread zone differs from the independently calculated tool envelope"
                            .to_string(),
                    ));
                }
            }
        }

        let mut compared_zones = thread_zones.clone();
        if let Some(carried) = request
            .get("carried_thread_zones")
            .and_then(Value::as_array)
        {
            for z in carried {
                if let Some(zm) = z.as_object() {
                    compared_zones.push(zm.clone());
                }
            }
        }
        #[cfg(feature = "full-3d-sim")]
        let protected: Option<TopoDS_Shape> = if plan_only {
            None
        } else if let Some(ref t) = target {
            Some(protected_thread_target(t, &compared_zones)?)
        } else {
            None
        };

        // The part is in the stock: in 2D when both are solids of revolution on this axis
        // (section_in_stock), else by the 3D cut (or bbox check in plan-only builds).
        let mut inside = section_in_stock(&final_section, Some(stock_spec), origin, axis);
        if inside.is_none() {
            #[cfg(feature = "full-3d-sim")]
            {
                let stock_3d = if representation == "rz_brep" {
                    revolve_section(&stock_shape, origin, axis, radial)?
                } else {
                    stock_shape.clone()
                };
                let geom_3d = crate::section_target::geometry_3d(geometry)?;
                let geom_shape = geom_3d
                    .shape_ref()
                    .ok_or_else(|| ScError::ValueError("geometry has no shape".to_string()))?;
                let containment = boolean_op("cut", geom_shape, &[&stock_3d], true, false, None)?;
                let status_ok = containment.status == "resolved";
                let vol_ok = containment.volume.as_ref().is_some_and(|vol| {
                    let abs_v = opt_f64(vol.get("abs_mm3"));
                    let unc_v = opt_f64(vol.get("uncertainty_mm3"));
                    match (abs_v, unc_v) {
                        (Some(a), Some(u)) => a + u <= ACCEPTANCE_MM3,
                        _ => false,
                    }
                });
                inside = Some(status_ok && vol_ok);
            }
            #[cfg(not(feature = "full-3d-sim"))]
            {
                // Plan-only containment fallback when the part has non-axisymmetric features
                // (e.g., cross-holes/flats) and 3D boolean verification is compiled out.
                let tol = 1e-2;
                let kind = stock_spec.get("kind").and_then(Value::as_str);
                inside = if let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) {
                    match kind {
                        Some("cylinder" | "stepped_cylinder") => {
                            match (
                                opt_f64(stock_spec.get("z_min_mm")),
                                opt_f64(stock_spec.get("z_max_mm")),
                                opt_f64(stock_spec.get("radius_mm")),
                            ) {
                                (Some(za), Some(zb), Some(r)) => {
                                    let max_xy = bmin.0.abs().max(bmax.0.abs()).max(bmin.1.abs()).max(bmax.1.abs());
                                    Some(bmin.2 >= za - tol && bmax.2 <= zb + tol && max_xy <= r + tol)
                                }
                                _ => Some(false),
                            }
                        }
                        Some("hex_bar") => {
                            match (
                                opt_f64(stock_spec.get("z_min_mm")),
                                opt_f64(stock_spec.get("z_max_mm")),
                                opt_f64(stock_spec.get("across_flats_mm")),
                            ) {
                                (Some(za), Some(zb), Some(af)) => {
                                    let r_corner = af / 3.0_f64.sqrt();
                                    let max_xy = bmin.0.abs().max(bmax.0.abs()).max(bmin.1.abs()).max(bmax.1.abs());
                                    Some(bmin.2 >= za - tol && bmax.2 <= zb + tol && max_xy <= r_corner + tol)
                                }
                                _ => Some(false),
                            }
                        }
                        _ => Some(true),
                    }
                } else {
                    Some(true)
                };
            }
        }
        if inside != Some(true) {
            return Err(ScError::ValueError(
                "declared initial stock does not establish containment of original STEP"
                    .to_string(),
            ));
        }

        let faces = _face_indices(geometry);
        let source_sha = geometry.source_sha256.clone().unwrap_or_default();
        let mut bindings: IndexMap<String, String> = IndexMap::new();
        bindings.insert("target".to_string(), source_sha.clone());
        for (k, v) in implementation_bindings() {
            bindings.insert(k, v);
        }
        let mut cd_payload = JsonMap::new();
        cd_payload.insert(
            "specs".to_string(),
            Value::Array(corner_specs.iter().cloned().map(Value::Object).collect()),
        );
        cd_payload.insert("options".to_string(), Value::Object(corner_options.clone()));
        bindings.insert(
            "corner_deviations".to_string(),
            identity(&Value::Object(cd_payload)),
        );

        let mut job = ManufacturingJob {
            target: TargetRef {
                source_sha256: source_sha.clone(),
                body_id: Some("body:0".to_string()),
                frame_id: frame_id.clone(),
                source_face_ids: faces.clone(),
                body_count: 1,
            },
            requirements: vec![WorkRequirement {
                requirement_id: "complete_geometry".to_string(),
                kind: "original_part".to_string(),
                capability: "whole_part".to_string(),
                scope: "final_geometry".to_string(),
                source_face_ids: faces,
                recognition: "recognized".to_string(),
                reason: String::new(),
                required_for_complete_part: true,
            }],
            setups: Vec::new(),
            stocks: Vec::new(),
            operations: Vec::new(),
            evidence: Vec::new(),
            bindings,
            selected_sequence: Vec::new(),
            face_accounting: JsonMap::new(),
            limitations: Vec::new(),
            schema_version: "manufacturing-job/v1".to_string(),
            authorizes_output: false,
            resources: Some(resources.clone()),
        };
        output.insert("manufacturing_job".to_string(), job.to_dict()?);

        let mut sf_map = JsonMap::new();
        sf_map.insert(
            "origin".to_string(),
            Value::Array(vec![
                Value::from(origin.0),
                Value::from(origin.1),
                Value::from(origin.2),
            ]),
        );
        sf_map.insert(
            "axis".to_string(),
            Value::Array(vec![
                Value::from(axis.0),
                Value::from(axis.1),
                Value::from(axis.2),
            ]),
        );
        sf_map.insert(
            "radial".to_string(),
            Value::Array(vec![
                Value::from(radial.0),
                Value::from(radial.1),
                Value::from(radial.2),
            ]),
        );
        if representation == "rz_brep" {
            resources.frames.retain(|f| f.frame_id != frame_id);
            resources.frames.push(FrameContract {
                frame_id: frame_id.clone(),
                coordinate_system: "cylindrical_meridian".to_string(),
                parent_id: None,
                to_parent: None,
                linear_unit: "mm".to_string(),
                angular_unit: "deg".to_string(),
                source: Some(SourceRecord::capture(
                    &Value::Object(sf_map.clone()),
                    "request.spindle_frame",
                )),
            });
        }
        let spindle_id = if representation == "rz_brep" {
            frame_id.clone()
        } else {
            spindle_frame_req
                .get("frame_id")
                .and_then(Value::as_str)
                .unwrap_or("original_spindle")
                .to_string()
        };
        if representation == "brep_3d" {
            if spindle_id == frame_id {
                return Err(ScError::ValueError(
                    "Cartesian stock and meridian motion need distinct frame identities"
                        .to_string(),
                ));
            }
            resources.frames.retain(|f| f.frame_id != spindle_id);
            resources.frames.push(FrameContract {
                frame_id: spindle_id.clone(),
                coordinate_system: "cylindrical_meridian".to_string(),
                parent_id: Some(frame_id.clone()),
                to_parent: None,
                linear_unit: "mm".to_string(),
                angular_unit: "deg".to_string(),
                source: Some(SourceRecord::capture(
                    &Value::Object(sf_map),
                    "request.spindle_frame",
                )),
            });
        }
        job.resources = Some(resources.clone());

        let definitions: Vec<JsonMap<String, Value>> = request
            .get("setups")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
            .unwrap_or_default();
        let mut by_setup: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        for s in &definitions {
            let sid = req_str(s, "setup_id")?.to_string();
            by_setup.insert(sid, s.clone());
        }
        if by_setup.len() != definitions.len() {
            return Err(ScError::ValueError("duplicate setup identity".to_string()));
        }
        for (sid, s) in &by_setup {
            let fixture_basis = s
                .get("fixture_basis")
                .and_then(Value::as_str)
                .filter(|v| !v.is_empty());
            let s_frame_id = s
                .get("frame_id")
                .and_then(Value::as_str)
                .filter(|v| !v.is_empty());
            if fixture_basis.is_none() || s_frame_id.is_none() {
                return Err(ScError::ValueError(
                    "fixture/setup declaration unknown".to_string(),
                ));
            }
            if !val_is_truthy(s.get("fixtures"))
                && fixture_basis != Some("declared_fixture_free_teaching_simulation")
            {
                return Err(ScError::ValueError(
                    "finite fixture geometry required for declared workholding".to_string(),
                ));
            }
            job.setups.push(SetupRef {
                setup_id: sid.clone(),
                frame_id: s_frame_id.unwrap().to_string(),
                definition_sha256: identity(&Value::Object(s.clone())),
                source_path: "common_request.setups".to_string(),
                basis: "declared_teaching_setup".to_string(),
            });
        }

        #[cfg(feature = "full-3d-sim")]
        let (directory, store, mut current, nc_store, mut nc_carry, mut nc_chain_ok) = {
            let mut dir_key = JsonMap::new();
            dir_key.insert("source".to_string(), Value::String(source_sha));
            dir_key.insert("request".to_string(), Value::Object(request.clone()));
            let impl_val: JsonMap<String, Value> = implementation_bindings()
                .into_iter()
                .map(|(k, v)| (k, Value::String(v)))
                .collect();
            dir_key.insert("implementation".to_string(), Value::Object(impl_val));
            let mut directory = area("common-cam")?.join(identity(&Value::Object(dir_key)));
            if cfg!(windows) {
                let abs = std::fs::canonicalize(&directory).unwrap_or_else(|_| {
                    std::env::current_dir()
                        .map(|cwd| cwd.join(&directory))
                        .unwrap_or_else(|_| directory.clone())
                });
                let abs_str = abs.to_string_lossy().to_string();
                let extended = if abs_str.starts_with(r"\\?\") {
                    abs_str
                } else if let Some(rest) = abs_str.strip_prefix(r"\\") {
                    format!(r"\\?\UNC\{rest}")
                } else {
                    format!(r"\\?\{abs_str}")
                };
                directory = PathBuf::from(extended);
            }

            let store = StockArtifacts::__init__(directory.join("planned-stock"))?;
            let current = store.put(
                Some(&stock_shape),
                "initial",
                representation,
                &frame_id,
                None,
                "primary",
            )?;
            job.stocks.push(current.clone());
            let nc_store = StockArtifacts::__init__(directory.join("nc-stock"))?;
            let nc_carry = stock_shape.clone();
            (directory, store, current, nc_store, nc_carry, true)
        };
        #[cfg(not(feature = "full-3d-sim"))]
        let _ = &stock_shape;

        let tools: IndexMap<String, ToolContract> = resources
            .tools
            .iter()
            .map(|t| (t.tool_id.clone(), t.clone()))
            .collect();
        let feature_map: IndexMap<String, JsonMap<String, Value>> = features
            .iter()
            .filter_map(|f| {
                let fid = f.get("feature_id")?.as_str()?.to_string();
                Some((fid, f.clone()))
            })
            .collect();

        let mut stages: Vec<JsonMap<String, Value>> = Vec::new();
        let mut previous: Option<String> = None;
        let mut last_setup: Option<String> = None;
        let mut last_stream: Option<MotionStream> = None;
        let mut tool_axes: IndexMap<String, [f64; 3]> = IndexMap::new();
        let mut transition_records: HashMap<(String, String), JsonMap<String, Value>> =
            HashMap::new();
        let mut separation: Option<JsonMap<String, Value>> = None;
        let mut execution_records: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        let mut nc_verifications: Vec<Value> = Vec::new();
        let mut planned_motions: Vec<Value> = Vec::new();

        let mut tasks = ops_val;
        if tasks.is_empty() && val_is_truthy(request.get("turning_plan")) {
            let plan_request = request
                .get("turning_plan")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            let tp_strat = plan_request.get("strategy").and_then(Value::as_str);
            let route_opt = request.get("route").and_then(Value::as_str);
            let planned = if tp_strat == Some("mixed") {
                plan_mixed_turning_operations(
                    &features,
                    Some(stock_spec),
                    Some(&plan_request),
                    Some(&tools),
                    route_opt,
                    Some(&section),
                )
            } else if matches!(tp_strat, Some("boring" | "drilling")) {
                plan_internal_turning_operations(
                    &features,
                    Some(stock_spec),
                    Some(&plan_request),
                    Some(&section),
                )
            } else if tp_strat == Some("groove") {
                plan_groove_operations(&features, Some(stock_spec), Some(&plan_request))
            } else if tp_strat == Some("parting") {
                let pt_tool = plan_request
                    .get("tool_id")
                    .and_then(Value::as_str)
                    .and_then(|id| tools.get(id));
                plan_parting_operations(
                    &features,
                    Some(stock_spec),
                    Some(&plan_request),
                    pt_tool,
                    route_opt,
                )
            } else {
                plan_external_turning_operations(&features, Some(stock_spec), Some(&plan_request))
            };
            let mut tp_summary = JsonMap::new();
            for k in ["ok", "blockers", "planned_feature_ids"] {
                if let Some(v) = planned.get(k) {
                    tp_summary.insert(k.to_string(), v.clone());
                }
            }
            output.insert("turning_plan".to_string(), Value::Object(tp_summary));
            if planned.get("ok").and_then(Value::as_bool) != Some(true) {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("turning_plan_blocked".to_string()),
                );
                iss.insert(
                    "blockers".to_string(),
                    planned
                        .get("blockers")
                        .cloned()
                        .unwrap_or(Value::Array(Vec::new())),
                );
                output.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                output.insert("manufacturing_job".to_string(), job.to_dict()?);
                job_holder = Some(job);
                return Ok(Some(output.clone()));
            }
            tasks = planned
                .get("operations")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_object).cloned().collect())
                .unwrap_or_default();
        }
        if tasks.is_empty() {
            job_holder = Some(job);
            return Err(ScError::ValueError(
                "choose source feature strategies and explicit cutting data from recognized_features"
                    .to_string(),
            ));
        }

        // Save job into holder in case of error mid-loop
        let mut loop_err: Option<ScError> = None;
        let mut loop_issues: Vec<Value> = Vec::new();
        for (index, task) in tasks.iter().enumerate() {
            let step_res: ScResult<bool> = (|| {
                let fid = req_str(task, "feature_id")?;
                let Some(mut feature) = feature_map.get(fid).cloned() else {
                    return Err(ScError::ValueError(
                        "requested feature is not recovered from the original STEP".to_string(),
                    ));
                };
                let tid = req_str(task, "tool_id")?;
                let tool = tools
                    .get(tid)
                    .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
                let sid = req_str(task, "setup_id")?;
                let setup = by_setup
                    .get(sid)
                    .ok_or_else(|| ScError::KeyError(sid.to_string()))?;
                let strategy = req_str(task, "strategy")?;
                let turning = matches!(
                    strategy,
                    "groove"
                        | "groove_mouth"
                        | "face_groove"
                        | "profile"
                        | "parting"
                        | "drilling"
                        | "pilot_drilling"
                        | "boring"
                        | "threading"
                        | "g76"
                        | "tapping"
                        | "thread_prepare"
                        | "thread_chamfer"
                        | "form_knurl"
                        | "knurl_prepare"
                );
                if !turning && representation == "rz_brep" {
                    return Err(ScError::ValueError(
                        "milling requires explicit initial 3D carried stock".to_string(),
                    ));
                }
                let required: Vec<String> = if matches!(strategy, "threading" | "g76" | "tapping") {
                    vec!["turning".to_string(), "spindle_synchronization".to_string()]
                } else if turning {
                    vec!["turning".to_string()]
                } else {
                    vec![
                        "live_tool_spindle".to_string(),
                        "indexed_c_axis".to_string(),
                    ]
                };
                let support = evaluate_machine_support(resources.machine.as_ref(), &required);
                if support.get("ok").and_then(Value::as_bool) != Some(true) {
                    output.insert(
                        "required_machine_capabilities".to_string(),
                        Value::Object(support),
                    );
                    return Err(ScError::ValueError(
                        "machine capability unknown or unsupported; secondary machine required"
                            .to_string(),
                    ));
                }
                let oid = format!("common:{index}:{strategy}");
                let cutting = req_obj(task, "cutting")?;
                let feed = req_f64(cutting, "feed")?;
                let rpm = req_f64(cutting, "rpm")?;
                let op_frame_id = if turning {
                    spindle_id.as_str()
                } else {
                    frame_id.as_str()
                };

                let mut fixtures: Vec<TopoDS_Shape> = Vec::new();
                if let Some(fix_arr) = setup.get("fixtures").and_then(Value::as_array) {
                    for fval in fix_arr {
                        let fspec = fval.as_object().ok_or_else(|| {
                            ScError::TypeError("fixture must be object".to_string())
                        })?;
                        let (fshape, fkind) = _initial_stock(fspec)?;
                        if fkind != representation {
                            return Err(ScError::ValueError(
                                "fixture and stock representations must agree".to_string(),
                            ));
                        }
                        fixtures.push(fshape);
                    }
                }

                let mut stream: MotionStream;
                let mut thread_nc: Option<String> = None;
                let mut initial: NCInitialState;
                let backend: BackendKind;

                if turning {
                    let mut requirements = JsonMap::new();
                    requirements.insert(
                        "material".to_string(),
                        request
                            .get("material")
                            .cloned()
                            .ok_or_else(|| ScError::KeyError("material".to_string()))?,
                    );
                    requirements.insert("finite_cutting_geometry".to_string(), Value::from(true));
                    requirements.insert("holder_geometry".to_string(), Value::from(true));
                    if feature.get("side").and_then(Value::as_str) == Some("id")
                        && !matches!(strategy, "drilling" | "pilot_drilling" | "tapping")
                    {
                        let entry_d = task.get("entry_diameter_mm").cloned().unwrap_or_else(|| {
                            opt_f64(stock_spec.get("inner_radius_mm"))
                                .map(|ir| Value::from(2.0 * ir))
                                .unwrap_or(Value::Null)
                        });
                        requirements.insert("entry_diameter_mm".to_string(), entry_d);
                    }
                    if strategy == "g76" {
                        let th_obj = req_obj(task, "thread")?;
                        for (k, v) in thread_access_requirements(th_obj, &features)? {
                            requirements.insert(k, v);
                        }
                        if th_obj.get("side").and_then(Value::as_str) == Some("od") {
                            for (need, limit) in
                                [("reach_mm", "reach_mm"), ("depth_mm", "max_depth_mm")]
                            {
                                if !external_axial_limit_declared(Some(tool), limit) {
                                    requirements.remove(need);
                                }
                            }
                        }
                        let completed_reliefs: Vec<String> = tasks[..index]
                            .iter()
                            .filter(|t| t.get("strategy").and_then(Value::as_str) == Some("groove"))
                            .filter_map(|t| {
                                t.get("feature_id")
                                    .and_then(Value::as_str)
                                    .map(String::from)
                            })
                            .collect();
                        if !missing_reliefs(th_obj, &features, &completed_reliefs)?.is_empty() {
                            return Err(ScError::ValueError(
                                "G76 requires the relief groove before threading".to_string(),
                            ));
                        }
                    }
                    if strategy == "boring" {
                        if feature.get("side").and_then(Value::as_str) != Some("id")
                            || feature.get("kind").and_then(Value::as_str) != Some("cylinder")
                            || feature.get("recognition").and_then(Value::as_str)
                                != Some("recognized")
                        {
                            return Err(ScError::ValueError(
                                "boring requires a recognized straight internal cylinder"
                                    .to_string(),
                            ));
                        }
                        let pts = points_zr(&feature);
                        let depth = if let (Some(a), Some(b)) = (pts.first(), pts.last()) {
                            (b.0 - a.0).abs()
                        } else {
                            0.0
                        };
                        requirements.insert("depth_mm".to_string(), Value::from(depth));
                        requirements.insert("reach_mm".to_string(), Value::from(depth));
                        requirements.insert(
                            "doc_mm".to_string(),
                            cutting
                                .get("radial_step_mm")
                                .cloned()
                                .unwrap_or(Value::Null),
                        );
                    }
                    if strategy == "parting" {
                        if request.get("route").and_then(Value::as_str) != Some("bar") {
                            return Err(ScError::ValueError(
                                "parting requires the bar route so the retained component is identified"
                                    .to_string(),
                            ));
                        }
                        if representation != "brep_3d"
                            || feature.get("side").and_then(Value::as_str) != Some("radial_wall")
                        {
                            return Err(ScError::ValueError(
                                "parting requires a recovered end wall and 3D component tracking"
                                    .to_string(),
                            ));
                        }
                        let bar = opt_f64(stock_spec.get("radius_mm"));
                        let Some(bar_val) = bar.filter(|&b| b > 0.0) else {
                            return Err(ScError::ValueError(
                                "parting requires the actual cylindrical bar radius".to_string(),
                            ));
                        };
                        let stop = opt_f64(task.get("stop_radius_mm")).unwrap_or(0.0);
                        requirements.insert("depth_mm".to_string(), Value::from(bar_val - stop));
                        requirements.insert("reach_mm".to_string(), Value::from(bar_val - stop));
                    }
                    if let Some(w) = feature.get("width_mm").filter(|v| !v.is_null()) {
                        requirements.insert("groove_width_mm".to_string(), w.clone());
                    }
                    let tool_check = evaluate_tool_requirements(tool, &requirements);
                    if let Some(phys) = request.get("physical_setup").and_then(Value::as_object) {
                        if strategy != "threading" {
                            let Some(demand) =
                                task.get("collision_reach").and_then(Value::as_object)
                            else {
                                return Err(ScError::ValueError(
                                    "physical setup collision/reach demand is unresolved"
                                        .to_string(),
                                ));
                            };
                            let setup_check = validate_collision_reach(phys, demand, None)?;
                            if setup_check.get("ok").and_then(Value::as_bool) != Some(true) {
                                let codes: Vec<&str> = setup_check
                                    .get("issues")
                                    .and_then(Value::as_array)
                                    .map(|arr| {
                                        arr.iter()
                                            .filter_map(|i| i.as_object()?.get("code")?.as_str())
                                            .collect()
                                    })
                                    .unwrap_or_default();
                                return Err(ScError::ValueError(format!(
                                    "physical setup geometry unresolved: {}",
                                    codes.join(",")
                                )));
                            }
                        }
                    }
                    if tool_check.get("ok").and_then(Value::as_bool) != Some(true) {
                        let codes: Vec<&str> = tool_check
                            .get("issues")
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(|i| i.as_object()?.get("code")?.as_str())
                                    .collect()
                            })
                            .unwrap_or_default();
                        if strategy == "g76" {
                            return Err(ScError::ValueError(format!(
                                "G76 tool/access unresolved: {}",
                                codes.join(",")
                            )));
                        }
                        if strategy == "boring" {
                            return Err(ScError::ValueError(format!(
                                "boring tool/access unresolved: {}",
                                codes.join(",")
                            )));
                        }
                        if strategy == "parting" {
                            return Err(ScError::ValueError(format!(
                                "parting tool/access unresolved: {}",
                                codes.join(",")
                            )));
                        }
                        return Err(ScError::ValueError(format!(
                            "tool geometry/material/access constraints unresolved: {}",
                            codes.join(",")
                        )));
                    }

                    let init_zr = pair_f64(task.get("initial_position_zr"))?;
                    let clearance_r = opt_f64(task.get("clearance_radius_mm")).unwrap_or(0.0);
                    let radial_step = opt_f64(cutting.get("radial_step_mm")).unwrap_or(0.0);
                    let tool_code = task.get("tool_code").and_then(Value::as_i64).unwrap_or(0);
                    let turning_work_reg = setup
                        .get("turning_work_registration")
                        .or_else(|| setup.get("work_registration"))
                        .and_then(Value::as_object)
                        .cloned()
                        .unwrap_or_default();

                    let mut nc_init_opt: Option<NCInitialState> = None;

                    if strategy == "form_knurl" {
                        let ax_feed = req_f64(cutting, "axial_feed_mm_rev")?;
                        stream = plan_form_knurl(
                            &feature,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            feed,
                            rpm,
                            ax_feed,
                            op_frame_id,
                            opt_f64(cutting.get("radial_step_mm")),
                        )?;
                    } else if strategy == "knurl_prepare" {
                        stream = plan_knurl_clearance(
                            task,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            feed,
                            rpm,
                            radial_step,
                            op_frame_id,
                        )?;
                    } else if matches!(strategy, "thread_prepare" | "thread_chamfer") {
                        let th_obj = req_obj(task, "thread")?;
                        if !thread_zones.contains(th_obj)
                            || th_obj.get("feature_id").and_then(Value::as_str) != Some(fid)
                        {
                            return Err(ScError::ValueError(
                                "Thread preparation has no confirmed source zone".to_string(),
                            ));
                        }
                        let tpts = thread_profile(th_obj, strategy == "thread_chamfer")?;
                        let tside = req_str(th_obj, "side")?;
                        let start_r = req_f64(task, "start_radius_mm")?;
                        let mut opts = PlanProfileOptions::default();
                        opts.frame_id = op_frame_id.to_string();
                        stream = plan_profile(
                            &tpts,
                            tside,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            start_r,
                            radial_step,
                            feed,
                            rpm,
                            &opts,
                        )?;
                    } else if strategy == "tapping" {
                        let th_obj = req_obj(task, "thread")?;
                        if !thread_zones.contains(th_obj)
                            || th_obj.get("feature_id").and_then(Value::as_str) != Some(fid)
                        {
                            return Err(ScError::ValueError(
                                "Tapping has no confirmed source zone".to_string(),
                            ));
                        }
                        let hole = hole_limits(th_obj, &features)
                            .map_err(|e| ScError::ValueError(e.message))?;
                        if task.get("tapping_hole").and_then(Value::as_object) != Some(&hole) {
                            return Err(ScError::ValueError(
                                "Tapping hole limits differ from the recovered source".to_string(),
                            ));
                        }
                        let mut pos_map: IndexMap<String, Option<f64>> = IndexMap::new();
                        pos_map.insert("Z".to_string(), Some(init_zr.0));
                        pos_map.insert("R".to_string(), Some(init_zr.1));
                        let pos = MotionPoint {
                            frame_id: spindle_id.clone(),
                            linear_mm: pos_map,
                            rotary_deg: IndexMap::new(),
                            spindle_phase_deg: None,
                        };
                        let mut init_tools = IndexMap::new();
                        init_tools.insert(tool_code, tool.clone());
                        let mut wf = IndexMap::new();
                        wf.insert(54_i64, turning_work_reg.clone());
                        let init_state = NCInitialState {
                            dialect: "syntec_22ta_lathe".to_string(),
                            position: pos.clone(),
                            tools: init_tools,
                            setup_id: sid.to_string(),
                            work_frames: wf,
                            default_work_offset: 54,
                            initial_tool_code: Some(tool_code),
                            stock_radius_mm: None,
                            tool_axes: IndexMap::new(),
                            setup_transitions: IndexMap::new(),
                            spindle_rpm: None,
                            spindle_direction: 0,
                            feed_mode: "unknown".to_string(),
                            feed_value: None,
                            machine_home_position: Some(pos),
                        };
                        let cut_mat = request
                            .get("cutting_material")
                            .or_else(|| request.get("material"))
                            .ok_or_else(|| ScError::KeyError("material".to_string()))?;
                        let mut tap_req = JsonMap::new();
                        tap_req.insert("thread".to_string(), Value::Object(th_obj.clone()));
                        tap_req.insert("hole".to_string(), Value::Object(hole.clone()));
                        tap_req.insert("material".to_string(), cut_mat.clone());
                        let mut stage_fields = JsonMap::new();
                        stage_fields.insert("stage_id".to_string(), Value::String(oid.clone()));
                        stage_fields.insert("tapping".to_string(), Value::Object(tap_req));
                        let thread_machine = req_obj(request, "thread_machine")?;
                        let prog_num = thread_machine
                            .get("program_number_range")
                            .and_then(Value::as_array)
                            .and_then(|a| a.first())
                            .and_then(Value::as_i64)
                            .unwrap_or(1000);
                        let mut hdr_fields = JsonMap::new();
                        hdr_fields.insert(
                            "part".to_string(),
                            Value::String("confirmed tap".to_string()),
                        );
                        hdr_fields.insert(
                            "request_sha256".to_string(),
                            Value::String(identity(&Value::Object(task.clone()))),
                        );
                        hdr_fields.insert("coordinate_decimals".to_string(), Value::from(9));
                        thread_nc = Some(post_syntec_lathe(
                            &[PostStage {
                                fields: stage_fields,
                                initial: Some(init_state.clone()),
                                stream: None,
                            }],
                            prog_num,
                            &PostHeader {
                                fields: hdr_fields,
                                initial_states: IndexMap::new(),
                            },
                            thread_machine,
                            None,
                        )?);
                        let rows_list = tool_rows(thread_machine)?;
                        let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
                            .into_iter()
                            .filter_map(|r| {
                                let aid = r.get("assembly_id")?.as_str()?.to_string();
                                Some((aid, r))
                            })
                            .collect();
                        let tap_src = tool.source.restore()?;
                        let tap_row = tap_src
                            .as_object()
                            .and_then(|m| m.get("iso_assembly"))
                            .and_then(Value::as_object)
                            .ok_or_else(|| ScError::KeyError("iso_assembly".to_string()))?;
                        let holder_id = req_str(tap_row, "holder_id")?;
                        let holder = rows
                            .get(holder_id)
                            .ok_or_else(|| ScError::KeyError(holder_id.to_string()))?;
                        let cycle = plan_tapping(
                            th_obj,
                            &hole,
                            &ToolOrRow::Contract(tool),
                            holder,
                            thread_machine,
                            cut_mat,
                        )
                        .map_err(|e| ScError::ValueError(e.message))?;
                        stream = planned_tapping_stream(&cycle, &init_state, &oid)?;
                        nc_init_opt = Some(init_state);
                    } else if strategy == "g76" {
                        let th_obj = req_obj(task, "thread")?;
                        if !thread_zones.contains(th_obj)
                            || th_obj.get("feature_id").and_then(Value::as_str) != Some(fid)
                        {
                            return Err(ScError::ValueError(
                                "G76 has no confirmed source zone".to_string(),
                            ));
                        }
                        let mut pos_map: IndexMap<String, Option<f64>> = IndexMap::new();
                        pos_map.insert("Z".to_string(), Some(init_zr.0));
                        pos_map.insert("R".to_string(), Some(init_zr.1));
                        let pos = MotionPoint {
                            frame_id: spindle_id.clone(),
                            linear_mm: pos_map,
                            rotary_deg: IndexMap::new(),
                            spindle_phase_deg: None,
                        };
                        let mut init_tools = IndexMap::new();
                        init_tools.insert(tool_code, tool.clone());
                        let mut wf = IndexMap::new();
                        wf.insert(54_i64, turning_work_reg.clone());
                        let init_state = NCInitialState {
                            dialect: "syntec_22ta_lathe".to_string(),
                            position: pos.clone(),
                            tools: init_tools,
                            setup_id: sid.to_string(),
                            work_frames: wf,
                            default_work_offset: 54,
                            initial_tool_code: Some(tool_code),
                            stock_radius_mm: None,
                            tool_axes: IndexMap::new(),
                            setup_transitions: IndexMap::new(),
                            spindle_rpm: None,
                            spindle_direction: 0,
                            feed_mode: "unknown".to_string(),
                            feed_value: None,
                            machine_home_position: Some(pos),
                        };
                        let cut_mat = request
                            .get("cutting_material")
                            .or_else(|| request.get("material"))
                            .ok_or_else(|| ScError::KeyError("material".to_string()))?;
                        let thread_request = g76_stage_request(th_obj, cut_mat)?;
                        let thread_machine = req_obj(request, "thread_machine")?;
                        let prog_num = thread_machine
                            .get("program_number_range")
                            .and_then(Value::as_array)
                            .and_then(|a| a.first())
                            .and_then(Value::as_i64)
                            .unwrap_or(1000);
                        let mut stage_fields = JsonMap::new();
                        stage_fields.insert("stage_id".to_string(), Value::String(oid.clone()));
                        stage_fields
                            .insert("thread".to_string(), Value::Object(thread_request.clone()));
                        let mut hdr_fields = JsonMap::new();
                        hdr_fields.insert(
                            "part".to_string(),
                            Value::String("confirmed thread".to_string()),
                        );
                        hdr_fields.insert(
                            "request_sha256".to_string(),
                            Value::String(identity(&Value::Object(task.clone()))),
                        );
                        hdr_fields.insert("coordinate_decimals".to_string(), Value::from(9));
                        thread_nc = Some(post_syntec_lathe(
                            &[PostStage {
                                fields: stage_fields,
                                initial: Some(init_state.clone()),
                                stream: None,
                            }],
                            prog_num,
                            &PostHeader {
                                fields: hdr_fields,
                                initial_states: IndexMap::new(),
                            },
                            thread_machine,
                            None,
                        )?);
                        let spec_str = req_str(&thread_request, "spec")?;
                        let side_str = req_str(&thread_request, "side")?;
                        let z_start = req_f64(&thread_request, "z_start")?;
                        let z_end = req_f64(&thread_request, "z_end")?;
                        let hand = thread_request
                            .get("hand")
                            .and_then(Value::as_str)
                            .unwrap_or("right")
                            .to_string();
                        let run_in = opt_f64(thread_request.get("run_in_mm"));
                        let g76_opts = G76Options {
                            hand,
                            run_in_mm: run_in,
                            ..G76Options::default()
                        };
                        let cycle = plan_g76(
                            SpecOrStr::Designation(spec_str),
                            side_str,
                            z_start,
                            z_end,
                            ToolOrRow::Contract(tool),
                            cut_mat,
                            Some(thread_machine),
                            &g76_opts,
                        )?;
                        let ax_app = thread_request
                            .get("axial_approach")
                            .and_then(Value::as_bool)
                            == Some(true);
                        let ax_ret = thread_request.get("axial_retract").and_then(Value::as_bool)
                            == Some(true);
                        stream = planned_g76_stream(&cycle, &init_state, &oid, ax_app, ax_ret)?;
                        nc_init_opt = Some(init_state);
                    } else if strategy == "groove_mouth" {
                        let mouth = groove_mouth_feature(&features, &feature);
                        let width = tool.cutting.parameters.get("groove_width_mm");
                        let Some(mouth_feat) = mouth else {
                            return Err(ScError::ValueError(
                                "The blade does not fit the recovered groove mouth.".to_string(),
                            ));
                        };
                        if !known(width) {
                            return Err(ScError::ValueError(
                                "The blade does not fit the recovered groove mouth.".to_string(),
                            ));
                        }
                        let w_val = width.map(|d| &d.value).unwrap_or(&Value::Null);
                        let mw = req_f64(&mouth_feat, "width_mm")?;
                        if !blade_fits(w_val, mw, 0.0) {
                            return Err(ScError::ValueError(
                                "The blade does not fit the recovered groove mouth.".to_string(),
                            ));
                        }
                        stream = plan_groove(
                            &mouth_feat,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            radial_step,
                            feed,
                            rpm,
                            op_frame_id,
                            None,
                        )?;
                    } else if strategy == "groove" {
                        if feature.get("kind").and_then(Value::as_str) != Some("groove") {
                            return Err(ScError::ValueError(
                                "groove strategy requires a recognized recess".to_string(),
                            ));
                        }
                        stream = plan_groove(
                            &feature,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            radial_step,
                            feed,
                            rpm,
                            op_frame_id,
                            opt_f64(task.get("plunge_start_radius_mm")),
                        )?;
                    } else if strategy == "face_groove" {
                        let fg_feature = if feature.get("kind").and_then(Value::as_str)
                            == Some("face_groove")
                        {
                            feature.clone()
                        } else if let Some(pocket) = task
                            .get("face_groove_pocket")
                            .and_then(Value::as_object)
                        {
                            // Verify pocket bounds against the recovered annular floor feature.
                            let pts = points_zr(&feature);
                            if feature.get("side").and_then(Value::as_str) != Some("radial_wall")
                                || feature.get("recognition").and_then(Value::as_str)
                                    != Some("recognized")
                                || pts.len() < 2
                            {
                                return Err(ScError::ValueError(
                                    "annular bore face groove requires a recognized radial floor"
                                        .to_string(),
                                ));
                            }
                            let z0 = req_f64(pocket, "z0_mm")?;
                            let z1 = req_f64(pocket, "z1_mm")?;
                            let r_in = req_f64(pocket, "r_in_mm")?;
                            let r_out = req_f64(pocket, "r_out_mm")?;
                            let f_min_r =
                                pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                            let f_max_r =
                                pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                            if !pts.iter().all(|p| (p.0 - z0).abs() <= 1e-5)
                                || (f_min_r - r_in).abs() > 1e-5
                                || (f_max_r - r_out).abs() > 1e-5
                                || z1 <= z0 + 1e-6
                            {
                                return Err(ScError::ValueError(
                                    "annular bore face groove bounds differ from recovered floor"
                                        .to_string(),
                                ));
                            }
                            let mut combined = pocket.clone();
                            if let Some(bw) = task.get("boss_wall_zr_mm") {
                                combined.insert("boss_wall_zr_mm".to_string(), bw.clone());
                            }
                            combined
                        } else {
                            return Err(ScError::ValueError(
                                "face groove strategy requires a recognized face pocket"
                                    .to_string(),
                            ));
                        };
                        stream = plan_face_groove(
                            &fg_feature,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            radial_step,
                            feed,
                            rpm,
                            op_frame_id,
                            task.get("mouth_zr_mm").and_then(Value::as_object),
                        )?;
                    } else if strategy == "profile" {
                        let mut points = points_zr(&feature);
                        let mut side = feature
                            .get("side")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_string();
                        let mut chain: Vec<JsonMap<String, Value>> = Vec::new();
                        if let Some(pfids) =
                            task.get("profile_feature_ids").and_then(Value::as_array)
                        {
                            if !pfids.is_empty() {
                                for pf in pfids {
                                    let pf_str = pf.as_str().ok_or_else(|| {
                                        ScError::KeyError("profile_feature_id".to_string())
                                    })?;
                                    let b = features
                                        .iter()
                                        .find(|f| {
                                            f.get("feature_id").and_then(Value::as_str)
                                                == Some(pf_str)
                                        })
                                        .ok_or_else(|| ScError::KeyError(pf_str.to_string()))?;
                                    chain.push(b.clone());
                                }
                                points.clear();
                                for boundary in &chain {
                                    if boundary.get("recognition").and_then(Value::as_str)
                                        != Some("recognized")
                                        || !matches!(
                                            boundary.get("side").and_then(Value::as_str),
                                            Some("od" | "radial_wall")
                                        )
                                    {
                                        return Err(ScError::ValueError(
                                            "finish contour needs recognized external boundaries"
                                                .to_string(),
                                        ));
                                    }
                                    let segment = points_zr(boundary);
                                    if let (Some(&last), Some(&first)) =
                                        (points.last(), segment.first())
                                    {
                                        if dist2(last, first) > 1e-7 {
                                            return Err(ScError::ValueError(
                                                "finish contour boundaries do not connect"
                                                    .to_string(),
                                            ));
                                        }
                                        points.extend_from_slice(&segment[1..]);
                                    } else {
                                        points.extend_from_slice(&segment);
                                    }
                                }
                                side = "od".to_string();
                            }
                        }
                        if let Some(sr_val) =
                            task.get("stepped_rough_z_mm").filter(|v| !v.is_null())
                        {
                            let (back, front_z) = pair_f64(Some(sr_val))?;
                            if side != "od"
                                || points.len() != 2
                                || (points[0].1 - points[1].1).abs() > 1e-9
                                || !finite_f64(back)
                                || !finite_f64(front_z)
                                || back > points[1].0 + 1e-7
                                || front_z < points[0].0 - 1e-7
                            {
                                return Err(ScError::ValueError(
                                    "a stepped band needs one OD cylinder inside its Z range"
                                        .to_string(),
                                ));
                            }
                            let higher: Option<String> = features.iter().find_map(|f| {
                                if !matches!(
                                    f.get("side").and_then(Value::as_str),
                                    Some("od" | "radial_wall")
                                ) {
                                    return None;
                                }
                                if points_zr(f).iter().any(|p| {
                                    p.1 > points[0].1 + 1e-7
                                        && back + 1e-7 < p.0
                                        && p.0 < front_z - 1e-7
                                }) {
                                    f.get("feature_id")
                                        .and_then(Value::as_str)
                                        .map(String::from)
                                } else {
                                    None
                                }
                            });
                            if let Some(h_id) = higher {
                                return Err(ScError::ValueError(format!(
                                    "a stepped band crosses a higher profile point of {h_id}"
                                )));
                            }
                            points = vec![(front_z, points[0].1), (back, points[1].1)];
                        }
                        let mut points_mutated = false;
                        if let Some(id_chain) = task
                            .get("id_chain_feature_ids")
                            .and_then(Value::as_array)
                            .filter(|a| !a.is_empty())
                        {
                            if side == "id" {
                                let mut lead: Vec<(f64, f64)> = Vec::new();
                                for cf in id_chain {
                                    let cf_str = cf.as_str().ok_or_else(|| {
                                        ScError::KeyError("id_chain_feature_id".to_string())
                                    })?;
                                    let wall = features
                                        .iter()
                                        .find(|f| {
                                            f.get("feature_id").and_then(Value::as_str)
                                                == Some(cf_str)
                                        })
                                        .ok_or_else(|| ScError::KeyError(cf_str.to_string()))?;
                                    if wall.get("recognition").and_then(Value::as_str)
                                        != Some("recognized")
                                        || wall.get("side").and_then(Value::as_str)
                                            != Some("radial_wall")
                                    {
                                        return Err(ScError::ValueError(
                                            "an ID contour chain needs recognized step walls"
                                                .to_string(),
                                        ));
                                    }
                                    let wpts = points_zr(wall);
                                    if lead.is_empty() {
                                        lead.extend_from_slice(&wpts);
                                    } else if wpts.len() > 1 {
                                        lead.extend_from_slice(&wpts[1..]);
                                    }
                                }
                                if lead.is_empty()
                                    || points.is_empty()
                                    || dist2(*lead.last().unwrap(), points[0]) > 1e-7
                                {
                                    return Err(ScError::ValueError(
                                        "ID contour chain boundaries do not connect".to_string(),
                                    ));
                                }
                                if let Some(start_v) = task
                                    .get("id_chain_start_radius_mm")
                                    .filter(|v| !v.is_null())
                                {
                                    let start = opt_f64(Some(start_v));
                                    if start.is_none_or(|s| {
                                        s < 0.0
                                            || s >= lead.last().unwrap().1 - 1e-7
                                            || lead[..lead.len() - 1]
                                                .iter()
                                                .any(|p| (p.0 - lead[0].0).abs() > 1e-9)
                                    }) {
                                        return Err(ScError::ValueError(
                                            "ID contour chain start must be on the step face"
                                                .to_string(),
                                        ));
                                    }
                                    let s = start.unwrap();
                                    let z0 = lead[0].0;
                                    let mut new_lead = vec![(z0, s)];
                                    for p in lead {
                                        if p.1 > s + 1e-9 {
                                            new_lead.push(p);
                                        }
                                    }
                                    lead = new_lead;
                                }
                                lead.extend_from_slice(&points[1..]);
                                points = lead;
                                points_mutated = true;
                            }
                        }
                        if side == "radial_wall" {
                            if let Some(s) = opt_f64(task.get("wall_start_radius_mm")) {
                                if !points.is_empty()
                                    && s >= 0.0
                                    && s < points.last().unwrap().1 - 1e-7
                                    && points.iter().all(|p| (p.0 - points[0].0).abs() <= 1e-9)
                                {
                                    let z0 = points[0].0;
                                    let mut new_pts = vec![(z0, s)];
                                    for p in points {
                                        if p.1 > s + 1e-9 {
                                            new_pts.push(p);
                                        }
                                    }
                                    points = new_pts;
                                    points_mutated = true;
                                }
                            }
                        }
                        if let Some(pz_min) = opt_f64(task.get("profile_z_min_mm")) {
                            let cpoly = cutting_polygon(tool)?;
                            let min_cz = cpoly.iter().map(|p| p.0).reduce(f64::min).unwrap_or(0.0);
                            points = clip_profile_front(&points, pz_min - min_cz)?;
                            points_mutated = true;
                        }
                        if points.is_empty()
                            || !matches!(side.as_str(), "od" | "id" | "radial_wall")
                        {
                            return Err(ScError::ValueError(
                                "directed turning profile required".to_string(),
                            ));
                        }
                        if feature.get("recognition").and_then(Value::as_str) != Some("recognized")
                        {
                            let msg = feature
                                .get("unsupported_reason")
                                .and_then(Value::as_str)
                                .filter(|s| !s.is_empty())
                                .unwrap_or("directed profile geometry is unresolved");
                            return Err(ScError::ValueError(msg.to_string()));
                        }
                        if val_is_truthy(task.get("face_to_axis")) && !chain.is_empty() {
                            let front = features
                                .iter()
                                .flat_map(|f| points_zr(f).into_iter().map(|p| p.0))
                                .reduce(f64::max)
                                .unwrap_or(0.0);
                            let first = points_zr(&chain[0]);
                            let first_min_r =
                                first.iter().map(|p| p.1).reduce(f64::min).unwrap_or(0.0);
                            if chain.len() != 1
                                || chain[0].get("side").and_then(Value::as_str)
                                    != Some("radial_wall")
                                || first.iter().any(|p| (p.0 - front).abs() > 1e-7)
                                || (points[0].1 - first_min_r).abs() > 1e-9
                            {
                                return Err(ScError::ValueError(
                                    "full blank facing requires the recovered front end wall"
                                        .to_string(),
                                ));
                            }
                            points[0] = (points[0].0, 0.0);
                        } else if val_is_truthy(task.get("face_to_axis")) {
                            let front = features
                                .iter()
                                .flat_map(|f| points_zr(f).into_iter().map(|p| p.0))
                                .reduce(f64::max)
                                .unwrap_or(0.0);
                            if side != "radial_wall"
                                || points.iter().any(|p| (p.0 - front).abs() > 1e-7)
                            {
                                return Err(ScError::ValueError(
                                    "full blank facing requires the recovered front end wall"
                                        .to_string(),
                                ));
                            }
                            if let Some((low_idx, _)) = points.iter().enumerate().min_by(|a, b| {
                                a.1 .1
                                    .partial_cmp(&b.1 .1)
                                    .unwrap_or(std::cmp::Ordering::Equal)
                            }) {
                                points[low_idx] = (points[low_idx].0, 0.0);
                            }
                        }
                        let axial = opt_f64(task.get("start_axial_mm"));
                        if side == "radial_wall" && axial.is_none() {
                            return Err(ScError::ValueError(
                                "directed radial wall requires an explicit axial stock start"
                                    .to_string(),
                            ));
                        }
                        let start_r = if side != "radial_wall" {
                            req_f64(task, "start_radius_mm")?
                        } else {
                            opt_f64(task.get("start_radius_mm")).unwrap_or(0.0)
                        };
                        let axial_windows = task
                            .get("axial_windows_mm")
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(|item| pair_f64(Some(item)).ok())
                                    .collect::<Vec<_>>()
                            });
                        let mut concave_neighbours = task
                            .get("concave_neighbours_zr")
                            .and_then(Value::as_array)
                            .filter(|a| a.len() == 2)
                            .map(|a| {
                                let left = if a[0].is_null() {
                                    None
                                } else {
                                    pair_f64(Some(&a[0])).ok()
                                };
                                let right = if a[1].is_null() {
                                    None
                                } else {
                                    pair_f64(Some(&a[1])).ok()
                                };
                                (left, right)
                            });
                        let conservative_open_ends =
                            val_is_truthy(task.get("conservative_open_ends"));
                        if feature.get("profile_kind").and_then(Value::as_str) != Some("arc") {
                            apply_accepted_concave_fillet_ends(
                                &mut points,
                                &side,
                                tool,
                                &corner_specs,
                                &features,
                                conservative_open_ends,
                                &mut concave_neighbours,
                            )?;
                        }
                        let cons_lim = task
                            .get("conservative_axial_limits_mm")
                            .filter(|v| !v.is_null())
                            .and_then(|v| pair_f64(Some(v)).ok());
                        let accepted_concave_nose_radius_mm =
                            opt_f64(task.get("accepted_concave_nose_radius_mm")).or_else(|| {
                                let is_concave_arc = feature
                                    .get("profile_kind")
                                    .and_then(Value::as_str)
                                    == Some("arc")
                                    && opt_f64(feature.get("sweep_rad"))
                                        .is_some_and(|s| s < 0.0);
                                if !is_concave_arc {
                                    return None;
                                }
                                let fid = feature.get("feature_id").and_then(Value::as_str)?;
                                corner_specs.iter().find_map(|sp| {
                                    let matches = sp
                                        .get("concave_fillet_feature_id")
                                        .and_then(Value::as_str)
                                        == Some(fid)
                                        || sp.get("feature_id").and_then(Value::as_str)
                                            == Some(fid);
                                    if matches {
                                        opt_f64(sp.get("radius_mm"))
                                    } else {
                                        None
                                    }
                                })
                            });
                        let opts = PlanProfileOptions {
                            frame_id: op_frame_id.to_string(),
                            stock_axial_mm: axial,
                            finish_allowance_mm: opt_f64(cutting.get("finish_allowance_mm"))
                                .unwrap_or(0.0),
                            conservative_open_ends,
                            reverse_traversal: val_is_truthy(task.get("reverse_traversal")),
                            arc: if !points_mutated
                                && feature.get("profile_kind").and_then(Value::as_str)
                                    == Some("arc")
                            {
                                Some(feature.clone())
                            } else {
                                None
                            },
                            conservative_axial_limits_mm: cons_lim,
                            finish_only: val_is_truthy(task.get("finish_only")),
                            axial_finish_allowance_mm: opt_f64(
                                cutting.get("axial_finish_allowance_mm"),
                            )
                            .unwrap_or(0.0),
                            finish_stock_allowance_mm: opt_f64(
                                cutting.get("finish_stock_allowance_mm"),
                            ),
                            end_wall_stock_leave_mm: opt_f64(task.get("end_wall_stock_leave_mm")),
                            axial_windows_mm: axial_windows,
                            semi_finish: val_is_truthy(task.get("semi_finish")),
                            concave_neighbours_zr: concave_neighbours,
                            exit_forward: val_is_truthy(task.get("exit_forward")),
                            accepted_concave_nose_radius_mm,
                        };
                        stream = plan_profile(
                            &points,
                            &side,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            start_r,
                            radial_step,
                            feed,
                            rpm,
                            &opts,
                        )?;
                    } else if strategy == "boring" {
                        let cpoly = cutting_polygon(tool)?;
                        if cpoly.iter().map(|p| p.1).reduce(f64::min).unwrap_or(0.0) >= -1e-9 {
                            return Err(ScError::ValueError(
                                "boring bar must project into the bore".to_string(),
                            ));
                        }
                        let leave = opt_f64(cutting.get("finish_allowance_mm")).unwrap_or(0.0);
                        let Some(start_r) = opt_f64(task.get("start_radius_mm")) else {
                            return Err(ScError::ValueError(
                                "boring requires the radial stock start".to_string(),
                            ));
                        };
                        let raw_bore_points = points_zr(&feature);
                        let mut bore_points = raw_bore_points.clone();
                        let end_clearance = match task.get("axial_end_clearance_mm") {
                            None | Some(Value::Null) => 0.0,
                            Some(v) => opt_f64(Some(v)).ok_or_else(|| {
                                ScError::ValueError("invalid boring end clearance".to_string())
                            })?,
                        };
                        if end_clearance < 0.0 {
                            return Err(ScError::ValueError(
                                "invalid boring end clearance".to_string(),
                            ));
                        }
                        if end_clearance > 0.0 {
                            let lo = bore_points
                                .iter()
                                .map(|p| p.0)
                                .reduce(f64::min)
                                .unwrap_or(0.0);
                            let hi = bore_points
                                .iter()
                                .map(|p| p.0)
                                .reduce(f64::max)
                                .unwrap_or(0.0);
                            if end_clearance >= hi - lo {
                                return Err(ScError::ValueError(
                                    "boring end clearance consumes the cylinder".to_string(),
                                ));
                            }
                            let mut shifted_lo = lo + end_clearance;
                            if task.get("bore_radius_mm").is_none_or(Value::is_null) {
                                // Respect any accepted concave fillet at the low-Z end even when
                                // `axial_end_clearance_mm` is smaller than the larger nose's tangent shift.
                                for spec in &corner_specs {
                                    if spec
                                        .get("concave_fillet_feature_id")
                                        .and_then(Value::as_str)
                                        .is_none_or(str::is_empty)
                                    {
                                        continue;
                                    }
                                    let sp = points_zr(spec);
                                    if sp.len() != 3 {
                                        continue;
                                    }
                                    let p1 = sp[2];
                                    if raw_bore_points.iter().any(|&p| dist2(p, p1) < 1e-5) {
                                        if let Some(foot1) = spec
                                            .get("region_polygon_zr")
                                            .and_then(Value::as_array)
                                            .and_then(|arr| arr.get(3))
                                            .and_then(|v| pair_f64(Some(v)).ok())
                                        {
                                            if foot1.0 > shifted_lo && foot1.0 < hi - 1e-6 {
                                                shifted_lo = foot1.0;
                                            }
                                        }
                                    }
                                }
                            }
                            bore_points = bore_points
                                .into_iter()
                                .map(|(z, r)| (if z == lo { shifted_lo } else { z }, r))
                                .collect();
                        }
                        if let Some(br_v) = task.get("bore_radius_mm").filter(|v| !v.is_null()) {
                            let min_r = bore_points
                                .iter()
                                .map(|p| p.1)
                                .reduce(f64::min)
                                .unwrap_or(0.0);
                            let Some(radius) = opt_f64(Some(br_v)) else {
                                return Err(ScError::ValueError(
                                    "preliminary bore radius is outside the source cavity"
                                        .to_string(),
                                ));
                            };
                            if radius <= 0.0 || radius > min_r {
                                return Err(ScError::ValueError(
                                    "preliminary bore radius is outside the source cavity"
                                        .to_string(),
                                ));
                            }
                            bore_points =
                                bore_points.into_iter().map(|(z, _)| (z, radius)).collect();
                        }
                        let mut bore_concave_neighbours = if task
                            .get("bore_radius_mm")
                            .is_some_and(|v| !v.is_null())
                        {
                            None
                        } else {
                            task.get("concave_neighbours_zr")
                                .and_then(Value::as_array)
                                .filter(|a| a.len() == 2)
                                .map(|a| {
                                    let left = if end_clearance > 0.0 || a[0].is_null() {
                                        None
                                    } else {
                                        pair_f64(Some(&a[0])).ok()
                                    };
                                    let right = if a[1].is_null() {
                                        None
                                    } else {
                                        pair_f64(Some(&a[1])).ok()
                                    };
                                    (left, right)
                                })
                                .filter(|(l, r)| l.is_some() || r.is_some())
                        };
                        if task.get("bore_radius_mm").is_none_or(Value::is_null)
                            && end_clearance == 0.0
                        {
                            apply_accepted_concave_fillet_ends(
                                &mut bore_points,
                                "id",
                                tool,
                                &corner_specs,
                                &features,
                                false,
                                &mut bore_concave_neighbours,
                            )?;
                        }
                        let mut opts = PlanProfileOptions::default();
                        opts.frame_id = op_frame_id.to_string();
                        opts.finish_allowance_mm = leave;
                        opts.reverse_traversal = val_is_truthy(task.get("reverse_traversal"));
                        opts.concave_neighbours_zr = bore_concave_neighbours;
                        stream = plan_profile(
                            &bore_points,
                            "id",
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            start_r,
                            radial_step,
                            feed,
                            rpm,
                            &opts,
                        )?;
                    } else if strategy == "parting" {
                        let pts = points_zr(&feature);
                        let bz = pts
                            .first()
                            .map(|p| p.0)
                            .ok_or_else(|| ScError::KeyError("points_zr".to_string()))?;
                        let retained_sign = task
                            .get("retained_z_sign")
                            .and_then(Value::as_i64)
                            .ok_or_else(|| ScError::KeyError("retained_z_sign".to_string()))?;
                        let stock_r = req_f64(stock_spec, "radius_mm")?;
                        let stop_r = opt_f64(task.get("stop_radius_mm")).unwrap_or(0.0);
                        stream = plan_parting(
                            bz,
                            retained_sign,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            clearance_r,
                            stock_r,
                            feed,
                            rpm,
                            op_frame_id,
                            stop_r,
                        )?;
                    } else if strategy == "threading" {
                        if representation != "brep_3d"
                            || feature.get("recognition").and_then(Value::as_str)
                                != Some("recognized")
                        {
                            let msg = feature
                                .get("unsupported_reason")
                                .and_then(Value::as_str)
                                .filter(|s| !s.is_empty())
                                .unwrap_or("helical contact bound unresolved");
                            return Err(ScError::ValueError(msg.to_string()));
                        }
                        stream = measured_thread_stream(&feature, tool, task, &spindle_id)?;
                    } else if strategy == "pilot_drilling" {
                        if val_is_truthy(task.get("flat_bottom_finish")) {
                            stream = plan_flat_bottom_drilling(
                                &section,
                                &feature,
                                task,
                                tool,
                                &oid,
                                sid,
                                init_zr,
                                feed,
                                rpm,
                                op_frame_id,
                            )?;
                        } else if val_is_truthy(task.get("centre_hole")) {
                            stream = plan_centre_drilling(
                                &section,
                                &feature,
                                task,
                                tool,
                                &oid,
                                sid,
                                op_frame_id,
                                feed,
                                rpm,
                                init_zr,
                            )?;
                        } else if val_is_truthy(task.get("taper_ream")) {
                            stream = plan_taper_reaming(
                                &section,
                                &feature,
                                task,
                                tool,
                                &oid,
                                sid,
                                op_frame_id,
                                feed,
                                rpm,
                                init_zr,
                            )?;
                        } else {
                            validate_pilot_drilling(&section, &feature, task, tool)?;
                            if tool.role.as_deref() == Some("ream") {
                                stream = plan_through_reaming(
                                    task,
                                    tool,
                                    &oid,
                                    sid,
                                    op_frame_id,
                                    feed,
                                    rpm,
                                    init_zr,
                                )?;
                            } else {
                                let limit = tool.limits.get("max_depth_mm");
                                if !known(limit) {
                                    return Err(ScError::ValueError(
                                        "drill cutting reach unknown".to_string(),
                                    ));
                                }
                                let max_depth =
                                    limit.and_then(|d| d.value.as_f64()).ok_or_else(|| {
                                        ScError::ValueError(
                                            "drill cutting reach unknown".to_string(),
                                        )
                                    })?;
                                let cpoly = cutting_polygon(tool)?;
                                let diameter =
                                    2.0 * cpoly.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
                                stream = plan_drilling(
                                    req_f64(task, "entry_z_mm")?,
                                    req_f64(task, "full_diameter_end_z_mm")?,
                                    req_f64(task, "point_angle_deg")?,
                                    diameter,
                                    tool,
                                    &oid,
                                    sid,
                                    init_zr,
                                    req_f64(cutting, "peck_mm")?,
                                    max_depth,
                                    feed,
                                    rpm,
                                    op_frame_id,
                                    task.get("drill_direction").and_then(Value::as_i64),
                                )?;
                            }
                        }
                    } else if strategy == "drilling" {
                        let approach = task
                            .get("approach_sign")
                            .and_then(Value::as_i64)
                            .ok_or_else(|| {
                                ScError::ValueError("invalid approach_sign".to_string())
                            })?;
                        let angle = opt_f64(task.get("point_angle_deg"));
                        require_drillable_hole(&section, &feature, approach, angle)?;
                        feature = drill_cylinder(&feature);
                        let limit = tool.limits.get("max_depth_mm");
                        if !known(limit) {
                            return Err(ScError::ValueError(
                                "drill cutting reach unknown".to_string(),
                            ));
                        }
                        let max_depth = limit.and_then(|d| d.value.as_f64()).ok_or_else(|| {
                            ScError::ValueError("drill cutting reach unknown".to_string())
                        })?;
                        let cpoly = cutting_polygon(tool)?;
                        let diameter =
                            2.0 * cpoly.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
                        let f_dmin = req_f64(&feature, "diameter_min_mm")?;
                        if (diameter - f_dmin).abs() > 1e-8 {
                            return Err(ScError::ValueError(
                                "drill diameter does not match the source bore".to_string(),
                            ));
                        }
                        let clearance = opt_f64(task.get("clearance_mm"));
                        let Some(clr) = clearance.filter(|&c| c > 0.0) else {
                            return Err(ScError::ValueError(
                                "drill approach clearance required".to_string(),
                            ));
                        };
                        let z0 = req_f64(&feature, "z0_mm")?;
                        let z1 = req_f64(&feature, "z1_mm")?;
                        let entry = (if approach == 1 { z1 } else { z0 }) + (approach as f64) * clr;
                        let end = if approach == 1 { z0 } else { z1 };
                        stream = plan_drilling(
                            entry,
                            end,
                            angle.unwrap_or(118.0),
                            diameter,
                            tool,
                            &oid,
                            sid,
                            init_zr,
                            req_f64(cutting, "peck_mm")?,
                            max_depth,
                            feed,
                            rpm,
                            op_frame_id,
                            None,
                        )?;
                    } else {
                        return Err(ScError::ValueError(
                            "turning strategy unsupported by common route".to_string(),
                        ));
                    }

                    backend = if strategy == "parting" {
                        let rp = task
                            .get("retained_point_mm")
                            .and_then(Value::as_array)
                            .cloned()
                            .unwrap_or_default();
                        BackendKind::Parting {
                            is_rz: representation == "rz_brep",
                            retained_point: rp,
                        }
                    } else if strategy == "threading" {
                        BackendKind::Helical
                    } else if strategy == "g76" {
                        BackendKind::G76
                    } else if strategy == "form_knurl" {
                        BackendKind::FormKnurl(feature.clone())
                    } else if strategy == "tapping" {
                        BackendKind::Tapping
                    } else if representation == "rz_brep" {
                        BackendKind::Rz
                    } else {
                        BackendKind::SolidTurn
                    };

                    initial = if let Some(init_s) = nc_init_opt {
                        init_s
                    } else {
                        let mut init_tools = IndexMap::new();
                        init_tools.insert(tool_code, tool.clone());
                        let mut wf = IndexMap::new();
                        wf.insert(54_i64, turning_work_reg);
                        let spin_dir = setup
                            .get("spindle_direction")
                            .and_then(Value::as_i64)
                            .unwrap_or(3);
                        let init_pos = stream.initial_position.clone().ok_or_else(|| {
                            ScError::ValueError(
                                "motion stream missing initial_position".to_string(),
                            )
                        })?;
                        NCInitialState {
                            dialect: "stepsorter_turning_v2".to_string(),
                            position: init_pos,
                            tools: init_tools,
                            setup_id: sid.to_string(),
                            work_frames: wf,
                            default_work_offset: 54,
                            initial_tool_code: None,
                            stock_radius_mm: None,
                            tool_axes: IndexMap::new(),
                            setup_transitions: IndexMap::new(),
                            spindle_rpm: None,
                            spindle_direction: spin_dir,
                            feed_mode: "unknown".to_string(),
                            feed_value: None,
                            machine_home_position: None,
                        }
                    };

                    let work_frame = resources.frames.iter().find(|f| {
                        f.frame_id == setup.get("frame_id").and_then(Value::as_str).unwrap_or("")
                    });
                    let mut single_tools = IndexMap::new();
                    single_tools.insert(tool.tool_id.clone(), tool.clone());
                    let mut sp_map = JsonMap::new();
                    sp_map.insert(
                        "origin".to_string(),
                        Value::Array(vec![
                            Value::from(origin.0),
                            Value::from(origin.1),
                            Value::from(origin.2),
                        ]),
                    );
                    sp_map.insert(
                        "axis".to_string(),
                        Value::Array(vec![
                            Value::from(axis.0),
                            Value::from(axis.1),
                            Value::from(axis.2),
                        ]),
                    );
                    sp_map.insert(
                        "radial".to_string(),
                        Value::Array(vec![
                            Value::from(radial.0),
                            Value::from(radial.1),
                            Value::from(radial.2),
                        ]),
                    );
                    if let Some(ref machine_c) = resources.machine {
                        validate_turning_motion(
                            machine_c,
                            &stream,
                            Some(&sp_map),
                            work_frame,
                            Some(&single_tools),
                        )?;
                    }
                } else {
                    let mut m_reqs = JsonMap::new();
                    m_reqs.insert(
                        "material".to_string(),
                        request
                            .get("material")
                            .cloned()
                            .ok_or_else(|| ScError::KeyError("material".to_string()))?,
                    );
                    m_reqs.insert("finite_cutting_geometry".to_string(), Value::from(true));
                    m_reqs.insert("holder_geometry".to_string(), Value::from(true));
                    let material_check = evaluate_tool_requirements(tool, &m_reqs);
                    if material_check.get("ok").and_then(Value::as_bool) != Some(true) {
                        return Err(ScError::ValueError(
                            "milling material/tool geometry declaration unresolved".to_string(),
                        ));
                    }
                    if setup.get("index_deg") != task.get("index_deg") {
                        return Err(ScError::ValueError(
                            "index transition sweep unverified; declare a setup at the requested index"
                                .to_string(),
                        ));
                    }
                    let index_deg = req_f64(task, "index_deg")?;
                    let tool_axis: [f64; 3];
                    if strategy == "indexed_drilling" {
                        let fkind = feature.get("kind").and_then(Value::as_str);
                        if !matches!(fkind, Some("axial_hole" | "radial_hole"))
                            || !val_is_truthy(feature.get("axial_range_mm"))
                        {
                            return Err(ScError::ValueError(
                                "bounded source hole required".to_string(),
                            ));
                        }
                        let direction = task.get("approach_sign").and_then(Value::as_i64);
                        let Some(dir_sign) = direction.filter(|&d| d == -1 || d == 1) else {
                            return Err(ScError::ValueError(
                                "hole access direction unknown".to_string(),
                            ));
                        };
                        let ax_dir = vec3_from_value(feature.get("axis_direction"))?;
                        let ax_orig = vec3_from_value(feature.get("axis_origin"))?;
                        let (low, high) = pair_f64(feature.get("axial_range_mm"))?;
                        let d_f = dir_sign as f64;
                        tool_axis = [d_f * ax_dir.0, d_f * ax_dir.1, d_f * ax_dir.2];
                        let s_val = if dir_sign == 1 { high } else { low };
                        let entry = [
                            ax_orig.0 + ax_dir.0 * s_val,
                            ax_orig.1 + ax_dir.1 * s_val,
                            ax_orig.2 + ax_dir.2 * s_val,
                        ];
                        stream = plan_indexed_drilling(
                            entry,
                            high - low,
                            &tool_axis,
                            req_f64(task, "clearance_mm")?,
                            req_f64(cutting, "peck_mm")?,
                            tool,
                            &oid,
                            sid,
                            resources.machine.as_ref(),
                            feed,
                            rpm,
                            index_deg,
                            op_frame_id,
                        )?;
                    } else if matches!(
                        strategy,
                        "pocket" | "slot" | "keyway" | "flat" | "contour" | "rest"
                    ) {
                        if !val_is_truthy(feature.get("boundary_vertices"))
                            || !val_is_truthy(feature.get("normal"))
                        {
                            return Err(ScError::ValueError(
                                "bounded planar source region required".to_string(),
                            ));
                        }
                        let bnd = feature
                            .get("boundary")
                            .and_then(Value::as_object)
                            .ok_or_else(|| {
                                ScError::ValueError(
                                    "planar curve or island requires qualified boundary decomposition"
                                        .to_string(),
                                )
                            })?;
                        if bnd.get("ok").and_then(Value::as_bool) != Some(true) {
                            return Err(ScError::ValueError(
                                "planar curve or island requires qualified boundary decomposition"
                                    .to_string(),
                            ));
                        }
                        let n = vec3_from_value(feature.get("normal"))?;
                        let u_t = vec3_from_value(task.get("u_direction"))?;
                        tool_axis = [n.0, n.1, n.2];
                        let u = [u_t.0, u_t.1, u_t.2];
                        let v = [
                            tool_axis[1] * u[2] - tool_axis[2] * u[1],
                            tool_axis[2] * u[0] - tool_axis[0] * u[2],
                            tool_axis[0] * u[1] - tool_axis[1] * u[0],
                        ];
                        let fl = vec3_from_value(feature.get("origin"))?;
                        let floor = [fl.0, fl.1, fl.2];
                        let depth = req_f64(task, "depth_mm")?;
                        let top = [
                            floor[0] + depth * tool_axis[0],
                            floor[1] + depth * tool_axis[1],
                            floor[2] + depth * tool_axis[2],
                        ];
                        let uv = source_boundary_uv(bnd, floor, u, v, tool)?;
                        stream = plan_face_slot_pocket(
                            &uv,
                            top,
                            &tool_axis,
                            &u,
                            depth,
                            req_f64(task, "clearance_mm")?,
                            req_f64(cutting, "stepdown_mm")?,
                            req_f64(cutting, "stepover_mm")?,
                            tool,
                            &oid,
                            sid,
                            resources.machine.as_ref(),
                            feed,
                            rpm,
                            index_deg,
                            op_frame_id,
                            strategy,
                        )?;
                    } else {
                        return Err(ScError::ValueError(
                            "milling strategy unsupported by common route".to_string(),
                        ));
                    }
                    backend = BackendKind::Mill;
                    tool_axes.insert(tool.tool_id.clone(), tool_axis);
                    let tool_code = task.get("tool_code").and_then(Value::as_i64).unwrap_or(0);
                    let mut init_tools = IndexMap::new();
                    init_tools.insert(tool_code, tool.clone());
                    let mut wf = IndexMap::new();
                    let wreg = setup
                        .get("work_registration")
                        .and_then(Value::as_object)
                        .cloned()
                        .unwrap_or_default();
                    wf.insert(54_i64, wreg);
                    let mut nc_tool_axes = IndexMap::new();
                    nc_tool_axes.insert(tool.tool_id.clone(), tool_axis.to_vec());
                    let init_pos = stream.initial_position.clone().ok_or_else(|| {
                        ScError::ValueError("motion stream missing initial_position".to_string())
                    })?;
                    initial = NCInitialState {
                        dialect: "stepsorter_milling_v1".to_string(),
                        position: init_pos.clone(),
                        tools: init_tools,
                        setup_id: sid.to_string(),
                        work_frames: wf,
                        default_work_offset: 54,
                        initial_tool_code: None,
                        stock_radius_mm: None,
                        tool_axes: nc_tool_axes,
                        setup_transitions: IndexMap::new(),
                        spindle_rpm: None,
                        spindle_direction: 0,
                        feed_mode: "unknown".to_string(),
                        feed_value: None,
                        machine_home_position: None,
                    };
                    let setup_fid = setup.get("frame_id").and_then(Value::as_str).unwrap_or("");
                    let frame = resources.frames.iter().find(|f| f.frame_id == setup_fid);
                    let Some(frame_ref) = frame.filter(|f| f.frame_id == frame_id) else {
                        return Err(ScError::ValueError(
                            "part-to-machine work frame unresolved".to_string(),
                        ));
                    };
                    let machine_ref = resources.machine.as_ref().ok_or_else(|| {
                        ScError::ValueError("machine contract unresolved".to_string())
                    })?;
                    solve_axes(machine_ref, &init_pos, frame_ref, Some(index_deg))?;
                    for e in &stream.events {
                        if let Some(ref end_pt) = e.end {
                            solve_axes(machine_ref, end_pt, frame_ref, Some(index_deg))?;
                        }
                    }
                    let mut c_axes = IndexMap::new();
                    c_axes.insert("C".to_string(), index_deg);
                    let ax_check = validate_axis_motion(machine_ref, &c_axes);
                    if ax_check.get("ok").and_then(Value::as_bool) != Some(true) {
                        return Err(ScError::ValueError(
                            "index axis travel unresolved".to_string(),
                        ));
                    }
                }

                let mut transition: Option<JsonMap<String, Value>> = None;
                if let Some(ref prev_stream) = last_stream {
                    let end_pt = prev_stream
                        .events
                        .iter()
                        .rev()
                        .find_map(|e| e.end.clone())
                        .or_else(|| prev_stream.initial_position.clone())
                        .ok_or_else(|| {
                            ScError::ValueError("previous stream missing position".to_string())
                        })?;
                    let cur_init = stream.initial_position.clone().ok_or_else(|| {
                        ScError::ValueError("stream missing initial_position".to_string())
                    })?;
                    let manual_boundary = task
                        .get("transition")
                        .and_then(Value::as_object)
                        .is_some_and(|tr| val_is_truthy(tr.get("manual_stage_boundary")));
                    let prev_last_tool = prev_stream
                        .events
                        .last()
                        .and_then(|e| e.tool_id.as_deref())
                        .unwrap_or("");
                    let same = prev_last_tool == tool.tool_id
                        && last_setup.as_deref() == Some(sid)
                        && end_pt.frame_id == cur_init.frame_id
                        && !manual_boundary;
                    if same && end_pt != cur_init {
                        if let Some(template) =
                            stream.events.iter().find(|e| e.end.is_some()).cloned()
                        {
                            let mut bridge = template;
                            bridge.event_id = format!("{oid}:approach");
                            bridge.kind = "rapid".to_string();
                            bridge.start = Some(end_pt.clone());
                            bridge.end = Some(cur_init);
                            bridge.synchronization = None;
                            stream.events.insert(0, bridge);
                            stream.initial_position = Some(end_pt.clone());
                            stream.seal()?;
                            initial.position = end_pt;
                        }
                    } else if !same && !plan_only {
                        #[cfg(feature = "full-3d-sim")]
                        {
                            let declaration = task
                                .get("transition")
                                .and_then(Value::as_object)
                                .cloned()
                                .unwrap_or_default();
                            let enc_spec = declaration
                                .get("tool_exchange_enclosure")
                                .and_then(Value::as_object)
                                .cloned()
                                .unwrap_or_default();
                            let (enclosure, enc_kind) = _initial_stock(&enc_spec)?;
                            if enc_kind != "brep_3d" {
                                return Err(ScError::ValueError(
                                    "3D tool exchange envelope required".to_string(),
                                ));
                            }
                            let mut grip: Option<TopoDS_Shape> = None;
                            if let Some(grip_spec) =
                                setup.get("grip_region").and_then(Value::as_object)
                            {
                                let (mut g_shape, g_kind) = _initial_stock(grip_spec)?;
                                if g_kind == "rz_brep" {
                                    g_shape = revolve_section(&g_shape, origin, axis, radial)?;
                                }
                                grip = Some(g_shape);
                            }
                            let mut obstacles: Vec<TopoDS_Shape> =
                                Vec::with_capacity(fixtures.len());
                            for f in &fixtures {
                                if representation == "rz_brep" {
                                    obstacles.push(revolve_section(f, origin, axis, radial)?);
                                } else {
                                    obstacles.push(f.clone());
                                }
                            }
                            let tr = verify_manual_transition(
                                &current,
                                &store,
                                prev_stream,
                                &stream,
                                &tools,
                                &declaration,
                                &enclosure,
                                &obstacles,
                                Some((origin, axis, radial)),
                                Some(&tool_axes),
                                grip.as_ref(),
                                None,
                            );
                            if tr.get("ok").and_then(Value::as_bool) != Some(true) {
                                if let Some(iss_arr) = tr.get("issues").and_then(Value::as_array) {
                                    loop_issues.extend(iss_arr.iter().cloned());
                                }
                                return Ok(false);
                            }
                            if let Some(ref prev_oid) = previous {
                                transition_records
                                    .insert((prev_oid.clone(), oid.clone()), tr.clone());
                            }
                            transition = Some(tr);
                        }
                    }
                }

                if plan_only {
                    let mut pm = JsonMap::new();
                    pm.insert("operation_id".to_string(), Value::String(oid.clone()));
                    pm.insert("task_index".to_string(), Value::from(index as i64));
                    pm.insert(
                        "stream".to_string(),
                        serde_json::to_value(&stream)
                            .map_err(|e| ScError::RuntimeError(e.to_string()))?,
                    );
                    planned_motions.push(Value::Object(pm));
                    previous = Some(oid);
                    last_setup = Some(sid.to_string());
                    last_stream = Some(stream);
                    return Ok(true);
                }

                #[cfg(not(feature = "full-3d-sim"))]
                {
                    let _ = (&fixtures, &backend, &thread_nc, &initial, &transition);
                    unreachable!("non-plan_only execution rejected at entry when full-3d-sim is disabled")
                }

                #[cfg(feature = "full-3d-sim")]
                {
                let node = OperationNode {
                    operation_id: oid.clone(),
                    strategy_id: strategy.to_string(),
                    stage_id: "common".to_string(),
                    requirement_ids: vec!["complete_geometry".to_string()],
                    prerequisites: previous.clone().into_iter().collect(),
                    setup_ids: vec![sid.to_string()],
                    tool_refs: vec![tool.tool_id.clone()],
                    stock_before_id: Some(current.stock_id.clone()),
                    stock_after_id: None,
                    status: "candidate".to_string(),
                    branch_id: "selected".to_string(),
                    evidence_ids: Vec::new(),
                    source_path: String::new(),
                };
                if let Some(cb) = progress.as_deref_mut() {
                    cb(&format!("Operation: {oid}"));
                }
                let before = current.clone();
                let mut op_fixtures_owned = fixtures;
                if val_is_truthy(task.get("tailstock_engaged")) {
                    if let Some(ref c_shape) = centre {
                        op_fixtures_owned.push(c_shape.clone());
                    }
                }
                let op_fixture_refs: Vec<&TopoDS_Shape> = op_fixtures_owned.iter().collect();

                let exec_backend = |s: &MotionStream,
                                    st: &TopoDS_Shape,
                                    t: &IndexMap<String, ToolContract>,
                                    p: Option<&TopoDS_Shape>,
                                    f: &[&TopoDS_Shape]| {
                    backend.run(s, st, t, p, f, origin, axis, radial)
                };
                let result = execute_operation(
                    &mut job,
                    &node,
                    &stream,
                    &store,
                    protected.as_ref(),
                    &op_fixture_refs,
                    Some(&exec_backend),
                    transition.as_ref(),
                )?;
                execution_records.insert(oid.clone(), result.record.clone());
                if !result.ok {
                    if let Some(iss_arr) = result.record.get("issues").and_then(Value::as_array) {
                        loop_issues.extend(iss_arr.iter().cloned());
                    }
                    return Ok(false);
                }
                current = result
                    .stock
                    .ok_or_else(|| ScError::RuntimeError("missing output stock".to_string()))?;
                previous = Some(oid.clone());
                last_setup = Some(sid.to_string());
                let chk = save_checkpoint(&job, &store, &execution_records)?;
                output.insert("checkpoint".to_string(), Value::String(chk));
                if let Some(sep_obj) = result.record.get("separation").and_then(Value::as_object) {
                    let mut sep_rec = sep_obj.clone();
                    sep_rec.insert(
                        "stock_sha256".to_string(),
                        current
                            .identity_sha256
                            .clone()
                            .map(Value::String)
                            .unwrap_or(Value::Null),
                    );
                    sep_rec.insert("operation_id".to_string(), Value::String(oid.clone()));
                    sep_rec.insert(
                        "record_sha256".to_string(),
                        Value::String(identity(&Value::Object(result.record.clone()))),
                    );
                    separation = Some(sep_rec);
                }

                if emit_nc {
                    let nc = if matches!(strategy, "g76" | "tapping") {
                        thread_nc.unwrap_or_default()
                    } else {
                        let t_init = to_teaching_initial(&initial);
                        post_motion(&stream, &t_init)?
                    };
                    let compare_fn =
                        |a: &TopoDS_Shape, b: &TopoDS_Shape| -> ScResult<JsonMap<String, Value>> {
                            let (a_s, b_s) = if representation == "rz_brep" {
                                (
                                    revolve_section(a, origin, axis, radial)?,
                                    revolve_section(b, origin, axis, radial)?,
                                )
                            } else {
                                (a.clone(), b.clone())
                            };
                            let check = compare_solids(Some(&a_s), Some(&b_s), None);
                            let mut d = check.to_dict();
                            d.insert("ok".to_string(), Value::from(check.status == "ok"));
                            Ok(d)
                        };
                    let mut proof_report: JsonMap<String, Value>;
                    let proof_shape: Option<TopoDS_Shape>;
                    if nc_chain_ok {
                        let planned_sh = store.get(&current)?;
                        let prot_sh = protected.as_ref().unwrap_or(&planned_sh);
                        let nc_ver = verify_nc_stock(
                            &nc,
                            &initial,
                            &stream,
                            &nc_carry,
                            &planned_sh,
                            prot_sh,
                            |s, st, t, p, f| {
                                let out = backend.run(s, st, t, p, f, origin, axis, radial)?;
                                let sh = out.shape.unwrap_or_else(|| st.clone());
                                Ok((out.report, sh))
                            },
                            &tools,
                            compare_fn,
                            &op_fixture_refs,
                            false,
                            true,
                        );
                        proof_report = nc_ver.report;
                        proof_shape = nc_ver.stock_shape;
                    } else {
                        proof_report = JsonMap::new();
                        proof_report.insert("ok".to_string(), Value::from(false));
                        proof_report.insert(
                            "status".to_string(),
                            Value::String("not_evaluated".to_string()),
                        );
                        let mut iss = JsonMap::new();
                        iss.insert(
                            "code".to_string(),
                            Value::String("nc_stock_predecessor_unverified".to_string()),
                        );
                        proof_report
                            .insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                        proof_shape = None;
                    }
                    if proof_report.get("ok").and_then(Value::as_bool) == Some(true) {
                        if let Some(sh) = proof_shape {
                            nc_carry = sh;
                        }
                        let nc_ref = nc_store.put(
                            Some(&nc_carry),
                            &format!("{oid}:nc-stock"),
                            representation,
                            &frame_id,
                            Some(&oid),
                            "primary",
                        )?;
                        proof_report.insert(
                            "nc_stock_sha256".to_string(),
                            nc_ref
                                .identity_sha256
                                .map(Value::String)
                                .unwrap_or(Value::Null),
                        );
                    } else {
                        nc_chain_ok = false;
                    }
                    nc_verifications.push(Value::Object(proof_report.clone()));
                    let final_pos = stream
                        .events
                        .iter()
                        .rev()
                        .find_map(|e| e.end.clone())
                        .or_else(|| stream.initial_position.clone());
                    let mut stage = JsonMap::new();
                    stage.insert("stage_id".to_string(), Value::String(oid.clone()));
                    stage.insert(
                        "setup_id".to_string(),
                        last_setup.clone().map(Value::String).unwrap_or(Value::Null),
                    );
                    stage.insert(
                        "stock_before_sha256".to_string(),
                        before
                            .identity_sha256
                            .map(Value::String)
                            .unwrap_or(Value::Null),
                    );
                    stage.insert(
                        "stock_after_sha256".to_string(),
                        current
                            .identity_sha256
                            .clone()
                            .map(Value::String)
                            .unwrap_or(Value::Null),
                    );
                    stage.insert("nc".to_string(), Value::String(nc));
                    stage.insert("nc_verification".to_string(), Value::Object(proof_report));
                    stage.insert(
                        "transition".to_string(),
                        transition.map(Value::Object).unwrap_or(Value::Null),
                    );
                    stage.insert(
                        "initial_position".to_string(),
                        serde_json::to_value(&stream.initial_position)
                            .map_err(|e| ScError::RuntimeError(e.to_string()))?,
                    );
                    stage.insert(
                        "final_position".to_string(),
                        serde_json::to_value(&final_pos)
                            .map_err(|e| ScError::RuntimeError(e.to_string()))?,
                    );
                    stage.insert("tool_id".to_string(), Value::String(tool.tool_id.clone()));
                    stage.insert(
                        "motion_sha256".to_string(),
                        Value::String(stream.content_sha256.clone()),
                    );
                    stage.insert(
                        "source_dialect".to_string(),
                        Value::String(initial.dialect.clone()),
                    );
                    stages.push(stage);
                }
                last_stream = Some(stream);
                Ok(true)
                }
            })();
            match step_res {
                Ok(true) => {}
                Ok(false) => break,
                Err(e) => {
                    loop_err = Some(e);
                    break;
                }
            }
        }

        let exec_rec_obj: JsonMap<String, Value> = execution_records
            .iter()
            .map(|(k, v)| (k.clone(), Value::Object(v.clone())))
            .collect();
        output.insert("execution_records".to_string(), Value::Object(exec_rec_obj));
        output.insert(
            "nc_verification".to_string(),
            Value::Array(nc_verifications.clone()),
        );
        if !loop_issues.is_empty() {
            if let Some(Value::Array(ref mut arr)) = output.get_mut("issues") {
                arr.extend(loop_issues);
            }
        }
        if let Some(err) = loop_err {
            job_holder = Some(job);
            return Err(err);
        }

        if plan_only {
            output.insert("planned_motions".to_string(), Value::Array(planned_motions));
            output.insert(
                "analysis_state".to_string(),
                Value::String("planned".to_string()),
            );
            output.insert(
                "output_class".to_string(),
                Value::String("planned_motion_unverified".to_string()),
            );
            job_holder = Some(job);
            return Ok(Some(output.clone()));
        }

        #[cfg(not(feature = "full-3d-sim"))]
        {
            let _ = (
                &stages,
                &transition_records,
                &separation,
                &corner_features_opt,
                &emit_nc,
                &resources,
                &compared_zones,
            );
            unreachable!("non-plan_only execution rejected at entry when full-3d-sim is disabled")
        }

        #[cfg(feature = "full-3d-sim")]
        {
        if let Some(cb) = progress.as_deref_mut() {
            cb("Common CAM: comparing actual final stock against original STEP");
        }
        let route_str = request
            .get("route")
            .and_then(Value::as_str)
            .unwrap_or("unknown");
        let check = verify_complete_part(
            &mut job,
            geometry,
            &store,
            &execution_records,
            Some(&transition_records),
            route_str,
            separation.as_ref(),
            &compared_zones,
            &corner_specs,
            Some(&corner_options),
            corner_features_opt,
        )?;
        output.insert(
            "separation".to_string(),
            separation.map(Value::Object).unwrap_or(Value::Null),
        );
        output.insert(
            "whole_part_verification".to_string(),
            Value::Object(check.clone()),
        );
        let teaching_prog = if emit_nc {
            Some(assemble_stages(&stages, &check))
        } else {
            None
        };
        output.insert(
            "teaching_program".to_string(),
            teaching_prog
                .clone()
                .map(Value::Object)
                .unwrap_or(Value::Null),
        );
        let res_val =
            serde_json::to_value(&resources).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        job.bindings
            .insert("resources".to_string(), identity(&res_val));
        let mut job_val = job.to_dict()?;
        if let Some(m) = job_val.as_object_mut() {
            m.insert(
                "assessment".to_string(),
                Value::Object(assess_completion(&job)),
            );
        }
        output.insert("manufacturing_job".to_string(), job_val);

        let tp_ok = teaching_prog
            .as_ref()
            .and_then(|tp| tp.get("ok"))
            .and_then(Value::as_bool)
            .unwrap_or(false);
        let issues_empty = output
            .get("issues")
            .and_then(Value::as_array)
            .is_some_and(Vec::is_empty);
        let mut eligible = emit_nc && tp_ok && issues_empty;

        if eligible {
            let eid = "whole_part:independent_nc";
            if request.get("route").and_then(Value::as_str) == Some("precut")
                && representation != "rz_brep"
            {
                let solids = unique_solids(&nc_carry)?;
                let (kept, chips) = _precut_chips(&solids, geometry)?;
                if !chips.is_empty() && kept.len() == 1 {
                    nc_carry = kept.into_iter().next().unwrap();
                }
            }
            let final_check: JsonMap<String, Value> =
                if !compared_zones.is_empty() || !corner_specs.is_empty() {
                    let final_stock = if representation == "rz_brep" {
                        revolve_section(&nc_carry, origin, axis, radial)?
                    } else {
                        nc_carry.clone()
                    };
                    let final_comparison = compare_corner_deviations(
                        geometry,
                        &final_stock,
                        &corner_specs,
                        &tools,
                        &compared_zones,
                        origin,
                        axis,
                        radial,
                    )?;
                    let mut d = final_comparison.to_dict();
                    d.insert(
                        "ok".to_string(),
                        Value::from(final_comparison.status == "ok"),
                    );
                    d
                } else {
                    let tgt = target
                        .as_ref()
                        .ok_or_else(|| ScError::ValueError("missing target".to_string()))?;
                    let (a_s, b_s) = if representation == "rz_brep" {
                        (
                            revolve_section(tgt, origin, axis, radial)?,
                            revolve_section(&nc_carry, origin, axis, radial)?,
                        )
                    } else {
                        (tgt.clone(), nc_carry.clone())
                    };
                    let cmp = compare_solids(Some(&a_s), Some(&b_s), None);
                    let mut d = cmp.to_dict();
                    d.insert("ok".to_string(), Value::from(cmp.status == "ok"));
                    d
                };
            let mut proof = JsonMap::new();
            proof.insert("ok".to_string(), Value::from(true));
            proof.insert(
                "stage_checks".to_string(),
                Value::Array(nc_verifications.clone()),
            );
            proof.insert(
                "nc_final_vs_original".to_string(),
                Value::Object(final_check.clone()),
            );
            if final_check.get("ok").and_then(Value::as_bool) != Some(true) {
                eligible = false;
                if let Some(Value::Array(ref mut arr)) = output.get_mut("issues") {
                    let mut iss = JsonMap::new();
                    iss.insert(
                        "code".to_string(),
                        Value::String("independent_nc_whole_part_failed".to_string()),
                    );
                    arr.push(Value::Object(iss));
                }
            } else {
                let mut wp_ev = check.clone();
                wp_ev.insert(
                    "independent_nc_final".to_string(),
                    Value::Object(final_check),
                );
                let assembled = assemble_stages(&stages, &wp_ev);
                output.insert("teaching_program".to_string(), Value::Object(assembled));
                let proof_id = identity(&Value::Object(proof));
                let nc_list: Vec<Value> = stages
                    .iter()
                    .map(|s| s.get("nc").cloned().unwrap_or(Value::Null))
                    .collect();
                let nc_id = identity(&Value::Array(nc_list));
                job.bindings
                    .insert(format!("record:{eid}"), proof_id.clone());
                job.bindings.insert(format!("nc:{eid}"), nc_id);
                let mut ev_bindings = IndexMap::new();
                for k in [
                    "target".to_string(),
                    "policy".to_string(),
                    "verifier".to_string(),
                    "whole_part:final".to_string(),
                    format!("record:{eid}"),
                    format!("nc:{eid}"),
                ] {
                    if let Some(v) = job.bindings.get(&k) {
                        ev_bindings.insert(k, v.clone());
                    }
                }
                let req_ids: Vec<String> = job
                    .requirements
                    .iter()
                    .map(|r| r.requirement_id.clone())
                    .collect();
                job.evidence.push(VerificationEvidence {
                    evidence_id: eid.to_string(),
                    kind: "nc_agreement".to_string(),
                    scope: "whole_part".to_string(),
                    scope_id: "final".to_string(),
                    status: "passed".to_string(),
                    bindings: ev_bindings,
                    requirement_ids: req_ids,
                    operation_ids: job.selected_sequence.clone(),
                    source_path: "general_pipeline.independent_nc".to_string(),
                    source_record_sha256: proof_id,
                    basis: "NC-only interpretation and independent initial-stock replay"
                        .to_string(),
                });
                let mut jd = job.to_dict()?;
                if let Some(m) = jd.as_object_mut() {
                    m.insert(
                        "assessment".to_string(),
                        Value::Object(assess_completion(&job)),
                    );
                }
                output.insert("manufacturing_job".to_string(), jd);
            }
            if !eligible {
                if let Some(Value::Object(ref mut tp)) = output.get_mut("teaching_program") {
                    tp.insert("ok".to_string(), Value::from(false));
                    tp.insert("teaching_nc_eligible".to_string(), Value::from(false));
                    tp.insert("stages".to_string(), Value::Array(Vec::new()));
                }
            }
        }

        output.insert(
            "analysis_state".to_string(),
            Value::String(if eligible { "ready" } else { "partial" }.to_string()),
        );
        output.insert(
            "output_class".to_string(),
            Value::String(
                if eligible {
                    "teaching_nc_preview"
                } else {
                    "blocked"
                }
                .to_string(),
            ),
        );
        output.insert("teaching_nc_eligible".to_string(), Value::from(eligible));
        let gcode = if eligible && stages.len() == 1 {
            stages[0].get("nc").cloned().unwrap_or(Value::Null)
        } else {
            Value::Null
        };
        output.insert("gcode".to_string(), gcode);
        if eligible {
            if let Some(Value::Object(ref tp)) = output.get("teaching_program") {
                let files = persist_program(tp, directory.join("teaching-program"))?;
                output.insert(
                    "program_files".to_string(),
                    Value::Array(files.into_iter().map(Value::Object).collect()),
                );
            }
        }
        job_holder = Some(job);
        Ok(None)
        }
    })();

    match body_res {
        Ok(Some(early)) => Ok(early),
        Ok(None) => Ok(output),
        Err(exc) => {
            if let Some(Value::Array(ref mut arr)) = output.get_mut("issues") {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::String("common_route_unresolved".to_string()),
                );
                iss.insert(
                    "detail".to_string(),
                    Value::String(exc.message().to_string()),
                );
                arr.push(Value::Object(iss));
            }
            if let Some(ref job) = job_holder {
                if let Ok(mut jd) = job.to_dict() {
                    if let Some(m) = jd.as_object_mut() {
                        m.insert(
                            "assessment".to_string(),
                            Value::Object(assess_completion(job)),
                        );
                    }
                    output.insert("manufacturing_job".to_string(), jd);
                }
            }
            Ok(output)
        }
    }
}

/// Python `==` of JSON values: an int equals a float of the same value (6 == 6.0).
fn py_json_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(na), Value::Number(nb)) => match (na.as_f64(), nb.as_f64()) {
            (Some(fa), Some(fb)) => fa == fb,
            _ => na == nb,
        },
        (Value::Array(aa), Value::Array(bb)) => {
            aa.len() == bb.len() && aa.iter().zip(bb.iter()).all(|(x, y)| py_json_eq(x, y))
        }
        (Value::Object(ma), Value::Object(mb)) => {
            ma.len() == mb.len()
                && ma
                    .iter()
                    .all(|(k, va)| mb.get(k).is_some_and(|vb| py_json_eq(va, vb)))
        }
        _ => a == b,
    }
}

/// Python `==` of two lists of dicts (see `py_json_eq`).
fn py_maps_eq(a: &[JsonMap<String, Value>], b: &[JsonMap<String, Value>]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b.iter())
            .all(|(x, y)| py_json_eq(&Value::Object(x.clone()), &Value::Object(y.clone())))
}

/// Adjust endpoints of a non-arc profile or boring operation that meet a concave arc fillet
/// accepted with a larger standard insert nose radius (`concave_fillet_feature_id` in
/// `corner_specs`). Without this adjustment, the adjacent profile/wall pass runs all the way
/// to the smaller modelled fillet's tangent point and gouges the opposite wall across the fillet.
fn apply_accepted_concave_fillet_ends(
    points: &mut [(f64, f64)],
    side: &str,
    tool: &ToolContract,
    corner_specs: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    conservative_open_ends: bool,
    concave_neighbours: &mut Option<(Option<(f64, f64)>, Option<(f64, f64)>)>,
) -> ScResult<()> {
    if points.len() < 2 || corner_specs.is_empty() {
        return Ok(());
    }
    let unit = |a: (f64, f64), b: (f64, f64)| -> Option<(f64, f64)> {
        let dz = b.0 - a.0;
        let dr = b.1 - a.1;
        let len = sc_py::py_hypot(dz, dr);
        if len <= 1e-9 {
            None
        } else {
            Some((dz / len, dr / len))
        }
    };
    let last_idx = points.len() - 1;
    let mut tool_min_cache: Option<(Option<f64>, Vec<(f64, f64)>, f64)> = None;
    let mut tool_support = |normal: (f64, f64)| -> ScResult<f64> {
        if tool_min_cache.is_none() {
            let polygon = cutting_polygon(tool)?;
            let circular_radius = circular_nose_radius(tool)?;
            let rounded = rounded_insert_geometry(tool)?;
            let support: Vec<(f64, f64)> = match &rounded {
                Some((core, _)) => core.clone(),
                None => polygon,
            };
            let offset_radius = rounded.as_ref().map(|(_, r)| *r).unwrap_or(0.0);
            tool_min_cache = Some((circular_radius, support, offset_radius));
        }
        let (circular_radius, support, offset_radius) = tool_min_cache.as_ref().unwrap();
        let min_val = if let Some(cr) = circular_radius {
            -*cr
        } else {
            support
                .iter()
                .map(|p| normal.0 * p.0 + normal.1 * p.1)
                .fold(f64::INFINITY, f64::min)
                - *offset_radius
        };
        Ok(-min_val)
    };

    let (mut before_nbr, mut after_nbr) = concave_neighbours.unwrap_or((None, None));
    let mut changed_nbr = false;

    for spec in corner_specs {
        let Some(cfid) = spec
            .get("concave_fillet_feature_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        else {
            continue;
        };
        let arc_side = features
            .iter()
            .find(|f| f.get("feature_id").and_then(Value::as_str) == Some(cfid))
            .and_then(|f| f.get("side"))
            .and_then(Value::as_str);
        if side != "radial_wall" && arc_side.is_some_and(|s| s != side) {
            continue;
        }
        let spec_pts = points_zr(spec);
        if spec_pts.len() != 3 {
            continue;
        }
        let (p0, corner, p1) = (spec_pts[0], spec_pts[1], spec_pts[2]);
        let (Some(d0), Some(d1)) = (unit(p0, corner), unit(corner, p1)) else {
            continue;
        };
        let region_pts: Vec<(f64, f64)> = spec
            .get("region_polygon_zr")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| pair_f64(Some(p)).ok())
                    .collect()
            })
            .unwrap_or_default();
        let foot0 = region_pts.get(1).copied();
        let foot1 = region_pts.get(3).copied();

        if matches!(side, "od" | "id") {
            if conservative_open_ends {
                continue;
            }
            if before_nbr.is_none() && dist2(points[0], p1) < 1e-5 {
                if let Some(seg0) = unit(points[0], points[1]) {
                    if seg0.0 * d1.0 + seg0.1 * d1.1 > 1.0 - 1e-4 {
                        points[0] = corner;
                        before_nbr = Some(p0);
                        changed_nbr = true;
                    }
                }
            }
            if after_nbr.is_none() && dist2(points[last_idx], p0) < 1e-5 {
                if let Some(seg1) = unit(points[last_idx - 1], points[last_idx]) {
                    if seg1.0 * d0.0 + seg1.1 * d0.1 > 1.0 - 1e-4 {
                        points[last_idx] = corner;
                        after_nbr = Some(p1);
                        changed_nbr = true;
                    }
                }
            }
        } else if side == "radial_wall" {
            // A standalone radial_wall pass does not support concave_neighbours_zr; shift its
            // corner-adjacent radial endpoint to the tangent foot of the larger nose radius so
            // the insert does not dip into the adjacent cylinder/cone across the concave fillet.
            if dist2(points[0], p1) < 1e-5 {
                if let Some(seg0) = unit(points[0], points[1]) {
                    if seg0.0 * d1.0 + seg0.1 * d1.1 > 1.0 - 1e-4 && d1.1.abs() > 0.999 {
                        let n_wall = (d1.1, -d1.0);
                        let n_adj = (d0.1, -d0.0);
                        if n_adj.1.abs() > 1e-9 {
                            let h_wall = tool_support(n_wall)?;
                            let h_adj = tool_support(n_adj)?;
                            let r_tool =
                                corner.1 + (h_adj - n_adj.0 * n_wall.0 * h_wall) / n_adj.1;
                            let dir_r = d1.1.signum();
                            let mut r_new = r_tool;
                            if let Some(f1) = foot1 {
                                if dir_r * (f1.1 - r_new) > 0.0 {
                                    r_new = f1.1;
                                }
                            }
                            if dir_r * (r_new - points[0].1) > 1e-9
                                && dir_r * (points[1].1 - r_new) > 1e-6
                            {
                                points[0] = (points[0].0, r_new);
                            }
                        }
                    }
                }
            }
            if dist2(points[last_idx], p0) < 1e-5 {
                if let Some(seg1) = unit(points[last_idx - 1], points[last_idx]) {
                    if seg1.0 * d0.0 + seg1.1 * d0.1 > 1.0 - 1e-4 && d0.1.abs() > 0.999 {
                        let n_wall = (d0.1, -d0.0);
                        let n_adj = (d1.1, -d1.0);
                        if n_adj.1.abs() > 1e-9 {
                            let h_wall = tool_support(n_wall)?;
                            let h_adj = tool_support(n_adj)?;
                            let r_tool =
                                corner.1 + (h_adj - n_adj.0 * n_wall.0 * h_wall) / n_adj.1;
                            let dir_r = d0.1.signum();
                            let mut r_new = r_tool;
                            if let Some(f0) = foot0 {
                                if dir_r * (r_new - f0.1) > 0.0 {
                                    r_new = f0.1;
                                }
                            }
                            if dir_r * (points[last_idx].1 - r_new) > 1e-9
                                && dir_r * (r_new - points[last_idx - 1].1) > 1e-6
                            {
                                points[last_idx] = (points[last_idx].0, r_new);
                            }
                        }
                    }
                }
            }
        }
    }

    if changed_nbr {
        *concave_neighbours = Some((before_nbr, after_nbr));
    }
    Ok(())
}

#[cfg(test)]
mod accepted_concave_fillet_end_tests {
    use super::*;
    use crate::iso_tooling::nominal_tool_geometry;
    use crate::resource_adapters::adapt_tool;

    fn vbmt_r04_tool() -> ToolContract {
        let mut row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "od_finish_vbmt",
            "role": "od_finish",
            "holder_sku": "SVUBR-2525M-16",
            "insert_code": "VBMT160404",
            "insert_grade": "carbide",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose",
            "maximum_doc": 1.0
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        if let Some(core) = nom.get("rounded_insert_core_zr_mm").cloned() {
            row.insert("rounded_insert_core_zr_mm".to_string(), core);
        }
        row.insert(
            "reference_point".to_string(),
            Value::String("nose_centre".to_string()),
        );
        adapt_tool(&row, "test", "iso_nominal", None, None)
    }

    fn ccmt_r04_bore_tool() -> ToolContract {
        let mut row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": "bore_ccmt06_d12",
            "role": "bore",
            "holder_sku": "S12M-SCLCR-06",
            "insert_code": "CCMT060204",
            "insert_grade": "carbide",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose",
            "maximum_doc": 1.5
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        if let Some(core) = nom.get("rounded_insert_core_zr_mm").cloned() {
            row.insert("rounded_insert_core_zr_mm".to_string(), core);
        }
        row.insert(
            "reference_point".to_string(),
            Value::String("nose_centre".to_string()),
        );
        adapt_tool(&row, "test", "iso_nominal", None, None)
    }

    #[test]
    fn od_back_taper_cylinder_and_shoulder_stop_at_accepted_r04_fillet_tangents() {
        let tool = vbmt_r04_tool();
        let s2 = std::f64::consts::SQRT_2;
        let t2 = 0.2 * (s2 - 1.0); // 0.2 * tan(22.5 deg) = 0.082843
        let p0_10 = (-6.0 + t2 / s2, 6.0 + t2 / s2);
        let corner_10 = (-6.0, 6.0);
        let p1_10 = (-6.0 - t2, 6.0);
        let t4 = 0.4 * (s2 - 1.0); // 0.4 * tan(22.5 deg) = 0.165685
        let foot0_10 = (-6.0 + t4 / s2, 6.0 + t4 / s2);
        let foot1_10 = (-6.0 - t4, 6.0);

        let p0_08 = (-44.8, 6.0);
        let corner_08 = (-45.0, 6.0);
        let p1_08 = (-45.0, 6.2);
        let foot0_08 = (-44.6, 6.0);
        let foot1_08 = (-45.0, 6.4);

        let specs: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({
                "concave_fillet_feature_id": "arc_10",
                "points_zr": [[p0_10.0, p0_10.1], [corner_10.0, corner_10.1], [p1_10.0, p1_10.1]],
                "region_polygon_zr": [[corner_10.0, corner_10.1], [foot0_10.0, foot0_10.1], [-6.0 - t4, 6.4], [foot1_10.0, foot1_10.1]],
                "radius_mm": 0.4
            }))
            .unwrap(),
            serde_json::from_value(serde_json::json!({
                "concave_fillet_feature_id": "arc_08",
                "points_zr": [[p0_08.0, p0_08.1], [corner_08.0, corner_08.1], [p1_08.0, p1_08.1]],
                "region_polygon_zr": [[corner_08.0, corner_08.1], [foot0_08.0, foot0_08.1], [-44.6, 6.4], [foot1_08.0, foot1_08.1]],
                "radius_mm": 0.4
            }))
            .unwrap(),
        ];
        let feats: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({"feature_id": "arc_10", "side": "od"})).unwrap(),
            serde_json::from_value(serde_json::json!({"feature_id": "arc_08", "side": "od"})).unwrap(),
        ];

        // 1. Back-taper contour ending at p0_10 extends to virtual sharp corner with after_nbr = p1_10.
        let mut taper_pts = vec![(-3.0, 9.0), p0_10];
        let mut taper_nbr = None;
        apply_accepted_concave_fillet_ends(
            &mut taper_pts,
            "od",
            &tool,
            &specs,
            &feats,
            false,
            &mut taper_nbr,
        )
        .unwrap();
        assert!(dist2(taper_pts[1], corner_10) < 1e-9);
        assert_eq!(taper_nbr, Some((None, Some(p1_10))));

        // 2. Neck cylinder between both accepted fillets gets both before_nbr and after_nbr.
        let mut cyl_pts = vec![p1_10, p0_08];
        let mut cyl_nbr = None;
        apply_accepted_concave_fillet_ends(
            &mut cyl_pts,
            "od",
            &tool,
            &specs,
            &feats,
            false,
            &mut cyl_nbr,
        )
        .unwrap();
        assert!(dist2(cyl_pts[0], corner_10) < 1e-9);
        assert!(dist2(cyl_pts[1], corner_08) < 1e-9);
        assert_eq!(cyl_nbr, Some((Some(p0_10), Some(p1_08))));

        // 3. Radial shoulder starting at (-45.0, 6.2) shifts start radius to 6.4 mm.
        let mut wall_pts = vec![p1_08, (-45.0, 15.0)];
        let mut wall_nbr = None;
        apply_accepted_concave_fillet_ends(
            &mut wall_pts,
            "radial_wall",
            &tool,
            &specs,
            &feats,
            false,
            &mut wall_nbr,
        )
        .unwrap();
        assert!((wall_pts[0].0 - (-45.0)).abs() < 1e-9);
        assert!((wall_pts[0].1 - 6.4).abs() < 1e-6, "got {:?}", wall_pts[0]);
        assert!(wall_nbr.is_none());
    }

    #[test]
    fn id_bore_and_floor_stop_at_accepted_r04_fillet_tangents() {
        let bar = ccmt_r04_bore_tool();
        let specs: Vec<JsonMap<String, Value>> = vec![serde_json::from_value(serde_json::json!({
            "concave_fillet_feature_id": "id_arc",
            "points_zr": [[-10.0, 9.8], [-10.0, 10.0], [-9.8, 10.0]],
            "region_polygon_zr": [[-10.0, 10.0], [-10.0, 9.6], [-9.6, 9.6], [-9.6, 10.0]],
            "radius_mm": 0.4
        }))
        .unwrap()];
        let feats: Vec<JsonMap<String, Value>> = vec![
            serde_json::from_value(serde_json::json!({"feature_id": "id_arc", "side": "id"})).unwrap(),
        ];

        // 1. Bore cylinder starting at (-9.8, 10.0) extends to (-10.0, 10.0) with before_nbr = (-10.0, 9.8).
        let mut bore_pts = vec![(-9.8, 10.0), (0.0, 10.0)];
        let mut bore_nbr = None;
        apply_accepted_concave_fillet_ends(
            &mut bore_pts,
            "id",
            &bar,
            &specs,
            &feats,
            false,
            &mut bore_nbr,
        )
        .unwrap();
        assert!(dist2(bore_pts[0], (-10.0, 10.0)) < 1e-9);
        assert_eq!(bore_nbr, Some((Some((-10.0, 9.8)), None)));

        // 2. Bore floor radial_wall ending at (-10.0, 9.8) shifts inward to (-10.0, 9.6).
        let mut floor_pts = vec![(-10.0, 0.0), (-10.0, 9.8)];
        let mut floor_nbr = None;
        apply_accepted_concave_fillet_ends(
            &mut floor_pts,
            "radial_wall",
            &bar,
            &specs,
            &feats,
            false,
            &mut floor_nbr,
        )
        .unwrap();
        assert!((floor_pts[1].0 - (-10.0)).abs() < 1e-9);
        assert!((floor_pts[1].1 - 9.6).abs() < 1e-6, "got {:?}", floor_pts[1]);
        assert!(floor_nbr.is_none());
    }
}
