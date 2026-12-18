//! Dispatch common motion over qualified stock representations, without target removal.
//! Ported 1:1 from `lathe_cam/stock_backend.py`.

use std::path::PathBuf;
use std::sync::{Arc, OnceLock};

use d2cnc_classifier::models::{OpaqueShape, StepGeometry};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepTools::breptools;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sum_f64, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_contracts::StockRef;
use crate::cam_resources::{identity, MotionStream, ToolContract};
use crate::geometry_service::compare_solids;
use crate::material_regions::{
    extract_section_loops, revolve_section, validate_region_reconstruction,
};
use crate::meridian_replay::SOLID_BALANCE_RELATIVE;
use crate::milling_sweep::{replay as mill_replay, volume};
use crate::region_replay::{is_g76_approximation, replay as rz_replay, replay_revolved};
use crate::stock_artifacts::StockArtifacts;
use crate::turning_solid_replay;
use crate::volume_check::{boolean_op, measure_volume, unique_solids, ACCEPTANCE_MM3};

#[derive(Clone, Copy, Debug)]
pub struct SpindleBasis {
    pub origin: (f64, f64, f64),
    pub axis: (f64, f64, f64),
    pub radial: (f64, f64, f64),
}

pub struct StockMotionResult {
    pub report: JsonMap<String, Value>,
    pub shape: TopoDS_Shape,
}

/// Optional helical-replay dispatch hook wired by `helical_replay::replay`.
pub type HelicalReplayFn = fn(
    &MotionStream,
    &TopoDS_Shape,
    &IndexMap<String, ToolContract>,
    Option<&TopoDS_Shape>,
    &[&TopoDS_Shape],
) -> StockMotionResult;

static HELICAL_REPLAY: OnceLock<HelicalReplayFn> = OnceLock::new();

pub fn register_helical_replay(func: HelicalReplayFn) {
    let _ = HELICAL_REPLAY.set(func);
}

fn unresolved_motion(shape: TopoDS_Shape, code: &str, status: &str) -> StockMotionResult {
    let mut issue = JsonMap::new();
    issue.insert("code".to_string(), Value::String(code.to_string()));
    let mut report = JsonMap::new();
    report.insert("ok".to_string(), Value::Bool(false));
    report.insert("status".to_string(), Value::String(status.to_string()));
    report.insert(
        "issues".to_string(),
        Value::Array(vec![Value::Object(issue)]),
    );
    StockMotionResult { report, shape }
}

// py: lathe_cam/stock_backend.py::apply_motion @ f7a2c3badc44
#[allow(clippy::too_many_arguments)]
pub fn apply_motion(
    stream: &MotionStream,
    stock_ref: &StockRef,
    artifacts: &StockArtifacts,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    spindle_basis: Option<SpindleBasis>,
) -> ScResult<StockMotionResult> {
    let shape = artifacts.get(stock_ref)?;
    if stock_ref.representation == "rz_brep" {
        let res = rz_replay(stream, &shape, tools, protected, fixtures, true);
        return Ok(StockMotionResult {
            report: res.report,
            shape: res.shape,
        });
    }
    if stock_ref.representation == "brep_3d" {
        let is_turning_3d = stream.events.iter().any(|e| {
            matches!(e.kind.as_str(), "arc_cw" | "arc_ccw")
                || e.tool_id
                    .as_deref()
                    .and_then(|id| tools.get(id))
                    .is_some_and(|t| {
                        matches!(
                            t.cutting.representation.as_str(),
                            "circle_zr" | "rounded_polygon_zr"
                        )
                    })
        });
        if is_turning_3d {
            let Some(basis) = spindle_basis else {
                return Ok(unresolved_motion(
                    shape,
                    "turning_spindle_basis_required",
                    "unresolved",
                ));
            };
            let res = turning_solid_replay::replay(
                stream,
                &shape,
                tools,
                protected,
                fixtures,
                basis.origin,
                basis.axis,
                basis.radial,
            );
            return Ok(StockMotionResult {
                report: res.report,
                shape: res.shape,
            });
        }
        if stream.events.iter().any(is_g76_approximation) {
            let init_frame = stream
                .initial_position
                .as_ref()
                .map(|p| p.frame_id.as_str());
            if init_frame != Some(stock_ref.frame_id.as_str()) {
                return Ok(unresolved_motion(
                    shape,
                    "thread_stock_frame_mismatch",
                    "unresolved",
                ));
            }
            if stock_ref.frame_id != "spindle" && spindle_basis.is_none() {
                return Ok(unresolved_motion(
                    shape,
                    "thread_spindle_basis_required",
                    "unresolved",
                ));
            }
            let basis = spindle_basis.unwrap_or(SpindleBasis {
                origin: (0.0, 0.0, 0.0),
                axis: (0.0, 0.0, 1.0),
                radial: (1.0, 0.0, 0.0),
            });
            let res = replay_revolved(
                stream,
                &shape,
                tools,
                protected,
                fixtures,
                true,
                basis.origin,
                basis.axis,
                basis.radial,
            );
            return Ok(StockMotionResult {
                report: res.report,
                shape: res.shape,
            });
        }
        if stream.events.iter().any(|e| e.synchronization.is_some()) {
            if let Some(helical_replay) = HELICAL_REPLAY.get() {
                return Ok(helical_replay(stream, &shape, tools, protected, fixtures));
            }
            return Ok(unresolved_motion(
                shape,
                "helical_replay_unresolved",
                "unresolved",
            ));
        }
        let res = mill_replay(stream, &shape, tools, protected, fixtures);
        return Ok(StockMotionResult {
            report: res.report,
            shape: res.shape,
        });
    }
    Ok(unresolved_motion(
        shape,
        "stock_representation_unsupported",
        "unsupported",
    ))
}

// py: lathe_cam/stock_backend.py::convert_stock @ 65afa55038a7
#[allow(clippy::too_many_arguments)]
pub fn convert_stock(
    stock_ref: &StockRef,
    artifacts: &StockArtifacts,
    to_representation: &str,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
    operation_id: &str,
) -> ScResult<JsonMap<String, Value>> {
    if stock_ref.representation != "rz_brep" || to_representation != "brep_3d" {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("representation_conversion_not_qualified".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unsupported".to_string()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(out);
    }
    let shape = artifacts.get(stock_ref)?;
    let solid = revolve_section(&shape, origin, axis, radial)?;
    let (nominal, error) = volume(&solid)?;
    if nominal <= 0.0 || error > 1e-6 {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("revolved_stock_volume_unresolved".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(out);
    }
    // Independently re-section/revolve the converted solid, with its B-rep
    // identity, to establish that no loop or cavity was discarded in conversion.
    let mut bnd = Bnd_Box::new();
    brepbndlib::AddOptimal(&solid, &mut bnd)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let (xmin, ymin, zmin, xmax, ymax, zmax) = bnd
        .Get()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    if unique_solids(&solid)?.len() != 1 {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("retained_component_selection_required".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        return Ok(out);
    }
    let solid_text =
        breptools::WriteToString(&solid).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut geometry = StepGeometry::new(PathBuf::new(), String::new());
    geometry.shape = Some(OpaqueShape(Arc::new(solid.clone())));
    geometry.body_count = 1;
    geometry.source_sha256 = Some(identity(&Value::String(solid_text)));
    geometry.bounds_min = Some((xmin, ymin, zmin));
    geometry.bounds_max = Some((xmax, ymax, zmax));

    let mut section = extract_section_loops(&geometry, origin, axis, Some(radial), None)?;
    let check = validate_region_reconstruction(&mut section, &geometry)?;
    if !check.get("ok").and_then(Value::as_bool).unwrap_or(false) {
        let mut issue = JsonMap::new();
        issue.insert(
            "code".to_string(),
            Value::String("representation_roundtrip_failed".to_string()),
        );
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "issues".to_string(),
            Value::Array(vec![Value::Object(issue)]),
        );
        out.insert("comparison".to_string(), Value::Object(check));
        return Ok(out);
    }
    let stock_id = format!("{operation_id}:stock");
    let stock_out = artifacts.put(
        Some(&solid),
        &stock_id,
        "brep_3d",
        &stock_ref.frame_id,
        Some(operation_id),
        &stock_ref.retained_component,
    )?;
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert("stock".to_string(), serde_json::to_value(&stock_out)?);
    out.insert(
        "incoming_sha256".to_string(),
        stock_ref
            .identity_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    out.insert("representation_roundtrip".to_string(), Value::Object(check));
    out.insert("volume_mm3".to_string(), Value::from(nominal));
    out.insert("volume_uncertainty_mm3".to_string(), Value::from(error));
    Ok(out)
}

// py: lathe_cam/stock_backend.py::compare_stock @ d34eab192105
pub fn compare_stock(
    first: &StockRef,
    second: &StockRef,
    artifacts: &StockArtifacts,
) -> ScResult<JsonMap<String, Value>> {
    if first.frame_id != second.frame_id || first.representation != second.representation {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("stock_frames_or_representations_differ".to_string()),
        );
        return Ok(out);
    }
    if first.representation != "brep_3d" {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("solid_comparison_requires_3d_conversion".to_string()),
        );
        return Ok(out);
    }
    let a = artifacts.get(first)?;
    let b = artifacts.get(second)?;
    let result = compare_solids(Some(&a), Some(&b), None);
    let ok = result.status == "ok";
    let mut out = result.to_dict();
    out.insert("ok".to_string(), Value::Bool(ok));
    Ok(out)
}

// py: lathe_cam/stock_backend.py::verify_material_conservation @ ebfe68b3dc38
pub fn verify_material_conservation(
    before: &TopoDS_Shape,
    after: &TopoDS_Shape,
) -> ScResult<JsonMap<String, Value>> {
    // Check no material addition and an independently computed removed volume.
    let removed = boolean_op("cut", before, &[after], true, false, None)?;
    let added = boolean_op("cut", after, &[before], true, false, None)?;
    if removed.status != "resolved" || added.status != "resolved" {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("conservation_boolean_unresolved".to_string()),
        );
        return Ok(out);
    }
    let quantities = [
        measure_volume(Some(before))?,
        measure_volume(Some(after))?,
        measure_volume(removed.shape.as_ref())?,
        measure_volume(added.shape.as_ref())?,
    ];
    let bad = quantities.iter().any(|q| {
        q.get("uncertainty_mm3").is_none_or(Value::is_null)
            || q.get("negative_solid_count")
                .and_then(Value::as_i64)
                .unwrap_or(0)
                != 0
    });
    if bad {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("conservation_volume_unresolved".to_string()),
        );
        return Ok(out);
    }
    let (a, b, r, extra) = (
        &quantities[0],
        &quantities[1],
        &quantities[2],
        &quantities[3],
    );
    let a_signed = a["signed_mm3"].as_f64().unwrap();
    let b_signed = b["signed_mm3"].as_f64().unwrap();
    let r_signed = r["signed_mm3"].as_f64().unwrap();
    let balance = a_signed - b_signed - r_signed;
    let error = py_sum_f64(
        quantities[..3]
            .iter()
            .map(|q| q["uncertainty_mm3"].as_f64().unwrap()),
        0.0,
    );
    // The 3D balance limit scales with the stock volume at the 3-solid adaptive quadrature
    // tolerance (`SOLID_BALANCE_RELATIVE`, consistent with `REFINE_EPS` = 1e-7); added material
    // keeps the strict fixed `ACCEPTANCE_MM3` limit.
    let limit = ACCEPTANCE_MM3.max(SOLID_BALANCE_RELATIVE * a_signed.abs());
    let extra_abs = extra["abs_mm3"].as_f64().unwrap();
    let extra_unc = extra["uncertainty_mm3"].as_f64().unwrap();
    let ok = balance.abs() + error <= limit && extra_abs + extra_unc <= ACCEPTANCE_MM3;
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert(
        "status".to_string(),
        Value::String(if ok { "passed" } else { "unresolved" }.to_string()),
    );
    out.insert("balance_mm3".to_string(), Value::from(balance));
    out.insert("uncertainty_mm3".to_string(), Value::from(error));
    out.insert("added_mm3".to_string(), Value::from(extra_abs));
    out.insert("limit_mm3".to_string(), Value::from(limit));
    Ok(out)
}
