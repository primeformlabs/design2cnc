//! Pure-Rust 5-axis (3+2 indexed + simultaneous RTCP) CAM planning crate (`d2cnc-5axis-cam`).
//!
//! Operates directly on zero-copy `Arc<d2cnc_mfg_model::MfgPartModel>` Tier 0 structures
//! (`MassAndFrame`, `FaceAdjacencyGraph`, `CoaxialAtlas`, `SharedTessAndBvh`) and
//! `solidcore::eval::SurfaceEval` without `sc-occ`, filesystem I/O, or OS thread requirements
//! so `wasm32-unknown-unknown` builds cleanly.

#![forbid(unsafe_code)]

pub mod frame_stock;
pub mod indexed_3plus2;
pub mod kinematics;
pub mod simultaneous_5x;
pub mod tooling;
pub mod types;

use std::sync::Arc;

use d2cnc_mfg_model::MfgPartModel;

pub use types::{
    Mill5Contour2D, Mill5CoverageSummary, Mill5DatumSpec, Mill5Kinematics, Mill5MachineSpec,
    Mill5MoveKind, Mill5Op, Mill5PlanError, Mill5PlanRequest, Mill5Points2D, Mill5ProgramPlan,
    Mill5SafetySpec, Mill5SampledMove, Mill5StockForm, Mill5StockSpec, Mill5ToolCribEntry,
    Mill5ToolKind, Mill5WorkPlane, Mill5WorkholdingKind, Mill5WorkholdingSpec,
};

/// Plan a complete 5-axis CNC program (Op 1 datum/stock/workholding, 3+2 indexed work planes,
/// and simultaneous 5-axis RTCP finishing toolpaths) directly from an [`MfgPartModel`].
pub fn plan_mill5_part(
    model: &Arc<MfgPartModel>,
    req: &Mill5PlanRequest,
) -> Result<Mill5ProgramPlan, Mill5PlanError> {
    let total_faces = model.topology().faces.len();
    if total_faces == 0 {
        return Err(Mill5PlanError::EmptyModel);
    }
    if req.machine.max_rpm <= 0.0 || req.machine.max_feed_mm_min <= 0.0 {
        return Err(Mill5PlanError::InvalidRequest(
            "machine max_rpm and max_feed_mm_min must be positive".to_string(),
        ));
    }

    // 1. Op 1 datum frame, stock sizing, 5-axis workholding, safety sphere, and travel check.
    let setup = frame_stock::compute_op1_setup(model, req)?;
    let mut warnings = setup.warnings.clone();

    // 2. Build 5-axis tool library from user crib + d2cnc-toolcat.
    let mut tooling = tooling::ToolLibrary::build(req);

    // 3. Plan O(F log F) 3+2 indexed work planes directly from Tier 0 topology/coaxial/BVH.
    let indexed = indexed_3plus2::plan_indexed_3plus2(model, &setup, req, &mut tooling);
    warnings.extend(indexed.warnings);

    // 4. Plan collision-checked simultaneous 5-axis RTCP (`sampled_5axis`) toolpaths on sculpted faces.
    let simultaneous = simultaneous_5x::plan_simultaneous_5axis(
        model,
        &setup,
        req,
        &mut tooling,
        &indexed.covered_faces,
        &indexed.bottom_clamped_faces,
    );
    warnings.extend(simultaneous.warnings);

    // 5. Assemble final used tools & coverage diagnostics.
    let used_tools = tooling.used_tools();
    if indexed.work_planes.is_empty() && simultaneous.ops.is_empty() {
        return Err(Mill5PlanError::NoAccessibleFaces(
            "no 3+2 indexed or simultaneous 5-axis operations could be planned within machine limits"
                .to_string(),
        ));
    }
    if used_tools.is_empty() {
        return Err(Mill5PlanError::ToolingUnavailable(
            "no suitable tools were available in the tool crib or catalogue".to_string(),
        ));
    }

    let indexed_op_count: usize = indexed
        .work_planes
        .iter()
        .map(|wp| wp.operations.len())
        .sum();
    let simultaneous_op_count = simultaneous.ops.len();
    let total_sampled_5x_moves: usize = simultaneous
        .ops
        .iter()
        .map(|op| match op {
            Mill5Op::Sampled5Axis { moves, .. } => moves.len(),
            _ => 0,
        })
        .sum();

    let indexed_3plus2_faces = indexed.covered_faces.len();
    let simultaneous_5x_faces = simultaneous.covered_faces.len();
    let bottom_clamped_faces = indexed.bottom_clamped_faces.len();
    let assigned_total = (indexed_3plus2_faces + simultaneous_5x_faces + bottom_clamped_faces)
        .min(total_faces);
    let unassigned_faces = total_faces.saturating_sub(assigned_total);

    let coverage_summary = Mill5CoverageSummary {
        total_faces,
        indexed_3plus2_faces,
        simultaneous_5x_faces,
        bottom_clamped_faces,
        unassigned_faces,
        workplane_count: indexed.work_planes.len(),
        indexed_op_count,
        simultaneous_op_count,
        total_sampled_5x_moves,
    };

    Ok(Mill5ProgramPlan {
        program_name: if req.program_name.trim().is_empty() {
            "Part_5Axis".to_string()
        } else {
            req.program_name.trim().to_string()
        },
        material: if req.material.trim().is_empty() {
            "6061-T6".to_string()
        } else {
            req.material.trim().to_string()
        },
        machine: req.machine.clone(),
        stock: setup.stock,
        workholding: setup.workholding,
        datum: setup.datum,
        safety: setup.safety,
        op1_transform: setup.frame.transform,
        part_bounds_op1_mm: setup.frame.part_bounds_op1,
        tools: used_tools,
        contours: indexed.contours,
        point_sets: indexed.point_sets,
        work_planes: indexed.work_planes,
        simultaneous_ops: simultaneous.ops,
        coverage_summary,
        warnings,
    })
}
