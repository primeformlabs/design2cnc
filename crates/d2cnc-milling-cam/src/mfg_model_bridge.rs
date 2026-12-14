//! Layer 2 `d2o-mfg-model` bridge for CNC Milling Review (`d2o-milling-review`).
//!
//! Provides:
//! 1. **Zero-copy `MfgPartModel` loading & caching** backed by `d2cnc_cad::cached_solidcore_node_brep_arc`
//!    and `MfgModelCache::global()`, eliminating redundant `STEPControl_Reader` re-parses when
//!    running in-process while preserving exact fallback behavior for raw file paths.
//! 2. **Shared `CoaxialAtlas` turned-face truth** (`turned_faces_from_mfg_model`) so turn-then-mill
//!    parts recognize revolved/turned faces — including split interrupted arcs and shoulder tori —
//!    from the exact same `CoaxialAtlas` used by classification and lathe CAM.
//! 3. **Prototype-first intra-part feature evaluation** (`evaluate_prototypes_with`,
//!    `build_milling_dedup_plan`) over `MfgPartModel::feature_dedup()` that:
//!    - Evaluates cutter/reach/corner/machining metadata **once per unique `FeaturePrototype`**
//!    - Applies **independent per-placement local clearance checks** (`Clear` vs `Obstructed`)
//!    - Preserves **mirrored cut direction (`reverse_contour_for_climb`)** whenever `is_mirrored == true`
//!    - Emits **`Contains` parent-before-child machining precedence order** directly from `FeatureGraph`

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::Arc;

use d2cnc_mfg_model::{
    FeatureGraph, FeaturePlacement, FeaturePrototype, FeatureRelationKind, LocalClearanceStatus,
    MfgFeature, MfgFeatureKind, MfgModelCache, MfgModelCacheStats, MfgPartModel, PatternKind,
    SurfaceClass,
};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use solidcore_record::brep::Brep;

use crate::shared::prelude::{ScError, ScResult, Value};

const AXIS_PARALLEL_DOT: f64 = 0.999;
const AXIS_COLLINEAR_TOL_MM: f64 = 0.05;
const OBSTRUCTED_REACH_CLEARANCE_MARGIN_MM: f64 = 5.0;

// ── 1. Zero-copy MfgPartModel loading & caching ──────────────────────────────────────────────────

/// Retrieve (or build once via single-flight `MfgModelCache`) a zero-copy `Arc<MfgPartModel>` from
/// raw STEP bytes using `d2cnc_cad::cached_solidcore_node_brep_arc` (no redundant STEP re-parse).
pub fn mfg_model_from_step_bytes(
    step_bytes: &[u8],
    node_id: Option<&str>,
) -> ScResult<Arc<MfgPartModel>> {
    let digest = hex::encode(Sha256::digest(step_bytes));
    let cache_key = format!("step:{digest}:{}", node_id.unwrap_or("__all__"));
    let (brep, _placement) = d2cnc_cad::cached_solidcore_node_brep_arc(step_bytes, node_id)
        .map_err(|e| ScError::value_error(format!("SolidCore STEP cache read failed: {e}")))?;
    MfgModelCache::global()
        .get_or_build(&cache_key, brep)
        .map_err(|e| ScError::value_error(format!("MfgPartModel build failed: {e}")))
}

/// Retrieve (or build once via single-flight `MfgModelCache`) a zero-copy `Arc<MfgPartModel>` from
/// an already-loaded `Arc<solidcore_record::brep::Brep>`.
pub fn mfg_model_from_brep_arc(
    cache_key: Option<&str>,
    brep: Arc<Brep>,
) -> ScResult<Arc<MfgPartModel>> {
    let key = match cache_key.filter(|k| !k.is_empty()) {
        Some(k) => k.to_owned(),
        None => MfgModelCache::key_for_brep_arc(&brep),
    };
    MfgModelCache::global()
        .get_or_build(&key, brep)
        .map_err(|e| ScError::value_error(format!("MfgPartModel build failed: {e}")))
}

/// Snapshot of process-wide `MfgModelCache` hit/miss statistics.
pub fn mfg_model_cache_stats() -> MfgModelCacheStats {
    MfgModelCache::global().stats()
}

/// Zero-copy `TopoDS_Shape` wrapper around `Arc::clone(model.brep())` when `occt` feature is enabled.
#[cfg(feature = "solidcore")]
pub fn shape_from_mfg_model(model: &MfgPartModel) -> d2cnc_cad::sc_occ::TopoDS::TopoDS_Shape {
    d2cnc_cad::sc_occ::TopoDS::TopoDS_Shape::from_solidcore_brep(Arc::clone(model.brep()))
}

/// Zero-copy load of `(TopoDS_Shape, Arc<MfgPartModel>)` from raw STEP bytes via `DocumentCache` +
/// `MfgModelCache`, returning `None` if the SolidCore cache path cannot produce a non-null shape
/// (so callers can fall back seamlessly to raw `STEPControl_Reader`).
#[cfg(feature = "solidcore")]
pub fn try_shape_from_step_bytes_zero_copy(
    step_bytes: &[u8],
    node_id: Option<&str>,
) -> Option<(d2cnc_cad::sc_occ::TopoDS::TopoDS_Shape, Arc<MfgPartModel>)> {
    let model = mfg_model_from_step_bytes(step_bytes, node_id).ok()?;
    let shape = shape_from_mfg_model(&model);
    if shape.IsNull() {
        return None;
    }
    Some((shape, model))
}

// ── 2. Shared CoaxialAtlas turned-face truth ─────────────────────────────────────────────────────

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

#[inline]
fn normalize3(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm3(a);
    if !n.is_finite() || n <= 1e-12 {
        return None;
    }
    Some([a[0] / n, a[1] / n, a[2] / n])
}

#[inline]
fn point_to_line_distance(p: [f64; 3], origin: [f64; 3], unit_dir: [f64; 3]) -> f64 {
    let d = sub3(p, origin);
    let along = dot3(d, unit_dir);
    let perp = [
        d[0] - unit_dir[0] * along,
        d[1] - unit_dir[1] * along,
        d[2] - unit_dir[2] * along,
    ];
    norm3(perp)
}

/// Return the canonical 0-based Layer 1 `FaceId` indices belonging to turned/revolved surfaces
/// coaxial with `turning_axis` from `model.coaxial_atlas()`.
///
/// Recognizes every coaxial cylinder (including split interrupted arcs from wrench flats or
/// cross-holes), cone taper, toroidal shoulder fillet, revolved surface, and centered spherical
/// nose/fillet on the dominant turning spindle family aligned with `turning_axis`, while
/// excluding eccentric parallel drilled holes and planar milled flats.
pub fn turned_faces_from_mfg_model(model: &MfgPartModel, turning_axis: [f64; 3]) -> HashSet<u32> {
    let Some(unit_axis) = normalize3(turning_axis) else {
        return HashSet::new();
    };
    let atlas = model.coaxial_atlas();
    // Families are already ranked descending by total_area_mm2 then axial_span_mm.
    // Prefer the highest-ranked parallel family with external coaxial surfaces (the spindle OD),
    // avoiding eccentric internal bolt holes parallel to the turning axis.
    let family = atlas
        .families
        .iter()
        .find(|fam| {
            !fam.external_faces.is_empty() && dot3(fam.direction, unit_axis).abs() >= AXIS_PARALLEL_DOT
        })
        .or_else(|| {
            atlas
                .families
                .iter()
                .find(|fam| dot3(fam.direction, unit_axis).abs() >= AXIS_PARALLEL_DOT)
        });

    let Some(fam) = family else {
        return HashSet::new();
    };

    let mut out: HashSet<u32> = HashSet::with_capacity(fam.member_faces.len());
    for &fid in &fam.member_faces {
        out.insert(fid.0);
    }

    // Also include spherical noses/fillets whose sphere center lies directly on the turning axis.
    for face in &model.topology().faces {
        if face.surface_class == SurfaceClass::Sphere {
            if let Some(center) = face.analytic.origin {
                if point_to_line_distance(center, fam.origin, fam.direction) <= AXIS_COLLINEAR_TOL_MM
                {
                    out.insert(face.id.0);
                }
            }
        }
    }

    out
}

/// Same as [`turned_faces_from_mfg_model`], formatted as 1-based milling face IDs (`"F1"`, `"F2"`, ...).
pub fn turned_face_labels_from_mfg_model(
    model: &MfgPartModel,
    turning_axis: [f64; 3],
) -> HashSet<String> {
    turned_faces_from_mfg_model(model, turning_axis)
        .into_iter()
        .map(|idx| format!("F{}", idx + 1))
        .collect()
}

/// Extract a unit `[f64; 3]` turning axis from a milling review `revolution` JSON payload
/// (`{"axis": "x" | "y" | "z", ...}`).
pub fn turning_axis_from_revolution(revolution: &Value) -> Option<[f64; 3]> {
    let axis = revolution.get("axis").and_then(Value::as_str)?.trim();
    match axis.to_ascii_lowercase().as_str() {
        "x" | "+x" => Some([1.0, 0.0, 0.0]),
        "-x" => Some([-1.0, 0.0, 0.0]),
        "y" | "+y" => Some([0.0, 1.0, 0.0]),
        "-y" => Some([0.0, -1.0, 0.0]),
        "z" | "+z" => Some([0.0, 0.0, 1.0]),
        "-z" => Some([0.0, 0.0, -1.0]),
        _ => None,
    }
}

// ── 3. Prototype-first intra-part milling feature evaluator ────────────────────────────────────────

/// Independent per-placement local tool/holder clearance verdict derived from
/// `FeaturePlacement::local_clearance`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum PlacementClearanceVerdict {
    /// Open local environment — canonical prototype tool & reach can be reused directly.
    Clear {
        min_neighbor_clearance_mm: Option<f64>,
    },
    /// Local wall or overhead obstacle violates standard holder clearance — escalate independently
    /// for deep-reach / slim-holder tooling rather than reusing an open twin's verdict.
    Obstructed {
        clearance_mm: Option<f64>,
        obstructing_face_ids: Vec<u32>,
        recommended_action: String,
        notes: Vec<String>,
    },
}

impl PlacementClearanceVerdict {
    #[inline]
    pub fn is_clear(&self) -> bool {
        matches!(self, Self::Clear { .. })
    }

    #[inline]
    pub fn is_obstructed(&self) -> bool {
        matches!(self, Self::Obstructed { .. })
    }

    pub fn from_local_clearance(lc: &LocalClearanceStatus) -> Self {
        if lc.is_clear {
            Self::Clear {
                min_neighbor_clearance_mm: lc.min_neighbor_clearance_mm,
            }
        } else {
            let recommended_action = if lc.min_neighbor_clearance_mm == Some(0.0) {
                "overhead_obstruction_requires_reorientation_or_review".to_owned()
            } else {
                "escalate_extended_reach_or_slim_holder".to_owned()
            };
            Self::Obstructed {
                clearance_mm: lc.min_neighbor_clearance_mm,
                obstructing_face_ids: lc.obstructing_face_ids.iter().map(|f| f.0).collect(),
                recommended_action,
                notes: lc.notes.clone(),
            }
        }
    }
}

/// Cut-direction preservation policy for mirrored feature placements.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CutDirectionPolicy {
    /// Rigid placement (`det > 0`): traverse prototype loops as-is for climb milling.
    ClimbCanonical,
    /// Mirrored placement (`det < 0`): reverse contour loop traversal to maintain climb milling
    /// instead of flipping into conventional milling.
    ClimbReversedForMirror,
}

/// Canonical milling metadata computed **ONCE per unique `FeaturePrototype`**.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PrototypeMachiningSpec {
    pub prototype_id: u32,
    pub signature_hash: String,
    pub kind_tag: String,
    pub is_compound: bool,
    pub pattern: PatternKind,
    pub representative_feature_id: u32,
    pub placement_count: usize,
    pub operation_family: String,
    pub max_cutter_diameter_mm: Option<f64>,
    pub nominal_reach_mm: f64,
    pub min_corner_radius_mm: Option<f64>,
    pub needs_corner_rest_pass: bool,
    pub tap_drill_candidate: Option<String>,
    pub representative_approach_dir: Option<[f64; 3]>,
    pub compound_stage_order: Vec<String>,
}

/// Per-instance placement plan combining the shared prototype spec with independent local
/// obstruction status and mirror cut-direction awareness.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlacementMachiningPlan {
    pub prototype_id: u32,
    pub feature_id: u32,
    pub member_feature_ids: Vec<u32>,
    pub anchor_mm: [f64; 3],
    pub transform: [[f64; 4]; 4],
    pub is_mirrored: bool,
    /// True whenever `is_mirrored == true`, signaling CAM contour emitters to reverse loop
    /// traversal direction so reflected cavities preserve climb cutting.
    pub reverse_contour_for_climb: bool,
    pub cut_direction_policy: CutDirectionPolicy,
    pub clearance: PlacementClearanceVerdict,
    pub requires_clearance_escalation: bool,
    pub effective_reach_mm: f64,
}

/// Directed parent-before-child machining precedence edge derived from `FeatureGraph::Contains`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PrecedenceEdge {
    pub parent_feature_id: u32,
    pub parent_kind: String,
    pub child_feature_id: u32,
    pub child_kind: String,
    pub reason: String,
}

/// Generic result of [`evaluate_prototypes_with`] pairing each unique prototype's custom evaluation
/// payload `T` with all per-placement clearance/mirror records and `Contains` precedence order.
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedPrototype<T> {
    pub prototype_id: u32,
    pub kind_tag: String,
    pub is_compound: bool,
    pub placement_count: usize,
    pub evaluation: T,
}

#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedDedupPlan<T> {
    pub prototype_count: usize,
    pub total_instances: usize,
    pub evaluations_saved: usize,
    pub mirrored_instance_count: usize,
    pub obstructed_instance_count: usize,
    pub prototypes: Vec<EvaluatedPrototype<T>>,
    pub placements: Vec<PlacementMachiningPlan>,
    pub precedence_edges: Vec<PrecedenceEdge>,
    pub machining_order: Vec<u32>,
}

/// Compact, serializable prototype-first milling deduplication & precedence plan.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MillingDedupPlan {
    pub prototype_count: usize,
    pub total_instances: usize,
    pub evaluations_saved: usize,
    pub dedup_ratio: f64,
    pub mirrored_instance_count: usize,
    pub obstructed_instance_count: usize,
    pub prototypes: Vec<PrototypeMachiningSpec>,
    pub placements: Vec<PlacementMachiningPlan>,
    pub precedence_edges: Vec<PrecedenceEdge>,
    pub machining_order: Vec<u32>,
}

/// Lightweight telemetry projection of [`MillingDedupPlan`] for additive attachment to host payloads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MillingDedupSummary {
    pub prototype_count: usize,
    pub total_instances: usize,
    pub evaluations_saved: usize,
    pub dedup_ratio: f64,
    pub mirrored_instance_count: usize,
    pub obstructed_instance_count: usize,
    pub precedence_edge_count: usize,
}

impl MillingDedupPlan {
    pub fn summary(&self) -> MillingDedupSummary {
        MillingDedupSummary {
            prototype_count: self.prototype_count,
            total_instances: self.total_instances,
            evaluations_saved: self.evaluations_saved,
            dedup_ratio: self.dedup_ratio,
            mirrored_instance_count: self.mirrored_instance_count,
            obstructed_instance_count: self.obstructed_instance_count,
            precedence_edge_count: self.precedence_edges.len(),
        }
    }
}

/// Run a caller-supplied prototype evaluator **EXACTLY ONCE per unique `FeaturePrototype`** on
/// `model.feature_dedup()`, then apply independent per-placement local clearance checks, mirror
/// climb-cut reversal flags, and `Contains` parent-before-child machining precedence.
pub fn evaluate_prototypes_with<T, F>(
    model: &MfgPartModel,
    mut eval_prototype: F,
) -> EvaluatedDedupPlan<T>
where
    F: FnMut(&FeaturePrototype, &MfgFeature) -> T,
{
    let graph = model.feature_graph();
    let dedup = model.feature_dedup();

    let mut evaluated_prototypes: Vec<EvaluatedPrototype<T>> =
        Vec::with_capacity(dedup.prototypes.len());
    let mut placements: Vec<PlacementMachiningPlan> = Vec::new();
    let mut total_instances = 0usize;
    let mut mirrored_instance_count = 0usize;
    let mut obstructed_instance_count = 0usize;

    for proto in &dedup.prototypes {
        if proto.placements.is_empty() {
            continue;
        }
        let rep_feat = graph.feature(proto.placements[0].feature_id);
        let nominal_reach_mm = nominal_feature_reach_mm(rep_feat);
        let eval_result = eval_prototype(proto, rep_feat);

        evaluated_prototypes.push(EvaluatedPrototype {
            prototype_id: proto.id.0,
            kind_tag: proto.kind_tag.clone(),
            is_compound: proto.is_compound,
            placement_count: proto.placements.len(),
            evaluation: eval_result,
        });

        for pl in &proto.placements {
            total_instances += 1;
            let clearance = PlacementClearanceVerdict::from_local_clearance(&pl.local_clearance);
            let requires_clearance_escalation = clearance.is_obstructed();
            if requires_clearance_escalation {
                obstructed_instance_count += 1;
            }
            let reverse_contour_for_climb = pl.is_mirrored;
            let cut_direction_policy = if reverse_contour_for_climb {
                mirrored_instance_count += 1;
                CutDirectionPolicy::ClimbReversedForMirror
            } else {
                CutDirectionPolicy::ClimbCanonical
            };
            let feat = graph.feature(pl.feature_id);
            let effective_reach_mm =
                compute_effective_reach_mm(model, feat, pl, nominal_reach_mm, &clearance);

            placements.push(PlacementMachiningPlan {
                prototype_id: proto.id.0,
                feature_id: pl.feature_id.0,
                member_feature_ids: pl.member_feature_ids.iter().map(|id| id.0).collect(),
                anchor_mm: pl.anchor_mm,
                transform: pl.transform,
                is_mirrored: pl.is_mirrored,
                reverse_contour_for_climb,
                cut_direction_policy,
                clearance,
                requires_clearance_escalation,
                effective_reach_mm,
            });
        }
    }

    let prototype_count = evaluated_prototypes.len();
    let evaluations_saved = total_instances.saturating_sub(prototype_count);
    let (precedence_edges, machining_order) = compute_contains_precedence(graph);

    EvaluatedDedupPlan {
        prototype_count,
        total_instances,
        evaluations_saved,
        mirrored_instance_count,
        obstructed_instance_count,
        prototypes: evaluated_prototypes,
        placements,
        precedence_edges,
        machining_order,
    }
}

/// Build the complete prototype-first [`MillingDedupPlan`] for an [`MfgPartModel`].
pub fn build_milling_dedup_plan(model: &MfgPartModel) -> MillingDedupPlan {
    let graph = model.feature_graph();
    let evaluated = evaluate_prototypes_with(model, |proto, rep_feat| {
        build_prototype_spec(graph, proto, rep_feat)
    });
    let dedup_ratio = if evaluated.total_instances > 0 {
        evaluated.evaluations_saved as f64 / evaluated.total_instances as f64
    } else {
        0.0
    };
    MillingDedupPlan {
        prototype_count: evaluated.prototype_count,
        total_instances: evaluated.total_instances,
        evaluations_saved: evaluated.evaluations_saved,
        dedup_ratio,
        mirrored_instance_count: evaluated.mirrored_instance_count,
        obstructed_instance_count: evaluated.obstructed_instance_count,
        prototypes: evaluated
            .prototypes
            .into_iter()
            .map(|p| p.evaluation)
            .collect(),
        placements: evaluated.placements,
        precedence_edges: evaluated.precedence_edges,
        machining_order: evaluated.machining_order,
    }
}

/// Convenience zero-copy entry point: resolve `Arc<MfgPartModel>` from `step_bytes` via
/// `DocumentCache` + `MfgModelCache` and build its [`MillingDedupPlan`].
pub fn milling_dedup_plan_from_step_bytes(
    step_bytes: &[u8],
    node_id: Option<&str>,
) -> ScResult<MillingDedupPlan> {
    let model = mfg_model_from_step_bytes(step_bytes, node_id)?;
    Ok(build_milling_dedup_plan(&model))
}

/// Extract a read-only [`d2cnc_mfg_model::ClearncMfgBridge`] (pattern `apply`/`macro` hints,
/// `Contains` machining precedence order, and exact 2D polygon+bulge contours) from a cached
/// [`MfgPartModel`].
pub fn build_clearnc_bridge(model: &MfgPartModel) -> d2cnc_mfg_model::ClearncMfgBridge {
    model.clearnc_bridge()
}

/// Zero-copy convenience entry point: resolve `Arc<MfgPartModel>` from `step_bytes` via
/// `DocumentCache` + `MfgModelCache` and extract its [`d2cnc_mfg_model::ClearncMfgBridge`].
pub fn clearnc_bridge_from_step_bytes(
    step_bytes: &[u8],
    node_id: Option<&str>,
) -> ScResult<d2cnc_mfg_model::ClearncMfgBridge> {
    let model = mfg_model_from_step_bytes(step_bytes, node_id)?;
    Ok(model.clearnc_bridge())
}

fn nominal_feature_reach_mm(feat: &MfgFeature) -> f64 {
    match &feat.kind {
        MfgFeatureKind::Hole(h) => h.depth_mm,
        MfgFeatureKind::Pocket(p) => p.depth_mm,
        MfgFeatureKind::OpenSlot(s) => s.depth_mm,
        MfgFeatureKind::ThroughCutout(c) => c.depth_mm,
        MfgFeatureKind::InternalFillet(f) => f.depth_mm,
        MfgFeatureKind::RaisedBoss(b) => b.height_mm,
        MfgFeatureKind::EdgeBreak(e) => e.size_mm,
        MfgFeatureKind::TurnedProfileSegment(t) => t.axial_length_mm,
        MfgFeatureKind::SecondaryTurnMillFeature(s) => s.size_mm,
        MfgFeatureKind::ContouredSurface3D(_)
        | MfgFeatureKind::SheetPanel(_)
        | MfgFeatureKind::SheetBend(_) => {
            let dx = (feat.aabb_mm.max[0] - feat.aabb_mm.min[0]).max(0.0);
            let dy = (feat.aabb_mm.max[1] - feat.aabb_mm.min[1]).max(0.0);
            let dz = (feat.aabb_mm.max[2] - feat.aabb_mm.min[2]).max(0.0);
            dx.max(dy).max(dz)
        }
    }
}

fn build_prototype_spec(
    graph: &FeatureGraph,
    proto: &FeaturePrototype,
    rep_feat: &MfgFeature,
) -> PrototypeMachiningSpec {
    let (
        operation_family,
        max_cutter_diameter_mm,
        min_corner_radius_mm,
        needs_corner_rest_pass,
        tap_drill_candidate,
        representative_approach_dir,
    ) = match &rep_feat.kind {
        MfgFeatureKind::Hole(h) => (
            "drilling".to_owned(),
            Some(h.diameter_mm),
            None,
            false,
            h.tap_drill_candidate.clone(),
            Some(h.approach_dir),
        ),
        MfgFeatureKind::Pocket(p) => {
            let max_d = p.min_corner_radius_mm.map(|r| r * 2.0);
            let rest = p.min_corner_radius_mm.is_some_and(|r| r > 0.0 && r <= 6.0);
            (
                "pocket_milling".to_owned(),
                max_d,
                p.min_corner_radius_mm,
                rest,
                None,
                Some(p.opening_normal),
            )
        }
        MfgFeatureKind::OpenSlot(s) => (
            "slot_milling".to_owned(),
            None,
            None,
            false,
            None,
            Some(s.opening_normal),
        ),
        MfgFeatureKind::ThroughCutout(c) => {
            let max_d = c.min_corner_radius_mm.map(|r| r * 2.0);
            let rest = c.min_corner_radius_mm.is_some_and(|r| r > 0.0 && r <= 6.0);
            (
                "contour_milling".to_owned(),
                max_d,
                c.min_corner_radius_mm,
                rest,
                None,
                Some(c.axis_dir),
            )
        }
        MfgFeatureKind::InternalFillet(f) => (
            "corner_rest_milling".to_owned(),
            Some(f.radius_mm * 2.0),
            Some(f.radius_mm),
            true,
            None,
            f.axis_dir,
        ),
        MfgFeatureKind::RaisedBoss(b) => (
            "boss_contour_milling".to_owned(),
            None,
            None,
            false,
            None,
            Some(b.axis_dir),
        ),
        MfgFeatureKind::EdgeBreak(_) => (
            "edge_break".to_owned(),
            None,
            None,
            false,
            None,
            rep_feat.primary_axis,
        ),
        MfgFeatureKind::ContouredSurface3D(c) => (
            "surface_finish".to_owned(),
            c.min_concave_radius_mm.map(|r| r * 2.0),
            c.min_concave_radius_mm,
            c.needs_level_roughing,
            None,
            rep_feat.primary_axis,
        ),
        MfgFeatureKind::TurnedProfileSegment(_) => (
            "turning".to_owned(),
            None,
            None,
            false,
            None,
            rep_feat.primary_axis,
        ),
        MfgFeatureKind::SecondaryTurnMillFeature(s) => (
            "turn_mill_secondary".to_owned(),
            None,
            None,
            false,
            None,
            Some(s.approach_dir),
        ),
        MfgFeatureKind::SheetPanel(_) => (
            "sheet_panel".to_owned(),
            None,
            None,
            false,
            None,
            rep_feat.primary_axis,
        ),
        MfgFeatureKind::SheetBend(_) => (
            "sheet_bend".to_owned(),
            None,
            None,
            false,
            None,
            rep_feat.primary_axis,
        ),
    };

    let compound_stage_order = if proto.is_compound && !proto.placements.is_empty() {
        let mut stages: Vec<(u8, String)> = proto.placements[0]
            .member_feature_ids
            .iter()
            .map(|&mid| {
                let mf = graph.feature(mid);
                (
                    feature_stage_priority(&mf.kind),
                    mf.kind.kind_tag().to_owned(),
                )
            })
            .collect();
        stages.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        let mut deduped = Vec::new();
        for (_, tag) in stages {
            if deduped.last() != Some(&tag) {
                deduped.push(tag);
            }
        }
        deduped
    } else {
        vec![proto.kind_tag.clone()]
    };

    PrototypeMachiningSpec {
        prototype_id: proto.id.0,
        signature_hash: proto.signature_hash.clone(),
        kind_tag: proto.kind_tag.clone(),
        is_compound: proto.is_compound,
        pattern: proto.pattern.clone(),
        representative_feature_id: rep_feat.id.0,
        placement_count: proto.placements.len(),
        operation_family,
        max_cutter_diameter_mm,
        nominal_reach_mm: nominal_feature_reach_mm(rep_feat),
        min_corner_radius_mm,
        needs_corner_rest_pass,
        tap_drill_candidate,
        representative_approach_dir,
        compound_stage_order,
    }
}

/// Escalate effective reach when a placement is locally obstructed by a taller adjacent wall.
fn compute_effective_reach_mm(
    model: &MfgPartModel,
    feat: &MfgFeature,
    pl: &FeaturePlacement,
    nominal_reach_mm: f64,
    clearance: &PlacementClearanceVerdict,
) -> f64 {
    let PlacementClearanceVerdict::Obstructed {
        obstructing_face_ids,
        ..
    } = clearance
    else {
        return nominal_reach_mm;
    };

    let approach = match &feat.kind {
        MfgFeatureKind::Hole(h) => h.approach_dir,
        MfgFeatureKind::Pocket(p) => p.opening_normal,
        MfgFeatureKind::OpenSlot(s) => s.opening_normal,
        _ => feat.primary_axis.unwrap_or([0.0, 0.0, 1.0]),
    };

    let anchor_proj = dot3(pl.anchor_mm, approach);
    let topo = model.topology();
    let mut max_obstacle_above_entry = 0.0f64;

    for &obs_fid in obstructing_face_ids {
        if let Some(face) = topo.faces.get(obs_fid as usize) {
            let [_, hi] = project_aabb(&face.aabb_mm, approach);
            let above = (hi - anchor_proj).max(0.0);
            if above > max_obstacle_above_entry {
                max_obstacle_above_entry = above;
            }
        }
    }

    if max_obstacle_above_entry > 0.0 {
        nominal_reach_mm + max_obstacle_above_entry + OBSTRUCTED_REACH_CLEARANCE_MARGIN_MM
    } else {
        nominal_reach_mm + OBSTRUCTED_REACH_CLEARANCE_MARGIN_MM
    }
}

fn project_aabb(aabb: &d2cnc_cad::types::BoundingBox, dir: [f64; 3]) -> [f64; 2] {
    let xs = [aabb.min[0], aabb.max[0]];
    let ys = [aabb.min[1], aabb.max[1]];
    let zs = [aabb.min[2], aabb.max[2]];
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &x in &xs {
        for &y in &ys {
            for &z in &zs {
                let v = x * dir[0] + y * dir[1] + z * dir[2];
                if v < lo {
                    lo = v;
                }
                if v > hi {
                    hi = v;
                }
            }
        }
    }
    [lo, hi]
}

fn feature_stage_priority(kind: &MfgFeatureKind) -> u8 {
    match kind {
        MfgFeatureKind::TurnedProfileSegment(_) => 0,
        MfgFeatureKind::Pocket(_) | MfgFeatureKind::OpenSlot(_) => 1,
        MfgFeatureKind::RaisedBoss(_) => 2,
        MfgFeatureKind::ThroughCutout(_) => 3,
        MfgFeatureKind::InternalFillet(_) => 4,
        MfgFeatureKind::Hole(_) => 5,
        MfgFeatureKind::SecondaryTurnMillFeature(_) => 6,
        MfgFeatureKind::ContouredSurface3D(_) => 7,
        MfgFeatureKind::EdgeBreak(_) => 8,
        MfgFeatureKind::SheetPanel(_) | MfgFeatureKind::SheetBend(_) => 9,
    }
}

/// Derive directed parent-before-child machining precedence edges and a deterministic topological
/// execution order from `FeatureGraph::Contains` relations (e.g., rough parent pocket before
/// drilling floor holes or finishing internal corner fillets).
fn compute_contains_precedence(graph: &FeatureGraph) -> (Vec<PrecedenceEdge>, Vec<u32>) {
    let mut edges: Vec<PrecedenceEdge> = Vec::new();
    let mut adj: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut indegree: BTreeMap<u32, usize> = BTreeMap::new();

    for feat in &graph.features {
        if matches!(feat.kind, MfgFeatureKind::SheetPanel(_)) {
            continue;
        }
        indegree.insert(feat.id.0, 0);
    }

    let mut seen_pairs: HashSet<(u32, u32)> = HashSet::new();
    for rel in graph.contains_relations() {
        if !matches!(rel.kind, FeatureRelationKind::Contains) {
            continue;
        }
        let p = rel.from.0;
        let c = rel.to.0;
        if p == c || !indegree.contains_key(&p) || !indegree.contains_key(&c) {
            continue;
        }
        if !seen_pairs.insert((p, c)) {
            continue;
        }
        let parent_kind = graph.feature(rel.from).kind.kind_tag().to_owned();
        let child_kind = graph.feature(rel.to).kind.kind_tag().to_owned();
        let reason = format!("machine parent {parent_kind} before contained {child_kind}");
        edges.push(PrecedenceEdge {
            parent_feature_id: p,
            parent_kind,
            child_feature_id: c,
            child_kind,
            reason,
        });
        adj.entry(p).or_default().push(c);
        *indegree.entry(c).or_insert(0) += 1;
    }

    edges.sort_by_key(|e| (e.parent_feature_id, e.child_feature_id));

    // Deterministic Kahn topological sort ordered by (stage_priority, feature_id).
    let priority_of = |fid: u32| -> (u8, u32) {
        let f = &graph.features[fid as usize];
        (feature_stage_priority(&f.kind), fid)
    };

    let mut ready: BTreeSet<(u8, u32)> = indegree
        .iter()
        .filter(|(_, &deg)| deg == 0)
        .map(|(&fid, _)| priority_of(fid))
        .collect();

    let mut order: Vec<u32> = Vec::with_capacity(indegree.len());
    while let Some((_, u)) = ready.pop_first() {
        order.push(u);
        if let Some(children) = adj.get(&u) {
            for &v in children {
                if let Some(deg) = indegree.get_mut(&v) {
                    *deg = deg.saturating_sub(1);
                    if *deg == 0 {
                        ready.insert(priority_of(v));
                    }
                }
            }
        }
    }

    // Defensive fallback for any unexpected cycle: append remaining deterministically.
    if order.len() < indegree.len() {
        let placed: HashSet<u32> = order.iter().copied().collect();
        for &fid in indegree.keys() {
            if !placed.contains(&fid) {
                order.push(fid);
            }
        }
    }

    (edges, order)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::atomic::{AtomicUsize, Ordering};

    use d2cnc_mfg_model::{MfgFeatureKind, SurfaceClass};
    use solidcore_ops::affine::{rotation, translation};
    use solidcore_ops::boolean::{boolean, BooleanOp};
    use solidcore_ops::sweep::{self, Curve as SweepCurve};
    use solidcore_ops::{make_box, make_cylinder, Body};
    use solidcore_step::write::product::{self as step_product, ExportBody, Header};

    fn union_solid(a: Body, b: Body) -> Body {
        boolean(a, b, BooleanOp::Union)
            .expect("boolean union failed")
            .expect("boolean union empty")
    }

    fn subtract_solid(a: Body, b: Body) -> Body {
        boolean(a, b, BooleanOp::Subtract)
            .expect("boolean subtract failed")
            .expect("boolean subtract empty")
    }

    fn export_body_to_step_bytes(body: &Body, name: &str) -> Vec<u8> {
        let (record, _order) = body.to_record().expect("to_record");
        let export = ExportBody {
            name: name.to_owned(),
            record: &record,
            color: None,
            faces: vec![],
            layer: String::new(),
            material: None,
        };
        let header = Header {
            file_name: format!("{name}.step"),
            originating_system: "d2o-milling-review-test".into(),
            ..Header::default()
        };
        step_product::bodies(vec![export], &header)
            .expect("STEP export failed")
            .into_bytes()
    }

    fn make_rounded_pocket_cutter(
        cx: f64,
        cy: f64,
        width: f64,
        depth_y: f64,
        r: f64,
        z0: f64,
        z1: f64,
    ) -> Body {
        let h = z1 - z0;
        let bx_a = make_box(
            [cx - width * 0.5 + r, cy - depth_y * 0.5, z0],
            [width - 2.0 * r, depth_y, h],
        )
        .unwrap();
        let bx_b = make_box(
            [cx - width * 0.5, cy - depth_y * 0.5 + r, z0],
            [width, depth_y - 2.0 * r, h],
        )
        .unwrap();
        let mut tool = union_solid(bx_a, bx_b);
        let dx = width * 0.5 - r;
        let dy = depth_y * 0.5 - r;
        for &(sx, sy) in &[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let cyl = make_cylinder([cx + sx * dx, cy + sy * dy, z0], r, h).unwrap();
            tool = union_solid(tool, cyl);
        }
        tool
    }

    /// Proves zero-copy `MfgPartModel` + `DocumentCache` reuse eliminates duplicate STEP parsing.
    #[test]
    fn zero_copy_mfg_model_reuses_step_parse_without_duplicate_parsing() {
        // Unique dimensions so this test's STEP bytes never collide with parallel tests in the same process.
        let part = make_box([0.0, 0.0, 0.0], [73.5, 41.25, 19.75]).unwrap();
        let step_bytes = export_body_to_step_bytes(&part, "zero_copy_milling_reuse");

        let m1 = mfg_model_from_step_bytes(&step_bytes, None).expect("first load");
        let doc_stats_after_first = d2cnc_cad::document_cache_stats();
        let model_stats_after_first = mfg_model_cache_stats();

        let m2 = mfg_model_from_step_bytes(&step_bytes, None).expect("second load");
        let doc_stats_after_second = d2cnc_cad::document_cache_stats();
        let model_stats_after_second = mfg_model_cache_stats();

        assert!(Arc::ptr_eq(&m1, &m2), "second call must return the exact cached Arc<MfgPartModel>");
        assert!(
            Arc::ptr_eq(m1.brep(), m2.brep()),
            "zero-copy Arc<Brep> pointer must be identical"
        );
        assert!(
            doc_stats_after_second.hits > doc_stats_after_first.hits,
            "d2o-occt DocumentCache must record a hit on repeated STEP bytes"
        );
        assert_eq!(
            doc_stats_after_second.misses, doc_stats_after_first.misses,
            "second call must NOT re-parse STEP"
        );
        assert!(
            model_stats_after_second.hits > model_stats_after_first.hits,
            "MfgModelCache must record a hit on repeated STEP bytes"
        );
        assert_eq!(
            model_stats_after_second.misses, model_stats_after_first.misses,
            "second call must NOT rebuild MfgPartModel"
        );

        #[cfg(feature = "solidcore")]
        {
            let (shape, m3) =
                try_shape_from_step_bytes_zero_copy(&step_bytes, None).expect("zero-copy shape");
            assert!(Arc::ptr_eq(&m1, &m3));
            let brep_on_shape = shape.solidcore_brep().expect("shape backed by SolidCore Brep");
            assert!(Arc::ptr_eq(m1.brep(), &brep_on_shape));
        }
    }

    /// Proves prototype-first evaluation on a 6-hole block with 1 obstructed hole runs prototype
    /// evaluation ONCE (5 evaluations saved!), marks 5 open placements `Clear`, and flags the
    /// 1 obstructed placement beside the raised wall with escalated reach!
    #[test]
    fn prototype_first_six_holes_one_obstructed_runs_once_and_flags_wall() {
        let base = make_box([0.0, 0.0, 0.0], [100.0, 60.0, 20.0]).unwrap();
        // Tall raised wall right next to hole (18, 15) only!
        let raised_wall = make_box([0.0, 0.0, 18.0], [12.0, 26.0, 27.0]).unwrap();
        let mut part = union_solid(base, raised_wall);

        for &x in &[18.0, 50.0, 82.0] {
            for &y in &[15.0, 45.0] {
                let drill = make_cylinder([x, y, -2.0], 3.0, 24.0).unwrap();
                part = subtract_solid(part, drill);
            }
        }

        let model = MfgPartModel::from_body(&part).expect("from_body");

        // 1. Verify custom prototype evaluator runs EXACTLY ONCE for the 6 identical holes!
        let hole_eval_calls = AtomicUsize::new(0);
        let evaluated = evaluate_prototypes_with(&model, |proto, _feat| {
            if proto.kind_tag == "hole" {
                hole_eval_calls.fetch_add(1, Ordering::Relaxed);
            }
            proto.placements.len()
        });
        assert_eq!(
            hole_eval_calls.load(Ordering::Relaxed),
            1,
            "6 identical holes must invoke prototype evaluation ONCE"
        );
        assert!(
            evaluated.evaluations_saved >= 5,
            "expected at least 5 evaluations saved, got {}",
            evaluated.evaluations_saved
        );

        // 2. Verify full MillingDedupPlan clearance verdicts & reach escalation!
        let plan = build_milling_dedup_plan(&model);
        let hole_protos: Vec<_> = plan
            .prototypes
            .iter()
            .filter(|p| p.kind_tag == "hole")
            .collect();
        assert_eq!(hole_protos.len(), 1);
        let hole_proto = hole_protos[0];
        assert_eq!(hole_proto.placement_count, 6);
        assert_eq!(hole_proto.operation_family, "drilling");
        assert!((hole_proto.nominal_reach_mm - 20.0).abs() < 0.2);

        let hole_placements: Vec<_> = plan
            .placements
            .iter()
            .filter(|pl| pl.prototype_id == hole_proto.prototype_id)
            .collect();
        assert_eq!(hole_placements.len(), 6);

        let clear: Vec<_> = hole_placements
            .iter()
            .filter(|pl| pl.clearance.is_clear() && !pl.requires_clearance_escalation)
            .collect();
        let obstructed: Vec<_> = hole_placements
            .iter()
            .filter(|pl| pl.clearance.is_obstructed() && pl.requires_clearance_escalation)
            .collect();

        assert_eq!(clear.len(), 5, "expected 5 Clear open holes");
        assert_eq!(obstructed.len(), 1, "expected exactly 1 Obstructed hole next to wall");
        assert_eq!(plan.obstructed_instance_count, 1);

        let near_wall = obstructed[0];
        assert!(
            (near_wall.anchor_mm[0] - 18.0).abs() < 0.5
                && (near_wall.anchor_mm[1] - 15.0).abs() < 0.5,
            "obstructed hole must be the one at (18, 15), got {:?}",
            near_wall.anchor_mm
        );
        match &near_wall.clearance {
            PlacementClearanceVerdict::Obstructed {
                clearance_mm,
                obstructing_face_ids,
                recommended_action,
                ..
            } => {
                assert!(!obstructing_face_ids.is_empty());
                assert!(clearance_mm.expect("clearance_mm") < 5.0);
                assert_eq!(recommended_action, "escalate_extended_reach_or_slim_holder");
            }
            other => panic!("expected Obstructed verdict, got {other:?}"),
        }
        assert!(
            near_wall.effective_reach_mm > hole_proto.nominal_reach_mm + 20.0,
            "obstructed hole reach ({:.2} mm) must escalate past the 25 mm tall wall",
            near_wall.effective_reach_mm
        );
    }

    /// Proves mirrored compound pockets evaluate ONCE, set `reverse_contour_for_climb = true` on
    /// the mirrored placement, and emit `Contains` parent-before-child machining precedence
    /// (rough parent pocket before drilling floor holes / finishing corner fillets)!
    #[test]
    fn mirrored_compound_pockets_evaluate_once_reverse_climb_and_order_contains() {
        let mut part = make_box([-70.0, -40.0, 0.0], [140.0, 80.0, 30.0]).unwrap();
        let left_pocket = make_rounded_pocket_cutter(-35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
        let right_pocket = make_rounded_pocket_cutter(35.0, 0.0, 40.0, 40.0, 5.0, 15.0, 32.0);
        part = subtract_solid(part, left_pocket);
        part = subtract_solid(part, right_pocket);

        // Chiral asymmetric floor holes mirrored across x = 0.
        for &(hx, hy) in &[(-43.0, 6.0), (-28.0, -8.0), (43.0, 6.0), (28.0, -8.0)] {
            let hole = make_cylinder([hx, hy, -2.0], 2.5, 22.0).unwrap();
            part = subtract_solid(part, hole);
        }

        let model = MfgPartModel::from_body(&part).expect("from_body");

        // 1. Prototype evaluator must run ONCE for the mirrored compound pocket pair!
        let pocket_eval_calls = AtomicUsize::new(0);
        let _ = evaluate_prototypes_with(&model, |proto, _feat| {
            if proto.is_compound && proto.kind_tag == "pocket" {
                pocket_eval_calls.fetch_add(1, Ordering::Relaxed);
            }
        });
        assert_eq!(
            pocket_eval_calls.load(Ordering::Relaxed),
            1,
            "mirrored pocket pair must run prototype evaluation ONCE"
        );

        // 2. Verify climb-reversal flag on the mirrored placement!
        let plan = build_milling_dedup_plan(&model);
        let pocket_proto = plan
            .prototypes
            .iter()
            .find(|p| p.is_compound && p.kind_tag == "pocket")
            .expect("missing compound pocket prototype");
        assert_eq!(pocket_proto.placement_count, 2);
        assert!(matches!(pocket_proto.pattern, PatternKind::MirrorPair { .. }));
        assert_eq!(pocket_proto.operation_family, "pocket_milling");
        assert!(pocket_proto.needs_corner_rest_pass);

        let pocket_placements: Vec<_> = plan
            .placements
            .iter()
            .filter(|pl| pl.prototype_id == pocket_proto.prototype_id)
            .collect();
        assert_eq!(pocket_placements.len(), 2);
        assert!(!pocket_placements[0].is_mirrored);
        assert!(!pocket_placements[0].reverse_contour_for_climb);
        assert_eq!(
            pocket_placements[0].cut_direction_policy,
            CutDirectionPolicy::ClimbCanonical
        );
        assert!(pocket_placements[1].is_mirrored);
        assert!(
            pocket_placements[1].reverse_contour_for_climb,
            "mirrored placement must set reverse_contour_for_climb = true"
        );
        assert_eq!(
            pocket_placements[1].cut_direction_policy,
            CutDirectionPolicy::ClimbReversedForMirror
        );
        assert_eq!(plan.mirrored_instance_count, 1);

        // 3. Verify Contains parent-before-child machining precedence!
        let pocket_to_hole_edges: Vec<_> = plan
            .precedence_edges
            .iter()
            .filter(|e| e.parent_kind == "pocket" && e.child_kind == "hole")
            .collect();
        assert_eq!(
            pocket_to_hole_edges.len(),
            4,
            "expected 4 pocket -> floor hole Contains precedence edges"
        );

        let pos: HashMap<u32, usize> = plan
            .machining_order
            .iter()
            .enumerate()
            .map(|(idx, &fid)| (fid, idx))
            .collect();
        for edge in &plan.precedence_edges {
            let p_pos = pos[&edge.parent_feature_id];
            let c_pos = pos[&edge.child_feature_id];
            assert!(
                p_pos < c_pos,
                "parent {} (pos {}) must precede contained child {} (pos {})",
                edge.parent_feature_id,
                p_pos,
                edge.child_feature_id,
                c_pos
            );
        }
    }

    /// Proves `turned_faces_from_mfg_model` backed by `CoaxialAtlas` matches revolved shoulder
    /// fillets (torus) and split interrupted journals cleanly while excluding wrench flats and
    /// eccentric parallel holes.
    #[test]
    fn coaxial_atlas_turned_faces_include_shoulder_torus_and_interrupted_journal() {
        // Revolve a closed XZ profile around +Z to produce:
        // - Ø32 OD cylinder (z = 0..40)
        // - R3.0 concave toroidal shoulder fillet (r=15..12, z=40..43)
        // - Ø24 OD collar (z = 43..55)
        // - Ø20 OD journal (z = 55..90)
        // - Ø10 coaxial ID through-bore (z = 0..90)
        let profile = vec![
            SweepCurve::Line {
                start: [5.0, 0.0, 0.0],
                end: [16.0, 0.0, 0.0],
            },
            SweepCurve::Line {
                start: [16.0, 0.0, 0.0],
                end: [16.0, 0.0, 40.0],
            },
            SweepCurve::Line {
                start: [16.0, 0.0, 40.0],
                end: [15.0, 0.0, 40.0],
            },
            SweepCurve::Arc {
                center: [15.0, 0.0, 43.0],
                axis: [0.0, 1.0, 0.0],
                reference: [0.0, 0.0, -1.0],
                radius: 3.0,
                start: 0.0,
                end: FRAC_PI_2,
            },
            SweepCurve::Line {
                start: [12.0, 0.0, 43.0],
                end: [12.0, 0.0, 55.0],
            },
            SweepCurve::Line {
                start: [12.0, 0.0, 55.0],
                end: [10.0, 0.0, 55.0],
            },
            SweepCurve::Line {
                start: [10.0, 0.0, 55.0],
                end: [10.0, 0.0, 90.0],
            },
            SweepCurve::Line {
                start: [10.0, 0.0, 90.0],
                end: [5.0, 0.0, 90.0],
            },
            SweepCurve::Line {
                start: [5.0, 0.0, 90.0],
                end: [5.0, 0.0, 0.0],
            },
        ];
        let mut shaft = sweep::revolve(&profile, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], TAU, true)
            .expect("revolve stepped shaft with shoulder torus");

        // Mill 2 opposing wrench flats (16 mm A/F) along the full length of the Ø20 journal (z=55..92)
        // -> cleanly splits the Ø20 journal into 2 separate interrupted cylindrical arc faces!
        let flat_pos_x = make_box([8.0, -20.0, 55.0], [4.0, 40.0, 37.0]).unwrap();
        let flat_neg_x = make_box([-12.0, -20.0, 55.0], [4.0, 40.0, 37.0]).unwrap();
        shaft = subtract_solid(shaft, flat_pos_x);
        shaft = subtract_solid(shaft, flat_neg_x);

        // Add a cross-hole along Y at z = 72 and an eccentric axial hole parallel to +Z at (10.5, 0) in the Ø32 flange.
        let xhole = make_cylinder([0.0, 0.0, -20.0], 2.5, 40.0).unwrap();
        let rot_x = rotation([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], FRAC_PI_2).unwrap();
        let shift_z = translation([0.0, 0.0, 72.0]).unwrap();
        xhole.transform(&rot_x).unwrap();
        xhole.transform(&shift_z).unwrap();
        shaft = subtract_solid(shaft, xhole);

        let eccentric_hole = make_cylinder([10.5, 0.0, -2.0], 2.0, 44.0).unwrap();
        shaft = subtract_solid(shaft, eccentric_hole);

        let model = MfgPartModel::from_body(&shaft).expect("from_body");
        let turned_pos_z = turned_faces_from_mfg_model(&model, [0.0, 0.0, 1.0]);
        let turned_neg_z = turned_faces_from_mfg_model(&model, [0.0, 0.0, -1.0]);
        assert_eq!(turned_pos_z, turned_neg_z, "axis sign must not change turned-face set");
        assert!(!turned_pos_z.is_empty());

        // 1. Toroidal shoulder fillet face must be recognized as turned!
        let torus_faces: Vec<_> = model
            .topology()
            .faces
            .iter()
            .filter(|f| f.surface_class == SurfaceClass::Torus)
            .collect();
        assert!(
            !torus_faces.is_empty(),
            "test shaft must contain a toroidal shoulder fillet face"
        );
        for tf in &torus_faces {
            assert!(
                turned_pos_z.contains(&tf.id.0),
                "coaxial shoulder torus {} must be recognized as turned",
                tf.id
            );
        }

        // 2. All split arcs of the interrupted Ø20 journal must be recognized as turned!
        let primary = model
            .coaxial_atlas()
            .primary_turning_axis()
            .expect("primary turning axis");
        let journal_20 = primary
            .radius_buckets
            .iter()
            .find(|b| (b.radius_mm - 10.0).abs() < 0.05)
            .expect("Ø20 interrupted journal bucket");
        assert!(
            journal_20.face_ids.len() >= 2 && journal_20.is_interrupted,
            "expected split interrupted Ø20 arcs: {journal_20:?}"
        );
        for &fid in &journal_20.face_ids {
            assert!(
                turned_pos_z.contains(&fid.0),
                "interrupted Ø20 arc {} must be recognized as turned",
                fid
            );
        }

        // 3. Planar wrench flats and eccentric parallel Ø4 hole must NOT be marked turned!
        let graph = model.feature_graph();
        for feat in &graph.features {
            match &feat.kind {
                MfgFeatureKind::SecondaryTurnMillFeature(_) => {
                    for &fid in &feat.face_ids {
                        assert!(
                            !turned_pos_z.contains(&fid.0),
                            "secondary turn-mill feature {} face {} must NOT be marked turned",
                            feat.label,
                            fid
                        );
                    }
                }
                MfgFeatureKind::Hole(h) if (h.diameter_mm - 4.0).abs() < 0.1 => {
                    for &fid in &feat.face_ids {
                        assert!(
                            !turned_pos_z.contains(&fid.0),
                            "eccentric parallel Ø4 hole face {} must NOT be marked turned",
                            fid
                        );
                    }
                }
                _ => {}
            }
        }

        // 4. 1-based face labels helper matches canonical 0-based indices + 1.
        let labels = turned_face_labels_from_mfg_model(&model, [0.0, 0.0, 1.0]);
        assert_eq!(labels.len(), turned_pos_z.len());
        for &fid in &turned_pos_z {
            assert!(labels.contains(&format!("F{}", fid + 1)));
        }
    }
}
