//! # `d2o-mfg-model` — D2O Native Manufacturing Part Model (Layer 2)
//!
//! Pure-Rust, `#![forbid(unsafe_code)]` Layer 2 manufacturing interrogation model built once per
//! unique canonical solid directly on top of **Layer 1 SolidCore** (`solidcore`,
//! `solidcore-record`, `solidcore-ops`, `solidcore-tess`).
//!
//! - **Tier 0 (Built Upfront):** [`MassAndFrame`], [`FaceAdjacencyGraph`], [`SymmetryMap`],
//!   [`CoaxialAtlas`], and [`SharedTessAndBvh`].
//! - **Tier 1 (Lazy `OnceLock`):** [`SheetWallGraph`], 4-relationship [`FeatureGraph`]
//!   (`Contains`, `Intersects`, `Proximity`, `DatumSymmetryPattern`), and
//!   [`FeatureDeduplication`] (single + compound subgraph & mirror deduplication with
//!   independent per-placement BVH local clearance verification).

#![forbid(unsafe_code)]

pub mod cache;
pub mod clearnc_bridge;
pub mod error;
pub mod ids;
pub mod math;
pub mod model;
pub mod patterns;
pub mod tier0;
pub mod tier1;

#[cfg(test)]
mod tests;

pub use cache::{MfgModelCache, MfgModelCacheStats, MfgModelSummary, RelationCountsSummary};
pub use clearnc_bridge::{
    reverse_contour_with_bulges, ClearncContour2D, ClearncEdgeBreak2D, ClearncMfgBridge,
    ClearncPatternGroup, ClearncPrecedenceEdge, ClearncSlot2D, ClearncTransformHint,
    ClearncUndercut2D, ClearncVertex2D,
};
pub use error::{MfgModelError, Result};
pub use ids::{AxisFamilyId, EdgeId, FaceId, FeatureId, PrototypeId, VertexId};
pub use model::MfgPartModel;
pub use patterns::{
    FeaturePatternClearanceSummary, FeaturePatternDetailsSummary, FeaturePatternGroupSummary,
    FeaturePatternPlacementSummary,
};
pub use tier0::{
    AnalyticParams, AxisFamily, Bvh3D, BvhHit, CoaxialAtlas, CoaxialRadiusBucket, ConvexityBand,
    CurvatureBounds, CurveClass, FaceAdjacencyGraph, LoopRole, MassAndFrame, MaterialSide, MfgEdge,
    MfgFace, MfgLoop, ProximityQueryResult, SharedTessAndBvh, SurfaceClass, SymmetryMap,
    SymmetryPlane, TriangleRange,
};
pub use tier1::{
    BossFeature, ContouredSurfaceFeature, CutoutFeature, DevelopableVerdict, EdgeBreakFeature,
    EdgeBreakKind, FeatureDeduplication, FeatureGraph, FeaturePlacement, FeaturePrototype,
    FeatureRelation, FeatureRelationKind, HoleFeature, HoleKind, InternalFilletFeature,
    LocalClearanceStatus, MfgFeature, MfgFeatureKind, OpposingPlanePair, PatternKind,
    PocketFeature, SecondaryTurnMill, SecondaryTurnMillKind, SheetBend, SheetBendFeature,
    SheetPanel, SheetPanelFeature, SheetWallGraph, SlotFeature, SymmetryLinkKind,
    TurnedSegmentFeature, TurnedSegmentKind,
};
