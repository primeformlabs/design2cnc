//! Tier 1 lazy on-demand semantic structures computed via `OnceLock` only when requested.
//!
//! - [`SheetWallGraph`]: opposing skin pairs, dominant thickness, panels, and bends built on
//!   `solidcore_ops::face_pair::{facing_planes, facing_cylinders}`.
//! - [`FeatureGraph`]: 4-relationship manufacturing feature graph (`Contains`, `Intersects`,
//!   `Proximity`, `DatumSymmetryPattern`) with many-to-many `face_to_features` and explicit
//!   `unclassified_faces` coverage proof.
//! - [`FeatureDeduplication`]: intra-part single & compound feature deduplication with
//!   mirror-handedness tracking (`is_mirrored`) and independent per-placement BVH clearance.

pub mod dedup;
pub mod features;
pub mod sheet;

pub use dedup::{
    FeatureDeduplication, FeaturePlacement, FeaturePrototype, LocalClearanceStatus, PatternKind,
};
pub use features::{
    BossFeature, ContouredSurfaceFeature, CutoutFeature, EdgeBreakFeature, EdgeBreakKind,
    FeatureGraph, FeatureRelation, FeatureRelationKind, HoleFeature, HoleKind,
    InternalFilletFeature, MfgFeature, MfgFeatureKind, PocketFeature, SecondaryTurnMill,
    SecondaryTurnMillKind, SheetBendFeature, SheetPanelFeature, SlotFeature, SymmetryLinkKind,
    TurnedSegmentFeature, TurnedSegmentKind,
};
pub use sheet::{
    DevelopableVerdict, OpposingPlanePair, SheetBend, SheetPanel, SheetWallGraph,
};
