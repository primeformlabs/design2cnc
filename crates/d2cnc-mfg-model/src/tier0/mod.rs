//! Tier 0 core structures built upfront once per unique canonical solid.
//!
//! All structures in Tier 0 are immutable, lightweight, deterministic, and anchored strictly
//! to Layer 1 canonical [`crate::ids::FaceId`] and [`crate::ids::EdgeId`] indices.

pub mod coaxial;
pub mod mass;
pub mod symmetry;
pub mod tess_bvh;
pub mod topology;

pub use coaxial::{AxisFamily, CoaxialAtlas, CoaxialRadiusBucket};
pub use mass::MassAndFrame;
pub use symmetry::{SymmetryMap, SymmetryPlane};
pub use tess_bvh::{Bvh3D, BvhHit, ProximityQueryResult, SharedTessAndBvh, TriangleRange};
pub use topology::{
    AnalyticParams, ConvexityBand, CurvatureBounds, CurveClass, FaceAdjacencyGraph, LoopRole,
    MaterialSide, MfgEdge, MfgFace, MfgLoop, SurfaceClass,
};
