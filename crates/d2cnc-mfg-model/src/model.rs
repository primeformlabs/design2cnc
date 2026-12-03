//! Layer 2 `MfgPartModel`: immutable, `Arc`-shared per unique solid, tiered lazy `OnceLock`
//! manufacturing interrogation model built directly on top of Layer 1 `solidcore_record::brep::Brep`.

use std::sync::{Arc, OnceLock};

use solidcore_ops::Body;
use solidcore_record::brep::Brep;

use crate::error::{MfgModelError, Result};
use crate::tier0::{
    CoaxialAtlas, FaceAdjacencyGraph, MassAndFrame, SharedTessAndBvh, SymmetryMap,
};
use crate::tier1::{FeatureDeduplication, FeatureGraph, SheetWallGraph};

/// Immutable Layer 2 manufacturing part model shared zero-copy per unique canonical solid.
///
/// - **Layer 1 reference:** zero-copy `Arc<solidcore_record::brep::Brep>`.
/// - **Tier 0 (built upfront):** `MassAndFrame`, `FaceAdjacencyGraph`, `SymmetryMap`,
///   `CoaxialAtlas`, and `SharedTessAndBvh` (single `TessPlan`, lazy `Bvh3D`).
/// - **Tier 1 (lazy `OnceLock`):** `SheetWallGraph`, 4-relationship `FeatureGraph`, and
///   `FeatureDeduplication` (single + compound subgraph & mirror deduplication).
#[derive(Debug)]
pub struct MfgPartModel {
    brep: Arc<Brep>,
    // Tier 0 (built upfront)
    mass_and_frame: MassAndFrame,
    topology: FaceAdjacencyGraph,
    symmetry: SymmetryMap,
    coaxial_atlas: CoaxialAtlas,
    tess_bvh: SharedTessAndBvh,
    // Tier 1 (lazy OnceLock, computed on demand)
    sheet_wall_graph: OnceLock<Option<SheetWallGraph>>,
    feature_graph: OnceLock<FeatureGraph>,
    feature_dedup: OnceLock<FeatureDeduplication>,
}

impl MfgPartModel {
    /// Construct a Layer 2 `MfgPartModel` from a zero-copy `Arc<solidcore_record::brep::Brep>`.
    pub fn from_brep(brep: Arc<Brep>) -> Result<Arc<Self>> {
        let (body, order) = Body::from_record(&brep, true)
            .map_err(|e| MfgModelError::InvalidBrep(format!("from_record: {e}")))?;
        Self::build_internal(brep, &body, &order)
    }

    /// Construct a Layer 2 `MfgPartModel` directly from an in-memory `solidcore_ops::Body`.
    pub fn from_body(body: &Body) -> Result<Arc<Self>> {
        let (record, order) = body
            .to_record()
            .map_err(|e| MfgModelError::Geometry(format!("to_record: {e}")))?;
        let brep = Arc::new(record);
        Self::build_internal(brep, body, &order)
    }

    fn build_internal(
        brep: Arc<Brep>,
        body: &Body,
        order: &solidcore_ops::Order,
    ) -> Result<Arc<Self>> {
        let mass_and_frame = MassAndFrame::compute(body, &brep)?;
        let topology = FaceAdjacencyGraph::build(body, order, &brep)?;
        let symmetry = SymmetryMap::detect(&mass_and_frame, &topology);
        let coaxial_atlas = CoaxialAtlas::build(&mass_and_frame, &topology);
        let tess_bvh = SharedTessAndBvh::build(&brep, mass_and_frame.local_aabb_mm.diagonal())?;

        Ok(Arc::new(Self {
            brep,
            mass_and_frame,
            topology,
            symmetry,
            coaxial_atlas,
            tess_bvh,
            sheet_wall_graph: OnceLock::new(),
            feature_graph: OnceLock::new(),
            feature_dedup: OnceLock::new(),
        }))
    }

    /// Zero-copy Layer 1 `Brep` reference.
    #[inline]
    pub fn brep(&self) -> &Arc<Brep> {
        &self.brep
    }

    /// Tier 0 exact mass properties, principal axes, OBB, and stock frame.
    #[inline]
    pub fn mass_and_frame(&self) -> &MassAndFrame {
        &self.mass_and_frame
    }

    /// Tier 0 canonical `FaceAdjacencyGraph` indexed by Layer 1 `FaceId`/`EdgeId`.
    #[inline]
    pub fn topology(&self) -> &FaceAdjacencyGraph {
        &self.topology
    }

    /// Tier 0 global mirror symmetry planes and mirrored face-pair mappings.
    #[inline]
    pub fn symmetry(&self) -> &SymmetryMap {
        &self.symmetry
    }

    /// Tier 0 coaxial axis atlas merging concentric/interrupted surfaces of revolution.
    #[inline]
    pub fn coaxial_atlas(&self) -> &CoaxialAtlas {
        &self.coaxial_atlas
    }

    /// Tier 0 single shared `TessPlan` + lazy `OnceLock<Bvh3D>`.
    #[inline]
    pub fn tess_bvh(&self) -> &SharedTessAndBvh {
        &self.tess_bvh
    }

    /// Tier 1 lazy `SheetWallGraph` (opposing skins, dominant thickness, panels, bends).
    pub fn sheet_wall_graph(&self) -> Option<&SheetWallGraph> {
        self.sheet_wall_graph
            .get_or_init(|| SheetWallGraph::detect(&self.mass_and_frame, &self.topology))
            .as_ref()
    }

    /// Tier 1 lazy 4-relationship manufacturing `FeatureGraph`.
    pub fn feature_graph(&self) -> &FeatureGraph {
        self.feature_graph.get_or_init(|| {
            let sheet = self.sheet_wall_graph();
            FeatureGraph::build(
                &self.mass_and_frame,
                &self.topology,
                &self.symmetry,
                &self.coaxial_atlas,
                sheet,
            )
        })
    }

    /// Tier 1 lazy intra-part single & compound feature + mirror deduplication.
    pub fn feature_dedup(&self) -> &FeatureDeduplication {
        self.feature_dedup.get_or_init(|| {
            let graph = self.feature_graph();
            FeatureDeduplication::compute(graph, &self.topology, &self.symmetry, &self.tess_bvh)
        })
    }

    /// True if the lazy `SheetWallGraph` has been evaluated.
    #[inline]
    pub fn is_sheet_computed(&self) -> bool {
        self.sheet_wall_graph.get().is_some()
    }

    /// True if the lazy `FeatureGraph` has been evaluated.
    #[inline]
    pub fn is_feature_graph_computed(&self) -> bool {
        self.feature_graph.get().is_some()
    }

    /// True if the lazy `FeatureDeduplication` has been evaluated.
    #[inline]
    pub fn is_feature_dedup_computed(&self) -> bool {
        self.feature_dedup.get().is_some()
    }

    /// True if the lazy `Bvh3D` spatial index has been built.
    #[inline]
    pub fn is_bvh_computed(&self) -> bool {
        self.tess_bvh.is_bvh_initialized()
    }
}
