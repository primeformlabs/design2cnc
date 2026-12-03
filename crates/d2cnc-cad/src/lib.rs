//! Shared STEP geometry for D2O services, backed by SolidCore.

pub mod ascii_step;
pub mod cache;
pub mod error;
pub mod fingerprint;
pub mod solid_queries;
#[cfg(feature = "solidcore")]
pub mod solidcore_backend;
pub mod types;

use std::path::Path;
use std::sync::Arc;

#[cfg(feature = "solidcore")]
pub use sc_occ;

pub use ascii_step::{parse_step_header, unit_scale_to_mm, INCH_MM};
pub use cache::{clear_document_cache, document_cache_stats, DocumentCacheStats};
#[cfg(feature = "solidcore")]
pub use cache::{cached_solidcore_node_brep_arc, cached_solidcore_node_fingerprint};
pub use error::{OcctError, Result};
pub use fingerprint::*;
pub use solid_queries::{
    drop_cutter_ball_on_mesh, drop_cutter_flat_on_mesh, ray_intersect_mesh, MeshBvh,
};
pub use types::*;

/// Returns whether this build includes the SolidCore backend.
pub const fn is_solidcore_enabled() -> bool {
    cfg!(feature = "solidcore")
}

/// Returns whether this build includes a STEP geometry backend.
pub const fn is_occt_enabled() -> bool {
    cfg!(feature = "solidcore")
}

/// Identifies the geometry backend included in this build.
pub const fn active_kernel_name() -> &'static str {
    if is_solidcore_enabled() {
        "solidcore"
    } else {
        "disabled"
    }
}

/// Returns the default geometry backend's version.
pub fn occt_version() -> Option<&'static str> {
    #[cfg(feature = "solidcore")]
    {
        Some(solidcore_backend::VERSION)
    }
    #[cfg(not(feature = "solidcore"))]
    {
        None
    }
}

#[cfg(feature = "solidcore")]
enum BackendDoc {
    SolidCore(solidcore_backend::SolidCoreDoc),
}

macro_rules! query {
    ($doc:expr, $method:ident($($arg:expr),* $(,)?)) => {{
        #[cfg(feature = "solidcore")]
        match &$doc.inner {
            BackendDoc::SolidCore(inner) => inner.$method($($arg),*),
        }
        #[cfg(not(feature = "solidcore"))]
        {
            let _ = ($($arg,)*);
            Err(OcctError::OcctDisabled)
        }
    }};
}

/// A loaded STEP document. Queries reuse its assembly and geometry.
pub struct OcctDocument {
    header: StepHeaderMetadata,
    #[cfg(feature = "solidcore")]
    inner: BackendDoc,
}

impl std::fmt::Debug for OcctDocument {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("OcctDocument")
            .field("occt_enabled", &is_occt_enabled())
            .field("declared_unit", &self.header.declared_unit)
            .field("product_count", &self.header.product_names.len())
            .finish()
    }
}

impl OcctDocument {
    /// Load a STEP document from raw bytes.
    pub fn from_step_bytes(bytes: &[u8]) -> Result<Self> {
        #[cfg(feature = "solidcore")]
        {
            Self::from_step_bytes_solidcore(bytes)
        }
        #[cfg(not(feature = "solidcore"))]
        {
            let _ = bytes;
            Err(OcctError::OcctDisabled)
        }
    }

    /// Load a STEP document from raw bytes via the process-wide SHA-256 single-flight cache.
    pub fn from_step_bytes_cached(bytes: &[u8]) -> Result<Arc<Self>> {
        cache::load_cached_default(bytes)
    }

    /// Load a STEP document with SolidCore via the process-wide SHA-256 single-flight cache.
    #[cfg(feature = "solidcore")]
    pub fn from_step_bytes_solidcore_cached(bytes: &[u8]) -> Result<Arc<Self>> {
        cache::load_cached_solidcore(bytes)
    }

    /// Load a STEP document with SolidCore.
    #[cfg(feature = "solidcore")]
    pub fn from_step_bytes_solidcore(bytes: &[u8]) -> Result<Self> {
        let header = parse_step_header(bytes);
        let doc = solidcore_backend::SolidCoreDoc::from_step_bytes(bytes, &header)?;
        Ok(Self {
            header,
            inner: BackendDoc::SolidCore(doc),
        })
    }

    /// Load a STEP document with optional stored part ids (`step_part_nodes.node_ids`).
    pub fn from_step_bytes_with_ids(bytes: &[u8], stored_ids: &[String]) -> Result<Self> {
        #[cfg(feature = "solidcore")]
        {
            let _ = stored_ids;
            Self::from_step_bytes_solidcore(bytes)
        }
        #[cfg(not(feature = "solidcore"))]
        {
            let _ = (bytes, stored_ids);
            Err(OcctError::OcctDisabled)
        }
    }

    /// Load a STEP document with optional stored part ids via the process-wide SHA-256 single-flight cache.
    pub fn from_step_bytes_with_ids_cached(
        bytes: &[u8],
        stored_ids: &[String],
    ) -> Result<Arc<Self>> {
        if stored_ids.is_empty() || cfg!(feature = "solidcore") {
            Self::from_step_bytes_cached(bytes)
        } else {
            Self::from_step_bytes_with_ids(bytes, stored_ids).map(Arc::new)
        }
    }

    /// Return the selected SolidCore B-rep in world millimetres and its row-major placement.
    /// With no selector, return the whole document and the identity for a multi-part document.
    #[cfg(feature = "solidcore")]
    pub fn solidcore_node_brep(
        &self,
        node_id: Option<&str>,
    ) -> Result<(solidcore_record::brep::Brep, [[f64; 4]; 4])> {
        match &self.inner {
            BackendDoc::SolidCore(inner) => inner.node_brep(node_id),
        }
    }

    /// Zero-copy accessor returning a shared `Arc<solidcore_record::brep::Brep>` and its row-major
    /// 4x4 placement matrix for `node_id` (or the merged document when `node_id` is `None`).
    #[cfg(feature = "solidcore")]
    pub fn solidcore_node_brep_arc(
        &self,
        node_id: Option<&str>,
    ) -> Result<(Arc<solidcore_record::brep::Brep>, [[f64; 4]; 4])> {
        match &self.inner {
            BackendDoc::SolidCore(inner) => inner.node_brep_arc(node_id),
        }
    }

    /// Compute the two-stage [`SolidFingerprint`] (`pricing_key`, `manufacturing_key`, etc.) for
    /// `node_id` directly from the cached SolidCore document without re-parsing STEP.
    #[cfg(feature = "solidcore")]
    pub fn solidcore_node_fingerprint(&self, node_id: &str) -> Result<SolidFingerprint> {
        match &self.inner {
            BackendDoc::SolidCore(inner) => inner.node_fingerprint(&self.header, node_id),
        }
    }

    /// Compute two-stage assembly deduplication (`pricing_key` + `manufacturing_key`) across all
    /// solids in the SolidCore document without re-parsing STEP.
    #[cfg(feature = "solidcore")]
    pub fn solidcore_assembly_deduplication(&self) -> Result<AssemblyDeduplication> {
        match &self.inner {
            BackendDoc::SolidCore(inner) => inner.assembly_deduplication(&self.header),
        }
    }

    /// Borrow the underlying [`solidcore_backend::SolidCoreDoc`] when this document uses SolidCore.
    #[cfg(feature = "solidcore")]
    pub fn as_solidcore_doc(&self) -> Option<&solidcore_backend::SolidCoreDoc> {
        match &self.inner {
            BackendDoc::SolidCore(inner) => Some(inner),
        }
    }

    /// Load a STEP document from a file on disk.
    pub fn from_step_file(path: impl AsRef<Path>) -> Result<Self> {
        let bytes = std::fs::read(path)?;
        Self::from_step_bytes(&bytes)
    }

    /// Pure-Rust STEP header/unit/product metadata parsed at load time.
    pub fn header(&self) -> &StepHeaderMetadata {
        &self.header
    }

    /// Extract the full assembly tree, per-solid metrics, bounding boxes, and diagnostics.
    pub fn read_summary(&self) -> Result<StepReadResult> {
        query!(self, read_summary(&self.header))
    }

    /// List all solid part node IDs in tree order.
    pub fn node_ids(&self) -> Result<Vec<String>> {
        #[cfg(feature = "solidcore")]
        {
            match &self.inner {
                BackendDoc::SolidCore(inner) => Ok(inner.node_ids()),
            }
        }
        #[cfg(not(feature = "solidcore"))]
        {
            Ok(self.read_summary()?.part_ids)
        }
    }

    /// Export a single solid/node (`"0.0"`, `"0.0.1"`, numeric mesh index, or `"__body__"`) to STEP bytes.
    pub fn export_node_step(&self, node_id: &str) -> Result<Vec<u8>> {
        query!(self, export_node_step(node_id))
    }

    /// Return an owned `sc_occ::TopoDS::TopoDS_Shape` for direct low-level geometry operations.
    #[cfg(feature = "solidcore")]
    pub fn node_shape(&self, node_id: Option<&str>) -> Result<sc_occ::TopoDS::TopoDS_Shape> {
        match &self.inner {
            BackendDoc::SolidCore(inner) => {
                let (brep, _placement) = inner.node_brep_arc(node_id)?;
                Ok(sc_occ::TopoDS::TopoDS_Shape::from_solidcore_brep(brep))
            }
        }
    }

    /// Tessellate the document (or a single `opts.node_id`) into D2O display meshes with
    /// per-face triangle ranges and B-rep feature edge polylines.
    pub fn tessellate_display_mesh(&self, opts: &TessellationOptions) -> Result<DisplayMeshResult> {
        query!(self, tessellate(opts))
    }

    /// Extract B-rep faces, edges, convexity, UV curvature samples, and cylindrical hole candidates.
    pub fn extract_brep_topology(&self, node_id: Option<&str>) -> Result<BrepTopology> {
        query!(self, extract_brep_topology(node_id))
    }

    /// Estimate the fine-mesh triangle count from a fast coarse mesh (matches `milling_program_check.mesh_estimate`).
    pub fn estimate_fine_mesh_triangles(
        &self,
        node_id: Option<&str>,
        tolerance_mm: f64,
    ) -> Result<MeshEstimate> {
        query!(self, estimate_mesh(node_id, tolerance_mm))
    }

    /// Exact minimum distance and closest points between two nodes (`BRepExtrema_DistShapeShape`).
    pub fn min_distance(&self, node_a: &str, node_b: &str) -> Result<DistanceResult> {
        query!(self, min_distance(node_a, node_b))
    }

    /// Exact minimum distance between a specific B-rep face on `node_a` and a face on `node_b`.
    pub fn min_distance_faces(
        &self,
        node_a: &str,
        face_a: u32,
        node_b: &str,
        face_b: u32,
    ) -> Result<DistanceResult> {
        query!(self, min_distance_faces(node_a, face_a, node_b, face_b))
    }

    /// Exact minimum distance from a 3D point (mm) to a node's shape.
    pub fn min_distance_to_point(
        &self,
        node_id: Option<&str>,
        point: Vec3,
    ) -> Result<DistanceResult> {
        query!(self, min_distance_to_point(node_id, point))
    }

    /// Solid interference / boolean common volume (`BRepAlgoAPI_Common`) between two nodes.
    pub fn interference(&self, node_a: &str, node_b: &str) -> Result<InterferenceResult> {
        query!(self, interference(node_a, node_b))
    }

    /// Point-in-solid classification (`BRepClass3d_SolidClassifier`).
    pub fn classify_point(
        &self,
        node_id: Option<&str>,
        point: Vec3,
        tolerance_mm: f64,
    ) -> Result<PointClassification> {
        query!(self, classify_point(node_id, point, tolerance_mm))
    }

    /// Exact B-rep ray intersection (`BRepIntCurveSurface_Inter`).
    pub fn ray_intersect(
        &self,
        node_id: Option<&str>,
        origin: Vec3,
        direction: Vec3,
    ) -> Result<RayHit> {
        query!(self, ray_intersect(node_id, origin, direction))
    }

    /// Legacy welding helper (retired with OpenCASCADE bridge; callers fall back gracefully).
    pub fn face_line_hits(
        &self,
        node_id: Option<&str>,
        face_index: u32,
        origin: Vec3,
        direction: Vec3,
        tolerance_mm: f64,
    ) -> Result<Vec<f64>> {
        let _ = (node_id, face_index, origin, direction, tolerance_mm);
        Err(OcctError::OcctDisabled)
    }

    /// Legacy welding helper (retired with OpenCASCADE bridge; callers fall back gracefully).
    pub fn tool_common_volume(&self, node_id: Option<&str>, tool: &[ToolPrimitive]) -> Result<f64> {
        let _ = (node_id, tool);
        Err(OcctError::OcctDisabled)
    }

    /// Legacy welding helper (retired with OpenCASCADE bridge; callers fall back gracefully).
    pub fn segment_near_faces(
        &self,
        node_id: Option<&str>,
        start: Vec3,
        end: Vec3,
        face_indices: &[u32],
        reach_mm: f64,
    ) -> Result<bool> {
        let _ = (node_id, start, end, face_indices, reach_mm);
        Err(OcctError::OcctDisabled)
    }

    /// Legacy welding helper (retired with OpenCASCADE bridge; callers fall back gracefully).
    pub fn curved_gap_section(
        &self,
        node_a: &str,
        node_b: &str,
        faces_a: &[u32],
        faces_b: &[u32],
        limit_mm: f64,
        tolerance_mm: f64,
    ) -> Result<CurvedGapSection> {
        let _ = (node_a, node_b, faces_a, faces_b, limit_mm, tolerance_mm);
        Err(OcctError::OcctDisabled)
    }

    /// Vertical (-Z) ball-end-mill drop-cutter against a node's tessellated surface.
    pub fn drop_cutter_ball(
        &self,
        node_id: Option<&str>,
        x: f64,
        y: f64,
        ball_radius_mm: f64,
        deflection_mm: f64,
    ) -> Result<DropCutterResult> {
        let opts = TessellationOptions {
            linear_deflection_mm: Some(deflection_mm.max(1e-4)),
            angular_deflection_rad: 0.25,
            relative: false,
            max_edge_points: 0,
            include_edges: false,
            node_id: node_id.map(ToString::to_string),
        };
        let res = self.tessellate_display_mesh(&opts)?;
        let mut best = DropCutterResult {
            hit: false,
            tip_z_mm: f64::NEG_INFINITY,
            contact_point: [0.0, 0.0, 0.0],
            contact_normal: [0.0, 0.0, 1.0],
            face_id: None,
        };
        for mesh in &res.meshes {
            let candidate = drop_cutter_ball_on_mesh(mesh, x, y, ball_radius_mm);
            if candidate.hit && (!best.hit || candidate.tip_z_mm > best.tip_z_mm) {
                best = candidate;
            }
        }
        Ok(best)
    }

    /// Axis-aligned bounding box of a node (or whole document) in assembly coordinates (mm).
    pub fn bounding_box(&self, node_id: Option<&str>) -> Result<BoundingBox> {
        query!(self, bounding_box(node_id))
    }

    /// Oriented bounding box (OBB) of a node (or whole document) via `BRepBndLib::AddOBB`.
    pub fn oriented_bounding_box(&self, node_id: Option<&str>) -> Result<OrientedBoundingBox> {
        query!(self, oriented_bounding_box(node_id))
    }
}

// ---------------------------------------------------------------------------
// Top-level one-shot convenience functions
// ---------------------------------------------------------------------------

/// Read a STEP buffer and return its assembly tree, solids, bounding boxes, and diagnostics.
pub fn read_step_bytes(bytes: &[u8]) -> Result<StepReadResult> {
    let doc = OcctDocument::from_step_bytes_cached(bytes)?;
    doc.read_summary()
}

/// Read a STEP file from disk and return its assembly tree, solids, bounding boxes, and diagnostics.
pub fn read_step_file(path: impl AsRef<Path>) -> Result<StepReadResult> {
    let bytes = std::fs::read(path)?;
    read_step_bytes(&bytes)
}

/// Export one node/solid from a STEP buffer as STEP bytes.
pub fn export_node_step(step_bytes: &[u8], node_id: &str) -> Result<Vec<u8>> {
    let doc = OcctDocument::from_step_bytes_cached(step_bytes)?;
    doc.export_node_step(node_id)
}

/// Export a `sc_occ::TopoDS::TopoDS_Shape` to AP214 millimetre STEP bytes.
#[cfg(feature = "solidcore")]
pub fn export_shape_step(shape: &sc_occ::TopoDS::TopoDS_Shape) -> Result<Vec<u8>> {
    let mut writer = sc_occ::STEPControl::STEPControl_Writer::new();
    let status = writer
        .Transfer(shape, sc_occ::STEPControl::STEPControl_AsIs)
        .map_err(|e| OcctError::ExportFailed(format!("STEP transfer failed: {e}")))?;
    if status != sc_occ::IFSelect::IFSelect_ReturnStatus::IFSelect_RetDone {
        return Err(OcctError::ExportFailed(
            "STEP transfer produced no transferable solids".into(),
        ));
    }
    writer
        .write_to_bytes("part.step")
        .map_err(|e| OcctError::ExportFailed(format!("STEP export failed: {e}")))
}

/// Tessellate a STEP buffer into D2O display meshes.
pub fn tessellate_display_mesh(
    step_bytes: &[u8],
    opts: &TessellationOptions,
) -> Result<DisplayMeshResult> {
    let doc = OcctDocument::from_step_bytes_cached(step_bytes)?;
    doc.tessellate_display_mesh(opts)
}

/// Extract B-rep topology (faces, edges, curvature, holes) from a STEP buffer.
pub fn extract_brep_topology(step_bytes: &[u8], node_id: Option<&str>) -> Result<BrepTopology> {
    let doc = OcctDocument::from_step_bytes_cached(step_bytes)?;
    doc.extract_brep_topology(node_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_STEP: &[u8] = br#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('D2O sample part'),'2;1');
FILE_NAME('bracket.step','2026-11-25T00:00:00',('D2O'),('D2O'),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#10=PRODUCT('TopAssembly','TopAssembly','',(#11));
#11=PRODUCT_CONTEXT('',#12,'mechanical');
#12=APPLICATION_CONTEXT('automotive design');
#13=PRODUCT_DEFINITION_FORMATION('','',#10);
#14=PRODUCT_DEFINITION('','',#13,#15);
#20=PRODUCT('BracketPlate','BracketPlate','',(#11));
#21=PRODUCT_DEFINITION_FORMATION('','',#20);
#22=PRODUCT_DEFINITION('','',#21,#15);
#30=PRODUCT('SpacerBush','SpacerBush','',(#11));
#31=PRODUCT_DEFINITION_FORMATION('','',#30);
#32=PRODUCT_DEFINITION('','',#31,#15);
#40=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','','',#14,#22,$);
#41=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','','',#14,#32,$);
#50=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#51=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#50))REPRESENTATION_CONTEXT('',''));
#60=CARTESIAN_POINT('',(0.,0.,0.));
#61=CARTESIAN_POINT('',(100.,50.,10.));
ENDSEC;
END-ISO-10303-21;
"#;

    const INCH_STEP: &[u8] = br#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Inch part'),'2;1');
FILE_NAME('inch_part.step','2026-11-25T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=PRODUCT('InchBlock','InchBlock','',());
#2=(CONVERSION_BASED_UNIT('INCH',#3)LENGTH_UNIT()NAMED_UNIT(#4));
#5=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#2))REPRESENTATION_CONTEXT('',''));
#6=CARTESIAN_POINT('',(0.,0.,0.));
#7=CARTESIAN_POINT('',(2.,1.,0.5));
ENDSEC;
END-ISO-10303-21;
"#;

    #[test]
    fn ascii_step_header_and_products_mm() {
        let meta = parse_step_header(SAMPLE_STEP);
        assert_eq!(meta.file_name.as_deref(), Some("bracket.step"));
        assert_eq!(meta.declared_unit.as_deref(), Some("mm"));
        assert!((meta.unit_scale_to_mm - 1.0).abs() < 1e-9);
        assert_eq!(
            meta.product_names,
            vec!["TopAssembly", "BracketPlate", "SpacerBush"]
        );
        assert_eq!(meta.leaf_part_names, vec!["BracketPlate", "SpacerBush"]);
        let bbox = meta.cartesian_point_bbox_mm.expect("bbox");
        assert!((bbox.width() - 100.0).abs() < 1e-9);
        assert!((bbox.height() - 50.0).abs() < 1e-9);
        assert!((bbox.depth() - 10.0).abs() < 1e-9);
    }

    #[test]
    fn ascii_step_inch_unit_scaling() {
        let meta = parse_step_header(INCH_STEP);
        assert_eq!(meta.declared_unit.as_deref(), Some("inch"));
        assert!((meta.unit_scale_to_mm - 25.4).abs() < 1e-9);
        let bbox = meta.cartesian_point_bbox_mm.expect("bbox");
        assert!((bbox.width() - 50.8).abs() < 1e-6);
        assert!((bbox.height() - 25.4).abs() < 1e-6);
        assert!((bbox.depth() - 12.7).abs() < 1e-6);
    }

    #[test]
    fn pure_rust_mesh_raycast_and_drop_cutter() {
        // Unit square at z = 10.0 mm in [0..20] x [0..20]
        let mesh = DisplayMesh {
            node_id: "0.0".into(),
            name: "Plate".into(),
            kind: Some(MeshKind::Solid),
            positions: vec![
                0.0, 0.0, 10.0, 20.0, 0.0, 10.0, 20.0, 20.0, 10.0, 0.0, 20.0, 10.0,
            ],
            normals: vec![0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0],
            indices: vec![0, 1, 2, 0, 2, 3],
            face_ranges: vec![[0, 2]],
            triangle_face_ids: vec![0, 0],
            edge_offsets: vec![0],
            edge_points: vec![],
            bounding_box_mm: Some(BoundingBox::new([0.0, 0.0, 10.0], [20.0, 20.0, 10.0])),
            vertex_count: 4,
            triangle_count: 2,
            face_count: 1,
            edge_count: 0,
        };

        let hit = ray_intersect_mesh(&mesh, [5.0, 5.0, 25.0], [0.0, 0.0, -1.0]);
        assert!(hit.hit);
        assert!((hit.distance_mm - 15.0).abs() < 1e-6);
        assert!((hit.point[2] - 10.0).abs() < 1e-6);
        assert_eq!(hit.face_id, Some(0));

        let ball = drop_cutter_ball_on_mesh(&mesh, 10.0, 10.0, 3.0);
        assert!(ball.hit);
        assert!((ball.tip_z_mm - 10.0).abs() < 1e-6);

        // Edge drop: 1.5 mm past edge with R=3 ball -> dz = sqrt(9 - 2.25) = 2.598076, tip_z = 10 + 2.598076 - 3
        let edge_ball = drop_cutter_ball_on_mesh(&mesh, 21.5, 10.0, 3.0);
        assert!(edge_ball.hit);
        let expected_tip = 10.0 + (9.0_f64 - 2.25).sqrt() - 3.0;
        assert!((edge_ball.tip_z_mm - expected_tip).abs() < 1e-5);

        let flat = drop_cutter_flat_on_mesh(&mesh, 21.5, 10.0, 3.0);
        assert!(flat.hit);
        assert!((flat.tip_z_mm - 10.0).abs() < 1e-6);
    }

    #[cfg(not(feature = "solidcore"))]
    #[test]
    fn disabled_mode_returns_occt_disabled() {
        assert!(!is_occt_enabled());
        assert_eq!(occt_version(), None);
        let err = read_step_bytes(SAMPLE_STEP).unwrap_err();
        assert!(matches!(err, OcctError::OcctDisabled));
    }
}
