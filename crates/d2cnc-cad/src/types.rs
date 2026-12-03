use serde::{Deserialize, Serialize};

/// 3D point or vector in millimetres.
pub type Vec3 = [f64; 3];

/// Axis-aligned bounding box in millimetres.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct BoundingBox {
    pub min: Vec3,
    pub max: Vec3,
}

impl BoundingBox {
    pub fn new(min: Vec3, max: Vec3) -> Self {
        Self { min, max }
    }

    pub fn from_points(points: &[Vec3]) -> Option<Self> {
        let first = *points.first()?;
        let mut min = first;
        let mut max = first;
        for p in &points[1..] {
            for axis in 0..3 {
                if p[axis] < min[axis] {
                    min[axis] = p[axis];
                }
                if p[axis] > max[axis] {
                    max[axis] = p[axis];
                }
            }
        }
        Some(Self { min, max })
    }

    pub fn width(&self) -> f64 {
        (self.max[0] - self.min[0]).max(0.0)
    }

    pub fn height(&self) -> f64 {
        (self.max[1] - self.min[1]).max(0.0)
    }

    pub fn depth(&self) -> f64 {
        (self.max[2] - self.min[2]).max(0.0)
    }

    pub fn extents(&self) -> Vec3 {
        [self.width(), self.height(), self.depth()]
    }

    pub fn diagonal(&self) -> f64 {
        let [w, h, d] = self.extents();
        (w * w + h * h + d * d).sqrt()
    }

    pub fn center(&self) -> Vec3 {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }

    pub fn volume(&self) -> f64 {
        self.width() * self.height() * self.depth()
    }

    pub fn intersects(&self, other: &Self, margin_mm: f64) -> bool {
        for axis in 0..3 {
            if self.min[axis] > other.max[axis] + margin_mm
                || other.min[axis] > self.max[axis] + margin_mm
            {
                return false;
            }
        }
        true
    }

    pub fn union(&self, other: &Self) -> Self {
        Self {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }
}

/// Oriented bounding box (OBB) computed via OCCT `BRepBndLib::AddOBB` or principal axes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OrientedBoundingBox {
    pub center: Vec3,
    /// Orthonormal local axes `[x_dir, y_dir, z_dir]`.
    pub axes: [Vec3; 3],
    /// Half-extents along each local axis in mm.
    pub half_extents: Vec3,
    /// Full extents (`2 * half_extents`) in mm.
    pub extents: Vec3,
    pub volume_mm3: f64,
}

/// Assembly-to-stock frame matching D2O's `powder_geometry_nodes._stock_frame`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StockFrame {
    pub schema: u32,
    pub source: String,
    pub units: String,
    pub assembly_to_stock: [[f64; 4]; 4],
    pub finished_bounds_mm: BoundingBox,
}

/// Pure-Rust ASCII STEP header, unit, and product-name metadata.
/// Available in both default (no-OCCT) and `occt` builds.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct StepHeaderMetadata {
    pub file_description: Vec<String>,
    pub file_name: Option<String>,
    pub schema: Option<String>,
    /// Declared length unit from `GLOBAL_UNIT_ASSIGNED_CONTEXT`: `"mm"`, `"cm"`, `"m"`, `"inch"`, `"mixed"`, etc.
    pub declared_unit: Option<String>,
    /// Multiplicative factor from declared unit to millimetres (defaults to `1.0`).
    pub unit_scale_to_mm: f64,
    /// All non-empty `PRODUCT` names in file order.
    pub product_names: Vec<String>,
    /// Leaf part names (excluding assembly parents referenced in `NEXT_ASSEMBLY_USAGE_OCCURRENCE`).
    pub leaf_part_names: Vec<String>,
    /// Count of `#ID=...;` entities in the DATA section.
    pub entity_count: usize,
    /// Approximate bounding box of `CARTESIAN_POINT` coordinates scaled to mm (fallback helper).
    pub cartesian_point_bbox_mm: Option<BoundingBox>,
}

/// Kind of a leaf mesh in D2O's XCAF part tree (`powder_geometry_nodes`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MeshKind {
    Solid,
    Shell,
    Faces,
}

/// Node in the XCAF assembly/part tree matching D2O's `powder_geometry_nodes.part_tree`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct PartTreeNode {
    pub id: String,
    pub name: String,
    #[serde(rename = "meshIndices", default)]
    pub mesh_indices: Vec<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub kind: Option<MeshKind>,
    #[serde(default)]
    pub children: Vec<PartTreeNode>,
}

impl PartTreeNode {
    /// Collect all solid leaf part IDs in depth-first tree order (matches `powder_geometry_nodes.part_ids`).
    pub fn collect_part_ids(&self) -> Vec<String> {
        let mut out = Vec::new();
        self.collect_part_ids_into(&mut out);
        out
    }

    fn collect_part_ids_into(&self, out: &mut Vec<String>) {
        for child in &self.children {
            child.collect_part_ids_into(out);
        }
        if self.children.is_empty()
            && !self.mesh_indices.is_empty()
            && self.kind.unwrap_or(MeshKind::Solid) == MeshKind::Solid
        {
            out.push(self.id.clone());
        }
    }
}

/// Measured properties of one solid or loose mesh extracted from a STEP document.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SolidRecord {
    pub node_id: String,
    pub name: String,
    pub mesh_index: usize,
    pub kind: MeshKind,
    /// True when the solid passes `BRepCheck_Analyzer`, has closed shells, and finite positive area/volume.
    pub exact: bool,
    pub valid_solid: bool,
    pub closed_shells: bool,
    pub solid_count: usize,
    pub face_count: usize,
    pub edge_count: usize,
    pub vertex_count: usize,
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub center_of_mass_mm: Vec3,
    /// Bounding box in the part's own (or principal-axes) frame, in mm.
    pub bounding_box_mm: BoundingBox,
    /// Axis-aligned bounding box in assembly world coordinates, in mm.
    pub assembly_bounds_mm: BoundingBox,
    /// 4x4 homogeneous placement matrix (row-major, translation in mm).
    pub transform: [[f64; 4]; 4],
    /// Optional XCAF surface/generic RGBA color in `[0.0, 1.0]`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub color_rgba: Option<[f32; 4]>,
    /// Principal moments of inertia (mm^5, ascending) when exact.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub principal_moments: Option<Vec3>,
    /// Stock frame transform when exact.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stock_frame: Option<StockFrame>,
}

/// Diagnostics reported during STEP reading and recovery.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct StepReadDiagnostics {
    /// `"xcaf"`, `"step_control_fallback"`, or `"ascii_fallback"`.
    pub reader_mode: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub occt_version: Option<String>,
    #[serde(default)]
    pub warnings: Vec<String>,
    pub has_solids: bool,
    pub total_meshes: usize,
    pub total_solids: usize,
}

/// Complete result of reading a STEP document.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepReadResult {
    /// Coordinate unit of returned geometry (always `"mm"`).
    pub units: String,
    /// Original length unit declared in the STEP file header.
    pub declared_unit: Option<String>,
    pub unit_scale_to_mm: f64,
    pub header: StepHeaderMetadata,
    pub tree: PartTreeNode,
    /// Solid part node IDs in tree order.
    pub part_ids: Vec<String>,
    /// All extracted meshes/solids in `mesh_index` order.
    pub solids: Vec<SolidRecord>,
    pub overall_bounding_box_mm: Option<BoundingBox>,
    pub total_volume_mm3: f64,
    pub total_surface_area_mm2: f64,
    pub total_face_count: usize,
    pub total_edge_count: usize,
    pub total_vertex_count: usize,
    pub diagnostics: StepReadDiagnostics,
}

/// Options controlling `BRepMesh_IncrementalMesh` display/analysis tessellation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TessellationOptions {
    /// Linear chord deflection in mm. `None` uses D2O's display-mesh auto rule:
    /// `clamp(diagonal * 0.005, 0.01, 0.5)`.
    pub linear_deflection_mm: Option<f64>,
    /// Angular deflection in radians (default `0.5`).
    pub angular_deflection_rad: f64,
    /// Whether `linear_deflection_mm` is relative to edge size (default `false`).
    pub relative: bool,
    /// Maximum vertices kept per decimated B-rep edge polyline (default `32`, matches `display_mesh.py`).
    pub max_edge_points: usize,
    /// Whether to include B-rep feature edge polylines (default `true`).
    pub include_edges: bool,
    /// Optional single `node_id` selector. `None` tessellates every mesh in the document.
    pub node_id: Option<String>,
}

impl Default for TessellationOptions {
    fn default() -> Self {
        Self {
            linear_deflection_mm: None,
            angular_deflection_rad: 0.5,
            relative: false,
            max_edge_points: 32,
            include_edges: true,
            node_id: None,
        }
    }
}

/// Tessellated mesh for one part/node matching D2O's `display_mesh.py` layout.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct DisplayMesh {
    pub node_id: String,
    pub name: String,
    pub kind: Option<MeshKind>,
    /// Flat world-space vertex positions in mm (`[x0, y0, z0, ...]`, length = `3 * vertex_count`).
    pub positions: Vec<f32>,
    /// Flat per-vertex unit normals (`[nx0, ny0, nz0, ...]`, length = `3 * vertex_count`).
    pub normals: Vec<f32>,
    /// Flat triangle vertex indices (`[i0, i1, i2, ...]`, length = `3 * triangle_count`).
    pub indices: Vec<u32>,
    /// Per B-rep face `[first_triangle, triangle_count]` in `TopExp_Explorer(TopAbs_FACE)` order.
    pub face_ranges: Vec<[u32; 2]>,
    /// Per-triangle 0-based B-rep face index (length = `triangle_count`).
    pub triangle_face_ids: Vec<u32>,
    /// CSR offsets into `edge_points` (length = `edge_count + 1`).
    pub edge_offsets: Vec<u32>,
    /// Vertex indices forming each B-rep edge polyline.
    pub edge_points: Vec<u32>,
    pub bounding_box_mm: Option<BoundingBox>,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub face_count: usize,
    pub edge_count: usize,
}

/// Complete display mesh output for a STEP document or selected node.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DisplayMeshResult {
    pub units: String,
    pub tree: PartTreeNode,
    pub meshes: Vec<DisplayMesh>,
}

/// Surface geometry classification from OCCT `GeomAbs_SurfaceType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceType {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Bezier,
    BSpline,
    SurfaceOfRevolution,
    SurfaceOfExtrusion,
    Offset,
    Other,
}

/// Curve geometry classification from OCCT `GeomAbs_CurveType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurveType {
    Line,
    Circle,
    Ellipse,
    Hyperbola,
    Parabola,
    Bezier,
    BSpline,
    Offset,
    Other,
}

/// Topological orientation of a B-rep face (`TopAbs_Orientation`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FaceOrientation {
    Forward,
    Reversed,
    Internal,
    External,
}

/// Convexity of a shared B-rep edge between two adjacent faces.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EdgeConvexity {
    Convex,
    Concave,
    Smooth,
    Boundary,
    Unknown,
}

/// Material side of a curved face (e.g. cylinder bore vs external boss).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MaterialSide {
    External,
    Internal,
    Unverified,
}

/// UV surface point/normal/curvature sample on a B-rep face.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct UvSample {
    pub u: f64,
    pub v: f64,
    pub point: Vec3,
    pub normal: Vec3,
    pub min_curvature: f64,
    pub max_curvature: f64,
}

/// Detailed B-rep face record extracted from OCCT.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrepFace {
    /// 0-based face index in `TopExp_Explorer(shape, TopAbs_FACE)` order (`F{id+1}` in D2O).
    pub id: u32,
    pub surface_type: SurfaceType,
    pub orientation: FaceOrientation,
    pub area_mm2: f64,
    pub bounding_box_mm: BoundingBox,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub origin: Option<Vec3>,
    /// Unit axis/normal direction of the underlying analytic surface.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis: Option<Vec3>,
    /// Unit X reference direction (U=0 radial basis) of the underlying analytic surface frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x_dir: Option<Vec3>,
    /// Unit Y reference direction of the underlying analytic surface frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y_dir: Option<Vec3>,
    /// Oriented outward normal evaluated at the face UV midpoint.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub outward_normal: Option<Vec3>,
    /// Cylinder/sphere/cone-ref/torus-major radius in mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f64>,
    /// Torus minor radius in mm.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub minor_radius_mm: Option<f64>,
    /// Cone half-angle in radians.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub semi_angle_rad: Option<f64>,
    pub u_bounds: [f64; 2],
    pub v_bounds: [f64; 2],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub angular_span_deg: Option<f64>,
    pub material_side: MaterialSide,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_curvature: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub max_curvature: Option<f64>,
    /// Smallest concave radius of curvature (`1 / |k_concave|`) in mm if face has concave regions.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_concave_radius_mm: Option<f64>,
    #[serde(default)]
    pub uv_samples: Vec<UvSample>,
    #[serde(default)]
    pub adjacent_face_ids: Vec<u32>,
    #[serde(default)]
    pub edge_ids: Vec<u32>,
    pub wire_count: usize,
}

/// Detailed B-rep edge record extracted from OCCT.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrepEdge {
    /// 0-based edge index in `TopExp::MapShapesAndAncestors(EDGE, FACE)` order (`E{id+1}` in D2O).
    pub id: u32,
    pub curve_type: CurveType,
    pub length_mm: f64,
    pub start_point: Vec3,
    pub end_point: Vec3,
    pub mid_point: Vec3,
    pub closed: bool,
    pub degenerated: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radius_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub center: Option<Vec3>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis: Option<Vec3>,
    pub convexity: EdgeConvexity,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dihedral_angle_deg: Option<f64>,
    #[serde(default)]
    pub adjacent_face_ids: Vec<u32>,
    #[serde(default)]
    pub sample_points: Vec<Vec3>,
}

/// Coaxial cylindrical hole candidate grouped from internal cylindrical faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HoleCandidate {
    pub face_ids: Vec<u32>,
    pub axis_origin: Vec3,
    pub axis_direction: Vec3,
    pub diameter_mm: f64,
    pub depth_mm: f64,
    pub angular_span_deg: f64,
    pub is_full_cylinder: bool,
    pub is_internal: bool,
    pub is_through: bool,
    pub bounding_box_mm: BoundingBox,
}

/// Extracted B-rep topology (faces, edges, adjacency, curvature, and cylindrical holes).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BrepTopology {
    pub node_id: Option<String>,
    pub bounding_box_mm: BoundingBox,
    pub volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub faces: Vec<BrepFace>,
    pub edges: Vec<BrepEdge>,
    pub hole_candidates: Vec<HoleCandidate>,
}

/// Result of `BRepExtrema_DistShapeShape`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DistanceResult {
    pub distance_mm: f64,
    pub point_on_a: Vec3,
    pub point_on_b: Vec3,
    pub solution_count: usize,
}

/// Result of boolean solid interference (`BRepAlgoAPI_Common`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InterferenceResult {
    pub intersects: bool,
    pub common_volume_mm3: f64,
    pub common_surface_area_mm2: f64,
    pub common_bbox_mm: Option<BoundingBox>,
}

/// Result of `BRepClass3d_SolidClassifier`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PointClassification {
    Inside,
    OnBoundary,
    Outside,
    Unknown,
}

/// Result of a ray intersection query against a solid or tessellated mesh.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RayHit {
    pub hit: bool,
    pub distance_mm: f64,
    pub point: Vec3,
    pub normal: Vec3,
    pub face_id: Option<u32>,
    pub triangle_index: Option<u32>,
}

/// Result of a vertical (+Z down) drop-cutter query (ball or flat end mill).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DropCutterResult {
    pub hit: bool,
    /// Cutter tip height `z` in mm.
    pub tip_z_mm: f64,
    pub contact_point: Vec3,
    pub contact_normal: Vec3,
    pub face_id: Option<u32>,
}

/// Estimated fine mesh size matching D2O's `milling_program_check.mesh_estimate` size gate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct MeshEstimate {
    pub estimated_triangles: usize,
    pub coarse_triangles: usize,
    pub face_count: usize,
}

/// One exact primitive of a welding torch or clearance tool (`welding_feasibility._tool_shape`), for
/// `OcctDocument::tool_common_volume`. Vectors are unit vectors in assembly millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ToolPrimitive {
    /// `BRepPrimAPI_MakeCylinder(gp_Ax2(centre, axis), radius, height)`.
    Cylinder { centre: Vec3, axis: Vec3, radius: f64, height: f64 },
    /// `BRepPrimAPI_MakeBox(gp_Ax2(corner, normal, x), sizes)`.
    Box { corner: Vec3, normal: Vec3, x: Vec3, sizes: Vec3 },
    /// The rectangle (lo..hi, zlo..zhi) at the angle `start` from `radial`, revolved by `sweep` about the axis.
    Ring {
        centre: Vec3,
        axis: Vec3,
        radial: Vec3,
        lo: f64,
        hi: f64,
        zlo: f64,
        zhi: f64,
        start: f64,
        sweep: f64,
    },
}

impl ToolPrimitive {
    /// The kind code and the 16 parameters of the C bridge (`d2o_occt_doc_tool_common_volume`).
    pub fn encode(&self) -> (i32, [f64; 16]) {
        let mut p = [0.0_f64; 16];
        match *self {
            ToolPrimitive::Cylinder { centre, axis, radius, height } => {
                p[..3].copy_from_slice(&centre);
                p[3..6].copy_from_slice(&axis);
                p[6] = radius;
                p[7] = height;
                (0, p)
            }
            ToolPrimitive::Box { corner, normal, x, sizes } => {
                p[..3].copy_from_slice(&corner);
                p[3..6].copy_from_slice(&normal);
                p[6..9].copy_from_slice(&x);
                p[9..12].copy_from_slice(&sizes);
                (1, p)
            }
            ToolPrimitive::Ring { centre, axis, radial, lo, hi, zlo, zhi, start, sweep } => {
                p[..3].copy_from_slice(&centre);
                p[3..6].copy_from_slice(&axis);
                p[6..9].copy_from_slice(&radial);
                p[9] = lo;
                p[10] = hi;
                p[11] = zlo;
                p[12] = zhi;
                p[13] = start;
                p[14] = sweep;
                (2, p)
            }
        }
    }
}

/// The curved gap section of two parts (`welding_geometry._curved_gap_lines`, #2257): the gap and the gap
/// vector (part A to part B) when the gap is in range, and the section edges on the faces of part B.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CurvedGapSection {
    pub gap_mm: Option<f64>,
    pub vector: Option<Vec3>,
    #[serde(default)]
    pub edges: Vec<BrepEdge>,
}
