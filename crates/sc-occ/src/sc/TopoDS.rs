//! Pure-Rust `OCC.Core.TopoDS` (`TopoDS_Shape`, subtypes, `ShapeBody` SolidCore backing, and
//! `topods` cast helpers).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::gp_Trsf;
use crate::sc::TopAbs::{
    TopAbs_Compose, TopAbs_Orientation, TopAbs_Reverse, TopAbs_ShapeEnum, TopAbs_COMPOUND,
    TopAbs_COMPSOLID, TopAbs_EDGE, TopAbs_FACE, TopAbs_FORWARD, TopAbs_SHAPE, TopAbs_SHELL,
    TopAbs_SOLID, TopAbs_VERTEX, TopAbs_WIRE,
};
use crate::sc::TopLoc::TopLoc_Location;
use solidcore_ops::query::Query;
use solidcore_ops::{Body, Order};
use solidcore_record::brep::{
    Brep, Curve, Curve2, EdgeUseRef, Face, Frame, Loop, OrientedFace, Region, Shell, Surface,
};
use std::collections::hash_map::DefaultHasher;
use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

static NEXT_ID: AtomicU64 = AtomicU64::new(1);

pub(crate) fn next_unique_id() -> u64 {
    NEXT_ID.fetch_add(1, Ordering::Relaxed)
}

/// Cached triangulation for a single face (1-based OCCT indexing on read via `Poly_Triangulation`).
///
/// `uv_nodes` and `edge_polygons` are computed lazily on first access (`HasUVNodes`/`UVNode` or
/// `BRep_Tool::PolygonOnTriangulation`), so pure mesh consumers like `part_mesh` / `mesh_estimate`
/// pay zero NURBS point-projection or O(E*N) edge-polygon cost.
#[derive(Debug)]
pub(crate) struct FaceTriangulation {
    pub(crate) nodes: Vec<[f64; 3]>,
    /// 0-based indices into `nodes`.
    pub(crate) triangles: Vec<[usize; 3]>,
    /// Recorded chord deflection of this triangulation.
    pub(crate) deflection: f64,
    /// Optional owning B-Rep and face index for lazy UV / edge polygon evaluation.
    pub(crate) brep_face: Option<(Arc<Brep>, usize)>,
    /// Optional per-node `(u, v)` surface parameters matching `BRepAdaptor_Surface`.
    pub(crate) uv_nodes: OnceLock<Vec<[f64; 2]>>,
    /// Per-body-edge ordered 0-based indices into `nodes` (`BRep_Tool::PolygonOnTriangulation`).
    pub(crate) edge_polygons: OnceLock<HashMap<usize, Vec<usize>>>,
}

impl FaceTriangulation {
    pub(crate) fn uv_nodes(&self) -> &[[f64; 2]] {
        self.uv_nodes.get_or_init(|| match &self.brep_face {
            Some((brep, face_idx)) => {
                crate::sc::BRepMesh::build_face_uv_nodes(brep, *face_idx, &self.nodes)
            }
            None => Vec::new(),
        })
    }

    pub(crate) fn edge_polygons(&self) -> &HashMap<usize, Vec<usize>> {
        self.edge_polygons.get_or_init(|| match &self.brep_face {
            Some((brep, face_idx)) => crate::sc::BRepMesh::build_face_edge_polygons_for_brep(
                brep,
                *face_idx,
                &self.nodes,
                self.deflection,
            ),
            None => HashMap::new(),
        })
    }
}

/// Optional STEP origin metadata attached to a `ShapeBody` when imported from STEP.
#[derive(Debug, Clone, Default)]
pub(crate) struct StepShapeMeta {
    pub(crate) item_id: u64,
    pub(crate) name: String,
    pub(crate) face_origin: Vec<u64>,
    pub(crate) edge_origin: Vec<Option<u64>>,
    pub(crate) sheet: bool,
}

/// Shared SolidCore B-Rep backing a Solid / Shell / Face / Wire / Edge / Vertex family.
#[derive(Debug)]
pub(crate) struct ShapeBody {
    pub(crate) body_id: u64,
    pub(crate) brep: Arc<Brep>,
    kernel_body: Arc<OnceLock<Result<(Arc<Body>, Order), String>>>,
    pub(crate) checked_valid: Arc<OnceLock<bool>>,
    /// Cached `(area, centroid)` per face index (computed in one mutable pass without per-face rollback snapshots).
    pub(crate) face_surface_props: Arc<OnceLock<Vec<Option<(f64, [f64; 3])>>>>,
    pub(crate) face_meshes: Mutex<Option<Vec<Option<Arc<FaceTriangulation>>>>>,
    pub(crate) step_meta: Option<Arc<StepShapeMeta>>,
    /// Synthesized OCCT-compatible degenerate closing edges for singular UV gaps
    /// (Cone apex / Sphere poles), keyed by `(face_idx, loop_idx)` -> `Vec<(after_edge_pos, edge)>`.
    pub(crate) degen_edges: Mutex<HashMap<(usize, usize), Vec<(usize, Arc<StandaloneEdgeData>)>>>,
}

impl ShapeBody {
    /// Wrap a portable `solidcore_record::brep::Brep` (kernel `Body` materialized lazily on demand).
    pub(crate) fn from_brep(brep: Brep, step_meta: Option<Arc<StepShapeMeta>>) -> Arc<Self> {
        Self::from_brep_arc(Arc::new(brep), step_meta)
    }

    /// Zero-copy wrap of an `Arc<solidcore_record::brep::Brep>`.
    pub(crate) fn from_brep_arc(
        brep: Arc<Brep>,
        step_meta: Option<Arc<StepShapeMeta>>,
    ) -> Arc<Self> {
        Arc::new(Self {
            body_id: next_unique_id(),
            brep,
            kernel_body: Arc::new(OnceLock::new()),
            checked_valid: Arc::new(OnceLock::new()),
            face_surface_props: Arc::new(OnceLock::new()),
            face_meshes: Mutex::new(None),
            step_meta,
            degen_edges: Mutex::new(HashMap::new()),
        })
    }

    /// Wrap an already-built `solidcore_ops::Body` (extracts its `Brep` record + `Order` immediately).
    pub(crate) fn from_body(body: Body) -> OccResult<Arc<Self>> {
        let (brep, order) = body
            .to_record()
            .map_err(|e| OccError::Runtime(format!("SolidCore Body::to_record: {e}")))?;
        let lock = OnceLock::new();
        let _ = lock.set(Ok((Arc::new(body), order)));
        Ok(Arc::new(Self {
            body_id: next_unique_id(),
            brep: Arc::new(brep),
            kernel_body: Arc::new(lock),
            checked_valid: Arc::new(OnceLock::new()),
            face_surface_props: Arc::new(OnceLock::new()),
            face_meshes: Mutex::new(None),
            step_meta: None,
            degen_edges: Mutex::new(HashMap::new()),
        }))
    }

    /// Wrap an already-built `(Body, Order, Brep)` triple with zero redundant conversion.
    pub(crate) fn from_body_and_record(
        body: Body,
        order: Order,
        brep: Brep,
        step_meta: Option<Arc<StepShapeMeta>>,
    ) -> Arc<Self> {
        Self::from_arc_body_and_record(Arc::new(body), order, Arc::new(brep), step_meta)
    }

    /// Zero-copy wrap of an already-shared `(Arc<Body>, Order, Arc<Brep>)` triple (e.g. from D2O's `DocumentCache`).
    pub(crate) fn from_arc_body_and_record(
        body: Arc<Body>,
        order: Order,
        brep: Arc<Brep>,
        step_meta: Option<Arc<StepShapeMeta>>,
    ) -> Arc<Self> {
        let lock = OnceLock::new();
        let _ = lock.set(Ok((body, order)));
        Arc::new(Self {
            body_id: next_unique_id(),
            brep,
            kernel_body: Arc::new(lock),
            checked_valid: Arc::new(OnceLock::new()),
            face_surface_props: Arc::new(OnceLock::new()),
            face_meshes: Mutex::new(None),
            step_meta,
            degen_edges: Mutex::new(HashMap::new()),
        })
    }

    /// Access (or lazily build) the live SolidCore kernel `Body` and its record `Order`.
    pub(crate) fn body_and_order(&self) -> OccResult<(&Body, &Order)> {
        let res = self.kernel_body.get_or_init(|| {
            // Try skip_heal=true first for STEP-imported records, falling back to healed import.
            Body::from_record(&self.brep, true)
                .or_else(|_| Body::from_record(&self.brep, false))
                .map(|(b, o)| (Arc::new(b), o))
                .map_err(|e| e.to_string())
        });
        match res {
            Ok((body, order)) => Ok((body.as_ref(), order)),
            Err(msg) => Err(OccError::Runtime(format!(
                "SolidCore Body::from_record failed: {msg}"
            ))),
        }
    }

    /// Access (or lazily build) the shared `Arc<Body>` with zero copy.
    pub(crate) fn body_arc(&self) -> OccResult<Arc<Body>> {
        let _ = self.body_and_order()?;
        let res = self.kernel_body.get().expect("initialized by body_and_order");
        match res {
            Ok((body, _)) => Ok(Arc::clone(body)),
            Err(msg) => Err(OccError::Runtime(msg.clone())),
        }
    }

    /// Return a deep copy of the live SolidCore `Body` (for mutating ops like booleans/transforms).
    pub(crate) fn cloned_body(&self) -> OccResult<Body> {
        let (body, _) = self.body_and_order()?;
        body.copy()
            .map_err(|e| OccError::Runtime(format!("SolidCore Body::copy failed: {e}")))
    }

    /// Build a `solidcore_ops::query::Query` borrowing this body's `Brep`.
    pub(crate) fn query(&self) -> Query<'_> {
        Query::new(&self.brep)
    }

    /// Lightweight copy with a fresh `body_id` and empty `face_meshes` cache, sharing the
    /// immutable `brep` and `kernel_body` `Arc`s (used by `BRepBuilderAPI_Copy` and identity transforms).
    pub(crate) fn shallow_clone(&self) -> Arc<Self> {
        Arc::new(Self {
            body_id: next_unique_id(),
            brep: Arc::clone(&self.brep),
            kernel_body: Arc::clone(&self.kernel_body),
            checked_valid: Arc::clone(&self.checked_valid),
            face_surface_props: Arc::clone(&self.face_surface_props),
            face_meshes: Mutex::new(None),
            step_meta: self.step_meta.clone(),
            degen_edges: Mutex::new(HashMap::new()),
        })
    }

    /// Return a new `ShapeBody` transformed by `trsf`.
    ///
    /// For proper (right-handed, unit-scale) rigid motions, transforms the portable
    /// `solidcore_record::brep::Brep` analytically in pure Rust (leaving `kernel_body`
    /// lazy) so we avoid SolidCore's expensive `cover_moved_trims` interval-bisection
    /// proof on every edge. Non-rigid transforms (scaling, shear, reflection) and
    /// procedural surfaces (`PlacedRevolution`, `Blend`, `Sweep`) fall back cleanly to
    /// SolidCore's `Body::transform`.
    pub(crate) fn transformed(&self, trsf: &gp_Trsf) -> OccResult<Arc<Self>> {
        if trsf.is_identity() {
            // Preserve the shared `kernel_body` `OnceLock` so identity copies (such as
            // `BRepBuilderAPI_Copy` before meshing) never rebuild `Body::from_record`.
            return Ok(self.shallow_clone());
        }
        if trsf.is_rigid_proper() {
            if let Some(brep) = rigid_transform_brep(&self.brep, trsf) {
                return Ok(Self::from_brep(brep, None));
            }
        }
        self.transformed_via_solidcore(trsf)
    }

    /// Full SolidCore kernel transform path (`cloned_body -> Body::transform -> from_body`).
    pub(crate) fn transformed_via_solidcore(&self, trsf: &gp_Trsf) -> OccResult<Arc<Self>> {
        let body = self.cloned_body()?;
        let mat = trsf.to_solidcore_matrix();
        body.transform(&mat)
            .map_err(|e| OccError::Runtime(format!("SolidCore Body::transform failed: {e}")))?;
        Self::from_body(body)
    }

    /// Whether face `face_idx` is used forward in its shell (defaults to `true` if unlisted).
    pub(crate) fn face_forward(&self, face_idx: usize) -> bool {
        for shell in &self.brep.shells {
            if let Shell::Faces { faces, .. } = shell {
                for of in faces {
                    if of.face as usize == face_idx {
                        return of.forward;
                    }
                }
            }
        }
        true
    }

    /// Whether this body has at least one closed solid region.
    pub(crate) fn has_closed_solid(&self) -> bool {
        self.brep.regions.len() > 1
            && self.brep.regions[1..].iter().any(|r| !r.void && !r.shells.is_empty())
    }
}

#[inline]
fn all_finite3(v: [f64; 3]) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let n2 = dot3(v, v);
    if !n2.is_finite() || n2 <= 1e-24 {
        return None;
    }
    let inv = 1.0 / n2.sqrt();
    let out = [v[0] * inv, v[1] * inv, v[2] * inv];
    all_finite3(out).then_some(out)
}

#[inline]
fn rigid_transform_point(p: &mut [f64; 3], trsf: &gp_Trsf) -> Option<()> {
    let out = trsf.apply_point(*p);
    if !all_finite3(out) {
        return None;
    }
    *p = out;
    Some(())
}

#[inline]
fn rigid_transform_vec(v: &mut [f64; 3], trsf: &gp_Trsf) -> Option<()> {
    let out = trsf.apply_vec(*v);
    if !all_finite3(out) {
        return None;
    }
    *v = out;
    Some(())
}

#[inline]
fn rigid_transform_homogeneous(h: &mut [f64; 4], trsf: &gp_Trsf) -> Option<()> {
    let w = h[3];
    if !w.is_finite() {
        return None;
    }
    let rv = trsf.apply_vec([h[0], h[1], h[2]]);
    let out = [
        rv[0] + w * trsf.m[0][3],
        rv[1] + w * trsf.m[1][3],
        rv[2] + w * trsf.m[2][3],
    ];
    if !all_finite3(out) {
        return None;
    }
    h[0] = out[0];
    h[1] = out[1];
    h[2] = out[2];
    Some(())
}

fn rigid_transform_frame(frame: &mut Frame, trsf: &gp_Trsf) -> Option<()> {
    rigid_transform_point(&mut frame.origin, trsf)?;
    let ux = normalize3(trsf.apply_vec(frame.x_axis))?;
    let ry = trsf.apply_vec(frame.y_axis);
    if !all_finite3(ry) {
        return None;
    }
    // Re-orthogonalize `y_axis` against `x_axis` via Gram-Schmidt so SolidCore's
    // strict orthonormality check passes even after chained rotations.
    let proj = dot3(ry, ux);
    let uy = normalize3([
        ry[0] - proj * ux[0],
        ry[1] - proj * ux[1],
        ry[2] - proj * ux[2],
    ])?;
    frame.x_axis = ux;
    frame.y_axis = uy;
    Some(())
}

fn rigid_transform_curve(curve: &mut Curve, trsf: &gp_Trsf) -> Option<()> {
    match curve {
        Curve::Line { start, end } => {
            rigid_transform_point(start, trsf)?;
            rigid_transform_point(end, trsf)?;
            Some(())
        }
        Curve::Circle { frame, radius: _ } => rigid_transform_frame(frame, trsf),
        Curve::Ellipse { frame, radii: _ } => rigid_transform_frame(frame, trsf),
        Curve::Polyline { points } | Curve::Spline { knots: _, points } => {
            for p in points {
                rigid_transform_point(p, trsf)?;
            }
            Some(())
        }
        Curve::RationalSpline {
            knots: _,
            homogeneous,
        } => {
            for h in homogeneous {
                rigid_transform_homogeneous(h, trsf)?;
            }
            Some(())
        }
        Curve::SurfaceIntersection {
            surfaces,
            leader,
            tolerance: _,
        } => {
            rigid_transform_surface(&mut surfaces[0], trsf)?;
            rigid_transform_surface(&mut surfaces[1], trsf)?;
            rigid_transform_curve(leader, trsf)
        }
    }
}

fn rigid_transform_surface(surface: &mut Surface, trsf: &gp_Trsf) -> Option<()> {
    match surface {
        Surface::Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            rigid_transform_point(origin, trsf)?;
            rigid_transform_vec(u_axis, trsf)?;
            rigid_transform_vec(v_axis, trsf)?;
            Some(())
        }
        Surface::PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            rigid_transform_point(origin, trsf)?;
            rigid_transform_point(u_point, trsf)?;
            rigid_transform_point(v_point, trsf)?;
            Some(())
        }
        Surface::Cylinder { frame, radius: _ }
        | Surface::Cone {
            frame,
            radius_at_origin: _,
            half_angle: _,
        }
        | Surface::Sphere { frame, radius: _ }
        | Surface::Torus {
            frame,
            major_radius: _,
            minor_radius: _,
            tube_start: _,
        } => rigid_transform_frame(frame, trsf),
        Surface::BallPatch { center, radius: _ } => rigid_transform_point(center, trsf),
        Surface::Spline {
            u_knots: _,
            v_knots: _,
            points,
        } => {
            for row in points {
                for p in row {
                    rigid_transform_point(p, trsf)?;
                }
            }
            Some(())
        }
        Surface::RationalSpline {
            u_knots: _,
            v_knots: _,
            homogeneous,
        } => {
            for row in homogeneous {
                for h in row {
                    rigid_transform_homogeneous(h, trsf)?;
                }
            }
            Some(())
        }
        // Procedural / affine-baked surfaces fall back to SolidCore's kernel transform so
        // procedural blend/sweep definitions stay certified against their NURBS nets.
        Surface::PlacedRevolution { .. }
        | Surface::Blend { .. }
        | Surface::Sweep { .. } => None,
    }
}

/// Analytically apply a proper (right-handed, unit-scale) rigid motion to a portable
/// `solidcore_record::brep::Brep`. Parameter domains, 2D UV pcurves, intervals, tolerances,
/// and topology indices are strictly invariant under proper rigid motions.
/// Returns `None` if any surface/curve variant requires SolidCore's full kernel transform.
pub(crate) fn rigid_transform_brep(brep: &Brep, trsf: &gp_Trsf) -> Option<Brep> {
    let mut out = brep.clone();
    for v in &mut out.vertices {
        rigid_transform_point(&mut v.point, trsf)?;
    }
    for e in &mut out.edges {
        rigid_transform_curve(&mut e.curve, trsf)?;
        if let Some(nurbs) = &mut e.nurbs {
            rigid_transform_curve(nurbs, trsf)?;
        }
    }
    for f in &mut out.faces {
        rigid_transform_surface(&mut f.surface, trsf)?;
        if let Some(nurbs) = &mut f.nurbs {
            rigid_transform_surface(nurbs, trsf)?;
        }
    }
    Some(out)
}

/// Standalone edge geometry (created by `BRepBuilderAPI_MakeEdge` / `MakePolygon`).
#[derive(Debug)]
pub(crate) struct StandaloneEdgeData {
    pub(crate) id: u64,
    pub(crate) curve: Curve,
    pub(crate) interval: [f64; 2],
    pub(crate) vertices: [TopoDS_Vertex; 2],
    pub(crate) tolerance: f64,
    pub(crate) degenerated: bool,
    /// Optional 2D pcurves keyed by face TShapeId hash.
    pub(crate) pcurves: Mutex<HashMap<TShapeId, (Curve2, f64, f64)>>,
}

/// Standalone face geometry (created by `BRepBuilderAPI_MakeFace` or mutated by `BRep_Builder`).
#[derive(Debug)]
pub(crate) struct StandaloneFaceData {
    pub(crate) id: u64,
    pub(crate) surface: Surface,
    pub(crate) domain: [[f64; 2]; 2],
    pub(crate) wires: Vec<TopoDS_Wire>,
    pub(crate) tolerance: f64,
    pub(crate) natural_restriction: bool,
    pub(crate) mesh: Mutex<Option<Arc<FaceTriangulation>>>,
}

/// Identity key for OCCT's `IsPartner` / `IsSame` / `HashCode` semantics.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub(crate) enum TShapeId {
    Null,
    BodySolid(u64, usize),
    BodyShell(u64, usize),
    BodyFace(u64, usize),
    BodyWire(u64, usize, usize),
    BodyEdge(u64, usize),
    BodyVertex(u64, usize),
    Unique(u64),
}

/// Underlying topological/geometric representation of a `TopoDS_Shape`.
#[derive(Debug, Clone)]
pub(crate) enum ShapeKind {
    Null,
    Compound {
        id: u64,
        children: Vec<TopoDS_Shape>,
    },
    CompSolid {
        id: u64,
        solids: Vec<TopoDS_Shape>,
    },
    /// A solid backed by a `ShapeBody` (`region_idx` indexes `brep.regions`, typically 1).
    Solid {
        body: Arc<ShapeBody>,
        region_idx: usize,
    },
    /// A shell backed by a `ShapeBody` (`shell_idx` indexes `brep.shells`).
    Shell {
        body: Arc<ShapeBody>,
        shell_idx: usize,
    },
    /// A face backed by a `ShapeBody` (`face_idx` indexes `brep.faces`).
    Face {
        body: Arc<ShapeBody>,
        face_idx: usize,
    },
    /// A wire (loop) backed by a `ShapeBody`.
    Wire {
        body: Arc<ShapeBody>,
        face_idx: usize,
        loop_idx: usize,
    },
    /// An edge backed by a `ShapeBody`.
    Edge {
        body: Arc<ShapeBody>,
        edge_idx: usize,
    },
    /// A vertex backed by a `ShapeBody`.
    Vertex {
        body: Arc<ShapeBody>,
        vertex_idx: usize,
    },
    /// Standalone shell built from standalone faces.
    StandaloneShell {
        id: u64,
        faces: Vec<TopoDS_Face>,
    },
    /// Standalone face built by `BRepBuilderAPI_MakeFace`.
    StandaloneFace(Arc<StandaloneFaceData>),
    /// Standalone wire built by `BRepBuilderAPI_MakeWire` / `MakePolygon`.
    StandaloneWire {
        id: u64,
        edges: Vec<TopoDS_Edge>,
    },
    /// Standalone edge built by `BRepBuilderAPI_MakeEdge`.
    StandaloneEdge(Arc<StandaloneEdgeData>),
    /// Standalone vertex built by `BRepBuilderAPI_MakeVertex`.
    StandaloneVertex {
        id: u64,
        point: [f64; 3],
        tolerance: f64,
    },
}

#[derive(Debug, Clone)]
pub struct TopoDS_Shape {
    pub(crate) kind: ShapeKind,
    pub(crate) location: TopLoc_Location,
    pub(crate) orientation: TopAbs_Orientation,
}

unsafe impl Send for TopoDS_Shape {}
unsafe impl Sync for TopoDS_Shape {}

impl Default for TopoDS_Shape {
    fn default() -> Self {
        Self::new()
    }
}

/// Extract a single bounded solid region (and any void cavities enclosed by its inner shells)
/// from a multi-region SolidCore `Brep` into a standalone, canonically ordered single-solid `Brep`.
///
/// Without this split, `TopoDS_Solid` children of a parted/disconnected boolean result all share
/// the same multi-region `ShapeBody`, causing `BRepClass3d_SolidClassifier`, `BRepGProp`, booleans,
/// and meshers to see all disconnected solids together instead of the selected component alone.
fn extract_region_brep(brep: &Brep, region_idx: usize) -> Option<Brep> {
    let target = brep.regions.get(region_idx)?;
    if target.void || target.shells.is_empty() {
        return None;
    }

    let mut raw_regions: Vec<Region> = Vec::with_capacity(2);
    raw_regions.push(Region {
        shells: vec![target.shells[0]],
        void: false,
    });
    raw_regions.push(Region {
        shells: target.shells.clone(),
        void: false,
    });
    for &inner_s in target.shells.iter().skip(1) {
        if let Some(void_r) = brep
            .regions
            .iter()
            .enumerate()
            .skip(1)
            .find(|&(ri, r)| ri != region_idx && r.shells.first() == Some(&inner_s))
            .map(|(_, r)| r)
        {
            if !void_r.void || void_r.shells.len() != 1 {
                return None;
            }
            raw_regions.push(Region {
                shells: void_r.shells.clone(),
                void: true,
            });
        }
    }

    // 1. Canonical shell and face order: walk regions -> shells -> oriented faces.
    let mut shell_map: HashMap<u32, u32> = HashMap::new();
    let mut shell_order: Vec<u32> = Vec::new();
    let mut face_map: HashMap<u32, u32> = HashMap::new();
    let mut face_order: Vec<u32> = Vec::new();
    let mut face_dir: Vec<bool> = Vec::new();
    for region in &raw_regions {
        for &s in &region.shells {
            if shell_map.contains_key(&s) {
                continue;
            }
            let new_s = u32::try_from(shell_order.len()).ok()?;
            shell_map.insert(s, new_s);
            shell_order.push(s);
            if let Shell::Faces { faces, .. } = brep.shells.get(s as usize)? {
                for of in faces {
                    if !face_map.contains_key(&of.face) {
                        let new_f = u32::try_from(face_order.len()).ok()?;
                        face_map.insert(of.face, new_f);
                        face_order.push(of.face);
                        face_dir.push(of.forward);
                    }
                }
            }
        }
    }

    // 2. Canonical edge order: walk faces (respecting first-seen face direction) -> loops -> edges,
    // then wire edges walking shells.
    let mut edge_map: HashMap<u32, u32> = HashMap::new();
    let mut edge_order: Vec<u32> = Vec::new();
    let mut first_use: Vec<Option<EdgeUseRef>> = Vec::new();
    for (new_fi, &old_fi) in face_order.iter().enumerate() {
        let f = brep.faces.get(old_fi as usize)?;
        let forward = face_dir[new_fi];
        for (li, l) in f.loops.iter().enumerate() {
            let Loop::Edges { edges } = l else {
                continue;
            };
            let n = edges.len();
            for k in 0..n {
                let p = if forward { k } else { n - 1 - k };
                let u = edges.get(p)?;
                let new_ei = match edge_map.get(&u.edge) {
                    Some(&id) => id as usize,
                    None => {
                        let id = edge_order.len();
                        edge_map.insert(u.edge, u32::try_from(id).ok()?);
                        edge_order.push(u.edge);
                        first_use.push(None);
                        id
                    }
                };
                if first_use[new_ei].is_none() {
                    first_use[new_ei] = Some(EdgeUseRef {
                        face: u32::try_from(new_fi).ok()?,
                        r#loop: u32::try_from(li).ok()?,
                        position: u32::try_from(p).ok()?,
                        upper: !u.forward,
                    });
                }
            }
        }
    }
    for &old_s in &shell_order {
        let wires: &[u32] = match brep.shells.get(old_s as usize)? {
            Shell::Faces { wires, .. } => wires.as_slice(),
            Shell::Wire { edges } => edges.as_slice(),
            Shell::Vertex { .. } => &[],
        };
        for &e in wires {
            if !edge_map.contains_key(&e) {
                let id = u32::try_from(edge_order.len()).ok()?;
                edge_map.insert(e, id);
                edge_order.push(e);
                first_use.push(None);
            }
        }
    }

    // 3. Canonical vertex order: walk edges -> vertices, then vertex loops, then vertex shells.
    let mut vert_map: HashMap<u32, u32> = HashMap::new();
    let mut vert_order: Vec<u32> = Vec::new();
    let mut visit_v = |v: u32| -> Option<()> {
        if !vert_map.contains_key(&v) {
            let id = u32::try_from(vert_order.len()).ok()?;
            vert_map.insert(v, id);
            vert_order.push(v);
        }
        Some(())
    };
    for &old_e in &edge_order {
        let e = brep.edges.get(old_e as usize)?;
        visit_v(e.vertices[0])?;
        visit_v(e.vertices[1])?;
    }
    for &old_f in &face_order {
        let f = brep.faces.get(old_f as usize)?;
        for l in &f.loops {
            if let Loop::Vertex { vertex } = l {
                visit_v(*vertex)?;
            }
        }
    }
    for &old_s in &shell_order {
        if let Shell::Vertex { vertex } = brep.shells.get(old_s as usize)? {
            visit_v(*vertex)?;
        }
    }

    // 4. Rebuild remapped records.
    let regions: Vec<Region> = raw_regions
        .into_iter()
        .map(|r| {
            let shells = r
                .shells
                .into_iter()
                .map(|s| shell_map.get(&s).copied())
                .collect::<Option<Vec<u32>>>()?;
            Some(Region {
                shells,
                void: r.void,
            })
        })
        .collect::<Option<_>>()?;

    let shells: Vec<Shell> = shell_order
        .iter()
        .map(|&old_s| match brep.shells.get(old_s as usize)? {
            Shell::Faces { faces, wires } => {
                let new_faces = faces
                    .iter()
                    .map(|of| {
                        Some(OrientedFace {
                            face: *face_map.get(&of.face)?,
                            forward: of.forward,
                        })
                    })
                    .collect::<Option<Vec<_>>>()?;
                let new_wires = wires
                    .iter()
                    .map(|e| edge_map.get(e).copied())
                    .collect::<Option<Vec<_>>>()?;
                Some(Shell::Faces {
                    faces: new_faces,
                    wires: new_wires,
                })
            }
            Shell::Wire { edges } => {
                let new_edges = edges
                    .iter()
                    .map(|e| edge_map.get(e).copied())
                    .collect::<Option<Vec<_>>>()?;
                Some(Shell::Wire { edges: new_edges })
            }
            Shell::Vertex { vertex } => Some(Shell::Vertex {
                vertex: *vert_map.get(vertex)?,
            }),
        })
        .collect::<Option<_>>()?;

    let faces: Vec<Face> = face_order
        .iter()
        .map(|&old_f| {
            let mut f = brep.faces.get(old_f as usize)?.clone();
            for l in &mut f.loops {
                match l {
                    Loop::Edges { edges } => {
                        for oe in edges.iter_mut() {
                            oe.edge = *edge_map.get(&oe.edge)?;
                        }
                    }
                    Loop::Vertex { vertex } => {
                        *vertex = *vert_map.get(vertex)?;
                    }
                }
            }
            Some(f)
        })
        .collect::<Option<_>>()?;

    let edges = edge_order
        .iter()
        .enumerate()
        .map(|(new_ei, &old_e)| {
            let mut e = brep.edges.get(old_e as usize)?.clone();
            e.vertices = [
                *vert_map.get(&e.vertices[0])?,
                *vert_map.get(&e.vertices[1])?,
            ];
            let mut uses: Vec<EdgeUseRef> = e
                .uses
                .iter()
                .filter_map(|u| {
                    let nf = *face_map.get(&u.face)?;
                    Some(EdgeUseRef {
                        face: nf,
                        r#loop: u.r#loop,
                        position: u.position,
                        upper: u.upper,
                    })
                })
                .collect();
            if let Some(primary) = first_use[new_ei] {
                let pos = uses.iter().position(|u| *u == primary)?;
                uses.rotate_left(pos);
            }
            e.uses = uses;
            Some(e)
        })
        .collect::<Option<Vec<_>>>()?;

    let vertices = vert_order
        .iter()
        .map(|&old_v| brep.vertices.get(old_v as usize).cloned())
        .collect::<Option<Vec<_>>>()?;

    let extracted = Brep {
        version: brep.version,
        tolerance: brep.tolerance,
        regions,
        shells,
        faces,
        edges,
        vertices,
    };
    extracted.validate_built().ok()?;
    Some(extracted)
}

impl TopoDS_Shape {
    pub fn new() -> Self {
        Self {
            kind: ShapeKind::Null,
            location: TopLoc_Location::new(),
            orientation: TopAbs_FORWARD,
        }
    }

    pub(crate) fn from_kind(kind: ShapeKind) -> Self {
        Self {
            kind,
            location: TopLoc_Location::new(),
            orientation: TopAbs_FORWARD,
        }
    }

    pub(crate) fn from_body(body: Arc<ShapeBody>) -> Self {
        if body.has_closed_solid() {
            let solid_regions: Vec<usize> = (1..body.brep.regions.len())
                .filter(|&i| !body.brep.regions[i].void && !body.brep.regions[i].shells.is_empty())
                .collect();
            if solid_regions.len() == 1 {
                return Self::from_kind(ShapeKind::Solid {
                    body,
                    region_idx: solid_regions[0],
                });
            }
            let children = solid_regions
                .into_iter()
                .map(|region_idx| {
                    if let Some(split_brep) = extract_region_brep(&body.brep, region_idx) {
                        Self::from_kind(ShapeKind::Solid {
                            body: ShapeBody::from_brep(split_brep, body.step_meta.clone()),
                            region_idx: 1,
                        })
                    } else {
                        Self::from_kind(ShapeKind::Solid {
                            body: Arc::clone(&body),
                            region_idx,
                        })
                    }
                })
                .collect();
            return Self::from_kind(ShapeKind::Compound {
                id: next_unique_id(),
                children,
            });
        }
        if body.brep.shells.len() == 1 {
            return Self::from_kind(ShapeKind::Shell {
                body,
                shell_idx: 0,
            });
        }
        if !body.brep.shells.is_empty() {
            let children = (0..body.brep.shells.len())
                .map(|shell_idx| {
                    Self::from_kind(ShapeKind::Shell {
                        body: Arc::clone(&body),
                        shell_idx,
                    })
                })
                .collect();
            return Self::from_kind(ShapeKind::Compound {
                id: next_unique_id(),
                children,
            });
        }
        if body.brep.faces.len() == 1 {
            return Self::from_kind(ShapeKind::Face { body, face_idx: 0 });
        }
        Self::new()
    }

    pub(crate) fn from_solidcore_body(body: Body) -> OccResult<Self> {
        Ok(Self::from_body(ShapeBody::from_body(body)?))
    }

    /// Zero-copy entry point: construct a `TopoDS_Shape` directly from a shared
    /// `Arc<solidcore_record::brep::Brep>` (e.g. from D2O's `DocumentCache`) with zero
    /// STEP re-parsing and zero record copying.
    pub fn from_solidcore_brep(brep: Arc<Brep>) -> Self {
        Self::from_body(ShapeBody::from_brep_arc(brep, None))
    }

    /// Zero-copy entry point: construct a `TopoDS_Shape` directly from an already-imported
    /// SolidCore `(Arc<Body>, Order, Arc<Brep>)` triple, reusing both the live kernel body
    /// and the portable B-Rep record with zero copy.
    pub fn from_solidcore_solid(body: Arc<Body>, order: Order, brep: Arc<Brep>) -> Self {
        Self::from_body(ShapeBody::from_arc_body_and_record(body, order, brep, None))
    }

    /// Zero-copy entry point with optional SolidCore row-vector 4x4 placement transform.
    pub fn from_solidcore_placed_solid(
        body: Arc<Body>,
        order: Order,
        brep: Arc<Brep>,
        solidcore_transform: Option<[[f64; 4]; 4]>,
    ) -> Self {
        let shape = Self::from_solidcore_solid(body, order, brep);
        match solidcore_transform {
            Some(m) if m != solidcore::geom::step_matrix::IDENTITY => {
                let loc = TopLoc_Location::from_trsf(&gp_Trsf::from_solidcore_matrix(&m));
                shape.Located(&loc)
            }
            _ => shape,
        }
    }

    /// Zero-copy accessor returning the underlying `Arc<solidcore_record::brep::Brep>` when backed by a single `ShapeBody`.
    pub fn solidcore_brep(&self) -> Option<Arc<Brep>> {
        match &self.kind {
            ShapeKind::Solid { body, .. }
            | ShapeKind::Shell { body, .. }
            | ShapeKind::Face { body, .. }
            | ShapeKind::Wire { body, .. }
            | ShapeKind::Edge { body, .. }
            | ShapeKind::Vertex { body, .. } => Some(Arc::clone(&body.brep)),
            ShapeKind::Compound { children, .. } if children.len() == 1 => {
                children[0].solidcore_brep()
            }
            _ => None,
        }
    }

    /// Zero-copy accessor returning the underlying `Arc<solidcore_ops::Body>` (applying `Location` if non-identity).
    pub fn solidcore_body(&self) -> OccResult<Option<Arc<Body>>> {
        match self.materialized_body()? {
            Some(sb) => Ok(Some(sb.body_arc()?)),
            None => Ok(None),
        }
    }

    pub(crate) fn from_compound(children: Vec<TopoDS_Shape>) -> Self {
        Self::from_kind(ShapeKind::Compound {
            id: next_unique_id(),
            children,
        })
    }

    /// Return a `ShapeBody` (with `Location` baked in if non-identity) when this shape represents a solid/shell body.
    pub(crate) fn materialized_body(&self) -> OccResult<Option<Arc<ShapeBody>>> {
        match &self.kind {
            ShapeKind::Solid { body, .. } | ShapeKind::Shell { body, .. } => {
                if self.location.IsIdentity() {
                    Ok(Some(Arc::clone(body)))
                } else {
                    Ok(Some(body.transformed(&self.location.Transformation())?))
                }
            }
            ShapeKind::Compound { children, .. } if children.len() == 1 => {
                let child = &children[0];
                let composed_loc = self.location.Multiplied(&child.location);
                let placed = TopoDS_Shape {
                    kind: child.kind.clone(),
                    location: composed_loc,
                    orientation: TopAbs_Compose(self.orientation, child.orientation),
                };
                placed.materialized_body()
            }
            _ => Ok(None),
        }
    }

    /// Collect all underlying `(Arc<ShapeBody>, TopLoc_Location)` pairs in this shape (recursing compounds).
    pub(crate) fn collect_bodies(&self, out: &mut Vec<(Arc<ShapeBody>, TopLoc_Location)>) {
        match &self.kind {
            ShapeKind::Solid { body, .. } | ShapeKind::Shell { body, .. } => {
                out.push((Arc::clone(body), self.location));
            }
            ShapeKind::Compound { children, .. } => {
                for ch in children {
                    let composed = TopoDS_Shape {
                        kind: ch.kind.clone(),
                        location: self.location.Multiplied(&ch.location),
                        orientation: TopAbs_Compose(self.orientation, ch.orientation),
                    };
                    composed.collect_bodies(out);
                }
            }
            ShapeKind::CompSolid { solids, .. } => {
                for s in solids {
                    let composed = TopoDS_Shape {
                        kind: s.kind.clone(),
                        location: self.location.Multiplied(&s.location),
                        orientation: TopAbs_Compose(self.orientation, s.orientation),
                    };
                    composed.collect_bodies(out);
                }
            }
            _ => {}
        }
    }

    pub(crate) fn tshape_id(&self) -> TShapeId {
        match &self.kind {
            ShapeKind::Null => TShapeId::Null,
            ShapeKind::Compound { id, .. }
            | ShapeKind::CompSolid { id, .. }
            | ShapeKind::StandaloneShell { id, .. }
            | ShapeKind::StandaloneWire { id, .. }
            | ShapeKind::StandaloneVertex { id, .. } => TShapeId::Unique(*id),
            ShapeKind::StandaloneFace(f) => TShapeId::Unique(f.id),
            ShapeKind::StandaloneEdge(e) => TShapeId::Unique(e.id),
            ShapeKind::Solid { body, region_idx } => TShapeId::BodySolid(body.body_id, *region_idx),
            ShapeKind::Shell { body, shell_idx } => TShapeId::BodyShell(body.body_id, *shell_idx),
            ShapeKind::Face { body, face_idx } => TShapeId::BodyFace(body.body_id, *face_idx),
            ShapeKind::Wire {
                body,
                face_idx,
                loop_idx,
            } => TShapeId::BodyWire(body.body_id, *face_idx, *loop_idx),
            ShapeKind::Edge { body, edge_idx } => TShapeId::BodyEdge(body.body_id, *edge_idx),
            ShapeKind::Vertex { body, vertex_idx } => TShapeId::BodyVertex(body.body_id, *vertex_idx),
        }
    }

    pub fn IsNull(&self) -> bool {
        matches!(self.kind, ShapeKind::Null)
    }

    pub fn ShapeType(&self) -> TopAbs_ShapeEnum {
        match &self.kind {
            ShapeKind::Null => TopAbs_SHAPE,
            ShapeKind::Compound { .. } => TopAbs_COMPOUND,
            ShapeKind::CompSolid { .. } => TopAbs_COMPSOLID,
            ShapeKind::Solid { .. } => TopAbs_SOLID,
            ShapeKind::Shell { .. } | ShapeKind::StandaloneShell { .. } => TopAbs_SHELL,
            ShapeKind::Face { .. } | ShapeKind::StandaloneFace(_) => TopAbs_FACE,
            ShapeKind::Wire { .. } | ShapeKind::StandaloneWire { .. } => TopAbs_WIRE,
            ShapeKind::Edge { .. } | ShapeKind::StandaloneEdge(_) => TopAbs_EDGE,
            ShapeKind::Vertex { .. } | ShapeKind::StandaloneVertex { .. } => TopAbs_VERTEX,
        }
    }

    pub fn Orientation(&self) -> TopAbs_Orientation {
        self.orientation
    }

    pub fn IsPartner(&self, other: &TopoDS_Shape) -> bool {
        self.tshape_id() == other.tshape_id()
    }

    pub fn IsSame(&self, other: &TopoDS_Shape) -> bool {
        self.tshape_id() == other.tshape_id() && self.location.approx_eq(&other.location)
    }

    pub fn IsEqual(&self, other: &TopoDS_Shape) -> bool {
        self.IsSame(other) && self.orientation == other.orientation
    }

    pub fn HashCode(&self, upper: i32) -> i32 {
        let upper = upper.max(1) as u64;
        let mut h = DefaultHasher::new();
        self.tshape_id().hash(&mut h);
        self.location.hash_quantized(&mut h);
        ((h.finish() % upper) + 1) as i32
    }

    pub fn Location(&self) -> TopLoc_Location {
        self.location
    }

    pub fn Located(&self, loc: &TopLoc_Location) -> TopoDS_Shape {
        crate::sc::ffi::occ_or_panic(self.try_Located(loc), "TopoDS_Shape::Located")
    }

    pub fn try_Located(&self, loc: &TopLoc_Location) -> OccResult<TopoDS_Shape> {
        let mut out = self.clone();
        out.location = *loc;
        Ok(out)
    }

    pub fn Reversed(&self) -> TopoDS_Shape {
        let mut out = self.clone();
        out.orientation = TopAbs_Reverse(self.orientation);
        out
    }

    pub fn Oriented(&self, orient: TopAbs_Orientation) -> TopoDS_Shape {
        let mut out = self.clone();
        out.orientation = orient;
        out
    }

    /// Helper: get face surface and domain in local coordinates (before applying `self.location`).
    pub(crate) fn face_surface_and_domain(&self) -> OccResult<(Surface, [[f64; 2]; 2], Option<Surface>)> {
        match &self.kind {
            ShapeKind::Face { body, face_idx } => {
                let f: &Face = body.brep.faces.get(*face_idx).ok_or_else(|| {
                    OccError::Runtime(format!("TopoDS_Face index {face_idx} out of range"))
                })?;
                Ok((f.surface.clone(), f.domain, f.nurbs.clone()))
            }
            ShapeKind::StandaloneFace(f) => Ok((f.surface.clone(), f.domain, None)),
            _ => Err(OccError::Runtime("Shape is not a TopoDS_Face".into())),
        }
    }

    /// Helper: get edge curve and interval in local coordinates (before applying `self.location`).
    pub(crate) fn edge_curve_and_interval(&self) -> OccResult<(Curve, [f64; 2], Option<Curve>)> {
        match &self.kind {
            ShapeKind::Edge { body, edge_idx } => {
                let e = body.brep.edges.get(*edge_idx).ok_or_else(|| {
                    OccError::Runtime(format!("TopoDS_Edge index {edge_idx} out of range"))
                })?;
                Ok((e.curve.clone(), e.interval, e.nurbs.clone()))
            }
            ShapeKind::StandaloneEdge(e) => Ok((e.curve.clone(), e.interval, None)),
            _ => Err(OccError::Runtime("Shape is not a TopoDS_Edge".into())),
        }
    }

    /// Helper: get face loops if backed by `ShapeBody` or standalone wires.
    pub(crate) fn face_wire_shapes(&self) -> OccResult<Vec<TopoDS_Wire>> {
        match &self.kind {
            ShapeKind::Face { body, face_idx } => {
                let f = body.brep.faces.get(*face_idx).ok_or_else(|| {
                    OccError::Runtime(format!("TopoDS_Face index {face_idx} out of range"))
                })?;
                let mut out = Vec::with_capacity(f.loops.len());
                for (loop_idx, lp) in f.loops.iter().enumerate() {
                    if matches!(lp, Loop::Edges { .. }) {
                        out.push(TopoDS_Shape {
                            kind: ShapeKind::Wire {
                                body: Arc::clone(body),
                                face_idx: *face_idx,
                                loop_idx,
                            },
                            location: self.location,
                            orientation: self.orientation,
                        });
                    }
                }
                Ok(out)
            }
            ShapeKind::StandaloneFace(f) => Ok(f
                .wires
                .iter()
                .map(|w| TopoDS_Shape {
                    kind: w.kind.clone(),
                    location: self.location.Multiplied(&w.location),
                    orientation: TopAbs_Compose(self.orientation, w.orientation),
                })
                .collect()),
            _ => Err(OccError::Runtime("Shape is not a TopoDS_Face".into())),
        }
    }
}

pub type TopoDS_Face = TopoDS_Shape;
pub type TopoDS_Edge = TopoDS_Shape;
pub type TopoDS_Wire = TopoDS_Shape;
pub type TopoDS_Vertex = TopoDS_Shape;
pub type TopoDS_Solid = TopoDS_Shape;
pub type TopoDS_Shell = TopoDS_Shape;
pub type TopoDS_Compound = TopoDS_Shape;

pub fn TopoDS_Compound_new() -> TopoDS_Compound {
    TopoDS_Shape::from_compound(Vec::new())
}

pub struct topods;

impl topods {
    fn check_cast(s: &TopoDS_Shape, expected: TopAbs_ShapeEnum, name: &str) -> OccResult<TopoDS_Shape> {
        if s.IsNull() {
            return Err(OccError::Runtime(format!("topods::{name}: shape is null")));
        }
        if s.ShapeType() != expected {
            return Err(OccError::Runtime(format!(
                "topods::{name}: shape type mismatch ({:?} != {:?})",
                s.ShapeType(),
                expected
            )));
        }
        Ok(s.clone())
    }

    pub fn Face(s: &TopoDS_Shape) -> OccResult<TopoDS_Face> {
        Self::check_cast(s, TopAbs_FACE, "Face")
    }
    pub fn Edge(s: &TopoDS_Shape) -> OccResult<TopoDS_Edge> {
        Self::check_cast(s, TopAbs_EDGE, "Edge")
    }
    pub fn Wire(s: &TopoDS_Shape) -> OccResult<TopoDS_Wire> {
        Self::check_cast(s, TopAbs_WIRE, "Wire")
    }
    pub fn Vertex(s: &TopoDS_Shape) -> OccResult<TopoDS_Vertex> {
        Self::check_cast(s, TopAbs_VERTEX, "Vertex")
    }
    pub fn Solid(s: &TopoDS_Shape) -> OccResult<TopoDS_Solid> {
        Self::check_cast(s, TopAbs_SOLID, "Solid")
    }
    pub fn Shell(s: &TopoDS_Shape) -> OccResult<TopoDS_Shell> {
        Self::check_cast(s, TopAbs_SHELL, "Shell")
    }
    pub fn Compound(s: &TopoDS_Shape) -> OccResult<TopoDS_Compound> {
        Self::check_cast(s, TopAbs_COMPOUND, "Compound")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sc::BRep::BRep_Tool;
    use crate::sc::BRepAdaptor::BRepAdaptor_Surface;
    use crate::sc::BRepTools::breptools;
    use crate::sc::GeomAbs::GeomAbs_Plane;
    use crate::sc::TopExp::{topexp, TopExp_Explorer};
    use crate::sc::TopTools::TopTools_IndexedMapOfShape;
    use solidcore_ops::make_box;

    #[test]
    fn zero_copy_solidcore_brep_and_solid_round_trip() {
        let body = make_box([0.0, 0.0, 0.0], [10.0, 20.0, 30.0]).expect("make_box");
        let (record, order) = body.to_record().expect("to_record");
        let body_arc = Arc::new(body);
        let brep_arc = Arc::new(record);

        // 1. Zero-copy from Arc<Brep>
        let from_brep = TopoDS_Shape::from_solidcore_brep(Arc::clone(&brep_arc));
        assert!(!from_brep.IsNull());
        assert_eq!(from_brep.ShapeType(), TopAbs_SOLID);
        let got_brep = from_brep.solidcore_brep().expect("solidcore_brep");
        assert!(Arc::ptr_eq(&brep_arc, &got_brep));

        // 2. Zero-copy from (Arc<Body>, Order, Arc<Brep>)
        let from_solid =
            TopoDS_Shape::from_solidcore_solid(Arc::clone(&body_arc), order.clone(), Arc::clone(&brep_arc));
        let got_brep2 = from_solid.solidcore_brep().expect("solidcore_brep");
        let got_body = from_solid.solidcore_body().expect("solidcore_body").expect("some body");
        assert!(Arc::ptr_eq(&brep_arc, &got_brep2));
        assert!(Arc::ptr_eq(&body_arc, &got_body));

        // 3. Topology exploration & face identity
        let mut fmap = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(&from_solid, TopAbs_FACE, &mut fmap).expect("MapShapes");
        assert_eq!(fmap.Size(), 6);
        let f1 = fmap.FindKey(1).expect("FindKey");
        assert_eq!(fmap.FindIndex(&f1), 1);
        let surf = BRepAdaptor_Surface::new(&f1).expect("BRepAdaptor_Surface");
        assert_eq!(surf.GetType(), GeomAbs_Plane);

        // 4. Placed solid with translation (row-vector SolidCore matrix)
        let mut mat = solidcore::geom::step_matrix::IDENTITY;
        mat[3] = [100.0, 200.0, 300.0, 1.0];
        let placed = TopoDS_Shape::from_solidcore_placed_solid(
            Arc::clone(&body_arc),
            order,
            Arc::clone(&brep_arc),
            Some(mat),
        );
        let mut vexp = TopExp_Explorer::new(&placed, TopAbs_VERTEX).expect("vertex explorer");
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        while vexp.More() {
            let v = vexp.Current().expect("vertex");
            let p = BRep_Tool::Pnt(&v).expect("Pnt");
            min_x = min_x.min(p.X());
            max_x = max_x.max(p.X());
            vexp.Next();
        }
        assert!((min_x - 100.0).abs() < 1e-6);
        assert!((max_x - 110.0).abs() < 1e-6);

        // 5. SMB round-trip
        let smb = breptools::WriteToString(&from_solid).expect("WriteToString");
        let round = breptools::ReadFromString(&smb).expect("ReadFromString");
        let mut fmap2 = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(&round, TopAbs_FACE, &mut fmap2).expect("MapShapes round");
        assert_eq!(fmap2.Size(), 6);
    }
}
