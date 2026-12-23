//! Tier 0 `FaceAdjacencyGraph`: attributed B-Rep topology indexed strictly by canonical
//! Layer 1 [`FaceId`] and [`EdgeId`].
//!
//! Eliminates edge-smoothness and inner-loop heuristic drift across downstream engines by
//! storing exact continuous dihedral angles alongside unified [`ConvexityBand`]s and
//! pre-tagging every planar inner loop as [`LoopRole::HoleRecess`] vs [`LoopRole::ProtrudingIsland`].

use std::array::from_fn;
use std::collections::BTreeSet;

use d2cnc_cad::types::{BoundingBox, Vec3};
use serde::{Deserialize, Serialize};
use smallvec::SmallVec;
use solidcore::eval::SurfaceEval;
use solidcore::mass::integrator::properties::{face_area, region_material};
use solidcore::query::api_queries::{face_bounding_box, face_normal_at_edge};
use solidcore::topology::{face::p2, Brep as KernelBrep, FaceId as KernelFaceId, FaceuseId};
use solidcore_ops::affine;
use solidcore_ops::query::Query;
use solidcore_ops::{Body, Order};
use solidcore_record::brep::{Brep, Curve, Face, Frame, Loop, Shell, Surface};

use crate::error::{MfgModelError, Result};
use crate::ids::{EdgeId, FaceId};
use crate::math::{cross, dot, neg, orthonormal_basis, project_bbox, scale, sub, unit};

const MEASURE_ACCURACY: f64 = 1e-7;
/// Threshold below which a dihedral transition is strictly tangent-continuous.
pub const TANGENT_ANGLE_DEG: f64 = 0.1;
/// Threshold below which a dihedral transition is near-smooth (e.g. subtle draft or blend seam).
pub const NEAR_SMOOTH_ANGLE_DEG: f64 = 2.0;

/// Canonical manufacturing surface classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceClass {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Revolved,
    Freeform,
}

/// Canonical curve classification for B-Rep edges.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurveClass {
    Line,
    Circle,
    Ellipse,
    Spline,
    Intersection,
    Other,
}

/// Whether material lies toward the surface axis/center (`External`), away (`Internal`), or on a plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MaterialSide {
    External,
    Internal,
    Planar,
}

/// Unified edge convexity band paired with exact continuous `dihedral_angle_deg`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConvexityBand {
    /// Dihedral angle < 0.1° (exact tangent continuity).
    Tangent,
    /// Dihedral angle in [0.1°, 2.0°).
    NearSmooth,
    /// Sharp outward edge (>= 2.0°).
    Convex,
    /// Sharp inward edge (>= 2.0°).
    Concave,
    /// Open boundary edge (1 incident face).
    Boundary,
    /// Degenerate or non-manifold edge.
    Unknown,
}

/// Semantic role of a face boundary loop (pre-classified in Tier 0!).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoopRole {
    Outer,
    /// Inner loop whose adjacent walls recess into material (hole, pocket, cutout).
    HoleRecess,
    /// Inner loop whose adjacent walls protrude outward above the face (raised boss / pocket island).
    ProtrudingIsland,
    /// Inner loop that is coplanar or could not be unambiguously separated.
    CoplanarOrUnknown,
}

/// Analytic surface parameters normalized to millimetres and radians.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AnalyticParams {
    pub origin: Option<Vec3>,
    /// Outward unit normal for planes; unit axis of revolution for cylinders, cones, tori, revolved.
    pub axis_or_normal: Option<Vec3>,
    pub x_axis: Option<Vec3>,
    pub y_axis: Option<Vec3>,
    /// Radius for cylinder/sphere, major radius for torus, radius at origin for cone.
    pub radius_mm: Option<f64>,
    /// Minor tube radius for torus.
    pub minor_radius_mm: Option<f64>,
    /// Cone half-angle in radians.
    pub half_angle_rad: Option<f64>,
    /// Angular span in degrees `[0, 360]` for cylindrical/conical/toroidal surfaces.
    pub angular_span_deg: Option<f64>,
    /// Axial coordinate span along `axis_or_normal` relative to `origin`.
    pub axial_range_mm: Option<[f64; 2]>,
}

/// Principal curvature bounds and minimum concave fillet/dish radius.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CurvatureBounds {
    /// Minimum principal curvature (negative = concave).
    pub min_curvature: Option<f64>,
    /// Maximum principal curvature (positive = convex).
    pub max_curvature: Option<f64>,
    /// Tightest concave radius `1 / |min_curvature|` (or cylinder radius for internal cylinders).
    pub min_concave_radius_mm: Option<f64>,
}

/// One boundary loop of an [`MfgFace`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MfgLoop {
    pub index: u32,
    pub is_outer: bool,
    pub role: LoopRole,
    pub edge_ids: Vec<EdgeId>,
    pub adjacent_face_ids: Vec<FaceId>,
    pub bounds_mm: BoundingBox,
    pub centroid_mm: Vec3,
    /// Signed extent of adjacent loop walls along the parent face's outward normal
    /// (`> 0` protrudes outward as an island; `< 0` recesses into material as a hole/pocket).
    pub signed_wall_extent_mm: f64,
}

/// Attributed manufacturing face anchored to canonical Layer 1 [`FaceId`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MfgFace {
    pub id: FaceId,
    pub forward: bool,
    pub surface_class: SurfaceClass,
    pub analytic: AnalyticParams,
    pub outward_normal: Vec3,
    pub centroid_mm: Vec3,
    pub area_mm2: f64,
    pub aabb_mm: BoundingBox,
    pub material_side: MaterialSide,
    pub curvature: CurvatureBounds,
    pub loops: Vec<MfgLoop>,
    pub incident_edges: SmallVec<[EdgeId; 8]>,
    pub adjacent_faces: SmallVec<[FaceId; 8]>,
}

/// Attributed manufacturing edge anchored to canonical Layer 1 [`EdgeId`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MfgEdge {
    pub id: EdgeId,
    pub curve_class: CurveClass,
    pub length_mm: f64,
    pub start: Vec3,
    pub end: Vec3,
    pub mid: Vec3,
    pub closed: bool,
    pub degenerated: bool,
    pub radius_mm: Option<f64>,
    pub center: Option<Vec3>,
    pub axis: Option<Vec3>,
    /// Exact continuous angle in `[0, 180]` degrees between incident outward face normals.
    pub dihedral_angle_deg: Option<f64>,
    /// Signed dihedral angle (`+` convex, `-` concave, `0` tangent).
    pub signed_dihedral_deg: Option<f64>,
    pub convexity_band: ConvexityBand,
    pub incident_faces: SmallVec<[FaceId; 2]>,
}

/// Complete attributed B-Rep face-adjacency graph indexed by canonical Layer 1 IDs.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FaceAdjacencyGraph {
    pub faces: Vec<MfgFace>,
    pub edges: Vec<MfgEdge>,
}

impl FaceAdjacencyGraph {
    #[inline]
    pub fn face(&self, id: FaceId) -> &MfgFace {
        &self.faces[id.index()]
    }

    #[inline]
    pub fn edge(&self, id: EdgeId) -> &MfgEdge {
        &self.edges[id.index()]
    }

    /// Return all edges shared between two distinct faces.
    pub fn shared_edges(&self, a: FaceId, b: FaceId) -> SmallVec<[EdgeId; 4]> {
        let mut out = SmallVec::new();
        for &eid in &self.faces[a.index()].incident_edges {
            if self.edges[eid.index()].incident_faces.contains(&b) {
                out.push(eid);
            }
        }
        out
    }

    /// Build the canonical face-adjacency graph from a Layer 1 `Body`, `Order`, and `Brep`.
    pub(crate) fn build(body: &Body, order: &Order, brep: &Brep) -> Result<Self> {
        let kernel = solidcore::Kernel::default();
        let orientations = face_orientations(brep);
        let adjacent = body
            .adjacency(order)
            .map_err(|e| MfgModelError::Geometry(format!("adjacency: {e}")))?;
        let query = Query::new(brep);

        // Reuse one mutable copy for exact area and edge-normal evaluation.
        let (measure_body, measure_order) = body
            .copy_with_order(order)
            .map_err(|e| MfgModelError::Geometry(format!("copy_with_order: {e}")))?;
        let mut measure = measure_body.kernel();

        let face_uses: Vec<Option<FaceuseId>> = measure_order
            .faces
            .iter()
            .map(|&fid| outward_face_use(&measure, fid))
            .collect();

        // 1. Build all edges first so edge midpoints, lengths, and dihedrals are immediately available.
        let mut edges = Vec::with_capacity(brep.edges.len());
        for (ei, edge_rec) in brep.edges.iter().enumerate() {
            let adj_faces = &adjacent.edge_faces[ei];
            let [start, end] = edge_rec
                .vertices
                .map(|vi| brep.vertices[vi as usize].point);
            let [lo, hi] = edge_rec.interval;
            let (mid, tangent) = query
                .edge_at(ei, 0.5 * (lo + hi))
                .map_or((from_fn(|k| 0.5 * (start[k] + end[k])), None), |(p, t)| {
                    ([p.x, p.y, p.z], unit([t.x, t.y, t.z]))
                });
            let length_mm = body
                .edge_length(order, ei, MEASURE_ACCURACY)
                .map_err(|e| MfgModelError::Geometry(format!("edge_length({ei}): {e}")))?
                .abs();
            let degenerated = length_mm <= 1e-12;

            let (curve_class, radius_mm, frame) = match &edge_rec.curve {
                Curve::Line { .. } => (CurveClass::Line, None, None),
                Curve::Circle { frame, radius } => (CurveClass::Circle, Some(*radius), Some(frame)),
                Curve::Ellipse { frame, .. } => (CurveClass::Ellipse, None, Some(frame)),
                Curve::Spline { .. } | Curve::RationalSpline { .. } => {
                    (CurveClass::Spline, None, None)
                }
                Curve::SurfaceIntersection { .. } => (CurveClass::Intersection, None, None),
                Curve::Polyline { .. } => (CurveClass::Other, None, None),
            };

            let (convexity_band, dihedral_angle_deg, signed_dihedral_deg) =
                match (adj_faces.as_slice(), tangent) {
                    ([_], _) => (ConvexityBand::Boundary, None, None),
                    ([a, b, ..], Some(tang)) if !degenerated && a != b => {
                        let normal_of = |face_idx: usize| -> Option<Vec3> {
                            let kid = measure_order.faces[face_idx];
                            let use_id = face_uses[face_idx]?;
                            face_normal_at_edge(
                                &kernel,
                                &mut measure,
                                measure_order.edges[ei],
                                kid,
                                use_id,
                            )
                            .ok()
                            .map(|f| [f.normal.value.x, f.normal.value.y, f.normal.value.z])
                        };
                        compute_edge_dihedral(brep, ei, [*a, *b], tang, orientations[*a], normal_of)
                            .unwrap_or((ConvexityBand::Unknown, None, None))
                    }
                    _ => (ConvexityBand::Unknown, None, None),
                };

            let incident_faces: SmallVec<[FaceId; 2]> =
                adj_faces.iter().map(|&f| FaceId(f as u32)).collect();

            edges.push(MfgEdge {
                id: EdgeId(ei as u32),
                curve_class,
                length_mm,
                start,
                end,
                mid,
                closed: edge_rec.vertices[0] == edge_rec.vertices[1],
                degenerated,
                radius_mm,
                center: frame.map(|f| f.origin),
                axis: frame.and_then(|f| unit(cross(f.x_axis, f.y_axis))),
                dihedral_angle_deg,
                signed_dihedral_deg,
                convexity_band,
                incident_faces,
            });
        }

        // 2. Build all faces.
        let mut faces = Vec::with_capacity(brep.faces.len());
        for (fi, face_rec) in brep.faces.iter().enumerate() {
            let area_mm2 = face_area(&kernel, &mut measure, measure_order.faces[fi], MEASURE_ACCURACY)
                .map_err(|e| MfgModelError::Geometry(format!("face_area({fi}): {e}")))?
                .abs();
            let aabb_mm = {
                let b = face_bounding_box(&kernel, &measure, measure_order.faces[fi], true)
                    .map_err(|e| MfgModelError::Geometry(format!("face_bbox({fi}): {e}")))?;
                BoundingBox::new([b.min().x, b.min().y, b.min().z], [b.max().x, b.max().y, b.max().z])
            };

            let edge_ids = &adjacent.face_edges[fi];
            let incident_edges: SmallVec<[EdgeId; 8]> =
                edge_ids.iter().map(|&e| EdgeId(e as u32)).collect();
            let neighbours: BTreeSet<FaceId> = edge_ids
                .iter()
                .flat_map(|&e| adjacent.edge_faces[e].iter().copied())
                .filter(|&other| other != fi)
                .map(|other| FaceId(other as u32))
                .collect();
            let adjacent_faces: SmallVec<[FaceId; 8]> = neighbours.into_iter().collect();

            let face = build_mfg_face(
                fi,
                face_rec,
                orientations[fi],
                area_mm2,
                aabb_mm,
                incident_edges,
                adjacent_faces,
                &edges,
            )?;
            faces.push(face);
        }

        // 3. Build and pre-classify every face loop (Outer vs HoleRecess vs ProtrudingIsland).
        for fi in 0..faces.len() {
            let loops = classify_face_loops(fi, &brep.faces[fi], &faces, &edges);
            faces[fi].loops = loops;
        }

        Ok(Self { faces, edges })
    }
}

#[derive(Default)]
struct RawSurfaceData {
    frame: Option<Frame>,
    origin: Option<Vec3>,
    radius: Option<f64>,
    minor_radius: Option<f64>,
    half_angle: Option<f64>,
}

fn decode_surface(surface: &Surface) -> (SurfaceClass, RawSurfaceData) {
    use Surface::*;
    let mut data = RawSurfaceData::default();
    let class = match surface {
        Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            data.frame = Some(Frame {
                origin: *origin,
                x_axis: *u_axis,
                y_axis: *v_axis,
            });
            SurfaceClass::Plane
        }
        PlaneThrough {
            origin,
            u_point,
            v_point,
        } => {
            data.frame = Some(Frame {
                origin: *origin,
                x_axis: sub(*u_point, *origin),
                y_axis: sub(*v_point, *origin),
            });
            SurfaceClass::Plane
        }
        Cylinder { frame, radius } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*radius);
            SurfaceClass::Cylinder
        }
        Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*radius_at_origin);
            data.half_angle = Some(*half_angle);
            SurfaceClass::Cone
        }
        Sphere { frame, radius } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*radius);
            SurfaceClass::Sphere
        }
        Torus {
            frame,
            major_radius,
            minor_radius,
            ..
        } => {
            data.frame = Some(frame.clone());
            data.radius = Some(*major_radius);
            data.minor_radius = Some(*minor_radius);
            SurfaceClass::Torus
        }
        BallPatch { center, radius } => {
            data.origin = Some(*center);
            data.radius = Some(*radius);
            SurfaceClass::Sphere
        }
        PlacedRevolution {
            origin,
            axis,
            matrix,
            ..
        } => {
            let endpoint = affine::apply_point(matrix, from_fn(|i| origin[i] + axis[i]));
            let origin = affine::apply_point(matrix, *origin);
            if let Some(z) = unit(sub(endpoint, origin)) {
                let (x, y) = orthonormal_basis(z);
                data.frame = Some(Frame {
                    origin,
                    x_axis: x,
                    y_axis: y,
                });
            }
            SurfaceClass::Revolved
        }
        Spline { .. } | RationalSpline { .. } | Blend { .. } | Sweep { .. } => {
            SurfaceClass::Freeform
        }
    };
    (class, data)
}

#[derive(Clone, Copy)]
struct UvSample {
    point: Vec3,
    normal: Vec3,
    min_k: f64,
    max_k: f64,
}

fn eval_uv_sample(eval: &SurfaceEval, [u, v]: [f64; 2], forward: bool) -> Option<UvSample> {
    let (pt, du, dv) = eval.derivs(u, v)?;
    let mut normal = unit(cross([du.x, du.y, du.z], [dv.x, dv.y, dv.z]))?;
    if !forward {
        normal = neg(normal);
    }
    let (duu, duv, dvv) = eval.second(u, v)?;
    let (e, f, g) = (du.dot(du), du.dot(dv), dv.dot(dv));
    let denom = e * g - f * f;
    if denom <= 0.0 {
        return None;
    }
    // Negative curvature = concave; positive curvature = convex.
    let (l, m, n) = (
        -dot(normal, [duu.x, duu.y, duu.z]),
        -dot(normal, [duv.x, duv.y, duv.z]),
        -dot(normal, [dvv.x, dvv.y, dvv.z]),
    );
    let mean = (l * g - 2.0 * m * f + n * e) / (2.0 * denom);
    let gauss = (l * n - m * m) / denom;
    let span = (mean * mean - gauss).max(0.0).sqrt();
    let (min_k, max_k) = (mean - span, mean + span);
    if !min_k.is_finite() || !max_k.is_finite() {
        return None;
    }
    Some(UvSample {
        point: [pt.x, pt.y, pt.z],
        normal,
        min_k,
        max_k,
    })
}

fn wrap_near(angle: f64, reference: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    reference + (angle - reference + PI).rem_euclid(TAU) - PI
}

fn azimuth(point: Vec3, frame: &Frame) -> f64 {
    let radial = sub(point, frame.origin);
    dot(radial, frame.y_axis).atan2(dot(radial, frame.x_axis))
}

fn angular_span_deg(eval: &SurfaceEval, u: [f64; 2], v: [f64; 2], frame: &Frame) -> Option<f64> {
    let v_mid = 0.5 * (v[0] + v[1]);
    let angle = |u_val| {
        eval.point([u_val, v_mid])
            .map(|p| azimuth([p.x, p.y, p.z], frame))
    };
    let first = angle(u[0])?;
    let mut last = first;
    for i in 1..=8 {
        let u_val = u[0] + (u[1] - u[0]) * (i as f64 / 8.0);
        last = wrap_near(angle(u_val)?, last);
    }
    Some((last - first).abs().to_degrees().min(360.0))
}

#[allow(clippy::too_many_arguments)]
fn build_mfg_face(
    fi: usize,
    face: &Face,
    forward: bool,
    area_mm2: f64,
    aabb_mm: BoundingBox,
    incident_edges: SmallVec<[EdgeId; 8]>,
    adjacent_faces: SmallVec<[FaceId; 8]>,
    edges: &[MfgEdge],
) -> Result<MfgFace> {
    let (surface_class, raw) = decode_surface(&face.surface);
    let eval_surface = solidcore_convert::surface(face.parameters())
        .map_err(|e| MfgModelError::Geometry(format!("convert surface({fi}): {e}")))?;
    let eval = SurfaceEval::new(&eval_surface)
        .map_err(|e| MfgModelError::Geometry(format!("SurfaceEval({fi}): {e}")))?;

    let [u, v] = face.domain;
    let mid = eval_uv_sample(&eval, [0.5 * (u[0] + u[1]), 0.5 * (v[0] + v[1])], forward);
    let fracs: &[f64] = if surface_class == SurfaceClass::Plane {
        &[0.5]
    } else {
        &[0.15, 0.5, 0.85]
    };
    let mut samples = Vec::new();
    for &s in fracs {
        for &t in fracs {
            if let Some(smp) = eval_uv_sample(
                &eval,
                [u[0] + (u[1] - u[0]) * s, v[0] + (v[1] - v[0]) * t],
                forward,
            ) {
                samples.push(smp);
            }
        }
    }
    let primary_sample = mid.or_else(|| samples.first().copied());

    let origin = raw.frame.as_ref().map(|f| f.origin).or(raw.origin);
    let frame_z = raw.frame.as_ref().and_then(|f| unit(cross(f.x_axis, f.y_axis)));
    let outward_normal = if surface_class == SurfaceClass::Plane {
        primary_sample
            .map(|s| s.normal)
            .or_else(|| frame_z.map(|z| if forward { z } else { neg(z) }))
            .unwrap_or([0.0, 0.0, 1.0])
    } else {
        primary_sample.map(|s| s.normal).unwrap_or([0.0, 0.0, 1.0])
    };

    let axis_or_normal = if surface_class == SurfaceClass::Plane {
        Some(outward_normal)
    } else {
        frame_z
    };

    // Determine material side (External vs Internal vs Planar).
    let material_side = if surface_class == SurfaceClass::Plane {
        MaterialSide::Planar
    } else {
        let radial_dot = origin.zip(primary_sample).and_then(|(o, smp)| {
            let r = sub(smp.point, o);
            let r = if surface_class == SurfaceClass::Sphere {
                r
            } else {
                let ax = frame_z?;
                sub(r, scale(ax, dot(r, ax)))
            };
            unit(r).map(|ru| dot(smp.normal, ru))
        });
        match radial_dot {
            Some(d) if d <= -0.5 => MaterialSide::Internal,
            Some(d) if d >= 0.5 => MaterialSide::External,
            _ => {
                // Fallback to mean curvature sign for freeform/torus/revolved faces.
                let min_k = samples.iter().map(|s| s.min_k).reduce(f64::min);
                let max_k = samples.iter().map(|s| s.max_k).reduce(f64::max);
                match (min_k, max_k) {
                    (Some(mn), Some(mx)) if mn + mx < -1e-6 => MaterialSide::Internal,
                    _ => MaterialSide::External,
                }
            }
        }
    };

    let span_deg = raw.frame.as_ref().and_then(|frame| {
        if matches!(
            surface_class,
            SurfaceClass::Cylinder | SurfaceClass::Cone | SurfaceClass::Torus
        ) {
            angular_span_deg(&eval, u, v, frame)
        } else {
            None
        }
    });

    let axial_range_mm = origin.zip(axis_or_normal).and_then(|(o, ax)| {
        if matches!(
            surface_class,
            SurfaceClass::Cylinder | SurfaceClass::Cone | SurfaceClass::Torus | SurfaceClass::Revolved
        ) {
            let [lo, hi] = project_bbox(&aabb_mm, ax);
            let o_proj = dot(o, ax);
            Some([lo - o_proj, hi - o_proj])
        } else {
            None
        }
    });

    let min_curvature = samples.iter().map(|s| s.min_k).reduce(f64::min);
    let max_curvature = samples.iter().map(|s| s.max_k).reduce(f64::max);
    let min_concave_radius_mm =
        if surface_class == SurfaceClass::Cylinder && material_side == MaterialSide::Internal {
            raw.radius
        } else {
            min_curvature.filter(|k| *k < -1e-9).map(|k| -1.0 / k)
        };

    // Edge-length-weighted boundary centroid skipping seam edges: exact rigid- & mirror-equivariant!
    let centroid_mm = if matches!(surface_class, SurfaceClass::Cylinder | SurfaceClass::Cone)
        && span_deg.is_some_and(|s| s >= 355.0)
    {
        if let (Some(o), Some(ax), Some([z0, z1])) = (origin, axis_or_normal, axial_range_mm) {
            let mid_z = 0.5 * (z0 + z1);
            [o[0] + ax[0] * mid_z, o[1] + ax[1] * mid_z, o[2] + ax[2] * mid_z]
        } else {
            edge_weighted_centroid(Some(FaceId(fi as u32)), &incident_edges, edges)
                .unwrap_or_else(|| aabb_mm.center())
        }
    } else {
        edge_weighted_centroid(Some(FaceId(fi as u32)), &incident_edges, edges)
            .unwrap_or_else(|| aabb_mm.center())
    };

    let x_axis = raw.frame.as_ref().and_then(|f| unit(f.x_axis));
    let y_axis = axis_or_normal.zip(x_axis).map(|(z, x)| cross(z, x));

    Ok(MfgFace {
        id: FaceId(fi as u32),
        forward,
        surface_class,
        analytic: AnalyticParams {
            origin,
            axis_or_normal,
            x_axis,
            y_axis,
            radius_mm: raw.radius,
            minor_radius_mm: raw.minor_radius,
            half_angle_rad: raw.half_angle,
            angular_span_deg: span_deg,
            axial_range_mm,
        },
        outward_normal,
        centroid_mm,
        area_mm2,
        aabb_mm,
        material_side,
        curvature: CurvatureBounds {
            min_curvature,
            max_curvature,
            min_concave_radius_mm,
        },
        loops: Vec::new(),
        incident_edges,
        adjacent_faces,
    })
}

fn edge_weighted_centroid(
    owner_face: Option<FaceId>,
    edge_ids: &[EdgeId],
    edges: &[MfgEdge],
) -> Option<Vec3> {
    let mut sum = [0.0; 3];
    let mut total_w = 0.0;
    for &eid in edge_ids {
        let e = &edges[eid.index()];
        if e.degenerated || e.length_mm <= 1e-12 {
            continue;
        }
        // Skip topological seam edges (both uses lie on the same face) so centroids are
        // strictly invariant under mirror reflections regardless of UV seam placement!
        if let Some(owner) = owner_face {
            if !e.incident_faces.is_empty() && e.incident_faces.iter().all(|&f| f == owner) {
                continue;
            }
        }
        let w = e.length_mm;
        // For closed circular edges, `center` is strictly invariant regardless of seam parameter!
        let p = if e.closed {
            e.center.unwrap_or(e.mid)
        } else {
            e.mid
        };
        sum[0] += p[0] * w;
        sum[1] += p[1] * w;
        sum[2] += p[2] * w;
        total_w += w;
    }
    (total_w > 1e-12).then(|| [sum[0] / total_w, sum[1] / total_w, sum[2] / total_w])
}

fn classify_face_loops(
    fi: usize,
    face_rec: &Face,
    faces: &[MfgFace],
    edges: &[MfgEdge],
) -> Vec<MfgLoop> {
    let parent = &faces[fi];
    let parent_id = FaceId(fi as u32);
    let mut raw_loops: Vec<(Vec<EdgeId>, Vec<FaceId>, BoundingBox, Vec3, f64)> =
        Vec::with_capacity(face_rec.loops.len());

    let (u_ax, v_ax) = orthonormal_basis(parent.outward_normal);
    for lp in &face_rec.loops {
        let mut loop_edges = Vec::new();
        let mut adj_set = BTreeSet::new();
        let mut pts = Vec::new();
        if let Loop::Edges { edges: oriented } = lp {
            for oe in oriented {
                let eid = EdgeId(oe.edge);
                loop_edges.push(eid);
                let e = &edges[eid.index()];
                pts.push(e.start);
                pts.push(e.mid);
                pts.push(e.end);
                if let (Some(c), Some(r)) = (e.center, e.radius_mm) {
                    if e.closed {
                        // Include circle extents in loop bounds.
                        pts.push([c[0] - r, c[1] - r, c[2] - r]);
                        pts.push([c[0] + r, c[1] + r, c[2] + r]);
                    }
                }
                for &af in &e.incident_faces {
                    if af != parent_id {
                        adj_set.insert(af);
                    }
                }
            }
        }
        let bounds = BoundingBox::from_points(&pts).unwrap_or(parent.aabb_mm);
        let centroid =
            edge_weighted_centroid(Some(parent_id), &loop_edges, edges).unwrap_or_else(|| bounds.center());
        let [u0, u1] = project_bbox(&bounds, u_ax);
        let [v0, v1] = project_bbox(&bounds, v_ax);
        let proj_area = (u1 - u0).max(0.0) * (v1 - v0).max(0.0);
        raw_loops.push((
            loop_edges,
            adj_set.into_iter().collect(),
            bounds,
            centroid,
            proj_area,
        ));
    }

    // Identify outer loop by largest projected 2D extent (robust even if loop 0 isn't outer).
    let outer_idx = raw_loops
        .iter()
        .enumerate()
        .max_by(|(_, a), (_, b)| a.4.total_cmp(&b.4))
        .map_or(0, |(idx, _)| idx);

    let plane_level = dot(parent.centroid_mm, parent.outward_normal);
    let mut out = Vec::with_capacity(raw_loops.len());
    for (idx, (edge_ids, adjacent_face_ids, bounds_mm, centroid_mm, _)) in
        raw_loops.into_iter().enumerate()
    {
        let is_outer = idx == outer_idx;
        let (role, signed_wall_extent_mm) = if is_outer {
            (LoopRole::Outer, 0.0)
        } else if parent.surface_class == SurfaceClass::Plane {
            classify_planar_inner_loop(
                parent.outward_normal,
                plane_level,
                &edge_ids,
                &adjacent_face_ids,
                faces,
                edges,
            )
        } else {
            (LoopRole::HoleRecess, 0.0)
        };
        out.push(MfgLoop {
            index: idx as u32,
            is_outer,
            role,
            edge_ids,
            adjacent_face_ids,
            bounds_mm,
            centroid_mm,
            signed_wall_extent_mm,
        });
    }
    out
}

/// Pre-tag a planar face's inner loop as `ProtrudingIsland` vs `HoleRecess` using both
/// signed adjacent-wall Z-extents along `parent_normal` AND edge convexity dihedrals.
fn classify_planar_inner_loop(
    parent_normal: Vec3,
    plane_level: f64,
    edge_ids: &[EdgeId],
    adj_faces: &[FaceId],
    faces: &[MfgFace],
    edges: &[MfgEdge],
) -> (LoopRole, f64) {
    let mut max_above = 0.0f64;
    let mut max_below = 0.0f64;
    for &af in adj_faces {
        let f = &faces[af.index()];
        let [lo, hi] = project_bbox(&f.aabb_mm, parent_normal);
        let above = hi - plane_level;
        let below = plane_level - lo;
        if above > max_above {
            max_above = above;
        }
        if below > max_below {
            max_below = below;
        }
    }

    let tol = 0.05;
    if max_above > tol && max_below <= tol {
        return (LoopRole::ProtrudingIsland, max_above);
    }
    if max_below > tol && max_above <= tol {
        return (LoopRole::HoleRecess, -max_below);
    }
    if max_above > tol || max_below > tol {
        // Tie-break by majority dihedral convexity along the loop:
        // Recess opening edges are Convex; protruding boss base edges are Concave.
        let mut convex_len = 0.0;
        let mut concave_len = 0.0;
        for &eid in edge_ids {
            let e = &edges[eid.index()];
            match e.convexity_band {
                ConvexityBand::Convex => convex_len += e.length_mm,
                ConvexityBand::Concave => concave_len += e.length_mm,
                _ => {}
            }
        }
        if concave_len > convex_len {
            return (LoopRole::ProtrudingIsland, max_above);
        }
        if convex_len > concave_len {
            return (LoopRole::HoleRecess, -max_below);
        }
        if max_above >= max_below {
            return (LoopRole::ProtrudingIsland, max_above);
        } else {
            return (LoopRole::HoleRecess, -max_below);
        }
    }
    (LoopRole::CoplanarOrUnknown, 0.0)
}

fn face_orientations(brep: &Brep) -> Vec<bool> {
    let mut forward = vec![true; brep.faces.len()];
    for shell in &brep.shells {
        if let Shell::Faces { faces, .. } = shell {
            for f in faces {
                if let Some(slot) = forward.get_mut(f.face as usize) {
                    *slot = f.forward;
                }
            }
        }
    }
    forward
}

fn outward_face_use(body: &KernelBrep, face: KernelFaceId) -> Option<FaceuseId> {
    let (Some(x), Some(y)) = p2::faceuses(body, face).ok()? else {
        return None;
    };
    let [on_x, on_y] = p2::face_side_regions(body, face).ok()?;
    let material = |region: Option<solidcore::topology::RegionId>| {
        region.map(|id| region_material(body, id)).transpose().ok()
    };
    match (
        material(on_x)?.unwrap_or(false),
        material(on_y)?.unwrap_or(false),
    ) {
        (false, _) => Some(x),
        (true, false) => Some(y),
        (true, true) => None,
    }
}

fn compute_edge_dihedral(
    brep: &Brep,
    edge_idx: usize,
    [a, b]: [usize; 2],
    tangent: Vec3,
    face_a_forward: bool,
    mut normal_of: impl FnMut(usize) -> Option<Vec3>,
) -> Option<(ConvexityBand, Option<f64>, Option<f64>)> {
    let (n1, n2) = (normal_of(a)?, normal_of(b)?);
    let angle = dot(n1, n2).clamp(-1.0, 1.0).acos().to_degrees();
    let edge_forward = brep.edges[edge_idx]
        .uses
        .iter()
        .find(|u| u.face as usize == a)
        .and_then(|u| match brep.faces[a].loops.get(u.r#loop as usize)? {
            Loop::Edges { edges } => edges.get(u.position as usize).map(|oe| oe.forward),
            Loop::Vertex { .. } => None,
        })
        .or_else(|| {
            brep.faces[a].loops.iter().find_map(|lp| match lp {
                Loop::Edges { edges } => edges
                    .iter()
                    .find(|u| u.edge as usize == edge_idx)
                    .map(|u| u.forward),
                Loop::Vertex { .. } => None,
            })
        })?;
    let sign = dot(cross(n1, n2), tangent) * if face_a_forward == edge_forward { 1.0 } else { -1.0 };
    let signed = if sign >= 0.0 { angle } else { -angle };
    let band = if angle < TANGENT_ANGLE_DEG {
        ConvexityBand::Tangent
    } else if angle < NEAR_SMOOTH_ANGLE_DEG {
        ConvexityBand::NearSmooth
    } else if sign > 0.0 {
        ConvexityBand::Convex
    } else {
        ConvexityBand::Concave
    };
    Some((band, Some(angle), Some(signed)))
}
