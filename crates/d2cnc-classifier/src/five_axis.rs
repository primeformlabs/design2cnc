//! Fast Tier-0 5-axis machining detector (`mill_5axis`) operating on [`d2cnc_mfg_model::MfgPartModel`]
//! (<10 ms even on 2,500+ face B-Rep solids) and [`crate::models::StepGeometry`].
//!
//! Design goals:
//! - **Zero regression** on existing process families:
//!   - Sheet metal / thin-wall brackets (including 45Â°/compound bent flanges) are preserved.
//!   - Constant-extrusion sections (`SECTION`) and 2.5D prismatic/polygonal profiles are preserved.
//!   - Pure turning and simple turn-mill parts (axial turning + radial cross-holes / axial flats /
//!     hex / knurls / spur gears with no compound-3D or multi-axis freeform surfaces) are preserved.
//!   - 3-axis 6-sided orthogonal milling parts (even rotated in STEP space, or with chamfers,
//!     fillets, mold drafts <= 7Â°, or single-direction sculpted top surfaces) are preserved.
//! - **High-precision positive detection** of genuine 5-axis parts:
//!   - Simultaneous 5-axis multi-direction / undercut sculpted or twisted ruled freeform surfaces.
//!   - 3+2 indexed 5-axis parts with compound-3D holes/pockets/pads (> 3Â° from all 3 principal
//!     planes of the best orthogonal frame `F*`) or >= 4â€“6 distinct non-cardinal approach clusters.

use d2cnc_mfg_model::tier0::topology::{
    ConvexityBand, CurveClass, FaceAdjacencyGraph, MaterialSide, MfgFace, SurfaceClass,
};
use d2cnc_mfg_model::MfgPartModel;
use serde::{Deserialize, Serialize};
use solidcore_record::brep::Surface;

use crate::models::StepGeometry;

const CARDINAL_COS: f64 = 0.999_657_324_975_557_3; // cos(1.5 deg)
const DRAFT_COS: f64 = 0.992_546_151_641_322; // cos(7.0 deg)
const COMPOUND_SIN: f64 = 0.052_335_956_242_943_83; // sin(3.0 deg)
const CLUSTER_COS: f64 = 0.996_194_698_091_745_5; // cos(5.0 deg)
const PERP_EPS: f64 = 0.035; // ~2.0 deg from perpendicular
const EXTRUSION_PERP_EPS: f64 = 0.025; // ~1.4 deg from perpendicular

const MIN_FEATURE_PLANE_AREA_MM2: f64 = 25.0;
const MIN_FEATURE_PLANE_WIDTH_MM: f64 = 4.0;
const MIN_FEATURE_PLANE_AREA_FRAC: f64 = 0.004;
const LARGE_FEATURE_PLANE_AREA_MM2: f64 = 100.0;
const MIN_HOLE_DIAMETER_MM: f64 = 1.5;
const MIN_HOLE_SPAN_DEG: f64 = 270.0;
const MIN_HOLE_LD_RATIO: f64 = 0.4;
const MAX_BLEND_RADIUS_MM: f64 = 8.0;

/// Specific 5-axis machining regime detected for a solid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FiveAxisMode {
    #[serde(rename = "none")]
    None,
    #[serde(rename = "indexed_3plus2")]
    Indexed3Plus2,
    #[serde(rename = "simultaneous_5axis")]
    Simultaneous5Axis,
    #[serde(rename = "hybrid_3plus2_and_simultaneous")]
    Hybrid,
}

impl FiveAxisMode {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Indexed3Plus2 => "indexed_3plus2",
            Self::Simultaneous5Axis => "simultaneous_5axis",
            Self::Hybrid => "hybrid_3plus2_and_simultaneous",
        }
    }
}

impl std::fmt::Display for FiveAxisMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Structured result of early 5-axis manufacturability detection.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FiveAxisAssessment {
    pub is_five_axis: bool,
    pub mode: FiveAxisMode,
    pub confidence: f64,
    pub summary: String,
    pub non_cardinal_direction_clusters: usize,
    pub compound_3d_feature_count: usize,
    pub freeform_face_count: usize,
    pub freeform_area_fraction: f64,
    pub reasons: Vec<String>,
}

impl FiveAxisAssessment {
    pub fn not_five_axis(summary: impl Into<String>) -> Self {
        Self {
            is_five_axis: false,
            mode: FiveAxisMode::None,
            confidence: 0.0,
            summary: summary.into(),
            non_cardinal_direction_clusters: 0,
            compound_3d_feature_count: 0,
            freeform_face_count: 0,
            freeform_area_fraction: 0.0,
            reasons: Vec::new(),
        }
    }
}

type V3 = [f64; 3];
type Frame3 = [V3; 3];

#[inline]
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

#[inline]
fn unit(a: V3) -> Option<V3> {
    let n = norm(a);
    if n.is_finite() && n > 1e-12 {
        Some([a[0] / n, a[1] / n, a[2] / n])
    } else {
        None
    }
}

#[inline]
fn canonical_unsigned(v: V3) -> Option<V3> {
    let u = unit(v)?;
    if u[0] < -1e-9 || (u[0].abs() <= 1e-9 && (u[1] < -1e-9 || (u[1].abs() <= 1e-9 && u[2] < 0.0)))
    {
        Some([-u[0], -u[1], -u[2]])
    } else {
        Some(u)
    }
}

fn orthonormal_basis(axis: V3) -> (V3, V3) {
    let seed = if axis[0].abs() < 0.8 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = unit(cross(axis, seed)).unwrap_or([0.0, 1.0, 0.0]);
    let v = unit(cross(axis, u)).unwrap_or([0.0, 0.0, 1.0]);
    (u, v)
}

#[inline]
fn max_frame_abs_dot(d: V3, frame: &Frame3) -> f64 {
    dot(d, frame[0])
        .abs()
        .max(dot(d, frame[1]).abs())
        .max(dot(d, frame[2]).abs())
}

#[inline]
fn min_frame_abs_dot(d: V3, frame: &Frame3) -> f64 {
    dot(d, frame[0])
        .abs()
        .min(dot(d, frame[1]).abs())
        .min(dot(d, frame[2]).abs())
}

#[inline]
fn is_cardinal(d: V3, frame: &Frame3) -> bool {
    max_frame_abs_dot(d, frame) >= CARDINAL_COS
}

#[inline]
fn is_within_draft(d: V3, frame: &Frame3) -> bool {
    max_frame_abs_dot(d, frame) >= DRAFT_COS
}

#[inline]
fn is_compound_3d(d: V3, frame: &Frame3) -> bool {
    min_frame_abs_dot(d, frame) > COMPOUND_SIN
}

#[derive(Clone, Copy)]
struct DirBucket {
    dir: V3,
    area: f64,
    count: usize,
    has_hole: bool,
}

fn add_unsigned_cluster(clusters: &mut Vec<DirBucket>, raw: V3, area: f64, is_hole: bool) {
    let Some(dir) = canonical_unsigned(raw) else {
        return;
    };
    for c in clusters.iter_mut() {
        if dot(c.dir, dir).abs() >= CLUSTER_COS {
            c.area += area;
            c.count += 1;
            c.has_hole |= is_hole;
            return;
        }
    }
    clusters.push(DirBucket {
        dir,
        area,
        count: 1,
        has_hole: is_hole,
    });
}

/// Choose the orthogonal frame `F*` maximizing cardinal-aligned face area.
/// Prevents rotated 3-axis parts (e.g. rotated 37Â° in STEP space) from looking like 5-axis parts.
fn find_best_orthogonal_frame(
    weighted_dirs: &[(V3, f64)],
    principal_axes: Option<Frame3>,
    obb_axes: Option<Frame3>,
    coaxial_axes: &[V3],
) -> Frame3 {
    const WORLD: Frame3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    // Aggregate weighted directions into ~1.5Â° unsigned buckets so frame scoring is O(B) (~<0.05 ms).
    let mut buckets: Vec<(V3, f64)> = Vec::new();
    for &(raw, area) in weighted_dirs {
        let Some(d) = canonical_unsigned(raw) else {
            continue;
        };
        if let Some(slot) = buckets.iter_mut().find(|(bd, _)| dot(*bd, d).abs() >= CARDINAL_COS) {
            slot.1 += area;
        } else {
            buckets.push((d, area));
        }
    }
    buckets.sort_by(|a, b| b.1.total_cmp(&a.1));

    let mut candidates: Vec<Frame3> = Vec::with_capacity(24);
    candidates.push(WORLD);
    if let Some(pa) = principal_axes {
        if let Some(f) = normalize_frame(pa) {
            candidates.push(f);
        }
    }
    if let Some(oa) = obb_axes {
        if let Some(f) = normalize_frame(oa) {
            candidates.push(f);
        }
    }

    // Collect top primary axis seeds from dominant face directions and coaxial axes.
    let mut primary_seeds: Vec<V3> = Vec::new();
    for &ax in coaxial_axes.iter().take(2) {
        if let Some(u) = canonical_unsigned(ax) {
            if !primary_seeds.iter().any(|p| dot(*p, u).abs() >= CARDINAL_COS) {
                primary_seeds.push(u);
            }
        }
    }
    for &(d, _) in buckets.iter().take(5) {
        if !primary_seeds.iter().any(|p| dot(*p, d).abs() >= CARDINAL_COS) {
            primary_seeds.push(d);
        }
    }

    for &e0 in &primary_seeds {
        let mut added_pair = 0usize;
        for &(d, _) in buckets.iter().take(16) {
            if dot(e0, d).abs() <= 0.04 {
                let proj = dot(d, e0);
                if let Some(e1) = unit([d[0] - proj * e0[0], d[1] - proj * e0[1], d[2] - proj * e0[2]]) {
                    if let Some(e2) = unit(cross(e0, e1)) {
                        candidates.push([e0, e1, e2]);
                        added_pair += 1;
                        if added_pair >= 3 {
                            break;
                        }
                    }
                }
            }
        }
        let (u, v) = orthonormal_basis(e0);
        candidates.push([e0, u, v]);
    }

    let score_frame = |frame: &Frame3| -> f64 {
        let mut sum = 0.0;
        for &(d, area) in &buckets {
            if is_cardinal(d, frame) {
                sum += area;
            }
        }
        sum
    };

    let world_score = score_frame(&WORLD);
    let mut best_frame = WORLD;
    let mut best_score = world_score;
    for frame in candidates.into_iter().skip(1) {
        let s = score_frame(&frame);
        if s > best_score * 1.005 {
            best_score = s;
            best_frame = frame;
        }
    }
    best_frame
}

fn normalize_frame(raw: Frame3) -> Option<Frame3> {
    let e0 = unit(raw[0])?;
    let p = dot(raw[1], e0);
    let e1 = unit([
        raw[1][0] - p * e0[0],
        raw[1][1] - p * e0[1],
        raw[1][2] - p * e0[2],
    ])?;
    let e2 = unit(cross(e0, e1))?;
    Some([e0, e1, e2])
}

/// Measure minimum in-plane bounding-box width of a planar `MfgFace` using its longest straight
/// incident edge as the primary in-plane axis so long narrow chamfers are accurately rejected.
fn plane_min_width_mm(face: &MfgFace, topo: &FaceAdjacencyGraph) -> f64 {
    let n = face.outward_normal;
    let mut best_dir: Option<V3> = None;
    let mut best_len = 0.0_f64;

    for &eid in &face.incident_edges {
        let e = topo.edge(eid);
        if e.curve_class == CurveClass::Line && e.length_mm > best_len {
            let d = sub(e.end, e.start);
            let along_n = dot(d, n);
            let in_plane = [d[0] - along_n * n[0], d[1] - along_n * n[1], d[2] - along_n * n[2]];
            if let Some(u) = unit(in_plane) {
                best_dir = Some(u);
                best_len = e.length_mm;
            }
        }
    }

    let (u, v) = match best_dir {
        Some(u) => {
            let v = unit(cross(n, u)).unwrap_or_else(|| orthonormal_basis(n).1);
            (u, v)
        }
        None => orthonormal_basis(n),
    };

    let mut u_lo = f64::INFINITY;
    let mut u_hi = f64::NEG_INFINITY;
    let mut v_lo = f64::INFINITY;
    let mut v_hi = f64::NEG_INFINITY;
    let mut any_pt = false;

    for &eid in &face.incident_edges {
        let e = topo.edge(eid);
        for p in [e.start, e.mid, e.end] {
            let pu = dot(p, u);
            let pv = dot(p, v);
            u_lo = u_lo.min(pu);
            u_hi = u_hi.max(pu);
            v_lo = v_lo.min(pv);
            v_hi = v_hi.max(pv);
            any_pt = true;
        }
        if e.closed {
            if let (Some(c), Some(r)) = (e.center, e.radius_mm) {
                let cu = dot(c, u);
                let cv = dot(c, v);
                u_lo = u_lo.min(cu - r);
                u_hi = u_hi.max(cu + r);
                v_lo = v_lo.min(cv - r);
                v_hi = v_hi.max(cv + r);
            }
        }
    }

    if !any_pt {
        let ext = face.aabb_mm.extents();
        let mut sorted = ext;
        sorted.sort_by(|a, b| a.total_cmp(b));
        return sorted[1];
    }

    (u_hi - u_lo).max(0.0).min((v_hi - v_lo).max(0.0))
}

/// True if `face` is a simple triangular 3-edge convex corner bevel on an orthogonal block
/// (no inner loops, no concave edges, <= 3 edges meeting cardinal planes of `frame`).
fn is_simple_corner_bevel(face: &MfgFace, topo: &FaceAdjacencyGraph, frame: &Frame3) -> bool {
    if face.loops.len() > 1 || face.incident_edges.len() > 3 {
        return false;
    }
    let has_concave = face
        .incident_edges
        .iter()
        .any(|&eid| topo.edge(eid).convexity_band == ConvexityBand::Concave);
    if has_concave {
        return false;
    }
    if face.adjacent_faces.is_empty() {
        return false;
    }
    face.adjacent_faces.iter().all(|&fid| {
        let af = topo.face(fid);
        af.surface_class == SurfaceClass::Plane && is_cardinal(af.outward_normal, frame)
    })
}

fn spline_degrees(surf: &Surface) -> Option<(usize, usize)> {
    match surf {
        Surface::Spline {
            u_knots,
            v_knots,
            points,
        } => {
            let nu = points.len();
            let nv = points.first().map_or(0, Vec::len);
            if nu == 0 || nv == 0 {
                return None;
            }
            Some((
                u_knots.len().saturating_sub(nu + 1),
                v_knots.len().saturating_sub(nv + 1),
            ))
        }
        Surface::RationalSpline {
            u_knots,
            v_knots,
            homogeneous,
        } => {
            let nu = homogeneous.len();
            let nv = homogeneous.first().map_or(0, Vec::len);
            if nu == 0 || nv == 0 {
                return None;
            }
            Some((
                u_knots.len().saturating_sub(nu + 1),
                v_knots.len().saturating_sub(nv + 1),
            ))
        }
        _ => None,
    }
}

/// True if a `Freeform` face is simply a 2.5D vertical extruded contour wall along one of the
/// cardinal axes of `frame` (e.g., an involute spur gear flank or a 2.5D spline pocket wall).
fn is_25d_cardinal_extruded_freeform(
    face: &MfgFace,
    surface: Option<&Surface>,
    topo: &FaceAdjacencyGraph,
    frame: &Frame3,
) -> bool {
    let ruled_or_flat_curv = surface
        .and_then(spline_degrees)
        .is_some_and(|(ud, vd)| ud <= 1 || vd <= 1)
        || match (face.curvature.min_curvature, face.curvature.max_curvature) {
            (Some(mn), Some(mx)) => mn.abs().min(mx.abs()) <= 1e-4,
            _ => false,
        };

    if !ruled_or_flat_curv {
        return false;
    }

    for &axis in frame {
        if dot(face.outward_normal, axis).abs() > EXTRUSION_PERP_EPS {
            continue;
        }
        // Check that straight edges are either parallel to `axis` or lie in planes perp to `axis`,
        // and non-line edges lie in planes perp to `axis` (classic 2.5D extruded side wall).
        let mut all_consistent = true;
        let mut saw_edge = false;
        for &eid in &face.incident_edges {
            let e = topo.edge(eid);
            if e.degenerated || e.length_mm <= 1e-6 {
                continue;
            }
            saw_edge = true;
            if e.curve_class == CurveClass::Line {
                if let Some(d) = unit(sub(e.end, e.start)) {
                    let ad = dot(d, axis).abs();
                    if ad < 0.995 && ad > EXTRUSION_PERP_EPS {
                        all_consistent = false;
                        break;
                    }
                }
            } else {
                let dz_se = dot(sub(e.end, e.start), axis).abs();
                let dz_sm = dot(sub(e.mid, e.start), axis).abs();
                if dz_se > 0.05 * e.length_mm.max(1.0) || dz_sm > 0.05 * e.length_mm.max(1.0) {
                    all_consistent = false;
                    break;
                }
            }
        }
        if saw_edge && all_consistent {
            return true;
        }
    }
    false
}

/// Fast Tier-0 sheet-metal / thin-wall guard: opposing parallel planar/cylindrical skin pairs
/// covering >= 65% of total surface area with mean thickness <= 6.0 mm and low freeform area.
fn is_thin_wall_sheet_metal(
    model: &MfgPartModel,
    total_area: f64,
    freeform_area_fraction: f64,
) -> bool {
    if freeform_area_fraction >= 0.10 {
        return false;
    }
    let mass = model.mass_and_frame();
    if mass.volume_mm3 <= 1e-6 || total_area <= 1e-6 {
        return false;
    }
    let mean_t = 2.0 * mass.volume_mm3 / total_area;
    if !mean_t.is_finite() || mean_t <= 0.05 || mean_t > 6.0 {
        return false;
    }

    let topo = model.topology();
    let t_lo = (mean_t * 0.4).max(0.1);
    let t_hi = (mean_t * 2.2).min(12.0);
    let expand = t_hi * 1.25;

    let mut paired = vec![false; topo.faces.len()];

    // 1. Opposing parallel planar skin pairs.
    let planes: Vec<usize> = topo
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| f.surface_class == SurfaceClass::Plane && f.area_mm2 >= 1.0)
        .map(|(i, _)| i)
        .collect();

    // Limit pairwise check to large faces if there are thousands of tiny faces.
    if planes.len() <= 800 {
        for idx_a in 0..planes.len() {
            let i = planes[idx_a];
            let fa = &topo.faces[i];
            for &j in &planes[(idx_a + 1)..] {
                let fb = &topo.faces[j];
                if dot(fa.outward_normal, fb.outward_normal) > -0.995 {
                    continue;
                }
                let sep = dot(sub(fa.centroid_mm, fb.centroid_mm), fa.outward_normal);
                if sep < t_lo || sep > t_hi {
                    continue;
                }
                if aabb_overlap_expanded(&fa.aabb_mm.min, &fa.aabb_mm.max, &fb.aabb_mm.min, &fb.aabb_mm.max, expand) {
                    paired[i] = true;
                    paired[j] = true;
                }
            }
        }
    }

    // 2. Concentric opposing cylindrical bend skins from CoaxialAtlas.
    for fam in &model.coaxial_atlas().families {
        for &ei in &fam.external_faces {
            let fe = topo.face(ei);
            if fe.surface_class != SurfaceClass::Cylinder {
                continue;
            }
            let Some(re) = fe.analytic.radius_mm else {
                continue;
            };
            for &ii in &fam.internal_faces {
                let fi = topo.face(ii);
                if fi.surface_class != SurfaceClass::Cylinder {
                    continue;
                }
                let Some(ri) = fi.analytic.radius_mm else {
                    continue;
                };
                let dr = re - ri;
                if dr >= t_lo && dr <= t_hi
                    && aabb_overlap_expanded(&fe.aabb_mm.min, &fe.aabb_mm.max, &fi.aabb_mm.min, &fi.aabb_mm.max, expand)
                {
                    paired[ei.index()] = true;
                    paired[ii.index()] = true;
                }
            }
        }
    }

    let paired_area: f64 = topo
        .faces
        .iter()
        .enumerate()
        .filter(|(i, _)| paired[*i])
        .map(|(_, f)| f.area_mm2)
        .sum();
    paired_area / total_area >= 0.65
}

#[inline]
fn aabb_overlap_expanded(a_min: &V3, a_max: &V3, b_min: &V3, b_max: &V3, pad: f64) -> bool {
    a_min[0] - pad <= b_max[0]
        && a_max[0] + pad >= b_min[0]
        && a_min[1] - pad <= b_max[1]
        && a_max[1] + pad >= b_min[1]
        && a_min[2] - pad <= b_max[2]
        && a_max[2] + pad >= b_min[2]
}

/// Constant-extrusion section guard: >= 99% of surface area is end caps perpendicular to one
/// extrusion axis `u` plus side walls strictly parallel to `u`, with zero off-axis internal holes
/// or significant tilted planes.
fn is_constant_section(topo: &FaceAdjacencyGraph, frame: &Frame3, total_area: f64) -> bool {
    if total_area <= 1e-6 {
        return false;
    }
    for &u in frame {
        let mut cap_area = 0.0;
        let mut side_area = 0.0;
        let mut has_off_axis_feature = false;
        for f in &topo.faces {
            match f.surface_class {
                SurfaceClass::Plane => {
                    let d = dot(f.outward_normal, u).abs();
                    if d >= 0.999 {
                        cap_area += f.area_mm2;
                    } else if d <= 0.02 {
                        side_area += f.area_mm2;
                    } else if f.area_mm2 >= MIN_FEATURE_PLANE_AREA_MM2 {
                        has_off_axis_feature = true;
                        break;
                    }
                }
                SurfaceClass::Cylinder => {
                    if let Some(ax) = f.analytic.axis_or_normal {
                        if dot(ax, u).abs() >= 0.999 {
                            side_area += f.area_mm2;
                        } else if f.material_side == MaterialSide::Internal
                            && f.analytic.radius_mm.is_some_and(|r| 2.0 * r >= MIN_HOLE_DIAMETER_MM)
                            && f.analytic.angular_span_deg.unwrap_or(0.0) >= 150.0
                        {
                            has_off_axis_feature = true;
                            break;
                        }
                    }
                }
                SurfaceClass::Freeform => {
                    if dot(f.outward_normal, u).abs() <= 0.02 {
                        side_area += f.area_mm2;
                    }
                }
                _ => {}
            }
        }
        if !has_off_axis_feature
            && cap_area > 0.0
            && side_area > 0.0
            && (cap_area + side_area) / total_area >= 0.99
        {
            return true;
        }
    }
    false
}

/// Check whether a set of freeform `(outward_normal, area)` faces can be machined from a single
/// cardinal direction `d âˆˆ {Â±e0, Â±e1, Â±e2}` of `frame` (returns `true` if NO single cardinal
/// direction sees >= 95% of the freeform area with `dot(n, d) >= 0.05`).
fn freeform_requires_multi_axis(freeform_normals: &[(V3, f64)], frame: &Frame3) -> bool {
    let total_ff_area: f64 = freeform_normals.iter().map(|(_, a)| *a).sum();
    if total_ff_area <= 1e-6 {
        return false;
    }
    let cardinal_dirs = [
        frame[0],
        [-frame[0][0], -frame[0][1], -frame[0][2]],
        frame[1],
        [-frame[1][0], -frame[1][1], -frame[1][2]],
        frame[2],
        [-frame[2][0], -frame[2][1], -frame[2][2]],
    ];
    for d in cardinal_dirs {
        let hidden_area: f64 = freeform_normals
            .iter()
            .filter(|(n, _)| dot(*n, d) < 0.05)
            .map(|(_, a)| *a)
            .sum();
        if hidden_area / total_ff_area < 0.05 {
            // Visible from this single cardinal 3-axis direction!
            return false;
        }
    }
    true
}

/// Fast (<10 ms) Tier-0 5-axis manufacturability detector backed by [`MfgPartModel`].
pub fn detect_five_axis_from_mfg_model(model: &MfgPartModel) -> FiveAxisAssessment {
    let mass = model.mass_and_frame();
    let topo = model.topology();
    let coaxial = model.coaxial_atlas();
    let brep = model.brep();

    if topo.faces.is_empty() {
        return FiveAxisAssessment::not_five_axis("Empty topology.");
    }

    let face_area_sum: f64 = topo.faces.iter().map(|f| f.area_mm2.max(0.0)).sum();
    let total_area = mass.surface_area_mm2.max(face_area_sum);
    if !total_area.is_finite() || total_area <= 1e-6 {
        return FiveAxisAssessment::not_five_axis("Degenerate surface area.");
    }

    // Step 1: Build candidate orthogonal frame F* maximizing cardinal-aligned face area.
    let mut weighted_dirs: Vec<(V3, f64)> = Vec::with_capacity(topo.faces.len());
    for f in &topo.faces {
        match f.surface_class {
            SurfaceClass::Plane => weighted_dirs.push((f.outward_normal, f.area_mm2)),
            SurfaceClass::Cylinder | SurfaceClass::Cone | SurfaceClass::Torus | SurfaceClass::Revolved => {
                if let Some(ax) = f.analytic.axis_or_normal {
                    weighted_dirs.push((ax, f.area_mm2));
                }
            }
            _ => {}
        }
    }
    let coaxial_axes: Vec<V3> = coaxial.families.iter().take(2).map(|f| f.direction).collect();
    let frame = find_best_orthogonal_frame(
        &weighted_dirs,
        Some(mass.principal_axes),
        Some(mass.oriented_bbox_mm.axes),
        &coaxial_axes,
    );

    // Pre-collect non-2.5D freeform faces so guards & simultaneous proof share exact metrics.
    let mut freeform_normals: Vec<(V3, f64)> = Vec::new();
    let mut freeform_clusters: Vec<DirBucket> = Vec::new();
    let mut freeform_area = 0.0_f64;
    let mut freeform_count = 0usize;
    let mut ruled_twisted_count = 0usize;

    for (fi, f) in topo.faces.iter().enumerate() {
        if f.surface_class != SurfaceClass::Freeform || f.area_mm2 < 0.5 {
            continue;
        }
        let surf = brep.faces.get(fi).map(|rec| &rec.surface);
        if is_25d_cardinal_extruded_freeform(f, surf, topo, &frame) {
            continue;
        }
        freeform_count += 1;
        freeform_area += f.area_mm2;
        freeform_normals.push((f.outward_normal, f.area_mm2));
        if !is_within_draft(f.outward_normal, &frame) {
            add_unsigned_cluster(&mut freeform_clusters, f.outward_normal, f.area_mm2, false);
            let is_ruled = surf
                .and_then(spline_degrees)
                .is_some_and(|(ud, vd)| (ud == 1 && vd > 1) || (vd == 1 && ud > 1));
            if is_ruled {
                ruled_twisted_count += 1;
            }
        }
    }
    let freeform_area_fraction = (freeform_area / total_area).clamp(0.0, 1.0);

    // Step 2: Mandatory non-5-axis guards.
    // 2a. Sheet-metal / thin-wall guard.
    if is_thin_wall_sheet_metal(model, total_area, freeform_area_fraction) {
        return FiveAxisAssessment::not_five_axis(
            "Thin-wall opposing-skin geometry deferred to sheet-metal classifier.",
        );
    }

    // 2b. Constant-extrusion section guard.
    if is_constant_section(topo, &frame, total_area) {
        return FiveAxisAssessment::not_five_axis(
            "Constant-extrusion section deferred to section/3-axis classifier.",
        );
    }

    // 2c. Turning / simple turn-mill guard.
    let turn_axis_guard = coaxial
        .primary_turning_axis()
        .filter(|fam| fam.coaxial_area_fraction >= 0.45)
        .map(|fam| fam.direction);

    if let Some(turn_axis) = turn_axis_guard {
        if freeform_area_fraction < 0.08 {
            let mut has_non_turnmill_feature = false;

            // Check internal holes from CoaxialAtlas: allow purely axial or purely radial.
            for fam in &coaxial.families {
                let d_turn = dot(fam.direction, turn_axis).abs();
                if d_turn >= 0.995 || d_turn <= PERP_EPS {
                    continue;
                }
                for b in &fam.radius_buckets {
                    if b.material_side != MaterialSide::Internal {
                        continue;
                    }
                    let diam = 2.0 * b.radius_mm;
                    let len = (b.axial_range_mm[1] - b.axial_range_mm[0]).max(0.0);
                    if b.combined_angular_span_deg >= MIN_HOLE_SPAN_DEG
                        && diam >= MIN_HOLE_DIAMETER_MM
                        && len / diam >= MIN_HOLE_LD_RATIO
                    {
                        has_non_turnmill_feature = true;
                        break;
                    }
                }
                if has_non_turnmill_feature {
                    break;
                }
            }

            // Check significant off-axis planes: allow axial end caps, axial flats/hex/keyways,
            // and small chamfers. Reject compound-tilted planes.
            if !has_non_turnmill_feature {
                let min_plane_area =
                    (MIN_FEATURE_PLANE_AREA_FRAC * total_area).min(LARGE_FEATURE_PLANE_AREA_MM2).max(MIN_FEATURE_PLANE_AREA_MM2);
                for f in &topo.faces {
                    if f.surface_class != SurfaceClass::Plane || f.area_mm2 < min_plane_area {
                        continue;
                    }
                    let d_turn = dot(f.outward_normal, turn_axis).abs();
                    if d_turn >= 0.995 || d_turn <= PERP_EPS {
                        continue;
                    }
                    if is_within_draft(f.outward_normal, &frame) {
                        continue;
                    }
                    if plane_min_width_mm(f, topo) < MIN_FEATURE_PLANE_WIDTH_MM {
                        continue;
                    }
                    if is_compound_3d(f.outward_normal, &frame) && !is_simple_corner_bevel(f, topo, &frame) {
                        has_non_turnmill_feature = true;
                        break;
                    }
                }
            }

            if !has_non_turnmill_feature {
                return FiveAxisAssessment::not_five_axis(
                    "Rotational turning / simple turn-mill geometry deferred to lathe classifier.",
                );
            }
        }
    }

    // Step 3: Positive 5-axis proofs.
    // 3a. Simultaneous 5-axis proof.
    let multi_axis_freeform = freeform_requires_multi_axis(&freeform_normals, &frame);
    let sim_by_area = multi_axis_freeform
        && ((freeform_count >= 8 && freeform_area_fraction >= 0.10) || freeform_area_fraction >= 0.15);
    let sim_by_ruled = ruled_twisted_count >= 6
        && freeform_clusters.len() >= 4
        && freeform_area_fraction >= 0.05;
    let is_simultaneous = sim_by_area || sim_by_ruled;

    // 3b. 3+2 Indexed 5-axis proof.
    let mut compound_3d_holes = 0usize;
    let mut compound_3d_planes = 0usize;
    let mut non_cardinal_clusters: Vec<DirBucket> = Vec::new();
    let mut non_cardinal_hole_clusters: Vec<DirBucket> = Vec::new();
    let mut non_cardinal_plane_normals: Vec<V3> = Vec::new();

    // Qualifying internal cylindrical holes (merged via CoaxialAtlas buckets).
    for fam in &coaxial.families {
        let dir = fam.direction;
        if is_cardinal(dir, &frame) || is_within_draft(dir, &frame) {
            continue;
        }
        // Skip purely radial holes on simple turn-mill shafts (already guarded above, double-check).
        if let Some(turn_axis) = turn_axis_guard {
            if freeform_area_fraction < 0.08 && dot(dir, turn_axis).abs() <= PERP_EPS {
                continue;
            }
        }
        for b in &fam.radius_buckets {
            if b.material_side != MaterialSide::Internal {
                continue;
            }
            let diam = 2.0 * b.radius_mm;
            let len = (b.axial_range_mm[1] - b.axial_range_mm[0]).max(0.0);
            if b.combined_angular_span_deg >= MIN_HOLE_SPAN_DEG
                && diam >= MIN_HOLE_DIAMETER_MM
                && len / diam >= MIN_HOLE_LD_RATIO
            {
                if is_compound_3d(dir, &frame) {
                    compound_3d_holes += 1;
                }
                add_unsigned_cluster(&mut non_cardinal_clusters, dir, b.total_area_mm2, true);
                add_unsigned_cluster(&mut non_cardinal_hole_clusters, dir, b.total_area_mm2, true);
            }
        }
    }

    // Qualifying non-cardinal planar pockets / pads / faces (excluding chamfers/blends/drafts).
    let min_plane_area =
        (MIN_FEATURE_PLANE_AREA_FRAC * total_area).min(LARGE_FEATURE_PLANE_AREA_MM2).max(MIN_FEATURE_PLANE_AREA_MM2);
    for f in &topo.faces {
        if f.surface_class != SurfaceClass::Plane {
            continue;
        }
        if f.area_mm2 < min_plane_area {
            continue;
        }
        let n = f.outward_normal;
        if is_cardinal(n, &frame) || is_within_draft(n, &frame) {
            continue;
        }
        if plane_min_width_mm(f, topo) < MIN_FEATURE_PLANE_WIDTH_MM {
            continue;
        }
        if is_simple_corner_bevel(f, topo, &frame) {
            continue;
        }
        if is_compound_3d(n, &frame) {
            compound_3d_planes += 1;
        }
        non_cardinal_plane_normals.push(n);
        add_unsigned_cluster(&mut non_cardinal_clusters, n, f.area_mm2, false);
    }

    // Qualifying non-cardinal cones (e.g. tilted tapers / countersinks on angled bosses).
    for f in &topo.faces {
        if f.surface_class != SurfaceClass::Cone || f.area_mm2 < MIN_FEATURE_PLANE_AREA_MM2 {
            continue;
        }
        if let Some(ax) = f.analytic.axis_or_normal {
            if is_cardinal(ax, &frame) || is_within_draft(ax, &frame) {
                continue;
            }
            let axial_len = f
                .analytic
                .axial_range_mm
                .map(|[a, b]| (b - a).abs())
                .unwrap_or(0.0);
            if axial_len < 1.5 {
                continue;
            }
            // Ignore small external corner rounds/chamfers.
            if f.material_side == MaterialSide::External
                && f.analytic.radius_mm.is_some_and(|r| r <= MAX_BLEND_RADIUS_MM)
                && f.area_mm2 < LARGE_FEATURE_PLANE_AREA_MM2
            {
                continue;
            }
            add_unsigned_cluster(&mut non_cardinal_clusters, ax, f.area_mm2, false);
        }
    }

    // 2.5D polygonal wall safeguard: if there are ZERO non-cardinal holes and ZERO compound-3D
    // features, and ALL non-cardinal planes are purely vertical walls perpendicular to ONE single
    // cardinal axis of `F*`, those walls are side-milled in a single 3-axis setup (e.g. an octagon
    // or hexagonal pocket), NOT 3+2 5-axis!
    let all_non_cardinal_are_single_axis_25d_walls = non_cardinal_hole_clusters.is_empty()
        && compound_3d_holes == 0
        && compound_3d_planes == 0
        && !non_cardinal_plane_normals.is_empty()
        && frame
            .iter()
            .any(|&ax| non_cardinal_plane_normals.iter().all(|&n| dot(n, ax).abs() <= PERP_EPS));

    let compound_3d_feature_count = compound_3d_holes + compound_3d_planes;
    let non_cardinal_area: f64 = non_cardinal_clusters.iter().map(|c| c.area).sum();
    let non_cardinal_area_fraction = (non_cardinal_area / total_area).clamp(0.0, 1.0);
    let cluster_count = if all_non_cardinal_are_single_axis_25d_walls {
        0
    } else {
        non_cardinal_clusters.len()
    };

    let is_indexed_3plus2 = !all_non_cardinal_are_single_axis_25d_walls
        && (compound_3d_feature_count >= 1
            || (cluster_count >= 4 && non_cardinal_area_fraction >= 0.12)
            || cluster_count >= 6
            || non_cardinal_hole_clusters.len() >= 4);

    if !is_simultaneous && !is_indexed_3plus2 {
        return FiveAxisAssessment {
            is_five_axis: false,
            mode: FiveAxisMode::None,
            confidence: 0.0,
            summary: "No 5-axis simultaneous freeform or multi-angle indexed features detected."
                .to_string(),
            non_cardinal_direction_clusters: cluster_count,
            compound_3d_feature_count,
            freeform_face_count: freeform_count,
            freeform_area_fraction,
            reasons: Vec::new(),
        };
    }

    let mut reasons = Vec::new();
    if sim_by_area {
        reasons.push(format!(
            "Multi-axis sculpted freeform geometry: {freeform_count} faces ({:.1}% of part area) not visible from any single cardinal direction",
            freeform_area_fraction * 100.0
        ));
    }
    if sim_by_ruled {
        reasons.push(format!(
            "Twisted/ruled freeform surfaces: {ruled_twisted_count} ruled faces spanning {} non-cardinal orientations",
            freeform_clusters.len()
        ));
    }
    if compound_3d_holes > 0 {
        reasons.push(format!(
            "{compound_3d_holes} internal cylindrical hole(s) at compound 3D angles (>3Â° from all principal planes)"
        ));
    }
    if compound_3d_planes > 0 {
        reasons.push(format!(
            "{compound_3d_planes} planar pad/pocket face(s) at compound 3D angles (>3Â° from all principal planes)"
        ));
    }
    if cluster_count >= 4 {
        reasons.push(format!(
            "{cluster_count} distinct non-cardinal approach direction clusters ({:.1}% of part area)",
            non_cardinal_area_fraction * 100.0
        ));
    }

    let (mode, confidence, summary) = match (is_simultaneous, is_indexed_3plus2) {
        (true, true) => (
            FiveAxisMode::Hybrid,
            0.97,
            format!(
                "Hybrid 3+2 indexed and simultaneous 5-axis geometry ({freeform_count} freeform faces, {cluster_count} non-cardinal clusters, {compound_3d_feature_count} compound-3D features)."
            ),
        ),
        (true, false) => (
            FiveAxisMode::Simultaneous5Axis,
            if freeform_area_fraction >= 0.20 { 0.96 } else { 0.92 },
            format!(
                "Simultaneous 5-axis multi-direction freeform geometry ({freeform_count} faces, {:.1}% area).",
                freeform_area_fraction * 100.0
            ),
        ),
        (false, true) => (
            FiveAxisMode::Indexed3Plus2,
            if compound_3d_feature_count >= 2 || cluster_count >= 6 {
                0.95
            } else {
                0.91
            },
            format!(
                "3+2 indexed 5-axis geometry ({compound_3d_feature_count} compound-3D features, {cluster_count} non-cardinal approach clusters)."
            ),
        ),
        (false, false) => unreachable!(),
    };

    FiveAxisAssessment {
        is_five_axis: true,
        mode,
        confidence,
        summary,
        non_cardinal_direction_clusters: cluster_count,
        compound_3d_feature_count,
        freeform_face_count: freeform_count,
        freeform_area_fraction,
        reasons,
    }
}

/// 5-axis manufacturability detector for the [`StepGeometry`] (`classify_geometry` / `classify_step_file`) path.
pub fn detect_five_axis_from_geometry(geometry: &StepGeometry) -> FiveAxisAssessment {
    if geometry.body_count != 1 || geometry.face_features.is_empty() {
        return FiveAxisAssessment::not_five_axis("Requires a single solid with face features.");
    }

    let face_area_sum: f64 = geometry
        .face_features
        .iter()
        .map(|f| f.area.max(0.0))
        .sum();
    let total_area = geometry.surface_area.unwrap_or(0.0).max(face_area_sum);
    if !total_area.is_finite() || total_area <= 1e-6 {
        return FiveAxisAssessment::not_five_axis("Degenerate surface area.");
    }

    let mut weighted_dirs: Vec<(V3, f64)> = Vec::with_capacity(geometry.face_features.len());
    for f in &geometry.face_features {
        match f.surface_type.as_str() {
            "plane" => {
                if let Some(n) = f.oriented_normal.or(f.normal) {
                    weighted_dirs.push(([n.0, n.1, n.2], f.area));
                }
            }
            "cylinder" | "cone" | "torus" => {
                if let Some(ax) = f.axis_direction {
                    weighted_dirs.push(([ax.0, ax.1, ax.2], f.area));
                }
            }
            _ => {}
        }
    }

    let principal_axes = geometry.principal_axes.as_ref().and_then(|axes| {
        if axes.len() == 3 {
            Some([
                [axes[0].0, axes[0].1, axes[0].2],
                [axes[1].0, axes[1].1, axes[1].2],
                [axes[2].0, axes[2].1, axes[2].2],
            ])
        } else {
            None
        }
    });

    // Estimate primary coaxial turning axis from cylindrical/conical/toroidal faces.
    let mut coaxial_buckets: Vec<(V3, V3, f64, bool)> = Vec::new();
    for f in &geometry.face_features {
        if !matches!(f.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            continue;
        }
        let (Some(orig), Some(dir_t)) = (f.axis_origin, f.axis_direction) else {
            continue;
        };
        let Some(dir) = canonical_unsigned([dir_t.0, dir_t.1, dir_t.2]) else {
            continue;
        };
        let o = [orig.0, orig.1, orig.2];
        let is_ext = f.concave != Some(true);
        let mut found = false;
        for b in &mut coaxial_buckets {
            if dot(b.1, dir).abs() >= 0.999 {
                let diff = sub(o, b.0);
                let along = dot(diff, b.1);
                let perp_sq = dot(diff, diff) - along * along;
                if perp_sq <= 0.05 * 0.05 {
                    b.2 += f.area;
                    b.3 |= is_ext;
                    found = true;
                    break;
                }
            }
        }
        if !found {
            coaxial_buckets.push((o, dir, f.area, is_ext));
        }
    }
    coaxial_buckets.sort_by(|a, b| b.2.total_cmp(&a.2));
    let coaxial_axes: Vec<V3> = coaxial_buckets.iter().take(2).map(|b| b.1).collect();

    let frame = find_best_orthogonal_frame(&weighted_dirs, principal_axes, None, &coaxial_axes);

    // Freeform faces (excluding cardinal 2.5D extrusions).
    let com = geometry
        .center_of_mass
        .map(|c| [c.0, c.1, c.2])
        .unwrap_or([0.0, 0.0, 0.0]);
    let mut freeform_normals: Vec<(V3, f64)> = Vec::new();
    let mut freeform_area = 0.0_f64;
    let mut freeform_count = 0usize;
    let mut freeform_clusters: Vec<DirBucket> = Vec::new();

    for f in &geometry.face_features {
        if !matches!(f.surface_type.as_str(), "bspline" | "bezier" | "other") || f.area < 0.5 {
            continue;
        }
        if let Some(ext) = f.extrusion_direction {
            if let Some(ed) = unit([ext.0, ext.1, ext.2]) {
                if is_cardinal(ed, &frame) {
                    continue;
                }
            }
        }
        freeform_count += 1;
        freeform_area += f.area;
        let est_n = f
            .oriented_normal
            .or(f.normal)
            .and_then(|n| unit([n.0, n.1, n.2]))
            .or_else(|| unit(sub([f.center.0, f.center.1, f.center.2], com)))
            .unwrap_or([0.0, 0.0, 1.0]);
        freeform_normals.push((est_n, f.area));
        if !is_within_draft(est_n, &frame) {
            add_unsigned_cluster(&mut freeform_clusters, est_n, f.area, false);
        }
    }
    let freeform_area_fraction = (freeform_area / total_area).clamp(0.0, 1.0);

    // Guard 1: Sheet metal / thin-wall opposing parallel planes.
    if freeform_area_fraction < 0.10 {
        if let Some(vol) = geometry.volume.filter(|&v| v > 1e-6) {
            let mean_t = 2.0 * vol / total_area;
            if mean_t.is_finite() && mean_t > 0.05 && mean_t <= 6.0 {
                let t_lo = (mean_t * 0.4).max(0.1);
                let t_hi = (mean_t * 2.2).min(12.0);
                let planes: Vec<usize> = geometry
                    .face_features
                    .iter()
                    .enumerate()
                    .filter(|(_, f)| f.surface_type == "plane" && f.area >= 1.0)
                    .map(|(i, _)| i)
                    .collect();
                if planes.len() <= 800 {
                    let mut paired = vec![false; geometry.face_features.len()];
                    for idx_a in 0..planes.len() {
                        let i = planes[idx_a];
                        let fa = &geometry.face_features[i];
                        let Some(na_t) = fa.oriented_normal.or(fa.normal) else {
                            continue;
                        };
                        let na = [na_t.0, na_t.1, na_t.2];
                        let ca = [fa.center.0, fa.center.1, fa.center.2];
                        for &j in &planes[(idx_a + 1)..] {
                            let fb = &geometry.face_features[j];
                            let Some(nb_t) = fb.oriented_normal.or(fb.normal) else {
                                continue;
                            };
                            let nb = [nb_t.0, nb_t.1, nb_t.2];
                            if dot(na, nb) > -0.995 {
                                continue;
                            }
                            let cb = [fb.center.0, fb.center.1, fb.center.2];
                            let sep = dot(sub(ca, cb), na);
                            if sep >= t_lo && sep <= t_hi {
                                paired[i] = true;
                                paired[j] = true;
                            }
                        }
                    }
                    let paired_area: f64 = geometry
                        .face_features
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| paired[*i])
                        .map(|(_, f)| f.area)
                        .sum();
                    if paired_area / total_area >= 0.65 {
                        return FiveAxisAssessment::not_five_axis(
                            "Thin-wall opposing-skin geometry deferred to sheet-metal classifier.",
                        );
                    }
                }
            }
        }
    }

    // Guard 2: Constant-extrusion section (>= 99% cap+side area and zero off-axis holes/tilted pads).
    for &u in &frame {
        let mut cap_area = 0.0;
        let mut side_area = 0.0;
        let mut has_off_axis_feature = false;
        for f in &geometry.face_features {
            match f.surface_type.as_str() {
                "plane" => {
                    if let Some(n) = f.oriented_normal.or(f.normal) {
                        let d = dot([n.0, n.1, n.2], u).abs();
                        if d >= 0.999 {
                            cap_area += f.area;
                        } else if d <= 0.02 {
                            side_area += f.area;
                        } else if f.area >= MIN_FEATURE_PLANE_AREA_MM2 {
                            has_off_axis_feature = true;
                            break;
                        }
                    }
                }
                "cylinder" => {
                    if let Some(ax) = f.axis_direction {
                        if dot([ax.0, ax.1, ax.2], u).abs() >= 0.999 {
                            side_area += f.area;
                        } else if f.concave == Some(true)
                            && f.radius.is_some_and(|r| 2.0 * r >= MIN_HOLE_DIAMETER_MM)
                            && f.angular_span.map(|a| a.to_degrees()).unwrap_or(0.0) >= 150.0
                        {
                            has_off_axis_feature = true;
                            break;
                        }
                    }
                }
                _ => {
                    if let Some(ext) = f.extrusion_direction {
                        if dot([ext.0, ext.1, ext.2], u).abs() >= 0.999 {
                            side_area += f.area;
                        }
                    }
                }
            }
        }
        if !has_off_axis_feature
            && cap_area > 0.0
            && side_area > 0.0
            && (cap_area + side_area) / total_area >= 0.99
        {
            return FiveAxisAssessment::not_five_axis(
                "Constant-extrusion section deferred to section/3-axis classifier.",
            );
        }
    }

    // Merge split internal cylinder halves by coaxial line + radius so 2x180Â° holes are detected.
    struct MergedHole {
        origin: V3,
        dir: V3,
        radius: f64,
        span_deg: f64,
        area: f64,
    }
    let mut holes: Vec<MergedHole> = Vec::new();
    for f in &geometry.face_features {
        if f.surface_type != "cylinder" || f.concave != Some(true) {
            continue;
        }
        let (Some(orig_t), Some(dir_t), Some(radius)) = (f.axis_origin, f.axis_direction, f.radius)
        else {
            continue;
        };
        let Some(dir) = canonical_unsigned([dir_t.0, dir_t.1, dir_t.2]) else {
            continue;
        };
        let orig = [orig_t.0, orig_t.1, orig_t.2];
        // Note: StepGeometry::FaceFeature.angular_span is in RADIANS for cylinders.
        let span_deg = f
            .angular_span
            .map(|r| r.to_degrees().min(360.0))
            .unwrap_or(0.0);
        if let Some(slot) = holes.iter_mut().find(|h| {
            (h.radius - radius).abs() <= 0.02
                && dot(h.dir, dir).abs() >= 0.999
                && {
                    let diff = sub(orig, h.origin);
                    let along = dot(diff, h.dir);
                    (dot(diff, diff) - along * along) <= 0.05 * 0.05
                }
        }) {
            slot.span_deg = (slot.span_deg + span_deg).min(360.0);
            slot.area += f.area;
        } else {
            holes.push(MergedHole {
                origin: orig,
                dir,
                radius,
                span_deg,
                area: f.area,
            });
        }
    }

    // Guard 3: Turning / simple turn-mill.
    let turn_axis_guard = coaxial_buckets
        .first()
        .filter(|b| b.3 && b.2 / total_area >= 0.45)
        .map(|b| b.1);
    let min_plane_area =
        (MIN_FEATURE_PLANE_AREA_FRAC * total_area).min(LARGE_FEATURE_PLANE_AREA_MM2).max(MIN_FEATURE_PLANE_AREA_MM2);

    if let Some(turn_axis) = turn_axis_guard {
        if freeform_area_fraction < 0.08 {
            let mut has_non_turnmill = false;
            for h in &holes {
                let d_turn = dot(h.dir, turn_axis).abs();
                if d_turn >= 0.995 || d_turn <= PERP_EPS {
                    continue;
                }
                let diam = 2.0 * h.radius;
                let est_len = if diam > 1e-6 {
                    h.area / (std::f64::consts::PI * diam * (h.span_deg / 360.0).max(0.25))
                } else {
                    0.0
                };
                if h.span_deg >= MIN_HOLE_SPAN_DEG
                    && diam >= MIN_HOLE_DIAMETER_MM
                    && est_len / diam >= MIN_HOLE_LD_RATIO
                {
                    has_non_turnmill = true;
                    break;
                }
            }
            if !has_non_turnmill {
                for f in &geometry.face_features {
                    if f.surface_type != "plane" || f.area < min_plane_area {
                        continue;
                    }
                    let Some(nt) = f.oriented_normal.or(f.normal) else {
                        continue;
                    };
                    let n = [nt.0, nt.1, nt.2];
                    let d_turn = dot(n, turn_axis).abs();
                    if d_turn >= 0.995 || d_turn <= PERP_EPS || is_within_draft(n, &frame) {
                        continue;
                    }
                    if is_compound_3d(n, &frame) && f.area >= LARGE_FEATURE_PLANE_AREA_MM2 {
                        has_non_turnmill = true;
                        break;
                    }
                }
            }
            if !has_non_turnmill {
                return FiveAxisAssessment::not_five_axis(
                    "Rotational turning / simple turn-mill geometry deferred to lathe classifier.",
                );
            }
        }
    }

    // Proof A: Simultaneous 5-axis.
    let multi_axis_freeform = freeform_requires_multi_axis(&freeform_normals, &frame);
    let is_simultaneous = multi_axis_freeform
        && ((freeform_count >= 8 && freeform_area_fraction >= 0.10) || freeform_area_fraction >= 0.15);

    // Proof B: 3+2 Indexed 5-axis.
    let mut compound_3d_holes = 0usize;
    let mut compound_3d_planes = 0usize;
    let mut non_cardinal_clusters: Vec<DirBucket> = Vec::new();
    let mut non_cardinal_hole_clusters: Vec<DirBucket> = Vec::new();
    let mut non_cardinal_plane_normals: Vec<V3> = Vec::new();

    for h in &holes {
        if is_cardinal(h.dir, &frame) || is_within_draft(h.dir, &frame) {
            continue;
        }
        if let Some(turn_axis) = turn_axis_guard {
            if freeform_area_fraction < 0.08 && dot(h.dir, turn_axis).abs() <= PERP_EPS {
                continue;
            }
        }
        let diam = 2.0 * h.radius;
        let est_len = if diam > 1e-6 {
            h.area / (std::f64::consts::PI * diam * (h.span_deg / 360.0).max(0.25))
        } else {
            0.0
        };
        if h.span_deg >= MIN_HOLE_SPAN_DEG
            && diam >= MIN_HOLE_DIAMETER_MM
            && est_len / diam >= MIN_HOLE_LD_RATIO
        {
            if is_compound_3d(h.dir, &frame) {
                compound_3d_holes += 1;
            }
            add_unsigned_cluster(&mut non_cardinal_clusters, h.dir, h.area, true);
            add_unsigned_cluster(&mut non_cardinal_hole_clusters, h.dir, h.area, true);
        }
    }

    for f in &geometry.face_features {
        if f.surface_type != "plane" || f.area < min_plane_area {
            continue;
        }
        let Some(nt) = f.oriented_normal.or(f.normal) else {
            continue;
        };
        let Some(n) = unit([nt.0, nt.1, nt.2]) else {
            continue;
        };
        if is_cardinal(n, &frame) || is_within_draft(n, &frame) {
            continue;
        }
        // In StepGeometry, approximate min width via edge lengths if available; otherwise require
        // area >= 25 mmÂ² (already checked) and exclude 3-edge corner bevels.
        let edge_ids = geometry.face_edges.get(&f.index);
        if let Some(eids) = edge_ids {
            if eids.len() <= 3 && f.area < LARGE_FEATURE_PLANE_AREA_MM2 {
                continue;
            }
            let min_edge = eids
                .iter()
                .filter_map(|eid| {
                    geometry
                        .edge_features
                        .get(*eid as usize)
                        .filter(|e| e.length > 1e-4)
                        .map(|e| e.length)
                })
                .reduce(f64::min);
            if let Some(me) = min_edge {
                if me < MIN_FEATURE_PLANE_WIDTH_MM && f.area < LARGE_FEATURE_PLANE_AREA_MM2 {
                    continue;
                }
            }
        }
        if is_compound_3d(n, &frame) {
            compound_3d_planes += 1;
        }
        non_cardinal_plane_normals.push(n);
        add_unsigned_cluster(&mut non_cardinal_clusters, n, f.area, false);
    }

    let all_non_cardinal_are_single_axis_25d_walls = non_cardinal_hole_clusters.is_empty()
        && compound_3d_holes == 0
        && compound_3d_planes == 0
        && !non_cardinal_plane_normals.is_empty()
        && frame
            .iter()
            .any(|&ax| non_cardinal_plane_normals.iter().all(|&n| dot(n, ax).abs() <= PERP_EPS));

    let compound_3d_feature_count = compound_3d_holes + compound_3d_planes;
    let non_cardinal_area: f64 = non_cardinal_clusters.iter().map(|c| c.area).sum();
    let non_cardinal_area_fraction = (non_cardinal_area / total_area).clamp(0.0, 1.0);
    let cluster_count = if all_non_cardinal_are_single_axis_25d_walls {
        0
    } else {
        non_cardinal_clusters.len()
    };

    let is_indexed_3plus2 = !all_non_cardinal_are_single_axis_25d_walls
        && (compound_3d_feature_count >= 1
            || (cluster_count >= 4 && non_cardinal_area_fraction >= 0.12)
            || cluster_count >= 6
            || non_cardinal_hole_clusters.len() >= 4);

    if !is_simultaneous && !is_indexed_3plus2 {
        return FiveAxisAssessment {
            is_five_axis: false,
            mode: FiveAxisMode::None,
            confidence: 0.0,
            summary: "No 5-axis simultaneous freeform or multi-angle indexed features detected."
                .to_string(),
            non_cardinal_direction_clusters: cluster_count,
            compound_3d_feature_count,
            freeform_face_count: freeform_count,
            freeform_area_fraction,
            reasons: Vec::new(),
        };
    }

    let mut reasons = Vec::new();
    if is_simultaneous {
        reasons.push(format!(
            "Multi-axis sculpted freeform geometry: {freeform_count} faces ({:.1}% of part area) not visible from any single cardinal direction",
            freeform_area_fraction * 100.0
        ));
    }
    if compound_3d_holes > 0 {
        reasons.push(format!(
            "{compound_3d_holes} internal cylindrical hole(s) at compound 3D angles (>3Â° from all principal planes)"
        ));
    }
    if compound_3d_planes > 0 {
        reasons.push(format!(
            "{compound_3d_planes} planar pad/pocket face(s) at compound 3D angles (>3Â° from all principal planes)"
        ));
    }
    if cluster_count >= 4 {
        reasons.push(format!(
            "{cluster_count} distinct non-cardinal approach direction clusters ({:.1}% of part area)",
            non_cardinal_area_fraction * 100.0
        ));
    }

    let (mode, confidence, summary) = match (is_simultaneous, is_indexed_3plus2) {
        (true, true) => (
            FiveAxisMode::Hybrid,
            0.97,
            format!(
                "Hybrid 3+2 indexed and simultaneous 5-axis geometry ({freeform_count} freeform faces, {cluster_count} non-cardinal clusters, {compound_3d_feature_count} compound-3D features)."
            ),
        ),
        (true, false) => (
            FiveAxisMode::Simultaneous5Axis,
            if freeform_area_fraction >= 0.20 { 0.96 } else { 0.92 },
            format!(
                "Simultaneous 5-axis multi-direction freeform geometry ({freeform_count} faces, {:.1}% area).",
                freeform_area_fraction * 100.0
            ),
        ),
        (false, true) => (
            FiveAxisMode::Indexed3Plus2,
            if compound_3d_feature_count >= 2 || cluster_count >= 6 {
                0.95
            } else {
                0.91
            },
            format!(
                "3+2 indexed 5-axis geometry ({compound_3d_feature_count} compound-3D features, {cluster_count} non-cardinal approach clusters)."
            ),
        ),
        (false, false) => unreachable!(),
    };

    FiveAxisAssessment {
        is_five_axis: true,
        mode,
        confidence,
        summary,
        non_cardinal_direction_clusters: cluster_count,
        compound_3d_feature_count,
        freeform_face_count: freeform_count,
        freeform_area_fraction,
        reasons,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::models::{ClassificationResult, ClassificationStatus, FaceFeature, ProcessFamily, StepGeometry};
    use sc_occ::solidcore_ops::{make_box, make_cylinder};
    use std::path::Path;
    use std::sync::Arc;
    use std::time::Instant;

    fn make_plane_ff(index: i64, area: f64, center: (f64, f64, f64), normal: (f64, f64, f64)) -> FaceFeature {
        FaceFeature {
            index,
            surface_type: "plane".to_string(),
            area,
            center,
            orientation: 0,
            normal: Some(normal),
            oriented_normal: Some(normal),
            axis_origin: None,
            axis_direction: None,
            radius: None,
            angular_span: None,
            body_id: 0,
            concave: None,
            extrusion_direction: None,
        }
    }

    fn make_cyl_ff(
        index: i64,
        area: f64,
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radius: f64,
        span_rad: f64,
        concave: bool,
    ) -> FaceFeature {
        FaceFeature {
            index,
            surface_type: "cylinder".to_string(),
            area,
            center: origin,
            orientation: 0,
            normal: None,
            oriented_normal: None,
            axis_origin: Some(origin),
            axis_direction: Some(axis),
            radius: Some(radius),
            angular_span: Some(span_rad),
            body_id: 0,
            concave: Some(concave),
            extrusion_direction: None,
        }
    }

    #[test]
    fn process_family_mill_5axis_serde_and_parsing() {
        assert_eq!(ProcessFamily::MILL_5AXIS.as_str(), "mill_5axis");
        assert_eq!(ProcessFamily::from_value("mill_5axis").unwrap(), ProcessFamily::MILL_5AXIS);
        assert_eq!(ProcessFamily::from_value("five_axis").unwrap(), ProcessFamily::MILL_5AXIS);
        assert_eq!(ProcessFamily::from_value("5axis").unwrap(), ProcessFamily::MILL_5AXIS);
        assert_eq!(
            serde_json::to_string(&ProcessFamily::MILL_5AXIS).unwrap(),
            "\"mill_5axis\""
        );

        // Verify zero JSON diff for non-5-axis parts: `five_axis_evidence` is omitted when None.
        let non_5x = crate::classifier::_family_only(
            Some(ProcessFamily::MILLING),
            Some(0.95),
            ClassificationStatus::CLASSIFIED,
            vec![],
            None,
            None,
        );
        let serialized: serde_json::Value = serde_json::to_value(&non_5x).unwrap();
        assert!(
            serialized.get("five_axis_evidence").is_none(),
            "five_axis_evidence must be omitted when None for non-5-axis parts"
        );
        let _ = ClassificationResult::to_dict(&non_5x);
    }

    #[test]
    fn orthogonal_block_with_fillets_and_chamfers_is_not_five_axis() {
        // (a) Real SolidCore 3-axis orthogonal block via MfgPartModel Tier 0.
        let body = make_box([0.0, 0.0, 0.0], [100.0, 80.0, 40.0]).expect("make_box");
        let model = MfgPartModel::from_body(&body).expect("MfgPartModel::from_body");
        let assess = detect_five_axis_from_mfg_model(&model);
        assert!(!assess.is_five_axis, "plain orthogonal block must not be 5-axis: {assess:?}");
        assert_eq!(assess.mode, FiveAxisMode::None);

        // Synthetic StepGeometry orthogonal block with 45-deg edge chamfers & R4 fillets -> NOT 5-axis.
        let mut geom = StepGeometry::new("block_chamfered.step".into(), "block_chamfered.step".into());
        geom.body_count = 1;
        geom.volume = Some(100.0 * 80.0 * 40.0);
        geom.surface_area = Some(2.0 * (100.0 * 80.0 + 100.0 * 40.0 + 80.0 * 40.0) + 120.0);
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        geom.face_features = vec![
            make_plane_ff(0, 8000.0, (50.0, 40.0, 40.0), (0.0, 0.0, 1.0)),
            make_plane_ff(1, 8000.0, (50.0, 40.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane_ff(2, 4000.0, (50.0, 80.0, 20.0), (0.0, 1.0, 0.0)),
            make_plane_ff(3, 4000.0, (50.0, 0.0, 20.0), (0.0, -1.0, 0.0)),
            make_plane_ff(4, 3200.0, (100.0, 40.0, 20.0), (1.0, 0.0, 0.0)),
            make_plane_ff(5, 3200.0, (0.0, 40.0, 20.0), (-1.0, 0.0, 0.0)),
            // Narrow edge-break chamfers (< 0.4% of total area / small area).
            make_plane_ff(6, 20.0, (50.0, 80.0, 40.0), (0.0, inv_s2, inv_s2)),
            make_plane_ff(7, 20.0, (50.0, 0.0, 40.0), (0.0, -inv_s2, inv_s2)),
            make_plane_ff(8, 20.0, (100.0, 40.0, 40.0), (inv_s2, 0.0, inv_s2)),
            make_plane_ff(9, 20.0, (0.0, 40.0, 40.0), (-inv_s2, 0.0, inv_s2)),
            // Small external corner fillets (R=4 mm, 90 deg).
            make_cyl_ff(10, 40.0, (96.0, 76.0, 20.0), (0.0, 0.0, 1.0), 4.0, std::f64::consts::FRAC_PI_2, false),
            // Cardinal through-hole along Z.
            make_cyl_ff(11, 2.0 * std::f64::consts::PI * 5.0 * 40.0, (50.0, 40.0, 20.0), (0.0, 0.0, 1.0), 5.0, 2.0 * std::f64::consts::PI, true),
        ];
        let g_assess = detect_five_axis_from_geometry(&geom);
        assert!(
            !g_assess.is_five_axis,
            "3-axis orthogonal block with fillets & chamfers must NOT be 5-axis: {g_assess:?}"
        );
    }

    #[test]
    fn simple_turn_mill_shaft_with_radial_cross_holes_is_not_five_axis() {
        // (b) Real SolidCore cylinder via MfgPartModel Tier 0.
        let cyl = make_cylinder([0.0, 0.0, 0.0], 20.0, 120.0).expect("make_cylinder");
        let model = MfgPartModel::from_body(&cyl).expect("MfgPartModel::from_body");
        let assess = detect_five_axis_from_mfg_model(&model);
        assert!(!assess.is_five_axis, "plain shaft must not be 5-axis: {assess:?}");

        // Synthetic turn-mill shaft with 6 radial cross-holes at 0/30/60/90/120/150 deg around Z -> NOT 5-axis.
        let mut geom = StepGeometry::new("turn_mill_shaft.step".into(), "turn_mill_shaft.step".into());
        geom.body_count = 1;
        let outer_cyl_area = 2.0 * std::f64::consts::PI * 20.0 * 120.0; // ~15080 mm^2
        let end_area = std::f64::consts::PI * 20.0 * 20.0;
        let hole_area = 2.0 * std::f64::consts::PI * 3.0 * 40.0; // Ã˜6 x 40 mm radial hole
        geom.volume = Some(std::f64::consts::PI * 20.0 * 20.0 * 120.0);
        geom.surface_area = Some(outer_cyl_area + 2.0 * end_area + 6.0 * hole_area);
        geom.face_features = vec![
            make_cyl_ff(0, outer_cyl_area, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 20.0, 2.0 * std::f64::consts::PI, false),
            make_plane_ff(1, end_area, (0.0, 0.0, 120.0), (0.0, 0.0, 1.0)),
            make_plane_ff(2, end_area, (0.0, 0.0, 0.0), (0.0, 0.0, -1.0)),
        ];
        for (k, deg) in [0.0_f64, 30.0, 60.0, 90.0, 120.0, 150.0].iter().enumerate() {
            let rad = deg.to_radians();
            geom.face_features.push(make_cyl_ff(
                (k + 3) as i64,
                hole_area,
                (0.0, 0.0, 20.0 + k as f64 * 15.0),
                (rad.cos(), rad.sin(), 0.0),
                3.0,
                2.0 * std::f64::consts::PI,
                true,
            ));
        }
        let g_assess = detect_five_axis_from_geometry(&geom);
        assert!(
            !g_assess.is_five_axis,
            "simple turn-mill shaft with radial cross-holes must NOT be 5-axis: {g_assess:?}"
        );
    }

    #[test]
    fn synthetic_3plus2_compound_angle_hole_and_pocket_is_mill_5axis() {
        // (c) Synthetic 3+2 indexed block with a compound-3D drilled hole and compound-3D mounting pad.
        let mut geom = StepGeometry::new("compound_3plus2.step".into(), "compound_3plus2.step".into());
        geom.body_count = 1;
        geom.volume = Some(100.0 * 100.0 * 60.0);
        geom.surface_area = Some(46_000.0);
        // Compound-3D unit vector (~35 deg from all 3 principal axes, > 3 deg from XY/XZ/YZ).
        let c_len = (0.55_f64 * 0.55 + 0.62 * 0.62 + 0.56 * 0.56).sqrt();
        let c_dir = (0.55 / c_len, 0.62 / c_len, 0.56 / c_len);
        let hole_area = 2.0 * std::f64::consts::PI * 5.0 * 25.0; // Ã˜10 x 25 mm (L/D = 2.5)
        geom.face_features = vec![
            make_plane_ff(0, 10000.0, (50.0, 50.0, 60.0), (0.0, 0.0, 1.0)),
            make_plane_ff(1, 10000.0, (50.0, 50.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane_ff(2, 6000.0, (50.0, 100.0, 30.0), (0.0, 1.0, 0.0)),
            make_plane_ff(3, 6000.0, (50.0, 0.0, 30.0), (0.0, -1.0, 0.0)),
            make_plane_ff(4, 6000.0, (100.0, 50.0, 30.0), (1.0, 0.0, 0.0)),
            make_plane_ff(5, 6000.0, (0.0, 50.0, 30.0), (-1.0, 0.0, 0.0)),
            // Compound-angle mounting pad (600 mm^2) + coaxial compound-angle internal hole.
            make_plane_ff(6, 600.0, (75.0, 75.0, 45.0), c_dir),
            make_cyl_ff(7, hole_area, (75.0, 75.0, 45.0), c_dir, 5.0, 2.0 * std::f64::consts::PI, true),
        ];

        let assess = detect_five_axis_from_geometry(&geom);
        assert!(assess.is_five_axis, "compound-3D feature must trigger 5-axis: {assess:?}");
        assert_eq!(assess.mode, FiveAxisMode::Indexed3Plus2);
        assert!(assess.compound_3d_feature_count >= 1);

        let res = crate::classify_geometry(&geom, None, None, None, None, false);
        assert_eq!(res.family, Some(ProcessFamily::MILL_5AXIS));
        assert_eq!(res.status, ClassificationStatus::CLASSIFIED);
        assert!(res.five_axis_evidence.is_some());
    }

    #[test]
    fn single_direction_3axis_sculpted_top_is_not_five_axis() {
        let mut geom = StepGeometry::new("sculpted_top_3axis.step".into(), "sculpted_top_3axis.step".into());
        geom.body_count = 1;
        geom.volume = Some(100.0 * 100.0 * 30.0);
        geom.surface_area = Some(32_000.0);
        geom.face_features = vec![
            make_plane_ff(0, 10000.0, (50.0, 50.0, 0.0), (0.0, 0.0, -1.0)),
            make_plane_ff(1, 3000.0, (50.0, 100.0, 15.0), (0.0, 1.0, 0.0)),
            make_plane_ff(2, 3000.0, (50.0, 0.0, 15.0), (0.0, -1.0, 0.0)),
            make_plane_ff(3, 3000.0, (100.0, 50.0, 15.0), (1.0, 0.0, 0.0)),
            make_plane_ff(4, 3000.0, (0.0, 50.0, 15.0), (-1.0, 0.0, 0.0)),
        ];
        // 12 sculpted B-spline patches all facing upward (+Z visibility >= 0.65).
        for k in 0..12 {
            let ang = (k as f64) * (std::f64::consts::TAU / 12.0);
            let nx = 0.4 * ang.cos();
            let ny = 0.4 * ang.sin();
            let nz = (1.0_f64 - 0.16).sqrt();
            geom.face_features.push(FaceFeature {
                index: 5 + k,
                surface_type: "bspline".to_string(),
                area: 800.0,
                center: (50.0 + 20.0 * ang.cos(), 50.0 + 20.0 * ang.sin(), 30.0),
                orientation: 0,
                normal: Some((nx, ny, nz)),
                oriented_normal: Some((nx, ny, nz)),
                axis_origin: None,
                axis_direction: None,
                radius: None,
                angular_span: None,
                body_id: 0,
                concave: None,
                extrusion_direction: None,
            });
        }
        let assess = detect_five_axis_from_geometry(&geom);
        assert!(
            !assess.is_five_axis,
            "single-direction +Z sculpted surface must remain 3-axis milling: {assess:?}"
        );
    }

    #[test]
    fn emm0sh_step_classifies_as_hybrid_mill_5axis_fast() {
        let step_path = Path::new(r"C:\Users\Rajesh\Downloads\The Part - @emm0sh.step");
        if !step_path.exists() {
            return;
        }

        let mut reader = sc_occ::STEPControl::STEPControl_Reader::new();
        let status = reader
            .ReadFile(&step_path.to_string_lossy())
            .expect("ReadFile");
        assert_eq!(status, sc_occ::IFSelect::IFSelect_RetDone);
        reader.TransferRoots().expect("TransferRoots");
        let shape = reader.OneShape().expect("OneShape");
        let brep = shape.solidcore_brep().expect("solidcore_brep");
        let model = MfgPartModel::from_brep(brep).expect("MfgPartModel::from_brep");

        // Measure pure Tier-0 5-axis detection and family classification AFTER Tier 0 is built.
        let t0 = Instant::now();
        let assessment = detect_five_axis_from_mfg_model(&model);
        let detect_ms = t0.elapsed().as_secs_f64() * 1000.0;

        let t1 = Instant::now();
        let fam_res = crate::classify_family_with_mfg_model(
            Arc::clone(&model),
            "The Part - @emm0sh.step",
            None,
        );
        let classify_ms = t1.elapsed().as_secs_f64() * 1000.0;

        eprintln!(
            "emm0sh Tier-0 5-axis benchmark: detect={detect_ms:.2}ms, classify_family={classify_ms:.2}ms, mode={}, conf={:.3}, clusters={}, compound_3d={}, freeform_faces={} ({:.1}%)",
            assessment.mode.as_str(),
            assessment.confidence,
            assessment.non_cardinal_direction_clusters,
            assessment.compound_3d_feature_count,
            assessment.freeform_face_count,
            assessment.freeform_area_fraction * 100.0,
        );

        assert!(assessment.is_five_axis, "expected 5-axis: {assessment:?}");
        assert_eq!(
            assessment.mode,
            FiveAxisMode::Hybrid,
            "expected hybrid_3plus2_and_simultaneous: {assessment:?}"
        );
        assert_eq!(fam_res.family, Some(ProcessFamily::MILL_5AXIS));
        assert_eq!(fam_res.status, ClassificationStatus::CLASSIFIED);
        assert!(fam_res.five_axis_evidence.is_some());
        assert!(
            classify_ms < 100.0,
            "Tier-0 5-axis classification must complete in <100ms, took {classify_ms:.2}ms"
        );
    }
}
