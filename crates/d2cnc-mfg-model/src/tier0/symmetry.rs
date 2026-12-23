//! Tier 0 `SymmetryMap`: exact global mirror symmetry plane detection and mirrored
//! `(FaceId, FaceId)` pairing across the solid.

use d2cnc_cad::types::{BoundingBox, Vec3};
use serde::{Deserialize, Serialize};

use crate::ids::FaceId;
use crate::math::{
    canonical_axis, dist, dot, reflect_point, reflect_vector, sub, unit,
};
use crate::tier0::mass::MassAndFrame;
use crate::tier0::topology::{FaceAdjacencyGraph, MfgFace, SurfaceClass};

/// One verified global mirror symmetry plane of the solid.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SymmetryPlane {
    /// Point on the symmetry plane (solid center of mass).
    pub origin: Vec3,
    /// Canonical unit normal of the symmetry plane.
    pub normal: Vec3,
    /// Worst-case face reflection discrepancy in mm across all faces.
    pub max_face_error_mm: f64,
    /// True if this plane's normal aligns with a principal inertia axis.
    pub is_principal_plane: bool,
    /// Canonical pairs `(min_id, max_id)` of distinct faces that mirror onto each other.
    pub mirrored_pairs: Vec<(FaceId, FaceId)>,
    /// Faces that map onto themselves across this symmetry plane.
    pub self_symmetric_faces: Vec<FaceId>,
}

impl SymmetryPlane {
    /// Return the mirrored partner of `face` across this plane (or `Some(face)` if self-symmetric).
    pub fn partner(&self, face: FaceId) -> Option<FaceId> {
        for &(a, b) in &self.mirrored_pairs {
            if a == face {
                return Some(b);
            }
            if b == face {
                return Some(a);
            }
        }
        self.self_symmetric_faces
            .binary_search(&face)
            .ok()
            .map(|_| face)
    }

    /// Return true when `faces_a` and `faces_b` are exact mirror images of each other across this plane.
    pub fn are_face_sets_mirrored(&self, faces_a: &[FaceId], faces_b: &[FaceId]) -> bool {
        if faces_a.len() != faces_b.len() || faces_a.is_empty() {
            return false;
        }
        faces_a.iter().all(|&fa| {
            self.partner(fa)
                .is_some_and(|fb| faces_b.contains(&fb))
        })
    }
}

/// Global mirror symmetry planes and exact face-pair mappings for a solid.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SymmetryMap {
    pub planes: Vec<SymmetryPlane>,
}

impl SymmetryMap {
    /// Detect all exact global mirror symmetry planes of the solid.
    pub(crate) fn detect(mass: &MassAndFrame, topo: &FaceAdjacencyGraph) -> Self {
        if topo.faces.is_empty() {
            return Self::default();
        }
        let origin = mass.center_of_mass_mm;
        let diag = mass.local_aabb_mm.diagonal().max(1.0);
        let pos_tol = (diag * 1e-3).clamp(0.05, 0.25);

        let mut candidates: Vec<Vec3> = Vec::new();
        // 1. World axes (critical when inertia moments are degenerate / equal).
        push_unique_normal(&mut candidates, [1.0, 0.0, 0.0]);
        push_unique_normal(&mut candidates, [0.0, 1.0, 0.0]);
        push_unique_normal(&mut candidates, [0.0, 0.0, 1.0]);
        // 2. Principal inertia axes.
        for &ax in &mass.principal_axes {
            push_unique_normal(&mut candidates, ax);
        }
        // 3. Planar normals and coaxial axes.
        for f in &topo.faces {
            if let Some(ax) = f.analytic.axis_or_normal {
                push_unique_normal(&mut candidates, ax);
            }
        }
        // 4. Midpoint difference normals between pairs of equal-area same-class faces (catches diagonal planes).
        if topo.faces.len() <= 256 {
            for i in 0..topo.faces.len() {
                let fi = &topo.faces[i];
                for j in (i + 1)..topo.faces.len() {
                    let fj = &topo.faces[j];
                    if fi.surface_class != fj.surface_class || fi.material_side != fj.material_side {
                        continue;
                    }
                    let area_tol = (fi.area_mm2.max(fj.area_mm2) * 1e-2).max(1e-2);
                    if (fi.area_mm2 - fj.area_mm2).abs() > area_tol {
                        continue;
                    }
                    let diff = sub(fi.centroid_mm, fj.centroid_mm);
                    if let Some(dir) = unit(diff) {
                        // Only keep candidates where midpoint lies near the plane through CoM.
                        let mid = [
                            0.5 * (fi.centroid_mm[0] + fj.centroid_mm[0]),
                            0.5 * (fi.centroid_mm[1] + fj.centroid_mm[1]),
                            0.5 * (fi.centroid_mm[2] + fj.centroid_mm[2]),
                        ];
                        if dot(sub(mid, origin), dir).abs() <= pos_tol {
                            push_unique_normal(&mut candidates, dir);
                        }
                    }
                }
            }
        }

        let mut planes = Vec::new();
        for normal in candidates {
            if let Some(plane) = verify_symmetry_plane(origin, normal, mass, topo, pos_tol) {
                planes.push(plane);
            }
        }

        // Deterministic ordering: principal planes first, then lowest error, then normal vector.
        planes.sort_by(|a, b| {
            b.is_principal_plane
                .cmp(&a.is_principal_plane)
                .then_with(|| a.max_face_error_mm.total_cmp(&b.max_face_error_mm))
                .then_with(|| a.normal[0].total_cmp(&b.normal[0]))
                .then_with(|| a.normal[1].total_cmp(&b.normal[1]))
                .then_with(|| a.normal[2].total_cmp(&b.normal[2]))
        });

        Self { planes }
    }

    /// True if at least one exact global mirror symmetry plane exists.
    pub fn has_global_mirror_symmetry(&self) -> bool {
        !self.planes.is_empty()
    }

    /// Look up the mirrored partner of `face` on plane `plane_idx`.
    pub fn mirrored_partner(&self, plane_idx: usize, face: FaceId) -> Option<FaceId> {
        self.planes.get(plane_idx)?.partner(face)
    }
}

fn push_unique_normal(list: &mut Vec<Vec3>, v: Vec3) {
    let Some(c) = canonical_axis(v) else { return };
    if list.iter().all(|&existing| dot(existing, c).abs() < 0.9999) {
        list.push(c);
    }
}

fn verify_symmetry_plane(
    origin: Vec3,
    normal: Vec3,
    mass: &MassAndFrame,
    topo: &FaceAdjacencyGraph,
    pos_tol: f64,
) -> Option<SymmetryPlane> {
    let n_faces = topo.faces.len();
    let mut partner: Vec<Option<usize>> = vec![None; n_faces];
    let mut max_err = 0.0f64;

    // Spatial index by (surface_class, material_side, loop_count) sorted by centroid X so
    // mirror lookup runs in O(log F) per face instead of O(F^2) on 3,000+ face panels.
    let mut buckets: std::collections::HashMap<
        (SurfaceClass, crate::tier0::topology::MaterialSide, usize),
        Vec<(f64, usize)>,
    > = std::collections::HashMap::new();
    for (idx, f) in topo.faces.iter().enumerate() {
        buckets
            .entry((f.surface_class, f.material_side, f.loops.len()))
            .or_default()
            .push((f.centroid_mm[0], idx));
    }
    for list in buckets.values_mut() {
        list.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    }

    for i in 0..n_faces {
        if partner[i].is_some() {
            continue;
        }
        let fi = &topo.faces[i];
        let refl_centroid = reflect_point(fi.centroid_mm, origin, normal);
        let refl_bbox = reflect_bbox(&fi.aabb_mm, origin, normal);
        let refl_normal = reflect_vector(fi.outward_normal, normal);
        let refl_axis = fi
            .analytic
            .axis_or_normal
            .map(|a| reflect_vector(a, normal));

        let Some(bucket) = buckets.get(&(fi.surface_class, fi.material_side, fi.loops.len())) else {
            return None;
        };
        let x_lo = refl_centroid[0] - pos_tol - 1e-6;
        let x_hi = refl_centroid[0] + pos_tol + 1e-6;
        let start = bucket.partition_point(|&(x, _)| x < x_lo);

        let mut best_j: Option<usize> = None;
        let mut best_err = f64::INFINITY;

        for &(cx, j) in &bucket[start..] {
            if cx > x_hi {
                break;
            }
            if j < i || (j != i && partner[j].is_some()) {
                continue;
            }
            let fj = &topo.faces[j];
            if !faces_compatible_under_mirror(
                fi,
                fj,
                refl_centroid,
                &refl_bbox,
                refl_normal,
                refl_axis,
                pos_tol,
            ) {
                continue;
            }
            let err = dist(refl_centroid, fj.centroid_mm)
                .max(bbox_corner_error(&refl_bbox, &fj.aabb_mm));
            if err < best_err {
                best_err = err;
                best_j = Some(j);
            }
        }

        let j = best_j?;
        if best_err > pos_tol {
            return None;
        }
        partner[i] = Some(j);
        partner[j] = Some(i);
        if best_err > max_err {
            max_err = best_err;
        }
    }

    let mut mirrored_pairs = Vec::new();
    let mut self_symmetric_faces = Vec::new();
    for (i, p) in partner.into_iter().enumerate() {
        let j = p?;
        if i == j {
            self_symmetric_faces.push(FaceId(i as u32));
        } else if i < j {
            mirrored_pairs.push((FaceId(i as u32), FaceId(j as u32)));
        }
    }

    let is_principal_plane = mass
        .principal_axes
        .iter()
        .any(|&ax| dot(ax, normal).abs() >= 0.995);

    Some(SymmetryPlane {
        origin,
        normal,
        max_face_error_mm: max_err,
        is_principal_plane,
        mirrored_pairs,
        self_symmetric_faces,
    })
}

fn faces_compatible_under_mirror(
    fi: &MfgFace,
    fj: &MfgFace,
    refl_centroid: Vec3,
    refl_bbox: &BoundingBox,
    refl_normal: Vec3,
    refl_axis: Option<Vec3>,
    pos_tol: f64,
) -> bool {
    if fi.surface_class != fj.surface_class || fi.material_side != fj.material_side {
        return false;
    }
    if fi.loops.len() != fj.loops.len() {
        return false;
    }
    let area_tol = (fi.area_mm2.max(fj.area_mm2) * 0.015).max(0.05);
    if (fi.area_mm2 - fj.area_mm2).abs() > area_tol {
        return false;
    }
    if dist(refl_centroid, fj.centroid_mm) > pos_tol {
        return false;
    }
    if bbox_corner_error(refl_bbox, &fj.aabb_mm) > pos_tol * 2.0 {
        return false;
    }
    if let (Some(r1), Some(r2)) = (fi.analytic.radius_mm, fj.analytic.radius_mm) {
        if (r1 - r2).abs() > 0.02 {
            return false;
        }
    }
    if fi.surface_class == SurfaceClass::Plane {
        if dot(refl_normal, fj.outward_normal) < 0.99 {
            return false;
        }
    } else if let (Some(ra), Some(aj)) = (refl_axis, fj.analytic.axis_or_normal) {
        if dot(ra, aj).abs() < 0.99 {
            return false;
        }
    }
    true
}

fn reflect_bbox(bbox: &BoundingBox, origin: Vec3, normal: Vec3) -> BoundingBox {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for ix in 0..2 {
        for iy in 0..2 {
            for iz in 0..2 {
                let corner = [
                    if ix == 0 { bbox.min[0] } else { bbox.max[0] },
                    if iy == 0 { bbox.min[1] } else { bbox.max[1] },
                    if iz == 0 { bbox.min[2] } else { bbox.max[2] },
                ];
                let r = reflect_point(corner, origin, normal);
                for k in 0..3 {
                    if r[k] < min[k] {
                        min[k] = r[k];
                    }
                    if r[k] > max[k] {
                        max[k] = r[k];
                    }
                }
            }
        }
    }
    BoundingBox::new(min, max)
}

fn bbox_corner_error(a: &BoundingBox, b: &BoundingBox) -> f64 {
    let mut err = 0.0f64;
    for k in 0..3 {
        err = err.max((a.min[k] - b.min[k]).abs());
        err = err.max((a.max[k] - b.max[k]).abs());
    }
    err
}
