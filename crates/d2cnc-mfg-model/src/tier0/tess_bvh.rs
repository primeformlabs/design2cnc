//! Tier 0 `SharedTessAndBvh`: single shared `Arc<solidcore_tess::TessPlan>` plus lazy
//! `OnceLock<Bvh3D>` with canonical `face_id -> triangle_range` indexing and fast ray /
//! proximity / cylinder-clearance queries.

use std::ops::Range;
use std::sync::{Arc, OnceLock};

use d2cnc_cad::types::{BoundingBox, Vec3};
use serde::{Deserialize, Serialize};
use solidcore_record::brep::Brep;
use solidcore_tess::{MeshTolerance, TessPlan};

use crate::error::{MfgModelError, Result};
use crate::ids::FaceId;
use crate::math::{
    add, closest_point_on_triangle, cross, dist_sq, dot, point_to_aabb_dist_sq, scale, sub, unit,
};

const LEAF_MAX_TRIS: usize = 8;

/// Contiguous slice of triangles belonging to one canonical [`FaceId`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TriangleRange {
    pub start: u32,
    pub count: u32,
}

impl TriangleRange {
    #[inline]
    pub fn as_range(self) -> Range<usize> {
        let s = self.start as usize;
        s..(s + self.count as usize)
    }
}

/// Ray intersection hit against [`Bvh3D`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BvhHit {
    pub distance_mm: f64,
    pub point: Vec3,
    pub normal: Vec3,
    pub face_id: FaceId,
    pub triangle_index: u32,
}

/// Nearest-surface proximity query result from [`Bvh3D`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProximityQueryResult {
    pub distance_mm: f64,
    pub closest_point: Vec3,
    pub face_id: FaceId,
}

#[derive(Clone, Debug)]
struct BvhNode {
    bounds: BoundingBox,
    /// If `count > 0`, leaf covering `tri_indices[first_or_left .. first_or_left + count]`.
    /// Otherwise interior node with children `first_or_left` and `right`.
    first_or_left: u32,
    right: u32,
    count: u32,
}

/// Flat cache-friendly 3D AABB BVH built over triangles grouped contiguously by [`FaceId`].
#[derive(Debug)]
pub struct Bvh3D {
    positions: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    tri_face: Vec<FaceId>,
    face_triangle_ranges: Vec<TriangleRange>,
    nodes: Vec<BvhNode>,
    tri_indices: Vec<u32>,
}

impl Bvh3D {
    /// Evaluate a [`TessPlan`] and build a face-indexed `Bvh3D`.
    pub(crate) fn from_plan(plan: &TessPlan, face_count: usize) -> Self {
        let (mesh, _refused) = plan.evaluate();
        let positions: Vec<Vec3> = mesh.positions.iter().map(|p| [p.x, p.y, p.z]).collect();

        // Group triangles contiguously by canonical FaceId so every face has a single Range.
        let mut per_face: Vec<Vec<[u32; 3]>> = vec![Vec::new(); face_count];
        for (tri, fid) in mesh.triangles.into_iter().zip(mesh.tri_face) {
            if let Some(bucket) = per_face.get_mut(fid as usize) {
                bucket.push(tri);
            }
        }

        let total_tris: usize = per_face.iter().map(Vec::len).sum();
        let mut triangles = Vec::with_capacity(total_tris);
        let mut tri_face = Vec::with_capacity(total_tris);
        let mut face_triangle_ranges = Vec::with_capacity(face_count);

        for (fid, bucket) in per_face.into_iter().enumerate() {
            let start = triangles.len() as u32;
            let count = bucket.len() as u32;
            triangles.extend(bucket);
            tri_face.resize(triangles.len(), FaceId(fid as u32));
            face_triangle_ranges.push(TriangleRange { start, count });
        }

        let mut tri_bounds = Vec::with_capacity(triangles.len());
        let mut tri_centroids = Vec::with_capacity(triangles.len());
        for tri in &triangles {
            let v0 = positions[tri[0] as usize];
            let v1 = positions[tri[1] as usize];
            let v2 = positions[tri[2] as usize];
            let min = [
                v0[0].min(v1[0]).min(v2[0]),
                v0[1].min(v1[1]).min(v2[1]),
                v0[2].min(v1[2]).min(v2[2]),
            ];
            let max = [
                v0[0].max(v1[0]).max(v2[0]),
                v0[1].max(v1[1]).max(v2[1]),
                v0[2].max(v1[2]).max(v2[2]),
            ];
            tri_bounds.push(BoundingBox::new(min, max));
            tri_centroids.push([
                (v0[0] + v1[0] + v2[0]) / 3.0,
                (v0[1] + v1[1] + v2[1]) / 3.0,
                (v0[2] + v1[2] + v2[2]) / 3.0,
            ]);
        }

        let mut tri_indices: Vec<u32> = (0..triangles.len() as u32).collect();
        let mut nodes = Vec::with_capacity(triangles.len().max(1) * 2);
        if !tri_indices.is_empty() {
            build_node(
                0,
                tri_indices.len(),
                &mut tri_indices,
                &tri_bounds,
                &tri_centroids,
                &mut nodes,
            );
        }

        Self {
            positions,
            triangles,
            tri_face,
            face_triangle_ranges,
            nodes,
            tri_indices,
        }
    }

    #[inline]
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    #[inline]
    pub fn face_triangle_range(&self, face: FaceId) -> Range<usize> {
        self.face_triangle_ranges
            .get(face.index())
            .copied()
            .unwrap_or_default()
            .as_range()
    }

    #[inline]
    pub fn face_triangle_ranges(&self) -> &[TriangleRange] {
        &self.face_triangle_ranges
    }

    /// Cast a ray `(origin, dir)` over `[t_min, t_max]`, optionally ignoring specific faces.
    pub fn ray_cast(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f64,
        t_max: f64,
        ignore_faces: &[FaceId],
    ) -> Option<BvhHit> {
        let mut mask = vec![false; self.face_triangle_ranges.len()];
        for &fid in ignore_faces {
            if let Some(slot) = mask.get_mut(fid.index()) {
                *slot = true;
            }
        }
        self.ray_cast_masked(origin, dir, t_min, t_max, &mask)
    }

    /// Cast a ray `(origin, dir)` over `[t_min, t_max]`, skipping faces marked `true` in `ignore_mask` (O(1) per triangle).
    pub fn ray_cast_masked(
        &self,
        origin: Vec3,
        dir: Vec3,
        t_min: f64,
        t_max: f64,
        ignore_mask: &[bool],
    ) -> Option<BvhHit> {
        let dir = unit(dir)?;
        if self.nodes.is_empty() {
            return None;
        }
        let inv_dir = [
            if dir[0].abs() > 1e-15 { 1.0 / dir[0] } else { f64::INFINITY },
            if dir[1].abs() > 1e-15 { 1.0 / dir[1] } else { f64::INFINITY },
            if dir[2].abs() > 1e-15 { 1.0 / dir[2] } else { f64::INFINITY },
        ];

        let mut best_t = t_max;
        let mut best_hit: Option<BvhHit> = None;
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if !ray_intersects_aabb(origin, inv_dir, &node.bounds, t_min, best_t) {
                continue;
            }
            if node.count > 0 {
                let start = node.first_or_left as usize;
                let end = start + node.count as usize;
                for &ti in &self.tri_indices[start..end] {
                    let fid = self.tri_face[ti as usize];
                    if ignore_mask.get(fid.index()).copied().unwrap_or(false) {
                        continue;
                    }
                    let tri = self.triangles[ti as usize];
                    let v0 = self.positions[tri[0] as usize];
                    let v1 = self.positions[tri[1] as usize];
                    let v2 = self.positions[tri[2] as usize];
                    if let Some((t, normal)) = moller_trumbore(origin, dir, v0, v1, v2, t_min, best_t) {
                        best_t = t;
                        best_hit = Some(BvhHit {
                            distance_mm: t,
                            point: add(origin, scale(dir, t)),
                            normal,
                            face_id: fid,
                            triangle_index: ti,
                        });
                    }
                }
            } else {
                let left = node.first_or_left as usize;
                let right = node.right as usize;
                if sp + 2 <= stack.len() {
                    stack[sp] = right;
                    stack[sp + 1] = left;
                    sp += 2;
                }
            }
        }
        best_hit
    }

    /// Find the nearest surface point on the mesh within `max_dist`, optionally ignoring faces.
    pub fn nearest_point(
        &self,
        point: Vec3,
        max_dist: f64,
        ignore_faces: &[FaceId],
    ) -> Option<ProximityQueryResult> {
        let mut mask = vec![false; self.face_triangle_ranges.len()];
        for &fid in ignore_faces {
            if let Some(slot) = mask.get_mut(fid.index()) {
                *slot = true;
            }
        }
        self.nearest_point_masked(point, max_dist, &mask)
    }

    /// Find the nearest surface point on the mesh within `max_dist`, skipping faces marked `true` in `ignore_mask` (O(1) per triangle).
    pub fn nearest_point_masked(
        &self,
        point: Vec3,
        max_dist: f64,
        ignore_mask: &[bool],
    ) -> Option<ProximityQueryResult> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best_d2 = max_dist * max_dist;
        let mut best: Option<ProximityQueryResult> = None;
        let mut stack = [0usize; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if point_to_aabb_dist_sq(point, &node.bounds) > best_d2 {
                continue;
            }
            if node.count > 0 {
                let start = node.first_or_left as usize;
                let end = start + node.count as usize;
                for &ti in &self.tri_indices[start..end] {
                    let fid = self.tri_face[ti as usize];
                    if ignore_mask.get(fid.index()).copied().unwrap_or(false) {
                        continue;
                    }
                    let tri = self.triangles[ti as usize];
                    let v0 = self.positions[tri[0] as usize];
                    let v1 = self.positions[tri[1] as usize];
                    let v2 = self.positions[tri[2] as usize];
                    let cp = closest_point_on_triangle(point, v0, v1, v2);
                    let d2 = dist_sq(point, cp);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best = Some(ProximityQueryResult {
                            distance_mm: d2.sqrt(),
                            closest_point: cp,
                            face_id: fid,
                        });
                    }
                }
            } else {
                let left = node.first_or_left as usize;
                let right = node.right as usize;
                let dl = point_to_aabb_dist_sq(point, &self.nodes[left].bounds);
                let dr = point_to_aabb_dist_sq(point, &self.nodes[right].bounds);
                if sp + 2 <= stack.len() {
                    // Visit closer child first for tighter pruning.
                    if dl < dr {
                        stack[sp] = right;
                        stack[sp + 1] = left;
                    } else {
                        stack[sp] = left;
                        stack[sp + 1] = right;
                    }
                    sp += 2;
                }
            }
        }
        best
    }

    /// Check radial clearance along a finite axis segment `(origin + t * axis, t in [z_min, z_max])`
    /// against all non-ignored mesh triangles. Returns the tightest radial distance to any wall
    /// overlapping the axial slice `[z_min, z_max]`.
    pub fn axial_clearance_check(
        &self,
        origin: Vec3,
        axis: Vec3,
        z_min: f64,
        z_max: f64,
        max_radial_dist: f64,
        ignore_faces: &[FaceId],
    ) -> Option<ProximityQueryResult> {
        let mut mask = vec![false; self.face_triangle_ranges.len()];
        for &fid in ignore_faces {
            if let Some(slot) = mask.get_mut(fid.index()) {
                *slot = true;
            }
        }
        self.axial_clearance_check_masked(origin, axis, z_min, z_max, max_radial_dist, &mask)
    }

    /// Masked O(1)-lookup variant of [`Self::axial_clearance_check`].
    pub fn axial_clearance_check_masked(
        &self,
        origin: Vec3,
        axis: Vec3,
        z_min: f64,
        z_max: f64,
        max_radial_dist: f64,
        ignore_mask: &[bool],
    ) -> Option<ProximityQueryResult> {
        let axis = unit(axis)?;
        if self.nodes.is_empty() || z_max <= z_min {
            return None;
        }
        // Sample stations along the tool-approach column and find the tightest neighbor clearance.
        let steps = (((z_max - z_min) / 2.0).ceil() as usize).clamp(4, 24);
        let mut best: Option<ProximityQueryResult> = None;
        for i in 0..=steps {
            let z = z_min + (z_max - z_min) * (i as f64 / steps as f64);
            let station = add(origin, scale(axis, z));
            let cap = best.map_or(max_radial_dist, |b| b.distance_mm);
            if let Some(hit) = self.nearest_point_masked(station, cap, ignore_mask) {
                // Only count obstacles whose closest point actually projects into the approach zone
                // above the entry plane (`z_proj >= z_min - 0.1`), ignoring flat floor faces below.
                let z_proj = dot(sub(hit.closest_point, origin), axis);
                if z_proj >= z_min - 0.1
                    && best.is_none_or(|prev| hit.distance_mm < prev.distance_mm)
                {
                    best = Some(hit);
                }
            }
        }
        best
    }
}

/// Tier 0 single shared `TessPlan` + lazy `OnceLock<Bvh3D>`.
#[derive(Debug)]
pub struct SharedTessAndBvh {
    display_plan: Arc<TessPlan>,
    face_count: usize,
    bvh: OnceLock<Bvh3D>,
}

impl SharedTessAndBvh {
    /// Build a single shared `solidcore_tess::TessPlan` upfront; `Bvh3D` remains lazy until queried.
    pub(crate) fn build(brep: &Brep, part_diagonal_mm: f64) -> Result<Self> {
        let size = part_diagonal_mm.max(1.0);
        let chord = (size * 0.005).clamp(0.01, 0.5);
        let tolerance = MeshTolerance {
            chord,
            angle: Some(0.5),
        };
        let (plan, _stats) = solidcore_tess::plan(brep, &tolerance, size)
            .map_err(|e| MfgModelError::Tessellation(e.to_string()))?;
        Ok(Self {
            display_plan: Arc::new(plan),
            face_count: brep.faces.len(),
            bvh: OnceLock::new(),
        })
    }

    /// Zero-copy shared reference to the single `solidcore_tess::TessPlan`.
    #[inline]
    pub fn display_plan(&self) -> &Arc<TessPlan> {
        &self.display_plan
    }

    /// Returns true if the lazy `Bvh3D` has already been initialized.
    #[inline]
    pub fn is_bvh_initialized(&self) -> bool {
        self.bvh.get().is_some()
    }

    /// Lazily evaluate the `TessPlan` and construct the face-indexed `Bvh3D` once.
    pub fn bvh(&self) -> &Bvh3D {
        self.bvh
            .get_or_init(|| Bvh3D::from_plan(&self.display_plan, self.face_count))
    }
}

fn build_node(
    start: usize,
    end: usize,
    tri_indices: &mut [u32],
    tri_bounds: &[BoundingBox],
    tri_centroids: &[Vec3],
    nodes: &mut Vec<BvhNode>,
) -> usize {
    let mut bounds = tri_bounds[tri_indices[start] as usize];
    let mut cmin = tri_centroids[tri_indices[start] as usize];
    let mut cmax = cmin;
    for &ti in &tri_indices[(start + 1)..end] {
        bounds = bounds.union(&tri_bounds[ti as usize]);
        let c = tri_centroids[ti as usize];
        for k in 0..3 {
            if c[k] < cmin[k] {
                cmin[k] = c[k];
            }
            if c[k] > cmax[k] {
                cmax[k] = c[k];
            }
        }
    }

    let node_idx = nodes.len();
    let count = end - start;
    if count <= LEAF_MAX_TRIS {
        nodes.push(BvhNode {
            bounds,
            first_or_left: start as u32,
            right: 0,
            count: count as u32,
        });
        return node_idx;
    }

    let extents = [cmax[0] - cmin[0], cmax[1] - cmin[1], cmax[2] - cmin[2]];
    let axis = if extents[0] >= extents[1] && extents[0] >= extents[2] {
        0
    } else if extents[1] >= extents[2] {
        1
    } else {
        2
    };

    if extents[axis] <= 1e-12 {
        nodes.push(BvhNode {
            bounds,
            first_or_left: start as u32,
            right: 0,
            count: count as u32,
        });
        return node_idx;
    }

    let mid = start + count / 2;
    tri_indices[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
        tri_centroids[a as usize][axis].total_cmp(&tri_centroids[b as usize][axis])
    });

    nodes.push(BvhNode {
        bounds,
        first_or_left: 0,
        right: 0,
        count: 0,
    });
    let left_idx = build_node(start, mid, tri_indices, tri_bounds, tri_centroids, nodes);
    let right_idx = build_node(mid, end, tri_indices, tri_bounds, tri_centroids, nodes);
    nodes[node_idx].first_or_left = left_idx as u32;
    nodes[node_idx].right = right_idx as u32;
    node_idx
}

#[inline]
fn ray_intersects_aabb(
    origin: Vec3,
    inv_dir: Vec3,
    bbox: &BoundingBox,
    mut t_min: f64,
    mut t_max: f64,
) -> bool {
    for k in 0..3 {
        let t0 = (bbox.min[k] - origin[k]) * inv_dir[k];
        let t1 = (bbox.max[k] - origin[k]) * inv_dir[k];
        let (lo, hi) = if t0 < t1 { (t0, t1) } else { (t1, t0) };
        t_min = t_min.max(lo);
        t_max = t_max.min(hi);
        if t_max < t_min {
            return false;
        }
    }
    true
}

#[inline]
fn moller_trumbore(
    origin: Vec3,
    dir: Vec3,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    t_min: f64,
    t_max: f64,
) -> Option<(f64, Vec3)> {
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(origin, v0);
    let u = dot(tvec, pvec) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = dot(e2, qvec) * inv_det;
    if t >= t_min && t <= t_max {
        Some((t, unit(cross(e1, e2)).unwrap_or([0.0, 0.0, 1.0])))
    } else {
        None
    }
}
