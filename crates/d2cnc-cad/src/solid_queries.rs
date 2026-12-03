//! Pure-Rust geometric queries on tessellated `DisplayMesh` data (raycast, vertical drop-cutter),
//! including a flat-array cache-friendly AABB BVH (`MeshBvh`) for O(log N) queries and
//! multi-threaded batch drop-cutter evaluation.
//!
//! Available in BOTH default (non-OCCT) and `occt` builds. Used directly by `OcctDocument::drop_cutter_ball`
//! as well as downstream services (`d2o-milling-service`, `d2o-welding-service`) working on cached meshes.

use crate::types::{BoundingBox, DisplayMesh, DropCutterResult, RayHit, Vec3};

const EPS: f64 = 1e-9;
const LEAF_MAX_TRIS: usize = 8;
const MAX_BVH_DEPTH: usize = 60;
const SLAB_PAD: f64 = 1e-12;
#[cfg(not(target_arch = "wasm32"))]
const BATCH_PARALLEL_THRESHOLD: usize = 256;

#[inline]
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

#[inline]
fn normalize(a: Vec3) -> Vec3 {
    let n = norm(a);
    if n > EPS {
        [a[0] / n, a[1] / n, a[2] / n]
    } else {
        [0.0, 0.0, 1.0]
    }
}

#[inline]
fn vertex(mesh: &DisplayMesh, idx: u32) -> Vec3 {
    let base = (idx as usize) * 3;
    [
        mesh.positions[base] as f64,
        mesh.positions[base + 1] as f64,
        mesh.positions[base + 2] as f64,
    ]
}

#[inline]
fn empty_ray_hit() -> RayHit {
    RayHit {
        hit: false,
        distance_mm: f64::INFINITY,
        point: [0.0, 0.0, 0.0],
        normal: [0.0, 0.0, 0.0],
        face_id: None,
        triangle_index: None,
    }
}

#[inline]
fn empty_drop_result() -> DropCutterResult {
    DropCutterResult {
        hit: false,
        tip_z_mm: f64::NEG_INFINITY,
        contact_point: [0.0, 0.0, 0.0],
        contact_normal: [0.0, 0.0, 1.0],
        face_id: None,
    }
}

/// Möller–Trumbore ray-triangle test against a single triangle.
/// Accepts strictly closer hits, or exact ties with a smaller `tri_index` (matching linear scan order).
#[inline]
fn test_ray_triangle(
    origin: Vec3,
    dir: Vec3,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    tri_index: u32,
    best_t: &mut f64,
    best_tri: &mut Option<u32>,
    best_normal: &mut Vec3,
) -> bool {
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let pvec = cross(dir, e2);
    let det = dot(e1, pvec);
    if det.abs() < 1e-12 {
        return false;
    }
    let inv_det = 1.0 / det;
    let tvec = sub(origin, v0);
    let u = dot(tvec, pvec) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let qvec = cross(tvec, e1);
    let v = dot(dir, qvec) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = dot(e2, qvec) * inv_det;
    if t >= 0.0
        && (t < *best_t || (t == *best_t && best_tri.map_or(true, |bt| tri_index < bt)))
    {
        *best_t = t;
        *best_tri = Some(tri_index);
        *best_normal = normalize(cross(e1, e2));
        true
    } else {
        false
    }
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn test_ball_triangle(
    x: f64,
    y: f64,
    r: f64,
    r2: f64,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
    face_id: Option<u32>,
    best_center_z: &mut f64,
    best_contact: &mut Vec3,
    best_normal: &mut Vec3,
    best_face: &mut Option<u32>,
) {
    if x < min_x - r || x > max_x + r {
        return;
    }
    if y < min_y - r || y > max_y + r {
        return;
    }
    if max_z + r <= *best_center_z {
        return;
    }

    // 1. Vertices
    for &v in &[v0, v1, v2] {
        let dx = x - v[0];
        let dy = y - v[1];
        let d2 = dx * dx + dy * dy;
        if d2 <= r2 {
            let dz = (r2 - d2).max(0.0).sqrt();
            let cz = v[2] + dz;
            if cz > *best_center_z {
                *best_center_z = cz;
                *best_contact = v;
                *best_normal = normalize([dx, dy, dz]);
                *best_face = face_id;
            }
        }
    }

    // 2. Edges (cylinder-segment vertical drop)
    for &(a, b) in &[(v0, v1), (v1, v2), (v2, v0)] {
        if let Some((cz, cp, cn)) = drop_ball_on_segment(x, y, r, a, b) {
            if cz > *best_center_z {
                *best_center_z = cz;
                *best_contact = cp;
                *best_normal = cn;
                *best_face = face_id;
            }
        }
    }

    // 3. Triangle face interior
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let mut n = cross(e1, e2);
    let n_len = norm(n);
    if n_len > EPS {
        n = scale(n, 1.0 / n_len);
        if n[2] < 0.0 {
            n = scale(n, -1.0);
        }
        if n[2] > 1e-7 {
            let px = x - r * n[0];
            let py = y - r * n[1];
            let pz = v0[2] - (n[0] * (px - v0[0]) + n[1] * (py - v0[1])) / n[2];
            if point_in_triangle_xy(px, py, v0, v1, v2) {
                let cz = pz + r * n[2];
                if cz > *best_center_z {
                    *best_center_z = cz;
                    *best_contact = [px, py, pz];
                    *best_normal = n;
                    *best_face = face_id;
                }
            }
        }
    }
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn test_flat_triangle(
    x: f64,
    y: f64,
    r: f64,
    r2: f64,
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
    face_id: Option<u32>,
    best_z: &mut f64,
    best_contact: &mut Vec3,
    best_normal: &mut Vec3,
    best_face: &mut Option<u32>,
) {
    if x < min_x - r || x > max_x + r {
        return;
    }
    if y < min_y - r || y > max_y + r {
        return;
    }
    if max_z <= *best_z {
        return;
    }

    // 1. Vertices inside cutter disk
    for &v in &[v0, v1, v2] {
        let dx = x - v[0];
        let dy = y - v[1];
        if dx * dx + dy * dy <= r2 && v[2] > *best_z {
            *best_z = v[2];
            *best_contact = v;
            *best_normal = [0.0, 0.0, 1.0];
            *best_face = face_id;
        }
    }

    // 2. Edges clipped against disk of radius r around (x, y)
    for &(a, b) in &[(v0, v1), (v1, v2), (v2, v0)] {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let fx = a[0] - x;
        let fy = a[1] - y;
        let qa = dx * dx + dy * dy;
        if qa > EPS {
            let qb = 2.0 * (fx * dx + fy * dy);
            let qc = fx * fx + fy * fy - r2;
            let disc = qb * qb - 4.0 * qa * qc;
            if disc >= 0.0 {
                let s = disc.sqrt();
                for t in [(-qb - s) / (2.0 * qa), (-qb + s) / (2.0 * qa)] {
                    if (0.0..=1.0).contains(&t) {
                        let z = a[2] + t * (b[2] - a[2]);
                        if z > *best_z {
                            *best_z = z;
                            *best_contact = [a[0] + t * dx, a[1] + t * dy, z];
                            *best_normal = [0.0, 0.0, 1.0];
                            *best_face = face_id;
                        }
                    }
                }
            }
        }
    }

    // 3. Highest point of plane inside disk (center or uphill rim)
    let e1 = sub(v1, v0);
    let e2 = sub(v2, v0);
    let mut n = cross(e1, e2);
    let n_len = norm(n);
    if n_len > EPS {
        n = scale(n, 1.0 / n_len);
        if n[2] < 0.0 {
            n = scale(n, -1.0);
        }
        if n[2] > 1e-7 {
            let gx = -n[0];
            let gy = -n[1];
            let g_len = (gx * gx + gy * gy).sqrt();
            let (px, py) = if g_len > EPS {
                (x + r * gx / g_len, y + r * gy / g_len)
            } else {
                (x, y)
            };
            if point_in_triangle_xy(px, py, v0, v1, v2) {
                let z = v0[2] - (n[0] * (px - v0[0]) + n[1] * (py - v0[1])) / n[2];
                if z > *best_z {
                    *best_z = z;
                    *best_contact = [px, py, z];
                    *best_normal = n;
                    *best_face = face_id;
                }
            }
            if point_in_triangle_xy(x, y, v0, v1, v2) {
                let z = v0[2] - (n[0] * (x - v0[0]) + n[1] * (y - v0[1])) / n[2];
                if z > *best_z {
                    *best_z = z;
                    *best_contact = [x, y, z];
                    *best_normal = n;
                    *best_face = face_id;
                }
            }
        }
    }
}

/// Cache-line-sized (64-byte) flat BVH node.
#[derive(Debug, Clone, Copy)]
struct BvhNode {
    min: Vec3,
    max: Vec3,
    /// Leaf (`count > 0`): start index into `MeshBvh::tris`.
    /// Internal (`count == 0`): left child index into `MeshBvh::nodes`.
    left_or_first: u32,
    /// Internal (`count == 0`): right child index into `MeshBvh::nodes`.
    right: u32,
    /// Number of triangles in this leaf, or `0` for an internal node.
    count: u32,
}

/// Contiguous leaf-ordered triangle record for cache-friendly BVH traversal.
#[derive(Debug, Clone, Copy)]
struct BvhTri {
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
    tri_index: u32,
    face_id: Option<u32>,
}

struct BuildItem {
    tri: BvhTri,
    min_z: f64,
    centroid: Vec3,
}

/// Flat-array AABB Bounding Volume Hierarchy over a `DisplayMesh`'s triangles.
///
/// Accelerates repeated raycasting and ball/flat drop-cutter evaluations from O(N) to O(log N)
/// per query, with multi-threaded batch grid evaluation via `std::thread::scope`.
#[derive(Debug, Clone)]
pub struct MeshBvh {
    nodes: Vec<BvhNode>,
    tris: Vec<BvhTri>,
}

impl MeshBvh {
    /// Build a flat-array AABB BVH from a tessellated `DisplayMesh` using longest-axis median splits.
    pub fn build(mesh: &DisplayMesh) -> Self {
        let tri_count = mesh.indices.len() / 3;
        if tri_count == 0 {
            return Self {
                nodes: Vec::new(),
                tris: Vec::new(),
            };
        }

        let mut items = Vec::with_capacity(tri_count);
        for tri in 0..tri_count {
            let v0 = vertex(mesh, mesh.indices[tri * 3]);
            let v1 = vertex(mesh, mesh.indices[tri * 3 + 1]);
            let v2 = vertex(mesh, mesh.indices[tri * 3 + 2]);
            let min_x = v0[0].min(v1[0]).min(v2[0]);
            let max_x = v0[0].max(v1[0]).max(v2[0]);
            let min_y = v0[1].min(v1[1]).min(v2[1]);
            let max_y = v0[1].max(v1[1]).max(v2[1]);
            let min_z = v0[2].min(v1[2]).min(v2[2]);
            let max_z = v0[2].max(v1[2]).max(v2[2]);
            let centroid = [
                (v0[0] + v1[0] + v2[0]) * (1.0 / 3.0),
                (v0[1] + v1[1] + v2[1]) * (1.0 / 3.0),
                (v0[2] + v1[2] + v2[2]) * (1.0 / 3.0),
            ];
            let face_id = mesh.triangle_face_ids.get(tri).copied();
            items.push(BuildItem {
                tri: BvhTri {
                    v0,
                    v1,
                    v2,
                    min_x,
                    max_x,
                    min_y,
                    max_y,
                    max_z,
                    tri_index: tri as u32,
                    face_id,
                },
                min_z,
                centroid,
            });
        }

        let est_nodes = ((tri_count / (LEAF_MAX_TRIS / 2).max(1)).max(1) * 2).min(tri_count * 2);
        let mut nodes = Vec::with_capacity(est_nodes);
        Self::build_node(&mut nodes, &mut items, 0, 0);

        let tris = items.into_iter().map(|it| it.tri).collect();
        Self { nodes, tris }
    }

    fn build_node(
        nodes: &mut Vec<BvhNode>,
        items: &mut [BuildItem],
        base_offset: usize,
        depth: usize,
    ) -> u32 {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        let mut cmin = [f64::INFINITY; 3];
        let mut cmax = [f64::NEG_INFINITY; 3];

        for it in items.iter() {
            let t = &it.tri;
            if t.min_x < bmin[0] {
                bmin[0] = t.min_x;
            }
            if t.max_x > bmax[0] {
                bmax[0] = t.max_x;
            }
            if t.min_y < bmin[1] {
                bmin[1] = t.min_y;
            }
            if t.max_y > bmax[1] {
                bmax[1] = t.max_y;
            }
            if it.min_z < bmin[2] {
                bmin[2] = it.min_z;
            }
            if t.max_z > bmax[2] {
                bmax[2] = t.max_z;
            }
            for a in 0..3 {
                let c = it.centroid[a];
                if c < cmin[a] {
                    cmin[a] = c;
                }
                if c > cmax[a] {
                    cmax[a] = c;
                }
            }
        }

        let node_idx = nodes.len() as u32;
        nodes.push(BvhNode {
            min: bmin,
            max: bmax,
            left_or_first: base_offset as u32,
            right: 0,
            count: items.len() as u32,
        });

        if items.len() <= LEAF_MAX_TRIS || depth >= MAX_BVH_DEPTH {
            return node_idx;
        }

        let ex = cmax[0] - cmin[0];
        let ey = cmax[1] - cmin[1];
        let ez = cmax[2] - cmin[2];
        if ex.max(ey).max(ez) <= 1e-12 {
            return node_idx;
        }

        let axis = if ex >= ey && ex >= ez {
            0
        } else if ey >= ez {
            1
        } else {
            2
        };

        let mid = items.len() / 2;
        items.select_nth_unstable_by(mid, |a, b| a.centroid[axis].total_cmp(&b.centroid[axis]));
        let (left_slice, right_slice) = items.split_at_mut(mid);

        let left_idx = Self::build_node(nodes, left_slice, base_offset, depth + 1);
        let right_idx = Self::build_node(nodes, right_slice, base_offset + mid, depth + 1);

        let node = &mut nodes[node_idx as usize];
        node.left_or_first = left_idx;
        node.right = right_idx;
        node.count = 0;

        node_idx
    }

    /// Number of triangles indexed by this BVH.
    #[inline]
    pub fn triangle_count(&self) -> usize {
        self.tris.len()
    }

    /// Number of flat BVH nodes.
    #[inline]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Whether the BVH contains no triangles.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.tris.is_empty()
    }

    /// Overall axis-aligned bounding box of the indexed mesh, or `None` if empty.
    #[inline]
    pub fn bounds(&self) -> Option<BoundingBox> {
        self.nodes.first().map(|n| BoundingBox::new(n.min, n.max))
    }

    /// O(log N) BVH-accelerated Möller–Trumbore ray intersection with slab AABB testing,
    /// front-to-back child traversal, and distance pruning.
    pub fn ray_intersect(&self, origin: Vec3, direction: Vec3) -> RayHit {
        if self.nodes.is_empty() {
            return empty_ray_hit();
        }
        let dir = normalize(direction);
        let inv_dir = [
            if dir[0] == 0.0 { 0.0 } else { 1.0 / dir[0] },
            if dir[1] == 0.0 { 0.0 } else { 1.0 / dir[1] },
            if dir[2] == 0.0 { 0.0 } else { 1.0 / dir[2] },
        ];

        let mut best_t = f64::INFINITY;
        let mut best_tri: Option<u32> = None;
        let mut best_normal = [0.0, 0.0, 0.0];
        let mut best_face: Option<u32> = None;

        let root = &self.nodes[0];
        let Some(root_t) = ray_aabb_tnear(origin, inv_dir, root.min, root.max, best_t) else {
            return empty_ray_hit();
        };

        let mut stack = [(0u32, 0.0_f64); 64];
        let mut sp = 1usize;
        stack[0] = (0, root_t);

        while sp > 0 {
            sp -= 1;
            let (node_idx, t_near) = stack[sp];
            if t_near > best_t {
                continue;
            }
            let node = &self.nodes[node_idx as usize];
            if node.count > 0 {
                let start = node.left_or_first as usize;
                let end = start + node.count as usize;
                for tri in &self.tris[start..end] {
                    if test_ray_triangle(
                        origin,
                        dir,
                        tri.v0,
                        tri.v1,
                        tri.v2,
                        tri.tri_index,
                        &mut best_t,
                        &mut best_tri,
                        &mut best_normal,
                    ) {
                        best_face = tri.face_id;
                    }
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right;
                let left = &self.nodes[left_idx as usize];
                let right = &self.nodes[right_idx as usize];

                let tl = ray_aabb_tnear(origin, inv_dir, left.min, left.max, best_t);
                let tr = ray_aabb_tnear(origin, inv_dir, right.min, right.max, best_t);

                match (tl, tr) {
                    (Some(dl), Some(dr)) => {
                        // Push farther child first so nearer child is popped first (front-to-back).
                        if dl <= dr {
                            stack[sp] = (right_idx, dr);
                            stack[sp + 1] = (left_idx, dl);
                        } else {
                            stack[sp] = (left_idx, dl);
                            stack[sp + 1] = (right_idx, dr);
                        }
                        sp += 2;
                    }
                    (Some(dl), None) => {
                        stack[sp] = (left_idx, dl);
                        sp += 1;
                    }
                    (None, Some(dr)) => {
                        stack[sp] = (right_idx, dr);
                        sp += 1;
                    }
                    (None, None) => {}
                }
            }
        }

        if let Some(tri) = best_tri {
            let hit_pt = add(origin, scale(dir, best_t));
            RayHit {
                hit: true,
                distance_mm: best_t,
                point: hit_pt,
                normal: best_normal,
                face_id: best_face,
                triangle_index: Some(tri),
            }
        } else {
            empty_ray_hit()
        }
    }

    /// O(log N) BVH-accelerated vertical (-Z) ball-end-mill drop-cutter with 2D XY AABB + ball-radius
    /// pruning and top-to-bottom Z-max subtree pruning.
    pub fn drop_cutter_ball(&self, x: f64, y: f64, ball_radius_mm: f64) -> DropCutterResult {
        if self.nodes.is_empty() {
            return empty_drop_result();
        }
        let r = ball_radius_mm.max(0.0);
        let r2 = r * r;

        let root = &self.nodes[0];
        if !(x >= root.min[0] - r
            && x <= root.max[0] + r
            && y >= root.min[1] - r
            && y <= root.max[1] + r)
        {
            return empty_drop_result();
        }

        let mut best_center_z = f64::NEG_INFINITY;
        let mut best_contact = [0.0, 0.0, 0.0];
        let mut best_normal = [0.0, 0.0, 1.0];
        let mut best_face: Option<u32> = None;

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if node.max[2] + r <= best_center_z {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_first as usize;
                let end = start + node.count as usize;
                for tri in &self.tris[start..end] {
                    test_ball_triangle(
                        x,
                        y,
                        r,
                        r2,
                        tri.v0,
                        tri.v1,
                        tri.v2,
                        tri.min_x,
                        tri.max_x,
                        tri.min_y,
                        tri.max_y,
                        tri.max_z,
                        tri.face_id,
                        &mut best_center_z,
                        &mut best_contact,
                        &mut best_normal,
                        &mut best_face,
                    );
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right;
                let left = &self.nodes[left_idx as usize];
                let right = &self.nodes[right_idx as usize];

                let hit_left = x >= left.min[0] - r
                    && x <= left.max[0] + r
                    && y >= left.min[1] - r
                    && y <= left.max[1] + r
                    && left.max[2] + r > best_center_z;
                let hit_right = x >= right.min[0] - r
                    && x <= right.max[0] + r
                    && y >= right.min[1] - r
                    && y <= right.max[1] + r
                    && right.max[2] + r > best_center_z;

                match (hit_left, hit_right) {
                    (true, true) => {
                        // Visit higher max_z subtree first so best_center_z rises early and prunes lower subtrees.
                        if left.max[2] >= right.max[2] {
                            stack[sp] = right_idx;
                            stack[sp + 1] = left_idx;
                        } else {
                            stack[sp] = left_idx;
                            stack[sp + 1] = right_idx;
                        }
                        sp += 2;
                    }
                    (true, false) => {
                        stack[sp] = left_idx;
                        sp += 1;
                    }
                    (false, true) => {
                        stack[sp] = right_idx;
                        sp += 1;
                    }
                    (false, false) => {}
                }
            }
        }

        if best_center_z.is_finite() {
            DropCutterResult {
                hit: true,
                tip_z_mm: best_center_z - r,
                contact_point: best_contact,
                contact_normal: best_normal,
                face_id: best_face,
            }
        } else {
            empty_drop_result()
        }
    }

    /// O(log N) BVH-accelerated vertical (-Z) flat-end-mill drop-cutter with 2D XY AABB + cutter-radius
    /// pruning and top-to-bottom Z-max subtree pruning.
    pub fn drop_cutter_flat(&self, x: f64, y: f64, flat_radius_mm: f64) -> DropCutterResult {
        if self.nodes.is_empty() {
            return empty_drop_result();
        }
        let r = flat_radius_mm.max(0.0);
        let r2 = r * r;

        let root = &self.nodes[0];
        if !(x >= root.min[0] - r
            && x <= root.max[0] + r
            && y >= root.min[1] - r
            && y <= root.max[1] + r)
        {
            return empty_drop_result();
        }

        let mut best_z = f64::NEG_INFINITY;
        let mut best_contact = [0.0, 0.0, 0.0];
        let mut best_normal = [0.0, 0.0, 1.0];
        let mut best_face: Option<u32> = None;

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if node.max[2] <= best_z {
                continue;
            }
            if node.count > 0 {
                let start = node.left_or_first as usize;
                let end = start + node.count as usize;
                for tri in &self.tris[start..end] {
                    test_flat_triangle(
                        x,
                        y,
                        r,
                        r2,
                        tri.v0,
                        tri.v1,
                        tri.v2,
                        tri.min_x,
                        tri.max_x,
                        tri.min_y,
                        tri.max_y,
                        tri.max_z,
                        tri.face_id,
                        &mut best_z,
                        &mut best_contact,
                        &mut best_normal,
                        &mut best_face,
                    );
                }
            } else {
                let left_idx = node.left_or_first;
                let right_idx = node.right;
                let left = &self.nodes[left_idx as usize];
                let right = &self.nodes[right_idx as usize];

                let hit_left = x >= left.min[0] - r
                    && x <= left.max[0] + r
                    && y >= left.min[1] - r
                    && y <= left.max[1] + r
                    && left.max[2] > best_z;
                let hit_right = x >= right.min[0] - r
                    && x <= right.max[0] + r
                    && y >= right.min[1] - r
                    && y <= right.max[1] + r
                    && right.max[2] > best_z;

                match (hit_left, hit_right) {
                    (true, true) => {
                        if left.max[2] >= right.max[2] {
                            stack[sp] = right_idx;
                            stack[sp + 1] = left_idx;
                        } else {
                            stack[sp] = left_idx;
                            stack[sp + 1] = right_idx;
                        }
                        sp += 2;
                    }
                    (true, false) => {
                        stack[sp] = left_idx;
                        sp += 1;
                    }
                    (false, true) => {
                        stack[sp] = right_idx;
                        sp += 1;
                    }
                    (false, false) => {}
                }
            }
        }

        if best_z.is_finite() {
            DropCutterResult {
                hit: true,
                tip_z_mm: best_z,
                contact_point: best_contact,
                contact_normal: best_normal,
                face_id: best_face,
            }
        } else {
            empty_drop_result()
        }
    }

    /// Batch ball-end-mill drop-cutter evaluator. Uses `std::thread::scope` across available
    /// CPU cores on native targets when `points.len() >= 256` (sequential on `wasm32`).
    pub fn drop_cutter_ball_batch(
        &self,
        points: &[(f64, f64)],
        ball_radius_mm: f64,
    ) -> Vec<DropCutterResult> {
        #[cfg(target_arch = "wasm32")]
        {
            return points
                .iter()
                .map(|&(x, y)| self.drop_cutter_ball(x, y, ball_radius_mm))
                .collect();
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            if points.len() < BATCH_PARALLEL_THRESHOLD {
                return points
                    .iter()
                    .map(|&(x, y)| self.drop_cutter_ball(x, y, ball_radius_mm))
                    .collect();
            }
            let avail = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(1);
            let threads = (points.len() / BATCH_PARALLEL_THRESHOLD)
                .max(2)
                .min(avail)
                .max(1);
            if threads <= 1 {
                return points
                    .iter()
                    .map(|&(x, y)| self.drop_cutter_ball(x, y, ball_radius_mm))
                    .collect();
            }
            let mut results = vec![empty_drop_result(); points.len()];
            let chunk_size = points.len().div_ceil(threads);
            std::thread::scope(|scope| {
                let mut pt_chunks = points.chunks(chunk_size);
                let mut out_chunks = results.chunks_mut(chunk_size);
                let first = pt_chunks.next().zip(out_chunks.next());
                for (pts_chunk, out_chunk) in pt_chunks.zip(out_chunks) {
                    scope.spawn(move || {
                        for (slot, &(x, y)) in out_chunk.iter_mut().zip(pts_chunk.iter()) {
                            *slot = self.drop_cutter_ball(x, y, ball_radius_mm);
                        }
                    });
                }
                if let Some((pts_chunk, out_chunk)) = first {
                    for (slot, &(x, y)) in out_chunk.iter_mut().zip(pts_chunk.iter()) {
                        *slot = self.drop_cutter_ball(x, y, ball_radius_mm);
                    }
                }
            });
            results
        }
    }

    /// Batch flat-end-mill drop-cutter evaluator. Uses `std::thread::scope` across available
    /// CPU cores on native targets when `points.len() >= 256` (sequential on `wasm32`).
    pub fn drop_cutter_flat_batch(
        &self,
        points: &[(f64, f64)],
        flat_radius_mm: f64,
    ) -> Vec<DropCutterResult> {
        #[cfg(target_arch = "wasm32")]
        {
            return points
                .iter()
                .map(|&(x, y)| self.drop_cutter_flat(x, y, flat_radius_mm))
                .collect();
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            if points.len() < BATCH_PARALLEL_THRESHOLD {
                return points
                    .iter()
                    .map(|&(x, y)| self.drop_cutter_flat(x, y, flat_radius_mm))
                    .collect();
            }
            let avail = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(1);
            let threads = (points.len() / BATCH_PARALLEL_THRESHOLD)
                .max(2)
                .min(avail)
                .max(1);
            if threads <= 1 {
                return points
                    .iter()
                    .map(|&(x, y)| self.drop_cutter_flat(x, y, flat_radius_mm))
                    .collect();
            }
            let mut results = vec![empty_drop_result(); points.len()];
            let chunk_size = points.len().div_ceil(threads);
            std::thread::scope(|scope| {
                let mut pt_chunks = points.chunks(chunk_size);
                let mut out_chunks = results.chunks_mut(chunk_size);
                let first = pt_chunks.next().zip(out_chunks.next());
                for (pts_chunk, out_chunk) in pt_chunks.zip(out_chunks) {
                    scope.spawn(move || {
                        for (slot, &(x, y)) in out_chunk.iter_mut().zip(pts_chunk.iter()) {
                            *slot = self.drop_cutter_flat(x, y, flat_radius_mm);
                        }
                    });
                }
                if let Some((pts_chunk, out_chunk)) = first {
                    for (slot, &(x, y)) in out_chunk.iter_mut().zip(pts_chunk.iter()) {
                        *slot = self.drop_cutter_flat(x, y, flat_radius_mm);
                    }
                }
            });
            results
        }
    }
}

/// Slab ray-AABB intersection returning entry distance `t_near >= 0.0` if the ray hits within `[0, best_t]`.
#[inline]
fn ray_aabb_tnear(
    origin: Vec3,
    inv_dir: Vec3,
    bmin: Vec3,
    bmax: Vec3,
    best_t: f64,
) -> Option<f64> {
    let mut tmin = 0.0_f64;
    let mut tmax = best_t;
    for a in 0..3 {
        let inv = inv_dir[a];
        if inv == 0.0 {
            if origin[a] < bmin[a] - SLAB_PAD || origin[a] > bmax[a] + SLAB_PAD {
                return None;
            }
        } else {
            let mut t1 = (bmin[a] - SLAB_PAD - origin[a]) * inv;
            let mut t2 = (bmax[a] + SLAB_PAD - origin[a]) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            if t1 > tmin {
                tmin = t1;
            }
            if t2 < tmax {
                tmax = t2;
            }
            if tmin > tmax {
                return None;
            }
        }
    }
    Some(tmin)
}

/// Möller–Trumbore ray-triangle intersection against a `DisplayMesh`.
/// Returns the closest forward hit (`t >= 0.0`).
pub fn ray_intersect_mesh(mesh: &DisplayMesh, origin: Vec3, direction: Vec3) -> RayHit {
    let dir = normalize(direction);
    let mut best_t = f64::INFINITY;
    let mut best_tri: Option<u32> = None;
    let mut best_normal = [0.0, 0.0, 0.0];

    let tri_count = mesh.indices.len() / 3;
    for tri in 0..tri_count {
        let v0 = vertex(mesh, mesh.indices[tri * 3]);
        let v1 = vertex(mesh, mesh.indices[tri * 3 + 1]);
        let v2 = vertex(mesh, mesh.indices[tri * 3 + 2]);
        test_ray_triangle(
            origin,
            dir,
            v0,
            v1,
            v2,
            tri as u32,
            &mut best_t,
            &mut best_tri,
            &mut best_normal,
        );
    }

    if let Some(tri) = best_tri {
        let hit_pt = add(origin, scale(dir, best_t));
        let face_id = mesh.triangle_face_ids.get(tri as usize).copied();
        RayHit {
            hit: true,
            distance_mm: best_t,
            point: hit_pt,
            normal: best_normal,
            face_id,
            triangle_index: Some(tri),
        }
    } else {
        empty_ray_hit()
    }
}

/// Vertical (-Z) ball-end-mill drop-cutter against a `DisplayMesh`.
///
/// Computes the highest cutter tip `z` (sphere center at `(x, y, tip_z + R)`) that contacts
/// any vertex, edge, or triangle interior of `mesh` without gouging.
pub fn drop_cutter_ball_on_mesh(
    mesh: &DisplayMesh,
    x: f64,
    y: f64,
    ball_radius_mm: f64,
) -> DropCutterResult {
    let r = ball_radius_mm.max(0.0);
    let r2 = r * r;
    let mut best_center_z = f64::NEG_INFINITY;
    let mut best_contact = [0.0, 0.0, 0.0];
    let mut best_normal = [0.0, 0.0, 1.0];
    let mut best_face: Option<u32> = None;

    let tri_count = mesh.indices.len() / 3;
    for tri in 0..tri_count {
        let v0 = vertex(mesh, mesh.indices[tri * 3]);
        let v1 = vertex(mesh, mesh.indices[tri * 3 + 1]);
        let v2 = vertex(mesh, mesh.indices[tri * 3 + 2]);
        let min_x = v0[0].min(v1[0]).min(v2[0]);
        let max_x = v0[0].max(v1[0]).max(v2[0]);
        let min_y = v0[1].min(v1[1]).min(v2[1]);
        let max_y = v0[1].max(v1[1]).max(v2[1]);
        let max_z = v0[2].max(v1[2]).max(v2[2]);
        let face_id = mesh.triangle_face_ids.get(tri).copied();

        test_ball_triangle(
            x,
            y,
            r,
            r2,
            v0,
            v1,
            v2,
            min_x,
            max_x,
            min_y,
            max_y,
            max_z,
            face_id,
            &mut best_center_z,
            &mut best_contact,
            &mut best_normal,
            &mut best_face,
        );
    }

    if best_center_z.is_finite() {
        DropCutterResult {
            hit: true,
            tip_z_mm: best_center_z - r,
            contact_point: best_contact,
            contact_normal: best_normal,
            face_id: best_face,
        }
    } else {
        empty_drop_result()
    }
}

/// Vertical (-Z) flat-end-mill drop-cutter against a `DisplayMesh`.
pub fn drop_cutter_flat_on_mesh(
    mesh: &DisplayMesh,
    x: f64,
    y: f64,
    cutter_radius_mm: f64,
) -> DropCutterResult {
    let r = cutter_radius_mm.max(0.0);
    let r2 = r * r;
    let mut best_z = f64::NEG_INFINITY;
    let mut best_contact = [0.0, 0.0, 0.0];
    let mut best_normal = [0.0, 0.0, 1.0];
    let mut best_face: Option<u32> = None;

    let tri_count = mesh.indices.len() / 3;
    for tri in 0..tri_count {
        let v0 = vertex(mesh, mesh.indices[tri * 3]);
        let v1 = vertex(mesh, mesh.indices[tri * 3 + 1]);
        let v2 = vertex(mesh, mesh.indices[tri * 3 + 2]);
        let min_x = v0[0].min(v1[0]).min(v2[0]);
        let max_x = v0[0].max(v1[0]).max(v2[0]);
        let min_y = v0[1].min(v1[1]).min(v2[1]);
        let max_y = v0[1].max(v1[1]).max(v2[1]);
        let max_z = v0[2].max(v1[2]).max(v2[2]);
        let face_id = mesh.triangle_face_ids.get(tri).copied();

        test_flat_triangle(
            x,
            y,
            r,
            r2,
            v0,
            v1,
            v2,
            min_x,
            max_x,
            min_y,
            max_y,
            max_z,
            face_id,
            &mut best_z,
            &mut best_contact,
            &mut best_normal,
            &mut best_face,
        );
    }

    if best_z.is_finite() {
        DropCutterResult {
            hit: true,
            tip_z_mm: best_z,
            contact_point: best_contact,
            contact_normal: best_normal,
            face_id: best_face,
        }
    } else {
        empty_drop_result()
    }
}

/// Analytical drop of a sphere of radius `r` centered at `(x, y, cz)` onto segment `a -> b`.
/// Maximizes `cz(t) = a.z + t*dz + sqrt(r^2 - (a.x + t*dx - x)^2 - (a.y + t*dy - y)^2)`.
fn drop_ball_on_segment(
    x: f64,
    y: f64,
    r: f64,
    a: Vec3,
    b: Vec3,
) -> Option<(f64, Vec3, Vec3)> {
    let d = sub(b, a);
    let d_len2 = dot(d, d);
    if d_len2 <= EPS {
        return None;
    }
    let dx = d[0];
    let dy = d[1];
    let dz = d[2];
    let dxy2 = dx * dx + dy * dy;
    if dxy2 <= EPS {
        return None;
    }

    let fx = a[0] - x;
    let fy = a[1] - y;
    // Closest point on the infinite XY line to (x, y)
    let t_perp = -(fx * dx + fy * dy) / dxy2;
    let px_perp = fx + t_perp * dx;
    let py_perp = fy + t_perp * dy;
    let dist_perp2 = px_perp * px_perp + py_perp * py_perp;
    if dist_perp2 >= r * r {
        return None;
    }

    // Solve d/dt [a.z + t*dz + sqrt(r^2 - dist_perp2 - dxy2*(t - t_perp)^2)] = 0
    // Let u = t - t_perp, s2 = r^2 - dist_perp2:
    // dz - dxy2*u / sqrt(s2 - dxy2*u^2) = 0  =>  u = (dz / sqrt(dxy2 * (dxy2 + dz^2))) * sqrt(s2)
    let s2 = r * r - dist_perp2;
    let u = (dz / (dxy2 * (dxy2 + dz * dz)).sqrt()) * s2.sqrt();
    let t = t_perp + u;
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    let cp = add(a, scale(d, t));
    let rx = x - cp[0];
    let ry = y - cp[1];
    let rem = r * r - rx * rx - ry * ry;
    if rem < 0.0 {
        return None;
    }
    let rz = rem.sqrt();
    let cz = cp[2] + rz;
    Some((cz, cp, normalize([rx, ry, rz])))
}

fn point_in_triangle_xy(px: f64, py: f64, a: Vec3, b: Vec3, c: Vec3) -> bool {
    let d1 = (px - b[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (py - b[1]);
    let d2 = (px - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (py - c[1]);
    let d3 = (px - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (py - a[1]);
    let has_neg = (d1 < -1e-9) || (d2 < -1e-9) || (d3 < -1e-9);
    let has_pos = (d1 > 1e-9) || (d2 > 1e-9) || (d3 > 1e-9);
    !(has_neg && has_pos)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::MeshKind;
    use std::time::Instant;

    /// Simple deterministic SplitMix64 PRNG (zero external crates).
    struct Rng(u64);
    impl Rng {
        fn new(seed: u64) -> Self {
            Self(seed)
        }
        fn next_u64(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
            z ^ (z >> 31)
        }
        fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
            let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
            lo + (hi - lo) * u
        }
    }

    /// Build a synthetic curved & pocketed 3D heightfield mesh of `2 * nx * ny` triangles
    /// over `[0, 100] x [0, 100]` with a sculpted dome, a stepped pocket, and a steep ridge.
    fn build_curved_pocketed_mesh(nx: usize, ny: usize) -> DisplayMesh {
        let mut positions = Vec::with_capacity((nx + 1) * (ny + 1) * 3);
        let mut normals = Vec::with_capacity((nx + 1) * (ny + 1) * 3);
        let mut indices = Vec::with_capacity(nx * ny * 6);
        let mut triangle_face_ids = Vec::with_capacity(nx * ny * 2);

        let height = |x: f64, y: f64| -> f64 {
            let dx = x - 50.0;
            let dy = y - 50.0;
            let r2 = dx * dx + dy * dy;
            // Base wavy dome
            let mut z = 20.0 + 12.0 * (-r2 / 900.0).exp() + 2.5 * (x * 0.13).sin() * (y * 0.11).cos();
            // Stepped rectangular pocket in [20..42] x [25..48]
            if (20.0..=42.0).contains(&x) && (25.0..=48.0).contains(&y) {
                z = 8.0;
            }
            // Raised boss in [65..82] x [60..78]
            if (65.0..=82.0).contains(&x) && (60.0..=78.0).contains(&y) {
                z = 34.0;
            }
            z
        };

        for iy in 0..=ny {
            let y = 100.0 * (iy as f64) / (ny as f64);
            for ix in 0..=nx {
                let x = 100.0 * (ix as f64) / (nx as f64);
                let z = height(x, y);
                positions.push(x as f32);
                positions.push(y as f32);
                positions.push(z as f32);
                normals.push(0.0);
                normals.push(0.0);
                normals.push(1.0);
            }
        }

        let stride = (nx + 1) as u32;
        for iy in 0..ny {
            for ix in 0..nx {
                let i00 = (iy as u32) * stride + (ix as u32);
                let i10 = i00 + 1;
                let i01 = i00 + stride;
                let i11 = i01 + 1;
                let face = ((iy / 10) * 10 + (ix / 10)) as u32;
                indices.extend_from_slice(&[i00, i10, i11, i00, i11, i01]);
                triangle_face_ids.push(face);
                triangle_face_ids.push(face);
            }
        }

        let tri_count = indices.len() / 3;
        DisplayMesh {
            node_id: "0.0".into(),
            name: "SyntheticPocketedSurface".into(),
            kind: Some(MeshKind::Solid),
            positions,
            normals,
            indices,
            face_ranges: vec![[0, tri_count as u32]],
            triangle_face_ids,
            edge_offsets: vec![0],
            edge_points: vec![],
            bounding_box_mm: Some(BoundingBox::new([0.0, 0.0, 8.0], [100.0, 100.0, 34.0])),
            vertex_count: (nx + 1) * (ny + 1),
            triangle_count: tri_count,
            face_count: 1,
            edge_count: 0,
        }
    }

    #[test]
    fn empty_bvh_returns_miss() {
        let mesh = DisplayMesh::default();
        let bvh = MeshBvh::build(&mesh);
        assert!(bvh.is_empty());
        assert_eq!(bvh.triangle_count(), 0);
        assert_eq!(bvh.node_count(), 0);
        assert!(bvh.bounds().is_none());
        assert!(!bvh.ray_intersect([0.0, 0.0, 10.0], [0.0, 0.0, -1.0]).hit);
        assert!(!bvh.drop_cutter_ball(0.0, 0.0, 3.0).hit);
        assert!(!bvh.drop_cutter_flat(0.0, 0.0, 3.0).hit);
        assert!(bvh.drop_cutter_ball_batch(&[], 3.0).is_empty());
        assert!(bvh.drop_cutter_flat_batch(&[], 3.0).is_empty());
    }

    #[test]
    fn bvh_matches_bruteforce_ray_ball_flat_exact_parity() {
        // 50 x 50 grid = 5,000 triangles
        let mesh = build_curved_pocketed_mesh(50, 50);
        assert_eq!(mesh.triangle_count, 5000);
        let bvh = MeshBvh::build(&mesh);
        assert_eq!(bvh.triangle_count(), 5000);
        assert!(bvh.node_count() > 1);
        assert!(bvh.bounds().is_some());

        let mut rng = Rng::new(0xD20_B74_5000);

        // 1. 300 random & axis-aligned rays (including misses, grazing, vertex/edge hits)
        let mut rays: Vec<(Vec3, Vec3)> = Vec::with_capacity(320);
        // Explicit edge/vertex/axis-aligned boundary rays
        for i in 0..20 {
            let x = (i as f64) * 5.0; // hits grid vertex/edge lines directly
            let y = (i as f64) * 5.0;
            rays.push(([x, y, 60.0], [0.0, 0.0, -1.0]));
        }
        // Horizontal rays along X and Y (zero components in direction!)
        rays.push(([-10.0, 50.0, 22.0], [1.0, 0.0, 0.0]));
        rays.push(([50.0, -10.0, 22.0], [0.0, 1.0, 0.0]));
        rays.push(([50.0, 50.0, 100.0], [0.0, 0.0, 1.0])); // miss upwards
        rays.push(([150.0, 150.0, 60.0], [0.0, 0.0, -1.0])); // miss outside XY

        for _ in 0..300 {
            let ox = rng.uniform(-20.0, 120.0);
            let oy = rng.uniform(-20.0, 120.0);
            let oz = rng.uniform(40.0, 80.0);
            let tx = rng.uniform(-10.0, 110.0);
            let ty = rng.uniform(-10.0, 110.0);
            let tz = rng.uniform(0.0, 35.0);
            rays.push(([ox, oy, oz], [tx - ox, ty - oy, tz - oz]));
        }

        let mut ray_hits = 0usize;
        for (origin, dir) in rays {
            let bf = ray_intersect_mesh(&mesh, origin, dir);
            let fast = bvh.ray_intersect(origin, dir);
            assert_eq!(bf.hit, fast.hit, "ray hit mismatch for {origin:?} -> {dir:?}");
            if bf.hit {
                ray_hits += 1;
                assert!(
                    (bf.distance_mm - fast.distance_mm).abs() <= 1e-9,
                    "ray distance mismatch: bf={} fast={}",
                    bf.distance_mm,
                    fast.distance_mm
                );
                for a in 0..3 {
                    assert!((bf.point[a] - fast.point[a]).abs() <= 1e-9);
                    assert!((bf.normal[a] - fast.normal[a]).abs() <= 1e-9);
                }
                assert_eq!(bf.triangle_index, fast.triangle_index);
                assert_eq!(bf.face_id, fast.face_id);
            }
        }
        assert!(ray_hits > 150, "expected substantial ray hits, got {ray_hits}");

        // 2. 300 ball & flat drop-cutter queries (interior, pocket walls, boss edges, outer rim, misses)
        let mut drop_pts: Vec<(f64, f64)> = Vec::with_capacity(320);
        // Explicit boundary / edge / vertex / outside points
        for &(x, y) in &[
            (0.0, 0.0),
            (100.0, 100.0),
            (-1.5, 50.0),
            (101.5, 50.0),
            (20.0, 25.0),
            (42.0, 48.0),
            (65.0, 60.0),
            (82.0, 78.0),
            (50.0, 50.0),
            (-20.0, -20.0),
            (120.0, 120.0),
        ] {
            drop_pts.push((x, y));
        }
        for _ in 0..300 {
            drop_pts.push((rng.uniform(-6.0, 106.0), rng.uniform(-6.0, 106.0)));
        }

        for radius in [2.0, 5.0] {
            for &(x, y) in &drop_pts {
                let bf_ball = drop_cutter_ball_on_mesh(&mesh, x, y, radius);
                let fast_ball = bvh.drop_cutter_ball(x, y, radius);
                assert_eq!(bf_ball.hit, fast_ball.hit, "ball hit mismatch at ({x}, {y}) r={radius}");
                if bf_ball.hit {
                    assert!(
                        (bf_ball.tip_z_mm - fast_ball.tip_z_mm).abs() <= 1e-9,
                        "ball tip_z mismatch at ({x}, {y}) r={radius}: bf={} fast={}",
                        bf_ball.tip_z_mm,
                        fast_ball.tip_z_mm
                    );
                }

                let bf_flat = drop_cutter_flat_on_mesh(&mesh, x, y, radius);
                let fast_flat = bvh.drop_cutter_flat(x, y, radius);
                assert_eq!(bf_flat.hit, fast_flat.hit, "flat hit mismatch at ({x}, {y}) r={radius}");
                if bf_flat.hit {
                    assert!(
                        (bf_flat.tip_z_mm - fast_flat.tip_z_mm).abs() <= 1e-9,
                        "flat tip_z mismatch at ({x}, {y}) r={radius}: bf={} fast={}",
                        bf_flat.tip_z_mm,
                        fast_flat.tip_z_mm
                    );
                }
            }
        }
    }

    #[test]
    fn bvh_parallel_batch_matches_single_point_identically() {
        let mesh = build_curved_pocketed_mesh(30, 30);
        let bvh = MeshBvh::build(&mesh);

        // 400 points (> 256 threshold) to exercise multi-threaded scoped evaluation
        let mut points = Vec::with_capacity(400);
        for iy in 0..20 {
            for ix in 0..20 {
                points.push(((ix as f64) * 5.4 - 2.0, (iy as f64) * 5.4 - 2.0));
            }
        }

        let batch_ball = bvh.drop_cutter_ball_batch(&points, 3.0);
        assert_eq!(batch_ball.len(), points.len());
        for (idx, (&(x, y), res)) in points.iter().zip(batch_ball.iter()).enumerate() {
            let single = bvh.drop_cutter_ball(x, y, 3.0);
            assert_eq!(single, *res, "batch ball mismatch at idx={idx} ({x}, {y})");
        }

        let batch_flat = bvh.drop_cutter_flat_batch(&points, 3.0);
        assert_eq!(batch_flat.len(), points.len());
        for (idx, (&(x, y), res)) in points.iter().zip(batch_flat.iter()).enumerate() {
            let single = bvh.drop_cutter_flat(x, y, 3.0);
            assert_eq!(single, *res, "batch flat mismatch at idx={idx} ({x}, {y})");
        }
    }

    #[test]
    fn bvh_speedup_over_bruteforce_5000_tris_1000_drops() {
        // 50 x 50 grid = 5,000 triangles
        let mesh = build_curved_pocketed_mesh(50, 50);
        assert_eq!(mesh.triangle_count, 5000);

        let mut rng = Rng::new(0x5000_1000);
        let points: Vec<(f64, f64)> = (0..1000)
            .map(|_| (rng.uniform(0.0, 100.0), rng.uniform(0.0, 100.0)))
            .collect();

        let t_build_start = Instant::now();
        let bvh = MeshBvh::build(&mesh);
        let build_ms = t_build_start.elapsed().as_secs_f64() * 1000.0;

        let t_bf_start = Instant::now();
        let mut bf_sum = 0.0_f64;
        for &(x, y) in &points {
            let r = drop_cutter_ball_on_mesh(&mesh, x, y, 3.0);
            if r.hit {
                bf_sum += r.tip_z_mm;
            }
        }
        let bf_ms = t_bf_start.elapsed().as_secs_f64() * 1000.0;

        let t_bvh_start = Instant::now();
        let mut bvh_sum = 0.0_f64;
        for &(x, y) in &points {
            let r = bvh.drop_cutter_ball(x, y, 3.0);
            if r.hit {
                bvh_sum += r.tip_z_mm;
            }
        }
        let bvh_ms = t_bvh_start.elapsed().as_secs_f64() * 1000.0;

        let t_par_start = Instant::now();
        let par_res = bvh.drop_cutter_ball_batch(&points, 3.0);
        let par_sum: f64 = par_res.iter().filter(|r| r.hit).map(|r| r.tip_z_mm).sum();
        let par_ms = t_par_start.elapsed().as_secs_f64() * 1000.0;

        assert!(
            (bf_sum - bvh_sum).abs() < 1e-6,
            "aggregate tip_z mismatch: bf={bf_sum} bvh={bvh_sum}"
        );
        assert!(
            (bvh_sum - par_sum).abs() < 1e-9,
            "parallel aggregate mismatch: bvh={bvh_sum} par={par_sum}"
        );

        let speedup_1t = bf_ms / bvh_ms.max(1e-6);
        let speedup_par = bf_ms / par_ms.max(1e-6);
        eprintln!(
            "[MeshBvh bench] 5000 tris x 1000 ball drops: build={build_ms:.2}ms, brute={bf_ms:.2}ms, bvh_1t={bvh_ms:.2}ms ({speedup_1t:.1}x), bvh_batch={par_ms:.2}ms ({speedup_par:.1}x)"
        );
        assert!(
            bvh_ms < bf_ms,
            "expected BVH ({bvh_ms:.2}ms) to beat brute-force ({bf_ms:.2}ms)"
        );
    }
}
