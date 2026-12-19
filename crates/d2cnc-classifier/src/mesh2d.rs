//! Plane sections of a part as 2D polygons, from one triangle mesh of its boundary.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};

use sc_np::{
    norm, np_arange_i64, np_argsort_i64, np_cbrt, np_cross, np_dot, np_round_slice,
    np_searchsorted_i64, np_unique, np_unique_i64,
};
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepMesh::BRepMesh_IncrementalMesh;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_REVERSED};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopLoc::TopLoc_Location;
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::topods;
use sc_py::{py_round0, IndexMap};

use crate::models::{OpaqueShape, StepGeometry};

// Integer polygon scale for pyclipper: 1 unit = 1 nm.
pub const SCALE: f64 = 1e6;
// Mesh chord limits: (fraction of the part diagonal, angle between two chords of one curve).
pub const MESH_COARSE: (f64, f64) = (2e-4, 0.2);
pub const MESH_FINE: (f64, f64) = (2e-5, 0.05);
// A triangle over more grid cells than this is checked by every ray.
pub const _MAX_TRIANGLE_CELLS: i64 = 512;

fn norm3(v: [f64; 3]) -> f64 {
    norm(&v)
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    np_dot(&a, &b)
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

// py: classifier/mesh2d.py::_basis @ 56cfcf4be77a
pub fn _basis(direction: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let dn = norm3(direction);
    let d = [direction[0] / dn, direction[1] / dn, direction[2] / dn];
    let helper = if d[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u_raw = np_cross(d, helper);
    let un = norm3(u_raw);
    let u = [u_raw[0] / un, u_raw[1] / un, u_raw[2] / un];
    let v = np_cross(d, u);
    (d, u, v)
}

pub type SectionResult = (
    Vec<Vec<[f64; 2]>>,
    Vec<(Vec<[f64; 2]>, Vec<i64>)>,
    Vec<Vec<i64>>,
);

pub struct PartMesh {
    pub shape: Option<OpaqueShape>,
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[usize; 3]>,
    pub face_ids: Vec<i64>,
    pub deflection: f64,
    _ray_index: Mutex<Option<Arc<_RayIndex>>>,
    _face_nodes: Mutex<Option<(Vec<usize>, Vec<usize>)>>,
}

impl PartMesh {
    // py: classifier/mesh2d.py::PartMesh.__init__ @ 0be5fd2d64f0
    pub fn __init__(
        vertices: Vec<[f64; 3]>,
        triangles: Vec<[usize; 3]>,
        face_ids: Vec<i64>,
        deflection: f64,
        shape: Option<OpaqueShape>,
    ) -> Self {
        Self {
            shape,
            vertices,
            triangles,
            face_ids,
            deflection,
            _ray_index: Mutex::new(None),
            _face_nodes: Mutex::new(None),
        }
    }

    // py: classifier/mesh2d.py::PartMesh.heights @ cd57c2f4e1b3
    pub fn heights(&self, direction: [f64; 3]) -> Vec<f64> {
        self.vertices.iter().map(|&v| dot3(v, direction)).collect()
    }

    // py: classifier/mesh2d.py::PartMesh.section @ ed993a4c58a4
    pub fn section(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
        level: f64,
        heights: Option<&[f64]>,
    ) -> SectionResult {
        let (d, u, v) = _basis(direction);
        let owned_h;
        let h: &[f64] = if let Some(hs) = heights {
            hs
        } else {
            owned_h = self.heights(d);
            &owned_h
        };
        if h.is_empty() || self.triangles.is_empty() {
            return (Vec::new(), Vec::new(), Vec::new());
        }
        let mut level = level;
        let mut h_min = f64::INFINITY;
        let mut h_max = f64::NEG_INFINITY;
        for &val in h {
            if val < h_min {
                h_min = val;
            }
            if val > h_max {
                h_max = val;
            }
        }
        let raw_span = h_max - h_min;
        let span = if raw_span != 0.0 { raw_span } else { 1.0 };

        for _ in 0..8 {
            if !h.iter().any(|&val| (val - level).abs() < span * 1e-12) {
                break;
            }
            level += span * 1e-9;
        }

        let mut crossing: Vec<usize> = Vec::new();
        for (ti, tri) in self.triangles.iter().enumerate() {
            let h0 = h[tri[0]];
            let h1 = h[tri[1]];
            let h2 = h[tri[2]];
            let lo = h0.min(h1).min(h2);
            let hi = h0.max(h1).max(h2);
            if lo < level && hi > level {
                crossing.push(ti);
            }
        }
        if crossing.is_empty() {
            return (Vec::new(), Vec::new(), Vec::new());
        }

        let n_verts = self.vertices.len() as i64;
        let mut keys: Vec<[i64; 2]> = Vec::with_capacity(crossing.len());
        let mut local: Vec<[[f64; 2]; 2]> = Vec::with_capacity(crossing.len());
        let mut faces: Vec<i64> = Vec::with_capacity(crossing.len());

        for &ti in &crossing {
            let tri = self.triangles[ti];
            let th = [h[tri[0]] - level, h[tri[1]] - level, h[tri[2]] - level];
            let edges = [[tri[0], tri[1]], [tri[1], tri[2]], [tri[2], tri[0]]];
            let eh = [[th[0], th[1]], [th[1], th[2]], [th[2], th[0]]];
            let mut picked = [[0usize; 2]; 2];
            let mut p_idx = 0;
            for ei in 0..3 {
                if (eh[ei][0] > 0.0) != (eh[ei][1] > 0.0) {
                    picked[p_idx] = edges[ei];
                    p_idx += 1;
                    if p_idx == 2 {
                        break;
                    }
                }
            }
            let mut k_pair = [0i64; 2];
            let mut loc_pair = [[0.0f64; 2]; 2];
            for j in 0..2 {
                let (v0, v1) = if picked[j][0] <= picked[j][1] {
                    (picked[j][0], picked[j][1])
                } else {
                    (picked[j][1], picked[j][0])
                };
                let p0 = self.vertices[v0];
                let p1 = self.vertices[v1];
                let h0 = h[v0] - level;
                let h1 = h[v1] - level;
                let t = h0 / (h0 - h1);
                let pt = [
                    p0[0] + t * (p1[0] - p0[0]),
                    p0[1] + t * (p1[1] - p0[1]),
                    p0[2] + t * (p1[2] - p0[2]),
                ];
                let rel = sub3(pt, origin);
                loc_pair[j] = [dot3(rel, u), dot3(rel, v)];
                k_pair[j] = (v0 as i64) * n_verts + (v1 as i64);
            }
            keys.push(k_pair);
            local.push(loc_pair);
            faces.push(self.face_ids[ti]);
        }

        _join(&keys, &local, &faces)
    }

    // py: classifier/mesh2d.py::PartMesh.section_polylines @ 585ef7e5d529
    pub fn section_polylines(
        &self,
        point: [f64; 3],
        direction: [f64; 3],
    ) -> Vec<(i64, Vec<(f64, f64, f64)>)> {
        let (d, u, v) = _basis(direction);
        let (loops, chains, loop_faces) = self.section(point, d, dot3(point, d), None);
        let mut pieces: Vec<(i64, Vec<(f64, f64, f64)>)> = Vec::new();

        let to_3d = |xy: &[[f64; 2]]| -> Vec<(f64, f64, f64)> {
            xy.iter()
                .map(|&[x, y]| {
                    (
                        point[0] + x * u[0] + y * v[0],
                        point[1] + x * u[1] + y * v[1],
                        point[2] + x * u[2] + y * v[2],
                    )
                })
                .collect()
        };

        for (coords, faces) in loops.iter().zip(loop_faces.iter()) {
            let n = faces.len();
            if n == 0 {
                continue;
            }
            let shift = (0..n)
                .find(|&i| faces[i] != faces[(i + n - 1) % n])
                .unwrap_or(0);
            let order: Vec<usize> = (0..n).map(|i| (shift + i) % n).collect();
            let mut run = vec![coords[order[0]]];
            let mut run_face = faces[order[0]];
            for &i in &order {
                if faces[i] != run_face {
                    pieces.push((run_face, to_3d(&run)));
                    run = vec![coords[i]];
                    run_face = faces[i];
                }
                run.push(coords[(i + 1) % n]);
            }
            pieces.push((run_face, to_3d(&run)));
        }

        for (coords, faces) in &chains {
            if faces.is_empty() {
                continue;
            }
            let mut run = vec![coords[0]];
            let mut run_face = faces[0];
            for (i, &face) in faces.iter().enumerate() {
                if face != run_face {
                    pieces.push((run_face, to_3d(&run)));
                    run = vec![coords[i]];
                    run_face = face;
                }
                run.push(coords[i + 1]);
            }
            pieces.push((run_face, to_3d(&run)));
        }

        pieces
    }

    // py: classifier/mesh2d.py::PartMesh.face_nodes @ e52cc13fca38
    pub fn face_nodes(&self, face_index: i64) -> Option<Vec<[f64; 3]>> {
        let mut guard = self._face_nodes.lock().ok()?;
        if guard.is_none() {
            if self.face_ids.is_empty() {
                *guard = Some((Vec::new(), Vec::new()));
            } else {
                let order = np_argsort_i64(&self.face_ids);
                let faces: Vec<i64> = order.iter().map(|&i| self.face_ids[i]).collect();
                let max_face = faces.iter().copied().max().unwrap_or(0);
                let targets = np_arange_i64(0, max_face + 2, 1);
                let starts = np_searchsorted_i64(&faces, &targets, false);
                *guard = Some((order, starts));
            }
        }
        let (order, starts) = guard.as_ref()?;
        if face_index < 0 || (face_index as usize) + 1 >= starts.len() {
            return None;
        }
        let fi = face_index as usize;
        let rows = &order[starts[fi]..starts[fi + 1]];
        if rows.is_empty() {
            return None;
        }
        let mut vert_ids: Vec<i64> = Vec::with_capacity(rows.len() * 3);
        for &r in rows {
            let tri = self.triangles[r];
            vert_ids.push(tri[0] as i64);
            vert_ids.push(tri[1] as i64);
            vert_ids.push(tri[2] as i64);
        }
        let uniq = np_unique_i64(&vert_ids);
        Some(
            uniq.into_iter()
                .map(|i| self.vertices[i as usize])
                .collect(),
        )
    }

    // py: classifier/mesh2d.py::PartMesh.face_normal @ 3b191bbe0508
    pub fn face_normal(&self, face_index: i64, point: [f64; 3]) -> Option<(f64, f64, f64)> {
        let mut best_tri: Option<[usize; 3]> = None;
        let mut best_dist = f64::INFINITY;
        for (i, &fid) in self.face_ids.iter().enumerate() {
            if fid != face_index {
                continue;
            }
            let tri = self.triangles[i];
            let p0 = self.vertices[tri[0]];
            let p1 = self.vertices[tri[1]];
            let p2 = self.vertices[tri[2]];
            let mean = [
                (p0[0] + p1[0] + p2[0]) / 3.0,
                (p0[1] + p1[1] + p2[1]) / 3.0,
                (p0[2] + p1[2] + p2[2]) / 3.0,
            ];
            let d = norm3(sub3(mean, point));
            if d < best_dist {
                best_dist = d;
                best_tri = Some(tri);
            }
        }
        let tri = best_tri?;
        let e1 = sub3(self.vertices[tri[1]], self.vertices[tri[0]]);
        let e2 = sub3(self.vertices[tri[2]], self.vertices[tri[0]]);
        let normal = np_cross(e1, e2);
        let length = norm3(normal);
        if length <= 0.0 {
            None
        } else {
            Some((normal[0] / length, normal[1] / length, normal[2] / length))
        }
    }

    // py: classifier/mesh2d.py::PartMesh._rays @ 2b10333a73b7
    pub fn _rays(&self) -> Arc<_RayIndex> {
        let mut guard = self._ray_index.lock().expect("ray index lock");
        if let Some(ref idx) = *guard {
            return Arc::clone(idx);
        }
        let idx = Arc::new(_RayIndex::__init__(self));
        *guard = Some(Arc::clone(&idx));
        idx
    }

    // py: classifier/mesh2d.py::PartMesh.ray_hit @ d150e870e44c
    pub fn ray_hit(&self, origin: [f64; 3], direction: [f64; 3]) -> Option<f64> {
        let dn = norm3(direction);
        let d = [direction[0] / dn, direction[1] / dn, direction[2] / dn];
        let t = self._rays().distances(origin, d, true);
        t.into_iter().reduce(f64::min)
    }

    // py: classifier/mesh2d.py::PartMesh.inside @ a1804ad9e4ee
    pub fn inside(&self, point: [f64; 3]) -> bool {
        let d_raw = [0.5774_f64, 0.5776, 0.5770];
        let dn = norm3(d_raw);
        let d = [d_raw[0] / dn, d_raw[1] / dn, d_raw[2] / dn];
        let t = self._rays().distances(point, d, false);
        let rounded = np_round_slice(&t, 9);
        np_unique(&rounded).len() % 2 == 1
    }
}

// py: classifier/mesh2d.py::_join @ 1c79f9e9b6fd
pub fn _join(keys: &[[i64; 2]], local: &[[[f64; 2]; 2]], faces: &[i64]) -> SectionResult {
    let mut point_of: IndexMap<i64, [f64; 2]> = IndexMap::new();
    let mut neighbours: IndexMap<i64, Vec<(i64, usize)>> = IndexMap::new();
    for index in 0..keys.len() {
        let (k0, k1) = (keys[index][0], keys[index][1]);
        point_of.insert(k0, local[index][0]);
        point_of.insert(k1, local[index][1]);
        neighbours.entry(k0).or_default().push((k1, index));
        neighbours.entry(k1).or_default().push((k0, index));
    }
    let mut used = vec![false; keys.len()];
    let mut loops: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut chains: Vec<(Vec<[f64; 2]>, Vec<i64>)> = Vec::new();
    let mut loop_faces: Vec<Vec<i64>> = Vec::new();

    let mut starts: Vec<i64> = neighbours
        .iter()
        .filter(|(_, items)| items.len() == 1)
        .map(|(&k, _)| k)
        .collect();
    starts.extend(neighbours.keys().copied());

    for start in starts {
        if neighbours[&start].iter().all(|&(_, i)| used[i]) {
            continue;
        }
        let mut path: Vec<i64> = vec![start];
        let mut path_faces: Vec<i64> = Vec::new();
        let mut current = start;
        loop {
            let step = neighbours[&current]
                .iter()
                .copied()
                .find(|&(_, i)| !used[i]);
            let Some((next_k, seg_i)) = step else {
                break;
            };
            used[seg_i] = true;
            path_faces.push(faces[seg_i]);
            current = next_k;
            if current == start {
                break;
            }
            path.push(current);
        }
        if current == start && path.len() == 2 {
            // Two segments on top of each other: there and back is a chain, and a chain has one
            // point more than it has segments. Without the last point the readers run past the end.
            path.push(start);
            chains.push((path.iter().map(|k| point_of[k]).collect(), path_faces));
            continue;
        }
        let coords: Vec<[f64; 2]> = path.iter().map(|k| point_of[k]).collect();
        if current == start && path.len() >= 3 {
            loops.push(coords);
            loop_faces.push(path_faces);
        } else if path.len() >= 2 {
            chains.push((coords, path_faces));
        }
    }
    (loops, chains, loop_faces)
}

pub struct _RayIndex {
    pub v0: Vec<[f64; 3]>,
    pub e1: Vec<[f64; 3]>,
    pub e2: Vec<[f64; 3]>,
    pub low: [f64; 3],
    pub high: [f64; 3],
    pub size: f64,
    pub counts: [usize; 3],
    pub large: Vec<usize>,
    pub owners: Vec<usize>,
    pub starts: Vec<usize>,
}

impl _RayIndex {
    // py: classifier/mesh2d.py::_RayIndex.__init__ @ 8c4a1a6fb3aa
    pub fn __init__(mesh: &PartMesh) -> Self {
        let n_tri = mesh.triangles.len();
        let mut v0 = Vec::with_capacity(n_tri);
        let mut e1 = Vec::with_capacity(n_tri);
        let mut e2 = Vec::with_capacity(n_tri);
        let mut lo = Vec::with_capacity(n_tri);
        let mut hi = Vec::with_capacity(n_tri);
        let mut gmin = [f64::INFINITY; 3];
        let mut gmax = [f64::NEG_INFINITY; 3];

        for tri in &mesh.triangles {
            let p0 = mesh.vertices[tri[0]];
            let p1 = mesh.vertices[tri[1]];
            let p2 = mesh.vertices[tri[2]];
            v0.push(p0);
            e1.push(sub3(p1, p0));
            e2.push(sub3(p2, p0));
            let tlo = [
                p0[0].min(p1[0]).min(p2[0]),
                p0[1].min(p1[1]).min(p2[1]),
                p0[2].min(p1[2]).min(p2[2]),
            ];
            let thi = [
                p0[0].max(p1[0]).max(p2[0]),
                p0[1].max(p1[1]).max(p2[1]),
                p0[2].max(p1[2]).max(p2[2]),
            ];
            for a in 0..3 {
                if tlo[a] < gmin[a] {
                    gmin[a] = tlo[a];
                }
                if thi[a] > gmax[a] {
                    gmax[a] = thi[a];
                }
            }
            lo.push(tlo);
            hi.push(thi);
        }

        if n_tri == 0 {
            return Self {
                v0,
                e1,
                e2,
                low: [0.0; 3],
                high: [1.0; 3],
                size: 1.0,
                counts: [1, 1, 1],
                large: Vec::new(),
                owners: Vec::new(),
                starts: vec![0, 0],
            };
        }

        let mut extent = [
            (gmax[0] - gmin[0]).max(1e-9),
            (gmax[1] - gmin[1]).max(1e-9),
            (gmax[2] - gmin[2]).max(1e-9),
        ];
        let pad = extent[0].max(extent[1]).max(extent[2]) * 1e-6;
        let low = [gmin[0] - pad, gmin[1] - pad, gmin[2] - pad];
        for a in 0..3 {
            extent[a] += 2.0 * pad;
        }
        let target = 1.0_f64.max(n_tri as f64 / 2.0);
        let mut size = np_cbrt((extent[0] * extent[1] * extent[2]) / target);
        let ext_min = extent[0].min(extent[1]).min(extent[2]);
        let mut counts = [1usize; 3];
        let mut total = 1usize;
        for _ in 0..60 {
            for a in 0..3 {
                counts[a] = ((extent[a] / size).ceil().max(1.0)) as usize;
            }
            total = counts[0] * counts[1] * counts[2];
            if (total as f64) > 2.0 * target {
                size *= 1.1;
            } else if (total as f64) < target / 2.0 && size > ext_min * 1e-3 {
                size /= 1.1;
            } else {
                break;
            }
        }
        let high = [
            low[0] + (counts[0] as f64) * size,
            low[1] + (counts[1] as f64) * size,
            low[2] + (counts[2] as f64) * size,
        ];

        let mut large: Vec<usize> = Vec::new();
        let mut cell_entries: Vec<(i64, usize)> = Vec::new();

        for idx in 0..n_tri {
            let mut i0 = [0usize; 3];
            let mut span = [0usize; 3];
            for a in 0..3 {
                let c0 = (((lo[idx][a] - low[a]) / size) as isize).clamp(0, counts[a] as isize - 1)
                    as usize;
                let c1 = (((hi[idx][a] - low[a]) / size) as isize).clamp(0, counts[a] as isize - 1)
                    as usize;
                i0[a] = c0;
                span[a] = c1 - c0 + 1;
            }
            let cells = (span[0] as i64) * (span[1] as i64) * (span[2] as i64);
            if cells > _MAX_TRIANGLE_CELLS {
                large.push(idx);
            } else {
                for dx in 0..span[0] {
                    for dy in 0..span[1] {
                        for dz in 0..span[2] {
                            let cell_id = (((i0[0] + dx) * counts[1] + (i0[1] + dy)) * counts[2]
                                + (i0[2] + dz)) as i64;
                            cell_entries.push((cell_id, idx));
                        }
                    }
                }
            }
        }

        let cell_keys: Vec<i64> = cell_entries.iter().map(|&(c, _)| c).collect();
        let order = np_argsort_i64(&cell_keys);
        let sorted_cells: Vec<i64> = order.iter().map(|&i| cell_keys[i]).collect();
        let owners: Vec<usize> = order.iter().map(|&i| cell_entries[i].1).collect();
        let targets = np_arange_i64(0, (total + 1) as i64, 1);
        let starts = np_searchsorted_i64(&sorted_cells, &targets, false);

        Self {
            v0,
            e1,
            e2,
            low,
            high,
            size,
            counts,
            large,
            owners,
            starts,
        }
    }

    // py: classifier/mesh2d.py::_RayIndex._walk @ bf3720e0d6d7
    pub fn _walk(&self, origin: [f64; 3], d: [f64; 3]) -> Vec<(usize, f64)> {
        let mut t1 = [0.0f64; 3];
        let mut t2 = [0.0f64; 3];
        for a in 0..3 {
            if d[a] == 0.0 {
                if origin[a] >= self.low[a] && origin[a] <= self.high[a] {
                    t1[a] = f64::NEG_INFINITY;
                    t2[a] = f64::INFINITY;
                } else {
                    t1[a] = f64::INFINITY;
                    t2[a] = f64::NEG_INFINITY;
                }
            } else {
                t1[a] = (self.low[a] - origin[a]) / d[a];
                t2[a] = (self.high[a] - origin[a]) / d[a];
            }
        }
        let enter = t1[0]
            .min(t2[0])
            .max(t1[1].min(t2[1]))
            .max(t1[2].min(t2[2]))
            .max(0.0);
        let leave = t1[0].max(t2[0]).min(t1[1].max(t2[1])).min(t1[2].max(t2[2]));
        if leave < enter {
            return Vec::new();
        }
        let point = [
            origin[0] + d[0] * enter,
            origin[1] + d[1] * enter,
            origin[2] + d[2] * enter,
        ];
        let n = [
            self.counts[0] as isize,
            self.counts[1] as isize,
            self.counts[2] as isize,
        ];
        let mut cell = [0isize; 3];
        for a in 0..3 {
            cell[a] = (((point[a] - self.low[a]) / self.size) as isize).clamp(0, n[a] - 1);
        }
        let mut step = [0isize; 3];
        let mut next_t = [0.0f64; 3];
        let mut delta = [0.0f64; 3];
        for a in 0..3 {
            if d[a] > 0.0 {
                step[a] = 1;
                next_t[a] = (self.low[a] + ((cell[a] + 1) as f64) * self.size - origin[a]) / d[a];
                delta[a] = self.size / d[a];
            } else if d[a] < 0.0 {
                step[a] = -1;
                next_t[a] = (self.low[a] + (cell[a] as f64) * self.size - origin[a]) / d[a];
                delta[a] = -self.size / d[a];
            } else {
                step[a] = 0;
                next_t[a] = f64::INFINITY;
                delta[a] = f64::INFINITY;
            }
        }
        let mut out: Vec<(usize, f64)> = Vec::new();
        loop {
            let a = if next_t[0] <= next_t[1] && next_t[0] <= next_t[2] {
                0
            } else if next_t[1] <= next_t[2] {
                1
            } else {
                2
            };
            let cell_id = ((cell[0] * n[1] + cell[1]) * n[2] + cell[2]) as usize;
            out.push((cell_id, next_t[a].min(leave)));
            if next_t[a] >= leave {
                return out;
            }
            cell[a] += step[a];
            if cell[a] < 0 || cell[a] >= n[a] {
                return out;
            }
            next_t[a] += delta[a];
        }
    }

    // py: classifier/mesh2d.py::_RayIndex._test @ 248c7c7c5a33
    pub fn _test(&self, index: &[usize], origin: [f64; 3], d: [f64; 3]) -> Vec<f64> {
        let mut hits = Vec::new();
        for &i in index {
            let e1 = self.e1[i];
            let e2 = self.e2[i];
            let pv = np_cross(d, e2);
            let det = dot3(e1, pv);
            if det.abs() <= 1e-14 {
                continue;
            }
            let inv = 1.0 / det;
            let tv = sub3(origin, self.v0[i]);
            let a = dot3(tv, pv) * inv;
            if a < -1e-9 {
                continue;
            }
            let qv = np_cross(tv, e1);
            let b = dot3(qv, d) * inv;
            if b < -1e-9 || a + b > 1.0 + 1e-9 {
                continue;
            }
            let t = dot3(e2, qv) * inv;
            if t > 0.0 {
                hits.push(t);
            }
        }
        hits
    }

    // py: classifier/mesh2d.py::_RayIndex.distances @ 84175e93fd88
    pub fn distances(&self, origin: [f64; 3], d: [f64; 3], first: bool) -> Vec<f64> {
        let mut found: Vec<f64> = Vec::new();
        let mut best = f64::INFINITY;
        if !self.large.is_empty() {
            let t_large = self._test(&self.large, origin, d);
            for &val in &t_large {
                if val < best {
                    best = val;
                }
            }
            found.extend(t_large);
        }
        let cells = self._walk(origin, d);
        let mut begin = 0;
        while begin < cells.len() {
            let end = (begin + 32).min(cells.len());
            let batch = &cells[begin..end];
            let mut raw_ids: Vec<i64> = Vec::new();
            for &(c, _) in batch {
                let s = self.starts[c];
                let e = self.starts[c + 1];
                for &owner in &self.owners[s..e] {
                    raw_ids.push(owner as i64);
                }
            }
            let uniq_ids: Vec<usize> = np_unique_i64(&raw_ids)
                .into_iter()
                .map(|v| v as usize)
                .collect();
            if !uniq_ids.is_empty() {
                let t = self._test(&uniq_ids, origin, d);
                for &val in &t {
                    if val < best {
                        best = val;
                    }
                }
                found.extend(t);
            }
            if first && best <= batch[batch.len() - 1].1 {
                break;
            }
            begin = end;
        }
        found
    }
}

// py: classifier/mesh2d.py::part_mesh @ 268769008b04
pub fn part_mesh(geometry: &StepGeometry, fine: bool) -> Option<Arc<PartMesh>> {
    let attribute = if fine { "_mesh2d_fine" } else { "_mesh2d" };
    if let Some(cached) = geometry.cache_get::<PartMesh>(attribute) {
        if geometry.shape_ptr_eq(cached.shape.as_ref()) {
            return Some(cached);
        }
    }
    let shape = geometry.shape_ref()?;
    let bmin = geometry.bounds_min.unwrap_or((0.0, 0.0, 0.0));
    let bmax = geometry.bounds_max.unwrap_or((1.0, 1.0, 1.0));
    let raw_diag = norm3([bmax.0 - bmin.0, bmax.1 - bmin.1, bmax.2 - bmin.2]);
    let diagonal = if raw_diag != 0.0 { raw_diag } else { 1.0 };
    let (fraction, angle) = if fine { MESH_FINE } else { MESH_COARSE };
    let deflection = (diagonal * fraction).max(1e-3);
    let _mesher = BRepMesh_IncrementalMesh::new(shape, deflection, false, angle, true).ok()?;

    let mut faces = TopTools_IndexedMapOfShape::new();
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_FACE).ok()?;
    while explorer.More() {
        let cur = explorer.Current().ok()?;
        faces.Add(&cur).ok()?;
        explorer.Next();
    }

    let mut points: Vec<[f64; 3]> = Vec::new();
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    let mut owners: Vec<i64> = Vec::new();
    let mut offset: usize = 0;

    for index in 1..=faces.Size() {
        let face_shape = faces.FindKey(index).ok()?;
        let face = topods::Face(&face_shape).ok()?;
        let mut location = TopLoc_Location::new();
        let Some(triangulation) = BRep_Tool::Triangulation(&face, &mut location).ok()? else {
            continue;
        };
        let transform = location.Transformation();
        let nodes = triangulation.NbNodes();
        for node in 1..=nodes {
            let p = triangulation.Node(node).ok()?.Transformed(&transform);
            points.push([p.X(), p.Y(), p.Z()]);
        }
        let reverse = face.Orientation() == TopAbs_REVERSED;
        for k in 1..=triangulation.NbTriangles() {
            let (a, b, c) = triangulation.Triangle(k).ok()?;
            let (ia, ib, ic) = (
                offset + (a - 1) as usize,
                offset + (b - 1) as usize,
                offset + (c - 1) as usize,
            );
            if reverse {
                triangles.push([ia, ic, ib]);
            } else {
                triangles.push([ia, ib, ic]);
            }
            owners.push(i64::from(index - 1));
        }
        offset += nodes as usize;
    }

    if triangles.is_empty() {
        return None;
    }

    let inv_tol = deflection * 1e-3;
    // Match `np.unique(keys, axis=0, return_index=True, return_inverse=True)` (sorted lex order, first index).
    let mut key_map: BTreeMap<[i64; 3], usize> = BTreeMap::new();
    let mut raw_keys: Vec<[i64; 3]> = Vec::with_capacity(points.len());
    for (idx, p) in points.iter().enumerate() {
        let k = [
            py_round0(p[0] / inv_tol).unwrap_or(0),
            py_round0(p[1] / inv_tol).unwrap_or(0),
            py_round0(p[2] / inv_tol).unwrap_or(0),
        ];
        key_map.entry(k).or_insert(idx);
        raw_keys.push(k);
    }

    let mut unique_vertices: Vec<[f64; 3]> = Vec::with_capacity(key_map.len());
    let mut key_to_new: BTreeMap<[i64; 3], usize> = BTreeMap::new();
    for (new_idx, (k, first_idx)) in key_map.into_iter().enumerate() {
        unique_vertices.push(points[first_idx]);
        key_to_new.insert(k, new_idx);
    }
    let inverse: Vec<usize> = raw_keys.iter().map(|k| key_to_new[k]).collect();
    let mapped_triangles: Vec<[usize; 3]> = triangles
        .into_iter()
        .map(|[a, b, c]| [inverse[a], inverse[b], inverse[c]])
        .collect();

    let mesh = Arc::new(PartMesh::__init__(
        unique_vertices,
        mapped_triangles,
        owners,
        deflection,
        geometry.shape.clone(),
    ));
    geometry.cache_set(attribute, Arc::clone(&mesh));
    Some(mesh)
}
