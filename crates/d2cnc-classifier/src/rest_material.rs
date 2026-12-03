//! Rest material of the floor levels: the places that the smallest end mill cannot enter (d2o#1058).

use std::collections::{BTreeMap, BTreeSet};

use d2cnc_clipper::{
    Area as clipper_area, CleanPolygon, ClipType, Orientation as clipper_orientation,
    Path as ClipperPath, Paths as ClipperPaths, PointInPolygon, PyPolyNode, Pyclipper,
    PyclipperOffset, CT_DIFFERENCE, CT_INTERSECTION, CT_UNION, ET_CLOSEDPOLYGON, JT_ROUND,
    PFT_NONZERO, PT_CLIP, PT_SUBJECT,
};
use sc_py::{py_min_by_key, py_round, py_round0, py_sum_f64, IndexMap, JsonMap, PyFloat, Value};

use crate::edm_features::{CornerRecord, _band_member};
use crate::mesh2d::{_basis as mesh_basis, part_mesh, PartMesh};
use crate::models::StepGeometry;

pub const REST_VERSION: &str = "rest-levels/v1";
// Stored integer coordinates: 1 unit = 1 um.
pub const UNIT: i64 = 1000;
// pyclipper works on a 1 nm grid (mesh2d.SCALE); the stored um values are scaled up by this factor.
const _CLIP: i64 = 1000;
const _NM: f64 = (UNIT * _CLIP) as f64;
const _AXES: [(f64, f64, f64); 6] = [
    (1.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, -1.0, 0.0),
    (0.0, 0.0, 1.0),
    (0.0, 0.0, -1.0),
];
const _NORMAL_COS: f64 = 1.0 - 1e-6;

fn dot3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    py_sum_f64([a.0 * b.0, a.1 * b.1, a.2 * b.2], 0.0)
}

fn f64_bits(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

fn tuple3_bits(t: (f64, f64, f64)) -> [u64; 3] {
    [f64_bits(t.0), f64_bits(t.1), f64_bits(t.2)]
}

pub enum ClipOutput {
    Paths(ClipperPaths),
    Tree(Option<PyPolyNode>),
}

// py: classifier/rest_material.py::_basis @ 81066338340a
pub fn _basis(direction: (f64, f64, f64)) -> ([f64; 3], [f64; 3]) {
    let (_, u, v) = mesh_basis([direction.0, direction.1, direction.2]);
    (u, v)
}

// py: classifier/rest_material.py::_clip_paths @ b48e41f9292f
pub fn _clip_paths(encoded: &[Vec<i64>]) -> ClipperPaths {
    let mut out = Vec::with_capacity(encoded.len());
    for path in encoded {
        let mut pts = Vec::with_capacity(path.len() / 2);
        let mut i = 0;
        while i + 1 < path.len() {
            pts.push([path[i] * _CLIP, path[i + 1] * _CLIP]);
            i += 2;
        }
        out.push(pts);
    }
    out
}

// py: classifier/rest_material.py::_clean @ 16ba703b89d0
pub fn _clean(
    loops: &[Vec<[f64; 2]>],
    loop_faces: &[Vec<i64>],
    tolerance: f64,
) -> (Vec<Vec<i64>>, Vec<Vec<i64>>) {
    let mut paths: Vec<Vec<i64>> = Vec::new();
    let mut faces: Vec<Vec<i64>> = Vec::new();
    let unit_f = UNIT as f64;
    for (lp, owners) in loops.iter().zip(loop_faces.iter()) {
        let points: ClipperPath = lp
            .iter()
            .map(|&[x, y]| {
                [
                    py_round0(x * unit_f).unwrap_or(0),
                    py_round0(y * unit_f).unwrap_or(0),
                ]
            })
            .collect();
        let mut face_at: IndexMap<[i64; 2], i64> = IndexMap::new();
        for (&pt, &face) in points.iter().zip(owners.iter()) {
            face_at.insert(pt, face);
        }
        let kept = CleanPolygon(&points, tolerance * unit_f).unwrap_or_default();
        if kept.len() >= 3 {
            let mut flat = Vec::with_capacity(kept.len() * 2);
            let mut kept_faces = Vec::with_capacity(kept.len());
            let fallback_owner = owners.first().copied().unwrap_or(0);
            for pt in kept {
                flat.push(pt[0]);
                flat.push(pt[1]);
                kept_faces.push(face_at.get(&pt).copied().unwrap_or(fallback_owner));
            }
            paths.push(flat);
            faces.push(kept_faces);
        }
    }
    (paths, faces)
}

// py: classifier/rest_material.py::_orient @ 57db130dec82
pub fn _orient(paths: &[Vec<i64>], faces: &[Vec<i64>]) -> (Vec<Vec<i64>>, Vec<Vec<i64>>) {
    let points: Vec<ClipperPath> = paths
        .iter()
        .map(|path| {
            let mut pts = Vec::with_capacity(path.len() / 2);
            let mut i = 0;
            while i + 1 < path.len() {
                pts.push([path[i], path[i + 1]]);
                i += 2;
            }
            pts
        })
        .collect();
    let boxes: Vec<(i64, i64, i64, i64)> = points
        .iter()
        .map(|lp| {
            let mut min_x = i64::MAX;
            let mut min_y = i64::MAX;
            let mut max_x = i64::MIN;
            let mut max_y = i64::MIN;
            for &[x, y] in lp {
                if x < min_x {
                    min_x = x;
                }
                if y < min_y {
                    min_y = y;
                }
                if x > max_x {
                    max_x = x;
                }
                if y > max_y {
                    max_y = y;
                }
            }
            (min_x, min_y, max_x, max_y)
        })
        .collect();
    let mut out_paths: Vec<Vec<i64>> = Vec::with_capacity(points.len());
    let mut out_faces: Vec<Vec<i64>> = Vec::with_capacity(points.len());
    for (index, lp) in points.iter().enumerate() {
        let [x, y] = lp[0];
        let mut depth: usize = 0;
        for (other, &(bx0, by0, bx1, by1)) in boxes.iter().enumerate() {
            if other != index
                && bx0 <= x
                && x <= bx1
                && by0 <= y
                && y <= by1
                && PointInPolygon([x, y], &points[other]) != 0
            {
                depth += 1;
            }
        }
        let mut cur_loop = lp.clone();
        let mut owners = faces[index].clone();
        if clipper_orientation(&cur_loop) != (depth % 2 == 0) {
            let count = cur_loop.len();
            cur_loop.reverse();
            let orig = owners;
            owners = (0..count)
                .map(|j| {
                    let idx =
                        ((count as isize - 2 - j as isize).rem_euclid(count as isize)) as usize;
                    orig[idx]
                })
                .collect();
        }
        let mut flat = Vec::with_capacity(cur_loop.len() * 2);
        for [px, py] in cur_loop {
            flat.push(px);
            flat.push(py);
        }
        out_paths.push(flat);
        out_faces.push(owners);
    }
    (out_paths, out_faces)
}

// py: classifier/rest_material.py::_planar_levels @ b5289c23fb55
pub fn _planar_levels(
    geometry: &StepGeometry,
    direction: (f64, f64, f64),
    faces: Option<&BTreeSet<i64>>,
) -> BTreeMap<PyFloat, Vec<i64>> {
    let mut levels: BTreeMap<PyFloat, Vec<i64>> = BTreeMap::new();
    for face in &geometry.face_features {
        if let Some(filter) = faces {
            if !filter.contains(&face.index) {
                continue;
            }
        }
        if face.surface_type != "plane" {
            continue;
        }
        let Some(normal) = face.oriented_normal else {
            continue;
        };
        if dot3(normal, direction) > _NORMAL_COS {
            let key = PyFloat(py_round(dot3(face.center, direction), 4));
            levels.entry(key).or_default().push(face.index);
        }
    }
    levels
}

// py: classifier/rest_material.py::floor_faces @ 9b6415d5b57a
pub fn floor_faces(geometry: &StepGeometry, mesh: &PartMesh) -> BTreeSet<i64> {
    let mut tops: IndexMap<(i64, [u64; 3]), f64> = IndexMap::new();
    let mut height = |face: i64, normal: (f64, f64, f64)| -> f64 {
        let key = (face, tuple3_bits(normal));
        if let Some(&val) = tops.get(&key) {
            return val;
        }
        let val = match mesh.face_nodes(face) {
            Some(nodes) if !nodes.is_empty() => nodes
                .iter()
                .map(|n| n[0] * normal.0 + n[1] * normal.1 + n[2] * normal.2)
                .fold(f64::NEG_INFINITY, f64::max),
            _ => f64::INFINITY,
        };
        tops.insert(key, val);
        val
    };

    let mut floors: BTreeSet<i64> = BTreeSet::new();
    let mut walls: BTreeSet<i64> = BTreeSet::new();
    for edge in &geometry.edge_features {
        if edge.convexity.as_deref() != Some("concave") || edge.face_ids.len() != 2 {
            continue;
        }
        let pairs = [
            (edge.face_ids[0], edge.face_ids[1]),
            (edge.face_ids[1], edge.face_ids[0]),
        ];
        let mut options: Vec<(f64, i64, i64)> = Vec::new();
        for (floor, wall) in pairs {
            let face = &geometry.face_features[floor as usize];
            let Some(normal) = face.oriented_normal else {
                continue;
            };
            if face.surface_type != "plane"
                || !_band_member(geometry, &geometry.face_features[wall as usize], normal)
            {
                continue;
            }
            let level = dot3(face.center, normal);
            options.push((height(wall, normal) - level, floor, wall));
        }
        if let Some((_, floor, wall)) = py_min_by_key(options, |&(h, f, w)| (PyFloat(h), f, w)) {
            floors.insert(floor);
            walls.insert(wall);
        }
    }
    floors.difference(&walls).copied().collect()
}

// py: classifier/rest_material.py::_corner_points @ 5896a332a2ea
pub fn _corner_points(
    corners: &[CornerRecord],
    direction: (f64, f64, f64),
    level: f64,
    step: f64,
    u: [f64; 3],
    v: [f64; 3],
) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::new();
    let u_t = (u[0], u[1], u[2]);
    let v_t = (v[0], v[1], v[2]);
    for corner in corners {
        if (dot3(corner.axis, direction).abs() - 1.0).abs() > 1e-6 {
            continue;
        }
        if (dot3(corner.point, direction) - level - step).abs() > corner.length / 2.0 + step {
            continue;
        }
        out.push([
            py_round(dot3(corner.point, u_t), 6),
            py_round(dot3(corner.point, v_t), 6),
        ]);
    }
    out
}

// py: classifier/rest_material.py::detect_rest_levels @ 540911329641
pub fn detect_rest_levels(
    geometry: &StepGeometry,
    corners: &[CornerRecord],
    hole_faces: &BTreeSet<i64>,
) -> JsonMap<String, Value> {
    let Some(mesh) = part_mesh(geometry, true) else {
        let mut out = JsonMap::new();
        out.insert(
            "version".to_string(),
            Value::String(REST_VERSION.to_string()),
        );
        out.insert("levels".to_string(), Value::Array(Vec::new()));
        return out;
    };
    let tolerance = mesh.deflection;
    let step = (tolerance / 20.0).max(1e-4);
    let mut levels: Vec<JsonMap<String, Value>> = Vec::new();
    let floors = floor_faces(geometry, &mesh);

    for direction in _AXES {
        let d = [direction.0, direction.1, direction.2];
        let (u, v) = _basis(direction);
        let heights = mesh.heights(d);
        let top = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let neg_dir = (-direction.0, -direction.1, -direction.2);
        let mut ceilings: Vec<f64> = _planar_levels(geometry, neg_dir, None)
            .keys()
            .map(|k| -k.0)
            .collect();
        ceilings.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));

        let mut sections: IndexMap<u64, crate::mesh2d::SectionResult> = IndexMap::new();
        let mut get_section = |h: f64| -> crate::mesh2d::SectionResult {
            let key = f64_bits(h);
            sections
                .entry(key)
                .or_insert_with(|| mesh.section([0.0, 0.0, 0.0], d, h, Some(&heights)))
                .clone()
        };

        for (level_k, mut level_faces) in _planar_levels(geometry, direction, Some(&floors)) {
            let level = level_k.0;
            if level >= top - step {
                continue;
            }
            let (above, _, above_faces) = get_section(level + step);
            if above.is_empty() {
                continue;
            }
            let (cleaned_p, cleaned_f) = _clean(&above, &above_faces, tolerance);
            let (mut material, mut faces) = _orient(&cleaned_p, &cleaned_f);
            for &ceiling in &ceilings {
                if level + step < ceiling && ceiling < top - step {
                    let (loops, _, loop_faces) = get_section(ceiling + step);
                    let (cp, cf) = _clean(&loops, &loop_faces, tolerance);
                    let (more, more_faces) = _orient(&cp, &cf);
                    material.extend(more);
                    faces.extend(more_faces);
                }
            }
            let (below, _, _) = mesh.section([0.0, 0.0, 0.0], d, level - step, Some(&heights));
            let below_dummy: Vec<Vec<i64>> = below.iter().map(|lp| vec![0; lp.len()]).collect();
            let (bp, bf) = _clean(&below, &below_dummy, tolerance);
            let (floor, _) = _orient(&bp, &bf);
            if material.is_empty() || floor.is_empty() {
                continue;
            }
            let wall_faces: BTreeSet<i64> = faces
                .iter()
                .flat_map(|owners| owners.iter().copied())
                .collect();
            let mut face_tops = JsonMap::new();
            for &face in &wall_faces {
                if let Some(nodes) = mesh.face_nodes(face) {
                    if !nodes.is_empty() {
                        let max_h = nodes
                            .iter()
                            .map(|n| n[0] * d[0] + n[1] * d[1] + n[2] * d[2])
                            .fold(f64::NEG_INFINITY, f64::max);
                        face_tops.insert(
                            face.to_string(),
                            serde_json::json!(py_round(max_h - level, 6)),
                        );
                    }
                }
            }
            level_faces.sort();
            let level_hole_faces: Vec<i64> = wall_faces.intersection(hole_faces).copied().collect();
            let corner_pts = _corner_points(corners, direction, level, step, u, v);
            let mut entry = JsonMap::new();
            entry.insert(
                "axis".to_string(),
                serde_json::json!([direction.0, direction.1, direction.2]),
            );
            entry.insert(
                "level_mm".to_string(),
                serde_json::json!(py_round(level, 6)),
            );
            entry.insert(
                "tolerance_mm".to_string(),
                serde_json::json!(py_round(tolerance, 6)),
            );
            entry.insert("floor_face_ids".to_string(), serde_json::json!(level_faces));
            entry.insert("material".to_string(), serde_json::json!(material));
            entry.insert("material_faces".to_string(), serde_json::json!(faces));
            entry.insert("floor".to_string(), serde_json::json!(floor));
            entry.insert("wall_heights".to_string(), Value::Object(face_tops));
            entry.insert(
                "hole_face_ids".to_string(),
                serde_json::json!(level_hole_faces),
            );
            entry.insert("corners".to_string(), serde_json::json!(corner_pts));
            levels.push(entry);
        }
    }

    let mut out = JsonMap::new();
    out.insert(
        "version".to_string(),
        Value::String(REST_VERSION.to_string()),
    );
    out.insert("levels".to_string(), serde_json::json!(levels));
    out
}

// ---------------------------------------------------------------------------
// Stage 2: the rest material for one cutter radius

// py: classifier/rest_material.py::_op @ d8966b986fb5
pub fn _op(subject: &ClipperPaths, clip: &ClipperPaths, kind: ClipType, tree: bool) -> ClipOutput {
    if subject.is_empty() {
        return if tree {
            ClipOutput::Tree(None)
        } else {
            ClipOutput::Paths(Vec::new())
        };
    }
    let mut pc = Pyclipper::new();
    let _ = pc.AddPaths(subject, PT_SUBJECT, true);
    if !clip.is_empty() {
        let _ = pc.AddPaths(clip, PT_CLIP, true);
    }
    if tree {
        ClipOutput::Tree(pc.Execute2(kind, PFT_NONZERO, PFT_NONZERO).ok())
    } else {
        ClipOutput::Paths(
            pc.Execute(kind, PFT_NONZERO, PFT_NONZERO)
                .unwrap_or_default(),
        )
    }
}

// py: classifier/rest_material.py::_offset @ 8bf30ca7c689
pub fn _offset(paths: &ClipperPaths, delta_mm: f64, tolerance: f64) -> ClipperPaths {
    if paths.is_empty() {
        return Vec::new();
    }
    let mut offset = PyclipperOffset::new(2.0, tolerance * _NM);
    let _ = offset.AddPaths(paths, JT_ROUND, ET_CLOSEDPOLYGON);
    offset.Execute(delta_mm * _NM).unwrap_or_default()
}

// py: classifier/rest_material.py::_polygons @ f3c09c8e057c
pub fn _polygons(tree: &PyPolyNode) -> Vec<(ClipperPath, ClipperPaths)> {
    let mut out: Vec<(ClipperPath, ClipperPaths)> = Vec::new();

    fn walk(node: &PyPolyNode, out: &mut Vec<(ClipperPath, ClipperPaths)>) {
        for child in &node.Childs {
            if !child.IsHole {
                let holes: ClipperPaths = child.Childs.iter().map(|h| h.Contour.clone()).collect();
                out.push((child.Contour.clone(), holes));
                for hole in &child.Childs {
                    walk(hole, out);
                }
            }
        }
    }

    walk(tree, &mut out);
    out
}

pub struct _Region {
    pub paths: ClipperPaths,
    pub boxes: Vec<[f64; 4]>,
}

impl _Region {
    // py: classifier/rest_material.py::_Region.__init__ @ 4708278355bb
    pub fn __init__(paths: ClipperPaths) -> Self {
        let mut boxes = Vec::with_capacity(paths.len());
        for path in &paths {
            let mut min_x = f64::INFINITY;
            let mut min_y = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut max_y = f64::NEG_INFINITY;
            for &[x, y] in path {
                let xf = x as f64;
                let yf = y as f64;
                if xf < min_x {
                    min_x = xf;
                }
                if yf < min_y {
                    min_y = yf;
                }
                if xf > max_x {
                    max_x = xf;
                }
                if yf > max_y {
                    max_y = yf;
                }
            }
            boxes.push([min_x, min_y, max_x, max_y]);
        }
        Self { paths, boxes }
    }

    // py: classifier/rest_material.py::_Region.near @ 5f2d57a6b8df
    pub fn near(&self, low: [f64; 2], high: [f64; 2]) -> Vec<&ClipperPath> {
        self.boxes
            .iter()
            .enumerate()
            .filter(|(_, b)| b[0] <= high[0] && b[2] >= low[0] && b[1] <= high[1] && b[3] >= low[1])
            .map(|(idx, _)| &self.paths[idx])
            .collect()
    }

    // py: classifier/rest_material.py::_Region.inside @ ea47aa144916
    pub fn inside(point: [i64; 2], paths: &[&ClipperPath]) -> bool {
        let mut count: i32 = 0;
        for path in paths {
            let where_res = PointInPolygon(point, path);
            if where_res == -1 {
                return true;
            }
            count += where_res;
        }
        count % 2 != 0
    }
}

// py: classifier/rest_material.py::_runs @ 4b6d8f308783
pub fn _runs(labels: &[bool]) -> usize {
    if labels.iter().all(|&b| b) {
        return 1;
    }
    let n = labels.len();
    let mut count = 0;
    for index in 0..n {
        if labels[index] && !labels[(index + n - 1) % n] {
            count += 1;
        }
    }
    count
}

// py: classifier/rest_material.py::_corner_only @ e0658b13fed3
pub fn _corner_only(
    outer: &ClipperPath,
    inner: &ClipperPaths,
    arcs: &_Region,
    corners: &[[f64; 2]],
    grow: f64,
) -> bool {
    if !inner.is_empty() {
        return false;
    }
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &[x, y] in outer {
        let xf = x as f64;
        let yf = y as f64;
        min_x = min_x.min(xf);
        min_y = min_y.min(yf);
        max_x = max_x.max(xf);
        max_y = max_y.max(yf);
    }
    let pad = grow * _NM;
    let low = [min_x - pad, min_y - pad];
    let high = [max_x + pad, max_y + pad];
    let paths = arcs.near(low, high);
    let on_arc: Vec<bool> = outer
        .iter()
        .map(|&[x, y]| _Region::inside([x, y], &paths))
        .collect();
    let inv_arc: Vec<bool> = on_arc.iter().map(|&b| !b).collect();
    if !on_arc.iter().any(|&b| b)
        || on_arc.iter().all(|&b| b)
        || _runs(&on_arc) != 1
        || _runs(&inv_arc) != 1
    {
        return false;
    }
    if corners.is_empty() {
        return true;
    }
    let near: Vec<[f64; 2]> = corners
        .iter()
        .copied()
        .filter(|c| c[0] >= low[0] && c[1] >= low[1] && c[0] <= high[0] && c[1] <= high[1])
        .collect();
    let grown = _offset(&vec![outer.clone()], grow, grow / 4.0);
    let grown_refs: Vec<&ClipperPath> = grown.iter().collect();
    let count = near
        .iter()
        .filter(|c| _Region::inside([c[0] as i64, c[1] as i64], &grown_refs))
        .count();
    count <= 1
}

// py: classifier/rest_material.py::_inscribed_radius @ 907c7b59362a
pub fn _inscribed_radius(rings_mm: &[Vec<[f64; 2]>]) -> (f64, (f64, f64)) {
    let mut a_list: Vec<[f64; 2]> = Vec::new();
    let mut e_list: Vec<[f64; 2]> = Vec::new();
    let mut len_list: Vec<f64> = Vec::new();
    for ring in rings_mm {
        let n = ring.len();
        for i in 0..n {
            let p0 = ring[i];
            let p1 = ring[(i + 1) % n];
            let e = [p1[0] - p0[0], p1[1] - p0[1]];
            let l2 = (e[0] * e[0] + e[1] * e[1]).max(1e-300);
            a_list.push(p0);
            e_list.push(e);
            len_list.push(l2);
        }
    }
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for &[x, y] in &rings_mm[0] {
        low[0] = low[0].min(x);
        low[1] = low[1].min(y);
        high[0] = high[0].max(x);
        high[1] = high[1].max(y);
    }
    let mut cell = (high[0] - low[0]).max(high[1] - low[1]) / 24.0;
    if cell <= 0.0 {
        return (0.0, (low[0], low[1]));
    }

    let measure_one = |px: f64, py: f64| -> f64 {
        let mut crossings: usize = 0;
        let mut min_dist = f64::INFINITY;
        for i in 0..a_list.len() {
            let a = a_list[i];
            let e = e_list[i];
            let ay0 = a[1];
            let ay1 = a[1] + e[1];
            if (ay0 > py) != (ay1 > py) {
                let denom = if e[1] == 0.0 { 1e-300 } else { e[1] };
                if px < e[0] * (py - ay0) / denom + a[0] {
                    crossings += 1;
                }
            }
            let t = (((px - a[0]) * e[0] + (py - a[1]) * e[1]) / len_list[i]).clamp(0.0, 1.0);
            let d = sc_np::np_hypot_scalar(px - a[0] - t * e[0], py - a[1] - t * e[1]);
            if d < min_dist {
                min_dist = d;
            }
        }
        if crossings % 2 == 1 {
            min_dist
        } else {
            -1.0
        }
    };

    let cx = ((high[0] - low[0]) / cell) as usize + 1;
    let cy = ((high[1] - low[1]) / cell) as usize + 1;
    let mut candidates: Vec<[f64; 2]> = Vec::with_capacity(cx * cy);
    for ix in 0..cx {
        for iy in 0..cy {
            candidates.push([
                low[0] + (ix as f64 + 0.5) * cell,
                low[1] + (iy as f64 + 0.5) * cell,
            ]);
        }
    }
    let mut best: Option<[f64; 2]> = None;
    let mut best_distance: f64 = -1.0;
    for _ in 0..8 {
        let mut best_idx = 0usize;
        let mut best_val = f64::NEG_INFINITY;
        for (idx, &[px, py]) in candidates.iter().enumerate() {
            let d = measure_one(px, py);
            if d > best_val {
                best_val = d;
                best_idx = idx;
            }
        }
        if best_val > best_distance {
            best = Some(candidates[best_idx]);
            best_distance = best_val;
        }
        let Some(b) = best else {
            return (0.0, (low[0], low[1]));
        };
        cell /= 3.0;
        let mut next = Vec::with_capacity(49);
        for ox in -3..=3 {
            for oy in -3..=3 {
                next.push([b[0] + (ox as f64) * cell, b[1] + (oy as f64) * cell]);
            }
        }
        candidates = next;
    }
    let b = best.unwrap_or(low);
    (best_distance.max(0.0), (b[0], b[1]))
}

// py: classifier/rest_material.py::_segments @ b4579e3873f8
pub fn _segments(level: &JsonMap<String, Value>) -> (Vec<[f64; 2]>, Vec<i64>) {
    let mut mids: Vec<[f64; 2]> = Vec::new();
    let mut faces: Vec<i64> = Vec::new();
    let materials = level.get("material").and_then(|v| v.as_array());
    let mat_faces = level.get("material_faces").and_then(|v| v.as_array());
    if let (Some(mats), Some(mfs)) = (materials, mat_faces) {
        for (path_val, owners_val) in mats.iter().zip(mfs.iter()) {
            let Some(path_arr) = path_val.as_array() else {
                continue;
            };
            let Some(owners_arr) = owners_val.as_array() else {
                continue;
            };
            let mut pts: Vec<[f64; 2]> = Vec::with_capacity(path_arr.len() / 2);
            let mut i = 0;
            while i + 1 < path_arr.len() {
                let x = path_arr[i].as_f64().unwrap_or(0.0) * (_CLIP as f64);
                let y = path_arr[i + 1].as_f64().unwrap_or(0.0) * (_CLIP as f64);
                pts.push([x, y]);
                i += 2;
            }
            let n = pts.len();
            for j in 0..n {
                let p0 = pts[j];
                let p1 = pts[(j + 1) % n];
                mids.push([(p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0]);
            }
            for ov in owners_arr {
                faces.push(ov.as_i64().unwrap_or(0));
            }
        }
    }
    (mids, faces)
}

fn parse_encoded_paths(val: Option<&Value>) -> Vec<Vec<i64>> {
    val.and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    p.as_array()
                        .map(|nums| nums.iter().filter_map(|n| n.as_i64()).collect())
                })
                .collect()
        })
        .unwrap_or_default()
}

// py: classifier/rest_material.py::rest_places @ d3a2d23de443
pub fn rest_places(level: &JsonMap<String, Value>, radius: f64) -> Vec<JsonMap<String, Value>> {
    let tolerance = level
        .get("tolerance_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(1e-3);
    let grow = 2.0 * tolerance;
    let raw_material = parse_encoded_paths(level.get("material"));
    let raw_floor = parse_encoded_paths(level.get("floor"));
    let material = _clip_paths(&raw_material);
    let floor = _clip_paths(&raw_floor);

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for path in &raw_floor {
        let mut i = 0;
        while i + 1 < path.len() {
            let x = (path[i] as f64) / (UNIT as f64);
            let y = (path[i + 1] as f64) / (UNIT as f64);
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            i += 2;
        }
    }
    if !min_x.is_finite() {
        return Vec::new();
    }
    let low = [min_x - 3.0 * radius, min_y - 3.0 * radius];
    let high = [max_x + 3.0 * radius, max_y + 3.0 * radius];
    let box_paths: ClipperPaths = vec![vec![
        [
            py_round0(low[0] * _NM).unwrap_or(0),
            py_round0(low[1] * _NM).unwrap_or(0),
        ],
        [
            py_round0(high[0] * _NM).unwrap_or(0),
            py_round0(low[1] * _NM).unwrap_or(0),
        ],
        [
            py_round0(high[0] * _NM).unwrap_or(0),
            py_round0(high[1] * _NM).unwrap_or(0),
        ],
        [
            py_round0(low[0] * _NM).unwrap_or(0),
            py_round0(high[1] * _NM).unwrap_or(0),
        ],
    ]];
    let mat_union = match _op(&material, &Vec::new(), CT_UNION, false) {
        ClipOutput::Paths(p) => p,
        _ => Vec::new(),
    };
    let empty = match _op(&box_paths, &mat_union, CT_DIFFERENCE, false) {
        ClipOutput::Paths(p) => p,
        _ => Vec::new(),
    };
    let swept = _offset(&_offset(&empty, -radius, tolerance), radius, tolerance);
    let empty_minus_swept = match _op(&empty, &swept, CT_DIFFERENCE, false) {
        ClipOutput::Paths(p) => p,
        _ => Vec::new(),
    };
    let rest_raw = match _op(&empty_minus_swept, &floor, CT_INTERSECTION, false) {
        ClipOutput::Paths(p) => p,
        _ => Vec::new(),
    };
    let rest_opened = _offset(&_offset(&rest_raw, -grow, tolerance), grow, tolerance);
    let rest_tree = match _op(&rest_opened, &rest_raw, CT_INTERSECTION, true) {
        ClipOutput::Tree(t) => t,
        _ => None,
    };
    let pieces = rest_tree.as_ref().map(_polygons).unwrap_or_default();
    if pieces.is_empty() {
        return Vec::new();
    }
    let arcs = _Region::__init__(_offset(&swept, grow, tolerance));
    let corners: Vec<[f64; 2]> = level
        .get("corners")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    Some([a.first()?.as_f64()? * _NM, a.get(1)?.as_f64()? * _NM])
                })
                .collect()
        })
        .unwrap_or_default();
    let (mids, mid_faces) = _segments(level);
    let holes: BTreeSet<i64> = level
        .get("hole_face_ids")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(|v| v.as_i64()).collect())
        .unwrap_or_default();
    let mut heights: IndexMap<i64, f64> = IndexMap::new();
    if let Some(wh) = level.get("wall_heights").and_then(|v| v.as_object()) {
        for (face_str, val) in wh {
            if let (Ok(fid), Some(h)) = (face_str.parse::<i64>(), val.as_f64()) {
                heights.insert(fid, h);
            }
        }
    }

    let mut places: Vec<JsonMap<String, Value>> = Vec::new();
    for (outer, inner) in pieces {
        if _corner_only(&outer, &inner, &arcs, &corners, grow) {
            continue;
        }
        let mut rings: ClipperPaths = Vec::with_capacity(1 + inner.len());
        rings.push(outer.clone());
        rings.extend(inner.iter().cloned());
        let rings_mm: Vec<Vec<[f64; 2]>> = rings
            .iter()
            .map(|r| {
                r.iter()
                    .map(|&[x, y]| [(x as f64) / _NM, (y as f64) / _NM])
                    .collect()
            })
            .collect();
        let grown = _offset(&rings, grow, tolerance);
        let grown_refs: Vec<&ClipperPath> = grown.iter().collect();
        let mut rmin_x = f64::INFINITY;
        let mut rmin_y = f64::INFINITY;
        let mut rmax_x = f64::NEG_INFINITY;
        let mut rmax_y = f64::NEG_INFINITY;
        for &[x, y] in &outer {
            let xf = x as f64;
            let yf = y as f64;
            rmin_x = rmin_x.min(xf);
            rmin_y = rmin_y.min(yf);
            rmax_x = rmax_x.max(xf);
            rmax_y = rmax_y.max(yf);
        }
        let margin = 2.0 * grow * _NM;
        let mut faces: BTreeSet<i64> = BTreeSet::new();
        for (idx, &[mx, my]) in mids.iter().enumerate() {
            if mx >= rmin_x - margin
                && my >= rmin_y - margin
                && mx <= rmax_x + margin
                && my <= rmax_y + margin
                && _Region::inside([mx as i64, my as i64], &grown_refs)
            {
                faces.insert(mid_faces[idx]);
            }
        }
        if faces.is_empty() || faces.is_subset(&holes) {
            continue;
        }
        let hole_area = py_sum_f64(inner.iter().map(|h| clipper_area(h).abs()), 0.0);
        let area = (clipper_area(&outer).abs() - hole_area) / (_NM * _NM);
        let (inscribed, centre) = _inscribed_radius(&rings_mm);
        let depth = faces
            .iter()
            .map(|f| heights.get(f).copied().unwrap_or(0.0))
            .reduce(f64::min)
            .unwrap_or(0.0);
        // Python: sum(np.linalg.norm(np.diff(ring + ring[:1]), axis=1).sum() for ring in rings_mm):
        // each edge is sqrt(dx*dx + dy*dy) (not hypot), each ring a NumPy pairwise sum, the rings a Python sum.
        let mut cut_len = 0.0_f64;
        for r in &rings_mm {
            let n = r.len();
            let mut edge_lens: Vec<f64> = Vec::with_capacity(n);
            for i in 0..n {
                let a = r[i];
                let b = r[(i + 1) % n];
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                edge_lens.push((dx * dx + dy * dy).sqrt());
            }
            cut_len += sc_np::np_sum(&edge_lens);
        }
        let wall_face_ids: Vec<i64> = faces.into_iter().collect();
        let mut place = JsonMap::new();
        place.insert("area_mm2".to_string(), serde_json::json!(py_round(area, 4)));
        place.insert(
            "width_mm".to_string(),
            serde_json::json!(py_round(2.0 * inscribed, 4)),
        );
        place.insert(
            "depth_mm".to_string(),
            serde_json::json!(py_round(depth, 4)),
        );
        place.insert(
            "wall_face_ids".to_string(),
            serde_json::json!(wall_face_ids),
        );
        place.insert(
            "centre_2d".to_string(),
            serde_json::json!([py_round(centre.0, 4), py_round(centre.1, 4)]),
        );
        place.insert(
            "cut_length_mm".to_string(),
            serde_json::json!(py_round(cut_len, 4)),
        );
        places.push(place);
    }
    places
}
