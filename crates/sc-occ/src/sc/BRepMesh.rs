//! Pure-Rust `OCC.Core.BRepMesh` (`BRepMesh_IncrementalMesh`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{v3_dot, v3_norm, v3_sub};
use crate::sc::Geom::Geom_Surface;
use crate::sc::GeomAPI::project_point_on_geom_surface;
use crate::sc::TopoDS::{FaceTriangulation, ShapeBody, TopoDS_Shape};
use solidcore::eval::CurveEval;
use solidcore_record::brep::{Brep, Curve, Loop, Surface};
use solidcore_tess::MeshTolerance;
use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

pub struct BRepMesh_IncrementalMesh {
    shape: TopoDS_Shape,
    lin_defl: f64,
    is_rel: bool,
    ang_defl: f64,
    done: bool,
}

impl BRepMesh_IncrementalMesh {
    pub fn new(
        shape: &TopoDS_Shape,
        lin_defl: f64,
        is_rel: bool,
        ang_defl: f64,
        _in_parallel: bool,
    ) -> OccResult<Self> {
        let mut mesher = Self {
            shape: shape.clone(),
            lin_defl,
            is_rel,
            ang_defl,
            done: false,
        };
        // In OCCT, BRepMesh_IncrementalMesh(shape, defl, ...) performs tessellation in its constructor.
        mesher.Perform()?;
        Ok(mesher)
    }

    pub fn Perform(&mut self) -> OccResult<()> {
        let mut bodies = Vec::new();
        self.shape.collect_bodies(&mut bodies);
        let mut seen = HashMap::<u64, Arc<ShapeBody>>::new();
        for (body, _) in bodies {
            seen.entry(body.body_id).or_insert(body);
        }
        for body in seen.into_values() {
            tessellate_body(&body, self.lin_defl, self.is_rel, self.ang_defl)?;
        }
        self.done = true;
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }
}

pub(crate) fn build_face_uv_nodes(
    brep: &Brep,
    face_idx: usize,
    nodes: &[[f64; 3]],
) -> Vec<[f64; 2]> {
    let Some(f) = brep.faces.get(face_idx) else {
        return Vec::new();
    };
    // Match `BRepAdaptor_Surface::new_with_restriction`: analytic surfaces evaluate via OCCT's
    // analytic formulas on `f.surface`, whereas procedural/NURBS surfaces (`PlacedRevolution`,
    // `Spline`, `RationalSpline`, `Blend`, `Sweep`) evaluate on `f.nurbs` (when present) over
    // `f.domain`. Projecting mesh nodes onto the same parameterization prevents UV/normal drift
    // (d2o#2331: `PlacedRevolution` in radians vs 4-span `RationalSpline` NURBS over [0, 4]).
    let is_analytic = matches!(
        f.surface,
        Surface::Plane { .. }
            | Surface::PlaneThrough { .. }
            | Surface::Cylinder { .. }
            | Surface::Cone { .. }
            | Surface::Sphere { .. }
            | Surface::BallPatch { .. }
            | Surface::Torus { .. }
    );
    let proj_surface = if is_analytic {
        f.surface.clone()
    } else {
        f.nurbs.clone().unwrap_or_else(|| f.surface.clone())
    };
    let surf = Geom_Surface::from_record(proj_surface, f.domain, None);
    let mut uvs = Vec::with_capacity(nodes.len());
    for &np in nodes {
        if let Some((u, v, _, _)) = project_point_on_geom_surface(np, &surf) {
            uvs.push([u, v]);
        } else {
            return Vec::new();
        }
    }
    uvs
}

pub(crate) fn build_face_edge_polygons_for_brep(
    brep: &Brep,
    face_idx: usize,
    nodes: &[[f64; 3]],
    chord: f64,
) -> HashMap<usize, Vec<usize>> {
    let mut polygons = HashMap::new();
    let Some(face) = brep.faces.get(face_idx) else {
        return polygons;
    };
    if nodes.is_empty() {
        return polygons;
    }
    let edge_tol = (chord * 0.5).max(1e-4);
    let endpoint_tol = (chord * 2.0).max(1e-3);

    for lp in &face.loops {
        let Loop::Edges { edges } = lp else {
            continue;
        };
        for oe in edges {
            let edge_idx = oe.edge as usize;
            if polygons.contains_key(&edge_idx) {
                continue;
            }
            let Some(edge) = brep.edges.get(edge_idx) else {
                continue;
            };
            let v0_pt = brep
                .vertices
                .get(edge.vertices[0] as usize)
                .map(|v| v.point);
            let v1_pt = brep
                .vertices
                .get(edge.vertices[1] as usize)
                .map(|v| v.point);

            let mut hits: Vec<(f64, usize)> = Vec::new();
            match &edge.curve {
                Curve::Line { start, end } => {
                    let [t0, t1] = edge.interval;
                    let dir = v3_sub(*end, *start);
                    let p0 = v0_pt.unwrap_or([
                        start[0] + dir[0] * t0,
                        start[1] + dir[1] * t0,
                        start[2] + dir[2] * t0,
                    ]);
                    let p1 = v1_pt.unwrap_or([
                        start[0] + dir[0] * t1,
                        start[1] + dir[1] * t1,
                        start[2] + dir[2] * t1,
                    ]);
                    let seg = v3_sub(p1, p0);
                    let len2 = v3_dot(seg, seg);
                    if len2 > 1e-24 {
                        for (ni, &np) in nodes.iter().enumerate() {
                            let rel = v3_sub(np, p0);
                            let s = v3_dot(rel, seg) / len2;
                            if (-1e-4..=1.0 + 1e-4).contains(&s) {
                                let sc = s.clamp(0.0, 1.0);
                                let proj = [
                                    p0[0] + seg[0] * sc,
                                    p0[1] + seg[1] * sc,
                                    p0[2] + seg[2] * sc,
                                ];
                                if v3_norm(v3_sub(np, proj)) <= edge_tol {
                                    hits.push((sc, ni));
                                }
                            }
                        }
                    }
                }
                _ => {
                    let [t0, t1] = edge.interval;
                    if let Ok(kc) = solidcore_convert::curve(edge.parameters()) {
                        if let Ok(ev) = CurveEval::new(&kc) {
                            let samples = 32usize;
                            let mut curve_pts: Vec<(f64, [f64; 3])> =
                                Vec::with_capacity(samples + 1);
                            for k in 0..=samples {
                                let t = t0 + (t1 - t0) * (k as f64 / samples as f64);
                                if let Some(p) = ev.point(t) {
                                    curve_pts.push((t, [p.x, p.y, p.z]));
                                }
                            }
                            if curve_pts.len() >= 2 {
                                for (ni, &np) in nodes.iter().enumerate() {
                                    let mut best_d = f64::INFINITY;
                                    let mut best_t = t0;
                                    for w in curve_pts.windows(2) {
                                        let (ta, pa) = w[0];
                                        let (tb, pb) = w[1];
                                        let seg = v3_sub(pb, pa);
                                        let len2 = v3_dot(seg, seg);
                                        let s = if len2 > 1e-24 {
                                            (v3_dot(v3_sub(np, pa), seg) / len2).clamp(0.0, 1.0)
                                        } else {
                                            0.0
                                        };
                                        let proj = [
                                            pa[0] + seg[0] * s,
                                            pa[1] + seg[1] * s,
                                            pa[2] + seg[2] * s,
                                        ];
                                        let d = v3_norm(v3_sub(np, proj));
                                        if d < best_d {
                                            best_d = d;
                                            best_t = ta + (tb - ta) * s;
                                        }
                                    }
                                    if best_d <= edge_tol {
                                        hits.push((best_t, ni));
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Ensure endpoints are present when vertices exist on the face mesh.
            if hits.len() < 2 {
                let nearest = |pt: [f64; 3]| -> Option<usize> {
                    let mut best = None;
                    let mut best_d = endpoint_tol;
                    for (ni, &np) in nodes.iter().enumerate() {
                        let d = v3_norm(v3_sub(np, pt));
                        if d <= best_d {
                            best_d = d;
                            best = Some(ni);
                        }
                    }
                    best
                };
                if let (Some(p0), Some(p1)) = (v0_pt, v1_pt) {
                    if let (Some(i0), Some(i1)) = (nearest(p0), nearest(p1)) {
                        if i0 != i1 {
                            hits.push((0.0, i0));
                            hits.push((1.0, i1));
                        }
                    }
                }
            }

            hits.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
            let mut poly: Vec<usize> = Vec::with_capacity(hits.len());
            for (_, ni) in hits {
                if poly.last().copied() != Some(ni) {
                    poly.push(ni);
                }
            }
            if poly.len() >= 2 {
                polygons.insert(edge_idx, poly);
            }
        }
    }
    polygons
}

pub(crate) fn tessellate_body(
    body: &ShapeBody,
    lin_defl: f64,
    is_rel: bool,
    ang_defl: f64,
) -> OccResult<()> {
    let size = body
        .body_and_order()
        .ok()
        .and_then(|(b, _)| b.bounds().ok())
        .map_or(100.0, |(min, max)| {
            let dx = max[0] - min[0];
            let dy = max[1] - min[1];
            let dz = max[2] - min[2];
            (dx * dx + dy * dy + dz * dz).sqrt().max(1.0)
        });
    let chord = if lin_defl.is_finite() && lin_defl > 0.0 {
        if is_rel {
            (lin_defl * size).max(1e-4)
        } else {
            lin_defl.max(1e-4)
        }
    } else {
        (size * 0.005).clamp(0.01, 0.5)
    };
    let angle = if ang_defl.is_finite() && ang_defl > 0.0 {
        Some(ang_defl)
    } else {
        Some(0.5)
    };
    let tol = MeshTolerance { chord, angle };
    let (plan, _stats) = solidcore_tess::plan(&body.brep, &tol, size)
        .map_err(|e| OccError::Runtime(format!("BRepMesh_IncrementalMesh plan: {e}")))?;
    let (mesh, _refused) = plan.evaluate();

    let n_faces = body.brep.faces.len();
    let mut per_face_tris: Vec<Vec<[u32; 3]>> = vec![Vec::new(); n_faces];
    for (tri, fid) in mesh.triangles.iter().zip(mesh.tri_face.iter()) {
        if let Some(slot) = per_face_tris.get_mut(*fid as usize) {
            slot.push(*tri);
        }
    }

    let mut face_meshes: Vec<Option<Arc<FaceTriangulation>>> = Vec::with_capacity(n_faces);
    for (face_idx, tris) in per_face_tris.into_iter().enumerate() {
        if tris.is_empty() {
            face_meshes.push(None);
            continue;
        }
        let mut remap = HashMap::<u32, usize>::new();
        let mut nodes = Vec::new();
        let mut local_tris = Vec::with_capacity(tris.len());
        for [a, b, c] in tris {
            let mut map_v = |g: u32| -> usize {
                *remap.entry(g).or_insert_with(|| {
                    let idx = nodes.len();
                    let p = mesh.positions[g as usize];
                    nodes.push([p.x, p.y, p.z]);
                    idx
                })
            };
            let la = map_v(a);
            let lb = map_v(b);
            let lc = map_v(c);
            local_tris.push([la, lb, lc]);
        }

        face_meshes.push(Some(Arc::new(FaceTriangulation {
            nodes,
            triangles: local_tris,
            deflection: chord,
            brep_face: Some((Arc::clone(&body.brep), face_idx)),
            uv_nodes: OnceLock::new(),
            edge_polygons: OnceLock::new(),
        })));
    }

    let mut guard = body.face_meshes.lock().unwrap_or_else(|e| e.into_inner());
    *guard = Some(face_meshes);
    Ok(())
}
