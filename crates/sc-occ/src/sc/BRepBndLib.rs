//! Pure-Rust SolidCore implementation of `OCC.Core.BRepBndLib` (`brepbndlib`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Trsf, v3_add, v3_scale, v3_sub};
use crate::sc::Bnd::Bnd_Box;
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Shape};
use solidcore::eval::{CurveEval, SurfaceEval};
use solidcore::query::api_queries::face_bounding_box;
use solidcore::Kernel;
use solidcore_record::brep::{Curve, Loop, Surface};

pub struct brepbndlib;

impl brepbndlib {
    pub fn Add(shape: &TopoDS_Shape, b: &mut Bnd_Box) -> OccResult<()> {
        Self::Add_with(shape, b, true)
    }

    pub fn Add_with(
        shape: &TopoDS_Shape,
        b: &mut Bnd_Box,
        _use_triangulation: bool,
    ) -> OccResult<()> {
        add_shape_bounds(shape, &TopLoc_Location::new(), b, false, false)
    }

    pub fn AddOptimal(shape: &TopoDS_Shape, b: &mut Bnd_Box) -> OccResult<()> {
        Self::AddOptimal_with(shape, b, true, false)
    }

    pub fn AddOptimal_with(
        shape: &TopoDS_Shape,
        b: &mut Bnd_Box,
        _use_triangulation: bool,
        use_shape_tol: bool,
    ) -> OccResult<()> {
        add_shape_bounds(shape, &TopLoc_Location::new(), b, true, use_shape_tol)
    }

    pub fn AddClose(shape: &TopoDS_Shape, b: &mut Bnd_Box) -> OccResult<()> {
        add_shape_bounds(shape, &TopLoc_Location::new(), b, true, false)
    }
}

fn add_shape_bounds(
    shape: &TopoDS_Shape,
    parent_loc: &TopLoc_Location,
    b: &mut Bnd_Box,
    optimal: bool,
    use_shape_tol: bool,
) -> OccResult<()> {
    let loc = parent_loc.Multiplied(&shape.location);
    let trsf = loc.Transformation();
    let is_id = loc.IsIdentity();

    match &shape.kind {
        ShapeKind::Null => Ok(()),
        ShapeKind::Compound { children, .. } => {
            for ch in children {
                add_shape_bounds(ch, &loc, b, optimal, use_shape_tol)?;
            }
            Ok(())
        }
        ShapeKind::CompSolid { solids, .. } => {
            for s in solids {
                add_shape_bounds(s, &loc, b, optimal, use_shape_tol)?;
            }
            Ok(())
        }
        ShapeKind::Solid { body, region_idx } => {
            add_body_region_bounds(body, Some(*region_idx), None, &trsf, is_id, b, optimal, use_shape_tol)
        }
        ShapeKind::Shell { body, shell_idx } => {
            add_body_region_bounds(body, None, Some(*shell_idx), &trsf, is_id, b, optimal, use_shape_tol)
        }
        ShapeKind::Face { body, face_idx } => {
            add_body_face_bounds(body, *face_idx, &trsf, is_id, b, optimal, use_shape_tol)
        }
        ShapeKind::Wire {
            body,
            face_idx,
            loop_idx,
        } => {
            if let Some(face) = body.brep.faces.get(*face_idx) {
                if let Some(Loop::Edges { edges }) = face.loops.get(*loop_idx) {
                    for oe in edges {
                        add_body_edge_bounds(body, oe.edge as usize, &trsf, is_id, b, use_shape_tol);
                    }
                }
            }
            Ok(())
        }
        ShapeKind::Edge { body, edge_idx } => {
            add_body_edge_bounds(body, *edge_idx, &trsf, is_id, b, use_shape_tol);
            Ok(())
        }
        ShapeKind::Vertex { body, vertex_idx } => {
            if let Some(v) = body.brep.vertices.get(*vertex_idx) {
                let pt = if is_id { v.point } else { trsf.apply_point(v.point) };
                b.add_xyz(pt);
                if use_shape_tol && v.tolerance > 0.0 {
                    b.Enlarge(v.tolerance);
                }
            }
            Ok(())
        }
        ShapeKind::StandaloneShell { faces, .. } => {
            for f in faces {
                add_shape_bounds(f, &loc, b, optimal, use_shape_tol)?;
            }
            Ok(())
        }
        ShapeKind::StandaloneFace(f) => {
            for w in &f.wires {
                add_shape_bounds(w, &loc, b, optimal, use_shape_tol)?;
            }
            if f.wires.is_empty() {
                add_surface_domain_bounds(&f.surface, f.domain, &trsf, is_id, b);
            } else if !is_planar_surface(&f.surface) {
                add_surface_domain_bounds(&f.surface, f.domain, &trsf, is_id, b);
            }
            if use_shape_tol && f.tolerance > 0.0 {
                b.Enlarge(f.tolerance);
            }
            Ok(())
        }
        ShapeKind::StandaloneWire { edges, .. } => {
            for e in edges {
                add_shape_bounds(e, &loc, b, optimal, use_shape_tol)?;
            }
            Ok(())
        }
        ShapeKind::StandaloneEdge(e) => {
            add_curve_bounds(&e.curve, e.interval, &trsf, is_id, b);
            for v in &e.vertices {
                add_shape_bounds(v, &loc, b, optimal, use_shape_tol)?;
            }
            if use_shape_tol && e.tolerance > 0.0 {
                b.Enlarge(e.tolerance);
            }
            Ok(())
        }
        ShapeKind::StandaloneVertex {
            point, tolerance, ..
        } => {
            let pt = if is_id { *point } else { trsf.apply_point(*point) };
            b.add_xyz(pt);
            if use_shape_tol && *tolerance > 0.0 {
                b.Enlarge(*tolerance);
            }
            Ok(())
        }
    }
}

fn is_planar_surface(s: &Surface) -> bool {
    matches!(s, Surface::Plane { .. } | Surface::PlaneThrough { .. })
}

/// True if the 3x3 linear part of `trsf` is a signed permutation matrix (identity, translation,
/// or any 90-degree axis-aligned rotation/reflection), in which case transforming the 8 corners
/// of an exact local AABB produces the exact optimal transformed AABB in O(1).
fn is_axis_aligned_transform(trsf: &gp_Trsf) -> bool {
    for row in 0..3 {
        let mut ones = 0usize;
        for col in 0..3 {
            let a = trsf.m[row][col].abs();
            if (a - 1.0).abs() <= 1e-12 {
                ones += 1;
            } else if a > 1e-12 {
                return false;
            }
        }
        if ones != 1 {
            return false;
        }
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn add_body_region_bounds(
    body: &ShapeBody,
    region_idx: Option<usize>,
    shell_idx: Option<usize>,
    trsf: &gp_Trsf,
    is_id: bool,
    b: &mut Bnd_Box,
    optimal: bool,
    use_shape_tol: bool,
) -> OccResult<()> {
    // Check if the requested solid/shell covers the whole ShapeBody.
    let covers_whole = match (region_idx, shell_idx) {
        (Some(r), None) => {
            let solid_count = body
                .brep
                .regions
                .iter()
                .skip(1)
                .filter(|reg| !reg.void && !reg.shells.is_empty())
                .count();
            solid_count == 1 && body.brep.regions.get(r).is_some()
        }
        (None, Some(_)) => body.brep.shells.len() == 1,
        _ => true,
    };

    if covers_whole {
        if is_id {
            if let Ok((sc_body, _)) = body.body_and_order() {
                if let Ok((lo, hi)) = sc_body.bounds() {
                    b.add_bounds(lo, hi);
                    if use_shape_tol && body.brep.tolerance > 0.0 {
                        b.Enlarge(body.brep.tolerance);
                    }
                    return Ok(());
                }
            }
        } else if optimal && !is_axis_aligned_transform(trsf) {
            if let Ok(sc_body) = body.cloned_body() {
                let mat = trsf.to_solidcore_matrix();
                if sc_body.transform(&mat).is_ok() {
                    if let Ok((lo, hi)) = sc_body.bounds() {
                        b.add_bounds(lo, hi);
                        if use_shape_tol && body.brep.tolerance > 0.0 {
                            b.Enlarge(body.brep.tolerance);
                        }
                        return Ok(());
                    }
                }
            }
        } else {
            // Exact for axis-aligned transforms (translations & 90° rotations) and conservative for non-optimal Add.
            if let Ok((sc_body, _)) = body.body_and_order() {
                if let Ok((lo, hi)) = sc_body.bounds() {
                    add_transformed_aabb(lo, hi, trsf, b);
                    if use_shape_tol && body.brep.tolerance > 0.0 {
                        b.Enlarge(body.brep.tolerance);
                    }
                    return Ok(());
                }
            }
        }
    }

    // Sub-region / sub-shell or fallback: accumulate per face.
    let face_indices = collect_region_or_shell_faces(body, region_idx, shell_idx);
    if !face_indices.is_empty() {
        for fi in face_indices {
            add_body_face_bounds(body, fi, trsf, is_id, b, optimal, use_shape_tol)?;
        }
        return Ok(());
    }

    // Wire-only or vertex-only fallback.
    for ei in 0..body.brep.edges.len() {
        add_body_edge_bounds(body, ei, trsf, is_id, b, use_shape_tol);
    }
    for v in &body.brep.vertices {
        let pt = if is_id { v.point } else { trsf.apply_point(v.point) };
        b.add_xyz(pt);
    }
    if use_shape_tol && body.brep.tolerance > 0.0 {
        b.Enlarge(body.brep.tolerance);
    }
    Ok(())
}

fn collect_region_or_shell_faces(
    body: &ShapeBody,
    region_idx: Option<usize>,
    shell_idx: Option<usize>,
) -> Vec<usize> {
    let mut shell_ids = Vec::new();
    if let Some(r) = region_idx {
        if let Some(reg) = body.brep.regions.get(r) {
            for &s in &reg.shells {
                shell_ids.push(s as usize);
            }
        }
    } else if let Some(s) = shell_idx {
        shell_ids.push(s);
    } else {
        return (0..body.brep.faces.len()).collect();
    }
    let mut faces = Vec::new();
    for s in shell_ids {
        if let Some(solidcore_record::brep::Shell::Faces { faces: sf, .. }) =
            body.brep.shells.get(s)
        {
            for of in sf {
                faces.push(of.face as usize);
            }
        }
    }
    faces
}

fn add_body_face_bounds(
    body: &ShapeBody,
    face_idx: usize,
    trsf: &gp_Trsf,
    is_id: bool,
    b: &mut Bnd_Box,
    optimal: bool,
    use_shape_tol: bool,
) -> OccResult<()> {
    let face = body
        .brep
        .faces
        .get(face_idx)
        .ok_or_else(|| OccError::Runtime(format!("BRepBndLib: face {face_idx} out of range")))?;

    if is_id {
        if let Ok((sc_body, order)) = body.body_and_order() {
            if let Some(&fid) = order.faces.get(face_idx) {
                let kernel = Kernel::default();
                let kb = sc_body.kernel();
                if let Ok(ext) = face_bounding_box(&kernel, &kb, fid, true) {
                    let lo = ext.min();
                    let hi = ext.max();
                    b.add_bounds([lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]);
                    if use_shape_tol && body.brep.tolerance > 0.0 {
                        b.Enlarge(body.brep.tolerance);
                    }
                    return Ok(());
                }
            }
        }
    } else if !optimal {
        // Conservative transformed AABB of exact local face bounds.
        if let Ok((sc_body, order)) = body.body_and_order() {
            if let Some(&fid) = order.faces.get(face_idx) {
                let kernel = Kernel::default();
                let kb = sc_body.kernel();
                if let Ok(ext) = face_bounding_box(&kernel, &kb, fid, true) {
                    let lo = ext.min();
                    let hi = ext.max();
                    add_transformed_aabb([lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z], trsf, b);
                    if use_shape_tol && body.brep.tolerance > 0.0 {
                        b.Enlarge(body.brep.tolerance);
                    }
                    return Ok(());
                }
            }
        }
    } else if is_axis_aligned_transform(trsf) {
        if let Ok((sc_body, order)) = body.body_and_order() {
            if let Some(&fid) = order.faces.get(face_idx) {
                let kernel = Kernel::default();
                let kb = sc_body.kernel();
                if let Ok(ext) = face_bounding_box(&kernel, &kb, fid, true) {
                    let lo = ext.min();
                    let hi = ext.max();
                    add_transformed_aabb([lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z], trsf, b);
                    if use_shape_tol && body.brep.tolerance > 0.0 {
                        b.Enlarge(body.brep.tolerance);
                    }
                    return Ok(());
                }
            }
        }
    }

    // Optimal with rotation (or fallback): sample edges + surface interior + vertices.
    for lp in &face.loops {
        match lp {
            Loop::Edges { edges } => {
                for oe in edges {
                    add_body_edge_bounds(body, oe.edge as usize, trsf, is_id, b, use_shape_tol);
                }
            }
            Loop::Vertex { vertex } => {
                if let Some(v) = body.brep.vertices.get(*vertex as usize) {
                    let pt = if is_id { v.point } else { trsf.apply_point(v.point) };
                    b.add_xyz(pt);
                }
            }
        }
    }
    if !is_planar_surface(&face.surface) {
        add_surface_domain_bounds(face.parameters(), face.domain, trsf, is_id, b);
    }
    if use_shape_tol && body.brep.tolerance > 0.0 {
        b.Enlarge(body.brep.tolerance);
    }
    Ok(())
}

fn add_body_edge_bounds(
    body: &ShapeBody,
    edge_idx: usize,
    trsf: &gp_Trsf,
    is_id: bool,
    b: &mut Bnd_Box,
    use_shape_tol: bool,
) {
    let Some(edge) = body.brep.edges.get(edge_idx) else {
        return;
    };
    add_curve_bounds(edge.parameters(), edge.interval, trsf, is_id, b);
    for &vi in &edge.vertices {
        if let Some(v) = body.brep.vertices.get(vi as usize) {
            let pt = if is_id { v.point } else { trsf.apply_point(v.point) };
            b.add_xyz(pt);
        }
    }
    if use_shape_tol && edge.tolerance > 0.0 {
        b.Enlarge(edge.tolerance);
    }
}

fn add_curve_bounds(
    curve: &Curve,
    interval: [f64; 2],
    trsf: &gp_Trsf,
    is_id: bool,
    b: &mut Bnd_Box,
) {
    let [t0, t1] = interval;
    if !t0.is_finite() || !t1.is_finite() {
        return;
    }
    let pt_fn = |p: [f64; 3]| if is_id { p } else { trsf.apply_point(p) };
    if let Curve::Line { start, end } = curve {
        let dir = v3_sub(*end, *start);
        b.add_xyz(pt_fn(v3_add(*start, v3_scale(dir, t0))));
        b.add_xyz(pt_fn(v3_add(*start, v3_scale(dir, t1))));
        return;
    }
    if let Curve::Circle { frame, radius } = curve {
        // Exact axis extrema for circular arcs along X, Y, Z plus endpoints.
        let c = pt_fn(frame.origin);
        let u = if is_id { frame.x_axis } else { trsf.apply_vec(frame.x_axis) };
        let v = if is_id { frame.y_axis } else { trsf.apply_vec(frame.y_axis) };
        let r = *radius;
        let eval_ang = |theta: f64| -> [f64; 3] {
            v3_add(c, v3_add(v3_scale(u, r * theta.cos()), v3_scale(v, r * theta.sin())))
        };
        let (lo, hi) = (t0.min(t1), t0.max(t1));
        b.add_xyz(eval_ang(lo));
        b.add_xyz(eval_ang(hi));
        // Critical angles where d/dtheta (u_i cos + v_i sin) = 0 => tan(theta) = v_i / u_i
        for axis in 0..3 {
            let base = v[axis].atan2(u[axis]);
            for k in -2..=3 {
                let cand = base + (k as f64) * std::f64::consts::PI;
                if cand >= lo && cand <= hi {
                    b.add_xyz(eval_ang(cand));
                }
            }
        }
        return;
    }
    if let Ok(kc) = solidcore_convert::curve(curve) {
        if let Ok(eval) = CurveEval::new(&kc) {
            let n = 32usize;
            for i in 0..=n {
                let t = t0 + (t1 - t0) * (i as f64 / n as f64);
                if let Some(p) = eval.point(t) {
                    b.add_xyz(pt_fn([p.x, p.y, p.z]));
                }
            }
        }
    }
}

fn add_surface_domain_bounds(
    surface: &Surface,
    domain: [[f64; 2]; 2],
    trsf: &gp_Trsf,
    is_id: bool,
    b: &mut Bnd_Box,
) {
    let [[u0, u1], [v0, v1]] = domain;
    if !u0.is_finite() || !u1.is_finite() || !v0.is_finite() || !v1.is_finite() {
        return;
    }
    if (u1 - u0).abs() > 1e50 || (v1 - v0).abs() > 1e50 {
        return;
    }
    let pt_fn = |p: [f64; 3]| if is_id { p } else { trsf.apply_point(p) };
    if let Ok(ks) = solidcore_convert::surface(surface) {
        if let Ok(eval) = SurfaceEval::new(&ks) {
            let nu = 12usize;
            let nv = 12usize;
            for iu in 0..=nu {
                let u = u0 + (u1 - u0) * (iu as f64 / nu as f64);
                for iv in 0..=nv {
                    let v = v0 + (v1 - v0) * (iv as f64 / nv as f64);
                    if let Some(p) = eval.point([u, v]) {
                        b.add_xyz(pt_fn([p.x, p.y, p.z]));
                    }
                }
            }
        }
    }
}

fn add_transformed_aabb(lo: [f64; 3], hi: [f64; 3], trsf: &gp_Trsf, b: &mut Bnd_Box) {
    for &x in &[lo[0], hi[0]] {
        for &y in &[lo[1], hi[1]] {
            for &z in &[lo[2], hi[2]] {
                b.add_xyz(trsf.apply_point([x, y, z]));
            }
        }
    }
}

fn is_pure_translation(t: &gp_Trsf) -> bool {
    let m = &t.m;
    (m[0][0] - 1.0).abs() <= 1e-12
        && m[0][1].abs() <= 1e-12
        && m[0][2].abs() <= 1e-12
        && m[1][0].abs() <= 1e-12
        && (m[1][1] - 1.0).abs() <= 1e-12
        && m[1][2].abs() <= 1e-12
        && m[2][0].abs() <= 1e-12
        && m[2][1].abs() <= 1e-12
        && (m[2][2] - 1.0).abs() <= 1e-12
}
