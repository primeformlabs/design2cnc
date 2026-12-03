//! Pure-Rust SolidCore implementation of `OCC.Core.BRepExtrema` (`BRepExtrema_DistShapeShape`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, v3_norm, v3_sub};
use crate::sc::TopAbs::{TopAbs_EDGE, TopAbs_VERTEX};
use crate::sc::TopExp::topexp;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Shape};
use solidcore::eval::CurveEval;
use solidcore_ops::measure::PointClass;
use std::sync::Arc;

pub struct BRepExtrema_DistShapeShape {
    s1: Option<TopoDS_Shape>,
    s2: Option<TopoDS_Shape>,
    multi_thread: bool,
    done: bool,
    value: f64,
    solutions: Vec<([f64; 3], [f64; 3])>,
}

impl Default for BRepExtrema_DistShapeShape {
    fn default() -> Self {
        Self::empty()
    }
}

impl BRepExtrema_DistShapeShape {
    pub fn empty() -> Self {
        Self {
            s1: None,
            s2: None,
            multi_thread: false,
            done: false,
            value: f64::INFINITY,
            solutions: Vec::new(),
        }
    }

    pub fn new(s1: &TopoDS_Shape, s2: &TopoDS_Shape) -> OccResult<Self> {
        let mut d = Self::empty();
        d.LoadS1(s1);
        d.LoadS2(s2);
        d.Perform()?;
        Ok(d)
    }

    pub fn LoadS1(&mut self, s: &TopoDS_Shape) {
        self.s1 = Some(s.clone());
        self.done = false;
    }

    pub fn LoadS2(&mut self, s: &TopoDS_Shape) {
        self.s2 = Some(s.clone());
        self.done = false;
    }

    pub fn SetMultiThread(&mut self, v: bool) {
        self.multi_thread = v;
    }

    pub fn Perform(&mut self) -> OccResult<bool> {
        self.done = false;
        self.value = f64::INFINITY;
        self.solutions.clear();
        let (Some(s1), Some(s2)) = (&self.s1, &self.s2) else {
            return Err(OccError::Runtime(
                "BRepExtrema_DistShapeShape::Perform: missing operand".into(),
            ));
        };
        if s1.IsNull() || s2.IsNull() {
            return Ok(false);
        }

        if let Some((dist, p1, p2)) = compute_min_distance(s1, s2)? {
            self.done = true;
            self.value = dist;
            self.solutions.push((p1, p2));
            Ok(true)
        } else {
            Ok(false)
        }
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn Value(&self) -> OccResult<f64> {
        if !self.done {
            return Err(OccError::Runtime(
                "BRepExtrema_DistShapeShape::Value: not done".into(),
            ));
        }
        Ok(self.value)
    }

    pub fn NbSolution(&self) -> i32 {
        self.solutions.len() as i32
    }

    pub fn PointOnShape1(&self, idx: i32) -> OccResult<gp_Pnt> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!(
                "BRepExtrema_DistShapeShape::PointOnShape1 invalid index {idx}"
            ))
        })?;
        self.solutions
            .get(i)
            .map(|(p1, _)| gp_Pnt::from_array(*p1))
            .ok_or_else(|| {
                OccError::Runtime(format!(
                    "BRepExtrema_DistShapeShape::PointOnShape1 index {idx} out of range"
                ))
            })
    }

    pub fn PointOnShape2(&self, idx: i32) -> OccResult<gp_Pnt> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!(
                "BRepExtrema_DistShapeShape::PointOnShape2 invalid index {idx}"
            ))
        })?;
        self.solutions
            .get(i)
            .map(|(_, p2)| gp_Pnt::from_array(*p2))
            .ok_or_else(|| {
                OccError::Runtime(format!(
                    "BRepExtrema_DistShapeShape::PointOnShape2 index {idx} out of range"
                ))
            })
    }
}

/// Extract a single 3D point if `shape` is a single Vertex.
fn as_single_point(shape: &TopoDS_Shape) -> Option<[f64; 3]> {
    let apply = |p: [f64; 3]| {
        if shape.location.IsIdentity() {
            p
        } else {
            shape.location.Transformation().apply_point(p)
        }
    };
    match &shape.kind {
        ShapeKind::Vertex { body, vertex_idx } => {
            body.brep.vertices.get(*vertex_idx).map(|v| apply(v.point))
        }
        ShapeKind::StandaloneVertex { point, .. } => Some(apply(*point)),
        _ => None,
    }
}

/// Extract `(Arc<ShapeBody>, face_indices, edge_indices)` materialized into world coordinates
/// when a shape is backed by one or more `ShapeBody` instances.
struct BodySelection {
    body: Arc<ShapeBody>,
    faces: Vec<usize>,
    edges: Vec<usize>,
    is_solid: bool,
}

fn extract_selections(shape: &TopoDS_Shape) -> OccResult<Vec<BodySelection>> {
    let mut out = Vec::new();
    match &shape.kind {
        ShapeKind::Solid { body, .. } | ShapeKind::Shell { body, .. } => {
            let mat = if shape.location.IsIdentity() {
                Arc::clone(body)
            } else {
                body.transformed(&shape.location.Transformation())?
            };
            let faces = (0..mat.brep.faces.len()).collect();
            let is_solid = mat.has_closed_solid();
            out.push(BodySelection {
                body: mat,
                faces,
                edges: Vec::new(),
                is_solid,
            });
        }
        ShapeKind::Face { body, face_idx } => {
            if shape.location.IsIdentity() {
                out.push(BodySelection {
                    body: Arc::clone(body),
                    faces: vec![*face_idx],
                    edges: Vec::new(),
                    is_solid: false,
                });
            } else {
                // Transform body; if single face keep index 0, otherwise transform points lazily.
                let mat = body.transformed(&shape.location.Transformation())?;
                let fi = if mat.brep.faces.len() == 1 {
                    0
                } else {
                    (*face_idx).min(mat.brep.faces.len().saturating_sub(1))
                };
                out.push(BodySelection {
                    body: mat,
                    faces: vec![fi],
                    edges: Vec::new(),
                    is_solid: false,
                });
            }
        }
        ShapeKind::Edge { body, edge_idx } => {
            let mat = if shape.location.IsIdentity() {
                Arc::clone(body)
            } else {
                body.transformed(&shape.location.Transformation())?
            };
            let ei = if mat.brep.edges.len() == 1 {
                0
            } else {
                (*edge_idx).min(mat.brep.edges.len().saturating_sub(1))
            };
            out.push(BodySelection {
                body: mat,
                faces: Vec::new(),
                edges: vec![ei],
                is_solid: false,
            });
        }
        ShapeKind::Compound { children, .. } => {
            for ch in children {
                let placed = TopoDS_Shape {
                    kind: ch.kind.clone(),
                    location: shape.location.Multiplied(&ch.location),
                    orientation: ch.orientation,
                };
                out.extend(extract_selections(&placed)?);
            }
        }
        ShapeKind::CompSolid { solids, .. } => {
            for s in solids {
                let placed = TopoDS_Shape {
                    kind: s.kind.clone(),
                    location: shape.location.Multiplied(&s.location),
                    orientation: s.orientation,
                };
                out.extend(extract_selections(&placed)?);
            }
        }
        _ => {}
    }
    Ok(out)
}

fn compute_min_distance(
    s1: &TopoDS_Shape,
    s2: &TopoDS_Shape,
) -> OccResult<Option<(f64, [f64; 3], [f64; 3])>> {
    // Case 1: Vertex to Vertex
    if let (Some(p1), Some(p2)) = (as_single_point(s1), as_single_point(s2)) {
        return Ok(Some((v3_norm(v3_sub(p1, p2)), p1, p2)));
    }
    // Case 2: Vertex to Shape
    if let Some(p1) = as_single_point(s1) {
        if let Some((d, p2)) = point_to_shape_distance(p1, s2)? {
            return Ok(Some((d, p1, p2)));
        }
    }
    if let Some(p2) = as_single_point(s2) {
        if let Some((d, p1)) = point_to_shape_distance(p2, s1)? {
            return Ok(Some((d, p1, p2)));
        }
    }

    // Case 3: SolidCore Body selections
    let sel1 = extract_selections(s1)?;
    let sel2 = extract_selections(s2)?;
    if !sel1.is_empty() && !sel2.is_empty() {
        let mut best: Option<(f64, [f64; 3], [f64; 3])> = None;
        for a in &sel1 {
            for b in &sel2 {
                if let Some(cand) = selection_pair_distance(a, b)? {
                    if best.is_none_or(|cur| cand.0 < cur.0) {
                        best = Some(cand);
                        if cand.0 <= 1e-12 {
                            return Ok(best);
                        }
                    }
                }
            }
        }
        if best.is_some() {
            return Ok(best);
        }
    }

    // Case 4: General sampled fallback for standalone edges/wires/faces.
    let pts1 = sample_shape_points(s1);
    let pts2 = sample_shape_points(s2);
    if pts1.is_empty() || pts2.is_empty() {
        return Ok(None);
    }
    let mut best_d = f64::INFINITY;
    let mut best_pair = (pts1[0], pts2[0]);
    for &a in &pts1 {
        for &b in &pts2 {
            let d = v3_norm(v3_sub(a, b));
            if d < best_d {
                best_d = d;
                best_pair = (a, b);
            }
        }
    }
    Ok(Some((best_d, best_pair.0, best_pair.1)))
}

fn point_to_shape_distance(
    p: [f64; 3],
    shape: &TopoDS_Shape,
) -> OccResult<Option<(f64, [f64; 3])>> {
    let sels = extract_selections(shape)?;
    if sels.is_empty() {
        let pts = sample_shape_points(shape);
        let mut best: Option<(f64, [f64; 3])> = None;
        for q in pts {
            let d = v3_norm(v3_sub(p, q));
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, q));
            }
        }
        return Ok(best);
    }
    let mut best: Option<(f64, [f64; 3])> = None;
    for sel in &sels {
        let (sc_body, order) = sel.body.body_and_order()?;
        if sel.is_solid
            && matches!(
                sc_body.classify_point(p),
                Ok(PointClass::Inside | PointClass::OnBoundary)
            )
        {
            return Ok(Some((0.0, p)));
        }
        if let Ok(Some(c)) = sc_body.closest_to_point(order, &sel.faces, &sel.edges, p) {
            if best.is_none_or(|b| c.distance < b.0) {
                best = Some((c.distance, c.to));
            }
        }
    }
    Ok(best)
}

fn selection_pair_distance(
    a: &BodySelection,
    b: &BodySelection,
) -> OccResult<Option<(f64, [f64; 3], [f64; 3])>> {
    let (ba, oa) = a.body.body_and_order()?;
    let (bb, ob) = b.body.body_and_order()?;

    // Fast containment check when either operand is a closed solid.
    if a.is_solid && b.is_solid {
        for (inner, outer_body) in [(b, ba), (a, bb)] {
            let verts: Vec<[f64; 3]> = inner.body.brep.vertices.iter().map(|v| v.point).collect();
            for chunk in verts.chunks(16) {
                if let Ok(classes) = outer_body.classify_points(chunk) {
                    if let Some((&pt, _)) = chunk.iter().zip(classes).find(|(_, c)| {
                        matches!(c, Ok(PointClass::Inside | PointClass::OnBoundary))
                    }) {
                        return Ok(Some((0.0, pt, pt)));
                    }
                }
            }
        }
    }

    // Face-to-face exact SolidCore solve.
    if !a.faces.is_empty() && !b.faces.is_empty() {
        if let Ok(c) = ba.closest_faces(oa, &a.faces, bb, ob, &b.faces) {
            return Ok(Some((c.distance, c.from, c.to)));
        }
        if a.faces.len() == a.body.brep.faces.len() && b.faces.len() == b.body.brep.faces.len() {
            if let Ok(gap) = ba.boundary_distance(bb, 1e-6) {
                if let Some([p, q]) = gap.witness {
                    return Ok(Some((v3_norm(v3_sub(p, q)), p, q)));
                }
            }
        }
    }

    // Edge-to-members solve.
    if !a.edges.is_empty() && (!b.faces.is_empty() || !b.edges.is_empty()) {
        let mut best: Option<(f64, [f64; 3], [f64; 3])> = None;
        for &ei in &a.edges {
            if let Ok(ec) = ba.edge_curve(oa, ei) {
                if let Ok(Some(c)) = bb.closest_to_curve(ob, &b.faces, &b.edges, &ec) {
                    if best.is_none_or(|cur| c.distance < cur.0) {
                        best = Some((c.distance, c.from, c.to));
                    }
                }
            }
        }
        if best.is_some() {
            return Ok(best);
        }
    }
    if !b.edges.is_empty() && (!a.faces.is_empty() || !a.edges.is_empty()) {
        let mut best: Option<(f64, [f64; 3], [f64; 3])> = None;
        for &ei in &b.edges {
            if let Ok(ec) = bb.edge_curve(ob, ei) {
                if let Ok(Some(c)) = ba.closest_to_curve(oa, &a.faces, &a.edges, &ec) {
                    if best.is_none_or(|cur| c.distance < cur.0) {
                        best = Some((c.distance, c.to, c.from));
                    }
                }
            }
        }
        if best.is_some() {
            return Ok(best);
        }
    }

    Ok(None)
}

fn sample_shape_points(shape: &TopoDS_Shape) -> Vec<[f64; 3]> {
    let mut pts = Vec::new();
    let mut edges = TopTools_IndexedMapOfShape::new();
    if topexp::MapShapes(shape, TopAbs_EDGE, &mut edges).is_ok() {
        for i in 1..=edges.Size() {
            let Ok(edge) = edges.FindKey(i) else { continue };
            let Ok((curve, [t0, t1], nurbs)) = edge.edge_curve_and_interval() else {
                continue;
            };
            let trsf = edge.location.Transformation();
            let is_id = edge.location.IsIdentity();
            let c = nurbs.as_ref().unwrap_or(&curve);
            if let Ok(kc) = solidcore_convert::curve(c) {
                if let Ok(ev) = CurveEval::new(&kc) {
                    for s in 0..=16 {
                        let t = t0 + (t1 - t0) * (s as f64 / 16.0);
                        if let Some(p) = ev.point(t) {
                            let xyz = if is_id {
                                [p.x, p.y, p.z]
                            } else {
                                trsf.apply_point([p.x, p.y, p.z])
                            };
                            pts.push(xyz);
                        }
                    }
                }
            }
        }
    }
    if pts.is_empty() {
        let mut verts = TopTools_IndexedMapOfShape::new();
        if topexp::MapShapes(shape, TopAbs_VERTEX, &mut verts).is_ok() {
            for i in 1..=verts.Size() {
                if let Ok(v) = verts.FindKey(i) {
                    if let Some(p) = as_single_point(&v) {
                        pts.push(p);
                    }
                }
            }
        }
    }
    pts
}
