//! Pure-Rust `OCC.Core.BRep` (`BRep_Tool`, `BRep_Builder`, `Poly_Triangulation`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, gp_Pnt2d};
use crate::sc::Geom::Geom_Surface;
use crate::sc::Geom2d::Geom2d_Curve;
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopoDS::{
    next_unique_id, FaceTriangulation, ShapeKind, StandaloneFaceData, TopoDS_Compound,
    TopoDS_Edge, TopoDS_Face, TopoDS_Shape, TopoDS_Vertex,
};
use solidcore_record::brep::Loop;
use std::sync::{Arc, Mutex};

#[derive(Debug, Clone)]
pub struct Poly_Triangulation {
    pub(crate) data: Arc<FaceTriangulation>,
}

impl Poly_Triangulation {
    pub fn NbNodes(&self) -> i32 {
        self.data.nodes.len() as i32
    }

    pub fn NbTriangles(&self) -> i32 {
        self.data.triangles.len() as i32
    }

    /// 1-based OCCT node index.
    pub fn Node(&self, idx: i32) -> OccResult<gp_Pnt> {
        let i = usize::try_from(idx - 1)
            .map_err(|_| OccError::Runtime(format!("Poly_Triangulation::Node invalid idx {idx}")))?;
        self.data
            .nodes
            .get(i)
            .map(|&p| gp_Pnt::from_array(p))
            .ok_or_else(|| {
                OccError::Runtime(format!("Poly_Triangulation::Node {idx} out of range"))
            })
    }

    /// 1-based OCCT triangle index returning 1-based node indices `(n1, n2, n3)`.
    pub fn Triangle(&self, idx: i32) -> OccResult<(i32, i32, i32)> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!("Poly_Triangulation::Triangle invalid idx {idx}"))
        })?;
        self.data
            .triangles
            .get(i)
            .map(|&[a, b, c]| ((a + 1) as i32, (b + 1) as i32, (c + 1) as i32))
            .ok_or_else(|| {
                OccError::Runtime(format!("Poly_Triangulation::Triangle {idx} out of range"))
            })
    }

    /// `Poly_Triangulation.Deflection()`: recorded linear deflection.
    pub fn Deflection(&self) -> f64 {
        self.data.deflection
    }

    /// `Poly_Triangulation.HasUVNodes()`.
    pub fn HasUVNodes(&self) -> bool {
        let uvs = self.data.uv_nodes();
        !uvs.is_empty() && uvs.len() == self.data.nodes.len()
    }

    /// `Poly_Triangulation.UVNode(idx)` (1-based): `(u, v)` surface parameters for node `idx`.
    pub fn UVNode(&self, idx: i32) -> OccResult<gp_Pnt2d> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!("Poly_Triangulation::UVNode invalid idx {idx}"))
        })?;
        self.data
            .uv_nodes()
            .get(i)
            .map(|&uv| gp_Pnt2d::from_array(uv))
            .ok_or_else(|| {
                OccError::Runtime(format!("Poly_Triangulation::UVNode {idx} out of range"))
            })
    }
}

/// `Poly_PolygonOnTriangulation`: 1-based triangulation node indices along an edge.
#[derive(Debug, Clone)]
pub struct Poly_PolygonOnTriangulation {
    /// 0-based indices into the parent `Poly_Triangulation::nodes`.
    pub(crate) nodes: Vec<usize>,
}

impl Poly_PolygonOnTriangulation {
    pub fn NbNodes(&self) -> i32 {
        self.nodes.len() as i32
    }

    /// 1-based index returning a 1-based triangulation node index.
    pub fn Node(&self, idx: i32) -> OccResult<i32> {
        let i = usize::try_from(idx - 1).map_err(|_| {
            OccError::Runtime(format!("Poly_PolygonOnTriangulation::Node invalid idx {idx}"))
        })?;
        self.nodes
            .get(i)
            .map(|&n| (n + 1) as i32)
            .ok_or_else(|| {
                OccError::Runtime(format!("Poly_PolygonOnTriangulation::Node {idx} out of range"))
            })
    }
}

pub struct BRep_Tool;

impl BRep_Tool {
    pub fn Pnt(v: &TopoDS_Vertex) -> OccResult<gp_Pnt> {
        let raw = match &v.kind {
            ShapeKind::Vertex { body, vertex_idx } => body
                .brep
                .vertices
                .get(*vertex_idx)
                .ok_or_else(|| OccError::Runtime("BRep_Tool::Pnt: vertex index out of range".into()))?
                .point,
            ShapeKind::StandaloneVertex { point, .. } => *point,
            _ => return Err(OccError::Runtime("BRep_Tool::Pnt: shape is not a vertex".into())),
        };
        let p = if v.location.IsIdentity() {
            raw
        } else {
            v.location.Transformation().apply_point(raw)
        };
        Ok(gp_Pnt::from_array(p))
    }

    pub fn Tolerance(shape: &TopoDS_Shape) -> OccResult<f64> {
        match &shape.kind {
            ShapeKind::Face { body, .. } => Ok(body.brep.tolerance),
            ShapeKind::Edge { body, edge_idx } => Ok(body
                .brep
                .edges
                .get(*edge_idx)
                .map_or(body.brep.tolerance, |e| e.tolerance)),
            ShapeKind::Vertex { body, vertex_idx } => Ok(body
                .brep
                .vertices
                .get(*vertex_idx)
                .map_or(body.brep.tolerance, |v| v.tolerance)),
            ShapeKind::StandaloneFace(f) => Ok(f.tolerance),
            ShapeKind::StandaloneEdge(e) => Ok(e.tolerance),
            ShapeKind::StandaloneVertex { tolerance, .. } => Ok(*tolerance),
            _ => Ok(1e-7),
        }
    }

    pub fn Degenerated(edge: &TopoDS_Edge) -> OccResult<bool> {
        match &edge.kind {
            ShapeKind::Edge { body, edge_idx } => {
                let e = body.brep.edges.get(*edge_idx).ok_or_else(|| {
                    OccError::Runtime("BRep_Tool::Degenerated: edge out of range".into())
                })?;
                if e.vertices[0] == e.vertices[1] && (e.interval[1] - e.interval[0]).abs() <= 1e-12
                {
                    return Ok(true);
                }
                // Check curve extent when start == end
                if e.vertices[0] == e.vertices[1] {
                    if let Ok(kc) = solidcore_convert::curve(e.parameters()) {
                        if let Ok(ev) = solidcore::eval::CurveEval::new(&kc) {
                            let [t0, t1] = e.interval;
                            if let (Some(p0), Some(pm)) =
                                (ev.point(t0), ev.point(0.5 * (t0 + t1)))
                            {
                                let d = (p0.x - pm.x).hypot(p0.y - pm.y).hypot(p0.z - pm.z);
                                if d <= 1e-9 {
                                    return Ok(true);
                                }
                            }
                        }
                    }
                }
                Ok(false)
            }
            ShapeKind::StandaloneEdge(e) => Ok(e.degenerated),
            _ => Err(OccError::Runtime(
                "BRep_Tool::Degenerated: shape is not an edge".into(),
            )),
        }
    }

    /// True if `edge` appears twice (seam edge) in the boundary loops of `face`.
    pub fn IsClosed(edge: &TopoDS_Edge, face: &TopoDS_Face) -> OccResult<bool> {
        match (&edge.kind, &face.kind) {
            (
                ShapeKind::Edge {
                    body: eb,
                    edge_idx,
                },
                ShapeKind::Face {
                    body: fb,
                    face_idx,
                },
            ) if eb.body_id == fb.body_id => {
                let f = fb.brep.faces.get(*face_idx).ok_or_else(|| {
                    OccError::Runtime("BRep_Tool::IsClosed: face out of range".into())
                })?;
                let mut count = 0usize;
                for lp in &f.loops {
                    if let Loop::Edges { edges } = lp {
                        for oe in edges {
                            if oe.edge as usize == *edge_idx {
                                count += 1;
                            }
                        }
                    }
                }
                Ok(count >= 2)
            }
            _ => Ok(false),
        }
    }

    /// `BRep_Tool.IsClosed_s(shape)`: true when a solid/shell/wire/edge is closed.
    pub fn IsClosedShape(shape: &TopoDS_Shape) -> OccResult<bool> {
        match &shape.kind {
            ShapeKind::Solid { body, .. } => Ok(body.has_closed_solid()),
            ShapeKind::Shell { body, .. } => Ok(body.has_closed_solid()),
            ShapeKind::Edge { body, edge_idx } => Ok(body
                .brep
                .edges
                .get(*edge_idx)
                .is_some_and(|e| e.vertices[0] == e.vertices[1])),
            ShapeKind::StandaloneEdge(e) => Ok(e.vertices[0].IsSame(&e.vertices[1])),
            ShapeKind::Wire { .. } | ShapeKind::StandaloneWire { .. } => Ok(true),
            _ => Ok(false),
        }
    }

    pub fn Surface(face: &TopoDS_Face) -> OccResult<Geom_Surface> {
        let (surf, domain, nurbs) = face.face_surface_and_domain()?;
        let param_surf = nurbs.unwrap_or(surf);
        let trsf = (!face.location.IsIdentity()).then(|| face.location.Transformation());
        Ok(Geom_Surface::from_record(param_surf, domain, trsf))
    }

    pub fn Surface_with_loc(
        face: &TopoDS_Face,
        loc: &mut TopLoc_Location,
    ) -> OccResult<Option<Geom_Surface>> {
        let (surf, domain, nurbs) = face.face_surface_and_domain()?;
        *loc = face.location;
        let param_surf = nurbs.unwrap_or(surf);
        Ok(Some(Geom_Surface::from_record(param_surf, domain, None)))
    }

    pub fn CurveOnSurface(
        edge: &TopoDS_Edge,
        face: &TopoDS_Face,
    ) -> OccResult<(Option<Geom2d_Curve>, f64, f64)> {
        match (&edge.kind, &face.kind) {
            (
                ShapeKind::Edge {
                    body: eb,
                    edge_idx,
                },
                ShapeKind::Face {
                    body: fb,
                    face_idx,
                },
            ) if eb.body_id == fb.body_id => {
                let e = eb.brep.edges.get(*edge_idx).ok_or_else(|| {
                    OccError::Runtime("BRep_Tool::CurveOnSurface: edge out of range".into())
                })?;
                let f = fb.brep.faces.get(*face_idx).ok_or_else(|| {
                    OccError::Runtime("BRep_Tool::CurveOnSurface: face out of range".into())
                })?;
                // TopExp_Explorer composes `face.orientation` with each loop edge's `oe.forward`.
                let want_oe_fwd = edge.Orientation() == face.Orientation();
                let mut chosen = None;
                let mut fallback = None;
                for lp in &f.loops {
                    if let Loop::Edges { edges } = lp {
                        for oe in edges {
                            if oe.edge as usize == *edge_idx {
                                if oe.forward == want_oe_fwd {
                                    chosen = Some(oe.pcurve.clone());
                                    break;
                                }
                                if fallback.is_none() {
                                    fallback = Some(oe.pcurve.clone());
                                }
                            }
                        }
                    }
                    if chosen.is_some() {
                        break;
                    }
                }
                let Some(raw_pcurve) = chosen.or(fallback) else {
                    return Ok((None, 0.0, 0.0));
                };
                let [t0, t1] = e.interval;
                let trsf = (!face.location.IsIdentity()).then(|| face.location.Transformation());
                let (occt_bounds, proj) =
                    if let Ok(adaptor) = crate::sc::BRepAdaptor::BRepAdaptor_Surface::new(face) {
                        (adaptor.Bounds(), adaptor.analytic_proj())
                    } else {
                        ((f.domain[0][0], f.domain[0][1], f.domain[1][0], f.domain[1][1]), None)
                    };
                let curve2d = crate::sc::Geom2d::build_occt_pcurve(
                    raw_pcurve,
                    t0,
                    t1,
                    &f.surface,
                    f.nurbs.as_ref(),
                    f.domain,
                    trsf,
                    occt_bounds,
                    proj,
                );
                Ok((Some(curve2d), t0, t1))
            }
            (ShapeKind::StandaloneEdge(e), _) => {
                let guard = e.pcurves.lock().unwrap_or_else(|err| err.into_inner());
                if let Some((pc, t0, t1)) = guard.get(&face.tshape_id()) {
                    // Preserve exact 2D line representation for degree-1 2-point pcurves
                    // (e.g. synthesized degenerate closing edges on cone apexes / sphere poles).
                    if let solidcore_record::brep::Curve2::Spline { points, .. } = pc {
                        if points.len() == 2 {
                            let dx = points[1][0] - points[0][0];
                            let dy = points[1][1] - points[0][1];
                            let len = dx.hypot(dy);
                            if len > 1e-12 {
                                if let Ok(dir) = crate::sc::gp::gp_Dir2d::new(dx, dy) {
                                    let p0 = crate::sc::gp::gp_Pnt2d::new(points[0][0], points[0][1]);
                                    if let Ok(line) = crate::sc::Geom2d::Geom2d_Line::new(&p0, &dir) {
                                        if let Ok(trimmed) =
                                            crate::sc::Geom2d::Geom2d_TrimmedCurve::new(&line, 0.0, len)
                                        {
                                            return Ok((Some(trimmed), 0.0, len));
                                        }
                                    }
                                }
                            }
                        }
                    }
                    Ok((Some(Geom2d_Curve::from_curve2(pc.clone(), *t0, *t1)), *t0, *t1))
                } else {
                    Ok((None, 0.0, 0.0))
                }
            }
            _ => Ok((None, 0.0, 0.0)),
        }
    }

    pub fn Triangulation(
        face: &TopoDS_Face,
        loc: &mut TopLoc_Location,
    ) -> OccResult<Option<Poly_Triangulation>> {
        *loc = face.location;
        match &face.kind {
            ShapeKind::Face { body, face_idx } => {
                let guard = body.face_meshes.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(meshes) = guard.as_ref() {
                    if let Some(Some(tri)) = meshes.get(*face_idx) {
                        return Ok(Some(Poly_Triangulation { data: Arc::clone(tri) }));
                    }
                }
                Ok(None)
            }
            ShapeKind::StandaloneFace(f) => {
                let guard = f.mesh.lock().unwrap_or_else(|e| e.into_inner());
                Ok(guard.as_ref().map(|t| Poly_Triangulation { data: Arc::clone(t) }))
            }
            _ => Ok(None),
        }
    }

    /// `BRep_Tool.PolygonOnTriangulation_s(edge, triangulation, location)`.
    pub fn PolygonOnTriangulation(
        edge: &TopoDS_Edge,
        triangulation: &Poly_Triangulation,
        _loc: &TopLoc_Location,
    ) -> OccResult<Option<Poly_PolygonOnTriangulation>> {
        match &edge.kind {
            ShapeKind::Edge { edge_idx, .. } => {
                if let Some(nodes) = triangulation.data.edge_polygons().get(edge_idx) {
                    if nodes.len() >= 2 {
                        return Ok(Some(Poly_PolygonOnTriangulation {
                            nodes: nodes.clone(),
                        }));
                    }
                }
                Ok(None)
            }
            _ => Ok(None),
        }
    }
}

#[derive(Debug, Default, Clone)]
pub struct BRep_Builder;

impl BRep_Builder {
    pub fn new() -> Self {
        Self
    }

    pub fn MakeCompound(&self, comp: &mut TopoDS_Compound) -> OccResult<()> {
        *comp = TopoDS_Shape::from_compound(Vec::new());
        Ok(())
    }

    pub fn Add(&self, target: &mut TopoDS_Shape, item: &TopoDS_Shape) -> OccResult<()> {
        match &mut target.kind {
            ShapeKind::Compound { children, .. } => {
                children.push(item.clone());
                Ok(())
            }
            ShapeKind::CompSolid { solids, .. } => {
                solids.push(item.clone());
                Ok(())
            }
            ShapeKind::StandaloneShell { faces, .. } => {
                faces.push(item.clone());
                Ok(())
            }
            ShapeKind::StandaloneWire { edges, .. } => {
                edges.push(item.clone());
                Ok(())
            }
            ShapeKind::StandaloneFace(face_arc) => {
                let mut updated = StandaloneFaceData {
                    id: face_arc.id,
                    surface: face_arc.surface.clone(),
                    domain: face_arc.domain,
                    wires: face_arc.wires.clone(),
                    tolerance: face_arc.tolerance,
                    natural_restriction: face_arc.natural_restriction,
                    mesh: Mutex::new(None),
                };
                updated.wires.push(item.clone());
                *face_arc = Arc::new(updated);
                Ok(())
            }
            ShapeKind::Null => {
                *target = TopoDS_Shape::from_compound(vec![item.clone()]);
                Ok(())
            }
            _ => Err(OccError::Runtime(
                "BRep_Builder::Add: unsupported target shape kind".into(),
            )),
        }
    }

    pub fn UpdateFace(
        &self,
        face: &mut TopoDS_Face,
        surf: &Geom_Surface,
        tol: f64,
    ) -> OccResult<()> {
        self.UpdateFace_with_loc(face, surf, &TopLoc_Location::new(), tol)
    }

    pub fn UpdateFace_with_loc(
        &self,
        face: &mut TopoDS_Face,
        surf: &Geom_Surface,
        loc: &TopLoc_Location,
        tol: f64,
    ) -> OccResult<()> {
        let wires = face.face_wire_shapes().unwrap_or_default();
        let data = StandaloneFaceData {
            id: next_unique_id(),
            surface: surf.surface.clone(),
            domain: surf.domain,
            wires,
            tolerance: tol.max(1e-7),
            natural_restriction: false,
            mesh: Mutex::new(None),
        };
        face.kind = ShapeKind::StandaloneFace(Arc::new(data));
        face.location = *loc;
        Ok(())
    }

    pub fn NaturalRestriction(&self, face: &mut TopoDS_Face, flag: bool) -> OccResult<()> {
        if let ShapeKind::StandaloneFace(face_arc) = &mut face.kind {
            let updated = StandaloneFaceData {
                id: face_arc.id,
                surface: face_arc.surface.clone(),
                domain: face_arc.domain,
                wires: face_arc.wires.clone(),
                tolerance: face_arc.tolerance,
                natural_restriction: flag,
                mesh: Mutex::new(None),
            };
            *face_arc = Arc::new(updated);
        }
        Ok(())
    }
}
