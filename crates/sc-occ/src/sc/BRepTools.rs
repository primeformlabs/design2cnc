//! Pure-Rust `OCC.Core.BRepTools` (`breptools`, `BRepTools_WireExplorer`, `BRepTools_History`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::BRep::BRep_Builder;
use crate::sc::BRepAdaptor::BRepAdaptor_Surface;
use crate::sc::TopAbs::{TopAbs_Compose, TopAbs_REVERSED};
use crate::sc::TopExp::topexp;
use crate::sc::TopTools::TopTools_ListOfShape;
use crate::sc::TopoDS::{
    ShapeKind, TShapeId, TopoDS_Edge, TopoDS_Face, TopoDS_Shape, TopoDS_Vertex, TopoDS_Wire,
};
use solidcore_ops::Body;
use std::collections::{HashMap, HashSet};

const SCBREP_MAGIC: &str = "SCBREP_SMB_V1\n";
const SCBREP_COMPOUND_MAGIC: &str = "SCBREP_COMPOUND_V1\n";

pub struct breptools;

impl breptools {
    pub fn WriteToString(shape: &TopoDS_Shape) -> OccResult<String> {
        if let Some(body) = shape.materialized_body()? {
            let (kbody, _) = body.body_and_order()?;
            let bytes = kbody
                .to_smb(true)
                .map_err(|e| OccError::Runtime(format!("breptools::WriteToString to_smb: {e}")))?;
            let smb = String::from_utf8(bytes)
                .map_err(|e| OccError::Runtime(format!("breptools::WriteToString utf8: {e}")))?;
            return Ok(format!("{SCBREP_MAGIC}{smb}"));
        }
        let mut raw = Vec::new();
        shape.collect_bodies(&mut raw);
        if raw.is_empty() {
            return Err(OccError::Runtime(
                "breptools::WriteToString: shape has no SolidCore body".into(),
            ));
        }
        let mut out = String::from(SCBREP_COMPOUND_MAGIC);
        out.push_str(&format!("{}\n", raw.len()));
        for (body, loc) in raw {
            let target = if loc.IsIdentity() {
                body
            } else {
                body.transformed(&loc.Transformation())?
            };
            let (kbody, _) = target.body_and_order()?;
            let bytes = kbody
                .to_smb(true)
                .map_err(|e| OccError::Runtime(format!("breptools::WriteToString to_smb: {e}")))?;
            let smb = String::from_utf8(bytes)
                .map_err(|e| OccError::Runtime(format!("breptools::WriteToString utf8: {e}")))?;
            out.push_str(&format!("{}\n", smb.len()));
            out.push_str(&smb);
            out.push('\n');
        }
        Ok(out)
    }

    pub fn ReadFromString(data: &str) -> OccResult<TopoDS_Shape> {
        if let Some(rest) = data.strip_prefix(SCBREP_COMPOUND_MAGIC) {
            let (count_line, mut tail) = rest.split_once('\n').ok_or_else(|| {
                OccError::Runtime("breptools::ReadFromString: malformed compound header".into())
            })?;
            let count: usize = count_line.trim().parse().map_err(|e| {
                OccError::Runtime(format!("breptools::ReadFromString count: {e}"))
            })?;
            let mut compound = crate::sc::TopoDS::TopoDS_Compound::new();
            let builder = BRep_Builder::new();
            builder.MakeCompound(&mut compound)?;
            for _ in 0..count {
                let (len_line, after_len) = tail.split_once('\n').ok_or_else(|| {
                    OccError::Runtime("breptools::ReadFromString: missing item length".into())
                })?;
                let len: usize = len_line.trim().parse().map_err(|e| {
                    OccError::Runtime(format!("breptools::ReadFromString item length: {e}"))
                })?;
                if after_len.len() < len {
                    return Err(OccError::Runtime(
                        "breptools::ReadFromString: truncated compound payload".into(),
                    ));
                }
                let payload = &after_len[..len];
                tail = after_len[len..].strip_prefix('\n').unwrap_or(&after_len[len..]);
                let kbody = Body::from_smb(payload.as_bytes().to_vec(), true).map_err(|e| {
                    OccError::Runtime(format!("breptools::ReadFromString from_smb: {e}"))
                })?;
                let child = TopoDS_Shape::from_solidcore_body(kbody)?;
                builder.Add(&mut compound, &child)?;
            }
            return Ok(compound);
        }
        let payload = data.strip_prefix(SCBREP_MAGIC).unwrap_or(data);
        let kbody = Body::from_smb(payload.as_bytes().to_vec(), true)
            .map_err(|e| OccError::Runtime(format!("breptools::ReadFromString from_smb: {e}")))?;
        TopoDS_Shape::from_solidcore_body(kbody)
    }

    pub fn Write(shape: &TopoDS_Shape, path: &str) -> OccResult<bool> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let text = Self::WriteToString(shape)?;
            std::fs::write(path, text)
                .map_err(|e| OccError::Runtime(format!("breptools::Write {path}: {e}")))?;
            Ok(true)
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = (shape, path);
            Err(OccError::Runtime(
                "breptools::Write is unavailable on wasm32; use WriteToString".into(),
            ))
        }
    }

    pub fn WriteWithVersion(
        shape: &TopoDS_Shape,
        path: &str,
        _with_triangles: bool,
        _with_normals: bool,
        _version: i32,
    ) -> OccResult<bool> {
        Self::Write(shape, path)
    }

    pub fn Read(shape: &mut TopoDS_Shape, path: &str, _builder: &BRep_Builder) -> OccResult<bool> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let text = std::fs::read_to_string(path)
                .map_err(|e| OccError::Runtime(format!("breptools::Read {path}: {e}")))?;
            *shape = Self::ReadFromString(&text)?;
            Ok(true)
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = (shape, path);
            Err(OccError::Runtime(
                "breptools::Read is unavailable on wasm32; use ReadFromString".into(),
            ))
        }
    }

    pub fn OuterWire(face: &TopoDS_Face) -> OccResult<TopoDS_Wire> {
        let wires = face.face_wire_shapes()?;
        wires
            .into_iter()
            .next()
            .ok_or_else(|| OccError::Runtime("breptools::OuterWire: face has no wires".into()))
    }

    pub fn UVBounds(face: &TopoDS_Face) -> OccResult<(f64, f64, f64, f64)> {
        let surf = BRepAdaptor_Surface::new(face)?;
        Ok(surf.Bounds())
    }

    /// `BRepTools.Clean_s(shape)`: removes cached triangulations and edge polygons from the shape.
    pub fn Clean(shape: &TopoDS_Shape) -> OccResult<()> {
        Self::Clean_with_force(shape, false)
    }

    /// `BRepTools.Clean_s(shape, theForce)`: removes cached triangulations and edge polygons.
    pub fn Clean_with_force(shape: &TopoDS_Shape, _force: bool) -> OccResult<()> {
        let mut bodies = Vec::new();
        shape.collect_bodies(&mut bodies);
        for (body, _) in bodies {
            let mut guard = body.face_meshes.lock().unwrap_or_else(|e| e.into_inner());
            *guard = None;
        }
        match &shape.kind {
            ShapeKind::Face { body, face_idx } => {
                let mut guard = body.face_meshes.lock().unwrap_or_else(|e| e.into_inner());
                if let Some(meshes) = guard.as_mut() {
                    if let Some(slot) = meshes.get_mut(*face_idx) {
                        *slot = None;
                    }
                }
            }
            ShapeKind::StandaloneFace(f) => {
                let mut guard = f.mesh.lock().unwrap_or_else(|e| e.into_inner());
                *guard = None;
            }
            ShapeKind::StandaloneShell { faces, .. } => {
                for f in faces {
                    Self::Clean_with_force(f, _force)?;
                }
            }
            _ => {}
        }
        Ok(())
    }
}

pub struct BRepTools_WireExplorer {
    edges: Vec<TopoDS_Edge>,
    vertices: Vec<TopoDS_Vertex>,
    index: usize,
}

impl BRepTools_WireExplorer {
    pub fn new(wire: &TopoDS_Wire, _face: Option<&TopoDS_Face>) -> OccResult<Self> {
        let mut edges = Vec::new();
        let loc = wire.location;
        let ori = wire.orientation;
        match &wire.kind {
            ShapeKind::Wire {
                body,
                face_idx,
                loop_idx,
            } => {
                if body.brep.faces.get(*face_idx).is_none() {
                    return Err(OccError::Runtime(
                        "BRepTools_WireExplorer: face out of range".into(),
                    ));
                }
                let mut loop_edges = crate::sc::TopExp::wire_edges_with_degenerated(
                    body,
                    *face_idx,
                    *loop_idx,
                    loc,
                    ori,
                );
                if ori == TopAbs_REVERSED {
                    loop_edges.reverse();
                }
                edges = loop_edges;
            }
            ShapeKind::StandaloneWire { edges: wire_edges, .. } => {
                if ori == TopAbs_REVERSED {
                    for e in wire_edges.iter().rev() {
                        edges.push(TopoDS_Shape {
                            kind: e.kind.clone(),
                            location: loc.Multiplied(&e.location),
                            orientation: TopAbs_Compose(ori, e.orientation),
                        });
                    }
                } else {
                    for e in wire_edges {
                        edges.push(TopoDS_Shape {
                            kind: e.kind.clone(),
                            location: loc.Multiplied(&e.location),
                            orientation: TopAbs_Compose(ori, e.orientation),
                        });
                    }
                }
            }
            _ => {
                return Err(OccError::Runtime(
                    "BRepTools_WireExplorer::new: shape is not a wire".into(),
                ));
            }
        }
        let mut vertices = Vec::with_capacity(edges.len());
        for e in &edges {
            let v = topexp::FirstVertex(e, true).unwrap_or_else(|_| TopoDS_Shape::new());
            vertices.push(v);
        }
        Ok(Self {
            edges,
            vertices,
            index: 0,
        })
    }

    pub fn More(&self) -> bool {
        self.index < self.edges.len()
    }

    pub fn Next(&mut self) {
        if self.index < self.edges.len() {
            self.index += 1;
        }
    }

    pub fn Current(&self) -> OccResult<TopoDS_Edge> {
        self.edges
            .get(self.index)
            .cloned()
            .ok_or_else(|| OccError::Runtime("BRepTools_WireExplorer::Current: exhausted".into()))
    }

    pub fn CurrentVertex(&self) -> OccResult<TopoDS_Vertex> {
        self.vertices.get(self.index).cloned().ok_or_else(|| {
            OccError::Runtime("BRepTools_WireExplorer::CurrentVertex: exhausted".into())
        })
    }
}

#[derive(Debug, Clone, Default)]
pub struct BRepTools_History {
    modified: HashMap<TShapeId, Vec<TopoDS_Shape>>,
    generated: HashMap<TShapeId, Vec<TopoDS_Shape>>,
    removed: HashSet<TShapeId>,
}

impl BRepTools_History {
    pub(crate) fn new() -> Self {
        Self::default()
    }

    pub(crate) fn record_modified(&mut self, orig: &TopoDS_Shape, replacements: Vec<TopoDS_Shape>) {
        self.modified.insert(orig.tshape_id(), replacements);
    }

    pub(crate) fn record_generated(&mut self, orig: &TopoDS_Shape, generated: Vec<TopoDS_Shape>) {
        self.generated.insert(orig.tshape_id(), generated);
    }

    pub(crate) fn record_removed(&mut self, orig: &TopoDS_Shape) {
        self.removed.insert(orig.tshape_id());
    }

    pub fn Modified(&self, s: &TopoDS_Shape) -> OccResult<TopTools_ListOfShape> {
        Ok(TopTools_ListOfShape::from_vec(
            self.modified.get(&s.tshape_id()).cloned().unwrap_or_default(),
        ))
    }

    pub fn Generated(&self, s: &TopoDS_Shape) -> OccResult<TopTools_ListOfShape> {
        Ok(TopTools_ListOfShape::from_vec(
            self.generated.get(&s.tshape_id()).cloned().unwrap_or_default(),
        ))
    }

    pub fn IsRemoved(&self, s: &TopoDS_Shape) -> bool {
        self.removed.contains(&s.tshape_id())
    }
}
