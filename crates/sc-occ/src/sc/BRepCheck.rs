//! Pure-Rust `OCC.Core.BRepCheck` (`BRepCheck_Analyzer`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::TopoDS::{ShapeKind, TopoDS_Shape};
use solidcore::topology::brep::validation::{check_brep, CheckLevel};
use solidcore::Kernel;

pub struct BRepCheck_Analyzer {
    valid: bool,
}

impl BRepCheck_Analyzer {
    pub fn new(shape: &TopoDS_Shape) -> OccResult<Self> {
        Self::new_with(shape, true)
    }

    pub fn new_with(shape: &TopoDS_Shape, _geom_controls: bool) -> OccResult<Self> {
        if shape.IsNull() {
            return Ok(Self { valid: false });
        }
        let valid = match &shape.kind {
            ShapeKind::Null => false,
            ShapeKind::Solid { body, .. } | ShapeKind::Shell { body, .. } => {
                *body.checked_valid.get_or_init(|| {
                    if body.brep.faces.is_empty() {
                        false
                    } else if let Ok((kbody, _)) = body.body_and_order() {
                        let mut b = kbody.kernel();
                        match Kernel::default()
                            .with_sampled_trim_raise(|k| check_brep(k, &mut b, CheckLevel::Level0))
                        {
                            Ok(res) => res.pointers.is_passed() && res.assert_valid != Some(false),
                            Err(_) => false,
                        }
                    } else {
                        false
                    }
                })
            }
            ShapeKind::Compound { children, .. } => {
                !children.is_empty()
                    && children
                        .iter()
                        .all(|c| Self::new(c).map_or(false, |a| a.IsValid()))
            }
            ShapeKind::CompSolid { solids, .. } => {
                !solids.is_empty()
                    && solids
                        .iter()
                        .all(|s| Self::new(s).map_or(false, |a| a.IsValid()))
            }
            ShapeKind::Face { body, face_idx } => *face_idx < body.brep.faces.len(),
            ShapeKind::Wire {
                body,
                face_idx,
                loop_idx,
            } => body
                .brep
                .faces
                .get(*face_idx)
                .is_some_and(|f| *loop_idx < f.loops.len()),
            ShapeKind::Edge { body, edge_idx } => *edge_idx < body.brep.edges.len(),
            ShapeKind::Vertex { body, vertex_idx } => *vertex_idx < body.brep.vertices.len(),
            ShapeKind::StandaloneShell { faces, .. } => !faces.is_empty(),
            ShapeKind::StandaloneFace(_)
            | ShapeKind::StandaloneWire { .. }
            | ShapeKind::StandaloneEdge(_)
            | ShapeKind::StandaloneVertex { .. } => true,
        };
        Ok(Self { valid })
    }

    pub fn IsValid(&self) -> bool {
        self.valid
    }
}
