//! Pure-Rust SolidCore implementation of `OCC.Core.ShapeFix` (`ShapeFix_Face`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
#[cfg(feature = "solid-modeling")]
use crate::sc::BRepBuilderAPI::face_to_sweep_loops;
#[cfg(feature = "solid-modeling")]
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Face, TopoDS_Shape};
#[cfg(not(feature = "solid-modeling"))]
use crate::sc::TopoDS::TopoDS_Face;
#[cfg(feature = "solid-modeling")]
use solidcore_ops::sweep;

pub struct ShapeFix_Face {
    face: TopoDS_Face,
    fixed: bool,
}

impl ShapeFix_Face {
    pub fn new(face: &TopoDS_Face) -> OccResult<Self> {
        Ok(Self {
            face: face.clone(),
            fixed: false,
        })
    }

    pub fn FixOrientation(&mut self) -> OccResult<bool> {
        // If standalone planar face, rebuild through SolidCore `planar_faces` which automatically
        // orients outer loops CCW and inner hole loops CW relative to the plane normal.
        #[cfg(feature = "solid-modeling")]
        if matches!(self.face.kind, ShapeKind::StandaloneFace(_)) {
            if let Ok(loops) = face_to_sweep_loops(&self.face) {
                let flat: Vec<_> = loops.into_iter().flatten().collect();
                if let Ok(body) = sweep::planar_faces(&flat) {
                    if let Ok(sb) = ShapeBody::from_body(body) {
                        if !sb.brep.faces.is_empty() {
                            self.face = TopoDS_Shape::from_kind(ShapeKind::Face {
                                body: sb,
                                face_idx: 0,
                            });
                            self.fixed = true;
                            return Ok(true);
                        }
                    }
                }
            }
        }
        Ok(self.fixed)
    }

    pub fn Perform(&mut self) -> OccResult<bool> {
        self.FixOrientation()
    }

    pub fn Face(&self) -> OccResult<TopoDS_Face> {
        Ok(self.face.clone())
    }
}
