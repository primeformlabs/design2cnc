//! Pure-Rust SolidCore implementation of `OCC.Core.ShapeUpgrade` (`ShapeUpgrade_UnifySameDomain`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::BRepTools::BRepTools_History;
use crate::sc::TopAbs::TopAbs_FACE;
use crate::sc::TopExp::topexp;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Shape};
#[cfg(feature = "solid-modeling")]
use solidcore_ops::stitch;
use std::sync::Arc;

pub struct ShapeUpgrade_UnifySameDomain {
    shape: TopoDS_Shape,
    unify_edges: bool,
    unify_faces: bool,
    concat_bsplines: bool,
    result: Option<TopoDS_Shape>,
    history: Option<BRepTools_History>,
}

impl ShapeUpgrade_UnifySameDomain {
    pub fn new(
        shape: &TopoDS_Shape,
        unify_edges: bool,
        unify_faces: bool,
        concat_bsplines: bool,
    ) -> OccResult<Self> {
        Ok(Self {
            shape: shape.clone(),
            unify_edges,
            unify_faces,
            concat_bsplines,
            result: None,
            history: None,
        })
    }

    pub fn Build(&mut self) -> OccResult<()> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            self.result = Some(self.shape.clone());
            self.history = Some(build_identity_history(&self.shape)?);
            return Ok(());
        }
        #[cfg(feature = "solid-modeling")]
        {
        if self.shape.IsNull() {
            self.result = Some(TopoDS_Shape::new());
            self.history = Some(BRepTools_History::new());
            return Ok(());
        }
        if !self.unify_faces && !self.unify_edges {
            self.result = Some(self.shape.clone());
            self.history = Some(build_identity_history(&self.shape)?);
            return Ok(());
        }

        let Some(sb) = self.shape.materialized_body()? else {
            // Single Face / Compound fallback: unify each body child if any, else keep shape as-is.
            self.result = Some(self.shape.clone());
            self.history = Some(build_identity_history(&self.shape)?);
            return Ok(());
        };

        let Ok((sc_body, order)) = sb.body_and_order() else {
            self.result = Some(self.shape.clone());
            self.history = Some(build_identity_history(&self.shape)?);
            return Ok(());
        };
        let Ok((copy, copy_order)) = sc_body.copy_with_order(order) else {
            self.result = Some(self.shape.clone());
            self.history = Some(build_identity_history(&self.shape)?);
            return Ok(());
        };

        match stitch::merge_faces(copy, &copy_order, &[]) {
            Ok(merged_body) => {
                if let Ok(new_sb) = ShapeBody::from_body(merged_body) {
                    let out_shape = if matches!(self.shape.kind, ShapeKind::Face { .. })
                        && new_sb.brep.faces.len() == 1
                        && !new_sb.has_closed_solid()
                    {
                        TopoDS_Shape::from_kind(ShapeKind::Face {
                            body: Arc::clone(&new_sb),
                            face_idx: 0,
                        })
                    } else {
                        TopoDS_Shape::from_body(Arc::clone(&new_sb))
                    };
                    let hist = build_merged_history(&self.shape, &sb, &new_sb)?;
                    self.result = Some(out_shape);
                    self.history = Some(hist);
                    return Ok(());
                }
            }
            Err(_) => {
                // SolidCore merge_faces refused (e.g. non-mergeable topology) — keep original valid shape.
            }
        }

        self.result = Some(self.shape.clone());
        self.history = Some(build_identity_history(&self.shape)?);
        Ok(())
        }
    }

    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        self.result.clone().ok_or_else(|| {
            OccError::Runtime("ShapeUpgrade_UnifySameDomain::Shape: Build not called".into())
        })
    }

    pub fn History(&self) -> OccResult<Option<BRepTools_History>> {
        Ok(self.history.clone())
    }
}

fn build_identity_history(shape: &TopoDS_Shape) -> OccResult<BRepTools_History> {
    let mut hist = BRepTools_History::new();
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)?;
    for i in 1..=faces.Size() {
        let f = faces.FindKey(i)?;
        hist.record_modified(&f, vec![f.clone()]);
    }
    Ok(hist)
}

fn build_merged_history(
    orig_shape: &TopoDS_Shape,
    orig_body: &Arc<ShapeBody>,
    new_body: &Arc<ShapeBody>,
) -> OccResult<BRepTools_History> {
    let mut hist = BRepTools_History::new();
    let mut orig_faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(orig_shape, TopAbs_FACE, &mut orig_faces)?;
    let new_query = new_body.query();
    let orig_sc = orig_body.body_and_order().ok();
    let trsf = orig_shape.location.Transformation();
    let is_id = orig_shape.location.IsIdentity();

    for i in 1..=orig_faces.Size() {
        let orig_f = orig_faces.FindKey(i)?;
        let ShapeKind::Face { face_idx, .. } = &orig_f.kind else {
            continue;
        };
        // Find a representative point on the original face (its centroid) and locate the new face containing it.
        let sample_pt = orig_sc
            .and_then(|(b, o)| b.face_centroid(o, *face_idx, 1e-4).ok())
            .map(|fc| {
                if is_id {
                    fc.centroid
                } else {
                    trsf.apply_point(fc.centroid)
                }
            });
        let mut matched = Vec::new();
        if let Some(pt) = sample_pt {
            let hits = new_query.faces_at(pt.into(), 1e-3);
            if let Some(&(_, new_fi)) = hits.first() {
                matched.push(TopoDS_Shape::from_kind(ShapeKind::Face {
                    body: Arc::clone(new_body),
                    face_idx: new_fi,
                }));
            }
        }
        if !matched.is_empty() {
            hist.record_modified(&orig_f, matched);
        }
    }
    Ok(hist)
}
