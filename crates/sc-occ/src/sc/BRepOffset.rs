//! Pure-Rust SolidCore implementation of `OCC.Core.BRepOffset`
//! (`BRepOffset_Analyse`, `BRepOffset_ListOfInterval`, `BRepOffset_Interval`,
//! `BRepOffset_ListIteratorOfListOfInterval`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{v3_cross, v3_dot, v3_normalize};
use crate::sc::ChFiDS::{
    ChFiDS_Concave, ChFiDS_Convex, ChFiDS_FreeBound, ChFiDS_Other, ChFiDS_Tangential,
    ChFiDS_TypeOfConcavity,
};
use crate::sc::TopoDS::{ShapeBody, TShapeId, TopoDS_Edge, TopoDS_Shape};
use solidcore::mass::integrator::properties::region_material;
use solidcore::query::api_queries::face_normal_at_edge;
use solidcore::topology::face::p2;
use solidcore::topology::{Brep as KernelBrep, FaceId, FaceuseId};
use solidcore::Kernel;
use solidcore_record::brep::Loop;
use std::collections::HashMap;

pub struct BRepOffset_Analyse {
    edge_types: HashMap<TShapeId, ChFiDS_TypeOfConcavity>,
}

impl BRepOffset_Analyse {
    pub fn new(shape: &TopoDS_Shape, angle: f64) -> OccResult<Self> {
        let angle_tol = if angle.is_finite() && angle >= 0.0 {
            angle
        } else {
            1e-3
        };
        let mut edge_types = HashMap::new();
        let mut bodies = Vec::new();
        shape.collect_bodies(&mut bodies);
        for (body, _loc) in bodies {
            analyse_body(&body, angle_tol, &mut edge_types)?;
        }
        Ok(Self { edge_types })
    }

    pub fn Type(&self, edge: &TopoDS_Edge) -> OccResult<BRepOffset_ListOfInterval> {
        let items = match self.edge_types.get(&edge.tshape_id()) {
            Some(&c) => vec![BRepOffset_Interval { concavity: c }],
            None => Vec::new(),
        };
        Ok(BRepOffset_ListOfInterval { items })
    }
}

fn outward_face_use(body: &KernelBrep, face: FaceId) -> Option<FaceuseId> {
    let (Some(x), Some(y)) = p2::faceuses(body, face).ok()? else {
        return None;
    };
    let [on_x, on_y] = p2::face_side_regions(body, face).ok()?;
    let material = |region: Option<solidcore::topology::RegionId>| {
        region.map(|id| region_material(body, id)).transpose().ok()
    };
    match (
        material(on_x)?.unwrap_or(false),
        material(on_y)?.unwrap_or(false),
    ) {
        (false, _) => Some(x),
        (true, false) => Some(y),
        (true, true) => None,
    }
}

fn analyse_body(
    body: &ShapeBody,
    angle_tol: f64,
    out: &mut HashMap<TShapeId, ChFiDS_TypeOfConcavity>,
) -> OccResult<()> {
    let (sc_body, order) = body.body_and_order()?;
    let adj = sc_body
        .adjacency(order)
        .map_err(|e| OccError::Runtime(format!("BRepOffset_Analyse adjacency: {e}")))?;
    let query = body.query();
    let kernel = Kernel::default();
    let (measure, measure_order) = sc_body
        .copy_with_order(order)
        .map_err(|e| OccError::Runtime(format!("BRepOffset_Analyse copy: {e}")))?;
    let mut kb = measure.kernel();
    let face_uses: Vec<Option<FaceuseId>> = measure_order
        .faces
        .iter()
        .map(|&fid| outward_face_use(&kb, fid))
        .collect();

    for (edge_idx, adjacent_faces) in adj.edge_faces.iter().enumerate() {
        let key = TShapeId::BodyEdge(body.body_id, edge_idx);
        match adjacent_faces.as_slice() {
            [_] => {
                out.insert(key, ChFiDS_FreeBound);
            }
            [a, b, ..] => {
                let Some(e_rec) = body.brep.edges.get(edge_idx) else {
                    continue;
                };
                let mid = 0.5 * (e_rec.interval[0] + e_rec.interval[1]);
                let tangent = query
                    .edge_at(edge_idx, mid)
                    .and_then(|(_, t)| v3_normalize(t.into()));
                let Some(tangent) = tangent else {
                    out.insert(key, ChFiDS_Other);
                    continue;
                };
                let mut normal_of = |face_i: usize| -> Option<[f64; 3]> {
                    let fid = *measure_order.faces.get(face_i)?;
                    let eid = *measure_order.edges.get(edge_idx)?;
                    let fu = (*face_uses.get(face_i)?)?;
                    let frame = face_normal_at_edge(&kernel, &mut kb, eid, fid, fu).ok()?;
                    let n = frame.normal.value;
                    Some([n.x, n.y, n.z])
                };
                let (Some(n1), Some(n2)) = (normal_of(*a), normal_of(*b)) else {
                    out.insert(key, ChFiDS_Other);
                    continue;
                };
                let cos_ang = v3_dot(n1, n2).clamp(-1.0, 1.0);
                let dihedral_rad = cos_ang.acos();
                if dihedral_rad <= angle_tol {
                    out.insert(key, ChFiDS_Tangential);
                    continue;
                }
                let face_forward = body.face_forward(*a);
                let edge_forward = e_rec
                    .uses
                    .iter()
                    .find(|u| u.face as usize == *a)
                    .and_then(|u| match body.brep.faces[*a].loops.get(u.r#loop as usize)? {
                        Loop::Edges { edges } => edges.get(u.position as usize).map(|oe| oe.forward),
                        Loop::Vertex { .. } => None,
                    })
                    .or_else(|| {
                        body.brep.faces[*a].loops.iter().find_map(|lp| match lp {
                            Loop::Edges { edges } => edges
                                .iter()
                                .find(|u| u.edge as usize == edge_idx)
                                .map(|u| u.forward),
                            Loop::Vertex { .. } => None,
                        })
                    });
                let Some(edge_forward) = edge_forward else {
                    out.insert(key, ChFiDS_Other);
                    continue;
                };
                let sign = v3_dot(v3_cross(n1, n2), tangent)
                    * if face_forward == edge_forward {
                        1.0
                    } else {
                        -1.0
                    };
                let concavity = if sign > 0.0 {
                    ChFiDS_Convex
                } else {
                    ChFiDS_Concave
                };
                out.insert(key, concavity);
            }
            [] => {}
        }
    }
    Ok(())
}

pub struct BRepOffset_ListOfInterval {
    items: Vec<BRepOffset_Interval>,
}

impl BRepOffset_ListOfInterval {
    pub fn Size(&self) -> i32 {
        self.items.len() as i32
    }
}

#[derive(Debug, Copy, Clone)]
pub struct BRepOffset_Interval {
    concavity: ChFiDS_TypeOfConcavity,
}

impl BRepOffset_Interval {
    pub fn Type(&self) -> ChFiDS_TypeOfConcavity {
        self.concavity
    }
}

pub struct BRepOffset_ListIteratorOfListOfInterval {
    items: Vec<BRepOffset_Interval>,
    index: usize,
}

impl BRepOffset_ListIteratorOfListOfInterval {
    pub fn new(list: &BRepOffset_ListOfInterval) -> Self {
        Self {
            items: list.items.clone(),
            index: 0,
        }
    }

    pub fn More(&self) -> bool {
        self.index < self.items.len()
    }

    pub fn Next(&mut self) {
        if self.index < self.items.len() {
            self.index += 1;
        }
    }

    pub fn Value(&self) -> OccResult<BRepOffset_Interval> {
        self.items.get(self.index).copied().ok_or_else(|| {
            OccError::Runtime(
                "BRepOffset_ListIteratorOfListOfInterval::Value: exhausted".into(),
            )
        })
    }
}
