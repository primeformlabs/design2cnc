//! Pure-Rust `OCC.Core.TopExp` (`TopExp_Explorer` and `topexp`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{v3_add, v3_cross, v3_norm, v3_normalize, v3_scale, v3_sub};
use crate::sc::BRep::BRep_Tool;
use crate::sc::TopAbs::{
    TopAbs_Compose, TopAbs_Orientation, TopAbs_ShapeEnum, TopAbs_FORWARD, TopAbs_REVERSED,
    TopAbs_SHAPE,
};
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopTools::{TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape};
use crate::sc::TopoDS::{
    next_unique_id, ShapeBody, ShapeKind, StandaloneEdgeData, TShapeId, TopoDS_Edge, TopoDS_Shape,
    TopoDS_Vertex,
};
use solidcore_record::brep::{Curve, Curve2, Loop, Shell, Surface};
use std::collections::HashMap;
use std::f64::consts::FRAC_PI_2;
use std::sync::{Arc, Mutex};

/// Synthesize (and cache on `body`) OCCT-compatible degenerate UV closing edges for singular
/// vertices on `Cone` apexes and `Sphere` poles where two consecutive loop edges meet at a
/// singular point with a UV gap `|u_end - u_start| > 1e-4`.
pub(crate) fn wire_edges_with_degenerated(
    body: &Arc<ShapeBody>,
    face_idx: usize,
    loop_idx: usize,
    loc: TopLoc_Location,
    ori: TopAbs_Orientation,
) -> Vec<TopoDS_Edge> {
    let mut out = Vec::new();
    let Some(face) = body.brep.faces.get(face_idx) else {
        return out;
    };
    let Some(Loop::Edges { edges }) = face.loops.get(loop_idx) else {
        return out;
    };

    let degen_list: Vec<(usize, Arc<StandaloneEdgeData>)> =
        if matches!(
            face.surface,
            Surface::Cone { .. } | Surface::Sphere { .. } | Surface::BallPatch { .. }
        ) {
            let mut guard = body.degen_edges.lock().unwrap_or_else(|e| e.into_inner());
            guard
                .entry((face_idx, loop_idx))
                .or_insert_with(|| compute_singular_closing_edges(body, face_idx, loop_idx))
                .clone()
        } else {
            Vec::new()
        };

    for (k, oe) in edges.iter().enumerate() {
        let e_ori = if oe.forward {
            TopAbs_FORWARD
        } else {
            TopAbs_REVERSED
        };
        out.push(TopoDS_Shape {
            kind: ShapeKind::Edge {
                body: Arc::clone(body),
                edge_idx: oe.edge as usize,
            },
            location: loc,
            orientation: TopAbs_Compose(ori, e_ori),
        });
        for (after_k, degen) in &degen_list {
            if *after_k == k {
                out.push(TopoDS_Shape {
                    kind: ShapeKind::StandaloneEdge(Arc::clone(degen)),
                    location: loc,
                    orientation: TopAbs_Compose(ori, TopAbs_FORWARD),
                });
            }
        }
    }
    out
}

fn compute_singular_closing_edges(
    body: &Arc<ShapeBody>,
    face_idx: usize,
    loop_idx: usize,
) -> Vec<(usize, Arc<StandaloneEdgeData>)> {
    let mut result = Vec::new();
    let Some(face) = body.brep.faces.get(face_idx) else {
        return result;
    };
    let Some(Loop::Edges { edges }) = face.loops.get(loop_idx) else {
        return result;
    };
    if edges.len() < 2 {
        return result;
    }

    // Collect singular 3D point(s) and their exact OCCT analytic V parameter.
    let mut singulars: Vec<([f64; 3], f64)> = Vec::new();
    match &face.surface {
        Surface::Cone {
            frame,
            radius_at_origin,
            half_angle,
        } => {
            let sa = half_angle.sin();
            let ta = half_angle.tan();
            if sa.abs() > 1e-12 && ta.abs() > 1e-12 {
                if let Some(z) = v3_normalize(v3_cross(frame.x_axis, frame.y_axis)) {
                    let apex = v3_add(frame.origin, v3_scale(z, -radius_at_origin / ta));
                    let v_apex = -radius_at_origin / sa;
                    singulars.push((apex, v_apex));
                }
            }
        }
        Surface::Sphere { frame, radius } => {
            if let Some(z) = v3_normalize(v3_cross(frame.x_axis, frame.y_axis)) {
                singulars.push((v3_add(frame.origin, v3_scale(z, *radius)), FRAC_PI_2));
                singulars.push((v3_add(frame.origin, v3_scale(z, -*radius)), -FRAC_PI_2));
            }
        }
        Surface::BallPatch { center, radius } => {
            singulars.push(([center[0], center[1], center[2] + *radius], FRAC_PI_2));
            singulars.push(([center[0], center[1], center[2] - *radius], -FRAC_PI_2));
        }
        _ => return result,
    }
    if singulars.is_empty() {
        return result;
    }

    let face_shape = TopoDS_Shape {
        kind: ShapeKind::Face {
            body: Arc::clone(body),
            face_idx,
        },
        location: TopLoc_Location::new(),
        orientation: TopAbs_FORWARD,
    };
    let face_tid = TShapeId::BodyFace(body.body_id, face_idx);
    let n = edges.len();

    for k in 0..n {
        let oe_a = &edges[k];
        let oe_b = &edges[(k + 1) % n];
        let (Some(ea), Some(eb)) = (
            body.brep.edges.get(oe_a.edge as usize),
            body.brep.edges.get(oe_b.edge as usize),
        ) else {
            continue;
        };
        let va_end = if oe_a.forward {
            ea.vertices[1]
        } else {
            ea.vertices[0]
        } as usize;
        let vb_start = if oe_b.forward {
            eb.vertices[0]
        } else {
            eb.vertices[1]
        } as usize;
        let (Some(v_a), Some(v_b)) = (
            body.brep.vertices.get(va_end),
            body.brep.vertices.get(vb_start),
        ) else {
            continue;
        };
        let tol = v_a.tolerance.max(v_b.tolerance).max(1e-2);
        if va_end != vb_start && v3_norm(v3_sub(v_a.point, v_b.point)) > tol {
            continue;
        }
        let Some(&(_, v_sing)) = singulars
            .iter()
            .find(|&&(sp, _)| v3_norm(v3_sub(v_a.point, sp)) <= tol)
        else {
            continue;
        };

        let edge_a_shape = TopoDS_Shape {
            kind: ShapeKind::Edge {
                body: Arc::clone(body),
                edge_idx: oe_a.edge as usize,
            },
            location: TopLoc_Location::new(),
            orientation: if oe_a.forward {
                TopAbs_FORWARD
            } else {
                TopAbs_REVERSED
            },
        };
        let edge_b_shape = TopoDS_Shape {
            kind: ShapeKind::Edge {
                body: Arc::clone(body),
                edge_idx: oe_b.edge as usize,
            },
            location: TopLoc_Location::new(),
            orientation: if oe_b.forward {
                TopAbs_FORWARD
            } else {
                TopAbs_REVERSED
            },
        };
        let (Ok((Some(ca), t0a, t1a)), Ok((Some(cb), t0b, t1b))) = (
            BRep_Tool::CurveOnSurface(&edge_a_shape, &face_shape),
            BRep_Tool::CurveOnSurface(&edge_b_shape, &face_shape),
        ) else {
            continue;
        };
        // Step slightly inward from the singular apex/pole so azimuthal angle U is well-defined.
        let eps = 1e-3;
        let ta = if oe_a.forward {
            t1a - eps * (t1a - t0a)
        } else {
            t0a + eps * (t1a - t0a)
        };
        let tb = if oe_b.forward {
            t0b + eps * (t1b - t0b)
        } else {
            t1b - eps * (t1b - t0b)
        };
        let (Ok(pa), Ok(pb)) = (ca.Value(ta), cb.Value(tb)) else {
            continue;
        };
        let u_a = pa.X();
        let u_b = pb.X();
        let du = (u_b - u_a).abs();
        if du <= 1e-4 {
            continue;
        }

        let v_shape = TopoDS_Shape {
            kind: ShapeKind::Vertex {
                body: Arc::clone(body),
                vertex_idx: va_end,
            },
            location: TopLoc_Location::new(),
            orientation: TopAbs_FORWARD,
        };
        let pcurve = Curve2::Spline {
            knots: vec![0.0, 0.0, du, du],
            points: vec![[u_a, v_sing], [u_b, v_sing]],
        };
        let mut pcurves = HashMap::new();
        pcurves.insert(face_tid, (pcurve, 0.0, du));
        let degen = Arc::new(StandaloneEdgeData {
            id: next_unique_id(),
            curve: Curve::Line {
                start: v_a.point,
                end: v_a.point,
            },
            interval: [0.0, du],
            vertices: [v_shape.clone(), v_shape],
            tolerance: v_a.tolerance.max(1e-7),
            degenerated: true,
            pcurves: Mutex::new(pcurves),
        });
        result.push((k, degen));
    }
    result
}

fn direct_children(shape: &TopoDS_Shape) -> Vec<TopoDS_Shape> {
    let loc = shape.location;
    let ori = shape.orientation;
    let mut out = Vec::new();
    match &shape.kind {
        ShapeKind::Null | ShapeKind::Vertex { .. } | ShapeKind::StandaloneVertex { .. } => {}
        ShapeKind::Compound { children, .. } => {
            for ch in children {
                out.push(TopoDS_Shape {
                    kind: ch.kind.clone(),
                    location: loc.Multiplied(&ch.location),
                    orientation: TopAbs_Compose(ori, ch.orientation),
                });
            }
        }
        ShapeKind::CompSolid { solids, .. } => {
            for s in solids {
                out.push(TopoDS_Shape {
                    kind: s.kind.clone(),
                    location: loc.Multiplied(&s.location),
                    orientation: TopAbs_Compose(ori, s.orientation),
                });
            }
        }
        ShapeKind::Solid { body, region_idx } => {
            if let Some(region) = body.brep.regions.get(*region_idx) {
                for &shell_idx in &region.shells {
                    out.push(TopoDS_Shape {
                        kind: ShapeKind::Shell {
                            body: Arc::clone(body),
                            shell_idx: shell_idx as usize,
                        },
                        location: loc,
                        orientation: ori,
                    });
                }
            }
        }
        ShapeKind::Shell { body, shell_idx } => {
            if let Some(shell) = body.brep.shells.get(*shell_idx) {
                match shell {
                    Shell::Faces { faces, wires } => {
                        for of in faces {
                            let f_ori = if of.forward {
                                TopAbs_FORWARD
                            } else {
                                TopAbs_REVERSED
                            };
                            out.push(TopoDS_Shape {
                                kind: ShapeKind::Face {
                                    body: Arc::clone(body),
                                    face_idx: of.face as usize,
                                },
                                location: loc,
                                orientation: TopAbs_Compose(ori, f_ori),
                            });
                        }
                        for &edge_idx in wires {
                            out.push(TopoDS_Shape {
                                kind: ShapeKind::Edge {
                                    body: Arc::clone(body),
                                    edge_idx: edge_idx as usize,
                                },
                                location: loc,
                                orientation: ori,
                            });
                        }
                    }
                    Shell::Wire { edges } => {
                        for &edge_idx in edges {
                            out.push(TopoDS_Shape {
                                kind: ShapeKind::Edge {
                                    body: Arc::clone(body),
                                    edge_idx: edge_idx as usize,
                                },
                                location: loc,
                                orientation: ori,
                            });
                        }
                    }
                    Shell::Vertex { vertex } => {
                        out.push(TopoDS_Shape {
                            kind: ShapeKind::Vertex {
                                body: Arc::clone(body),
                                vertex_idx: *vertex as usize,
                            },
                            location: loc,
                            orientation: ori,
                        });
                    }
                }
            }
        }
        ShapeKind::Face { body, face_idx } => {
            if let Some(face) = body.brep.faces.get(*face_idx) {
                for (loop_idx, lp) in face.loops.iter().enumerate() {
                    match lp {
                        Loop::Edges { .. } => {
                            out.push(TopoDS_Shape {
                                kind: ShapeKind::Wire {
                                    body: Arc::clone(body),
                                    face_idx: *face_idx,
                                    loop_idx,
                                },
                                location: loc,
                                orientation: ori,
                            });
                        }
                        Loop::Vertex { vertex } => {
                            out.push(TopoDS_Shape {
                                kind: ShapeKind::Vertex {
                                    body: Arc::clone(body),
                                    vertex_idx: *vertex as usize,
                                },
                                location: loc,
                                orientation: ori,
                            });
                        }
                    }
                }
            }
        }
        ShapeKind::Wire {
            body,
            face_idx,
            loop_idx,
        } => {
            out.extend(wire_edges_with_degenerated(body, *face_idx, *loop_idx, loc, ori));
        }
        ShapeKind::Edge { body, edge_idx } => {
            if let Some(edge) = body.brep.edges.get(*edge_idx) {
                out.push(TopoDS_Shape {
                    kind: ShapeKind::Vertex {
                        body: Arc::clone(body),
                        vertex_idx: edge.vertices[0] as usize,
                    },
                    location: loc,
                    orientation: TopAbs_Compose(ori, TopAbs_FORWARD),
                });
                out.push(TopoDS_Shape {
                    kind: ShapeKind::Vertex {
                        body: Arc::clone(body),
                        vertex_idx: edge.vertices[1] as usize,
                    },
                    location: loc,
                    orientation: TopAbs_Compose(ori, TopAbs_REVERSED),
                });
            }
        }
        ShapeKind::StandaloneShell { faces, .. } => {
            for f in faces {
                out.push(TopoDS_Shape {
                    kind: f.kind.clone(),
                    location: loc.Multiplied(&f.location),
                    orientation: TopAbs_Compose(ori, f.orientation),
                });
            }
        }
        ShapeKind::StandaloneFace(f) => {
            for w in &f.wires {
                out.push(TopoDS_Shape {
                    kind: w.kind.clone(),
                    location: loc.Multiplied(&w.location),
                    orientation: TopAbs_Compose(ori, w.orientation),
                });
            }
        }
        ShapeKind::StandaloneWire { edges, .. } => {
            for e in edges {
                out.push(TopoDS_Shape {
                    kind: e.kind.clone(),
                    location: loc.Multiplied(&e.location),
                    orientation: TopAbs_Compose(ori, e.orientation),
                });
            }
        }
        ShapeKind::StandaloneEdge(e) => {
            out.push(TopoDS_Shape {
                kind: e.vertices[0].kind.clone(),
                location: loc.Multiplied(&e.vertices[0].location),
                orientation: TopAbs_Compose(ori, TopAbs_FORWARD),
            });
            out.push(TopoDS_Shape {
                kind: e.vertices[1].kind.clone(),
                location: loc.Multiplied(&e.vertices[1].location),
                orientation: TopAbs_Compose(ori, TopAbs_REVERSED),
            });
        }
    }
    out
}

fn collect_explored(
    shape: &TopoDS_Shape,
    to_find: TopAbs_ShapeEnum,
    to_avoid: TopAbs_ShapeEnum,
    depth: i32,
    out: &mut Vec<(TopoDS_Shape, i32)>,
) {
    if shape.IsNull() {
        return;
    }
    let st = shape.ShapeType();
    if st == to_find {
        out.push((shape.clone(), depth));
        return;
    }
    if to_avoid != TopAbs_SHAPE && st == to_avoid {
        return;
    }
    // Prune traversal once we are strictly below the target topological rank.
    if (st as i32) > (to_find as i32) && to_find != TopAbs_SHAPE {
        return;
    }
    for ch in direct_children(shape) {
        collect_explored(&ch, to_find, to_avoid, depth + 1, out);
    }
}

pub struct TopExp_Explorer {
    items: Vec<(TopoDS_Shape, i32)>,
    index: usize,
}

impl TopExp_Explorer {
    pub fn new(shape: &TopoDS_Shape, to_find: TopAbs_ShapeEnum) -> OccResult<Self> {
        Self::new_avoid(shape, to_find, TopAbs_SHAPE)
    }

    pub fn new_avoid(
        shape: &TopoDS_Shape,
        to_find: TopAbs_ShapeEnum,
        to_avoid: TopAbs_ShapeEnum,
    ) -> OccResult<Self> {
        let mut items = Vec::new();
        collect_explored(shape, to_find, to_avoid, 0, &mut items);
        Ok(Self { items, index: 0 })
    }

    pub fn More(&self) -> bool {
        self.index < self.items.len()
    }

    pub fn Next(&mut self) {
        if self.index < self.items.len() {
            self.index += 1;
        }
    }

    pub fn Current(&self) -> OccResult<TopoDS_Shape> {
        self.items
            .get(self.index)
            .map(|(s, _)| s.clone())
            .ok_or_else(|| OccError::Runtime("TopExp_Explorer::Current: exhausted".into()))
    }

    pub fn ReInit(&mut self) {
        self.index = 0;
    }

    pub fn Depth(&self) -> i32 {
        self.items.get(self.index).map_or(0, |(_, d)| *d)
    }
}

pub struct topexp;

impl topexp {
    pub fn MapShapes(
        shape: &TopoDS_Shape,
        t: TopAbs_ShapeEnum,
        map: &mut TopTools_IndexedMapOfShape,
    ) -> OccResult<()> {
        let mut exp = TopExp_Explorer::new(shape, t)?;
        while exp.More() {
            let cur = exp.Current()?;
            map.Add(&cur)?;
            exp.Next();
        }
        Ok(())
    }

    pub fn MapShapesAndAncestors(
        shape: &TopoDS_Shape,
        ts: TopAbs_ShapeEnum,
        ta: TopAbs_ShapeEnum,
        map: &mut TopTools_IndexedDataMapOfShapeListOfShape,
    ) -> OccResult<()> {
        // First map all subshapes inside ancestors (matching OCCT TopExp::MapShapesAndAncestors).
        let mut anc_map = TopTools_IndexedMapOfShape::new();
        Self::MapShapes(shape, ta, &mut anc_map)?;
        for i in 1..=anc_map.Size() {
            let anc = anc_map.FindKey(i)?;
            let mut sub_exp = TopExp_Explorer::new(&anc, ts)?;
            while sub_exp.More() {
                let sub = sub_exp.Current()?;
                map.add_pair(&sub, &anc);
                sub_exp.Next();
            }
        }
        // Also ensure any orphan `ts` shapes not under `ta` appear with an empty list.
        let mut free_exp = TopExp_Explorer::new_avoid(shape, ts, ta)?;
        while free_exp.More() {
            let sub = free_exp.Current()?;
            map.ensure_key(&sub);
            free_exp.Next();
        }
        Ok(())
    }

    pub fn FirstVertex(edge: &TopoDS_Edge, cum_ori: bool) -> OccResult<TopoDS_Vertex> {
        let reversed = cum_ori && edge.Orientation() == TopAbs_REVERSED;
        edge_endpoint(edge, if reversed { 1 } else { 0 })
    }

    pub fn LastVertex(edge: &TopoDS_Edge, cum_ori: bool) -> OccResult<TopoDS_Vertex> {
        let reversed = cum_ori && edge.Orientation() == TopAbs_REVERSED;
        edge_endpoint(edge, if reversed { 0 } else { 1 })
    }
}

fn edge_endpoint(edge: &TopoDS_Edge, idx: usize) -> OccResult<TopoDS_Vertex> {
    let ori = if idx == 0 {
        TopAbs_FORWARD
    } else {
        TopAbs_REVERSED
    };
    match &edge.kind {
        ShapeKind::Edge { body, edge_idx } => {
            let e = body.brep.edges.get(*edge_idx).ok_or_else(|| {
                OccError::Runtime(format!("topexp vertex: edge {edge_idx} out of range"))
            })?;
            Ok(TopoDS_Shape {
                kind: ShapeKind::Vertex {
                    body: Arc::clone(body),
                    vertex_idx: e.vertices[idx] as usize,
                },
                location: edge.location,
                orientation: ori,
            })
        }
        ShapeKind::StandaloneEdge(e) => Ok(TopoDS_Shape {
            kind: e.vertices[idx].kind.clone(),
            location: edge.location.Multiplied(&e.vertices[idx].location),
            orientation: ori,
        }),
        _ => Err(OccError::Runtime("topexp vertex: shape is not an edge".into())),
    }
}
