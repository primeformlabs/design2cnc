//! Pure-Rust `OCC.Core.STEPControl` (`STEPControl_Reader`, `STEPControl_Writer`,
//! `STEPControl_StepModelType`) powered by `solidcore-step` + `solidcore-ops`.

#![allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    dead_code
)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::gp_Trsf;
use crate::sc::IFSelect::{IFSelect_RetDone, IFSelect_RetError, IFSelect_ReturnStatus};
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, StepShapeMeta, TopoDS_Shape};
use solidcore::kernel::CancelToken;
use solidcore::surface::surface::p4::NoObject;
use solidcore::surface::surface::p5::DropPointOptions;
use solidcore::topology::{edge, EdgeId};
use solidcore::Kernel;
use solidcore_convert::brep::{to_kernel_with_bare_uses, to_record};
use solidcore_ops::pcurve::{self, TrimFace, Trims};
use solidcore_ops::step_assembly::placed_bodies;
use solidcore_ops::Body;
use solidcore_record::brep::{
    check_curve2, Brep, Budget, Curve2, Edge, EdgeUseRef, Face, Loop, OrientedEdge, OrientedFace,
    Region, Shell, Vertex, VERSION,
};
use solidcore_record::step::product as structure;
#[cfg(feature = "solid-modeling")]
use solidcore_step::write::product::{self as step_write, ExportBody, Header};
use solidcore_step::{p21, topology};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::{Arc, Mutex};

const TRIM_FUEL: u64 = 500_000;
const IDENTITY_4X4: [[f64; 4]; 4] = solidcore::geom::step_matrix::IDENTITY;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum STEPControl_StepModelType {
    STEPControl_AsIs = 0,
    STEPControl_ManifoldSolidBrep = 1,
    STEPControl_BrepWithVoids = 2,
    STEPControl_FacetedBrep = 3,
    STEPControl_FacetedBrepAndBrepWithVoids = 4,
    STEPControl_ShellBasedSurfaceModel = 5,
    STEPControl_GeometricCurveSet = 6,
    STEPControl_Hybrid = 7,
}

pub const STEPControl_AsIs: STEPControl_StepModelType = STEPControl_StepModelType::STEPControl_AsIs;

struct KernelTrims;

fn cover_gaps(
    kernel: &Kernel,
    body: &mut solidcore::Brep,
    bare_edges: impl Iterator<Item = EdgeId>,
) -> Result<(), String> {
    let face = body.face_list()[0];
    for edge_id in bare_edges {
        let face = body.face(face).map_err(|error| error.to_string())?;
        let Some(surface) = &face.surface else {
            return Err("kernel trim face has no surface".into());
        };
        let Some(curve) =
            edge::evaluation_curve(body, edge_id).map_err(|error| error.to_string())?
        else {
            return Err("kernel trim edge has no curve".into());
        };
        let interval = body
            .edge(edge_id)
            .map_err(|error| error.to_string())?
            .interval;
        let domain = &face.uv_domain;
        let mut gap = 0.0_f64;
        for station in 0..=8 {
            let point = curve
                .evaluate_point(kernel, interval.evaluate(f64::from(station) / 8.0))
                .map_err(|error| error.to_string())?;
            let drop = surface
                .drop_point::<NoObject>(kernel, point, domain, &DropPointOptions::default())
                .map_err(|error| error.to_string())?;
            if drop.success {
                let foot = surface
                    .evaluate_point(kernel, drop.result_uv)
                    .map_err(|error| error.to_string())?;
                gap = gap.max(point.distance(foot));
            }
        }
        if gap > solidcore_step::topology::MAX_FIT_TOLERANCE {
            return Err(format!("edge-to-surface gap {gap:.6} mm exceeds 1 mm"));
        }
        edge::set_tolerance(body, edge_id, gap, true, true).map_err(|error| error.to_string())?;
    }
    Ok(())
}

impl Trims for KernelTrims {
    fn trims(&self, face: &TrimFace<'_>) -> Result<Vec<Vec<Curve2>>, String> {
        let mut bare = Vec::new();
        let mut edges: Vec<_> = face
            .edges
            .iter()
            .map(|edge| Edge {
                curve: edge.curve.clone(),
                nurbs: edge.nurbs.cloned(),
                interval: edge.interval,
                vertices: edge.vertices,
                tolerance: edge.tolerance,
                uses: Vec::new(),
            })
            .collect();
        let loops = face
            .loops
            .iter()
            .enumerate()
            .map(|(l, uses)| {
                uses.iter()
                    .enumerate()
                    .map(|(i, usage)| {
                        let edge = &mut edges[usage.edge as usize];
                        let pcurve = usage
                            .pcurve
                            .clone()
                            .or_else(|| {
                                pcurve::folded_pcurve(
                                    face.surface,
                                    face.nurbs,
                                    edge.nurbs.as_ref().unwrap_or(&edge.curve),
                                    edge.interval,
                                )
                                .filter(|c| check_curve2(c, &mut Budget::input()).is_ok())
                            })
                            .unwrap_or_else(|| {
                                bare.push((0, l as u32, i as u32));
                                let [lo, hi] = edge.interval;
                                Curve2::Spline {
                                    knots: vec![lo, lo, hi, hi],
                                    points: vec![[0.0; 2]; 2],
                                }
                            });
                        edge.uses.push(EdgeUseRef {
                            face: 0,
                            r#loop: l as u32,
                            position: i as u32,
                            upper: !usage.forward,
                        });
                        OrientedEdge {
                            edge: usage.edge,
                            forward: usage.forward,
                            pcurve,
                        }
                    })
                    .collect::<Vec<_>>()
            })
            .collect::<Vec<_>>();
        let mut result: Vec<Vec<Curve2>> = loops
            .iter()
            .map(|uses| uses.iter().map(|usage| usage.pcurve.clone()).collect())
            .collect();
        if bare.is_empty() {
            return Ok(result);
        }
        let record = Brep {
            version: VERSION,
            tolerance: face.tolerance,
            regions: vec![Region {
                shells: vec![0],
                void: false,
            }],
            shells: vec![Shell::Faces {
                faces: vec![OrientedFace {
                    face: 0,
                    forward: true,
                }],
                wires: Vec::new(),
            }],
            faces: vec![Face {
                surface: face.surface.clone(),
                nurbs: face.nurbs.cloned(),
                domain: face.domain,
                loops: loops
                    .iter()
                    .map(|edges| Loop::Edges {
                        edges: edges.clone(),
                    })
                    .collect(),
            }],
            edges,
            vertices: face
                .vertices
                .iter()
                .enumerate()
                .map(|(i, &point)| Vertex {
                    point,
                    tolerance: face
                        .vertex_tolerances
                        .get(i)
                        .copied()
                        .unwrap_or(face.tolerance),
                })
                .collect(),
        };
        let fit = |precover| {
            let mut kernel = Kernel::default();
            kernel.set_cancel_token(CancelToken::with_fuel(TRIM_FUEL));
            let (mut body, input_order) =
                to_kernel_with_bare_uses(&mut kernel, &record, true, &bare)
                    .map_err(|error| error.to_string())?;
            if precover {
                let mut seen = HashSet::new();
                let bare_edges = bare
                    .iter()
                    .map(|&(_, l, i)| {
                        input_order.edges[loops[l as usize][i as usize].edge as usize]
                    })
                    .filter(|&edge| seen.insert(edge));
                cover_gaps(&kernel, &mut body, bare_edges)?;
            }
            let (made, order) = kernel
                .with_sampled_trim_raise(|kernel| to_record(kernel, &mut body))
                .map_err(|error| error.to_string())?;
            Ok::<_, String>((made, order, input_order))
        };
        let (made, order, input_order) = fit(false).or_else(|_| fit(true))?;
        let mut fitted = HashMap::new();
        for l in &made.faces[0].loops {
            if let Loop::Edges { edges } = l {
                for usage in edges {
                    let key = (order.edges[usage.edge as usize], usage.forward);
                    if fitted.insert(key, usage).is_some() {
                        return Err("kernel trim returned a repeated oriented edge use".into());
                    }
                }
            }
        }
        for (_, l, i) in bare {
            let (l, i) = (l as usize, i as usize);
            let usage = &loops[l][i];
            let key = (input_order.edges[usage.edge as usize], usage.forward);
            let fitted = fitted
                .get(&key)
                .ok_or_else(|| format!("kernel trim lost edge use {l}/{i}"))?;
            let from = made.edges[fitted.edge as usize].interval;
            let to = record.edges[usage.edge as usize].interval;
            let mut pcurve = fitted.pcurve.clone();
            if from != to {
                let (Curve2::Spline { knots, .. } | Curve2::RationalSpline { knots, .. }) =
                    &mut pcurve;
                let scale = (to[1] - to[0]) / (from[1] - from[0]);
                for knot in knots {
                    *knot = if *knot == from[1] {
                        to[1]
                    } else {
                        to[0] + (*knot - from[0]) * scale
                    };
                }
            }
            result[l][i] = pcurve;
        }
        Ok(result)
    }
}

#[derive(Default)]
pub(crate) struct StepReadState {
    pub(crate) exchange: Option<Arc<p21::Exchange>>,
    pub(crate) shapes: Vec<TopoDS_Shape>,
    pub(crate) one_shape: TopoDS_Shape,
    /// Ordered table of `(step_entity_id, Option<TopoDS_Shape>)` for `TransferBRep`.
    pub(crate) entities: Vec<(i32, Option<TopoDS_Shape>)>,
    /// Quick lookup from STEP `#id` -> transferred `TopoDS_Shape` (e.g. `ADVANCED_FACE` -> `TopoDS_Face`).
    pub(crate) shape_by_step_id: HashMap<u64, TopoDS_Shape>,
}

#[derive(Clone)]
pub struct STEPControl_Reader {
    pub(crate) state: Arc<Mutex<StepReadState>>,
}

impl Default for STEPControl_Reader {
    fn default() -> Self {
        Self::new()
    }
}

impl STEPControl_Reader {
    pub fn new() -> Self {
        Self {
            state: Arc::new(Mutex::new(StepReadState::default())),
        }
    }

    pub fn try_new() -> OccResult<Self> {
        Ok(Self::new())
    }

    /// Parse raw ISO-10303-21 STEP bytes directly from memory without touching the filesystem.
    pub fn ReadBytes(&mut self, bytes: &[u8]) -> OccResult<IFSelect_ReturnStatus> {
        let text = String::from_utf8_lossy(bytes);
        let exchange = match p21::parse(text.trim_start_matches('\u{feff}')) {
            Ok(ex) => ex,
            Err(_) => return Ok(IFSelect_RetError),
        };
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.exchange = Some(Arc::new(exchange));
        st.shapes.clear();
        st.one_shape = TopoDS_Shape::new();
        st.entities.clear();
        st.shape_by_step_id.clear();
        Ok(IFSelect_RetDone)
    }

    pub fn ReadFile(&mut self, path: &str) -> OccResult<IFSelect_ReturnStatus> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let bytes = match std::fs::read(path) {
                Ok(b) => b,
                Err(_) => return Ok(IFSelect_RetError),
            };
            self.ReadBytes(&bytes)
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = path;
            Ok(IFSelect_RetError)
        }
    }

    pub fn TransferRoots(&mut self) -> OccResult<i32> {
        let exchange = {
            let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
            st.exchange.clone()
        };
        let Some(exchange) = exchange else {
            return Err(OccError::Runtime(
                "STEPControl_Reader::TransferRoots: no STEP file read".into(),
            ));
        };

        let read = topology::read_solids_with(&exchange, &KernelTrims);
        let mut solids_map: BTreeMap<u64, topology::Solid> = read
            .solids
            .into_iter()
            .map(|s| (s.item, s))
            .collect();

        // Also try reading loose topology roots if representation-based reading found nothing.
        if solids_map.is_empty() {
            let ctx = solidcore_step::units::Context::default();
            for id in topology::roots(&exchange) {
                if let Ok(s) = topology::read_solid_with(&exchange, id, ctx, &KernelTrims) {
                    solids_map.insert(id, s);
                }
            }
        }

        // Convert each unique solid into a ShapeBody once.
        let mut source_bodies: BTreeMap<u64, Arc<ShapeBody>> = BTreeMap::new();
        for (&id, solid) in &solids_map {
            let meta = Arc::new(StepShapeMeta {
                item_id: solid.item,
                name: solid.name.clone(),
                face_origin: solid.face_origin.clone(),
                edge_origin: solid.edge_origin.clone(),
                sheet: solid.sheet,
            });
            let body = match Body::from_record(&solid.brep, true)
                .or_else(|_| Body::from_record(&solid.brep, false))
            {
                Ok((kbody, order)) => {
                    ShapeBody::from_body_and_record(kbody, order, solid.brep.clone(), Some(meta))
                }
                Err(_) => ShapeBody::from_brep(solid.brep.clone(), Some(meta)),
            };
            source_bodies.insert(id, body);
        }

        // Resolve assembly placements if product structure exists.
        let mut placed_shapes: Vec<(TopoDS_Shape, Arc<ShapeBody>, TopLoc_Location)> = Vec::new();
        if let Ok(prod) = structure::read(&exchange) {
            if let Ok(placed) = placed_bodies(&prod) {
                for p in placed {
                    for piece in topology::items(&exchange, p.entity) {
                        if let Some(sb) = source_bodies.get(&piece) {
                            let mut shape = TopoDS_Shape::from_body(Arc::clone(sb));
                            let loc = if p.transform == IDENTITY_4X4 {
                                TopLoc_Location::new()
                            } else {
                                TopLoc_Location::from_trsf(&gp_Trsf::from_solidcore_matrix(
                                    &p.transform,
                                ))
                            };
                            if !loc.IsIdentity() {
                                shape = shape.Located(&loc);
                            }
                            placed_shapes.push((shape, Arc::clone(sb), loc));
                        }
                    }
                }
            }
        }
        if placed_shapes.is_empty() {
            for sb in source_bodies.values() {
                let shape = TopoDS_Shape::from_body(Arc::clone(sb));
                placed_shapes.push((shape, Arc::clone(sb), TopLoc_Location::new()));
            }
        }

        let unit_scale = structure::read(&exchange)
            .ok()
            .and_then(|prod| {
                prod.representations
                    .iter()
                    .find(|r| {
                        r.items
                            .iter()
                            .any(|i| matches!(i.kind, structure::ItemKind::Body(_)))
                    })
                    .map(|r| r.units.units.len)
            })
            .unwrap_or(1.0);

        let mut entities: Vec<(i32, Option<TopoDS_Shape>)> = Vec::new();
        let mut shape_by_step_id: HashMap<u64, TopoDS_Shape> = HashMap::new();
        for (shape, sb, loc) in &placed_shapes {
            if let Some(meta) = &sb.step_meta {
                if !shape_by_step_id.contains_key(&meta.item_id) {
                    shape_by_step_id.insert(meta.item_id, shape.clone());
                    entities.push((meta.item_id as i32, Some(shape.clone())));
                }
                for (face_idx, &step_face_id) in meta.face_origin.iter().enumerate() {
                    if step_face_id > 0 && !shape_by_step_id.contains_key(&step_face_id) {
                        let ori = if sb.face_forward(face_idx) {
                            crate::sc::TopAbs::TopAbs_FORWARD
                        } else {
                            crate::sc::TopAbs::TopAbs_REVERSED
                        };
                        let face_shape = TopoDS_Shape {
                            kind: ShapeKind::Face {
                                body: Arc::clone(sb),
                                face_idx,
                            },
                            location: *loc,
                            orientation: ori,
                        };
                        shape_by_step_id.insert(step_face_id, face_shape.clone());
                        entities.push((step_face_id as i32, Some(face_shape.clone())));

                        // If SolidCore recorded an ORIENTED_FACE origin, also register its
                        // underlying ADVANCED_FACE so AP242 PMI referencing either entity resolves.
                        let mut cur = step_face_id;
                        for _ in 0..4 {
                            let Some(ent) = exchange.get(cur) else {
                                break;
                            };
                            if ent.name() == "ORIENTED_FACE" {
                                if let Some(inner) = ent.params().get(2).and_then(|p| p.as_ref_id())
                                {
                                    cur = inner;
                                    if !shape_by_step_id.contains_key(&cur) {
                                        shape_by_step_id.insert(cur, face_shape.clone());
                                        entities.push((cur as i32, Some(face_shape.clone())));
                                    }
                                    continue;
                                }
                            }
                            break;
                        }
                    }
                }
                // Map STEP EDGE_CURVE entities directly from SolidCore's authoritative
                // `edge_origin` table (handling split edges as a compound of B-Rep edges).
                let mut edges_by_origin: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
                for (edge_idx, &opt_step_edge_id) in meta.edge_origin.iter().enumerate() {
                    if let Some(step_edge_id) = opt_step_edge_id.filter(|&id| id > 0) {
                        edges_by_origin
                            .entry(step_edge_id)
                            .or_default()
                            .push(edge_idx);
                    }
                }
                for (step_edge_id, edge_indices) in edges_by_origin {
                    if shape_by_step_id.contains_key(&step_edge_id) {
                        continue;
                    }
                    let edge_shape = if edge_indices.len() == 1 {
                        TopoDS_Shape {
                            kind: ShapeKind::Edge {
                                body: Arc::clone(sb),
                                edge_idx: edge_indices[0],
                            },
                            location: *loc,
                            orientation: crate::sc::TopAbs::TopAbs_FORWARD,
                        }
                    } else {
                        let parts: Vec<TopoDS_Shape> = edge_indices
                            .iter()
                            .map(|&edge_idx| TopoDS_Shape {
                                kind: ShapeKind::Edge {
                                    body: Arc::clone(sb),
                                    edge_idx,
                                },
                                location: *loc,
                                orientation: crate::sc::TopAbs::TopAbs_FORWARD,
                            })
                            .collect();
                        TopoDS_Shape::from_compound(parts)
                    };
                    shape_by_step_id.insert(step_edge_id, edge_shape.clone());
                    entities.push((step_edge_id as i32, Some(edge_shape)));
                }
                for (face_idx, &step_face_id) in meta.face_origin.iter().enumerate() {
                    // Register VERTEX_POINT entities (and fallback EDGE_CURVE entities when
                    // `edge_origin` is empty after seam completion) belonging to this face.
                    if step_face_id > 0 {
                        register_face_step_edges_and_vertices(
                            &exchange,
                            unit_scale,
                            step_face_id,
                            sb,
                            face_idx,
                            *loc,
                            &mut shape_by_step_id,
                            &mut entities,
                        );
                    }
                }
            }
        }

        let shapes: Vec<TopoDS_Shape> = placed_shapes.into_iter().map(|(s, _, _)| s).collect();
        let one_shape = match shapes.len() {
            0 => TopoDS_Shape::new(),
            1 => shapes[0].clone(),
            _ => TopoDS_Shape::from_compound(shapes.clone()),
        };

        let count = shapes.len() as i32;
        let mut st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.shapes = shapes;
        st.one_shape = one_shape;
        st.entities = entities;
        st.shape_by_step_id = shape_by_step_id;
        Ok(count)
    }

    pub fn OneShape(&self) -> OccResult<TopoDS_Shape> {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        Ok(st.one_shape.clone())
    }

    pub fn NbShapes(&self) -> i32 {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.shapes.len() as i32
    }

    /// 1-based OCCT index.
    pub fn Shape(&self, num: i32) -> OccResult<TopoDS_Shape> {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let i = usize::try_from(num - 1)
            .map_err(|_| OccError::Runtime(format!("STEPControl_Reader::Shape invalid {num}")))?;
        st.shapes
            .get(i)
            .cloned()
            .ok_or_else(|| OccError::Runtime(format!("STEPControl_Reader::Shape {num} out of range")))
    }

    pub(crate) fn model_nb_entities(&self) -> i32 {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        st.entities.len() as i32
    }

    pub(crate) fn entity_ident_label(&self, entity_num: i32) -> Option<i32> {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let i = usize::try_from(entity_num - 1).ok()?;
        st.entities.get(i).map(|(id, _)| *id)
    }

    pub(crate) fn entity_shape(&self, entity_num: i32) -> OccResult<Option<TopoDS_Shape>> {
        let st = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let i = usize::try_from(entity_num - 1).map_err(|_| {
            OccError::Runtime(format!(
                "transferbrep::ShapeResult invalid entity_num {entity_num}"
            ))
        })?;
        Ok(st.entities.get(i).and_then(|(_, s)| s.clone()))
    }
}

pub struct STEPControl_Writer {
    bodies: Vec<(String, Arc<ShapeBody>)>,
    last_step_text: Option<String>,
}

impl Default for STEPControl_Writer {
    fn default() -> Self {
        Self::new()
    }
}

impl STEPControl_Writer {
    pub fn new() -> Self {
        Self {
            bodies: Vec::new(),
            last_step_text: None,
        }
    }

    pub fn try_new() -> OccResult<Self> {
        Ok(Self::new())
    }

    pub fn Transfer(
        &mut self,
        shape: &TopoDS_Shape,
        _mode: STEPControl_StepModelType,
    ) -> OccResult<IFSelect_ReturnStatus> {
        let mut found = Vec::new();
        shape.collect_bodies(&mut found);
        if found.is_empty() {
            return Ok(IFSelect_RetError);
        }
        for (idx, (sb, loc)) in found.into_iter().enumerate() {
            let placed = if loc.IsIdentity() {
                sb
            } else {
                sb.transformed(&loc.Transformation())?
            };
            let name = placed
                .step_meta
                .as_ref()
                .map(|m| m.name.clone())
                .filter(|n| !n.is_empty())
                .unwrap_or_else(|| format!("Part_{}", self.bodies.len() + idx + 1));
            self.bodies.push((name, placed));
        }
        self.last_step_text = None;
        Ok(IFSelect_RetDone)
    }

    fn build_step_text(&mut self, file_name: &str) -> OccResult<String> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = file_name;
            return Err(OccError::Runtime(
                "STEPControl_Writer disabled without solid-modeling feature".into(),
            ));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let export: Vec<ExportBody<'_>> = self
            .bodies
            .iter()
            .map(|(name, sb)| ExportBody {
                name: name.clone(),
                record: &sb.brep,
                color: None,
                faces: Vec::new(),
                layer: String::new(),
                material: None,
            })
            .collect();
        let header = Header {
            file_name: file_name.to_string(),
            originating_system: "step-classifier-solidcore".to_string(),
            ..Header::default()
        };
        let text = step_write::bodies(export, &header)
            .map_err(|e| OccError::Runtime(format!("STEPControl_Writer export failed: {e}")))?;
        self.last_step_text = Some(text.clone());
        Ok(text)
        }
    }

    pub fn write_to_bytes(&mut self, file_name: &str) -> OccResult<Vec<u8>> {
        if self.bodies.is_empty() {
            return Err(OccError::Runtime(
                "STEPControl_Writer has no transferred shapes".into(),
            ));
        }
        self.build_step_text(file_name).map(String::into_bytes)
    }

    pub fn Write(&mut self, path: &str) -> OccResult<IFSelect_ReturnStatus> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            if self.bodies.is_empty() {
                return Ok(IFSelect_RetError);
            }
            let fname = std::path::Path::new(path)
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("export.step")
                .to_string();
            let text = self.build_step_text(&fname)?;
            std::fs::write(path, text)
                .map_err(|e| OccError::Runtime(format!("STEPControl_Writer::Write {path}: {e}")))?;
            Ok(IFSelect_RetDone)
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = path;
            Err(OccError::Runtime(
                "STEPControl_Writer::Write is unavailable on wasm32; use write_to_bytes".into(),
            ))
        }
    }

    pub fn ModelNbEntities(&mut self) -> OccResult<i32> {
        if self.last_step_text.is_none() && !self.bodies.is_empty() {
            let _ = self.build_step_text("model.step")?;
        }
        let count = self.last_step_text.as_deref().map_or(0, |txt| {
            txt.lines().filter(|l| l.trim_start().starts_with('#')).count()
        });
        Ok(count as i32)
    }

    pub fn SetModelLengthUnits(&mut self, _local_mm: f64, _write_mm: f64) -> OccResult<()> {
        // SolidCore always operates and exports in millimetres.
        Ok(())
    }
}

fn step_vertex_point(ex: &p21::Exchange, vertex_id: u64, unit_scale: f64) -> Option<[f64; 3]> {
    let vp = ex.get(vertex_id)?;
    if vp.name() != "VERTEX_POINT" {
        return None;
    }
    let cp_id = vp.params().get(1)?.as_ref_id()?;
    let cp = ex.get(cp_id)?;
    if cp.name() != "CARTESIAN_POINT" {
        return None;
    }
    let coords = cp.params().get(1)?.as_list()?;
    if coords.len() < 3 {
        return None;
    }
    Some([
        coords[0].as_f64()? * unit_scale,
        coords[1].as_f64()? * unit_scale,
        coords[2].as_f64()? * unit_scale,
    ])
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

#[allow(clippy::too_many_arguments)]
fn register_face_step_edges_and_vertices(
    ex: &p21::Exchange,
    unit_scale: f64,
    step_face_id: u64,
    sb: &Arc<ShapeBody>,
    face_idx: usize,
    loc: TopLoc_Location,
    shape_by_step_id: &mut HashMap<u64, TopoDS_Shape>,
    entities: &mut Vec<(i32, Option<TopoDS_Shape>)>,
) {
    let Some(face_rec) = sb.brep.faces.get(face_idx) else {
        return;
    };
    let mut face_edge_indices: Vec<usize> = Vec::new();
    for lp in &face_rec.loops {
        if let Loop::Edges { edges } = lp {
            for oe in edges {
                let ei = oe.edge as usize;
                if !face_edge_indices.contains(&ei) {
                    face_edge_indices.push(ei);
                }
            }
        }
    }
    if face_edge_indices.is_empty() {
        return;
    }

    let mut cur_face = step_face_id;
    for _ in 0..4 {
        let Some(ent) = ex.get(cur_face) else {
            return;
        };
        if ent.name() == "ORIENTED_FACE" {
            if let Some(inner) = ent.params().get(2).and_then(|p| p.as_ref_id()) {
                cur_face = inner;
                continue;
            }
        }
        break;
    }
    let Some(face_ent) = ex.get(cur_face) else {
        return;
    };
    let Some(bounds) = face_ent.params().get(1).and_then(|p| p.as_list()) else {
        return;
    };
    let mut used_edges = HashSet::<usize>::new();

    for b_ref in bounds {
        let Some(b_id) = b_ref.as_ref_id() else {
            continue;
        };
        let Some(bound) = ex.get(b_id) else {
            continue;
        };
        let Some(loop_id) = bound.params().get(1).and_then(|p| p.as_ref_id()) else {
            continue;
        };
        let Some(lp_ent) = ex.get(loop_id) else {
            continue;
        };
        if lp_ent.name() != "EDGE_LOOP" {
            continue;
        }
        let Some(oe_list) = lp_ent.params().get(1).and_then(|p| p.as_list()) else {
            continue;
        };
        for oe_ref in oe_list {
            let Some(orig_oe_id) = oe_ref.as_ref_id() else {
                continue;
            };
            let mut eid = orig_oe_id;
            for _ in 0..4 {
                let Some(e_ent) = ex.get(eid) else {
                    break;
                };
                if e_ent.name() == "ORIENTED_EDGE" {
                    if let Some(inner) = e_ent.params().get(3).and_then(|p| p.as_ref_id()) {
                        eid = inner;
                        continue;
                    }
                }
                break;
            }
            let Some(ec) = ex.get(eid) else {
                continue;
            };
            if ec.name() != "EDGE_CURVE" {
                continue;
            }
            let Some(v1_id) = ec.params().get(1).and_then(|p| p.as_ref_id()) else {
                continue;
            };
            let Some(v2_id) = ec.params().get(2).and_then(|p| p.as_ref_id()) else {
                continue;
            };
            let (Some(p1), Some(p2)) = (
                step_vertex_point(ex, v1_id, unit_scale),
                step_vertex_point(ex, v2_id, unit_scale),
            ) else {
                continue;
            };

            let existing_edge_idx = shape_by_step_id.get(&eid).and_then(|sh| match &sh.kind {
                ShapeKind::Edge { body, edge_idx } if Arc::ptr_eq(body, sb) => Some(*edge_idx),
                _ => None,
            });
            if let Some(existing_shape) = shape_by_step_id.get(&eid).cloned() {
                if orig_oe_id != eid && !shape_by_step_id.contains_key(&orig_oe_id) {
                    shape_by_step_id.insert(orig_oe_id, existing_shape.clone());
                    entities.push((orig_oe_id as i32, Some(existing_shape)));
                }
                if shape_by_step_id.contains_key(&v1_id) && shape_by_step_id.contains_key(&v2_id) {
                    continue;
                }
            }

            let mut best_match: Option<(usize, bool, f64)> = None;
            if let Some(edge_idx) = existing_edge_idx {
                if let Some(edge_rec) = sb.brep.edges.get(edge_idx) {
                    if let (Some(va), Some(vb)) = (
                        sb.brep.vertices.get(edge_rec.vertices[0] as usize),
                        sb.brep.vertices.get(edge_rec.vertices[1] as usize),
                    ) {
                        let d_fwd = dist3(p1, va.point).max(dist3(p2, vb.point));
                        let d_rev = dist3(p1, vb.point).max(dist3(p2, va.point));
                        let is_fwd = d_fwd <= d_rev;
                        best_match = Some((edge_idx, is_fwd, d_fwd.min(d_rev)));
                    }
                }
            } else if !shape_by_step_id.contains_key(&eid) {
                for &edge_idx in &face_edge_indices {
                    let Some(edge_rec) = sb.brep.edges.get(edge_idx) else {
                        continue;
                    };
                    let (Some(va), Some(vb)) = (
                        sb.brep.vertices.get(edge_rec.vertices[0] as usize),
                        sb.brep.vertices.get(edge_rec.vertices[1] as usize),
                    ) else {
                        continue;
                    };
                    let d_fwd = dist3(p1, va.point).max(dist3(p2, vb.point));
                    let d_rev = dist3(p1, vb.point).max(dist3(p2, va.point));
                    let (d, is_fwd) = if d_fwd <= d_rev {
                        (d_fwd, true)
                    } else {
                        (d_rev, false)
                    };
                    if d <= 1e-2 {
                        let penalty = if used_edges.contains(&edge_idx) { 1e-3 } else { 0.0 };
                        let score = d + penalty;
                        if best_match.is_none_or(|(_, _, prev)| score < prev) {
                            best_match = Some((edge_idx, is_fwd, score));
                        }
                    }
                }
            }

            if let Some((edge_idx, is_fwd, _)) = best_match {
                used_edges.insert(edge_idx);
                if !shape_by_step_id.contains_key(&eid) {
                    let edge_shape = TopoDS_Shape {
                        kind: ShapeKind::Edge {
                            body: Arc::clone(sb),
                            edge_idx,
                        },
                        location: loc,
                        orientation: crate::sc::TopAbs::TopAbs_FORWARD,
                    };
                    shape_by_step_id.insert(eid, edge_shape.clone());
                    entities.push((eid as i32, Some(edge_shape.clone())));
                    if orig_oe_id != eid && !shape_by_step_id.contains_key(&orig_oe_id) {
                        shape_by_step_id.insert(orig_oe_id, edge_shape.clone());
                        entities.push((orig_oe_id as i32, Some(edge_shape)));
                    }
                }

                if let Some(edge_rec) = sb.brep.edges.get(edge_idx) {
                    let (vi1, vi2) = if is_fwd {
                        (edge_rec.vertices[0] as usize, edge_rec.vertices[1] as usize)
                    } else {
                        (edge_rec.vertices[1] as usize, edge_rec.vertices[0] as usize)
                    };
                    for (vid, vidx) in [(v1_id, vi1), (v2_id, vi2)] {
                        if !shape_by_step_id.contains_key(&vid) {
                            let v_shape = TopoDS_Shape {
                                kind: ShapeKind::Vertex {
                                    body: Arc::clone(sb),
                                    vertex_idx: vidx,
                                },
                                location: loc,
                                orientation: crate::sc::TopAbs::TopAbs_FORWARD,
                            };
                            shape_by_step_id.insert(vid, v_shape.clone());
                            entities.push((vid as i32, Some(v_shape)));
                        }
                    }
                }
            }
        }
    }
}

#[cfg(all(test, feature = "solid-modeling"))]
mod step_origin_tests {
    use super::*;
    use crate::sc::BRepAlgoAPI::BRepAlgoAPI_Cut;
    use crate::sc::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
    use crate::sc::STEPCAFControl::STEPCAFControl_Reader;
    use crate::sc::TDocStd::TDocStd_Document;
    use crate::sc::TopAbs::TopAbs_ShapeEnum;
    use crate::sc::TransferBRep::transferbrep;
    use crate::sc::gp::{gp_Ax2, gp_Dir, gp_Pnt};

    #[test]
    fn stepcaf_read_bytes_maps_face_origin_and_edge_origin_entities() {
        let dir_z = gp_Dir::new(0.0, 0.0, 1.0).unwrap();
        let outer = BRepPrimAPI_MakeCylinder::new(&gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir_z).unwrap(), 50.0, 40.0)
            .unwrap()
            .Shape()
            .unwrap();
        let bore = BRepPrimAPI_MakeCylinder::new(&gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 5.0), &dir_z).unwrap(), 25.0, 40.0)
            .unwrap()
            .Shape()
            .unwrap();
        let body = BRepAlgoAPI_Cut::new(&outer, &bore).unwrap().Shape().unwrap();
        let mut writer = STEPControl_Writer::new();
        writer.Transfer(&body, STEPControl_AsIs).unwrap();
        let bytes = writer.write_to_bytes("origin_test.step").unwrap();
        let text = String::from_utf8(bytes.clone()).unwrap();

        let mut face_ids = Vec::new();
        let mut edge_ids = Vec::new();
        for line in text.lines() {
            let trimmed = line.trim();
            if let Some(rest) = trimmed.strip_prefix('#') {
                if let Some((num_s, rhs)) = rest.split_once('=') {
                    if let Ok(id) = num_s.trim().parse::<i32>() {
                        let rhs_t = rhs.trim();
                        if rhs_t.starts_with("ADVANCED_FACE") {
                            face_ids.push(id);
                        } else if rhs_t.starts_with("EDGE_CURVE") {
                            edge_ids.push(id);
                        }
                    }
                }
            }
        }
        assert!(!face_ids.is_empty(), "exported STEP must contain ADVANCED_FACE entities");
        assert!(!edge_ids.is_empty(), "exported STEP must contain EDGE_CURVE entities");

        let mut reader = STEPCAFControl_Reader::new();
        assert_eq!(reader.ReadBytes(&bytes).unwrap(), IFSelect_RetDone);
        let mut doc = TDocStd_Document::new("XmlXCAF").unwrap();
        assert!(reader.Transfer(&mut doc).unwrap());

        let step_reader = reader.Reader();
        let nb = transferbrep::ModelNbEntities(&step_reader);
        let mut by_id = HashMap::new();
        for n in 1..=nb {
            let ident = transferbrep::EntityIdentLabel(&step_reader, n);
            by_id.insert(ident, n);
        }

        for fid in &face_ids {
            let num = *by_id
                .get(fid)
                .unwrap_or_else(|| panic!("ADVANCED_FACE #{fid} missing from TransferBRep table"));
            let sh = transferbrep::ShapeResult(&step_reader, num)
                .unwrap()
                .expect("face shape");
            assert_eq!(sh.ShapeType(), TopAbs_ShapeEnum::TopAbs_FACE);
        }
        let mut mapped_edges = 0usize;
        for eid in &edge_ids {
            if let Some(&num) = by_id.get(eid) {
                if let Some(sh) = transferbrep::ShapeResult(&step_reader, num).unwrap() {
                    assert!(
                        matches!(
                            sh.ShapeType(),
                            TopAbs_ShapeEnum::TopAbs_EDGE | TopAbs_ShapeEnum::TopAbs_COMPOUND
                        ),
                        "EDGE_CURVE #{eid} must map to Edge or Compound of split Edges, got {:?}",
                        sh.ShapeType()
                    );
                    mapped_edges += 1;
                }
            }
        }
        assert_eq!(
            mapped_edges,
            edge_ids.len(),
            "every EDGE_CURVE must resolve via SolidCore edge_origin / fallback"
        );
    }
}
