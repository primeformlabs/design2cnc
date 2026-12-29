//! 1:1 Rust port of `backend/app/services/milling_surface_finish.py` (971 lines, 37 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Types (w2): the numpy arrays of the Python module are plain vectors here. `_facts` and `surface_facts` give
//! structs (`FaceFacts`, `SurfaceFactsResult`): the Python dicts hold numpy arrays. A face plan (`face_plan`) stays a
//! dict `Value` (a `limit` tuple is a JSON list). A `MachiningPlanOperation` is its `to_dict()` `Value` until owner A
//! gives the struct (`plan_operation`). The OCCT reads are the methods of `CqShape` / `CqFace`
//! (milling_surface_extraction) and the private `_occt_*` helpers (placeholders: sc-occ lacks the calls).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_surface_extraction::{CqFace, CqShape};
pub use crate::mfg_model_bridge::{turned_face_labels_from_mfg_model, turned_faces_from_mfg_model};
use crate::shared::prelude::*;
use crate::shared::shapely::{self, Cap, Geometry, Join};
use sc_np::{np_linspace, np_round};
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, LazyLock, Mutex};
#[cfg(not(target_arch = "wasm32"))]
use rayon::prelude::*;

pub const SCHEMA: &str = "surface-finish/v1";
pub const OPERATION_TYPE: &str = "surface_finish";
pub const BALL_CATEGORY: &str = "ball_end_mill";
pub const FACE_SAMPLES: usize = 160;
pub const CELL_MM: f64 = 0.25;
pub const GRID_CELLS: f64 = 800.0;
pub const REACH_BLOCK: usize = 4;
pub const CLEAR_MM: f64 = 0.05;
pub const FACING: f64 = -1e-3;
pub const BOUNDARY_VERTICAL_FACING: f64 = -0.10;
pub const FLAT_CURVATURE: f64 = 1e-4;
pub const HOLDER_CLEARANCE_MM: f64 = 2.0;
pub const SHANK_CLEARANCE_MM: f64 = 0.5;
pub const SCALLOP_MM: f64 = 0.0125;
pub const MESH_SHARE: f64 = 0.25;
pub const MESH_ANGLE: f64 = 0.35;
const _CACHE_SIZE: usize = 4;
static _CACHE: LazyLock<Mutex<IndexMap<String, Arc<SurfaceFactsResult>>>> =
    LazyLock::new(|| Mutex::new(IndexMap::new()));
static _MESH_CACHE: LazyLock<Mutex<IndexMap<String, Arc<(_Mesh, IndexMap<String, _HeightMap>)>>>> =
    LazyLock::new(|| Mutex::new(IndexMap::new()));

pub type Vec3 = [f64; 3];
pub type Tri3 = [[f64; 3]; 3];

fn dot3(a: &Vec3, b: &Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn norm3(a: &Vec3) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

fn sub3(a: &Vec3, b: &Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `np.maximum(a, b)` (NaN wins).
fn np_max2(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if b > a {
        b
    } else {
        a
    }
}

/// Python `max(a, b)` on floats: the first unless the second is larger.
fn py_max2(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// Python `x or y` for `float | None`.
fn or_num(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match a {
        Some(x) if x != 0.0 => Some(x),
        _ => b,
    }
}

/// Unwrap periodic parameter `val` to the closest periodic image of `anchor` modulo `period`,
/// preventing triangle UV centroids across a `0 / 2π` seam from jumping to the opposite side.
pub fn unwrap_periodic(val: f64, anchor: f64, period: Option<f64>) -> f64 {
    let Some(p) = period.filter(|p| p.is_finite() && *p > 0.0) else {
        return val;
    };
    let half = 0.5 * p;
    let mut d = val - anchor;
    while d > half {
        d -= p;
    }
    while d < -half {
        d += p;
    }
    anchor + d
}

/// `np.unique(np.linspace(0, count - 1, min(count, limit)).round().astype(int))`.
fn spread_indexes(count: usize, limit: usize) -> Vec<usize> {
    let taken = count.min(limit);
    let mut found: Vec<i64> =
        np_linspace(0.0, (count as f64) - 1.0, taken, true).into_iter().map(|x| np_round(x, 0) as i64).collect();
    found.sort();
    found.dedup();
    found.into_iter().map(|x| x as usize).collect()
}

/// A `MachiningPlanOperation(...)` as its `to_dict()` (owner A gives the struct; request-w2).
#[allow(clippy::too_many_arguments)]
pub fn plan_operation(
    id: String,
    sequence: i64,
    operation_type: &str,
    label: String,
    description: String,
    params: Value,
    status: &str,
    confidence: &str,
    feature_ids: Vec<Value>,
    coverage_note: Option<String>,
    preview_mode: &str,
    geometry_source: &str,
) -> Value {
    let mut payload = JsonMap::new();
    payload.insert("id".into(), Value::String(id));
    payload.insert("sequence".into(), num_i(sequence));
    payload.insert("route_step_id".into(), json!("cnc_milling_route_summary"));
    payload.insert("label".into(), Value::String(label));
    payload.insert("description".into(), Value::String(description));
    payload.insert("operation_type".into(), json!(operation_type));
    payload.insert("status".into(), json!(status));
    payload.insert("confidence".into(), json!(confidence));
    payload.insert("preview_mode".into(), json!(preview_mode));
    payload.insert("geometry_source".into(), json!(geometry_source));
    payload.insert("can_affect_final_shape".into(), json!(true));
    payload.insert("validation_status".into(), json!("not_run"));
    payload.insert("feature_ids".into(), Value::Array(feature_ids));
    payload.insert("params".into(), params);
    if let Some(note) = coverage_note {
        if !note.is_empty() {
            payload.insert("coverage_note".into(), Value::String(note));
        }
    }
    Value::Object(payload)
}

// py: backend/app/services/milling_surface_finish.py::_number @ 53ec0bf2d114
pub fn _number(value: &Value) -> Option<f64> {
    if matches!(value, Value::Bool(_)) {
        return None;
    }
    let number = py_float(value).ok()?;
    if number.is_finite() {
        Some(number)
    } else {
        None
    }
}

// py: backend/app/services/milling_surface_finish.py::setup_axes @ 37e7ffe1f921
pub fn setup_axes(selector: &str) -> ScResult<[Vec3; 3]> {
    let chars: Vec<char> = selector.chars().collect();
    let second = *chars.get(1).ok_or_else(|| ScError::index_error("string index out of range"))?;
    let axis = "xyz"
        .find(second.to_lowercase().next().unwrap_or(second))
        .filter(|_| second.to_lowercase().count() == 1)
        .ok_or_else(|| ScError::value_error("substring not found"))?;
    let sign = if chars[0] == '>' { 1.0 } else { -1.0 };
    let mut w = [0.0; 3];
    w[axis] = sign;
    let mut u = [0.0; 3];
    u[(axis + 1) % 3] = 1.0;
    let v = cross3(&w, &u);
    Ok([u, v, w])
}

// py: backend/app/services/milling_surface_finish.py::ball_cutters @ 6bce10c176fe
pub fn ball_cutters(cutters: Option<&[Value]>) -> Vec<Value> {
    cutters
        .unwrap_or(&[])
        .iter()
        .filter(|cutter| {
            get(cutter, "category") == &json!(BALL_CATEGORY)
                && or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap_or(0.0) > 0.0
        })
        .cloned()
        .collect()
}

// py: backend/app/services/milling_surface_finish.py::_holder_radius @ 4c9a4da7adc8
pub fn _holder_radius(cutters: &[Value], radius: f64) -> f64 {
    let assumed = crate::milling_hole_methods::assumed_holder_diameter;
    let diameters: Vec<f64> = cutters
        .iter()
        .map(|cutter| match _number(get(cutter, "holder_diameter_mm")) {
            Some(x) if x != 0.0 => x,
            _ => assumed(2.0 * radius),
        })
        .collect();
    let diameters = if diameters.is_empty() { vec![assumed(2.0 * radius)] } else { diameters };
    diameters.iter().copied().fold(diameters[0], py_max2) / 2.0
}

/// Conservative shank radius for a ball end mill of cutting radius `radius` (matches DIN 6527
/// stepped shanks: Ø4 shank for D < 4, Ø6 shank for 4 <= D <= 6, straight shank D for D > 6).
pub fn assumed_shank_radius(radius: f64) -> f64 {
    let d = 2.0 * radius;
    let shank_d = if d < 4.0 {
        4.0
    } else if d <= 6.0 {
        6.0
    } else {
        d
    };
    py_max2(shank_d / 2.0, radius)
}

/// Largest shank radius among the ball cutters at `radius`, falling back to [`assumed_shank_radius`].
pub fn _shank_radius(cutters: &[Value], radius: f64) -> f64 {
    let radii: Vec<f64> = cutters
        .iter()
        .map(|cutter| match _number(get(cutter, "shank_diameter_mm")) {
            Some(x) if x > 0.0 => py_max2(x / 2.0, radius),
            _ => assumed_shank_radius(radius),
        })
        .collect();
    let radii = if radii.is_empty() { vec![assumed_shank_radius(radius)] } else { radii };
    radii.iter().copied().fold(radii[0], py_max2)
}

/// Local flute / relieved-neck reach of a ball end mill (`reach_mm`, falling back to `flute_mm`).
pub fn cutter_reach_mm(cutter: &Value) -> f64 {
    or_num(or_num(_number(get(cutter, "reach_mm")), _number(get(cutter, "flute_mm"))), Some(0.0)).unwrap_or(0.0)
}

/// Allowable holder-to-tip stickout of a ball end mill: explicit `stickout_mm` / `projection_mm`,
/// else `overall_length_mm` minus standard ER collet grip, else `cutter_reach_mm(cutter)`.
pub fn cutter_stickout_mm(cutter: &Value) -> f64 {
    if let Some(stickout) = or_num(_number(get(cutter, "stickout_mm")), _number(get(cutter, "projection_mm"))) {
        return stickout;
    }
    if let Some(oal) = _number(get(cutter, "overall_length_mm")) {
        let grip = crate::milling_job_tooling::ASSUMED_GRIP_MM
            .iter()
            .find(|(k, _)| *k == crate::milling_job_tooling::ER_HOLDER)
            .map(|(_, v)| *v)
            .unwrap_or(30.0);
        if oal > grip {
            return oal - grip;
        }
    }
    cutter_reach_mm(cutter)
}

/// One face record of `_Mesh` (the Python dict `{"face", "area", "triangulation", "location", "nodes", ...}`).
#[derive(Clone)]
pub struct MeshFace {
    pub face: CqFace,
    pub area: f64,
    /// `triangulation is not None`.
    pub triangulated: bool,
    /// `triangulation.HasUVNodes()`.
    pub has_uv: bool,
    /// The UV node of each node (when `has_uv`).
    pub uv_nodes: Vec<[f64; 2]>,
    /// Periodic surface parameter periods `(UPeriod, VPeriod)` when periodic, so triangle UV
    /// centroids unwrap cleanly across `0 / 2π` seams without jumping to the opposite side.
    pub u_period: Option<f64>,
    pub v_period: Option<f64>,
    /// `None` when the face has no triangulation (the Python record has no "nodes").
    pub nodes: Option<Vec<Vec3>>,
    pub boundary: Vec<usize>,
    pub triangles: Option<Vec<[usize; 3]>>,
    /// The location of the triangulation (`record["location"]`).
    #[cfg(feature = "solidcore")]
    pub location: d2cnc_cad::sc_occ::TopLoc::TopLoc_Location,
}

/// The samples of one face (`_Mesh.samples`).
#[derive(Clone, Debug)]
pub struct Samples {
    pub points: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub concave: Vec<f64>,
    pub edge: Vec<f64>,
    pub min_abs_curvature: Vec<Option<f64>>,
}

/// What OCCT gives at one face parameter (`BRepGProp_Face.Normal` and `BRepLProp_SLProps`), in the moved frame.
pub struct SurfaceEval {
    /// The point (moved by the face location).
    pub point: Vec3,
    /// The normal vector moved by the location, and its magnitude before the move.
    pub vector: Vec3,
    pub size: f64,
    /// `props.IsCurvatureDefined()`: the surface normal (moved), min and max curvature.
    pub curvature: Option<(Vec3, f64, f64)>,
}

fn _occt_mesh_faces(shape: &CqShape, cell: f64) -> ScResult<Vec<MeshFace>> {
    // BRepMesh_IncrementalMesh(shape, MESH_SHARE * cell, False, MESH_ANGLE, True), then for each face: its
    // triangulation (nodes moved by the location, triangles - 1), BRepGProp.SurfaceProperties area and the
    // PolygonOnTriangulation nodes of each edge (sorted, - 1).
    #[cfg(feature = "solidcore")]
    return occt_mesh::mesh_faces(shape, cell);
    #[cfg(not(feature = "solidcore"))]
    // The review build runs on d2o-occt-service with the feature `occt`; a build without it cannot mesh a part.
    Err(ScError::runtime_error("The 3D surface mesh needs OCCT (the feature `occt`, d2o-occt-service)."))
}

fn _occt_surface_eval(record: &MeshFace, u: f64, v: f64) -> ScResult<SurfaceEval> {
    #[cfg(feature = "solidcore")]
    return occt_mesh::surface_eval(record, u, v);
    #[cfg(not(feature = "solidcore"))]
    Err(ScError::runtime_error("The 3D surface evaluation needs OCCT (the feature `occt`, d2o-occt-service)."))
}

fn _occt_surface_eval_batch(record: &MeshFace, uvs: &[[f64; 2]]) -> ScResult<Vec<SurfaceEval>> {
    #[cfg(feature = "solidcore")]
    return occt_mesh::surface_eval_batch(record, uvs);
    #[cfg(not(feature = "solidcore"))]
    {
        let _ = (record, uvs);
        Err(ScError::runtime_error("The 3D surface evaluation needs OCCT (the feature `occt`, d2o-occt-service)."))
    }
}

/// The OCCT reads of `_Mesh` (pythonocc-core / OCP): sc-occ calls (feature `occt`).
#[cfg(feature = "solidcore")]
mod occt_mesh {
    use super::{MeshFace, SurfaceEval, Vec3, MESH_ANGLE, MESH_SHARE};
    use crate::milling_surface_extraction::occt_impl::{dir, entities, occ, pnt, wrapped};
    use crate::milling_surface_extraction::CqShape;
    use crate::shared::prelude::*;
    use d2cnc_cad::sc_occ as so;
    use so::BRep::BRep_Tool;
    use so::BRepAdaptor::BRepAdaptor_Surface;
    use so::BRepGProp::{brepgprop, BRepGProp_Face};
    use so::BRepLProp::BRepLProp_SLProps;
    use so::GProp::GProp_GProps;
    use so::TopAbs::TopAbs_ShapeEnum;
    use so::TopLoc::TopLoc_Location;
    use so::gp::{gp_Pnt, gp_Vec};
    use std::collections::BTreeSet;

    /// `_Mesh.__init__` after the cell: the mesh, then the record of each face of `shape.Faces()`.
    pub fn mesh_faces(shape: &CqShape, cell: f64) -> ScResult<Vec<MeshFace>> {
        shape.mesh(MESH_SHARE * cell, MESH_ANGLE)?;
        let mut found = vec![];
        for face in shape.faces()? {
            let item = wrapped(&face.wrapped)?;
            let mut location = TopLoc_Location::new();
            let triangulation = occ(BRep_Tool::Triangulation(item, &mut location))?;
            let mut props = GProp_GProps::new();
            occ(brepgprop::SurfaceProperties(item, &mut props))?;
            let (u_period, v_period) = match occ(BRepAdaptor_Surface::new(item)) {
                Ok(adaptor) => (
                    if adaptor.IsUPeriodic() { adaptor.UPeriod().ok().filter(|p| p.is_finite() && *p > 0.0) } else { None },
                    if adaptor.IsVPeriodic() { adaptor.VPeriod().ok().filter(|p| p.is_finite() && *p > 0.0) } else { None },
                ),
                Err(_) => (None, None),
            };
            let mut record = MeshFace {
                face: face.clone(),
                area: props.Mass(),
                triangulated: triangulation.is_some(),
                has_uv: false,
                uv_nodes: vec![],
                u_period,
                v_period,
                nodes: None,
                boundary: vec![],
                triangles: None,
                location: location.clone(),
            };
            if let Some(mesh) = &triangulation {
                let moved = location.Transformation();
                let nodes = (1..=mesh.NbNodes())
                    .map(|index| Ok(pnt(&occ(mesh.Node(index))?.Transformed(&moved))))
                    .collect::<ScResult<Vec<Vec3>>>()?;
                let corners = (1..=mesh.NbTriangles())
                    .map(|index| {
                        let (a, b, c) = occ(mesh.Triangle(index))?;
                        Ok([a as usize - 1, b as usize - 1, c as usize - 1])
                    })
                    .collect::<ScResult<Vec<[usize; 3]>>>()?;
                let mut boundary: BTreeSet<usize> = BTreeSet::new();
                for edge in entities(item, TopAbs_ShapeEnum::TopAbs_EDGE)? {
                    if let Some(polygon) = occ(BRep_Tool::PolygonOnTriangulation(&edge, mesh, &location))? {
                        for index in 1..=polygon.NbNodes() {
                            boundary.insert(occ(polygon.Node(index))? as usize - 1);
                        }
                    }
                }
                // `samples` reads `HasUVNodes()` and `UVNode(i)`: the same values, read here one time.
                record.has_uv = mesh.HasUVNodes();
                if record.has_uv {
                    record.uv_nodes = (1..=mesh.NbNodes())
                        .map(|index| {
                            let uv = occ(mesh.UVNode(index))?;
                            Ok([uv.X(), uv.Y()])
                        })
                        .collect::<ScResult<Vec<[f64; 2]>>>()?;
                }
                record.nodes = Some(nodes);
                record.boundary = boundary.into_iter().collect();
                record.triangles = Some(corners);
            }
            found.push(record);
        }
        Ok(found)
    }

    /// One sample of `_Mesh.samples`: `BRepGProp_Face(face).Normal(u, v, point, vector)`, the size of the vector, the
    /// point and the vector moved by the face location; when the size is above 1e-12, `BRepLProp_SLProps(adaptor, 2,
    /// 1e-7)` at (u, v): the surface normal (moved) and the min and max curvature when the curvature is defined.
    pub fn surface_eval(record: &MeshFace, u: f64, v: f64) -> ScResult<SurfaceEval> {
        let mut batch = surface_eval_batch(record, &[[u, v]])?;
        Ok(batch.pop().unwrap())
    }

    /// Batched surface evaluation for all samples of a single face: constructs `BRepGProp_Face`
    /// and `BRepAdaptor_Surface` ONCE per face instead of per sample point.
    pub fn surface_eval_batch(record: &MeshFace, uvs: &[[f64; 2]]) -> ScResult<Vec<SurfaceEval>> {
        if uvs.is_empty() {
            return Ok(Vec::new());
        }
        let face = wrapped(&record.face.wrapped)?;
        let normals = occ(BRepGProp_Face::new(face))?;
        let adaptor = occ(BRepAdaptor_Surface::new(face))?;
        let moved = record.location.Transformation();
        let mut out = Vec::with_capacity(uvs.len());
        let mut props_opt: Option<BRepLProp_SLProps> = None;
        for &[u, v] in uvs {
            let (mut point, mut vector) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
            occ(normals.Normal(u, v, &mut point, &mut vector))?;
            let size = vector.Magnitude();
            let moved_point = pnt(&point.Transformed(&moved));
            let moved_vector = vector.Transformed(&moved);
            let moved_vector = [moved_vector.X(), moved_vector.Y(), moved_vector.Z()];
            if size <= 1e-12 {
                out.push(SurfaceEval { point: moved_point, vector: moved_vector, size, curvature: None });
                continue;
            }
            let props = match props_opt.as_mut() {
                Some(p) => {
                    occ(p.SetParameters(u, v))?;
                    p
                }
                None => {
                    let mut p = occ(BRepLProp_SLProps::new(&adaptor, u, v, 2, 1e-7))?;
                    occ(p.SetParameters(u, v))?;
                    props_opt.insert(p)
                }
            };
            let curvature = if props.IsCurvatureDefined() {
                let surface = dir(&occ(props.Normal())?.Transformed(&moved));
                let minimum = occ(props.MinCurvature())?;
                Some((surface, minimum, occ(props.MaxCurvature())?))
            } else {
                None
            };
            out.push(SurfaceEval { point: moved_point, vector: moved_vector, size, curvature });
        }
        Ok(out)
    }
}

pub struct _Mesh {
    pub cell: f64,
    pub faces: Vec<MeshFace>,
    pub points: Vec<Vec3>,
}

impl _Mesh {
    // py: backend/app/services/milling_surface_finish.py::_Mesh.__init__ @ 51cd514a0ee2
    // py-suspect-ok: the OCCT mesh reads are in _occt_mesh_faces
    pub fn __init__(shape: &CqShape) -> ScResult<_Mesh> {
        let (_, size) = _bounds(shape)?;
        let cell = py_max2(CELL_MM, size.iter().copied().fold(size[0], np_max2) / GRID_CELLS);
        let faces = _occt_mesh_faces(shape, cell)?;
        let mut triangles: Vec<Tri3> = Vec::new();
        for record in &faces {
            if let (Some(nodes), Some(corners)) = (&record.nodes, &record.triangles) {
                for corner in corners {
                    triangles.push([nodes[corner[0]], nodes[corner[1]], nodes[corner[2]]]);
                }
            }
        }
        let points = _filled(&triangles, cell);
        Ok(_Mesh { cell, faces, points })
    }

    // py: backend/app/services/milling_surface_finish.py::_Mesh.samples @ e2a560bb2df7
    pub fn samples(&self, index: usize) -> ScResult<Option<Samples>> {
        let record = &self.faces[index];
        let nodes = match &record.nodes {
            Some(nodes) if record.triangulated && record.has_uv && !nodes.is_empty() => nodes,
            _ => return Ok(None),
        };
        let count = nodes.len();
        let chosen = spread_indexes(count, FACE_SAMPLES);
        let empty: Vec<[usize; 3]> = Vec::new();
        let triangles = record.triangles.as_ref().unwrap_or(&empty);
        let inner = if !triangles.is_empty() { spread_indexes(triangles.len(), FACE_SAMPLES) } else { vec![] };
        let mut params: Vec<([f64; 2], Option<Vec3>)> =
            chosen.iter().map(|&index| (record.uv_nodes[index], Some(nodes[index]))).collect();
        for &index in &inner {
            let corners: Vec<[f64; 2]> = triangles[index].iter().map(|&node| record.uv_nodes[node]).collect();
            let u0 = corners[0][0];
            let v0 = corners[0][1];
            let u1 = unwrap_periodic(corners[1][0], u0, record.u_period);
            let v1 = unwrap_periodic(corners[1][1], v0, record.v_period);
            let u2 = unwrap_periodic(corners[2][0], u0, record.u_period);
            let v2 = unwrap_periodic(corners[2][1], v0, record.v_period);
            let su = ((0.0 + u0) + u1) + u2;
            let sv = ((0.0 + v0) + v1) + v2;
            params.push(([su / 3.0, sv / 3.0], None));
        }
        let (mut points, mut outward, mut concave, mut min_abs_curvature) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let uvs: Vec<[f64; 2]> = params.iter().map(|(uv, _)| *uv).collect();
        let evals = _occt_surface_eval_batch(record, &uvs)?;
        for ((_, known), eval) in params.into_iter().zip(evals) {
            let size = eval.size;
            if size <= 1e-12 {
                continue;
            }
            let known = known.unwrap_or(eval.point);
            let normal = [eval.vector[0] / size, eval.vector[1] / size, eval.vector[2] / size];
            let mut curvature = 0.0;
            let mut min_abs_c: Option<f64> = None;
            if let Some((surface, min_c, max_c)) = eval.curvature {
                let sign = if surface[0] * normal[0] + surface[1] * normal[1] + surface[2] * normal[2] > 0.0 {
                    1.0
                } else {
                    -1.0
                };
                curvature = py_max2(py_max2(0.0, sign * min_c), sign * max_c);
                min_abs_c = Some(min_c.abs().min(max_c.abs()));
            }
            points.push(known);
            outward.push(normal);
            concave.push(curvature);
            min_abs_curvature.push(min_abs_c);
        }
        if points.is_empty() {
            return Ok(None);
        }
        let boundary: Vec<Vec3> = if !record.boundary.is_empty() {
            record.boundary.iter().map(|&i| nodes[i]).collect()
        } else {
            nodes.clone()
        };
        let edge = points
            .iter()
            .map(|point| {
                boundary
                    .iter()
                    .map(|other| {
                        let d = sub3(point, other);
                        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
                    })
                    .fold(f64::INFINITY, |a, b| if b < a || b.is_nan() { b } else { a })
            })
            .collect();
        Ok(Some(Samples { points, normals: outward, concave, edge, min_abs_curvature }))
    }
}

// py: backend/app/services/milling_surface_finish.py::_filled @ ece9997cbb72
pub fn _filled(triangles: &[Tri3], spacing: f64) -> Vec<Vec3> {
    if triangles.is_empty() {
        return vec![];
    }
    let mut a = Vec::with_capacity(triangles.len());
    let mut b = Vec::with_capacity(triangles.len());
    let mut c = Vec::with_capacity(triangles.len());
    let mut along = Vec::with_capacity(triangles.len());
    let mut across = Vec::with_capacity(triangles.len());
    for triangle in triangles {
        let sides: Vec<f64> = (0..3).map(|k| norm3(&sub3(&triangle[(k + 1) % 3], &triangle[k]))).collect();
        // argmax: the first largest.
        let mut first = 0;
        for k in 1..3 {
            if sides[k] > sides[first] {
                first = k;
            }
        }
        let (pa, pb, pc) = (triangle[first % 3], triangle[(first + 1) % 3], triangle[(first + 2) % 3]);
        let ab = sub3(&pb, &pa);
        let length = norm3(&ab);
        let height = norm3(&cross3(&ab, &sub3(&pc, &pa))) / length.max(1e-12);
        let clip = |x: f64| -> i64 { (x.ceil().max(1.0).min(2000.0)) as i64 };
        along.push(clip(length / spacing));
        across.push(clip(height / spacing));
        a.push(pa);
        b.push(pb);
        c.push(pc);
    }
    let mut found: Vec<Vec3> = triangles.iter().flat_map(|t| t.iter().copied()).collect();
    // Group triangle indices by (along, across) in O(N) instead of scanning all triangles per distinct pair.
    let mut groups: IndexMap<(i64, i64), Vec<usize>> = IndexMap::new();
    for (t, (&n, &m)) in along.iter().zip(&across).enumerate() {
        if n > 1 || m > 1 {
            groups.entry((n, m)).or_default().push(t);
        }
    }
    for ((n, m), tris) in groups {
        let share_a = np_linspace(0.0, 1.0, (n + 1) as usize, true);
        let share_b = np_linspace(0.0, 1.0, (m + 1) as usize, true);
        let mut grid: Vec<(f64, f64)> = Vec::with_capacity(share_a.len() * share_b.len());
        for sa in &share_a {
            for sb in &share_b {
                grid.push((*sa, *sb));
            }
        }
        found.reserve(tris.len() * grid.len());
        for t in tris {
            let side = sub3(&b[t], &a[t]);
            let top = sub3(&c[t], &a[t]);
            for &(sa, sb) in &grid {
                let w = sa * (1.0 - sb);
                found.push([
                    (a[t][0] + w * side[0]) + sb * top[0],
                    (a[t][1] + w * side[1]) + sb * top[1],
                    (a[t][2] + w * side[2]) + sb * top[2],
                ]);
            }
        }
    }
    found
}

/// A 2D float grid (row-major), the numpy arrays of the height maps.
#[derive(Clone, Debug)]
pub struct Grid {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<f64>,
}

impl Grid {
    fn full(rows: usize, cols: usize, value: f64) -> Grid {
        Grid { rows, cols, data: vec![value; rows * cols] }
    }
    fn at(&self, r: usize, c: usize) -> f64 {
        self.data[r * self.cols + c]
    }
}

// py: backend/app/services/milling_surface_finish.py::height_maps @ 23662f64619c
pub fn height_maps(points: &[Vec3], cell: f64) -> ScResult<IndexMap<String, _HeightMap>> {
    let mut maps = IndexMap::new();
    if points.is_empty() {
        return Err(ScError::value_error(
            "zero-size array to reduction operation minimum which has no identity",
        ));
    }
    for axis in ["Z", "X", "Y"] {
        let top = setup_axes(&format!(">{axis}"))?;
        let local: Vec<Vec3> =
            // A row of `points @ top.T` (`sc_np::Array2::matvec`).
            points.iter().map(|p| crate::milling_ball_path::mat_vec(&top, p)).collect();
        let mut low = [local[0][0], local[0][1]];
        let mut high = low;
        for row in &local {
            for k in 0..2 {
                if row[k] < low[k] {
                    low[k] = row[k];
                }
                if row[k] > high[k] {
                    high[k] = row[k];
                }
            }
        }
        let origin = [low[0] - cell, low[1] - cell];
        let size = [
            ((high[0] + cell - origin[0]) / cell).ceil() as i64 + 1,
            ((high[1] + cell - origin[1]) / cell).ceil() as i64 + 1,
        ];
        let flat: Vec<usize> = local
            .iter()
            .map(|row| {
                let c0 = ((row[0] - origin[0]) / cell).floor() as i64;
                let c1 = ((row[1] - origin[1]) / cell).floor() as i64;
                (c0 * size[1] + c1) as usize
            })
            .collect();
        for sign in [1.0, -1.0] {
            let mut grid = Grid::full(size[0] as usize, size[1] as usize, f64::NEG_INFINITY);
            for (index, row) in flat.iter().zip(&local) {
                grid.data[*index] = np_max2(grid.data[*index], sign * row[2]);
            }
            let selector = format!("{}{axis}", if sign > 0.0 { '>' } else { '<' });
            let axes = setup_axes(&selector)?;
            let start;
            if sign < 0.0 {
                let mut mirrored = grid.clone();
                for r in 0..grid.rows {
                    for c in 0..grid.cols {
                        mirrored.data[r * grid.cols + c] = grid.at(r, grid.cols - 1 - c);
                    }
                }
                grid = mirrored;
                start = [origin[0], -(origin[1] + (size[1] as f64) * cell)];
            } else {
                start = origin;
            }
            maps.insert(selector, _HeightMap::__init__(axes, start, grid, cell));
        }
    }
    Ok(maps)
}

pub struct _HeightMap {
    pub axes: [Vec3; 3],
    pub origin: [f64; 2],
    pub heights: Grid,
    pub cell: f64,
    pub coarse: Grid,
    _filtered: Mutex<HashMap<((i64, i64), bool), Arc<Grid>>>,
}

impl _HeightMap {
    // py: backend/app/services/milling_surface_finish.py::_HeightMap.__init__ @ 976b2f4733c0
    pub fn __init__(axes: [Vec3; 3], origin: [f64; 2], heights: Grid, cell: f64) -> _HeightMap {
        let block = REACH_BLOCK;
        let rows = heights.rows.div_ceil(block) * block;
        let cols = heights.cols.div_ceil(block) * block;
        let mut padded = Grid::full(rows, cols, f64::NEG_INFINITY);
        for r in 0..heights.rows {
            for c in 0..heights.cols {
                padded.data[r * cols + c] = heights.at(r, c);
            }
        }
        let mut coarse = Grid::full(rows / block, cols / block, f64::NEG_INFINITY);
        for r in 0..rows {
            for c in 0..cols {
                let slot = (r / block) * coarse.cols + c / block;
                coarse.data[slot] = np_max2(coarse.data[slot], padded.at(r, c));
            }
        }
        _HeightMap { axes, origin, heights, cell, coarse, _filtered: Mutex::new(HashMap::new()) }
    }

    // py: backend/app/services/milling_surface_finish.py::_HeightMap._window @ 6603b265ef7c
    pub fn _window(&self, half: (i64, i64), coarse: bool) -> Arc<Grid> {
        let key = (half, coarse);
        {
            let guard = self._filtered.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(found) = guard.get(&key) {
                return Arc::clone(found);
            }
        }
        let grid = if coarse { &self.coarse } else { &self.heights };
        let (h0, h1) = (half.0.max(0) as usize, half.1.max(0) as usize);
        let mut grown = Grid::full(grid.rows + 2 * h0, grid.cols + 2 * h1, f64::NEG_INFINITY);
        for r in 0..grid.rows {
            let src = &grid.data[r * grid.cols..(r + 1) * grid.cols];
            let dst = &mut grown.data[(r + h0) * grown.cols + h1..(r + h0) * grown.cols + h1 + grid.cols];
            dst.copy_from_slice(src);
        }
        let result = Arc::new(_window_max(&_window_max(&grown, half.0, 0), half.1, 1));
        let mut guard = self._filtered.lock().unwrap_or_else(|e| e.into_inner());
        guard.entry(key).or_insert_with(|| Arc::clone(&result));
        result
    }

    // py: backend/app/services/milling_surface_finish.py::_HeightMap.highest @ c997d83e0714
    pub fn highest(&self, centres: &[[f64; 2]], radius: f64, coarse: bool) -> Vec<f64> {
        let cell = self.cell * (if coarse { REACH_BLOCK as f64 } else { 1.0 });
        let shapes: Vec<(i64, i64)> = if coarse {
            let n = (radius / cell).ceil() as i64;
            vec![(n, n)]
        } else {
            let limit = (radius - cell * 0.71) / cell;
            if limit < 0.0 {
                return vec![f64::NEG_INFINITY; centres.len()];
            }
            let side = (limit / 2f64.sqrt()) as i64;
            let wide = (limit * 0.92) as i64;
            let narrow = (limit * 0.38) as i64;
            vec![(side, side), (wide, narrow), (narrow, wide)]
        };
        let base: Vec<(i64, i64)> = centres
            .iter()
            .map(|c| (((c[0] - self.origin[0]) / cell).floor() as i64, ((c[1] - self.origin[1]) / cell).floor() as i64))
            .collect();
        let mut values = vec![f64::NEG_INFINITY; centres.len()];
        for half in shapes {
            let grid = self._window(half, coarse);
            for (i, (b0, b1)) in base.iter().enumerate() {
                let (i0, i1) = (b0 + half.0, b1 + half.1);
                if i0 >= 0 && i1 >= 0 && (i0 as usize) < grid.rows && (i1 as usize) < grid.cols {
                    values[i] = np_max2(values[i], grid.at(i0 as usize, i1 as usize));
                }
            }
        }
        values
    }

    /// Conservative fine-grid maximum height within Euclidean distance `<= radius` of each centre.
    /// Uses 3 covering rectangles (an octagon superset of the circle) on `self.heights` at full
    /// `self.cell` resolution so every adjacent cavity/wall within the cutter/shank footprint is
    /// detected without `coarse`-block (4×cell) smearing.
    pub fn highest_footprint(&self, centres: &[[f64; 2]], radius: f64) -> Vec<f64> {
        let cell = self.cell;
        let r = py_max2(radius, 0.0);
        let full = (r / cell).ceil() as i64;
        let mid = (r * 0.9239 / cell).ceil() as i64;
        let narrow = (r * 0.3827 / cell).ceil() as i64;
        let shapes: [(i64, i64); 3] = [(mid, mid), (full, narrow), (narrow, full)];
        let base: Vec<(i64, i64)> = centres
            .iter()
            .map(|c| (((c[0] - self.origin[0]) / cell).floor() as i64, ((c[1] - self.origin[1]) / cell).floor() as i64))
            .collect();
        let mut values = vec![f64::NEG_INFINITY; centres.len()];
        for half in shapes {
            let grid = self._window(half, false);
            for (i, (b0, b1)) in base.iter().enumerate() {
                let (i0, i1) = (b0 + half.0, b1 + half.1);
                if i0 >= 0 && i1 >= 0 && (i0 as usize) < grid.rows && (i1 as usize) < grid.cols {
                    values[i] = np_max2(values[i], grid.at(i0 as usize, i1 as usize));
                }
            }
        }
        values
    }
}

/// Van Herk / Gil-Werman exact O(1)-per-pixel 1D sliding-window maximum (width = 2*h + 1,
/// -inf padded on both ends) with exact `np_max2` NaN propagation.
fn van_herk_line_max(buf: &[f64], h: usize, prefix: &mut [f64], suffix: &mut [f64], out: &mut [f64]) {
    let m = buf.len();
    let width = 2 * h + 1;
    let length = out.len();
    let mut start = 0usize;
    while start < m {
        let end = (start + width).min(m);
        prefix[start] = buf[start];
        for i in (start + 1)..end {
            prefix[i] = np_max2(prefix[i - 1], buf[i]);
        }
        suffix[end - 1] = buf[end - 1];
        for i in (start..(end - 1)).rev() {
            suffix[i] = np_max2(buf[i], suffix[i + 1]);
        }
        start = end;
    }
    for k in 0..length {
        let r = k + width - 1;
        out[k] = if k % width == 0 {
            prefix[r]
        } else {
            np_max2(suffix[k], prefix[r])
        };
    }
}

// py: backend/app/services/milling_surface_finish.py::_window_max @ 2fbc2eff7607
pub fn _window_max(values: &Grid, half: i64, axis: usize) -> Grid {
    if half <= 0 || values.rows == 0 || values.cols == 0 {
        return values.clone();
    }
    let h = half as usize;
    if axis == 1 {
        let rows = values.rows;
        let cols = values.cols;
        let m = cols + 2 * h;
        let mut out_data = vec![f64::NEG_INFINITY; rows * cols];
        #[cfg(not(target_arch = "wasm32"))]
        if rows >= 32 && cols >= 32 {
            out_data
                .par_chunks_mut(cols)
                .enumerate()
                .for_each(|(r, dst)| {
                    let mut buf = vec![f64::NEG_INFINITY; m];
                    buf[h..h + cols].copy_from_slice(&values.data[r * cols..(r + 1) * cols]);
                    let mut prefix = vec![f64::NEG_INFINITY; m];
                    let mut suffix = vec![f64::NEG_INFINITY; m];
                    van_herk_line_max(&buf, h, &mut prefix, &mut suffix, dst);
                });
            return Grid { rows, cols, data: out_data };
        }
        let mut buf = vec![f64::NEG_INFINITY; m];
        let mut prefix = vec![f64::NEG_INFINITY; m];
        let mut suffix = vec![f64::NEG_INFINITY; m];
        for r in 0..rows {
            buf[h..h + cols].copy_from_slice(&values.data[r * cols..(r + 1) * cols]);
            van_herk_line_max(&buf, h, &mut prefix, &mut suffix, &mut out_data[r * cols..(r + 1) * cols]);
        }
        return Grid { rows, cols, data: out_data };
    }
    // axis == 0: column-wise sliding-window maximum (transpose-free block-strided or parallel columns).
    let rows = values.rows;
    let cols = values.cols;
    let m = rows + 2 * h;
    #[cfg(not(target_arch = "wasm32"))]
    if cols >= 32 && rows >= 32 {
        let col_results: Vec<Vec<f64>> = (0..cols)
            .into_par_iter()
            .map(|c| {
                let mut buf = vec![f64::NEG_INFINITY; m];
                for r in 0..rows {
                    buf[h + r] = values.data[r * cols + c];
                }
                let mut prefix = vec![f64::NEG_INFINITY; m];
                let mut suffix = vec![f64::NEG_INFINITY; m];
                let mut col_out = vec![f64::NEG_INFINITY; rows];
                van_herk_line_max(&buf, h, &mut prefix, &mut suffix, &mut col_out);
                col_out
            })
            .collect();
        let mut out_data = vec![f64::NEG_INFINITY; rows * cols];
        for (c, col_out) in col_results.into_iter().enumerate() {
            for r in 0..rows {
                out_data[r * cols + c] = col_out[r];
            }
        }
        return Grid { rows, cols, data: out_data };
    }
    let mut out_data = vec![f64::NEG_INFINITY; rows * cols];
    let mut buf = vec![f64::NEG_INFINITY; m];
    let mut prefix = vec![f64::NEG_INFINITY; m];
    let mut suffix = vec![f64::NEG_INFINITY; m];
    let mut col_out = vec![f64::NEG_INFINITY; rows];
    for c in 0..cols {
        for r in 0..rows {
            buf[h + r] = values.data[r * cols + c];
        }
        van_herk_line_max(&buf, h, &mut prefix, &mut suffix, &mut col_out);
        for r in 0..rows {
            out_data[r * cols + c] = col_out[r];
        }
    }
    Grid { rows, cols, data: out_data }
}

// py: backend/app/services/milling_surface_finish.py::_face_box @ 35b587813a0c
pub fn _face_box(nodes: &[Vec3]) -> [f64; 6] {
    let mut found = [nodes[0][0], nodes[0][1], nodes[0][2], nodes[0][0], nodes[0][1], nodes[0][2]];
    for node in nodes {
        for k in 0..3 {
            if node[k] < found[k] {
                found[k] = node[k];
            }
            if node[k] > found[3 + k] {
                found[3 + k] = node[k];
            }
        }
    }
    found
}

// py: backend/app/services/milling_surface_finish.py::_record_box @ de952f0fa0e2
pub fn _record_box(face: &Value) -> ScResult<Option<[f64; 6]>> {
    let empty = json!({});
    let box_ = or(get(face, "bbox"), &empty);
    if !is_dict(box_) {
        return Err(ScError::AttributeError(format!("'{}' object has no attribute 'get'", "list")));
    }
    let mut values = [0.0; 6];
    let mut position = 0;
    for side in ["min", "max"] {
        for axis in ["x", "y", "z"] {
            match _number(get(box_, &format!("{axis}_{side}"))) {
                Some(x) => values[position] = x,
                None => return Ok(None),
            }
            position += 1;
        }
    }
    Ok(Some(values))
}

/// `RECORD_TYPES` of the Python module.
pub fn record_types(kind: &str) -> Option<&'static [&'static str]> {
    match kind {
        "plane" => Some(&["PLANE"]),
        "cylinder" => Some(&["CYLINDER"]),
        "cone" => Some(&["CONE"]),
        _ => None,
    }
}

// py: backend/app/services/milling_surface_finish.py::match_faces @ a0ff20ea1bb1
pub fn match_faces(mesh: &_Mesh, faces: &[Value]) -> ScResult<IndexMap<String, usize>> {
    let mut found: IndexMap<String, usize> = IndexMap::new();
    let shape_boxes: Vec<Option<[f64; 6]>> = mesh
        .faces
        .iter()
        .map(|record| match &record.nodes {
            Some(nodes) if !nodes.is_empty() => Some(_face_box(nodes)),
            _ => None,
        })
        .collect();
    let mut shape_kinds: Vec<Option<String>> = vec![None; mesh.faces.len()];
    let mut taken: HashSet<usize> = HashSet::new();
    for face in faces {
        let (box_, area) = (_record_box(face)?, _number(get(face, "area")));
        let (box_, area) = match (box_, area) {
            (Some(b), Some(a)) => (b, a),
            _ => continue,
        };
        let kinds = record_types(&py_str(get(face, "type")));
        let empty = json!("");
        let id_text = py_str(or(get(face, "id"), &empty));
        let number: String = id_text.chars().skip(1).collect();
        let digits = !number.is_empty() && number.chars().all(|c| c.is_ascii_digit());
        let order: Vec<usize> = match number.parse::<u64>() {
            Ok(n) if digits && n > 0 && (n as usize) <= mesh.faces.len() => vec![(n - 1) as usize],
            _ => vec![],
        };
        let (mut best, mut best_error): (Option<usize>, Option<f64>) = (None, None);
        for index in order.iter().copied().chain(0..mesh.faces.len()) {
            if taken.contains(&index) || shape_boxes[index].is_none() {
                continue;
            }
            if (mesh.faces[index].area - area).abs() > 1e-3 * area + 0.01 {
                continue;
            }
            let kind = match &shape_kinds[index] {
                Some(k) => k.as_str(),
                None => {
                    let k = mesh.faces[index].face.geom_type()?;
                    shape_kinds[index] = Some(k);
                    shape_kinds[index].as_deref().unwrap()
                }
            };
            let skip = match kinds {
                Some(kinds) => !kinds.contains(&kind),
                None => ["PLANE", "CYLINDER", "CONE"].contains(&kind),
            };
            if skip {
                continue;
            }
            let shape_box = shape_boxes[index].unwrap();
            let ptp = (0..3)
                .map(|k| np_max2(shape_box[k], shape_box[3 + k]) - shape_box[k].min(shape_box[3 + k]))
                .fold(f64::NEG_INFINITY, np_max2);
            let size = py_max2(ptp, 1.0);
            let low = (0..3).map(|k| box_[k] - shape_box[k]).fold(f64::NEG_INFINITY, np_max2);
            let high = (0..3).map(|k| shape_box[3 + k] - box_[3 + k]).fold(f64::NEG_INFINITY, np_max2);
            let outside = py_max2(py_max2(low, high), 0.0);
            if outside > 0.05 + 0.002 * size {
                continue;
            }
            let diffs: Vec<f64> = (0..6).map(|k| (shape_box[k] - box_[k]).abs()).collect();
            let error = sc_np::np_sum(&diffs);
            if best_error.is_none() || error < best_error.unwrap() {
                best = Some(index);
                best_error = Some(error);
            }
            if order.contains(&index) {
                break;
            }
        }
        if let Some(best) = best {
            found.insert(py_str(get(face, "id")), best);
            taken.insert(best);
        }
    }
    Ok(found)
}

/// One row of `_facts` `setups[selector]["radii"]`.
#[derive(Clone, Debug)]
pub struct RadiusRow {
    pub radius_mm: f64,
    pub reached: Vec<bool>,
    /// Local flute/neck reach required within the cutter/shank footprint around the face.
    pub reach_mm: Option<f64>,
    /// Total holder-to-tip clearance stickout required within `holder_radius + HOLDER_CLEARANCE_MM`.
    pub stickout_mm: Option<f64>,
    pub blocked: i64,
}

/// `_facts` `setups[selector]`.
#[derive(Clone, Debug)]
pub struct SetupFacts {
    pub facing: Vec<bool>,
    pub radii: Vec<RadiusRow>,
}

/// Geometry facts for a strictly vertical, ruled/extruded 2D profile wall (e.g. a cycloid, involute gear,
/// or cam spline wall extruded parallel to a cardinal machine axis) that can be side-milled with a flat end mill.
#[derive(Clone, Debug)]
pub struct ExtrudedWallInfo {
    pub axis: String,
    pub surface_kind: String,
    pub concave_radius_mm: Option<f64>,
    pub axial_min_mm: f64,
    pub axial_max_mm: f64,
    pub sample_points: Vec<Vec3>,
    pub sample_normals: Vec<Vec3>,
}

/// The facts of one face (`_facts` with the keys that `surface_facts` adds). A turned face (`turned`) has only
/// `area_mm2` and `surface`.
#[derive(Clone, Debug, Default)]
pub struct FaceFacts {
    pub turned: bool,
    pub wall_to_floor_fillet: bool,
    pub concave_radius_mm: Option<f64>,
    pub setups: IndexMap<String, SetupFacts>,
    pub area_mm2: f64,
    pub surface: Value,
    pub concave: bool,
    pub triangles: Vec<Tri3>,
    pub extruded_wall: Option<ExtrudedWallInfo>,
}

// py: backend/app/services/milling_surface_finish.py::_facts @ d749a43c8bf0
pub fn _facts(
    samples: &Samples,
    maps: &IndexMap<String, _HeightMap>,
    radii: &[f64],
    holders: &[(f64, f64)],
    cell: f64,
) -> FaceFacts {
    _facts_with_shanks(samples, maps, radii, holders, None, cell)
}

/// Like [`_facts`], allowing callers to pass per-ball-radius shank radii `(radius_mm, shank_radius_mm)`
/// to separate local flute/neck cavity reach (`RadiusRow::reach_mm`) from distant holder-clearance
/// stickout (`RadiusRow::stickout_mm`).
pub fn _facts_with_shanks(
    samples: &Samples,
    maps: &IndexMap<String, _HeightMap>,
    radii: &[f64],
    holders: &[(f64, f64)],
    shanks: Option<&[(f64, f64)]>,
    cell: f64,
) -> FaceFacts {
    let concave = &samples.concave;
    let top_concave = concave.iter().copied().fold(concave[0], np_max2);
    let limit = if top_concave > FLAT_CURVATURE { 1.0 / top_concave } else { f64::INFINITY };
    let mut result = FaceFacts {
        concave_radius_mm: if limit.is_infinite() { None } else { Some(py_round(limit, 4)) },
        ..Default::default()
    };
    let (points, normals, edge) = (&samples.points, &samples.normals, &samples.edge);
    for (selector, heights) in maps {
        let axes = &heights.axes;
        // `normals @ axes[2]`: an (n, 3) @ (3,) product, one `sc_np::np_dot` for each row (`Array2::matvec`).
        let dots: Vec<f64> = normals.iter().map(|n| sc_np::np_dot(n, &axes[2])).collect();
        let facing: Vec<bool> = dots.iter().map(|&d| d >= FACING).collect();
        if !facing.iter().any(|x| *x) {
            continue;
        }
        // Boundary-only samples with a slight near-vertical tangent tilt (e.g. a few-micron cubic
        // B-spline endpoint dip on an open revolved mould groove, d2o#2331) can be contacted by the
        // ball equator when no material overhangs the boundary point by more than `CLEAR_MM`.
        let boundary_vertical: Vec<bool> = (0..dots.len())
            .map(|i| !facing[i] && dots[i] >= BOUNDARY_VERTICAL_FACING && edge[i] <= cell)
            .collect();
        let mut rows = Vec::new();
        for &radius in radii {
            if radius > limit * (1.0 + 1e-3) + 1e-6 {
                continue;
            }
            let centres: Vec<Vec3> = points
                .iter()
                .zip(normals)
                .enumerate()
                .map(|(i, (p, n))| {
                    let eff_n = if boundary_vertical[i] {
                        let d = dots[i];
                        let h = [
                            n[0] - d * axes[2][0],
                            n[1] - d * axes[2][1],
                            n[2] - d * axes[2][2],
                        ];
                        let hlen = norm3(&h);
                        if hlen > 1e-9 {
                            [h[0] / hlen, h[1] / hlen, h[2] / hlen]
                        } else {
                            *n
                        }
                    } else {
                        *n
                    };
                    let q = [p[0] + radius * eff_n[0], p[1] + radius * eff_n[1], p[2] + radius * eff_n[2]];
                    // A row of `(points + radius * normals) @ axes.T` (`sc_np::Array2::matvec`).
                    crate::milling_ball_path::mat_vec(axes, &q)
                })
                .collect();
            let plane: Vec<[f64; 2]> = centres.iter().map(|c| [c[0], c[1]]).collect();
            let top = heights.highest(&plane, radius, false);
            let blocked: Vec<bool> = top.iter().zip(&centres).map(|(t, c)| *t > c[2] + CLEAR_MM).collect();
            let open = facing.iter().zip(&blocked).any(|(f, b)| *f && !*b);
            let corner: Vec<bool> =
                (0..blocked.len()).map(|i| blocked[i] && (edge[i] <= radius + cell) && open).collect();
            let reached: Vec<bool> = (0..blocked.len())
                .map(|i| (facing[i] && (!blocked[i] || corner[i])) || (boundary_vertical[i] && !blocked[i] && open))
                .collect();

            // 1. Local cavity/wall reach within the cutter/shank footprint (checked against `cutter.reach_mm`).
            let shank_radius = shanks
                .and_then(|list| list.iter().find(|(r, _)| *r == radius).map(|(_, s)| *s))
                .unwrap_or_else(|| assumed_shank_radius(radius));
            let local_top = heights.highest_footprint(&plane, shank_radius + SHANK_CLEARANCE_MM);
            let local_needed: Vec<f64> =
                local_top.iter().zip(&centres).map(|(h, c)| np_max2(*h, c[2]) - (c[2] - radius)).collect();
            let local_picked: Vec<f64> = (0..reached.len()).filter(|i| reached[*i]).map(|i| local_needed[i]).collect();

            // 2. Total holder clearance stickout within `holder_radius + HOLDER_CLEARANCE_MM` (checked against `cutter_stickout_mm`).
            let holder_radius = holders.iter().find(|(r, _)| *r == radius).map(|(_, h)| *h).unwrap_or(f64::NAN);
            let holder = heights.highest(&plane, holder_radius + HOLDER_CLEARANCE_MM, true);
            let holder_needed: Vec<f64> = holder
                .iter()
                .zip(&local_needed)
                .zip(&centres)
                .map(|((h, loc), c)| np_max2(np_max2(*h, c[2]) - (c[2] - radius), *loc))
                .collect();
            let holder_picked: Vec<f64> =
                (0..reached.len()).filter(|i| reached[*i]).map(|i| holder_needed[i]).collect();

            rows.push(RadiusRow {
                radius_mm: radius,
                reach_mm: if local_picked.is_empty() {
                    None
                } else {
                    Some(local_picked.iter().copied().fold(local_picked[0], np_max2))
                },
                stickout_mm: if holder_picked.is_empty() {
                    None
                } else {
                    Some(holder_picked.iter().copied().fold(holder_picked[0], np_max2))
                },
                blocked: (0..reached.len()).filter(|i| facing[*i] && blocked[*i] && !corner[*i]).count() as i64,
                reached,
            });
        }
        result.setups.insert(selector.clone(), SetupFacts { facing, radii: rows });
    }
    result
}

/// `SURFACE_KINDS` of the Python module.
pub fn surface_kinds(name: &str) -> Option<&'static str> {
    Some(match name {
        "SPHERE" => "sphere",
        "TORUS" => "torus",
        "BSPLINE" => "bspline",
        "BEZIER" => "bezier",
        "REVOLUTION" => "revolution",
        "EXTRUSION" => "extrusion",
        "OFFSET" => "offset",
        "PLANE" => "plane",
        "CYLINDER" => "cylinder",
        "CONE" => "cone",
        _ => return None,
    })
}

const EXTRUDED_RULED_MAX_MIN_CURVATURE: f64 = 1e-3;
const EXTRUDED_MIN_HEIGHT_MM: f64 = 0.05;
const WALL_TO_FLOOR_TORUS_MAX_MINOR_RADIUS_MM: f64 = 1.0;

/// Detect whether a concave torus face is a small horizontal wall-to-floor bottom corner fillet
/// coaxial with a cardinal setup axis (e.g. `PT-012506` `F2, F13, F79, F104` — R0.2 quarter-torus
/// blending a vertical cylinder wall to a horizontal planar floor in an open bore/shoulder).
///
/// Strictly rejects:
/// - 180° semicircular annular mould troughs (like `PT-009014` O-ring moulds, whose radial span is
///   `~2 * minor_r` and whose sample normals point both radially inward AND outward).
/// - Large sculpted/bull-nose fillets (`minor_r > 1.0 mm` or `major_r < 3.0 * minor_r`).
/// - Non-cardinal / tilted tori or convex outer fillets.
pub fn is_horizontal_wall_to_floor_torus_fillet(
    torus_origin: Vec3,
    torus_axis: Vec3,
    major_r: f64,
    minor_r: f64,
    samples: &Samples,
    face_box: Option<[f64; 6]>,
) -> bool {
    if !major_r.is_finite()
        || !minor_r.is_finite()
        || minor_r <= 0.0
        || minor_r > WALL_TO_FLOOR_TORUS_MAX_MINOR_RADIUS_MM + 1e-6
        || major_r < 3.0 * minor_r - 1e-6
        || major_r + minor_r < 3.0 - 1e-6
    {
        return false;
    }
    if samples.points.len() < 3 || samples.normals.len() != samples.points.len() {
        return false;
    }
    // Must be concave (bottom corner fillet, not a convex outer round).
    let concave_count = samples.concave.iter().filter(|&&c| c > FLAT_CURVATURE).count();
    if concave_count * 2 <= samples.concave.len() {
        return false;
    }
    let axis_norm = norm3(&torus_axis);
    if !axis_norm.is_finite() || axis_norm <= 1e-12 {
        return false;
    }
    let axis = [
        torus_axis[0] / axis_norm,
        torus_axis[1] / axis_norm,
        torus_axis[2] / axis_norm,
    ];
    let parallel_dot = crate::face_check::PARALLEL_DOT;
    let Some(cardinal_idx) = (0..3).find(|&idx| axis[idx].abs() >= parallel_dot) else {
        return false;
    };

    let max_quarter_span = 1.25 * minor_r + 0.05;
    if let Some(bbox) = face_box {
        let box_axial = (bbox[3 + cardinal_idx] - bbox[cardinal_idx]).abs();
        if !box_axial.is_finite() || box_axial > max_quarter_span {
            return false;
        }
    }

    let mut axial_min = f64::INFINITY;
    let mut axial_max = f64::NEG_INFINITY;
    let mut rad_min = f64::INFINITY;
    let mut rad_max = f64::NEG_INFINITY;
    let mut min_rad_dot = f64::INFINITY;
    let mut max_rad_dot = f64::NEG_INFINITY;
    let mut min_ax_dot = f64::INFINITY;
    let mut max_ax_dot = f64::NEG_INFINITY;
    let mut minor_concave_count = 0usize;

    for (p, n) in samples.points.iter().zip(&samples.normals) {
        let n_norm = norm3(n);
        if !n_norm.is_finite() || n_norm <= 1e-12 {
            return false;
        }
        let nu = [n[0] / n_norm, n[1] / n_norm, n[2] / n_norm];
        let offset = sub3(p, &torus_origin);
        let along = sc_np::np_dot(&offset, &axis);
        let radial = [
            offset[0] - along * axis[0],
            offset[1] - along * axis[1],
            offset[2] - along * axis[2],
        ];
        let r_dist = norm3(&radial);
        if !r_dist.is_finite() || r_dist <= 1e-6 {
            return false;
        }
        let r_unit = [radial[0] / r_dist, radial[1] / r_dist, radial[2] / r_dist];
        let r_dot = sc_np::np_dot(&nu, &r_unit);
        let a_dot = sc_np::np_dot(&nu, &axis);
        // Verify the minor cross-section itself is concave (outward normal points toward the
        // minor-circle center at r = major_r, along = 0), rejecting saddle-shaped convex outer
        // edge-break rounds that wrap around a concave vertical corner (e.g. PT-015259).
        let minor_outward_dot = (r_dist - major_r) * r_dot + along * a_dot;
        if minor_outward_dot < -0.25 * minor_r {
            minor_concave_count += 1;
        }

        axial_min = axial_min.min(along);
        axial_max = axial_max.max(along);
        rad_min = rad_min.min(r_dist);
        rad_max = rad_max.max(r_dist);
        min_rad_dot = min_rad_dot.min(r_dot);
        max_rad_dot = max_rad_dot.max(r_dot);
        min_ax_dot = min_ax_dot.min(a_dot);
        max_ax_dot = max_ax_dot.max(a_dot);
    }

    if minor_concave_count * 2 <= samples.points.len() {
        return false;
    }
    if (axial_max - axial_min) > max_quarter_span || (rad_max - rad_min) > max_quarter_span {
        return false;
    }
    // Quarter-torus fillet has strictly one-sided radial normals (all inward for an internal bore
    // corner OR all outward for an external boss/shoulder corner) AND one-sided axial normals.
    let radial_one_sided = max_rad_dot <= 0.05 || min_rad_dot >= -0.05;
    let axial_one_sided = max_ax_dot <= 0.05 || min_ax_dot >= -0.05;
    radial_one_sided && axial_one_sided
}

/// Pure core of [`vertical_extruded_wall`]: verifies that a non-analytic face is a strictly vertical
/// linear extrusion or developable/ruled spline wall along a cardinal axis (`z`, `x`, or `y`).
///
/// Preserves strict zero-false-positive invariants:
/// - Rejects analytic/revolved kinds (`plane`, `cylinder`, `cone`, `sphere`, `torus`, `revolution`).
/// - Requires `>= 4` samples.
/// - For `extrusion`, requires `extrusion_dir` aligned with a cardinal axis (`|d[a]| >= PARALLEL_DOT`).
/// - For `bspline`/`bezier`/`offset`/`freeform`, requires developable/ruled flatness (`min_abs_curvature`
///   defined on `>= 50%` of samples and every defined value `<= 1e-3`).
/// - Strictly requires EVERY sample normal to satisfy `|n[a]| <= ACROSS` (`<= 1°` from vertical),
///   axial height `> 0.05 mm`, and samples spanning `>= 50%` of `face_box` along that axis when provided.
pub fn vertical_extruded_wall_checked(
    extrusion_dir: Option<Vec3>,
    kind: &Value,
    samples: &Samples,
    face_box: Option<[f64; 6]>,
) -> Option<ExtrudedWallInfo> {
    let surface_kind = get_str(kind, "kind").unwrap_or("freeform");
    if !matches!(surface_kind, "extrusion" | "bspline" | "bezier" | "offset" | "freeform") {
        return None;
    }
    if samples.points.len() < 4 || samples.normals.len() != samples.points.len() {
        return None;
    }

    let parallel_dot = crate::face_check::PARALLEL_DOT;
    let across = crate::face_check::ACROSS();
    const CARDINAL: [(&str, usize); 3] = [("z", 2), ("x", 0), ("y", 1)];

    let candidate_axes: Vec<(&str, usize)> = if surface_kind == "extrusion" {
        let d = extrusion_dir?;
        let d_norm = norm3(&d);
        if !d_norm.is_finite() || d_norm <= 1e-12 {
            return None;
        }
        let matched = CARDINAL
            .iter()
            .copied()
            .find(|&(_, idx)| (d[idx] / d_norm).abs() >= parallel_dot)?;
        vec![matched]
    } else {
        if samples.min_abs_curvature.len() != samples.points.len() {
            return None;
        }
        let mut defined_count = 0usize;
        for curv in &samples.min_abs_curvature {
            if let Some(k) = curv {
                if !k.is_finite() || *k > EXTRUDED_RULED_MAX_MIN_CURVATURE {
                    return None;
                }
                defined_count += 1;
            }
        }
        if defined_count * 2 < samples.points.len() {
            return None;
        }
        CARDINAL.to_vec()
    };

    let max_k = samples.concave.iter().copied().fold(0.0_f64, py_max2);
    let concave_radius_mm = if max_k > FLAT_CURVATURE {
        Some(py_round(1.0 / max_k, 4))
    } else {
        None
    };

    for (axis_name, axis_idx) in candidate_axes {
        let all_vertical = samples.normals.iter().all(|n| {
            let n_norm = norm3(n);
            n_norm.is_finite() && n_norm > 1e-12 && (n[axis_idx] / n_norm).abs() <= across
        });
        if !all_vertical {
            continue;
        }
        let mut axial_min = f64::INFINITY;
        let mut axial_max = f64::NEG_INFINITY;
        for p in &samples.points {
            let v = p[axis_idx];
            if !v.is_finite() {
                axial_min = f64::NAN;
                break;
            }
            if v < axial_min {
                axial_min = v;
            }
            if v > axial_max {
                axial_max = v;
            }
        }
        if !axial_min.is_finite() || !axial_max.is_finite() {
            continue;
        }
        let sample_span = axial_max - axial_min;
        if sample_span <= EXTRUDED_MIN_HEIGHT_MM {
            continue;
        }
        if let Some(bbox) = face_box {
            let box_span = bbox[3 + axis_idx] - bbox[axis_idx];
            if !box_span.is_finite() || box_span <= EXTRUDED_MIN_HEIGHT_MM || sample_span < 0.5 * box_span {
                continue;
            }
        }
        return Some(ExtrudedWallInfo {
            axis: axis_name.to_string(),
            surface_kind: surface_kind.to_string(),
            concave_radius_mm,
            axial_min_mm: axial_min,
            axial_max_mm: axial_max,
            sample_points: samples.points.clone(),
            sample_normals: samples.normals.clone(),
        });
    }
    None
}

/// Detect whether `face` is a strictly vertical 2D extruded or ruled spline wall along a cardinal axis.
pub fn vertical_extruded_wall(face: &CqFace, kind: &Value, samples: &Samples) -> Option<ExtrudedWallInfo> {
    let surface_kind = get_str(kind, "kind").unwrap_or("freeform");
    let extrusion_dir = if surface_kind == "extrusion" {
        face.extrusion_direction().ok().flatten()
    } else {
        None
    };
    let face_box = face
        .triangulation()
        .ok()
        .flatten()
        .and_then(|(nodes, _)| (!nodes.is_empty()).then(|| _face_box(&nodes)));
    vertical_extruded_wall_checked(extrusion_dir, kind, samples, face_box)
}

// py: backend/app/services/milling_surface_finish.py::surface_kind @ d5269519d4ce
pub fn surface_kind(face: &CqFace) -> Value {
    let kind = match face.geom_type() {
        Ok(name) => surface_kinds(&name).unwrap_or("freeform"),
        Err(_) => return json!({"kind": "freeform"}),
    };
    let mut found = JsonMap::new();
    found.insert("kind".into(), json!(kind));
    if kind == "sphere" {
        if let Ok(radius) = face.sphere_radius() {
            found.insert("radius_mm".into(), num_f(py_round(radius, 4)));
        }
    } else if kind == "torus" {
        if let Ok((major, minor)) = face.torus_radii() {
            found.insert("major_radius_mm".into(), num_f(py_round(major, 4)));
            found.insert("minor_radius_mm".into(), num_f(py_round(minor, 4)));
        }
    }
    Value::Object(found)
}

// py: backend/app/services/milling_surface_finish.py::_bounds @ e8e241da9431
// py-suspect-ok: the OCCT box is CqShape::fast_box
pub fn _bounds(shape: &CqShape) -> ScResult<(Vec3, Vec3)> {
    let (low, high) = shape.fast_box()?;
    Ok((low, sub3(&high, &low)))
}

// py: backend/app/services/milling_surface_finish.py::_shape_key @ a2378c83d83f
pub fn _shape_key(shape: &CqShape, rotation: Option<&Value>) -> ScResult<String> {
    let (low, size) = _bounds(shape)?;
    let mut parts: Vec<String> = low.iter().chain(size.iter()).map(|x| py_float_repr(np_round(*x, 4))).collect();
    parts.push(shape.faces()?.len().to_string());
    let rows: Vec<String> = as_list(rotation.unwrap_or(&NONE))
        .iter()
        .map(|row| {
            let values: Vec<String> =
                as_list(row).iter().map(|v| py_float_repr(py_round(py_float(v).unwrap_or(f64::NAN), 9))).collect();
            format!("({})", values.join(", "))
        })
        .collect();
    parts.push(format!("({})", rows.join(", ")));
    Ok(format!("({})", parts.join(", ")))
}

/// `surface_facts` result.
#[derive(Clone, Debug)]
pub struct SurfaceFactsResult {
    pub schema: &'static str,
    pub faces: IndexMap<String, FaceFacts>,
    pub shape_index: IndexMap<String, usize>,
    pub cell_mm: f64,
    pub milliseconds: f64,
}

// py: backend/app/services/milling_surface_finish.py::surface_facts @ 6cb308cc1180
pub fn surface_facts(
    shape: &CqShape,
    faces: &[Value],
    radii_holders: &[(f64, f64)],
    rotation: Option<&Value>,
    source_key: Option<&str>,
    revolution: Option<&Value>,
) -> ScResult<Arc<SurfaceFactsResult>> {
    surface_facts_with_shanks(shape, faces, radii_holders, None, rotation, source_key, revolution)
}

/// Like [`surface_facts`], accepting optional per-ball-radius shank radii `(radius_mm, shank_radius_mm)`
/// for local flute/neck reach checks separate from holder-clearance stickout.
pub fn surface_facts_with_shanks(
    shape: &CqShape,
    faces: &[Value],
    radii_holders: &[(f64, f64)],
    radii_shanks: Option<&[(f64, f64)]>,
    rotation: Option<&Value>,
    source_key: Option<&str>,
    revolution: Option<&Value>,
) -> ScResult<Arc<SurfaceFactsResult>> {
    let started = sc_py::MonotonicTimer::now();
    let source = match source_key {
        Some(key) if !key.is_empty() => py_repr(&json!(key)),
        _ => _shape_key(shape, rotation)?,
    };
    let mut ids: Vec<String> = faces.iter().map(|face| py_str(get(face, "id"))).collect();
    ids.sort();
    let mut holders: Vec<(f64, f64)> = radii_holders.to_vec();
    holders.sort_by(|a, b| PyFloat(a.0).cmp(&PyFloat(b.0)).then(PyFloat(a.1).cmp(&PyFloat(b.1))));
    let mut shanks_sorted: Vec<(f64, f64)> = radii_shanks.unwrap_or(&[]).to_vec();
    shanks_sorted.sort_by(|a, b| PyFloat(a.0).cmp(&PyFloat(b.0)).then(PyFloat(a.1).cmp(&PyFloat(b.1))));
    let empty = json!({});
    let mut items: Vec<(String, Value)> = as_dict(revolution.unwrap_or(&empty))
        .map(|d| d.iter().map(|(k, v)| (k.clone(), v.clone())).collect())
        .unwrap_or_default();
    items.sort_by(|a, b| a.0.cmp(&b.0));
    let revolution_repr = format!(
        "[{}]",
        items.iter().map(|(k, v)| format!("({}, {})", py_repr(&json!(k)), py_repr(v))).collect::<Vec<_>>().join(", ")
    );
    let key = format!(
        "{}|{}|{}|{}|{}",
        source,
        ids.join("\u{0}"),
        holders.iter().map(|(r, h)| format!("{}:{}", py_float_repr(*r), py_float_repr(*h))).collect::<Vec<_>>().join(","),
        shanks_sorted.iter().map(|(r, s)| format!("{}:{}", py_float_repr(*r), py_float_repr(*s))).collect::<Vec<_>>().join(","),
        revolution_repr
    );
    {
        let mut cache = _CACHE.lock().unwrap();
        if let Some(found) = cache.get(&key).cloned() {
            cache.shift_remove(&key);
            cache.insert(key.clone(), found.clone());
            return Ok(found);
        }
    }
    // A copy, also without a frame: the mesh of this check must not replace the one of the shape's other readers.
    let rows = match rotation {
        Some(found) if truthy(found) => crate::milling_surface_extraction::rotation_rows(found)?,
        _ => crate::machining_frame::IDENTITY,
    };
    let mesh_cache_key = format!(
        "{}|{:?}",
        source,
        rows.iter().flat_map(|r| r.iter().map(|v| py_round(*v, 9).to_bits())).collect::<Vec<_>>()
    );
    let cached_mesh: Option<Arc<(_Mesh, IndexMap<String, _HeightMap>)>> = {
        let mut cache = _MESH_CACHE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(found) = cache.get(&mesh_cache_key).cloned() {
            cache.shift_remove(&mesh_cache_key);
            cache.insert(mesh_cache_key.clone(), found.clone());
            Some(found)
        } else {
            None
        }
    };
    let (mesh_arc, rotated_opt): (Arc<(_Mesh, IndexMap<String, _HeightMap>)>, Option<CqShape>) = match cached_mesh {
        Some(found) => (found, None),
        None => {
            let rotated: CqShape = crate::machining_frame::rotated_shape(shape, &rows)?;
            let mesh = _Mesh::__init__(&rotated)?;
            let maps = if !mesh.points.is_empty() { height_maps(&mesh.points, mesh.cell)? } else { IndexMap::new() };
            let entry = Arc::new((mesh, maps));
            {
                let mut cache = _MESH_CACHE.lock().unwrap_or_else(|e| e.into_inner());
                cache.insert(mesh_cache_key, entry.clone());
                if cache.len() > _CACHE_SIZE {
                    cache.shift_remove_index(0);
                }
            }
            (entry, Some(rotated))
        }
    };
    let (mesh, maps) = (&mesh_arc.0, &mesh_arc.1);
    let index_of = match_faces(mesh, faces)?;
    let mut radii: Vec<f64> = radii_holders.iter().map(|(r, _)| *r).collect();
    radii.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    // Shared CoaxialAtlas turned-face truth: when `revolution` is active and the shape is backed
    // by a zero-copy SolidCore B-Rep, resolve coaxial turned faces (including interrupted arcs
    // and toroidal shoulder fillets) once via MfgModelCache.
    let coaxial_turned: HashSet<u32> = {
        #[cfg(feature = "solidcore")]
        {
            revolution
                .filter(|r| truthy(r))
                .and_then(crate::mfg_model_bridge::turning_axis_from_revolution)
                .and_then(|axis| {
                    let rot_owned;
                    let rot_ref = match &rotated_opt {
                        Some(r) => r,
                        None => {
                            rot_owned = crate::machining_frame::rotated_shape(shape, &rows).ok()?;
                            &rot_owned
                        }
                    };
                    let brep = rot_ref.wrapped.as_ref()?.solidcore_brep()?;
                    let model = crate::mfg_model_bridge::mfg_model_from_brep_arc(None, brep).ok()?;
                    Some(turned_faces_from_mfg_model(&model, axis))
                })
                .unwrap_or_default()
        }
        #[cfg(not(feature = "solidcore"))]
        {
            HashSet::new()
        }
    };
    let mut facts: IndexMap<String, FaceFacts> = IndexMap::new();
    for face in faces {
        let index = index_of.get(&py_str(get(face, "id"))).copied();
        let samples = match index {
            Some(index) => mesh.samples(index)?,
            None => None,
        };
        let (index, samples) = match (index, samples) {
            (Some(i), Some(s)) => (i, s),
            _ => continue,
        };
        if truthy(get(face, "on_hole_axis")) && !outside_cone(&samples, face)? {
            continue; // a countersink or a hole entry: its hole step makes it
        }
        let kind = surface_kind(&mesh.faces[index].face);
        if let Some(revolution) = revolution.filter(|r| truthy(r)) {
            let empty_s = json!("");
            let empty_d = json!({});
            let axis = py_str(or(get(revolution, "axis"), &empty_s));
            if coaxial_turned.contains(&(index as u32))
                || of_revolution(&samples, &axis, or(get(revolution, "centre"), &empty_d))
            {
                // A face of the turned profile (d2o#1707, shared CoaxialAtlas truth): the lathe makes it.
                facts.insert(
                    py_str(get(face, "id")),
                    FaceFacts { turned: true, area_mm2: mesh.faces[index].area, surface: kind, ..Default::default() },
                );
                continue;
            }
        }
        let record = &mesh.faces[index];
        let mut found = _facts_with_shanks(&samples, &maps, &radii, radii_holders, radii_shanks, mesh.cell);
        if get(&kind, "kind") == &json!("sphere") && found.concave_radius_mm.is_some() && truthy(get(&kind, "radius_mm"))
        {
            // A concave sphere has one radius: the exact one, not the least of the sampled curvatures.
            found.concave_radius_mm = Some(py_float(get(&kind, "radius_mm"))?);
        }
        found.area_mm2 = record.area;
        let record_box = record.nodes.as_ref().filter(|n| !n.is_empty()).map(|n| _face_box(n));
        let mut surface_kind_val = kind.clone();
        if get_str(&kind, "kind") == Some("torus") {
            if let (Ok((major, minor)), Ok((origin, axis))) =
                (record.face.torus_radii(), record.face.torus_axis())
            {
                if is_horizontal_wall_to_floor_torus_fillet(
                    origin,
                    axis,
                    major,
                    minor,
                    &samples,
                    record_box,
                ) {
                    found.wall_to_floor_fillet = true;
                    if let Value::Object(ref mut map) = surface_kind_val {
                        map.insert("wall_to_floor_fillet".into(), json!(true));
                    }
                }
            }
        }
        found.surface = surface_kind_val;
        let ext_dir = if get_str(&kind, "kind") == Some("extrusion") {
            record.face.extrusion_direction().ok().flatten()
        } else {
            None
        };
        found.extruded_wall = vertical_extruded_wall_checked(ext_dir, &kind, &samples, record_box);
        // Most samples bend away from the tool: a cavity (a dish), whose waste a rough step takes first (d2o#2123).
        let bending = samples.concave.iter().filter(|c| **c > FLAT_CURVATURE).count() as f64;
        found.concave = bending / (samples.concave.len() as f64) > 0.5;
        found.triangles = match (&record.nodes, &record.triangles) {
            (Some(nodes), Some(triangles)) if !triangles.is_empty() => {
                triangles.iter().map(|t| [nodes[t[0]], nodes[t[1]], nodes[t[2]]]).collect()
            }
            _ => vec![],
        };
        facts.insert(py_str(get(face, "id")), found);
    }
    let elapsed = started.elapsed().as_secs_f64();
    let result = Arc::new(SurfaceFactsResult {
        schema: SCHEMA,
        faces: facts,
        shape_index: index_of,
        cell_mm: mesh.cell,
        milliseconds: py_round(elapsed * 1000.0, 1),
    });
    {
        let mut cache = _CACHE.lock().unwrap();
        cache.insert(key, result.clone());
        if cache.len() > _CACHE_SIZE {
            cache.shift_remove_index(0);
        }
    }
    Ok(result)
}

/// The choices of `_choose` for one part: (radius, sorted fitting ids) -> tool (or None).
pub type Chosen = HashMap<String, Option<Value>>;

// py: backend/app/services/milling_surface_finish.py::_choose @ 649d4906cfab
pub fn _choose(
    cutters: &[Value],
    radius: f64,
    reach: f64,
    material: &Value,
    chosen: Option<&mut Chosen>,
) -> ScResult<Option<Value>> {
    _choose_with_stickout(cutters, radius, reach, reach, material, chosen)
}

/// Choose the best ball end mill of `radius` that satisfies BOTH:
/// - local flute/neck cavity reach (`cutter_reach_mm(cutter) >= reach`), AND
/// - total holder-to-tip clearance stickout (`cutter_stickout_mm(cutter) >= stickout`).
pub fn _choose_with_stickout(
    cutters: &[Value],
    radius: f64,
    reach: f64,
    stickout: f64,
    material: &Value,
    chosen: Option<&mut Chosen>,
) -> ScResult<Option<Value>> {
    let mut fitting: Vec<Value> = Vec::new();
    for cutter in cutters {
        let diameter = py_float(get(cutter, "diameter_mm"))?;
        let flute_reach = cutter_reach_mm(cutter);
        let max_stickout = cutter_stickout_mm(cutter);
        if (diameter / 2.0 - radius).abs() <= 1e-6
            && flute_reach >= reach - 1e-6
            && max_stickout >= stickout - 1e-6
        {
            fitting.push(cutter.clone());
        }
    }
    if fitting.is_empty() {
        return Ok(None);
    }
    let mut ids: Vec<String> = fitting.iter().map(|cutter| py_str(get(cutter, "id"))).collect();
    ids.sort();
    let key = format!("{}|{}", py_float_repr(radius), ids.join("\u{0}"));
    if let Some(chosen) = &chosen {
        if let Some(found) = chosen.get(&key) {
            return Ok(found.clone());
        }
    }
    let depth = py_max2(reach, 0.001);
    let tool: Option<Value> =
        crate::milling_catalogue::best_cutter(&fitting, material.as_str(), depth, None, true, 1.0, None)?;
    if let Some(chosen) = chosen {
        chosen.insert(key, tool.clone());
    }
    Ok(tool)
}

// py: backend/app/services/milling_surface_finish.py::finish_cost @ a947a8b7f7a7
pub fn finish_cost(tool: &Value, radius: f64, context: Option<&Value>, material: &Value) -> ScResult<Option<f64>> {
    let empty = json!({});
    let context = or(crate::milling_catalogue::cost_context_of(tool), context.unwrap_or(&NONE));
    let context = or(context, &empty);
    let rates = or(get(context, "rates"), &empty);
    let grade = as_list(get(context, "materials"))
        .iter()
        .find(|grade| py_eq(get(grade, "engine_material_key"), material))
        .cloned()
        .unwrap_or_else(|| json!({}));
    let family = json!({"material_family": get(&grade, "family")});
    let cutting_group: &str = crate::cutting_data_model::milling_cutting_group(&family);
    let cutting = get(or(get(or(get(rates, "cutting_data"), &empty), "groups"), &empty), cutting_group).clone();
    let machine = get(context, "machine");
    let feed: Option<f64> = crate::milling_time::_Feeds::__init__(
        if cutting.is_null() { None } else { Some(&cutting) },
        rates,
        if machine.is_null() { None } else { Some(machine) },
        Some(cutting_group),
        None,
    )
    .feed(tool, None, None)?;
    let step = scallop_step(radius, or_num(_number(get(rates, "surface_scallop_mm")), Some(SCALLOP_MM)).unwrap());
    let hourly = or_num(_number(get(rates, "rate_per_hour")), Some(0.0)).unwrap()
        + or_num(_number(get(rates, "labor_rate_per_hour")), Some(0.0)).unwrap();
    let group: String = crate::tool_wear::iso_group(&family, None).unwrap_or_else(|| "None".to_string());
    let life = or(get(or(get(context, "life"), &empty), "minutes"), &empty);
    let minutes = or_num(
        _number(get(life, &format!("end_mill_finishing:{group}"))),
        _number(get(life, &format!("end_mill:{group}"))),
    );
    let price = _number(get(tool, "price_inr"));
    let feed = match feed {
        Some(f) if f != 0.0 => f,
        _ => return Ok(None),
    };
    if step <= 0.0 || hourly == 0.0 {
        return Ok(None);
    }
    let minutes = match minutes {
        Some(m) if m != 0.0 => m,
        _ => return Ok(None),
    };
    let price = match price {
        Some(p) if p != 0.0 => p,
        _ => return Ok(None),
    };
    let pack = py_max2(or_num(_number(get(tool, "pack_qty")), Some(1.0)).unwrap(), 1.0);
    let per_minute = hourly / 60.0 + price / pack / minutes;
    Ok(Some(per_minute / (step * feed)))
}

/// (radius, the samples the ball reaches, tool) of one setup of `face_plan`.
pub type SetupChoice = (f64, Vec<bool>, Value);

// py: backend/app/services/milling_surface_finish.py::_cheapest @ a93bc27a38a5
pub fn _cheapest(
    cutters: &[Value],
    found: SetupChoice,
    reach: f64,
    material: &Value,
    chosen: Option<&mut Chosen>,
    context: Option<&Value>,
) -> ScResult<SetupChoice> {
    _cheapest_with_stickout(cutters, found, reach, reach, material, chosen, context)
}

/// Adaptive maximum preferred ball end mill radius (mm) based on 3D face area when no explicit
/// pricing/cost context overrides sizing. Prevents blindly selecting giant Ø16–Ø20 mm ball mills
/// (which lack 4D/6D long-neck reach and explode drop-cutter neighborhoods) when standard Ø6–Ø12 mm
/// ball end mills fit cleanly.
pub fn adaptive_preferred_ball_radius_mm(area_mm2: f64) -> f64 {
    if !area_mm2.is_finite() || area_mm2 <= 0.0 {
        return 6.0; // Ø12 mm default ceiling
    }
    let span = area_mm2.sqrt();
    if span < 16.0 {
        4.0 // Ø8 mm for compact fillets / small sculpted faces
    } else if span < 35.0 {
        5.0 // Ø10 mm for medium 3D faces
    } else {
        6.0 // Ø12 mm sweet spot (full 2D/4D/6D long-neck catalog reach up to 72 mm)
    }
}

pub fn _cheapest_with_stickout(
    cutters: &[Value],
    found: SetupChoice,
    reach: f64,
    stickout: f64,
    material: &Value,
    chosen: Option<&mut Chosen>,
    context: Option<&Value>,
) -> ScResult<SetupChoice> {
    _cheapest_with_stickout_preferred(cutters, found, reach, stickout, material, chosen, context, None)
}

pub fn _cheapest_with_stickout_preferred(
    cutters: &[Value],
    found: SetupChoice,
    reach: f64,
    stickout: f64,
    material: &Value,
    mut chosen: Option<&mut Chosen>,
    context: Option<&Value>,
    preferred_max_radius: Option<f64>,
) -> ScResult<SetupChoice> {
    let (radius, covers, tool) = found.clone();
    let mut smaller: Vec<f64> = Vec::new();
    for cutter in cutters {
        let half = py_float(get(cutter, "diameter_mm"))? / 2.0;
        if half < radius - 1e-6 && !smaller.iter().any(|x| *x == half) {
            smaller.push(half);
        }
    }
    smaller.sort_by(|a, b| PyFloat(*b).cmp(&PyFloat(*a)));
    let mut options: Vec<(f64, Value)> = vec![(radius, tool)];
    for other in smaller {
        if let Some(choice) = _choose_with_stickout(cutters, other, reach, stickout, material, chosen.as_deref_mut())? {
            options.push((other, choice));
        }
    }
    if options.len() == 1 {
        return Ok(found);
    }
    if crate::milling_catalogue::purchase_rule(context) == crate::milling_catalogue::WHEN_NEEDED {
        let kept: Vec<(f64, Value)> =
            options.iter().filter(|item| get(&item.1, "source") != &json!("catalogue")).cloned().collect();
        if !kept.is_empty() {
            options = kept;
        }
    }
    let mut costs: Vec<(Option<f64>, f64, Value)> = Vec::new();
    for (other, choice) in &options {
        costs.push((finish_cost(choice, *other, context, material)?, *other, choice.clone()));
    }
    if costs.iter().any(|(cost, _, _)| cost.is_none()) {
        // Without pricing/rate context (e.g. standalone CLI), apply adaptive ball-mill sizing
        // instead of blindly keeping a giant Ø20 mm ball end mill when Ø6–Ø12 mm fits cleanly.
        if let Some(cap_r) = preferred_max_radius {
            if let Some((best_r, best_tool)) = options
                .iter()
                .filter(|(r, _)| *r <= cap_r + 1e-6)
                .max_by(|a, b| PyFloat(a.0).cmp(&PyFloat(b.0)))
            {
                return Ok((*best_r, covers, best_tool.clone()));
            }
        }
        // Still respect the WHEN_NEEDED owned-tool filter if options was narrowed above.
        if let Some((best_r, best_tool)) = options.first() {
            return Ok((*best_r, covers, best_tool.clone()));
        }
        return Ok(found);
    }
    let best = py_min_by_key(costs.into_iter(), |item| (PyFloat(item.0.unwrap()), PyFloat(-item.1))).unwrap();
    Ok((best.1, covers, best_tool_or_best(best.2)))
}

#[inline]
fn best_tool_or_best(v: Value) -> Value {
    v
}

// py: backend/app/services/milling_surface_finish.py::face_plan @ 04c7e60cbdd3
pub fn face_plan(
    facts: &FaceFacts,
    cutters: &[Value],
    material: &Value,
    mut chosen: Option<&mut Chosen>,
    context: Option<&Value>,
    prefer: Option<&IndexSet<String>>,
) -> ScResult<Value> {
    let mut best: IndexMap<String, SetupChoice> = IndexMap::new();
    let mut reach_of: IndexMap<String, f64> = IndexMap::new();
    let mut short: Vec<(bool, f64, &Vec<bool>)> = Vec::new();
    let count = |covers: &Vec<bool>| covers.iter().filter(|x| **x).count();
    for (selector, setup) in &facts.setups {
        for row in &setup.radii {
            if !row.reached.iter().any(|x| *x) {
                continue;
            }
            let reach = row.reach_mm.unwrap();
            let stickout = row.stickout_mm.unwrap_or(reach);
            let tool = _choose_with_stickout(cutters, row.radius_mm, reach, stickout, material, chosen.as_deref_mut())?;
            let tool = match tool {
                Some(tool) => tool,
                None => {
                    let local_ok = _choose_with_stickout(cutters, row.radius_mm, reach, reach, material, None)?.is_some();
                    let failed_depth = if local_ok { stickout } else { reach };
                    short.push((row.reached.iter().all(|x| *x), failed_depth, &row.reached));
                    continue;
                }
            };
            let covers = row.reached.clone();
            let replace = match best.get(selector) {
                None => true,
                Some(previous) => count(&covers) > count(&previous.1),
            };
            if replace {
                best.insert(selector.clone(), (row.radius_mm, covers.clone(), tool));
                reach_of.insert(selector.clone(), reach);
            }
            if covers.iter().all(|x| *x) {
                let current = best[selector].clone();
                let preferred_cap = Some(adaptive_preferred_ball_radius_mm(facts.area_mm2));
                let cheapest = _cheapest_with_stickout_preferred(
                    cutters,
                    current,
                    reach,
                    stickout,
                    material,
                    chosen.as_deref_mut(),
                    context,
                    preferred_cap,
                )?;
                best.insert(selector.clone(), cheapest);
                reach_of.insert(selector.clone(), reach);
                break;
            }
        }
    }
    let whole: Vec<(String, SetupChoice)> =
        best.iter().filter(|(_, item)| item.1.iter().all(|x| *x)).map(|(s, i)| (s.clone(), i.clone())).collect();
    let mut names: Vec<String> = best.keys().cloned().collect();
    names.sort();
    let mut pairs: Vec<(String, String)> = Vec::new();
    for (position, first) in names.iter().enumerate() {
        for second in &names[position + 1..] {
            if best[first].1.iter().zip(&best[second].1).all(|(a, b)| *a || *b) {
                pairs.push((first.clone(), second.clone()));
            }
        }
    }
    let kept_pair = prefer.is_some_and(|prefer| {
        !whole.iter().any(|(selector, _)| prefer.contains(selector))
            && pairs.iter().any(|(first, second)| prefer.contains(first) && prefer.contains(second))
    });
    if !whole.is_empty() && !kept_pair {
        let ordered = py_sorted_by_key(whole.iter().cloned(), |pair| PyFloat(-pair.1 .0), false);
        let mut alternatives = JsonMap::new();
        for (selector, item) in &ordered {
            alternatives.insert(selector.clone(), item.2.clone());
        }
        let mut reach = JsonMap::new();
        for (selector, _) in &whole {
            if let Some(value) = reach_of.get(selector) {
                reach.insert(selector.clone(), num_f(py_round(*value, 3)));
            }
        }
        return Ok(json!({"alternatives": alternatives, "reach": reach}));
    }
    if !pairs.is_empty() {
        let in_prefer = |item: &String| prefer.map(|p| p.contains(item)).unwrap_or(false);
        let (first, second) = py_max_by_key(pairs.iter().cloned(), |pair| {
            (
                in_prefer(&pair.0) as i64 + in_prefer(&pair.1) as i64,
                PyFloat(best[&pair.0].0.min(best[&pair.1].0)),
            )
        })
        .unwrap();
        let covers = &best[&first].1;
        let share = covers.iter().filter(|x| **x).count() as f64 / covers.len() as f64;
        let mut both = JsonMap::new();
        both.insert(first.clone(), best[&first].2.clone());
        both.insert(second.clone(), best[&second].2.clone());
        let mut shares = JsonMap::new();
        shares.insert(first.clone(), num_f(share));
        shares.insert(second.clone(), num_f(1.0 - share));
        let mut reach = JsonMap::new();
        for selector in [&first, &second] {
            if let Some(value) = reach_of.get(selector) {
                reach.insert(selector.clone(), num_f(py_round(*value, 3)));
            }
        }
        return Ok(json!({"both": both, "shares": shares, "reach": reach}));
    }
    let mut smallest: Option<f64> = None;
    for cutter in cutters {
        let diameter = py_float(get(cutter, "diameter_mm"))?;
        smallest = Some(match smallest {
            Some(s) if !(diameter < s) => s,
            _ => diameter,
        });
    }
    let concave = facts.concave_radius_mm;
    let smallest = match smallest {
        None => return Ok(json!({"limit": ["tool", null]})),
        Some(s) => s,
    };
    if let Some(concave) = concave {
        if concave < smallest / 2.0 - 1e-6 {
            return Ok(json!({"limit": ["concave", num_f(concave), num_f(smallest)]}));
        }
    }
    if !short.is_empty() {
        // Exact minimum reach threshold needed to cover 100% of samples across cardinal setups:
        // sort all available setups (`best` + `short`) by required depth ascending and stop at the
        // first depth whose cumulative union covers every sample. This avoids reporting an
        // L-shaped part's long-leg single-axis reach (e.g. 78 mm along +Y on a 34 mm tall part)
        // when shorter orthogonal setups (<Z, <X, >Z) cover 100% of the face.
        let mut ranked: Vec<(f64, &Vec<bool>)> = short
            .iter()
            .map(|(_, d, r)| (*d, *r))
            .collect();
        for (sel, item) in &best {
            let db = reach_of.get(sel).copied().unwrap_or(0.0);
            ranked.push((db, &item.1));
        }
        ranked.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut reach: Option<f64> = None;
        if let Some((_, first_mask)) = ranked.first() {
            let mut covered = vec![false; first_mask.len()];
            for (d, mask) in &ranked {
                if mask.len() == covered.len() {
                    for (c, m) in covered.iter_mut().zip(mask.iter()) {
                        *c |= *m;
                    }
                    if covered.iter().all(|x| *x) {
                        reach = Some(*d);
                        break;
                    }
                }
            }
        }
        let reach = reach.unwrap_or_else(|| {
            short
                .iter()
                .map(|(_, v, _)| *v)
                .fold(f64::INFINITY, |a, b| if b < a { b } else { a })
        });
        return Ok(json!({"limit": ["reach", num_f(reach)]}));
    }
    Ok(json!({"limit": ["covered", null]}))
}

fn fmt_g(x: f64) -> String {
    py_format_g(x)
}

fn py_format_g(x: f64) -> String {
    sc_py::py_format("g", x).unwrap_or_else(|_| py_float_repr(x))
}

// py: backend/app/services/milling_surface_finish.py::limit_reason @ ac010e8edac9
pub fn limit_reason(limits: &[Value]) -> ScResult<String> {
    let item = |limit: &Value, k: usize| -> Value { as_list(limit).get(k).cloned().unwrap_or(Value::Null) };
    let kind = py_str(&item(&limits[0], 0));
    let many = limits.len() > 1;
    if kind == "concave" {
        let mut radius = py_float(&item(&limits[0], 1))?;
        for limit in &limits[1..] {
            let value = py_float(&item(limit, 1))?;
            if value < radius {
                radius = value;
            }
        }
        let smallest = py_float(&item(&limits[0], 2))?;
        return Ok(format!(
            "{} R{} mm. The smallest ball end mill that we have or can buy is Ø{} mm.",
            if many { "The faces have concave radii down to" } else { "The face has a concave radius of" },
            fmt_g(radius),
            fmt_g(smallest)
        ));
    }
    if kind == "reach" {
        let mut reach = py_float(&item(&limits[0], 1))?;
        for limit in &limits[1..] {
            let value = py_float(&item(limit, 1))?;
            if value > reach {
                reach = value;
            }
        }
        let text = sc_py::py_format(".1f", reach)?;
        return Ok(if many {
            format!(
                "The faces are up to {text} mm below the material around them. No ball end mill that we have or can buy reaches them."
            )
        } else {
            format!(
                "The face is {text} mm below the material around it. No ball end mill that we have or can buy reaches it."
            )
        });
    }
    if kind == "covered" {
        return Ok(format!(
            "Material covers part of {} on every side a tool can come from. A 3-axis setup cannot reach it.",
            if many { "these faces" } else { "this face" }
        ));
    }
    Ok("No ball end mill that we have or can buy.".to_string())
}

// py: backend/app/services/milling_surface_finish.py::surface_candidates @ 933b5b1150cc
pub fn surface_candidates(
    part: &Value,
    end_mills: &[Value],
    excluded: &HashSet<String>,
    forced: Option<&HashSet<String>>,
) -> ScResult<Vec<Value>> {
    let faces: Vec<Value> =
        items_if_list(get(part, "faces")).iter().filter(|face| is_dict(face) && truthy(get(face, "id"))).cloned().collect();
    let empty = json!({});
    let box_ = or(get(part, "bounding_box"), &empty);
    let mut dims = JsonMap::new();
    for key in ["x", "y", "z"] {
        for side in ["min", "max"] {
            let name = format!("{key}_{side}");
            dims.insert(name.clone(), num_f(or_num(_number(get(box_, &name)), Some(0.0)).unwrap()));
        }
    }
    let dims = Value::Object(dims);
    let square = crate::face_check::_square;
    let planes: Vec<&Value> = crate::milling_setup_plan::_planes(&faces).into_iter().filter(|face| square(face)).collect();
    let across: f64 = crate::face_check::ACROSS();
    let end_mill_refs: Vec<&Value> = end_mills.iter().collect();
    let mut found = Vec::new();
    for face in &faces {
        let id = py_str(get(face, "id"));
        if excluded.contains(&id) {
            continue;
        }
        if let Some(forced) = forced {
            if !forced.is_empty() && forced.contains(&id) {
                found.push(face.clone());
                continue;
            }
        }
        let kind = get(face, "type");
        let mut face = face.clone();
        if kind == &json!("plane") {
            if square(&face) {
                continue;
            }
            let normal: Option<Vec3> = crate::face_check::_vector(get(&face, "normal"));
            let normal = normal.unwrap_or([0.0, 0.0, 0.0]);
            let along: Vec<String> = ["x", "y", "z"]
                .iter()
                .enumerate()
                .filter(|(index, _)| normal[*index].abs() <= across)
                .map(|(_, axis)| axis.to_string())
                .collect();
            if !along.is_empty() && !end_mills.is_empty() {
                let along_refs: Vec<&str> = along.iter().map(String::as_str).collect();
                let made: bool = crate::face_check::_wall_made(&face, &planes, &dims, &end_mill_refs, &along_refs)?;
                if made {
                    continue;
                }
            }
        } else if kind == &json!("cylinder") {
            let cardinal: Option<&str> = crate::face_check::_cardinal(get(&face, "axis"));
            if cardinal.is_some() {
                continue;
            }
        } else if kind == &json!("cone") {
            let hole: Option<&Value> = crate::face_check::_hole_cone(&face, part, &json!({}))?.0;
            if hole.is_some() {
                // A cone on a hole axis is a countersink or a hole entry when it faces the axis; one that faces away
                // from it is an outside taper round the bore: ``outside_cone`` decides on the part.
                if let Value::Object(map) = &mut face {
                    map.insert("on_hole_axis".into(), json!(true));
                }
            }
        }
        found.push(face);
    }
    Ok(found)
}

pub const REVOLUTION_TOLERANCE: f64 = 0.01;
pub const REVOLUTION_MIN_RADIUS_MM: f64 = 0.5;

/// Convenience predicate backed by [`turned_faces_from_mfg_model`] for checking whether a canonical
/// 0-based face index belongs to the turned profile along `turning_axis`.
pub fn is_face_turned_in_mfg_model(
    model: &d2cnc_mfg_model::MfgPartModel,
    face_index_0based: u32,
    turning_axis: [f64; 3],
) -> bool {
    turned_faces_from_mfg_model(model, turning_axis).contains(&face_index_0based)
}

// py: backend/app/services/milling_surface_finish.py::of_revolution @ ee1b1b60dd62
pub fn of_revolution(samples: &Samples, axis: &str, centre: &Value) -> bool {
    if !["x", "y", "z"].contains(&axis) {
        return false;
    }
    let direction: Vec3 = [
        if axis == "x" { 1.0 } else { 0.0 },
        if axis == "y" { 1.0 } else { 0.0 },
        if axis == "z" { 1.0 } else { 0.0 },
    ];
    let empty = json!({});
    let centre = or(centre, &empty);
    let origin: Vec3 = [
        or_num(_number(get(centre, "x")), Some(0.0)).unwrap(),
        or_num(_number(get(centre, "y")), Some(0.0)).unwrap(),
        or_num(_number(get(centre, "z")), Some(0.0)).unwrap(),
    ];
    let mut kept: Vec<(Vec3, f64, usize)> = Vec::new();
    for (index, point) in samples.points.iter().enumerate() {
        let offset = sub3(point, &origin);
        // A row of `offset @ direction` (`sc_np::np_dot`).
        let along = sc_np::np_dot(&offset, &direction);
        let radial = [offset[0] - along * direction[0], offset[1] - along * direction[1], offset[2] - along * direction[2]];
        let radius = norm3(&radial);
        if radius > REVOLUTION_MIN_RADIUS_MM {
            kept.push((radial, radius, index));
        }
    }
    if kept.len() < 3 {
        return false;
    }
    let mut largest = f64::NEG_INFINITY;
    for (radial, radius, index) in &kept {
        let unit = [radial[0] / radius, radial[1] / radius, radial[2] / radius];
        let circle = cross3(&direction, &unit);
        // A row of `np.einsum("ij,ij->i", normals[keep], circle)` (`sc_np::np_einsum_ij_ij_i` is `np_dot` of each row).
        largest = np_max2(largest, sc_np::np_dot(&samples.normals[*index], &circle).abs());
    }
    largest <= REVOLUTION_TOLERANCE
}

// py: backend/app/services/milling_surface_finish.py::outside_cone @ ddb9749592e6
pub fn outside_cone(samples: &Samples, face: &Value) -> ScResult<bool> {
    let axis: Option<Vec3> = crate::face_check::_vector(get(face, "axis"));
    let empty = json!({});
    let centre = or(get(face, "center"), &empty);
    let axis = match axis {
        Some(axis) => axis,
        None => return Ok(false),
    };
    if ["x", "y", "z"].iter().any(|key| _number(get(centre, key)).is_none()) {
        return Ok(false);
    }
    let origin = [py_float(get(centre, "x"))?, py_float(get(centre, "y"))?, py_float(get(centre, "z"))?];
    let mut outward = 0usize;
    for (point, normal) in samples.points.iter().zip(&samples.normals) {
        let offset = sub3(point, &origin);
        // A row of `offset @ axis` (`sc_np::np_dot`).
        let along = sc_np::np_dot(&offset, &axis);
        let radial = [offset[0] - along * axis[0], offset[1] - along * axis[1], offset[2] - along * axis[2]];
        // A row of `np.einsum("ij,ij->i", radial, normals)` (`sc_np::np_dot`).
        if sc_np::np_dot(&radial, normal) > 0.0 {
            outward += 1;
        }
    }
    Ok(outward as f64 / samples.points.len() as f64 > 0.5)
}

// py: backend/app/services/milling_surface_finish.py::plan_faces @ bb79f3c08b32
/// `cutters_context`: `getattr(cutters, "context", None)` (the cost data of the planning cutters).
#[allow(clippy::too_many_arguments)]
pub fn plan_faces(
    part: &Value,
    shape_loader: &dyn Fn() -> Option<(CqShape, String)>,
    cutters: Option<&[Value]>,
    cutters_context: Option<&Value>,
    rotation: Option<&Value>,
    material: &Value,
    excluded: &HashSet<String>,
    kept_shape_indexes: &HashSet<usize>,
    revolution: Option<&Value>,
    forced: Option<&HashSet<String>>,
) -> ScResult<(IndexMap<String, Value>, IndexMap<String, FaceFacts>, IndexMap<String, usize>)> {
    let end_mills: Vec<Value> =
        cutters.unwrap_or(&[]).iter().filter(|c| get(c, "category") == &json!("end_mill")).cloned().collect();
    let candidates = surface_candidates(part, &end_mills, excluded, forced)?;
    if candidates.is_empty() {
        return Ok((IndexMap::new(), IndexMap::new(), IndexMap::new()));
    }
    let context = cutters_context;
    let balls = ball_cutters(cutters);
    if balls.is_empty() {
        // No ball end mill at all (no catalogue): the faces keep the old rules and their review steps.
        return Ok((IndexMap::new(), IndexMap::new(), IndexMap::new()));
    }
    let (shape, source) = match shape_loader() {
        Some(found) => found,
        None => return Ok((IndexMap::new(), IndexMap::new(), IndexMap::new())),
    };
    let mut radii: Vec<f64> = Vec::new();
    for cutter in &balls {
        let half = py_float(get(cutter, "diameter_mm"))? / 2.0;
        if !radii.iter().any(|x| *x == half) {
            radii.push(half);
        }
    }
    radii.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
    let mut holders: Vec<(f64, f64)> = Vec::new();
    let mut shanks: Vec<(f64, f64)> = Vec::new();
    for &radius in &radii {
        let mut same = Vec::new();
        for cutter in &balls {
            if py_float(get(cutter, "diameter_mm"))? / 2.0 == radius {
                same.push(cutter.clone());
            }
        }
        holders.push((radius, _holder_radius(&same, radius)));
        shanks.push((radius, _shank_radius(&same, radius)));
    }
    let found = surface_facts_with_shanks(&shape, &candidates, &holders, Some(&shanks), rotation, Some(&source), revolution)?;
    let facts: IndexMap<String, FaceFacts> = found
        .faces
        .iter()
        .filter(|(face_id, _)| match found.shape_index.get(*face_id) {
            Some(index) => !kept_shape_indexes.contains(index),
            None => true,
        })
        .map(|(k, v)| (k.clone(), v.clone()))
        .collect();
    let mut chosen: Chosen = HashMap::new();
    let mut plans: IndexMap<String, Value> = IndexMap::new();
    for (face_id, item) in &facts {
        if item.turned || item.wall_to_floor_fillet {
            continue;
        }
        plans.insert(face_id.clone(), face_plan(item, &balls, material, Some(&mut chosen), context, None)?);
    }
    Ok((plans, facts, found.shape_index.clone()))
}

// py: backend/app/services/milling_surface_finish.py::requirements @ 277bd5273542
pub fn requirements(plans: &IndexMap<String, Value>) -> Vec<Value> {
    let mut found = Vec::new();
    for (face_id, plan) in plans {
        if let Some(alternatives) = as_dict(plan).and_then(|p| p.get("alternatives")) {
            let directions: Vec<Value> =
                as_dict(alternatives).map(|d| d.keys().map(|k| json!(k)).collect()).unwrap_or_default();
            found.push(json!({"id": format!("surface:{face_id}"), "kind": OPERATION_TYPE, "label": "3D surface",
                              "directions": directions}));
        }
        if let Some(both) = as_dict(get(plan, "both")) {
            for selector in both.keys() {
                found.push(json!({"id": format!("surface:{face_id}:{selector}"), "kind": OPERATION_TYPE,
                                  "label": "3D surface", "directions": [selector]}));
            }
        }
    }
    found
}

/// `selector = assignments.get(key); selector if selector in alternatives else next(iter(alternatives))`.
fn assigned_selector(assignments: &Value, key: &str, alternatives: &Value) -> ScResult<String> {
    let map = as_dict(alternatives).ok_or_else(|| ScError::type_error("alternatives is no dict"))?;
    if let Value::String(selector) = get(assignments, key) {
        if map.contains_key(selector) {
            return Ok(selector.clone());
        }
    }
    map.keys().next().cloned().ok_or_else(|| ScError::StopIteration(String::new()))
}

// py: backend/app/services/milling_surface_finish.py::finish_operations @ b465264d8d96
pub fn finish_operations(
    plans: &IndexMap<String, Value>,
    facts: &IndexMap<String, FaceFacts>,
    assignments: &Value,
    name: Option<&str>,
) -> ScResult<Vec<Value>> {
    let name = name.unwrap_or(OPERATION_TYPE);
    struct Group {
        selector: String,
        tool: Value,
        faces: Vec<Value>,
        reach: Vec<Value>,
    }
    let mut made: IndexMap<(String, String), Group> = IndexMap::new();
    let mut missing: IndexMap<String, Vec<(String, Value)>> = IndexMap::new();
    for (face_id, plan) in plans {
        let fact = facts.get(face_id).ok_or_else(|| ScError::key_error(py_repr(&json!(face_id))))?;
        if fact.wall_to_floor_fillet {
            continue;
        }
        let area = fact.area_mm2;
        let limit = get(plan, "limit");
        if truthy(limit) {
            missing.entry(py_str(&as_list(limit)[0])).or_default().push((face_id.clone(), limit.clone()));
            continue;
        }
        let parts: Vec<(String, Value, f64)> = if let Some(alternatives) = as_dict(plan).and_then(|p| p.get("alternatives")) {
            let selector = assigned_selector(assignments, &format!("surface:{face_id}"), alternatives)?;
            vec![(selector.clone(), get(alternatives, &selector).clone(), 1.0)]
        } else {
            let mut found = Vec::new();
            if let Some(both) = as_dict(get(plan, "both")) {
                for (selector, tool) in both {
                    found.push((selector.clone(), tool.clone(), py_float(get(get(plan, "shares"), selector))?));
                }
            }
            found
        };
        for (selector, tool, share) in parts {
            let key = (selector.clone(), py_str(get(&tool, "id")));
            let group = made.entry(key).or_insert_with(|| Group { selector: selector.clone(), tool: tool.clone(),
                                                                  faces: vec![], reach: vec![] });
            group.faces.push(json!({"id": face_id, "area_mm2": num_f(py_round(area * share, 3))}));
            group.reach.push(get(get(plan, "reach"), &selector).clone());
        }
    }
    let mut operations = Vec::new();
    let mut groups: Vec<&Group> = made.values().collect();
    let mut keyed = Vec::new();
    for group in groups.drain(..) {
        keyed.push((group.selector.clone(), PyFloat(-py_float(get(&group.tool, "diameter_mm"))?), group));
    }
    let ordered = py_sorted_by_key(keyed, |item| (item.0.clone(), item.1), false);
    for (index, (_, _, group)) in ordered.into_iter().enumerate() {
        let index = index + 1;
        let tool: Value = crate::milling_hole_methods::_tool(&group.tool);
        let mut feature_ids: Vec<String> = group.faces.iter().map(|face| py_str(get(face, "id"))).collect();
        feature_ids.sort();
        feature_ids.dedup();
        let area = py_sum_f64(group.faces.iter().map(|face| py_float(get(face, "area_mm2")).unwrap_or(0.0)), 0.0);
        let mut params = JsonMap::new();
        params.insert("face_selector".into(), json!(group.selector));
        params.insert("tool".into(), tool.clone());
        params.insert("faces".into(), Value::Array(group.faces.clone()));
        params.insert("area_mm2".into(), num_f(py_round(area, 3)));
        params.insert("ball_radius_mm".into(), num_f(py_float(get(&tool, "diameter_mm"))? / 2.0));
        if !group.reach.is_empty() && !group.reach.iter().any(|r| r.is_null()) {
            let mut best = py_float(&group.reach[0])?;
            let mut best_value = group.reach[0].clone();
            for value in &group.reach[1..] {
                let x = py_float(value)?;
                if x > best {
                    best = x;
                    best_value = value.clone();
                }
            }
            params.insert("reach_mm".into(), best_value);
        }
        operations.push(plan_operation(
            format!("op80_{name}_{index:02}"),
            80,
            OPERATION_TYPE,
            step_label(&tool)?,
            "Run the ball end mill over the faces, one pass beside the other at the scallop step-over.".into(),
            Value::Object(params),
            "ready",
            "exact",
            feature_ids.into_iter().map(Value::String).collect(),
            None,
            "approximate",
            "part_surface_samples",
        ));
    }
    let mut kinds: Vec<(&String, &Vec<(String, Value)>)> = missing.iter().collect();
    kinds.sort_by(|a, b| a.0.cmp(b.0));
    for (index, (kind, items)) in kinds.into_iter().enumerate() {
        let index = index + 1;
        let limits: Vec<Value> = items.iter().map(|(_, limit)| limit.clone()).collect();
        let reason = limit_reason(&limits)?;
        let face_ids: Vec<String> = items.iter().map(|(face_id, _)| face_id.clone()).collect();
        let mut sorted_ids = face_ids.clone();
        sorted_ids.sort();
        let total_area = py_sum_f64(
            face_ids
                .iter()
                .filter_map(|id| facts.get(id).map(|f| f.area_mm2.max(0.0))),
            0.0,
        );
        let mut max_depth: Option<f64> = None;
        let mut min_concave: Option<f64> = None;
        let mut smallest_ball: Option<f64> = None;
        for limit in &limits {
            let parts = as_list(limit);
            if kind == "reach" {
                if let Some(d) = parts.get(1).and_then(|v| py_float(v).ok()).filter(|v| *v > 0.0) {
                    max_depth = Some(max_depth.map_or(d, |cur| cur.max(d)));
                }
            } else if kind == "concave" {
                if let Some(r) = parts.get(1).and_then(|v| py_float(v).ok()).filter(|v| *v > 0.0) {
                    min_concave = Some(min_concave.map_or(r, |cur| cur.min(r)));
                }
                if let Some(d) = parts.get(2).and_then(|v| py_float(v).ok()).filter(|v| *v > 0.0) {
                    smallest_ball = Some(smallest_ball.map_or(d, |cur| cur.min(d)));
                }
            }
        }
        for id in &face_ids {
            if let Some(f) = facts.get(id) {
                if let Some(r) = f.concave_radius_mm.filter(|v| *v > 0.0) {
                    min_concave = Some(min_concave.map_or(r, |cur| cur.min(r)));
                }
                if max_depth.is_none() && !f.triangles.is_empty() {
                    let mut z_min = f64::INFINITY;
                    let mut z_max = f64::NEG_INFINITY;
                    for tri in &f.triangles {
                        for pt in tri {
                            z_min = z_min.min(pt[2]);
                            z_max = z_max.max(pt[2]);
                        }
                    }
                    let span = (z_max - z_min).max(0.0);
                    if span > 0.0 {
                        max_depth = Some(max_depth.map_or(span, |cur| cur.max(span)));
                    }
                }
            }
        }
        let sinker_eligible = matches!(kind.as_str(), "reach" | "concave" | "covered");
        let burn_area = py_round(total_area.max(1.0), 3);
        let eff_depth = max_depth.unwrap_or(5.0).max(0.5);
        let burn_volume = if kind == "concave" {
            let tool_r = smallest_ball.map(|d| d * 0.5).unwrap_or(1.0);
            let drawn_r = min_concave.unwrap_or(0.5);
            let rest_thickness = (tool_r - drawn_r).max(0.5);
            py_round((burn_area * rest_thickness).max(1.0), 3)
        } else {
            py_round((burn_area * eff_depth * 0.35).max(1.0), 3)
        };
        let mut params = JsonMap::new();
        params.insert("face_selector".into(), json!(">Z"));
        params.insert(
            "faces".into(),
            Value::Array(
                face_ids
                    .iter()
                    .map(|id| {
                        let a = facts.get(id).map(|f| py_round(f.area_mm2, 3)).unwrap_or(0.0);
                        json!({"id": id, "area_mm2": num_f(a)})
                    })
                    .collect(),
            ),
        );
        params.insert("limit_kind".into(), json!(kind));
        params.insert("sinker_edm_eligible".into(), json!(sinker_eligible));
        params.insert("area_mm2".into(), num_f(py_round(total_area, 3)));
        params.insert("burn_area_mm2".into(), num_f(burn_area));
        params.insert("burn_volume_mm3".into(), num_f(burn_volume));
        if let Some(d) = max_depth {
            params.insert("depth_mm".into(), num_f(py_round(d, 4)));
        }
        if let Some(r) = min_concave {
            params.insert("min_concave_radius_mm".into(), num_f(py_round(r, 4)));
        }
        operations.push(plan_operation(
            format!("op81_{name}_{index:02}"),
            81,
            OPERATION_TYPE,
            "Finish the 3D surfaces with a ball end mill".into(),
            reason.clone(),
            Value::Object(params),
            "unavailable",
            "exact",
            sorted_ids.into_iter().map(Value::String).collect(),
            Some(reason),
            "approximate",
            "part_surface_samples",
        ));
    }
    Ok(operations)
}

const SINKER_CONDUCTIVE_FAMILIES: &[&str] = &[
    "steel",
    "mild_steel",
    "carbon_steel",
    "alloy_steel",
    "mould_steel",
    "mold_steel",
    "stainless",
    "stainless_steel",
    "aluminum",
    "aluminium",
    "magnesium",
    "brass",
    "copper",
    "bronze",
    "tool_steel",
    "spring_steel",
    "titanium",
    "gi",
    "galvanized",
    "galvanized_steel",
    "cast_iron",
    "nickel",
    "inconel",
    "zinc",
];

const SINKER_NON_CONDUCTIVE_TOKENS: &[&str] = &[
    "plastic",
    "plastics",
    "polymer",
    "composite",
    "ceramic",
    "wood",
    "rubber",
    "elastomer",
    "silicone",
    "glass",
    "fiberglass",
    "resin",
    "epoxy",
    "carbon_fiber",
    "fr4",
    "fr_4",
    "g10",
    "g_10",
    "ptfe",
    "teflon",
    "pom",
    "delrin",
    "acetal",
    "nylon",
    "pa6",
    "pa66",
    "pa12",
    "abs",
    "pla",
    "petg",
    "pc",
    "polycarbonate",
    "peek",
    "pei",
    "ultem",
    "pmma",
    "acrylic",
    "pvc",
    "pp",
    "pe",
    "hdpe",
    "ldpe",
    "uhmw",
    "uhmwpe",
    "pps",
    "pbt",
    "pet",
    "ps",
    "hips",
    "tpu",
    "bakelite",
    "phenolic",
    "garolite",
];

const SINKER_CONDUCTIVE_GRADE_PREFIXES: &[&str] = &[
    "1.2316",
    "1.2344",
    "1.2738",
    "1.2083",
    "1.2379",
    "1.2510",
    "p20",
    "h13",
    "d2",
    "s7",
    "o1",
    "a2",
    "m2",
    "nak80",
    "stavax",
    "ss304",
    "ss316",
    "304",
    "316",
    "420",
    "410",
    "17_4",
    "1045",
    "1018",
    "4140",
    "4340",
    "en8",
    "en19",
    "en24",
    "a36",
    "s235",
    "s355",
    "al6061",
    "al7075",
    "6061",
    "7075",
    "5052",
    "2024",
    "c360",
    "c110",
    "cw614",
    "ti_6al",
    "grade_5",
    "inconel",
];

fn normalize_sinker_material_token(raw: &str) -> String {
    raw.trim()
        .to_ascii_lowercase()
        .replace('-', "_")
        .replace(' ', "_")
}

fn is_non_conductive_token(token: &str) -> bool {
    if token.is_empty() {
        return false;
    }
    SINKER_NON_CONDUCTIVE_TOKENS.iter().any(|&nc| {
        token == nc
            || token.starts_with(&format!("{nc}_"))
            || token.starts_with(&format!("{nc}("))
            || token.contains(&format!("_{nc}_"))
            || token.ends_with(&format!("_{nc}"))
    })
}

/// Whether the part's material is electrically conductive and therefore eligible for Sinker EDM
/// fallback from 3-axis milling (steels like `1.2316`, stainless, aluminum, brass, copper,
/// titanium -> `true`; non-conductive plastics/composites like `FR-4`, `PTFE`, `POM`, `Nylon` or
/// unknown material -> `false`).
pub fn is_sinker_edm_conductive(
    material_family: Option<&str>,
    material_grade: Option<&str>,
) -> bool {
    let fam = material_family
        .map(normalize_sinker_material_token)
        .unwrap_or_default();
    let grade = material_grade
        .map(normalize_sinker_material_token)
        .unwrap_or_default();
    if is_non_conductive_token(&fam) || is_non_conductive_token(&grade) {
        return false;
    }
    if !fam.is_empty() && SINKER_CONDUCTIVE_FAMILIES.contains(&fam.as_str()) {
        return true;
    }
    if !grade.is_empty()
        && (SINKER_CONDUCTIVE_FAMILIES.contains(&grade.as_str())
            || SINKER_CONDUCTIVE_GRADE_PREFIXES
                .iter()
                .any(|&g| grade == g || grade.starts_with(g)))
    {
        return true;
    }
    false
}

fn parse_zero_based_face_id(value: &Value) -> Option<i64> {
    if let Some(n) = value.as_i64() {
        return (n >= 0).then_some(n);
    }
    let s = value.as_str()?.trim();
    let digits = s.strip_prefix('F').or_else(|| s.strip_prefix('f'))?;
    if !digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit()) {
        let one_based = digits.parse::<i64>().ok()?;
        return (one_based > 0).then_some(one_based - 1);
    }
    None
}

fn infer_limit_kind_from_text(text: &str) -> Option<&'static str> {
    let lower = text.to_ascii_lowercase();
    if lower.contains("material covers part of")
        || lower.contains("undercut")
        || lower.contains("cannot reach this flat face")
        || lower.contains("no open end of the hole")
    {
        Some("covered")
    } else if lower.contains("below the material around") || lower.contains("exceeds tool reach") {
        Some("reach")
    } else if lower.contains("concave radi") {
        Some("concave")
    } else {
        None
    }
}

fn parse_depth_from_text(text: &str) -> Option<f64> {
    let lower = text.to_ascii_lowercase();
    for needle in [" mm below", " mm deep", " mm reach"] {
        if let Some(pos) = lower.find(needle) {
            let prefix = &text[..pos];
            let token: String = prefix
                .chars()
                .rev()
                .take_while(|c| c.is_ascii_digit() || *c == '.')
                .collect::<String>()
                .chars()
                .rev()
                .collect();
            if let Ok(val) = token.parse::<f64>() {
                if val.is_finite() && val > 0.0 {
                    return Some(val);
                }
            }
        }
    }
    None
}

/// Convert unavailable 3-axis `surface_finish` operations (deep narrow mould cavities, tight R0.5
/// concave root fillets, or covered blind undercuts) into canonical `sinker_edm` handoff features
/// on electrically conductive materials ONLY.
pub fn sinker_edm_handoff_features_from_ops(
    operations: &[Value],
    material_family: Option<&str>,
    material_grade: Option<&str>,
) -> Vec<Value> {
    if !is_sinker_edm_conductive(material_family, material_grade) {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (idx, op) in operations.iter().enumerate() {
        if get_str(op, "status") != Some("unavailable") {
            continue;
        }
        let op_type = get_str(op, "operation_type").unwrap_or("");
        let params = get(op, "params");
        if get(params, "wall_to_floor_fillet") == &Value::Bool(true) {
            continue;
        }
        let explicit_eligible = get(params, "sinker_edm_eligible") == &Value::Bool(true);
        let note = get_str(op, "coverage_note")
            .or_else(|| get_str(op, "description"))
            .unwrap_or("");
        let limit_kind = get_str(params, "limit_kind")
            .or_else(|| infer_limit_kind_from_text(note))
            .unwrap_or("");
        if !explicit_eligible
            && !(op_type == OPERATION_TYPE && matches!(limit_kind, "reach" | "concave" | "covered"))
        {
            continue;
        }
        let mut face_ids: Vec<i64> = Vec::new();
        for fid in as_list(get(op, "feature_ids")) {
            if let Some(id) = parse_zero_based_face_id(fid) {
                if !face_ids.contains(&id) {
                    face_ids.push(id);
                }
            }
        }
        for face in as_list(get(params, "faces")) {
            if let Some(id) = parse_zero_based_face_id(get(face, "id")) {
                if !face_ids.contains(&id) {
                    face_ids.push(id);
                }
            }
        }
        face_ids.sort_unstable();
        if face_ids.is_empty() {
            continue;
        }
        let depth_mm = _number(get(params, "depth_mm"))
            .or_else(|| parse_depth_from_text(note))
            .unwrap_or(8.0)
            .max(0.5);
        let area_mm2 = _number(get(params, "burn_area_mm2"))
            .or_else(|| _number(get(params, "area_mm2")))
            .unwrap_or_else(|| (face_ids.len() as f64) * 50.0)
            .max(1.0);
        let min_r = _number(get(params, "min_concave_radius_mm"));
        let volume_mm3 = _number(get(params, "burn_volume_mm3"))
            .filter(|v| *v > 0.0)
            .unwrap_or_else(|| (area_mm2 * depth_mm * 0.35).max(1.0));
        let kind = if limit_kind == "covered" {
            "blind_undercut"
        } else {
            "deep_mould_cavity"
        };
        let rule = match limit_kind {
            "covered" => "covered_blind_undercut",
            "concave" => "concave_radius_below_ball_tool",
            _ => "cavity_depth_beyond_ball_reach",
        };
        let op_id = get_str(op, "id").unwrap_or("surface_finish");
        out.push(json!({
            "feature_id": format!("sinker-surface-{}", idx + 1),
            "kind": kind,
            "method": "sinker_edm",
            "through": false,
            "axis": [0.0, 0.0, 1.0],
            "depth_mm": num_f(py_round(depth_mm, 4)),
            "cut_length_mm": 0.0,
            "contours": 1,
            "burn_volume_mm3": num_f(py_round(volume_mm3, 3)),
            "burn_area_mm2": num_f(py_round(area_mm2, 3)),
            "min_corner_radius_mm": min_r.map(|r| num_f(py_round(r, 4))).unwrap_or(Value::Null),
            "width_mm": Value::Null,
            "start_hole": {"needed": false},
            "binding_limit": {
                "rule": rule,
                "value": if limit_kind == "concave" {
                    min_r.map(|r| num_f(py_round(r, 4))).unwrap_or(Value::Null)
                } else {
                    num_f(py_round(depth_mm, 4))
                },
                "limit": Value::Null,
                "tool": Value::Null,
            },
            "milling_option": Value::Null,
            "face_ids": face_ids,
            "edge_ids": [],
            "source": op_id,
        }));
    }
    out
}

// py: backend/app/services/milling_surface_finish.py::step_label @ 98aaabf71579
pub fn step_label(tool: &Value) -> ScResult<String> {
    Ok(format!(
        "Finish the 3D surfaces with the Ø{} mm ball end mill",
        fmt_g(py_float(get(tool, "diameter_mm"))?)
    ))
}

// py: backend/app/services/milling_surface_finish.py::scallop_step @ d51b7553c260
pub fn scallop_step(radius: f64, scallop: f64) -> f64 {
    let scallop = if radius < scallop { radius } else { scallop };
    2.0 * py_max2(scallop * (2.0 * radius - scallop), 0.0).sqrt()
}

pub const ROUGH_NAME: &str = "surface_rough";
pub const ROUGH_TYPE: &str = "profile_pocket";
pub const ROUGH_STOCK_MM: f64 = 0.5;
pub const ROUGH_BAND_MM: f64 = 2.0;
pub const ROUGH_MIN_REGION_MM: f64 = 1.0;

/// A shapely geometry that can be a MultiPolygon (the union and the buffers of `_below` and `rough_pockets`).
pub type Region = Geometry;

/// `geometry.buffer(distance)`: the shapely method defaults (16 segments a quarter, round caps and joins).
pub fn buffer(region: &Geometry, distance: f64) -> ScResult<Region> {
    region.buffer(distance, 16, Cap::Round, Join::Round, 5.0)
}

/// `getattr(region, "geoms", [region])`: a Polygon, a LineString or a Point has no `geoms`.
pub fn parts_of(region: &Geometry) -> ScResult<Vec<Geometry>> {
    if region.geom_type().starts_with("Multi") || region.geom_type() == "GeometryCollection" {
        region.geoms()
    } else {
        Ok(vec![region.clone()])
    }
}

// py: backend/app/services/milling_surface_finish.py::_below @ 3f992f8a1869
pub fn _below(uv: &[[[f64; 2]; 3]], heights: &[[f64; 3]], level: f64) -> ScResult<Region> {
    let mut pieces: Vec<Geometry> = Vec::new();
    for (index, row) in heights.iter().enumerate() {
        let below = [row[0] < level, row[1] < level, row[2] < level];
        if below.iter().all(|x| *x) {
            let corners = &uv[index];
            let ring: Vec<(f64, f64)> =
                vec![(corners[0][0], corners[0][1]), (corners[1][0], corners[1][1]), (corners[2][0], corners[2][1]),
                     (corners[0][0], corners[0][1])];
            pieces.push(Geometry::polygon(&ring, &[])?);
        }
    }
    for (index, row) in heights.iter().enumerate() {
        let below = [row[0] < level, row[1] < level, row[2] < level];
        if !(below.iter().any(|x| *x) && !below.iter().all(|x| *x)) {
            continue;
        }
        let mut points: Vec<(f64, f64)> = Vec::new();
        for first in 0..3 {
            let second = (first + 1) % 3;
            if below[first] {
                points.push((uv[index][first][0], uv[index][first][1]));
            }
            if below[first] != below[second] {
                let share = (level - row[first]) / (row[second] - row[first]);
                points.push((
                    uv[index][first][0] + share * (uv[index][second][0] - uv[index][first][0]),
                    uv[index][first][1] + share * (uv[index][second][1] - uv[index][first][1]),
                ));
            }
        }
        if points.len() >= 3 {
            pieces.push(Geometry::polygon(&points, &[])?);
        }
    }
    let mut kept: Vec<Geometry> = Vec::new();
    for piece in pieces {
        if piece.is_valid()? && piece.area()? > 1e-9 {
            kept.push(piece);
        }
    }
    if kept.is_empty() {
        return Geometry::empty_polygon();
    }
    // The triangles share their edges; a small closing joins the pieces that the rounding of the clip leaves apart.
    buffer(&buffer(&shapely::unary_union(&kept)?, 1e-3)?, -1e-3)
}

// py: backend/app/services/milling_surface_finish.py::_ring @ 6708d17d367d
pub fn _ring(points: &[(f64, f64)]) -> Vec<Value> {
    let n = points.len().saturating_sub(1);
    points[..n].iter().map(|(x, y)| json!([num_f(py_round(*x, 4)), num_f(py_round(*y, 4))])).collect()
}

// py: backend/app/services/milling_surface_finish.py::rough_pockets @ 05789bf9bc82
pub fn rough_pockets(triangles: &[Tri3], selector: &str, dims: &Value, end_mills: &[Value]) -> ScResult<Vec<Value>> {
    let (u, v, axis, sign) = crate::milling_setup_frame::face_axes(selector)?;
    let sign = sign as f64;
    let index = |name: &str| -> usize {
        match name {
            "x" => 0,
            "y" => 1,
            _ => 2,
        }
    };
    if triangles.is_empty() {
        return Ok(vec![]);
    }
    let dim = |name: String| -> ScResult<f64> { py_float(get(dims, &name)) };
    let heights: Vec<[f64; 3]> =
        triangles.iter().map(|t| [sign * t[0][index(&axis)], sign * t[1][index(&axis)], sign * t[2][index(&axis)]]).collect();
    let (uc, vc) = (dim(format!("{u}_center"))?, dim(format!("{v}_center"))?);
    let uv: Vec<[[f64; 2]; 3]> = triangles
        .iter()
        .map(|t| {
            [
                [t[0][index(&u)] - uc, t[0][index(&v)] - vc],
                [t[1][index(&u)] - uc, t[1][index(&v)] - vc],
                [t[2][index(&u)] - uc, t[2][index(&v)] - vc],
            ]
        })
        .collect();
    let part_top = sign * if sign > 0.0 { dim(format!("{axis}_max"))? } else { dim(format!("{axis}_min"))? };
    let centre = sign * dim(format!("{axis}_center"))?;
    let all: Vec<f64> = heights.iter().flat_map(|h| h.iter().copied()).collect();
    let top = all.iter().copied().fold(all[0], np_max2);
    let bottom = all.iter().copied().fold(all[0], |a, b| if a.is_nan() || b.is_nan() { f64::NAN } else { a.min(b) });
    let mut pockets: Vec<Value> = Vec::new();
    let mut previous = top;
    let mut level = top - ROUGH_BAND_MM;
    while level - ROUGH_STOCK_MM > bottom + 1e-6 {
        let region = buffer(&_below(&uv, &heights, level - ROUGH_STOCK_MM)?, -ROUGH_STOCK_MM)?;
        let mut parts: Vec<Geometry> = Vec::new();
        for part in parts_of(&region)? {
            if part.is_empty()? {
                continue;
            }
            let b = part.bounds()?;
            if (b.2 - b.0).min(b.3 - b.1) >= ROUGH_MIN_REGION_MM {
                parts.push(part);
            }
        }
        let depth = part_top - level;
        let mut found = Vec::new();
        for part in parts {
            let part = part.simplify(0.02, true)?;
            let (low_u, low_v, high_u, high_v) = part.bounds()?;
            let narrow = (high_u - low_u).min(high_v - low_v);
            let mut fits = false;
            for mill in end_mills {
                let ok: bool = crate::milling_end_mill_rule::pocket_fits(mill, Some(narrow), depth, None, false, None);
                if ok {
                    if let Some(d) = _number(get(mill, "diameter_mm")).filter(|d| *d > 0.0) {
                        // Ensure the cutter actually fits inside non-convex crescent/band slices
                        // (bounding-box width alone can overestimate curved sliver pockets).
                        if !buffer(&part, -(d * 0.5 + 0.02))?.is_empty()? {
                            fits = true;
                            break;
                        }
                    } else {
                        fits = true;
                        break;
                    }
                }
            }
            if !fits {
                continue;
            }
            let islands: Vec<Value> =
                part.interiors_coords()?.iter().map(|ring| json!({"type": "polygon", "points": _ring(ring)})).collect();
            found.push(json!({
                "profile": {"type": "polygon", "points": _ring(&part.exterior_coords()?)},
                "islands": islands,
                "length": num_f(py_round(high_u - low_u, 4)), "width": num_f(py_round(high_v - low_v, 4)),
                "cx": num_f(py_round((low_u + high_u) / 2.0, 4)), "cy": num_f(py_round((low_v + high_v) / 2.0, 4)),
                "area_mm2": num_f(py_round(part.area()?, 3)), "depth": num_f(py_round(depth, 4)),
                "floor_plane_mm": num_f(py_round(level - centre, 4)),
                "top_plane_mm": num_f(py_round(previous - centre, 4)),
                "band_mm": num_f(py_round(previous - level, 4)),
            }));
        }
        if found.is_empty() {
            break;
        }
        pockets.extend(found);
        previous = level;
        level -= ROUGH_BAND_MM;
    }
    Ok(pockets)
}

// py: backend/app/services/milling_surface_finish.py::rough_operations @ 0b75a4e44344
pub fn rough_operations(
    plans: &IndexMap<String, Value>,
    facts: &IndexMap<String, FaceFacts>,
    assignments: &Value,
    dims: &Value,
    cutters: Option<&[Value]>,
) -> ScResult<Vec<Value>> {
    let end_mills: Vec<Value> = cutters
        .unwrap_or(&[])
        .iter()
        .filter(|c| {
            get(c, "category") == &json!("end_mill")
                && or_num(_number(get(c, "diameter_mm")), Some(0.0)).unwrap() > 0.0
        })
        .cloned()
        .collect();
    let mut operations: Vec<Value> = Vec::new();
    if end_mills.is_empty() {
        return Ok(operations);
    }
    let mut ordered: Vec<(&String, &Value)> = plans.iter().collect();
    ordered.sort_by(|a, b| a.0.cmp(b.0));
    for (face_id, plan) in ordered {
        let item = match facts.get(face_id) {
            Some(item) => item,
            None => continue,
        };
        if !truthy(get(plan, "alternatives")) || !item.concave || item.triangles.is_empty() {
            continue;
        }
        let selector = assigned_selector(assignments, &format!("surface:{face_id}"), get(plan, "alternatives"))?;
        // A failed rough plan keeps the ball finish, as before.
        let pockets = rough_pockets(&item.triangles, &selector, dims, &end_mills).unwrap_or_default();
        if pockets.is_empty() {
            continue;
        }
        let narrowest = py_min_by_key(pockets.iter(), |pocket| {
            let length = py_float(get(pocket, "length")).unwrap_or(0.0);
            let width = py_float(get(pocket, "width")).unwrap_or(0.0);
            PyFloat(if width < length { width } else { length })
        })
        .unwrap()
        .clone();
        let volume = py_sum_f64(
            pockets.iter().map(|p| {
                py_float(get(p, "area_mm2")).unwrap_or(0.0) * py_float(get(p, "band_mm")).unwrap_or(0.0)
            }),
            0.0,
        );
        let mut depth = get(&pockets[0], "depth").clone();
        for pocket in &pockets[1..] {
            if py_float(get(pocket, "depth"))? > py_float(&depth)? {
                depth = get(pocket, "depth").clone();
            }
        }
        let kind = get(or(&item.surface, &json!({})), "kind").clone();
        operations.push(plan_operation(
            format!("op78_{ROUGH_NAME}_{:02}", operations.len() + 1),
            78,
            ROUGH_TYPE,
            format!("Rough the {} by levels", if kind == json!("sphere") { "dish" } else { "3D cavity" }),
            format!(
                "Cut the waste above the 3D surface in levels {} mm apart with an end mill, leaving {} mm for the ball end mill.",
                fmt_g(ROUGH_BAND_MM),
                fmt_g(ROUGH_STOCK_MM)
            ),
            json!({
                "face_selector": selector, "surface_rough": true, "faces": [{"id": face_id}], "pockets": pockets,
                "length": get(&narrowest, "length"), "width": get(&narrowest, "width"),
                "depth": depth, "volume_mm3": num_f(py_round(volume, 3)),
                "rough_stock_mm": ROUGH_STOCK_MM, "band_mm": ROUGH_BAND_MM,
            }),
            "ready",
            "exact",
            vec![],
            None,
            "approximate",
            "part_surface_mesh",
        ));
    }
    Ok(operations)
}

#[cfg(test)]
mod extruded_wall_tests {
    use super::*;

    fn sample_wall(zs: &[f64], nz: f64, min_abs_c: Option<f64>, concave_k: f64) -> Samples {
        let nx = (1.0 - nz * nz).max(0.0).sqrt();
        let n = zs.len();
        Samples {
            points: zs.iter().enumerate().map(|(i, &z)| [50.0, i as f64, z]).collect(),
            normals: vec![[nx, 0.0, nz]; n],
            concave: vec![concave_k; n],
            edge: vec![0.5; n],
            min_abs_curvature: vec![min_abs_c; n],
        }
    }

    #[test]
    fn accepts_vertical_extrusion_and_ruled_bspline() {
        let samples = sample_wall(&[0.0, 2.5, 5.5, 8.0], 0.0, Some(0.0), 1.0 / 4.6366);
        let bbox = Some([-56.0, -56.0, 0.0, 56.0, 56.0, 8.0]);

        let ext = vertical_extruded_wall_checked(
            Some([0.0, 0.0, -1.0]),
            &json!({"kind": "extrusion"}),
            &samples,
            bbox,
        )
        .expect("vertical linear extrusion must be accepted");
        assert_eq!(ext.axis, "z");
        assert_eq!(ext.surface_kind, "extrusion");
        assert!((ext.concave_radius_mm.unwrap() - 4.6366).abs() < 1e-3);

        // Near-vertical ruled BSpline (0.5° <= 1.0°, min_abs_curvature == 0.0)
        let slight_tilt = (0.5_f64.to_radians()).sin();
        let ruled_samples = sample_wall(&[0.0, 2.5, 5.5, 8.0], slight_tilt, Some(0.0), 0.2);
        let bsp = vertical_extruded_wall_checked(None, &json!({"kind": "bspline"}), &ruled_samples, bbox)
            .expect("ruled vertical bspline must be accepted");
        assert_eq!(bsp.axis, "z");
        assert_eq!(bsp.surface_kind, "bspline");
        assert_eq!(bsp.concave_radius_mm, Some(5.0));
    }

    #[test]
    fn rejects_drafted_saddle_filleted_diagonal_and_revolved_surfaces() {
        let bbox = Some([-56.0, -56.0, 0.0, 56.0, 56.0, 8.0]);

        // 1. 2° drafted wall: |nz| = sin(2°) ≈ 0.0349 > ACROSS (0.01732)
        let draft_samples = sample_wall(&[0.0, 2.5, 5.5, 8.0], 2.0_f64.to_radians().sin(), Some(0.0), 0.0);
        assert!(
            vertical_extruded_wall_checked(Some([0.0, 0.0, -1.0]), &json!({"kind": "extrusion"}), &draft_samples, bbox)
                .is_none(),
            "2° drafted extrusion must be rejected"
        );
        assert!(
            vertical_extruded_wall_checked(None, &json!({"kind": "bspline"}), &draft_samples, bbox).is_none(),
            "2° drafted bspline must be rejected"
        );

        // 2. Saddle / doubly-curved BSpline: min_abs_curvature > 1e-3
        let saddle = sample_wall(&[0.0, 2.5, 5.5, 8.0], 0.0, Some(0.005), 0.1);
        assert!(
            vertical_extruded_wall_checked(None, &json!({"kind": "bspline"}), &saddle, bbox).is_none(),
            "doubly-curved saddle bspline must be rejected"
        );

        // 3. Top-filleted wall: one sample has |nz| = 0.3
        let mut filleted = sample_wall(&[0.0, 2.5, 5.5, 8.0], 0.0, Some(0.0), 0.1);
        filleted.normals[3] = [(1.0 - 0.09_f64).sqrt(), 0.0, 0.3];
        assert!(
            vertical_extruded_wall_checked(None, &json!({"kind": "bspline"}), &filleted, bbox).is_none(),
            "top-filleted wall must be rejected"
        );

        // 4. Diagonal extrusion direction
        let vertical_samples = sample_wall(&[0.0, 2.5, 5.5, 8.0], 0.0, Some(0.0), 0.1);
        assert!(
            vertical_extruded_wall_checked(
                Some([0.0, 0.5, 0.8660254]),
                &json!({"kind": "extrusion"}),
                &vertical_samples,
                bbox
            )
            .is_none(),
            "diagonal extrusion must be rejected"
        );

        // 5. Analytic / revolved surface kinds explicitly rejected
        for kind in ["plane", "cylinder", "cone", "sphere", "torus", "revolution"] {
            assert!(
                vertical_extruded_wall_checked(None, &json!({"kind": kind}), &vertical_samples, bbox).is_none(),
                "{kind} surface must be rejected"
            );
        }
    }

    #[test]
    fn deep_mould_cavity_and_undercut_emit_sinker_edm_handoff_only_on_conductive_materials() {
        let mut plans: IndexMap<String, Value> = IndexMap::new();
        plans.insert("F13".into(), json!({"limit": ["reach", 10.4]}));
        plans.insert("F14".into(), json!({"limit": ["concave", 0.5, 2.0]}));
        plans.insert("F31".into(), json!({"limit": ["covered", null]}));

        let mk_fact = |area: f64, r: Option<f64>| FaceFacts {
            area_mm2: area,
            concave_radius_mm: r,
            concave: true,
            turned: false,
            wall_to_floor_fillet: false,
            extruded_wall: None,
            surface: json!({"kind": "torus"}),
            triangles: vec![[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 9.1]]],
            setups: IndexMap::new(),
        };
        let mut facts: IndexMap<String, FaceFacts> = IndexMap::new();
        facts.insert("F13".into(), mk_fact(260.0, Some(0.5)));
        facts.insert("F14".into(), mk_fact(160.0, Some(0.5)));
        facts.insert("F31".into(), mk_fact(140.0, None));

        let ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations");
        assert_eq!(ops.len(), 3);
        for op in &ops {
            assert_eq!(op["status"], json!("unavailable"));
            assert_eq!(op["params"]["sinker_edm_eligible"], json!(true));
            assert!(op["params"]["burn_area_mm2"].as_f64().unwrap() > 0.0);
            assert!(op["params"]["burn_volume_mm3"].as_f64().unwrap() > 0.0);
        }

        // Conductive 1.2316 tool steel -> 3 sinker_edm handoff features (0-based face_ids: 12, 13, 30)
        let conductive = sinker_edm_handoff_features_from_ops(&ops, Some("tool_steel"), Some("1.2316"));
        assert_eq!(conductive.len(), 3);
        assert!(conductive.iter().all(|f| f["method"] == json!("sinker_edm")));
        assert!(conductive.iter().any(|f| f["kind"] == json!("deep_mould_cavity") && f["face_ids"] == json!([12])));
        assert!(conductive.iter().any(|f| f["kind"] == json!("deep_mould_cavity") && f["face_ids"] == json!([13])));
        assert!(conductive.iter().any(|f| f["kind"] == json!("blind_undercut") && f["face_ids"] == json!([30])));

        // Non-conductive FR-4 / PTFE -> zero sinker_edm handoff features (remains blocked!)
        assert!(sinker_edm_handoff_features_from_ops(&ops, Some("composite"), Some("FR-4")).is_empty());
        assert!(sinker_edm_handoff_features_from_ops(&ops, Some("plastic"), Some("PTFE")).is_empty());
        assert!(sinker_edm_handoff_features_from_ops(&ops, None, Some("FR-4")).is_empty());
    }

    #[test]
    fn horizontal_wall_to_floor_torus_fillets_excluded_from_3d_surfacing_and_sinker_edm() {
        // 1. PT-012506 F104: internal bore R0.2 horizontal wall-to-floor quarter-torus
        //    (R_maj 49.8, R_min 0.2, z=33.8..34.0, inward + upward-opening normals).
        let mut f104_pts = Vec::new();
        let mut f104_norms = Vec::new();
        for &theta_deg in &[0.0_f64, 90.0, 180.0, 270.0] {
            let th = theta_deg.to_radians();
            for &phi_deg in &[15.0_f64, 45.0, 75.0] {
                let ph = phi_deg.to_radians();
                let r = 49.8 + 0.2 * ph.cos();
                let z = 33.8 + 0.2 * ph.sin();
                f104_pts.push([r * th.cos(), r * th.sin(), z]);
                // Concave inward & -Z facing normal (into open bore toward z=0)
                f104_norms.push([-ph.cos() * th.cos(), -ph.cos() * th.sin(), -ph.sin()]);
            }
        }
        let n_f104 = f104_pts.len();
        let f104_samples = Samples {
            points: f104_pts,
            normals: f104_norms,
            concave: vec![1.0 / 0.2; n_f104],
            edge: vec![0.1; n_f104],
            min_abs_curvature: vec![Some(1.0 / 50.0); n_f104],
        };
        assert!(
            is_horizontal_wall_to_floor_torus_fillet(
                [0.0, 0.0, 33.8],
                [0.0, 0.0, 1.0],
                49.8,
                0.2,
                &f104_samples,
                Some([-50.0, -50.0, 33.8, 50.0, 50.0, 34.0]),
            ),
            "PT-012506 F104 internal bore R0.2 quarter-torus must be recognized as wall-to-floor fillet"
        );

        // 2. PT-012506 F2: external shoulder R0.2 horizontal wall-to-floor quarter-torus
        //    (R_maj 77.65, R_min 0.2, outward + +Z facing normals).
        let mut f2_pts = Vec::new();
        let mut f2_norms = Vec::new();
        for &theta_deg in &[0.0_f64, 120.0, 240.0] {
            let th = theta_deg.to_radians();
            for &phi_deg in &[15.0_f64, 45.0, 75.0] {
                let ph = phi_deg.to_radians();
                let r = 77.65 - 0.2 * ph.cos();
                let z = 32.0 - 0.2 * ph.sin();
                f2_pts.push([r * th.cos(), r * th.sin(), z]);
                f2_norms.push([ph.cos() * th.cos(), ph.cos() * th.sin(), ph.sin()]);
            }
        }
        let n_f2 = f2_pts.len();
        let f2_samples = Samples {
            points: f2_pts,
            normals: f2_norms,
            concave: vec![1.0 / 0.2; n_f2],
            edge: vec![0.1; n_f2],
            min_abs_curvature: vec![Some(1.0 / 77.65); n_f2],
        };
        assert!(
            is_horizontal_wall_to_floor_torus_fillet(
                [0.0, 0.0, 32.0],
                [0.0, 0.0, 1.0],
                77.65,
                0.2,
                &f2_samples,
                Some([-77.65, -77.65, 31.8, 77.65, 77.65, 32.0]),
            ),
            "PT-012506 F2 external shoulder R0.2 quarter-torus must be recognized as wall-to-floor fillet"
        );

        // 3. PT-009014 elastomer mould: 180° semicircular annular O-ring trough
        //    (R_maj 9.23, R_min 1.74, normals point BOTH radially inward and outward).
        let mut mould_pts = Vec::new();
        let mut mould_norms = Vec::new();
        for &theta_deg in &[0.0_f64, 90.0, 180.0, 270.0] {
            let th = theta_deg.to_radians();
            for &phi_deg in &[20.0_f64, 90.0, 160.0] {
                let ph = phi_deg.to_radians();
                let r = 9.23 + 1.74 * ph.cos();
                let z = -7.38 - 1.74 * ph.sin();
                mould_pts.push([r * th.cos(), r * th.sin(), z]);
                mould_norms.push([-ph.cos() * th.cos(), -ph.cos() * th.sin(), ph.sin()]);
            }
        }
        let n_m = mould_pts.len();
        let mould_samples = Samples {
            points: mould_pts,
            normals: mould_norms,
            concave: vec![1.0 / 1.74; n_m],
            edge: vec![0.5; n_m],
            min_abs_curvature: vec![Some(1.0 / 9.23); n_m],
        };
        assert!(
            !is_horizontal_wall_to_floor_torus_fillet(
                [0.0, 0.0, -7.38],
                [0.0, 0.0, 1.0],
                9.23,
                1.74,
                &mould_samples,
                None,
            ),
            "PT-009014 180-deg annular mould trough must NOT be excluded as a wall-to-floor fillet"
        );

        // 4. `finish_operations` + `sinker_edm_handoff_features_from_ops` skip wall-to-floor fillets
        //    while keeping genuine deep mould cavities eligible for Sinker EDM.
        let mut plans: IndexMap<String, Value> = IndexMap::new();
        plans.insert("F104".into(), json!({"limit": ["concave", 0.2, 1.0]}));
        plans.insert("F14".into(), json!({"limit": ["concave", 0.5, 2.0]}));
        let mut facts: IndexMap<String, FaceFacts> = IndexMap::new();
        facts.insert(
            "F104".into(),
            FaceFacts {
                area_mm2: 98.0,
                concave_radius_mm: Some(0.2),
                concave: true,
                turned: false,
                wall_to_floor_fillet: true,
                extruded_wall: None,
                surface: json!({"kind": "torus", "major_radius_mm": 49.8, "minor_radius_mm": 0.2, "wall_to_floor_fillet": true}),
                triangles: vec![],
                setups: IndexMap::new(),
            },
        );
        facts.insert(
            "F14".into(),
            FaceFacts {
                area_mm2: 160.0,
                concave_radius_mm: Some(0.5),
                concave: true,
                turned: false,
                wall_to_floor_fillet: false,
                extruded_wall: None,
                surface: json!({"kind": "torus", "major_radius_mm": 9.23, "minor_radius_mm": 1.74}),
                triangles: vec![[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 9.1]]],
                setups: IndexMap::new(),
            },
        );
        let ops = finish_operations(&plans, &facts, &json!({}), None).expect("finish_operations");
        assert_eq!(ops.len(), 1, "only genuine mould cavity F14 should emit op81: {ops:?}");
        assert_eq!(ops[0]["feature_ids"], json!(["F14"]));
        let handoff = sinker_edm_handoff_features_from_ops(&ops, Some("aluminum"), Some("6061"));
        assert_eq!(handoff.len(), 1);
        assert_eq!(handoff[0]["face_ids"], json!([13]), "only F14 (0-idx 13), never F104 (103)");
    }

    #[test]
    fn van_herk_window_max_matches_naive_exact_including_nans() {
        let rows = 37usize;
        let cols = 41usize;
        let mut data = Vec::with_capacity(rows * cols);
        for r in 0..rows {
            for c in 0..cols {
                if (r * 13 + c * 7) % 19 == 0 {
                    data.push(f64::NAN);
                } else {
                    data.push(((r as f64) * 0.37 - (c as f64) * 0.21).sin() * 15.0 + (r as f64) * 0.1);
                }
            }
        }
        let grid = Grid { rows, cols, data };
        for half in [0i64, 1, 3, 7, 25] {
            for axis in [0usize, 1] {
                let got = _window_max(&grid, half, axis);
                assert_eq!((got.rows, got.cols), (rows, cols));
                for r in 0..rows {
                    for c in 0..cols {
                        let expected = if axis == 0 {
                            let r0 = (r as i64 - half).max(0) as usize;
                            let r1 = (r as i64 + half).min(rows as i64 - 1) as usize;
                            let mut best = f64::NEG_INFINITY;
                            for rr in r0..=r1 {
                                best = np_max2(best, grid.data[rr * cols + c]);
                            }
                            best
                        } else {
                            let c0 = (c as i64 - half).max(0) as usize;
                            let c1 = (c as i64 + half).min(cols as i64 - 1) as usize;
                            let mut best = f64::NEG_INFINITY;
                            for cc in c0..=c1 {
                                best = np_max2(best, grid.data[r * cols + cc]);
                            }
                            best
                        };
                        let actual = got.data[r * cols + c];
                        if expected.is_nan() {
                            assert!(actual.is_nan(), "expected NaN at ({r},{c}) half={half} axis={axis}, got {actual}");
                        } else {
                            assert!(
                                (actual - expected).abs() <= 1e-12,
                                "mismatch at ({r},{c}) half={half} axis={axis}: got {actual}, expected {expected}"
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn adaptive_ball_sizing_prefers_6_to_12mm_over_20mm_without_cost_context() {
        assert_eq!(adaptive_preferred_ball_radius_mm(100.0), 4.0);
        assert_eq!(adaptive_preferred_ball_radius_mm(600.0), 5.0);
        assert_eq!(adaptive_preferred_ball_radius_mm(5000.0), 6.0);

        let cutters = vec![
            json!({"id": "b20", "category": "ball_end_mill", "diameter_mm": 20.0, "reach_mm": 40.0, "flute_length_mm": 30.0, "shank_diameter_mm": 20.0, "source": "catalogue"}),
            json!({"id": "b12_6d", "category": "ball_end_mill", "diameter_mm": 12.0, "reach_mm": 72.0, "flute_length_mm": 24.0, "shank_diameter_mm": 12.0, "source": "catalogue"}),
            json!({"id": "b10_4d", "category": "ball_end_mill", "diameter_mm": 10.0, "reach_mm": 40.0, "flute_length_mm": 20.0, "shank_diameter_mm": 10.0, "source": "catalogue"}),
            json!({"id": "b8_4d", "category": "ball_end_mill", "diameter_mm": 8.0, "reach_mm": 32.0, "flute_length_mm": 16.0, "shank_diameter_mm": 8.0, "source": "catalogue"}),
        ];
        let found: SetupChoice = (10.0, vec![true], cutters[0].clone());
        let picked_large = _cheapest_with_stickout_preferred(
            &cutters,
            found.clone(),
            20.0,
            25.0,
            &json!({"material": "aluminum"}),
            None,
            None,
            Some(adaptive_preferred_ball_radius_mm(5000.0)),
        )
        .expect("large surface");
        assert_eq!(picked_large.0, 6.0, "large surface should prefer Ø12 mm over Ø20 mm");

        let picked_small = _cheapest_with_stickout_preferred(
            &cutters,
            found,
            20.0,
            25.0,
            &json!({"material": "aluminum"}),
            None,
            None,
            Some(adaptive_preferred_ball_radius_mm(120.0)),
        )
        .expect("small surface");
        assert_eq!(picked_small.0, 4.0, "small surface should prefer Ø8 mm over Ø20 mm");
    }
}
