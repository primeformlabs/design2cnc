//! STEP geometry loading through OpenCASCADE (`sc-occ`).

use std::cell::RefCell;
use std::collections::{BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use solidcore_record::brep::Brep;

use sc_occ::gp::{gp_Pln, gp_Pnt, gp_Vec};
use sc_occ::BRep::{BRep_Builder, BRep_Tool};
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Copy;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepLib::breplib;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::Geom::Geom_Plane;
use sc_occ::GeomAbs::{GeomAbs_CurveType, GeomAbs_SurfaceType};
use sc_occ::GeomLProp::GeomLProp_SLProps;
use sc_occ::GeomLib::GeomLib_IsPlanarSurface;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::STEPControl_Reader;
use sc_occ::TopAbs::{
    TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID, TopAbs_ShapeEnum, TopAbs_VERTEX,
};
use sc_occ::TopExp::{topexp, TopExp_Explorer};
use sc_occ::TopLoc::TopLoc_Location;
use sc_occ::TopTools::{
    TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape,
    TopTools_ListIteratorOfListOfShape,
};
use sc_occ::TopoDS::{topods, TopoDS_Face, TopoDS_Shape};
use sc_py::{py_round, py_sha256_hex, IndexMap, JsonMap, Value};

use crate::boundary_extent::conic_data;
use crate::debug_log::DebugLog;
use crate::edge_convexity::{cylinder_is_concave, edge_analyser, edge_convexity};
use crate::models::{EdgeFeature, FaceFeature, StepGeometry};

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeometryLoadError {
    BackendUnavailable(String),
    ReadError(String),
}

impl std::fmt::Display for GeometryLoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::BackendUnavailable(msg) | Self::ReadError(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for GeometryLoadError {}

// py: classifier/geometry_loader.py::occ_backend_info @ 6818f03c3729
pub fn occ_backend_info() -> Result<(String, String), GeometryLoadError> {
    Ok((
        "pythonocc-core".to_string(),
        sc_occ::occt_version().to_string(),
    ))
}

thread_local! {
    static SOLIDCORE_BREP_BINDINGS: RefCell<HashMap<String, (Arc<Brep>, Option<String>)>> =
        RefCell::new(HashMap::new());
}

/// Bind a virtual path key (e.g. `"solidcore://part"`) to an in-memory `Arc<Brep>` for the duration
/// of `f`, so any internal `load_step_geometry(Path::new(key), ..)` resolves zero-copy with zero
/// disk I/O and zero STEP re-parsing.
pub fn with_solidcore_brep<R>(
    key: &str,
    brep: Arc<Brep>,
    source_sha256: Option<String>,
    f: impl FnOnce() -> R,
) -> R {
    struct Guard {
        key: String,
        prev: Option<(Arc<Brep>, Option<String>)>,
    }
    impl Drop for Guard {
        fn drop(&mut self) {
            SOLIDCORE_BREP_BINDINGS.with(|cell| {
                let mut map = cell.borrow_mut();
                match self.prev.take() {
                    Some(prev) => {
                        map.insert(self.key.clone(), prev);
                    }
                    None => {
                        map.remove(&self.key);
                    }
                }
            });
        }
    }
    let prev = SOLIDCORE_BREP_BINDINGS.with(|cell| {
        cell.borrow_mut()
            .insert(key.to_string(), (brep, source_sha256))
    });
    let _guard = Guard {
        key: key.to_string(),
        prev,
    };
    f()
}

/// Look up the bound SHA-256 (or synthetic key) for a thread-local zero-copy SolidCore `Brep`.
pub fn bound_solidcore_brep_sha256(key: &str) -> Option<String> {
    SOLIDCORE_BREP_BINDINGS.with(|cell| {
        cell.borrow()
            .get(key)
            .map(|(brep, sha)| {
                sha.clone()
                    .unwrap_or_else(|| format!("solidcore-ptr:{:p}", Arc::as_ptr(brep)))
            })
    })
}

/// Zero-copy entry point: build a [`StepGeometry`] directly from a shared
/// `Arc<solidcore_record::brep::Brep>` with zero STEP serialization or re-parsing.
pub fn load_geometry_from_solidcore_brep(
    brep: Arc<Brep>,
    label: &str,
    source_sha256: Option<String>,
    debug: Option<&mut DebugLog>,
) -> Result<StepGeometry, GeometryLoadError> {
    let shape = TopoDS_Shape::from_solidcore_brep(brep);
    load_geometry_from_shape(shape, label, source_sha256, debug)
}

/// Parse raw ISO-10303-21 STEP bytes directly in memory into a [`StepGeometry`]
/// without touching the filesystem (used on both native targets and `wasm32`).
pub fn load_step_geometry_from_bytes(
    bytes: &[u8],
    label: &str,
    debug: Option<&mut DebugLog>,
) -> Result<StepGeometry, GeometryLoadError> {
    let (backend_name, backend_version) = occ_backend_info()?;
    let source_sha256 = py_sha256_hex(bytes);
    let step_path = PathBuf::from(label);
    let filename = step_path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| label.to_string());
    let mut geometry = StepGeometry::new(step_path, filename);
    geometry.backend_name = Some(backend_name.clone());
    geometry.backend_version = Some(backend_version.clone());

    let mut reader = STEPControl_Reader::new();
    let status = reader.ReadBytes(bytes).map_err(|_| {
        GeometryLoadError::ReadError("OpenCASCADE could not read this STEP file".to_string())
    })?;
    if status != IFSelect_RetDone {
        return Err(GeometryLoadError::ReadError(
            "OpenCASCADE could not read this STEP file".to_string(),
        ));
    }
    let transferred = reader.TransferRoots().map_err(|_| {
        GeometryLoadError::ReadError("STEP file did not contain transferable geometry".to_string())
    })?;
    if transferred <= 0 {
        return Err(GeometryLoadError::ReadError(
            "STEP file did not contain transferable geometry".to_string(),
        ));
    }
    let shape = reader.OneShape().map_err(|_| {
        GeometryLoadError::ReadError("STEP file contained an empty shape".to_string())
    })?;
    if shape.IsNull() {
        return Err(GeometryLoadError::ReadError(
            "STEP file contained an empty shape".to_string(),
        ));
    }

    // One solid plus loose faces or shells (CAD supplemental geometry): the part is the solid.
    let (shape, ignored_loose) = part_shape(shape);
    geometry.ignored_loose_face_count = ignored_loose;
    // Flat faces written as B-spline surfaces (step-classifier#328): every later check sees planes.
    let (shape, flat_count) = flat_faces_as_planes(shape, FLAT_FACE_TOLERANCE_MM);
    geometry.flat_face_count = flat_count;
    geometry.source_sha256 = Some(source_sha256);

    populate_step_geometry(geometry, shape, backend_name, backend_version, debug)
}

/// Build a [`StepGeometry`] directly from an already-constructed `TopoDS_Shape`.
pub fn load_geometry_from_shape(
    shape: TopoDS_Shape,
    label: &str,
    source_sha256: Option<String>,
    debug: Option<&mut DebugLog>,
) -> Result<StepGeometry, GeometryLoadError> {
    if shape.IsNull() {
        return Err(GeometryLoadError::ReadError(
            "STEP shape is empty".to_string(),
        ));
    }
    let (backend_name, backend_version) = occ_backend_info()?;
    let step_path = PathBuf::from(label);
    let filename = step_path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| label.to_string());
    let mut geometry = StepGeometry::new(step_path, filename);
    geometry.backend_name = Some(backend_name.clone());
    geometry.backend_version = Some(backend_version.clone());
    geometry.source_sha256 = source_sha256;

    // One solid plus loose faces or shells (CAD supplemental geometry): the part is the solid.
    let (shape, ignored_loose) = part_shape(shape);
    geometry.ignored_loose_face_count = ignored_loose;
    // Flat faces written as B-spline surfaces (step-classifier#328): every later check sees planes.
    let (shape, flat_count) = flat_faces_as_planes(shape, FLAT_FACE_TOLERANCE_MM);
    geometry.flat_face_count = flat_count;

    populate_step_geometry(geometry, shape, backend_name, backend_version, debug)
}

// py: classifier/geometry_loader.py::load_step_geometry @ ebada9de3198
pub fn load_step_geometry(
    path: &Path,
    debug: Option<&mut DebugLog>,
) -> Result<StepGeometry, GeometryLoadError> {
    if let Some(key) = path.to_str() {
        let bound = SOLIDCORE_BREP_BINDINGS.with(|cell| {
            cell.borrow()
                .get(key)
                .map(|(b, sha)| (Arc::clone(b), sha.clone()))
        });
        if let Some((brep, source_sha256)) = bound {
            return load_geometry_from_solidcore_brep(brep, key, source_sha256, debug);
        }
    }

    let (backend_name, backend_version) = occ_backend_info()?;
    let step_path = path.to_path_buf();
    let bytes = std::fs::read(&step_path)
        .map_err(|e| GeometryLoadError::ReadError(format!("Could not read STEP file: {e}")))?;
    let source_sha256 = py_sha256_hex(&bytes);
    let filename = step_path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default();
    let mut geometry = StepGeometry::new(step_path.clone(), filename);
    geometry.backend_name = Some(backend_name.clone());
    geometry.backend_version = Some(backend_version.clone());

    let mut reader = STEPControl_Reader::new();
    let path_str = step_path.to_string_lossy();
    let status = reader.ReadFile(&path_str).map_err(|_| {
        GeometryLoadError::ReadError("OpenCASCADE could not read this STEP file".to_string())
    })?;
    if status != IFSelect_RetDone {
        return Err(GeometryLoadError::ReadError(
            "OpenCASCADE could not read this STEP file".to_string(),
        ));
    }
    let transferred = reader.TransferRoots().map_err(|_| {
        GeometryLoadError::ReadError("STEP file did not contain transferable geometry".to_string())
    })?;
    if transferred <= 0 {
        return Err(GeometryLoadError::ReadError(
            "STEP file did not contain transferable geometry".to_string(),
        ));
    }
    let shape = reader.OneShape().map_err(|_| {
        GeometryLoadError::ReadError("STEP file contained an empty shape".to_string())
    })?;
    if shape.IsNull() {
        return Err(GeometryLoadError::ReadError(
            "STEP file contained an empty shape".to_string(),
        ));
    }

    // One solid plus loose faces or shells (CAD supplemental geometry): the part is the solid.
    let (shape, ignored_loose) = part_shape(shape);
    geometry.ignored_loose_face_count = ignored_loose;
    // Flat faces written as B-spline surfaces (step-classifier#328): every later check sees planes.
    let (shape, flat_count) = flat_faces_as_planes(shape, FLAT_FACE_TOLERANCE_MM);
    geometry.flat_face_count = flat_count;

    let bytes_after = std::fs::read(&step_path)
        .map_err(|e| GeometryLoadError::ReadError(format!("Could not re-read STEP file: {e}")))?;
    if py_sha256_hex(&bytes_after) != source_sha256 {
        return Err(GeometryLoadError::ReadError(
            "STEP changed during geometry import".to_string(),
        ));
    }
    geometry.source_sha256 = Some(source_sha256);

    populate_step_geometry(geometry, shape, backend_name, backend_version, debug)
}

fn populate_step_geometry(
    mut geometry: StepGeometry,
    shape: TopoDS_Shape,
    backend_name: String,
    backend_version: String,
    debug: Option<&mut DebugLog>,
) -> Result<StepGeometry, GeometryLoadError> {

    geometry.body_count = _count_shape_type(&shape, TopAbs_SOLID);
    geometry.face_count = _count_shape_type(&shape, TopAbs_FACE);
    geometry.edge_count = _count_shape_type(&shape, TopAbs_EDGE);

    let mut volume_props = GProp_GProps::new();
    brepgprop::VolumeProperties(&shape, &mut volume_props)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    geometry.volume = Some(volume_props.Mass());
    if let Ok(center) = volume_props.CentreOfMass() {
        geometry.center_of_mass = Some((center.X(), center.Y(), center.Z()));
    }
    let (moments, axes) = principal_frame(&volume_props);
    geometry.principal_moments = moments;
    geometry.principal_axes = axes;

    let mut surface_props = GProp_GProps::new();
    brepgprop::SurfaceProperties(&shape, &mut surface_props)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    geometry.surface_area = Some(surface_props.Mass());

    let mut bounds = Bnd_Box::new();
    brepbndlib::AddOptimal(&shape, &mut bounds)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    let (xmin, ymin, zmin, xmax, ymax, zmax) = bounds
        .Get()
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    geometry.bounds_min = Some((xmin, ymin, zmin));
    geometry.bounds_max = Some((xmax, ymax, zmax));

    let mut face_body_ids: IndexMap<i32, i64> = IndexMap::new();
    let mut solid_faces = TopTools_IndexedMapOfShape::new();
    let mut solid_explorer = TopExp_Explorer::new(&shape, TopAbs_SOLID)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    let mut solid_index: i64 = 0;
    while solid_explorer.More() {
        let solid = solid_explorer
            .Current()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let mut solid_face_explorer = TopExp_Explorer::new(&solid, TopAbs_FACE)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        while solid_face_explorer.More() {
            let solid_face = solid_face_explorer
                .Current()
                .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
            face_body_ids.insert(solid_face.HashCode(2_147_483_647), solid_index);
            let _ = solid_faces.Add(&solid_face);
            solid_face_explorer.Next();
        }
        solid_index += 1;
        solid_explorer.Next();
    }

    let mut face_explorer = TopExp_Explorer::new(&shape, TopAbs_FACE)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    let mut face_index: i64 = 0;
    let mut face_shapes: Vec<TopoDS_Face> = Vec::new();
    while face_explorer.More() {
        let face_raw = face_explorer
            .Current()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let face =
            topods::Face(&face_raw).map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        if !solid_faces.Contains(&face) {
            geometry.loose_face_count += 1;
        }
        let surface = BRepAdaptor_Surface::new(&face)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let surface_type = surface.GetType();
        let name = match surface_type {
            GeomAbs_SurfaceType::GeomAbs_Plane => "plane",
            GeomAbs_SurfaceType::GeomAbs_Cylinder => "cylinder",
            GeomAbs_SurfaceType::GeomAbs_Cone => "cone",
            GeomAbs_SurfaceType::GeomAbs_Sphere => "sphere",
            GeomAbs_SurfaceType::GeomAbs_Torus => "torus",
            GeomAbs_SurfaceType::GeomAbs_BSplineSurface => "bspline",
            _ => "other",
        };
        if name == "cylinder" {
            geometry.cylindrical_face_count += 1;
        } else if name == "plane" {
            geometry.planar_face_count += 1;
        }

        let mut props = GProp_GProps::new();
        brepgprop::SurfaceProperties(&face, &mut props)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let point = props
            .CentreOfMass()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;

        let mut feature = FaceFeature {
            index: face_index,
            surface_type: name.to_string(),
            area: props.Mass(),
            center: (point.X(), point.Y(), point.Z()),
            orientation: face.Orientation() as i64,
            normal: None,
            oriented_normal: None,
            axis_origin: None,
            axis_direction: None,
            radius: None,
            angular_span: None,
            body_id: face_body_ids
                .get(&face.HashCode(2_147_483_647))
                .copied()
                .unwrap_or(0),
            concave: None,
            extrusion_direction: None,
        };

        if name == "plane" {
            if let Ok(pln) = surface.Plane() {
                let direction = pln.Axis().Direction();
                let mut raw_normal = (direction.X(), direction.Y(), direction.Z());
                feature.normal = Some(_canonical_direction(
                    raw_normal.0,
                    raw_normal.1,
                    raw_normal.2,
                ));
                if face.Orientation() == TopAbs_REVERSED {
                    raw_normal = (-raw_normal.0, -raw_normal.1, -raw_normal.2);
                }
                feature.oriented_normal = Some((
                    py_round(raw_normal.0, 12),
                    py_round(raw_normal.1, 12),
                    py_round(raw_normal.2, 12),
                ));
            }
        } else if name == "cylinder" || name == "cone" {
            let (location, direction, radius) = if name == "cylinder" {
                let cyl = surface
                    .Cylinder()
                    .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
                let axis = cyl.Axis();
                (axis.Location(), axis.Direction(), cyl.Radius())
            } else {
                let cone = surface
                    .Cone()
                    .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
                let axis = cone.Axis();
                (axis.Location(), axis.Direction(), cone.RefRadius())
            };
            let axis_origin = (location.X(), location.Y(), location.Z());
            let dir_tuple = (direction.X(), direction.Y(), direction.Z());
            feature.axis_origin = Some(axis_origin);
            feature.axis_direction =
                Some(_canonical_direction(dir_tuple.0, dir_tuple.1, dir_tuple.2));
            feature.radius = Some(radius);
            if name == "cylinder" {
                feature.concave = cylinder_is_concave(&face, &surface, axis_origin, dir_tuple);
            }
            feature.angular_span = Some(
                (surface.LastUParameter() - surface.FirstUParameter())
                    .abs()
                    .min(2.0 * 3.141_592_653_589_793),
            );
        } else if name == "sphere" {
            if let Ok(sphere) = surface.Sphere() {
                let location = sphere.Location();
                let direction = sphere.Position().Axis().Direction();
                feature.axis_origin = Some((location.X(), location.Y(), location.Z()));
                feature.axis_direction = Some(_canonical_direction(
                    direction.X(),
                    direction.Y(),
                    direction.Z(),
                ));
            }
        } else if name == "torus" {
            if let Ok(torus) = surface.Torus() {
                let axis = torus.Axis();
                let location = axis.Location();
                let direction = axis.Direction();
                feature.axis_origin = Some((location.X(), location.Y(), location.Z()));
                feature.axis_direction = Some(_canonical_direction(
                    direction.X(),
                    direction.Y(),
                    direction.Z(),
                ));
                feature.radius = Some(torus.MinorRadius());
                feature.angular_span = Some(torus.MajorRadius());
            }
        } else if name == "bspline" || name == "other" {
            if let Some(dir) = extrusion_direction(&face, FLAT_FACE_TOLERANCE_MM) {
                feature.extrusion_direction = Some(_canonical_direction(dir.0, dir.1, dir.2));
            }
        }

        face_shapes.push(face);
        geometry.face_features.push(feature);
        face_index += 1;
        face_explorer.Next();
    }

    let mut face_map = TopTools_IndexedMapOfShape::new();
    for face in &face_shapes {
        let _ = face_map.Add(face);
    }

    let mut vertex_map = TopTools_IndexedMapOfShape::new();
    let mut vertex_explorer = TopExp_Explorer::new(&shape, TopAbs_VERTEX)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    while vertex_explorer.More() {
        let cur = vertex_explorer
            .Current()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let v = topods::Vertex(&cur).map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let _ = vertex_map.Add(&v);
        vertex_explorer.Next();
    }
    for index in 1..=vertex_map.Size() {
        let v_shape = vertex_map
            .FindKey(index)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let vertex =
            topods::Vertex(&v_shape).map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let point =
            BRep_Tool::Pnt(&vertex).map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        geometry
            .vertex_points
            .insert(i64::from(index - 1), (point.X(), point.Y(), point.Z()));
    }

    let mut edge_faces = TopTools_IndexedDataMapOfShapeListOfShape::new();
    topexp::MapShapesAndAncestors(&shape, TopAbs_EDGE, TopAbs_FACE, &mut edge_faces)
        .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
    let analyser = edge_analyser(&shape);
    let mut adjacency: BTreeSet<(i64, i64)> = BTreeSet::new();

    for map_index in 1..=edge_faces.Size() {
        let edge_shape = edge_faces
            .FindKey(map_index)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let edge =
            topods::Edge(&edge_shape).map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let ancestors = edge_faces
            .FindFromIndex(map_index)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let mut iterator = TopTools_ListIteratorOfListOfShape::new(&ancestors);
        let mut indices: Vec<i64> = Vec::new();
        while iterator.More() {
            let ancestor = iterator
                .Value()
                .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
            let mapped = face_map.FindIndex(&ancestor);
            if mapped > 0 {
                indices.push(i64::from(mapped - 1));
            }
            iterator.Next();
        }
        for &first in &indices {
            for &second in &indices {
                if first < second {
                    adjacency.insert((first, second));
                }
            }
        }

        let curve = BRepAdaptor_Curve::new(&edge)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let curve_type = match curve.GetType() {
            GeomAbs_CurveType::GeomAbs_Line => "line",
            GeomAbs_CurveType::GeomAbs_Circle => "circle",
            GeomAbs_CurveType::GeomAbs_Ellipse => "ellipse",
            GeomAbs_CurveType::GeomAbs_BSplineCurve => "bspline",
            GeomAbs_CurveType::GeomAbs_BezierCurve => "bezier",
            _ => "other",
        };
        let mut props = GProp_GProps::new();
        brepgprop::LinearProperties(&edge, &mut props)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        let center = props
            .CentreOfMass()
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;

        let mut edge_vertices: Vec<i64> = Vec::new();
        let mut edge_vertex_explorer = TopExp_Explorer::new(&edge, TopAbs_VERTEX)
            .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
        while edge_vertex_explorer.More() {
            let cur = edge_vertex_explorer
                .Current()
                .map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
            let vertex =
                topods::Vertex(&cur).map_err(|e| GeometryLoadError::ReadError(e.to_string()))?;
            let mapped = vertex_map.FindIndex(&vertex);
            if mapped > 0 {
                let vid = i64::from(mapped - 1);
                if !edge_vertices.contains(&vid) {
                    edge_vertices.push(vid);
                }
            }
            edge_vertex_explorer.Next();
        }

        let edge_idx = geometry.edge_features.len() as i64;
        let unique_faces: Vec<i64> = indices
            .iter()
            .copied()
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let conv = if unique_faces.len() == 2 {
            let f_refs = [
                &face_shapes[unique_faces[0] as usize],
                &face_shapes[unique_faces[1] as usize],
            ];
            let feat_refs = [
                Some(&geometry.face_features[unique_faces[0] as usize]),
                Some(&geometry.face_features[unique_faces[1] as usize]),
            ];
            edge_convexity(analyser.as_ref(), &edge, &f_refs, &feat_refs)
        } else {
            Default::default()
        };
        let conic = conic_data(&curve, curve_type);
        let body_ids: Vec<i64> = indices
            .iter()
            .map(|&index| geometry.face_features[index as usize].body_id)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();

        geometry.edge_features.push(EdgeFeature {
            index: edge_idx,
            curve_type: curve_type.to_string(),
            length: props.Mass(),
            center: (center.X(), center.Y(), center.Z()),
            orientation: edge.Orientation() as i64,
            vertex_ids: edge_vertices,
            face_ids: unique_faces,
            radius: conic.radius,
            body_ids,
            curve_origin: conic.curve_origin,
            curve_x_direction: conic.curve_x_direction,
            curve_y_direction: conic.curve_y_direction,
            parameter_range: conic.parameter_range,
            minor_radius: conic.minor_radius,
            convexity: conv.convexity,
            dihedral_deg: conv.dihedral_deg,
        });
        for &face_id in &indices {
            geometry
                .face_edges
                .entry(face_id)
                .or_default()
                .push(edge_idx);
        }
    }
    geometry.face_adjacency = adjacency.into_iter().collect();
    geometry.set_shape(shape);

    if let Some(dbg) = debug {
        let mut data = JsonMap::new();
        data.insert("backend".to_string(), Value::String(backend_name));
        data.insert(
            "backend_version".to_string(),
            Value::String(backend_version),
        );
        data.insert("body_count".to_string(), Value::from(geometry.body_count));
        data.insert("face_count".to_string(), Value::from(geometry.face_count));
        data.insert("edge_count".to_string(), Value::from(geometry.edge_count));
        data.insert("volume".to_string(), serde_json::json!(geometry.volume));
        data.insert(
            "surface_area".to_string(),
            serde_json::json!(geometry.surface_area),
        );
        data.insert(
            "bounds_min".to_string(),
            serde_json::json!(geometry.bounds_min),
        );
        data.insert(
            "bounds_max".to_string(),
            serde_json::json!(geometry.bounds_max),
        );
        if geometry.ignored_loose_face_count != 0 {
            data.insert(
                "ignored_loose_face_count".to_string(),
                Value::from(geometry.ignored_loose_face_count),
            );
        }
        if geometry.flat_face_count != 0 {
            data.insert(
                "flat_face_count".to_string(),
                Value::from(geometry.flat_face_count),
            );
        }
        dbg.add("load", "Loaded STEP geometry with OpenCASCADE", Some(data));
    }
    Ok(geometry)
}

// A face that is flat within this distance is a plane (step-classifier#328).
pub const FLAT_FACE_TOLERANCE_MM: f64 = 1e-4;

// py: classifier/geometry_loader.py::extrusion_direction @ 362d0af59138
pub fn extrusion_direction(face: &TopoDS_Face, tolerance_mm: f64) -> Option<(f64, f64, f64)> {
    let adaptor = BRepAdaptor_Surface::new_with_restriction(face, false).ok()?;
    let kind = adaptor.GetType();
    let mut vector = if kind == GeomAbs_SurfaceType::GeomAbs_SurfaceOfExtrusion {
        let direction = adaptor.Direction().ok()?;
        gp_Vec::new(direction.X(), direction.Y(), direction.Z())
    } else if kind == GeomAbs_SurfaceType::GeomAbs_BSplineSurface {
        let spline = adaptor.BSpline().ok()?;
        let (first, second, weights): (Vec<gp_Pnt>, Vec<gp_Pnt>, Vec<(f64, f64)>) =
            if spline.UDegree() == 1 && spline.NbUPoles() == 2 {
                let count = spline.NbVPoles();
                let mut f = Vec::with_capacity(count as usize);
                let mut s = Vec::with_capacity(count as usize);
                let mut w = Vec::with_capacity(count as usize);
                for index in 1..=count {
                    f.push(spline.Pole(1, index).ok()?);
                    s.push(spline.Pole(2, index).ok()?);
                    w.push((spline.Weight(1, index).ok()?, spline.Weight(2, index).ok()?));
                }
                (f, s, w)
            } else if spline.VDegree() == 1 && spline.NbVPoles() == 2 {
                let count = spline.NbUPoles();
                let mut f = Vec::with_capacity(count as usize);
                let mut s = Vec::with_capacity(count as usize);
                let mut w = Vec::with_capacity(count as usize);
                for index in 1..=count {
                    f.push(spline.Pole(index, 1).ok()?);
                    s.push(spline.Pole(index, 2).ok()?);
                    w.push((spline.Weight(index, 1).ok()?, spline.Weight(index, 2).ok()?));
                }
                (f, s, w)
            } else {
                return None;
            };
        if weights
            .iter()
            .any(|&(a, b)| (a - b).abs() > 1e-9 * a.abs().max(1.0))
        {
            return None;
        }
        let vec0 = gp_Vec::from_pnts(&first[0], &second[0]);
        if vec0.Magnitude() <= tolerance_mm {
            return None;
        }
        if first
            .iter()
            .zip(second.iter())
            .any(|(a, b)| gp_Vec::from_pnts(a, b).Subtracted(&vec0).Magnitude() > tolerance_mm)
        {
            return None;
        }
        vec0
    } else {
        return None;
    };
    if vector.Magnitude() <= 1e-12 {
        return None;
    }
    vector.Normalize().ok()?;
    Some((vector.X(), vector.Y(), vector.Z()))
}

// py: classifier/geometry_loader.py::flat_faces_as_planes @ e3a8419e355e
pub fn flat_faces_as_planes(shape: TopoDS_Shape, tolerance_mm: f64) -> (TopoDS_Shape, i64) {
    if shape.IsNull() {
        return (shape, 0);
    }

    let collect_faces = |of: &TopoDS_Shape| -> Vec<TopoDS_Face> {
        let mut result = Vec::new();
        if let Ok(mut explorer) = TopExp_Explorer::new(of, TopAbs_FACE) {
            while explorer.More() {
                if let Ok(cur) = explorer.Current() {
                    if let Ok(f) = topods::Face(&cur) {
                        result.push(f);
                    }
                }
                explorer.Next();
            }
        }
        result
    };

    let flat_plane = |face: &TopoDS_Face| -> Option<(gp_Pln, TopLoc_Location)> {
        if BRepAdaptor_Surface::new_with_restriction(face, false)
            .ok()?
            .GetType()
            == GeomAbs_SurfaceType::GeomAbs_Plane
        {
            return None;
        }
        let mut location = TopLoc_Location::new();
        let surface = BRep_Tool::Surface_with_loc(face, &mut location).ok()??;
        let planar = GeomLib_IsPlanarSurface::new(&surface, tolerance_mm).ok()?;
        if !planar.IsPlanar() {
            return None;
        }
        let mut plane = planar.Plan().ok()?;
        let (u0, u1, v0, v1) = surface.Bounds().ok()?;
        let finite = [u0, u1, v0, v1].iter().all(|v| v.abs() < 1e9);
        let u_mid = if finite { (u0 + u1) / 2.0 } else { 0.0 };
        let v_mid = if finite { (v0 + v1) / 2.0 } else { 0.0 };
        let mut props = GeomLProp_SLProps::new(&surface, u_mid, v_mid, 1, 1e-9).ok()?;
        if !props.IsNormalDefined() {
            return None;
        }
        if props.Normal().ok()?.Dot(&plane.Axis().Direction()) < 0.0 {
            plane = gp_Pln::new(&plane.Location(), &plane.Axis().Direction().Reversed());
        }
        Some((plane, location))
    };

    let has_seam = |face: &TopoDS_Face| -> bool {
        if let Ok(mut explorer) = TopExp_Explorer::new(face, TopAbs_EDGE) {
            while explorer.More() {
                if let Ok(cur) = explorer.Current() {
                    if let Ok(edge) = topods::Edge(&cur) {
                        if BRep_Tool::IsClosed(&edge, face).unwrap_or(false) {
                            return true;
                        }
                    }
                }
                explorer.Next();
            }
        }
        false
    };

    let src_faces = collect_faces(&shape);
    let flat: Vec<usize> = src_faces
        .iter()
        .enumerate()
        .filter(|(_, face)| flat_plane(face).is_some() && !has_seam(face))
        .map(|(index, _)| index)
        .collect();
    if flat.is_empty() {
        return (shape, 0);
    }

    let Ok(copier) = BRepBuilderAPI_Copy::new(&shape, true, false) else {
        return (shape, 0);
    };
    let Ok(copy) = copier.Shape() else {
        return (shape, 0);
    };
    let mut copy_faces = collect_faces(&copy);
    let builder = BRep_Builder::new();
    for &index in &flat {
        let Some(face) = copy_faces.get_mut(index) else {
            return (shape, 0);
        };
        let Some((plane, location)) = flat_plane(face) else {
            continue;
        };
        let Ok(geom_plane) = Geom_Plane::new(&plane) else {
            return (shape, 0);
        };
        let Ok(tol) = BRep_Tool::Tolerance(face) else {
            return (shape, 0);
        };
        if builder
            .UpdateFace_with_loc(face, &geom_plane, &location, tol)
            .is_err()
        {
            return (shape, 0);
        }
        if builder.NaturalRestriction(face, false).is_err() {
            return (shape, 0);
        }
        if let Ok(mut explorer) = TopExp_Explorer::new(face, TopAbs_EDGE) {
            while explorer.More() {
                if let Ok(cur) = explorer.Current() {
                    if let Ok(edge) = topods::Edge(&cur) {
                        let _ = breplib::BuildPCurveForEdgeOnPlane(&edge, face);
                    }
                }
                explorer.Next();
            }
        }
    }

    let volume = |of: &TopoDS_Shape| -> f64 {
        let mut props = GProp_GProps::new();
        let _ = brepgprop::VolumeProperties(of, &mut props);
        props.Mass()
    };

    let before = volume(&shape);
    let after = volume(&copy);
    let orig_valid = BRepCheck_Analyzer::new(&shape)
        .map(|a| a.IsValid())
        .unwrap_or(false);
    let copy_valid = BRepCheck_Analyzer::new(&copy)
        .map(|a| a.IsValid())
        .unwrap_or(false);
    if (orig_valid && !copy_valid) || (after - before).abs() > (1e-3_f64).max(before.abs() * 1e-4) {
        return (shape, 0);
    }
    (copy, flat.len() as i64)
}

// py: classifier/geometry_loader.py::part_shape @ 1be2c80c6458
pub fn part_shape(shape: TopoDS_Shape) -> (TopoDS_Shape, i64) {
    if shape.IsNull() || shape.ShapeType() == TopAbs_SOLID {
        return (shape, 0);
    }
    let mut solids: Vec<TopoDS_Shape> = Vec::new();
    if let Ok(mut explorer) = TopExp_Explorer::new(&shape, TopAbs_SOLID) {
        while explorer.More() && solids.len() < 2 {
            if let Ok(cur) = explorer.Current() {
                solids.push(cur);
            }
            explorer.Next();
        }
    }
    if solids.len() != 1 {
        return (shape, 0);
    }
    let solid = solids.remove(0);
    let mut solid_faces = TopTools_IndexedMapOfShape::new();
    if let Ok(mut explorer) = TopExp_Explorer::new(&solid, TopAbs_FACE) {
        while explorer.More() {
            if let Ok(cur) = explorer.Current() {
                let _ = solid_faces.Add(&cur);
            }
            explorer.Next();
        }
    }
    let mut loose: i64 = 0;
    if let Ok(mut explorer) = TopExp_Explorer::new(&shape, TopAbs_FACE) {
        while explorer.More() {
            if let Ok(cur) = explorer.Current() {
                if !solid_faces.Contains(&cur) {
                    loose += 1;
                }
            }
            explorer.Next();
        }
    }
    if loose > 0 {
        (solid, loose)
    } else {
        (shape, 0)
    }
}

// py: classifier/geometry_loader.py::principal_frame @ 3a242223852d
pub fn principal_frame(
    volume_props: &GProp_GProps,
) -> (Option<(f64, f64, f64)>, Option<Vec<(f64, f64, f64)>>) {
    let Ok(principal) = volume_props.PrincipalProperties() else {
        return (None, None);
    };
    let Ok(moments) = principal.Moments() else {
        return (None, None);
    };
    let a1 = principal.FirstAxisOfInertia();
    let a2 = principal.SecondAxisOfInertia();
    let a3 = principal.ThirdAxisOfInertia();
    (
        Some(moments),
        Some(vec![
            (a1.X(), a1.Y(), a1.Z()),
            (a2.X(), a2.Y(), a2.Z()),
            (a3.X(), a3.Y(), a3.Z()),
        ]),
    )
}

// py: classifier/geometry_loader.py::_count_shape_type @ 88c56b679bd5
pub fn _count_shape_type(shape: &TopoDS_Shape, shape_type: TopAbs_ShapeEnum) -> i64 {
    let mut count: i64 = 0;
    if let Ok(mut explorer) = TopExp_Explorer::new(shape, shape_type) {
        while explorer.More() {
            count += 1;
            explorer.Next();
        }
    }
    count
}

// py: classifier/geometry_loader.py::_canonical_direction @ c5f250c6c83a
pub fn _canonical_direction(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let mut values = [x, y, z];
    for &value in &values {
        if value.abs() > 1e-12 {
            if value < 0.0 {
                values = [-values[0], -values[1], -values[2]];
            }
            break;
        }
    }
    (
        py_round(values[0], 12),
        py_round(values[1], 12),
        py_round(values[2], 12),
    )
}
