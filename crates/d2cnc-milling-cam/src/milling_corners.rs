//! 1:1 Rust port of `backend/app/services/milling_corners.py` (1382 lines, 60 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! w2 notes: dicts are `Value` (`Value::Null` is Python None). The STEP read of `corner_features` is the private
//! `_occt_read_corner_shape` (OCCT placeholder); every rule after the read is ported on its data (`CornerShape`).
//! A Python `reach` argument (None, a number or a callable) is `Reach`. The shapely geometry of the rest passes is
//! `shared::shapely::Geometry`; `profile_region` gives it as `ScResult<Option<Geometry>>` (milling_catalogue reads it).
//! Calls into modules of other owners are the small wrappers in
//! the "Calls" section (pending-calls-w2.md). Redis, the database and the file store are host I/O (d2o-workers).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::milling_surface_finish::parts_of;
use crate::shared::prelude::*;
use crate::shared::shapely::{Cap, Coord, Geometry, Join};
use std::collections::{BTreeSet, HashSet};

pub const VERSION: &str = "milling-corners-v7";
pub const READABLE_VERSIONS: [&str; 4] = [VERSION, "milling-corners-v6", "milling-corners-v5", "milling-corners-v4"];
pub const FIELD: &str = "milling_corners";
pub const STATUS_KEY: &str = "milling_corners_status";
pub const CHANGE_KIND: &str = "milling_corner_radius";
pub const FILLET_KIND: &str = "milling_fillet_radius";
pub const SHAPE_KINDS: [&str; 2] = [CHANGE_KIND, FILLET_KIND];
pub const SLOT_UNCUT_KIND: &str = "milling_slot_uncut";
pub const ACCESS_ONLY_RULES: [&str; 1] = ["no_tool_access"];
pub const GAP_UNCUT_KIND: &str = "milling_gap_uncut";
pub const SLOT_DEPTH_KIND: &str = "milling_slot_depth";
pub const CUTTER_SHARE: f64 = 0.8;
pub const SWEEP_LIMIT: i64 = 20;
pub const PARTS_PER_SAVE: usize = 25;
pub const SWEEP_SECONDS: i64 = 420;
pub const SWEEP_LOCK: &str = "d2o:milling_corners:sweep";
pub const SWEEP_LOCK_SECONDS: i64 = 660;
pub const SMALL_CUTTER_MM: f64 = 1.0;
pub const SMALL_CUTTER_DEPTH_RATIO: f64 = 2.0;
pub const SOFT_SMALL_CUTTER_DEPTH_RATIO: f64 = 3.0;
pub const HARD_ISO_GROUPS: [&str; 5] = ["P", "M", "K", "S", "H"];
pub const CORNERS_CHECKING: &str = "Checking the inside corners of your part. Try again in a few minutes.";
pub const CHANGES_NOT_ACCEPTED: &str = "Accept the changes to your part on its Milling card. Then order again.";
pub const REST_TOLERANCE_MM: f64 = 0.02;

pub type Vec3 = [f64; 3];

/// `AXES` of the Python module.
pub fn axes(selector: &str) -> Option<Vec3> {
    Some(match selector {
        ">Z" => [0.0, 0.0, 1.0],
        "<Z" => [0.0, 0.0, -1.0],
        ">X" => [1.0, 0.0, 0.0],
        "<X" => [-1.0, 0.0, 0.0],
        ">Y" => [0.0, 1.0, 0.0],
        "<Y" => [0.0, -1.0, 0.0],
        _ => return None,
    })
}

/// A Python `reach` argument: None, a depth, or the local reach callable of a pocket (`pocket_reach`).
#[derive(Clone, Copy)]
pub enum Reach<'a> {
    No,
    Depth(f64),
    Local(&'a dyn Fn(&Value) -> ScResult<f64>),
}

// ---- Calls into modules of other owners (placeholders until their stubs have signatures) ----

use crate::milling_catalogue::{catalogue_tool_group, is_catalogue};
fn best_cutter(cutters: &[Value], material: &Value, depth: f64) -> ScResult<Option<Value>> {
    crate::milling_catalogue::best_cutter(cutters, material.as_str(), depth, None, true, 1.0, None)
}
fn current_part_analysis(geometry: &Value, node_id: &str) -> ScResult<Option<Value>> {
    Ok(crate::machining_source_analysis::current_part_analysis(geometry, Some(node_id), None, None)?.map(|found| found.into_owned()))
}
fn part_key(geometry: &Value, node_id: &str) -> String {
    crate::machining_source_analysis::part_key(geometry, Some(node_id))
}
fn part_keys(geometry: &Value) -> Vec<String> {
    crate::machining_source_analysis::part_keys(geometry)
}
fn relief_facts(geometry: &Value) -> Value {
    crate::hooks::relief_facts(geometry).unwrap_or(Value::Null)
}
fn tolerance_mm() -> f64 {
    crate::milling_end_mill_rule::TOLERANCE_MM
}
fn cutter_flute_mm(cutter: &Value) -> Option<f64> {
    crate::milling_end_mill_rule::flute(cutter)
}
fn cutter_reach_mm(cutter: &Value) -> Option<f64> {
    crate::milling_end_mill_rule::reach(cutter)
}
use crate::milling_end_mill_rule::{two_sided_depth, wall_reach};
fn pocket_width(narrow: Option<f64>) -> Option<f64> {
    crate::milling_end_mill_rule::pocket_width(narrow, false)
}
fn fits(cutter: &Value, wall: f64, depth: Option<f64>) -> bool {
    crate::milling_end_mill_rule::fits(cutter, wall, depth, None)
}
fn pocket_fits(cutter: &Value, narrow: Option<f64>, wall: f64, depth: Option<f64>) -> bool {
    crate::milling_end_mill_rule::pocket_fits(cutter, narrow, wall, None, false, depth)
}
fn profile_overlap_mm() -> f64 {
    crate::machining_plan::PROFILE_OVERLAP_MM
}
fn two_sided_overlap_mm() -> f64 {
    crate::machining_plan::TWO_SIDED_OVERLAP_MM
}
use crate::milling_hole_methods::{cutter_flute, material_key, CutterList};
/// The cutter list as the caller gives it: a plain list, or an `OwnedCutters` with its context.
fn cutters_for_material(cutters: Option<CutterList<'_>>, key: Option<String>) -> Option<Vec<Value>> {
    let owned = cutters.map(|list| list.owned());
    crate::milling_hole_methods::cutters_for_material(owned.as_ref(), key.as_deref()).map(|found| found.items)
}
fn step_sorter_for_node(geometry: &Value, node_id: &str) -> Value {
    crate::step_sorter_parts::step_sorter_for_node(geometry, node_id, None).cloned().unwrap_or(Value::Null)
}
fn is_multi_part(geometry: &Value) -> bool {
    crate::step_sorter_parts::is_multi_part(geometry)
}
fn part_edm_features(sorter: &Value) -> Vec<Value> {
    let from_hook = crate::hooks::part_edm_features(sorter);
    if !from_hook.is_empty() {
        return from_hook;
    }
    let block = if is_dict(get(sorter, "edm_features")) {
        get(sorter, "edm_features")
    } else if is_dict(get(sorter, "classification")) {
        get(get(sorter, "classification"), "edm_features")
    } else {
        &NONE
    };
    items_if_list(get(block, "features"))
        .iter()
        .filter(|item| is_dict(item) && matches!(get_str(item, "method"), Some("wire_edm" | "sinker_edm")))
        .cloned()
        .collect()
}
fn edm_corner_kinds() -> Vec<String> {
    crate::hooks::EDM_CORNER_KINDS.iter().map(|kind| kind.to_string()).collect()
}
fn edm_slot_kinds() -> Vec<String> {
    crate::hooks::EDM_SLOT_KINDS.iter().map(|kind| kind.to_string()).collect()
}
fn sharp_corners_chosen(config: &Value) -> bool {
    crate::hooks::sharp_corners_chosen(config)
}
fn edm_slots_chosen(config: &Value) -> bool {
    crate::hooks::edm_slots_chosen(config)
}
fn classifier_routes(classification: &Value) -> ScResult<Option<Value>> {
    Ok(crate::hooks::classifier_routes(classification)?.map(Value::Array))
}
fn route_edm_features(geometry: &Value, node_id: &str, config: Option<&Value>) -> ScResult<Vec<Value>> {
    crate::hooks::route_edm_features(geometry, Some(node_id), config)
}
fn face_names(features: &[Value]) -> HashSet<String> {
    crate::hooks::edm_face_names(features)
}
fn handed_region(walls: &HashSet<String>, features: &[Value]) -> Option<Value> {
    let region: Vec<String> = walls.iter().cloned().collect();
    crate::hooks::edm_handed_region(&region, features)
}
fn is_outside_profile(faces: &HashSet<String>, part: &Value) -> bool {
    crate::hooks::edm_is_outside_profile(faces, part)
}
fn make_groups(rows: &[Vec<Value>]) -> ScResult<Vec<Value>> {
    crate::hooks::make_groups(rows)
}
fn open_groups(groups: &[Value], config: &Value) -> ScResult<Vec<Value>> {
    crate::hooks::open_groups(groups, config)
}
fn milling_shape_state(groups: &[Value], corners: Option<&Value>, config: &Value) -> ScResult<String> {
    crate::hooks::milling_shape_state(groups, corners, config)
}
fn shape_failed(sharp_available: bool) -> String {
    crate::hooks::shape_failed_message(sharp_available).to_string()
}
fn shape_preparing() -> String {
    crate::hooks::SHAPE_PREPARING.to_string()
}

// ---- Python helpers ----

/// `float(x or 0)`.
fn fnum(value: &Value) -> ScResult<f64> {
    if truthy(value) {
        py_float(value)
    } else {
        Ok(0.0)
    }
}

/// Python `max(a, b)` / `min(a, b)` on floats.
fn py_max2(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}
fn py_min2(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

fn isdigit(text: &str) -> bool {
    !text.is_empty() && text.chars().all(|c| c.is_ascii_digit())
}

fn lstrip_f(text: &str) -> &str {
    text.trim_start_matches('F')
}

fn diameter(cutter: &Value) -> ScResult<f64> {
    py_float(get(cutter, "diameter_mm"))
}

/// `max(items, key=diameter, default=None)` (the first largest).
fn largest(items: &[Value]) -> ScResult<Option<Value>> {
    let mut best: Option<(f64, &Value)> = None;
    for item in items {
        let d = diameter(item)?;
        if best.map_or(true, |(b, _)| d > b) {
            best = Some((d, item));
        }
    }
    Ok(best.map(|(_, v)| v.clone()))
}

/// `min(items, key=diameter)` (the first smallest).
fn smallest(items: &[Value]) -> ScResult<Option<Value>> {
    let mut best: Option<(f64, &Value)> = None;
    for item in items {
        let d = diameter(item)?;
        if best.map_or(true, |(b, _)| d < b) {
            best = Some((d, item));
        }
    }
    Ok(best.map(|(_, v)| v.clone()))
}

// py: backend/app/services/milling_corners.py::_static @ 9524f767a66a
/// The static method name of the OCC binding (`Name_s` in OCP, `Name` in pythonocc). Rust calls sc-occ directly:
/// the name of the OCP form. // py-suspect-ok
pub fn _static(owner: &str, name: &str) -> String {
    format!("{owner}.{name}_s")
}

// py: backend/app/services/milling_corners.py::_kit @ a3397c6a1b42
/// The OCC calls of the binding of this process. The Rust port has one binding (sc-occ through d2o-occt):
/// `_occt_read_corner_shape` makes the calls. // py-suspect-ok
pub fn _kit() -> &'static str {
    "sc-occ"
}

// py: backend/app/services/milling_corners.py::_dot @ 31918d6f18c5
pub fn _dot(first: &[f64], second: &[f64]) -> f64 {
    let mut total = 0.0;
    for (a, b) in first.iter().zip(second) {
        total += a * b;
    }
    total
}

// py: backend/app/services/milling_corners.py::inside_fillet @ 53e1d00799cc
pub fn inside_fillet(location: &Vec3, direction: &Vec3, point: &Vec3, normal: &Vec3) -> bool {
    let offset: Vec<f64> = location.iter().zip(point).map(|(a, p)| a - p).collect();
    let along = _dot(&offset, direction);
    let radial: Vec<f64> = offset.iter().zip(direction).map(|(value, axis)| value - along * axis).collect();
    _dot(normal, &radial) > 1e-9
}

/// A plane of the shape: (outward normal, centre of mass).
pub type PlaneData = (Vec3, Vec3);
/// A cylinder of the shape: (radius, axis direction, axis location, |LastV - FirstV|).
pub type CylinderData = (f64, Vec3, Vec3, f64);

/// An edge between exactly two faces (`edges` of `corner_features`).
#[derive(Clone, Debug)]
pub struct CornerEdge {
    /// The 0-based index in `MapShapesAndAncestors(shape, EDGE, FACE)`.
    pub id: i64,
    /// `number(face)` of each ancestor.
    pub numbers: Vec<Option<i64>>,
}

/// What `corner_features` reads from the STEP file. The topology is read at once, as Python reads it (the explorer
/// faces, the edge-face ancestor map, the face numbers, the edges between two faces). Each geometric read (`plane`,
/// `cylinder`, `surface_normal`, `vertical_line`, the curve of an edge, `outline_walls`, the box) is made when the rules
/// ask for it, as in Python, so an OCCT error comes at the same point. Python reads them again at each use (no cache).
pub struct CornerShape {
    /// `len(faces)`: the explorer faces (a face can come more than once).
    pub face_count: usize,
    pub edges: Vec<CornerEdge>,
    #[cfg(feature = "solidcore")]
    occ: occt_corners::Shape,
}

impl CornerShape {
    /// `plane(faces[index])`.
    fn face_plane(&self, index: usize) -> ScResult<Option<PlaneData>> {
        #[cfg(feature = "solidcore")]
        return occt_corners::plane(&self.occ.faces[index]);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: plane(face) (BRepAdaptor_Surface, GProp)"));
    }
    /// `plane(ancestors[which])` of an edge (the ancestor with its own orientation).
    fn ancestor_plane(&self, edge: usize, which: usize) -> ScResult<Option<PlaneData>> {
        #[cfg(feature = "solidcore")]
        return occt_corners::plane(&self.occ.edges[edge].0[which]);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: plane(ancestor) (BRepAdaptor_Surface, GProp)"));
    }
    /// `cylinder(faces[index])`.
    fn face_cylinder(&self, index: usize) -> ScResult<Option<CylinderData>> {
        #[cfg(feature = "solidcore")]
        return occt_corners::cylinder(&self.occ.faces[index]);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: cylinder(face) (BRepAdaptor_Surface)"));
    }
    /// `surface_normal(faces[index])`.
    fn face_surface_normal(&self, index: usize) -> ScResult<(Vec3, Vec3)> {
        #[cfg(feature = "solidcore")]
        return occt_corners::surface_normal(&self.occ.faces[index]);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: surface_normal(face) (BRepAdaptor_Surface.D1)"));
    }
    /// `vertical_line(edge, axis)`.
    fn vertical_line(&self, edge: usize, axis: &Vec3) -> ScResult<bool> {
        #[cfg(feature = "solidcore")]
        return occt_corners::vertical_line(&self.occ.edges[edge].1, axis);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: vertical_line(edge) (BRepAdaptor_Curve)"));
    }
    /// `curve = Curve(edge)`: (`curve.Value(middle parameter)`, FirstParameter, LastParameter).
    fn edge_curve(&self, edge: usize) -> ScResult<(Vec3, f64, f64)> {
        #[cfg(feature = "solidcore")]
        return occt_corners::edge_curve(&self.occ.edges[edge].1);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: the curve of an edge (BRepAdaptor_Curve)"));
    }
    /// `outline_walls(region, axis)`.
    fn outline_walls(&self, region: usize, axis: &Vec3) -> ScResult<BTreeSet<i64>> {
        #[cfg(feature = "solidcore")]
        return occt_corners::outline_walls(&self.occ, region, axis);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: outline_walls (BRepTools.OuterWire, TopExp_Explorer)"));
    }
    /// `Bnd_Box` with `brepbndlib.Add(shape, box)`: `box.Get()`.
    fn bbox(&self) -> ScResult<[f64; 6]> {
        #[cfg(feature = "solidcore")]
        return occt_corners::bbox(&self.occ.shape);
        #[cfg(not(feature = "solidcore"))]
        return Err(ScError::runtime_error("OCCT is not in this build: Bnd_Box with BRepBndLib.Add"));
    }
}

/// `wall(face, axis)`: a flat wall across the axis or a round wall along it (the plane first, the cylinder only
/// when the face is no plane).
#[cfg_attr(not(feature = "solidcore"), allow(dead_code))]
fn wall_of(
    plane: &dyn Fn() -> ScResult<Option<PlaneData>>,
    cylinder: &dyn Fn() -> ScResult<Option<CylinderData>>,
    axis: &Vec3,
) -> ScResult<bool> {
    if let Some(flat) = plane()? {
        return Ok(_dot(&flat.0, axis).abs() < 1e-6);
    }
    Ok(match cylinder()? {
        Some(round_wall) => _dot(&round_wall.1, axis).abs() >= 0.999,
        None => false,
    })
}

/// `faces[number - 1]` with the Python list index rule (a negative index counts from the end).
fn face_index(number: i64, count: usize) -> ScResult<usize> {
    let index = number - 1;
    let found = if index < 0 { index + count as i64 } else { index };
    if found < 0 || found >= count as i64 {
        return Err(ScError::index_error("list index out of range"));
    }
    Ok(found as usize)
}

fn _occt_read_corner_shape(contents: &[u8]) -> ScResult<CornerShape> {
    #[cfg(feature = "solidcore")]
    return occt_corners::read(contents);
    #[cfg(not(feature = "solidcore"))]
    return Err(ScError::runtime_error("OCCT is not in this build: corner_features STEP read (STEPControl_Reader, TopExp)"));
}

fn _occt_read_corner_shape_from_mfg_model(model: &d2cnc_mfg_model::MfgPartModel) -> ScResult<CornerShape> {
    #[cfg(feature = "solidcore")]
    return occt_corners::read_from_mfg_model(model);
    #[cfg(not(feature = "solidcore"))]
    {
        let _ = model;
        Err(ScError::runtime_error("OCCT is not in this build: corner_features MfgPartModel read"))
    }
}

/// The OCCT reads of `corner_features` (pythonocc-core `_kit()`): sc-occ calls (feature `occt`).
#[cfg(feature = "solidcore")]
mod occt_corners {
    use super::{CornerEdge, CornerShape, CylinderData, PlaneData, Vec3};
    use crate::milling_surface_extraction::occt_impl::{dir, occ, pnt};
    use crate::shared::prelude::*;
    use d2cnc_cad::sc_occ as so;
    use so::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
    use so::BRepBndLib::brepbndlib;
    use so::BRepGProp::brepgprop;
    use so::BRepTools::breptools;
    use so::Bnd::Bnd_Box;
    use so::GProp::GProp_GProps;
    use so::GeomAbs::{GeomAbs_CurveType, GeomAbs_SurfaceType};
    use so::IFSelect::IFSelect_RetDone;
    use so::STEPControl::STEPControl_Reader;
    use so::TopAbs::{TopAbs_Orientation, TopAbs_ShapeEnum};
    use so::TopExp::{topexp, TopExp_Explorer};
    use so::TopTools::{TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape, TopTools_ListIteratorOfListOfShape};
    use so::TopoDS::{topods, TopoDS_Shape};
    use so::gp::{gp_Pnt, gp_Vec};
    use std::collections::{BTreeSet, HashMap};

    pub struct Shape {
        pub shape: TopoDS_Shape,
        /// The explorer faces.
        pub faces: Vec<TopoDS_Shape>,
        /// (ancestor faces, edge) of each edge between two faces, in the order of `CornerShape::edges`.
        pub edges: Vec<(Vec<TopoDS_Shape>, TopoDS_Shape)>,
        pub edge_faces: TopTools_IndexedDataMapOfShapeListOfShape,
        pub face_map: TopTools_IndexedMapOfShape,
        /// `first`: face map index -> the first explorer position (from 1).
        pub first: HashMap<i32, i64>,
    }

    /// `number(face)`: `first.get(face_map.FindIndex(face))`.
    fn number(shape: &Shape, face: &TopoDS_Shape) -> Option<i64> {
        shape.first.get(&shape.face_map.FindIndex(face)).copied()
    }

    /// The faces of a list of the ancestor map, each cast with `topods.Face`.
    fn list_faces(list: &so::TopTools::TopTools_ListOfShape) -> ScResult<Vec<TopoDS_Shape>> {
        let mut found = vec![];
        let mut walker = TopTools_ListIteratorOfListOfShape::new(list);
        while walker.More() {
            found.push(occ(topods::Face(&occ(walker.Value())?))?);
            walker.Next();
        }
        Ok(found)
    }

    pub fn read(contents: &[u8]) -> ScResult<CornerShape> {
        // Zero-copy Layer 2 fast path: reuse DocumentCache + MfgModelCache without re-parsing STEP!
        if let Some((shape, _model)) = crate::mfg_model_bridge::try_shape_from_step_bytes_zero_copy(contents, None) {
            if !shape.IsNull() {
                return read_shape(shape);
            }
        }
        // Fallback for raw/non-standard STEP inputs: in-memory STEPControl_Reader::ReadBytes path.
        let shape = {
            let mut reader = STEPControl_Reader::new();
            if occ(reader.ReadBytes(contents))? != IFSelect_RetDone {
                return Err(ScError::value_error("The STEP file cannot be read."));
            }
            occ(reader.TransferRoots())?;
            occ(reader.OneShape())?
        };
        read_shape(shape)
    }

    /// Zero-copy `CornerShape` construction directly from a cached Layer 2 [`d2cnc_mfg_model::MfgPartModel`].
    pub fn read_from_mfg_model(model: &d2cnc_mfg_model::MfgPartModel) -> ScResult<CornerShape> {
        read_shape(crate::mfg_model_bridge::shape_from_mfg_model(model))
    }

    fn read_shape(shape: TopoDS_Shape) -> ScResult<CornerShape> {
        let mut faces = vec![];
        let mut explorer = occ(TopExp_Explorer::new(&shape, TopAbs_ShapeEnum::TopAbs_FACE))?;
        while explorer.More() {
            faces.push(occ(topods::Face(&occ(explorer.Current())?))?);
            explorer.Next();
        }
        let mut edge_faces = TopTools_IndexedDataMapOfShapeListOfShape::new();
        occ(topexp::MapShapesAndAncestors(&shape, TopAbs_ShapeEnum::TopAbs_EDGE, TopAbs_ShapeEnum::TopAbs_FACE, &mut edge_faces))?;
        // The face number is the first explorer position of the same face (`IsSame`: the map ignores orientation).
        let mut face_map = TopTools_IndexedMapOfShape::new();
        let mut first: HashMap<i32, i64> = HashMap::new();
        for (position, item) in faces.iter().enumerate() {
            let index = occ(face_map.Add(item))?;
            first.entry(index).or_insert(position as i64 + 1);
        }
        let mut found = Shape { shape, faces, edges: vec![], edge_faces, face_map, first };
        let mut edges = vec![];
        for index in 1..=found.edge_faces.Size() {
            let ancestors = list_faces(&occ(found.edge_faces.FindFromIndex(index))?)?;
            if ancestors.len() == 2 {
                let numbers = ancestors.iter().map(|face| number(&found, face)).collect();
                let edge = occ(topods::Edge(&occ(found.edge_faces.FindKey(index))?))?;
                edges.push(CornerEdge { id: index as i64 - 1, numbers });
                found.edges.push((ancestors, edge));
            }
        }
        Ok(CornerShape { face_count: found.faces.len(), edges, occ: found })
    }

    /// `centre(face)`: the centre of mass of the face surface.
    fn centre(face: &TopoDS_Shape) -> ScResult<Vec3> {
        let mut props = GProp_GProps::new();
        occ(brepgprop::SurfaceProperties(face, &mut props))?;
        Ok(pnt(&occ(props.CentreOfMass())?))
    }

    /// `plane(face)`: (outward normal, centre), None for another surface.
    pub fn plane(face: &TopoDS_Shape) -> ScResult<Option<PlaneData>> {
        let surface = occ(BRepAdaptor_Surface::new(face))?;
        if surface.GetType() != GeomAbs_SurfaceType::GeomAbs_Plane {
            return Ok(None);
        }
        let mut normal = dir(&occ(surface.Plane())?.Axis().Direction());
        if face.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
            normal = [-normal[0], -normal[1], -normal[2]];
        }
        Ok(Some((normal, centre(face)?)))
    }

    /// `cylinder(face)`: (radius, axis direction, axis location, |LastV - FirstV|), None for another surface.
    pub fn cylinder(face: &TopoDS_Shape) -> ScResult<Option<CylinderData>> {
        let surface = occ(BRepAdaptor_Surface::new(face))?;
        if surface.GetType() != GeomAbs_SurfaceType::GeomAbs_Cylinder {
            return Ok(None);
        }
        let cyl = occ(surface.Cylinder())?;
        let axis = cyl.Axis();
        Ok(Some((
            cyl.Radius(),
            dir(&axis.Direction()),
            pnt(&axis.Location()),
            (surface.LastVParameter() - surface.FirstVParameter()).abs(),
        )))
    }

    /// `surface_normal(face)`: a point of the surface (the middle of the UV box) and `D1u x D1v`, reversed with the face.
    pub fn surface_normal(face: &TopoDS_Shape) -> ScResult<(Vec3, Vec3)> {
        let surface = occ(BRepAdaptor_Surface::new(face))?;
        let (mut point, mut along_u, mut along_v) = (gp_Pnt::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0), gp_Vec::new(0.0, 0.0, 0.0));
        occ(surface.D1(
            (surface.FirstUParameter() + surface.LastUParameter()) / 2.0,
            (surface.FirstVParameter() + surface.LastVParameter()) / 2.0,
            &mut point,
            &mut along_u,
            &mut along_v,
        ))?;
        let crossed = along_u.Crossed(&along_v);
        let mut normal = [crossed.X(), crossed.Y(), crossed.Z()];
        if face.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
            // `gp_Vec.Reverse()`: each coordinate negated.
            normal = [-normal[0], -normal[1], -normal[2]];
        }
        Ok((pnt(&point), normal))
    }

    /// `vertical_line(edge, axis)`: a line along the axis.
    pub fn vertical_line(edge: &TopoDS_Shape, axis: &Vec3) -> ScResult<bool> {
        let curve = occ(BRepAdaptor_Curve::new(edge))?;
        if curve.GetType() != GeomAbs_CurveType::GeomAbs_Line {
            return Ok(false);
        }
        let direction = occ(curve.Line())?.Direction();
        Ok((direction.X() * axis[0] + direction.Y() * axis[1] + direction.Z() * axis[2]).abs() >= 0.999)
    }

    pub fn edge_curve(edge: &TopoDS_Shape) -> ScResult<(Vec3, f64, f64)> {
        let curve = occ(BRepAdaptor_Curve::new(edge))?;
        let (first, last) = (curve.FirstParameter(), curve.LastParameter());
        let middle = occ(curve.Value((first + last) / 2.0))?;
        if curve.GetType() == GeomAbs_CurveType::GeomAbs_Line {
            let p0 = pnt(&occ(curve.Value(first))?);
            let p1 = pnt(&occ(curve.Value(last))?);
            let len = ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2) + (p1[2] - p0[2]).powi(2)).sqrt();
            return Ok((pnt(&middle), 0.0, len));
        }
        Ok((pnt(&middle), first, last))
    }

    /// `outline_walls(region, axis)`: the numbers of the wall faces that share an edge of the outer wire of the region.
    pub fn outline_walls(shape: &Shape, region: usize, axis: &Vec3) -> ScResult<BTreeSet<i64>> {
        let region_face = &shape.faces[region - 1];
        let mut found: Vec<Option<i64>> = vec![];
        let wire = occ(breptools::OuterWire(region_face))?;
        let mut walker = occ(TopExp_Explorer::new(&wire, TopAbs_ShapeEnum::TopAbs_EDGE))?;
        while walker.More() {
            let index = shape.edge_faces.FindIndex(&occ(walker.Current())?);
            let owners = if index != 0 { list_faces(&occ(shape.edge_faces.FindFromIndex(index))?)? } else { vec![] };
            for owner in &owners {
                if !owner.IsSame(region_face)
                    && super::wall_of(&|| plane(owner), &|| cylinder(owner), axis)?
                {
                    let item = number(shape, owner);
                    if !found.contains(&item) {
                        found.push(item);
                    }
                }
            }
            walker.Next();
        }
        Ok(found.into_iter().flatten().filter(|item| *item != 0).collect())
    }

    pub fn bbox(shape: &TopoDS_Shape) -> ScResult<[f64; 6]> {
        let mut found = Bnd_Box::new();
        occ(brepbndlib::Add(shape, &mut found))?;
        let (xmin, ymin, zmin, xmax, ymax, zmax) = occ(found.Get())?;
        Ok([xmin, ymin, zmin, xmax, ymax, zmax])
    }
}

// py: backend/app/services/milling_corners.py::corner_features @ b8a8e99401d4
pub fn corner_features(contents: &[u8], pockets: &[Value], outline: Option<&Value>) -> ScResult<Value> {
    let shape = _occt_read_corner_shape(contents)?;
    corner_features_on_shape(shape, pockets, outline)
}

/// Zero-copy [`corner_features`] entry point directly on an already-cached Layer 2 [`d2cnc_mfg_model::MfgPartModel`].
pub fn corner_features_from_mfg_model(
    model: &d2cnc_mfg_model::MfgPartModel,
    pockets: &[Value],
    outline: Option<&Value>,
) -> ScResult<Value> {
    let shape = _occt_read_corner_shape_from_mfg_model(model)?;
    corner_features_on_shape(shape, pockets, outline)
}

fn corner_features_on_shape(shape: CornerShape, pockets: &[Value], outline: Option<&Value>) -> ScResult<Value> {
    let count = shape.face_count;
    let edges = &shape.edges;
    // face number -> the indexes of its entries of `edges`
    let mut face_edges: IndexMap<i64, Vec<usize>> = IndexMap::new();
    for (index, entry) in edges.iter().enumerate() {
        let owners: IndexSet<i64> = entry.numbers.iter().flatten().copied().collect();
        for owner in owners {
            face_edges.entry(owner).or_default().push(index);
        }
    }
    let fillet = |wall_number: i64, walls: &BTreeSet<i64>, axis: &Vec3| -> ScResult<Option<Value>> {
        let face = face_index(wall_number, count)?;
        let Some(round_wall) = shape.face_cylinder(face)? else {
            return Ok(None);
        };
        if _dot(&round_wall.1, axis).abs() < 0.999 {
            return Ok(None);
        }
        let (radius, direction, location, length) = round_wall;
        let mut flat: BTreeSet<i64> = BTreeSet::new();
        for edge in face_edges.get(&wall_number).map(|v| v.as_slice()).unwrap_or(&[]) {
            for other in edges[*edge].numbers.iter().flatten() {
                if *other != wall_number
                    && walls.contains(other)
                    && shape.face_plane(face_index(*other, count)?)?.is_some()
                    && shape.vertical_line(*edge, axis)?
                {
                    flat.insert(*other);
                }
            }
        }
        if flat.len() != 2 {
            return Ok(None); // Not a corner between two flat walls (a slot end, a round pocket).
        }
        let (point, normal) = shape.face_surface_normal(face)?;
        if !inside_fillet(&location, &direction, &point, &normal) {
            return Ok(None); // The cylinder axis is in the material: a convex round, not an inside fillet.
        }
        Ok(Some(json!({"face_id": wall_number, "radius_mm": num_f(py_round(radius, 4)),
                       "length_mm": num_f(py_round(length, 4)), "walls": flat.iter().collect::<Vec<_>>()})))
    };

    let mut features: Vec<(String, BTreeSet<i64>, Vec3)> = Vec::new();
    for pocket in pockets {
        let empty = json!({});
        let mut walls = BTreeSet::new();
        for face in as_list(get(or(get(pocket, "boundary_check"), &empty), "wall_face_ids")) {
            let text = py_str(face);
            let stripped = lstrip_f(&text);
            if isdigit(stripped) {
                walls.insert(stripped.parse::<i64>().map_err(|e| ScError::value_error(e.to_string()))?);
            }
        }
        let default = json!(">Z");
        let selector = py_str(or(or(get(pocket, "face_selector"), get(pocket, "side")), &default));
        let axis = axes(&selector).unwrap_or([0.0, 0.0, 1.0]);
        if truthy(get(pocket, "id")) {
            features.push((py_str(get(pocket, "id")), walls, axis));
        }
    }
    let mut outline_record = Value::Null;
    if let Some(outline) = outline.filter(|o| truthy(o)) {
        let region = py_int_of(or(get(outline, "region_face"), &json!(0)))?;
        if 0 < region && (region as usize) <= count {
            let default = json!(">Z");
            let axis = axes(&py_str(or(get(outline, "axis"), &default))).unwrap_or([0.0, 0.0, 1.0]);
            features.push((py_str(get(outline, "id")), shape.outline_walls(region as usize, &axis)?, axis));
            let [xmin, ymin, zmin, xmax, ymax, zmax] = shape.bbox()?;
            let depth = _dot(&[xmax - xmin, ymax - ymin, zmax - zmin], &[axis[0].abs(), axis[1].abs(), axis[2].abs()]);
            outline_record = json!({"id": py_str(get(outline, "id")), "width": get(outline, "width"),
                                    "length": get(outline, "length"), "depth": num_f(py_round(depth.abs(), 4))});
        }
    }
    let mut found = JsonMap::new();
    for (feature_id, walls, axis) in &features {
        let mut items: Vec<Value> = Vec::new();
        for (index, edge) in edges.iter().enumerate() {
            if !edge.numbers.iter().all(|item| item.map_or(false, |n| walls.contains(&n))) || !shape.vertical_line(index, axis)? {
                continue;
            }
            let (first, second) = (shape.ancestor_plane(index, 0)?, shape.ancestor_plane(index, 1)?);
            let (first, second) = match (&first, &second) {
                (Some(a), Some(b)) => (a, b),
                _ => continue,
            };
            let (middle, start, end) = shape.edge_curve(index)?;
            let towards: Vec<f64> = second.1.iter().zip(&middle).map(|(c, p)| c - p).collect();
            // Concave material corner: the second wall lies on the side that the first wall faces.
            if _dot(&first.0, &towards) > 1e-6 {
                // The turn between the two walls: 90 for a square corner, a few degrees at a joint of a faceted arc.
                let cosine = py_max2(-1.0, py_min2(1.0, _dot(&first.0, &second.0)));
                let turn = cosine.acos().to_degrees();
                let mut edge_walls: Vec<i64> = edge.numbers.iter().flatten().copied().collect();
                edge_walls.sort_unstable();
                edge_walls.dedup();
                items.push(json!({"edge_id": edge.id, "length_mm": num_f(py_round(end - start, 4)),
                                  "turn_deg": num_f(py_round(turn, 4)), "walls": edge_walls}));
            }
        }
        for number in walls {
            if let Some(item) = fillet(*number, walls, axis)? {
                items.push(item);
            }
        }
        if !items.is_empty() {
            found.insert(feature_id.clone(), Value::Array(items));
        }
    }
    // Also detect open-cavity / level-rough concave vertical edges (and mark trihedral inside corners,
    // e.g. gusset-to-wall-to-base on PT-008673) that closed-pocket and outer-outline scanning miss.
    // On a 3-axis mill with a flat-bottom end mill, only vertical wall-to-wall edges parallel to the
    // spindle approach axis (Z) receive the end-mill corner radius; horizontal floor/ceiling edges
    // (X/Y) and floor edges of already-detected pockets are cut sharp by the flat bottom of the tool.
    let mut covered_edges: HashSet<i64> = HashSet::new();
    for items in found.values() {
        for item in as_list(items) {
            if let Some(eid) = get(item, "edge_id").as_i64() {
                covered_edges.insert(eid);
            }
        }
    }
    let pocket_floor_faces = pocket_floor_faces_from_pockets(pockets);
    let cardinal_axes: [(&str, Vec3); 3] = [
        ("x", [1.0, 0.0, 0.0]),
        ("y", [0.0, 1.0, 0.0]),
        ("z", [0.0, 0.0, 1.0]),
    ];
    let mut concave_edges: Vec<(i64, usize, i64, i64, f64, f64)> = Vec::new();
    let mut concave_pairs: HashSet<(i64, i64)> = HashSet::new();
    for (index, edge) in edges.iter().enumerate() {
        let (Some(n0), Some(n1)) = (edge.numbers.first().copied().flatten(), edge.numbers.get(1).copied().flatten()) else {
            continue;
        };
        if n0 == n1 {
            continue;
        }
        let mut matched_axis: Option<usize> = None;
        for (ax_idx, (_, ax_vec)) in cardinal_axes.iter().enumerate() {
            if shape.vertical_line(index, ax_vec)? {
                matched_axis = Some(ax_idx);
                break;
            }
        }
        let Some(ax_idx) = matched_axis else {
            continue;
        };
        let (Some(first), Some(second)) = (shape.ancestor_plane(index, 0)?, shape.ancestor_plane(index, 1)?) else {
            continue;
        };
        let (middle, start, end) = shape.edge_curve(index)?;
        let length_mm = (end - start).abs();
        if length_mm < 1.0 {
            continue;
        }
        let towards: Vec<f64> = second.1.iter().zip(&middle).map(|(c, p)| c - p).collect();
        if _dot(&first.0, &towards) <= 1e-6 {
            continue;
        }
        let cosine = py_max2(-1.0, py_min2(1.0, _dot(&first.0, &second.0)));
        let turn = cosine.acos().to_degrees();
        if turn < 5.0 {
            continue;
        }
        let pair = if n0 < n1 { (n0, n1) } else { (n1, n0) };
        concave_pairs.insert(pair);
        concave_edges.push((edge.id, ax_idx, pair.0, pair.1, length_mm, turn));
    }
    // A concave edge (a, b) participates in a trihedral inside corner if there exists a third planar
    // face c that forms concave planar-planar edges with BOTH a and b.
    let mut adj: IndexMap<i64, BTreeSet<i64>> = IndexMap::new();
    for &(a, b) in &concave_pairs {
        adj.entry(a).or_default().insert(b);
        adj.entry(b).or_default().insert(a);
    }
    let mut open_corners: Vec<Value> = Vec::new();
    for (edge_id, ax_idx, a, b, length_mm, turn) in concave_edges {
        if covered_edges.contains(&edge_id) {
            continue;
        }
        let is_trihedral = adj
            .get(&a)
            .zip(adj.get(&b))
            .is_some_and(|(na, nb)| na.iter().any(|c| *c != a && *c != b && nb.contains(c)));
        // Record vertical (Z) concave wall-to-wall edges (marking trihedral inside corners for
        // reporting), while excluding horizontal floor/ceiling edges (X/Y) and edges bordering a
        // known pocket floor face: a flat-bottom 3-axis end mill cuts floor-to-wall junctions sharp
        // and only leaves a corner radius on vertical wall-to-wall edges (Issue #2314 / PT-010816).
        if ax_idx == 2
            && !pocket_floor_faces.contains(&a)
            && !pocket_floor_faces.contains(&b)
        {
            open_corners.push(json!({
                "edge_id": edge_id,
                "axis": cardinal_axes[ax_idx].0,
                "walls": [a, b],
                "length_mm": num_f(py_round(length_mm, 4)),
                "turn_deg": num_f(py_round(turn, 4)),
                "trihedral": is_trihedral,
            }));
        }
    }
    Ok(json!({"pockets": found, "outline": outline_record, "open_corners": open_corners}))
}

// py: backend/app/services/milling_corners.py::inside_corners @ 13db77cc0472
pub fn inside_corners(contents: &[u8], pockets: &[Value], outline: Option<&Value>) -> ScResult<Value> {
    Ok(get(&corner_features(contents, pockets, outline)?, "pockets").clone())
}

// py: backend/app/services/milling_corners.py::_concave_outline @ d9ad5b26a0f3
pub fn _concave_outline(points: &Value) -> ScResult<bool> {
    let mut found: Vec<(Value, Value)> = Vec::new();
    for point in as_list(points) {
        if let Value::Array(items) = point {
            if items.len() == 2 {
                found.push((items[0].clone(), items[1].clone()));
            }
        }
    }
    if found.len() > 1 && py_eq(&found[0].0, &found[found.len() - 1].0) && py_eq(&found[0].1, &found[found.len() - 1].1)
    {
        found.pop();
    }
    if found.len() < 4 {
        return Ok(false);
    }
    let mut pts: Vec<(f64, f64)> = Vec::with_capacity(found.len());
    for (x, y) in &found {
        pts.push((py_float(x)?, py_float(y)?));
    }
    let n = pts.len();
    let mut area = 0.0;
    for i in 0..n {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        area += a.0 * b.1 - b.0 * a.1;
    }
    if area.abs() <= 1e-9 {
        return Ok(false);
    }
    for i in 0..n {
        let before = pts[(i + n - 1) % n];
        let point = pts[i];
        let after = pts[(i + 1) % n];
        let cross = (point.0 - before.0) * (after.1 - point.1) - (point.1 - before.1) * (after.0 - point.0);
        if cross * area < -1e-9 {
            return Ok(true);
        }
    }
    Ok(false)
}

// py: backend/app/services/milling_corners.py::outline_feature @ 3c925a8d76f4
pub fn outline_feature(features: &Value) -> ScResult<Option<Value>> {
    for feature in items_if_list(get(features, "profiles")) {
        if !is_dict(feature) || !is_dict(get(feature, "profile")) {
            continue;
        }
        let points = get(get(feature, "profile"), "points");
        if !is_list(points) || as_list(points).len() < 3 {
            continue;
        }
        let empty = json!("");
        let region_text = py_str(or(get(feature, "source_region_id"), &empty));
        let region = lstrip_f(&region_text).to_string();
        let side = get(feature, "side");
        if !_concave_outline(points)? || !isdigit(&region) || !(side == &json!("+Z") || side == &json!("-Z")) {
            return Ok(None);
        }
        let default = json!("outer-profile");
        return Ok(Some(json!({
            "id": py_str(or(or(get(feature, "id"), get(feature, "source_region_id")), &default)),
            "region_face": region.parse::<i64>().map_err(|e| ScError::value_error(e.to_string()))?,
            "axis": if side == &json!("+Z") { ">Z" } else { "<Z" },
            "width": get(feature, "width"), "length": get(feature, "length"),
        })));
    }
    Ok(None)
}

fn edm_measures_of(sorter: &Value) -> &[Value] {
    let block = if is_dict(get(sorter, "edm_features")) {
        get(sorter, "edm_features")
    } else if is_dict(get(sorter, "classification")) {
        get(get(sorter, "classification"), "edm_features")
    } else {
        &NONE
    };
    items_if_list(get(block, "measures"))
}

/// Whether `step_sorter` recorded any open sharp cavity measure
/// (`closed == false && min_corner_radius_mm == 0.0`) for `node_id`.
///
/// Parts with `pockets = []` and no concave outer profile can still have open-cavity concave
/// corners that `corner_features` extracts into `open_corners` (Issue #2314).
pub fn has_open_sharp_cavity_measures(geometry: &Value, node_id: &str) -> bool {
    if truthy(&relief_facts(geometry)) {
        return false;
    }
    let empty = json!({});
    let sorter = step_sorter_for_node(or(geometry, &empty), node_id);
    edm_measures_of(&sorter).iter().any(|m| {
        is_dict(m)
            && !truthy(get(m, "closed"))
            && get(m, "min_corner_radius_mm").as_f64() == Some(0.0)
    })
}

// py: backend/app/services/milling_corners.py::check_inputs @ a5a0de086de7
pub fn check_inputs(geometry: &Value, node_id: &str) -> ScResult<(Vec<Value>, Option<Value>, Value)> {
    if truthy(&relief_facts(geometry)) {
        // A designer relief plate is the plate as its end mill makes it (#1066): nothing to accept.
        return Ok((vec![], None, Value::Null));
    }
    let empty = json!({});
    let record = match current_part_analysis(or(geometry, &empty), node_id)? {
        Some(record) if truthy(&record) => record,
        _ => return Ok((vec![], None, Value::Null)),
    };
    let analysis = or(get(&record, "analysis"), &empty).clone();
    let pockets: Vec<Value> = items_if_list(get(&analysis, "pockets")).iter().filter(|item| is_dict(item)).cloned().collect();
    Ok((pockets, outline_feature(&analysis)?, get(&record, "analysis_sha256").clone()))
}

/// Extended [`check_inputs`] that also reports whether `step_sorter` has open sharp cavity
/// measures (`closed == false && min_corner_radius_mm == 0.0`), so parts with `pockets = []`
/// and no concave outline still trigger B-rep `open_corners` extraction (Issue #2314).
pub fn check_inputs_with_open_corners(
    geometry: &Value,
    node_id: &str,
) -> ScResult<(Vec<Value>, Option<Value>, Value, bool)> {
    let (pockets, outline, analysis_sha) = check_inputs(geometry, node_id)?;
    if !truthy(&analysis_sha) {
        return Ok((pockets, outline, analysis_sha, false));
    }
    let has_open = has_open_sharp_cavity_measures(geometry, node_id);
    Ok((pockets, outline, analysis_sha, has_open))
}

/// Whether `node_id` has corner-check work (closed pockets, concave outer profile, or open sharp
/// cavity measures) bound to a current `machining_part_analysis` record.
pub fn has_corner_check_work(geometry: &Value, node_id: &str) -> ScResult<bool> {
    let (pockets, outline, _, has_open) = check_inputs_with_open_corners(geometry, node_id)?;
    Ok(!pockets.is_empty() || outline.as_ref().is_some_and(truthy) || has_open)
}

// py: backend/app/services/milling_corners.py::small_cutter_refused @ ddc108f48325
pub fn small_cutter_refused(cutter: &Value, depth: f64, iso: Option<&str>) -> ScResult<bool> {
    let diameter = fnum(get(cutter, "diameter_mm"))?;
    if !(0.0 < diameter && diameter <= SMALL_CUTTER_MM + 1e-9) {
        return Ok(false);
    }
    let ratio = if iso == Some("N") { SOFT_SMALL_CUTTER_DEPTH_RATIO } else { SMALL_CUTTER_DEPTH_RATIO };
    Ok(depth > ratio * diameter + 1e-6)
}

// py: backend/app/services/milling_corners.py::material_iso @ d53494bbe2c3
pub fn material_iso(config: &Value) -> Option<String> {
    let empty = json!({});
    let cfg = or(config, &empty);
    let family = get(cfg, "material_family");
    if truthy(family) {
        if let Some(group) = catalogue_tool_group(family) {
            if !group.is_empty() {
                return Some(group);
            }
        }
    }
    let token = ["material_family", "material_grade"]
        .iter()
        .filter(|key| truthy(get(cfg, key)))
        .map(|key| {
            let empty_s = json!("");
            py_str(or(get(cfg, key), &empty_s)).trim().to_lowercase().replace('-', "_").replace(' ', "_")
        })
        .collect::<Vec<_>>()
        .join(" ");
    if token.is_empty() {
        return None;
    }
    let has = |words: &[&str]| words.iter().any(|word| token.contains(word));
    if has(&["stainless", "ss304", "ss316", "304", "316", "17_4", "duplex"]) {
        return Some("M".into());
    }
    if has(&["hardened", "h13", "d2", "o1"]) {
        return Some("H".into());
    }
    if has(&["titanium", "ti6al4v", "inconel", "nickel", "superalloy", "monel", "hastelloy"]) {
        return Some("S".into());
    }
    if has(&["cast_iron", "ductile_iron", "grey_iron", "gray_iron"]) {
        return Some("K".into());
    }
    if has(&["steel", "en24", "en19", "en8", "4140", "4340", "1018", "1045", "a36", "c45", "s355", "ms"]) {
        return Some("P".into());
    }
    if has(&[
        "aluminum", "aluminium", "6061", "7075", "brass", "copper", "bronze", "magnesium", "plastic", "pom", "acetal",
        "delrin", "nylon", "ptfe", "uhmw", "peek", "abs", "hdpe",
    ]) {
        return Some("N".into());
    }
    None
}

/// The local reach callable of `machining_math_review.pocket_reach`.
pub type LocalReach = Box<dyn Fn(&Value) -> ScResult<f64>>;

// py: backend/app/services/milling_corners.py::pocket_reach_for_part @ dfaaa1ed88c1
pub fn pocket_reach_for_part(
    feature: &Value,
    part: Option<&Value>,
    planes: Option<Vec<Value>>,
    dims: Option<Value>,
    faces: Option<Vec<Value>>,
) -> ScResult<Option<LocalReach>> {
    if !is_dict(feature) {
        return Ok(None);
    }
    let (mut planes, mut dims, mut faces) = (planes, dims, faces);
    if let Some(part) = part {
        if faces.is_none() {
            faces = Some(items_if_list(get(part, "faces")).to_vec());
        }
        if dims.is_none() && is_dict(get(part, "bounding_box")) {
            dims = crate::machining_plan::_bbox_dims(get(part, "bounding_box"));
        }
        if planes.is_none() && faces.as_ref().is_some_and(|f| !f.is_empty()) {
            let found: Vec<Value> =
                crate::milling_setup_plan::_planes(faces.as_deref().unwrap_or(&[])).into_iter().cloned().collect();
            planes = Some(found);
        }
    }
    let has_planes = planes.as_ref().is_some_and(|p| !p.is_empty());
    let has_faces = faces.as_ref().is_some_and(|f| !f.is_empty());
    let dims = match dims {
        Some(d) if truthy(&d) => d,
        _ => return Ok(None),
    };
    if !has_planes && !has_faces {
        return Ok(None);
    }
    let mut params = as_dict(feature).cloned().unwrap_or_default();
    let p = Value::Object(params.clone());
    if get(&p, "reach_floor_depth").is_null() || !is_dict(get(&p, "reach_center")) || get(&p, "reach_radius").is_null() {
        let floor = get(&p, "floor_coordinate_mm").clone();
        let center = if is_dict(get(&p, "center")) { Some(get(&p, "center").clone()) } else { None };
        let (length, width) = (fnum(get(&p, "length"))?, fnum(get(&p, "width"))?);
        let center = match center {
            Some(c) if !floor.is_null() && length > 0.0 && width > 0.0 => c,
            _ => return Ok(None),
        };
        let default = json!(">Z");
        let selector = py_str(or(or(get(&p, "face_selector"), get(&p, "side")), &default))
            .replace('+', ">")
            .replace('-', "<");
        let found: ScResult<(String, String, String, f64)> =
            crate::milling_setup_frame::face_axes(&selector).map(|(u, v, a, sign)| (u, v, a, sign as f64));
        let (u, v, axis, sign) = match found {
            Ok(found) => found,
            Err(error) if error.is_value_error() => return Ok(None),
            Err(error) => return Err(error),
        };
        let (cu, cv) = (get(&center, &u), get(&center, &v));
        if cu.is_null() || cv.is_null() {
            return Ok(None);
        }
        let top_value = get(&p, "reach_top_mm");
        let top = if is_number_not_bool(top_value) {
            py_float(top_value)?
        } else if sign > 0.0 {
            py_float(get(&dims, &format!("{axis}_max")))?
        } else {
            py_float(get(&dims, &format!("{axis}_min")))?
        };
        params.insert("face_selector".into(), json!(selector));
        params.insert("reach_floor_depth".into(), num_f(py_round((top - py_float(&floor)?).abs(), 4)));
        let mut centre = JsonMap::new();
        centre.insert(u.clone(), num_f(py_float(cu)?));
        centre.insert(v.clone(), num_f(py_float(cv)?));
        params.insert("reach_center".into(), Value::Object(centre));
        params.insert("reach_radius".into(), num_f(py_round(py_hypot(length, width) / 2.0, 4)));
    }
    let params = Value::Object(params);
    // `pocket_reach` borrows its inputs: the callable owns them and asks `pocket_reach` at each call.
    let planes = planes.unwrap_or_default();
    {
        let refs: Vec<&Value> = planes.iter().collect();
        if crate::machining_math_review::pocket_reach(&params, Some(&refs), Some(&dims), faces.as_deref()).is_none() {
            return Ok(None);
        }
    }
    let found: LocalReach = Box::new(move |cutter: &Value| -> ScResult<f64> {
        let refs: Vec<&Value> = planes.iter().collect();
        let found = match crate::machining_math_review::pocket_reach(&params, Some(&refs), Some(&dims), faces.as_deref()) {
            Some(reach) => reach(cutter),
            None => Ok(0.0),
        };
        found
    });
    Ok(Some(found))
}

// py: backend/app/services/milling_corners.py::_required_reach @ 008dbfc61ca2
pub fn _required_reach(cutter: &Value, depth: f64, reach: Reach) -> ScResult<f64> {
    let local = match reach {
        Reach::Local(f) => f(cutter)?,
        Reach::Depth(x) => x,
        Reach::No => 0.0,
    };
    Ok(py_max2(local, depth))
}

// py: backend/app/services/milling_corners.py::_fitting_end_mills @ 31b29e1aeeff
pub fn _fitting_end_mills(pocket: &Value, cutters: &[Value], iso: Option<&str>, reach: Reach) -> ScResult<Vec<Value>> {
    let sizes = [fnum(get(pocket, "width"))?, fnum(get(pocket, "length"))?];
    let depth = fnum(get(pocket, "depth"))?;
    let narrow = py_min2(sizes[0], sizes[1]);
    if narrow <= 0.0 {
        return Ok(vec![]);
    }
    let mut result = Vec::new();
    for cutter in cutters {
        if get(cutter, "category") != &json!("end_mill") {
            continue;
        }
        let diameter = fnum(get(cutter, "diameter_mm"))?;
        if !(0.0 < diameter && diameter < CUTTER_SHARE * narrow - 1e-6) {
            continue;
        }
        let needed = _required_reach(cutter, depth, reach)?;
        let has_lengths = cutter_flute_mm(cutter).is_some() || cutter_reach_mm(cutter).is_some();
        if has_lengths {
            if depth > 0.0 && wall_reach(cutter) + tolerance_mm() < depth {
                continue;
            }
            let reach_mm = match cutter_reach_mm(cutter) {
                Some(x) if x != 0.0 => x,
                _ => 0.0,
            };
            if needed > 0.0 && reach_mm + tolerance_mm() < needed {
                continue;
            }
        }
        if small_cutter_refused(cutter, needed, iso)? {
            continue;
        }
        result.push(cutter.clone());
    }
    Ok(result)
}

// py: backend/app/services/milling_corners.py::outline_cut_depth @ b47a42042d8a
pub fn outline_cut_depth(depth: f64, cutters: Option<&[Value]>) -> f64 {
    two_sided_depth(depth, cutters, None, profile_overlap_mm())
}

// py: backend/app/services/milling_corners.py::pocket_cut_depth @ ab4e0e03202a
pub fn pocket_cut_depth(pocket: &Value, cutters: Option<&[Value]>) -> ScResult<f64> {
    let depth = fnum(get(pocket, "depth"))?;
    let sizes = [fnum(get(pocket, "width"))?, fnum(get(pocket, "length"))?];
    let narrow = py_min2(sizes[0], sizes[1]);
    if !truthy(get(pocket, "through")) || narrow <= 0.0 {
        return Ok(depth);
    }
    Ok(two_sided_depth(depth, cutters, pocket_width(Some(narrow)), two_sided_overlap_mm()))
}

// py: backend/app/services/milling_corners.py::step_cutter @ 6a4b8c6d8119
pub fn step_cutter(feature: &Value, cutters: &[Value], outline: bool, reach: Reach) -> ScResult<Option<Value>> {
    let depth = fnum(get(feature, "depth"))?;
    let sizes = [fnum(get(feature, "width"))?, fnum(get(feature, "length"))?];
    let low = py_min2(sizes[0], sizes[1]);
    let narrow = if outline || low <= 0.0 { None } else { Some(low) };
    let mut reaching = Vec::new();
    for cutter in cutters {
        if get(cutter, "category") != &json!("end_mill") {
            continue;
        }
        let needed = match reach {
            Reach::Local(f) => Some(f(cutter)?),
            Reach::Depth(x) => Some(x),
            Reach::No => None,
        };
        if narrow.is_some() {
            if pocket_fits(cutter, narrow, depth, needed) {
                reaching.push(cutter.clone());
            }
        } else if fits(cutter, depth, needed) {
            reaching.push(cutter.clone());
        }
    }
    largest(&reaching)
}

// py: backend/app/services/milling_corners.py::corner_radius @ 220af0b179fe
pub fn corner_radius(items: &[Value]) -> ScResult<f64> {
    let mut radii = Vec::new();
    for item in items.iter().filter(|item| is_dict(item)) {
        radii.push(if as_dict(item).unwrap().contains_key("edge_id") { 0.0 } else { fnum(get(item, "radius_mm"))? });
    }
    Ok(if radii.is_empty() { 0.0 } else { radii.iter().copied().fold(radii[0], py_min2) })
}

// py: backend/app/services/milling_corners.py::clean_radius @ fbf6cdf8dd60
pub fn clean_radius(items: &[Value], covered: &HashSet<i64>, sharp_edges: bool) -> ScResult<f64> {
    let mut radii = Vec::new();
    for item in items {
        if let Some(map) = as_dict(item) {
            if map.contains_key("face_id") && !covered.contains(&py_int_of(&map["face_id"])?) {
                radii.push(fnum(get(item, "radius_mm"))?);
            }
        }
    }
    if sharp_edges && items.iter().any(|item| as_dict(item).is_some_and(|m| m.contains_key("edge_id"))) {
        radii.push(0.0);
    }
    Ok(if radii.is_empty() { f64::INFINITY } else { radii.iter().copied().fold(radii[0], py_min2) })
}

// py: backend/app/services/milling_corners.py::roughing_cutter @ 309e3595d76f
pub fn roughing_cutter(
    pocket: &Value,
    cutters: &[Value],
    iso: Option<&str>,
    cap: Option<f64>,
    reach: Reach,
) -> ScResult<Option<Value>> {
    let mut fitting = Vec::new();
    for cutter in _fitting_end_mills(pocket, cutters, iso, reach)? {
        if cap.map_or(true, |cap| diameter(&cutter).map_or(false, |d| d <= cap + 1e-6)) {
            if cap.is_some() {
                diameter(&cutter)?;
            }
            fitting.push(cutter);
        }
    }
    let owned: Vec<Value> = fitting.iter().filter(|c| !is_catalogue(c)).cloned().collect();
    largest(if owned.is_empty() { &fitting } else { &owned })
}

// py: backend/app/services/milling_corners.py::pocket_cutter @ c707b75d22c8
pub fn pocket_cutter(
    pocket: &Value,
    cutters: &[Value],
    corner: f64,
    iso: Option<&str>,
    cap: Option<f64>,
    reach: Reach,
) -> ScResult<Option<Value>> {
    let rough = match roughing_cutter(pocket, cutters, iso, cap, reach)? {
        Some(rough) => rough,
        None => return Ok(None),
    };
    let rough_d = diameter(&rough)?;
    if rough_d / 2.0 <= corner + 1e-6 {
        return Ok(Some(rough));
    }
    let mut fitting = Vec::new();
    for cutter in _fitting_end_mills(pocket, cutters, iso, reach)? {
        if diameter(&cutter)? < rough_d - 1e-9 {
            fitting.push(cutter);
        }
    }
    if fitting.is_empty() {
        return Ok(Some(rough));
    }
    let mut exact = Vec::new();
    for cutter in &fitting {
        if diameter(cutter)? / 2.0 <= corner + 1e-6 {
            exact.push(cutter.clone());
        }
    }
    if !exact.is_empty() {
        let depth = match get(pocket, "depth") {
            v if truthy(v) => py_float(v)?,
            _ => 1.0,
        };
        return Ok(best_cutter(&exact, get(&exact[0], "selected_material"), depth)?);
    }
    // No cutter makes the corner as drawn: the smallest practical owned cutter (> SMALL_CUTTER_MM when a larger
    // practical cutter fits, #2231); no catalogue purchase for an unmakeable corner unless D2O owns no fitting cutter.
    let owned: Vec<Value> = fitting.iter().filter(|c| !is_catalogue(c)).cloned().collect();
    if !owned.is_empty() || !is_catalogue(&rough) {
        let mut practical = Vec::new();
        for cutter in &owned {
            if diameter(cutter)? > SMALL_CUTTER_MM + 1e-9 {
                practical.push(cutter.clone());
            }
        }
        if !practical.is_empty() {
            return smallest(&practical);
        }
        if rough_d > SMALL_CUTTER_MM + 1e-9 {
            return Ok(Some(rough));
        }
        return Ok(smallest(&owned)?.or(Some(rough)));
    }
    let mut practical = Vec::new();
    for cutter in &fitting {
        if diameter(cutter)? > SMALL_CUTTER_MM + 1e-9 {
            practical.push(cutter.clone());
        }
    }
    smallest(if practical.is_empty() { &fitting } else { &practical })
}

// py: backend/app/services/milling_corners.py::corner_record @ 99ecf2972e65
pub fn corner_record(geometry: &Value, node_id: &str, current_only: bool) -> ScResult<Option<Value>> {
    let empty = json!({});
    let geometry = or(geometry, &empty);
    let record = get(or(get(geometry, FIELD), &empty), &part_key(geometry, node_id)).clone();
    let version_ok = match get(&record, "version") {
        Value::String(version) => {
            if current_only {
                version == VERSION
            } else {
                READABLE_VERSIONS.contains(&version.as_str())
            }
        }
        _ => false,
    };
    if !(is_dict(&record) && version_ok && py_eq(get(&record, "source_step_sha256"), get(geometry, "step_sha256"))) {
        return Ok(None);
    }
    let analysis = current_part_analysis(geometry, node_id)?;
    let analysis = match analysis {
        Some(a) if truthy(&a) && py_eq(get(&record, "analysis_sha256"), get(&a, "analysis_sha256")) => a,
        _ => return Ok(None),
    };
    if current_only {
        Ok(Some(record))
    } else {
        Ok(Some(with_milled_edm_corners(&record, geometry, node_id, Some(&analysis))?))
    }
}

// py: backend/app/services/milling_corners.py::with_milled_edm_corners @ 60cd0dc32748
pub fn with_milled_edm_corners(record: &Value, geometry: &Value, node_id: &str, analysis: Option<&Value>) -> ScResult<Value> {
    let empty = json!({});
    let sorter = step_sorter_for_node(geometry, node_id);
    let sorter = or(&sorter, &empty).clone();
    let corner_kinds = edm_corner_kinds();
    let slot_kinds = edm_slot_kinds();
    let mut features = Vec::new();
    for item in part_edm_features(&sorter) {
        let kind = py_str(get(&item, "kind"));
        if truthy(get(&item, "milling_option"))
            && truthy(get(&item, "edge_ids"))
            && !(get(&item, "kind").is_string() && (corner_kinds.contains(&kind) || slot_kinds.contains(&kind)))
            && fnum(get(&item, "min_corner_radius_mm"))? == 0.0
        {
            features.push(item);
        }
    }
    if features.is_empty() || classifier_routes(or(get(&sorter, "classification"), &empty))?.is_none() {
        return Ok(record.clone());
    }
    let handed: HashSet<String> =
        route_edm_features(geometry, node_id, None)?.iter().map(|item| py_str(get(item, "feature_id"))).collect();
    let analysis_value = analysis.cloned().unwrap_or(Value::Null);
    let pockets_of: Vec<Value> = items_if_list(get(or(get(or(&analysis_value, &empty), "analysis"), &empty), "pockets"))
        .iter()
        .filter(|item| is_dict(item))
        .cloned()
        .collect();
    let mut pockets: IndexMap<String, Vec<Value>> = as_dict(or(get(record, "pockets"), &empty))
        .map(|d| d.iter().map(|(k, v)| (k.clone(), as_list(v).to_vec())).collect())
        .unwrap_or_default();
    let mut added = false;
    for feature in &features {
        if handed.contains(&py_str(get(feature, "feature_id"))) {
            continue;
        }
        let faces: HashSet<String> = as_list(get(feature, "face_ids"))
            .iter()
            .filter(|face| is_int(face))
            .map(|face| format!("F{}", face.as_i64().unwrap_or(0) + 1))
            .collect();
        let pocket = pockets_of.iter().find(|item| {
            if faces.is_empty() {
                return false;
            }
            let walls: HashSet<String> = as_list(get(or(get(item, "boundary_check"), &empty), "wall_face_ids"))
                .iter()
                .map(|wall| {
                    let text = py_str(wall);
                    if text.starts_with('F') {
                        text
                    } else {
                        format!("F{text}")
                    }
                })
                .collect();
            faces.is_subset(&walls)
        });
        let pocket = match pocket {
            Some(p) if truthy(get(p, "id")) => p,
            _ => continue,
        };
        let key = py_str(get(pocket, "id"));
        let known: Vec<Value> = pockets
            .get(&key)
            .map(|items| items.iter().filter(|i| is_dict(i)).map(|i| get(i, "edge_id").clone()).collect())
            .unwrap_or_default();
        let depth = fnum(or(get(feature, "depth_mm"), get(pocket, "depth")))?;
        let new: Vec<Value> = as_list(get(feature, "edge_ids"))
            .iter()
            .filter(|edge| is_int(edge) && !known.iter().any(|k| py_eq(k, edge)))
            .map(|edge| json!({"edge_id": edge.as_i64().unwrap_or(0), "length_mm": num_f(py_round(depth, 4)),
                               "source": "edm_feature"}))
            .collect();
        if !new.is_empty() {
            let mut items = pockets.get(&key).cloned().unwrap_or_default();
            items.extend(new);
            pockets.insert(key, items);
            added = true;
        }
    }
    if !added {
        return Ok(record.clone());
    }
    let mut out = as_dict(record).cloned().unwrap_or_default();
    let mut map = JsonMap::new();
    for (k, v) in pockets {
        map.insert(k, Value::Array(v));
    }
    out.insert("pockets".into(), Value::Object(map));
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_corners.py::edm_covered_faces @ 143659acb56f
pub fn edm_covered_faces(geometry: &Value, node_id: &str) -> HashSet<i64> {
    let empty = json!({});
    let corner_kinds = edm_corner_kinds();
    let mut faces = HashSet::new();
    for feature in part_edm_features(&step_sorter_for_node(or(geometry, &empty), node_id)) {
        if get(&feature, "kind").is_string() && corner_kinds.contains(&py_str(get(&feature, "kind"))) {
            for face in as_list(get(&feature, "face_ids")) {
                if is_int(face) || matches!(face, Value::Bool(_)) {
                    faces.insert(py_int_of(face).unwrap_or(0) + 1);
                }
            }
        }
    }
    faces
}

// py: backend/app/services/milling_corners.py::_face_areas @ e2d1c2630fdc
pub fn _face_areas(geometry: &Value, node_id: &str) -> ScResult<IndexMap<i64, f64>> {
    let empty = json!({});
    let mut areas = IndexMap::new();
    // File-level faces are discarded by the part projection. Read only the current part record.
    let record = crate::machining_source_analysis::current_part_analysis(
        geometry,
        Some(node_id),
        None,
        None,
    )?;
    let analysis = get(record.as_deref().unwrap_or(&NONE), "analysis");
    for face in as_list(get(analysis, "faces")) {
        let face = or(face, &empty);
        let empty_s = json!("");
        let name = py_str(or(get(face, "id"), &empty_s));
        let area = get(face, "area");
        let rest: String = name.chars().skip(1).collect();
        if name.starts_with('F') && isdigit(&rest) && is_number(area) {
            areas.insert(rest.parse::<i64>().unwrap_or(0) - 1, py_float(area)?);
        }
    }
    Ok(areas)
}

// py: backend/app/services/milling_corners.py::_slot_faces @ 9efd9e8c9c59
pub fn _slot_faces(faces: &[i64], areas: &IndexMap<i64, f64>) -> Vec<i64> {
    if areas.is_empty() {
        return faces.to_vec();
    }
    let total = py_sum_f64(faces.iter().map(|face| *areas.get(face).unwrap_or(&0.0)), 0.0);
    faces
        .iter()
        .filter(|face| {
            let area = *areas.get(*face).unwrap_or(&0.0);
            area <= 10.0 * (total - area)
        })
        .copied()
        .collect()
}

// py: backend/app/services/milling_corners.py::slot_rows @ 80046d6540f8
pub fn slot_rows(geometry: &Value, node_id: &str, config: &Value) -> ScResult<Vec<Value>> {
    if edm_slots_chosen(config) {
        return Ok(vec![]);
    }
    let empty = json!({});
    let slot_kinds = edm_slot_kinds();
    let areas = _face_areas(geometry, node_id)?;
    let mat_family = get_str(config, "material_family");
    let mat_grade = get_str(config, "material_grade");
    let conductive = crate::milling_surface_finish::is_sinker_edm_conductive(mat_family, mat_grade);
    let sinker_disabled = get(config, "sinker_edm_available") == &Value::Bool(false)
        || (is_list(get(config, "_available_edm_methods"))
            && !as_list(get(config, "_available_edm_methods"))
                .iter()
                .any(|m| m.as_str() == Some("sinker_edm")));
    let mut handed_ids: HashSet<String> = HashSet::new();
    let mut handed_faces: HashSet<i64> = HashSet::new();
    if conductive && !sinker_disabled {
        for item in route_edm_features(geometry, node_id, Some(config))?
            .into_iter()
            .chain(items_if_list(get(config, "_edm_features")).iter().cloned())
            .chain(items_if_list(get(config, "_sinker_edm_handoff_features")).iter().cloned())
        {
            if get_str(&item, "method") == Some("sinker_edm") {
                let fid = py_str(get(&item, "feature_id"));
                if !fid.is_empty() {
                    handed_ids.insert(fid);
                }
                for f in as_list(get(&item, "face_ids")) {
                    if is_int(f) || f.is_boolean() {
                        handed_faces.insert(py_int_of(f).unwrap_or(0));
                    }
                }
            }
        }
    }
    let mut rows = Vec::new();
    for feature in part_edm_features(&step_sorter_for_node(or(geometry, &empty), node_id)) {
        let kind = get(&feature, "kind");
        if !(kind.is_string() && slot_kinds.contains(&py_str(kind))) {
            continue;
        }
        let ints: Vec<i64> =
            as_list(get(&feature, "face_ids")).iter().filter(|f| is_int(f) || f.is_boolean()).map(|f| py_int_of(f).unwrap_or(0)).collect();
        if conductive && !sinker_disabled && get_str(&feature, "method") == Some("sinker_edm") {
            let fid = py_str(get(&feature, "feature_id"));
            if (!fid.is_empty() && handed_ids.contains(&fid))
                || (!ints.is_empty() && ints.iter().all(|f| handed_faces.contains(f)))
            {
                continue;
            }
        }
        let limit = or(get(&feature, "binding_limit"), &empty).clone();
        let rule = get(&limit, "rule");
        if kind != &json!("narrow_gap") && rule.is_string() && ACCESS_ONLY_RULES.contains(&py_str(rule).as_str()) {
            // Skip `no_tool_access` only when a milling option exists or corners are already radiused;
            // do NOT silently drop an unmillable sharp cavity/rib slot (`min_corner_radius_mm == 0`
            // and `milling_option == null`, e.g. PT-008673).
            let has_milling_opt = truthy(get(&feature, "milling_option"));
            let radius = fnum(get(&feature, "min_corner_radius_mm")).unwrap_or(0.0);
            if has_milling_opt || radius > 1e-6 {
                continue;
            }
        }
        let reach = if rule == &json!("depth_beyond_reach") { get(&limit, "limit").clone() } else { Value::Null };
        let faces = _slot_faces(&ints, &areas);
        let source = or(get(&feature, "source"), get(&feature, "feature_id"));
        let mut base = JsonMap::new();
        base.insert("feature_id".into(), json!(format!("slot:{}", py_str(source))));
        base.insert("face_ids".into(), json!(faces));
        base.insert("method".into(), get(&feature, "method").clone());
        if kind == &json!("narrow_gap") {
            base.insert("kind".into(), json!(GAP_UNCUT_KIND));
            base.insert("made_radius_mm".into(), json!(0.0));
            let step = fnum(or(get(&limit, "limit"), get(&feature, "width_mm")))?;
            base.insert("step_radius_mm".into(), num_f(py_round(step, 4)));
        } else if is_number(&reach) && py_float(&reach)? > 0.0 {
            base.insert("kind".into(), json!(SLOT_DEPTH_KIND));
            base.insert("made_radius_mm".into(), num_f(py_round(py_float(&reach)?, 4)));
            base.insert("step_radius_mm".into(), num_f(py_round(fnum(get(&feature, "depth_mm"))?, 4)));
        } else {
            base.insert("kind".into(), json!(SLOT_UNCUT_KIND));
            base.insert("made_radius_mm".into(), json!(0.0));
            let step = fnum(or(get(&feature, "width_mm"), get(&feature, "depth_mm")))?;
            base.insert("step_radius_mm".into(), num_f(py_round(step, 4)));
        }
        rows.push(Value::Object(base));
    }
    Ok(rows)
}

/// Smallest practical end mill reaching `depth_mm` (used to size achievable inside-corner fillets
/// on open-cavity / level-rough corners). Prefers owned cutters over catalogue when practical.
fn smallest_reaching_corner_cutter(cutters: &[Value], depth_mm: f64, iso: Option<&str>) -> ScResult<Option<Value>> {
    let mut reaching = Vec::new();
    for cutter in cutters {
        if get(cutter, "category") != &json!("end_mill") {
            continue;
        }
        let d = fnum(get(cutter, "diameter_mm"))?;
        if d <= 0.0 || small_cutter_refused(cutter, depth_mm, iso)? {
            continue;
        }
        let reach = cutter_reach_mm(cutter)
            .or_else(|| cutter_flute_mm(cutter))
            .unwrap_or(0.0);
        if reach + tolerance_mm() >= depth_mm {
            reaching.push(cutter.clone());
        }
    }
    if reaching.is_empty() {
        return Ok(None);
    }
    let owned: Vec<Value> = reaching.iter().filter(|c| !is_catalogue(c)).cloned().collect();
    let pool = if !owned.is_empty() { &owned } else { &reaching };
    let practical: Vec<Value> = pool
        .iter()
        .filter(|c| diameter(c).map_or(false, |d| d > SMALL_CUTTER_MM + 1e-9))
        .cloned()
        .collect();
    smallest(if !practical.is_empty() { &practical } else { pool })
}

fn parse_face_number(value: &Value) -> Option<i64> {
    let text = py_str(value);
    let stripped = lstrip_f(&text);
    if isdigit(stripped) {
        stripped.parse::<i64>().ok().filter(|&n| n > 0)
    } else {
        None
    }
}

fn pocket_floor_faces_from_pockets(pockets: &[Value]) -> HashSet<i64> {
    let mut floors = HashSet::new();
    for pocket in pockets {
        if let Some(n) = parse_face_number(get(pocket, "source_region_id")) {
            floors.insert(n);
        }
    }
    floors
}

fn side_to_axis_sign(side: &str) -> Option<(&'static str, f64)> {
    match side {
        "+X" => Some(("x", 1.0)),
        "-X" => Some(("x", -1.0)),
        "+Y" => Some(("y", 1.0)),
        "-Y" => Some(("y", -1.0)),
        "+Z" => Some(("z", 1.0)),
        "-Z" => Some(("z", -1.0)),
        _ => None,
    }
}

fn selector_to_side(selector: &str) -> Option<&'static str> {
    match selector.trim() {
        ">X" | "+X" => Some("+X"),
        "<X" | "-X" => Some("-X"),
        ">Y" | "+Y" => Some("+Y"),
        "<Y" | "-Y" => Some("-Y"),
        ">Z" | "+Z" => Some("+Z"),
        "<Z" | "-Z" => Some("-Z"),
        _ => None,
    }
}

fn opposite_side(side: &str) -> Option<&'static str> {
    match side {
        "+X" => Some("-X"),
        "-X" => Some("+X"),
        "+Y" => Some("-Y"),
        "-Y" => Some("+Y"),
        "+Z" => Some("-Z"),
        "-Z" => Some("+Z"),
        _ => None,
    }
}

fn plane_unit_normal(face: &Value) -> Option<Vec3> {
    if let Some(side) = get_str(face, "outward_side") {
        if let Some((axis, sign)) = side_to_axis_sign(side) {
            return Some(match axis {
                "x" => [sign, 0.0, 0.0],
                "y" => [0.0, sign, 0.0],
                _ => [0.0, 0.0, sign],
            });
        }
    }
    let normal = get(face, "outward_normal");
    let (Some(x), Some(y), Some(z)) = (
        get(normal, "x").as_f64(),
        get(normal, "y").as_f64(),
        get(normal, "z").as_f64(),
    ) else {
        return None;
    };
    let len = (x * x + y * y + z * z).sqrt();
    if len > 1e-9 && len.is_finite() {
        Some([x / len, y / len, z / len])
    } else {
        None
    }
}

fn analysis_bucket_items<'a>(analysis: &'a Value, bucket: &str) -> Vec<&'a Value> {
    let mut out = Vec::new();
    for item in items_if_list(get(analysis, bucket)) {
        if is_dict(item) {
            out.push(item);
        }
    }
    if out.is_empty() {
        for item in items_if_list(get(get(analysis, "machining_features"), bucket)) {
            if is_dict(item) {
                out.push(item);
            }
        }
    }
    out
}

fn analysis_faces_slice(analysis: &Value) -> &[Value] {
    let direct = items_if_list(get(analysis, "faces"));
    if !direct.is_empty() {
        direct
    } else {
        items_if_list(get(get(analysis, "machining_features"), "faces"))
    }
}

fn pocket_and_slot_floor_faces_from_analysis(analysis: &Value) -> HashSet<i64> {
    let mut floors = HashSet::new();
    for bucket in ["pockets", "slots"] {
        for feat in analysis_bucket_items(analysis, bucket) {
            if let Some(n) = parse_face_number(get(feat, "source_region_id")) {
                floors.insert(n);
            }
        }
    }
    floors
}

fn pocket_face_sets_from_analysis(analysis: &Value) -> Vec<HashSet<i64>> {
    let empty = json!({});
    let mut sets = Vec::new();
    for bucket in ["pockets", "slots"] {
        for feat in analysis_bucket_items(analysis, bucket) {
            let mut fset: HashSet<i64> = HashSet::new();
            if let Some(n) = parse_face_number(get(feat, "source_region_id")) {
                fset.insert(n - 1);
            }
            for wall in as_list(get(or(get(feat, "boundary_check"), &empty), "wall_face_ids")) {
                if let Some(n) = parse_face_number(wall) {
                    fset.insert(n - 1);
                }
            }
            if !fset.is_empty() {
                sets.push(fset);
            }
        }
    }
    sets
}

/// Active orthogonal 3-axis setup sides for a part: primary `"+Z"` / `"-Z"` setups (Top / Bottom)
/// plus any side setup (`"+X"`, `"-X"`, `"+Y"`, `"-Y"`) that already machines a pocket, slot,
/// hole, planar step/level, or cylindrical groove on that side.
fn orthogonal_setup_sides(analysis: &Value) -> HashSet<String> {
    let mut sides: HashSet<String> = HashSet::new();
    sides.insert("+Z".into());
    sides.insert("-Z".into());
    for bucket in ["pockets", "slots", "planar_steps", "planar_levels"] {
        for feat in analysis_bucket_items(analysis, bucket) {
            for key in ["face_selector", "side", "outward_side"] {
                if let Some(raw) = get_str(feat, key) {
                    if let Some(side) = selector_to_side(raw) {
                        sides.insert(side.into());
                        if truthy(get(feat, "through")) {
                            if let Some(opp) = opposite_side(side) {
                                sides.insert(opp.into());
                            }
                        }
                    }
                }
            }
        }
    }
    for bucket in ["holes", "cylindrical_grooves"] {
        for feat in analysis_bucket_items(analysis, bucket) {
            for key in ["open_side", "face_selector", "side"] {
                if let Some(raw) = get_str(feat, key) {
                    if let Some(side) = selector_to_side(raw) {
                        sides.insert(side.into());
                    }
                }
            }
            if let Some((axis, sign)) = crate::milling_setup_plan::_cardinal_axis(get(feat, "axis")) {
                if axis == "x" || axis == "y" {
                    let pos = format!("{}{}", if sign > 0.0 { "+" } else { "-" }, axis.to_uppercase());
                    let neg = format!("{}{}", if sign > 0.0 { "-" } else { "+" }, axis.to_uppercase());
                    sides.insert(pos);
                    if truthy(get(feat, "through")) {
                        sides.insert(neg);
                    }
                }
            }
        }
    }
    sides
}

/// Returns `true` when `plane` is a cardinal planar face with zero overhanging planes covering
/// any sample point on its surface along its outward normal.
fn plane_unobstructed_from_outward_side(plane: &Value, planes: &[&Value]) -> ScResult<bool> {
    if planes.is_empty() || get_str(plane, "type") != Some("plane") {
        return Ok(false);
    }
    let Some(side) = get_str(plane, "outward_side") else {
        return Ok(false);
    };
    let Some((axis, sign)) = side_to_axis_sign(side) else {
        return Ok(false);
    };
    if get_str(plane, "axis") != Some(axis) || !is_dict(get(plane, "bbox")) {
        return Ok(false);
    }
    let Some(coordinate) = get(plane, "coordinate").as_f64().filter(|v| v.is_finite()) else {
        return Ok(false);
    };
    let samples = crate::milling_setup_plan::_floor_samples(plane)?;
    if samples.is_empty() {
        return Ok(false);
    }
    let plane_id = get_str(plane, "id");
    for other in planes {
        if std::ptr::eq(*other, plane) || (plane_id.is_some() && get_str(other, "id") == plane_id) {
            continue;
        }
        if get_str(other, "axis") != Some(axis) {
            continue;
        }
        let Some(other_coord) = get(other, "coordinate").as_f64().filter(|v| v.is_finite()) else {
            continue;
        };
        if (other_coord - coordinate) * sign <= crate::milling_setup_plan::POSITION_TOLERANCE_MM {
            continue;
        }
        for &(u, v) in &samples {
            // `_plane_covers` returns `Some(true)` inside outer loop & outside inner holes,
            // `Some(false)` outside bbox or inside a hole, and `None` when loops are absent but
            // `(u, v)` lies inside `other`'s bbox. Treating `!= Some(false)` as blocking is exact
            // for looped B-rep faces and conservative for bbox-only faces.
            if crate::milling_setup_plan::_plane_covers(other, u, v)? != Some(false) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Returns `true` when a non-trihedral concave edge between two orthogonal cardinal planar faces
/// (`face_a`, `face_b`) can be cut sharp (`R0 mm`) by an unobstructed orthogonal 3-axis setup in
/// `setup_sides` (flat bottom of the end mill on one face, side flutes on the perpendicular face).
fn edge_cut_sharp_by_orthogonal_setup(
    face_a: &Value,
    face_b: &Value,
    is_trihedral: bool,
    planes: &[&Value],
    setup_sides: &HashSet<String>,
) -> ScResult<bool> {
    if is_trihedral || planes.is_empty() {
        return Ok(false);
    }
    let (Some(na), Some(nb)) = (plane_unit_normal(face_a), plane_unit_normal(face_b)) else {
        return Ok(false);
    };
    if _dot(&na, &nb).abs() > 0.05 {
        return Ok(false);
    }
    for candidate in [face_a, face_b] {
        let Some(side) = get_str(candidate, "outward_side") else {
            continue;
        };
        if !setup_sides.contains(side) {
            continue;
        }
        if plane_unobstructed_from_outward_side(candidate, planes)? {
            return Ok(true);
        }
    }
    Ok(false)
}

fn open_corner_cut_sharp_by_orthogonal_setup(
    item: &Value,
    faces_by_num: &IndexMap<i64, &Value>,
    planes: &[&Value],
    setup_sides: &HashSet<String>,
) -> ScResult<bool> {
    if truthy(get(item, "trihedral")) || planes.is_empty() {
        return Ok(false);
    }
    let wall_nums: Vec<i64> = as_list(get(item, "walls"))
        .iter()
        .filter_map(Value::as_i64)
        .collect();
    if wall_nums.len() != 2 {
        return Ok(false);
    }
    let (Some(&face_a), Some(&face_b)) = (faces_by_num.get(&wall_nums[0]), faces_by_num.get(&wall_nums[1])) else {
        return Ok(false);
    };
    edge_cut_sharp_by_orthogonal_setup(face_a, face_b, false, planes, setup_sides)
}

fn open_measure_cut_sharp_by_orthogonal_setup(
    fids: &[i64],
    is_trihedral: bool,
    faces_by_num: &IndexMap<i64, &Value>,
    planes: &[&Value],
    setup_sides: &HashSet<String>,
) -> ScResult<bool> {
    if is_trihedral || planes.is_empty() || fids.is_empty() {
        return Ok(false);
    }
    let mut resolved: Vec<&Value> = Vec::with_capacity(fids.len());
    for &fid in fids {
        // `edm_features.measures.face_ids` are 0-based; `analysis.faces` ids are 1-based (`F{n}`).
        let Some(&face) = faces_by_num.get(&(fid + 1)) else {
            return Ok(false);
        };
        if get_str(face, "type") != Some("plane") {
            return Ok(false);
        }
        resolved.push(face);
    }
    let mut saw_corner_pair = false;
    for i in 0..resolved.len() {
        for j in (i + 1)..resolved.len() {
            let (Some(na), Some(nb)) = (plane_unit_normal(resolved[i]), plane_unit_normal(resolved[j])) else {
                return Ok(false);
            };
            if _dot(&na, &nb).abs() >= 0.95 {
                continue;
            }
            saw_corner_pair = true;
            if !edge_cut_sharp_by_orthogonal_setup(resolved[i], resolved[j], false, planes, setup_sides)? {
                return Ok(false);
            }
        }
    }
    Ok(saw_corner_pair)
}

fn shared_edge_axis_span(face_a: &Value, face_b: &Value, axis: &str) -> Option<(f64, f64)> {
    let min_key = format!("{axis}_min");
    let max_key = format!("{axis}_max");
    let (a0, a1) = (
        get(get(face_a, "bbox"), &min_key).as_f64()?,
        get(get(face_a, "bbox"), &max_key).as_f64()?,
    );
    let (b0, b1) = (
        get(get(face_b, "bbox"), &min_key).as_f64()?,
        get(get(face_b, "bbox"), &max_key).as_f64()?,
    );
    let lo = py_max2(py_min2(a0, a1), py_min2(b0, b1));
    let hi = py_min2(py_max2(a0, a1), py_max2(b0, b1));
    (hi > lo + 1e-6).then_some((lo, hi))
}

/// True axial cut depth along `floor_face`'s outward setup direction down to `floor_face`,
/// bounded below by the height of `wall_faces` rising above `floor_face` and accounting for
/// nearby higher local rims via `local_top_depth`.
fn face_axial_cut_depth_mm(
    floor_face: &Value,
    wall_faces: &[&Value],
    planes: &[&Value],
    dims: Option<&Value>,
    all_faces: &[Value],
) -> ScResult<Option<f64>> {
    let Some(side) = get_str(floor_face, "outward_side") else {
        return Ok(None);
    };
    let Some((axis, sign)) = side_to_axis_sign(side) else {
        return Ok(None);
    };
    let Some(floor_coord) = get(floor_face, "coordinate").as_f64().filter(|v| v.is_finite()) else {
        return Ok(None);
    };
    let far_key = if sign > 0.0 { format!("{axis}_max") } else { format!("{axis}_min") };
    let mut wall_rise = 0.0_f64;
    for wall in wall_faces {
        if let Some(far) = get(get(wall, "bbox"), &far_key).as_f64().filter(|v| v.is_finite()) {
            let rise = sign * (far - floor_coord);
            if rise > wall_rise {
                wall_rise = rise;
            }
        }
    }
    if wall_rise <= 0.05 {
        return Ok(None);
    }
    let mut depth = wall_rise;
    if let Some(dims) = dims.filter(|d| truthy(d)) {
        if let Some(top) = get(dims, &far_key).as_f64().filter(|v| v.is_finite()) {
            let floor_to_bbox_top = (top - floor_coord).abs();
            let selector = format!("{}{}", if sign > 0.0 { ">" } else { "<" }, axis.to_uppercase());
            if let Ok((first, second)) = crate::milling_setup_plan::_transverse(axis) {
                let fbox = get(floor_face, "bbox");
                let (u0, u1, v0, v1) = (
                    get(fbox, &format!("{first}_min")).as_f64(),
                    get(fbox, &format!("{first}_max")).as_f64(),
                    get(fbox, &format!("{second}_min")).as_f64(),
                    get(fbox, &format!("{second}_max")).as_f64(),
                );
                if let (Some(u0), Some(u1), Some(v0), Some(v1)) = (u0, u1, v0, v1) {
                    let mut center = JsonMap::new();
                    center.insert(first.into(), num_f(0.5 * (u0 + u1)));
                    center.insert(second.into(), num_f(0.5 * (v0 + v1)));
                    let radius = py_hypot(u1 - u0, v1 - v0) * 0.5 + 4.0;
                    if let Ok(Some(local_top)) = crate::milling_setup_plan::local_top_depth(
                        planes,
                        &selector,
                        dims,
                        &Value::Object(center),
                        radius,
                        Some(all_faces),
                    ) {
                        let local_floor_depth = py_max2(floor_to_bbox_top - local_top, 0.0);
                        depth = py_max2(depth, local_floor_depth);
                    }
                }
            }
        }
    }
    Ok(Some(py_round(depth, 4)))
}

/// True axial cut depth for an `open_corners` entry rather than blindly passing `edge.length_mm`
/// (which inflates long shallow side-step edges to Ø10 / R5 mm end mills).
fn open_corner_cut_depth_mm(
    item: &Value,
    faces_by_num: &IndexMap<i64, &Value>,
    planes: &[&Value],
    dims: Option<&Value>,
    all_faces: &[Value],
    setup_sides: &HashSet<String>,
    cutters: &[Value],
) -> ScResult<f64> {
    let length_mm = fnum(get(item, "length_mm")).unwrap_or(0.0);
    if let Some(explicit) = get(item, "axial_depth_mm").as_f64().filter(|&v| v.is_finite() && v > 0.0) {
        return Ok(explicit);
    }
    let mut best_depth = length_mm;
    let wall_nums: Vec<i64> = as_list(get(item, "walls"))
        .iter()
        .filter_map(Value::as_i64)
        .collect();
    if wall_nums.len() != 2 || planes.is_empty() {
        return Ok(best_depth);
    }
    let (Some(&face_a), Some(&face_b)) = (faces_by_num.get(&wall_nums[0]), faces_by_num.get(&wall_nums[1])) else {
        return Ok(best_depth);
    };
    let is_trihedral = truthy(get(item, "trihedral"));
    // 1. Non-trihedral vertical Z-edge open on both +Z and -Z can be milled two-sided (>Z + <Z).
    if !is_trihedral && get_str(item, "axis").map_or(true, |a| a.eq_ignore_ascii_case("z")) {
        if let Some((z0, z1)) = shared_edge_axis_span(face_a, face_b, "z") {
            if let Some(dims_v) = dims.filter(|d| truthy(d)) {
                if let (Some(part_zmin), Some(part_zmax)) = (
                    get(dims_v, "z_min").as_f64(),
                    get(dims_v, "z_max").as_f64(),
                ) {
                    if (z0 - part_zmin).abs() <= 0.5 && (z1 - part_zmax).abs() <= 0.5 {
                        let two_sided = two_sided_depth(length_mm, Some(cutters), None, two_sided_overlap_mm());
                        best_depth = py_min2(best_depth, two_sided);
                    }
                }
            }
        }
    }
    // 2. When one face is an unobstructed floor of an active orthogonal setup (e.g. a recessed +X
    //    flat pad on Setup 3 · +X side), the true plunge depth along that setup is the wall depth
    //    along that face's outward normal — NOT the lateral edge length along Z.
    for (floor_face, wall_face) in [(face_a, face_b), (face_b, face_a)] {
        let Some(side) = get_str(floor_face, "outward_side") else {
            continue;
        };
        if !setup_sides.contains(side) {
            continue;
        }
        if !plane_unobstructed_from_outward_side(floor_face, planes)? {
            continue;
        }
        if let Some(axial_depth) = face_axial_cut_depth_mm(floor_face, &[wall_face], planes, dims, all_faces)? {
            if axial_depth > 0.05 {
                best_depth = py_min2(best_depth, axial_depth);
            }
        }
    }
    Ok(best_depth)
}

fn measure_axial_depth_mm(
    m: &Value,
    fids: &[i64],
    raw_depth_mm: f64,
    faces_by_num: &IndexMap<i64, &Value>,
    planes: &[&Value],
    dims: Option<&Value>,
    all_faces: &[Value],
    setup_sides: &HashSet<String>,
    cutters: &[Value],
) -> ScResult<f64> {
    let mut best_depth = raw_depth_mm;
    if truthy(get(m, "through")) {
        let two_sided = two_sided_depth(raw_depth_mm, Some(cutters), None, two_sided_overlap_mm());
        best_depth = py_min2(best_depth, two_sided);
    }
    if planes.is_empty() || fids.is_empty() {
        return Ok(best_depth);
    }
    let resolved: Vec<&Value> = fids
        .iter()
        .filter_map(|&fid| faces_by_num.get(&(fid + 1)).copied())
        .collect();
    if resolved.len() < 2 {
        return Ok(best_depth);
    }
    for (idx, &floor_face) in resolved.iter().enumerate() {
        let Some(side) = get_str(floor_face, "outward_side") else {
            continue;
        };
        if !setup_sides.contains(side) {
            continue;
        }
        if !plane_unobstructed_from_outward_side(floor_face, planes)? {
            continue;
        }
        let others: Vec<&Value> = resolved
            .iter()
            .enumerate()
            .filter_map(|(j, &f)| (j != idx).then_some(f))
            .collect();
        if let Some(axial_depth) = face_axial_cut_depth_mm(floor_face, &others, planes, dims, all_faces)? {
            if axial_depth > 0.05 {
                best_depth = py_min2(best_depth, axial_depth);
            }
        }
    }
    Ok(best_depth)
}

/// Returns `true` when a sharp pocket corner edge (`edge_id` item) on a non-outline pocket can be
/// cut sharp (`R0 mm`) from an unobstructed orthogonal setup (e.g. `>Z` / `<Z` on an open-sided
/// side-face relief). For any truly closed 4-walled pocket, every inward wall faces an opposite
/// wall so `plane_unobstructed_from_outward_side` is `false` and the corner remains flagged.
fn pocket_edge_cut_sharp_by_orthogonal_setup(
    pocket: &Value,
    item: &Value,
    faces_by_num: &IndexMap<i64, &Value>,
    planes: &[&Value],
    setup_sides: &HashSet<String>,
) -> ScResult<bool> {
    if planes.is_empty() || !as_dict(item).is_some_and(|m| m.contains_key("edge_id")) {
        return Ok(false);
    }
    let pocket_sel = py_str(or(or(get(pocket, "face_selector"), get(pocket, "side")), &json!(">Z")));
    let pocket_axis = selector_to_side(&pocket_sel).and_then(side_to_axis_sign).map(|(ax, _)| ax);
    let item_walls: Vec<i64> = as_list(get(item, "walls"))
        .iter()
        .filter_map(Value::as_i64)
        .collect();
    if item_walls.len() == 2 {
        if let (Some(&face_a), Some(&face_b)) = (faces_by_num.get(&item_walls[0]), faces_by_num.get(&item_walls[1])) {
            let (Some(na), Some(nb)) = (plane_unit_normal(face_a), plane_unit_normal(face_b)) else {
                return Ok(false);
            };
            if _dot(&na, &nb).abs() <= 0.05 {
                for candidate in [face_a, face_b] {
                    let Some(side) = get_str(candidate, "outward_side") else {
                        continue;
                    };
                    let cand_axis = side_to_axis_sign(side).map(|(ax, _)| ax);
                    if cand_axis == pocket_axis || !setup_sides.contains(side) {
                        continue;
                    }
                    if plane_unobstructed_from_outward_side(candidate, planes)? {
                        return Ok(true);
                    }
                }
            }
        }
        return Ok(false);
    }
    // Legacy stored corner records (without `walls` on pocket edge items): for a side-face relief
    // (`±X` or `±Y`), if EVERY planar Z-facing wall (`+Z` / `-Z`) of the pocket is completely
    // unobstructed from `>Z` / `<Z`, then no opposing Z overhang encloses it and `>Z` / `<Z` cuts
    // its shoulder corners sharp (`R0`).
    if matches!(pocket_axis, Some("x" | "y")) {
        let empty = json!({});
        let mut z_walls: Vec<&Value> = Vec::new();
        for w in as_list(get(or(get(pocket, "boundary_check"), &empty), "wall_face_ids")) {
            if let Some(n) = parse_face_number(w) {
                if let Some(&face) = faces_by_num.get(&n) {
                    if matches!(get_str(face, "outward_side"), Some("+Z" | "-Z")) {
                        z_walls.push(face);
                    }
                }
            }
        }
        if !z_walls.is_empty() {
            let mut all_unobstructed = true;
            for wall in &z_walls {
                if !plane_unobstructed_from_outward_side(wall, planes)? {
                    all_unobstructed = false;
                    break;
                }
            }
            if all_unobstructed {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Whether an `open_corners` entry represents a physical vertical end-mill wall-to-wall corner
/// rather than a horizontal floor/ceiling edge perpendicular to the 3-axis Z spindle approach
/// (or a floor-to-wall edge of an already-detected pocket).
///
/// Filtering here as well as in `corner_features_on_shape` fixes already-stored `milling-corners-v7`
/// / `v6` records (e.g. `PT-010816`) without bumping `VERSION` or triggering a global re-extraction.
pub fn open_corner_is_milling_wall_edge(item: &Value, pocket_floor_faces: &HashSet<i64>) -> bool {
    if let Some(axis) = get_str(item, "axis") {
        if !axis.eq_ignore_ascii_case("z") {
            return false;
        }
    }
    if !pocket_floor_faces.is_empty() {
        for wall in as_list(get(item, "walls")) {
            if let Some(n) = wall.as_i64() {
                if pocket_floor_faces.contains(&n) {
                    return false;
                }
            }
        }
    }
    true
}

/// Detect open-cavity / level-rough sharp vertical inside corners and trihedral inside corners
/// from `milling_corners.open_corners` (v6+) and/or `step_sorter.classification.edm_features.measures`
/// (`closed == false && min_corner_radius_mm == 0`), surfacing their achievable corner radius as
/// `CHANGE_KIND` (`milling_corner_radius`) change rows.
pub fn open_cavity_corner_rows(
    geometry: &Value,
    node_id: &str,
    cutters: CutterList<'_>,
    config: &Value,
) -> ScResult<Vec<Value>> {
    if sharp_corners_chosen(config) {
        return Ok(vec![]);
    }
    let empty = json!({});
    let material = _material_cutters(Some(cutters), config);
    if material.is_empty() {
        return Ok(vec![]);
    }
    let iso = material_iso(config);
    let mut rows = Vec::new();
    let mut seen_edges: HashSet<i64> = HashSet::new();
    let mut seen_face_sets: HashSet<Vec<i64>> = HashSet::new();
    let part = crate::machining_source_analysis::machining_geometry_with_base(
        or(geometry, &empty),
        Some(node_id),
        Some(true),
        json!({"bounding_box": get(or(geometry, &empty), "bounding_box")}),
    )?;
    let part = or(&part, &empty);
    let pocket_floor_faces = pocket_and_slot_floor_faces_from_analysis(part);
    let pocket_face_sets = pocket_face_sets_from_analysis(part);
    let part_faces = analysis_faces_slice(part);
    let planes = crate::milling_setup_plan::_planes(part_faces);
    let dims = crate::machining_plan::_bbox_dims(get(part, "bounding_box"));
    let setup_sides = orthogonal_setup_sides(part);
    let mut faces_by_num: IndexMap<i64, &Value> = IndexMap::new();
    for face in part_faces {
        if let Some(n) = parse_face_number(get(face, "id")) {
            faces_by_num.insert(n, face);
        }
    }

    // 1. Direct B-rep open_corners from v6+ corner_record
    let mut has_brep_open_corners = false;
    if let Some(record) = corner_record(geometry, node_id, false)? {
        if is_list(get(&record, "open_corners")) {
            has_brep_open_corners = true;
        }
        for item in items_if_list(get(&record, "open_corners")) {
            if !open_corner_is_milling_wall_edge(item, &pocket_floor_faces) {
                continue;
            }
            let Some(edge_id) = get(item, "edge_id").as_i64() else {
                continue;
            };
            if !seen_edges.insert(edge_id) {
                continue;
            }
            let length_mm = fnum(get(item, "length_mm")).unwrap_or(0.0);
            if length_mm <= 0.0 {
                continue;
            }
            if open_corner_cut_sharp_by_orthogonal_setup(item, &faces_by_num, &planes, &setup_sides)? {
                continue;
            }
            let cut_depth_mm = open_corner_cut_depth_mm(
                item,
                &faces_by_num,
                &planes,
                dims.as_ref(),
                part_faces,
                &setup_sides,
                &material,
            )?;
            if cut_depth_mm <= 0.0 {
                continue;
            }
            let Some(cutter) = smallest_reaching_corner_cutter(&material, cut_depth_mm, iso.as_deref())? else {
                continue;
            };
            let radius = py_round(diameter(&cutter)? / 2.0, 4);
            if corner_leftover(item, radius) < REST_TOLERANCE_MM {
                continue;
            }
            let mut face_ids: Vec<i64> = as_list(get(item, "walls"))
                .iter()
                .filter_map(|v| v.as_i64().filter(|&n| n > 0).map(|n| n - 1))
                .collect();
            face_ids.sort_unstable();
            face_ids.dedup();
            if !face_ids.is_empty() {
                seen_face_sets.insert(face_ids.clone());
            }
            let mut base = JsonMap::new();
            base.insert("kind".into(), json!(CHANGE_KIND));
            base.insert("made_radius_mm".into(), num_f(radius));
            base.insert("cutter_diameter_mm".into(), num_f(diameter(&cutter)?));
            base.insert("pocket_id".into(), json!("open-cavity"));
            base.insert("feature_id".into(), json!(format!("open-cavity:E{edge_id}")));
            base.insert("edge_id".into(), num_i(edge_id));
            if !face_ids.is_empty() {
                base.insert("face_ids".into(), json!(face_ids));
            }
            if truthy(get(item, "trihedral")) {
                base.insert("trihedral".into(), json!(true));
            }
            rows.push(Value::Object(base));
        }
    }

    // 2. Open-cavity sharp measures from step_sorter (`closed == false && min_corner_radius_mm == 0`)
    // Fallback ONLY when no v6+ B-rep `open_corners` scan exists yet (legacy v5 records or before
    // the B-rep corner worker has finished). When a v6+ `corner_record` already scanned the 3D
    // solid (`open_corners` is present, even when empty `[]`), trust the exact B-rep edge scan so
    // tangent-continuous stadium pockets/grooves and open parallel-wall flats never emit false
    // `edge_ids: []` corner prompts (d2o#2351).
    if has_brep_open_corners {
        return Ok(rows);
    }
    let sorter = step_sorter_for_node(or(geometry, &empty), node_id);
    let measures = edm_measures_of(&sorter);
    // Collect open sharp measures with axis + face_ids to detect orthogonal trihedral pairs.
    let mut open_sharp: Vec<(&Value, [f64; 3], Vec<i64>, f64)> = Vec::new();
    for m in measures {
        if truthy(get(m, "closed")) {
            continue;
        }
        let min_r = get(m, "min_corner_radius_mm").as_f64();
        if min_r != Some(0.0) {
            continue;
        }
        let depth_mm = fnum(get(m, "depth_mm")).unwrap_or(0.0);
        if depth_mm < 1.0 {
            continue;
        }
        let mut fids: Vec<i64> = as_list(get(m, "face_ids"))
            .iter()
            .filter_map(|v| v.as_i64().filter(|&n| n >= 0))
            .collect();
        fids.sort_unstable();
        fids.dedup();
        if fids.len() < 2 {
            continue;
        }
        let axis_arr = as_list(get(m, "axis"));
        if axis_arr.len() != 3 {
            continue;
        }
        let ax = [
            axis_arr[0].as_f64().unwrap_or(0.0),
            axis_arr[1].as_f64().unwrap_or(0.0),
            axis_arr[2].as_f64().unwrap_or(0.0),
        ];
        open_sharp.push((m, ax, fids, depth_mm));
    }
    for (idx, (m, ax, fids, depth_mm)) in open_sharp.iter().enumerate() {
        // Require either a trihedral intersection with an orthogonal open sharp measure (e.g. gusset
        // + back wall + base on PT-008673) or >= 3 walls forming a concave corner pocket.
        let is_trihedral = open_sharp.iter().enumerate().any(|(j, (_, ax2, fids2, _))| {
            j != idx
                && _dot(ax, ax2).abs() < 0.1
                && fids.iter().any(|f| fids2.contains(f))
        });
        if !is_trihedral && fids.len() < 3 {
            continue;
        }
        // Never duplicate or resurrect a known pocket/slot (handled by `corner_rows`) or a
        // non-trihedral profile whose corner count comes from a pocket/slot floor face (cut sharp
        // by the flat-bottom end mill).
        if pocket_face_sets.iter().any(|pset| fids.iter().all(|f| pset.contains(f))) {
            continue;
        }
        if !is_trihedral && !pocket_floor_faces.is_empty() {
            let non_floor_fids: Vec<i64> = fids
                .iter()
                .copied()
                .filter(|&fid| !pocket_floor_faces.contains(&(fid + 1)))
                .collect();
            if non_floor_fids.len() < 3 {
                continue;
            }
            // If all remaining non-floor walls resolve as planes and are mutually parallel (e.g.
            // straight side walls + island walls of a tangent-continuous stadium O-ring groove
            // viewed orthogonally, d2o#2351), every sharp junction in this measure is a
            // wall-to-floor junction cut sharp by the flat-bottom end mill — zero wall-to-wall
            // inside corners exist.
            let wall_normals: Vec<Vec3> = non_floor_fids
                .iter()
                .filter_map(|&fid| faces_by_num.get(&(fid + 1)).and_then(|f| plane_unit_normal(f)))
                .collect();
            if wall_normals.len() == non_floor_fids.len() {
                let has_wall_corner = (0..wall_normals.len()).any(|i| {
                    ((i + 1)..wall_normals.len())
                        .any(|j| _dot(&wall_normals[i], &wall_normals[j]).abs() < 0.95)
                });
                if !has_wall_corner {
                    continue;
                }
            }
        }
        if open_measure_cut_sharp_by_orthogonal_setup(fids, is_trihedral, &faces_by_num, &planes, &setup_sides)? {
            continue;
        }
        if seen_face_sets.iter().any(|existing| existing.iter().all(|f| fids.contains(f))) {
            continue;
        }
        let cut_depth_mm = measure_axial_depth_mm(
            m,
            fids,
            *depth_mm,
            &faces_by_num,
            &planes,
            dims.as_ref(),
            part_faces,
            &setup_sides,
            &material,
        )?;
        let Some(cutter) = smallest_reaching_corner_cutter(&material, cut_depth_mm, iso.as_deref())? else {
            continue;
        };
        let radius = py_round(diameter(&cutter)? / 2.0, 4);
        let pid = py_str(or(get(m, "profile_id"), &json!(format!("open-{idx}"))));
        seen_face_sets.insert(fids.clone());
        let mut base = JsonMap::new();
        base.insert("kind".into(), json!(CHANGE_KIND));
        base.insert("made_radius_mm".into(), num_f(radius));
        base.insert("cutter_diameter_mm".into(), num_f(diameter(&cutter)?));
        base.insert("pocket_id".into(), json!(format!("open:{pid}")));
        base.insert("feature_id".into(), json!(format!("open:{pid}")));
        base.insert("face_ids".into(), json!(fids));
        if is_trihedral {
            base.insert("trihedral".into(), json!(true));
        }
        rows.push(Value::Object(base));
    }
    Ok(rows)
}

// py: backend/app/services/milling_corners.py::change_rows @ f2d3b4c4a312
pub fn change_rows(geometry: &Value, node_id: &str, cutters: CutterList<'_>, config: &Value) -> ScResult<Vec<Value>> {
    let mut rows = corner_rows(geometry, node_id, cutters, config)?;
    rows.extend(open_cavity_corner_rows(geometry, node_id, cutters, config)?);
    rows.extend(slot_rows(geometry, node_id, config)?);
    Ok(rows)
}

// py: backend/app/services/milling_corners.py::_material_cutters @ 65c43782c5e3
pub fn _material_cutters(cutters: Option<CutterList<'_>>, config: &Value) -> Vec<Value> {
    let empty = json!({});
    let config = or(config, &empty);
    let key = material_key(get(config, "material_family"), get(config, "material_grade"));
    cutters_for_material(cutters, key).filter(|c| !c.is_empty()).unwrap_or_default()
}

// py: backend/app/services/milling_corners.py::_sharp_covered @ 027a6e60e2e6
pub fn _sharp_covered(geometry: &Value, node_id: &str, config: &Value) -> HashSet<i64> {
    if sharp_corners_chosen(config) {
        edm_covered_faces(geometry, node_id)
    } else {
        HashSet::new()
    }
}

// py: backend/app/services/milling_corners.py::_clean_radius_of @ d9a194dfcea1
pub fn _clean_radius_of(geometry: &Value, node_id: &str, config: &Value) -> impl Fn(&[Value]) -> ScResult<f64> {
    let covered = _sharp_covered(geometry, node_id, config);
    let sharp_edges = !sharp_corners_chosen(config);
    move |items: &[Value]| clean_radius(items, &covered, sharp_edges)
}

// py: backend/app/services/milling_corners.py::_corner_cutters @ 0c44d9edfffc
/// The Python generator as a list: (feature id, its items, the last cutter of its corners or None).
pub fn _corner_cutters(
    geometry: &Value,
    node_id: &str,
    cutters: &[Value],
    config: Option<&Value>,
) -> ScResult<Vec<(String, Vec<Value>, Option<Value>)>> {
    let config_value = config.cloned().unwrap_or(Value::Null);
    let iso = material_iso(&config_value);
    let radius_of = _clean_radius_of(geometry, node_id, &config_value);
    let record = match corner_record(geometry, node_id, false)? {
        Some(record) if truthy(get(&record, "pockets")) => record,
        _ => return Ok(vec![]),
    };
    let empty = json!({});
    // The corner decisions below read only the box, pockets and faces of this part.
    let part = crate::machining_source_analysis::machining_geometry_with_base(
        geometry,
        Some(node_id),
        Some(true),
        json!({"bounding_box": get(geometry, "bounding_box")}),
    )?;
    let part = or(&part, &empty);
    let part_faces = analysis_faces_slice(part);
    let planes = crate::milling_setup_plan::_planes(part_faces);
    let setup_sides = orthogonal_setup_sides(part);
    let mut faces_by_num: IndexMap<i64, &Value> = IndexMap::new();
    for face in part_faces {
        if let Some(n) = parse_face_number(get(face, "id")) {
            faces_by_num.insert(n, face);
        }
    }
    let mut pockets: IndexMap<String, Value> = IndexMap::new();
    for bucket in ["pockets", "slots"] {
        for item in items_if_list(get(&part, bucket)).iter().filter(|i| is_dict(i)) {
            pockets.entry(py_str(get(item, "id"))).or_insert_with(|| item.clone());
        }
    }
    let outline = or(get(&record, "outline"), &empty).clone();
    let edm_features = if config.is_some() { route_edm_features(geometry, node_id, config)? } else { vec![] };
    let edm_faces = face_names(&edm_features);
    let mut entries: Vec<(String, Vec<Value>)> = as_dict(get(&record, "pockets"))
        .map(|d| d.iter().map(|(k, v)| (k.clone(), as_list(v).to_vec())).collect())
        .unwrap_or_default();
    entries.sort_by(|a, b| a.0.cmp(&b.0));
    let mut out = Vec::new();
    for (feature_id, mut items) in entries {
        let is_outline = py_eq(&json!(feature_id), get(&outline, "id"));
        if !edm_faces.is_empty() {
            if is_outline && is_outside_profile(&edm_faces, part) {
                continue;
            }
            let pocket = pockets.get(&feature_id).cloned().unwrap_or(json!({}));
            let walls: HashSet<String> = as_list(get(or(get(or(&pocket, &empty), "boundary_check"), &empty), "wall_face_ids"))
                .iter()
                .map(py_str)
                .map(|name| if name.starts_with('F') { name } else { format!("F{name}") })
                .collect();
            if !is_outline && !walls.is_empty() && (walls.is_subset(&edm_faces) || handed_region(&walls, &edm_features).is_some()) {
                continue;
            }
            let mut kept = Vec::new();
            for item in items {
                let fillet_of_edm = match as_dict(&item).and_then(|m| m.get("face_id")) {
                    Some(face) => edm_faces.contains(&format!("F{}", py_int_of(face)?)),
                    None => false,
                };
                if !fillet_of_edm {
                    kept.push(item);
                }
            }
            items = kept;
            if items.is_empty() {
                continue;
            }
        }
        if !is_outline && !planes.is_empty() {
            if let Some(pocket) = pockets.get(&feature_id) {
                let mut kept = Vec::new();
                for item in items {
                    if !pocket_edge_cut_sharp_by_orthogonal_setup(
                        pocket,
                        &item,
                        &faces_by_num,
                        &planes,
                        &setup_sides,
                    )? {
                        kept.push(item);
                    }
                }
                items = kept;
                if items.is_empty() {
                    continue;
                }
            }
        }
        let feature = if is_outline {
            let mut map = as_dict(&outline).cloned().unwrap_or_default();
            map.insert("depth".into(), num_f(outline_cut_depth(fnum(get(&outline, "depth"))?, Some(cutters))));
            Value::Object(map)
        } else {
            let found = pockets.get(&feature_id).cloned().unwrap_or(Value::Null);
            let found = or(&found, &empty).clone();
            if truthy(&found) {
                let mut map = as_dict(&found).cloned().unwrap_or_default();
                map.insert("depth".into(), num_f(pocket_cut_depth(&found, Some(cutters))?));
                Value::Object(map)
            } else {
                found
            }
        };
        let corner_r = radius_of(&items)?;
        let cutter = if !is_outline && truthy(get(&feature, "through")) {
            let through_span = match get(&feature, "through_range_mm") {
                Value::Array(pair) if pair.len() == 2 => {
                    match (
                        if is_number_not_bool(&pair[0]) { Some(py_float(&pair[0])?) } else { None },
                        if is_number_not_bool(&pair[1]) { Some(py_float(&pair[1])?) } else { None },
                    ) {
                        (Some(low), Some(high)) if high > low => Some((low, high)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let stored_sel = py_str(or(or(get(&feature, "face_selector"), get(&feature, "side")), &json!(">Z")))
                .replace('+', ">")
                .replace('-', "<");
            let opp_sel = crate::machining_plan::_opposite_face(&stored_sel).ok();
            if let (Some((low, high)), Some(opp_sel)) = (through_span, opp_sel) {
                let mut best: Option<((bool, bool, PyFloat, PyFloat, usize), Option<Value>)> = None;
                for (order_idx, sel) in [stored_sel, opp_sel].into_iter().enumerate() {
                    let mut cand_map = as_dict(&feature).cloned().unwrap_or_default();
                    let far = if sel.starts_with('>') { low } else { high };
                    cand_map.insert("face_selector".into(), json!(sel));
                    cand_map.insert("floor_coordinate_mm".into(), num_f(far));
                    cand_map.remove("reach_floor_depth");
                    cand_map.remove("reach_center");
                    cand_map.remove("reach_radius");
                    let cand = Value::Object(cand_map);
                    let local = pocket_reach_for_part(&cand, Some(part), None, None, None)?;
                    let reach = match &local {
                        Some(f) => Reach::Local(f.as_ref()),
                        None => Reach::No,
                    };
                    let from_pocket = pocket_cutter(&cand, cutters, corner_r, iso.as_deref(), None, reach)?
                        .filter(|c| truthy(c));
                    let chosen = match &from_pocket {
                        Some(c) => Some(c.clone()),
                        None => step_cutter(&cand, cutters, is_outline, reach)?,
                    };
                    let (req_reach, diam) = match &chosen {
                        Some(c) => {
                            let r = match &local {
                                Some(f) => f(c)?,
                                None => 0.0,
                            };
                            (py_round(r, 3), diameter(c)?)
                        }
                        None => (f64::INFINITY, 0.0),
                    };
                    let key = (chosen.is_none(), from_pocket.is_none(), PyFloat(req_reach), PyFloat(-diam), order_idx);
                    if best.as_ref().map_or(true, |(best_key, _)| key < *best_key) {
                        best = Some((key, chosen));
                    }
                }
                best.and_then(|(_, c)| c)
            } else {
                let local = pocket_reach_for_part(&feature, Some(part), None, None, None)?;
                let reach = match &local {
                    Some(f) => Reach::Local(f.as_ref()),
                    None => Reach::No,
                };
                match pocket_cutter(&feature, cutters, corner_r, iso.as_deref(), None, reach)? {
                    Some(cutter) if truthy(&cutter) => Some(cutter),
                    _ => step_cutter(&feature, cutters, is_outline, reach)?,
                }
            }
        } else {
            let local = if is_outline { None } else { pocket_reach_for_part(&feature, Some(part), None, None, None)? };
            let reach = match &local {
                Some(f) => Reach::Local(f.as_ref()),
                None => Reach::No,
            };
            // No flat end mill fits for the corners: the cutter of the step makes them with its radius, a change to accept.
            match pocket_cutter(&feature, cutters, corner_r, iso.as_deref(), None, reach)? {
                Some(cutter) if truthy(&cutter) => Some(cutter),
                _ => step_cutter(&feature, cutters, is_outline, reach)?,
            }
        };
        out.push((feature_id, items, cutter));
    }
    Ok(out)
}

// py: backend/app/services/milling_corners.py::plan_corners @ 94f3961d71d2
pub fn plan_corners(geometry: &Value, node_id: &str, cutters: Option<CutterList<'_>>, config: Option<&Value>) -> ScResult<Option<Vec<Value>>> {
    if corner_record(geometry, node_id, false)?.is_none() {
        return Ok(None);
    }
    let config_value = config.cloned().unwrap_or(Value::Null);
    let material = _material_cutters(cutters, &config_value);
    let mut corners = Vec::new();
    for (feature_id, items, cutter) in _corner_cutters(geometry, node_id, &material, config)? {
        let (radius, cutter_d) = match &cutter {
            Some(cutter) => (num_f(py_round(diameter(cutter)? / 2.0, 4)), num_f(diameter(cutter)?)),
            None => (Value::Null, Value::Null),
        };
        for item in &items {
            let mut base = JsonMap::new();
            base.insert("pocket_id".into(), json!(feature_id));
            base.insert("made_radius_mm".into(), radius.clone());
            base.insert("length_mm".into(), get(item, "length_mm").clone());
            base.insert("cutter_diameter_mm".into(), cutter_d.clone());
            let map = as_dict(item);
            if map.is_some_and(|m| m.contains_key("edge_id")) {
                base.insert("edge_id".into(), num_i(py_int_of(get(item, "edge_id"))?));
                base.insert("drawn_radius_mm".into(), json!(0.0));
                base.insert("turn_deg".into(), get(item, "turn_deg").clone());
                corners.push(Value::Object(base));
            } else if map.is_some_and(|m| m.contains_key("face_id")) {
                base.insert("face_id".into(), num_i(py_int_of(get(item, "face_id"))?));
                base.insert("drawn_radius_mm".into(), num_f(fnum(get(item, "radius_mm"))?));
                corners.push(Value::Object(base));
            }
        }
    }
    Ok(Some(corners))
}

// py: backend/app/services/milling_corners.py::assumed_corner_radius @ 7ffb9b0e4c6b
pub fn assumed_corner_radius(width_mm: Option<f64>, depth_mm: Option<f64>, cutters: Option<CutterList<'_>>, config: Option<&Value>) -> ScResult<Option<f64>> {
    let or0 = |x: Option<f64>| match x {
        Some(v) if v != 0.0 => v,
        _ => 0.0,
    };
    let (width, depth) = (or0(width_mm), or0(depth_mm));
    let config_value = config.cloned().unwrap_or(Value::Null);
    let material = _material_cutters(cutters, &config_value);
    let iso = material_iso(&config_value);
    let cutter = if width > 0.0 {
        roughing_cutter(&json!({"width": width, "length": width, "depth": depth}), &material, iso.as_deref(), None, Reach::No)?
    } else {
        let mut reaching = Vec::new();
        for cutter in &material {
            if get(cutter, "category") == &json!("end_mill")
                && fnum(get(cutter, "diameter_mm"))? > 0.0
                && cutter_flute(cutter).map_or(true, |flute| flute >= depth)
                && !small_cutter_refused(cutter, depth, iso.as_deref())?
            {
                reaching.push(cutter.clone());
            }
        }
        let owned: Vec<Value> = reaching.iter().filter(|c| !is_catalogue(c)).cloned().collect();
        largest(if owned.is_empty() { &reaching } else { &owned })?
    };
    match cutter {
        Some(cutter) => Ok(Some(py_round(diameter(&cutter)? / 2.0, 4))),
        None => Ok(None),
    }
}

// py: backend/app/services/milling_corners.py::corner_rows @ b8846df34893
pub fn corner_rows(geometry: &Value, node_id: &str, cutters: CutterList<'_>, config: &Value) -> ScResult<Vec<Value>> {
    let sharp = sharp_corners_chosen(config);
    let cutters = _material_cutters(Some(cutters), config);
    let covered = if sharp { edm_covered_faces(geometry, node_id) } else { HashSet::new() };
    let mut rows = Vec::new();
    let config_opt = if config.is_null() { None } else { Some(config) };
    for (feature_id, items, cutter) in _corner_cutters(geometry, node_id, &cutters, config_opt)? {
        let cutter = match cutter {
            Some(cutter) if truthy(&cutter) => cutter,
            _ => continue, // no end mill reaches it: the review cannot make the step (a not-made change)
        };
        let radius = py_round(diameter(&cutter)? / 2.0, 4);
        for item in &items {
            let map = as_dict(item);
            let mut base = JsonMap::new();
            base.insert("made_radius_mm".into(), num_f(radius));
            base.insert("pocket_id".into(), json!(feature_id));
            base.insert("cutter_diameter_mm".into(), num_f(diameter(&cutter)?));
            let is_edge = map.is_some_and(|m| m.contains_key("edge_id"));
            if is_edge && !sharp && corner_leftover(item, radius) < REST_TOLERANCE_MM {
                // A joint of a faceted arc (PT-003512: 5.42°, 0.002 mm under an R2 cutter): no corner and no change.
                continue;
            }
            if is_edge && !sharp {
                base.insert("kind".into(), json!(CHANGE_KIND));
                base.insert("feature_id".into(), json!(format!("{}:E{}", feature_id, py_str(get(item, "edge_id")))));
                base.insert("edge_id".into(), num_i(py_int_of(get(item, "edge_id"))?));
                rows.push(Value::Object(base));
            } else if map.is_some_and(|m| m.contains_key("face_id"))
                && py_float(get(item, "radius_mm"))? < radius - 1e-6
                && !covered.contains(&py_int_of(get(item, "face_id"))?)
            {
                base.insert("kind".into(), json!(FILLET_KIND));
                base.insert("feature_id".into(), json!(format!("{}:F{}", feature_id, py_str(get(item, "face_id")))));
                base.insert("face_id".into(), num_i(py_int_of(get(item, "face_id"))?));
                base.insert("step_radius_mm".into(), num_f(py_float(get(item, "radius_mm"))?));
                rows.push(Value::Object(base));
            }
        }
    }
    Ok(rows)
}

// py: backend/app/services/milling_corners.py::corner_leftover @ 9b24f5270045
pub fn corner_leftover(item: &Value, radius: f64) -> f64 {
    let turn = get(item, "turn_deg");
    if !is_number_not_bool(turn) {
        return f64::INFINITY;
    }
    let value = py_float(turn).unwrap_or(0.0);
    let half = py_min2(py_max2(value, 0.0), 179.0).to_radians() / 2.0;
    radius * (1.0 / half.cos() - 1.0)
}

// py: backend/app/services/milling_corners.py::change_groups @ e8ffadfe68dd
pub fn change_groups(geometry: &Value, node_id: &str, cutters: CutterList<'_>, config: &Value) -> ScResult<Vec<Value>> {
    let rows = change_rows(geometry, node_id, cutters, config)?;
    groups_from_change_rows(&rows)
}

pub fn groups_from_change_rows(rows: &[Value]) -> ScResult<Vec<Value>> {
    let mut tuples: Vec<Vec<Value>> = Vec::new();
    for row in rows {
        let need = |key: &str| row.get(key).cloned().ok_or_else(|| ScError::key_error(format!("'{key}'")));
        tuples.push(vec![need("kind")?, need("made_radius_mm")?, need("feature_id")?, get(row, "step_radius_mm").clone()]);
    }
    make_groups(&tuples)
}

fn feature_id_has_brep_target(feature_id: &str) -> bool {
    if feature_id.starts_with("open:") {
        return false;
    }
    match feature_id.rsplit_once(':') {
        Some((_, suffix)) => {
            let mut chars = suffix.chars();
            matches!(chars.next(), Some('E' | 'F')) && isdigit(chars.as_str())
        }
        None => false,
    }
}

/// Whether a milling change group carries concrete B-rep geometric edit targets (`edge_id` or
/// `face_id`) that `accepted_shape` can actually fillet on the STEP solid.
///
/// Synthetic fallback rows from [`open_cavity_corner_rows`] Part 2 (`feature_id = "open:<pid>"`,
/// carrying only display `face_ids` with no `edge_id` / `face_id`) cannot be passed to the solid
/// filletter and therefore must NOT require an accepted STEP rebuild (Issue #2314).
pub fn group_has_geometric_edits(group: &Value) -> bool {
    if !is_dict(group) {
        return false;
    }
    let kind = get_str(group, "kind").unwrap_or("");
    if !SHAPE_KINDS.contains(&kind) {
        return false;
    }
    if group.get("edge_id").is_some_and(|v| !v.is_null())
        || group.get("face_id").is_some_and(|v| !v.is_null())
        || !as_list(get(group, "edge_ids")).is_empty()
    {
        return true;
    }
    let features = if is_list(get(group, "features")) {
        as_list(get(group, "features"))
    } else {
        as_list(get(group, "feature_ids"))
    };
    if !features.is_empty() {
        return features.iter().any(|feat| feature_id_has_brep_target(&py_str(feat)));
    }
    if kind == FILLET_KIND && !as_list(get(group, "face_ids")).is_empty() {
        return true;
    }
    if group.get("edge_ids").is_some()
        || group.get("features").is_some()
        || group.get("feature_ids").is_some()
    {
        return false;
    }
    true
}

// py: backend/app/services/milling_corners.py::shape_groups @ 4e141f6704e7
pub fn shape_groups(groups: &[Value]) -> Vec<Value> {
    groups
        .iter()
        .filter(|group| group_has_geometric_edits(group))
        .cloned()
        .collect()
}

// py: backend/app/services/milling_corners.py::change_geometry @ ef7605bc153f
pub fn change_geometry(rows: &[Value]) -> ScResult<Value> {
    let mut out = JsonMap::new();
    for row in rows {
        let map = as_dict(row).ok_or_else(|| ScError::type_error("row is no dict"))?;
        let edges: Vec<Value> = map.get("edge_id").map(|e| vec![e.clone()]).unwrap_or_default();
        let faces: Vec<Value> = match map.get("face_id") {
            Some(face) => vec![num_i(py_int_of(face)? - 1)],
            None => as_list(get(row, "face_ids")).to_vec(),
        };
        let key = map.get("feature_id").ok_or_else(|| ScError::key_error("'feature_id'"))?;
        out.insert(py_str(key), json!({"edge_ids": edges, "face_ids": faces}));
    }
    Ok(Value::Object(out))
}

// py: backend/app/services/milling_corners.py::corners_pending @ fcdce6470888
pub fn corners_pending(geometry: &Value, node_id: &str) -> ScResult<bool> {
    Ok(has_corner_check_work(geometry, node_id)? && corner_record(geometry, node_id, false)?.is_none())
}

// py: backend/app/services/milling_corners.py::whole_file @ 08cb5b74fc93
/// `body`: the Body row as Python gives it (its `geometry_data` under the key "geometry_data").
pub fn whole_file(body: &Value) -> bool {
    let single = crate::single_part_check::single_part(body, None);
    let empty = json!({});
    single || !is_multi_part(or(get(body, "geometry_data"), &empty))
}

// `milled_step` (the STEP file read) is host I/O: the corner check job of d2o-workers reads the file store.

// py: backend/app/services/milling_corners.py::_part_records @ 6e7ed8718b41
/// The corner records of these parts. `part_contents(key)`: the STEP of each part, which Python reads or exports
/// and stores (`lathe_cam_runs._cached_part_step`, `export_part_step`, `put_private_artifact`: file I/O).
pub fn _part_records(
    body: &Value,
    source: &[u8],
    work: &[(String, Vec<Value>, Option<Value>, Value)],
    part_contents: &dyn Fn(&str) -> ScResult<Vec<u8>>,
) -> IndexMap<String, Value> {
    let empty = json!({});
    let sha = get(or(get(body, "geometry_data"), &empty), "step_sha256").clone();
    let single = whole_file(body);
    let mut records = IndexMap::new();
    for (key, pockets, outline, analysis_sha) in work {
        let mut record = JsonMap::new();
        record.insert("version".into(), json!(VERSION));
        record.insert("source_step_sha256".into(), sha.clone());
        record.insert("analysis_sha256".into(), analysis_sha.clone());
        let result: ScResult<Value> = (|| {
            let contents = if single { source.to_vec() } else { part_contents(key)? };
            let found = corner_features(&contents, pockets, outline.as_ref())?;
            Ok(json!({"sha": sc_py::py_sha256_hex(&contents), "found": found}))
        })();
        match result {
            Ok(done) => {
                record.insert("part_step_sha256".into(), get(&done, "sha").clone());
                if let Some(found) = as_dict(get(&done, "found")) {
                    for (k, v) in found {
                        record.insert(k.clone(), v.clone());
                    }
                }
            }
            Err(error) => {
                // Keep an error record: the sweep does not try the same STEP again on every run.
                record.insert("pockets".into(), json!({}));
                record.insert("outline".into(), Value::Null);
                let text = error.message().to_string();
                record.insert("error".into(), json!(text.chars().take(300).collect::<String>()));
            }
        }
        records.insert(key.clone(), Value::Object(record));
    }
    records
}

// `sweep_lock` and `sweep_unlock` (Redis) are host I/O: the corner check job of d2o-workers holds the locks.

// py: backend/app/services/milling_corners.py::body_lock_key @ 39fb63935734
pub fn body_lock_key(body_id: &Value) -> String {
    format!("d2o:milling_corners:body:{}", py_str(body_id))
}

// py: backend/app/services/milling_corners.py::milled @ 483c54157465
pub fn milled(config: &Value) -> bool {
    let empty = json!({});
    let config = or(config, &empty);
    let route: Vec<Value> = items_if_list(get(config, "process_route"))
        .iter()
        .filter(|item| is_dict(item) && get(item, "enabled") != &json!(false))
        .map(|item| get(item, "process").clone())
        .collect();
    get(config, "process") == &json!("cnc_milling") || route.iter().any(|p| p == &json!("cnc_milling"))
}

// py: backend/app/services/milling_corners.py::part_config @ 0144d1972821
pub fn part_config(geometry: &Value, key: &str) -> Value {
    let empty = json!({});
    let configs = or(get(or(geometry, &empty), "node_configs"), &empty);
    let own = if is_dict(get(configs, key)) { get(configs, key).clone() } else { json!({}) };
    let body = if is_dict(get(configs, "__body__")) { get(configs, "__body__").clone() } else { json!({}) };
    if is_multi_part(or(geometry, &empty)) {
        own
    } else {
        let mut merged = as_dict(&body).cloned().unwrap_or_default();
        for (k, v) in as_dict(&own).cloned().unwrap_or_default() {
            merged.insert(k, v);
        }
        Value::Object(merged)
    }
}

// py: backend/app/services/milling_corners.py::milled_part @ 4a37d8363173
pub fn milled_part(geometry: &Value, key: &str) -> bool {
    milled(&part_config(geometry, key))
}

// py: backend/app/services/milling_corners.py::unchecked_milled @ 1171372d6371
pub fn unchecked_milled(geometry: &Value) -> ScResult<bool> {
    let empty = json!({});
    let geometry = or(geometry, &empty);
    let status = or(get(geometry, STATUS_KEY), &empty);
    let checked = get(status, "milled_keys");
    if !py_eq(get(status, "source_sha256"), get(geometry, "step_sha256")) || !is_list(checked) {
        return Ok(false); // The sweep checks this body anyway; a status from before the list checked every part.
    }
    for key in part_keys(geometry) {
        if as_list(checked).iter().any(|k| k == &json!(key)) || !milled_part(geometry, &key) {
            continue;
        }
        if has_corner_check_work(geometry, &key)? && corner_record(geometry, &key, false)?.is_none() {
            return Ok(true);
        }
    }
    Ok(false)
}

// py: backend/app/services/milling_corners.py::has_corners @ 5202385ae8e6
pub fn has_corners(geometry: &Value, node_id: &str) -> ScResult<bool> {
    let record = corner_record(geometry, node_id, false)?;
    Ok(match record {
        Some(record) if truthy(&record) => {
            as_dict(get(&record, "pockets")).is_some_and(|p| p.values().any(truthy))
                || !items_if_list(get(&record, "open_corners")).is_empty()
        }
        _ => false,
    })
}

/// Whether an EDM sharp-corner option is available for `node_id` (and not already chosen).
///
/// Honors an explicit `config["sharp_option"]["available"]` boolean when provided; otherwise
/// inspects `step_sorter` `sharp_internal_corner` EDM features (respecting
/// `config["_available_edm_methods"]` and `config["sinker_edm_available"]` when present).
pub fn sharp_option_available(geometry: &Value, node_id: &str, config: &Value) -> bool {
    if sharp_corners_chosen(config) {
        return false;
    }
    let empty = json!({});
    let cfg = or(config, &empty);
    if let Some(opt) = as_dict(get(cfg, "sharp_option")) {
        if let Some(avail) = opt.get("available").and_then(Value::as_bool) {
            return avail;
        }
    }
    let corner_kinds = edm_corner_kinds();
    let sorter = step_sorter_for_node(or(geometry, &empty), node_id);
    let items: Vec<Value> = part_edm_features(&sorter)
        .into_iter()
        .filter(|item| get(item, "kind").is_string() && corner_kinds.contains(&py_str(get(item, "kind"))))
        .collect();
    if items.is_empty() {
        return false;
    }
    if is_list(get(cfg, "_available_edm_methods")) {
        let avail: HashSet<String> = as_list(get(cfg, "_available_edm_methods"))
            .iter()
            .filter_map(|m| m.as_str().map(str::to_string))
            .collect();
        if !items.iter().all(|item| get_str(item, "method").is_some_and(|m| avail.contains(m))) {
            return false;
        }
    }
    if get(cfg, "sinker_edm_available") == &Value::Bool(false)
        && items.iter().any(|item| get_str(item, "method") == Some("sinker_edm"))
    {
        return false;
    }
    true
}

// py: backend/app/services/milling_corners.py::order_blocker @ 61101efa3aad
pub fn order_blocker(geometry: &Value, node_id: &str, config: &Value, cutters: CutterList<'_>) -> ScResult<Option<(String, String)>> {
    if !milled(config) {
        return Ok(None);
    }
    if corners_pending(geometry, node_id)? {
        return Ok(Some(("milling_corners_checking".into(), CORNERS_CHECKING.into())));
    }
    // With the Sharp choice EDM makes the sharp corners: no accept for them (#822); a smaller fillet still grows to
    // the cutter radius and needs its accept (#898).
    let groups = change_groups(geometry, node_id, cutters, config)?;
    order_blocker_from_groups(geometry, node_id, config, &groups)
}

pub fn order_blocker_from_groups(
    geometry: &Value,
    node_id: &str,
    config: &Value,
    groups: &[Value],
) -> ScResult<Option<(String, String)>> {
    order_blocker_from_groups_with_sharp(geometry, node_id, config, groups, None)
}

pub fn order_blocker_from_groups_with_sharp(
    geometry: &Value,
    node_id: &str,
    config: &Value,
    groups: &[Value],
    sharp_available: Option<bool>,
) -> ScResult<Option<(String, String)>> {
    if groups.is_empty() {
        return Ok(None);
    }
    if !open_groups(groups, config)?.is_empty() {
        return Ok(Some(("part_changes_not_accepted".into(), CHANGES_NOT_ACCEPTED.into())));
    }
    // Only corner/fillet groups with concrete B-rep targets (`edge_id` / `face_id`) change the
    // accepted STEP; slot changes and open-cavity fallback rows without B-rep targets need no file.
    let groups = shape_groups(groups);
    if groups.is_empty() {
        return Ok(None);
    }
    let record = corner_record(geometry, node_id, false)?;
    if !record.as_ref().is_some_and(truthy) {
        // Without a current corner record, `accepted_shape::build_for_node` returns `None` (`made=0`).
        // Never deadlock in `accepted_shape_preparing` when no corner extraction is pending.
        if corners_pending(geometry, node_id)? {
            return Ok(Some(("milling_corners_checking".into(), CORNERS_CHECKING.into())));
        }
        return Ok(None);
    }
    let state = milling_shape_state(&groups, record.as_ref(), config)?;
    if state == "ready" || state == "none" {
        return Ok(None);
    }
    Ok(Some(if state == "failed" {
        let can_choose_sharp = sharp_available
            .map(|avail| avail && !sharp_corners_chosen(config))
            .unwrap_or_else(|| sharp_option_available(geometry, node_id, config));
        ("accepted_shape_failed".into(), shape_failed(can_choose_sharp))
    } else {
        ("accepted_shape_preparing".into(), shape_preparing())
    }))
}

/// `geometry.buffer(distance, quad_segs=quad_segs)` (round caps and joins: the shapely defaults).
fn buffer(region: &Geometry, distance: f64, quad_segs: i32) -> ScResult<Geometry> {
    region.buffer(distance, quad_segs, Cap::Round, Join::Round, 5.0)
}

// py: backend/app/services/milling_corners.py::_opening @ 226b6d9e6044
pub fn _opening(region: &Geometry, radius: f64) -> ScResult<Geometry> {
    buffer(&buffer(region, -radius, 32)?, radius, 32)
}

// py: backend/app/services/milling_corners.py::_left @ a199ee9017a1
pub fn _left(area: &Geometry, covered: &Geometry) -> ScResult<bool> {
    Ok(!buffer(&area.difference(covered)?, -REST_TOLERANCE_MM / 2.0, 4)?.is_empty()?)
}

/// `make_valid(Polygon([(float(p[0]), float(p[1])) for p in points]))`, None on (TypeError, ValueError, IndexError).
/// The ValueError of shapely (too few points for a ring) is the error of the GEOS polygon here.
fn valid_polygon(points: &[Value]) -> ScResult<Option<Geometry>> {
    let mut found: Vec<Coord> = Vec::with_capacity(points.len());
    for point in points {
        let items = match point {
            Value::Array(items) if items.len() >= 2 => items,
            _ => return Ok(None),
        };
        match (py_float(&items[0]), py_float(&items[1])) {
            (Ok(x), Ok(y)) => found.push((x, y)),
            _ => return Ok(None),
        }
    }
    match Geometry::polygon(&found, &[]) {
        Ok(polygon) => Ok(Some(polygon.make_valid()?)),
        Err(_) => Ok(None),
    }
}

// py: backend/app/services/milling_corners.py::profile_region @ 7f463bbdc51b
pub fn profile_region(profile: &Value, outside: Option<f64>, islands: Option<&[Value]>) -> ScResult<Option<Geometry>> {
    {
        let points = if is_dict(profile) { get(profile, "points") } else { &NONE };
        if !is_list(points) || as_list(points).len() < 3 {
            return Ok(None);
        }
        let mut outline = match valid_polygon(as_list(points))? {
            Some(outline) => outline,
            None => return Ok(None),
        };
        if outline.is_empty()? || outline.area()? <= 0.0 {
            return Ok(None);
        }
        match outside {
            None => {
                for island in islands.unwrap_or(&[]) {
                    let corners = if is_dict(island) { get(island, "points") } else { &NONE };
                    let corners = as_list(corners);
                    let shape = if corners.len() >= 3 { valid_polygon(corners)? } else { None };
                    if let Some(shape) = shape {
                        if !shape.is_empty()? {
                            outline = outline.difference(&shape)?;
                        }
                    }
                }
                Ok(Some(outline))
            }
            Some(outside) => Ok(Some(buffer(&outline, outside * 1.5, 16)?.difference(&outline)?)),
        }
    }
}

// py: backend/app/services/milling_corners.py::rest_ladder @ 7bda60fed3ee
pub fn rest_ladder(
    pocket: &Value,
    cutters: &[Value],
    corner: f64,
    region: Option<&Geometry>,
    iso: Option<&str>,
    cap: Option<f64>,
    reach: Reach,
) -> ScResult<Vec<f64>> {
    let rough = roughing_cutter(pocket, cutters, iso, cap, reach)?;
    let finish = pocket_cutter(pocket, cutters, corner, iso, cap, reach)?;
    let (rough, finish) = match (rough, finish) {
        (Some(r), Some(f)) => (r, f),
        _ => return Ok(vec![]),
    };
    let (large, mut small) = (diameter(&rough)?, diameter(&finish)?);
    if small >= large - 1e-9 {
        return Ok(vec![large]);
    }
    if is_catalogue(&rough) && is_catalogue(&finish) {
        // D2O owns no cutter that fits: the finish cutter cuts the whole feature, one tool to buy (as up to rc29).
        return Ok(vec![small]);
    }
    // Python `if region is not None and not region.is_empty` (a GEOS error stops here).
    let region = match region {
        Some(region) if !region.is_empty()? => Some(region),
        _ => None,
    };
    if let Some(region) = region {
        let mut owned: Vec<f64> = Vec::new();
        for cutter in _fitting_end_mills(pocket, cutters, iso, reach)? {
            let d = diameter(&cutter)?;
            if !is_catalogue(&cutter) && small - 1e-9 <= d && d < large - 1e-9 && !owned.iter().any(|x| *x == d) {
                owned.push(d);
            }
        }
        owned.sort_by(|a, b| PyFloat(*a).cmp(&PyFloat(*b)));
        // (ValueError, ArithmeticError) of shapely keep the two cutters; GEOS gives no such error here.
        let reachable = _opening(region, small / 2.0)?;
        if !_left(&reachable, &_opening(region, large / 2.0)?)? {
            return Ok(vec![large]);
        }
        let mut best: Option<f64> = None;
        for size in &owned {
            if !_left(&reachable, &_opening(region, size / 2.0)?)? {
                best = Some(match best {
                    Some(b) if !(*size > b) => b,
                    _ => *size,
                });
            }
        }
        small = best.unwrap_or(small);
    }
    Ok(vec![large, small])
}

/// `RestRadii`: `rest_corner_radii` of the pockets with rest passes and the material group (`iso`) of the part.
#[derive(Clone, Debug, Default)]
pub struct RestRadii {
    pub items: IndexMap<String, f64>,
    pub iso: Option<String>,
}

impl RestRadii {
    // py: backend/app/services/milling_corners.py::RestRadii.__init__ @ 5397a71470ae
    pub fn __init__(items: IndexMap<String, f64>, iso: Option<String>) -> RestRadii {
        RestRadii { items, iso }
    }
}

// py: backend/app/services/milling_corners.py::rest_corner_radii @ 118d07007880
pub fn rest_corner_radii(geometry: &Value, node_id: &str, config: &Value) -> ScResult<IndexMap<String, f64>> {
    let record = corner_record(geometry, node_id, false)?.unwrap_or(json!({}));
    let radius_of = _clean_radius_of(geometry, node_id, config);
    let mut found = IndexMap::new();
    if let Some(pockets) = as_dict(get(&record, "pockets")) {
        for (pocket, items) in pockets {
            if truthy(items) {
                found.insert(pocket.clone(), radius_of(as_list(items))?);
            }
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_corners.py::rest_pockets @ b3fe41ce3e73
pub fn rest_pockets(geometry: &Value, node_id: &str) -> ScResult<HashSet<String>> {
    let empty = json!({});
    let record = corner_record(geometry, node_id, false)?.unwrap_or(json!({}));
    let outline = get(or(get(&record, "outline"), &empty), "id").clone();
    Ok(as_dict(get(&record, "pockets"))
        .map(|p| {
            p.iter()
                .filter(|(pocket, items)| truthy(items) && !py_eq(&json!(pocket), &outline))
                .map(|(pocket, _)| pocket.clone())
                .collect()
        })
        .unwrap_or_default())
}

// py: backend/app/services/milling_corners.py::rest_outline @ 86b33165f4ff
pub fn rest_outline(geometry: &Value, node_id: &str) -> ScResult<Option<Value>> {
    let empty = json!({});
    let record = corner_record(geometry, node_id, false)?.unwrap_or(json!({}));
    let outline = or(get(&record, "outline"), &empty).clone();
    let id = get(&outline, "id");
    if truthy(id) && truthy(get(or(get(&record, "pockets"), &empty), &py_str(id))) {
        Ok(Some(outline))
    } else {
        Ok(None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn through_slot_flips_to_reachable_z_side_in_corner_cutters() {
        let bbox = json!({
            "x_min": 0.0, "x_max": 100.0,
            "y_min": -60.0, "y_max": 60.0,
            "z_min": 0.0, "z_max": 49.0,
            "length": 100.0, "width": 120.0, "height": 49.0,
            "x_center": 50.0, "y_center": 0.0, "z_center": 24.5
        });
        let faces = json!([
            {
                "id": "F1", "type": "plane", "axis": "z", "outward_side": "-Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "coordinate": 0.0, "area": 11000.0,
                "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 0.0}
            },
            {
                "id": "F2", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 15.0, "area": 9000.0,
                "bbox": {"x_min": 0.0, "x_max": 85.0, "y_min": -60.0, "y_max": 60.0, "z_min": 15.0, "z_max": 15.0}
            },
            {
                "id": "F3", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 49.0, "area": 1800.0,
                "bbox": {"x_min": 85.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 49.0, "z_max": 49.0}
            }
        ]);
        let through_slot = json!({
            "id": "through-slot-F1-1",
            "type": "slot",
            "through": true,
            "source_region_id": "F1",
            "side": "+Z",
            "face_selector": ">Z",
            "length": 105.0,
            "width": 9.0,
            "depth": 15.0,
            "floor_coordinate_mm": 0.0,
            "through_range_mm": [0.0, 15.0],
            "center": {"x": 70.0, "y": 0.0, "z": 7.5},
            "bbox": {"x_min": 65.5, "x_max": 74.5, "y_min": -52.5, "y_max": 52.5, "z_min": 0.0, "z_max": 15.0}
        });
        let analysis = json!({
            "bounding_box": bbox,
            "faces": faces,
            "pockets": [],
            "slots": [through_slot]
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let geometry = json!({
            "step_sha256": "cornerslot123",
            "bounding_box": bbox,
            "machining_part_analysis": {
                "__body__": {
                    "node_id": "__body__",
                    "source_sha256": "cornerslot123",
                    "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                    "analysis_sha256": analysis_sha256,
                    "analysis": analysis
                }
            },
            "milling_corners": {
                "__body__": {
                    "version": VERSION,
                    "source_step_sha256": "cornerslot123",
                    "analysis_sha256": analysis_sha256,
                    "pockets": {
                        "through-slot-F1-1": [
                            {"face_id": 20, "radius_mm": 4.5, "length_mm": 15.0}
                        ]
                    }
                }
            }
        });
        let cutters = vec![
            json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 24.0, "holder_diameter_mm": 32.0, "source": "owned"}),
        ];
        let results = _corner_cutters(&geometry, "__body__", &cutters, None).expect("_corner_cutters");
        assert_eq!(results.len(), 1);
        let (fid, _items, chosen) = &results[0];
        assert_eq!(fid, "through-slot-F1-1");
        let chosen = chosen.as_ref().expect("through-slot should find reachable cutter by flipping to <Z");
        assert_eq!(fnum(get(chosen, "diameter_mm")).unwrap(), 6.0);
    }

    #[test]
    fn pt008673_open_gusset_corners_and_no_tool_access_rib_slot_are_surfaced() {
        let geometry = json!({
            "step_sha256": "pt8673sha",
            "step_sorter": {
                "classification": {
                    "edm_features": {
                        "version": 1,
                        "features": [{
                            "feature_id": "edm-1",
                            "kind": "deep_rib_slot",
                            "method": "sinker_edm",
                            "source": "profile:1",
                            "depth_mm": 120.0,
                            "width_mm": 9.0,
                            "face_ids": [3, 4, 26, 28],
                            "milling_option": null,
                            "min_corner_radius_mm": 0.0,
                            "binding_limit": {"rule": "no_tool_access", "limit": null}
                        }],
                        "measures": [
                            {"profile_id": "profile:2", "axis": [0.0, 1.0, 0.0], "closed": false, "through": false, "depth_mm": 68.0, "face_ids": [3, 26, 28], "min_corner_radius_mm": 0.0},
                            {"profile_id": "profile:5", "axis": [0.0, 0.0, 1.0], "closed": false, "through": false, "depth_mm": 105.0, "face_ids": [4, 26, 28], "min_corner_radius_mm": 0.0}
                        ]
                    }
                }
            }
        });
        let cutters = vec![
            json!({"id": "em-20", "category": "end_mill", "diameter_mm": 20.0, "flute_mm": 80.0, "reach_mm": 80.0, "source": "catalogue"}),
            json!({"id": "em-25", "category": "end_mill", "diameter_mm": 25.0, "flute_mm": 100.0, "reach_mm": 100.0, "source": "catalogue"}),
        ];
        let rows = change_rows(&geometry, "0.0", CutterList::Plain(&cutters), &json!({"material_family": "stainless"})).unwrap();
        assert!(
            rows.iter().any(|r| r["kind"] == CHANGE_KIND && r["made_radius_mm"] == json!(10.0) && r["trihedral"] == json!(true)),
            "expected trihedral open-cavity R10 corner change row, got: {rows:?}"
        );
        assert!(
            rows.iter().any(|r| r["kind"] == SLOT_UNCUT_KIND),
            "expected sharp no_tool_access deep_rib_slot to not be silently dropped, got: {rows:?}"
        );
    }

    #[test]
    fn sinker_edm_handed_overflow_groove_skipped_on_conductive_steel_but_kept_on_non_conductive_fr4() {
        let geometry = json!({
            "step_sha256": "pt8998sha",
            "step_sorter": {
                "classification": {
                    "edm_features": {
                        "version": 1,
                        "features": [{
                            "feature_id": "edm-groove-1",
                            "kind": "narrow_gap",
                            "method": "sinker_edm",
                            "source": "rest:0/0/1:5:d1:1",
                            "depth_mm": 2.5,
                            "width_mm": 0.8,
                            "face_ids": [20, 21],
                            "milling_option": null,
                            "binding_limit": {"rule": "gap_width_below_tool", "limit": 1.0}
                        }]
                    }
                }
            }
        });
        let handed = json!([{
            "feature_id": "edm-groove-1",
            "kind": "narrow_overflow_groove",
            "method": "sinker_edm",
            "face_ids": [20, 21]
        }]);
        // Conductive 1.2316 steel with active sinker_edm handoff -> no false "stays uncut" row!
        let steel_cfg = json!({
            "material_family": "tool_steel",
            "material_grade": "1.2316",
            "_edm_features": handed
        });
        let steel_rows = slot_rows(&geometry, "0.0", &steel_cfg).unwrap();
        assert!(steel_rows.is_empty(), "handed-off sinker groove should not warn uncut on 1.2316: {steel_rows:?}");

        // Non-conductive FR-4 -> MUST still report uncut!
        let fr4_cfg = json!({
            "material_family": "composite",
            "material_grade": "FR-4",
            "_edm_features": handed
        });
        let fr4_rows = slot_rows(&geometry, "0.0", &fr4_cfg).unwrap();
        assert_eq!(fr4_rows.len(), 1);
        assert_eq!(fr4_rows[0]["kind"], json!(GAP_UNCUT_KIND));
    }

    #[test]
    fn pt010816_open_corners_keep_only_vertical_tool_axis_wall_edges_and_exclude_pocket_floors() {
        let analysis = json!({
            "bounding_box": {"x_min": -24.0, "x_max": 24.0, "y_min": -24.0, "y_max": 24.0, "z_min": -10.0, "z_max": 12.2},
            "faces": [],
            "pockets": [
                {"id": "pocket-F17", "source_region_id": "F17", "side": "+Y", "depth": 58.0, "width": 144.4, "length": 348.4}
            ],
            "slots": []
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let geometry = json!({
            "step_sha256": "pt10816sha",
            "machining_part_analysis": {
                "__body__": {
                    "node_id": "__body__",
                    "source_sha256": "pt10816sha",
                    "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                    "analysis_sha256": analysis_sha256,
                    "analysis": analysis
                }
            },
            "milling_corners": {
                "__body__": {
                    "version": VERSION,
                    "source_step_sha256": "pt10816sha",
                    "analysis_sha256": analysis_sha256,
                    "part_step_sha256": "pt10816part",
                    "pockets": {},
                    "outline": null,
                    "open_corners": [
                        {"axis": "y", "walls": [13, 25], "edge_id": 45, "turn_deg": 90.0, "length_mm": 2.0, "trihedral": true},
                        {"axis": "x", "walls": [13, 24], "edge_id": 46, "turn_deg": 90.0, "length_mm": 4.6029, "trihedral": true},
                        {"axis": "x", "walls": [13, 14], "edge_id": 47, "turn_deg": 90.0, "length_mm": 4.6029, "trihedral": true},
                        {"axis": "x", "walls": [14, 26], "edge_id": 50, "turn_deg": 90.0, "length_mm": 1.5137, "trihedral": true},
                        {"axis": "z", "walls": [14, 25], "edge_id": 51, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": true},
                        {"axis": "z", "walls": [16, 29], "edge_id": 55, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [18, 29], "edge_id": 63, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [20, 31], "edge_id": 67, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [22, 31], "edge_id": 75, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": false},
                        {"axis": "z", "walls": [24, 25], "edge_id": 78, "turn_deg": 90.0, "length_mm": 1.4, "trihedral": true},
                        {"axis": "x", "walls": [24, 26], "edge_id": 79, "turn_deg": 90.0, "length_mm": 1.5137, "trihedral": true},
                        {"axis": "y", "walls": [25, 26], "edge_id": 81, "turn_deg": 90.0, "length_mm": 2.0, "trihedral": true},
                        {"axis": "z", "walls": [9, 17], "edge_id": 30, "turn_deg": 90.0, "length_mm": 144.4, "trihedral": true}
                    ]
                }
            }
        });
        let cutters = vec![
            json!({"id": "em-2", "category": "end_mill", "diameter_mm": 2.0, "flute_mm": 6.0, "reach_mm": 12.0, "source": "owned"}),
        ];
        let rows = open_cavity_corner_rows(&geometry, "__body__", CutterList::Plain(&cutters), &json!({"material_family": "stainless"})).unwrap();
        let edge_ids: Vec<i64> = rows.iter().filter_map(|r| r["edge_id"].as_i64()).collect();
        // Only the 6 vertical Z wall-to-wall edges survive: all 6 horizontal X/Y floor/ceiling edges
        // (E45, E46, E47, E50, E79, E81) and the pocket-F17 floor edge (E30) are excluded.
        assert_eq!(edge_ids, vec![51, 55, 63, 67, 75, 78]);
        assert!(rows.iter().any(|r| r["edge_id"] == json!(51) && r["trihedral"] == json!(true)));
    }

    fn test_plane_face(
        id: &str,
        axis: &str,
        outward_side: &str,
        coordinate: f64,
        bbox: [f64; 6],
    ) -> Value {
        let normal = match outward_side {
            "+X" => json!({"x": 1.0, "y": 0.0, "z": 0.0}),
            "-X" => json!({"x": -1.0, "y": 0.0, "z": 0.0}),
            "+Y" => json!({"x": 0.0, "y": 1.0, "z": 0.0}),
            "-Y" => json!({"x": 0.0, "y": -1.0, "z": 0.0}),
            "+Z" => json!({"x": 0.0, "y": 0.0, "z": 1.0}),
            _ => json!({"x": 0.0, "y": 0.0, "z": -1.0}),
        };
        let [x0, x1, y0, y1, z0, z1] = bbox;
        let area = match axis {
            "x" => (y1 - y0).abs() * (z1 - z0).abs(),
            "y" => (x1 - x0).abs() * (z1 - z0).abs(),
            _ => (x1 - x0).abs() * (y1 - y0).abs(),
        };
        json!({
            "id": id,
            "type": "plane",
            "axis": axis,
            "outward_side": outward_side,
            "outward_normal": normal,
            "coordinate": coordinate,
            "area": area.max(1.0),
            "bbox": {
                "x_min": x0, "x_max": x1,
                "y_min": y0, "y_max": y1,
                "z_min": z0, "z_max": z1
            }
        })
    }

    fn standard_corner_cutters() -> Vec<Value> {
        vec![
            json!({"id": "em-2", "category": "end_mill", "diameter_mm": 2.0, "flute_mm": 6.0, "reach_mm": 12.0, "holder_diameter_mm": 20.0, "source": "owned"}),
            json!({"id": "em-4", "category": "end_mill", "diameter_mm": 4.0, "flute_mm": 12.0, "reach_mm": 20.0, "holder_diameter_mm": 24.0, "source": "owned"}),
            json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 30.0, "holder_diameter_mm": 32.0, "source": "owned"}),
            json!({"id": "em-10", "category": "end_mill", "diameter_mm": 10.0, "flute_mm": 30.0, "reach_mm": 45.0, "holder_diameter_mm": 40.0, "source": "owned"}),
        ]
    }

    #[test]
    fn pt011908_open_sided_side_flat_relief_cut_sharp_from_top_bottom_and_side_no_false_r5() {
        // PT-011908 battery_block: Ø48 x 47.5 mm cylinder with a recessed 37.4 x 21.6 mm flat pad
        // on +X (F10 at x=21.0, recessed 3.0 mm below x_max=24.0). Its top/bottom shoulders are
        // unobstructed from >Z / <Z and its non-trihedral +X pad-to-cheek vertical edges are cut
        // sharp by Setup 3 (+X side). Neither pocket corner_rows nor open_cavity_corner_rows
        // (Part 1 or Part 2) may emit a false R0 -> R5 mm inside corner.
        let bbox = json!({
            "x_min": -24.0, "x_max": 24.0,
            "y_min": -24.0, "y_max": 24.0,
            "z_min": 0.0, "z_max": 47.5
        });
        let faces = json!([
            // F10: recessed +X flat pad at x=21.0, y in [-10.8, 10.8], z in [5.0, 42.4]
            test_plane_face("F10", "x", "+X", 21.0, [21.0, 21.0, -10.8, 10.8, 5.0, 42.4]),
            // F11 / F12: +/-Y cheek walls rising 3.0 mm from x=21.0 to x=24.0
            test_plane_face("F11", "y", "+Y", -10.8, [21.0, 24.0, -10.8, -10.8, 5.0, 42.4]),
            test_plane_face("F12", "y", "-Y", 10.8, [21.0, 24.0, 10.8, 10.8, 5.0, 42.4]),
            // F13: +Z bottom shoulder open to Setup 1 (>Z) — NO overhanging -Z rim covers x in [21, 24]
            test_plane_face("F13", "z", "+Z", 5.0, [21.0, 24.0, -10.8, 10.8, 5.0, 5.0]),
            // F14: cylinder top cap at z=47.5 limited to x <= 19.0 so F13 is completely unobstructed from >Z
            test_plane_face("F14", "z", "+Z", 47.5, [-24.0, 19.0, -24.0, 24.0, 47.5, 47.5])
        ]);
        let analysis = json!({
            "bounding_box": bbox,
            "faces": faces,
            "pockets": [
                {
                    "id": "pocket-F10",
                    "type": "pocket",
                    "source_region_id": "F10",
                    "side": "+X",
                    "face_selector": ">X",
                    "length": 37.4,
                    "width": 21.6,
                    "depth": 3.0,
                    "floor_coordinate_mm": 21.0,
                    "center": {"x": 21.0, "y": 0.0, "z": 23.7},
                    "boundary_check": {
                        "status": "enclosed",
                        "wall_face_ids": ["F11", "F12", "F13"]
                    }
                }
            ],
            "slots": []
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let geometry = json!({
            "step_sha256": "pt011908sha",
            "bounding_box": bbox,
            "machining_part_analysis": {
                "__body__": {
                    "node_id": "__body__",
                    "source_sha256": "pt011908sha",
                    "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                    "analysis_sha256": analysis_sha256,
                    "analysis": analysis
                }
            },
            "milling_corners": {
                "__body__": {
                    "version": VERSION,
                    "source_step_sha256": "pt011908sha",
                    "analysis_sha256": analysis_sha256,
                    "part_step_sha256": "pt011908part",
                    "pockets": {
                        // Both explicit-wall and legacy (no-walls) pocket corners on the open-top
                        // side relief shoulder (F13 +Z unobstructed from >Z) must be suppressed.
                        "pocket-F10": [
                            {"edge_id": 101, "length_mm": 3.0, "turn_deg": 90.0, "walls": [11, 13]},
                            {"edge_id": 102, "length_mm": 3.0, "turn_deg": 90.0}
                        ]
                    },
                    "outline": null,
                    "open_corners": [
                        // Non-trihedral 37.4 mm Z-edge along the unobstructed +X flat pad
                        {"axis": "z", "walls": [10, 11], "edge_id": 201, "turn_deg": 90.0, "length_mm": 37.4, "trihedral": false}
                    ]
                }
            },
            "step_sorter": {
                "classification": {
                    "edm_features": {
                        "version": 1,
                        "features": [],
                        "measures": [
                            // Open U-profile measure across the 37.4 mm side flat pad (0-based face_ids 9, 10, 11 = F10, F11, F12)
                            {
                                "profile_id": "profile:15",
                                "axis": [0.0, 0.0, 1.0],
                                "closed": false,
                                "through": false,
                                "depth_mm": 37.4,
                                "face_ids": [9, 10, 11],
                                "min_corner_radius_mm": 0.0
                            }
                        ]
                    }
                }
            }
        });
        let cutters = standard_corner_cutters();
        let cfg = json!({"material_family": "aluminum", "material_grade": "6061"});

        let rows = change_rows(&geometry, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
        assert!(
            rows.is_empty(),
            "open-sided side flat relief cut sharp from Top/Side must emit ZERO false corner rows, got: {rows:?}"
        );

        // Even when the +X flat pad is NOT in `analysis.pockets` (pure open-sided side relief with
        // an active +X feature elsewhere on the part), non-trihedral Part 1 open_corners and Part 2
        // measures on the unobstructed +X pad must still emit ZERO false R5 mm rows.
        let mut analysis_no_pad_pocket = analysis.clone();
        analysis_no_pad_pocket["pockets"] = json!([
            {
                "id": "pocket-battery-F20",
                "type": "pocket",
                "source_region_id": "F20",
                "side": "+X",
                "face_selector": ">X",
                "length": 32.0,
                "width": 16.2,
                "depth": 18.0,
                "floor_coordinate_mm": 3.0,
                "center": {"x": 3.0, "y": 0.0, "z": 23.7},
                "boundary_check": {"status": "enclosed", "wall_face_ids": ["F21", "F22"]}
            }
        ]);
        let sha2 = crate::machining_source_analysis::_analysis_digest(&analysis_no_pad_pocket, None).unwrap();
        let mut geom_open = geometry.clone();
        geom_open["machining_part_analysis"]["__body__"]["analysis"] = analysis_no_pad_pocket;
        geom_open["machining_part_analysis"]["__body__"]["analysis_sha256"] = json!(sha2);
        geom_open["milling_corners"]["__body__"]["analysis_sha256"] = json!(sha2);
        geom_open["milling_corners"]["__body__"]["pockets"] = json!({});
        let open_rows = open_cavity_corner_rows(&geom_open, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
        assert!(
            open_rows.is_empty(),
            "unobstructed non-trihedral +X side flat relief must not emit false R5 corner rows, got: {open_rows:?}"
        );
    }

    #[test]
    fn long_shallow_concave_edge_uses_true_axial_plunge_depth_not_lateral_length() {
        // A 37.4 mm long vertical Z-edge along a 3.0 mm shallow trihedral +X recess (where F10 is
        // an unobstructed +X face on a part with an active +X setup, NOT listed in analysis.pockets).
        // Because it is trihedral it MUST still be flagged, but its cutter must be sized for the
        // true 3.0 mm axial cut depth (Ø2 -> R1 mm), NOT the 37.4 mm lateral length (Ø10 -> R5 mm).
        let bbox = json!({
            "x_min": -24.0, "x_max": 24.0,
            "y_min": -24.0, "y_max": 24.0,
            "z_min": 0.0, "z_max": 47.5
        });
        let faces = json!([
            test_plane_face("F10", "x", "+X", 21.0, [21.0, 21.0, -10.8, 10.8, 5.0, 42.4]),
            test_plane_face("F11", "y", "+Y", -10.8, [21.0, 24.0, -10.8, -10.8, 5.0, 42.4]),
            test_plane_face("F12", "z", "+Z", 5.0, [21.0, 24.0, -10.8, 10.8, 5.0, 5.0]),
            // Also a full-height (30 mm) non-trihedral Z-edge on a 1-setup Z corner (F30 +X, F31 +Y
            // spanning z in [0.0, 47.5] is tested separately below for two-sided depth).
            test_plane_face("F30", "x", "-X", -20.0, [-20.0, -20.0, -10.0, 10.0, 0.0, 47.5]),
            test_plane_face("F31", "y", "-Y", 10.0, [-24.0, -20.0, 10.0, 10.0, 0.0, 47.5])
        ]);
        let analysis = json!({
            "bounding_box": bbox,
            "faces": faces,
            "pockets": [
                {
                    "id": "pocket-battery-F20",
                    "type": "pocket",
                    "source_region_id": "F20",
                    "side": "+X",
                    "face_selector": ">X",
                    "length": 32.0,
                    "width": 16.2,
                    "depth": 18.0,
                    "floor_coordinate_mm": 3.0,
                    "center": {"x": 3.0, "y": 0.0, "z": 23.7},
                    "boundary_check": {"status": "enclosed", "wall_face_ids": ["F21", "F22"]}
                }
            ],
            "slots": []
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let geometry = json!({
            "step_sha256": "shallowlongsha",
            "bounding_box": bbox,
            "machining_part_analysis": {
                "__body__": {
                    "node_id": "__body__",
                    "source_sha256": "shallowlongsha",
                    "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                    "analysis_sha256": analysis_sha256,
                    "analysis": analysis
                }
            },
            "milling_corners": {
                "__body__": {
                    "version": VERSION,
                    "source_step_sha256": "shallowlongsha",
                    "analysis_sha256": analysis_sha256,
                    "part_step_sha256": "shallowlongpart",
                    "pockets": {},
                    "outline": null,
                    "open_corners": [
                        // 37.4 mm long, 3.0 mm deep shallow trihedral edge -> MUST pick R1 (Ø2), NOT R5 (Ø10)
                        {"axis": "z", "walls": [10, 11], "edge_id": 301, "turn_deg": 90.0, "length_mm": 37.4, "trihedral": true},
                        // 47.5 mm full-height non-trihedral through edge (F30 -X, F31 -Y, no -X/-Y setup)
                        // -> two-sided depth = 24.25 mm -> Ø6 (R3), NOT >45 mm refused or Ø10 (R5)
                        {"axis": "z", "walls": [30, 31], "edge_id": 302, "turn_deg": 90.0, "length_mm": 47.5, "trihedral": false}
                    ]
                }
            }
        });
        let cutters = standard_corner_cutters();
        let cfg = json!({"material_family": "aluminum", "material_grade": "6061"});

        let rows = open_cavity_corner_rows(&geometry, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
        let e301 = rows.iter().find(|r| r["edge_id"] == json!(301)).expect("trihedral shallow edge E301 should remain flagged");
        assert_eq!(e301["made_radius_mm"], json!(1.0), "3.0 mm axial depth should choose Ø2 (R1), not R5: {e301}");
        assert_eq!(e301["trihedral"], json!(true));

        let e302 = rows.iter().find(|r| r["edge_id"] == json!(302)).expect("full-height non-trihedral edge E302 should remain flagged");
        assert_eq!(e302["made_radius_mm"], json!(3.0), "47.5 mm two-sided edge (24.25 mm/side) should choose Ø6 (R3): {e302}");
    }

    #[test]
    fn true_closed_blind_pocket_and_trihedral_corner_remain_flagged_accurately() {
        // 1. True closed 4-walled blind pocket on +X (all 4 walls enclose each other so none is
        //    unobstructed from >Z/<Z/>Y/<Y) AND a true closed 4-walled blind pocket on +Z.
        // 2. Deep trihedral inside corner (40 mm deep in every direction) in open_corners.
        // 3. 1-setup >Z open Z-edge between +X and +Y walls when no +X/+Y setup exists.
        let bbox = json!({
            "x_min": 0.0, "x_max": 60.0,
            "y_min": 0.0, "y_max": 60.0,
            "z_min": 0.0, "z_max": 50.0
        });
        let faces = json!([
            // Closed +X pocket: floor F1 at x=54, walls F2(+Y at y=20), F3(-Y at y=40), F4(+Z at z=10), F5(-Z at z=40)
            test_plane_face("F1", "x", "+X", 54.0, [54.0, 54.0, 20.0, 40.0, 10.0, 40.0]),
            test_plane_face("F2", "y", "+Y", 20.0, [54.0, 60.0, 20.0, 20.0, 10.0, 40.0]),
            test_plane_face("F3", "y", "-Y", 40.0, [54.0, 60.0, 40.0, 40.0, 10.0, 40.0]),
            test_plane_face("F4", "z", "+Z", 10.0, [54.0, 60.0, 20.0, 40.0, 10.0, 10.0]),
            test_plane_face("F5", "z", "-Z", 40.0, [54.0, 60.0, 20.0, 40.0, 40.0, 40.0]),
            // Deep 40 mm trihedral corner: F6 (+X at x=10, wall x=10..50), F7 (+Y at y=10, wall y=10..50)
            test_plane_face("F6", "x", "+X", 10.0, [10.0, 10.0, 10.0, 50.0, 10.0, 50.0]),
            test_plane_face("F7", "y", "+Y", 10.0, [10.0, 50.0, 10.0, 10.0, 10.0, 50.0]),
            test_plane_face("F8", "z", "+Z", 10.0, [10.0, 50.0, 10.0, 50.0, 10.0, 10.0])
        ]);
        let analysis = json!({
            "bounding_box": bbox,
            "faces": faces,
            "pockets": [
                {
                    "id": "pocket-F1",
                    "type": "pocket",
                    "source_region_id": "F1",
                    "side": "+X",
                    "face_selector": ">X",
                    "length": 30.0,
                    "width": 20.0,
                    "depth": 6.0,
                    "floor_coordinate_mm": 54.0,
                    "center": {"x": 54.0, "y": 30.0, "z": 25.0},
                    "boundary_check": {
                        "status": "enclosed",
                        "wall_face_ids": ["F2", "F3", "F4", "F5"]
                    }
                }
            ],
            "slots": []
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let geometry = json!({
            "step_sha256": "closedpocketsha",
            "bounding_box": bbox,
            "machining_part_analysis": {
                "__body__": {
                    "node_id": "__body__",
                    "source_sha256": "closedpocketsha",
                    "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                    "analysis_sha256": analysis_sha256,
                    "analysis": analysis
                }
            },
            "milling_corners": {
                "__body__": {
                    "version": VERSION,
                    "source_step_sha256": "closedpocketsha",
                    "analysis_sha256": analysis_sha256,
                    "part_step_sha256": "closedpocketpart",
                    "pockets": {
                        "pocket-F1": [
                            {"edge_id": 11, "length_mm": 6.0, "turn_deg": 90.0, "walls": [2, 4]},
                            {"edge_id": 12, "length_mm": 6.0, "turn_deg": 90.0, "walls": [2, 5]},
                            {"edge_id": 13, "length_mm": 6.0, "turn_deg": 90.0, "walls": [3, 4]},
                            {"edge_id": 14, "length_mm": 6.0, "turn_deg": 90.0, "walls": [3, 5]}
                        ]
                    },
                    "outline": null,
                    "open_corners": [
                        {"axis": "z", "walls": [6, 7], "edge_id": 90, "turn_deg": 90.0, "length_mm": 40.0, "trihedral": true}
                    ]
                }
            }
        });
        let cutters = standard_corner_cutters();
        let cfg = json!({"material_family": "stainless", "material_grade": "304"});

        let rows = change_rows(&geometry, "__body__", CutterList::Plain(&cutters), &cfg).unwrap();
        let pocket_edges: Vec<i64> = rows
            .iter()
            .filter(|r| r["pocket_id"] == json!("pocket-F1"))
            .filter_map(|r| r["edge_id"].as_i64())
            .collect();
        assert_eq!(
            pocket_edges,
            vec![11, 12, 13, 14],
            "all 4 enclosed blind pocket corners on +X must stay flagged: {rows:?}"
        );
        assert!(
            rows.iter()
                .filter(|r| r["pocket_id"] == json!("pocket-F1"))
                .all(|r| r["made_radius_mm"] == json!(1.0)),
            "6 mm deep closed +X pocket must choose Ø2 (R1 mm): {rows:?}"
        );
        let tri = rows
            .iter()
            .find(|r| r["edge_id"] == json!(90))
            .expect("deep 40 mm trihedral corner E90 must remain flagged");
        assert_eq!(tri["trihedral"], json!(true));
        assert_eq!(tri["made_radius_mm"], json!(5.0), "40 mm deep trihedral corner needs Ø10 (R5 mm): {tri}");
    }
}
