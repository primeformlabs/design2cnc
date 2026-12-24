//! 1:1 Rust port of `backend/app/services/milling_step_document.py` (1444 lines, 74 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! The 2D work is shapely in Python: here the direct `shared::shapely` calls. Object identity (`id()` in Python, for
//! the caches) is the `Rc` address of a `Shape` (`geo`).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::any::Any;
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

/// Python object identity for shapely geometries: a `Shape` is an `Rc` of a `shapely::Geometry` (the one geometry
/// type of the port), so a clone shares the object as a Python reference does and `id()` is its address. Every
/// shapely call is the direct `shared::shapely` call; this module only keeps the identity and the Python idioms.
pub mod geo {
    use crate::shared::prelude::*;
    use crate::shared::shapely::Geometry;
    use std::rc::Rc;

    /// A shapely geometry as a Python reference.
    pub type Shape = Rc<Geometry>;

    pub type Bounds = (f64, f64, f64, f64);

    /// A new Python object of a shapely result.
    pub fn rc(geometry: Geometry) -> Shape {
        Rc::new(geometry)
    }

    /// Python `id(shape)`, `a is b`, `isinstance(shape, Polygon)` and `getattr(shape, "geoms", None)`.
    pub trait Identity {
        fn id(&self) -> usize;
        fn is(&self, other: &Shape) -> bool;
        fn is_polygon(&self) -> bool;
        fn py_geoms(&self) -> ScResult<Option<Vec<Shape>>>;
    }

    impl Identity for Shape {
        fn is_polygon(&self) -> bool {
            is_polygon(self)
        }
        fn py_geoms(&self) -> ScResult<Option<Vec<Shape>>> {
            geoms(self)
        }
        fn id(&self) -> usize {
            Rc::as_ptr(self) as *const () as usize
        }
        fn is(&self, other: &Shape) -> bool {
            Rc::ptr_eq(self, other)
        }
    }

    /// `shapely.ops.unary_union(shapes)` of Python references (an empty list: GEOMETRYCOLLECTION EMPTY).
    pub fn unary_union(shapes: &[Shape]) -> ScResult<Shape> {
        let parts: Vec<Geometry> = shapes.iter().map(|shape| (**shape).clone()).collect();
        Ok(rc(shapely::unary_union(&parts)?))
    }

    /// `MultiPolygon(polygons)` of Python references.
    pub fn multi_polygon(polygons: &[Shape]) -> ScResult<Shape> {
        Ok(rc(Geometry::multi_polygon(polygons.iter().map(|shape| (**shape).clone()).collect())?))
    }

    /// `hasattr(shape, "geoms")`: a multi part geometry or a collection.
    pub fn has_geoms(shape: &Geometry) -> bool {
        matches!(shape.geom_type(), "MultiPoint" | "MultiLineString" | "MultiPolygon" | "GeometryCollection")
    }

    /// `isinstance(shape, Polygon)`.
    pub fn is_polygon(shape: &Geometry) -> bool {
        shape.geom_type() == "Polygon"
    }

    /// `shape.geoms` as Python references; None for a single geometry (no `geoms`).
    pub fn geoms(shape: &Geometry) -> ScResult<Option<Vec<Shape>>> {
        if !has_geoms(shape) {
            return Ok(None);
        }
        Ok(Some(shape.geoms()?.into_iter().map(rc).collect()))
    }

    /// `STRtree(shapes).query(shape)` with no predicate: the indexes of the shapes whose box meets the box of
    /// `shape` (empty shapes are not in the tree). Sorted, as the callers sort them.
    pub fn box_query(boxes: &[Bounds], query: Bounds) -> Vec<usize> {
        let (qx0, qy0, qx1, qy1) = query;
        let mut hits = vec![];
        for (index, &(x0, y0, x1, y1)) in boxes.iter().enumerate() {
            if x0 <= qx1 && x1 >= qx0 && y0 <= qy1 && y1 >= qy0 {
                hits.push(index);
            }
        }
        hits
    }

    /// `[shape] if isinstance(shape, Polygon) else list(getattr(shape, "geoms", []))`
    pub fn polygon_parts(shape: &Shape) -> ScResult<Vec<Shape>> {
        if is_polygon(shape) {
            return Ok(vec![shape.clone()]);
        }
        Ok(geoms(shape)?.unwrap_or_default())
    }

    /// `getattr(shape, "geoms", [shape])`
    pub fn parts_or_self(shape: &Shape) -> ScResult<Vec<Shape>> {
        Ok(geoms(shape)?.unwrap_or_else(|| vec![shape.clone()]))
    }
}

use crate::shared::shapely::{Cap, Geometry, Join};
use geo::{rc, Identity, Shape};

pub type Band = (f64, f64, Shape);

pub const SCHEMA: &str = "milling-steps/v16";
pub const CIRCLE_SEGMENTS: i32 = 16;
pub const CHORD_BANDS: i64 = 12;
pub const DRILL_POINT_DEG: f64 = 118.0;
pub const SIMPLIFY_MM: f64 = 0.05;
pub const SLIVER_MM: f64 = 0.1;
pub const PATH_SIMPLIFY_MM: f64 = 0.3;
pub const PATH_POINTS: usize = 1500;
pub const EPS: f64 = 1e-6;
pub const HOLE_TYPES: [&str; 6] = ["drill", "side_drill", "bore", "side_bore_rough", "side_bore_finish", "mill_cross_hole"];
pub const NO_VOLUME_TYPES: [&str; 6] = ["final_step_geometry", "threading", "countersink", "ream", "ream_hole", "fine_bore"];
pub const SURFACE_TYPE: &str = "surface_finish";
pub const POCKET_TYPES: [&str; 6] = ["pocket", "profile_pocket", "profile_pocket_exact", "slot_mill", "keyway_milling", "circular_pocket"];
pub const WALL_NORMAL: f64 = 0.01;
pub const WALL_TOUCH_MM: f64 = 0.5;
pub const CORNER_ZONE: f64 = 1.5;
pub const CORNER_TURN_DEG: f64 = 0.5;
pub const FIT_MM: f64 = 0.01;
pub const TAPER_BANDS: i64 = 4;
pub const CUSTOMER_DOCUMENT_KEYS: [&str; 7] =
    ["schema", "frame", "origin", "rotation", "part_origin", "stock", "unexplained_share"];
pub const CUSTOMER_STEP_KEYS: [&str; 13] = [
    "id", "number", "setup_rank", "face_selector", "status", "tool_axis", "tool_side", "cut", "left", "stays", "corner",
    "stays_face_ids", "corner_face_ids",
];
/// Minimum practical end-mill diameter (mm) preferred when cleaning oversized roughing corners.
pub const CORNER_REST_MIN_PRACTICAL_MM: f64 = 6.0;
/// Thresholds for the hard volume-balance gate: positive unexplained stock exceeding BOTH limits
/// (when every step has a volume rule) indicates unmachined geometry.
pub const UNEXPLAINED_SHARE_LIMIT: f64 = 0.01;
pub const UNEXPLAINED_MM3_LIMIT: f64 = 500.0;
use crate::milling_end_mill_rule::TOLERANCE_MM as END_MILL_TOLERANCE_MM;

/// `PLANE[axis]` (KeyError for another axis).
pub fn plane(axis: &str) -> ScResult<(&'static str, &'static str)> {
    match axis {
        "z" => Ok(("x", "y")),
        "y" => Ok(("x", "z")),
        "x" => Ok(("y", "z")),
        _ => Err(ScError::key_error(py_repr(&Value::from(axis)))),
    }
}

fn in_plane(axis: &str) -> bool {
    matches!(axis, "x" | "y" | "z")
}

/// The index of an axis in the frame arrays (KeyError for another axis, as the Python dicts).
fn ix(axis: &str) -> ScResult<usize> {
    match axis {
        "x" => Ok(0),
        "y" => Ok(1),
        "z" => Ok(2),
        _ => Err(ScError::key_error(py_repr(&Value::from(axis)))),
    }
}

/// `x or default` for an optional float (`0.0 or d` is `d`).
pub fn or_f(x: Option<f64>, default: f64) -> f64 {
    match x {
        Some(v) if v != 0.0 => v,
        _ => default,
    }
}

/// Python `min(a, b)` and `max(a, b)` on floats (the first one on a tie).
fn pmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
fn pmax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}


/// `sorted(set(values))`: unique by float equality (the first one kept), then in order.
fn sorted_unique(values: impl IntoIterator<Item = f64>) -> Vec<f64> {
    let mut seen: Vec<f64> = vec![];
    for value in values {
        if !seen.iter().any(|item| *item == value) {
            seen.push(value);
        }
    }
    seen.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    seen
}

/// `str(value or "")`
fn str_or_empty(value: &Value) -> String {
    if truthy(value) {
        py_str(value)
    } else {
        String::new()
    }
}

/// `str(text)[-1:].lower()`
fn last_lower(text: &str) -> String {
    text.chars().last().map(|c| c.to_lowercase().collect()).unwrap_or_default()
}

/// The points `(float(p[0]), float(p[1])) for p in points if len(p) >= 2`.
fn xy_points(points: &Value) -> ScResult<Vec<(f64, f64)>> {
    let mut out = vec![];
    for p in as_list(points) {
        let items = as_list(p);
        if items.len() >= 2 {
            out.push((py_float(&items[0])?, py_float(&items[1])?));
        }
    }
    Ok(out)
}

/// `[item for item in items if test(item)]` with a test that can raise.
pub fn try_filter<T>(items: impl IntoIterator<Item = T>, mut test: impl FnMut(&T) -> ScResult<bool>) -> ScResult<Vec<T>> {
    let mut out = vec![];
    for item in items {
        if test(&item)? {
            out.push(item);
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_step_document.py::_number @ d4d9fe37d859
pub fn _number(value: &Value) -> Option<f64> {
    match py_float(value) {
        Ok(number) if number.is_finite() => Some(number),
        _ => None,
    }
}

// py: backend/app/services/milling_step_document.py::_selector @ 927f07febb68
pub fn _selector(value: &Value) -> (&'static str, i64) {
    let text = if truthy(value) { py_str(value) } else { ">Z".to_string() };
    let last = last_lower(&text);
    let axis = match last.as_str() {
        // `"" in "xyz"` is True in Python: an empty text ends at "z" below too.
        "x" => "x",
        "y" => "y",
        _ => "z",
    };
    // `text[-1:].lower() in "xyz"` with an empty text gives "" (true), and then `axis = ""`.
    let axis = if last.is_empty() { "" } else { axis };
    (axis, if text.starts_with('<') { -1 } else { 1 })
}

/// The stock box in the frame of the part faces.
pub struct Frame {
    pub centre: [f64; 3],
    pub origin: [f64; 3],
    pub low: [f64; 3],
    pub high: [f64; 3],
    pub part_low: [f64; 3],
    pub part_high: [f64; 3],
    pub volume: f64,
    pub along: Option<&'static str>,
    pub radius: f64,
}

impl Frame {
    // py: backend/app/services/milling_step_document.py::Frame.__init__ @ dc7a533517af
    pub fn __init__(stock: &Value, envelope: &Value) -> ScResult<Frame> {
        let centre_v = or(get(envelope, "center_mm"), &NONE);
        let offset = or_f(_number(get_path(stock, &["datums", "stock_center_offset_mm"])), 0.0);
        let mut centre = [0.0; 3];
        for (i, axis) in ["x", "y", "z"].iter().enumerate() {
            centre[i] = or_f(_number(get(centre_v, axis)), 0.0);
        }
        let origin = centre;
        centre[2] += offset;
        let mut sizes = [
            or_f(_number(get(stock, "length")), 0.0),
            or_f(_number(get(stock, "width")), 0.0),
            or_f(_number(get(stock, "height")), 0.0),
        ];
        let along = str_or_empty(get(stock, "axis")).to_lowercase();
        if along == "y" || along == "z" {
            let k = ix(&along)?;
            let x = sizes[0];
            sizes[0] = sizes[k];
            sizes[k] = x;
        }
        let part = [
            or_f(_number(get(envelope, "length")), sizes[0]),
            or_f(_number(get(envelope, "width")), sizes[1]),
            or_f(_number(get(envelope, "height")), sizes[2]),
        ];
        let mut frame = Frame {
            centre,
            origin,
            low: [0.0; 3],
            high: [0.0; 3],
            part_low: [0.0; 3],
            part_high: [0.0; 3],
            volume: sizes[0] * sizes[1] * sizes[2],
            along: None,
            radius: 0.0,
        };
        for i in 0..3 {
            frame.low[i] = centre[i] - sizes[i] / 2.0;
            frame.high[i] = centre[i] + sizes[i] / 2.0;
            frame.part_low[i] = origin[i] - part[i] / 2.0;
            frame.part_high[i] = origin[i] + part[i] / 2.0;
        }
        let diameter = _number(get(stock, "diameter"));
        let round_bar = str_or_empty(get(stock, "stock_form")) == "round_bar";
        if round_bar && in_plane(&along) && diameter.map(|d| d != 0.0 && d > EPS).unwrap_or(false) {
            let along: &'static str = match along.as_str() {
                "x" => "x",
                "y" => "y",
                _ => "z",
            };
            frame.along = Some(along);
            frame.radius = diameter.unwrap() / 2.0;
            frame.volume = std::f64::consts::PI * (frame.radius * frame.radius) * sizes[ix(along)?];
        }
        Ok(frame)
    }

    // py: backend/app/services/milling_step_document.py::Frame.section @ 9396511b0260
    pub fn section(&self, axis: &str) -> ScResult<Shape> {
        if self.along.is_some() && Some(axis) == self.along {
            let (u, v) = plane(axis)?;
            return Ok(rc(rc(Geometry::point(self.centre[ix(u)?], self.centre[ix(v)?])?).buffer(self.radius, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?));
        }
        self.rect(axis)
    }

    // py: backend/app/services/milling_step_document.py::Frame.rect @ d2a3f361ec58
    pub fn rect(&self, axis: &str) -> ScResult<Shape> {
        let (u, v) = plane(axis)?;
        let (u, v) = (ix(u)?, ix(v)?);
        Ok(rc(shapely::box_(self.low[u], self.low[v], self.high[u], self.high[v], true)?))
    }

    // py: backend/app/services/milling_step_document.py::Frame.entry @ 386054e6c94d
    pub fn entry(&self, axis: &str, side: i64) -> ScResult<f64> {
        let i = ix(axis)?;
        Ok(if side < 0 { self.low[i] } else { self.high[i] })
    }
}

/// A 2D outline in the plane across ``axis`` and a range along it.
#[derive(Clone)]
pub struct Prism {
    pub axis: String,
    pub shape: Shape,
    pub low: f64,
    pub high: f64,
    pub stays: bool,
    pub face: Option<String>,
}

impl Prism {
    // py: backend/app/services/milling_step_document.py::Prism.__init__ @ b55092ceb564
    pub fn __init__(axis: &str, shape: Shape, low: f64, high: f64, stays: bool, face: Option<String>) -> Prism {
        Prism { axis: axis.to_string(), shape, low: pmin(low, high), high: pmax(low, high), stays, face }
    }

    // py: backend/app/services/milling_step_document.py::Prism.z_bands @ 2669f38798c5
    pub fn z_bands(&self) -> ScResult<Vec<Band>> {
        if self.shape.is_empty()? || self.high - self.low <= EPS {
            return Ok(vec![]);
        }
        if self.axis == "z" {
            return Ok(vec![(self.low, self.high, self.shape.clone())]);
        }
        let bounds = self.shape.bounds()?;
        let (z_low, z_high) = (bounds.1, bounds.3);
        let area = self.shape.area()?;
        let straight = (area - rc(self.shape.envelope()?).area()?).abs() <= 1e-6 * pmax(area, 1.0);
        let edges: Vec<f64> = if straight {
            vec![z_low, z_high]
        } else {
            (0..=CHORD_BANDS).map(|index| z_low + (z_high - z_low) * index as f64 / CHORD_BANDS as f64).collect()
        };
        let mut bands = vec![];
        for pair in edges.windows(2) {
            let (z0, z1) = (pair[0], pair[1]);
            let middle = (z0 + z1) / 2.0;
            let line = rc(Geometry::line_string(&[(bounds.0 - 1.0, middle), (bounds.2 + 1.0, middle)])?);
            let mut pieces = vec![];
            let cut = rc(self.shape.intersection(&line)?);
            for part in geo::parts_or_self(&cut)? {
                if part.is_empty()? || part.length()? <= EPS {
                    continue;
                }
                let pb = part.bounds()?;
                let (a, b) = (pb.0, pb.2);
                pieces.push(if self.axis == "y" {
                    rc(shapely::box_(a, self.low, b, self.high, true)?)
                } else {
                    rc(shapely::box_(self.low, a, self.high, b, true)?)
                });
            }
            if !pieces.is_empty() {
                bands.push((z0, z1, geo::unary_union(&pieces)?));
            }
        }
        Ok(bands)
    }
}

/// The remaining stock as z bands of xy outlines.
pub struct Ledger {
    /// The union of each set of band outlines (``material``), with the outlines (kept alive for their ids).
    pub materials: RefCell<HashMap<Vec<usize>, (Vec<Shape>, Shape)>>,
    pub bands: Vec<Band>,
}

impl Ledger {
    // py: backend/app/services/milling_step_document.py::Ledger.__init__ @ 78dd5b8dc221
    pub fn __init__(frame: &Frame) -> ScResult<Ledger> {
        let mut ledger = Ledger {
            materials: RefCell::new(HashMap::new()),
            bands: vec![(frame.low[2], frame.high[2], frame.rect("z")?)],
        };
        if let Some(along) = frame.along {
            let i = ix(along)?;
            let bar = Prism::__init__(along, frame.section(along)?, frame.low[i], frame.high[i], false, None).z_bands()?;
            ledger.bands = bar;
        }
        Ok(ledger)
    }

    // py: backend/app/services/milling_step_document.py::Ledger._split @ c9fc9f9c12c8
    pub fn _split(&mut self, z: f64) {
        for index in 0..self.bands.len() {
            let (z0, z1, shape) = self.bands[index].clone();
            if z0 + EPS < z && z < z1 - EPS {
                self.bands.splice(index..index + 1, [(z0, z, shape.clone()), (z, z1, shape)]);
                return;
            }
        }
    }

    // py: backend/app/services/milling_step_document.py::Ledger.take @ e80d6f69b3aa
    pub fn take(&mut self, prism: &Prism) -> ScResult<Vec<Band>> {
        let mut removed = vec![];
        for (z0, z1, shape) in prism.z_bands()? {
            self._split(z0);
            self._split(z1);
            // The bands split from one band share its outline: cut each outline once (#1623).
            let mut done: HashMap<usize, (Shape, Shape, Shape)> = HashMap::new();
            for band in self.bands.iter_mut() {
                if band.0 >= z0 - EPS && band.1 <= z1 + EPS && band.1 - band.0 > EPS {
                    let key = band.2.id();
                    if !done.contains_key(&key) {
                        let cut = rc(band.2.intersection(&shape)?);
                        let rest = if cut.area()? > EPS { rc(band.2.difference(&shape)?) } else { band.2.clone() };
                        done.insert(key, (band.2.clone(), cut, rest));
                    }
                    let (_, cut, rest) = done[&key].clone();
                    if cut.area()? > EPS {
                        band.2 = rest;
                        removed.push((band.0, band.1, cut));
                    }
                }
            }
        }
        Ok(_merge_bands(removed)?)
    }

    // py: backend/app/services/milling_step_document.py::Ledger.clip @ 7ced913516ba
    pub fn clip(&self, bands: &[Band]) -> ScResult<Vec<Band>> {
        let edges = sorted_unique(
            bands.iter().flat_map(|(z0, z1, _)| [*z0, *z1]).chain(self.bands.iter().flat_map(|(b0, b1, _)| [*b0, *b1])),
        );
        let mut result = vec![];
        let mut unions: HashMap<Vec<usize>, Shape> = HashMap::new();
        let mut cuts: HashMap<(Vec<usize>, usize), Shape> = HashMap::new();
        for pair in edges.windows(2) {
            let (z0, z1) = (pair[0], pair[1]);
            if z1 - z0 <= EPS {
                continue;
            }
            let middle = (z0 + z1) / 2.0;
            let covered: Vec<usize> = bands
                .iter()
                .enumerate()
                .filter(|(_, (a, b, _))| a - EPS <= middle && middle <= b + EPS)
                .map(|(index, _)| index)
                .collect();
            let remaining = self.bands.iter().find(|(a, b, _)| a - EPS <= middle && middle <= b + EPS).map(|item| &item.2);
            let remaining = match remaining {
                Some(shape) if !covered.is_empty() => shape,
                _ => continue,
            };
            if !unions.contains_key(&covered) {
                let shapes: Vec<Shape> = covered.iter().map(|index| bands[*index].2.clone()).collect();
                unions.insert(covered.clone(), geo::unary_union(&shapes)?);
            }
            let key = (covered.clone(), remaining.id());
            if !cuts.contains_key(&key) {
                let cut = rc(remaining.intersection(&unions[&covered])?);
                cuts.insert(key.clone(), cut);
            }
            if cuts[&key].area()? > EPS {
                result.push((z0, z1, cuts[&key].clone()));
            }
        }
        Ok(_merge_bands(result)?)
    }

    // py: backend/app/services/milling_step_document.py::Ledger.material @ c1a434bbdd2a
    pub fn material(&self, low: f64, high: f64) -> ScResult<Shape> {
        let shapes: Vec<Shape> =
            try_filter(self.bands.iter(), |(z0, z1, shape)| Ok(*z1 > low + EPS && *z0 < high - EPS && !shape.is_empty()?))?
                .into_iter()
                .map(|(_, _, shape)| shape.clone())
                .collect();
        let key: Vec<usize> = shapes.iter().map(|shape| shape.id()).collect();
        if let Some((_, union)) = self.materials.borrow().get(&key) {
            return Ok(union.clone());
        }
        let union = if shapes.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&shapes)? };
        self.materials.borrow_mut().insert(key, (shapes, union.clone()));
        Ok(union)
    }

    // py: backend/app/services/milling_step_document.py::Ledger.overlap @ 35a953dbc2b6
    pub fn overlap(&self, bands: &[Band]) -> ScResult<PySum> {
        Ok(_volume(&self.clip(bands)?)?)
    }

    // py: backend/app/services/milling_step_document.py::Ledger.volume @ 6f05677fd27b
    pub fn volume(&self) -> ScResult<PySum> {
        Ok(_volume(&self.bands)?)
    }
}

/// One entry of the document cache: the objects of its key (kept alive for their ids) and the value.
type MemoEntry = (Vec<Shape>, Rc<dyn Any>);

/// The part faces of one step document by id, with the outlines and part sections that its steps read again and
/// again. ``cache`` is None for a plain dict of faces (no cache).
pub struct PartFaces {
    pub faces: IndexMap<String, Value>,
    pub cache: Option<RefCell<HashMap<String, MemoEntry>>>,
}

impl PartFaces {
    // py: backend/app/services/milling_step_document.py::PartFaces.__init__ @ d3a1312e9963
    pub fn __init__(faces: IndexMap<String, Value>) -> PartFaces {
        PartFaces { faces, cache: Some(RefCell::new(HashMap::new())) }
    }

    /// A plain dict of faces: no cache.
    pub fn plain(faces: IndexMap<String, Value>) -> PartFaces {
        PartFaces { faces, cache: None }
    }

    pub fn get(&self, key: &str) -> Option<&Value> {
        self.faces.get(key)
    }
}

/// An object of a cache key: a face of the document (by its place) or a shape (by its id).
pub enum MemoObj<'a> {
    Face(&'a Value),
    Shape(&'a Shape),
}

// py: backend/app/services/milling_step_document.py::_memo @ 010e21388678
pub fn _memo<T: 'static>(
    faces: &PartFaces,
    objects: &[MemoObj],
    key: &str,
    make: impl FnOnce() -> ScResult<T>,
) -> ScResult<Rc<T>> {
    let cache = match &faces.cache {
        None => return Ok(Rc::new(make()?)),
        Some(cache) => cache,
    };
    let mut full = key.to_string();
    let mut keep = vec![];
    for item in objects {
        let id = match item {
            MemoObj::Face(face) => *face as *const Value as usize,
            MemoObj::Shape(shape) => {
                keep.push((*shape).clone());
                shape.id()
            }
        };
        full.push_str(&format!("|{id}"));
    }
    if let Some((_, value)) = cache.borrow().get(&full) {
        if let Ok(found) = value.clone().downcast::<T>() {
            return Ok(found);
        }
    }
    let value = Rc::new(make()?);
    cache.borrow_mut().insert(full, (keep, value.clone() as Rc<dyn Any>));
    Ok(value)
}

// py: backend/app/services/milling_step_document.py::_same @ 05c19c8adfd3
pub fn _same(a: &Shape, b: &Shape) -> ScResult<bool> {
    if a.is(b) {
        return Ok(true);
    }
    let (aa, ba) = (a.area()?, b.area()?);
    if (aa - ba).abs() > 1e-6 * pmax(aa, 1.0) || a.bounds()? != b.bounds()? {
        return Ok(false);
    }
    Ok(a.equals_exact(b, 1e-6)? || rc((a).normalize()?).equals_exact(&rc((b).normalize()?), 1e-6)?)
}

// py: backend/app/services/milling_step_document.py::_merge_bands @ 944e0571f848
pub fn _merge_bands(bands: Vec<Band>) -> ScResult<Vec<Band>> {
    let mut sorted = bands;
    sorted.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut merged: Vec<Band> = vec![];
    for (z0, z1, shape) in sorted {
        if let Some(last) = merged.last_mut() {
            if (last.1 - z0).abs() <= EPS && _same(&last.2, &shape)? {
                last.1 = z1;
                continue;
            }
        }
        merged.push((z0, z1, shape));
    }
    Ok(merged)
}

/// The result of a Python `sum(...)` of floats: the int 0 when it has no terms, else a float.
/// `round(0, 1)` stays the int 0, so a JSON value of an empty sum is `0`, not `0.0`.
#[derive(Clone, Copy, Debug)]
pub struct PySum {
    pub value: f64,
    pub empty: bool,
}

impl PySum {
    /// `round(sum, digits)` as its JSON value.
    pub fn rounded(self, digits: i32) -> Value {
        if self.empty {
            json!(0)
        } else {
            num_f(py_round(self.value, digits))
        }
    }
}

// py: backend/app/services/milling_step_document.py::_volume @ 56e2478edc73
pub fn _volume(bands: &[Band]) -> ScResult<PySum> {
    let mut total = 0.0;
    for (z0, z1, shape) in bands {
        total += (z1 - z0) * shape.area()?;
    }
    Ok(PySum { value: total, empty: bands.is_empty() })
}

/// The rings of the loops of a face (each `Polygon(points).buffer(0)` with an area).
fn loop_rings(face: &Value) -> ScResult<Vec<Shape>> {
    let mut rings = vec![];
    for lp in as_list(get(face, "loops")) {
        let points = xy_points(get(lp, "points"))?;
        if points.len() >= 3 {
            let ring = rc(rc(Geometry::polygon(&points, &[])?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
            if ring.area()? > EPS {
                rings.push(ring);
            }
        }
    }
    Ok(rings)
}

/// Stable sort of shapes by area, largest first (`sort(key=area, reverse=True)`).
fn sort_by_area_desc(rings: &mut Vec<Shape>) -> ScResult<()> {
    let mut keyed: Vec<(f64, Shape)> = rings.drain(..).map(|ring| Ok((ring.area()?, ring))).collect::<ScResult<_>>()?;
    keyed.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    rings.extend(keyed.into_iter().map(|(_, ring)| ring));
    Ok(())
}

fn _face_matches_axis(face: &Value, axis: &str) -> bool {
    let f_axis = str_or_empty(get(face, "axis"));
    if f_axis == axis {
        return true;
    }
    if f_axis.is_empty() {
        return last_lower(&str_or_empty(get(face, "side"))) == axis;
    }
    false
}

// py: backend/app/services/milling_step_document.py::_loops_polygon @ adcc13ecafae
pub fn _loops_polygon(face: &Value, axis: &str) -> ScResult<Option<Shape>> {
    let (u, v) = plane(axis)?;
    if _face_matches_axis(face, axis) {
        let mut rings = loop_rings(face)?;
        if !rings.is_empty() {
            sort_by_area_desc(&mut rings)?;
            let mut shape = rings[0].clone();
            for inner in &rings[1..] {
                shape = rc(shape.difference(inner)?);
            }
            return Ok(Some(shape));
        }
    }
    let bounds = or(get(face, "bbox"), &NONE);
    let values = [
        _number(get(bounds, &format!("{u}_min"))),
        _number(get(bounds, &format!("{v}_min"))),
        _number(get(bounds, &format!("{u}_max"))),
        _number(get(bounds, &format!("{v}_max"))),
    ];
    if let [Some(a), Some(b), Some(c), Some(d)] = values {
        if c > a && d > b {
            return Ok(Some(rc(shapely::box_(a, b, c, d, true)?)));
        }
    }
    Ok(None)
}

// py: backend/app/services/milling_step_document.py::_outer_polygon @ c21d5b998462
pub fn _outer_polygon(face: &Value, axis: &str) -> ScResult<Option<Shape>> {
    if _face_matches_axis(face, axis) {
        let rings = loop_rings(face)?;
        if !rings.is_empty() {
            let areas = rings.iter().map(|ring| ring.area()).collect::<ScResult<Vec<f64>>>()?;
            return Ok(py_max_by_key(rings.into_iter().zip(areas), |(_, area)| PyFloat(*area)).map(|(ring, _)| ring));
        }
    }
    _loops_polygon(&json!({"bbox": get(face, "bbox")}), axis)
}

// py: backend/app/services/milling_step_document.py::_face_outer @ 447bfc0f1783
pub fn _face_outer(faces: &PartFaces, face: &Value, axis: &str) -> ScResult<Option<Shape>> {
    Ok((*_memo(faces, &[MemoObj::Face(face)], &format!("outer|{axis}"), || _outer_polygon(face, axis))?).clone())
}

// py: backend/app/services/milling_step_document.py::_inner_rings @ 3d1c0a252aa6
// py-suspect-ok: the loop is `loop_rings`, the sort `sort_by_area_desc`
pub fn _inner_rings(face: &Value) -> ScResult<Vec<Shape>> {
    let mut rings = loop_rings(face)?;
    sort_by_area_desc(&mut rings)?;
    Ok(rings.into_iter().skip(1).collect())
}

/// Pre-indexed horizontal internal floor-fillet candidate for `_level_prisms` along one axis.
pub struct FloorFilletCandidate {
    pub key: String,
    pub o_lo: f64,
    pub o_hi: f64,
    pub radius: f64,
    pub c_axis: Option<f64>,
    pub bounds_2d: geo::Bounds,
}

/// Pre-indexed below-floor edge-extension candidate (chamfer/non-plane) for `_level_prisms` along one axis.
pub struct EdgeExtensionCandidate {
    pub key: String,
    pub o_lo: f64,
    pub o_hi: f64,
    pub bounds_2d: geo::Bounds,
}

#[inline]
fn bounds_2d_overlap(a: geo::Bounds, b: geo::Bounds) -> bool {
    a.0 <= b.2 && a.2 >= b.0 && a.1 <= b.3 && a.3 >= b.1
}

/// The faces of a document seen along one axis, made once (#1654).
pub struct AxisFaces {
    /// (face key, level, outline) of each plane face across the axis.
    pub across: Vec<(String, f64, Shape)>,
    pub levels: Vec<(f64, f64)>,
    pub section: Vec<(f64, f64, Shape)>,
    /// (face key, box outline) of each sloped plane.
    pub sloped: Vec<(String, Shape)>,
    /// The boxes of the ``across`` outlines (``STRtree``).
    pub tree: Vec<geo::Bounds>,
    pub sloped_tree: Vec<geo::Bounds>,
    pub level_values: Vec<f64>,
    pub section_low: Vec<f64>,
    pub section_high: Vec<f64>,
    /// Pre-indexed internal horizontal cylinder candidates for `_level_prisms`.
    pub floor_fillets: Vec<FloorFilletCandidate>,
    /// Pre-indexed sloped-plane / non-plane edge-extension candidates for `_level_prisms`.
    pub edge_extensions: Vec<EdgeExtensionCandidate>,
}

fn tree_boxes(shapes: impl Iterator<Item = Shape>) -> ScResult<Vec<geo::Bounds>> {
    shapes
        .map(|shape| Ok(if shape.is_empty()? { (f64::NAN, f64::NAN, f64::NAN, f64::NAN) } else { shape.bounds()? }))
        .collect()
}

impl AxisFaces {
    // py: backend/app/services/milling_step_document.py::AxisFaces.__init__ @ b22c4d13d2b1
    pub fn __init__(faces: &PartFaces, axis: &str) -> ScResult<AxisFaces> {
        let mut me = AxisFaces {
            across: vec![],
            levels: vec![],
            section: vec![],
            sloped: vec![],
            tree: vec![],
            sloped_tree: vec![],
            level_values: vec![],
            section_low: vec![],
            section_high: vec![],
            floor_fillets: vec![],
            edge_extensions: vec![],
        };
        let (u_ax, v_ax) = plane(axis)?;
        let u_min_k = format!("{u_ax}_min");
        let u_max_k = format!("{u_ax}_max");
        let v_min_k = format!("{v_ax}_min");
        let v_max_k = format!("{v_ax}_max");
        let ax_min_k = format!("{axis}_min");
        let ax_max_k = format!("{axis}_max");
        for (key, face) in faces.faces.iter() {
            let bounds = or(get(face, "bbox"), &NONE);
            let low = _number(get(bounds, &ax_min_k));
            let high = _number(get(bounds, &ax_max_k));
            let is_plane = py_eq(get(face, "type"), &json!("plane"));
            let across = is_plane && last_lower(&str_or_empty(get(face, "side"))) == axis;
            if across {
                let height = _face_level(face, axis);
                let outline = _face_outer(faces, face, axis)?;
                if let (Some(height), Some(outline)) = (height, outline) {
                    me.across.push((key.clone(), height, outline));
                }
                for value in [low, high].into_iter().flatten() {
                    me.levels.push((value, py_round(value, 3)));
                }
            }
            let (low, high) = match (low, high) {
                (Some(l), Some(h)) => (l, h),
                _ => continue,
            };
            // Pre-index `_level_prisms` candidates once per axis with 2D AABBs.
            if let (Some(u0), Some(v0), Some(u1), Some(v1)) = (
                _number(get(bounds, &u_min_k)),
                _number(get(bounds, &v_min_k)),
                _number(get(bounds, &u_max_k)),
                _number(get(bounds, &v_max_k)),
            ) {
                if u1 > u0 && v1 > v0 {
                    let b2d = (u0, v0, u1, v1);
                    let kind = str_or_empty(get(face, "type"));
                    let mut is_floor_fillet = false;
                    if kind == "cylinder" && get_str(face, "material_side") == Some("internal") {
                        let cyl_axis = crate::face_check::_cardinal(get(face, "axis"));
                        let r = _number(get(get(face, "analytic_geometry"), "radius_mm"))
                            .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0))
                            .unwrap_or(0.0);
                        if cyl_axis.is_some_and(|ca| ca != axis) && r > 0.05 {
                            me.floor_fillets.push(FloorFilletCandidate {
                                key: key.clone(),
                                o_lo: low,
                                o_hi: high,
                                radius: r,
                                c_axis: _number(get(get(face, "center"), axis)),
                                bounds_2d: b2d,
                            });
                            is_floor_fillet = true;
                        }
                    }
                    let include_edge_ext = if is_plane {
                        let normal = or(get(face, "outward_normal"), get(face, "normal"));
                        let n_along = if is_dict(normal) { _number(get(normal, axis)) } else { None };
                        matches!(n_along, Some(n) if n.abs() >= WALL_NORMAL && n.abs() < 0.999)
                    } else {
                        true
                    };
                    if include_edge_ext {
                        let _ = is_floor_fillet;
                        me.edge_extensions.push(EdgeExtensionCandidate {
                            key: key.clone(),
                            o_lo: low,
                            o_hi: high,
                            bounds_2d: b2d,
                        });
                    }
                }
            }
            if (is_plane && !across && _wall(face, axis))
                || (py_eq(get(face, "type"), &json!("cylinder")) && str_or_empty(get(face, "axis_name")) == axis)
            {
                continue; // a wall: the faces across the axis give the outline
            }
            let outline = if across {
                _face_outer(faces, face, axis)?
            } else {
                (*_memo(faces, &[MemoObj::Face(face)], &format!("box|{axis}"), || {
                    _loops_polygon(&json!({"bbox": bounds}), axis)
                })?)
                .clone()
            };
            if let Some(outline) = outline {
                if outline.area()? > EPS {
                    me.section.push((low, high, outline.clone()));
                    if is_plane && !across {
                        me.sloped.push((key.clone(), outline));
                    }
                }
            }
        }
        me.tree = tree_boxes(me.across.iter().map(|item| item.2.clone()))?;
        me.sloped_tree = tree_boxes(me.sloped.iter().map(|item| item.1.clone()))?;
        me.levels.sort_by(|a, b| {
            a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal).then(a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
        });
        me.level_values = me.levels.iter().map(|item| item.0).collect();
        me.section_low = me.section.iter().map(|item| item.0).collect();
        me.section_high = me.section.iter().map(|item| item.1).collect();
        Ok(me)
    }
}

// py: backend/app/services/milling_step_document.py::_wall @ 2bfbbada9352
pub fn _wall(face: &Value, axis: &str) -> bool {
    let normal = get(face, "normal");
    let value = if is_dict(normal) { _number(get(normal, axis)) } else { None };
    match value {
        None => true,
        Some(value) => value.abs() < WALL_NORMAL,
    }
}

// py: backend/app/services/milling_step_document.py::_axis_faces @ f29a45055e4e
pub fn _axis_faces(faces: &PartFaces, axis: &str) -> ScResult<Rc<AxisFaces>> {
    _memo(faces, &[], &format!("axis-faces|{axis}"), || AxisFaces::__init__(faces, axis))
}

// py: backend/app/services/milling_step_document.py::_tops @ 7df88eb833ba
pub fn _tops(face: &Value, faces: &PartFaces, axis: &str, outward: i64) -> ScResult<Vec<(f64, Shape)>> {
    Ok((*_memo(faces, &[MemoObj::Face(face)], &format!("tops|{axis}|{outward}"), || {
        _find_tops(face, faces, axis, outward)
    })?)
    .clone())
}

// py: backend/app/services/milling_step_document.py::_find_tops @ 6bacec64239b
pub fn _find_tops(face: &Value, faces: &PartFaces, axis: &str, outward: i64) -> ScResult<Vec<(f64, Shape)>> {
    let floor = _near_level(face, axis, outward);
    let outer = _face_outer(faces, face, axis)?;
    let (floor, outer) = match (floor, outer) {
        (Some(f), Some(o)) => (f, o),
        _ => return Ok(vec![]),
    };
    let index = _axis_faces(faces, axis)?;
    let outer_bounds = outer.bounds()?;
    let mut tops = vec![];
    for position in geo::box_query(&index.tree, outer_bounds) {
        let (other_key, _, outline) = &index.across[position];
        let other = &faces.faces[other_key];
        let mut outline = outline.clone();
        let height = _near_level(other, axis, outward);
        let mut height = match height {
            Some(h) if !std::ptr::eq(other, face) && (h - floor) * outward as f64 > EPS => h,
            _ => continue,
        };
        let is_ceiling = _ceiling(other, axis, outward);
        if is_ceiling {
            height = f64::INFINITY * outward as f64;
        }
        if _face_matches_axis(other, axis) {
            let rings = _memo(faces, &[MemoObj::Face(other)], "inner", || _inner_rings(other))?;
            if !rings.is_empty() {
                let mut face_mat_opt: Option<Rc<Option<Shape>>> = None;
                for ring in rings.iter() {
                    // Gate expensive GEOS buffer + intersection behind cheap 2D AABB overlap check.
                    let rb = ring.bounds()?;
                    let rb_pad = (
                        rb.0 - SIMPLIFY_MM,
                        rb.1 - SIMPLIFY_MM,
                        rb.2 + SIMPLIFY_MM,
                        rb.3 + SIMPLIFY_MM,
                    );
                    if !bounds_2d_overlap(rb_pad, outer_bounds) {
                        continue;
                    }
                    let may_contain = rb_pad.0 <= outer_bounds.0
                        && rb_pad.1 <= outer_bounds.1
                        && rb_pad.2 >= outer_bounds.2
                        && rb_pad.3 >= outer_bounds.3;
                    let contains_outer = may_contain
                        && rc(ring.buffer(SIMPLIFY_MM, 16, Cap::Round, Join::Round, 5.0)?).contains(&outer)?;
                    let exposes_floor = if !contains_outer && !is_ceiling && bounds_2d_overlap(rb, outer_bounds) {
                        let face_mat = match &face_mat_opt {
                            Some(m) => m,
                            None => {
                                let m = _memo(faces, &[MemoObj::Face(face)], &format!("loops|{axis}"), || {
                                    _loops_polygon(face, axis)
                                })?;
                                face_mat_opt = Some(m);
                                face_mat_opt.as_ref().unwrap()
                            }
                        };
                        face_mat.as_ref().as_ref().map_or(false, |m| {
                            rc(m.intersection(ring).unwrap_or_else(|_| Geometry::empty_polygon().unwrap()))
                                .area()
                                .unwrap_or(0.0)
                                > EPS
                        })
                    } else {
                        false
                    };
                    if contains_outer || exposes_floor {
                        outline = rc(outline.difference(ring)?);
                    }
                }
            }
        }
        if !outline.is_empty()? && bounds_2d_overlap(outline.bounds()?, outer_bounds) && rc(outline.intersection(&outer)?).area()? > EPS {
            tops.push((height, outline));
        }
    }
    Ok(tops)
}

// py: backend/app/services/milling_step_document.py::_sloped_tops @ c029fd70082c
pub fn _sloped_tops(face: &Value, faces: &PartFaces, axis: &str, outward: i64) -> ScResult<Vec<(f64, Shape)>> {
    let find = || -> ScResult<Vec<(f64, Shape)>> {
        let floor = _near_level(face, axis, outward);
        let outer = _face_outer(faces, face, axis)?;
        let (floor, outer) = match (floor, outer) {
            (Some(f), Some(o)) => (f, o),
            _ => return Ok(vec![]),
        };
        let index = _axis_faces(faces, axis)?;
        let mut tops = vec![];
        for position in geo::box_query(&index.sloped_tree, outer.bounds()?) {
            let (other_key, outline) = &index.sloped[position];
            let other = &faces.faces[other_key];
            let height = match _near_level(other, axis, outward) {
                Some(h) if !std::ptr::eq(other, face) && (h - floor) * outward as f64 > EPS => h,
                _ => continue,
            };
            if rc(outline.intersection(&outer)?).area()? > EPS {
                tops.push((height, outline.clone()));
            }
        }
        Ok(tops)
    };
    Ok((*_memo(faces, &[MemoObj::Face(face)], &format!("sloped-tops|{axis}|{outward}"), find)?).clone())
}

// py: backend/app/services/milling_step_document.py::_level_prisms @ 31892e5e49de
pub fn _level_prisms(face: &Value, faces: &PartFaces, frame: &Frame, axis: &str, side: i64) -> ScResult<Vec<Prism>> {
    let floor = _near_level(face, axis, side);
    let outer = _face_outer(faces, face, axis)?;
    let (floor, outer) = match (floor, outer) {
        (Some(f), Some(o)) => (f, o),
        _ => return Ok(vec![]),
    };
    let outward = side;
    let mut outer = outer;
    // Include outer edge-break chamfers/fillets sitting strictly below `floor` adjoining `outer`
    // (e.g. a 2 mm edge chamfer on a stepped plate/jaw/flange rim) so `level_rough` clears the
    // open air above the chamfer instead of leaving a phantom perimeter wall in the stock ledger.
    let mut edge_extensions: Vec<Shape> = vec![];
    // Horizontal concave internal floor fillets bordering `outer` at `floor` (e.g. R1.2 mm fillets
    // running along both bottom edges of a narrow 5 mm or 20 mm longitudinal channel, d2o#2333).
    // Above the fillet top (`[floor + r, entry]` for outward > 0), the full channel width is open
    // air and must be cleared by `level_rough` so narrow channels do not collapse under cutter
    // erosion, while `[floor, floor + r]` stays at the true flat floor width and `op57_bull_nose_fillet`
    // clears the bottom fillet cusps.
    let mut floor_fillet_extensions: Vec<(f64, Shape)> = vec![];
    let near_outer = rc(outer.buffer(WALL_TOUCH_MM, 16, Cap::Round, Join::Round, 5.0)?);
    let near_bounds = near_outer.bounds()?;
    let part_bounds = _part_rect(frame, axis)?;
    let part_bounds_2d = part_bounds.bounds()?;
    let entry = frame.entry(axis, side)?;
    let index = _axis_faces(faces, axis)?;

    // Track keys already consumed as upward-facing floor fillets so they are not re-added as below-floor extensions.
    let mut consumed_fillets: std::collections::HashSet<&str> = std::collections::HashSet::new();
    for cand in &index.floor_fillets {
        let other = &faces.faces[&cand.key];
        if std::ptr::eq(other, face) {
            continue;
        }
        // Cheap 2D AABB overlap gate before any GEOS polygon construction or boolean ops.
        if !bounds_2d_overlap(cand.bounds_2d, near_bounds)
            || !bounds_2d_overlap(cand.bounds_2d, part_bounds_2d)
        {
            continue;
        }
        let (o_lo, o_hi, r, c_axis) = (cand.o_lo, cand.o_hi, cand.radius, cand.c_axis);
        let mid_axis = (o_lo + o_hi) / 2.0;
        let sits_on_floor_upward = if outward > 0 {
            o_lo >= floor - WALL_TOUCH_MM
                && o_lo <= floor + SIMPLIFY_MM
                && o_hi > floor + EPS
                && o_hi <= floor + r * 1.25 + SIMPLIFY_MM
                && o_hi < entry - EPS
                && c_axis.map_or(true, |c| c >= o_hi - 0.15 && c > mid_axis)
        } else {
            o_hi <= floor + WALL_TOUCH_MM
                && o_hi >= floor - SIMPLIFY_MM
                && o_lo < floor - EPS
                && o_lo >= floor - r * 1.25 - SIMPLIFY_MM
                && o_lo > entry + EPS
                && c_axis.map_or(true, |c| c <= o_lo + 0.15 && c < mid_axis)
        };
        if sits_on_floor_upward {
            consumed_fillets.insert(cand.key.as_str());
            let (u0, v0, u1, v1) = cand.bounds_2d;
            let foot = rc(shapely::box_(u0, v0, u1, v1, true)?);
            let clipped = rc(foot.intersection(&part_bounds)?);
            if clipped.area()? > EPS && clipped.intersects(&near_outer)? {
                let fillet_top = if outward > 0 { o_hi } else { o_lo };
                floor_fillet_extensions.push((fillet_top, clipped));
            }
        }
    }

    for cand in &index.edge_extensions {
        if consumed_fillets.contains(cand.key.as_str()) {
            continue;
        }
        let other = &faces.faces[&cand.key];
        if std::ptr::eq(other, face) {
            continue;
        }
        let (o_lo, o_hi) = (cand.o_lo, cand.o_hi);
        let strictly_below = if outward > 0 {
            o_hi <= floor + SIMPLIFY_MM && o_hi >= floor - WALL_TOUCH_MM && o_lo < floor - EPS
        } else {
            o_lo >= floor - SIMPLIFY_MM && o_lo <= floor + WALL_TOUCH_MM && o_hi > floor + EPS
        };
        if !strictly_below {
            continue;
        }
        // Cheap 2D AABB overlap gate before any GEOS polygon construction or boolean ops.
        if !bounds_2d_overlap(cand.bounds_2d, near_bounds)
            || !bounds_2d_overlap(cand.bounds_2d, part_bounds_2d)
        {
            continue;
        }
        let (u0, v0, u1, v1) = cand.bounds_2d;
        let foot = rc(shapely::box_(u0, v0, u1, v1, true)?);
        let clipped = rc(foot.intersection(&part_bounds)?);
        if clipped.area()? > EPS && clipped.intersects(&near_outer)? {
            edge_extensions.push(clipped);
        }
    }
    if !edge_extensions.is_empty() {
        let mut all_shapes = vec![outer.clone()];
        all_shapes.extend(edge_extensions);
        outer = geo::unary_union(&all_shapes)?;
    }
    let mut tops = _tops(face, faces, axis, outward)?;
    tops.extend(_sloped_tops(face, faces, axis, outward)?);
    // Any higher plane or overhang ceiling covering a horizontal floor-fillet extension must still
    // be subtracted from the upper `[fillet_top, entry]` slice so overhung fillets are never cleared.
    if !floor_fillet_extensions.is_empty() {
        let ext_union = geo::unary_union(
            &floor_fillet_extensions.iter().map(|(_, s)| s.clone()).collect::<Vec<_>>(),
        )?;
        let index = _axis_faces(faces, axis)?;
        for position in geo::box_query(&index.tree, ext_union.bounds()?) {
            let (other_key, _, outline) = &index.across[position];
            let other = &faces.faces[other_key];
            if std::ptr::eq(other, face) {
                continue;
            }
            let Some(mut height) = _near_level(other, axis, outward)
                .filter(|h| (*h - floor) * outward as f64 > EPS)
            else {
                continue;
            };
            if _ceiling(other, axis, outward) {
                height = f64::INFINITY * outward as f64;
            }
            if rc(outline.intersection(&ext_union)?).area()? > EPS {
                tops.push((height, outline.clone()));
            }
        }
        for position in geo::box_query(&index.sloped_tree, ext_union.bounds()?) {
            let (other_key, outline) = &index.sloped[position];
            let other = &faces.faces[other_key];
            let Some(height) = _near_level(other, axis, outward)
                .filter(|h| !std::ptr::eq(other, face) && (*h - floor) * outward as f64 > EPS)
            else {
                continue;
            };
            if rc(outline.intersection(&ext_union)?).area()? > EPS {
                tops.push((height, outline.clone()));
            }
        }
    }
    let (low, high) = (pmin(floor, entry), pmax(floor, entry));
    let edges = sorted_unique(
        [low, high]
            .into_iter()
            .chain(tops.iter().map(|(h, _)| *h).filter(|h| low + EPS < *h && *h < high - EPS))
            .chain(
                floor_fillet_extensions
                    .iter()
                    .map(|(h, _)| *h)
                    .filter(|h| low + EPS < *h && *h < high - EPS),
            ),
    );
    let face_id = {
        let text = str_or_empty(get(face, "id"));
        if text.is_empty() {
            None
        } else {
            Some(text)
        }
    };
    let mut prisms = vec![];
    for pair in edges.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let near = if outward > 0 { a } else { b };
        let far = if outward > 0 { b } else { a };
        let mut band_outer = outer.clone();
        if !floor_fillet_extensions.is_empty() {
            let active_ext: Vec<Shape> = floor_fillet_extensions
                .iter()
                .filter(|(ft, _)| (near - *ft) * outward as f64 >= -EPS)
                .map(|(_, shape)| shape.clone())
                .collect();
            if !active_ext.is_empty() {
                let mut all_shapes = vec![band_outer];
                all_shapes.extend(active_ext);
                band_outer = geo::unary_union(&all_shapes)?;
            }
        }
        let covering: Vec<Shape> = tops
            .iter()
            .filter(|(height, _)| (height - far) * outward as f64 >= -EPS)
            .map(|(_, outline)| outline.clone())
            .collect();
        let shape = if covering.is_empty() {
            band_outer
        } else {
            rc(band_outer.difference(&*geo::unary_union(&covering)?)?)
        };
        if shape.area()? > EPS {
            prisms.push(Prism::__init__(axis, shape, a, b, false, face_id.clone()));
        }
    }
    Ok(prisms)
}

// py: backend/app/services/milling_step_document.py::_ceiling @ edecd8eec118
pub fn _ceiling(face: &Value, axis: &str, side: i64) -> bool {
    let normal = get(face, "outward_normal");
    let value = if is_dict(normal) { _number(get(normal, axis)) } else { None };
    matches!(value, Some(value) if value * (side as f64) < -WALL_NORMAL)
}

// py: backend/app/services/milling_step_document.py::_near_level @ 370850701bdd
pub fn _near_level(face: &Value, axis: &str, side: i64) -> Option<f64> {
    let bounds = or(get(face, "bbox"), &NONE);
    let end = _number(get(bounds, &if side > 0 { format!("{axis}_max") } else { format!("{axis}_min") }));
    match end {
        None => _face_level(face, axis),
        Some(end) => Some(end),
    }
}

// py: backend/app/services/milling_step_document.py::_face_level @ a3fc989c2c14
pub fn _face_level(face: &Value, axis: &str) -> Option<f64> {
    let bounds = or(get(face, "bbox"), &NONE);
    let low = _number(get(bounds, &format!("{axis}_min")));
    let high = _number(get(bounds, &format!("{axis}_max")));
    match (low, high) {
        (Some(low), Some(high)) => Some((low + high) / 2.0),
        _ => None,
    }
}

// py: backend/app/services/milling_step_document.py::_part_section @ 3a6d8452421c
pub fn _part_section(faces: &PartFaces, axis: &str, side: i64, low: f64, high: f64) -> ScResult<Shape> {
    let index = _axis_faces(faces, axis)?;
    let shapes: Vec<Shape> = (0..index.section.len())
        .filter(|&position| {
            if side > 0 {
                index.section_high[position] > low + EPS
            } else {
                index.section_low[position] < high - EPS
            }
        })
        .map(|position| index.section[position].2.clone())
        .collect();
    let objects: Vec<MemoObj> = shapes.iter().map(MemoObj::Shape).collect();
    Ok((*_memo(faces, &objects, &format!("section|{axis}"), || {
        Ok(if shapes.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&shapes)? })
    })?)
    .clone())
}

/// `bisect.bisect_right(values, x)`
fn bisect_right(values: &[f64], x: f64) -> usize {
    values.partition_point(|item| !(x < *item))
}

/// `bisect.bisect_left(values, x)`
fn bisect_left(values: &[f64], x: f64) -> usize {
    values.partition_point(|item| *item < x)
}

// py: backend/app/services/milling_step_document.py::_split_at_levels @ bdc8195e354a
pub fn _split_at_levels(prism: &Prism, faces: &PartFaces) -> ScResult<Vec<Prism>> {
    let index = _axis_faces(faces, &prism.axis)?;
    let start = bisect_right(&index.level_values, prism.low + 0.5);
    let stop = bisect_left(&index.level_values, prism.high - 0.5);
    let levels = if start < stop { sorted_unique(index.levels[start..stop].iter().map(|(_, r)| *r)) } else { vec![] };
    let mut edges = vec![prism.low];
    edges.extend(levels);
    edges.push(prism.high);
    Ok(edges
        .windows(2)
        .map(|pair| Prism::__init__(&prism.axis, prism.shape.clone(), pair[0], pair[1], false, prism.face.clone()))
        .collect())
}

/// The floor faces of a band: the outline of each floor face in it (by face id, None for no face).
pub type Owners = IndexMap<Option<String>, Shape>;

// py: backend/app/services/milling_step_document.py::_level_bands @ 355bc11ef961
pub fn _level_bands(pieces: &[Prism]) -> ScResult<Vec<(Prism, Owners)>> {
    let mut bands = vec![];
    let mut axes: IndexSet<String> = IndexSet::new();
    for piece in pieces {
        axes.insert(piece.axis.clone());
    }
    for axis in axes {
        let mine: Vec<&Prism> = try_filter(pieces.iter(), |piece| Ok(piece.axis == axis && !piece.shape.is_empty()?))?;
        let mut edges: Vec<f64> = vec![];
        for value in sorted_unique(mine.iter().flat_map(|piece| [piece.low, piece.high])) {
            if edges.is_empty() || value - edges[edges.len() - 1] > EPS {
                edges.push(value);
            }
        }
        for pair in edges.windows(2) {
            let (low, high) = (pair[0], pair[1]);
            let mut owners: IndexMap<Option<String>, Vec<Shape>> = IndexMap::new();
            for piece in &mine {
                if piece.low <= low + EPS && piece.high >= high - EPS {
                    owners.entry(piece.face.clone()).or_default().push(piece.shape.clone());
                }
            }
            if owners.is_empty() {
                continue;
            }
            let owners: Owners = owners
                .into_iter()
                .map(|(face, shapes)| {
                    let shape = if shapes.len() == 1 { shapes[0].clone() } else { geo::unary_union(&shapes)? };
                    Ok((face, shape))
                })
                .collect::<ScResult<_>>()?;
            let shape = if owners.len() == 1 {
                owners.values().next().unwrap().clone()
            } else {
                geo::unary_union(&owners.values().cloned().collect::<Vec<_>>())?
            };
            bands.push((Prism::__init__(&axis, shape, low, high, false, None), owners));
        }
    }
    Ok(bands)
}

/// The faces of a part record by `str(id)` (a later face of the same id takes the place of the first).
fn face_map(part: &Value, frame: &Frame, dicts_only: bool) -> ScResult<IndexMap<String, Value>> {
    let mut map = IndexMap::new();
    for face in items_if_list(get(part, "faces")) {
        if dicts_only && !is_dict(face) {
            continue;
        }
        map.insert(py_str(get(face, "id")), _part_loops(face, frame)?);
    }
    Ok(map)
}

// py: backend/app/services/milling_step_document.py::level_faces @ fc82491f1c32
pub fn level_faces(part: &Value, stock: &Value, envelope: &Value) -> ScResult<(Frame, PartFaces)> {
    let frame = Frame::__init__(stock, envelope)?;
    let faces = PartFaces::__init__(face_map(part, &frame, false)?);
    Ok((frame, faces))
}

// py: backend/app/services/milling_step_document.py::level_rough_bands @ 74978a7f9e6f
pub fn level_rough_bands(
    params: &Value,
    faces: &PartFaces,
    frame: &Frame,
    axis: &str,
    side: i64,
) -> ScResult<Vec<(Prism, Owners)>> {
    let mut pieces = vec![];
    for level in as_list(get(params, "levels")) {
        let face = faces.get(&py_str(get(level, "id")));
        let face = match face {
            Some(face) if truthy(face) => face,
            _ => return Err(ScError::value_error("The planned roughing floor is missing from the part record.")),
        };
        for prism in _level_prisms(face, faces, frame, axis, side)? {
            pieces.extend(_split_at_levels(&prism, faces)?);
        }
    }
    Ok(_level_bands(&pieces)?)
}

// py: backend/app/services/milling_step_document.py::band_wall @ d34584486b73
pub fn band_wall(prism: &Prism, faces: &PartFaces, side: i64) -> ScResult<f64> {
    let index = _axis_faces(faces, &prism.axis)?;
    let floor = if side > 0 { prism.low } else { prism.high };
    let near = rc(prism.shape.buffer(WALL_TOUCH_MM, 16, Cap::Round, Join::Round, 5.0)?);
    let mut far = if side > 0 { prism.high } else { prism.low };
    for (low, high, outline) in index.section.iter() {
        let end = if side > 0 { *high } else { *low };
        if (end - far) * side as f64 > EPS && outline.intersects(&near)? {
            far = end;
        }
    }
    Ok((far - floor).abs())
}

// py: backend/app/services/milling_step_document.py::level_wall @ 1f47b4a19fd7
pub fn level_wall(params: &Value, faces: &PartFaces, frame: &Frame) -> ScResult<Option<f64>> {
    let (axis, side) = _selector(get(params, "face_selector"));
    let bands = match level_rough_bands(params, faces, frame, axis, side) {
        Ok(bands) => bands,
        Err(error) if error.is_value_error() => return Ok(None),
        Err(error) => return Err(error),
    };
    let mut walls = vec![];
    for (prism, _) in &bands {
        walls.push(band_wall(prism, faces, side)?);
    }
    Ok(py_max_by_key(walls, |w| PyFloat(*w)))
}

// py: backend/app/services/milling_step_document.py::_by_floor @ 0a82a5df36be
pub fn _by_floor(shape: &Shape, owners: &Owners, band: &Prism, stays: bool) -> ScResult<Vec<Prism>> {
    let mut prisms = vec![];
    let mut shape = shape.clone();
    for (face, region) in owners.iter() {
        let part;
        if owners.len() == 1 {
            part = shape.clone();
            shape = rc(Geometry::empty_polygon()?);
        } else {
            part = rc(rc(shape.intersection(region)?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
            shape = rc(rc(shape.difference(region)?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
        }
        if part.area()? > EPS {
            prisms.push(Prism::__init__(&band.axis, part, band.low, band.high, stays, face.clone()));
        }
        if shape.area()? <= EPS {
            break;
        }
    }
    if shape.area()? > EPS {
        prisms.push(Prism::__init__(&band.axis, shape, band.low, band.high, stays, None));
    }
    Ok(prisms)
}

// py: backend/app/services/milling_step_document.py::_without_slivers @ 93309a459cdb
pub fn _without_slivers(shape: &Shape, width: Option<f64>) -> ScResult<Shape> {
    let width = width.unwrap_or(SLIVER_MM);
    let pieces = if shape.is_polygon() { vec![shape.clone()] } else { shape.py_geoms()?.unwrap_or_default() };
    let kept: Vec<Shape> = try_filter(pieces.into_iter(), |piece| {
        Ok(piece.is_polygon()
            && piece.length()? > 0.0
            && 2.0 * piece.area()? / piece.length()? >= width / 2.0
            && piece.buffer(-width / 2.0, 16, Cap::Round, Join::Round, 5.0)?.area()? > EPS)
    })?;
    Ok(if kept.is_empty() {
        rc(Geometry::empty_polygon()?)
    } else {
        geo::unary_union(&kept)?
    })
}

// py: backend/app/services/milling_step_document.py::_split_rest @ 2b38d10480e7
pub fn _split_rest(rest: &Shape, region: &Shape, radius: f64) -> ScResult<(Shape, Shape)> {
    if rest.is_empty()? {
        return Ok((rc(Geometry::empty_polygon()?), rc(Geometry::empty_polygon()?)));
    }
    let reach = CORNER_ZONE * radius;
    let (u0, v0, u1, v1) = rest.bounds()?;
    let (u0, v0, u1, v1) = (u0 - reach, v0 - reach, u1 + reach, v1 + reach);
    let mut points = vec![];
    for polygon in geo::polygon_parts(region)? {
        if !polygon.is_polygon() || polygon.is_empty()? {
            continue;
        }
        let polygon = rc((&polygon).orient(1.0)?);
        let mut rings = vec![polygon.exterior_coords()?];
        rings.extend(polygon.interiors_coords()?);
        for ring in rings {
            let coords: Vec<(f64, f64)> = ring[..ring.len().saturating_sub(1)].to_vec();
            let n = coords.len();
            for (index, &(x, y)) in coords.iter().enumerate() {
                if !(u0 <= x && x <= u1 && v0 <= y && y <= v1) {
                    continue;
                }
                let (ax, ay) = coords[(index + n - 1) % n];
                let (bx, by) = coords[(index + 1) % n];
                let (u, v) = ((x - ax, y - ay), (bx - x, by - y));
                let cross = u.0 * v.1 - u.1 * v.0;
                let dot = u.0 * v.0 + u.1 * v.1;
                if cross > 0.0 && cross.atan2(dot).to_degrees() >= CORNER_TURN_DEG {
                    points.push(rc(Geometry::point(x, y)?));
                }
            }
        }
    }
    let zone = if points.is_empty() {
        rc(Geometry::empty_polygon()?)
    } else {
        geo::unary_union(
            &points
                .iter()
                .map(|point| Ok(rc(point.buffer(CORNER_ZONE * radius, 4, Cap::Round, Join::Round, 5.0)?)))
                .collect::<ScResult<Vec<_>>>()?,
        )?
    };
    let (mut corner, mut stays) = (vec![], vec![]);
    for piece in geo::polygon_parts(rest)? {
        if !piece.is_polygon() || piece.area()? <= EPS {
            continue;
        }
        if rc(piece.difference(&zone)?).area()? <= 0.02 * piece.area()? {
            corner.push(piece);
        } else {
            stays.push(piece);
        }
    }
    Ok((
        if corner.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&corner)? },
        if stays.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&stays)? },
    ))
}

// py: backend/app/services/milling_step_document.py::_left_prisms @ 31d0e77422e0
pub fn _left_prisms(
    rest: &Shape,
    region: &Shape,
    radius: f64,
    low: f64,
    high: f64,
    axis: &str,
    face: Option<String>,
) -> ScResult<Vec<Prism>> {
    let (corner, stays) = _split_rest(rest, region, radius)?;
    Ok(try_filter([(corner, false), (stays, true)], |(shape, _)| Ok(shape.area()? > EPS))?
        .into_iter()
        .map(|(shape, flag)| Prism::__init__(axis, shape, low, high, flag, face.clone()))
        .collect())
}

// py: backend/app/services/milling_step_document.py::_rest_pass @ 4f6c1cf2b200
pub fn _rest_pass(
    prism: &Prism,
    stays: &Shape,
    free: &Shape,
    depth: f64,
    tools: &Value,
) -> ScResult<(Shape, Shape, Vec<Prism>, Vec<Value>)> {
    let mut eligible: Vec<(f64, &Value)> = vec![];
    for tool in as_list(tools) {
        let diameter = _number(get(tool, "diameter_mm"));
        let reach = _number(get(tool, "reach_mm"));
        if let (Some(diameter), Some(reach)) = (diameter, reach) {
            if diameter != 0.0 && reach + END_MILL_TOLERANCE_MM >= depth {
                eligible.push((diameter, tool));
            }
        }
    }
    if eligible.is_empty() || stays.area()? <= EPS {
        return Ok((stays.clone(), rc(Geometry::empty_polygon()?), vec![], vec![]));
    }
    let mut reach_cache: Vec<(f64, Shape)> = vec![];
    let mut reached_by = |diameter: f64| -> ScResult<Shape> {
        if let Some((_, shape)) = reach_cache.iter().find(|(d, _)| *d == diameter) {
            return Ok(shape.clone());
        }
        let shape = _reachable(&prism.shape, diameter / 2.0, Some(free))?;
        reach_cache.push((diameter, shape.clone()));
        Ok(shape)
    };
    let pieces: Vec<Shape> =
        try_filter(geo::polygon_parts(stays)?, |piece| Ok(piece.is_polygon() && piece.area()? > EPS))?;
    let mut by_index: IndexMap<usize, (&Value, f64, Vec<Shape>)> = IndexMap::new();
    let mut leftover_pieces = vec![];
    let mut corners = vec![];
    for piece in pieces {
        let mut cleared = None;
        for (index, (diameter, tool)) in eligible.iter().enumerate() {
            let more = rc(reached_by(*diameter)?.intersection(&piece)?);
            if more.area()? <= EPS {
                continue;
            }
            let mut rem = _without_slivers(&rc(piece.difference(&more)?), None)?;
            let mut rounded = rc(Geometry::empty_polygon()?);
            if rem.area()? > EPS {
                let (r, m) = _split_rest(&rem, &prism.shape, diameter / 2.0)?;
                rounded = r;
                rem = m;
            }
            if rem.area()? <= EPS {
                cleared = Some((index, *diameter, *tool, more, rounded));
                break;
            }
        }
        if let Some((index, diameter, tool, more, rounded)) = cleared {
            by_index.entry(index).or_insert((tool, diameter, vec![])).2.push(more);
            if rounded.area()? > EPS {
                corners.push(rounded);
            }
        } else {
            leftover_pieces.push(piece);
        }
    }
    let mut rem_stays = if leftover_pieces.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&leftover_pieces)? };
    for (index, (diameter, tool)) in eligible.iter().enumerate() {
        if rem_stays.area()? <= EPS {
            break;
        }
        let more = rc(reached_by(*diameter)?.intersection(&rem_stays)?);
        if more.area()? <= EPS {
            continue;
        }
        rem_stays = _without_slivers(&rc(rem_stays.difference(&more)?), None)?;
        if rem_stays.area()? > EPS {
            let (rounded, rest) = _split_rest(&rem_stays, &prism.shape, diameter / 2.0)?;
            rem_stays = rest;
            if rounded.area()? > EPS {
                corners.push(rounded);
            }
        }
        by_index.entry(index).or_insert((*tool, *diameter, vec![])).2.push(more);
    }
    let (mut cut, mut used) = (vec![], vec![]);
    let mut indexes: Vec<usize> = by_index.keys().cloned().collect();
    indexes.sort();
    for index in indexes {
        let (tool, diameter, shapes) = &by_index[&index];
        let merged = rc(geo::unary_union(shapes)?.buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
        if merged.area()? <= EPS {
            continue;
        }
        let volume = merged.area()? * (prism.high - prism.low);
        cut.push(Prism::__init__(&prism.axis, merged, prism.low, prism.high, false, prism.face.clone()));
        let mut entry = json!({"diameter_mm": num_f(*diameter), "label": get(tool, "label"), "volume_mm3": num_f(volume)});
        if is_dict(get(tool, "tool")) {
            entry["tool"] = get(tool, "tool").clone();
        }
        used.push(entry);
    }
    Ok((rem_stays, if corners.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&corners)? }, cut, used))
}

// py: backend/app/services/milling_step_document.py::_free_space @ 6c0f692d682f
pub fn _free_space(
    prism: &Prism,
    radius: f64,
    side: i64,
    faces: &PartFaces,
    frame: &Frame,
    ledger: Option<&Ledger>,
    later: &[Prism],
) -> ScResult<Shape> {
    let axis = prism.axis.as_str();
    let mut free = (*_memo(faces, &[], &format!("around|{axis}|{radius:?}"), || {
        Ok(rc(rc(frame.rect(axis)?.buffer(2.0 * radius, 16, Cap::Round, Join::Round, 5.0)?).difference(&*_part_rect(frame, axis)?)?))
    })?)
    .clone();
    let section = _part_section(faces, axis, side, prism.low, prism.high)?;
    let waste = (*_memo(faces, &[MemoObj::Shape(&section)], &format!("waste|{axis}"), || {
        Ok(rc(frame.rect(axis)?.difference(&section)?))
    })?)
    .clone();
    free = (*_memo(faces, &[MemoObj::Shape(&free), MemoObj::Shape(&waste)], "union", || Ok(rc(free.union(&waste)?)))?)
        .clone();
    if let Some(ledger) = ledger {
        if axis == "z" {
            let material = ledger.material(prism.low, prism.high)?;
            let opened = (*_memo(faces, &[MemoObj::Shape(&material)], &format!("opened|{radius:?}"), || {
                Ok(rc(rc(rc(frame.rect("z")?.buffer(2.0 * radius, 16, Cap::Round, Join::Round, 5.0)?).difference(&material)?).buffer(SIMPLIFY_MM, 16, Cap::Round, Join::Round, 5.0)?))
            })?)
            .clone();
            free = (*_memo(faces, &[MemoObj::Shape(&free), MemoObj::Shape(&opened)], "union", || {
                Ok(rc(free.union(&opened)?))
            })?)
            .clone();
        }
    }
    let shapes: Vec<Shape> = later
        .iter()
        .filter(|item| item.axis == axis && item.high > prism.low + EPS && item.low < prism.high - EPS)
        .map(|item| item.shape.clone())
        .collect();
    if !shapes.is_empty() {
        let objects: Vec<MemoObj> = shapes.iter().map(MemoObj::Shape).collect();
        let others = (*_memo(faces, &objects, "later", || Ok(rc(geo::unary_union(&shapes)?.buffer(SIMPLIFY_MM, 16, Cap::Round, Join::Round, 5.0)?)))?).clone();
        free = (*_memo(faces, &[MemoObj::Shape(&free), MemoObj::Shape(&others)], "union", || {
            Ok(rc(free.union(&others)?))
        })?)
        .clone();
    }
    Ok(free)
}

// py: backend/app/services/milling_step_document.py::_band_cut @ 2213e58c4768
/// Step down oversized inside-corner fillets left by a large roughing cutter (e.g. Ø63 face mill
/// leaving R31.5 mm fillets in 90° cavity corners on PT-008673) using the smallest eligible
/// practical rest end mill that reaches `depth`.
fn _corner_rest_pass(
    prism: &Prism,
    corner: &Shape,
    radius: f64,
    free: &Shape,
    depth: f64,
    tools: &Value,
) -> ScResult<(Shape, Shape, Vec<Prism>, Vec<Value>)> {
    if corner.area()? <= EPS || !truthy(tools) {
        return Ok((corner.clone(), rc(Geometry::empty_polygon()?), vec![], vec![]));
    }
    let mut eligible: Vec<(f64, &Value)> = vec![];
    for tool in as_list(tools) {
        let diameter = _number(get(tool, "diameter_mm"));
        let reach = _number(get(tool, "reach_mm"));
        if let (Some(diameter), Some(reach)) = (diameter, reach) {
            if diameter > 0.0 && diameter / 2.0 < radius - 1e-6 && reach + END_MILL_TOLERANCE_MM >= depth {
                eligible.push((diameter, tool));
            }
        }
    }
    if eligible.is_empty() {
        return Ok((corner.clone(), rc(Geometry::empty_polygon()?), vec![], vec![]));
    }
    // Prefer practical end mills (>= 6 mm, else > 1 mm, else any eligible). `rest_tools` orders
    // largest-first and owned-before-catalogue per diameter, so searching for the minimum diameter
    // with strict `<` keeps owned over catalogue at the smallest practical diameter.
    let pick_min = |min_d: f64| -> Option<(f64, &Value)> {
        let mut best: Option<(f64, &Value)> = None;
        for &(d, tool) in &eligible {
            if d + 1e-6 < min_d {
                continue;
            }
            if best.map_or(true, |(bd, _)| d < bd - 1e-6) {
                best = Some((d, tool));
            }
        }
        best
    };
    let Some((target_d, target_tool)) = pick_min(CORNER_REST_MIN_PRACTICAL_MM)
        .or_else(|| pick_min(1.0 + 1e-6))
        .or_else(|| pick_min(0.0))
    else {
        return Ok((corner.clone(), rc(Geometry::empty_polygon()?), vec![], vec![]));
    };
    let r_target = target_d / 2.0;
    let reached = _reachable(&prism.shape, r_target, Some(free))?;
    let cut_shape = rc(reached.intersection(corner)?);
    if cut_shape.area()? <= EPS {
        return Ok((corner.clone(), rc(Geometry::empty_polygon()?), vec![], vec![]));
    }
    let rem = _without_slivers(&rc(corner.difference(&cut_shape)?), None)?;
    let (new_corner, extra_stays) = if rem.area()? > EPS {
        _split_rest(&rem, &prism.shape, r_target)?
    } else {
        (rc(Geometry::empty_polygon()?), rc(Geometry::empty_polygon()?))
    };
    let volume = cut_shape.area()? * (prism.high - prism.low);
    let cut_prism = Prism::__init__(&prism.axis, cut_shape, prism.low, prism.high, false, prism.face.clone());
    let mut entry = json!({
        "diameter_mm": num_f(target_d),
        "label": get(target_tool, "label"),
        "volume_mm3": num_f(volume),
    });
    if is_dict(get(target_tool, "tool")) {
        entry["tool"] = get(target_tool, "tool").clone();
    }
    Ok((new_corner, extra_stays, vec![cut_prism], vec![entry]))
}

pub fn _band_cut(
    prism: &Prism,
    radius: f64,
    free: &Shape,
    depth: f64,
    tools: &Value,
) -> ScResult<(Shape, Vec<(Shape, Value)>, Vec<(Shape, bool)>)> {
    let reached = _reachable(&prism.shape, radius, Some(free))?;
    let rest = _without_slivers(&rc(prism.shape.difference(&reached)?), None)?;
    if rest.area()? <= EPS {
        return Ok((reached, vec![], vec![]));
    }
    let kept_of = |corner: Shape, stays: Shape| -> ScResult<Vec<(Shape, bool)>> {
        try_filter([(corner, false), (stays, true)], |(shape, _)| Ok(shape.area()? > EPS))
    };
    if !truthy(tools) {
        let (corner, stays) = _split_rest(&rest, &prism.shape, radius)?;
        return Ok((reached, vec![], kept_of(corner, stays)?));
    }
    let (mut corner, stays) = _split_rest(&rest, &prism.shape, radius)?;
    let (mut stays, rounded, mut more, mut used) = _rest_pass(prism, &stays, free, depth, tools)?;
    if rounded.area()? > EPS {
        corner = geo::unary_union(&[corner, rounded])?;
    }
    if corner.area()? > EPS {
        let (cleaned_corner, extra_stays, corner_more, corner_used) =
            _corner_rest_pass(prism, &corner, radius, free, depth, tools)?;
        corner = cleaned_corner;
        if extra_stays.area()? > EPS {
            stays = if stays.area()? > EPS {
                geo::unary_union(&[stays, extra_stays])?
            } else {
                extra_stays
            };
        }
        more.extend(corner_more);
        used.extend(corner_used);
    }
    let tools_used: Vec<Value> = used
        .iter()
        .map(|item| {
            let mut out = JsonMap::new();
            for (key, value) in as_dict(item).into_iter().flatten() {
                if key != "volume_mm3" {
                    out.insert(key.clone(), value.clone());
                }
            }
            Value::Object(out)
        })
        .collect();
    Ok((reached, more.into_iter().zip(tools_used).map(|(item, tool)| (item.shape, tool)).collect(), kept_of(corner, stays)?))
}

// py: backend/app/services/milling_step_document.py::_rest_summary @ 79a5de38140a
pub fn _rest_summary(used: &[Value]) -> Vec<Value> {
    // (diameter, name) -> (diameter, name, entry, cut_mm3)
    let mut found: IndexMap<(u64, String), (f64, String, Value, f64)> = IndexMap::new();
    for item in used {
        let tool = if is_dict(get(item, "tool")) { Some(get(item, "tool")) } else { None };
        let diameter = py_float(get(item, "diameter_mm")).unwrap_or(0.0);
        let name = match tool {
            Some(tool) if truthy(get(tool, "catalog_id")) => py_str(get(tool, "catalog_id")),
            _ => str_or_empty(get(item, "label")),
        };
        let entry = found.entry((diameter.to_bits(), name.clone())).or_insert_with(|| {
            let mut entry = json!({"diameter_mm": get(item, "diameter_mm"), "label": get(item, "label"), "cut_mm3": 0.0});
            if let Some(tool) = tool {
                entry["tool"] = tool.clone();
            }
            (diameter, name, entry, 0.0)
        });
        entry.3 += py_float(get(item, "volume_mm3")).unwrap_or(0.0);
    }
    let mut rows: Vec<(f64, String, Value, f64)> = found.into_values().collect();
    rows.sort_by(|a, b| {
        (-a.0).partial_cmp(&-b.0).unwrap_or(std::cmp::Ordering::Equal).then_with(|| a.1.cmp(&b.1))
    });
    rows.into_iter()
        .map(|(_, _, mut entry, cut)| {
            entry["cut_mm3"] = num_f(py_round(cut, 1));
            entry
        })
        .collect()
}

// py: backend/app/services/milling_step_document.py::_reachable @ eccbedd6b48d
pub fn _reachable(shape: &Shape, radius: f64, free: Option<&Shape>) -> ScResult<Shape> {
    if radius <= EPS {
        return Ok(shape.clone());
    }
    let room = match free {
        None => shape.clone(),
        Some(free) => geo::unary_union(&[shape.clone(), free.clone()])?,
    };
    let fit = pmax(radius - FIT_MM, EPS);
    let opened = rc(rc(room.buffer(-fit, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?).buffer(radius, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
    Ok(rc(rc(opened.intersection(shape)?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?))
}

// py: backend/app/services/milling_step_document.py::_tool @ b848b1dab333
pub fn _tool(row: &Value, params: &Value) -> Option<Value> {
    let tools: Vec<&Value> = as_list(get(row, "native_operations"))
        .iter()
        .map(|item| get(item, "tool"))
        .filter(|tool| is_dict(tool))
        .collect();
    let tool = if let Some(first) = tools.first() {
        *first
    } else if is_dict(get(params, "tool")) {
        get(params, "tool")
    } else {
        &NONE
    };
    if !truthy(tool) {
        return None;
    }
    let diameter = _number(get(tool, "diameter_mm"));
    let opt = |x: Option<f64>| x.map(num_f).unwrap_or(Value::Null);
    Some(json!({
        "type": or(get(tool, "tool_type"), get(tool, "category")),
        "diameter_mm": opt(diameter),
        "reach_mm": opt(_number(get(tool, "reach_mm"))),
        "label": or(get(tool, "label"), get(tool, "name")),
    }))
}

// py: backend/app/services/milling_step_document.py::_hole_prisms @ 770f12148c25
pub fn _hole_prisms(
    item: &Value,
    face: Option<&Value>,
    frame: &Frame,
    axis: &str,
    side: i64,
    drill: bool,
) -> ScResult<Vec<Prism>> {
    let face_v = face.unwrap_or(&NONE);
    let geometry = or(get(face_v, "analytic_geometry"), &NONE);
    let radius = or_f(_number(get(geometry, "radius_mm")), or_f(_number(get(item, "diameter")), 0.0) / 2.0);
    let origin = get(geometry, "axis_origin_mm");
    let span = get(geometry, "axial_range_mm");
    let axis = {
        let named = get(face_v, "axis_name");
        if truthy(named) {
            py_str(named)
        } else {
            axis.to_string()
        }
    };
    let (u, v) = plane(&axis)?;
    let centre = if is_list(origin) && as_list(origin).len() == 3 {
        let o = as_list(origin);
        (py_float(&o[ix(u)?])?, py_float(&o[ix(v)?])?)
    } else {
        (
            frame.origin[ix(u)?] + or_f(_number(get(item, "cx")), 0.0),
            frame.origin[ix(v)?] + or_f(_number(get(item, "cy")), 0.0),
        )
    };
    if radius <= EPS {
        return Ok(vec![]);
    }
    let (mut low, mut high);
    if is_list(span) && as_list(span).len() == 2 {
        let s = as_list(span);
        let (a, b) = (py_float(&s[0])?, py_float(&s[1])?);
        low = pmin(a, b);
        high = pmax(a, b);
    } else {
        let depth = or_f(_number(get(item, "depth")), 0.0);
        let entry = frame.entry(&axis, side)?;
        let other = entry - side as f64 * depth;
        if other < entry {
            low = other;
            high = entry;
        } else {
            low = entry;
            high = other;
        }
    }
    let through = truthy(get(item, "through"));
    if side < 0 {
        low = frame.low[ix(&axis)?];
    } else {
        high = frame.high[ix(&axis)?];
    }
    let circle = rc(rc(Geometry::point(centre.0, centre.1)?).buffer(radius, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
    let mut prisms = vec![Prism::__init__(&axis, circle, low, high, false, None)];
    if drill && !through {
        let tip = radius / (DRILL_POINT_DEG / 2.0).to_radians().tan();
        let far = if side < 0 { high } else { low };
        for step in 0..3 {
            let share = (step as f64 + 0.5) / 3.0;
            let ring = rc(rc(Geometry::point(centre.0, centre.1)?).buffer(radius * (1.0 - share), CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
            let a = far + (-side) as f64 * tip * step as f64 / 3.0;
            let b = far + (-side) as f64 * tip * (step + 1) as f64 / 3.0;
            prisms.push(Prism::__init__(&axis, ring, a, b, false, None));
        }
    }
    Ok(prisms)
}

// py: backend/app/services/milling_step_document.py::_from_centre @ 15a85f3947b4
pub fn _from_centre(points: &Value, frame: &Frame, axis: &str) -> ScResult<Vec<(f64, f64)>> {
    let (u, v) = plane(axis)?;
    let (cu, cv) = (frame.origin[ix(u)?], frame.origin[ix(v)?]);
    Ok(xy_points(points)?.into_iter().map(|(a, b)| (a + cu, b + cv)).collect())
}

// py: backend/app/services/milling_step_document.py::_part_loops @ 698ff465452e
pub fn _part_loops(face: &Value, frame: &Frame) -> ScResult<Value> {
    let axis = str_or_empty(get(face, "axis"));
    let loops = get(face, "loops");
    if !in_plane(&axis) || !truthy(loops) {
        return Ok(face.clone());
    }
    let mut out = face.clone();
    let mut new_loops = vec![];
    for lp in items_if_list(loops) {
        if is_dict(lp) {
            let mut item = lp.clone();
            let points: Vec<Value> = _from_centre(get(lp, "points"), frame, &axis)?
                .into_iter()
                .map(|(a, b)| json!([num_f(a), num_f(b)]))
                .collect();
            item["points"] = Value::Array(points);
            new_loops.push(item);
        } else {
            new_loops.push(lp.clone());
        }
    }
    out["loops"] = Value::Array(new_loops);
    Ok(out)
}

// py: backend/app/services/milling_step_document.py::_outline @ 927830a7022b
pub fn _outline(params: &Value, frame: &Frame, axis: Option<&str>) -> ScResult<Option<Shape>> {
    let axis = axis.unwrap_or("z");
    let profile = or(get(params, "profile"), &NONE);
    let points = _from_centre(get(profile, "points"), frame, axis)?;
    if points.len() >= 3 {
        return Ok(Some(rc(rc(Geometry::polygon(&points, &[])?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?)));
    }
    let (u, v) = plane(axis)?;
    let (cu, cv) = (frame.origin[ix(u)?], frame.origin[ix(v)?]);
    let src = if is_dict(profile) && truthy(profile) { profile } else { params };
    let cx = cu + _number(get(src, "cx")).or_else(|| _number(get(params, "cx"))).unwrap_or(0.0);
    let cy = cv + _number(get(src, "cy")).or_else(|| _number(get(params, "cy"))).unwrap_or(0.0);
    let kind = str_or_empty(or(get(src, "type"), get(src, "shape"))).to_lowercase();
    if kind == "circle" || kind == "circular" {
        let radius = _number(get(src, "radius"))
            .filter(|r| *r > EPS)
            .or_else(|| _number(get(src, "diameter")).filter(|d| *d > EPS).map(|d| d / 2.0))
            .or_else(|| _number(get(params, "diameter")).filter(|d| *d > EPS).map(|d| d / 2.0));
        if let Some(r) = radius {
            return Ok(Some(rc(rc(Geometry::point(cx, cy)?).buffer(r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?)));
        }
    }
    let length = _number(get(src, "length")).or_else(|| _number(get(params, "length")));
    let width = _number(get(src, "width")).or_else(|| _number(get(params, "width")));
    if (kind == "slot" || kind == "obround" || kind == "obround_slot" || kind == "slot2d")
        && length.map_or(false, |l| l > EPS)
        && width.map_or(false, |w| w > EPS)
    {
        let (length, width) = (length.unwrap(), width.unwrap());
        let r = width / 2.0;
        let shape = if length > width + EPS {
            let half = (length - width) / 2.0;
            let angle = _number(get(src, "angle")).or_else(|| _number(get(params, "angle"))).unwrap_or(0.0).to_radians();
            let dx = half * angle.cos();
            let dy = half * angle.sin();
            rc(Geometry::line_string(&[(cx - dx, cy - dy), (cx + dx, cy + dy)])?
                .buffer(r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?)
        } else {
            rc(Geometry::point(cx, cy)?.buffer(r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?)
        };
        return Ok(Some(shape));
    }
    if (kind == "rect" || kind == "rectangle" || kind.is_empty())
        && length.map_or(false, |l| l > EPS)
        && width.map_or(false, |w| w > EPS)
    {
        let (length, width) = (length.unwrap(), width.unwrap());
        return Ok(Some(rc(shapely::box_(cx - length / 2.0, cy - width / 2.0, cx + length / 2.0, cy + width / 2.0, true)?)));
    }
    Ok(None)
}

// py: backend/app/services/milling_step_document.py::_floor_hole @ bb8dad794652
pub fn _floor_hole(island: &Shape, faces: &PartFaces, axis: &str, side: i64, floor: f64) -> ScResult<bool> {
    let (u, v) = plane(axis)?;
    let (mut toward, mut away) = (false, false);
    let grown = rc(island.buffer(1.0, 16, Cap::Round, Join::Round, 5.0)?);
    for face in faces.faces.values() {
        let bounds = or(get(face, "bbox"), &NONE);
        let low = _number(get(bounds, &format!("{axis}_min")));
        let high = _number(get(bounds, &format!("{axis}_max")));
        let cu = _number(get(bounds, &format!("{u}_center")));
        let cv = _number(get(bounds, &format!("{v}_center")));
        let (low, high, cu, cv) = match (low, high, cu, cv) {
            (Some(a), Some(b), Some(c), Some(d)) => (a, b, c, d),
            _ => continue,
        };
        if high - low <= 0.5 || !grown.contains(&rc(Geometry::point(cu, cv)?))? {
            continue;
        }
        if (low - floor).abs() <= 0.5 {
            toward = toward || side > 0;
            away = away || side < 0;
        } else if (high - floor).abs() <= 0.5 {
            toward = toward || side < 0;
            away = away || side > 0;
        }
    }
    Ok(away && !toward)
}

// py: backend/app/services/milling_step_document.py::step_regions @ 3136acd3ea7a
pub fn step_regions(
    row: &Value,
    faces: &PartFaces,
    frame: &Frame,
    ledger: Option<&Ledger>,
    later: &[Prism],
    rest_used: Option<&mut Vec<Value>>,
) -> ScResult<(Vec<Prism>, Vec<Prism>, Option<String>)> {
    let params = or(get(row, "params"), &NONE);
    let kind = {
        let k = get(row, "operation_type");
        if truthy(k) {
            py_str(k)
        } else {
            String::new()
        }
    };
    let (axis, side) = _selector(get(params, "face_selector"));
    let tool = _tool(row, params);
    let radius = or_f(tool.as_ref().and_then(|t| _number(get(t, "diameter_mm"))), 0.0) / 2.0;
    let mut whole: Vec<Prism> = vec![];
    let mut rule: Option<&str> = None;
    let mut pocket_open_sides: Vec<Vec<String>> = vec![];
    if kind == "face_mill" {
        let depth = or_f(_number(get(params, "depth")), 0.0);
        let entry = frame.entry(axis, side)?;
        whole = vec![Prism::__init__(axis, frame.rect(axis)?, entry, entry - side as f64 * depth, false, None)];
        rule = Some("facing");
    } else if kind == "level_rough" {
        rule = Some("level");
        for level in as_list(get(params, "levels")) {
            let face = faces.get(&py_str(get(level, "id")));
            let level_axis = {
                let a = get(level, "axis");
                if truthy(a) {
                    py_str(a)
                } else {
                    axis.to_string()
                }
            };
            if let Some(face) = face {
                if truthy(face) {
                    whole.extend(_level_prisms(face, faces, frame, &level_axis, side)?);
                }
            }
        }
    } else if HOLE_TYPES.contains(&kind.as_str()) || kind == "semi_cylindrical_groove" {
        rule = Some("hole");
        let holes = get(params, "holes");
        let items: Vec<&Value> = if HOLE_TYPES.contains(&kind.as_str()) && truthy(holes) {
            as_list(holes).iter().collect()
        } else {
            vec![params]
        };
        let single_item_row = !(HOLE_TYPES.contains(&kind.as_str()) && truthy(holes));
        for item in items {
            let mut ids: Vec<&Value> = vec![get(item, "id")];
            let source = or(get(item, "source_face_ids"), get(params, "source_face_ids"));
            ids.extend(as_list(source).iter());
            if single_item_row {
                ids.extend(as_list(get(row, "feature_ids")).iter());
            }
            let face = ids.iter().filter(|key| truthy(key)).find_map(|key| faces.get(&py_str(key)));
            let method = or(get(item, "method"), get(params, "method"));
            let drill = py_eq(method, &json!("drill")) || kind == "drill" || kind == "side_drill";
            whole.extend(_hole_prisms(item, face, frame, axis, side, drill)?);
        }
    } else if kind == "finish_envelope" {
        if let Some(outline) = _outline(params, frame, Some(axis))? {
            let i = ix(axis)?;
            let depth = or_f(_number(get(params, "depth")), frame.part_high[i] - frame.part_low[i]);
            let start = frame.entry(axis, side)?;
            let stop = if side < 0 { frame.part_low[i] + depth } else { frame.part_high[i] - depth };
            whole = vec![Prism::__init__(axis, rc(frame.rect(axis)?.difference(&outline)?), start, stop, false, None)];
            rule = Some("outside_profile");
        }
    } else if POCKET_TYPES.contains(&kind.as_str()) {
        let mut entries: Vec<Value> = vec![];
        for pocket in as_list(get(params, "pockets")) {
            if let Some(extra) = as_dict(pocket) {
                let mut merged = as_dict(params).cloned().unwrap_or_default();
                for (key, value) in extra {
                    merged.insert(key.clone(), value.clone());
                }
                entries.push(Value::Object(merged));
            }
        }
        if entries.is_empty() {
            entries.push(params.clone());
        }
        for entry in &entries {
            let has_explicit_xy = truthy(get(entry, "profile"))
                || _number(get(entry, "cx")).is_some()
                || _number(get(entry, "cy")).is_some();
            let mut outline = if !has_explicit_xy && entries.len() == 1 {
                let mut f_shapes: Vec<Shape> = vec![];
                for fid_val in as_list(get(row, "feature_ids")) {
                    let fid = py_str(fid_val);
                    let Some(face) = faces.get(&fid) else { continue };
                    if get_str(face, "type") == Some("plane") && _face_matches_axis(face, axis) {
                        if let Some(poly) = _face_outer(faces, face, axis)? {
                            if !poly.is_empty()? && poly.area()? > EPS {
                                f_shapes.push(poly);
                            }
                        }
                    } else if get_str(face, "type") == Some("cylinder") {
                        let ag = or(get(face, "analytic_geometry"), &NONE);
                        let dir = as_list(or(get(ag, "axis_direction"), &NONE));
                        let orig = as_list(or(get(ag, "axis_origin_mm"), &NONE));
                        if let Some(r) = _number(get(ag, "radius_mm")) {
                            if r > EPS
                                && dir.len() == 3
                                && orig.len() == 3
                                && (py_float(&dir[ix(axis)?])?.abs() - 1.0).abs() <= 1e-3
                            {
                                let (u, v) = plane(axis)?;
                                let cu = py_float(&orig[ix(u)?])?;
                                let cv = py_float(&orig[ix(v)?])?;
                                f_shapes.push(rc(rc(Geometry::point(cu, cv)?)
                                    .buffer(r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?));
                            }
                        }
                    }
                }
                if !f_shapes.is_empty() {
                    geo::unary_union(&f_shapes)?
                } else {
                    match _outline(entry, frame, Some(axis))? {
                        Some(outline) => outline,
                        None => continue,
                    }
                }
            } else {
                match _outline(entry, frame, Some(axis))? {
                    Some(outline) => outline,
                    None => continue,
                }
            };
            let i = ix(axis)?;
            let plane_mm = _number(get(entry, "floor_plane_mm"));
            let depth = or_f(_number(get(entry, "depth")), 0.0);
            let floor = match plane_mm {
                Some(p) => frame.origin[i] + side as f64 * p,
                None => {
                    if side > 0 {
                        frame.part_high[i] - depth
                    } else {
                        frame.part_low[i] + depth
                    }
                }
            };
            for island in as_list(get(entry, "islands")) {
                let points = _from_centre(get(island, "points"), frame, axis)?;
                if points.len() >= 3 && !_floor_hole(&rc(rc(Geometry::polygon(&points, &[])?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?), faces, axis, side, floor)? {
                    outline = rc(outline.difference(&rc(rc(Geometry::polygon(&points, &[])?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?))?);
                }
            }
            // Subtract overhanging solid geometry strictly above the pocket floor so the stock
            // ledger stays consistent with overhang-clipped 3-axis pocket toolpaths.
            if !truthy(get(entry, "through")) {
                for fid_val in as_list(get(row, "feature_ids")) {
                    let fid = py_str(fid_val);
                    if let Some(floor_face) = faces.get(&fid) {
                        if get_str(floor_face, "type") == Some("plane") && _face_matches_axis(floor_face, axis) {
                            if let Ok(tops) = _tops(floor_face, faces, axis, side) {
                                for (_, top_shape) in tops {
                                    if let Ok(diff) = outline.difference(&*top_shape) {
                                        outline = rc(diff);
                                    }
                                }
                            }
                            break;
                        }
                    }
                }
            }
            if outline.is_empty()? || outline.area().unwrap_or(0.0) <= EPS {
                continue;
            }
            let open: Vec<String> = as_list(get(entry, "open_sides"))
                .iter()
                .filter_map(|v| v.as_str().map(|s| s.trim().to_lowercase()))
                .collect();
            pocket_open_sides.push(open);
            whole.push(Prism::__init__(axis, outline, floor, frame.entry(axis, side)?, false, None));
            rule = Some("pocket");
        }
    } else if kind == "turned_profile" {
        if get_str(params, "approach") == Some("side_profile") {
            let along = {
                let a = get(params, "axis");
                if truthy(a) {
                    py_str(a).to_lowercase()
                } else {
                    axis.to_string()
                }
            };
            if in_plane(&along) {
                let (u_ax, v_ax) = plane(&along)?;
                let ou = frame.origin[ix(u_ax)?];
                let ov = frame.origin[ix(v_ax)?];
                let entry = frame.entry(&along, side)?;
                let mut prisms = vec![];
                let mut skipped_planar = false;
                for region in as_list(get(params, "regions")) {
                    let bx = as_list(get(region, "box"));
                    let Some(depth_mm) = _number(get(region, "depth_mm")) else { continue };
                    if bx.len() != 4 || depth_mm <= EPS {
                        continue;
                    }
                    let (Ok(u0), Ok(u1), Ok(v0), Ok(v1)) = (
                        py_float(&bx[0]),
                        py_float(&bx[1]),
                        py_float(&bx[2]),
                        py_float(&bx[3]),
                    ) else {
                        continue;
                    };
                    if (u1 - u0).abs() <= EPS || (v1 - v0).abs() <= EPS {
                        if get_str(region, "face")
                            .and_then(|fid| faces.get(fid))
                            .is_some_and(|f| get_str(f, "type") == Some("plane"))
                        {
                            skipped_planar = true;
                        }
                        continue;
                    }
                    let (ru0, ru1) = (ou + pmin(u0, u1), ou + pmax(u0, u1));
                    let (rv0, rv1) = (ov + pmin(v0, v1), ov + pmax(v0, v1));
                    let rect = rc(shapely::box_(ru0, rv0, ru1, rv1, true)?);
                    // Trim the region box to the true air/waste side of a curved B-rep face so
                    // side-profiled curved crowns (e.g. PT-010138 F3 R47.7 mm external cylinder)
                    // and internal fillets remove exact waste without gouging the solid part.
                    // Sloped planes whose bounding boxes overlap adjacent ribs/profiles (e.g.
                    // PT-010095 F14/F17) are already accounted for by `finish_envelope`/`level_rough`.
                    let shape = if let Some(face_id) = get_str(region, "face").filter(|s| !s.is_empty()) {
                        if let Some(face) = faces.get(face_id) {
                            match get_str(face, "type") {
                                Some("cylinder") => {
                                    let ag = or(get(face, "analytic_geometry"), &NONE);
                                    let cyl_r = _number(get(ag, "radius_mm"))
                                        .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0));
                                    let cyl_origin = as_list(get(ag, "axis_origin_mm"));
                                    let cyl_ax = crate::face_check::_cardinal(get(face, "axis"));
                                    if let (Some(r), true) = (cyl_r.filter(|r| *r > EPS), cyl_ax == Some(along.as_str())) {
                                        let center_uv = if cyl_origin.len() == 3 {
                                            match (py_float(&cyl_origin[ix(u_ax)?]), py_float(&cyl_origin[ix(v_ax)?])) {
                                                (Ok(cu), Ok(cv)) => Some((cu, cv)),
                                                _ => None,
                                            }
                                        } else {
                                            let c = get(face, "center");
                                            match (_number(get(c, u_ax)), _number(get(c, v_ax))) {
                                                (Some(cu), Some(cv)) => Some((cu, cv)),
                                                _ => None,
                                            }
                                        };
                                        if let Some((cu, cv)) = center_uv {
                                            let disc = rc(rc(Geometry::point(cu, cv)?).buffer(
                                                r,
                                                CIRCLE_SEGMENTS,
                                                Cap::Round,
                                                Join::Round,
                                                5.0,
                                            )?);
                                            if get_str(face, "material_side") == Some("internal") {
                                                rc(rect.intersection(&disc)?)
                                            } else {
                                                rc(rect.difference(&disc)?)
                                            }
                                        } else {
                                            rect
                                        }
                                    } else {
                                        rect
                                    }
                                }
                                Some("plane") => {
                                    skipped_planar = true;
                                    continue;
                                }
                                _ => rect,
                            }
                        } else {
                            rect
                        }
                    } else {
                        rect
                    };
                    if shape.area()? <= EPS {
                        continue;
                    }
                    let far = if side > 0 { entry - depth_mm } else { entry + depth_mm };
                    prisms.push(Prism::__init__(&along, shape, pmin(entry, far), pmax(entry, far), false, None));
                }
                if !prisms.is_empty() {
                    whole = prisms;
                    rule = Some("turned_profile");
                } else if skipped_planar {
                    return Ok((vec![], vec![], Some("turned_profile".to_string())));
                }
            }
        } else if get_str(params, "approach") == Some("side_corner") {
            let along = {
                let a = get(params, "axis");
                if truthy(a) {
                    py_str(a).to_lowercase()
                } else {
                    "z".to_string()
                }
            };
            if in_plane(&along) {
                let mut prisms = vec![];
                for corner in as_list(get(params, "corners")) {
                    let (Some(cu), Some(cv), Some(r), Some(du), Some(dv)) = (
                        _number(get(corner, "cu")),
                        _number(get(corner, "cv")),
                        _number(get(corner, "radius_mm")),
                        _number(get(corner, "du")),
                        _number(get(corner, "dv")),
                    ) else {
                        continue;
                    };
                    let span = as_list(get(corner, "span"));
                    if r <= EPS || span.len() != 2 {
                        continue;
                    }
                    let u0 = pmin(cu, cu + du * r);
                    let u1 = pmax(cu, cu + du * r);
                    let v0 = pmin(cv, cv + dv * r);
                    let v1 = pmax(cv, cv + dv * r);
                    let corner_box = rc(shapely::box_(u0, v0, u1, v1, true)?);
                    let disc = rc(rc(Geometry::point(cu, cv)?).buffer(r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
                    let spandrel = rc(corner_box.difference(&disc)?);
                    if spandrel.area()? > EPS {
                        prisms.push(Prism::__init__(&along, spandrel, py_float(&span[0])?, py_float(&span[1])?, false, None));
                    }
                }
                if !prisms.is_empty() {
                    whole = prisms;
                    rule = Some("turned_profile");
                }
            }
        } else if get_str(params, "approach") == Some("bore_boss_recess") {
            let along = {
                let a = get(params, "axis");
                if truthy(a) {
                    py_str(a).to_lowercase()
                } else {
                    axis.to_string()
                }
            };
            let span = as_list(get(params, "span"));
            let outer_r = or_f(_number(get(params, "large_diameter_mm")), 0.0) / 2.0;
            let inner_r = or_f(_number(get(params, "small_diameter_mm")), 0.0) / 2.0;
            let centre = or(get(params, "centre"), &NONE);
            if span.len() == 2 && outer_r > inner_r + EPS && in_plane(&along) {
                let (u, v) = plane(&along)?;
                let cu = or_f(_number(get(centre, u)), 0.0);
                let cv = or_f(_number(get(centre, v)), 0.0);
                let outer_disc = rc(rc(Geometry::point(cu, cv)?).buffer(outer_r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
                let ring = if inner_r > EPS {
                    let inner_disc = rc(rc(Geometry::point(cu, cv)?).buffer(inner_r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
                    rc(outer_disc.difference(&inner_disc)?)
                } else {
                    outer_disc
                };
                if ring.area()? > EPS {
                    whole = vec![Prism::__init__(&along, ring, py_float(&span[0])?, py_float(&span[1])?, false, None)];
                    rule = Some("turned_profile");
                }
            }
        } else {
            let section = xy_points(get(params, "section"))?;
            let span = as_list(get(params, "span"));
            let turned = or_f(_number(get(params, "turned_radius")), 0.0);
            let centre = or(get(params, "centre"), &NONE);
            let along = {
                let a = get(params, "axis");
                if truthy(a) {
                    py_str(a).to_lowercase()
                } else {
                    "z".to_string()
                }
            };
            if section.len() >= 3 && span.len() == 2 && turned > EPS && in_plane(&along) {
                let (u, v) = plane(&along)?;
                let cu = or_f(_number(get(centre, u)), 0.0);
                let cv = or_f(_number(get(centre, v)), 0.0);
                let moved: Vec<(f64, f64)> = section.iter().map(|(a, b)| (cu + a, cv + b)).collect();
                let shape =
                    rc(rc(rc(Geometry::point(cu, cv)?).buffer(turned, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?).difference(&rc(rc(Geometry::polygon(&moved, &[])?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?))?);
                if shape.area()? > EPS {
                    whole = vec![Prism::__init__(&along, shape, py_float(&span[0])?, py_float(&span[1])?, false, None)];
                    rule = Some("turned_profile");
                }
            }
        }
    }
    let rule = match rule {
        Some(rule) if !whole.is_empty() => rule,
        _ => return Ok((vec![], vec![], None)),
    };
    if !py_eq(get(row, "status"), &json!("ready")) {
        return Ok((vec![], whole, Some(rule.to_string())));
    }
    let (mut cut, mut left) = (vec![], vec![]);
    let mut local_used = vec![];
    let rest_used: &mut Vec<Value> = match rest_used {
        Some(used) => used,
        None => &mut local_used,
    };
    if (rule == "level" || rule == "outside_profile") && radius > EPS {
        let tools = get(params, "rest_tools");
        let mut outside_depth: Option<f64> = None;
        let mut outside_two_sided = false;
        let mut outside_active: Option<(f64, f64)> = None;
        if rule == "outside_profile" {
            if truthy(get(params, "two_sided")) && _number(get(params, "depth")).map_or(false, |d| d != 0.0) {
                outside_depth = _number(get(params, "depth"));
                outside_two_sided = true;
            } else if let (Some(ledger), true) = (ledger, axis == "z") {
                let active: Vec<(f64, f64)> =
                    try_filter(ledger.bands.iter(), |(_, _, shape)| Ok(shape.area()? > EPS))?.into_iter().map(|(a, b, _)| (*a, *b)).collect();
                if !active.is_empty() {
                    let top = py_max_by_key(active.iter().map(|(_, z1)| *z1), |z| PyFloat(*z)).unwrap();
                    let bottom = py_min_by_key(active.iter().map(|(z0, _)| *z0), |z| PyFloat(*z)).unwrap();
                    outside_active = Some((bottom, top));
                    outside_depth = Some(top - bottom);
                }
            }
            if outside_depth.is_none() {
                let i = ix(axis)?;
                outside_depth = Some(frame.high[i] - frame.low[i]);
            }
        }
        let mut pieces = vec![];
        for prism in &whole {
            pieces.extend(_split_at_levels(prism, faces)?);
        }
        for (prism, owners) in _level_bands(&pieces)? {
            let free = _free_space(&prism, radius, side, faces, frame, ledger, later)?;
            let entry = frame.entry(&prism.axis, side)?;
            let depth = if rule == "outside_profile" {
                let band_depth = match outside_active {
                    Some((bottom, top)) => {
                        if side > 0 { pmax(top - prism.low, 0.0) } else { pmax(prism.high - bottom, 0.0) }
                    }
                    None => {
                        if side > 0 { pmax(entry - prism.low, 0.0) } else { pmax(prism.high - entry, 0.0) }
                    }
                };
                match outside_depth {
                    Some(d) if outside_two_sided => pmin(band_depth, d),
                    Some(d) => pmin(band_depth, d),
                    None => band_depth,
                }
            } else if side > 0 {
                entry - prism.low
            } else {
                prism.high - entry
            };
            let (reached, more, kept) = _band_cut(&prism, radius, &free, depth, tools)?;
            cut.push(Prism::__init__(&prism.axis, reached, prism.low, prism.high, false, None));
            for (shape, tool) in more {
                let volume = shape.area()? * (prism.high - prism.low);
                cut.push(Prism::__init__(&prism.axis, shape, prism.low, prism.high, false, None));
                let mut entry = tool.clone();
                entry["volume_mm3"] = num_f(volume);
                rest_used.push(entry);
            }
            for (shape, flag) in kept {
                left.extend(_by_floor(&shape, &owners, &prism, flag)?);
            }
        }
        return Ok((cut, left, Some(rule.to_string())));
    }
    for (idx, prism) in whole.into_iter().enumerate() {
        if rule == "pocket" && radius > EPS {
            let open_free: Option<Shape> = pocket_open_sides
                .get(idx)
                .filter(|sides| !sides.is_empty())
                .and_then(|sides| {
                    let (u0, v0, u1, v1) = prism.shape.bounds().ok()?;
                    let pad = 2.0 * radius + 1.0;
                    let mut x0 = u0;
                    let mut x1 = u1;
                    let mut y0 = v0;
                    let mut y1 = v1;
                    for s in sides {
                        match s.as_str() {
                            "-x" => x0 -= pad,
                            "+x" => x1 += pad,
                            "-y" => y0 -= pad,
                            "+y" => y1 += pad,
                            _ => {}
                        }
                    }
                    let expanded = rc(shapely::box_(x0, y0, x1, y1, true).ok()?);
                    let extra = rc(expanded.difference(&prism.shape).ok()?);
                    if extra.area().ok().unwrap_or(0.0) > EPS { Some(extra) } else { None }
                });
            let reached = _reachable(&prism.shape, radius, open_free.as_ref())?;
            let rest = _without_slivers(&rc(prism.shape.difference(&reached)?), None)?;
            cut.push(Prism::__init__(&prism.axis, reached, prism.low, prism.high, false, None));
            if rest.area()? > EPS {
                left.extend(_left_prisms(&rest, &prism.shape, radius, prism.low, prism.high, &prism.axis, None)?);
            }
        } else {
            cut.push(prism);
        }
    }
    Ok((cut, left, Some(rule.to_string())))
}

// py: backend/app/services/milling_step_document.py::_point @ 35c25d572657
pub fn _point(axis: &str, u: f64, v: f64, w: f64) -> Vec<f64> {
    let (u, v, w) = (py_round(u, 2), py_round(v, 2), py_round(w, 2));
    match axis {
        "z" => vec![u, v, w],
        "y" => vec![u, w, v],
        _ => vec![w, u, v],
    }
}

// py: backend/app/services/milling_step_document.py::tool_path @ 577d40effe04
pub fn tool_path(prisms: &[Prism], radius: f64, side: i64, entry: f64, tolerance: Option<f64>) -> ScResult<Vec<Vec<f64>>> {
    let tolerance = tolerance.unwrap_or(PATH_SIMPLIFY_MM);
    let mut points: Vec<Vec<f64>> = vec![];
    let mut ordered: Vec<&Prism> = prisms.iter().collect();
    ordered.sort_by(|a, b| {
        let ka = if side > 0 { -a.high } else { a.low };
        let kb = if side > 0 { -b.high } else { b.low };
        ka.partial_cmp(&kb).unwrap_or(std::cmp::Ordering::Equal)
    });
    for prism in ordered {
        let far = if side > 0 { prism.low } else { prism.high };
        let core = if radius > EPS { rc(prism.shape.buffer(-radius * 0.98, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?) } else { prism.shape.clone() };
        let mut loops: Vec<Vec<(f64, f64)>> = vec![];
        for item in geo::polygon_parts(&core)? {
            if item.is_polygon() && !item.is_empty()? && item.area()? > EPS {
                loops.push(rc(item.simplify(tolerance, true)?).exterior_coords()?);
            }
        }
        if loops.is_empty() {
            let centre = if prism.shape.area()? > EPS { Some(rc(prism.shape.representative_point()?)) } else { None };
            match centre {
                Some(c) if !c.is_empty()? => loops = vec![vec![(c.x()?, c.y()?)]],
                _ => continue,
            }
        }
        for lp in loops {
            let (u, v) = lp[0];
            points.push(_point(&prism.axis, u, v, entry));
            points.extend(lp.iter().map(|(u, v)| _point(&prism.axis, *u, *v, far)));
            let (lu, lv) = lp[lp.len() - 1];
            points.push(_point(&prism.axis, lu, lv, entry));
        }
    }
    if points.len() > PATH_POINTS && tolerance < 20.0 {
        return Ok(tool_path(prisms, radius, side, entry, Some(tolerance * 2.0))?);
    }
    Ok(points)
}

// py: backend/app/services/milling_step_document.py::_subtract @ 24f31ca80dae
pub fn _subtract(bands: &[Band], others: &[Band]) -> ScResult<Vec<Band>> {
    let edges = sorted_unique(bands.iter().chain(others.iter()).flat_map(|(z0, z1, _)| [*z0, *z1]));
    let mut result = vec![];
    for pair in edges.windows(2) {
        let (z0, z1) = (pair[0], pair[1]);
        if z1 - z0 <= EPS {
            continue;
        }
        let middle = (z0 + z1) / 2.0;
        let shape = match bands.iter().find(|(a, b, _)| a - EPS <= middle && middle <= b + EPS) {
            Some(item) => &item.2,
            None => continue,
        };
        let covering: Vec<Shape> = others
            .iter()
            .filter(|(a, b, _)| a - EPS <= middle && middle <= b + EPS)
            .map(|item| item.2.clone())
            .collect();
        let rest = if covering.is_empty() { shape.clone() } else { rc(shape.difference(&*geo::unary_union(&covering)?)?) };
        if rest.area()? > EPS {
            result.push((z0, z1, rest));
        }
    }
    Ok(_merge_bands(result)?)
}

// py: backend/app/services/milling_step_document.py::_part_rect @ 4818025b548a
pub fn _part_rect(frame: &Frame, axis: &str) -> ScResult<Shape> {
    let (u, v) = plane(axis)?;
    let (u, v) = (ix(u)?, ix(v)?);
    Ok(rc(shapely::box_(frame.part_low[u], frame.part_low[v], frame.part_high[u], frame.part_high[v], true)?
        .intersection(&*frame.rect(axis)?)?))
}

// py: backend/app/services/milling_step_document.py::_rings @ 8a32f8860cd1
pub fn _rings(shape: &Shape, tolerance: Option<f64>, sliver_mm: Option<f64>) -> ScResult<Vec<Value>> {
    let tolerance = tolerance.unwrap_or(SIMPLIFY_MM);
    let sliver_mm = sliver_mm.unwrap_or(0.0);
    let ring_value = |coords: &[(f64, f64)]| -> Value {
        Value::Array(
            coords[..coords.len().saturating_sub(1)]
                .iter()
                .map(|(x, y)| json!([num_f(py_round(*x, 2)), num_f(py_round(*y, 2))]))
                .collect(),
        )
    };
    let mut result = vec![];
    for item in geo::polygon_parts(shape)? {
        if !item.is_polygon() || item.area()? <= EPS {
            continue;
        }
        if sliver_mm != 0.0 && item.area()? < sliver_mm * item.length()? / 2.0 {
            continue;
        }
        let item = rc(item.simplify(tolerance, true)?);
        result.push(json!({
            "outer": ring_value(&item.exterior_coords()?),
            "holes": item.interiors_coords()?.iter().map(|ring| ring_value(ring)).collect::<Vec<_>>(),
        }));
    }
    Ok(result)
}

// py: backend/app/services/milling_step_document.py::_bands_payload @ 6b831d8f6f41
pub fn _bands_payload(bands: &[Band], tolerance: Option<f64>, sliver_mm: Option<f64>) -> ScResult<Vec<Value>> {
    let mut out = vec![];
    for (z0, z1, shape) in bands {
        let rings = _rings(shape, tolerance, sliver_mm)?;
        if !rings.is_empty() {
            out.push(json!({"z": [num_f(py_round(*z0, 3)), num_f(py_round(*z1, 3))], "regions": rings}));
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_step_document.py::_coaxial @ 1829ba15da21
pub fn _coaxial(face: &Value, along: &str, centre: (f64, f64)) -> ScResult<Option<f64>> {
    let geometry = or(get(face, "analytic_geometry"), &NONE);
    let direction = as_list(or(get(geometry, "axis_direction"), &NONE));
    let origin = as_list(or(get(geometry, "axis_origin_mm"), &NONE));
    let radius = _number(get(geometry, "radius_mm"));
    let radius = match radius {
        Some(r) if py_eq(get(face, "type"), &json!("cylinder")) && direction.len() == 3 && origin.len() == 3 && r != 0.0 => r,
        _ => return Ok(None),
    };
    if (py_float(&direction[ix(along)?])?.abs() - 1.0).abs() > 1e-3 {
        return Ok(None);
    }
    let (u, v) = plane(along)?;
    if py_hypot(py_float(&origin[ix(u)?])? - centre.0, py_float(&origin[ix(v)?])? - centre.1) > 0.05 {
        return Ok(None);
    }
    Ok(Some(radius))
}

/// Pre-milling removal prisms from a laser-cut blank (`stock.source == "laser_blank"`).
/// Credits only the outer laser-cut scrap outside `stock.outline_mm` and full-thickness
/// through-openings that appear on both top and bottom plate skins; never fires for pure milling.
pub fn laser_blank_prisms(review: &Value, faces: &PartFaces, frame: &Frame) -> ScResult<Vec<Prism>> {
    let stock = or(get(review, "stock"), &NONE);
    if get_str(stock, "source") != Some("laser_blank") {
        return Ok(vec![]);
    }
    let axis = "z";
    let i = ix(axis)?;
    let (z_lo, z_hi) = (frame.low[i], frame.high[i]);
    if z_hi - z_lo <= EPS {
        return Ok(vec![]);
    }
    let mut prisms: Vec<Prism> = vec![];
    let outline_pts = _from_centre(get(stock, "outline_mm"), frame, axis)?;
    if outline_pts.len() >= 3 {
        let blank = rc(rc(Geometry::polygon(&outline_pts, &[])?)
            .buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
        if !blank.is_empty()? && blank.area()? > EPS {
            let outer_scrap = rc(frame.section(axis)?.difference(&blank)?);
            if !outer_scrap.is_empty()? && outer_scrap.area()? > EPS {
                prisms.push(Prism::__init__(axis, outer_scrap, z_lo, z_hi, false, None));
            }
        }
    }
    let tol = 0.05;
    let mut bot_holes: Vec<Shape> = vec![];
    let mut top_holes: Vec<Shape> = vec![];
    for face in faces.faces.values() {
        if get_str(face, "type") != Some("plane") || !_face_matches_axis(face, axis) {
            continue;
        }
        let Some(level) = _face_level(face, axis) else { continue };
        if (level - frame.part_low[i]).abs() <= tol {
            bot_holes.extend(_inner_rings(face)?);
        } else if (level - frame.part_high[i]).abs() <= tol {
            top_holes.extend(_inner_rings(face)?);
        }
    }
    if !bot_holes.is_empty() && !top_holes.is_empty() {
        let bot_u = geo::unary_union(&bot_holes)?;
        let top_u = geo::unary_union(&top_holes)?;
        let through_holes = rc(bot_u.intersection(&top_u)?);
        if !through_holes.is_empty()? && through_holes.area()? > EPS {
            prisms.push(Prism::__init__(axis, through_holes, z_lo, z_hi, false, None));
        }
    }
    try_filter(prisms, |prism| Ok(prism.high - prism.low > EPS && !prism.shape.is_empty()?))
}

fn _coaxial_cone(face: &Value, along: &str, centre: (f64, f64)) -> ScResult<Option<(f64, f64, f64, f64)>> {
    if !py_eq(get(face, "type"), &json!("cone")) {
        return Ok(None);
    }
    let geometry = or(get(face, "analytic_geometry"), &NONE);
    let direction = as_list(or(get(geometry, "axis_direction"), &NONE));
    let origin = as_list(or(get(geometry, "axis_origin_mm"), &NONE));
    let span = as_list(or(get(geometry, "axial_range_mm"), &NONE));
    let (Some(d_maj), Some(d_min)) = (
        _number(get(geometry, "major_diameter_mm")),
        _number(get(geometry, "minor_diameter_mm")),
    ) else {
        return Ok(None);
    };
    if direction.len() != 3 || origin.len() != 3 || span.len() != 2 || d_maj <= EPS {
        return Ok(None);
    }
    let i = ix(along)?;
    if (py_float(&direction[i])?.abs() - 1.0).abs() > 1e-3 {
        return Ok(None);
    }
    let (u, v) = plane(along)?;
    if py_hypot(py_float(&origin[ix(u)?])? - centre.0, py_float(&origin[ix(v)?])? - centre.1) > 0.05 {
        return Ok(None);
    }
    let (z0, z1) = (py_float(&span[0])?, py_float(&span[1])?);
    if z1 - z0 <= EPS {
        return Ok(None);
    }
    let open = as_list(or(get(geometry, "open_direction"), &NONE));
    let open_pos = if open.len() == 3 {
        py_float(&open[i]).unwrap_or(1.0) >= 0.0
    } else {
        true
    };
    let (r0, r1) = if open_pos {
        (d_min / 2.0, d_maj / 2.0)
    } else {
        (d_maj / 2.0, d_min / 2.0)
    };
    Ok(Some((z0, z1, r0, r1)))
}

// py: backend/app/services/milling_step_document.py::turning_prisms @ 5387e5da929a
pub fn turning_prisms(operations: &[Value], faces: &PartFaces, frame: &Frame) -> ScResult<Vec<Prism>> {
    let along = match frame.along {
        Some(along) => along,
        None => return Ok(vec![]),
    };
    if !operations.iter().any(|row| str_or_empty(get(row, "operation_type")).starts_with("turn_")) {
        return Ok(vec![]);
    }
    let (u, v) = plane(along)?;
    let i = ix(along)?;
    let centre = (frame.origin[ix(u)?], frame.origin[ix(v)?]);
    let section = frame.section(along)?;
    let (low, high) = (frame.part_low[i], frame.part_high[i]);
    let mut prisms = vec![
        Prism::__init__(along, section.clone(), frame.low[i], low, false, None),
        Prism::__init__(along, section.clone(), high, frame.high[i], false, None),
    ];
    let profile = operations
        .iter()
        .find(|row| py_eq(get(row, "operation_type"), &json!("turn_finish_profile")))
        .or_else(|| operations.iter().find(|row| py_eq(get(row, "operation_type"), &json!("turn_rough_profile"))));
    let profile_points = get(or(get(profile.unwrap_or(&NONE), "params"), &NONE), "profile_points");
    let mut points: Vec<(f64, f64)> = vec![];
    for point in items_if_list(profile_points) {
        if !is_dict(point) {
            continue;
        }
        let x = _number(get(point, "x"));
        let r = _number(get(point, "radius"));
        if let (Some(x), Some(r)) = (x, r) {
            if r != 0.0 {
                points.push((x, r));
            }
        }
    }
    points.sort_by(|a, b| {
        a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal).then(a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
    });
    for pair in points.windows(2) {
        let ((x0, r0), (x1, r1)) = (pair[0], pair[1]);
        if x1 - x0 <= EPS {
            continue;
        }
        let count = if (r1 - r0).abs() <= EPS { 1 } else { TAPER_BANDS };
        for index in 0..count {
            let a = x0 + (x1 - x0) * index as f64 / count as f64;
            let b = x0 + (x1 - x0) * (index + 1) as f64 / count as f64;
            let radius = r0 + (r1 - r0) * (index as f64 + 0.5) / count as f64;
            let ring = rc(section.difference(&rc(rc(Geometry::point(centre.0, centre.1)?).buffer(radius, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?))?);
            if ring.area()? > EPS {
                prisms.push(Prism::__init__(along, ring, frame.origin[i] + a, frame.origin[i] + b, false, None));
            }
        }
    }
    // Credit turned OD stock removed outside `turned_radius` over `span` for `turned_profile`
    // milling handoffs (e.g. hex/flat bosses turned round before milling flats).
    for row in operations {
        if get_str(row, "operation_type") != Some("turned_profile") {
            continue;
        }
        let params = or(get(row, "params"), &NONE);
        let op_axis = get_str(params, "axis").map(|s| s.to_lowercase());
        if op_axis.as_deref() != Some(along) {
            continue;
        }
        let Some(turned_r) = _number(get(params, "turned_radius")).filter(|r| *r > EPS) else {
            continue;
        };
        let span = as_list(get(params, "span"));
        if span.len() != 2 {
            continue;
        }
        let (Ok(s0), Ok(s1)) = (py_float(&span[0]), py_float(&span[1])) else {
            continue;
        };
        let (a, b) = (pmin(s0, s1), pmax(s0, s1));
        if b - a <= EPS {
            continue;
        }
        let ring = rc(section.difference(&rc(rc(Geometry::point(centre.0, centre.1)?)
            .buffer(turned_r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?))?);
        if ring.area()? > EPS {
            prisms.push(Prism::__init__(along, ring, a, b, false, None));
        }
    }
    // Collect coaxial external cylinders so internal face-groove rings do not erase inner bosses.
    let mut ext_cyls: Vec<(f64, f64, f64)> = vec![];
    for face in faces.faces.values() {
        if py_eq(get(face, "material_side"), &json!("external")) {
            if let Some(radius) = _coaxial(face, along, centre)? {
                let span = as_list(or(get(or(get(face, "analytic_geometry"), &NONE), "axial_range_mm"), &NONE));
                if radius > EPS && span.len() == 2 {
                    let (z0, z1) = (py_float(&span[0])?, py_float(&span[1])?);
                    if z1 - z0 > EPS {
                        ext_cyls.push((radius, z0, z1));
                    }
                }
            }
        }
    }
    for face in faces.faces.values() {
        if !py_eq(get(face, "material_side"), &json!("internal")) {
            continue;
        }
        if let Some(radius) = _coaxial(face, along, centre)? {
            let span = as_list(or(get(or(get(face, "analytic_geometry"), &NONE), "axial_range_mm"), &NONE));
            if radius > EPS && span.len() == 2 {
                let (z0, z1) = (py_float(&span[0])?, py_float(&span[1])?);
                if z1 - z0 <= EPS {
                    continue;
                }
                let mut cuts: Vec<f64> = vec![z0, z1];
                for &(er, ez0, ez1) in &ext_cyls {
                    if er < radius - EPS && ez1 > z0 + EPS && ez0 < z1 - EPS {
                        cuts.push(ez0.clamp(z0, z1));
                        cuts.push(ez1.clamp(z0, z1));
                    }
                }
                cuts.sort_by(|a, b| a.total_cmp(b));
                let outer_disk = rc(rc(Geometry::point(centre.0, centre.1)?)
                    .buffer(radius, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
                for seg in cuts.windows(2) {
                    let (a, b) = (seg[0], seg[1]);
                    if b - a <= EPS {
                        continue;
                    }
                    let mid = 0.5 * (a + b);
                    let island_r = ext_cyls
                        .iter()
                        .filter(|&&(er, ez0, ez1)| er < radius - EPS && ez0 <= mid && mid <= ez1)
                        .map(|&(er, _, _)| er)
                        .fold(0.0_f64, f64::max);
                    let shape = if island_r > EPS {
                        rc(outer_disk.difference(&rc(rc(Geometry::point(centre.0, centre.1)?)
                            .buffer(island_r, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?))?)
                    } else {
                        outer_disk.clone()
                    };
                    if shape.area()? > EPS {
                        prisms.push(Prism::__init__(along, shape, a, b, false, None));
                    }
                }
            }
        } else if let Some((z0, z1, r0, r1)) = _coaxial_cone(face, along, centre)? {
            let count = if (r1 - r0).abs() <= EPS { 1 } else { TAPER_BANDS };
            for index in 0..count {
                let a = z0 + (z1 - z0) * index as f64 / count as f64;
                let b = z0 + (z1 - z0) * (index + 1) as f64 / count as f64;
                let radius = r0 + (r1 - r0) * (index as f64 + 0.5) / count as f64;
                if radius > EPS {
                    let disk = rc(rc(Geometry::point(centre.0, centre.1)?)
                        .buffer(radius, CIRCLE_SEGMENTS, Cap::Round, Join::Round, 5.0)?);
                    prisms.push(Prism::__init__(along, disk, a, b, false, None));
                }
            }
        }
    }
    try_filter(prisms, |prism| Ok(prism.high - prism.low > EPS && !prism.shape.is_empty()?))
}

// py: backend/app/services/milling_step_document.py::_rotated_axis @ 0c59ca692d1a
pub fn _rotated_axis(vector: &Value, rotation: &Value) -> ScResult<Vec<f64>> {
    let rows = as_list(rotation);
    if !truthy(rotation) || rows.len() != 3 {
        return as_list(vector).iter().map(py_float).collect();
    }
    let vector = as_list(vector);
    let mut out = vec![];
    for row in rows {
        let row = as_list(row);
        let mut total = 0.0;
        for index in 0..3 {
            let a = py_float(row.get(index).ok_or_else(|| ScError::index_error("list index out of range"))?)?;
            let b = py_float(vector.get(index).ok_or_else(|| ScError::index_error("list index out of range"))?)?;
            total += a * b;
        }
        out.push(total);
    }
    Ok(out)
}

// py: backend/app/services/milling_step_document.py::wire_edm_prisms @ f63c507e1fde
pub fn wire_edm_prisms(feature: &Value, faces: &PartFaces, rotation: Option<&Value>) -> ScResult<Vec<Prism>> {
    let vector = or(get(feature, "axis"), &NONE);
    if !py_eq(get(feature, "kind"), &json!("keyway"))
        || !py_eq(get(feature, "method"), &json!("wire_edm"))
        || as_list(vector).len() != 3
    {
        return Ok(vec![]);
    }
    let direction = _rotated_axis(vector, rotation.unwrap_or(&NONE))?;
    let best = py_max_by_key(0..3usize, |index| PyFloat(direction[*index].abs())).unwrap();
    let along = ["x", "y", "z"][best];
    let mut own: Vec<&Value> = vec![];
    for index in as_list(get(feature, "face_ids")) {
        let key = format!("F{}", py_int_of(index)? + 1);
        if let Some(face) = faces.get(&key) {
            own.push(face);
        }
    }
    let (u, v) = plane(along)?;
    let mut bore: Option<(f64, f64, f64)> = None;
    for face in &own {
        let origin = as_list(or(get(or(get(face, "analytic_geometry"), &NONE), "axis_origin_mm"), &NONE));
        if !py_eq(get(face, "type"), &json!("cylinder"))
            || !py_eq(get(face, "material_side"), &json!("internal"))
            || origin.len() != 3
        {
            continue;
        }
        let point = (py_float(&origin[ix(u)?])?, py_float(&origin[ix(v)?])?);
        let radius = _coaxial(face, along, point)?;
        if let Some(radius) = radius {
            if radius != 0.0 && bore.map_or(true, |b| radius > b.2) {
                bore = Some((point.0, point.1, radius));
            }
        }
    }
    let bore = match bore {
        Some(b) => b,
        None => return Ok(vec![]),
    };
    let width = or_f(_number(get(feature, "width_mm")), 0.0);
    let (mut walls, mut low, mut high): (Vec<Shape>, Option<f64>, Option<f64>) = (vec![], None, None);
    for face in &own {
        let bounds = or(get(face, "bbox"), &NONE);
        let mut values = vec![];
        for key in [u, v, along] {
            for end in ["min", "max"] {
                values.push(_number(get(bounds, &format!("{key}_{end}"))));
            }
        }
        if !py_eq(get(face, "type"), &json!("plane"))
            || values.iter().any(|x| x.is_none())
            || last_lower(&str_or_empty(get(face, "side"))) == along
        {
            continue;
        }
        let vals: Vec<f64> = values.into_iter().map(|x| x.unwrap()).collect();
        let (u0, u1, v0, v1, a0, a1) = (vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]);
        let mut far = f64::NEG_INFINITY;
        let mut first = true;
        for cu in [u0, u1] {
            for cv in [v0, v1] {
                let d = py_hypot(cu - bore.0, cv - bore.1);
                if first || d > far {
                    far = d;
                    first = false;
                }
            }
        }
        if far > bore.2 + 2.0 * width + 0.5 {
            continue;
        }
        walls.push(rc(shapely::box_(u0, v0, pmax(u1, u0 + 1e-3), pmax(v1, v0 + 1e-3), true)?));
        match (low, high) {
            (None, _) | (_, None) => {
                low = Some(a0);
                high = Some(a1);
            }
            (Some(l), Some(h)) => {
                low = Some(pmin(l, a0));
                high = Some(pmax(h, a1));
            }
        }
    }
    let hull = if walls.is_empty() { None } else { Some(rc(geo::unary_union(&walls)?.convex_hull()?)) };
    let hull = match hull {
        Some(hull) if hull.area()? > EPS => hull,
        _ => return Ok(vec![]),
    };
    let (low, high) = (low.unwrap(), high.unwrap());
    if high - low <= EPS {
        return Ok(vec![]);
    }
    Ok(vec![Prism::__init__(along, hull, low, high, false, None)])
}

// py: backend/app/services/milling_step_document.py::_region_step @ fc9a37bbabaf
pub fn _region_step(
    number: i64,
    step_id: &str,
    label: &str,
    kind: &str,
    rule: &str,
    axis: Option<&str>,
    removed: &[Band],
) -> ScResult<Value> {
    Ok(json!({
        "id": step_id, "number": number, "label": label, "operation_type": kind, "setup_rank": null,
        "face_selector": null, "status": "ready", "reason": null, "tool": null, "rule": rule, "tool_axis": axis,
        "tool_side": 1, "path": [], "cut_mm3": _volume(removed)?.rounded(1), "left_mm3": 0.0,
        "cut": _bands_payload(removed, None, None)?, "left": [],
    }))
}

// py: backend/app/services/milling_step_document.py::document_edm_features @ a70d777398d7
/// ``body.geometry_data`` is the input (Python reads the body); also accepts a full `body` dict
/// containing `geometry_data` defensively so callers passing either shape resolve `step_sorter`.
pub fn document_edm_features(body_geometry_data: &Value, node_id: Option<&str>) -> Value {
    let empty = json!({});
    let raw = if truthy(body_geometry_data) { body_geometry_data } else { &empty };
    let geometry = if !truthy(get(raw, "step_sorter"))
        && !truthy(get(raw, "step_sorter_parts"))
        && is_dict(get(raw, "geometry_data"))
    {
        get(raw, "geometry_data")
    } else {
        raw
    };
    let sorter = crate::step_sorter_parts::step_sorter_for_node(geometry, node_id.unwrap_or(""), None).cloned().unwrap_or(Value::Null);
    Value::Array(crate::hooks::part_edm_features(&sorter))
}

fn _machining_frame<'a>(part: &'a Value, review: &'a Value) -> &'a Value {
    let from_part = get(part, "machining_frame");
    if truthy(from_part) {
        from_part
    } else {
        get(or(get(review, "stock"), &NONE), "machining_frame")
    }
}

// py: backend/app/services/milling_step_document.py::build_step_document @ 056799e2de79
pub fn build_step_document(review: &Value, part: &Value, edm_features: Option<&Value>) -> ScResult<Value> {
    let started = sc_py::MonotonicTimer::now();
    let frame = Frame::__init__(or(get(review, "stock"), &NONE), or(get(review, "finished_envelope"), &NONE))?;
    let faces = PartFaces::__init__(face_map(part, &frame, true)?);
    let mut ledger = Ledger::__init__(&frame)?;
    let mut steps: Vec<Value> = vec![];
    let mut left_bands: Vec<Band> = vec![];
    let mut no_rule: Vec<Value> = vec![];
    let mut step_left: Vec<(usize, Vec<Band>, Vec<Band>, Vec<Band>)> = vec![];
    let mut holes: IndexMap<String, Vec<Shape>> = IndexMap::new();
    let mut floors: Vec<(&Value, String, i64)> = vec![];
    let mut number: i64 = 0;
    let mut edm: Vec<(&Value, Vec<Prism>)> = vec![];
    let frame_rot = _machining_frame(part, review);
    for feature in as_list(edm_features.unwrap_or(&NONE)) {
        edm.push((feature, wire_edm_prisms(feature, &faces, Some(frame_rot))?));
    }
    let operations = as_list(or(get(review, "operations"), &NONE));
    let laser_cut = laser_blank_prisms(review, &faces, &frame)?;
    let mut laser_removed: Vec<Band> = vec![];
    for prism in &laser_cut {
        laser_removed.extend(ledger.take(prism)?);
    }
    if !laser_removed.is_empty() {
        number += 1;
        steps.push(_region_step(
            number,
            "laser",
            "Laser cut the blank profile",
            "laser",
            "laser",
            Some("z"),
            &_merge_bands(laser_removed)?,
        )?);
    }
    let turned = turning_prisms(operations, &faces, &frame)?;
    let mut removed: Vec<Band> = vec![];
    for prism in &turned {
        removed.extend(ledger.take(prism)?);
    }
    if !removed.is_empty() {
        number += 1;
        steps.push(_region_step(
            number,
            "turning",
            "Turn the round shape on the lathe",
            "turning",
            "turned",
            frame.along,
            &_merge_bands(removed)?,
        )?);
    }
    let mut surface_faces: IndexMap<String, IndexSet<String>> = IndexMap::new();
    for row in operations {
        if py_eq(get(row, "operation_type"), &json!(SURFACE_TYPE)) && py_eq(get(row, "status"), &json!("ready")) {
            let params = or(get(row, "params"), &NONE);
            let set = surface_faces.entry(str_or_empty(get(params, "face_selector"))).or_default();
            for face in items_if_list(get(params, "faces")) {
                if is_dict(face) {
                    set.insert(py_str(get(face, "id")));
                }
            }
        }
    }
    let mut for_surface: IndexMap<(String, String), Vec<Prism>> = IndexMap::new();
    let later: Vec<Prism> = edm.iter().flat_map(|(_, prisms)| prisms.iter().cloned()).collect();
    for row in operations {
        let kind = str_or_empty(get(row, "operation_type"));
        if kind.starts_with("turn_") || NO_VOLUME_TYPES.contains(&kind.as_str()) {
            continue;
        }
        let mut rest_used: Vec<Value> = vec![];
        let row_params = or(get(row, "params"), &NONE);
        let selector = str_or_empty(get(row_params, "face_selector"));
        let ready = py_eq(get(row, "status"), &json!("ready"));
        let (cut, mut left, rule): (Vec<Prism>, Vec<Prism>, Option<String>);
        if kind == SURFACE_TYPE {
            let faces_of: Vec<String> =
                items_if_list(get(row_params, "faces")).iter().filter(|f| is_dict(f)).map(|f| py_str(get(f, "id"))).collect();
            let mut found = vec![];
            if ready {
                for face in &faces_of {
                    found.extend(for_surface.shift_remove(&(selector.clone(), face.clone())).unwrap_or_default());
                }
                if found.is_empty() && !faces_of.is_empty() {
                    found.extend(_surface_external_cylinder_prisms(&faces_of, &faces, &frame)?);
                }
            }
            if found.is_empty() {
                if ready && !faces_of.is_empty() {
                    no_rule.push(get(row, "id").clone());
                }
                continue;
            }
            cut = found;
            left = vec![];
            rule = Some("surface".to_string());
        } else {
            let result = step_regions(row, &faces, &frame, Some(&ledger), &later, Some(&mut rest_used))?;
            cut = result.0;
            left = result.1;
            rule = result.2;
        }
        number += 1;
        if kind == "level_rough" && ready {
            for prism in left.iter_mut() {
                if let Some(face) = &prism.face {
                    if surface_faces.get(&selector).map_or(false, |set| set.contains(face)) {
                        prism.stays = false;
                        for_surface.entry((selector.clone(), face.clone())).or_default().push(prism.clone());
                    }
                }
            }
        }
        if rule.is_none() {
            no_rule.push(get(row, "id").clone());
        }
        if matches!(rule.as_deref(), Some("hole") | Some("pocket")) {
            for prism in cut.iter().chain(left.iter()) {
                holes.entry(prism.axis.clone()).or_default().push(prism.shape.clone());
            }
        }
        if kind == "level_rough" {
            let entry_side = _selector(get(row_params, "face_selector")).1;
            for level in as_list(get(row_params, "levels")) {
                if let Some(face) = faces.get(&py_str(get(level, "id"))) {
                    if truthy(face) {
                        let a = get(level, "axis");
                        floors.push((face, if truthy(a) { py_str(a) } else { "z".to_string() }, entry_side));
                    }
                }
            }
        }
        let mut removed = vec![];
        for prism in &cut {
            removed.extend(ledger.take(prism)?);
        }
        let mut left_z = vec![];
        for prism in &left {
            left_z.extend(prism.z_bands()?);
        }
        let kept = ledger.clip(&left_z)?;
        left_bands.extend(kept.iter().cloned());
        let staying = if ready {
            let mut stay_z = vec![];
            for prism in left.iter().filter(|prism| prism.stays) {
                stay_z.extend(prism.z_bands()?);
            }
            ledger.clip(&stay_z)?
        } else {
            kept.clone()
        };
        let cornering = if ready {
            let mut corner_z = vec![];
            for prism in left.iter().filter(|prism| !prism.stays) {
                corner_z.extend(prism.z_bands()?);
            }
            ledger.clip(&corner_z)?
        } else {
            vec![]
        };
        let tool = _tool(row, row_params);
        let (axis, side) = _selector(get(row_params, "face_selector"));
        let source = if !cut.is_empty() { &cut } else { &left };
        let shown: Vec<Prism> = source
            .iter()
            .filter(|prism| rule.as_deref() != Some("turned_profile") || prism.axis == axis)
            .cloned()
            .collect();
        let radius = or_f(tool.as_ref().and_then(|t| _number(get(t, "diameter_mm"))), 0.0) / 2.0;
        let path = tool_path(&shown, radius, side, frame.entry(axis, side)?, None)?;
        let mut step = json!({
            "id": get(row, "id"), "number": number, "label": get(row, "label"), "operation_type": kind,
            "setup_rank": get(row_params, "setup_rank"), "face_selector": get(row_params, "face_selector"),
            "status": get(row, "status"),
            "reason": if !ready { get(row, "coverage_note").clone() } else { Value::Null },
            "tool": tool.unwrap_or(Value::Null), "rule": rule, "tool_axis": axis, "tool_side": side, "path": path,
            "cut_mm3": _volume(&removed)?.rounded(1), "left_mm3": _volume(&kept)?.rounded(1),
            "cut": _bands_payload(&removed, None, None)?, "left": _bands_payload(&kept, None, None)?,
            "stays": [], "corner": [],
        });
        if !rest_used.is_empty() {
            step["rest_tools"] = Value::Array(_rest_summary(&rest_used));
        }
        steps.push(step);
        step_left.push((steps.len() - 1, kept, staying, cornering));
    }
    for (index, (feature, prisms)) in edm.iter().enumerate() {
        let mut removed = vec![];
        for prism in prisms {
            removed.extend(ledger.take(prism)?);
        }
        if !removed.is_empty() {
            number += 1;
            let width = _number(get(feature, "width_mm"));
            let wide = match width {
                Some(w) if w != 0.0 => format!(", {} mm wide,", sc_py::py_format("g", w)?),
                _ => String::new(),
            };
            steps.push(_region_step(
                number,
                &format!("wire-edm-{}", index + 1),
                &format!("Cut the bore keyway{wide} by wire EDM"),
                "wire_edm",
                "wire_edm",
                Some(&prisms[0].axis),
                &_merge_bands(removed)?,
            )?);
        }
    }
    let wire_corner_faces = _wire_edm_sharp_corner_faces(review, edm_features, Some(frame_rot))?;
    if !wire_corner_faces.is_empty() {
        let mut corner_removed: Vec<Band> = vec![];
        let mut corner_axis: Option<String> = None;
        for (position, _, staying, _) in &step_left {
            if staying.is_empty() {
                continue;
            }
            let step = &steps[*position];
            if get_str(step, "operation_type") != Some("finish_envelope")
                || get_str(step, "status") != Some("ready")
            {
                continue;
            }
            let step_axis = str_or_empty(get(step, "tool_axis"));
            let Some(allowed_faces) = wire_corner_faces.get(&step_axis) else {
                continue;
            };
            let taken = _take_wire_edm_sharp_corners(&mut ledger, staying, &faces, allowed_faces)?;
            if !taken.is_empty() {
                corner_axis.get_or_insert(step_axis);
                corner_removed.extend(taken);
            }
        }
        if !corner_removed.is_empty() {
            number += 1;
            steps.push(_region_step(
                number,
                "wire-edm-corners",
                "Clean sharp inside corners by wire EDM",
                "wire_edm",
                "wire_edm",
                corner_axis.as_deref(),
                &_merge_bands(corner_removed)?,
            )?);
        }
    }
    for (position, kept, staying, cornering) in &step_left {
        let step = &mut steps[*position];
        if !kept.is_empty() {
            let final_ = ledger.clip(kept)?;
            step["left_mm3"] = _volume(&final_)?.rounded(1);
            step["left"] = Value::Array(_bands_payload(&final_, None, None)?);
        }
        let final_stays = if staying.is_empty() { vec![] } else { ledger.clip(staying)? };
        step["stays_mm3"] = _volume(&final_stays)?.rounded(1);
        step["stays_face_ids"] = json!(_touching_faces(&final_stays, &faces)?);
        step["stays"] = Value::Array(_bands_payload(&final_stays, None, None)?);
        let final_corner = if cornering.is_empty() { vec![] } else { ledger.clip(cornering)? };
        step["corner_mm3"] = _volume(&final_corner)?.rounded(1);
        step["corner_face_ids"] = json!(_touching_faces(&final_corner, &faces)?);
        step["corner"] = Value::Array(_bands_payload(&final_corner, None, None)?);
    }
    for (prism, label) in _unplanned_openings(&floors, &faces, &holes)? {
        number += 1;
        let kept = ledger.clip(&prism.z_bands()?)?;
        if kept.is_empty() {
            continue;
        }
        left_bands.extend(kept.iter().cloned());
        steps.push(json!({
            "id": format!("unplanned-{number}"), "number": number, "label": label, "operation_type": "unplanned",
            "setup_rank": null, "face_selector": null, "status": "unavailable",
            "reason": "We have no step for this feature yet.", "tool": null, "rule": "unplanned",
            "tool_axis": prism.axis, "tool_side": 1, "path": [],
            "cut_mm3": 0.0, "left_mm3": _volume(&kept)?.rounded(1), "cut": [],
            "left": _bands_payload(&kept, None, None)?,
            "stays_mm3": _volume(&kept)?.rounded(1),
            "stays_face_ids": json!(_touching_faces(&kept, &faces)?),
            "stays": _bands_payload(&kept, None, None)?,
            "corner_mm3": 0.0, "corner_face_ids": [], "corner": [],
        }));
    }
    let part_volume = if truthy(get(part, "volume_is_exact")) { _number(get(part, "volume")) } else { None };
    // `remaining` and `left_volume` are Python sums: an empty one is the int 0 (only `left_mm3` keeps it as it is).
    let remaining_sum = ledger.volume()?;
    let left_sum = ledger.overlap(&left_bands)?;
    let (remaining, left_volume) = (remaining_sum.value, left_sum.value);
    let sinker_edm_mm3 = _sinker_edm_volume_mm3(review, edm_features);
    let removable = frame.volume - or_f(part_volume, 0.0);
    let pv_truthy = part_volume.map_or(false, |v| v != 0.0);
    let unexplained = if pv_truthy { Some(remaining - or_f(part_volume, 0.0) - left_volume - sinker_edm_mm3) } else { None };
    let rest = _subtract(&ledger.bands, &left_bands)?;
    let r3 = |x: f64| num_f(py_round(x, 3));
    Ok(json!({
        "schema": SCHEMA, "frame": "step", "origin": frame.origin.iter().map(|a| r3(*a)).collect::<Vec<_>>(),
        "stock": {"min": frame.low.iter().map(|a| r3(*a)).collect::<Vec<_>>(),
                  "max": frame.high.iter().map(|a| r3(*a)).collect::<Vec<_>>()},
        "rest": _bands_payload(&rest, Some(PATH_SIMPLIFY_MM), Some(0.5))?,
        "stock_mm3": num_f(py_round(frame.volume, 1)),
        "part_mm3": if pv_truthy { num_f(py_round(part_volume.unwrap(), 1)) } else { Value::Null },
        "removed_mm3": num_f(py_round(frame.volume - remaining, 1)), "left_mm3": left_sum.rounded(1),
        "sinker_edm_mm3": num_f(py_round(sinker_edm_mm3, 1)),
        "unexplained_mm3": unexplained.map(|u| num_f(py_round(u, 1))).unwrap_or(Value::Null),
        "unexplained_share": match unexplained {
            Some(u) if removable > 0.0 => num_f(py_round(u / removable, 4)),
            _ => Value::Null,
        },
        "no_volume_rule": no_rule, "sloped_faces": _sloped_faces(&faces), "steps": steps,
        "seconds": num_f(py_round(started.elapsed().as_secs_f64(), 3)),
    }))
}

// py: backend/app/services/milling_step_document.py::_unplanned_openings @ f5a70ecc51a7
pub fn _unplanned_openings(
    floors: &[(&Value, String, i64)],
    faces: &PartFaces,
    holes: &IndexMap<String, Vec<Shape>>,
) -> ScResult<Vec<(Prism, String)>> {
    let mut found = vec![];
    let mut taken: IndexMap<String, Vec<Shape>> = IndexMap::new();
    for (face, axis, outward) in floors {
        let (face, outward) = (*face, *outward);
        let floor = match _face_level(face, axis) {
            Some(f) if axis == "z" => f,
            _ => continue,
        };
        let above = _tops(face, faces, axis, outward)?;
        let tops = if above.is_empty() {
            None
        } else {
            Some(geo::unary_union(&above.iter().map(|(_, o)| o.clone()).collect::<Vec<_>>())?)
        };
        let mut pool: Vec<Shape> = holes.get(axis).cloned().unwrap_or_default();
        pool.extend(taken.get(axis).cloned().unwrap_or_default());
        let mut covered = geo::unary_union(&pool)?;
        for ring in _inner_rings(face)? {
            if let Some(tops) = &tops {
                if rc(tops.intersection(&ring)?).area()? >= 0.5 * ring.area()? {
                    continue;
                }
            }
            let rest = if !covered.is_empty()? { rc(ring.difference(&covered)?) } else { ring.clone() };
            if rest.area()? < pmax(10.0, 0.02 * ring.area()?) {
                continue;
            }
            let (u, v) = plane(axis)?;
            let grown = rc(ring.buffer(1.0, 16, Cap::Round, Join::Round, 5.0)?);
            let mut reach = vec![];
            for other in faces.faces.values() {
                let bounds = or(get(other, "bbox"), &NONE);
                let low = _number(get(bounds, &format!("{axis}_min")));
                let high = _number(get(bounds, &format!("{axis}_max")));
                let cu = _number(get(bounds, &format!("{u}_center")));
                let cv = _number(get(bounds, &format!("{v}_center")));
                let (low, high, cu, cv) = match (low, high, cu, cv) {
                    (Some(a), Some(b), Some(c), Some(d)) => (a, b, c, d),
                    _ => continue,
                };
                if high - low <= 0.5 || std::ptr::eq(other, face) {
                    continue;
                }
                let starts = if outward > 0 { (high - floor).abs() <= 0.5 } else { (low - floor).abs() <= 0.5 };
                if starts && grown.contains(&rc(Geometry::point(cu, cv)?))? {
                    reach.push(if outward > 0 { low } else { high });
                }
            }
            if reach.is_empty() {
                continue;
            }
            let depth = if outward > 0 {
                py_min_by_key(reach.iter().cloned(), |x| PyFloat(*x)).unwrap()
            } else {
                py_max_by_key(reach.iter().cloned(), |x| PyFloat(*x)).unwrap()
            };
            if (floor - depth) * outward as f64 <= EPS {
                continue;
            }
            let centre = rc(rest.centroid()?);
            let label = format!(
                "Opening at {}, {} mm, {} mm deep",
                sc_py::py_format(".0f", centre.x()?)?,
                sc_py::py_format(".0f", centre.y()?)?,
                sc_py::py_format(".0f", (floor - depth).abs())?
            );
            found.push((Prism::__init__(axis, rest.clone(), depth, floor, false, None), label));
            taken.entry(axis.clone()).or_default().push(rest.clone());
            covered = geo::unary_union(&[covered, rest])?;
        }
    }
    Ok(found)
}

// py: backend/app/services/milling_step_document.py::_touching_faces @ 0d105bb72d13
pub fn _touching_faces(bands: &[Band], faces: &PartFaces) -> ScResult<Vec<i64>> {
    let mut found: Vec<i64> = vec![];
    for (z0, z1, shape) in bands {
        let near = rc(shape.buffer(1.0, 16, Cap::Round, Join::Round, 5.0)?);
        for (face_id, face) in faces.faces.iter() {
            let bounds = or(get(face, "bbox"), &NONE);
            let values: Vec<Option<f64>> = ["x_min", "y_min", "x_max", "y_max", "z_min", "z_max"]
                .iter()
                .map(|key| _number(get(bounds, key)))
                .collect();
            if values.iter().any(|x| x.is_none())
                || (py_eq(get(face, "type"), &json!("plane")) && last_lower(&str_or_empty(get(face, "side"))) == "z")
            {
                continue;
            }
            let v: Vec<f64> = values.into_iter().map(|x| x.unwrap()).collect();
            if v[5] < z0 - EPS || v[4] > z1 + EPS {
                continue;
            }
            if near.intersects(&rc(shapely::box_(v[0], v[1], pmax(v[2], v[0] + 1e-3), pmax(v[3], v[1] + 1e-3), true)?))? {
                let number = face_id.trim_start_matches('F');
                if !number.is_empty() && number.chars().all(|c| c.is_ascii_digit()) {
                    if let Ok(n) = number.parse::<i64>() {
                        if !found.contains(&(n - 1)) {
                            found.push(n - 1);
                        }
                    }
                }
            }
        }
    }
    found.sort();
    Ok(found)
}

/// Volume cut around a protruding horizontal external cylinder sculpted by a ready `surface_finish`
/// operation (e.g. `PT-010277` `F17` Ø15.4 mm horizontal boss protruding past vertical barrel `F9`).
/// Only removes stock strictly outside the solid cylinder and clear of any overlapping body faces.
fn _surface_external_cylinder_prisms(
    faces_of: &[String],
    faces: &PartFaces,
    frame: &Frame,
) -> ScResult<Vec<Prism>> {
    let mut out = vec![];
    for fid in faces_of {
        let Some(face) = faces.get(fid) else { continue };
        if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("external") {
            continue;
        }
        let Some(c_axis) = crate::face_check::_cardinal(get(face, "axis")) else { continue };
        if c_axis != "x" && c_axis != "y" {
            continue;
        }
        let fb = or(get(face, "bbox"), &NONE);
        let (u_ax, v_ax) = plane(c_axis)?;
        let (Some(a0), Some(a1), Some(u0), Some(u1), Some(v0), Some(v1)) = (
            _number(get(fb, &format!("{c_axis}_min"))),
            _number(get(fb, &format!("{c_axis}_max"))),
            _number(get(fb, &format!("{u_ax}_min"))),
            _number(get(fb, &format!("{u_ax}_max"))),
            _number(get(fb, &format!("{v_ax}_min"))),
            _number(get(fb, &format!("{v_ax}_max"))),
        ) else {
            continue;
        };
        if a1 - a0 <= EPS || u1 - u0 <= EPS || v1 - v0 <= EPS {
            continue;
        }
        let ag = or(get(face, "analytic_geometry"), &NONE);
        let r = _number(get(ag, "radius_mm"))
            .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0))
            .or_else(|| {
                let ru = (u1 - u0) / 2.0;
                let rv = (v1 - v0) / 2.0;
                if (ru - rv).abs() <= 0.1 { Some((ru + rv) / 2.0) } else { None }
            });
        let Some(r) = r.filter(|v| *v > EPS) else { continue };
        let cyl_origin = as_list(get(ag, "axis_origin_mm"));
        let (cu, cv) = if cyl_origin.len() == 3 {
            match (py_float(&cyl_origin[ix(u_ax)?]), py_float(&cyl_origin[ix(v_ax)?])) {
                (Ok(cu), Ok(cv)) => (cu, cv),
                _ => ((u0 + u1) / 2.0, (v0 + v1) / 2.0),
            }
        } else {
            let c = get(face, "center");
            (
                _number(get(c, u_ax)).unwrap_or((u0 + u1) / 2.0),
                _number(get(c, v_ax)).unwrap_or((v0 + v1) / 2.0),
            )
        };
        let (mut p_lo, mut p_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for other in faces.faces.values() {
            let ob = or(get(other, "bbox"), &NONE);
            if let Some(lo) = _number(get(ob, &format!("{c_axis}_min"))) {
                p_lo = pmin(p_lo, lo);
            }
            if let Some(hi) = _number(get(ob, &format!("{c_axis}_max"))) {
                p_hi = pmax(p_hi, hi);
            }
        }
        let near_hi = (p_hi - a1).abs() <= 0.5;
        let near_lo = (a0 - p_lo).abs() <= 0.5;
        let (mut clear_lo, mut clear_hi) = (a0, a1);
        for (oid, other) in &faces.faces {
            if oid == fid {
                continue;
            }
            let ob = or(get(other, "bbox"), &NONE);
            let (Some(oa0), Some(oa1), Some(ou0), Some(ou1), Some(ov0), Some(ov1)) = (
                _number(get(ob, &format!("{c_axis}_min"))),
                _number(get(ob, &format!("{c_axis}_max"))),
                _number(get(ob, &format!("{u_ax}_min"))),
                _number(get(ob, &format!("{u_ax}_max"))),
                _number(get(ob, &format!("{v_ax}_min"))),
                _number(get(ob, &format!("{v_ax}_max"))),
            ) else {
                continue;
            };
            if (oa1 - oa0).abs() <= 0.05 && ou0 >= u0 - 0.1 && ou1 <= u1 + 0.1 && ov0 >= v0 - 0.1 && ov1 <= v1 + 0.1 {
                continue;
            }
            if ou1 <= u0 + EPS || ou0 >= u1 - EPS || oa1 <= a0 + EPS || oa0 >= a1 - EPS {
                continue;
            }
            if near_hi && !near_lo && oa0 < a0 + 0.05 {
                clear_lo = pmax(clear_lo, oa1);
            } else if near_lo && !near_hi && oa1 > a1 - 0.05 {
                clear_hi = pmin(clear_hi, oa0);
            } else if ov0 < v0 - 0.05 || ov1 > v1 + 0.05 || ou0 < u0 - 0.05 || ou1 > u1 + 0.05 {
                if oa1 - a0 < a1 - oa0 {
                    clear_lo = pmax(clear_lo, oa1);
                } else {
                    clear_hi = pmin(clear_hi, oa0);
                }
            }
        }
        if clear_hi - clear_lo <= EPS {
            continue;
        }
        let (mut z_lo, mut z_hi) = (frame.low[2], frame.high[2]);
        for (oid, other) in &faces.faces {
            if oid == fid {
                continue;
            }
            let ob = or(get(other, "bbox"), &NONE);
            let (Some(oa0), Some(oa1), Some(ou0), Some(ou1), Some(oz0), Some(oz1)) = (
                _number(get(ob, &format!("{c_axis}_min"))),
                _number(get(ob, &format!("{c_axis}_max"))),
                _number(get(ob, &format!("{u_ax}_min"))),
                _number(get(ob, &format!("{u_ax}_max"))),
                _number(get(ob, "z_min")),
                _number(get(ob, "z_max")),
            ) else {
                continue;
            };
            if oa1 <= clear_lo + 0.05 || oa0 >= clear_hi - 0.05 || ou1 <= u0 + 0.05 || ou0 >= u1 - 0.05 {
                continue;
            }
            if oz0 >= v1 - 0.05 {
                z_hi = pmin(z_hi, oz0);
            }
            if oz1 <= v0 + 0.05 {
                z_lo = pmax(z_lo, oz1);
            }
        }
        let rect = rc(shapely::box_(u0, z_lo, u1, z_hi, true)?);
        let disc = rc(rc(Geometry::point(cu, cv)?).buffer(
            r,
            CIRCLE_SEGMENTS,
            Cap::Round,
            Join::Round,
            5.0,
        )?);
        let waste = rc(rect.difference(&disc)?);
        if waste.area()? > EPS {
            out.push(Prism::__init__(c_axis, waste, clear_lo, clear_hi, false, Some(fid.clone())));
        }
    }
    Ok(out)
}

// py: backend/app/services/milling_step_document.py::_sloped_faces @ fca54da710ec
pub fn _sloped_faces(faces: &PartFaces) -> Vec<String> {
    let mut result = vec![];
    for (face_id, face) in faces.faces.iter() {
        let side = str_or_empty(get(face, "side"));
        if !py_eq(get(face, "type"), &json!("plane")) || side.chars().last().map(|c| c.to_uppercase().to_string()) != Some("Z".into()) {
            continue;
        }
        let bounds = or(get(face, "bbox"), &NONE);
        if or_f(_number(get(bounds, "z_max")), 0.0) - or_f(_number(get(bounds, "z_min")), 0.0) > 0.5 {
            result.push(face_id.clone());
        }
    }
    result
}

// py: backend/app/services/milling_step_document.py::customer_step_document @ 643dd6cd524b
pub fn customer_step_document(document: Option<&Value>) -> Option<Value> {
    let document = match document {
        Some(d) if truthy(d) => d,
        _ => return None,
    };
    let mut customer = JsonMap::new();
    for key in CUSTOMER_DOCUMENT_KEYS {
        if let Some(value) = as_dict(document).and_then(|d| d.get(key)) {
            customer.insert(key.to_string(), value.clone());
        }
    }
    let steps: Vec<Value> = as_list(get(document, "steps"))
        .iter()
        .map(|step| {
            let mut out = JsonMap::new();
            for key in CUSTOMER_STEP_KEYS {
                out.insert(key.to_string(), get(step, key).clone());
            }
            Value::Object(out)
        })
        .collect();
    customer.insert("steps".into(), Value::Array(steps));
    Some(Value::Object(customer))
}

/// Compact result of [`fast_review_check`]: exact Z-band Ledger staying steps, rest-pass tools,
/// and volume-balance summary computed without tool-path synthesis or animation polygon JSON.
pub struct FastReviewCheck {
    pub staying_steps: Vec<Value>,
    pub rest_by_step: Vec<(Value, Vec<Value>)>,
    pub volume_balance: Value,
}

/// Collect 0-based face indices belonging to active through Wire-EDM `sharp_internal_corner`
/// features grouped by their rotated machining axis (`"x"`, `"y"`, `"z"`).
///
/// Only enabled when the part's stock material is electrically conductive (or omitted in
/// synthetic unit tests), so non-conductive parts never credit Wire EDM sharp-corner cleanout.
fn _wire_edm_sharp_corner_faces(
    review: &Value,
    edm_features: Option<&Value>,
    rotation: Option<&Value>,
) -> ScResult<IndexMap<String, IndexSet<i64>>> {
    let mut by_axis: IndexMap<String, IndexSet<i64>> = IndexMap::new();
    let features = as_list(edm_features.unwrap_or(&NONE));
    if features.is_empty() {
        return Ok(by_axis);
    }
    let stock_mat = get_str(or(get(review, "stock"), &NONE), "material").unwrap_or("").trim();
    if !stock_mat.is_empty() {
        let direct = crate::milling_surface_finish::is_sinker_edm_conductive(Some(stock_mat), Some(stock_mat));
        let split_ok = stock_mat
            .rsplit_once('_')
            .is_some_and(|(fam, grade)| crate::milling_surface_finish::is_sinker_edm_conductive(Some(fam), Some(grade)));
        if !direct && !split_ok {
            return Ok(by_axis);
        }
    }
    for feature in features {
        if !is_dict(feature)
            || get_str(feature, "kind") != Some("sharp_internal_corner")
            || get_str(feature, "method") != Some("wire_edm")
            || !truthy(get(feature, "through"))
        {
            continue;
        }
        let vector = or(get(feature, "axis"), &NONE);
        if as_list(vector).len() != 3 {
            continue;
        }
        let direction = _rotated_axis(vector, rotation.unwrap_or(&NONE))?;
        let best = py_max_by_key(0..3usize, |index| PyFloat(direction[*index].abs())).unwrap();
        let along = ["x", "y", "z"][best].to_string();
        let entry = by_axis.entry(along).or_default();
        for index in as_list(get(feature, "face_ids")) {
            if let Ok(fid) = py_int_of(index) {
                if fid >= 0 {
                    entry.insert(fid);
                }
            }
        }
    }
    by_axis.retain(|_, faces| !faces.is_empty());
    Ok(by_axis)
}

/// Remove from `ledger` only the connected staying-stock polygon wedges on a `finish_envelope`
/// step that touch a face belonging to an active Wire-EDM `sharp_internal_corner` feature.
fn _take_wire_edm_sharp_corners(
    ledger: &mut Ledger,
    staying: &[Band],
    faces: &PartFaces,
    allowed_faces: &IndexSet<i64>,
) -> ScResult<Vec<Band>> {
    let clipped = ledger.clip(staying)?;
    let mut removed: Vec<Band> = vec![];
    for (z0, z1, shape) in clipped {
        if z1 - z0 <= EPS {
            continue;
        }
        for part in geo::polygon_parts(&shape)? {
            if !part.is_polygon() || part.is_empty()? || part.area()? <= EPS {
                continue;
            }
            let poly = part;
            let touched = _touching_faces(&[(z0, z1, poly.clone())], faces)?;
            if !touched.is_empty() && touched.iter().any(|fid| allowed_faces.contains(fid)) {
                let prism = Prism::__init__("z", poly, z0, z1, false, None);
                removed.extend(ledger.take(&prism)?);
            }
        }
    }
    Ok(removed)
}

/// Total burn volume handed off to downstream Sinker EDM cavities so milling volume-balance does not
/// falsely count genuine EDM-burned pockets as unexplained unmachined milling stock (d2o#2302).
fn _sinker_edm_volume_mm3(review: &Value, edm_features: Option<&Value>) -> f64 {
    let coverage = get(review, "coverage");
    if let Some(total) = _number(get(coverage, "sinker_edm_burn_volume_mm3")).filter(|v| v.is_finite() && *v > 0.0) {
        return total;
    }
    let mut handoff_sum = 0.0f64;
    for feat in as_list(get(coverage, "sinker_edm_handoff_features")) {
        if let Some(v) = _number(get(feat, "burn_volume_mm3"))
            .or_else(|| _number(get(feat, "volume_mm3")))
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            handoff_sum += v;
        }
    }
    if handoff_sum > 0.0 {
        return handoff_sum;
    }
    // If coverage is populated (i.e. post-edm_handover_plan) and has no active sinker_edm face
    // methods (e.g. non-conductive FR-4/PTFE or SEDM disabled), never credit raw edm_features.
    if is_dict(coverage) && truthy(coverage) {
        let has_sinker_face = as_dict(get(coverage, "edm_face_methods"))
            .is_some_and(|m| m.values().any(|v| v.as_str() == Some("sinker_edm")));
        if !has_sinker_face {
            return 0.0;
        }
    }
    let mut edm_sum = 0.0f64;
    for feat in as_list(edm_features.unwrap_or(&NONE)) {
        let method = get_str(feat, "method").or_else(|| get_str(feat, "process"));
        if method == Some("sinker_edm") {
            if let Some(v) = _number(get(feat, "burn_volume_mm3"))
                .or_else(|| _number(get(feat, "volume_mm3")))
                .filter(|v| v.is_finite() && *v > 0.0)
            {
                edm_sum += v;
            }
        }
    }
    edm_sum
}

/// Extract the compact `volume_balance` summary from a full `step_document`.
pub fn volume_balance_from_document(document: &Value) -> Value {
    let mut stays_total = 0.0f64;
    let mut corner_total = 0.0f64;
    for step in as_list(get(document, "steps")) {
        if py_eq(get(step, "status"), &json!("ready")) {
            stays_total += or_f(_number(get(step, "stays_mm3")), 0.0);
            corner_total += or_f(_number(get(step, "corner_mm3")), 0.0);
        }
    }
    json!({
        "stock_mm3": get(document, "stock_mm3").clone(),
        "part_mm3": get(document, "part_mm3").clone(),
        "removed_mm3": get(document, "removed_mm3").clone(),
        "left_mm3": get(document, "left_mm3").clone(),
        "sinker_edm_mm3": get(document, "sinker_edm_mm3").clone(),
        "stays_mm3": num_f(py_round(stays_total, 1)),
        "corner_mm3": num_f(py_round(corner_total, 1)),
        "unexplained_mm3": get(document, "unexplained_mm3").clone(),
        "unexplained_share": get(document, "unexplained_share").clone(),
        "no_volume_rule": get(document, "no_volume_rule").clone(),
        "sloped_faces": get(document, "sloped_faces").clone(),
    })
}

/// Fast Z-band Ledger staying + volume-balance check for fast-quote reviews.
///
/// Runs the exact same geometric `Ledger` and `step_regions` math as [`build_step_document`]
/// (including `level_rough`, `finish_envelope`, pockets, holes, turned profiles, and EDM),
/// while skipping tool-path synthesis, rest-outline subtraction, and animation band JSON
/// serialization so fast-quote reviews stay fast AND stay 100% consistent with Machining Steps.
pub fn fast_review_check(
    review: &Value,
    part: &Value,
    edm_features: Option<&Value>,
) -> ScResult<FastReviewCheck> {
    const STAYS_MIN_MM3: f64 = 5.0;
    let frame = Frame::__init__(or(get(review, "stock"), &NONE), or(get(review, "finished_envelope"), &NONE))?;
    let faces = PartFaces::__init__(face_map(part, &frame, true)?);
    let mut ledger = Ledger::__init__(&frame)?;
    let mut left_bands: Vec<Band> = vec![];
    let mut no_rule: Vec<Value> = vec![];
    let mut step_records: Vec<(Value, Value, String, String, bool, Vec<Band>, Vec<Band>)> = vec![];
    let mut rest_by_step: Vec<(Value, Vec<Value>)> = vec![];
    let mut holes: IndexMap<String, Vec<Shape>> = IndexMap::new();
    let mut floors: Vec<(&Value, String, i64)> = vec![];

    let mut edm: Vec<(&Value, Vec<Prism>)> = vec![];
    let frame_rot = _machining_frame(part, review);
    for feature in as_list(edm_features.unwrap_or(&NONE)) {
        edm.push((feature, wire_edm_prisms(feature, &faces, Some(frame_rot))?));
    }
    let operations = as_list(or(get(review, "operations"), &NONE));
    for prism in &laser_blank_prisms(review, &faces, &frame)? {
        let _ = ledger.take(prism)?;
    }
    for prism in &turning_prisms(operations, &faces, &frame)? {
        let _ = ledger.take(prism)?;
    }

    let mut surface_faces: IndexMap<String, IndexSet<String>> = IndexMap::new();
    for row in operations {
        if py_eq(get(row, "operation_type"), &json!(SURFACE_TYPE)) && py_eq(get(row, "status"), &json!("ready")) {
            let params = or(get(row, "params"), &NONE);
            let set = surface_faces.entry(str_or_empty(get(params, "face_selector"))).or_default();
            for face in items_if_list(get(params, "faces")) {
                if is_dict(face) {
                    set.insert(py_str(get(face, "id")));
                }
            }
        }
    }
    let mut for_surface: IndexMap<(String, String), Vec<Prism>> = IndexMap::new();
    let later: Vec<Prism> = edm.iter().flat_map(|(_, prisms)| prisms.iter().cloned()).collect();

    for row in operations {
        let kind = str_or_empty(get(row, "operation_type"));
        if kind.starts_with("turn_") || NO_VOLUME_TYPES.contains(&kind.as_str()) {
            continue;
        }
        let mut rest_used: Vec<Value> = vec![];
        let row_params = or(get(row, "params"), &NONE);
        let selector = str_or_empty(get(row_params, "face_selector"));
        let ready = py_eq(get(row, "status"), &json!("ready"));
        let (cut, mut left, rule): (Vec<Prism>, Vec<Prism>, Option<String>);
        if kind == SURFACE_TYPE {
            let faces_of: Vec<String> =
                items_if_list(get(row_params, "faces")).iter().filter(|f| is_dict(f)).map(|f| py_str(get(f, "id"))).collect();
            let mut found = vec![];
            if ready {
                for face in &faces_of {
                    found.extend(for_surface.shift_remove(&(selector.clone(), face.clone())).unwrap_or_default());
                }
                if found.is_empty() && !faces_of.is_empty() {
                    found.extend(_surface_external_cylinder_prisms(&faces_of, &faces, &frame)?);
                }
            }
            if found.is_empty() {
                if ready && !faces_of.is_empty() {
                    no_rule.push(get(row, "id").clone());
                }
                continue;
            }
            cut = found;
            left = vec![];
            rule = Some("surface".to_string());
        } else {
            let result = step_regions(row, &faces, &frame, Some(&ledger), &later, Some(&mut rest_used))?;
            cut = result.0;
            left = result.1;
            rule = result.2;
        }
        if kind == "level_rough" && ready {
            for prism in left.iter_mut() {
                if let Some(face) = &prism.face {
                    if surface_faces.get(&selector).map_or(false, |set| set.contains(face)) {
                        prism.stays = false;
                        for_surface.entry((selector.clone(), face.clone())).or_default().push(prism.clone());
                    }
                }
            }
        }
        if rule.is_none() {
            no_rule.push(get(row, "id").clone());
        }
        if matches!(rule.as_deref(), Some("hole") | Some("pocket")) {
            for prism in cut.iter().chain(left.iter()) {
                holes.entry(prism.axis.clone()).or_default().push(prism.shape.clone());
            }
        }
        if kind == "level_rough" {
            let entry_side = _selector(get(row_params, "face_selector")).1;
            for level in as_list(get(row_params, "levels")) {
                if let Some(face) = faces.get(&py_str(get(level, "id"))) {
                    if truthy(face) {
                        let a = get(level, "axis");
                        floors.push((face, if truthy(a) { py_str(a) } else { "z".to_string() }, entry_side));
                    }
                }
            }
        }
        for prism in &cut {
            let _ = ledger.take(prism)?;
        }
        let mut left_z = vec![];
        for prism in &left {
            left_z.extend(prism.z_bands()?);
        }
        let kept = ledger.clip(&left_z)?;
        left_bands.extend(kept.iter().cloned());
        let staying = if ready {
            let mut stay_z = vec![];
            for prism in left.iter().filter(|prism| prism.stays) {
                stay_z.extend(prism.z_bands()?);
            }
            ledger.clip(&stay_z)?
        } else {
            vec![]
        };
        let cornering = if ready {
            let mut corner_z = vec![];
            for prism in left.iter().filter(|prism| !prism.stays) {
                corner_z.extend(prism.z_bands()?);
            }
            ledger.clip(&corner_z)?
        } else {
            vec![]
        };
        if !rest_used.is_empty() && truthy(get(row, "id")) {
            rest_by_step.push((get(row, "id").clone(), _rest_summary(&rest_used)));
        }
        let (step_axis, _) = _selector(get(row_params, "face_selector"));
        step_records.push((get(row, "id").clone(), get(row, "label").clone(), kind, step_axis.to_string(), ready, staying, cornering));
    }

    for (_, prisms) in &edm {
        for prism in prisms {
            let _ = ledger.take(prism)?;
        }
    }

    let wire_corner_faces = _wire_edm_sharp_corner_faces(review, edm_features, Some(frame_rot))?;
    if !wire_corner_faces.is_empty() {
        for (_, _, kind, step_axis, ready, staying, _) in &step_records {
            if !*ready || kind != "finish_envelope" || staying.is_empty() {
                continue;
            }
            if let Some(allowed_faces) = wire_corner_faces.get(step_axis) {
                let _ = _take_wire_edm_sharp_corners(&mut ledger, staying, &faces, allowed_faces)?;
            }
        }
    }

    let mut staying_steps: Vec<Value> = vec![];
    let mut stays_total = 0.0f64;
    let mut corner_total = 0.0f64;
    for (id, label, kind, _, ready, staying, cornering) in &step_records {
        if !*ready {
            continue;
        }
        let final_stays = if staying.is_empty() { vec![] } else { ledger.clip(staying)? };
        let stays_vol = _volume(&final_stays)?;
        stays_total += stays_vol.value;
        if stays_vol.value >= STAYS_MIN_MM3 {
            let face_ids = _touching_faces(&final_stays, &faces)?;
            staying_steps.push(json!({
                "id": id,
                "label": label,
                "operation_type": kind,
                "status": "ready",
                "stays_mm3": stays_vol.rounded(1),
                "stays_face_ids": face_ids,
            }));
        }
        if !cornering.is_empty() {
            let final_corner = ledger.clip(cornering)?;
            corner_total += _volume(&final_corner)?.value;
        }
    }

    for (prism, _label) in _unplanned_openings(&floors, &faces, &holes)? {
        let kept = ledger.clip(&prism.z_bands()?)?;
        if !kept.is_empty() {
            left_bands.extend(kept);
        }
    }

    let part_volume = if truthy(get(part, "volume_is_exact")) { _number(get(part, "volume")) } else { None };
    let remaining_sum = ledger.volume()?;
    let left_sum = ledger.overlap(&left_bands)?;
    let (remaining, left_volume) = (remaining_sum.value, left_sum.value);
    let sinker_edm_mm3 = _sinker_edm_volume_mm3(review, edm_features);
    let removable = frame.volume - or_f(part_volume, 0.0);
    let pv_truthy = part_volume.map_or(false, |v| v != 0.0);
    let unexplained = if pv_truthy { Some(remaining - or_f(part_volume, 0.0) - left_volume - sinker_edm_mm3) } else { None };
    let volume_balance = json!({
        "stock_mm3": num_f(py_round(frame.volume, 1)),
        "part_mm3": if pv_truthy { num_f(py_round(part_volume.unwrap(), 1)) } else { Value::Null },
        "removed_mm3": num_f(py_round(frame.volume - remaining, 1)),
        "left_mm3": left_sum.rounded(1),
        "sinker_edm_mm3": num_f(py_round(sinker_edm_mm3, 1)),
        "stays_mm3": num_f(py_round(stays_total, 1)),
        "corner_mm3": num_f(py_round(corner_total, 1)),
        "unexplained_mm3": unexplained.map(|u| num_f(py_round(u, 1))).unwrap_or(Value::Null),
        "unexplained_share": match unexplained {
            Some(u) if removable > 0.0 => num_f(py_round(u / removable, 4)),
            _ => Value::Null,
        },
        "no_volume_rule": no_rule,
        "sloped_faces": _sloped_faces(&faces),
    });

    Ok(FastReviewCheck { staying_steps, rest_by_step, volume_balance })
}

/// Fast-quote staying-material check (`finish_envelope`, `level_rough`, pockets, and holes).
/// Returns `(staying_steps, rest_tools_by_step_id)`.
pub fn fast_staying_check(review: &Value, part: &Value) -> ScResult<(Vec<Value>, Vec<(Value, Vec<Value>)>)> {
    let checked = fast_review_check(review, part, None)?;
    Ok((checked.staying_steps, checked.rest_by_step))
}

#[cfg(test)]
mod pt008673_tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn band_cut_cleans_oversized_level_rough_corners_with_rest_end_mill() {
        // Reproduces PT-008673 op14_level_rough_1 cavity (Xm=15..140, Ym=0..120 minus central gusset
        // Xm=15..120, Ym=52.5..67.5) roughed with Ø63 face mill (R31.5) and Ø25/Ø20 rest mills.
        let cavity = rc(shapely::box_(15.0, 0.0, 140.0, 120.0, true).unwrap());
        let gusset = rc(shapely::box_(15.0, 52.5, 120.0, 67.5, true).unwrap());
        let shape = rc(cavity.difference(&gusset).unwrap());
        let prism = Prism::__init__("z", shape, 15.0, 83.0, false, Some("F5".into()));
        // Open air outside Y=0, Y=120, and X=140 (back wall occupies X=0..15).
        let stock_plus = rc(shapely::box_(-63.0, -63.0, 203.0, 183.0, true).unwrap());
        let solid = rc(shapely::box_(0.0, 0.0, 15.0, 120.0, true).unwrap().union(&gusset).unwrap());
        let free = rc(stock_plus.difference(&solid).unwrap());
        let rest_tools = json!([
            {"diameter_mm": 25.0, "reach_mm": 100.0, "label": "D25 long", "tool": {"catalog_id": "CAT-25", "diameter_mm": 25.0}},
            {"diameter_mm": 20.0, "reach_mm": 80.0, "label": "D20 long", "tool": {"catalog_id": "CAT-20", "diameter_mm": 20.0}},
            {"diameter_mm": 18.0, "reach_mm": 72.0, "label": "D18 long", "tool": {"catalog_id": "CAT-18", "diameter_mm": 18.0}}
        ]);

        // Without rest tools: R31.5 corners stay huge (~425 mm^2 -> ~28,960 mm^3).
        let (_reached0, more0, kept0) = _band_cut(&prism, 31.5, &free, 75.0, &Value::Null).unwrap();
        assert!(more0.is_empty());
        let area_no_rest: f64 = kept0.iter().map(|(s, _)| s.area().unwrap()).sum();
        assert!(area_no_rest > 350.0, "expected huge R31.5 corners without rest tools, got {area_no_rest}");

        // With rest tools: Ø20 (reach 80 >= 75) cleans R31.5 down to R10 (~43 mm^2, ~90% reduction!).
        let (_reached, more, kept) = _band_cut(&prism, 31.5, &free, 75.0, &rest_tools).unwrap();
        assert!(!more.is_empty(), "expected rest pass to clean oversized R31.5 corners");
        assert!(
            more.iter().any(|(_, t)| t["diameter_mm"].as_f64() == Some(20.0)),
            "expected Ø20 rest mill (reach 80 >= 75) to be selected: {more:?}"
        );
        let area_with_rest: f64 = kept.iter().map(|(s, _)| s.area().unwrap()).sum();
        assert!(
            area_with_rest < 75.0 && area_with_rest > 20.0,
            "expected cleaned R10 corners (~43 mm^2), got {area_with_rest}"
        );
    }

    #[test]
    fn fast_review_check_matches_step_document_volume_balance_on_unmachined_gusset_wedge() {
        // Minimal L-bracket + sloped gusset fixture with exact volume: F5 floor at Z=15, F28 sloped gusset
        // (Z=15..83, X=15..120, Y=52.5..67.5) NOT cut by any step -> ~3.9% unexplained wedge.
        let part = json!({
            "volume": 404376.8,
            "volume_is_exact": true,
            "bounding_box": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 0.0, "z_max": 90.0},
            "faces": [
                {
                    "id": "F5", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 15.0,
                    "bbox": {"x_min": 15.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 15.0, "z_max": 15.0},
                    "loops": [{"is_outer": true, "points_3d": [[15.0,0.0,15.0],[140.0,0.0,15.0],[140.0,120.0,15.0],[15.0,120.0,15.0]]}]
                },
                {
                    "id": "F28", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.543583, "y": 0.0, "z": 0.839356}, "coordinate": 49.0,
                    "bbox": {"x_min": 15.0, "x_max": 120.0, "y_min": 52.5, "y_max": 67.5, "z_min": 15.0, "z_max": 83.0},
                    "loops": [{"is_outer": true, "points_3d": [[15.0,52.5,83.0],[120.0,52.5,15.0],[120.0,67.5,15.0],[15.0,67.5,83.0]]}]
                }
            ]
        });
        let review = json!({
            "stock": {
                "length": 144.0, "width": 124.0, "height": 100.0,
                "datums": {"stock_frame": "part_centered_mm", "stock_top_mm": 47.0, "stock_bottom_mm": -53.0}
            },
            "finished_envelope": {"length": 140.0, "width": 120.0, "height": 90.0, "center_mm": {"x": 70.0, "y": 60.0, "z": 45.0}},
            "operations": [
                {"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready",
                 "params": {"face_selector": ">Z", "depth": 2.0}, "native_operations": [{"tool": {"diameter_mm": 63.0, "reach_mm": 100.0}}]},
                {"id": "op14_level_rough_1", "operation_type": "level_rough", "status": "ready",
                 "params": {"face_selector": ">Z", "depth": 75.0, "levels": [{"id": "F5", "axis": "z", "depth": 75.0}],
                            "rest_tools": [{"diameter_mm": 20.0, "reach_mm": 80.0, "label": "D20", "tool": {"catalog_id": "CAT-20", "diameter_mm": 20.0}}]},
                 "native_operations": [{"tool": {"diameter_mm": 63.0, "reach_mm": 90.0}}]},
                {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready",
                 "params": {"face_selector": "<Z", "depth": 8.0}, "native_operations": [{"tool": {"diameter_mm": 20.0, "reach_mm": 60.0}}]}
            ]
        });
        let doc = build_step_document(&review, &part, None).unwrap();
        let fast = fast_review_check(&review, &part, None).unwrap();
        assert_eq!(fast.volume_balance["unexplained_mm3"], doc["unexplained_mm3"]);
        assert_eq!(fast.volume_balance["unexplained_share"], doc["unexplained_share"]);
        assert_eq!(fast.volume_balance["sloped_faces"], json!(["F28"]));
        let share = fast.volume_balance["unexplained_share"].as_f64().unwrap();
        let mm3 = fast.volume_balance["unexplained_mm3"].as_f64().unwrap();
        assert!(share > UNEXPLAINED_SHARE_LIMIT && mm3 > UNEXPLAINED_MM3_LIMIT,
            "expected unexplained sloped wedge (>1%, >500 mm^3), got share={share}, mm3={mm3}");
    }

    #[test]
    fn stepped_chamfered_jaw_and_side_step_leave_zero_unexplained_stock() {
        // Reproduces #2302: stepped prismatic jaw (100x60x30 in 104x64x34 stock) with:
        // - Lower base Z=0..10 (100x60) with a 2 mm edge chamfer along X=98..100 (Z=8..10)
        // - Upper boss Z=10..30 (X=0..40, Y=0..60)
        // - L-shaped side recess from >X at X=40 (Y=0..30, Z=10..20)
        // Exact part volume: base (100*60*10 = 60000) - chamfer strip (0.5*2*2*60 = 120)
        //   + upper boss (40*60*20 = 48000) = 107880 mm^3.
        let part = json!({
            "volume": 107880.0,
            "volume_is_exact": true,
            "bounding_box": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 60.0, "z_min": 0.0, "z_max": 30.0},
            "faces": [
                {
                    "id": "F_step", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 10.0,
                    "bbox": {"x_min": 40.0, "x_max": 98.0, "y_min": 0.0, "y_max": 60.0, "z_min": 10.0, "z_max": 10.0},
                    "loops": [{"points": [[-10.0, -30.0], [48.0, -30.0], [48.0, 30.0], [-10.0, 30.0]]}]
                },
                {
                    "id": "F_chamfer", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.7071, "y": 0.0, "z": 0.7071}, "coordinate": 9.0,
                    "bbox": {"x_min": 98.0, "x_max": 100.0, "y_min": 0.0, "y_max": 60.0, "z_min": 8.0, "z_max": 10.0}
                },
                {
                    "id": "F_boss_top", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 30.0,
                    "bbox": {"x_min": 0.0, "x_max": 40.0, "y_min": 0.0, "y_max": 60.0, "z_min": 30.0, "z_max": 30.0},
                    "loops": [{"points": [[-50.0, -30.0], [-10.0, -30.0], [-10.0, 30.0], [-50.0, 30.0]]}]
                }
            ]
        });
        let review = json!({
            "stock": {
                "length": 104.0, "width": 64.0, "height": 34.0,
                "datums": {"stock_frame": "part_centered_mm", "stock_top_mm": 17.0, "stock_bottom_mm": -17.0}
            },
            "finished_envelope": {"length": 100.0, "width": 60.0, "height": 30.0, "center_mm": {"x": 50.0, "y": 30.0, "z": 15.0}},
            "operations": [
                {"id": "op10_datum_face", "operation_type": "face_mill", "status": "ready",
                 "params": {"face_selector": ">Z", "depth": 2.0}, "native_operations": [{"tool": {"diameter_mm": 50.0, "reach_mm": 40.0}}]},
                {"id": "op14_level_rough_1", "operation_type": "level_rough", "status": "ready",
                 "params": {"face_selector": ">Z", "depth": 20.0, "levels": [{"id": "F_step", "axis": "z", "depth": 20.0}],
                            "rest_tools": [{"diameter_mm": 10.0, "reach_mm": 35.0, "label": "D10", "tool": {"catalog_id": "CAT-10", "diameter_mm": 10.0}}]},
                 "native_operations": [{"tool": {"diameter_mm": 16.0, "reach_mm": 40.0}}]},
                {"id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready",
                 "params": {"face_selector": ">Z", "depth": 30.0, "profile": {"type": "rect", "length": 100.0, "width": 60.0}},
                 "native_operations": [{"tool": {"diameter_mm": 16.0, "reach_mm": 40.0}}]},
                {"id": "op12_bottom_face", "operation_type": "face_mill", "status": "ready",
                 "params": {"face_selector": "<Z", "depth": 2.0}, "native_operations": [{"tool": {"diameter_mm": 50.0, "reach_mm": 40.0}}]}
            ]
        });
        let doc = build_step_document(&review, &part, None).unwrap();
        let fast = fast_review_check(&review, &part, None).unwrap();
        assert_eq!(fast.volume_balance["no_volume_rule"], json!([]));
        let share = fast.volume_balance["unexplained_share"].as_f64().unwrap();
        let mm3 = fast.volume_balance["unexplained_mm3"].as_f64().unwrap();
        assert!(
            share <= UNEXPLAINED_SHARE_LIMIT || mm3 <= UNEXPLAINED_MM3_LIMIT,
            "chamfered stepped jaw must not leave phantom perimeter wall stock: share={share}, mm3={mm3}, doc={}",
            doc["unexplained_mm3"]
        );
    }

    #[test]
    fn outside_profile_rest_pass_cleans_shallow_upper_step_notch_while_deep_notch_stays_flagged() {
        // Reproduces PT-008866 (#2302): 35 mm tall block with a 4.5 mm wide x 6 mm deep perimeter notch
        // in the upper Z=25..35 step (depth 10 mm from top). Primary Ø16 mill cannot enter the 4.5 mm notch,
        // while a Ø4 rest mill (reach 15 mm < 35 mm total height, >= 10 mm upper band) CAN clean it.
        let notched_poly = json!([
            [-50.0, -30.0], [50.0, -30.0], [50.0, 30.0],
            [2.25, 30.0], [2.25, 14.0], [-2.25, 14.0], [-2.25, 30.0],
            [-50.0, 30.0]
        ]);
        let part_stepped = json!({
            "volume": 200000.0,
            "volume_is_exact": true,
            "bounding_box": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 60.0, "z_min": 0.0, "z_max": 35.0},
            "faces": [
                {
                    "id": "F_top", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 35.0,
                    "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 60.0, "z_min": 35.0, "z_max": 35.0},
                    "loops": [{"points": notched_poly}]
                },
                {
                    "id": "F_step", "type": "plane", "axis": "z", "side": "+Z", "outward_side": "+Z",
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 25.0,
                    "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": 0.0, "y_max": 60.0, "z_min": 25.0, "z_max": 25.0}
                }
            ]
        });
        let review_stepped = json!({
            "stock": {
                "length": 104.0, "width": 64.0, "height": 35.0,
                "datums": {"stock_frame": "part_centered_mm", "stock_top_mm": 17.5, "stock_bottom_mm": -17.5}
            },
            "finished_envelope": {"length": 100.0, "width": 60.0, "height": 35.0, "center_mm": {"x": 50.0, "y": 30.0, "z": 17.5}},
            "operations": [
                {
                    "id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready",
                    "label": "Cut outside profile",
                    "params": {
                        "face_selector": ">Z", "depth": 10.0, "two_sided": false,
                        "profile": {"type": "polygon", "points": notched_poly},
                        "rest_tools": [{"diameter_mm": 4.0, "reach_mm": 15.0, "label": "D4", "tool": {"catalog_id": "CAT-4", "diameter_mm": 4.0}}]
                    },
                    "native_operations": [{"tool": {"diameter_mm": 16.0, "reach_mm": 40.0}}]
                }
            ]
        });
        let fast_stepped = fast_review_check(&review_stepped, &part_stepped, None).unwrap();
        assert!(
            fast_stepped.staying_steps.is_empty(),
            "shallow 10 mm upper notch must be cleaned by Ø4 (reach 15 mm) rest pass, got stays: {:?}",
            fast_stepped.staying_steps
        );
        assert!(
            fast_stepped.rest_by_step.iter().any(|(id, tools)| id == "op50_final_envelope"
                && tools.iter().any(|t| t["diameter_mm"].as_f64() == Some(4.0))),
            "expected Ø4 rest tool to be recorded on op50_final_envelope: {:?}",
            fast_stepped.rest_by_step
        );

        // Full 35 mm deep notch with only a 15 mm reach Ø4 rest mill must STILL stay flagged (no threshold weakening).
        let review_deep = json!({
            "stock": {
                "length": 104.0, "width": 64.0, "height": 35.0,
                "datums": {"stock_frame": "part_centered_mm", "stock_top_mm": 17.5, "stock_bottom_mm": -17.5}
            },
            "finished_envelope": {"length": 100.0, "width": 60.0, "height": 35.0, "center_mm": {"x": 50.0, "y": 30.0, "z": 17.5}},
            "operations": [
                {
                    "id": "op50_final_envelope", "operation_type": "finish_envelope", "status": "ready",
                    "label": "Cut outside profile",
                    "params": {
                        "face_selector": ">Z", "depth": 35.0,
                        "profile": {"type": "polygon", "points": notched_poly},
                        "rest_tools": [{"diameter_mm": 4.0, "reach_mm": 15.0, "label": "D4", "tool": {"catalog_id": "CAT-4", "diameter_mm": 4.0}}]
                    },
                    "native_operations": [{"tool": {"diameter_mm": 16.0, "reach_mm": 40.0}}]
                }
            ]
        });
        let fast_deep = fast_review_check(&review_deep, &json!({
            "bounding_box": part_stepped["bounding_box"],
            "faces": [part_stepped["faces"][0]]
        }), None).unwrap();
        assert!(
            !fast_deep.staying_steps.is_empty(),
            "full-height 35 mm notch with only 15 mm reach Ø4 mill must remain flagged as staying material"
        );
    }

    #[test]
    fn wire_edm_sharp_corner_faces_rotates_via_stock_machining_frame_fallback() {
        // PT-010095 regression: `edm-1` has CAD axis [0, 1, 0], while stock.machining_frame
        // rotates Y -> -Z (so in machining coordinates the through wire axis is `z`).
        let review = json!({
            "stock": {
                "material": "alloy_steel_4140",
                "machining_frame": [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]
            }
        });
        let part_without_frame = json!({});
        let edm = json!([{
            "feature_id": "edm-1",
            "kind": "sharp_internal_corner",
            "method": "wire_edm",
            "through": true,
            "axis": [0.0, 1.0, 0.0],
            "face_ids": [2, 8]
        }]);
        let rot = _machining_frame(&part_without_frame, &review);
        let by_axis = _wire_edm_sharp_corner_faces(&review, Some(&edm), Some(rot)).unwrap();
        assert!(
            by_axis.get("z").is_some_and(|s| s.contains(&2) && s.contains(&8)),
            "expected sharp_internal_corner faces rotated to machining Z axis, got {by_axis:?}"
        );
    }
}
