//! 1:1 Rust port of `backend/app/services/milling_math_program.py` (3200 lines, 82 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes (worker w3):
//! - The plan and its operations are `Value` dicts (`MachiningGeometryPlan.to_dict` / `MachiningPlanOperation.to_dict`
//!   form: `plan["stock"]`, `plan["operations"]`, `plan["finished_envelope"]`, `op["operation_type"]`, `op["params"]`,
//!   `op["id"]`). `dataclasses.replace(op, params=p)` is a clone with new params.
//! - Shapely is the private facade `shp` below: the data of each geometry is kept here (the coordinates, the type),
//!   and every operation that Python gives to GEOS calls `shp::geos_todo` until the shared GEOS helper has it
//!   (requests-w3.md). The pure coordinate operations (bounds, affinity, box, coordinate lists) are exact here.
//! - A call to a module that has no real signature yet goes through one `ext_*` wrapper (pending-calls-w3.md).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

use crate::shared::prelude::*;
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::rc::Rc;
use std::sync::atomic::{AtomicI64, Ordering};
use std::sync::Arc;
use sc_py::{py_lower, py_lstrip};
#[cfg(not(target_arch = "wasm32"))]
use rayon::prelude::*;

// ---------------------------------------------------------------------------------------------------------------
// Python helpers (private to the module family of w3)
// ---------------------------------------------------------------------------------------------------------------

/// Python `max(a, b)`: the first of the two when they are equal (or when `b` is NaN).
pub fn pmax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// Python `min(a, b)`.
pub fn pmin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// Python `max(iterable)` of floats (the first maximum); None for an empty iterable.
pub fn pmax_iter<I: IntoIterator<Item = f64>>(items: I) -> Option<f64> {
    let mut out: Option<f64> = None;
    for x in items {
        out = Some(match out {
            None => x,
            Some(c) => pmax(c, x),
        });
    }
    out
}

/// Python `min(iterable)` of floats; None for an empty iterable.
pub fn pmin_iter<I: IntoIterator<Item = f64>>(items: I) -> Option<f64> {
    let mut out: Option<f64> = None;
    for x in items {
        out = Some(match out {
            None => x,
            Some(c) => pmin(c, x),
        });
    }
    out
}

/// `math.dist(p, q)` in 3D: `shared::pymath::py_hypot_n` of the differences (requests-w5.md item 7: `py_dist3`).
pub fn dist3(p: (f64, f64, f64), q: (f64, f64, f64)) -> f64 {
    crate::shared::pymath::py_dist3(p, q)
}

/// `math.radians(x)` (CPython: x * (pi / 180)).
pub fn radians(x: f64) -> f64 {
    x * (std::f64::consts::PI / 180.0)
}

/// `value or default` for an optional float (None and 0.0 are false).
pub fn or_f(value: Option<f64>, default: f64) -> f64 {
    match value {
        Some(v) if v != 0.0 => v,
        _ => default,
    }
}

/// `float(d.get(k) or 0)`-style read: a float of a value, 0 for a false value.
pub fn float_or0(v: &Value) -> ScResult<f64> {
    if truthy(v) {
        py_float(v)
    } else {
        Ok(0.0)
    }
}

/// `str(x)` of an optional value read from a dict (`str(d.get(k) or "")`).
pub fn str_or_empty(v: &Value) -> String {
    if truthy(v) {
        py_str(v)
    } else {
        String::new()
    }
}

/// A Python `dict` `{**a, **b}`.
pub fn merged(a: &Value, b: &Value) -> Value {
    let mut out = as_dict(a).cloned().unwrap_or_default();
    if let Some(m) = as_dict(b) {
        for (k, v) in m {
            out.insert(k.clone(), v.clone());
        }
    }
    Value::Object(out)
}

pub fn set_key(d: &mut Value, key: &str, value: Value) {
    if let Value::Object(m) = d {
        m.insert(key.to_string(), value);
    }
}

pub fn fnum(x: f64) -> Value {
    num_f(x)
}

/// `isinstance(v, (int, float)) and not isinstance(v, bool)` with its value.
pub fn real_number(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        _ => None,
    }
}

// ---------------------------------------------------------------------------------------------------------------
// shapely facade
// ---------------------------------------------------------------------------------------------------------------

/// The shapely geometries of the w3 modules: `shared::shapely::Geometry` as a Python reference (`Geom` is the
/// `milling_step_document::geo::Shape` type). Every shapely call is the direct `shared::shapely` call; this module
/// keeps only the shapely attributes that are no single GEOS call and the operations that the shared module lacks.
pub mod shp {
    use crate::shared::prelude::*;
    use crate::shared::shapely::Geometry;
    pub use crate::milling_step_document::geo::{rc, Identity, Shape};

    pub type Pt = (f64, f64);

    /// A shapely geometry (a Python reference).
    pub type Geom = Shape;

    /// `polygon.exterior` (a LinearRing).
    pub fn exterior(g: &Geometry) -> ScResult<Geom> {
        Ok(rc(Geometry::linear_ring(&g.exterior_coords()?)?))
    }

    /// `polygon.interiors` (LinearRings).
    pub fn interiors(g: &Geometry) -> ScResult<Vec<Geom>> {
        g.interiors_coords()?.iter().map(|ring| Ok(rc(Geometry::linear_ring(ring)?))).collect()
    }

    /// `isinstance(g, LineString)` (a LinearRing is a LineString in shapely).
    pub fn is_linestring(g: &Geometry) -> bool {
        matches!(g.geom_type(), "LineString" | "LinearRing")
    }

    /// `line.is_closed`.
    pub fn is_closed(g: &Geometry) -> ScResult<bool> {
        Ok(match g.geom_type() {
            "LinearRing" => true,
            "LineString" => {
                let c = g.coords()?;
                c.len() >= 2 && c.first() == c.last()
            }
            _ => false,
        })
    }

    /// `list(line.coords)[::-1]`.
    pub fn reversed_coords(g: &Geometry) -> ScResult<Vec<Pt>> {
        let mut c = g.coords()?;
        c.reverse();
        Ok(c)
    }

    /// `shapely.contains_xy(geom, x, y)`: `geom.contains(Point(x, y))` for each point.
    pub fn contains_xy(g: &Geometry, x: &[f64], y: &[f64]) -> ScResult<Vec<bool>> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let n = x.len().min(y.len());
            if n >= 2048 {
                use rayon::prelude::*;
                let chunk = 512usize;
                let chunks: ScResult<Vec<Vec<bool>>> = (0..n)
                    .step_by(chunk)
                    .collect::<Vec<_>>()
                    .into_par_iter()
                    .map(|start| {
                        let end = (start + chunk).min(n);
                        g.contains_xy(&x[start..end], &y[start..end])
                    })
                    .collect();
                let mut out = Vec::with_capacity(n);
                for part in chunks? {
                    out.extend(part);
                }
                return Ok(out);
            }
        }
        g.contains_xy(x, y)
    }

    /// `geom.normalize().wkb` as a dict key: two keys are equal exactly when the WKB of the two normalized
    /// geometries is equal (the type, the part and ring structure and the coordinate bits).
    pub fn normalize_key(g: &Geometry) -> ScResult<Vec<u8>> {
        fn put(g: &Geometry, out: &mut Vec<u8>) -> ScResult<()> {
            out.extend(g.geom_type().as_bytes());
            out.push(0);
            let coords = |c: Vec<Pt>, out: &mut Vec<u8>| {
                out.extend((c.len() as u64).to_le_bytes());
                for (x, y) in c {
                    out.extend(x.to_bits().to_le_bytes());
                    out.extend(y.to_bits().to_le_bytes());
                }
            };
            match g.geom_type() {
                "Point" | "LineString" | "LinearRing" => coords(g.coords()?, out),
                "Polygon" => {
                    coords(g.exterior_coords()?, out);
                    let holes = g.interiors_coords()?;
                    out.extend((holes.len() as u64).to_le_bytes());
                    for hole in holes {
                        coords(hole, out);
                    }
                }
                _ => {
                    let parts = g.geoms()?;
                    out.extend((parts.len() as u64).to_le_bytes());
                    for part in &parts {
                        put(part, out)?;
                    }
                }
            }
            Ok(())
        }
        let mut out = vec![];
        put(&g.normalize()?, &mut out)?;
        Ok(out)
    }

    /// `shapely.ops.linemerge(geom)` (requests-w5.md: GEOSLineMerge_r).
    pub fn linemerge(geom: &Geometry) -> ScResult<Geom> {
        Ok(rc(geom.line_merge(false)?))
    }

    /// `geom.offset_curve(distance, quad_segs=..., join_style=...)` (requests-w5.md: GEOSOffsetCurve_r).
    pub fn offset_curve(geom: &Geometry, distance: f64, quad_segs: i64, join_style: &str) -> ScResult<Geom> {
        let join = match join_style {
            "round" => crate::shared::shapely::Join::Round,
            "mitre" => crate::shared::shapely::Join::Mitre,
            "bevel" => crate::shared::shapely::Join::Bevel,
            other => return Err(ScError::value_error(format!("Invalid join_style: {other}"))),
        };
        Ok(rc(geom.offset_curve(distance, quad_segs as i32, join, 5.0)?))
    }

    /// `geom.minimum_rotated_rectangle` (requests-w5.md: GEOSMinimumRotatedRectangle_r).
    pub fn minimum_rotated_rectangle(geom: &Geometry) -> ScResult<Geom> {
        Ok(rc(geom.minimum_rotated_rectangle()?))
    }
}

use crate::milling_step_document::{geo, try_filter};
use crate::shared::shapely::{Cap, Geometry, Join, Origin};
use shp::{
    contains_xy, exterior, interiors, is_closed, is_linestring, linemerge, minimum_rotated_rectangle, normalize_key,
    offset_curve, rc, reversed_coords, Geom, Identity,
};
type Pt = (f64, f64);
type P3 = (f64, f64, f64);

/// `except ValueError` of the w3 modules: a ValueError, or one of its subclasses here (`MeshGate`, `PostError`).
pub fn is_value_error(e: &ScError) -> bool {
    e.is_value_error() || e.is_custom("MeshGate") || e.is_custom("PostError")
}

/// `d.get(key, default)`: the value when the key is there (also None), else the default.
pub fn get_or(d: &Value, key: &str, default: Value) -> Value {
    match d {
        Value::Object(m) => m.get(key).cloned().unwrap_or(default),
        _ => default,
    }
}

/// `d[key]`: a KeyError when the key is not there.
pub fn key<'a>(d: &'a Value, k: &str) -> ScResult<&'a Value> {
    match d {
        Value::Object(m) => m.get(k).ok_or_else(|| ScError::key_error(format!("'{k}'"))),
        Value::Null => Err(ScError::type_error("'NoneType' object is not subscriptable")),
        _ => Err(ScError::type_error("indices must be integers or slices, not str")),
    }
}

/// `seq[i]` of a Value list.
pub fn idx(v: &Value, i: usize) -> ScResult<&Value> {
    match v {
        Value::Array(a) => a.get(i).ok_or_else(|| ScError::index_error("list index out of range")),
        Value::Null => Err(ScError::type_error("'NoneType' object is not subscriptable")),
        _ => Err(ScError::type_error("object is not subscriptable")),
    }
}

/// A face selector read from a dict with a default (`p.get("face_selector", ">Z")`). A selector that is no string is
/// kept as its text: `face_axes` refuses it as Python does.
pub fn selector_of(d: &Value, k: &str, default: &str) -> String {
    match d {
        Value::Object(m) => match m.get(k) {
            None => default.to_string(),
            Some(Value::String(s)) => s.clone(),
            Some(_) => String::from("\u{0}not a selector"),
        },
        _ => default.to_string(),
    }
}

/// The index of a cardinal axis name.
pub fn ax(c: char) -> usize {
    match c {
        'x' => 0,
        'y' => 1,
        _ => 2,
    }
}

/// A number of a JSON list of 3 floats (`move["position"]`).
pub fn pos3(v: &Value) -> P3 {
    let f = |i: usize| as_list(v).get(i).and_then(|x| x.as_f64()).unwrap_or(f64::NAN);
    (f(0), f(1), f(2))
}

pub fn pos_at(v: &Value, i: usize) -> f64 {
    as_list(v).get(i).and_then(|x| x.as_f64()).unwrap_or(f64::NAN)
}

/// Python tuple order of floats.
pub fn cmp_f(a: f64, b: f64) -> std::cmp::Ordering {
    a.partial_cmp(&b).unwrap_or(std::cmp::Ordering::Equal)
}

pub fn cmp_pt(a: &Pt, b: &Pt) -> std::cmp::Ordering {
    cmp_f(a.0, b.0).then(cmp_f(a.1, b.1))
}

pub fn to_value_pts(points: &[Pt]) -> Value {
    Value::Array(points.iter().map(|p| json!([fnum(p.0), fnum(p.1)])).collect())
}

/// Python `set` of strings with its keys in insertion order (the port never depends on Python's set order).
pub type StrSet = IndexSet<String>;

// ---------------------------------------------------------------------------------------------------------------
// Calls to modules with no real signature yet (pending-calls-w3.md). Each body is the placeholder of its call.
// ---------------------------------------------------------------------------------------------------------------

/// `milling_setup_frame.face_axes(selector)` -> (u, v, normal, sign).
pub fn face_axes(selector: &str) -> ScResult<(char, char, char, i64)> {
    let (u, v, normal, sign) = crate::milling_setup_frame::face_axes(selector)?;
    let letter = |axis: &str| axis.chars().next().unwrap_or('z');
    Ok((letter(&u), letter(&v), letter(&normal), sign))
}

/// `milling_plan_match.owned_cutter_id(tool)`.
fn ext_owned_cutter_id(tool: &Value) -> Option<String> {
    crate::milling_plan_match::owned_cutter_id(tool)
}

/// `milling_catalogue.best_cutter(cutters, depth=depth, prefer_largest=True)`.
fn ext_best_cutter(cutters: &[Value], depth: f64) -> ScResult<Option<Value>> {
    crate::milling_catalogue::best_cutter(cutters, None, depth, None, true, 1.0, None)
}

/// The fields of `milling_cutting_data.Feeds` that the program reads.
#[derive(Clone, Debug)]
pub struct Feeds {
    pub rpm: f64,
    pub feed_mm_min: f64,
    pub ap_mm: Option<f64>,
    pub ae_mm: Option<f64>,
}

/// The keyword arguments of `milling_cutting_data.resolve` that the program passes.
#[derive(Clone, Debug, Default)]
pub struct ResolveArgs {
    pub group: Value,
    pub ae_mm: Option<f64>,
    pub ap_mm: Option<f64>,
    pub reach_mm: Option<f64>,
    /// None: the default (True).
    pub chip_thinning: Option<bool>,
    pub finishing: bool,
}

/// `milling_cutting_data.resolve(tool, cutting, operation=..., machine=..., ...)`.
fn ext_resolve(tool: &Value, cutting: &Value, operation: &str, machine: &Value, args: ResolveArgs) -> ScResult<Option<Feeds>> {
    let found = crate::milling_cutting_data::resolve(
        if tool.is_null() { None } else { Some(tool) },
        if cutting.is_null() { None } else { Some(cutting) },
        crate::milling_cutting_data::ResolveArgs {
            operation,
            machine: if machine.is_null() { None } else { Some(machine) },
            group: args.group.as_str(),
            ae_mm: args.ae_mm,
            ap_mm: args.ap_mm,
            reach_mm: args.reach_mm,
            chip_thinning: args.chip_thinning.unwrap_or(true),
            finishing: args.finishing,
            ..Default::default()
        },
    )?;
    Ok(found.map(|feeds| Feeds { rpm: feeds.rpm, feed_mm_min: feeds.feed_mm_min, ap_mm: feeds.ap_mm, ae_mm: feeds.ae_mm }))
}

use crate::milling_cutting_data::MIN_CHIP_MM;
use crate::milling_edge_breaks::{CHAMFER_ANGLE_DEG, ROUND};
use crate::milling_step_document::FIT_MM;
use crate::milling_time::FINISH_STEP_RATIO;

/// `milling_end_mill_rule.fits(cutter, wall=wall, depth=depth, width=width)`.
fn ext_fits(cutter: &Value, wall: f64, depth: Option<f64>, width: Option<f64>) -> ScResult<bool> {
    Ok(crate::milling_end_mill_rule::fits(cutter, wall, depth, width))
}

/// `milling_end_mill_rule.pocket_fits(cutter, narrow, wall=, limit=, slot=, depth=)`.
fn ext_pocket_fits(cutter: &Value, narrow: Option<f64>, wall: f64, limit: Option<f64>, slot: bool, depth: Option<f64>) -> ScResult<bool> {
    Ok(crate::milling_end_mill_rule::pocket_fits(cutter, narrow, wall, limit, slot, depth))
}

/// `milling_end_mill_rule.hole_floor_fits(cutter, hole_diameter=, depth=)`.
fn ext_hole_floor_fits(cutter: &Value, hole_diameter: f64, depth: Option<f64>) -> ScResult<bool> {
    Ok(crate::milling_end_mill_rule::hole_floor_fits(cutter, hole_diameter, depth))
}

/// `machining_plan.side_bore_rough_diameter(diameter)`.
fn ext_side_bore_rough_diameter(diameter: f64) -> ScResult<f64> {
    Ok(crate::machining_plan::side_bore_rough_diameter(diameter))
}

/// The reach callback of `machining_math_review.pocket_reach`.
pub type ReachFn = Rc<dyn Fn(&Value) -> ScResult<f64>>;

/// `machining_math_review.pocket_reach(params, _planes(faces), _bbox_dims(box), faces=faces)`.
/// `pocket_reach` borrows its inputs: the callable owns them and asks `pocket_reach` at each call.
fn ext_pocket_reach(params: &Value, part_faces: &Value, box_data: &Value) -> ScResult<Option<ReachFn>> {
    let faces: Vec<Value> = as_list(part_faces).to_vec();
    let dims = crate::machining_plan::_bbox_dims(box_data);
    let params = params.clone();
    {
        let planes = crate::milling_setup_plan::_planes(&faces);
        if crate::machining_math_review::pocket_reach(&params, Some(&planes), dims.as_ref(), Some(&faces)).is_none() {
            return Ok(None);
        }
    }
    let reach: ReachFn = Rc::new(move |cutter: &Value| -> ScResult<f64> {
        let planes = crate::milling_setup_plan::_planes(&faces);
        let found = match crate::machining_math_review::pocket_reach(&params, Some(&planes), dims.as_ref(), Some(&faces)) {
            Some(reach) => reach(cutter),
            None => Ok(0.0),
        };
        found
    });
    Ok(Some(reach))
}

/// `milling_tapping.tap_path(generator, selector, thread, wanted)`.
fn ext_tap_path(generator: &mut MathematicalProgram, selector: &Value, thread: &Value, wanted: Option<&StrSet>) -> ScResult<Value> {
    crate::milling_tapping::tap_path(generator, selector, thread, wanted)
}

// --- milling_step_document (w1) ---

pub type Frame = crate::milling_step_document::Frame;
pub type PartFaces = crate::milling_step_document::PartFaces;
pub type Ledger = crate::milling_step_document::Ledger;

static PRISM_IDS: AtomicI64 = AtomicI64::new(0);

/// The data of a `milling_step_document.Prism` that the program reads; `uid` stands for the Python identity
/// (`is`, `id()`).
#[derive(Clone, Debug)]
pub struct LPrism {
    pub uid: i64,
    pub axis: String,
    pub shape: Geom,
    pub low: f64,
    pub high: f64,
    pub stays: bool,
    pub face: Option<String>,
}

impl LPrism {
    /// `Prism(axis, shape, low, high, face=face)`.
    pub fn new(axis: &str, shape: Geom, low: f64, high: f64, face: Option<String>) -> Self {
        LPrism {
            uid: PRISM_IDS.fetch_add(1, Ordering::Relaxed),
            axis: axis.to_string(),
            shape,
            low: pmin(low, high),
            high: pmax(low, high),
            stays: false,
            face,
        }
    }

    /// The `milling_step_document.Prism` of this prism (the same shape reference).
    pub fn prism(&self) -> SdPrism {
        SdPrism::__init__(&self.axis, self.shape.clone(), self.low, self.high, self.stays, self.face.clone())
    }

    /// A prism that `milling_step_document` made (a new Python object: a new `uid`).
    pub fn of(prism: SdPrism) -> Self {
        LPrism {
            uid: PRISM_IDS.fetch_add(1, Ordering::Relaxed),
            axis: prism.axis,
            shape: prism.shape,
            low: prism.low,
            high: prism.high,
            stays: prism.stays,
            face: prism.face,
        }
    }

    /// `prism.z_bands()`.
    pub fn z_bands(&self) -> ScResult<Vec<(f64, f64, Geom)>> {
        self.prism().z_bands()
    }
}

pub type SdPrism = crate::milling_step_document::Prism;

fn ext_level_faces(part: &Value, stock: &Value, envelope: &Value) -> ScResult<(Frame, PartFaces)> {
    crate::milling_step_document::level_faces(part, stock, envelope)
}

fn ext_ledger_new(frame: &Frame) -> ScResult<Ledger> {
    Ledger::__init__(frame)
}

fn ext_ledger_take(ledger: &mut Ledger, prism: &LPrism) -> ScResult<()> {
    ledger.take(&prism.prism())?;
    Ok(())
}

fn ext_ledger_clip(ledger: &Ledger, bands: &[(f64, f64, Geom)]) -> ScResult<Vec<(f64, f64, Geom)>> {
    ledger.clip(bands)
}

/// `ledger.bands` (z0, z1, outline).
fn ext_ledger_bands(ledger: &Ledger) -> Vec<(f64, f64, Option<Geom>)> {
    ledger.bands.iter().map(|(z0, z1, shape)| (*z0, *z1, Some(shape.clone()))).collect()
}

fn ext_turning_prisms(rows: &[Value], faces: &PartFaces, frame: &Frame) -> ScResult<Vec<LPrism>> {
    Ok(crate::milling_step_document::turning_prisms(rows, faces, frame)?.into_iter().map(LPrism::of).collect())
}

/// The cut prisms of `milling_step_document.step_regions(row, faces, frame, ledger, [], [])`.
fn ext_step_regions(row: &Value, faces: &PartFaces, frame: &Frame, ledger: &Ledger) -> ScResult<Vec<LPrism>> {
    let mut rest_used = vec![];
    let (cut, _, _) = crate::milling_step_document::step_regions(row, faces, frame, Some(ledger), &[], Some(&mut rest_used))?;
    Ok(cut.into_iter().map(LPrism::of).collect())
}

/// `milling_step_document._without_slivers(shape[, width])`.
fn ext_without_slivers(shape: &Geom, width: Option<f64>) -> ScResult<Geom> {
    crate::milling_step_document::_without_slivers(shape, width)
}

/// `milling_step_document._reachable(shape, radius, free)`.
fn ext_reachable(shape: &Geom, radius: f64, free: Option<&Geom>) -> ScResult<Geom> {
    crate::milling_step_document::_reachable(shape, radius, free)
}

/// `milling_step_document._split_rest(rest, region, radius)`.
fn ext_split_rest(rest: &Geom, region: &Geom, radius: f64) -> ScResult<(Geom, Geom)> {
    crate::milling_step_document::_split_rest(rest, region, radius)
}

/// `milling_step_document.level_rough_bands(params, faces, frame, axis, side)`.
fn ext_level_rough_bands(params: &Value, faces: &PartFaces, frame: &Frame, axis: char, side: i64) -> ScResult<Vec<(LPrism, crate::milling_step_document::Owners)>> {
    let bands = crate::milling_step_document::level_rough_bands(params, faces, frame, &axis.to_string(), side)?;
    Ok(bands.into_iter().map(|(prism, owners)| (LPrism::of(prism), owners)).collect())
}

/// `milling_step_document.band_wall(prism, faces, side)`.
fn ext_band_wall(prism: &LPrism, faces: &PartFaces, side: i64) -> ScResult<f64> {
    crate::milling_step_document::band_wall(&prism.prism(), faces, side)
}

/// `milling_step_document._free_space(prism, radius, side, faces, frame, None, [])`.
fn ext_free_space(prism: &LPrism, radius: f64, side: i64, faces: &PartFaces, frame: &Frame) -> ScResult<Geom> {
    crate::milling_step_document::_free_space(&prism.prism(), radius, side, faces, frame, None, &[])
}

// --- milling_edge_breaks (w1) ---

/// `milling_edge_breaks._box(face)`.
fn ext_edge_box(face: &Value) -> Option<IndexMap<String, f64>> {
    crate::milling_edge_breaks::_box(face)
}

/// `milling_edge_breaks._outward(face)`.
fn ext_edge_outward(face: &Value) -> ScResult<Option<Pt>> {
    crate::milling_edge_breaks::_outward(face)
}

/// `milling_edge_breaks.edge_break_passes(kind, size, tip_radius=, cutter_radius=, corner_radius=, cone_height=,
/// max_depth=)`.
fn ext_edge_break_passes(kind: &str, size: f64, tip_radius: f64, cutter_radius: f64, corner_radius: Option<f64>,
                         cone_height: Option<f64>, max_depth: Option<f64>) -> ScResult<Vec<(f64, f64)>> {
    crate::milling_edge_breaks::edge_break_passes(kind, size, tip_radius, cutter_radius, corner_radius, cone_height, max_depth)
}

// --- milling_ball_path and milling_surface_finish (w2) ---

pub type DropSurface = crate::milling_ball_path::DropSurface;
/// (vertices, triangles, faces) of `milling_program_check.part_mesh`.
pub type PartMesh = crate::milling_program_check::PartMesh;
pub type PartMeshFn = Rc<dyn Fn() -> ScResult<PartMesh>>;

fn ball_drop_surface(vertices: &[[f64; 3]], triangles: &[[usize; 3]], frame: [[f64; 3]; 3]) -> ScResult<DropSurface> {
    Ok(crate::milling_ball_path::DropSurface::__init__(vertices, triangles, &frame))
}
/// ``surface.lo``, ``surface.hi``: the (u, v) box of each triangle.
fn ball_surface_lo_hi(surface: &DropSurface) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    (surface.lo.clone(), surface.hi.clone())
}
fn ball_triangle_faces(mesh_faces: &[Value], count: usize) -> ScResult<Vec<i64>> {
    crate::milling_ball_path::triangle_faces(mesh_faces, count)
}
fn ball_reaches_none(surface: &DropSurface, low: [f64; 2], high: [f64; 2], radius: f64, target: &[bool]) -> ScResult<bool> {
    Ok(crate::milling_ball_path::reaches_none(surface, &low, &high, radius, target))
}
fn ball_path_work(surface: &DropSurface, low: [f64; 2], high: [f64; 2], step: f64, radius: f64) -> ScResult<i64> {
    Ok(crate::milling_ball_path::path_work(surface, &low, &high, step, radius))
}
fn ball_path_work_limit() -> i64 {
    crate::milling_ball_path::PATH_WORK_LIMIT
}
fn ball_row_direction(surface: &DropSurface, mask: &[bool]) -> ScResult<i64> {
    Ok(crate::milling_ball_path::row_direction(surface, mask) as i64)
}
fn ball_footprint(surface: &DropSurface, mask: &[bool]) -> ScResult<Geom> {
    Ok(rc(crate::milling_ball_path::footprint(surface, mask)?))
}
fn ball_surface_rows(surface: &DropSurface, region: &Geom, along: i64, spacing: f64, radius: f64, target: &[bool]) -> ScResult<Vec<Vec<[f64; 3]>>> {
    crate::milling_ball_path::surface_rows(surface, region, along as usize, spacing, radius, target)
}
fn ball_semi_step_ratio() -> f64 {
    crate::milling_ball_path::SEMI_STEP_RATIO
}
fn ball_semi_stock_mm() -> f64 {
    crate::milling_ball_path::SEMI_STOCK_MM
}
fn ball_sample_mm() -> f64 {
    crate::milling_ball_path::SAMPLE_MM
}
fn ball_simplified(points: &[[f64; 3]]) -> Vec<[f64; 3]> {
    crate::milling_ball_path::simplified(points)
}
fn ball_link_points(surface: &DropSurface, last: [f64; 3], start: [f64; 3], radius: f64) -> ScResult<Option<Vec<[f64; 3]>>> {
    Ok(crate::milling_ball_path::link_points(surface, &last, &start, radius))
}
fn ball_material_layers(z: &[f64], tops: &[f64], radius: f64, depth: f64) -> ScResult<Vec<(f64, Vec<(usize, usize)>)>> {
    Ok(crate::milling_ball_path::material_layers(z, tops, radius, depth))
}
fn ball_runs(mask: &[bool]) -> Vec<(usize, usize)> {
    crate::milling_ball_path::runs(mask)
}
fn surface_scallop_mm() -> f64 {
    crate::milling_surface_finish::SCALLOP_MM
}
fn surface_scallop_step(radius: f64, scallop: f64) -> ScResult<f64> {
    Ok(crate::milling_surface_finish::scallop_step(radius, scallop))
}

// ---------------------------------------------------------------------------------------------------------------
// The module
// ---------------------------------------------------------------------------------------------------------------

pub const VERSION: &str = "milling-math-paths-v11";
pub const CHORD_MM: f64 = 0.001;
/// A unique number of each step row of the material ledger (``MathematicalProgram.remember_made``).
pub static MADE_SERIAL: AtomicI64 = AtomicI64::new(0);
pub const EPS: f64 = 1e-7;
pub const MAX_MOVES: usize = 250_000;
pub const MAX_LEVELS: i64 = 20_000;
pub const BALL_BUDGET: &str = "Path budget";
pub const MILL_TYPES: &[&str] = &[
    "end_mill",
    "flat_endmill",
    "roughing_endmill",
    "finish_endmill",
    "indexable_end_mill",
    "face_mill",
    "high_feed_mill",
    "shoulder_mill",
];
/// Center-cutting / side-cutting end-mill categories allowed for profiling, level roughing,
/// pocketing, and 3D lofting (excludes non-center-cutting `face_mill` and `high_feed_mill`
/// which are valid only for open-air top/bottom facing in `face()`).
pub const END_MILL_TYPES: &[&str] = &[
    "end_mill",
    "flat_endmill",
    "roughing_endmill",
    "finish_endmill",
    "indexable_end_mill",
    "shoulder_mill",
];
pub const NATIVE_KIND: &[(&str, &str)] = &[
    ("end_mill", "flat_endmill"),
    ("drill_bit", "drill"),
    ("chamfer_mill", "chamfer"),
    ("ball_end_mill", "ball_endmill"),
    ("corner_radius_end_mill", "bull_nose"),
    ("corner_rounding_mill", "corner_round"),
];
pub const LEVEL_CORNER_REACH: f64 = 1.418;
pub const LEVEL_MISSED_MIN_AREA_MM2: f64 = 0.05;
pub const SLOT_WIDTH_TOLERANCE_MM: f64 = 0.05;
pub const LEVEL_CLEARANCE_MM: f64 = 1.0;
pub const LEDGER_SLIVER_MM: f64 = 0.2;

/// `NATIVE_KIND.get(tool_type, tool_type)`.
pub fn native_kind(tool_type: &Value) -> Value {
    if let Value::String(s) = tool_type {
        for (k, v) in NATIVE_KIND {
            if s == k {
                return Value::String(v.to_string());
            }
        }
    }
    tool_type.clone()
}

/// `kind in kinds` for a kind value.
pub fn kind_in(kind: &Value, kinds: &[&str]) -> bool {
    matches!(kind, Value::String(s) if kinds.contains(&s.as_str()))
}

/// `NATIVE_KIND.get(row["tool_type"], row["tool_type"]) in kinds` (a KeyError when the row has no tool type).
fn row_kind_in(row: &Value, kinds: &[&str]) -> ScResult<bool> {
    Ok(kind_in(&native_kind(key(row, "tool_type")?), kinds))
}

// py: backend/app/services/milling_math_program.py::level_non_corner_missed @ be8a3c2eeb1f
pub fn level_non_corner_missed(shape: Option<&Geom>, centre_part: Option<&Geom>, radius: f64) -> ScResult<Geom> {
    let shape = match shape {
        Some(s) if !s.is_empty()? && s.area()? > LEVEL_MISSED_MIN_AREA_MM2 => s,
        _ => return Ok(rc(Geometry::empty_polygon()?)),
    };
    let centre_part = match centre_part {
        Some(c) if !c.is_empty()? => c,
        _ => return Ok(shape.clone()),
    };
    let swept = rc(centre_part.buffer(radius, (32) as i32, Cap::Round, Join::Round, 5.0)?);
    let uncut = rc(shape.difference(&swept)?);
    if uncut.is_empty()? || uncut.area()? <= LEVEL_MISSED_MIN_AREA_MM2 {
        return Ok(rc(Geometry::empty_polygon()?));
    }
    let corner_cover = rc(centre_part.buffer(radius * LEVEL_CORNER_REACH, (32) as i32, Cap::Round, Join::Round, 5.0)?);
    let pieces: Vec<Geom> = try_filter(polygons(&uncut)?, |poly| {
        Ok(poly.area()? > LEVEL_MISSED_MIN_AREA_MM2 && poly.difference(&corner_cover)?.area()? > LEVEL_MISSED_MIN_AREA_MM2)
    })?;
    Ok(if pieces.is_empty() { rc(Geometry::empty_polygon()?) } else { geo::unary_union(&pieces)? })
}

// py: backend/app/services/milling_math_program.py::number @ db4871b586f1
/// `number(value, name, positive=positive)`.
pub fn number(value: &Value, name: &str, positive: bool) -> ScResult<f64> {
    if matches!(value, Value::Bool(_)) {
        return Err(ScError::type_error(format!("The milling plan needs a finite {name}.")));
    }
    let value = match py_float(value) {
        Ok(v) => v,
        Err(e) if e.is_value_error() || matches!(e, ScError::TypeError(_)) => {
            return Err(ScError::value_error(format!("The milling plan needs a finite {name}.")))
        }
        Err(e) => return Err(e),
    };
    number_f(value, name, positive)
}

/// `number(x, name)` of a Python float.
pub fn number_f(value: f64, name: &str, positive: bool) -> ScResult<f64> {
    if !value.is_finite() || (positive && value <= 0.0) {
        return Err(ScError::value_error(format!(
            "The milling plan needs a {}{name}.",
            if positive { "positive " } else { "" }
        )));
    }
    Ok(value)
}

// py: backend/app/services/milling_math_program.py::resolution @ 61a9e101f18a
pub fn resolution(radius: f64) -> ScResult<i64> {
    let inner = pmax(-1.0, 1.0 - CHORD_MM / pmax(radius, CHORD_MM));
    let denominator = 4.0 * inner.acos();
    if denominator == 0.0 {
        return Err(ScError::ZeroDivisionError("float division by zero".into()));
    }
    Ok(std::cmp::max(8, py_ceil(std::f64::consts::PI / denominator)?))
}

// py: backend/app/services/milling_math_program.py::offset @ 7916da2456b3
pub fn offset(shape: &Geom, distance: f64) -> ScResult<Geom> {
    Ok(rc(shape.buffer(distance, (resolution(distance.abs())?) as i32, Cap::Round, Join::Round, 5.0)?))
}

// py: backend/app/services/milling_math_program.py::polygons @ 48a255f1f353
pub fn polygons(shape: &Geom) -> ScResult<Vec<Geom>> {
    if shape.is_polygon() {
        return Ok(if shape.is_empty()? { vec![] } else { vec![shape.clone()] });
    }
    let mut out = vec![];
    for part in shape.py_geoms()?.unwrap_or_default() {
        out.extend(polygons(&part)?);
    }
    Ok(out)
}

// py: backend/app/services/milling_math_program.py::lines @ 355e0f68cf5d
pub fn lines(shape: &Geom) -> ScResult<Vec<Geom>> {
    if is_linestring(&shape) {
        return Ok(if shape.is_empty()? || shape.length()? <= EPS { vec![] } else { vec![shape.clone()] });
    }
    let mut out = vec![];
    for part in shape.py_geoms()?.unwrap_or_default() {
        out.extend(lines(&part)?);
    }
    Ok(out)
}

// py: backend/app/services/milling_math_program.py::profile_region @ 45a3c4537923
pub fn profile_region(profile: &Value) -> ScResult<Geom> {
    if !is_dict(profile) {
        return Err(ScError::type_error("The operation has no explicit milling outline."));
    }
    let kind_value = or(or(get(profile, "type"), get(profile, "shape")), &Value::Null).clone();
    let kind = py_lower(&if truthy(&kind_value) { py_str(&kind_value) } else { "polygon".to_string() });
    let cx = number(&get_or(profile, "cx", json!(0)), "outline X", false)?;
    let cy = number(&get_or(profile, "cy", json!(0)), "outline Y", false)?;
    let points = or(get(profile, "points"), get(profile, "vertices"));
    let shape;
    if truthy(points) {
        let mut pts = vec![];
        for p in as_list(points) {
            pts.push((number(idx(p, 0)?, "outline X", false)?, number(idx(p, 1)?, "outline Y", false)?));
        }
        if !is_list(points) {
            return Err(ScError::type_error("'points' is not a list"));
        }
        shape = rc(Geometry::polygon(&pts, &[])?);
    } else if ["rect", "rectangle", "rib", "pad"].contains(&kind.as_str()) {
        let length = number(get(profile, "length"), "outline length", true)?;
        let width = number(get(profile, "width"), "outline width", true)?;
        let default = get_or(profile, "corner_radius_mm", json!(0));
        let radius = number(&get_or(profile, "corner_radius", default), "corner radius", false)?;
        if radius < 0.0 || radius > pmin(length, width) / 2.0 {
            return Err(ScError::value_error("The corner radius does not fit the milling outline."));
        }
        let mut s = rc(shapely::box_(-length / 2.0, -width / 2.0, length / 2.0, width / 2.0, true)?);
        if radius > EPS {
            let (x, y) = (length / 2.0 - radius, width / 2.0 - radius);
            let core = if x > EPS && y > EPS {
                rc(shapely::box_(-x, -y, x, y, true)?)
            } else if pmax(x, y) > EPS {
                rc(Geometry::line_string(&[(-x, -y), (x, y)])?)
            } else {
                rc(Geometry::point(0.0, 0.0)?)
            };
            s = offset(&core, radius)?;
        }
        shape = rc(s.translate(cx, cy)?);
    } else if ["circle", "circular"].contains(&kind.as_str()) {
        let r = get(profile, "radius");
        let radius = if truthy(r) {
            number(r, "outline radius", true)?
        } else {
            number_f(py_float(&get_or(profile, "diameter", json!(0)))? / 2.0, "outline radius", true)?
        };
        shape = offset(&rc(Geometry::point(cx, cy)?), radius)?;
    } else if ["slot", "obround", "obround_slot", "slot2d"].contains(&kind.as_str()) {
        let length = number(get(profile, "length"), "slot length", true)?;
        let width = number(get(profile, "width"), "slot width", true)?;
        if length < width {
            return Err(ScError::value_error("The slot length is smaller than its width."));
        }
        let s = if length > width + EPS {
            offset(&rc(Geometry::line_string(&[(-(length - width) / 2.0, 0.0), ((length - width) / 2.0, 0.0)])?), width / 2.0)?
        } else {
            offset(&rc(Geometry::point(0.0, 0.0)?), width / 2.0)?
        };
        let s = rc(s.rotate(number(&get_or(profile, "angle", json!(0)), "slot angle", false)?, Origin::Center, false)?);
        shape = rc(s.translate(cx, cy)?);
    } else {
        return Err(ScError::value_error(format!("No mathematical outline rule for {kind}.")));
    }
    if shape.is_empty()? || !shape.is_valid()? || shape.area()? <= EPS {
        return Err(ScError::value_error("The milling outline is empty or intersects itself."));
    }
    Ok(shape)
}

// py: backend/app/services/milling_math_program.py::slot_ends @ 377036aee7f1
pub fn slot_ends(profile: &Value, region: &Geom, radius: f64) -> ScResult<Vec<Pt>> {
    let typ = get(profile, "type");
    if !get(profile, "length").is_null() && !get(profile, "width").is_null() && !matches!(typ, Value::String(s) if s == "polygon") {
        let length = py_float(key(profile, "length")?)?;
        let width = py_float(key(profile, "width")?)?;
        let angle = radians(float_or0(get(profile, "angle"))?);
        let cx = float_or0(get(profile, "cx"))?;
        let cy = float_or0(get(profile, "cy"))?;
        let half = pmax((length - width) / 2.0, 0.0);
        return Ok([-1.0, 1.0].iter().map(|s| (cx + s * half * angle.cos(), cy + s * half * angle.sin())).collect());
    }
    let rectangle = minimum_rotated_rectangle(&region)?;
    let corners: Vec<Pt> = rectangle.exterior_coords()?.into_iter().take(4).collect();
    if corners.len() < 3 {
        return Err(ScError::index_error("list index out of range"));
    }
    let first = (corners[0], corners[1]);
    let second = (corners[1], corners[2]);
    let (start, end) = if py_dist2(second.0, second.1) > py_dist2(first.0, first.1) { second } else { first };
    let long_side = py_dist2(start, end);
    let (ux, uy) = if long_side != 0.0 {
        ((end.0 - start.0) / long_side, (end.1 - start.1) / long_side)
    } else {
        (1.0, 0.0)
    };
    let centre = rc(rectangle.centroid()?);
    let half = pmax(long_side / 2.0 - radius, 0.0);
    let (cx, cy) = (centre.x()?, centre.y()?);
    Ok([-1.0, 1.0].iter().map(|s| (cx + s * half * ux, cy + s * half * uy)).collect())
}

// py: backend/app/services/milling_math_program.py::levels @ 342f53c032e2
pub fn levels(top: f64, floor: f64, step: f64) -> ScResult<Vec<f64>> {
    let depth = top - floor;
    if depth <= EPS {
        return Err(ScError::value_error("The milling floor is not below the incoming material."));
    }
    let count = std::cmp::max(1, py_ceil(depth / number_f(step, "stepdown", true)? - EPS)?);
    if count > MAX_LEVELS {
        return Err(ScError::value_error("The milling operation exceeds the depth-pass limit."));
    }
    Ok((1..=count).map(|i| top - pmin(i as f64 * step, depth)).collect())
}

// py: backend/app/services/milling_math_program.py::cut_length @ 7f6ba44d3dc9
pub fn cut_length(moves: &[Value]) -> f64 {
    let mut total = 0.0;
    let mut previous: Option<P3> = None;
    for m in moves {
        let point = pos3(get(m, "position"));
        let kind = get(m, "type");
        if let Some(prev) = previous {
            if !matches!(kind, Value::String(s) if s == "rapid" || s == "retract") {
                total += dist3(point, prev);
            }
        }
        previous = Some(point);
    }
    total
}

/// The material that `material_left` finds: the whole band (`prism.shape` itself) or a part of it.
#[derive(Clone, Debug)]
pub enum Left {
    Whole,
    Part(Geom),
}

// py: backend/app/services/milling_math_program.py::material_left @ abcd7838a80f
pub fn material_left(ledger: &Ledger, prism: &LPrism) -> ScResult<Option<Left>> {
    let shape = &prism.shape;
    if shape.is_empty()? {
        return Ok(None);
    }
    let found = ext_ledger_clip(ledger, &prism.z_bands()?)?;
    let stock = if prism.axis == "z" {
        if found.is_empty() {
            rc(Geometry::empty_polygon()?)
        } else {
            geo::unary_union(&found.iter().map(|(_, _, o)| o.clone()).collect::<Vec<_>>())?
        }
    } else {
        let mut pieces = vec![];
        for (z0, z1, outline) in &found {
            for piece in polygons(outline)? {
                let (x0, y0, x1, y1) = piece.bounds()?;
                let (a, b) = if prism.axis == "y" { (x0, x1) } else { (y0, y1) };
                if b - a > EPS && z1 - z0 > EPS {
                    pieces.push(rc(shapely::box_(a, *z0, b, *z1, true)?));
                }
            }
        }
        if pieces.is_empty() {
            rc(Geometry::empty_polygon()?)
        } else {
            geo::unary_union(&pieces)?
        }
    };
    if stock.is_empty()? {
        return Ok(None);
    }
    let left = ext_without_slivers(&rc(shape.intersection(&stock)?), Some(LEDGER_SLIVER_MM))?;
    if left.is_empty()? || left.area()? <= EPS {
        return Ok(None);
    }
    if shape.area()? - left.area()? <= 1e-6 * pmax(shape.area()?, 1.0) {
        return Ok(Some(Left::Whole));
    }
    Ok(Some(Left::Part(left)))
}

/// A Python number that keeps int or float (an engagement value that `round(x, 4)` writes as `2` or `2.0`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PyN {
    I(i64),
    F(f64),
}

impl PyN {
    pub fn f(self) -> f64 {
        match self {
            PyN::I(i) => i as f64,
            PyN::F(x) => x,
        }
    }

    /// `round(x, 4)` as a JSON value.
    pub fn round4(self) -> Value {
        match self {
            PyN::I(i) => json!(i),
            PyN::F(x) => fnum(py_round(x, 4)),
        }
    }

    /// Python `min(self, other)` (the first when equal).
    pub fn min(self, other: PyN) -> PyN {
        if other.f() < self.f() {
            other
        } else {
            self
        }
    }
}

#[derive(Clone, Debug)]
pub struct Tool {
    pub row: Value,
    pub cutter: Value,
    pub feed: f64,
    pub rpm: f64,
}

impl Tool {
    // py: backend/app/services/milling_math_program.py::Tool.diameter @ 22421089fe74
    pub fn diameter(&self) -> ScResult<f64> {
        number(key(&self.row, "diameter_mm")?, "tool diameter", true)
    }

    // py: backend/app/services/milling_math_program.py::Tool.radius @ 50fee8107d86
    pub fn radius(&self) -> ScResult<f64> {
        Ok(self.diameter()? / 2.0)
    }

    // py: backend/app/services/milling_math_program.py::Tool.kind @ 1d6d355beca6
    pub fn kind(&self) -> ScResult<Value> {
        Ok(native_kind(key(&self.row, "tool_type")?))
    }

    // py: backend/app/services/milling_math_program.py::Tool.depth @ 284bae61065d
    // py-suspect-ok: one call on one line
    pub fn depth(&self) -> ScResult<f64> {
        // An insert envelope advances only by the recorded insert cutting depth.
        number(or(get(&self.row, "flute_length_mm"), get(&self.cutter, "flute_mm")), "cutting length", true)
    }

    // py: backend/app/services/milling_math_program.py::Tool.native @ 8ed3de3a10c6
    pub fn native(&self) -> ScResult<Value> {
        let r = &self.row;
        let c = &self.cutter;
        let assembly_id = key(r, "assembly_id")?.clone();
        let label = {
            let a = or(get(r, "name"), get(c, "name"));
            if truthy(a) {
                a.clone()
            } else {
                assembly_id.clone()
            }
        };
        let components = {
            let comp = get(r, "components");
            if truthy(comp) {
                comp.clone()
            } else {
                json!([])
            }
        };
        let first_non_null = |keys: &[&str]| -> Option<Value> {
            for &k in keys {
                let v = get(r, k);
                if !v.is_null() {
                    return Some(v.clone());
                }
            }
            for &k in keys {
                let v = get(c, k);
                if !v.is_null() {
                    return Some(v.clone());
                }
            }
            None
        };
        let mut out = JsonMap::new();
        out.insert("catalog_id".into(), assembly_id.clone());
        out.insert("tool_type".into(), self.kind()?);
        out.insert("diameter_mm".into(), fnum(self.diameter()?));
        out.insert(
            "corner_radius_mm".into(),
            first_non_null(&["corner_radius_mm", "radius_mm"]).unwrap_or_else(|| json!(0)),
        );
        out.insert("flute_length_mm".into(), fnum(self.depth()?));
        out.insert(
            "num_flutes".into(),
            first_non_null(&["num_flutes", "flutes"]).unwrap_or(Value::Null),
        );
        out.insert("stickout_mm".into(), get(r, "stickout_mm").clone());
        out.insert("label".into(), label);
        for (dst, srcs) in [
            ("category", &["category"][..]),
            ("tool_material", &["tool_material", "material"][..]),
            ("material", &["material", "tool_material"][..]),
            ("holder_diameter_mm", &["holder_diameter_mm", "holder_dia_mm"][..]),
            ("shank_diameter_mm", &["shank_diameter_mm", "shank_dia_mm", "shank_mm"][..]),
            ("neck_diameter_mm", &["neck_diameter_mm", "neck_dia_mm", "neck_dia"][..]),
            ("neck_dia_mm", &["neck_dia_mm", "neck_diameter_mm", "neck_dia"][..]),
            ("tip_angle_deg", &["tip_angle_deg", "angle_deg", "point_angle_deg"][..]),
            ("angle_deg", &["angle_deg", "tip_angle_deg", "point_angle_deg"][..]),
            ("depth_ref", &["depth_ref"][..]),
            ("max_step_over_pct", &["max_step_over_pct", "max_step_over"][..]),
            ("tip_rad_mm", &["tip_rad_mm", "tip_radius_mm"][..]),
            ("tip_diameter_mm", &["tip_diameter_mm"][..]),
            ("center_cutting", &["center_cutting"][..]),
            ("coolant_type", &["coolant_type"][..]),
            ("coolant_through", &["coolant_through"][..]),
            ("max_depth_mm", &["max_depth_mm"][..]),
            ("reach_mm", &["reach_mm", "stickout_mm"][..]),
            ("cutting_length_mm", &["cutting_length_mm"][..]),
            ("pitch_mm", &["pitch_mm", "thread_pitch_mm"][..]),
            ("teeth", &["teeth"][..]),
            ("single_tooth", &["single_tooth"][..]),
            ("comp_mode", &["comp_mode"][..]),
        ] {
            if let Some(v) = first_non_null(srcs) {
                out.insert(dst.into(), v);
            }
        }
        if !out.contains_key("tip_rad_mm") {
            if let Some(td) = out.get("tip_diameter_mm").and_then(Value::as_f64).filter(|&d| d > 0.0) {
                out.insert("tip_rad_mm".into(), fnum(td * 0.5));
            }
        }
        out.insert(
            "assembly".into(),
            json!({
                "assembly_id": assembly_id,
                "owned": get_or(r, "owned", json!(true)),
                "source": get_or(r, "source", json!("owned")),
                "catalogue_id": get(r, "catalogue_id").clone(),
                "holder_id": str_or_empty(get(r, "holder_tool_item_id")),
                "holder_diameter_mm": get(r, "holder_diameter_mm").clone(),
                "holder_length_mm": get(r, "holder_length_mm").clone(),
                "components": components,
            }),
        );
        Ok(Value::Object(out))
    }
}

/// One pending full-width move of `Path._run`: (kind, point, centre, direction, level top).
#[derive(Clone, Debug)]
pub struct RunMove {
    pub kind: String,
    pub point: P3,
    pub center: Option<P3>,
    pub direction: Option<String>,
    pub level_top: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct Path {
    pub operation: String,
    pub selector: String,
    pub tool: Tool,
    pub safe: f64,
    pub u: char,
    pub v: char,
    pub axis: char,
    pub sign: i64,
    pub moves: Vec<Value>,
    pub engagement: Option<(PyN, PyN)>,
    pub rows: bool,
    pub split_rows: bool,
    pub move_slot: Vec<bool>,
    pub slot: bool,
    pub slot_ae: f64,
    pub step_ae: f64,
    pub slot_feed: Option<f64>,
    pub slot_step: Option<f64>,
    pub slot_passes: bool,
    pub level_top: Option<f64>,
    pub slot_load: f64,
    pub slot_feed_max: f64,
    pub _run: Vec<RunMove>,
}

fn move_kind(m: &Value) -> &str {
    match get(m, "type") {
        Value::String(s) => s.as_str(),
        _ => "",
    }
}

impl Path {
    // py: backend/app/services/milling_math_program.py::Path.__init__ @ f39c1d686396
    pub fn __init__(operation: &str, selector: &str, tool: Tool, safe: f64) -> ScResult<Path> {
        let (u, v, axis, sign) = if crate::milling_setup_frame::is_indexed_face(selector) {
            ('x', 'z', 'y', 1)
        } else {
            face_axes(selector)?
        };
        Ok(Path {
            operation: operation.to_string(),
            selector: selector.to_string(),
            tool,
            safe,
            u,
            v,
            axis,
            sign,
            moves: vec![],
            engagement: None,
            rows: false,
            split_rows: true,
            move_slot: vec![],
            slot: false,
            slot_ae: 0.0,
            step_ae: 0.0,
            slot_feed: None,
            slot_step: None,
            slot_passes: true,
            level_top: None,
            slot_load: 0.0,
            slot_feed_max: 0.0,
            _run: vec![],
        })
    }

    /// `(ae, ap)` of floats.
    pub fn set_engagement(&mut self, ae: f64, ap: f64) {
        self.engagement = Some((PyN::F(ae), PyN::F(ap)));
    }

    // py: backend/app/services/milling_math_program.py::Path.world @ 58e36c6e6c3f
    pub fn world(&self, point: P3) -> [f64; 3] {
        let mut p = [0.0; 3];
        // The dict {u: .., v: .., axis: ..}: a later key wins (the axes differ).
        p[ax(self.u)] = point.0;
        p[ax(self.v)] = point.1;
        p[ax(self.axis)] = self.sign as f64 * point.2;
        p
    }

    // py: backend/app/services/milling_math_program.py::Path.move @ c8f73ea256e9
    pub fn r#move(&mut self, kind: &str, point: P3, feed: Option<f64>, center: Option<P3>, direction: Option<&str>) -> ScResult<()> {
        if self.rows && self.slot && (kind == "feed" || kind == "arc") && feed.is_none() && num_truthy(self.slot_feed) {
            let slot_feed = self.slot_feed.unwrap();
            // A full-width move: the full-slot feed and depth of the cutting data.
            let depth = match self.level_top {
                Some(top) => top - point.2,
                None => self.engagement.map(|e| e.1.f()).unwrap_or(0.0),
            };
            let step = or_f(self.slot_step, depth);
            let feed_value;
            if depth > step * (1.0 + 1e-6) + EPS {
                if self.slot_passes {
                    if !self._run.is_empty() && ((self._run[0].point.2 - point.2).abs() > EPS || self._run[0].level_top != self.level_top) {
                        self._flush()?;
                    }
                    self._run.push(RunMove {
                        kind: kind.to_string(),
                        point,
                        center,
                        direction: direction.map(|d| d.to_string()),
                        level_top: self.level_top,
                    });
                    return Ok(());
                }
                // The fallback (the move limit): one pass at the full depth, its feed lowered by the depth ratio, at
                // least the feed of the thinnest chip (``milling_cutting_data.MIN_CHIP_MM``).
                let teeth_value = or(or(get(&self.tool.row, "num_flutes"), get(&self.tool.cutter, "flutes")), &Value::Null).clone();
                let teeth = if truthy(&teeth_value) { py_int_of(&teeth_value)? } else { 0 };
                let floor = if teeth != 0 && self.tool.rpm != 0.0 { MIN_CHIP_MM * teeth as f64 * self.tool.rpm } else { 0.0 };
                feed_value = py_round(pmax(slot_feed * step / depth, pmin(floor, slot_feed)), 1);
            } else {
                feed_value = slot_feed;
            }
            self._flush()?;
            return self._emit(kind, point, Some(feed_value), center, direction, Some(depth), None);
        }
        self._flush()?;
        self._emit(kind, point, feed, center, direction, None, None)
    }

    // py: backend/app/services/milling_math_program.py::Path._emit @ d7679c692ed2
    pub fn _emit(&mut self, kind: &str, point: P3, feed: Option<f64>, center: Option<P3>, direction: Option<&str>,
                 depth: Option<f64>, slot: Option<bool>) -> ScResult<()> {
        let p = self.world(point);
        if let Some(last) = self.moves.last() {
            let q = pos3(get(last, "position"));
            if q.0 == p[0] && q.1 == p[1] && q.2 == p[2] && kind != "arc" {
                return Ok(());
            }
        }
        let mut m = JsonMap::new();
        m.insert("type".into(), json!(kind));
        m.insert("position".into(), json!([fnum(p[0]), fnum(p[1]), fnum(p[2])]));
        let mut feed_mm_min = 0.0;
        if kind != "rapid" && kind != "retract" {
            feed_mm_min = or_f(feed, self.tool.feed);
            m.insert("feed_mm_min".into(), fnum(feed_mm_min));
            m.insert("spindle_rpm".into(), fnum(self.tool.rpm));
        }
        if let Some(c) = center {
            // The neutral post accepts XY arcs. Other cardinal planes retain bounded linear chords.
            let w = self.world(c);
            m.insert("arc_center".into(), json!([fnum(w[0]), fnum(w[1]), fnum(w[2])]));
            m.insert("arc_direction".into(), direction.map(|d| json!(d)).unwrap_or(Value::Null));
        }
        self.moves.push(Value::Object(m));
        if self.rows {
            // A plunge, a rapid and a retract push no side force: they are no full-width move.
            let full = slot.unwrap_or(self.slot) && (kind == "feed" || kind == "arc");
            self.move_slot.push(full);
            if full {
                if let Some(depth) = depth {
                    self.slot_load = pmax(self.slot_load, depth * feed_mm_min);
                    self.slot_feed_max = pmax(self.slot_feed_max, feed_mm_min);
                }
            }
        }
        if self.moves.len() > MAX_MOVES {
            return Err(ScError::value_error("The milling operation exceeds the move limit."));
        }
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::Path.local @ 3bc3b9236500
    pub fn local(&self, position: &Value) -> P3 {
        (pos_at(position, ax(self.u)), pos_at(position, ax(self.v)), self.sign as f64 * pos_at(position, ax(self.axis)))
    }

    // py: backend/app/services/milling_math_program.py::Path._flush @ d2cad58431b6
    pub fn _flush(&mut self) -> ScResult<()> {
        let run = std::mem::take(&mut self._run);
        if run.is_empty() {
            return Ok(());
        }
        let z = run[0].point.2;
        let top = run[0].level_top.ok_or_else(|| ScError::type_error("unsupported operand type(s) for -: 'NoneType' and 'float'"))?;
        let last_position = get(self.moves.last().ok_or_else(|| ScError::index_error("list index out of range"))?, "position").clone();
        let start = self.local(&last_position);
        let depth = top - z;
        let slot_step = self.slot_step.ok_or_else(|| ScError::type_error("unsupported operand type(s) for /: 'float' and 'NoneType'"))?;
        let count = std::cmp::max(1, py_ceil(depth / slot_step - 1e-9)?);
        let heights: Vec<f64> = (1..=count).map(|k| top - depth * k as f64 / count as f64).collect();
        let last_is_plunge = self.moves.last().map(|m| move_kind(m) == "plunge").unwrap_or(false);
        if last_is_plunge && (start.2 - z).abs() <= 1e-6 {
            // The plunge to the start of the run goes down to the first pass only.
            let w = self.world((start.0, start.1, heights[0]));
            let last = self.moves.last_mut().unwrap();
            set_key(last, "position", json!([fnum(w[0]), fnum(w[1]), fnum(w[2])]));
        } else {
            // Up in the column that the cutter stands in (cut already) to the first pass.
            self._emit("retract", (start.0, start.1, heights[0]), None, None, None, None, None)?;
        }
        let mut points: Vec<Pt> = vec![(start.0, start.1)];
        points.extend(run.iter().map(|item| (item.point.0, item.point.1)));
        let mut previous = top;
        for (index, &height) in heights.iter().enumerate() {
            if index != 0 {
                let here = if index % 2 == 1 { *points.last().unwrap() } else { points[0] };
                self._emit("plunge", (here.0, here.1, height), self.slot_feed, None, None, None, None)?;
            }
            let steps: Vec<(String, Pt, Option<P3>, Option<String>)> = if index % 2 == 0 {
                run.iter().map(|item| (item.kind.clone(), (item.point.0, item.point.1), item.center, item.direction.clone())).collect()
            } else {
                // Back along the run: each move to the start of the one before, an arc the other way round.
                (0..run.len())
                    .rev()
                    .map(|i| {
                        let d = run[i].direction.clone().map(|d| match d.as_str() {
                            "cw" => "ccw".to_string(),
                            "ccw" => "cw".to_string(),
                            _ => d,
                        });
                        (run[i].kind.clone(), points[i], run[i].center, d)
                    })
                    .collect()
            };
            for (kind, target, centre, direction) in steps {
                self._emit(&kind, (target.0, target.1, height), self.slot_feed, centre.map(|c| (c.0, c.1, height)),
                           direction.as_deref(), Some(previous - height), Some(true))?;
            }
            previous = height;
        }
        if count % 2 == 0 {
            for item in &run {
                self._emit(&item.kind, (item.point.0, item.point.1, z), None, item.center.map(|c| (c.0, c.1, z)),
                           item.direction.as_deref(), None, Some(false))?;
            }
        }
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::Path.width @ 8256319ca7fe
    pub fn width(&mut self, ae: f64, slot: bool) -> ScResult<()> {
        if !self.rows {
            return Ok(());
        }
        self.slot = slot;
        let d = self.tool.diameter()?;
        if slot {
            self.slot_ae = pmax(self.slot_ae, pmin(ae, d));
        } else {
            self.step_ae = pmax(self.step_ae, pmin(ae, d));
        }
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::Path.chain @ 5679c6bbf063
    /// `chain(points, z, stay=stay, region=region, slots=slots)`.
    pub fn chain(&mut self, points: &[Pt], z: f64, stay: bool, region: Option<&Geom>, slots: Option<&[bool]>) -> ScResult<()> {
        if points.is_empty() {
            return Ok(());
        }
        let kind = self.slot;
        let first = points[0];
        // Full-width moves deeper than ``slot_step`` stay buffered in ``self._run`` until flushed, so the true current
        // cutter position is the tail of ``self._run`` rather than ``self.moves[-1]`` (d2o#2250).
        let local: Option<P3> = if let Some(last) = self._run.last() {
            Some(last.point)
        } else if let Some(m) = self.moves.last() {
            Some(self.local(get(m, "position")))
        } else {
            None
        };
        let link = match (local, region) {
            (Some(l), Some(r)) if stay && (l.2 - z).abs() <= EPS => r.covers(&rc(Geometry::line_string(&[(l.0, l.1), first])?))?,
            _ => false,
        };
        if link {
            // The link along the band wall to the next row cuts into the material ahead: a full-width move.
            if self.rows {
                self.slot = true;
                self.slot_ae = self.tool.diameter()?;
            }
            self.r#move("feed", (first.0, first.1, z), None, None, None)?;
            self.slot = kind;
        } else {
            if let Some(l) = local {
                self.r#move("retract", (l.0, l.1, self.safe), None, None, None)?;
            }
            self.r#move("rapid", (first.0, first.1, self.safe), None, None, None)?;
            self.r#move("plunge", (first.0, first.1, z), None, None, None)?;
        }
        let mut i = 0usize;
        while i + 1 < points.len() {
            let arc = if self.axis == 'z' { Path::_arc(points, i) } else { None };
            if let Some((last, centre, ccw)) = arc {
                if let Some(s) = slots {
                    let hi = last.min(s.len());
                    self.slot = i < hi && s[i..hi].iter().any(|x| *x);
                }
                self.r#move("arc", (points[last].0, points[last].1, z), None, Some((centre.0, centre.1, z)),
                            Some(if ccw { "ccw" } else { "cw" }))?;
                i = last;
            } else {
                if let Some(s) = slots {
                    self.slot = *s.get(i).ok_or_else(|| ScError::index_error("list index out of range"))?;
                }
                i += 1;
                self.r#move("feed", (points[i].0, points[i].1, z), None, None, None)?;
            }
        }
        self.slot = kind;
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::Path._arc @ 5eb5e00f4286
    /// Recover circular offsets, within the original chord bound; never turn a polygon corner into an arc.
    pub fn _arc(points: &[Pt], i: usize) -> Option<(usize, Pt, bool)> {
        if i + 3 >= points.len() {
            return None;
        }
        let (a, b, c) = (points[i], points[i + 1], points[i + 2]);
        let (bx, by) = (b.0 - a.0, b.1 - a.1);
        let (cx, cy) = (c.0 - a.0, c.1 - a.1);
        let det = 2.0 * (bx * cy - by * cx);
        if det.abs() < 1e-12 {
            return None;
        }
        let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
        let centre = (a.0 + (b2 * cy - c2 * by) / det, a.1 + (bx * c2 - cx * b2) / det);
        let radius = py_dist2(a, centre);
        if radius < CHORD_MM || radius > 1e6 {
            return None;
        }
        let ccw = det > 0.0;
        let mut previous = (a.1 - centre.1).atan2(a.0 - centre.0);
        let mut last = i;
        for j in (i + 1)..points.len() {
            let q = points[j];
            if (py_dist2(q, centre) - radius).abs() > CHORD_MM * 0.05 {
                break;
            }
            let angle = (q.1 - centre.1).atan2(q.0 - centre.0);
            let sweep = py_mod(if ccw { angle - previous } else { previous - angle }, 2.0 * std::f64::consts::PI).unwrap_or(f64::NAN);
            // A true circular offset has closely spaced chords. A rectangle on a circle does not.
            if sweep > std::f64::consts::PI / 2.0 || radius * (1.0 - (sweep / 2.0).cos()) > CHORD_MM * 1.05 {
                break;
            }
            previous = angle;
            last = j;
        }
        if last >= i + 3 {
            Some((last, centre, ccw))
        } else {
            None
        }
    }

    // py: backend/app/services/milling_math_program.py::Path.finish @ 178712e09eb6
    pub fn finish(&mut self) -> ScResult<Value> {
        self._flush()?;
        if let Some(m) = self.moves.last() {
            let end = get(m, "position").clone();
            self.r#move("retract", (pos_at(&end, ax(self.u)), pos_at(&end, ax(self.v)), self.safe), None, None, None)?;
        }
        let axis: Vec<Value> = ['x', 'y', 'z'].iter().map(|a| json!(if *a == self.axis { self.sign } else { 0 })).collect();
        let mut engagement: Option<JsonMap<String, Value>> = None;
        if let Some((e0, e1)) = self.engagement {
            if e0.f() > 0.0 && e1.f() > 0.0 {
                let mut e = JsonMap::new();
                e.insert("ae_mm".into(), e0.round4());
                e.insert("ap_mm".into(), e1.round4());
                let runs = self.slot_runs();
                if self.rows && !runs.is_empty() && self.step_ae > 0.0 {
                    // The stepover rows are the engagement of the path; the full-width moves are named with their width
                    // (PT-000482: the force of every row was the full-width force of the first one) and the depth of
                    // their own passes at their highest feed (the full-slot force).
                    e.insert("ae_mm".into(), fnum(py_round(self.step_ae, 4)));
                    let slot_ae = if self.slot_ae != 0.0 { PyN::F(self.slot_ae) } else { e0 };
                    e.insert("slot_ae_mm".into(), slot_ae.round4());
                    e.insert("slot_moves".into(), json!(runs));
                    if self.slot_load > 0.0 && self.slot_feed_max > 0.0 {
                        e.insert("slot_ap_mm".into(), fnum(py_round(self.slot_load / self.slot_feed_max, 4)));
                    }
                } else if self.rows && runs.is_empty() && self.step_ae > 0.0 {
                    e.insert("ae_mm".into(), fnum(py_round(self.step_ae, 4)));
                }
                engagement = Some(e);
            }
        }
        let mut metadata = JsonMap::new();
        metadata.insert("coordinate_system".into(), json!("part_mm"));
        metadata.insert("tool_axis".into(), Value::Array(axis));
        metadata.insert("engine".into(), json!(VERSION));
        if let Some(e) = engagement {
            metadata.insert("engagement".into(), Value::Object(e));
        }
        Ok(json!({
            "operation": self.operation,
            "face_selector": self.selector,
            "tool": self.tool.native()?,
            "toolpath_status": "ready",
            "toolpath": {
                "moves": Value::Array(self.moves.clone()),
                "feed_mm_min": fnum(self.tool.feed),
                "spindle_rpm": fnum(self.tool.rpm),
                "coolant": true,
                "metadata": Value::Object(metadata),
            },
        }))
    }

    // py: backend/app/services/milling_math_program.py::Path.slot_runs @ 7403a6aed5cf
    pub fn slot_runs(&self) -> Vec<[i64; 2]> {
        let mut runs: Vec<[i64; 2]> = vec![];
        for (index, slot) in self.move_slot.iter().enumerate() {
            if !*slot {
                continue;
            }
            let index = index as i64;
            if let Some(last) = runs.last_mut() {
                if last[1] == index {
                    last[1] = index + 1;
                    continue;
                }
            }
            runs.push([index, index + 1]);
        }
        runs
    }
}

/// `x` is truthy for an optional float.
fn num_truthy(x: Option<f64>) -> bool {
    matches!(x, Some(v) if v != 0.0)
}

/// A circular sweep: (centre, radius, counterclockwise start, positive angle).
pub type Circle = (Pt, f64, f64, f64);
/// `profile_cuts` row: (face, depth, cutter radius, centre lines, arcs).
pub type ProfileCut = (String, f64, f64, Vec<Geom>, Vec<Circle>);
/// The proof of `profile_clearance`: (cleared region, arcs with their cutter radius, the new radius).
pub type Clearance = (Geom, Vec<(f64, Circle)>, f64);

/// A `profile_bands` value: (u, v, region, bands).
#[derive(Clone, Debug)]
pub struct ProfileBand {
    pub u: char,
    pub v: char,
    pub region: Geom,
    pub bands: Vec<(f64, f64)>,
}

/// The tuple of `MathematicalProgram.state`.
#[derive(Clone, Debug)]
pub struct ProgramState {
    pub high: [f64; 3],
    pub low: [f64; 3],
    pub bands: IndexMap<(char, Vec<u8>), ProfileBand>,
    pub cuts: Vec<ProfileCut>,
    pub pilots: IndexMap<(String, String), (f64, f64, f64, f64, f64)>,
    pub active: Value,
    pub made: Vec<Value>,
}

/// The keyword arguments of `MathematicalProgram.tool`.
#[derive(Clone, Default)]
pub struct ToolArgs {
    pub wanted: Option<StrSet>,
    pub diameter: Option<f64>,
    pub maximum: Option<f64>,
    pub wall: f64,
    pub depth: f64,
    pub local: Option<ReachFn>,
    pub pocket: Option<(f64, bool)>,
    pub hole: Option<(f64, f64)>,
    pub ignore_op_tool: bool,
}

pub type LevelFrame = Rc<(Frame, PartFaces)>;

/// Maximum estimated ball-mill drop sample points permitted by `FastDropSurface` BVH.
pub const FAST_BALL_POINT_LIMIT: i64 = 2_500_000;

#[derive(Clone, Copy, Debug)]
struct Bvh2dNode {
    lo: [f64; 2],
    hi: [f64; 2],
    max_z: f64,
    a: u32,
    b: u32,
    is_leaf: bool,
}

/// Cache-friendly flat 2D+maxZ Bounding Volume Hierarchy for O(log N) branch-and-bound drop-cutter
/// evaluation with zero per-point heap allocations.
#[derive(Debug, Default)]
struct Bvh2d {
    nodes: Vec<Bvh2dNode>,
    indices: Vec<u32>,
}

impl Bvh2d {
    const LEAF_SIZE: usize = 8;

    fn build(items: &[(u32, [f64; 2], [f64; 2], f64)]) -> Self {
        if items.is_empty() {
            return Self::default();
        }
        let mut entries: Vec<(u32, [f64; 2], [f64; 2], f64, [f64; 2])> = items
            .iter()
            .map(|&(id, lo, hi, mz)| (id, lo, hi, mz, [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]))
            .collect();
        let mut nodes = Vec::with_capacity(entries.len() / 2 + 16);
        let mut indices = Vec::with_capacity(entries.len());
        fn build_rec(
            slice: &mut [(u32, [f64; 2], [f64; 2], f64, [f64; 2])],
            nodes: &mut Vec<Bvh2dNode>,
            indices: &mut Vec<u32>,
        ) -> u32 {
            let mut lo = [f64::INFINITY; 2];
            let mut hi = [f64::NEG_INFINITY; 2];
            let mut max_z = f64::NEG_INFINITY;
            for &(_, ilo, ihi, iz, _) in slice.iter() {
                if ilo[0] < lo[0] { lo[0] = ilo[0]; }
                if ilo[1] < lo[1] { lo[1] = ilo[1]; }
                if ihi[0] > hi[0] { hi[0] = ihi[0]; }
                if ihi[1] > hi[1] { hi[1] = ihi[1]; }
                if iz > max_z { max_z = iz; }
            }
            let node_idx = nodes.len() as u32;
            if slice.len() <= Bvh2d::LEAF_SIZE {
                let start = indices.len() as u32;
                for item in slice.iter() {
                    indices.push(item.0);
                }
                nodes.push(Bvh2dNode {
                    lo,
                    hi,
                    max_z,
                    a: start,
                    b: slice.len() as u32,
                    is_leaf: true,
                });
                return node_idx;
            }
            let axis = if (hi[0] - lo[0]) >= (hi[1] - lo[1]) { 0 } else { 1 };
            let mid = slice.len() / 2;
            slice.select_nth_unstable_by(mid, |a, b| {
                a.4[axis].partial_cmp(&b.4[axis]).unwrap_or(std::cmp::Ordering::Equal)
            });
            nodes.push(Bvh2dNode { lo, hi, max_z, a: 0, b: 0, is_leaf: false });
            let (left_slice, right_slice) = slice.split_at_mut(mid);
            let left = build_rec(left_slice, nodes, indices);
            let right = build_rec(right_slice, nodes, indices);
            nodes[node_idx as usize].a = left;
            nodes[node_idx as usize].b = right;
            node_idx
        }
        build_rec(&mut entries, &mut nodes, &mut indices);
        Self { nodes, indices }
    }
}

#[inline]
fn fast_box_d2(px: f64, py: f64, lo: [f64; 2], hi: [f64; 2]) -> f64 {
    let dx = (lo[0] - px).max(px - hi[0]).max(0.0);
    let dy = (lo[1] - py).max(py - hi[1]).max(0.0);
    dx * dx + dy * dy
}

/// Spatial BVH accelerator wrapping a `DropSurface` for fast O(log N) ball-mill drop-cutter paths.
pub struct FastDropSurface {
    surface: Rc<DropSurface>,
    point_bvh: Bvh2d,
    edge_bvh: Bvh2d,
    facet_bvh: Bvh2d,
}

// `FastDropSurface` only reads immutable `DropSurface` fields during Rayon parallel drop queries;
// `surface` is created on the calling thread and never mutated while borrowed by parallel queries.
struct FastDropRef<'a> {
    surface: &'a DropSurface,
    point_bvh: &'a Bvh2d,
    edge_bvh: &'a Bvh2d,
    facet_bvh: &'a Bvh2d,
}

impl FastDropSurface {
    pub fn new(surface: Rc<DropSurface>) -> Self {
        let point_items: Vec<(u32, [f64; 2], [f64; 2], f64)> = surface
            .points
            .iter()
            .enumerate()
            .map(|(i, p)| (i as u32, [p[0], p[1]], [p[0], p[1]], p[2]))
            .collect();
        let edge_items: Vec<(u32, [f64; 2], [f64; 2], f64)> = (0..surface.edges.len())
            .map(|e| (e as u32, surface.edge_lo[e], surface.edge_hi[e], surface.edge_top[e]))
            .collect();
        let facet_items: Vec<(u32, [f64; 2], [f64; 2], f64)> = surface
            .facets
            .iter()
            .map(|&t| (t as u32, surface.lo[t], surface.hi[t], surface.tri_top[t]))
            .collect();
        Self {
            surface,
            point_bvh: Bvh2d::build(&point_items),
            edge_bvh: Bvh2d::build(&edge_items),
            facet_bvh: Bvh2d::build(&facet_items),
        }
    }

    fn as_ref(&self) -> FastDropRef<'_> {
        FastDropRef {
            surface: &self.surface,
            point_bvh: &self.point_bvh,
            edge_bvh: &self.edge_bvh,
            facet_bvh: &self.facet_bvh,
        }
    }
}

impl<'a> FastDropRef<'a> {
    #[inline]
    fn drop_one(
        &self,
        px: f64,
        py: f64,
        radius: f64,
        r2: f64,
        r_pad2: f64,
        target: Option<&[bool]>,
        cm: Option<&[bool]>,
        em: Option<&[bool]>,
    ) -> (f64, f64) {
        const OWN_MM: f64 = crate::milling_ball_path::OWN_MM;
        let s = self.surface;
        let mut best = f64::NEG_INFINITY;
        let mut mine = f64::NEG_INFINITY;
        let mut stack = [0u32; 96];

        // 1. Vertices (corners) — max-Z-first traversal establishes a tight lower bound immediately.
        if !self.point_bvh.nodes.is_empty() {
            let mut sp = 1usize;
            stack[0] = 0;
            while sp > 0 {
                sp -= 1;
                let node = self.point_bvh.nodes[stack[sp] as usize];
                let d2 = fast_box_d2(px, py, node.lo, node.hi);
                if d2 > r_pad2 {
                    continue;
                }
                if node.max_z + (r_pad2 - d2).max(0.0).sqrt() <= best - OWN_MM {
                    continue;
                }
                if node.is_leaf {
                    let start = node.a as usize;
                    let end = start + node.b as usize;
                    for &idx in &self.point_bvh.indices[start..end] {
                        let ki = idx as usize;
                        let q = s.points[ki];
                        let dx = px - q[0];
                        let dy = py - q[1];
                        let pd2 = dx * dx + dy * dy;
                        if pd2 <= r2 {
                            let z = q[2] + (r2 - pd2).sqrt();
                            if z > best {
                                best = z;
                            }
                            if let Some(mask) = cm {
                                if mask[ki] && z > mine {
                                    mine = z;
                                }
                            }
                        }
                    }
                } else if sp + 2 <= stack.len() {
                    let l = node.a;
                    let r = node.b;
                    if self.point_bvh.nodes[l as usize].max_z >= self.point_bvh.nodes[r as usize].max_z {
                        stack[sp] = r;
                        stack[sp + 1] = l;
                    } else {
                        stack[sp] = l;
                        stack[sp + 1] = r;
                    }
                    sp += 2;
                }
            }
        }

        // 2. Edges
        if !self.edge_bvh.nodes.is_empty() {
            let mut sp = 1usize;
            stack[0] = 0;
            while sp > 0 {
                sp -= 1;
                let node = self.edge_bvh.nodes[stack[sp] as usize];
                let d2 = fast_box_d2(px, py, node.lo, node.hi);
                if d2 > r_pad2 {
                    continue;
                }
                if node.max_z + (r_pad2 - d2).max(0.0).sqrt() <= best - OWN_MM {
                    continue;
                }
                if node.is_leaf {
                    let start = node.a as usize;
                    let end = start + node.b as usize;
                    for &idx in &self.edge_bvh.indices[start..end] {
                        let e = idx as usize;
                        let ed2 = fast_box_d2(px, py, s.edge_lo[e], s.edge_hi[e]);
                        if ed2 > r2 {
                            continue;
                        }
                        if s.edge_top[e] + (r2 - ed2).max(0.0).sqrt() <= best - OWN_MM {
                            continue;
                        }
                        let p1 = s.edge_start[e];
                        let d = s.edge_dir[e];
                        let a2 = s.edge_flat[e];
                        let wu = px - p1[0];
                        let wv = py - p1[1];
                        let kv = wu * d[0] + wv * d[1];
                        let c0 = wu * wu + wv * wv - kv * kv - r2;
                        let kd = kv * d[2];
                        let disc = kd * kd - a2 * c0;
                        if disc >= 0.0 {
                            let sv = (kd + disc.sqrt()) / a2;
                            let along = kv + sv * d[2];
                            if along >= -1e-9 && along <= s.edge_len[e] + 1e-9 {
                                let z = p1[2] + sv;
                                if z > best {
                                    best = z;
                                }
                                if let Some(mask) = em {
                                    if mask[e] && z > mine {
                                        mine = z;
                                    }
                                }
                            }
                        }
                    }
                } else if sp + 2 <= stack.len() {
                    let l = node.a;
                    let r = node.b;
                    if self.edge_bvh.nodes[l as usize].max_z >= self.edge_bvh.nodes[r as usize].max_z {
                        stack[sp] = r;
                        stack[sp + 1] = l;
                    } else {
                        stack[sp] = l;
                        stack[sp + 1] = r;
                    }
                    sp += 2;
                }
            }
        }

        // 3. Facets
        if !self.facet_bvh.nodes.is_empty() {
            let mut sp = 1usize;
            stack[0] = 0;
            while sp > 0 {
                sp -= 1;
                let node = self.facet_bvh.nodes[stack[sp] as usize];
                let d2 = fast_box_d2(px, py, node.lo, node.hi);
                if d2 > r_pad2 {
                    continue;
                }
                if node.max_z + (r_pad2 - d2).max(0.0).sqrt() <= best - OWN_MM {
                    continue;
                }
                if node.is_leaf {
                    let start = node.a as usize;
                    let end = start + node.b as usize;
                    for &idx in &self.facet_bvh.indices[start..end] {
                        let t = idx as usize;
                        let margin = radius * s.slope[t] + 1e-9;
                        let fd2 = fast_box_d2(px, py, s.lo[t], s.hi[t]);
                        if fd2 > margin * margin {
                            continue;
                        }
                        if s.tri_top[t] + (r2 - fd2).max(0.0).sqrt() <= best - OWN_MM {
                            continue;
                        }
                        let n = s.normal[t];
                        let corner = s.tri[t][0];
                        let qu = px - radius * n[0] - corner[0];
                        let qv = py - radius * n[1] - corner[1];
                        let inv = s.inverse[t];
                        let sv = inv[0][0] * qu + inv[0][1] * qv;
                        let wv = inv[1][0] * qu + inv[1][1] * qv;
                        if sv >= -1e-9 && wv >= -1e-9 && sv + wv <= 1.0 + 1e-9 {
                            let zc = (s.plane[t] + radius - n[0] * px - n[1] * py) / n[2];
                            if zc > best {
                                best = zc;
                            }
                            if let Some(mask) = target {
                                if mask[t] && zc > mine {
                                    mine = zc;
                                }
                            }
                        }
                    }
                } else if sp + 2 <= stack.len() {
                    let l = node.a;
                    let r = node.b;
                    if self.facet_bvh.nodes[l as usize].max_z >= self.facet_bvh.nodes[r as usize].max_z {
                        stack[sp] = r;
                        stack[sp + 1] = l;
                    } else {
                        stack[sp] = l;
                        stack[sp + 1] = r;
                    }
                    sp += 2;
                }
            }
        }
        (best, mine)
    }

    fn drop_slice(
        &self,
        points: &[[f64; 2]],
        radius: f64,
        target: Option<&[bool]>,
        cm: Option<&[bool]>,
        em: Option<&[bool]>,
    ) -> (Vec<f64>, Vec<f64>) {
        let r2 = radius * radius;
        let r_pad = radius + 1e-6;
        let r_pad2 = r_pad * r_pad;
        let mut heights = Vec::with_capacity(points.len());
        let mut own = Vec::with_capacity(points.len());
        for p in points {
            let (b, m) = self.drop_one(p[0], p[1], radius, r2, r_pad2, target, cm, em);
            heights.push(b);
            own.push(m);
        }
        (heights, own)
    }

    fn refined(
        &self,
        mut points: Vec<[f64; 2]>,
        radius: f64,
        target: Option<&[bool]>,
        cm: Option<&[bool]>,
        em: Option<&[bool]>,
        mut heights: Vec<f64>,
        mut own: Vec<f64>,
    ) -> (Vec<[f64; 2]>, Vec<f64>, Vec<f64>) {
        let refine_mm = crate::milling_ball_path::REFINE_MM;
        let leave_mm = crate::milling_ball_path::LEAVE_MM;
        let refine_levels = crate::milling_ball_path::REFINE_LEVELS;
        let mut fresh = vec![true; points.len().saturating_sub(1)];
        for _ in 0..refine_levels {
            if points.len() < 2 || !fresh.iter().any(|x| *x) {
                break;
            }
            let todo: Vec<usize> = (0..fresh.len()).filter(|i| fresh[*i]).collect();
            let middle: Vec<[f64; 2]> = todo
                .iter()
                .map(|i| [(points[*i][0] + points[i + 1][0]) * 0.5, (points[*i][1] + points[i + 1][1]) * 0.5])
                .collect();
            let (found, mine) = self.drop_slice(&middle, radius, target, cm, em);
            let mut split = Vec::with_capacity(todo.len());
            for (k, &i) in todo.iter().enumerate() {
                let chord = (heights[i] + heights[i + 1]) * 0.5;
                let finite = found[k].is_finite() && chord.is_finite();
                let gap = if finite { found[k] - chord } else { 0.0 };
                let mut s = finite && (gap > refine_mm || gap < -leave_mm);
                s = s || (heights[i].is_finite() != heights[i + 1].is_finite());
                let dx = points[i + 1][0] - points[i][0];
                let dy = points[i + 1][1] - points[i][1];
                s = s && (dx * dx + dy * dy).sqrt() > 1e-3;
                split.push(s);
            }
            if !split.iter().any(|x| *x) {
                break;
            }
            let at: Vec<usize> = todo.iter().zip(&split).filter(|(_, s)| **s).map(|(i, _)| i + 1).collect();
            let values: Vec<usize> = (0..todo.len()).filter(|k| split[*k]).collect();
            let cap = points.len() + at.len();
            let mut new_points = Vec::with_capacity(cap);
            let mut new_heights = Vec::with_capacity(cap);
            let mut new_own = Vec::with_capacity(cap);
            let mut next = 0usize;
            for index in 0..points.len() {
                if next < at.len() && at[next] == index {
                    let k = values[next];
                    new_points.push(middle[k]);
                    new_heights.push(found[k]);
                    new_own.push(mine[k]);
                    next += 1;
                }
                new_points.push(points[index]);
                new_heights.push(heights[index]);
                new_own.push(own[index]);
            }
            points = new_points;
            heights = new_heights;
            own = new_own;
            let mut marks = vec![false; points.len() - 1];
            for (n, a) in at.iter().enumerate() {
                let new = a + n;
                marks[new - 1] = true;
                marks[new] = true;
            }
            fresh = marks;
        }
        (points, heights, own)
    }
}

fn fast_row_lines_scanline(region: &Geom, along: usize, step: f64) -> ScResult<Vec<Vec<Vec<[f64; 2]>>>> {
    if region.is_empty()? {
        return Ok(vec![]);
    }
    let (x0, y0, x1, y1) = region.bounds()?;
    let (low, high) = if along == 0 { (y0, y1) } else { (x0, x1) };
    let (first, last) = if along == 0 { (x0 - 1.0, x1 + 1.0) } else { (y0 - 1.0, y1 + 1.0) };
    let count = 1i64.max(((high - low) / step - 1e-9).ceil() as i64);
    let polys = polygons(region)?;
    let mut poly_rings: Vec<Vec<Vec<Pt>>> = Vec::with_capacity(polys.len());
    for p in &polys {
        let mut prings = Vec::new();
        let map_ring = |coords: Vec<Pt>| -> Vec<Pt> {
            if along == 0 {
                coords
            } else {
                coords.into_iter().map(|(x, y)| (y, x)).collect()
            }
        };
        prings.push(map_ring(p.exterior_coords()?));
        for hole in p.interiors_coords()? {
            prings.push(map_ring(hole));
        }
        poly_rings.push(prings);
    }
    let mut out = Vec::with_capacity((count + 1) as usize);
    for index in 0..=count {
        let at = low + (high - low) * index as f64 / count as f64;
        if let Some(ivs) = scanline_x_intervals(&poly_rings, at) {
            let mut pieces: Vec<Vec<[f64; 2]>> = Vec::with_capacity(ivs.len());
            for (a, b) in ivs {
                if b - a <= 1e-6 {
                    continue;
                }
                if along == 0 {
                    pieces.push(vec![[a, at], [b, at]]);
                } else {
                    pieces.push(vec![[at, a], [at, b]]);
                }
            }
            out.push(pieces);
        } else {
            let line = Geometry::line_string(&if along == 0 { [(first, at), (last, at)] } else { [(at, first), (at, last)] })?;
            let found = region.intersection(&line)?;
            let mut pieces: Vec<Vec<[f64; 2]>> = Vec::new();
            for piece in crate::milling_surface_finish::parts_of(&found)? {
                if piece.geom_type() != "LineString" || piece.length()? <= 1e-6 {
                    continue;
                }
                let mut coords: Vec<[f64; 2]> = piece.coords()?.into_iter().map(|(x, y)| [x, y]).collect();
                if coords[coords.len() - 1][along] < coords[0][along] {
                    coords.reverse();
                }
                pieces.push(coords);
            }
            pieces.sort_by(|a, b| cmp_f(a[0][along], b[0][along]));
            out.push(pieces);
        }
    }
    Ok(out)
}

fn fast_ball_surface_rows(
    fast: &FastDropSurface,
    region: &Geom,
    along: i64,
    step: f64,
    radius: f64,
    target: &[bool],
) -> ScResult<Vec<Vec<[f64; 3]>>> {
    let rows = fast_row_lines_scanline(region, along as usize, step)?;
    if rows.is_empty() {
        return Ok(Vec::new());
    }
    let (corner_mask, edge_mask) = fast.surface.target_masks_arc(target);
    let cm = corner_mask.as_slice();
    let em = edge_mask.as_slice();
    let fref = fast.as_ref();
    let sample_mm = crate::milling_ball_path::SAMPLE_MM;
    let own_mm = crate::milling_ball_path::OWN_MM;
    let eval_row = |(index, row): (usize, &Vec<Vec<[f64; 2]>>)| -> Vec<Vec<[f64; 3]>> {
        let mut found: Vec<Vec<[f64; 3]>> = Vec::new();
        for line in row {
            let points = crate::milling_ball_path::sampled(line, sample_mm);
            let (heights, own) = fref.drop_slice(&points, radius, Some(target), Some(cm), Some(em));
            let (points, heights, own) = fref.refined(points, radius, Some(target), Some(cm), Some(em), heights, own);
            let mine: Vec<bool> = own.iter().zip(&heights).map(|(o, h)| o.is_finite() && *o >= h - own_mm).collect();
            for (first, end) in crate::milling_ball_path::runs(&mine) {
                if end - first < 2 {
                    continue;
                }
                found.push((first..end).map(|i| [points[i][0], points[i][1], heights[i]]).collect());
            }
        }
        if index % 2 == 1 {
            found = found
                .into_iter()
                .rev()
                .map(|mut piece| {
                    piece.reverse();
                    piece
                })
                .collect();
        }
        found
    };
    #[cfg(not(target_arch = "wasm32"))]
    let per_row: Vec<Vec<Vec<[f64; 3]>>> = if rows.len() >= 4 {
        rows.par_iter().enumerate().map(eval_row).collect()
    } else {
        rows.iter().enumerate().map(eval_row).collect()
    };
    #[cfg(target_arch = "wasm32")]
    let per_row: Vec<Vec<Vec<[f64; 3]>>> = rows.iter().enumerate().map(eval_row).collect();
    let mut pieces = Vec::new();
    for found in per_row {
        pieces.extend(found);
    }
    Ok(pieces)
}

fn fast_ball_link_points(
    fast: &FastDropSurface,
    a: [f64; 3],
    b: [f64; 3],
    radius: f64,
) -> Option<Vec<[f64; 3]>> {
    let fref = fast.as_ref();
    let points = crate::milling_ball_path::sampled(&[[a[0], a[1]], [b[0], b[1]]], crate::milling_ball_path::SAMPLE_MM);
    let (heights, own) = fref.drop_slice(&points, radius, None, None, None);
    if !heights.iter().all(|h| h.is_finite()) {
        return None;
    }
    let (points, heights, _) = fref.refined(points, radius, None, None, None, heights, own);
    if !heights.iter().all(|h| h.is_finite()) {
        return None;
    }
    let n = points.len();
    if n < 2 {
        return Some(vec![]);
    }
    Some((1..n - 1).map(|i| [points[i][0], points[i][1], heights[i]]).collect())
}

/// Cached 2D raster decomposition of a polygon region so repeated Z-levels in `rough_levels` /
/// `pocket` do not recompute horizontal intersections, row_pieces, buffer-difference, or `covers`.
struct CachedRasterRow {
    points: Vec<Pt>,
    width_updates: Vec<(f64, bool)>,
    slots: Option<Vec<bool>>,
    link_from_prev: bool,
}

struct CachedRaster {
    _keep_region: Geom,
    rows: Vec<CachedRasterRow>,
    ring_width: Option<(f64, bool)>,
    rings: Vec<(Vec<Pt>, bool)>,
}

/// Exact horizontal scanline X-intervals for a Polygon / MultiPolygon extracted into rings.
/// Returns `None` if `y` is within `1e-9` of any vertex or horizontal edge (caller falls back to
/// exact `region.intersection(&line)` for that single boundary row).
fn scanline_x_intervals(poly_rings: &[Vec<Vec<Pt>>], y: f64) -> Option<Vec<(f64, f64)>> {
    let mut all_intervals: Vec<(f64, f64)> = Vec::new();
    for rings in poly_rings {
        let mut xs: Vec<f64> = Vec::new();
        for ring in rings {
            for w in ring.windows(2) {
                let (a, b) = (w[0], w[1]);
                if (a.1 - y).abs() <= 1e-9 || (b.1 - y).abs() <= 1e-9 {
                    return None;
                }
                if (a.1 < y && b.1 > y) || (b.1 < y && a.1 > y) {
                    let t = (y - a.1) / (b.1 - a.1);
                    xs.push(a.0 + t * (b.0 - a.0));
                }
            }
        }
        if xs.len() % 2 != 0 {
            return None;
        }
        xs.sort_by(|a, b| cmp_f(*a, *b));
        for pair in xs.chunks_exact(2) {
            if pair[1] - pair[0] > EPS {
                all_intervals.push((pair[0], pair[1]));
            }
        }
    }
    if all_intervals.len() > 1 {
        all_intervals.sort_by(|a, b| cmp_f(a.0, b.0).then(cmp_f(a.1, b.1)));
        let mut merged: Vec<(f64, f64)> = Vec::with_capacity(all_intervals.len());
        for (x0, x1) in all_intervals {
            match merged.last_mut() {
                Some(last) if x0 <= last.1 + 1e-9 => last.1 = pmax(last.1, x1),
                _ => merged.push((x0, x1)),
            }
        }
        all_intervals = merged;
    }
    Some(all_intervals)
}

/// Exact 1D equivalent of `MathematicalProgram::_row_pieces` for horizontal raster segments
/// clipped against the previous row's sorted X-intervals (`y - spacing`).
fn row_pieces_1d(points: &[Pt], prev_intervals: &[(f64, f64)], spacing: f64) -> (Vec<Pt>, Vec<bool>) {
    let n = points.len().saturating_sub(1);
    if spacing <= EPS || points.len() < 2 {
        return (points.to_vec(), vec![false; n]);
    }
    let first = points[0];
    let mut out = vec![first];
    let mut kinds = Vec::new();
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let length = (dx * dx + dy * dy).sqrt();
        if length <= EPS {
            continue;
        }
        // Horizontal segment: map overlapping X-intervals of prev_row to parameter s in [0, length].
        let seg_lo = pmin(a.0, b.0);
        let seg_hi = pmax(a.0, b.0);
        let forward = b.0 >= a.0;
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for &(px0, px1) in prev_intervals {
            if px1 <= seg_lo + 1e-9 {
                continue;
            }
            if px0 >= seg_hi - 1e-9 {
                break;
            }
            let ov0 = pmax(seg_lo, px0);
            let ov1 = pmin(seg_hi, px1);
            if ov1 - ov0 > 1e-6 {
                let (s0, s1) = if forward {
                    (ov0 - a.0, ov1 - a.0)
                } else {
                    (a.0 - ov1, a.0 - ov0)
                };
                spans.push((s0.clamp(0.0, length), s1.clamp(0.0, length)));
            }
        }
        spans.sort_by(|x, y| cmp_f(x.0, y.0).then(cmp_f(x.1, y.1)));
        let mut cuts: Vec<(f64, f64, bool)> = Vec::new();
        let mut at = 0.0;
        for (start, end) in spans {
            if start > at + 1e-6 {
                cuts.push((at, start, true));
            }
            cuts.push((pmax(start, at), end, false));
            at = pmax(at, end);
        }
        if at < length - 1e-6 {
            cuts.push((at, length, true));
        }
        for (start, end, slot) in cuts {
            if end - start <= 1e-6 {
                continue;
            }
            let share = end / length;
            out.push((a.0 + share * dx, a.1 + share * dy));
            kinds.push(slot);
        }
    }
    if out.len() != kinds.len() + 1 {
        return (points.to_vec(), vec![true; n]);
    }
    (out, kinds)
}

pub struct MathematicalProgram {
    pub plan: Value,
    pub part: Value,
    pub snapshot: Value,
    pub cutters: Vec<Value>,
    pub machine: Value,
    pub cutting: Value,
    pub low: [f64; 3],
    pub high: [f64; 3],
    pub raw_low: [f64; 3],
    pub raw_high: [f64; 3],
    pub records: IndexMap<String, Value>,
    pub by_cutter: IndexMap<String, StrSet>,
    pub centre: Value,
    pub active: Value,
    pub profile_bands: IndexMap<(char, Vec<u8>), ProfileBand>,
    pub profile_cuts: Vec<ProfileCut>,
    pub pilot_holes: IndexMap<(String, String), (f64, f64, f64, f64, f64)>,
    pub lighter: Value,
    pub made: Vec<Value>,
    pub _ledger: Option<(Vec<i64>, Rc<RefCell<Ledger>>)>,
    pub _level: Option<LevelFrame>,
    pub part_mesh: Option<PartMeshFn>,
    pub _drop_surfaces: HashMap<String, Rc<DropSurface>>,
    _fast_drop_surfaces: HashMap<String, Rc<FastDropSurface>>,
    _raster_cache: RefCell<HashMap<(usize, u64, bool, bool, Option<u64>, u64), Rc<CachedRaster>>>,
    pub excluded: StrSet,
    pub _ball_work: Option<i64>,
}

fn op_type(op: &Value) -> &str {
    match get(op, "operation_type") {
        Value::String(s) => s.as_str(),
        _ => "",
    }
}

fn op_params(op: &Value) -> &Value {
    get(op, "params")
}

/// `op.params or {}`.
fn params_or_empty(op: &Value) -> Value {
    let p = get(op, "params");
    if truthy(p) {
        p.clone()
    } else {
        json!({})
    }
}

/// `dataclasses.replace(op, params=params)`.
fn with_params(op: &Value, params: Value) -> Value {
    let mut out = op.clone();
    set_key(&mut out, "params", params);
    out
}

fn sorted_desc_unique(values: Vec<f64>) -> Vec<f64> {
    let mut out: Vec<f64> = vec![];
    for v in values {
        if !out.iter().any(|x| *x == v) {
            out.push(v);
        }
    }
    out.sort_by(|a, b| cmp_f(*b, *a));
    out
}

fn row_diameter(row: &Value) -> ScResult<f64> {
    float_or0(get(row, "diameter_mm"))
}

/// `material in row.get("material_keys", [])`.
fn material_listed(row: &Value, material: &Value) -> ScResult<bool> {
    match get_or(row, "material_keys", json!([])) {
        Value::Array(a) => Ok(a.iter().any(|x| py_eq(x, material))),
        Value::Object(m) => Ok(matches!(material, Value::String(s) if m.contains_key(s))),
        Value::String(s) => match material {
            Value::String(t) => Ok(s.contains(t.as_str())),
            _ => Err(ScError::type_error("'in <string>' requires string as left operand")),
        },
        _ => Err(ScError::type_error("argument of type is not iterable")),
    }
}

impl MathematicalProgram {
    /// `MathematicalProgram.__new__(MathematicalProgram)` with only `cutting` and `machine` set (no `__init__`), as
    /// `milling_soft_jaws._moves` makes it. The other attributes do not exist in Python: here they are empty.
    pub fn bare(cutting: &Value, machine: &Value) -> Self {
        MathematicalProgram {
            plan: Value::Null,
            part: Value::Null,
            snapshot: Value::Null,
            cutters: vec![],
            machine: machine.clone(),
            cutting: cutting.clone(),
            low: [0.0; 3],
            high: [0.0; 3],
            raw_low: [0.0; 3],
            raw_high: [0.0; 3],
            records: IndexMap::new(),
            by_cutter: IndexMap::new(),
            centre: Value::Null,
            active: Value::Null,
            profile_bands: IndexMap::new(),
            profile_cuts: vec![],
            pilot_holes: IndexMap::new(),
            lighter: Value::Null,
            made: vec![],
            _ledger: None,
            _level: None,
            part_mesh: None,
            _drop_surfaces: HashMap::new(),
            _fast_drop_surfaces: HashMap::new(),
            _raster_cache: RefCell::new(HashMap::new()),
            excluded: StrSet::new(),
            _ball_work: None,
        }
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.__init__ @ dcdd59eaf2f6
    pub fn __init__(plan: &Value, part: Value, snapshot: &Value, cutters: &[Value], machine: &Value, cutting: &Value) -> ScResult<Self> {
        let snapshot = if truthy(snapshot) { snapshot.clone() } else { json!({}) };
        let dims = get(plan, "stock");
        let mut sizes = [py_float(key(dims, "length")?)?, py_float(key(dims, "width")?)?, py_float(key(dims, "height")?)?];
        let axis_value = get(dims, "axis");
        let along_text = sc_py::py_lower(sc_py::py_lstrip(&if truthy(axis_value) { py_str(axis_value) } else { "x".into() }, Some("+-")));
        if !"xyz".contains(along_text.as_str()) || along_text.chars().count() != 1 {
            return Err(ScError::value_error("The milling stock has no supported axis."));
        }
        let along = along_text.chars().next().unwrap();
        let round_bar = matches!(get(dims, "stock_form"), Value::String(s) if s == "round_bar");
        if round_bar && along != 'x' {
            sizes.swap(0, ax(along));
        }
        let datums = get(dims, "datums");
        let dz = float_or0(get(if truthy(datums) { datums } else { &NONE }, "stock_center_offset_mm"))?;
        let mut low = [0.0; 3];
        let mut high = [0.0; 3];
        for (i, a) in ['x', 'y', 'z'].iter().enumerate() {
            let shift = if *a == 'z' { dz } else { 0.0 };
            low[i] = -sizes[i] / 2.0 + shift;
            high[i] = sizes[i] / 2.0 + shift;
        }
        if round_bar {
            let turning = as_list(get(plan, "operations")).iter().find(|o| op_type(o) == "turn_finish_profile");
            let stations = match turning {
                Some(t) => {
                    let s = get(op_params(t), "profile_points");
                    if truthy(s) { as_list(s).to_vec() } else { vec![] }
                }
                None => vec![],
            };
            if stations.is_empty() {
                return Err(ScError::value_error("The milling plan needs the finished turning profile of its round stock."));
            }
            let mut axial = vec![];
            for p in &stations {
                axial.push(number(key(p, "x")?, "turning station", false)?);
            }
            let mut radius: Option<f64> = None;
            for p in &stations {
                let r = number(key(p, "radius")?, "turning radius", true)?;
                radius = Some(match radius {
                    None => r,
                    Some(c) => pmax(c, r),
                });
            }
            let radius = radius.unwrap();
            low[ax(along)] = pmin_iter(axial.iter().copied()).unwrap();
            high[ax(along)] = pmax_iter(axial.iter().copied()).unwrap();
            for a in ['x', 'y', 'z'] {
                if a != along {
                    low[ax(a)] = -radius;
                    high[ax(a)] = radius;
                }
            }
        }
        let mut records: IndexMap<String, Value> = IndexMap::new();
        let tools = get(&snapshot, "tools");
        for r in as_list(if truthy(tools) { tools } else { &NONE }) {
            records.insert(py_str(key(r, "assembly_id")?), r.clone());
        }
        // The plan names an owned cutter by its store item (``milling_plan_match.tool_keys``): every scope assembly of
        // that cutter (a kept shop assembly or a job build) may cut its step.
        let mut by_cutter: IndexMap<String, StrSet> = IndexMap::new();
        for (k, row) in &records {
            if truthy(get(row, "cutter_tool_item_id")) {
                by_cutter.entry(py_str(get(row, "cutter_tool_item_id"))).or_default().insert(k.clone());
            }
        }
        let envelope = get(plan, "finished_envelope");
        let centre = get(if truthy(envelope) { envelope } else { &NONE }, "center_mm");
        let centre = if truthy(centre) { centre.clone() } else { json!({}) };
        Ok(MathematicalProgram {
            plan: plan.clone(),
            part,
            snapshot,
            cutters: cutters.to_vec(),
            machine: machine.clone(),
            cutting: cutting.clone(),
            low,
            high,
            raw_low: low,
            raw_high: high,
            records,
            by_cutter,
            centre,
            active: Value::Null,
            profile_bands: IndexMap::new(),
            profile_cuts: vec![],
            pilot_holes: IndexMap::new(),
            lighter: Value::Null,
            made: vec![],
            _ledger: None,
            _level: None,
            part_mesh: None,
            _drop_surfaces: HashMap::new(),
            _fast_drop_surfaces: HashMap::new(),
            _raster_cache: RefCell::new(HashMap::new()),
            excluded: StrSet::new(),
            _ball_work: None,
        })
    }

    /// `float(self.centre.get(key) or 0)`.
    fn centre_of_axis(&self, a: char) -> ScResult<f64> {
        float_or0(get(&self.centre, &a.to_string()))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.state @ 166d4115b697
    pub fn state(&self) -> ProgramState {
        ProgramState {
            high: self.high,
            low: self.low,
            bands: self.profile_bands.clone(),
            cuts: self.profile_cuts.clone(),
            pilots: self.pilot_holes.clone(),
            active: self.active.clone(),
            made: self.made.clone(),
        }
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.restore @ 1e4424e4b465
    pub fn restore(&mut self, state: &ProgramState) {
        self.high = state.high;
        self.low = state.low;
        self.profile_bands = state.bands.clone();
        self.profile_cuts = state.cuts.clone();
        self.pilot_holes = state.pilots.clone();
        self.active = state.active.clone();
        self.made = state.made.clone();
    }

    /// `restore` of a state that the caller does not use again: the values move, with no copy.
    pub fn restore_owned(&mut self, state: ProgramState) {
        self.high = state.high;
        self.low = state.low;
        self.profile_bands = state.bands;
        self.profile_cuts = state.cuts;
        self.pilot_holes = state.pilots;
        self.active = state.active;
        self.made = state.made;
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.level_frame @ f4f232d067e3
    pub fn level_frame(&mut self) -> ScResult<LevelFrame> {
        if self._level.is_none() {
            let stock = get(&self.plan, "stock").clone();
            let envelope = get(&self.plan, "finished_envelope").clone();
            self._level = Some(Rc::new(ext_level_faces(&self.part, &stock, &envelope)?));
        }
        Ok(self._level.clone().unwrap())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.remember_made @ e9733d194724
    pub fn remember_made(&mut self, op: &Value, natives: Option<&[Value]>) {
        let tool = natives
            .unwrap_or(&[])
            .iter()
            .find(|native| truthy(get(native, "tool")))
            .map(|native| get(native, "tool").clone());
        let params = op_params(op);
        let mut row = JsonMap::new();
        row.insert("id".into(), get(op, "id").clone());
        row.insert("serial".into(), json!(MADE_SERIAL.fetch_add(1, Ordering::Relaxed)));
        row.insert("operation_type".into(), get(op, "operation_type").clone());
        row.insert("params".into(), if truthy(params) { params.clone() } else { json!({}) });
        row.insert("status".into(), json!("ready"));
        row.insert("native_operations".into(), match tool {
            Some(t) => json!([{"tool": t}]),
            None => json!([]),
        });
        self.made.push(Value::Object(row));
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.material_ledger @ ee306f5f1018
    pub fn material_ledger(&mut self) -> ScResult<Option<Rc<RefCell<Ledger>>>> {
        let level = self.level_frame()?;
        let (frame, faces) = (&level.0, &level.1);
        let ids: Vec<i64> = self.made.iter().map(|row| get(row, "serial").as_i64().unwrap_or(-1)).collect();
        let cached = self._ledger.clone();
        let attempt = (|| -> ScResult<Rc<RefCell<Ledger>>> {
            let (taken_len, ledger) = match &cached {
                Some((taken, ledger)) if taken.len() <= ids.len() && taken[..] == ids[..taken.len()] => (taken.len(), ledger.clone()),
                _ => {
                    let ledger = Rc::new(RefCell::new(ext_ledger_new(frame)?));
                    let rows: Vec<Value> = as_list(get(&self.plan, "operations"))
                        .iter()
                        .map(|op| json!({"operation_type": get(op, "operation_type").clone(), "params": params_or_empty(op)}))
                        .collect();
                    for prism in ext_turning_prisms(&rows, faces, frame)? {
                        ext_ledger_take(&mut ledger.borrow_mut(), &prism)?;
                    }
                    (0, ledger)
                }
            };
            for row in &self.made[taken_len..] {
                let cut = ext_step_regions(row, faces, frame, &ledger.borrow())?;
                for prism in cut {
                    ext_ledger_take(&mut ledger.borrow_mut(), &prism)?;
                }
            }
            Ok(ledger)
        })();
        match attempt {
            Ok(ledger) => {
                self._ledger = Some((ids, ledger.clone()));
                Ok(Some(ledger))
            }
            Err(_) => {
                // no ledger: the whole bands are cut, as before
                self._ledger = None;
                Ok(None)
            }
        }
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.lightened @ 5aea26383954
    // py-suspect-ok: the body is `lightened_n`
    pub fn lightened(&self, step: f64, stepover: Option<f64>) -> ScResult<(f64, Option<f64>)> {
        let (step, stepover) = self.lightened_n(PyN::F(step), stepover)?;
        Ok((step.f(), stepover))
    }

    /// `lightened` with a step that may be a Python int (the facing pass of `min(depth, 2)`).
    fn lightened_n(&self, step: PyN, stepover: Option<f64>) -> ScResult<(PyN, Option<f64>)> {
        let lighter = if truthy(&self.lighter) { self.lighter.clone() } else { json!({}) };
        let mut step = step;
        let mut stepover = stepover;
        if truthy(get(&lighter, "ap")) {
            step = step.min(PyN::F(py_float(key(&lighter, "ap")?)?));
        }
        if let Some(s) = stepover {
            if truthy(get(&lighter, "ae")) {
                stepover = Some(pmin(s, py_float(key(&lighter, "ae")?)?));
            }
        }
        Ok((step, stepover))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.profile_clearance @ 254c4e44fa89
    pub fn profile_clearance(&self, selector: &str, floor: f64, radius: f64) -> ScResult<Clearance> {
        let mut regions = vec![];
        let mut arcs = vec![];
        for (face, depth, previous_radius, lines, circles) in &self.profile_cuts {
            if face != selector || *depth > floor + EPS || *previous_radius < radius {
                continue;
            }
            let delta = previous_radius - radius;
            if !lines.is_empty() {
                if delta > 0.0 {
                    // Merge contiguous segments into a MultiLineString and buffer ONCE instead of
                    // buffering thousands of individual 2-point segments + unary_union.
                    let mut all_coords: Vec<Vec<Pt>> = Vec::with_capacity(lines.len());
                    for line in lines {
                        let c = line.coords()?;
                        if c.len() >= 2 {
                            all_coords.push(c);
                        }
                    }
                    if !all_coords.is_empty() {
                        let multi = Geometry::multi_line_string(&all_coords)?;
                        regions.push(rc(multi.buffer(delta, (32) as i32, Cap::Round, Join::Round, 5.0)?));
                    }
                } else {
                    for line in lines {
                        regions.push(line.clone());
                    }
                }
            }
            arcs.extend(circles.iter().map(|c| (*previous_radius, *c)));
        }
        Ok((geo::unary_union(&regions)?, arcs, radius))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.arc_span @ ee3c34ce1dcf
    pub fn arc_span(start: Pt, end: Pt, centre: Pt, ccw: bool) -> Circle {
        let a = (start.1 - centre.1).atan2(start.0 - centre.0);
        let b = (end.1 - centre.1).atan2(end.0 - centre.0);
        let tau = std::f64::consts::TAU;
        let angle = py_mod(if ccw { b - a } else { a - b }, tau).unwrap_or(f64::NAN);
        (centre, py_dist2(start, centre), if ccw { a } else { b }, if angle != 0.0 { angle } else { tau })
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.span_contains @ c6727f9780f2
    pub fn span_contains(circle: &Circle, start: f64, angle: f64) -> bool {
        let (_, radius, a, sweep) = *circle;
        let tau = std::f64::consts::TAU;
        let tolerance = EPS / pmax(radius, 1.0);
        let mut offset_angle = py_mod(start - a, tau).unwrap_or(f64::NAN);
        if tau - offset_angle <= tolerance {
            offset_angle = 0.0;
        }
        sweep >= tau - tolerance || offset_angle + angle <= sweep + tolerance
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.arc_cleared @ 7e9dbbef6bb1
    pub fn arc_cleared(circle: &Circle, arcs: &[(f64, Circle)], radius: f64) -> bool {
        let (centre, r, start, angle) = *circle;
        arcs.iter().any(|(previous, old)| {
            py_dist2(centre, old.0) + (r - old.1).abs() + radius <= previous + EPS && Self::span_contains(old, start, angle)
        })
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.entry_cleared @ 097879128178
    pub fn entry_cleared(point: Pt, clearance: &Geom, arcs: &[(f64, Circle)], radius: f64) -> ScResult<bool> {
        if !clearance.is_empty()? && clearance.distance(&rc(Geometry::point(point.0, point.1)?))? <= EPS {
            return Ok(true);
        }
        Ok(arcs.iter().any(|(previous, old)| {
            (py_dist2(point, old.0) - old.1).abs() + radius <= previous + EPS
                && Self::span_contains(old, (point.1 - old.0 .1).atan2(point.0 - old.0 .0), 0.0)
        }))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.remember_profile @ a3d85de37c35
    pub fn remember_profile(&mut self, path: &Path, floor: f64) -> ScResult<()> {
        let mut segments: Vec<(Pt, Pt)> = vec![];
        let mut seen_segs: HashSet<(u64, u64, u64, u64)> = HashSet::new();
        let mut arcs: Vec<Circle> = vec![];
        let mut seen_arcs: HashSet<(u64, u64, u64, u64, u64)> = HashSet::new();
        let mut previous: Option<P3> = None;
        let norm_bits = |x: f64| if x == 0.0 { 0.0f64.to_bits() } else { x.to_bits() };
        for m in &path.moves {
            let point = path.local(get(m, "position"));
            if let Some(prev) = previous {
                if (prev.2 - floor).abs() <= EPS && (point.2 - floor).abs() <= EPS {
                    let kind = move_kind(m);
                    if kind == "feed" && py_dist2((prev.0, prev.1), (point.0, point.1)) > EPS {
                        let (a, b) = ((prev.0, prev.1), (point.0, point.1));
                        let seg = if cmp_pt(&b, &a) == std::cmp::Ordering::Less { (b, a) } else { (a, b) };
                        let skey = (norm_bits(seg.0 .0), norm_bits(seg.0 .1), norm_bits(seg.1 .0), norm_bits(seg.1 .1));
                        if seen_segs.insert(skey) {
                            segments.push(seg);
                        }
                    } else if kind == "arc" {
                        let centre = get(m, "arc_center");
                        let c = (pos_at(centre, ax(path.u)), pos_at(centre, ax(path.v)));
                        let circle = Self::arc_span((prev.0, prev.1), (point.0, point.1), c,
                                                    matches!(get(m, "arc_direction"), Value::String(s) if s == "ccw"));
                        let akey = (norm_bits(circle.0 .0), norm_bits(circle.0 .1), norm_bits(circle.1), norm_bits(circle.2), norm_bits(circle.3));
                        if seen_arcs.insert(akey) {
                            arcs.push(circle);
                        }
                    }
                }
            }
            previous = Some(point);
        }
        if !segments.is_empty() || !arcs.is_empty() {
            segments.sort_by(|a, b| cmp_pt(&a.0, &b.0).then(cmp_pt(&a.1, &b.1)));
            arcs.sort_by(|a, b| cmp_pt(&a.0, &b.0).then(cmp_f(a.1, b.1)).then(cmp_f(a.2, b.2)).then(cmp_f(a.3, b.3)));
            self.profile_cuts.push((
                path.selector.clone(),
                floor,
                path.tool.radius()?,
                segments.iter().map(|(a, b)| Ok(rc(Geometry::line_string(&[*a, *b])?))).collect::<ScResult<_>>()?,
                arcs,
            ));
        }
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.rest_chains @ 6f551632522f
    pub fn rest_chains(ring: &Geom, proof: &Clearance, recover_arcs: bool) -> ScResult<Vec<Vec<Pt>>> {
        let (clearance, arcs, radius) = proof;
        let line = rc(Geometry::line_string(&ring.coords()?)?);
        let points = ring.coords()?;
        let mut pieces: Vec<Geom> = vec![];
        let mut i = 0usize;
        while i + 1 < points.len() {
            let arc = if recover_arcs { Path::_arc(&points, i) } else { None };
            if let Some((last, centre, ccw)) = arc {
                let circle = Self::arc_span(points[i], points[last], centre, ccw);
                if !Self::arc_cleared(&circle, arcs, *radius) {
                    pieces.push(rc(Geometry::line_string(&points[i..=last])?));
                }
                i = last;
            } else {
                let cut = rc(rc(Geometry::line_string(&points[i..i + 2])?).difference(clearance)?);
                if !cut.is_empty()? {
                    if cut.geom_type() == "LineString" {
                        pieces.push(cut);
                    } else {
                        pieces.extend(cut.py_geoms()?.unwrap_or_default().iter().cloned());
                    }
                }
                i += 1;
            }
        }
        let mut remaining = geo::unary_union(&pieces)?;
        if remaining.is_empty()? {
            return Ok(vec![]);
        }
        if remaining.equals(&line)? {
            return Ok(vec![ring.coords()?]);
        }
        if remaining.geom_type() == "MultiLineString" {
            remaining = linemerge(&remaining)?;
        }
        let pieces: Vec<Geom> = if remaining.geom_type() == "LineString" { vec![remaining] } else { remaining.py_geoms()?.unwrap_or_default().to_vec() };
        let mut chains = vec![];
        for piece in pieces {
            if piece.geom_type() != "LineString" || piece.length()? <= EPS {
                continue;
            }
            let mut points = piece.coords()?;
            if !is_closed(&piece)? {
                if !Self::entry_cleared(points[0], clearance, arcs, *radius)? {
                    points.reverse();
                }
                if !Self::entry_cleared(points[0], clearance, arcs, *radius)? {
                    // Do not introduce an entry into uncleared stock at an artificial ring split.
                    return Ok(vec![ring.coords()?]);
                }
            }
            chains.push(points);
        }
        Ok(chains)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.update_profile_bounds @ 2cde86c494fc
    pub fn update_profile_bounds(&mut self) -> ScResult<()> {
        let entries: Vec<(char, ProfileBand)> = self.profile_bands.iter().map(|((a, _), b)| (*a, b.clone())).collect();
        for (axis, band) in entries {
            let mut covered = self.low[ax(axis)];
            let mut bands = band.bands.clone();
            bands.sort_by(|a, b| cmp_f(a.0, b.0).then(cmp_f(a.1, b.1)));
            for (low, high) in bands {
                if high < covered - EPS {
                    continue;
                }
                if low > covered + EPS {
                    break;
                }
                covered = pmax(covered, high);
            }
            if covered >= self.high[ax(axis)] - EPS {
                let (x0, y0, x1, y1) = band.region.bounds()?;
                let (u, v) = (ax(band.u), ax(band.v));
                self.low[u] = pmax(self.low[u], x0);
                self.low[v] = pmax(self.low[v], y0);
                self.high[u] = pmin(self.high[u], x1);
                self.high[v] = pmin(self.high[v], y1);
            }
        }
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.stock_box @ 088a9c51cc72
    pub fn stock_box(&self) -> Value {
        let mut m = JsonMap::new();
        for (i, a) in ["x", "y", "z"].iter().enumerate() {
            m.insert(format!("{a}_min"), fnum(self.raw_low[i]));
        }
        for (i, a) in ["x", "y", "z"].iter().enumerate() {
            m.insert(format!("{a}_max"), fnum(self.raw_high[i]));
        }
        for (i, name) in ["length", "width", "height"].iter().enumerate() {
            m.insert(name.to_string(), fnum(self.raw_high[i] - self.raw_low[i]));
        }
        Value::Object(m)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.bounds @ eb5a7f987bad
    pub fn bounds(&self, selector: &str) -> ScResult<(Geom, f64, f64)> {
        if let Some((rot_axis, _, _)) = crate::milling_setup_frame::parse_indexed_face(selector) {
            let sx = self.high[0] - self.low[0];
            let sy = self.high[1] - self.low[1];
            let sz = self.high[2] - self.low[2];
            let (u_size, v_size, w_size) = if rot_axis == 'Z' && (sx - sy).abs() <= 1.0 {
                (sx.max(sy), sz, sx.max(sy))
            } else {
                crate::milling_setup_frame::indexed_projected_dims(selector, sx, sy, sz).unwrap_or((sx, sy, sz))
            };
            let top = w_size * 0.5;
            let bottom = -w_size * 0.5;
            return Ok((rc(shapely::box_(-u_size * 0.5, -v_size * 0.5, u_size * 0.5, v_size * 0.5, true)?), top, bottom));
        }
        let (u, v, a, sign) = face_axes(selector)?;
        let top = if sign > 0 { self.high[ax(a)] } else { -self.low[ax(a)] };
        let bottom = if sign > 0 { self.low[ax(a)] } else { -self.high[ax(a)] };
        Ok((rc(shapely::box_(self.low[ax(u)], self.low[ax(v)], self.high[ax(u)], self.high[ax(v)], true)?), top, bottom))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.scope_keys @ 34d37e8ede49
    pub fn scope_keys(&self, tool: &Value) -> ScResult<StrSet> {
        if let Some(cutter) = ext_owned_cutter_id(tool) {
            if !cutter.is_empty() {
                if let Some(keys) = self.by_cutter.get(&cutter) {
                    return Ok(keys.clone());
                }
            }
        }
        Ok([py_str(key(tool, "assembly_id")?)].into_iter().collect())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._largest_wanted @ fb9968af69b9
    pub fn _largest_wanted(&self, wanted: Option<&StrSet>, kinds: &[&str]) -> ScResult<Option<StrSet>> {
        let wanted = match wanted {
            Some(w) if !w.is_empty() => w,
            other => return Ok(other.cloned()),
        };
        let mut matching = vec![];
        for k in wanted {
            if let Some(row) = self.records.get(k) {
                if row_kind_in(row, kinds)? {
                    matching.push((k.clone(), row_diameter(row)?));
                }
            }
        }
        if matching.is_empty() {
            return Ok(Some(wanted.clone()));
        }
        let largest = pmax_iter(matching.iter().map(|(_, d)| *d)).unwrap();
        Ok(Some(matching.into_iter().filter(|(_, d)| (d - largest).abs() <= 0.01).map(|(k, _)| k).collect()))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.tool @ 047689fd5085
    pub fn tool(&self, operation: &Value, kinds: &[&str], args: ToolArgs) -> ScResult<Tool> {
        let params = params_or_empty(operation);
        let mut allowed: StrSet = args.wanted.clone().unwrap_or_default();
        // The refused tools of the step (d2o#2171): a next-tool try now, or the review plan of the step after one.
        let mut excluded = self.excluded.clone();
        let refused = get(&params, "excluded_tools");
        if truthy(refused) {
            for item in as_list(refused) {
                excluded.insert(py_str(item));
            }
        }
        if !args.ignore_op_tool && allowed.is_empty() && is_dict(get(&params, "tool")) && truthy(get(get(&params, "tool"), "assembly_id")) {
            allowed = self.scope_keys(get(&params, "tool"))?;
        }
        let mut candidates: Vec<Value> = vec![];
        let mut rows: IndexMap<String, Value> = IndexMap::new();
        let context = {
            let c = get(&self.snapshot, "material_context");
            if truthy(c) { c.clone() } else { json!({}) }
        };
        let material = get(&context, "engine_material_key").clone();
        let (mut listed, mut other_material) = (0i64, 0i64);
        for (k, row) in &self.records {
            let kind = native_kind(key(row, "tool_type")?);
            if !kind_in(&kind, kinds)
                || (!allowed.is_empty() && !allowed.contains(k))
                || (!excluded.is_empty() && (excluded.contains(k) || excluded.contains(&str_or_empty(get(row, "cutter_tool_item_id")))))
            {
                continue;
            }
            listed += 1;
            let eligible = get(row, "eligible_for_current_material");
            if matches!(eligible, Value::Bool(false))
                || (eligible.is_null() && truthy(&material) && !material_listed(row, &material)?)
            {
                other_material += 1;
                continue;
            }
            let qualified = get(row, "interface_qualified_machines");
            let selected = get(&self.snapshot, "selected_machine_id");
            if !qualified.is_null() {
                let mut any = false;
                for m in as_list(qualified) {
                    if !truthy(selected) || py_eq(key(m, "machine_id")?, selected) {
                        any = true;
                        break;
                    }
                }
                if !any {
                    continue;
                }
            }
            let d = py_float(key(row, "diameter_mm")?)?;
            if matches!(args.diameter, Some(diameter) if (d - diameter).abs() > 0.01)
                || matches!(args.maximum, Some(maximum) if d > maximum + EPS)
            {
                continue;
            }
            let assembly = key(row, "assembly_id")?;
            let mut found = self.cutters.iter().find(|c| py_eq(get(c, "assembly_id"), assembly)).cloned();
            if !matches!(&found, Some(c) if truthy(c)) {
                let cutter_item = get(row, "cutter_tool_item_id");
                let second = if truthy(cutter_item) {
                    let item = py_str(cutter_item);
                    self.cutters.iter().find(|c| ext_owned_cutter_id(c).as_deref() == Some(item.as_str())).cloned()
                } else {
                    None
                };
                found = Some(match second {
                    Some(c) => c,
                    None => {
                        let planning = get(row, "planning_cutter");
                        if truthy(planning) { planning.clone() } else { json!({}) }
                    }
                });
            }
            let base = found.unwrap();
            let mut cutter = as_dict(&base).cloned().unwrap_or_default();
            cutter.insert("id".into(), assembly.clone());
            cutter.insert("assembly_id".into(), assembly.clone());
            cutter.insert("diameter_mm".into(), fnum(d));
            cutter.insert("flute_mm".into(), get(row, "flute_length_mm").clone());
            cutter.insert("reach_mm".into(), or(get(row, "reach_mm"), get(row, "stickout_mm")).clone());
            let category = get(&base, "category");
            cutter.insert("category".into(), if truthy(category) {
                category.clone()
            } else if kind_in(&kind, MILL_TYPES) {
                json!("end_mill")
            } else {
                kind.clone()
            });
            cutter.insert("tool_material".into(), or(get(row, "tool_material"), get(&base, "tool_material")).clone());
            let raw_flutes = or(get(row, "num_flutes"), get(&base, "flutes")).clone();
            let flutes = if truthy(&raw_flutes) {
                raw_flutes
            } else if kind_in(&kind, &["chamfer", "spot_drill", "corner_round"]) {
                // Owned spot drills and chamfer/corner-rounding mills have no flutes field in Setup; default to 2 (#878).
                json!(2)
            } else {
                raw_flutes
            };
            cutter.insert("flutes".into(), flutes);
            cutter.insert("holder_diameter_mm".into(), get(row, "holder_diameter_mm").clone());
            for extra_key in [
                "neck_diameter_mm",
                "neck_dia_mm",
                "neck_length_mm",
                "neck_len_mm",
                "shank_diameter_mm",
                "shank_dia_mm",
                "max_depth_mm",
                "tip_angle_deg",
                "point_angle_deg",
                "angle_deg",
            ] {
                if !cutter.contains_key(extra_key) || cutter.get(extra_key).map_or(true, |v| v.is_null()) {
                    let rv = get(row, extra_key);
                    if !rv.is_null() {
                        cutter.insert(extra_key.into(), rv.clone());
                    }
                }
            }
            let cutter = Value::Object(cutter);
            let required = match &args.local {
                Some(local) => local(&cutter)?,
                None => args.depth,
            };
            let is_recessed_drill = kind_in(&kind, &["drill"])
                && args.local.is_some()
                && args.wall > 0.0
                && args.wall < args.depth - 2.5;
            let eff_wall = if is_recessed_drill {
                // For a recessed hole on a lower step, chip evacuation (`flute_mm` / `max_depth_mm`)
                // only engages the solid hole wall + drill tip cone, while `required` enforces full
                // holder-to-stock-top `reach_mm` (`CNC-M05`).
                args.wall + pmax(required - args.depth, 0.0)
            } else if kind_in(&kind, &["drill"]) && args.local.is_some() {
                pmax(args.wall, required)
            } else {
                args.wall
            };
            if let Some((narrow, slot)) = args.pocket {
                if !ext_pocket_fits(&cutter, Some(narrow), eff_wall, args.maximum, slot, Some(required))? {
                    continue;
                }
            } else if !ext_fits(&cutter, eff_wall, Some(required), args.maximum)? {
                continue;
            }
            if kind_in(&kind, &["drill"]) {
                if let Some(md) = crate::milling_hole_methods::_number(get(&cutter, "max_depth_mm")) {
                    let check_md = if is_recessed_drill { eff_wall } else { pmax(eff_wall, required) };
                    if check_md > md + crate::milling_end_mill_rule::TOLERANCE_MM {
                        continue;
                    }
                }
            }
            // Guard stepped-up-shank micro end mills (e.g. D3 / shank D6) during helical circular
            // interpolation when a stepped shank does not clear the bore wall.
            if !kind_in(&kind, &["drill", "spot_drill", "reamer"]) {
                if let Some(hole_max_dia) = args.maximum {
                    let shank = crate::milling_hole_methods::_number(get(&cutter, "shank_diameter_mm"))
                        .or_else(|| crate::milling_hole_methods::_number(get(&cutter, "shank_dia_mm")));
                    if let Some(s) = shank {
                        if s > d + 1e-6
                            && s > hole_max_dia - crate::milling_end_mill_rule::NECK_RELIEF_MM + 1e-9
                        {
                            let eff_cut = crate::milling_hole_methods::cutter_effective_hole_cut_mm(&cutter)
                                .unwrap_or(0.0);
                            if args.wall > eff_cut + crate::milling_end_mill_rule::TOLERANCE_MM {
                                continue;
                            }
                        }
                    }
                }
            }
            if let Some((hole_diameter, depth)) = args.hole {
                if !ext_hole_floor_fits(&merged(row, &cutter), hole_diameter, Some(depth))? {
                    continue;
                }
            }
            rows.insert(k.clone(), row.clone());
            candidates.push(cutter);
        }
        let chosen = ext_best_cutter(&candidates, or_f(Some(args.depth), or_f(Some(args.wall), 1.0)))?;
        let chosen = match chosen {
            Some(c) => c,
            None => {
                if listed != 0 && other_material == listed {
                    // The material filter dropped every tool: say so, not the size (d2o#2060, st22: S136).
                    let name_value = or(or(get(&context, "label"), get(&context, "code")), &material).clone();
                    let name = if truthy(&name_value) { py_str(&name_value) } else { "the part material".to_string() };
                    return Err(ScError::value_error(format!("No planned tool is for the material {name}.")));
                }
                return Err(ScError::value_error(
                    "No planned tool has the diameter, cutting length and reach required by this operation.",
                ));
            }
        };
        let row = rows
            .get(&py_str(key(&chosen, "id")?))
            .ok_or_else(|| ScError::key_error(py_repr(get(&chosen, "id"))))?
            .clone();
        let feed_tool = merged(&chosen, &json!({"category": key(&row, "tool_type")?.clone()}));
        let operation_kind = if kind_in(&native_kind(key(&row, "tool_type")?), &["drill", "spot_drill", "reamer"]) { "drill" } else { "mill" };
        let feeds = ext_resolve(&feed_tool, &self.cutting, operation_kind, &self.machine, ResolveArgs::default())?;
        let feeds = match feeds {
            Some(f) => f,
            None => return Err(ScError::value_error(format!("No cutting data for {}.", py_str(key(&row, "assembly_id")?)))),
        };
        Ok(Tool { row, cutter: chosen, feed: py_round(feeds.feed_mm_min, 1), rpm: py_round(feeds.rpm, 1) })
    }

    /// `{**tool.cutter, "category": tool.row.get("tool_type") or tool.cutter.get("category")}`.
    fn feed_record(tool: &Tool) -> Value {
        merged(&tool.cutter, &json!({"category": or(get(&tool.row, "tool_type"), get(&tool.cutter, "category")).clone()}))
    }

    /// `(self.cutting or {}).get("_group")`.
    fn cutting_group(&self) -> Value {
        get(&self.cutting, "_group").clone()
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.roughing @ 3973e5e0c2d0
    pub fn roughing(&self, tool: &Tool, p: &Value, full_width: bool) -> ScResult<(Tool, f64, f64)> {
        let d = tool.diameter()?;
        let width = if full_width { d } else { d * 0.4 };
        let mut step = self.roughing_step(tool, p, Some(width))?;
        let found = ext_resolve(&Self::feed_record(tool), &self.cutting, "mill", &self.machine, ResolveArgs {
            group: self.cutting_group(),
            ae_mm: Some(width),
            ap_mm: Some(step),
            reach_mm: Some(tool.depth()?),
            ..Default::default()
        })?;
        let mut stepover = d * 0.4;
        let mut tool = tool.clone();
        if let Some(found) = found {
            if found.feed_mm_min != 0.0 {
                tool.feed = py_round(found.feed_mm_min, 1);
                step = pmin(step, or_f(found.ap_mm, step));
                stepover = pmin(stepover, or_f(found.ae_mm, stepover));
            }
        }
        // A lighter cut that the holding holds (d2o#2120 follow-up): a shallower pass, a smaller radial step.
        let (step, stepover) = self.lightened(step, Some(stepover))?;
        let d = tool.diameter()?;
        Ok((tool, step, pmax(stepover.unwrap(), 0.05 * d)))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.slot_cut @ 1277ab8baae3
    pub fn slot_cut(&self, tool: &Tool, step: f64) -> ScResult<(f64, f64)> {
        let found = ext_resolve(&Self::feed_record(tool), &self.cutting, "mill", &self.machine, ResolveArgs {
            group: self.cutting_group(),
            ae_mm: Some(tool.diameter()?),
            ap_mm: Some(step),
            reach_mm: Some(tool.depth()?),
            ..Default::default()
        })?;
        let (mut feed, mut depth) = (tool.feed, step);
        if let Some(found) = found {
            if found.feed_mm_min != 0.0 {
                feed = pmin(tool.feed, py_round(found.feed_mm_min, 1));
                depth = pmin(step, or_f(found.ap_mm, step));
            }
        }
        if truthy(get(&self.lighter, "slot_ap")) {
            depth = pmin(depth, py_float(key(&self.lighter, "slot_ap")?)?);
        }
        Ok((feed, pmax(depth, 0.05)))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.rows_path @ 48de097fcbd4
    pub fn rows_path(&self, path: &mut Path, tool: &Tool, step: f64) -> ScResult<()> {
        path.rows = true;
        let (feed, depth) = self.slot_cut(tool, step)?;
        path.slot_feed = Some(feed);
        path.slot_step = Some(depth);
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.roughing_step @ 9a212461121f
    pub fn roughing_step(&self, tool: &Tool, p: &Value, width: Option<f64>) -> ScResult<f64> {
        let explicit = get(p, "stepdown");
        if !explicit.is_null() {
            return Ok(pmin(pmin(number(explicit, "stepdown", true)?, tool.depth()?), tool.radius()?));
        }
        let mut ap = pmin(tool.diameter()?, tool.depth()?);
        let found = ext_resolve(&Self::feed_record(tool), &self.cutting, "mill", &self.machine, ResolveArgs {
            group: self.cutting_group(),
            ae_mm: Some(or_f(width, tool.diameter()? * 0.4)),
            ap_mm: Some(ap),
            reach_mm: Some(tool.depth()?),
            ..Default::default()
        })?;
        if let Some(found) = found {
            if num_truthy(found.ap_mm) {
                ap = pmin(ap, found.ap_mm.unwrap());
            }
        }
        Ok(pmax(ap, 0.1))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.bore_steps @ 8389069487f2
    pub fn bore_steps(&self, tool: &Tool, radius: f64) -> ScResult<(f64, f64)> {
        let data = if is_dict(&self.cutting) { get(&self.cutting, "end_mill").clone() } else { Value::Null };
        let pitch = {
            let d = if truthy(&data) { data.clone() } else { json!({}) };
            let ratio = get(&d, "helix_pitch_ratio");
            match if truthy(ratio) { py_float(ratio) } else { Ok(0.0) } {
                Ok(ratio) if ratio > 0.0 => Some(ratio * tool.diameter()?),
                Ok(_) => None,
                Err(e) if e.is_value_error() || matches!(e, ScError::TypeError(_)) => None,
                Err(e) => return Err(e),
            }
        };
        let deeper = match pitch {
            Some(pitch) if pitch != 0.0 => pmin(pitch, self.roughing_step(tool, &json!({}), Some(0.4 * tool.diameter()?))?),
            _ => 1.0,
        };
        // Never shallower than the 1 mm levels of before: a small cutter (Ø5 mm: pitch 0.4 mm) keeps its time.
        let step = pmin(pmin(pmax(deeper, 1.0), tool.radius()?), tool.depth()?);
        let (step, ring) = self.lightened(pmax(step, 0.05), Some(pmin(0.4 * tool.diameter()?, pmax(radius, EPS))))?;
        Ok((step, ring.unwrap()))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.finish_wall @ 4f1761443bd0
    pub fn finish_wall(&self, op: &Value, diameter: f64, _tool: &Tool) -> ScResult<Option<f64>> {
        if op_type(op) != "side_bore_finish" {
            return Ok(None);
        }
        let p = params_or_empty(op);
        let rough = get(&p, "rough_diameter");
        let rough = if !rough.is_null() {
            match py_float(rough) {
                Ok(r) => r,
                Err(e) if e.is_value_error() || matches!(e, ScError::TypeError(_)) => ext_side_bore_rough_diameter(diameter)?,
                Err(e) => return Err(e),
            }
        } else {
            // Single-pass `side_bore_finish` (d2o#2326) omits `rough_diameter` when no preceding
            // `side_bore_rough` was emitted (e.g. tight-clearance cutter that doesn't fit inside the
            // 88% rough bore). Only infer a rough diameter for legacy pre-d2o#2145 plans that
            // actually contain a matching `side_bore_rough` operation; otherwise cut full bore from solid.
            let op_selector = selector_of(&p, "face_selector", ">Z");
            let op_fids: Vec<String> = as_list(get(op, "feature_ids")).iter().map(py_str).collect();
            let op_cx = py_float(get(&p, "cx")).ok();
            let op_cy = py_float(get(&p, "cy")).ok();
            let matching_rough = as_list(get(&self.plan, "operations")).iter().find(|cand| {
                if op_type(cand) != "side_bore_rough" {
                    return false;
                }
                let cp = params_or_empty(cand);
                if selector_of(&cp, "face_selector", ">Z") != op_selector {
                    return false;
                }
                if !op_fids.is_empty() {
                    let cand_fids: Vec<String> = as_list(get(cand, "feature_ids")).iter().map(py_str).collect();
                    if cand_fids.iter().any(|f| op_fids.contains(f)) {
                        return true;
                    }
                }
                match (op_cx, op_cy, py_float(get(&cp, "cx")).ok(), py_float(get(&cp, "cy")).ok()) {
                    (Some(x1), Some(y1), Some(x2), Some(y2)) => (x1 - x2).abs() <= 0.05 && (y1 - y2).abs() <= 0.05,
                    _ => false,
                }
            });
            let Some(rough_op) = matching_rough else {
                return Ok(None);
            };
            let rp = params_or_empty(rough_op);
            match py_float(get(&rp, "diameter")) {
                Ok(r) if r > EPS => r,
                _ => ext_side_bore_rough_diameter(diameter)?,
            }
        };
        let wall = (diameter - rough) / 2.0;
        Ok(if wall > EPS && rough > EPS { Some(wall) } else { None })
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.finish_pass @ 87f1b96903fb
    pub fn finish_pass(&self, tool: &Tool, wall: f64) -> ScResult<(Tool, f64)> {
        let mut step = pmin(FINISH_STEP_RATIO * tool.diameter()?, tool.depth()?);
        let found = ext_resolve(&Self::feed_record(tool), &self.cutting, "mill", &self.machine, ResolveArgs {
            group: self.cutting_group(),
            ae_mm: Some(pmin(wall, tool.diameter()?)),
            ap_mm: Some(step),
            reach_mm: Some(tool.depth()?),
            chip_thinning: Some(false),
            finishing: true,
        })?;
        let mut tool = tool.clone();
        if let Some(found) = found {
            if found.feed_mm_min != 0.0 {
                tool.feed = py_round(pmin(found.feed_mm_min, tool.feed), 1);
                step = pmin(step, or_f(found.ap_mm, step));
            }
        }
        Ok((tool, pmax(step, 0.05)))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.path @ 18078a83129a
    pub fn path(&self, kind: &str, selector: &str, tool: &Tool) -> ScResult<Path> {
        if let Some((rot_axis, _, _)) = crate::milling_setup_frame::parse_indexed_face(selector) {
            let sx = self.raw_high[0] - self.raw_low[0];
            let sy = self.raw_high[1] - self.raw_low[1];
            let sz = self.raw_high[2] - self.raw_low[2];
            let w_size = if rot_axis == 'Z' && (sx - sy).abs() <= 1.0 {
                sx.max(sy)
            } else {
                crate::milling_setup_frame::indexed_projected_dims(selector, sx, sy, sz)
                    .map(|(_, _, w)| w)
                    .unwrap_or(sx.max(sy).max(sz))
            };
            let raw_top = w_size * 0.5;
            return Path::__init__(kind, selector, tool.clone(), raw_top + pmax(3.0, tool.radius()?));
        }
        let (_, _, axis, sign) = face_axes(selector)?;
        let raw_top = if sign > 0 { self.raw_high[ax(axis)] } else { -self.raw_low[ax(axis)] };
        Path::__init__(kind, selector, tool.clone(), raw_top + pmax(3.0, tool.radius()?))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.raster @ 034e02be40bb
    pub fn raster(&self, path: &mut Path, region: &Geom, z: f64, stepover: f64, material_low: Option<f64>) -> ScResult<()> {
        if region.is_empty()? {
            return Err(ScError::value_error("The cutter does not fit the milling region."));
        }
        let diameter = path.tool.diameter()?;
        let cache_key = (
            Rc::as_ptr(region) as usize,
            stepover.to_bits(),
            path.rows,
            path.split_rows,
            material_low.map(f64::to_bits),
            diameter.to_bits(),
        );
        let cached_hit = self._raster_cache.borrow().get(&cache_key).cloned();
        let cached: Rc<CachedRaster> = if let Some(hit) = cached_hit {
            hit
        } else {
            let (x0, y0, x1, y1) = region.bounds()?;
            let rows = std::cmp::max(1, py_ceil((y1 - y0) / stepover)?);
            if rows > MAX_LEVELS {
                return Err(ScError::value_error("The milling region exceeds the pass limit."));
            }
            let spacing = (y1 - y0) / rows as f64;
            let polys = polygons(region)?;
            let mut poly_rings: Vec<Vec<Vec<Pt>>> = Vec::with_capacity(polys.len());
            let mut ring_coords: Vec<Vec<Pt>> = Vec::new();
            for p in &polys {
                let mut prings = Vec::new();
                let ext = p.exterior_coords()?;
                ring_coords.push(ext.clone());
                prings.push(ext);
                for hole in p.interiors_coords()? {
                    ring_coords.push(hole.clone());
                    prings.push(hole);
                }
                poly_rings.push(prings);
            }
            let mut cut_coords: Vec<Vec<Pt>> = Vec::new();
            let mut cached_rows: Vec<CachedRasterRow> = Vec::new();
            let mut prev_intervals: Vec<(f64, f64)> = Vec::new();
            let mut last_pt: Option<Pt> = None;

            for i in 0..=rows {
                let y = y0 + (y1 - y0) * i as f64 / rows as f64;
                let row_intervals: Vec<(f64, f64)> = match scanline_x_intervals(&poly_rings, y) {
                    Some(ivs) => ivs,
                    None => {
                        let parts = lines(&rc(region.intersection(&rc(Geometry::line_string(&[(x0 - 1.0, y), (x1 + 1.0, y)])?))?))?;
                        let mut ivs: Vec<(f64, f64)> = Vec::with_capacity(parts.len());
                        for part in parts {
                            let c = part.coords()?;
                            if c.len() >= 2 {
                                let a = c[0].0;
                                let b = c[c.len() - 1].0;
                                ivs.push((pmin(a, b), pmax(a, b)));
                            }
                        }
                        ivs.sort_by(|a, b| cmp_f(a.0, b.0));
                        ivs
                    }
                };
                let mut ordered: Vec<(f64, f64)> = row_intervals.clone();
                if i % 2 == 1 {
                    ordered.reverse();
                }
                for (xa, xb) in ordered {
                    let mut points = if i % 2 == 1 { vec![(xb, y), (xa, y)] } else { vec![(xa, y), (xb, y)] };
                    let mut slots: Option<Vec<bool>> = None;
                    let mut width_updates: Vec<(f64, bool)> = Vec::new();
                    if path.rows {
                        cut_coords.push(vec![(xa, y), (xb, y)]);
                        if i == 0 {
                            let width = match material_low {
                                None => diameter,
                                Some(low) => pmin(diameter, pmax(0.0, y + diameter / 2.0 - low)),
                            };
                            let slot = width > spacing + 1e-6;
                            width_updates.push((if slot { width } else { spacing }, slot));
                        } else {
                            let (pieces, kinds) = row_pieces_1d(&points, &prev_intervals, spacing);
                            let kinds = if path.split_rows {
                                points = pieces;
                                kinds
                            } else {
                                vec![kinds.iter().any(|k| *k); points.len().saturating_sub(1)]
                            };
                            width_updates.push((spacing, false));
                            if kinds.iter().any(|k| *k) {
                                width_updates.push((diameter, true));
                            }
                            slots = Some(kinds);
                        }
                    }
                    let link_from_prev = match last_pt {
                        Some(lp) => region.covers(&rc(Geometry::line_string(&[lp, points[0]])?))?,
                        None => false,
                    };
                    last_pt = points.last().copied();
                    cached_rows.push(CachedRasterRow {
                        points,
                        width_updates,
                        slots,
                        link_from_prev,
                    });
                }
                prev_intervals = row_intervals;
            }
            let ring_width = if path.rows {
                let missed = if cut_coords.is_empty() {
                    region.clone()
                } else {
                    let reached = rc(rc(Geometry::multi_line_string(&cut_coords)?).buffer(
                        pmax(spacing, 1e-3),
                        (16) as i32,
                        Cap::Round,
                        Join::Round,
                        5.0,
                    )?);
                    rc(region.difference(&reached)?)
                };
                let slot = missed.area()? > pmax(1e-4 * region.area()?, 1e-3);
                Some((if slot { diameter } else { spacing }, slot))
            } else {
                None
            };
            let mut cached_rings: Vec<(Vec<Pt>, bool)> = Vec::with_capacity(ring_coords.len());
            for rc_pts in ring_coords {
                if rc_pts.is_empty() {
                    continue;
                }
                let link = match last_pt {
                    Some(lp) => region.covers(&rc(Geometry::line_string(&[lp, rc_pts[0]])?))?,
                    None => false,
                };
                last_pt = rc_pts.last().copied();
                cached_rings.push((rc_pts, link));
            }
            let entry = Rc::new(CachedRaster {
                _keep_region: region.clone(),
                rows: cached_rows,
                ring_width,
                rings: cached_rings,
            });
            let mut map = self._raster_cache.borrow_mut();
            if map.len() >= 64 {
                map.clear();
            }
            map.insert(cache_key, entry.clone());
            entry
        };

        // Replay cached 2D raster chains at height `z` using precomputed `covers` links.
        let mut is_first_chain = true;
        for row in &cached.rows {
            for &(w, sl) in &row.width_updates {
                path.width(w, sl)?;
            }
            let use_link = if is_first_chain {
                // First chain of this Z-level: let `Path::chain` check `(l.2 - z).abs() <= EPS` normally.
                is_first_chain = false;
                path.chain(&row.points, z, true, Some(region), row.slots.as_deref())?;
                continue;
            } else {
                row.link_from_prev
            };
            Self::chain_with_known_link(path, &row.points, z, use_link, row.slots.as_deref())?;
        }
        if let Some((w, sl)) = cached.ring_width {
            path.width(w, sl)?;
        }
        for (ring, link_from_prev) in &cached.rings {
            if is_first_chain {
                is_first_chain = false;
                path.chain(ring, z, true, Some(region), None)?;
            } else {
                Self::chain_with_known_link(path, ring, z, *link_from_prev, None)?;
            }
        }
        if path.rows {
            path.slot = false;
        }
        Ok(())
    }

    fn chain_with_known_link(path: &mut Path, points: &[Pt], z: f64, link: bool, slots: Option<&[bool]>) -> ScResult<()> {
        if points.is_empty() {
            return Ok(());
        }
        let kind = path.slot;
        let first = points[0];
        let local: Option<P3> = if let Some(last) = path._run.last() {
            Some(last.point)
        } else if let Some(m) = path.moves.last() {
            Some(path.local(get(m, "position")))
        } else {
            None
        };
        let can_link = link && matches!(local, Some(l) if (l.2 - z).abs() <= EPS);
        if can_link {
            if path.rows {
                path.slot = true;
                path.slot_ae = path.tool.diameter()?;
            }
            path.r#move("feed", (first.0, first.1, z), None, None, None)?;
            path.slot = kind;
        } else {
            if let Some(l) = local {
                path.r#move("retract", (l.0, l.1, path.safe), None, None, None)?;
            }
            path.r#move("rapid", (first.0, first.1, path.safe), None, None, None)?;
            path.r#move("plunge", (first.0, first.1, z), None, None, None)?;
        }
        let mut i = 0usize;
        while i + 1 < points.len() {
            let arc = if path.axis == 'z' { Path::_arc(points, i) } else { None };
            if let Some((last, centre, ccw)) = arc {
                if let Some(s) = slots {
                    let hi = last.min(s.len());
                    path.slot = i < hi && s[i..hi].iter().any(|x| *x);
                }
                path.r#move(
                    "arc",
                    (points[last].0, points[last].1, z),
                    None,
                    Some((centre.0, centre.1, z)),
                    Some(if ccw { "ccw" } else { "cw" }),
                )?;
                i = last;
            } else {
                if let Some(s) = slots {
                    path.slot = *s.get(i).ok_or_else(|| ScError::index_error("list index out of range"))?;
                }
                i += 1;
                path.r#move("feed", (points[i].0, points[i].1, z), None, None, None)?;
            }
        }
        path.slot = kind;
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.row_pieces @ 5a10f898b631
    pub fn row_pieces(points: &[Pt], region: &Geom, spacing: f64) -> (Vec<Pt>, Vec<bool>) {
        let n = points.len().saturating_sub(1);
        if spacing <= EPS {
            return (points.to_vec(), vec![false; n]);
        }
        match Self::_row_pieces(points, region, spacing) {
            Ok(found) => found,
            // a geometry error: the whole row is a full-width move (the safe side)
            Err(_) => (points.to_vec(), vec![true; n]),
        }
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._row_pieces @ 00d95fd1d298
    pub fn _row_pieces(points: &[Pt], region: &Geom, spacing: f64) -> ScResult<(Vec<Pt>, Vec<bool>)> {
        let before = rc(region.translate(0.0, spacing)?);
        let first = *points.first().ok_or_else(|| ScError::index_error("list index out of range"))?;
        let mut out = vec![first];
        let mut kinds = vec![];
        for w in points.windows(2) {
            let (a, b) = (w[0], w[1]);
            let edge = rc(Geometry::line_string(&[a, b])?);
            let length = edge.length()?;
            if length <= EPS {
                continue;
            }
            let covered = rc(edge.intersection(&before)?);
            let mut spans: Vec<(f64, f64)> = if covered.is_empty()? {
                vec![]
            } else {
                lines(&covered)?
                    .iter()
                    .map(|seg| {
                        let c = seg.coords()?;
                        let s = *c.first().unwrap();
                        let e = *c.last().unwrap();
                        Ok((edge.project(&Geometry::point(s.0, s.1)?, false)?, edge.project(&Geometry::point(e.0, e.1)?, false)?))
                    })
                    .collect::<ScResult<_>>()?
            };
            spans.sort_by(|x, y| cmp_f(x.0, y.0).then(cmp_f(x.1, y.1)));
            let mut spans: Vec<(f64, f64)> = spans.into_iter().filter(|(s, e)| (e - s).abs() > 1e-6).map(|(s, e)| (pmin(s, e), pmax(s, e))).collect();
            spans.sort_by(|x, y| cmp_f(x.0, y.0).then(cmp_f(x.1, y.1)));
            let mut cuts: Vec<(f64, f64, bool)> = vec![];
            let mut at = 0.0;
            for (start, end) in spans {
                if start > at + 1e-6 {
                    cuts.push((at, start, true));
                }
                cuts.push((pmax(start, at), end, false));
                at = pmax(at, end);
            }
            if at < length - 1e-6 {
                cuts.push((at, length, true));
            }
            for (start, end, slot) in cuts {
                if end - start <= 1e-6 {
                    continue;
                }
                let point = rc(edge.interpolate(end, false)?);
                out.push((point.x()?, point.y()?));
                kinds.push(slot);
            }
        }
        if out.len() != kinds.len() + 1 {
            return Ok((points.to_vec(), vec![true; points.len().saturating_sub(1)]));
        }
        Ok((out, kinds))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.face @ be5032760dac
    pub fn face(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = op_params(op).clone();
        let selector = selector_of(&p, "face_selector", ">Z");
        let (region, top, _) = self.bounds(&selector)?;
        let default = top - number(get(&p, "depth"), "facing depth", true)?;
        let floor = number(&get_or(&p, "target_plane_mm", fnum(default)), "facing floor", false)?;
        if floor > top + EPS {
            return Err(ScError::value_error("The facing datum is outside the incoming stock."));
        }
        if (floor - top).abs() <= EPS {
            return Ok(vec![]);
        }
        let tool = self.tool(op, MILL_TYPES, ToolArgs { wanted: wanted.cloned(), depth: top - floor, ..Default::default() })?;
        let mut path = self.path("face_mill", &selector, &tool)?;
        let (x0, y0, x1, y1) = region.bounds()?;
        let r = tool.radius()?;
        // The pass depth: at most 2 mm and the cutting length, less for a lighter cut (d2o#2120 follow-up).
        let first = PyN::F(tool.depth()?).min(PyN::I(2));
        let (face_step, _) = self.lightened_n(first, None)?;
        // The first row: the cutter centre 0.8 r inside the face edge, so 0.9 D of the cutter is in the material.
        path.engagement = Some((PyN::F(pmin(0.9 * tool.diameter()?, pmax(y1 - y0, 0.0))), PyN::F(top - floor).min(face_step)));
        let step = pmin(
            number(&get_or(&p, "stepover", fnum(tool.diameter()? * 0.4)), "stepover", true)?,
            tool.diameter()? * 0.4,
        );
        let rows = std::cmp::max(1, py_ceil(pmax(y1 - y0 - tool.diameter()? * 0.8, 0.0) / step)?);
        let (mut start, mut end) = (y0 + r * 0.8, y1 - r * 0.8);
        if start > end {
            start = (y0 + y1) / 2.0;
            end = start;
        }
        for z in levels(top, floor, face_step.f())? {
            let mut points = vec![];
            for i in 0..=rows {
                let y = start + (end - start) * i as f64 / rows as f64;
                let pair = [(x0 - r - 1.0, y), (x1 + r + 1.0, y)];
                if i % 2 == 1 {
                    points.push(pair[1]);
                    points.push(pair[0]);
                } else {
                    points.extend(pair);
                }
            }
            path.chain(&points, z, false, None, None)?;
        }
        let result = vec![path.finish()?];
        let (_, _, axis, sign) = face_axes(&selector)?;
        if sign > 0 {
            self.high[ax(axis)] = floor;
        } else {
            self.low[ax(axis)] = -floor;
        }
        self.update_profile_bounds();
        Ok(result)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.side_profile @ 4a20d9f0d98a
    pub fn side_profile(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = params_or_empty(op);
        let selector = selector_of(&p, "face_selector", "");
        let (u, v, normal, sign) = face_axes(&selector)?;
        let axis_value = get(&p, "axis");
        let axis_text = if truthy(axis_value) { py_str(axis_value) } else { "z".to_string() };
        let axis = if axis_text.chars().count() == 1 { axis_text.chars().next().unwrap() } else { '?' };
        if normal == axis || (axis != u && axis != v) {
            return Err(ScError::value_error("A turned profile from the side needs a setup across the turning axis."));
        }
        let other = if axis == u { v } else { u };
        let centre = {
            let c = get(&p, "centre");
            if truthy(c) { c.clone() } else { json!({}) }
        };
        let mut origin: HashMap<char, f64> = HashMap::new();
        for k in ['x', 'y', 'z'] {
            if k != axis {
                origin.insert(k, float_or0(get(&centre, &k.to_string()))? - self.centre_of_axis(k)?);
            }
        }
        let radius = number(get(&p, "turned_radius"), "turned radius", true)?;
        let distance = number(get(&p, "floor_mm"), "floor distance", false)?;
        let sign_f = sign as f64;
        let (top, floor) = (sign_f * origin[&normal] + radius, sign_f * origin[&normal] + distance);
        let span_value = or(get(&p, "cut_span"), get(&p, "span"));
        let mut along_values = vec![];
        for value in as_list(span_value).iter().take(2) {
            along_values.push(py_float(value)? - self.centre_of_axis(axis)?);
        }
        if along_values.len() != 2 {
            return Err(ScError::value_error(format!(
                "{} values to unpack (expected 2, got {})",
                if along_values.len() < 2 { "not enough" } else { "too many" },
                along_values.len()
            )));
        }
        along_values.sort_by(|a, b| cmp_f(*a, *b));
        let (low, high) = (along_values[0], along_values[1]);
        let slot = matches!(get(&p, "kind"), Value::String(s) if s == "slot");
        let mut ends: Vec<f64>;
        if slot {
            let keys: Vec<char> = ['x', 'y', 'z'].into_iter().filter(|k| *k != axis).collect();
            let along = {
                let a = get(&p, "along");
                if truthy(a) { a.clone() } else { json!([0.0, 0.0]) }
            };
            let index = keys.iter().position(|k| *k == other).unwrap();
            let share = py_float(idx(&along, index)?)?;
            ends = vec![];
            for value in as_list(get(&p, "width_range")).iter().take(2) {
                ends.push(origin[&other] + share * py_float(value)?);
            }
            ends.sort_by(|a, b| cmp_f(*a, *b));
        } else {
            let half = pmax(radius * radius - distance * distance, 0.0).sqrt();
            ends = vec![origin[&other] - half, origin[&other] + half];
        }
        if ends.len() < 2 || ends[1] - ends[0] <= EPS || high - low <= EPS {
            return Err(ScError::value_error("The milling outline is empty or intersects itself."));
        }
        let width = ends[1] - ends[0];
        // A slot, or a flat closed at both ends, takes no wider end mill (``max_tool_diameter``, as the review).
        let limit = get(&p, "max_tool_diameter");
        let maximum = if truthy(limit) { Some(py_float(limit)?) } else if slot { Some(width) } else { None };
        let tool = self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
            wanted: wanted.cloned(),
            maximum,
            wall: top - floor,
            depth: top - floor,
            ..Default::default()
        })?;
        let full = slot && (width - tool.diameter()?).abs() < 0.01;
        let (tool, step, stepover) = self.roughing(&tool, &p, full)?;
        let r = tool.radius()?;
        // A zone that reaches the end of the part along the axis is open there: the cutter runs out past it.
        let mut start = if low <= self.low[ax(axis)] + 0.5 { low - r - 1.0 } else { low + r };
        let mut stop = if high >= self.high[ax(axis)] - 0.5 { high + r + 1.0 } else { high - r };
        // A round slot end (``round_ends``, a keyway end of radius half the width): the rows stop at the centre of the
        // end arc, and the cutter centre region adds a disc of radius (half width - tool radius) there.
        let mut rounds: StrSet = StrSet::new();
        if slot {
            for item in as_list(get(&p, "round_ends")) {
                rounds.insert(py_str(item));
            }
        }
        if rounds.contains("low") && start > low - EPS {
            start = low + width / 2.0;
        }
        if rounds.contains("high") && stop < high + EPS {
            stop = high - width / 2.0;
        }
        let across = if slot { (ends[0] + r, ends[1] - r) } else { (ends[0] - r - 1.0, ends[1] + r + 1.0) };
        if across.1 < across.0 - EPS || stop < start - EPS {
            return Err(ScError::value_error("The cutter does not fit the milling region."));
        }
        let middle = if across.1 < across.0 + EPS {
            ((across.0 + across.1) / 2.0, (across.0 + across.1) / 2.0)
        } else {
            across
        };
        let span = (start, pmax(stop, start));
        let plane = |along_axis: f64, across_value: f64| -> Pt {
            let at = |k: char| if k == axis { along_axis } else { across_value };
            (at(u), at(v))
        };
        let corners = [plane(span.0, middle.0), plane(span.1, middle.1)];
        let mut region = rc(shapely::box_(
            pmin(corners[0].0, corners[1].0),
            pmin(corners[0].1, corners[1].1),
            pmax(corners[0].0, corners[1].0),
            pmax(corners[0].1, corners[1].1),
            true,
        )?);
        let end_radius = width / 2.0 - r;
        if !rounds.is_empty() && end_radius > EPS {
            let centre_across = (ends[0] + ends[1]) / 2.0;
            let mut parts = vec![region.clone()];
            for (name, value) in [("low", span.0), ("high", span.1)] {
                if rounds.contains(name) {
                    let c = plane(value, centre_across);
                    parts.push(rc(rc(Geometry::point(c.0, c.1)?).buffer(end_radius, (16) as i32, Cap::Round, Join::Round, 5.0)?));
                }
            }
            region = geo::unary_union(&parts)?;
        }
        // The first row of a raster, or the one line of a slot, cuts with the whole diameter.
        let material = if other == v { ends[0] } else { low };
        let this = &*self;
        let path = Self::rows_built(|split, passes| {
            let mut path = this.path("profile_pocket", &selector, &tool)?;
            path.set_engagement(tool.diameter()?, pmin(step, top - floor));
            if region.area()? > EPS {
                this.rows_path(&mut path, &tool, step)?;
                path.split_rows = split;
                path.slot_passes = passes;
            }
            let mut previous = top;
            for z in levels(top, floor, step)? {
                path.level_top = Some(previous);
                if region.area()? <= EPS {
                    // One line: the slot as wide as the cutter, or one row along the axis.
                    path.chain(&[corners[0], corners[1]], z, false, None, None)?;
                } else {
                    this.raster(&mut path, &region, z, stepover, Some(material))?;
                }
                previous = z;
            }
            Ok(path)
        })?;
        let mut path = path;
        Ok(if !path.moves.is_empty() { vec![path.finish()?] } else { vec![] })
    }

    /// Non-gouging 2D open 90-degree arc contours for vertical-flange outer corner rounds (`approach == "side_corner"`).
    /// Steps axially by `ap` and radially inward from the square corner apex by `ae`, with lead-in and lead-out
    /// strictly in air outside the flange edges. Never emits a closed 360-degree circle.
    pub fn side_corner_profile(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = params_or_empty(op);
        let selector = selector_of(&p, "face_selector", "");
        let (u, v, normal, sign) = face_axes(&selector)?;
        let corners = as_list(get(&p, "corners"));
        if corners.is_empty() {
            return Err(ScError::value_error("The side-corner contour has no corners."));
        }
        let mut wall = real_number(get(&p, "length")).unwrap_or(0.0);
        for corner in corners {
            let span = as_list(get(corner, "span"));
            if span.len() == 2 {
                let h = (py_float(&span[1])? - py_float(&span[0])?).abs();
                wall = pmax(wall, h);
            }
        }
        if wall <= EPS {
            return Err(ScError::value_error("The side-corner contour has no wall height."));
        }
        let depth = real_number(get(&p, "depth"))
            .or_else(|| real_number(get(&p, "max_depth")))
            .unwrap_or(wall);
        let tool = self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
            wanted: wanted.cloned(),
            wall,
            depth: pmax(depth, wall),
            ..Default::default()
        })?;
        let (tool, step, stepover) = self.roughing(&tool, &p, false)?;
        let r = tool.radius()?;
        let lead = pmax(2.0, r * 0.5);
        let mut path = self.path("profile_contour", &selector, &tool)?;
        let mut max_ae = 0.0f64;
        let mut max_ap = 0.0f64;
        let cu_origin = self.centre_of_axis(u)?;
        let cv_origin = self.centre_of_axis(v)?;
        let normal_origin = self.centre_of_axis(normal)?;
        let sign_f = sign as f64;

        struct CornerRec {
            cu: f64,
            cv: f64,
            radius: f64,
            du: f64,
            dv: f64,
            top: f64,
            floor: f64,
            ax_lo: f64,
            ax_hi: f64,
        }
        let mut corner_recs: Vec<CornerRec> = Vec::new();

        for corner in corners {
            let cu = number(get(corner, "cu"), "corner u", false)? - cu_origin;
            let cv = number(get(corner, "cv"), "corner v", false)? - cv_origin;
            let radius = number(get(corner, "radius_mm"), "corner radius", true)?;
            let du = number(get(corner, "du"), "corner du", false)?;
            let dv = number(get(corner, "dv"), "corner dv", false)?;
            let span = as_list(get(corner, "span"));
            if span.len() != 2 {
                return Err(ScError::value_error("The side-corner contour needs a 2-element axial span."));
            }
            let s0 = py_float(&span[0])?;
            let s1 = py_float(&span[1])?;
            let a0 = sign_f * (s0 - normal_origin);
            let a1 = sign_f * (s1 - normal_origin);
            let top = pmax(a0, a1);
            let floor = pmin(a0, a1);
            if top - floor <= EPS {
                continue;
            }
            corner_recs.push(CornerRec {
                cu,
                cv,
                radius,
                du,
                dv,
                top,
                floor,
                ax_lo: pmin(s0, s1),
                ax_hi: pmax(s0, s1),
            });
            let spandrel_depth = radius * (2.0f64.sqrt() - 1.0);
            let radial_passes = std::cmp::max(1, py_ceil(spandrel_depth / pmax(stepover, 0.05) - 1e-9)?);
            let pass_ae = pmin(spandrel_depth / radial_passes as f64, tool.diameter()?);
            max_ae = pmax(max_ae, pass_ae);
            let z_levels = levels(top, floor, step)?;
            if !z_levels.is_empty() {
                max_ap = pmax(max_ap, (top - floor) / z_levels.len() as f64);
            }
            let ccw_uv = (du * dv) > 0.0;
            // `milling_nc_post`, `milling_program_check`, and `clearnc_milling` flip `<Z`
            // automatically and interpret side-axis (`±X`, `±Y`) `arc_direction` in setup-local
            // XY (`FRAMES`). `<X` and `>Y` have Jacobian det -1 from `(u, v)` to setup XY.
            let flip_side = (normal == 'x' && sign < 0) || (normal == 'y' && sign > 0);
            let arc_dir = if ccw_uv ^ flip_side { "ccw" } else { "cw" };
            let mut previous = top;
            for z in z_levels {
                path.level_top = Some(previous);
                for pass_idx in 1..=radial_passes {
                    let extra = spandrel_depth * (radial_passes - pass_idx) as f64 / radial_passes as f64;
                    let r_pass = radius + r + extra;
                    let lead_in = (cu + du * (r_pass + lead), cv);
                    let arc_start = (cu + du * r_pass, cv);
                    let arc_end = (cu, cv + dv * r_pass);
                    let lead_out = (cu, cv + dv * (r_pass + lead));
                    if let Some(last) = path.moves.last() {
                        let l = path.local(get(last, "position"));
                        let safe = path.safe;
                        path.r#move("retract", (l.0, l.1, safe), None, None, None)?;
                    }
                    let safe = path.safe;
                    path.r#move("rapid", (lead_in.0, lead_in.1, safe), None, None, None)?;
                    path.r#move("plunge", (lead_in.0, lead_in.1, z), None, None, None)?;
                    path.r#move("feed", (arc_start.0, arc_start.1, z), None, None, None)?;
                    path.r#move("arc", (arc_end.0, arc_end.1, z), None, Some((cu, cv, z)), Some(arc_dir))?;
                    path.r#move("feed", (lead_out.0, lead_out.1, z), None, None, None)?;
                }
                previous = z;
            }
        }
        if path.moves.is_empty() {
            return Ok(vec![]);
        }
        path.set_engagement(pmax(max_ae, 0.05), pmax(max_ap, 0.05));
        let mut done = path.finish()?;
        // Attach exact 3D corner-arc metadata so ClearNC lowers symmetric flange corner pairs
        // directly to native `profile_outside` (rounded rect + partial `sides`) with zero raw moves.
        if !corner_recs.is_empty() {
            let u_s = u.to_string();
            let v_s = v.to_string();
            let n_s = normal.to_string();
            let all_faces = as_list(get(&self.part, "faces"));
            let mut connecting_wall_clear = false;
            if corner_recs.len() == 2
                && (corner_recs[0].radius - corner_recs[1].radius).abs() <= 0.05
                && (corner_recs[0].top - corner_recs[1].top).abs() <= 0.05
                && (corner_recs[0].floor - corner_recs[1].floor).abs() <= 0.05
            {
                let (c0, c1) = (&corner_recs[0], &corner_recs[1]);
                let rad = c0.radius;
                let ax_lo = pmin(c0.ax_lo, c1.ax_lo);
                let ax_hi = pmax(c0.ax_hi, c1.ax_hi);
                if (c0.cv - c1.cv).abs() <= 0.05
                    && (c0.dv - c1.dv).abs() <= 0.05
                    && (c0.du + c1.du).abs() <= 0.05
                {
                    // Pair shares a V wall (`v = cv + dv * r`) spanning `[u_min, u_max]`.
                    let u_lo_p = pmin(c0.cu, c1.cu) + cu_origin - rad;
                    let u_hi_p = pmax(c0.cu, c1.cu) + cu_origin + rad;
                    let v_wall_p = c0.cv + c0.dv * rad + cv_origin;
                    let mut obstructed = false;
                    for face in all_faces {
                        if !is_dict(face) {
                            continue;
                        }
                        let fb = get(face, "bbox");
                        let (Some(fa0), Some(fa1), Some(fu0), Some(fu1), Some(fv0), Some(fv1)) = (
                            real_number(get(fb, &format!("{n_s}_min"))),
                            real_number(get(fb, &format!("{n_s}_max"))),
                            real_number(get(fb, &format!("{u_s}_min"))),
                            real_number(get(fb, &format!("{u_s}_max"))),
                            real_number(get(fb, &format!("{v_s}_min"))),
                            real_number(get(fb, &format!("{v_s}_max"))),
                        ) else {
                            continue;
                        };
                        if fa1 <= ax_lo + 0.15 || fa0 >= ax_hi - 0.15 {
                            continue;
                        }
                        if fu1 <= u_lo_p + 0.15 || fu0 >= u_hi_p - 0.15 {
                            continue;
                        }
                        if (c0.dv > 0.0 && fv1 > v_wall_p + 0.15)
                            || (c0.dv < 0.0 && fv0 < v_wall_p - 0.15)
                        {
                            obstructed = true;
                            break;
                        }
                    }
                    connecting_wall_clear = !obstructed;
                } else if (c0.cu - c1.cu).abs() <= 0.05
                    && (c0.du - c1.du).abs() <= 0.05
                    && (c0.dv + c1.dv).abs() <= 0.05
                {
                    // Pair shares a U wall (`u = cu + du * r`) spanning `[v_min, v_max]`.
                    let v_lo_p = pmin(c0.cv, c1.cv) + cv_origin - rad;
                    let v_hi_p = pmax(c0.cv, c1.cv) + cv_origin + rad;
                    let u_wall_p = c0.cu + c0.du * rad + cu_origin;
                    let mut obstructed = false;
                    for face in all_faces {
                        if !is_dict(face) {
                            continue;
                        }
                        let fb = get(face, "bbox");
                        let (Some(fa0), Some(fa1), Some(fu0), Some(fu1), Some(fv0), Some(fv1)) = (
                            real_number(get(fb, &format!("{n_s}_min"))),
                            real_number(get(fb, &format!("{n_s}_max"))),
                            real_number(get(fb, &format!("{u_s}_min"))),
                            real_number(get(fb, &format!("{u_s}_max"))),
                            real_number(get(fb, &format!("{v_s}_min"))),
                            real_number(get(fb, &format!("{v_s}_max"))),
                        ) else {
                            continue;
                        };
                        if fa1 <= ax_lo + 0.15 || fa0 >= ax_hi - 0.15 {
                            continue;
                        }
                        if fv1 <= v_lo_p + 0.15 || fv0 >= v_hi_p - 0.15 {
                            continue;
                        }
                        if (c0.du > 0.0 && fu1 > u_wall_p + 0.15)
                            || (c0.du < 0.0 && fu0 < u_wall_p - 0.15)
                        {
                            obstructed = true;
                            break;
                        }
                    }
                    connecting_wall_clear = !obstructed;
                }
            } else if corner_recs.len() == 4 {
                connecting_wall_clear = true;
            }
            let corners_json: Vec<Value> = corner_recs
                .iter()
                .map(|c| {
                    let center_w = path.world((c.cu, c.cv, c.top));
                    let apex_w = path.world((c.cu + c.du * c.radius, c.cv + c.dv * c.radius, c.top));
                    let floor_w = path.world((c.cu, c.cv, c.floor));
                    json!({
                        "center_pt": [fnum(center_w[0]), fnum(center_w[1]), fnum(center_w[2])],
                        "apex_pt": [fnum(apex_w[0]), fnum(apex_w[1]), fnum(apex_w[2])],
                        "floor_pt": [fnum(floor_w[0]), fnum(floor_w[1]), fnum(floor_w[2])],
                        "radius_mm": fnum(py_round(c.radius, 4)),
                    })
                })
                .collect();
            let mut sc_meta = JsonMap::new();
            sc_meta.insert("corners".into(), Value::Array(corners_json));
            sc_meta.insert("connecting_wall_clear".into(), json!(connecting_wall_clear));
            sc_meta.insert("step_over_mm".into(), fnum(py_round(stepover, 4)));
            sc_meta.insert("step_down_mm".into(), fnum(py_round(step, 4)));
            // Also record part bounding box corners in UV at `top` so rounded rect spans full flange cleanly.
            let dims = get(&self.part, "dimensions");
            if let (Some(u0), Some(u1), Some(v0), Some(v1)) = (
                real_number(get(dims, &format!("{u_s}_min"))),
                real_number(get(dims, &format!("{u_s}_max"))),
                real_number(get(dims, &format!("{v_s}_min"))),
                real_number(get(dims, &format!("{v_s}_max"))),
            ) {
                let top_ref = corner_recs[0].top;
                let p_min = path.world((u0 - cu_origin, v0 - cv_origin, top_ref));
                let p_max = path.world((u1 - cu_origin, v1 - cv_origin, top_ref));
                sc_meta.insert("part_uv_min_pt".into(), json!([fnum(p_min[0]), fnum(p_min[1]), fnum(p_min[2])]));
                sc_meta.insert("part_uv_max_pt".into(), json!([fnum(p_max[0]), fnum(p_max[1]), fnum(p_max[2])]));
            }
            if let Some(meta) = done.pointer_mut("/toolpath/metadata") {
                set_key(meta, "side_corners", Value::Object(sc_meta));
            }
        }
        Ok(vec![done])
    }

    /// 2.5D side-axis open-pocket clearing for extruded sloped planar walls (`approach == "side_profile"`),
    /// e.g. a 57° L-bracket gusset hypotenuse whose normal is perpendicular to `±X` (`nx ≈ 0`).
    /// Clips the stock rectangle in `(u, v)` to the air side of the sloped plane and its bounding
    /// walls, verifies zero gouging against other part faces, emits calibrated raster moves, and
    /// attaches the exact 3D waste boundary + `open_sides: "auto"` for native ClearNC `level_rough`.
    pub fn side_extruded_profile(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = params_or_empty(op);
        let selector = selector_of(&p, "face_selector", "");
        let (u, v, normal, sign) = face_axes(&selector)?;
        let (stock_2d, stock_top_local, _) = self.bounds(&selector)?;
        let (su0_c, sv0_c, su1_c, sv1_c) = stock_2d.bounds()?;
        let cu = self.centre_of_axis(u)?;
        let cv = self.centre_of_axis(v)?;
        let along = self.centre_of_axis(normal)?;
        let sign_f = sign as f64;
        let two_sided = truthy(get(&p, "two_sided"));

        let mut target_ids: StrSet = StrSet::new();
        for item in as_list(get(&p, "faces")) {
            if is_dict(item) && truthy(get(item, "id")) {
                target_ids.insert(py_str(get(item, "id")));
            }
        }
        if target_ids.is_empty() {
            return Ok(vec![]);
        }
        let all_faces: Vec<Value> = as_list(get(&self.part, "faces")).to_vec();
        let u_s = u.to_string();
        let v_s = v.to_string();
        let n_s = normal.to_string();
        let u_idx = ax(u);
        let v_idx = ax(v);

        let mut sloped_targets: Vec<&Value> = Vec::new();
        for f in &all_faces {
            if !is_dict(f) || !target_ids.contains(&py_str(get(f, "id"))) {
                continue;
            }
            if get(f, "type") != &json!("plane") {
                continue;
            }
            let norm = or(get(f, "outward_normal"), get(f, "normal"));
            let (Some(nn), Some(nu), Some(nv)) = (
                real_number(get(norm, &n_s)),
                real_number(get(norm, &u_s)),
                real_number(get(norm, &v_s)),
            ) else {
                continue;
            };
            let nlen = (nn * nn + nu * nu + nv * nv).sqrt();
            if nlen <= 1e-9 {
                continue;
            }
            let (nn, nu, nv) = (nn / nlen, nu / nlen, nv / nlen);
            // Strictly 2D-extruded sloped plane along `normal`: |n_normal| <= 0.02 and oblique in (u, v).
            if nn.abs() <= 0.02 && nu.abs() > 0.05 && nv.abs() > 0.05 {
                sloped_targets.push(f);
            }
        }
        if sloped_targets.is_empty() {
            // Non-planar side-profile gap ops (e.g. cylindrical root fillets) remain analytical-only.
            return Ok(vec![]);
        }

        let clip_halfplane = |poly: Vec<Pt>, a: f64, b: f64, c: f64| -> Vec<Pt> {
            if poly.len() < 3 {
                return vec![];
            }
            let mut out = Vec::with_capacity(poly.len() + 1);
            let n = poly.len();
            for i in 0..n {
                let p0 = poly[i];
                let p1 = poly[(i + 1) % n];
                let d0 = a * p0.0 + b * p0.1 + c;
                let d1 = a * p1.0 + b * p1.1 + c;
                let in0 = d0 >= -1e-6;
                let in1 = d1 >= -1e-6;
                if in0 {
                    out.push(p0);
                }
                if in0 != in1 {
                    let denom = d0 - d1;
                    if denom.abs() > 1e-12 {
                        let t = (d0 / denom).clamp(0.0, 1.0);
                        out.push((p0.0 + t * (p1.0 - p0.0), p0.1 + t * (p1.1 - p0.1)));
                    }
                }
            }
            out
        };

        let mut results: Vec<Value> = Vec::new();
        let plan_stock = get(&self.plan, "stock");
        let stock_dim = |ch: char| -> Option<f64> {
            let k = match ch {
                'x' => "length",
                'y' => "width",
                _ => "height",
            };
            real_number(get(plan_stock, k))
        };
        let raw_half_u = stock_dim(u).map(|d| d * 0.5).unwrap_or(0.5 * (su1_c - su0_c));
        let raw_half_v = stock_dim(v).map(|d| d * 0.5).unwrap_or(0.5 * (sv1_c - sv0_c));
        let stock_u_lo = (-raw_half_u).min(su0_c) + cu;
        let stock_u_hi = raw_half_u.max(su1_c) + cu;
        let stock_v_lo = (-raw_half_v).min(sv0_c) + cv;
        let stock_v_hi = raw_half_v.max(sv1_c) + cv;
        let stock_entry_cad = along + sign_f * stock_top_local;

        for face in sloped_targets {
            let fbox = get(face, "bbox");
            let (Some(ax_min), Some(ax_max), Some(fu_min), Some(fu_max), Some(fv_min), Some(fv_max)) = (
                real_number(get(fbox, &format!("{n_s}_min"))),
                real_number(get(fbox, &format!("{n_s}_max"))),
                real_number(get(fbox, &format!("{u_s}_min"))),
                real_number(get(fbox, &format!("{u_s}_max"))),
                real_number(get(fbox, &format!("{v_s}_min"))),
                real_number(get(fbox, &format!("{v_s}_max"))),
            ) else {
                continue;
            };
            let norm = or(get(face, "outward_normal"), get(face, "normal"));
            let (nu_r, nv_r) = (
                real_number(get(norm, &u_s)).unwrap_or(0.0),
                real_number(get(norm, &v_s)).unwrap_or(0.0),
            );
            let n2_len = nu_r.hypot(nv_r);
            if n2_len <= 1e-9 {
                continue;
            }
            let (nu, nv) = (nu_r / n2_len, nv_r / n2_len);

            // Pick a reference point lying exactly on the flat sloped plane from its B-Rep loop vertices.
            let mut sum_u = 0.0_f64;
            let mut sum_v = 0.0_f64;
            let mut cnt = 0usize;
            for lp in as_list(get(face, "loops")) {
                for pt in as_list(get(lp, "points_3d")) {
                    let arr = as_list(pt);
                    if arr.len() >= 3 {
                        if let (Some(pu), Some(pv)) = (real_number(&arr[u_idx]), real_number(&arr[v_idx])) {
                            sum_u += pu;
                            sum_v += pv;
                            cnt += 1;
                        }
                    }
                }
            }
            let (u0, v0) = if cnt > 0 {
                (sum_u / cnt as f64, sum_v / cnt as f64)
            } else {
                let ctr = get(face, "center");
                (
                    real_number(get(ctr, &u_s)).unwrap_or(0.5 * (fu_min + fu_max)),
                    real_number(get(ctr, &v_s)).unwrap_or(0.5 * (fv_min + fv_max)),
                )
            };

            let target_floor_cad = if two_sided {
                0.5 * (ax_min + ax_max)
            } else if sign > 0 {
                ax_min
            } else {
                ax_max
            };
            let floor_local = sign_f * (target_floor_cad - along);
            let top_local = stock_top_local;
            if top_local - floor_local <= EPS {
                continue;
            }

            // Clip raw stock rectangle in (u, v) to the air side of the sloped wall + its bounding walls.
            let mut poly = vec![
                (stock_u_lo, stock_v_lo),
                (stock_u_hi, stock_v_lo),
                (stock_u_hi, stock_v_hi),
                (stock_u_lo, stock_v_hi),
            ];
            if nu > 0.01 {
                poly = clip_halfplane(poly, 1.0, 0.0, -fu_min);
            } else if nu < -0.01 {
                poly = clip_halfplane(poly, -1.0, 0.0, fu_max);
            }
            if nv > 0.01 {
                poly = clip_halfplane(poly, 0.0, 1.0, -fv_min);
            } else if nv < -0.01 {
                poly = clip_halfplane(poly, 0.0, -1.0, fv_max);
            }
            poly = clip_halfplane(poly, nu, nv, -(nu * u0 + nv * v0));
            if poly.len() < 3 {
                continue;
            }

            // Convert clipped waste polygon to centered (u, v) coordinates and validate non-empty area.
            let centered_pts: Vec<Pt> = poly.iter().map(|&(pu, pv)| (pu - cu, pv - cv)).collect();
            let mut ring_pts = centered_pts.clone();
            ring_pts.push(centered_pts[0]);
            let waste_geom = rc(Geometry::polygon(&ring_pts, &[])?);
            if waste_geom.is_empty()? || waste_geom.area()? <= 1.0 {
                continue;
            }

            // Gouge-safety check: ensure no solid part face intrudes strictly into `waste_geom`
            // within the axial cut span `(min_ax, max_ax)`.
            let span_lo = pmin(target_floor_cad, stock_entry_cad) + 0.15;
            let span_hi = pmax(target_floor_cad, stock_entry_cad) - 0.15;
            let inset_waste = offset(&waste_geom, -0.25)?;
            let mut gouges = false;
            if !inset_waste.is_empty()? {
                let fid = py_str(get(face, "id"));
                for other in &all_faces {
                    if !is_dict(other) || py_str(get(other, "id")) == fid {
                        continue;
                    }
                    let ob = get(other, "bbox");
                    let (Some(oa0), Some(oa1), Some(ou0), Some(ou1), Some(ov0), Some(ov1)) = (
                        real_number(get(ob, &format!("{n_s}_min"))),
                        real_number(get(ob, &format!("{n_s}_max"))),
                        real_number(get(ob, &format!("{u_s}_min"))),
                        real_number(get(ob, &format!("{u_s}_max"))),
                        real_number(get(ob, &format!("{v_s}_min"))),
                        real_number(get(ob, &format!("{v_s}_max"))),
                    ) else {
                        continue;
                    };
                    if oa1 <= span_lo || oa0 >= span_hi {
                        continue;
                    }
                    let obox = rc(shapely::box_(ou0 - cu, ov0 - cv, ou1 - cu, ov1 - cv, true)?);
                    if !obox.is_empty()? && obox.intersection(&inset_waste)?.area()? > 1.0 {
                        // Ignore planar walls that lie purely along the boundary of the sloped face
                        // (e.g. an end face whose bbox overlaps the sloped diagonal in XY).
                        if get(other, "type") == &json!("plane") {
                            let on = or(get(other, "outward_normal"), get(other, "normal"));
                            let on_n = real_number(get(on, &n_s)).unwrap_or(0.0);
                            if on_n.abs() > 0.98 {
                                // Check actual 2D loop polygon of this plane (not its AABB!) against `inset_waste`.
                                let mut loop_pts: Vec<Pt> = Vec::new();
                                if let Some(lp) = as_list(get(other, "loops")).first() {
                                    for pt in as_list(get(lp, "points_3d")) {
                                        let arr = as_list(pt);
                                        if arr.len() >= 3 {
                                            if let (Some(pu), Some(pv)) = (real_number(&arr[u_idx]), real_number(&arr[v_idx])) {
                                                loop_pts.push((pu - cu, pv - cv));
                                            }
                                        }
                                    }
                                }
                                if loop_pts.len() >= 3 {
                                    loop_pts.push(loop_pts[0]);
                                    if let Ok(opoly) = Geometry::polygon(&loop_pts, &[]) {
                                        if opoly.intersection(&inset_waste)?.area()? <= 0.5 {
                                            continue;
                                        }
                                    }
                                }
                            }
                        }
                        gouges = true;
                        break;
                    }
                }
            }
            if gouges {
                continue;
            }

            let cut_depth = top_local - floor_local;
            let wall_h = real_number(get(&p, "length")).unwrap_or(cut_depth);
            let tool = self.tool(op, END_MILL_TYPES, ToolArgs {
                wanted: self._largest_wanted(wanted, END_MILL_TYPES)?,
                wall: wall_h,
                depth: cut_depth,
                ..Default::default()
            })?;
            let (tool, step, stepover) = self.roughing(&tool, &p, false)?;
            let r = tool.radius()?;
            // Allow the cutter center to extend freely outside the open stock edges (`+u`/`+v` air).
            let outside_stock = rc(offset(&stock_2d, r * 2.0 + 4.0)?.difference(&stock_2d)?);
            let room = rc(waste_geom.union(&outside_stock)?);
            let allowed = offset(&room, -r - CHORD_MM)?;
            let centre_region = rc(allowed.intersection(&*offset(&waste_geom, r)?)?);
            if centre_region.is_empty()? || centre_region.area()? <= EPS {
                continue;
            }

            let mut path = self.path("level_rough", &selector, &tool)?;
            path.set_engagement(pmin(stepover, tool.diameter()?), pmin(step, cut_depth));
            let mut previous = top_local;
            for z in levels(top_local, floor_local, step)? {
                path.level_top = Some(previous);
                self.raster(&mut path, &centre_region, z, stepover, None)?;
                previous = z;
            }
            if path.moves.is_empty() {
                continue;
            }
            let mut done = path.finish()?;
            let bpts: Vec<Value> = centered_pts
                .iter()
                .map(|&(pu, pv)| {
                    let w = path.world((pu, pv, floor_local));
                    json!([fnum(w[0]), fnum(w[1]), fnum(w[2])])
                })
                .collect();
            let top_w = path.world((0.0, 0.0, top_local));
            if let Some(meta) = done.pointer_mut("/toolpath/metadata") {
                set_key(meta, "boundary", Value::Array(bpts));
                set_key(meta, "z_top_point", json!([fnum(top_w[0]), fnum(top_w[1]), fnum(top_w[2])]));
                set_key(meta, "step_over_mm", fnum(py_round(stepover, 4)));
                set_key(meta, "open_sides", json!("auto"));
            }
            results.push(done);
        }
        Ok(results)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.assume_made @ c6557de0b392
    pub fn assume_made(&mut self, op: &Value) -> ScResult<()> {
        let kind = op_type(op);
        if kind != "face_mill" && kind != "surface_mill" {
            return Ok(());
        }
        let p = params_or_empty(op);
        let selector = selector_of(&p, "face_selector", ">Z");
        let (_, top, _) = self.bounds(&selector)?;
        let floor = (|| -> ScResult<f64> {
            if kind == "surface_mill" {
                py_float(key(&p, "height_mm")?)
            } else if !get(&p, "target_plane_mm").is_null() {
                py_float(key(&p, "target_plane_mm")?)
            } else {
                Ok(top - py_float(key(&p, "depth")?)?)
            }
        })();
        let floor = match floor {
            Ok(f) => f,
            Err(e) if is_value_error(&e) || matches!(e, ScError::TypeError(_) | ScError::KeyError(_)) => return Ok(()),
            Err(e) => return Err(e),
        };
        if floor >= top - EPS {
            return Ok(());
        }
        let (_, _, axis, sign) = face_axes(&selector)?;
        if sign > 0 {
            self.high[ax(axis)] = floor;
        } else {
            self.low[ax(axis)] = -floor;
        }
        self.update_profile_bounds();
        self.remember_made(op, None);
        Ok(())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.pocket @ bb3a8f686c6c
    pub fn pocket(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = op_params(op).clone();
        let selector = selector_of(&p, "face_selector", ">Z");
        let (_, mut top, bottom) = self.bounds(&selector)?;
        // The default of ``p.get`` is evaluated first, as in Python.
        let default = if truthy(get(&p, "through")) {
            bottom
        } else {
            top - py_float(&get_or(&p, "depth", json!(0)))?
        };
        let floor = number(&get_or(&p, "floor_plane_mm", fnum(default)), "pocket floor", false)?;
        // The top of the material of a pocket by levels (the rough of a 3D cavity, d2o#2123: ``top_plane_mm``): the
        // levels cut only its band. The reach stays from the stock top (``reach_top``).
        let reach_top = top;
        if !get(&p, "top_plane_mm").is_null() {
            let band_top = number(key(&p, "top_plane_mm")?, "pocket top", false)?;
            if floor < band_top && band_top < top - EPS {
                top = band_top;
            }
        }
        let profile = {
            let given = get(&p, "profile");
            if truthy(given) {
                given.clone()
            } else {
                let mut m = JsonMap::new();
                m.insert("type".into(), json!(if op_type(op) == "keyway_milling" { "slot" } else { "rect" }));
                if let Some(d) = as_dict(&p) {
                    for (k, value) in d {
                        m.insert(k.clone(), value.clone());
                    }
                }
                Value::Object(m)
            }
        };
        let mut region = profile_region(&profile)?;
        for island in as_list(get(&p, "islands")) {
            region = rc(region.difference(&*profile_region(island)?)?);
        }
        // Clip out overhanging solid geometry strictly above the pocket floor (e.g. a bridging
        // boss spanning across a pocket) so 3-axis pocket clearing never gouges overhanging walls.
        let mut overhang_clipped = false;
        if !truthy(get(&p, "through")) {
            let (u_ax, v_ax, axis_name, side_sign) = face_axes(&selector)?;
            if let Ok(level) = self.level_frame() {
                let (frame, faces) = (&level.0, &level.1);
                let mut floor_face_opt: Option<&Value> = None;
                for fid_val in as_list(get(op, "feature_ids")) {
                    let fid = py_str(fid_val);
                    if let Some(f) = faces.get(&fid) {
                        if get_str(f, "type") == Some("plane") {
                            floor_face_opt = Some(f);
                            break;
                        }
                    }
                }
                if let Some(floor_face) = floor_face_opt {
                    let axis_str = axis_name.to_string();
                    if let Ok(tops) = crate::milling_step_document::_tops(floor_face, faces, &axis_str, side_sign) {
                        let cu = frame.origin[ax(u_ax)];
                        let cv = frame.origin[ax(v_ax)];
                        let orig_area = region.area().unwrap_or(0.0);
                        for (_, top_shape) in tops {
                            if let Ok(shifted) = top_shape.translate(-cu, -cv) {
                                if let Ok(diff) = region.difference(&shifted) {
                                    region = rc(diff);
                                }
                            }
                        }
                        if region.area().unwrap_or(0.0) + EPS < orig_area {
                            overhang_clipped = true;
                        }
                    }
                }
            }
        }
        if region.is_empty()? || region.area().unwrap_or(0.0) <= EPS {
            return Ok(vec![]);
        }
        // The narrow side as the review reads it (the step's length and width), else the box of the outline.
        // When overhanging geometry split/clipped the pocket into smaller lobes, compute `narrow`
        // from the actual clipped polygon components so tool selection fits the unobstructed lobes.
        let mut sizes: Vec<f64> = vec![];
        if !overhang_clipped {
            for name in ["length", "width"] {
                let value = get(&p, name);
                if is_number_not_bool(value) {
                    let x = value.as_f64().unwrap();
                    if x > 0.0 {
                        sizes.push(x);
                    }
                }
            }
        }
        let narrow = match pmin_iter(sizes.iter().copied()) {
            Some(n) => n,
            None => {
                let mut best_span: Option<f64> = None;
                for piece in polygons(&region)? {
                    if piece.area().unwrap_or(0.0) <= EPS {
                        continue;
                    }
                    let b = piece.bounds()?;
                    let s = pmin(b.2 - b.0, b.3 - b.1);
                    if s > EPS {
                        best_span = Some(match best_span {
                            Some(cur) => pmin(cur, s),
                            None => s,
                        });
                    }
                }
                match best_span {
                    Some(s) => s,
                    None => {
                        let b = region.bounds()?;
                        pmin(b.2 - b.0, b.3 - b.1)
                    }
                }
            }
        };
        let limit = if truthy(get(&p, "max_tool_diameter")) { Some(py_float(key(&p, "max_tool_diameter")?)?) } else { None };
        let box_data = get(&self.part, "bounding_box").clone();
        let part_faces = {
            let f = get(&self.part, "faces");
            if truthy(f) { f.clone() } else { json!([]) }
        };
        let local = if truthy(&box_data) { ext_pocket_reach(&p, &part_faces, &box_data)? } else { None };
        // On a turned part (round_bar), the wall height of a milled slot is its own depth (#2231).
        let mut wall_height = top - floor;
        let depth_value = get(&p, "depth");
        if matches!(get(get(&self.plan, "stock"), "stock_form"), Value::String(s) if s == "round_bar")
            && is_number_not_bool(depth_value)
            && depth_value.as_f64().unwrap() > EPS
        {
            wall_height = pmin(wall_height, depth_value.as_f64().unwrap());
        }
        let open_sides: Vec<String> = as_list(get(&p, "open_sides"))
            .iter()
            .filter_map(|v| v.as_str().map(|s| s.trim().to_lowercase()))
            .collect();
        let open_pos_x = open_sides.iter().any(|s| s == "+x");
        let open_neg_x = open_sides.iter().any(|s| s == "-x");
        let open_pos_y = open_sides.iter().any(|s| s == "+y");
        let open_neg_y = open_sides.iter().any(|s| s == "-y");
        let has_open_sides = open_pos_x || open_neg_x || open_pos_y || open_neg_y;
        let kind = op_type(op).to_string();
        let is_slot_kind = kind == "slot_mill" || kind == "keyway_milling";
        let pocket_constraint = if !has_open_sides {
            Some((narrow, is_slot_kind))
        } else {
            let b = region.bounds()?;
            let mut closed_spans: Vec<f64> = vec![];
            if !open_pos_x && !open_neg_x {
                closed_spans.push(b.2 - b.0);
            }
            if !open_pos_y && !open_neg_y {
                closed_spans.push(b.3 - b.1);
            }
            pmin_iter(closed_spans.into_iter()).map(|span| (span, is_slot_kind))
        };
        // Non-convex pocket cutter step-down loop: if the cutter sized from bbox width does not
        // fit inside the actual offset polygon (`centre.is_empty() && !slot`), retry with smaller
        // fitting end mills (`maximum = Some(prev_dia - 0.1)`) until one fits or none exist.
        let mut cur_max = limit;
        let mut ignore_op = false;
        let (tool, centre, slot) = loop {
            let candidate = self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
                wanted: if ignore_op { None } else { wanted.cloned() },
                maximum: cur_max,
                wall: wall_height,
                depth: reach_top - floor,
                local: local.clone(),
                pocket: pocket_constraint,
                ignore_op_tool: ignore_op,
                ..Default::default()
            })?;
            // For open-sided reliefs (e.g. raised housing pockets), extend `region` outward along each
            // open side so the cutter clears the full strip without crossing any closed wall and even
            // when the relief width is narrower than the end mill diameter.
            let effective_region = if has_open_sides {
                let r = candidate.radius()?;
                let pad = r + 0.5;
                let (mut x0, mut y0, mut x1, mut y1) = region.bounds()?;
                if open_neg_x && open_pos_x {
                    x0 -= pad;
                    x1 += pad;
                } else if open_neg_x {
                    x0 = pmin(x0 - pad, x1 - 2.0 * r - 0.2);
                } else if open_pos_x {
                    x1 = pmax(x1 + pad, x0 + 2.0 * r + 0.2);
                }
                if open_neg_y && open_pos_y {
                    y0 -= pad;
                    y1 += pad;
                } else if open_neg_y {
                    y0 = pmin(y0 - pad, y1 - 2.0 * r - 0.2);
                } else if open_pos_y {
                    y1 = pmax(y1 + pad, y0 + 2.0 * r + 0.2);
                }
                let ext_box = rc(shapely::box_(x0, y0, x1, y1, true)?);
                rc(region.union(&ext_box)?)
            } else {
                region.clone()
            };
            let centre_try = offset(&effective_region, -candidate.radius()?)?;
            // The cutter fills the width: one pass along the centre line with the whole diameter engaged.
            let slot_try = !has_open_sides
                && centre_try.is_empty()?
                && (narrow - candidate.diameter()?).abs() <= SLOT_WIDTH_TOLERANCE_MM;
            if !centre_try.is_empty()? || slot_try {
                break (candidate, centre_try, slot_try);
            }
            let prev_dia = candidate.diameter()?;
            if wanted.is_some() || prev_dia <= 0.5 {
                break (candidate, centre_try, slot_try);
            }
            let next_max = prev_dia - 0.1;
            let has_smaller = self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
                wanted: None,
                maximum: Some(next_max),
                wall: wall_height,
                depth: reach_top - floor,
                local: local.clone(),
                pocket: pocket_constraint,
                ignore_op_tool: true,
                ..Default::default()
            });
            if has_smaller.is_err() {
                break (candidate, centre_try, slot_try);
            }
            cur_max = Some(next_max);
            ignore_op = true;
        };
        let chains = if slot { None } else { Self::rest_corner_chains(&region, &centre, &tool, &p)? };
        // A slot and a corner rest pass cut with the whole diameter: the feed and the pass depth of the full slot.
        let (tool, step, stepover) = self.roughing(&tool, &p, slot || chains.is_some())?;
        let this = &*self;
        let mut path = Self::rows_built(|split, passes| {
            let mut path = this.path("profile_pocket", &selector, &tool)?;
            // A slot, a corner rest pass and the first row of a raster cut with the whole diameter.
            path.set_engagement(tool.diameter()?, pmin(step, top - floor));
            if slot {
                let ends = slot_ends(&profile, &region, tool.radius()?)?;
                for z in levels(top, floor, step)? {
                    path.chain(&ends, z, false, None, None)?;
                }
            } else if let Some(chains) = &chains {
                // A corner rest step (``rest_from_diameter``) cuts only what the larger end mill left in the corners.
                for z in levels(top, floor, step)? {
                    for points in chains {
                        path.chain(points, z, false, None, None)?;
                    }
                }
            } else {
                // A closed pocket: the first row of each level is a full-width move; the other rows cut their spacing.
                this.rows_path(&mut path, &tool, step)?;
                path.split_rows = split;
                path.slot_passes = passes;
                let mut previous = top;
                for z in levels(top, floor, step)? {
                    path.level_top = Some(previous);
                    this.raster(&mut path, &centre, z, stepover, None)?;
                    previous = z;
                }
            }
            Ok(path)
        })?;
        Ok(if !path.moves.is_empty() { vec![path.finish()?] } else { vec![] })
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.rows_built @ 4d24ea98ffc4
    pub fn rows_built<F: FnMut(bool, bool) -> ScResult<Path>>(mut build: F) -> ScResult<Path> {
        let tries = [(true, true), (true, false), (false, false)];
        let mut last: Option<ScError> = None;
        for (split, passes) in tries {
            match build(split, passes) {
                Ok(path) => return Ok(path),
                Err(error) => {
                    if !is_value_error(&error) || !error.message().contains("move limit") || !split {
                        return Err(error);
                    }
                    last = Some(error);
                }
            }
        }
        // Unreachable: the last try has split False and raises above.
        Err(last.unwrap())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.rest_corner_chains @ a3c70a607024
    pub fn rest_corner_chains(region: &Geom, centre: &Geom, tool: &Tool, p: &Value) -> ScResult<Option<Vec<Vec<Pt>>>> {
        let previous = get(p, "rest_from_diameter");
        if !truthy(previous) || centre.is_empty()? {
            return Ok(None);
        }
        let big = py_float(previous)? / 2.0;
        let leftover = rc(region.difference(&*offset(&offset(region, -big)?, big)?)?);
        if leftover.is_empty()? || leftover.area()? <= EPS {
            return Ok(Some(vec![]));
        }
        // One contour pass clears a corner whose leftover is at most the end mill diameter wide. A wider leftover gets
        // one more contour for each half diameter of it.
        let width = big * (2f64.sqrt() - 1.0);
        let spacing = tool.radius()?;
        let extra = if width <= tool.diameter()? + EPS { 0 } else { py_ceil((width - tool.diameter()?) / spacing)? };
        if extra > 200 {
            return Ok(None);
        }
        let near = offset(&leftover, tool.radius()? + 0.5)?;
        let mut chains = vec![];
        for k in (0..=extra).rev() {
            let ring_region = if k == 0 { centre.clone() } else { offset(region, -(tool.radius()? + k as f64 * spacing))? };
            for poly in polygons(&ring_region)? {
                let mut rings = vec![exterior(&poly)?];
                rings.extend(interiors(&poly)?);
                for ring in rings {
                    let piece = rc(rc(Geometry::line_string(&ring.coords()?)?).intersection(&near)?);
                    for line in lines(&piece)? {
                        if line.length()? > EPS {
                            chains.push(line.coords()?);
                        }
                    }
                }
            }
        }
        Ok(Some(chains))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._has_later_envelope_rest @ 66a5ad851a0a
    pub fn _has_later_envelope_rest(&self, op: &Value, selector: &str) -> bool {
        // ``other is op``: the plan operations are values here, so the same operation is the equal value.
        let mut seen = false;
        let op_id = get(op, "id");
        for other in as_list(get(&self.plan, "operations")) {
            if !seen {
                let other_id = get(other, "id");
                if py_eq(other, op) || (truthy(other_id) && py_eq(other_id, op_id)) {
                    seen = true;
                }
                continue;
            }
            let other_params = params_or_empty(other);
            if op_type(other) == "finish_envelope"
                && selector_of(&other_params, "face_selector", ">Z") == selector
                && truthy(get(&other_params, "rest_from_diameter"))
            {
                return true;
            }
        }
        false
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._outside_rest_paths @ ea6f1d253ccb
    pub fn _outside_rest_paths(&mut self, op: &Value, selector: &str, stock: &Geom, region: &Geom, top: f64, floor: f64,
                               tool: &Tool, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = op_params(op).clone();
        let waste = rc(rc(stock.difference(region)?).buffer(0.0, (16) as i32, Cap::Round, Join::Round, 5.0)?);
        if waste.is_empty()? || waste.area()? <= EPS {
            return Ok(vec![]);
        }
        let around = rc(rc(stock.buffer(pmax(tool.diameter()?, 1.0) + 1.0, (16) as i32, Cap::Round, Join::Round, 5.0)?).difference(stock)?);
        let reached = ext_reachable(&waste, tool.radius()?, Some(&around))?;
        let rest = ext_without_slivers(&rc(waste.difference(&reached)?), None)?;
        if rest.area()? <= EPS {
            return Ok(vec![]);
        }
        let (_, stays) = ext_split_rest(&rest, &waste, tool.radius()?)?;
        if stays.area()? <= EPS {
            return Ok(vec![]);
        }
        let wanted_nonempty = matches!(wanted, Some(w) if !w.is_empty());
        let mut wanted_smaller = StrSet::new();
        if wanted_nonempty {
            for k in wanted.unwrap() {
                if let Some(row) = self.records.get(k) {
                    let d = float_or0(get(row, "diameter_mm"))?;
                    if kind_in(&native_kind(key(row, "tool_type")?), END_MILL_TYPES) && 0.0 < d && d < tool.diameter()? - EPS {
                        wanted_smaller.insert(k.clone());
                    }
                }
            }
        }
        let sizes: Vec<f64>;
        let pool: Option<StrSet>;
        if !wanted_smaller.is_empty() {
            let mut all = vec![];
            for k in &wanted_smaller {
                all.push(py_float(key(&self.records[k], "diameter_mm")?)?);
            }
            sizes = sorted_desc_unique(all);
            pool = Some(wanted_smaller.clone());
        } else if wanted_nonempty {
            return Ok(vec![]);
        } else {
            let mut listed = vec![];
            for item in as_list(get(&p, "rest_tools")) {
                listed.push(float_or0(get(item, "diameter_mm"))?);
            }
            if listed.is_empty() {
                let mut all = vec![];
                for row in self.records.values() {
                    if kind_in(&native_kind(key(row, "tool_type")?), END_MILL_TYPES) {
                        all.push(float_or0(get(row, "diameter_mm"))?);
                    }
                }
                listed = sorted_desc_unique(all);
            }
            let d = tool.diameter()?;
            sizes = sorted_desc_unique(listed.into_iter().filter(|x| EPS < *x && *x < d - EPS).collect());
            pool = None;
        }
        let mut eligible: Vec<(f64, Tool)> = vec![];
        for diameter in &sizes {
            let mut keys = StrSet::new();
            for (k, row) in &self.records {
                if kind_in(&native_kind(key(row, "tool_type")?), END_MILL_TYPES)
                    && pool.as_ref().map_or(true, |pl| pl.contains(k))
                    && (float_or0(get(row, "diameter_mm"))? - diameter).abs() <= 0.01
                {
                    keys.insert(k.clone());
                }
            }
            if keys.is_empty() {
                continue;
            }
            let candidate = match self.tool(op, END_MILL_TYPES, ToolArgs { wanted: Some(keys), wall: top - floor, depth: top - floor, ..Default::default() }) {
                Ok(c) => c,
                Err(e) if is_value_error(&e) => continue,
                Err(e) => return Err(e),
            };
            eligible.push((candidate.diameter()?, candidate));
        }
        if eligible.is_empty() {
            return Ok(vec![]);
        }
        let mut reach_cache: Vec<(f64, Geom)> = vec![];
        let mut reached_by = |radius: f64| -> ScResult<Geom> {
            if let Some((_, g)) = reach_cache.iter().find(|(r, _)| *r == radius) {
                return Ok(g.clone());
            }
            let g = ext_reachable(&waste, radius, Some(&around))?;
            reach_cache.push((radius, g.clone()));
            Ok(g)
        };
        let pieces: Vec<Geom> = try_filter(polygons(&stays)?, |piece| Ok(piece.area()? > EPS))?;
        let mut by_index: BTreeMap<usize, (Tool, Vec<Geom>)> = BTreeMap::new();
        let mut leftover_pieces = vec![];
        for piece in pieces {
            let mut cleared: Option<(usize, Tool, Geom)> = None;
            for (index, (diameter, candidate)) in eligible.iter().enumerate() {
                let more = rc(reached_by(diameter / 2.0)?.intersection(&piece)?);
                if more.area()? <= EPS {
                    continue;
                }
                let mut rem = ext_without_slivers(&rc(piece.difference(&more)?), None)?;
                if rem.area()? > EPS {
                    rem = ext_split_rest(&rem, &waste, diameter / 2.0)?.1;
                }
                if rem.area()? <= EPS {
                    cleared = Some((index, candidate.clone(), more));
                    break;
                }
            }
            if let Some((index, candidate, more)) = cleared {
                by_index.entry(index).or_insert_with(|| (candidate, vec![])).1.push(more);
            } else {
                leftover_pieces.push(piece);
            }
        }
        let mut rem_stays = if !leftover_pieces.is_empty() { geo::unary_union(&leftover_pieces)? } else { rc(Geometry::empty_polygon()?) };
        for (index, (diameter, candidate)) in eligible.iter().enumerate() {
            if rem_stays.area()? <= EPS {
                break;
            }
            let more = rc(reached_by(diameter / 2.0)?.intersection(&rem_stays)?);
            if more.area()? <= EPS {
                continue;
            }
            rem_stays = ext_without_slivers(&rc(rem_stays.difference(&more)?), None)?;
            if rem_stays.area()? > EPS {
                rem_stays = ext_split_rest(&rem_stays, &waste, diameter / 2.0)?.1;
            }
            by_index.entry(index).or_insert_with(|| (candidate.clone(), vec![])).1.push(more);
        }
        let mut results = vec![];
        let (_, _, axis, _) = face_axes(selector)?;
        for (_, (small_base, shapes)) in by_index {
            let more = rc(geo::unary_union(&shapes)?.buffer(0.0, (16) as i32, Cap::Round, Join::Round, 5.0)?);
            if more.area()? <= EPS {
                continue;
            }
            let clearance = self.profile_clearance(selector, floor, small_base.radius()?)?;
            let (small, small_step, small_over) = self.roughing(&small_base, &p, false)?;
            let mut distances = vec![];
            for poly in polygons(&more)? {
                for (x, y) in poly.exterior_coords()? {
                    distances.push(rc(Geometry::point(x, y)?).distance(region)?);
                }
            }
            let d_more = pmax_iter(distances).unwrap_or(small.radius()?);
            let radial = std::cmp::max(1, py_ceil(pmax(d_more - small.radius()?, 0.0) / small_over)? + 1);
            if radial > MAX_LEVELS {
                return Err(ScError::value_error("The outside profile rest pass exceeds the radial-pass limit."));
            }
            let mut contours = vec![];
            for i in (0..radial).rev() {
                contours.push(offset(region, small.radius()? + i as f64 * small_over)?);
            }
            let near_more = offset(&more, small.radius()? + 0.5)?;
            let mut chains: Vec<Vec<Pt>> = vec![];
            for contour in &contours {
                for poly in polygons(contour)? {
                    if exterior(&poly)?.distance(stock)? > small.radius()? + EPS {
                        continue;
                    }
                    let trimmed = if !clearance.0.is_empty()? || !clearance.1.is_empty() {
                        Self::rest_chains(&exterior(&poly)?, &clearance, axis == 'z')?
                    } else {
                        vec![poly.exterior_coords()?]
                    };
                    for points in trimmed {
                        if points.len() >= 2 && rc(Geometry::line_string(&points)?).intersects(&near_more)? {
                            chains.push(points);
                        }
                    }
                }
            }
            let swept = if !chains.is_empty() {
                geo::unary_union(&chains
                    .iter()
                    .map(|pts| Ok(rc(Geometry::line_string(pts)?.buffer(small.radius().unwrap_or(0.0), 16, Cap::Round, Join::Round, 5.0)?)))
                    .collect::<ScResult<Vec<_>>>()?)?
            } else {
                rc(Geometry::empty_polygon()?)
            };
            let uncovered = ext_without_slivers(&rc(more.difference(&swept)?), None)?;
            let mut slot_chains: Vec<Vec<Pt>> = vec![];
            if uncovered.area()? > EPS {
                let room = rc(waste.union(&around)?);
                let fit = pmax(small.radius()? - FIT_MM, EPS);
                let allowed = rc(rc(room.buffer(-fit, (16) as i32, Cap::Round, Join::Round, 5.0)?).intersection(&uncovered)?);
                for strip in polygons(&allowed)? {
                    if strip.area()? <= EPS {
                        continue;
                    }
                    let rect = minimum_rotated_rectangle(&strip)?;
                    if !rect.is_polygon() {
                        return Err(ScError::AttributeError(format!("'{}' object has no attribute 'exterior'", rect.geom_type())));
                    }
                    let coords: Vec<Pt> = rect.exterior_coords()?.into_iter().take(4).collect();
                    if coords.len() != 4 {
                        continue;
                    }
                    let e0 = py_dist2(coords[0], coords[1]);
                    let e1 = py_dist2(coords[1], coords[2]);
                    let (mut m0, mut m1) = if e0 <= e1 {
                        (((coords[0].0 + coords[1].0) / 2.0, (coords[0].1 + coords[1].1) / 2.0),
                         ((coords[2].0 + coords[3].0) / 2.0, (coords[2].1 + coords[3].1) / 2.0))
                    } else {
                        (((coords[1].0 + coords[2].0) / 2.0, (coords[1].1 + coords[2].1) / 2.0),
                         ((coords[3].0 + coords[0].0) / 2.0, (coords[3].1 + coords[0].1) / 2.0))
                    };
                    let length = py_dist2(m0, m1);
                    if length <= EPS {
                        continue;
                    }
                    if !clearance.0.is_empty()?
                        && rc(Geometry::point(m1.0, m1.1)?).distance(&clearance.0)? < rc(Geometry::point(m0.0, m0.1)?).distance(&clearance.0)?
                    {
                        std::mem::swap(&mut m0, &mut m1);
                    }
                    let (ux, uy) = ((m0.0 - m1.0) / length, (m0.1 - m1.1) / length);
                    // Pull the blind end back by FIT_MM, and extend the open mouth end into the already-cleared zone.
                    m1 = (m1.0 + ux * FIT_MM, m1.1 + uy * FIT_MM);
                    let extended = (m0.0 + ux * small.radius()?, m0.1 + uy * small.radius()?);
                    let min_clear = pmax(small.radius()? - FIT_MM - 0.002, EPS);
                    if rc(Geometry::line_string(&[extended, m1])?).distance(region)? >= min_clear {
                        m0 = extended;
                    }
                    if rc(Geometry::line_string(&[m0, m1])?).distance(region)? >= min_clear {
                        slot_chains.push(vec![m0, m1]);
                    }
                }
            }
            if !slot_chains.is_empty() && !chains.is_empty() {
                let r = small.radius()?;
                let slot_swept = geo::unary_union(&slot_chains
                    .iter()
                    .map(|pts| Ok(rc(Geometry::line_string(pts)?.buffer(r, 16, Cap::Round, Join::Round, 5.0)?)))
                    .collect::<ScResult<Vec<_>>>()?)?;
                if ext_without_slivers(&rc(more.difference(&slot_swept)?), None)?.area()? <= EPS {
                    chains = vec![];
                }
            }
            if !chains.is_empty() {
                let mut small_path = self.path("profile_contour", selector, &small)?;
                small_path.set_engagement(pmin(small_over, small.diameter()?), pmin(small_step, top - floor));
                for z in levels(top, floor, small_step)? {
                    for points in &chains {
                        small_path.chain(points, z, false, None, None)?;
                    }
                }
                if !small_path.moves.is_empty() {
                    results.push(small_path.finish()?);
                    self.remember_profile(&small_path, floor)?;
                }
            }
            if !slot_chains.is_empty() {
                let (slot_tool, slot_step, _) = self.roughing(&small_base, &p, true)?;
                let mut slot_path = self.path("profile_contour", selector, &slot_tool)?;
                slot_path.set_engagement(slot_tool.diameter()?, pmin(slot_step, top - floor));
                for z in levels(top, floor, slot_step)? {
                    for points in &slot_chains {
                        slot_path.chain(points, z, false, None, None)?;
                    }
                }
                if !slot_path.moves.is_empty() {
                    results.push(slot_path.finish()?);
                    self.remember_profile(&slot_path, floor)?;
                }
            }
        }
        Ok(results)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.outside @ 0b418afa227a
    pub fn outside(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = op_params(op).clone();
        let kind = op_type(op).to_string();
        let selector = selector_of(&p, "face_selector", ">Z");
        let (stock, top, bottom) = self.bounds(&selector)?;
        let floor = if kind == "profile_contour" || truthy(get(&p, "two_sided")) || !truthy(&get_or(&p, "through", json!(true))) {
            top - number(get(&p, "depth"), "profile depth", true)?
        } else {
            bottom
        };
        let region = profile_region(key(&p, "profile")?)?;
        let tool = self.tool(op, END_MILL_TYPES, ToolArgs {
            wanted: self._largest_wanted(wanted, END_MILL_TYPES)?,
            maximum: opt_num(get(&p, "max_tool_diameter"))?,
            wall: top - floor,
            depth: top - floor,
            ..Default::default()
        })?;
        // An explicit contour (``profile_contour``) cuts the cutter channel in the stock: the whole diameter. Each
        // contour of an outside profile from the stock edge in takes at most one step-over of material.
        let channel = kind == "profile_contour";
        let (tool, step, stepover) = self.roughing(&tool, &p, channel)?;
        let mut path = self.path("profile_contour", &selector, &tool)?;
        path.set_engagement(if channel { tool.diameter()? } else { pmin(stepover, tool.diameter()?) }, pmin(step, top - floor));
        let mut distances = vec![];
        for (x, y) in stock.exterior_coords()? {
            distances.push(rc(Geometry::point(x, y)?).distance(&region)?);
        }
        let d = pmax_iter(distances).ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
        let radial = std::cmp::max(1, py_ceil(d / stepover)?);
        if radial > MAX_LEVELS {
            return Err(ScError::value_error("The outside profile exceeds the radial-pass limit."));
        }
        let contours = if kind == "profile_contour" {
            let inside = matches!(get(&p, "side"), Value::String(s) if s == "inside");
            vec![offset(&region, if inside { -tool.radius()? } else { tool.radius()? })?]
        } else {
            let mut c = vec![];
            for i in (0..radial).rev() {
                c.push(offset(&region, tool.radius()? + i as f64 * stepover)?);
            }
            c
        };
        let clearance = if truthy(get(&p, "rest_from_diameter")) && kind != "profile_contour" {
            Some(self.profile_clearance(&selector, floor, tool.radius()?)?)
        } else {
            None
        };
        let mut chains: Vec<Vec<Pt>> = vec![];
        for contour in &contours {
            for poly in polygons(contour)? {
                // Only the cutter-width channel is cleared. Never discard an uncut outer solid.
                if kind == "profile_contour" || exterior(&poly)?.distance(&stock)? <= tool.radius()? + EPS {
                    match &clearance {
                        Some(c) if !c.0.is_empty()? || !c.1.is_empty() => {
                            chains.extend(Self::rest_chains(&exterior(&poly)?, c, path.axis == 'z')?);
                        }
                        _ => chains.push(poly.exterior_coords()?),
                    }
                }
            }
        }
        for z in levels(top, floor, step)? {
            for points in &chains {
                path.chain(points, z, false, None, None)?;
            }
        }
        let mut result = if !path.moves.is_empty() { vec![path.finish()?] } else { vec![] };
        if kind != "profile_contour" {
            self.remember_profile(&path, floor)?;
            if kind == "finish_envelope" && !self._has_later_envelope_rest(op, &selector) {
                result.extend(self._outside_rest_paths(op, &selector, &stock, &region, top, floor, &tool, wanted)?);
            }
            let (u, v, axis, sign) = face_axes(&selector)?;
            let band_key = (axis, normalize_key(&region)?);
            let entry = self.profile_bands.entry(band_key).or_insert_with(|| ProfileBand { u, v, region: region.clone(), bands: vec![] });
            let (a, b) = (sign as f64 * floor, sign as f64 * top);
            entry.bands.push(if b < a { (b, a) } else { (a, b) });
            self.update_profile_bounds();
        }
        Ok(result)
    }

    /// The circle points of a bore ring: `[(x + r cos(2 pi j / n), y + r sin(2 pi j / n)) for j in range(n + 1)]`.
    fn ring_points(x: f64, y: f64, r: f64, n: i64) -> Vec<Pt> {
        let pi = std::f64::consts::PI;
        (0..=n)
            .map(|j| (x + r * (2.0 * pi * j as f64 / n as f64).cos(), y + r * (2.0 * pi * j as f64 / n as f64).sin()))
            .collect()
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.hole @ 3c53c1738e43
    pub fn hole(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = op_params(op).clone();
        let kind = op_type(op).to_string();
        let mut results: Vec<Value> = vec![];
        let holes: Vec<Value> = {
            let h = get(&p, "holes");
            if truthy(h) { as_list(h).to_vec() } else { vec![p.clone()] }
        };
        for h in &holes {
            let v = merged(&p, h);
            let selector = match as_dict(&v).and_then(|d| d.get("face_selector")) {
                Some(s) => py_str(s),
                None => selector_of(&p, "face_selector", ">Z"),
            };
            let (_, top, bottom) = self.bounds(&selector)?;
            let diameter = number(get(&v, "diameter"), "hole diameter", true)?;
            let through = truthy(get(&v, "through")) && !truthy(get(&v, "depth_from_face"));
            let entry = number(&get_or(&v, "entry_plane_mm", fnum(top)), "hole entry plane", false)?;
            let mut floor = if through { bottom } else { entry - number(get(&v, "depth"), "hole depth", true)? };
            let pilot_bottom = floor;
            let (x, y) = (number(&get_or(&v, "cx", json!(0)), "hole X", false)?, number(&get_or(&v, "cy", json!(0)), "hole Y", false)?);
            let mut drill = ["drill", "side_drill", "mill_cross_hole", "semi_cylindrical_groove"].contains(&kind.as_str())
                && !matches!(get(&v, "method"), Value::String(s) if s == "circular_interpolation");
            // The hole's own planned tool, within the tools that the caller allows.
            let own_tool = get(&v, "tool");
            let own: StrSet = if truthy(get(if truthy(own_tool) { own_tool } else { &NONE }, "assembly_id")) {
                self.scope_keys(key(&v, "tool")?)?
            } else {
                StrSet::new()
            };
            let allowed: StrSet = wanted.cloned().unwrap_or_default();
            let preferred: Option<StrSet> = if !allowed.is_empty() {
                let both: StrSet = own.iter().filter(|k| allowed.contains(*k)).cloned().collect();
                Some(if !both.is_empty() { both } else { allowed.clone() })
            } else if !own.is_empty() {
                Some(own.clone())
            } else {
                wanted.cloned()
            };
            // The plan's check gives the material height that the flutes cut and the depth below the highest material.
            // For non-recessed holes starting near stock `top`, clamp against `actual_reach = top - floor`
            // so a stale or underestimated `cut` record never approves an end mill whose shank would collide.
            // For genuinely recessed holes on lower steps/flanges (`cut.reach_mm` & `cut.flute_mm` > 2.5 mm
            // below `top - floor`), trust `build.rs::local_reach` (which already checks 3D holder clearance
            // against all part planes + facing/exit allowances) while still respecting live remaining uncut
            // stock above `(x, y)` whenever `material_top` is available.
            let cut = if is_dict(get(&v, "cut")) { get(&v, "cut").clone() } else { json!({}) };
            let actual_cut = pmax(entry - floor, 0.0);
            let actual_reach = pmax(top - floor, 0.0);
            let has_cut_flute = truthy(get(&cut, "flute_mm"));
            let has_cut_reach = truthy(get(&cut, "reach_mm"));
            // `cut.flute_mm` carries the true B-rep solid wall height of the hole (excluding already-cleared
            // upper pocket air for recessed flat-bottom bores); fall back to `actual_cut` when absent.
            let planned_flute_cut = if has_cut_flute {
                number(key(&cut, "flute_mm")?, "hole flute cut", true)?
            } else {
                actual_cut
            };
            let planned_reach_cut = if has_cut_reach {
                number(key(&cut, "reach_mm")?, "hole reach", true)?
            } else {
                actual_reach
            };
            let live_stock_top = self
                .material_top(&selector, &[(x, y)])
                .ok()
                .flatten()
                .and_then(|tops| tops.into_iter().next())
                .filter(|t| t.is_finite());
            let is_recessed = has_cut_flute
                && has_cut_reach
                && planned_flute_cut < actual_reach - 2.5
                && planned_reach_cut < actual_reach - 2.5;
            let flute_cut = if is_recessed {
                planned_flute_cut
            } else {
                pmax(planned_flute_cut, actual_cut)
            };
            // Always enforce full holder-to-stock-top reach (`actual_reach = top - floor`) so no
            // short-reach tool holder can collide with stock top / upper cavity walls (`CNC-M05` /
            // `CNC-SIM03`), while keeping `bore_wall` at the true solid hole height (`planned_flute_cut`)
            // on genuinely recessed steps so long-reach drills/end mills pass flute & `max_depth` checks.
            let reach_cut = pmax(planned_reach_cut, actual_reach);
            let hole_top = if is_recessed {
                let step_top = floor + pmax(planned_flute_cut, 0.5);
                let guarded_top = match live_stock_top {
                    Some(m_top) if m_top > step_top => m_top,
                    _ => step_top,
                };
                pmin(top, guarded_top)
            } else {
                top
            };
            let kinds: &[&str] = if drill { &["drill", "spot_drill"] } else { &["flat_endmill", "end_mill", "reamer"] };
            let reaming = kind == "ream" || kind == "ream_hole";
            // For twist drills, enforce chip-evacuation cut height (`planned_flute_cut` when recessed,
            // `reach_cut` otherwise) + tip cone against `flute_mm` / `max_depth_mm`, while always
            // enforcing full immersion `reach_cut + tip_cone` against `reach_mm` (`CNC-M05` alignment).
            // For helical circular interpolation (`!drill && !reaming`), enforce the solid wall height
            // (`planned_flute_cut`) against `wall_reach` (`flute_mm` for straight-shank non-relieved end
            // mills, `neck_length`/`reach_mm` for relieved-neck end mills — matching `_reach_status` and
            // ClearNC `CNC-SIM03`) while enforcing `reach_cut` against `reach_mm`.
            let has_floor_tool = drill
                && !through
                && !truthy(get(&v, "drill_point"))
                && is_dict(get(&v, "floor_tool"));
            // Compute per-cutter drill tip cone (0 mm for 180° indexable U-drills, smaller cone
            // for 135° DIN 340/1869 cobalt drills, 118° default) via `ToolArgs.local`.
            let drill_local: Option<ReachFn> = if drill && !has_floor_tool {
                let rc = reach_cut;
                let d = diameter;
                Some(Rc::new(move |cutter: &Value| {
                    Ok(rc + crate::milling_hole_methods::floor_cone_mm(d, Some(cutter)))
                }))
            } else {
                None
            };
            let drill_wall = if is_recessed { planned_flute_cut } else { reach_cut };
            let bore_wall = if drill {
                drill_wall
            } else if reaming {
                flute_cut
            } else {
                planned_flute_cut
            };
            let req_depth = reach_cut;
            let primary_args = ToolArgs {
                wanted: preferred.clone(),
                diameter: if drill || reaming { Some(diameter) } else { None },
                maximum: if drill { None } else { Some(diameter) },
                wall: bore_wall,
                depth: req_depth,
                local: drill_local.clone(),
                ..Default::default()
            };
            let tight_max_dia = pmax(
                pmin(
                    diameter * crate::milling_hole_methods::INTERPOLATION_TIGHT_MAX_TOOL_RATIO,
                    diameter - crate::milling_hole_methods::INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM,
                ),
                diameter - crate::milling_hole_methods::INTERPOLATION_NON_CRIB_CLEARANCE_MM,
            );
            let mut tool = match self.tool(op, kinds, primary_args) {
                Ok(t) => t,
                Err(e) if drill && is_value_error(&e) => {
                    // 1. Try any reachable eligible drill of the exact same diameter (e.g. if the
                    //    planned drill's reach/max_depth was exceeded by full immersion or stock allowance).
                    let any_drill = if preferred.is_some() {
                        self.tool(op, kinds, ToolArgs {
                            wanted: wanted.cloned(),
                            diameter: Some(diameter),
                            maximum: None,
                            wall: drill_wall,
                            depth: reach_cut,
                            local: drill_local,
                            ignore_op_tool: true,
                            ..Default::default()
                        })
                    } else {
                        Err(e)
                    };
                    match any_drill {
                        Ok(t) => t,
                        Err(e_drill) => {
                            // 2. General helical/circular boring fallback for `side_drill` / `drill`
                            //    (e.g. large D20 mm holes or fractional imperial sizes like D6.35/D7.94 mm
                            //    when no matching twist/U-drill exists or reaches): select a stiff flat
                            //    end mill using the exact same clearance, reach, and stepped-shank rules.
                            let std_max = diameter * crate::milling_hole_methods::INTERPOLATION_MAX_TOOL_RATIO;
                            let mut mill_found = if std_max > 0.5 {
                                self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
                                    wanted: wanted.cloned(),
                                    diameter: None,
                                    maximum: Some(std_max),
                                    wall: planned_flute_cut,
                                    depth: reach_cut,
                                    ignore_op_tool: true,
                                    ..Default::default()
                                }).ok()
                            } else {
                                None
                            };
                            if mill_found.is_none() && tight_max_dia > 0.5 && tight_max_dia > std_max + 1e-6 {
                                mill_found = self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
                                    wanted: wanted.cloned(),
                                    diameter: None,
                                    maximum: Some(tight_max_dia),
                                    wall: planned_flute_cut,
                                    depth: reach_cut,
                                    ignore_op_tool: true,
                                    ..Default::default()
                                }).ok();
                            }
                            match mill_found {
                                Some(t) => {
                                    drill = false;
                                    t
                                }
                                None => return Err(e_drill),
                            }
                        }
                    }
                }
                Err(e) if !drill && !reaming && is_value_error(&e) && preferred.is_some() => {
                    // Fallback to any reachable eligible end mill in the shop crib if the planned
                    // tool's reach was slightly exceeded by stock face/exit allowance.
                    self.tool(op, &["flat_endmill", "end_mill"], ToolArgs {
                        wanted: wanted.cloned(),
                        diameter: None,
                        maximum: Some(pmax(tight_max_dia, 0.5)),
                        wall: planned_flute_cut,
                        depth: reach_cut,
                        ignore_op_tool: true,
                        ..Default::default()
                    })?
                }
                Err(e) => return Err(e),
            };
            let mut path = self.path(if drill { "drill" } else { "bore" }, &selector, &tool)?;
            let mut floor_tool: Option<Value> = None;
            let mut hole_bottom = floor;
            let mut band = 0.0;
            if drill {
                let angle = number(&get_or(&tool.row, "tip_angle_deg", json!(118)), "drill point angle", true)?;
                if angle > 180.0 + 1e-6 {
                    return Err(ScError::value_error("The drill point angle must be at most 180 degrees."));
                }
                let point = if (angle - 180.0).abs() <= 1e-6 {
                    0.0
                } else {
                    tool.radius()? / radians(angle / 2.0).tan()
                };
                let candidate = if !through && !truthy(get(&v, "drill_point")) { get(&v, "floor_tool").clone() } else { Value::Null };
                hole_bottom = floor;
                band = 0.0;
                if !is_dict(&candidate) {
                    // The hole depth describes full diameter, so its tip must pass the far plane.
                    floor -= point;
                    floor_tool = None;
                } else {
                    // A flat floor that an end mill makes after the drill (d2o#1706, d2o#2161): the drill point stays
                    // above the floor by the allowance of the planned band, and the end mill below cuts the cone down.
                    let planned_band = number(get(&v, "floor_mm"), "hole floor band", true)?;
                    band = pmax(planned_band, point);
                    floor = hole_bottom + band - point;
                    floor_tool = Some(candidate);
                }
                let peck = get_or(&v, "peck", get_or(&p, "peck", json!(false)));
                if hole_top < top - 0.5 {
                    path.r#move("rapid", (x, y, path.safe), None, None, None)?;
                    path.r#move("rapid", (x, y, hole_top), None, None, None)?;
                    if truthy(&peck) {
                        let pd = get(&v, "peck_depth");
                        let amount = if truthy(pd) { py_float(pd)? } else { tool.diameter()? };
                        for z in levels(hole_top, floor, amount)? {
                            path.r#move("plunge", (x, y, z), None, None, None)?;
                            path.r#move("retract", (x, y, hole_top), None, None, None)?;
                        }
                    } else {
                        path.r#move("plunge", (x, y, floor), None, None, None)?;
                    }
                    path.r#move("retract", (x, y, path.safe), None, None, None)?;
                } else if truthy(&peck) {
                    let pd = get(&v, "peck_depth");
                    let amount = if truthy(pd) { py_float(pd)? } else { tool.diameter()? };
                    for z in levels(top, floor, amount)? {
                        path.chain(&[(x, y)], z, false, None, None)?;
                    }
                } else {
                    path.chain(&[(x, y)], floor, false, None, None)?;
                }
            } else if reaming {
                path.chain(&[(x, y)], floor, false, None, None)?;
            } else {
                let radius = (diameter - tool.diameter()?) / 2.0;
                if radius <= EPS {
                    path.chain(&[(x, y)], floor, false, None, None)?;
                } else {
                    // A finish bore after its rough bore (d2o#2145): the wall only. Else the whole hole with concentric
                    // centre paths.
                    let wall = self.finish_wall(op, diameter, &tool)?;
                    let (step, rings): (f64, Vec<f64>);
                    if let Some(wall) = wall {
                        let (t, s) = self.finish_pass(&tool, wall)?;
                        tool = t;
                        let (s, _) = self.lightened(s, None)?;
                        step = s;
                        rings = vec![radius];
                        path.tool = tool.clone();
                        path.set_engagement(wall, pmin(step, pmax(hole_top - floor, EPS)));
                    } else {
                        let (s, ring) = self.bore_steps(&tool, radius)?;
                        step = s;
                        let count = std::cmp::max(1, py_ceil(radius / ring - EPS)?);
                        rings = (0..=count).map(|i| radius * i as f64 / count as f64).collect();
                        // The first ring after the plunge, and each next ring, cuts one radial step (d2o#2120).
                        path.set_engagement(radius / count as f64, pmin(step, pmax(hole_top - floor, EPS)));
                    }
                    for z in levels(hole_top, floor, step)? {
                        for r in &rings {
                            let n = std::cmp::max(12, 4 * resolution(pmax(*r, CHORD_MM))?);
                            let circle = if *r > EPS { Self::ring_points(x, y, *r, n) } else { vec![(x, y)] };
                            path.chain(&circle, z, false, None, None)?;
                        }
                    }
                }
            }
            let mut native = path.finish()?;
            if let Some(toolpath) = native.get_mut("toolpath") {
                set_key(toolpath, "through", json!(through));
                if !get(&v, "coolant").is_null() {
                    set_key(toolpath, "coolant", get(&v, "coolant").clone());
                }
            }
            results.push(native);
            let native_index = results.len() - 1;
            if drill {
                if let Some(planned) = &floor_tool {
                    let floor_path = self.hole_floor(op, &selector, x, y, diameter, hole_bottom, band, planned, &allowed, reach_cut, flute_cut)?;
                    results.push(floor_path);
                }
            }
            if truthy(get(h, "id")) {
                let id = get(h, "id").clone();
                if let Some(toolpath) = results[native_index].get_mut("toolpath") {
                    set_key(toolpath, "pilot_hole_id", id.clone());
                } else {
                    return Err(ScError::key_error("'toolpath'"));
                }
                self.pilot_holes.insert((selector.clone(), py_str(&id)), (x, y, diameter, entry, pilot_bottom));
            }
        }
        Ok(results)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.hole_floor @ 0a7696b6a065
    pub fn hole_floor(&self, op: &Value, selector: &str, x: f64, y: f64, diameter: f64, floor: f64, band: f64, planned: &Value,
                      allowed: &StrSet, reach_cut: f64, length: f64) -> ScResult<Value> {
        // The floor end mill is the hole's own planned tool, so its scope wins when the step's tools do not hold it.
        let own: StrSet = if truthy(get(planned, "assembly_id")) { self.scope_keys(planned)? } else { StrSet::new() };
        let both: StrSet = own.iter().filter(|k| allowed.contains(*k)).cloned().collect();
        let preferred = if !both.is_empty() { both } else if !own.is_empty() { own.clone() } else { allowed.clone() };
        let kinds: &[&str] = &["flat_endmill", "end_mill"];
        let args = |wanted: Option<StrSet>| ToolArgs {
            wanted,
            maximum: Some(diameter),
            wall: band,
            depth: reach_cut,
            hole: Some((diameter, length)),
            ..Default::default()
        };
        let tool = match self.tool(op, kinds, args(if preferred.is_empty() { None } else { Some(preferred.clone()) })) {
            Ok(t) => t,
            Err(e) if is_value_error(&e) => {
                // A frozen plan of an older release names a floor end mill that does not fit the hole: the largest end
                // mill that fits (d2o#2118). None fits: refused.
                let mut mills = StrSet::new();
                for (k, row) in &self.records {
                    if kind_in(&native_kind(key(row, "tool_type")?), kinds) {
                        mills.insert(k.clone());
                    }
                }
                if own.is_empty() || mills.is_empty() {
                    return Err(e);
                }
                self.tool(op, kinds, args(Some(mills)))?
            }
            Err(e) => return Err(e),
        };
        let mut path = self.path("bore", selector, &tool)?;
        let radius = (diameter - tool.diameter()?) / 2.0;
        let (step, ring) = self.bore_steps(&tool, pmax(radius, EPS))?;
        path.set_engagement(pmin(tool.diameter()?, diameter), pmin(step, band));
        // One circle at the wall covers the floor when the cutter reaches the centre; a smaller end mill also cuts rings
        // in to the centre, as a circular bore.
        let count = if radius > tool.radius()? + EPS { std::cmp::max(1, py_ceil(radius / ring - EPS)?) } else { 1 };
        let rings: Vec<f64> = if count == 1 { vec![radius] } else { (0..=count).map(|i| radius * i as f64 / count as f64).collect() };
        for z in levels(floor + band, floor, step)? {
            for r in &rings {
                if *r <= EPS {
                    path.chain(&[(x, y)], z, false, None, None)?;
                    continue;
                }
                let n = std::cmp::max(12, 4 * resolution(pmax(*r, CHORD_MM))?);
                path.chain(&Self::ring_points(x, y, *r, n), z, false, None, None)?;
            }
        }
        path.finish()
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.countersink @ 2324b90b68c4
    pub fn countersink(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let mut results = vec![];
        let p = op_params(op).clone();
        let items: Vec<Value> = {
            let c = get(&p, "countersinks");
            if truthy(c) { as_list(c).to_vec() } else { vec![p.clone()] }
        };
        for item in &items {
            let selector = match as_dict(item).and_then(|d| d.get("face_selector")) {
                Some(s) => py_str(s),
                None => selector_of(&p, "face_selector", ">Z"),
            };
            let (_, top, _) = self.bounds(&selector)?;
            let entry = number(&get_or(item, "entry_plane_mm", fnum(top)), "countersink entry plane", false)?;
            let depth_value = get(item, "depth");
            let tool = self.tool(op, &["chamfer", "spot_drill"], ToolArgs {
                wanted: wanted.cloned(),
                depth: if truthy(depth_value) { py_float(depth_value)? } else { 1.0 },
                ..Default::default()
            })?;
            let angle = number(
                or(
                    or(
                        or(get(&tool.row, "tip_angle_deg"), get(&tool.row, "angle_deg")),
                        or(get(&tool.cutter, "tip_angle_deg"), get(&tool.cutter, "angle_deg")),
                    ),
                    or(get(&tool.cutter, "point_angle_deg"), &json!(90.0)),
                ),
                "chamfer angle",
                true,
            )?;
            let requested = number(&get_or(item, "countersink_angle", json!(90)), "countersink angle", true)?;
            let item_depth = crate::milling_catalogue::countersink_depth_mm(item, requested);
            if !crate::milling_catalogue::countersink_angle_matches(requested, item_depth, angle) {
                return Err(ScError::value_error("The chamfer mill angle differs from the countersink angle."));
            }
            let outer = number(get(item, "countersink_diameter"), "countersink diameter", true)? / 2.0;
            let inner = number(get(item, "diameter"), "pilot diameter", true)? / 2.0;
            let tip = float_or0(get(&tool.row, "tip_diameter_mm"))? / 2.0;
            if tip > inner + EPS {
                return Err(ScError::value_error("The chamfer mill tip does not fit the pilot hole."));
            }
            let reach = pmin(tool.radius()?, outer);
            let r = outer - reach;
            let depth = (reach - tip) / radians(angle / 2.0).tan();
            let mut path = self.path("countersink", &selector, &tool)?;
            let (x, y) = (float_or0(get(item, "cx"))?, float_or0(get(item, "cy"))?);
            let n = std::cmp::max(12, 4 * resolution(pmax(r, CHORD_MM))?);
            let points = if r > EPS { Self::ring_points(x, y, r, n) } else { vec![(x, y)] };
            path.chain(&points, entry - depth, false, None, None)?;
            results.push(path.finish()?);
        }
        Ok(results)
    }

    /// The three tries of `rows_built` for a builder that gives more than the path (`band_path`, the rest rows).
    fn rows_retry<T, F: FnMut(bool, bool) -> ScResult<T>>(mut build: F) -> ScResult<T> {
        let mut last: Option<ScError> = None;
        for (split, passes) in [(true, true), (true, false), (false, false)] {
            match build(split, passes) {
                Ok(found) => return Ok(found),
                Err(error) => {
                    if !is_value_error(&error) || !error.message().contains("move limit") || !split {
                        return Err(error);
                    }
                    last = Some(error);
                }
            }
        }
        Err(last.unwrap())
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.rough_levels @ 9c340667d2f0
    pub fn rough_levels(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        // Reuse the exact region construction, not the simplified player path or serialized display regions.
        let p = op_params(op).clone();
        let selector = selector_of(&p, "face_selector", ">Z");
        let (u, v, axis, sign) = face_axes(&selector)?;
        let level = self.level_frame()?;
        let (frame, faces) = (&level.0, &level.1);
        let mut bands = ext_level_rough_bands(&p, faces, frame, axis, sign)?;
        // ``sorted(key=...)``: a stable sort by the key.
        bands.sort_by(|a, b| {
            let ka = if sign > 0 { -a.0.high } else { a.0.low };
            let kb = if sign > 0 { -b.0.high } else { b.0.low };
            cmp_f(ka, kb)
        });
        // The one end mill rule (d2o#2060): the flutes cut the deepest band wall, the reach covers the full local depth.
        let depth_value = get(&p, "depth");
        let depth = if truthy(depth_value) { py_float(depth_value)? } else { 1.0 };
        let mut walls_all = vec![];
        for (prism, _) in &bands {
            walls_all.push(ext_band_wall(prism, faces, sign)?);
        }
        let wall = pmax_iter(walls_all).unwrap_or(depth);
        let tool = self.tool(op, END_MILL_TYPES, ToolArgs {
            wanted: self._largest_wanted(wanted, END_MILL_TYPES)?,
            wall,
            depth,
            ..Default::default()
        })?;
        let (tool, step, stepover) = self.roughing(&tool, &p, false)?;
        let (cu, cv) = (self.centre_of_axis(u)?, self.centre_of_axis(v)?);
        let (shift_u, shift_v) = (-cu, -cv);
        let along = self.centre_of_axis(axis)?;
        let sign_f = sign as f64;
        // Only the material that the steps before left (PT-000479, d2o#2120 follow-up).
        let ledger = self.material_ledger()?;
        let this = &*self;

        let centre_of = |prism: &LPrism, radius: f64| -> ScResult<Geom> {
            let free = ext_free_space(prism, radius, sign, faces, frame)?;
            // An open edge is not a pocket wall. The cutter may stand in the adjacent waste or outside the stock.
            let room = rc(prism.shape.union(&free)?);
            let allowed = offset(&room, -radius - CHORD_MM)?;
            Ok(rc(rc(allowed.intersection(&*offset(&prism.shape, radius)?)?).translate(-cu, -cv)?))
        };
        let non_corner_missed = |shape: &Geom, centre_region: Option<&Geom>, radius: f64| -> ScResult<Geom> {
            match centre_region {
                Some(c) if !c.is_empty()? => level_non_corner_missed(Some(shape), Some(&rc(c.translate(-shift_u, -shift_v)?)), radius),
                _ => Ok(shape.clone()),
            }
        };
        // The lowest row coordinate of the material of a level in the frame of the centre regions.
        let material_low = |shape: Option<&Geom>| -> ScResult<Option<f64>> {
            Ok(match shape {
                Some(s) if !s.is_empty()? => Some(s.bounds()?.1 + shift_v),
                _ => None,
            })
        };
        // (the centre region of one level of ``prism`` clipped to the material that the ledger still has in the slab of
        // that level, with the clearance of the cutter; the lowest row coordinate of that material). (None, None): the
        // slab has no material, so the level has no move.
        // Memoized by (found_ptr, shape_ptr, region_ptr, radius) with kept Rc clones so repeated Z-levels inside the
        // same ledger slab skip redundant double-buffers and intersections.
        let level_mat_cache: RefCell<(
            Vec<Geom>,
            HashMap<(usize, usize, usize, u64), (Option<Geom>, Option<f64>)>,
        )> = RefCell::new((Vec::new(), HashMap::new()));
        let level_material = |prism: &LPrism, region: &Geom, z: f64, top: f64, radius: f64, low: Option<f64>,
                              target_shape: Option<&Geom>| -> ScResult<(Option<Geom>, Option<f64>)> {
            let ledger = match &ledger {
                Some(l) if top - z > EPS => l,
                _ => return Ok((Some(region.clone()), low)),
            };
            let shape = target_shape.unwrap_or(&prism.shape);
            let (a, b) = (sign_f * z + along, sign_f * top + along);
            let probe = LPrism::new(&prism.axis, shape.clone(), pmin(a, b), pmax(a, b), prism.face.clone());
            let found = match material_left(&ledger.borrow(), &probe)? {
                None => return Ok((None, None)),
                Some(Left::Whole) => return Ok((Some(region.clone()), low)),
                Some(Left::Part(g)) => g,
            };
            let key = (
                Rc::as_ptr(&found) as usize,
                Rc::as_ptr(shape) as usize,
                Rc::as_ptr(region) as usize,
                radius.to_bits(),
            );
            if let Some(hit) = level_mat_cache.borrow().1.get(&key) {
                return Ok(match hit {
                    (Some(g), Some(y)) => (Some(g.clone()), Some(*y)),
                    (Some(g), None) => (Some(g.clone()), low),
                    (None, y) => (None, *y),
                });
            }
            // The gaps narrower than the cutter closed (one region, not pieces), still a superset of the material.
            let closed = rc(rc(rc(found.buffer(radius, (8) as i32, Cap::Round, Join::Round, 5.0)?).buffer(-radius, (8) as i32, Cap::Round, Join::Round, 5.0)?).intersection(shape)?);
            let shifted = rc(closed.translate(shift_u, shift_v)?);
            let clipped = geo::unary_union(&polygons(&rc(region.intersection(&*offset(&shifted, radius + LEVEL_CLEARANCE_MM)?)?))?)?;
            let result = if clipped.is_empty()? || clipped.area()? <= EPS {
                (Some(region.clone()), None)
            } else {
                (Some(clipped), Some(shifted.bounds()?.1))
            };
            {
                let mut cache = level_mat_cache.borrow_mut();
                cache.0.push(found);
                cache.0.push(shape.clone());
                cache.0.push(region.clone());
                cache.1.insert(key, result.clone());
            }
            Ok((result.0, result.1.or(low)))
        };
        let prism_top = |prism: &LPrism| sign_f * (if sign > 0 { prism.high } else { prism.low }) - sign_f * along;
        let prism_floor = |prism: &LPrism| sign_f * (if sign > 0 { prism.low } else { prism.high }) - sign_f * along;
        let cut = |path: &mut Path, prism: &LPrism, centre: &Geom, step: f64, stepover: f64, radius: f64,
                   low_shape: Option<&Geom>| -> ScResult<()> {
            let top = prism_top(prism);
            let floor = prism_floor(prism);
            let mut previous = top;
            let target_shape = low_shape.unwrap_or(&prism.shape);
            for z in levels(top, floor, step)? {
                let (region, low) = level_material(prism, centre, z, previous, radius, material_low(Some(target_shape))?, Some(target_shape))?;
                if let Some(region) = region {
                    path.level_top = Some(previous);
                    this.raster(path, &region, z, stepover, low)?;
                }
                previous = z;
            }
            Ok(())
        };
        type BandRows = (Path, Vec<LPrism>, Vec<(LPrism, Geom)>);
        // Precompute (left, partial, entered) in parallel once per `chosen` set so `rows_retry` never recomputes
        // expensive offset / non_corner_missed buffers across retries.
        let prepare_bands = |chosen: &[LPrism]| -> ScResult<(Vec<LPrism>, Vec<(LPrism, Geom)>, Vec<(LPrism, f64, f64, Geom)>)> {
            let radius = tool.radius()?;
            let mut inputs = Vec::with_capacity(chosen.len());
            for (idx, prism) in chosen.iter().enumerate() {
                let free = ext_free_space(prism, radius, sign, faces, frame)?;
                inputs.push((idx, (*prism.shape).clone(), (*free).clone()));
            }
            let eval = |(idx, shape_g, free_g): (usize, Geometry, Geometry)| -> ScResult<(usize, Geometry, Option<Geometry>)> {
                let room = rc(shape_g.union(&free_g)?);
                let allowed = offset(&room, -radius - CHORD_MM)?;
                let shape_rc = rc(shape_g);
                let grown = offset(&shape_rc, radius)?;
                let centre_rc = rc(rc(allowed.intersection(&grown)?).translate(-cu, -cv)?);
                if centre_rc.is_empty()? {
                    return Ok((idx, (*centre_rc).clone(), None));
                }
                let missed = level_non_corner_missed(Some(&shape_rc), Some(&rc(centre_rc.translate(-shift_u, -shift_v)?)), radius)?;
                Ok((idx, (*centre_rc).clone(), Some((*missed).clone())))
            };
            #[cfg(not(target_arch = "wasm32"))]
            let computed: Vec<_> = {
                use rayon::prelude::*;
                if inputs.len() >= 2 {
                    inputs.into_par_iter().map(eval).collect::<ScResult<Vec<_>>>()?
                } else {
                    inputs.into_iter().map(eval).collect::<ScResult<Vec<_>>>()?
                }
            };
            #[cfg(target_arch = "wasm32")]
            let computed: Vec<_> = inputs.into_iter().map(eval).collect::<ScResult<Vec<_>>>()?;
            let (mut left, mut partial, mut entered) = (vec![], vec![], vec![]);
            for (idx, centre_g, missed_opt) in computed {
                let prism = &chosen[idx];
                let centre = rc(centre_g);
                if centre.is_empty()? {
                    left.push(prism.clone());
                    continue;
                }
                if let Some(m) = missed_opt {
                    let missed = rc(m);
                    if !missed.is_empty()? {
                        partial.push((prism.clone(), missed));
                    }
                }
                entered.push((prism.clone(), prism_top(prism), prism_floor(prism), centre));
            }
            Ok((left, partial, entered))
        };
        // The level roughing path of the bands ``chosen``, the bands that the planned cutter cannot enter, and the
        // partially-entered bands with non-corner uncut regions.
        let band_rows = |left: &[LPrism], partial: &[(LPrism, Geom)], entered: &[(LPrism, f64, f64, Geom)], split: bool, passes: bool| -> ScResult<BandRows> {
            let mut path = this.path("level_rough", &selector, &tool)?;
            // The first row of each band raster cuts with the whole diameter (d2o#2120 holding force).
            path.set_engagement(tool.diameter()?, pmin(step, pmax(depth, 0.0)));
            this.rows_path(&mut path, &tool, step)?;
            path.split_rows = split;
            path.slot_passes = passes;
            if !entered.is_empty() {
                // Z-level roughing (d2o#2145): levels one roughing step apart from the top of the step down, and one
                // level at each band floor between them that clears only the floor that the next band down leaves.
                let top0 = pmax_iter(entered.iter().map(|item| item.1)).unwrap();
                let bottom = pmin_iter(entered.iter().map(|item| item.2)).unwrap();
                let regular = if top0 - bottom > EPS { levels(top0, bottom, step)? } else { vec![] };
                let mut all: Vec<(f64, bool)> = regular.iter().map(|z| (*z, true)).collect();
                all.extend(entered.iter().map(|item| (item.2, false)));
                all.sort_by(|a, b| cmp_f(-a.0, -b.0));
                let mut heights: Vec<(f64, bool)> = vec![];
                for (z, full) in all {
                    match heights.last_mut() {
                        Some(last) if (last.0 - z).abs() <= 1e-6 => last.1 = last.1 || full,
                        _ => heights.push((z, full)),
                    }
                }
                // The material top of each level: the regular level above it, the top of the step first.
                let mut last_full = top0;
                for (z, full) in heights {
                    let slab_top = last_full;
                    if full {
                        last_full = z;
                    }
                    // The band just above this level (the bands are stacked, the upper one is the wider).
                    let above = match entered.iter().find(|item| item.2 - 1e-6 <= z && z < item.1 - 1e-6) {
                        Some(a) => a,
                        None => continue,
                    };
                    let mut region = above.3.clone();
                    let mut low = material_low(Some(&above.0.shape))?;
                    let mut narrow = false;
                    if !full {
                        if let Some(below) = entered.iter().find(|item| (item.1 - above.2).abs() <= 1e-6) {
                            let floor_area = rc(rc(above.0.shape.difference(&below.0.shape)?).translate(shift_u, shift_v)?);
                            if floor_area.area()? <= EPS {
                                continue;
                            }
                            region = geo::unary_union(&polygons(&rc(region.intersection(&*offset(&floor_area, tool.radius()?)?)?))?)?;
                            if region.is_empty()? || region.area()? <= EPS {
                                continue;
                            }
                            low = Some(floor_area.bounds()?.1);
                            narrow = offset(&floor_area, -0.45 * tool.diameter()?)?.is_empty()?;
                        }
                    }
                    // Only the material that the ledger still has in the slab of this level: a row over air is no move.
                    let (found, low) = level_material(&above.0, &region, z, slab_top, tool.radius()?, low, None)?;
                    let region = match found {
                        Some(r) => r,
                        None => continue,
                    };
                    path.level_top = Some(slab_top);
                    if narrow {
                        // A floor narrower than the cutter: one pass along the outline of the centre region cuts it.
                        path.width(tool.diameter()?, true)?;
                        for poly in polygons(&region)? {
                            let mut rings = vec![exterior(&poly)?];
                            rings.extend(interiors(&poly)?);
                            for ring in rings {
                                path.chain(&ring.coords()?, z, false, None, None)?;
                            }
                        }
                        continue;
                    }
                    this.raster(&mut path, &region, z, stepover, low)?;
                }
            }
            Ok((path, left.to_vec(), partial.to_vec()))
        };
        let band_path = |chosen: &[LPrism]| -> ScResult<BandRows> {
            let (left, partial, entered) = prepare_bands(chosen)?;
            Self::rows_retry(|split, passes| band_rows(&left, &partial, &entered, split, passes))
        };

        let mut whole: Vec<LPrism> = vec![];
        let mut smaller: Vec<LPrism> = vec![];
        let mut changed = false;
        for (prism, _) in &bands {
            let mut reduced = prism.clone();
            if let Some(l) = &ledger {
                let found = material_left(&l.borrow(), prism)?;
                match found {
                    None => continue,
                    Some(Left::Whole) => {}
                    Some(Left::Part(found)) => {
                        // The gaps narrower than the cutter closed, still a superset of the material.
                        let found = rc(rc(rc(found.buffer(tool.radius()?, (8) as i32, Cap::Round, Join::Round, 5.0)?).buffer(-tool.radius()?, (8) as i32, Cap::Round, Join::Round, 5.0)?).intersection(&prism.shape)?);
                        let candidate = LPrism::new(&prism.axis, found.clone(), prism.low, prism.high, prism.face.clone());
                        // The cutter enters the smaller band; else it cuts the whole band, as before (no new refusal).
                        if !found.is_empty()? && !centre_of(&candidate, tool.radius()?)?.is_empty()? {
                            reduced = candidate;
                            changed = true;
                        }
                    }
                }
            }
            whole.push(prism.clone());
            smaller.push(reduced);
        }
        let (mut path, mut left, mut partial);
        if changed {
            // The raster of the smaller bands is not always shorter: the shorter cutting path of the two is the program.
            let found = band_path(&smaller)?;
            path = found.0;
            left = found.1;
            partial = found.2;
            let other = match band_path(&whole) {
                Ok(o) => Some(o),
                Err(e) if is_value_error(&e) => None,
                Err(e) => return Err(e),
            };
            if let Some((other, other_left, other_partial)) = other {
                if other_left.len() <= left.len() && cut_length(&other.moves) < cut_length(&path.moves) {
                    path = other;
                    left = other_left;
                    partial = other_partial;
                }
            }
        } else {
            let found = band_path(&whole)?;
            path = found.0;
            left = found.1;
            partial = found.2;
        }
        let mut results = if !path.moves.is_empty() {
            let mut done = path.finish()?;
            // Attach exact uniform-profile waste polygon boundary + open-side hint so ClearNC lowers
            // uniform-cross-section step roughing (even when `_split_at_levels` sliced it axially at
            // unrelated feature heights) directly to native `level_rough` instead of `sampled_surface`.
            let uniform_2d_shape = !whole.is_empty() && left.is_empty() && {
                let ref_shape = &whole[0].shape;
                let ref_area = ref_shape.area().unwrap_or(0.0);
                ref_area > EPS
                    && whole.iter().skip(1).all(|b| {
                        let a = b.shape.area().unwrap_or(0.0);
                        (a - ref_area).abs() <= 0.5
                            && ref_shape
                                .symmetric_difference(&b.shape)
                                .and_then(|d| d.area())
                                .unwrap_or(f64::INFINITY)
                                <= 0.5
                    })
            };
            if uniform_2d_shape {
                let prism = &whole[0];
                if let Ok(polys) = polygons(&prism.shape) {
                    if polys.len() == 1 {
                        if let Ok(hole_rings) = interiors(&polys[0]) {
                        let mut valid_islands: Vec<Vec<(f64, f64)>> = Vec::with_capacity(hole_rings.len());
                        let mut islands_ok = true;
                        for ring in &hole_rings {
                            match ring.coords() {
                                Ok(mut rc) => {
                                    if rc.len() >= 2 {
                                        let first = rc[0];
                                        let last = *rc.last().unwrap();
                                        if (first.0 - last.0).hypot(first.1 - last.1) <= 1e-4 {
                                            rc.pop();
                                        }
                                    }
                                    if rc.len() >= 3 && rc.len() <= 256 {
                                        valid_islands.push(rc);
                                    } else {
                                        islands_ok = false;
                                        break;
                                    }
                                }
                                Err(_) => {
                                    islands_ok = false;
                                    break;
                                }
                            }
                        }
                        if islands_ok {
                            if let Ok(mut coords) = polys[0].exterior_coords() {
                                if coords.len() >= 2 {
                                    let first = coords[0];
                                    let last = *coords.last().unwrap();
                                    if (first.0 - last.0).hypot(first.1 - last.1) <= 1e-4 {
                                        coords.pop();
                                    }
                                }
                                if coords.len() >= 3 && coords.len() <= 256 {
                                    let fl = whole.iter().map(prism_floor).fold(f64::INFINITY, f64::min);
                                    let tp_z = whole.iter().map(prism_top).fold(f64::NEG_INFINITY, f64::max);
                                    let bpts: Vec<Value> = coords
                                        .iter()
                                        .map(|&(pu, pv)| {
                                            let w = path.world((pu - cu, pv - cv, fl));
                                            json!([fnum(w[0]), fnum(w[1]), fnum(w[2])])
                                        })
                                        .collect();
                                    let ipts: Vec<Value> = valid_islands
                                        .iter()
                                        .map(|ic| {
                                            Value::Array(
                                                ic.iter()
                                                    .map(|&(pu, pv)| {
                                                        let w = path.world((pu - cu, pv - cv, fl));
                                                        json!([fnum(w[0]), fnum(w[1]), fnum(w[2])])
                                                    })
                                                    .collect(),
                                            )
                                        })
                                        .collect();
                                    let top_w = path.world((0.0, 0.0, tp_z));
                                    let touches_stock = coords.iter().any(|&(pu, pv)| {
                                        let su = pu - cu;
                                        let sv = pv - cv;
                                        su <= this.low[ax(u)] + 0.5
                                            || su >= this.high[ax(u)] - 0.5
                                            || sv <= this.low[ax(v)] + 0.5
                                            || sv >= this.high[ax(v)] - 0.5
                                    });
                                    if let Some(meta) = done.pointer_mut("/toolpath/metadata") {
                                        set_key(meta, "boundary", Value::Array(bpts));
                                        if !ipts.is_empty() {
                                            set_key(meta, "islands", Value::Array(ipts));
                                        }
                                        set_key(meta, "z_top_point", json!([fnum(top_w[0]), fnum(top_w[1]), fnum(top_w[2])]));
                                        set_key(meta, "step_over_mm", fnum(py_round(stepover, 4)));
                                        if touches_stock {
                                            set_key(meta, "open_sides", json!("auto"));
                                        }
                                    }
                                }
                            }
                        }
                        }
                    }
                }
            }
            vec![done]
        } else {
            vec![]
        };
        // Bands the planned cutter cannot enter at all (``left``) and bands where it only nibbled an open mouth (``partial``,
        // #2243): the rest pass end mills of the step (``rest_tools``, largest first) rough them.
        let rest_tools = get(&p, "rest_tools");
        let mut sizes: Vec<f64> = vec![];
        for rest in as_list(rest_tools) {
            sizes.push(float_or0(get(rest, "diameter_mm"))?);
        }
        if sizes.is_empty() {
            let mut all = vec![];
            for row in this.records.values() {
                if kind_in(&native_kind(key(row, "tool_type")?), END_MILL_TYPES) {
                    all.push(float_or0(get(row, "diameter_mm"))?);
                }
            }
            sizes = sorted_desc_unique(all);
        }
        let wanted_nonempty = matches!(wanted, Some(w) if !w.is_empty());
        if truthy(rest_tools) && wanted_nonempty {
            // A smaller end mill of the step's tools that is no planned rest tool (d2o#2171) cuts after the planned ones.
            let mut extra = vec![];
            for k in wanted.unwrap() {
                if let Some(row) = this.records.get(k) {
                    if kind_in(&native_kind(key(row, "tool_type")?), END_MILL_TYPES) {
                        extra.push(float_or0(get(row, "diameter_mm"))?);
                    }
                }
            }
            let d = tool.diameter()?;
            let more: Vec<f64> = sorted_desc_unique(extra)
                .into_iter()
                .filter(|size| *size < d - EPS && sizes.iter().all(|other| (size - other).abs() > 0.01))
                .collect();
            sizes.extend(more);
        }
        for diameter in sizes.clone() {
            if left.is_empty() && partial.is_empty() {
                break;
            }
            let mut keys = StrSet::new();
            for (k, row) in &this.records {
                if kind_in(&native_kind(key(row, "tool_type")?), END_MILL_TYPES) && (float_or0(get(row, "diameter_mm"))? - diameter).abs() <= 0.01 {
                    keys.insert(k.clone());
                }
            }
            if wanted_nonempty {
                let w = wanted.unwrap();
                let both: StrSet = keys.iter().filter(|k| w.contains(*k)).cloned().collect();
                if !both.is_empty() {
                    keys = both;
                }
            }
            if diameter <= EPS || keys.is_empty() || diameter >= tool.diameter()? - EPS {
                continue;
            }
            let mut entered_full: Vec<(LPrism, Geom)> = vec![];
            for prism in &left {
                let centre = centre_of(prism, diameter / 2.0)?;
                if !centre.is_empty()? {
                    entered_full.push((prism.clone(), centre));
                }
            }
            let mut entered_partial: Vec<(LPrism, Geom, Geom, Geom)> = vec![];
            for (prism, missed) in &partial {
                let full_centre = centre_of(prism, diameter / 2.0)?;
                if full_centre.is_empty()? {
                    continue;
                }
                let (mut selected_pieces, mut kept_pieces): (Vec<(Geom, Geom, Geom)>, Vec<Geom>) = (vec![], vec![]);
                for piece in polygons(missed)? {
                    let piece_shifted = rc(piece.translate(shift_u, shift_v)?);
                    let piece_centre = geo::unary_union(&polygons(
                        &rc(full_centre.intersection(&*offset(&piece_shifted, diameter / 2.0 + LEVEL_CLEARANCE_MM)?)?),
                    )?)?;
                    if piece_centre.is_empty()? {
                        kept_pieces.push(piece);
                        continue;
                    }
                    let rem = non_corner_missed(&piece, Some(&piece_centre), diameter / 2.0)?;
                    if rem.is_empty()? || rem.area()? <= piece.area()? * 0.75 {
                        selected_pieces.push((piece, piece_centre, rem));
                    } else {
                        kept_pieces.push(piece);
                    }
                }
                if !selected_pieces.is_empty() {
                    let cut_missed = geo::unary_union(&selected_pieces.iter().map(|i| i.0.clone()).collect::<Vec<_>>())?;
                    let cut_centre = geo::unary_union(&selected_pieces.iter().map(|i| i.1.clone()).collect::<Vec<_>>())?;
                    let mut rest_all = kept_pieces.clone();
                    rest_all.extend(try_filter(selected_pieces.iter(), |i| Ok(!i.2.is_empty()?))?.into_iter().map(|i| i.2.clone()));
                    let rem_all = geo::unary_union(&rest_all)?;
                    entered_partial.push((prism.clone(), cut_missed, cut_centre, rem_all));
                }
            }
            if entered_full.is_empty() && entered_partial.is_empty() {
                continue;
            }
            let mut walls: HashMap<i64, f64> = HashMap::new();
            for prism in entered_full.iter().map(|i| &i.0).chain(entered_partial.iter().map(|i| &i.0)) {
                walls.insert(prism.uid, ext_band_wall(prism, faces, sign)?);
            }
            // The deepest wall first; when no end mill of this size cuts it, the bands of the lower walls that one cuts.
            let mut small: Option<Tool> = None;
            let mut band = 0.0;
            for b in sorted_desc_unique(walls.values().copied().collect()) {
                band = b;
                match this.tool(op, END_MILL_TYPES, ToolArgs { wanted: Some(keys.clone()), wall: b, depth, ..Default::default() }) {
                    Ok(t) => {
                        small = Some(t);
                        break;
                    }
                    Err(e) if is_value_error(&e) => continue,
                    Err(e) => return Err(e),
                }
            }
            let small = match small {
                Some(s) => s,
                None => continue,
            };
            entered_full.retain(|item| walls[&item.0.uid] <= band + EPS);
            entered_partial.retain(|item| walls[&item.0.uid] <= band + EPS);
            let (small, small_step, small_over) = this.roughing(&small, &p, false)?;
            let rest_rows = |split: bool, passes: bool| -> ScResult<Path> {
                let mut rpath = this.path("level_rough", &selector, &small)?;
                rpath.set_engagement(small.diameter()?, pmin(small_step, pmax(depth, 0.0)));
                this.rows_path(&mut rpath, &small, small_step)?;
                rpath.split_rows = split;
                rpath.slot_passes = passes;
                for (prism, _) in &entered_full {
                    cut(&mut rpath, prism, &centre_of(prism, small.radius()?)?, small_step, small_over, small.radius()?, None)?;
                }
                for (prism, cut_missed, cut_centre, _) in &entered_partial {
                    let mut region = cut_centre.clone();
                    if (small.radius()? - diameter / 2.0).abs() > 1e-6 {
                        let shifted_missed = rc(cut_missed.translate(shift_u, shift_v)?);
                        region = geo::unary_union(&polygons(
                            &rc(centre_of(prism, small.radius()?)?.intersection(&*offset(&shifted_missed, small.radius()? + LEVEL_CLEARANCE_MM)?)?),
                        )?)?;
                    }
                    if !region.is_empty()? {
                        cut(&mut rpath, prism, &region, small_step, small_over, small.radius()?, Some(cut_missed))?;
                    }
                }
                Ok(rpath)
            };
            let mut rest_path = Self::rows_retry(rest_rows)?;
            let mut next_partial: Vec<(LPrism, Geom)> = vec![];
            for (prism, _) in &entered_full {
                let rem = non_corner_missed(&prism.shape, Some(&centre_of(prism, small.radius()?)?), small.radius()?)?;
                if !rem.is_empty()? {
                    next_partial.push((prism.clone(), rem));
                }
            }
            let touched_partial: HashMap<i64, Geom> = entered_partial.iter().map(|i| (i.0.uid, i.3.clone())).collect();
            for (prism, missed) in &partial {
                if let Some(rem_all) = touched_partial.get(&prism.uid) {
                    if !rem_all.is_empty()? {
                        next_partial.push((prism.clone(), rem_all.clone()));
                    }
                } else {
                    next_partial.push((prism.clone(), missed.clone()));
                }
            }
            left.retain(|prism| entered_full.iter().all(|(item, _)| item.uid != prism.uid));
            partial = next_partial;
            if !rest_path.moves.is_empty() {
                results.push(rest_path.finish()?);
            }
        }
        if !left.is_empty() {
            // Name the band and the largest end mill that enters it (d2o#2129 follow-up).
            let prism = &left[0];
            let (low, high) = (prism.low, prism.high);
            let (mut fits, mut wide) = (0.0, tool.diameter()?);
            for _ in 0..12 {
                let middle = (fits + wide) / 2.0;
                if centre_of(prism, middle / 2.0)?.is_empty()? {
                    wide = middle;
                } else {
                    fits = middle;
                }
            }
            return Err(ScError::value_error(format!(
                "The planned cutter cannot enter the roughing region: the band from {} to {} mm along {} takes an end mill \
                 of at most Ø{} mm, the planned cutter is Ø{} mm, and no smaller end mill of the step enters it.",
                sc_py::py_format(".1f", low)?,
                sc_py::py_format(".1f", high)?,
                axis.to_ascii_uppercase(),
                sc_py::py_format(".1f", fits)?,
                sc_py::py_format("g", tool.diameter()?)?,
            )));
        }
        // A step with no band to cut keeps its one empty path, as before.
        if results.is_empty() {
            results.push(path.finish()?);
        }
        Ok(results)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.loft @ 31eca778a498
    pub fn loft(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = op_params(op).clone();
        let selector = selector_of(&p, "face_selector", ">Z");
        let (stock, top, _) = self.bounds(&selector)?;
        let sections: Vec<Value> = {
            let s = get(&p, "profiles");
            if truthy(s) { as_list(s).to_vec() } else { vec![] }
        };
        if !(2 <= sections.len() && sections.len() <= 50) {
            return Err(ScError::value_error("The loft needs two or more explicit section profiles."));
        }
        let kind_of = |s: &Value| -> Option<String> { if let Value::String(t) = get(s, "type") { Some(t.clone()) } else { None } };
        for pair in sections.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            let ta = kind_of(a);
            if !matches!(ta.as_deref(), Some("circle") | Some("rectangle")) || !py_eq(key(a, "type")?, get(b, "type")) {
                return Err(ScError::value_error("The mathematical loft needs circle or rectangle sections of one type."));
            }
            let mut bad = py_float(key(a, "z_mm")?)? >= py_float(key(b, "z_mm")?)?;
            if !bad {
                for k in ["cx", "cy"] {
                    if py_float(&get_or(a, k, json!(0)))? != py_float(&get_or(b, k, json!(0)))? {
                        bad = true;
                        break;
                    }
                }
            }
            if bad {
                return Err(ScError::value_error("The loft sections must be concentric and increase in height."));
            }
            let keys: &[&str] = if ta.as_deref() == Some("circle") { &["diameter"] } else { &["length", "width"] };
            for k in keys {
                if number(key(b, k)?, "loft size", true)? > number(key(a, k)?, "loft size", true)? + EPS {
                    return Err(ScError::value_error("The loft has an overhang in this setup."));
                }
            }
        }
        let tool = self.tool(op, END_MILL_TYPES, ToolArgs {
            wanted: wanted.cloned(),
            depth: top - py_float(key(&sections[0], "z_mm")?)?,
            ..Default::default()
        })?;
        let mut path = self.path("loft_mill", &selector, &tool)?;
        let tolerance = number(&get_or(&p, "tolerance_mm", json!(0.025)), "surface tolerance", true)?;
        for pair in sections.windows(2).rev() {
            let (lower, upper) = (&pair[0], &pair[1]);
            let (high, low) = (py_float(key(upper, "z_mm")?)?, py_float(key(lower, "z_mm")?)?);
            let keys: &[&str] = if kind_of(lower).as_deref() == Some("circle") { &["diameter"] } else { &["length", "width"] };
            let mut slopes = vec![];
            for k in keys {
                slopes.push((py_float(key(upper, k)?)? - py_float(key(lower, k)?)?).abs() / (high - low) / 2.0);
            }
            let slope = pmax_iter(slopes).unwrap();
            let stepdown = get(&p, "stepdown");
            let step = pmin(
                pmin(pmin(if truthy(stepdown) { py_float(stepdown)? } else { 1.0 }, tool.depth()?), tool.radius()?),
                tolerance / pmax(slope, 1.0),
            );
            for z in levels(high, low, step)? {
                let share = (z - low) / (high - low);
                let mut section = lower.clone();
                for k in keys {
                    let lk = py_float(key(lower, k)?)?;
                    let uk = py_float(key(upper, k)?)?;
                    set_key(&mut section, k, fnum(lk + share * (uk - lk)));
                }
                let keep = profile_region(&section)?;
                let mut distances = vec![];
                for q in stock.exterior_coords()? {
                    distances.push(rc(Geometry::point(q.0, q.1)?).distance(&keep)?);
                }
                let distance = pmax_iter(distances).ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
                let count = std::cmp::max(1, py_ceil(distance / (tool.diameter()? * 0.4))?);
                for i in (0..count).rev() {
                    for poly in polygons(&offset(&keep, tool.radius()? + i as f64 * tool.diameter()? * 0.4)?)? {
                        if exterior(&poly)?.distance(&stock)? <= tool.radius()? + EPS {
                            path.chain(&poly.exterior_coords()?, z, false, None, None)?;
                        }
                    }
                }
            }
        }
        Ok(vec![path.finish()?])
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._part_frame_center @ 4211131956cd
    pub fn _part_frame_center(&self) -> ScResult<Pt> {
        if !get(&self.centre, "x").is_null() && !get(&self.centre, "y").is_null() {
            return Ok((py_float(key(&self.centre, "x")?)?, py_float(key(&self.centre, "y")?)?));
        }
        let bbox = if is_dict(&self.part) { get(&self.part, "bounding_box") } else { &NONE };
        if is_dict(bbox) {
            let attempt = (|| -> ScResult<Option<Pt>> {
                let mut vals = vec![];
                for k in ["x_min", "x_max", "y_min", "y_max"] {
                    vals.push(py_float(key(bbox, k)?)?);
                }
                if vals.iter().all(|v| v.is_finite()) {
                    return Ok(Some(((vals[0] + vals[1]) / 2.0, (vals[2] + vals[3]) / 2.0)));
                }
                Ok(None)
            })();
            match attempt {
                Ok(Some(found)) => return Ok(found),
                Ok(None) => {}
                Err(e) if is_value_error(&e) || matches!(e, ScError::KeyError(_) | ScError::TypeError(_)) => {}
                Err(e) => return Err(e),
            }
        }
        Ok((0.0, 0.0))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._part_outline @ ed055970ba54
    pub fn _part_outline(&self) -> ScResult<Option<Geom>> {
        let empty = json!({});
        let part = if is_dict(&self.part) { &self.part } else { &empty };
        let (cx, cy) = self._part_frame_center()?;
        let caught = |e: &ScError| is_value_error(e) || matches!(e, ScError::IndexError(_) | ScError::TypeError(_));
        // 1. Union of face outer loops from the part record (handles non-rectangular / rounded plates cleanly).
        let mut loop_polys = vec![];
        for face in items_if_list(get(&part, "faces")) {
            if !is_dict(face) {
                continue;
            }
            for lp in items_if_list(get(face, "loops")) {
                if !is_dict(lp) {
                    continue;
                }
                let pts3 = get(lp, "points_3d");
                let mut pts2: Option<Vec<Pt>> = None;
                if is_list(pts3) && as_list(pts3).len() >= 3 {
                    let found = (|| -> ScResult<Vec<Pt>> {
                        let mut out = vec![];
                        for pt in as_list(pts3) {
                            out.push((py_float(idx(pt, 0)?)? - cx, py_float(idx(pt, 1)?)? - cy));
                        }
                        Ok(out)
                    })();
                    pts2 = match found {
                        Ok(v) => Some(v),
                        Err(e) if caught(&e) => None,
                        Err(e) => return Err(e),
                    };
                } else if matches!(get(face, "type"), Value::String(s) if s == "plane")
                    && matches!(get(face, "axis"), Value::String(s) if s == "z")
                {
                    let raw = get(lp, "points");
                    if is_list(raw) && as_list(raw).len() >= 3 {
                        let found = (|| -> ScResult<Vec<Pt>> {
                            let mut out = vec![];
                            for pt in as_list(raw) {
                                out.push((py_float(idx(pt, 0)?)?, py_float(idx(pt, 1)?)?));
                            }
                            Ok(out)
                        })();
                        pts2 = match found {
                            Ok(v) => Some(v),
                            Err(e) if caught(&e) => None,
                            Err(e) => return Err(e),
                        };
                    }
                }
                if let Some(pts) = pts2 {
                    if pts.len() >= 3 {
                        let poly = rc(rc(Geometry::polygon(&pts, &[])?).buffer(0.0, (16) as i32, Cap::Round, Join::Round, 5.0)?);
                        if !poly.is_empty()? && poly.area()? > EPS {
                            loop_polys.push(poly);
                        }
                    }
                }
            }
        }
        if !loop_polys.is_empty() {
            if let Some(merged_poly) = largest(polygons(&geo::unary_union(&loop_polys)?)?)? {
                if merged_poly.area()? > EPS {
                    return Ok(Some(rc(Geometry::polygon(&merged_poly.exterior_coords()?, &[])?)));
                }
            }
        }
        // 2. Structured outer profile on the part record.
        for item in items_if_list(get(&part, "profiles")) {
            let prof = if is_dict(item) && is_dict(get(item, "profile")) { get(item, "profile") } else { item };
            if is_dict(prof) {
                match profile_region(prof) {
                    Ok(region) => {
                        if let Some(poly) = largest(polygons(&region)?)? {
                            return Ok(Some(poly));
                        }
                    }
                    Err(e) if is_value_error(&e) || matches!(e, ScError::TypeError(_)) => continue,
                    Err(e) => return Err(e),
                }
            }
        }
        // 3. Laser blank outline stored on plan.stock (d2o#2120).
        let stock = {
            let s = get(&self.plan, "stock");
            if truthy(s) { s.clone() } else { json!({}) }
        };
        let outline_mm = get(&stock, "outline_mm");
        if is_list(outline_mm) && as_list(outline_mm).len() >= 3 {
            let found = (|| -> ScResult<Option<Geom>> {
                let mut pts = vec![];
                for pt in as_list(outline_mm) {
                    pts.push((py_float(idx(pt, 0)?)?, py_float(idx(pt, 1)?)?));
                }
                Ok(largest(polygons(&rc(rc(Geometry::polygon(&pts, &[])?).buffer(0.0, (16) as i32, Cap::Round, Join::Round, 5.0)?))?)?)
            })();
            match found {
                Ok(Some(poly)) => return Ok(Some(rc(Geometry::polygon(&poly.exterior_coords()?, &[])?))),
                Ok(None) => {}
                Err(e) if caught(&e) => {}
                Err(e) => return Err(e),
            }
        }
        // 4. Part bounding box (rectangular plates).
        let bbox = get(&part, "bounding_box");
        if is_dict(bbox) {
            let found = (|| -> ScResult<Option<Geom>> {
                let mut v = vec![];
                for k in ["x_min", "x_max", "y_min", "y_max"] {
                    v.push(py_float(key(bbox, k)?)?);
                }
                let (x0, x1, y0, y1) = (v[0], v[1], v[2], v[3]);
                if x1 - x0 > EPS && y1 - y0 > EPS {
                    return Ok(Some(rc(shapely::box_(x0 - cx, y0 - cy, x1 - cx, y1 - cy, true)?)));
                }
                Ok(None)
            })();
            match found {
                Ok(Some(g)) => return Ok(Some(g)),
                Ok(None) => {}
                Err(e) if is_value_error(&e) || matches!(e, ScError::KeyError(_) | ScError::TypeError(_)) => {}
                Err(e) => return Err(e),
            }
        }
        // 5. Laser blank box dimensions as final fallback.
        if matches!(get(&stock, "source"), Value::String(s) if s == "laser_blank") {
            let found = (|| -> ScResult<Option<Geom>> {
                let (length, width) = (py_float(key(&stock, "length")?)?, py_float(key(&stock, "width")?)?);
                if length > EPS && width > EPS {
                    return Ok(Some(rc(shapely::box_(-length / 2.0, -width / 2.0, length / 2.0, width / 2.0, true)?)));
                }
                Ok(None)
            })();
            match found {
                Ok(Some(g)) => return Ok(Some(g)),
                Ok(None) => {}
                Err(e) if is_value_error(&e) || matches!(e, ScError::KeyError(_) | ScError::TypeError(_)) => {}
                Err(e) => return Err(e),
            }
        }
        Ok(None)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.edge_outline @ 0c8868fde988
    pub fn edge_outline(&self, selector: &str, length: f64, op: Option<&Value>) -> ScResult<Geom> {
        let p = match op {
            Some(o) => params_or_empty(o),
            None => json!({}),
        };
        if is_dict(get(&p, "profile")) {
            let region = profile_region(key(&p, "profile")?)?;
            if let Some(outline) = largest(polygons(&region)?)? {
                return Ok(rc((&outline).orient(1.0)?));
            }
        }
        let mut profiles: Vec<Value> = as_list(get(&self.plan, "operations"))
            .iter()
            .filter(|o| {
                let op_p = params_or_empty(o);
                op_type(o) == "finish_envelope" && is_dict(get(&op_p, "profile")) && {
                    let s = selector_of(&op_p, "face_selector", ">Z");
                    s == ">Z" || s == "<Z"
                }
            })
            .cloned()
            .collect();
        profiles.sort_by_key(|o| selector_of(&params_or_empty(o), "face_selector", ">Z") != selector);
        let mut candidates = vec![];
        for o in &profiles {
            let region = profile_region(key(op_params(o), "profile")?)?;
            if let Some(outline) = largest(polygons(&region)?)? {
                candidates.push(outline);
            }
        }
        if !candidates.is_empty() {
            if length != 0.0 {
                let exact = try_filter(candidates.iter(), |poly| Ok((exterior(&poly)?.length()? - length).abs() <= pmax(1.0, 0.02 * length)))?.into_iter().next();
                if let Some(exact) = exact {
                    return Ok(rc((exact).orient(1.0)?));
                }
            }
            return Ok(rc((&largest(candidates)?.unwrap()).orient(1.0)?));
        }
        if let Some(outline) = self._part_outline()? {
            return Ok(rc((&outline).orient(1.0)?));
        }
        Err(ScError::value_error("The edge break has no outside profile step or part outline."))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._edge_break_chains @ 6433796152ff
    pub fn _edge_break_chains(&self, outline: &Geom, op: &Value, length: f64) -> ScResult<(bool, Vec<Geom>)> {
        let p = params_or_empty(op);
        let (cx, cy) = self._part_frame_center()?;
        let face_ids: StrSet = as_list(get(&p, "face_ids")).iter().map(py_str).collect();
        let blend_ids: StrSet = as_list(get(&p, "blend_face_ids")).iter().map(py_str).collect();
        type FBox = (f64, f64, f64, f64);
        let mut straight: Vec<(FBox, Option<Pt>)> = vec![];
        let mut blends: Vec<FBox> = vec![];
        let empty = json!({});
        let part = if truthy(&self.part) { &self.part } else { &empty };
        let mut by_id: IndexMap<String, Value> = IndexMap::new();
        for face in items_if_list(get(&part, "faces")) {
            if is_dict(face) && truthy(get(face, "id")) {
                by_id.insert(py_str(get(face, "id")), face.clone());
            }
        }
        let shifted_box = |b: &IndexMap<String, f64>| -> ScResult<FBox> {
            let g = |k: &str| b.get(k).copied().ok_or_else(|| ScError::key_error(format!("'{k}'")));
            Ok((g("x_min")? - cx, g("x_max")? - cx, g("y_min")? - cy, g("y_max")? - cy))
        };
        for fid in &face_ids {
            if let Some(face) = by_id.get(fid) {
                let fbox = if truthy(face) { ext_edge_box(face) } else { None };
                if let Some(fbox) = fbox {
                    straight.push((shifted_box(&fbox)?, ext_edge_outward(face)?));
                }
            }
        }
        for fid in &blend_ids {
            if let Some(face) = by_id.get(fid) {
                let fbox = if truthy(face) { ext_edge_box(face) } else { None };
                if let Some(fbox) = fbox {
                    blends.push(shifted_box(&fbox)?);
                }
            }
        }
        if straight.is_empty() && blends.is_empty() {
            for item in items_if_list(get(&p, "edge_faces")) {
                if !is_dict(item) || !is_list(get(item, "bbox")) || as_list(get(item, "bbox")).len() != 4 {
                    continue;
                }
                let b = as_list(get(item, "bbox"));
                let (x0, x1, y0, y1) = (py_float(&b[0])?, py_float(&b[1])?, py_float(&b[2])?, py_float(&b[3])?);
                let shifted = (x0 - cx, x1 - cx, y0 - cy, y1 - cy);
                if truthy(get(item, "blend")) {
                    blends.push(shifted);
                } else {
                    let out = get(item, "outward");
                    let outward = if is_list(out) && as_list(out).len() == 2 {
                        Some((py_float(&as_list(out)[0])?, py_float(&as_list(out)[1])?))
                    } else {
                        None
                    };
                    straight.push((shifted, outward));
                }
            }
        }
        if straight.is_empty() && blends.is_empty() {
            // Legacy caller with no face metadata: allow full-perimeter breaks; reject ambiguous partial lengths.
            if length == 0.0 || (exterior(&outline)?.length()? - length).abs() <= pmax(1.0, 0.02 * length) {
                return Ok((true, vec![]));
            }
            return Err(ScError::value_error("The partial edge break has no face geometry identifying which edges to cut."));
        }
        let ring = outline.exterior_coords()?;
        let mut matched_segments: Vec<(Pt, Pt)> = vec![];
        for w in ring.windows(2) {
            let (a, b) = (w[0], w[1]);
            let seg_len = py_dist2(a, b);
            if seg_len <= EPS {
                continue;
            }
            let (tx, ty) = ((b.0 - a.0) / seg_len, (b.1 - a.1) / seg_len);
            let (nx, ny) = (ty, -tx); // outward normal (RIGHT of CCW outline)
            let n_seg = a.0 * nx + a.1 * ny;
            let mut intervals: Vec<(f64, f64)> = vec![];
            for (fb, fnormal) in &straight {
                if let Some(fnv) = fnormal {
                    if fnv.0 * nx + fnv.1 * ny < 0.95 {
                        continue;
                    }
                }
                let corners = [(fb.0, fb.2), (fb.0, fb.3), (fb.1, fb.2), (fb.1, fb.3)];
                let n_vals: Vec<f64> = corners.iter().map(|(x, y)| x * nx + y * ny).collect();
                if (n_seg - pmax_iter(n_vals.iter().copied()).unwrap()).abs() > 0.5 {
                    continue;
                }
                let t_vals: Vec<f64> = corners.iter().map(|(x, y)| (x - a.0) * tx + (y - a.1) * ty).collect();
                let mut lo = pmax(0.0, pmin_iter(t_vals.iter().copied()).unwrap());
                let mut hi = pmin(seg_len, pmax_iter(t_vals.iter().copied()).unwrap());
                if hi - lo > 0.05 {
                    if lo <= 0.5 {
                        lo = 0.0;
                    }
                    if seg_len - hi <= 0.5 {
                        hi = seg_len;
                    }
                    intervals.push((lo, hi));
                }
            }
            let (mid_x, mid_y) = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
            for bb in &blends {
                if bb.0 - 0.5 <= mid_x && mid_x <= bb.1 + 0.5 && bb.2 - 0.5 <= mid_y && mid_y <= bb.3 + 0.5 {
                    intervals.push((0.0, seg_len));
                    break;
                }
            }
            if intervals.is_empty() {
                continue;
            }
            intervals.sort_by(|x, y| cmp_f(x.0, y.0).then(cmp_f(x.1, y.1)));
            let mut merged_iv: Vec<[f64; 2]> = vec![];
            for (lo, hi) in intervals {
                match merged_iv.last_mut() {
                    Some(last) if lo <= last[1] + 0.05 => last[1] = pmax(last[1], hi),
                    _ => merged_iv.push([lo, hi]),
                }
            }
            for [lo, hi] in merged_iv {
                let p0 = if lo <= EPS { a } else { (a.0 + tx * lo, a.1 + ty * lo) };
                let p1 = if seg_len - hi <= EPS { b } else { (a.0 + tx * hi, a.1 + ty * hi) };
                matched_segments.push((p0, p1));
            }
        }
        if matched_segments.is_empty() {
            return Err(ScError::value_error("The edge break faces do not match any edge of the part outline."));
        }
        // Join contiguous CCW sub-segments into ordered chains (including wrap-around across the ring seam).
        let mut chains: Vec<Vec<Pt>> = vec![];
        for (p0, p1) in matched_segments {
            match chains.last_mut() {
                Some(last) if py_dist2(*last.last().unwrap(), p0) <= 0.05 => last.push(p1),
                _ => chains.push(vec![p0, p1]),
            }
        }
        if chains.len() > 1 && py_dist2(*chains.last().unwrap().last().unwrap(), chains[0][0]) <= 0.05 {
            let last = chains.pop().unwrap();
            let mut joined: Vec<Pt> = last[..last.len() - 1].to_vec();
            joined.extend(chains[0].iter().copied());
            chains[0] = joined;
        }
        let mut total_matched = 0.0;
        for pts in &chains {
            total_matched += rc(Geometry::line_string(pts)?).length()?;
        }
        let outline_length = exterior(&outline)?.length()?;
        if chains.len() == 1
            && py_dist2(chains[0][0], *chains[0].last().unwrap()) <= 0.05
            && total_matched >= outline_length - pmax(0.5, 0.01 * outline_length)
        {
            return Ok((true, vec![]));
        }
        let mut kept = vec![];
        for pts in chains.iter() {
            if Geometry::line_string(pts)?.length()? > EPS {
                kept.push(rc(Geometry::line_string(pts)?));
            }
        }
        Ok((false, kept))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._open_lead @ 5e3d46882607
    pub fn _open_lead(endpoint: Pt, neighbor: Pt, outline: &Geom, away: &Geom, lead: f64, tool_radius: f64) -> ScResult<Pt> {
        let (dx, dy) = (endpoint.0 - neighbor.0, endpoint.1 - neighbor.1);
        let norm = py_hypot(dx, dy);
        if norm > EPS {
            let (ux, uy) = (dx / norm, dy / norm);
            let ext = (endpoint.0 + ux * lead, endpoint.1 + uy * lead);
            let step_out = (endpoint.0 + ux * 0.05, endpoint.1 + uy * 0.05);
            if outline.distance(&rc(Geometry::point(ext.0, ext.1)?))? >= tool_radius + 0.5
                && rc(rc(Geometry::line_string(&[step_out, ext])?).intersection(outline)?).length()? <= EPS
            {
                return Ok(ext);
            }
        }
        let entry = rc(away.interpolate(away.project(&rc(Geometry::point(endpoint.0, endpoint.1)?), false)?, false)?);
        Ok((entry.x()?, entry.y()?))
    }

    /// Build 2D XY deck/boss outlines at the Z level of the edge-break faces by unioning
    /// horizontal planar faces at the chamfer/round Z-band together with the edge-break faces
    /// themselves. Handles stepped bosses, raised decks, and non-silhouette top/bottom edges
    /// (e.g., NIST CTC-01's raised hexagonal boss atop a wider rectangular base plate).
    fn _edge_break_deck_outlines(&self, selector: &str, op: &Value) -> ScResult<Vec<Geom>> {
        let p = params_or_empty(op);
        let (cx, cy) = self._part_frame_center()?;
        let empty = json!({});
        let part = if truthy(&self.part) { &self.part } else { &empty };
        let mut eb_ids: StrSet = as_list(get(&p, "face_ids")).iter().map(py_str).collect();
        eb_ids.extend(as_list(get(&p, "blend_face_ids")).iter().map(py_str));
        if eb_ids.is_empty() {
            return Ok(vec![]);
        }
        let is_top = selector == ">Z";
        let mut z_ref: Option<f64> = None;
        let faces = items_if_list(get(&part, "faces"));
        for face in faces {
            if !is_dict(face) {
                continue;
            }
            let fid = py_str(get(face, "id"));
            if !eb_ids.contains(&fid) {
                continue;
            }
            if let Some(fb) = ext_edge_box(face) {
                let zv = if is_top { fb.get("z_max").copied() } else { fb.get("z_min").copied() };
                if let Some(z) = zv {
                    z_ref = Some(match z_ref {
                        None => z,
                        Some(cur) => if is_top { pmax(cur, z) } else { pmin(cur, z) },
                    });
                }
            }
        }
        let Some(z_target) = z_ref else {
            return Ok(vec![]);
        };
        let caught = |e: &ScError| is_value_error(e) || matches!(e, ScError::IndexError(_) | ScError::TypeError(_));
        let face_poly = |face: &Value| -> ScResult<Vec<Geom>> {
            let mut out = vec![];
            for lp in items_if_list(get(face, "loops")) {
                if !is_dict(lp) {
                    continue;
                }
                let pts3 = get(lp, "points_3d");
                let mut pts2: Option<Vec<Pt>> = None;
                if is_list(pts3) && as_list(pts3).len() >= 3 {
                    let parsed = (|| -> ScResult<Vec<Pt>> {
                        let mut pts = Vec::with_capacity(as_list(pts3).len());
                        for pt in as_list(pts3) {
                            pts.push((py_float(idx(pt, 0)?)? - cx, py_float(idx(pt, 1)?)? - cy));
                        }
                        Ok(pts)
                    })();
                    pts2 = match parsed {
                        Ok(v) => Some(v),
                        Err(e) if caught(&e) => None,
                        Err(e) => return Err(e),
                    };
                } else if matches!(get(face, "type"), Value::String(s) if s == "plane")
                    && matches!(get(face, "axis"), Value::String(s) if s == "z")
                {
                    let raw = get(lp, "points");
                    if is_list(raw) && as_list(raw).len() >= 3 {
                        let parsed = (|| -> ScResult<Vec<Pt>> {
                            let mut pts = Vec::with_capacity(as_list(raw).len());
                            for pt in as_list(raw) {
                                pts.push((py_float(idx(pt, 0)?)?, py_float(idx(pt, 1)?)?));
                            }
                            Ok(pts)
                        })();
                        pts2 = match parsed {
                            Ok(v) => Some(v),
                            Err(e) if caught(&e) => None,
                            Err(e) => return Err(e),
                        };
                    }
                }
                if let Some(pts) = pts2 {
                    if pts.len() >= 3 {
                        let poly = rc(rc(Geometry::polygon(&pts, &[])?).buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
                        if !poly.is_empty()? && poly.area()? > EPS {
                            out.push(poly);
                        }
                    }
                }
            }
            Ok(out)
        };
        let mut deck_polys: Vec<Geom> = Vec::new();
        for face in faces {
            if !is_dict(face) {
                continue;
            }
            let fid = py_str(get(face, "id"));
            let is_eb = eb_ids.contains(&fid);
            let is_deck_plane = if !is_eb && matches!(get(face, "type"), Value::String(s) if s == "plane") {
                if let Some(fb) = ext_edge_box(face) {
                    let z0 = fb.get("z_min").copied().unwrap_or(f64::NAN);
                    let z1 = fb.get("z_max").copied().unwrap_or(f64::NAN);
                    (z1 - z0).abs() <= 0.15 && (if is_top { (z1 - z_target).abs() } else { (z0 - z_target).abs() }) <= 0.15
                } else {
                    false
                }
            } else {
                false
            };
            if is_eb || is_deck_plane {
                deck_polys.extend(face_poly(face)?);
            }
        }
        if deck_polys.is_empty() {
            return Ok(vec![]);
        }
        let merged = geo::unary_union(&deck_polys)?;
        let mut out = Vec::new();
        for poly in polygons(&merged)? {
            if poly.area()? > EPS {
                // Exterior outline of each boss/deck polygon (CCW).
                out.push(rc(Geometry::polygon(&poly.exterior_coords()?, &[])?.orient(1.0)?));
                // Also include interior cutout rings as candidate outlines (oriented CCW so the
                // matcher tests outward normals; caller detects interior cutouts when needed).
                for hole in poly.interiors_coords()? {
                    if hole.len() >= 4 {
                        let hp = rc(Geometry::polygon(&hole, &[])?.buffer(0.0, 16, Cap::Round, Join::Round, 5.0)?);
                        if !hp.is_empty()? && hp.area()? > EPS {
                            out.push(rc((&hp).orient(1.0)?));
                        }
                    }
                }
            }
        }
        Ok(out)
    }

    /// Direct fallback when edge-break faces lie on stepped/interior edges without a matching
    /// closed deck loop: extracts the outer lip segments directly from each chamfer face's
    /// 3D boundary loop at `z ≈ z_bot` (for `>Z`) or `z ≈ z_top` (for `<Z`), oriented so the
    /// face's outward XY normal lies to the right (matching CCW outline convention).
    fn _edge_break_lip_chains(&self, selector: &str, op: &Value) -> ScResult<Vec<Geom>> {
        let p = params_or_empty(op);
        let (cx, cy) = self._part_frame_center()?;
        let empty = json!({});
        let part = if truthy(&self.part) { &self.part } else { &empty };
        let face_ids: StrSet = as_list(get(&p, "face_ids")).iter().map(py_str).collect();
        if face_ids.is_empty() {
            return Ok(vec![]);
        }
        let is_top = selector == ">Z";
        let mut segs: Vec<(Pt, Pt)> = Vec::new();
        for face in items_if_list(get(&part, "faces")) {
            if !is_dict(face) {
                continue;
            }
            let fid = py_str(get(face, "id"));
            if !face_ids.contains(&fid) {
                continue;
            }
            let Some(fb) = ext_edge_box(face) else { continue };
            let lip_z = if is_top {
                fb.get("z_min").copied().unwrap_or(f64::NAN)
            } else {
                fb.get("z_max").copied().unwrap_or(f64::NAN)
            };
            if !lip_z.is_finite() {
                continue;
            }
            let outward = ext_edge_outward(face)?;
            for lp in items_if_list(get(face, "loops")) {
                let pts3 = get(lp, "points_3d");
                if !is_list(pts3) || as_list(pts3).len() < 3 {
                    continue;
                }
                let mut ring3: Vec<(f64, f64, f64)> = Vec::new();
                for pt in as_list(pts3) {
                    if let (Ok(x), Ok(y), Ok(z)) = (py_float(idx(pt, 0)?), py_float(idx(pt, 1)?), py_float(idx(pt, 2)?)) {
                        ring3.push((x - cx, y - cy, z));
                    }
                }
                if ring3.len() < 3 {
                    continue;
                }
                if py_dist2((ring3[0].0, ring3[0].1), (ring3.last().unwrap().0, ring3.last().unwrap().1)) > 1e-4 {
                    ring3.push(ring3[0]);
                }
                for w in ring3.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    if (a.2 - lip_z).abs() <= 0.2 && (b.2 - lip_z).abs() <= 0.2 {
                        let pa = (a.0, a.1);
                        let pb = (b.0, b.1);
                        let len = py_dist2(pa, pb);
                        if len <= 0.05 {
                            continue;
                        }
                        let (mut p0, mut p1) = (pa, pb);
                        if let Some((ox, oy)) = outward {
                            let (tx, ty) = ((p1.0 - p0.0) / len, (p1.1 - p0.1) / len);
                            let (nx, ny) = (ty, -tx);
                            if nx * ox + ny * oy < 0.0 {
                                std::mem::swap(&mut p0, &mut p1);
                            }
                        }
                        segs.push((p0, p1));
                    }
                }
            }
        }
        let mut chains: Vec<Geom> = Vec::new();
        for (p0, p1) in segs {
            chains.push(rc(Geometry::line_string(&[p0, p1])?));
        }
        Ok(chains)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.edge_break @ af483bfb8ad5
    pub fn edge_break(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = params_or_empty(op);
        let selector = selector_of(&p, "face_selector", ">Z");
        if selector != ">Z" && selector != "<Z" {
            return Err(ScError::value_error("An edge break is along the outline at a Z face."));
        }
        let size = number(get(&p, "size_mm"), "edge break size", true)?;
        let rounding = matches!(get(&p, "kind"), Value::String(s) if s == ROUND);
        let length = float_or0(get(&p, "length_mm"))?;
        let primary_outline = self.edge_outline(&selector, length, Some(op))?;
        let matched_targets: Vec<(Geom, bool, Vec<Geom>)> = match self._edge_break_chains(&primary_outline, op, length) {
            Ok((closed, chains)) => vec![(primary_outline.clone(), closed, chains)],
            Err(primary_err) => {
                // Edge-break faces did not lie on the outermost 2D silhouette (e.g. a raised boss,
                // stepped upper deck, or interior cutout loop). Match against actual face boundary
                // loops at the chamfer/round Z level before failing.
                let mut found: Vec<(Geom, bool, Vec<Geom>)> = Vec::new();
                for deck in self._edge_break_deck_outlines(&selector, op)? {
                    if let Ok((closed, chains)) = self._edge_break_chains(&deck, op, length) {
                        found.push((deck, closed, chains));
                    }
                }
                if !found.is_empty() {
                    found
                } else {
                    let lip_chains = self._edge_break_lip_chains(&selector, op)?;
                    if !lip_chains.is_empty() {
                        vec![(primary_outline.clone(), false, lip_chains)]
                    } else {
                        return Err(primary_err);
                    }
                }
            }
        };
        let closed = matched_targets.len() == 1 && matched_targets[0].1;
        let (_, top, bottom) = self.bounds(&selector)?;
        let stock = get(&self.plan, "stock");
        let datums = get(if truthy(stock) { stock } else { &NONE }, "datums");
        let datums = if truthy(datums) { datums.clone() } else { json!({}) };
        let plane: Option<f64> = if selector == ">Z" {
            let v = get(&datums, "part_top_mm");
            if v.is_null() { None } else { Some(py_float(v)?) }
        } else if !get(&datums, "part_bottom_mm").is_null() {
            Some(-py_float(key(&datums, "part_bottom_mm")?)?)
        } else {
            None
        };
        let plane = match plane {
            None => top,
            Some(x) => pmin(x, top),
        };
        let max_depth = pmax(plane - bottom, 0.0);
        let tool = self.tool(op, if rounding { &["corner_round"] } else { &["chamfer"] }, ToolArgs {
            wanted: wanted.cloned(),
            depth: size + if rounding { 0.0 } else { pmin(0.5, pmax(max_depth - size, 0.0)) },
            ..Default::default()
        })?;
        let row = tool.row.clone();
        let tip_value = or(get(&row, "tip_diameter_mm"), get(&tool.cutter, "tip_diameter_mm"));
        let tip = (if truthy(tip_value) { py_float(tip_value)? } else { 0.0 }) / 2.0;
        let reach_value = or(or(get(&row, "reach_mm"), get(&row, "stickout_mm")), get(&tool.cutter, "reach_mm"));
        let reach = if truthy(reach_value) { py_float(reach_value)? } else { tool.depth()? };
        let passes: Vec<(f64, f64)>;
        let extra: Value;
        if rounding {
            let radius = number(or(get(&row, "radius_mm"), get(&tool.cutter, "radius_mm")), "corner-rounding radius", true)?;
            passes = ext_edge_break_passes(ROUND, size, tip, tool.radius()?, Some(radius), None, None)?;
            let deepest = pmax_iter(passes.iter().map(|(d, _)| *d)).ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
            if deepest > pmin(tool.depth()?, reach) + EPS {
                return Err(ScError::value_error("The edge break is deeper than the cutting length of the mill."));
            }
            extra = json!({"radius_mm": fnum(radius), "tip_diameter_mm": fnum(2.0 * tip)});
        } else {
            let angle = number(
                or(
                    or(get(&row, "tip_angle_deg"), get(&row, "angle_deg")),
                    or(
                        or(get(&tool.cutter, "tip_angle_deg"), get(&tool.cutter, "angle_deg")),
                        &json!(90.0),
                    ),
                ),
                "chamfer angle",
                true,
            )?;
            if (angle - CHAMFER_ANGLE_DEG).abs() > 0.5 {
                return Err(ScError::value_error("An edge chamfer of 45° needs a 90° chamfer mill."));
            }
            let cone = pmin(tool.radius()? - tip, tool.depth()?);
            passes = ext_edge_break_passes("chamfer", size, tip, tool.radius()?, None, Some(cone), Some(max_depth))?;
            let deepest = pmax_iter(passes.iter().map(|(d, _)| *d)).ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
            if deepest > reach + EPS {
                return Err(ScError::value_error("The edge break is deeper than the reach of the mill."));
            }
            extra = json!({"tip_angle_deg": fnum(angle), "tip_diameter_mm": fnum(2.0 * tip)});
        }
        // For multi-pass (stepped) deep chamfers, clear stock laterally from the outer wall inward at each upper depth
        // band so the next deeper pass's shank never collides with uncut stock near the outer edge (d2o#2221).
        let mut expanded: Vec<(f64, f64)> = vec![];
        if !rounding && passes.len() > 1 {
            let cone = pmin(tool.radius()? - tip, tool.depth()?);
            for (i, (depth, distance)) in passes.iter().copied().enumerate() {
                if i < passes.len() - 1 && distance < tip - EPS {
                    let next_depth = passes[i + 1].0;
                    let h_clear = pmax(cone - (next_depth - depth), 0.0);
                    let r_clear = tip + h_clear;
                    if distance + r_clear < 0.0 - EPS {
                        let d_outer = 0.0;
                        let span = d_outer - distance;
                        let step = pmax(2.0 * r_clear / 2f64.sqrt() - 0.05, 0.25);
                        let n_lat = std::cmp::max(1, py_ceil(span / step - EPS)?);
                        for j in 0..=n_lat {
                            expanded.push((depth, d_outer - span * j as f64 / n_lat as f64));
                        }
                        continue;
                    }
                }
                expanded.push((depth, distance));
            }
        } else {
            expanded = passes.clone();
        }
        let mut path = self.path("edge_break", &selector, &tool)?;
        // Each pass starts and ends clear of the part: the cutter goes down outside the outline, then in to the pass.
        let widest = pmax_iter(expanded.iter().map(|(_, d)| *d)).ok_or_else(|| ScError::value_error("max() arg is an empty sequence"))?;
        let lead = tool.radius()? + 1.0;
        for (outline, target_closed, chains) in &matched_targets {
            let away = exterior(&*offset(outline, pmax(widest, 0.0) + tool.radius()? + 1.0)?)?;
            if *target_closed {
                for (depth, distance) in &expanded {
                    let shape = if distance.abs() > EPS { offset(outline, *distance)? } else { outline.clone() };
                    for poly in polygons(&shape)? {
                        let ring = poly.exterior_coords()?;
                        let entry = rc(away.interpolate(away.project(&rc(Geometry::point(ring[0].0, ring[0].1)?), false)?, false)?);
                        let mut points = vec![(entry.x()?, entry.y()?)];
                        points.extend(ring.iter().copied());
                        points.push((entry.x()?, entry.y()?));
                        path.chain(&points, plane - depth, false, None, None)?;
                    }
                }
            } else {
                for (depth, distance) in &expanded {
                    for chain in chains {
                        let shifted = if distance.abs() > EPS {
                            // CCW chain: right (negative offset_curve) is outside the part, left (positive) is inside.
                            offset_curve(chain, -distance, resolution(distance.abs())?, if *distance > 0.0 { "round" } else { "mitre" })?
                        } else {
                            chain.clone()
                        };
                        for piece in lines(&shifted)? {
                            let coords = piece.coords()?;
                            if coords.len() < 2 {
                                continue;
                            }
                            let start_pt = Self::_open_lead(coords[0], coords[1], outline, &away, lead, tool.radius()?)?;
                            let end_pt = Self::_open_lead(coords[coords.len() - 1], coords[coords.len() - 2], outline, &away, lead, tool.radius()?)?;
                            let mut points = vec![start_pt];
                            points.extend(coords.iter().copied());
                            points.push(end_pt);
                            path.chain(&points, plane - depth, false, None, None)?;
                        }
                    }
                }
            }
        }
        if path.moves.is_empty() {
            return Ok(vec![]);
        }
        let mut result = path.finish()?;
        match result.get_mut("tool") {
            Some(Value::Object(t)) => {
                for (k, v) in as_dict(&extra).unwrap() {
                    t.insert(k.clone(), v.clone());
                }
            }
            _ => return Err(ScError::key_error("'tool'")),
        }
        // Preserve exact edge-break geometry (chamfer/round size, top face Z, tip offset, floor Z,
        // closed-loop flag, pass count) on toolpath metadata so ClearNC lowers single-pass edge
        // breaks cleanly onto native `edge_break` without losing Z face or tip-clearance fidelity.
        let face_w = path.world((0.0, 0.0, plane));
        let floor_w = path.world((0.0, 0.0, bottom));
        if let Some(meta) = result.pointer_mut("/toolpath/metadata") {
            let mut eb_meta = JsonMap::new();
            eb_meta.insert("kind".into(), json!(if rounding { ROUND } else { "chamfer" }));
            eb_meta.insert("side".into(), json!("outside"));
            eb_meta.insert("size_mm".into(), fnum(py_round(size, 4)));
            eb_meta.insert("closed".into(), json!(closed));
            eb_meta.insert("pass_count".into(), json!(expanded.len()));
            eb_meta.insert(
                "z_face_point".into(),
                json!([fnum(face_w[0]), fnum(face_w[1]), fnum(face_w[2])]),
            );
            eb_meta.insert(
                "floor_z_point".into(),
                json!([fnum(floor_w[0]), fnum(floor_w[1]), fnum(floor_w[2])]),
            );
            if expanded.len() == 1 {
                eb_meta.insert("depth_mm".into(), fnum(py_round(expanded[0].0, 4)));
                if !rounding {
                    let tip_off = pmax(expanded[0].0 - size, 0.0);
                    eb_meta.insert("tip_offset_mm".into(), fnum(py_round(tip_off, 4)));
                }
            }
            set_key(meta, "edge_break", Value::Object(eb_meta));
        }
        Ok(vec![result])
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.material_top @ 9eaea8b02b50
    pub fn material_top(&mut self, selector: &str, uv: &[Pt]) -> ScResult<Option<Vec<f64>>> {
        let (u, v, axis, sign) = face_axes(selector)?;
        if axis != 'z' {
            return Ok(None);
        }
        let ledger = match self.material_ledger()? {
            Some(l) => l,
            None => return Ok(None),
        };
        let (cu, cv) = (self.centre_of_axis(u)?, self.centre_of_axis(v)?);
        let us: Vec<f64> = uv.iter().map(|p| p.0 + cu).collect();
        let vs: Vec<f64> = uv.iter().map(|p| p.1 + cv).collect();
        let (xs, ys) = if u == 'x' { (&us, &vs) } else { (&vs, &us) };
        let along = self.centre_of_axis(axis)?;
        let mut tops = vec![f64::NEG_INFINITY; uv.len()];
        // Sort ledger bands top-down so points covered by a higher stock band are skipped on all
        // lower bands, and bbox-filter each band before calling `contains_xy`.
        let mut bands: Vec<(f64, Geom)> = Vec::new();
        for (z0, z1, shape) in ext_ledger_bands(&ledger.borrow()) {
            let shape = match shape {
                Some(s) if !s.is_empty()? => s,
                _ => continue,
            };
            let value = if sign > 0 { z1 - along } else { along - z0 };
            bands.push((value, shape));
        }
        bands.sort_by(|a, b| cmp_f(b.0, a.0));
        let mut cand_idx: Vec<usize> = Vec::new();
        let mut cand_x: Vec<f64> = Vec::new();
        let mut cand_y: Vec<f64> = Vec::new();
        for (value, shape) in bands {
            let (bx0, by0, bx1, by1) = shape.bounds()?;
            cand_idx.clear();
            cand_x.clear();
            cand_y.clear();
            for i in 0..uv.len() {
                if tops[i] >= value {
                    continue;
                }
                let x = xs[i];
                let y = ys[i];
                if x >= bx0 - 1e-6 && x <= bx1 + 1e-6 && y >= by0 - 1e-6 && y <= by1 + 1e-6 {
                    cand_idx.push(i);
                    cand_x.push(x);
                    cand_y.push(y);
                }
            }
            if cand_idx.is_empty() {
                continue;
            }
            let inside = contains_xy(&shape, &cand_x, &cand_y)?;
            for (&idx, &hit) in cand_idx.iter().zip(inside.iter()) {
                if hit {
                    tops[idx] = np_maximum(tops[idx], value);
                }
            }
        }
        Ok(Some(tops))
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.surface @ 2057bb73eada
    pub fn surface(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let p = params_or_empty(op);
        let selector = selector_of(&p, "face_selector", ">Z");
        let mut ids = StrSet::new();
        for item in items_if_list(get(&p, "faces")) {
            if is_dict(item) && truthy(get(item, "id")) {
                ids.insert(py_str(get(item, "id")));
            }
        }
        if ids.is_empty() {
            return Err(ScError::value_error("The 3D surface step names no face."));
        }
        let ball_value = get(&p, "ball_radius_mm");
        let planned = if truthy(ball_value) {
            number(ball_value, "ball radius", true)?
        } else {
            let t = get(&p, "tool");
            let d = get(if truthy(t) { t } else { &NONE }, "diameter_mm");
            number_f((if truthy(d) { py_float(d)? } else { 0.0 }) / 2.0, "ball radius", true)?
        };
        // The reach of the review, else the depth of the faces from the stock face.
        let local = get(&p, "reach_mm");
        let mut reach = match real_number(local) {
            Some(x) if x > 0.0 => x,
            _ => 0.0,
        };
        if reach == 0.0 {
            let mut depths = vec![];
            for item in items_if_list(get(&p, "regions")) {
                if is_dict(item) {
                    depths.push(float_or0(get(item, "depth_mm"))?);
                }
            }
            reach = pmax_iter(depths).unwrap_or(0.0);
        }
        let mut tool = self.tool(op, &["ball_endmill"], ToolArgs { wanted: wanted.cloned(), diameter: Some(2.0 * planned), depth: reach, ..Default::default() })?;
        let part_mesh = match &self.part_mesh {
            Some(m) => m.clone(),
            None => return Err(ScError::value_error("We could not read the part shape for the 3D surface.")),
        };
        let cut300 = |s: String| -> String { s.chars().take(300).collect() };
        let (vertices, triangles, mesh_faces) = match part_mesh() {
            Ok(m) => m,
            Err(error) if error.is_custom("MeshGate") => {
                // the review's size gate of the part mesh: no path, the formula times the step
                return Err(ScError::value_error(cut300(format!("{BALL_BUDGET}: {}", error.message()))));
            }
            Err(error) => {
                // no part shape: no path (the step stays as before)
                return Err(ScError::value_error(cut300(format!("We could not read the part shape for the 3D surface: {}", error.message()))));
            }
        };
        let record_faces: Vec<Value> = {
            let f = get(&self.part, "faces");
            if truthy(f) { as_list(f).to_vec() } else { vec![] }
        };
        let shift = vec![self.centre_of_axis('x')?, self.centre_of_axis('y')?, self.centre_of_axis('z')?];
        let matched = crate::milling_program_check::match_faces(&mesh_faces, &record_faces, &shift)?;
        let mut targets: Vec<usize> = matched.iter().filter(|(_, face)| ids.contains(*face)).map(|(i, _)| *i).collect();
        targets.sort();
        let found_ids: StrSet = targets.iter().map(|i| matched[i].clone()).collect();
        let mut missing: Vec<String> = ids.iter().filter(|i| !found_ids.contains(*i)).cloned().collect();
        if !missing.is_empty() {
            missing.sort();
            return Err(ScError::value_error(format!("The face {} of the 3D surface is not in the part shape.", missing.join(", "))));
        }
        let (u, v, axis, sign) = face_axes(&selector)?;
        if !self._drop_surfaces.contains_key(&selector) {
            let mut frame = [[0.0f64; 3]; 3];
            frame[0][ax(u)] = 1.0;
            frame[1][ax(v)] = 1.0;
            frame[2][ax(axis)] = sign as f64;
            let ds = Rc::new(ball_drop_surface(&vertices, &triangles, frame)?);
            let fds = Rc::new(FastDropSurface::new(ds.clone()));
            self._drop_surfaces.insert(selector.clone(), ds);
            self._fast_drop_surfaces.insert(selector.clone(), fds);
        }
        let surface = self._drop_surfaces[&selector].clone();
        let fast_surface = match self._fast_drop_surfaces.get(&selector) {
            Some(f) => f.clone(),
            None => {
                let f = Rc::new(FastDropSurface::new(surface.clone()));
                self._fast_drop_surfaces.insert(selector.clone(), f.clone());
                f
            }
        };
        let owner = ball_triangle_faces(&mesh_faces, triangles.len())?;
        let target: Vec<bool> = owner.iter().map(|o| *o >= 0 && targets.contains(&(*o as usize))).collect();
        let mut radius = tool.radius()?;
        let setup_scallop = if is_dict(&self.cutting) { get(&self.cutting, "_scallop_mm").clone() } else { Value::Null };
        let scallop = if truthy(&setup_scallop) { py_float(&setup_scallop)? } else { surface_scallop_mm() };
        let mut step = surface_scallop_step(radius, scallop)?;
        let mut semi_step = ball_semi_step_ratio() * step;
        let stock = ball_semi_stock_mm();
        // Before any path work (d2o#2123), on the box of the target triangles grown by the ball.
        let (lo, hi) = ball_surface_lo_hi(&surface);
        let mut low = [f64::NAN; 2];
        let mut high = [f64::NAN; 2];
        for c in 0..2 {
            let picked_lo: Vec<f64> = lo.iter().zip(target.iter()).filter(|(_, t)| **t).map(|(r, _)| r[c]).collect();
            let picked_hi: Vec<f64> = hi.iter().zip(target.iter()).filter(|(_, t)| **t).map(|(r, _)| r[c]).collect();
            if picked_lo.is_empty() {
                return Err(ScError::value_error("zero-size array to reduction operation minimum which has no identity"));
            }
            low[c] = np_min(&picked_lo) - radius;
            high[c] = np_max(&picked_hi) + radius;
        }
        // Quick O(log N) BVH reachability probe before generating full footprints/rows; skip the
        // expensive 4M-triangle quadtree subdivision in `ball_reaches_none` on dense CAD meshes
        // since `fast_ball_surface_rows` itself checks `finish_pieces.is_empty()` in milliseconds.
        if wanted.is_some() && surface.tri.len() < 4_000 && ball_reaches_none(&surface, low, high, radius, &target)? {
            return Err(ScError::value_error("The ball end mill reaches no point of the 3D surface from this setup."));
        }
        // The faces by the row direction that suits them; the footprint of each group, grown by the ball radius.
        let mut groups: IndexMap<i64, Vec<usize>> = IndexMap::new();
        for index in &targets {
            let mask: Vec<bool> = owner.iter().map(|o| *o == *index as i64).collect();
            groups.entry(ball_row_direction(&surface, &mask)?).or_default().push(*index);
        }
        let mut areas: Vec<(i64, Geom)> = vec![];
        for (along, indexes) in &groups {
            let mut prints = vec![];
            for index in indexes {
                let mask: Vec<bool> = owner.iter().map(|o| *o == *index as i64).collect();
                prints.push(ball_footprint(&surface, &mask)?);
            }
            areas.push((*along, geo::unary_union(&prints)?));
        }
        areas.sort_by_key(|(along, _)| *along);
        // Estimate actual BVH-accelerated drop sample points from the true footprint area (not
        // the unpruned bounding box × total part triangle count), so multi-hundred-face 3D CAD
        // surfaces never abort prematurely on Python-era O(N) brute-force budgets.
        let sample_mm = ball_sample_mm().max(1e-6);
        let footprint_area_mm2: f64 = areas
            .iter()
            .map(|(_, area)| area.area().unwrap_or(0.0).max(0.0))
            .sum();
        let grown_area = footprint_area_mm2 + (2.0 * radius) * (footprint_area_mm2.sqrt() * 4.0 + 4.0 * radius);
        let est_points = (grown_area / (step.max(1e-6) * sample_mm) + grown_area / (semi_step.max(1e-6) * sample_mm)) as i64;
        self._ball_work = Some(est_points);
        if est_points > FAST_BALL_POINT_LIMIT {
            return Err(ScError::value_error(format!(
                "{BALL_BUDGET}: the ball end mill path of this 3D surface is {est_points} drop samples, more than {FAST_BALL_POINT_LIMIT}; the formula times the step."
            )));
        }
        let build_pieces = |ball_r: f64, fin_step: f64, sem_step: f64| -> ScResult<(Vec<Vec<[f64; 3]>>, Vec<Vec<[f64; 3]>>)> {
            let centres = |r_use: f64, spacing: f64| -> ScResult<Vec<Vec<[f64; 3]>>> {
                let mut found = vec![];
                for (along, area) in &areas {
                    let region = rc(area.buffer(pmax(r_use - 0.01, 0.01), (16) as i32, Cap::Round, Join::Round, 5.0)?);
                    let (bx0, by0, bx1, by1) = region.bounds().unwrap_or((0.0, 0.0, 0.0, 0.0));
                    let bw = (bx1 - bx0).abs().max(1e-6);
                    let bh = (by1 - by0).abs().max(1e-6);
                    let aspect = (bw / bh).max(bh / bw);
                    // Preserve `milling_ball_path::surface_rows` ruled longitudinal compaction on
                    // elongated moderate-density surfaces; use O(log N) BVH on dense 3D CAD meshes.
                    if aspect >= 2.4 && surface.tri.len() < 4_000 {
                        found.extend(ball_surface_rows(&surface, &region, *along, spacing, r_use, &target)?);
                    } else {
                        found.extend(fast_ball_surface_rows(&fast_surface, &region, *along, spacing, r_use, &target)?);
                    }
                }
                Ok(found)
            };
            Ok((centres(ball_r, fin_step)?, centres(ball_r + stock, sem_step)?))
        };
        let (mut finish_pieces, mut semi_pieces) = build_pieces(radius, step, semi_step)?;
        // If the initially planned ball end mill (e.g. Ø8 mm) cannot reach any contact point on a
        // tight concave fillet or small sculpted face, step down to smaller ball end mills from the
        // crib/catalogue (up to 5 steps) using the O(log N) BVH drop-cutter.
        if finish_pieces.is_empty() && wanted.is_none() {
            let mut probe_max_dia = 2.0 * radius - 0.1;
            for _ in 0..5 {
                if probe_max_dia < 0.9 {
                    break;
                }
                let Ok(smaller) = self.tool(op, &["ball_endmill"], ToolArgs {
                    wanted: None,
                    maximum: Some(probe_max_dia),
                    depth: reach,
                    ignore_op_tool: true,
                    ..Default::default()
                }) else {
                    break;
                };
                let new_r = smaller.radius()?;
                let new_step = surface_scallop_step(new_r, scallop)?;
                let new_semi_step = ball_semi_step_ratio() * new_step;
                let (new_fin, new_sem) = build_pieces(new_r, new_step, new_semi_step)?;
                if !new_fin.is_empty() {
                    tool = smaller;
                    radius = new_r;
                    step = new_step;
                    semi_step = new_semi_step;
                    finish_pieces = new_fin;
                    semi_pieces = new_sem;
                    break;
                }
                probe_max_dia = 2.0 * new_r - 0.1;
            }
            // For tiny sub-mm^2 gap/seam slivers where nominal scallop spacing straddles the entire
            // projected footprint, retry once at fine scanline pitch; if surrounding geometry still
            // completely shields every point of a < 1.0 mm^2 sliver, skip cleanly as a no-op.
            if finish_pieces.is_empty() && footprint_area_mm2 < 2.0 {
                let fine_step = pmin(step, 0.12);
                let (fine_fin, fine_sem) = build_pieces(radius, fine_step, pmin(semi_step, 0.24))?;
                if !fine_fin.is_empty() {
                    step = fine_step;
                    semi_step = pmin(semi_step, 0.24);
                    finish_pieces = fine_fin;
                    semi_pieces = fine_sem;
                } else if footprint_area_mm2 < 1.0 {
                    return Ok(vec![]);
                }
            }
        }
        if finish_pieces.is_empty() {
            return Err(ScError::value_error("The ball end mill reaches no point of the 3D surface from this setup."));
        }
        let group = if is_dict(&self.cutting) { get(&self.cutting, "_group").clone() } else { Value::Null };
        // Compute remaining uncut stock immersion; if the initially planned ball end mill lacks
        // reach below remaining stock (e.g. standard 2D Ø12/Ø20 when a 4D/6D long-neck Ø10/Ø12
        // fits cleanly), automatically upgrade to a longer-reach ball end mill from the crib!
        let eval_immersion = |this: &mut Self, sem_p: &[Vec<[f64; 3]>], fin_p: &[Vec<[f64; 3]>], ball_r: f64, d_step: f64|
            -> ScResult<(Vec<Option<Vec<f64>>>, Vec<f64>, f64)>
        {
            let found_tops = if !sem_p.is_empty() {
                let uv: Vec<Pt> = sem_p.iter().flat_map(|piece| piece.iter().map(|q| (q[0], q[1]))).collect();
                this.material_top(&selector, &uv)?
            } else {
                None
            };
            let mut semi_tops: Vec<Option<Vec<f64>>> = vec![None; sem_p.len()];
            if let Some(found) = &found_tops {
                let mut at = 0;
                for (i, piece) in sem_p.iter().enumerate() {
                    semi_tops[i] = Some(found[at..at + piece.len()].to_vec());
                    at += piece.len();
                }
            }
            let mut deepest_all = vec![];
            let mut max_stock_immersion = 0.0_f64;
            for (piece, tops) in sem_p.iter().zip(semi_tops.iter()) {
                if let Some(tops) = tops {
                    if tops.iter().any(|t| t.is_finite()) {
                        let values: Vec<f64> = piece.iter().zip(tops.iter()).map(|(q, t)| np_minimum(t - (q[2] - ball_r), d_step)).collect();
                        deepest_all.push(np_max(&values));
                        for (q, t) in piece.iter().zip(tops.iter()) {
                            if t.is_finite() {
                                max_stock_immersion = pmax(max_stock_immersion, t - (q[2] - ball_r));
                            }
                        }
                    }
                }
            }
            if !fin_p.is_empty() {
                let fin_uv: Vec<Pt> = fin_p.iter().flat_map(|piece| piece.iter().map(|q| (q[0], q[1]))).collect();
                if let Some(fin_tops) = this.material_top(&selector, &fin_uv)? {
                    let mut at = 0usize;
                    for piece in fin_p {
                        for (q, t) in piece.iter().zip(fin_tops[at..at + piece.len()].iter()) {
                            if t.is_finite() {
                                max_stock_immersion = pmax(max_stock_immersion, t - (q[2] - ball_r));
                            }
                        }
                        at += piece.len();
                    }
                }
            }
            Ok((semi_tops, deepest_all, max_stock_immersion))
        };
        let reach_limit_of = |t: &Tool| -> f64 {
            let ball_flute_depth = t.depth().unwrap_or(0.0);
            real_number(get(&t.row, "stickout_mm"))
                .or_else(|| real_number(get(&t.row, "reach_mm")))
                .or_else(|| real_number(get(&t.cutter, "stickout_mm")))
                .or_else(|| real_number(get(&t.cutter, "reach_mm")))
                .unwrap_or(ball_flute_depth)
                .max(ball_flute_depth)
        };
        let mut depth = pmin(self.roughing_step(&tool, &json!({}), Some(semi_step))?, tool.radius()?);
        let (mut semi_tops, mut deepest_all, mut max_stock_immersion) =
            eval_immersion(self, &semi_pieces, &finish_pieces, radius, depth)?;
        let mut ball_reach_limit = reach_limit_of(&tool);
        if ball_reach_limit > 0.0 && max_stock_immersion > ball_reach_limit + 0.5 && wanted.is_none() {
            // 1. Try a longer-reach ball end mill of the exact same diameter first (e.g. Ø12 4D/6D).
            let same_dia_upgrade = self.tool(op, &["ball_endmill"], ToolArgs {
                wanted: None,
                diameter: Some(2.0 * radius),
                depth: max_stock_immersion,
                ignore_op_tool: true,
                ..Default::default()
            });
            if let Ok(longer) = same_dia_upgrade {
                if reach_limit_of(&longer) + 0.5 >= max_stock_immersion {
                    tool = longer;
                    ball_reach_limit = reach_limit_of(&tool);
                }
            }
            // 2. If the current diameter has no long-neck variant (e.g. Ø16/Ø20 maxing at 2D=40mm),
            //    step down to the largest smaller long-neck ball end mill that clears `max_stock_immersion`.
            if max_stock_immersion > ball_reach_limit + 0.5 {
                let smaller_upgrade = self.tool(op, &["ball_endmill"], ToolArgs {
                    wanted: None,
                    maximum: Some(2.0 * radius - 0.1),
                    depth: max_stock_immersion,
                    ignore_op_tool: true,
                    ..Default::default()
                });
                if let Ok(longer) = smaller_upgrade {
                    let new_r = longer.radius()?;
                    let new_step = surface_scallop_step(new_r, scallop)?;
                    let new_semi_step = ball_semi_step_ratio() * new_step;
                    let (new_fin, new_sem) = build_pieces(new_r, new_step, new_semi_step)?;
                    if !new_fin.is_empty() {
                        let new_depth = pmin(self.roughing_step(&longer, &json!({}), Some(new_semi_step))?, new_r);
                        let (new_tops, new_deepest, new_imm) =
                            eval_immersion(self, &new_sem, &new_fin, new_r, new_depth)?;
                        if reach_limit_of(&longer) + 0.5 >= new_imm {
                            tool = longer;
                            radius = new_r;
                            step = new_step;
                            semi_step = new_semi_step;
                            depth = new_depth;
                            finish_pieces = new_fin;
                            semi_pieces = new_sem;
                            semi_tops = new_tops;
                            deepest_all = new_deepest;
                            max_stock_immersion = new_imm;
                            ball_reach_limit = reach_limit_of(&tool);
                        }
                    }
                }
            }
            // 3. If the initially planned compact ball end mill (e.g. Ø8 capped at 4D/6D = 32–48 mm)
            //    still falls short of `max_stock_immersion`, try larger long-neck ball end mills
            //    (Ø10 6D = 60 mm, Ø12 6D = 72 mm) in ascending diameter order to preserve surface fidelity.
            if max_stock_immersion > ball_reach_limit + 0.5 && 2.0 * radius < 12.0 - 0.05 {
                for cand_dia in [10.0_f64, 12.0_f64] {
                    if cand_dia <= 2.0 * radius + 0.05 {
                        continue;
                    }
                    let Ok(longer) = self.tool(op, &["ball_endmill"], ToolArgs {
                        wanted: None,
                        diameter: Some(cand_dia),
                        depth: max_stock_immersion,
                        ignore_op_tool: true,
                        ..Default::default()
                    }) else {
                        continue;
                    };
                    if reach_limit_of(&longer) + 0.5 < max_stock_immersion {
                        continue;
                    }
                    let new_r = longer.radius()?;
                    let new_step = surface_scallop_step(new_r, scallop)?;
                    let new_semi_step = ball_semi_step_ratio() * new_step;
                    let (new_fin, new_sem) = build_pieces(new_r, new_step, new_semi_step)?;
                    if !new_fin.is_empty() {
                        let new_depth = pmin(self.roughing_step(&longer, &json!({}), Some(new_semi_step))?, new_r);
                        let (new_tops, new_deepest, new_imm) =
                            eval_immersion(self, &new_sem, &new_fin, new_r, new_depth)?;
                        if reach_limit_of(&longer) + 0.5 >= new_imm {
                            tool = longer;
                            radius = new_r;
                            step = new_step;
                            semi_step = new_semi_step;
                            depth = new_depth;
                            finish_pieces = new_fin;
                            semi_pieces = new_sem;
                            semi_tops = new_tops;
                            deepest_all = new_deepest;
                            max_stock_immersion = new_imm;
                            ball_reach_limit = reach_limit_of(&tool);
                            break;
                        }
                    }
                }
            }
        }
        // Remaining-stock ball-mill reach safety gate: never plunge a ball end mill deeper below
        // remaining uncut stock than its physical reach/stickout (prevents CNC-M05 / CNC-SIM03
        // tool-holder crashes when bulk stock above a sloped/3D face was not roughed away).
        if ball_reach_limit > 0.0 && max_stock_immersion > ball_reach_limit + 0.5 {
            return Err(ScError::value_error(format!(
                "The 3D surface requires {:.1} mm of immersion below remaining uncut stock, exceeding the ball end mill's {:.1} mm reach.",
                max_stock_immersion, ball_reach_limit
            )));
        }
        let record = Self::feed_record(&tool);
        let deepest = pmax_iter(deepest_all).unwrap_or(depth);
        let semi_ap = pmax(pmin(deepest, depth), stock);
        let found = ext_resolve(&record, &self.cutting, "mill", &self.machine, ResolveArgs {
            group: group.clone(),
            ae_mm: Some(semi_step),
            ap_mm: Some(semi_ap),
            reach_mm: Some(tool.depth()?),
            ..Default::default()
        })?;
        let semi_tool = match found {
            Some(f) if f.feed_mm_min != 0.0 => Tool { feed: py_round(f.feed_mm_min, 1), ..tool.clone() },
            _ => tool.clone(),
        };
        let found = ext_resolve(&record, &self.cutting, "mill", &self.machine, ResolveArgs {
            group,
            ae_mm: Some(step),
            ap_mm: Some(stock),
            reach_mm: Some(tool.depth()?),
            chip_thinning: Some(false),
            finishing: true,
        })?;
        let finish_tool = match found {
            Some(f) if f.feed_mm_min != 0.0 => Tool { feed: py_round(pmin(f.feed_mm_min, tool.feed), 1), ..tool.clone() },
            _ => tool.clone(),
        };
        let sample = ball_sample_mm();
        // The moves of the tip polylines (u, v, tip): a short move along the part from one to the next where the ball can
        // go there (dropped, never lower than the two ends), else up, across and down.
        let emit = |path: &mut Path, polylines: &[Vec<[f64; 3]>], link_radius: f64| -> ScResult<Option<[f64; 3]>> {
            let mut last: Option<[f64; 3]> = None;
            for points in polylines {
                let points = ball_simplified(points);
                if points.len() < 2 {
                    continue;
                }
                let start = points[0];
                let mut linked = false;
                if let Some(l) = last {
                    let (du, dv) = (start[0] - l[0], start[1] - l[1]);
                    // `np.linalg.norm(start[:2] - last[:2])`
                    if sc_np::norm(&[du, dv]) <= 3.0 * pmax(step, sample) {
                        if let Some(between) = fast_ball_link_points(&fast_surface, l, start, link_radius) {
                            // The drop height, never lower than the lower end (a level of the semi-finish stays level).
                            let floor = pmin(l[2], start[2]);
                            for point in &between {
                                path.r#move("feed", (point[0], point[1], pmax(point[2] - radius, floor)), None, None, None)?;
                            }
                            path.r#move("feed", (start[0], start[1], start[2]), None, None, None)?;
                            linked = true;
                        }
                    }
                }
                if !linked {
                    if let Some(l) = last {
                        path.r#move("retract", (l[0], l[1], path.safe), None, None, None)?;
                    }
                    path.r#move("rapid", (start[0], start[1], path.safe), None, None, None)?;
                    path.r#move("plunge", (start[0], start[1], start[2]), None, None, None)?;
                }
                for point in &points[1..] {
                    path.r#move("feed", (point[0], point[1], point[2]), None, None, None)?;
                }
                last = Some(points[points.len() - 1]);
            }
            Ok(last)
        };
        let mut results: Vec<Value> = vec![];
        let mut semi = self.path("surface_semi_finish", &selector, &semi_tool)?;
        semi.set_engagement(semi_step, semi_ap);
        let mut layered: Vec<(f64, Vec<[f64; 3]>)> = vec![];
        let mut surface_runs: Vec<Vec<[f64; 3]>> = vec![];
        for (piece, tops) in semi_pieces.iter().zip(semi_tops.iter()) {
            let tips: Vec<f64> = piece.iter().map(|q| q[2] - radius).collect();
            let tops = match tops {
                None => {
                    surface_runs.push(piece.iter().zip(tips.iter()).map(|(q, t)| [q[0], q[1], *t]).collect());
                    continue;
                }
                Some(t) => t,
            };
            let heights: Vec<f64> = piece.iter().map(|q| q[2]).collect();
            for (level, spans) in ball_material_layers(&heights, tops, radius, depth)? {
                for (first, end) in spans {
                    if end as i64 - first as i64 >= 2 {
                        layered.push((level, piece[first..end].iter().map(|q| [q[0], q[1], level]).collect()));
                    }
                }
            }
            // Where the ledger shows no stock over the semi-finish surface, the semi-finish would cut air.
            let mask: Vec<bool> = tops.iter().zip(tips.iter()).map(|(t, tip)| *t > tip + 0.01).collect();
            for (first, end) in ball_runs(&mask) {
                if end as i64 - first as i64 >= 2 {
                    surface_runs.push((first..end).map(|i| [piece[i][0], piece[i][1], tips[i]]).collect());
                }
            }
        }
        layered.sort_by(|a, b| cmp_f(-a.0, -b.0));
        let layered_points: Vec<Vec<[f64; 3]>> = layered.into_iter().map(|(_, pts)| pts).collect();
        let last_layered = emit(&mut semi, &layered_points, radius + stock)?;
        if let Some(l) = last_layered {
            if !surface_runs.is_empty() {
                let safe = semi.safe;
                semi.r#move("retract", (l[0], l[1], safe), None, None, None)?;
            }
        }
        let rough_moves = semi.moves.len();
        emit(&mut semi, &surface_runs, radius + stock)?;
        // The light surface-following semi-finish pass wears the ball at finishing life (#2218).
        for m in semi.moves[rough_moves..].iter_mut() {
            if matches!(get(m, "type"), Value::String(s) if s == "feed" || s == "plunge") {
                set_key(m, "finishing", json!(true));
            }
        }
        if !semi.moves.is_empty() {
            let mut done = semi.finish()?;
            let metadata = done.pointer_mut("/toolpath/metadata").ok_or_else(|| ScError::key_error("'metadata'"))?;
            set_key(metadata, "pass", json!("semi_finish"));
            set_key(metadata, "stock_mm", fnum(stock));
            results.push(done);
        }
        let mut finish = self.path("surface_finish", &selector, &finish_tool)?;
        finish.set_engagement(step, stock);
        let finish_points: Vec<Vec<[f64; 3]>> = finish_pieces.iter().map(|piece| piece.iter().map(|q| [q[0], q[1], q[2] - radius]).collect()).collect();
        emit(&mut finish, &finish_points, radius)?;
        for m in finish.moves.iter_mut() {
            if matches!(get(m, "type"), Value::String(s) if s == "feed" || s == "plunge") {
                set_key(m, "finishing", json!(true));
            }
        }
        let mut done = finish.finish()?;
        {
            let metadata = done.pointer_mut("/toolpath/metadata").ok_or_else(|| ScError::key_error("'metadata'"))?;
            set_key(metadata, "pass", json!("finish"));
            set_key(metadata, "scallop_mm", fnum(scallop));
            set_key(metadata, "step_over_mm", fnum(py_round(step, 4)));
            if !truthy(&setup_scallop) {
                set_key(metadata, "assumed", json!(["surface_scallop_mm"]));
            }
        }
        results.push(done);
        for native in results.iter_mut() {
            match native.get_mut("tool") {
                Some(t) => set_key(t, "corner_radius_mm", fnum(radius)),
                None => return Err(ScError::key_error("'tool'")),
            }
        }
        Ok(results)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram.generate @ 9aef87210f1a
    pub fn generate(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let natives = self._generate(op, wanted)?;
        // The material ledger of level roughing: this step's cut is gone for the later steps (PT-000479).
        self.remember_made(op, Some(&natives));
        Ok(natives)
    }

    // py: backend/app/services/milling_math_program.py::MathematicalProgram._generate @ 9649a73f8466
    pub fn _generate(&mut self, op: &Value, wanted: Option<&StrSet>) -> ScResult<Vec<Value>> {
        let kind = op_type(op).to_string();
        let params = op_params(op).clone();
        let circle_profile = |p: &Value| -> ScResult<Value> {
            Ok(json!({
                "type": "circle",
                "diameter": key(p, "diameter")?.clone(),
                "cx": get_or(p, "cx", json!(0)),
                "cy": get_or(p, "cy", json!(0)),
            }))
        };
        if (kind == "profile_pocket" || kind == "circular_pocket") && truthy(get(&params, "pockets")) {
            let mut result = vec![];
            for pocket in as_list(key(&params, "pockets")?) {
                let mut p = merged(&params, pocket);
                if let Value::Object(m) = &mut p {
                    m.retain(|k, _| k != "pockets");
                }
                if kind == "circular_pocket" {
                    let profile = circle_profile(&p)?;
                    set_key(&mut p, "profile", profile);
                }
                result.extend(self.pocket(&with_params(op, p), wanted)?);
            }
            return Ok(result);
        }
        if kind == "circular_pocket" {
            let profile = circle_profile(&params)?;
            return self.pocket(&with_params(op, merged(&params, &json!({"profile": profile}))), wanted);
        }
        if kind == "threading" {
            let selector = key(&params, "face_selector")?.clone();
            let mut out = vec![];
            for thread in as_list(key(&params, "threads")?) {
                out.push(ext_tap_path(self, &selector, thread, wanted)?);
            }
            return Ok(out);
        }
        if kind == "face_mill" {
            return self.face(op, wanted);
        }
        if kind == "surface_mill" {
            let selector = selector_of(&params, "face_selector", ">Z");
            let (_, top, _) = self.bounds(&selector)?;
            let height = key(&params, "height_mm")?.clone();
            let p = merged(&params, &json!({"depth": fnum(top - py_float(&height)?), "target_plane_mm": height}));
            return self.face(&with_params(op, p), wanted);
        }
        if kind == "loft_mill" {
            return self.loft(op, wanted);
        }
        if ["pocket", "profile_pocket", "profile_pocket_exact", "slot_mill", "keyway_milling", "circular_pocket"].contains(&kind.as_str()) {
            return self.pocket(op, wanted);
        }
        if kind == "finish_envelope" || kind == "profile_contour" {
            return self.outside(op, wanted);
        }
        if ["drill", "side_drill", "mill_cross_hole", "bore", "side_bore_rough", "side_bore_finish", "ream", "ream_hole",
            "semi_cylindrical_groove"].contains(&kind.as_str())
        {
            return self.hole(op, wanted);
        }
        if kind == "countersink" {
            return self.countersink(op, wanted);
        }
        if kind == "level_rough" {
            return self.rough_levels(op, wanted);
        }
        if kind == "turned_profile" {
            let approach = get(&params, "approach");
            if matches!(approach, Value::String(s) if s == "side") {
                return self.side_profile(op, wanted);
            }
            if matches!(approach, Value::String(s) if s == "side_corner") {
                return self.side_corner_profile(op, wanted);
            }
            if matches!(approach, Value::String(s) if s == "side_profile") {
                return self.side_extruded_profile(op, wanted);
            }
            if !matches!(approach, Value::String(s) if s == "end") {
                return Err(ScError::value_error("A turned profile needs an end setup in the milling plan."));
            }
            let axis = get_or(&params, "axis", json!("z"));
            let keys: Vec<char> = ['x', 'y', 'z'].into_iter().filter(|a| !matches!(&axis, Value::String(s) if s.len() == 1 && s.starts_with(*a))).collect();
            let mut points = vec![];
            for q in as_list(key(&params, "section")?) {
                let mut row = vec![];
                for i in 0..2 {
                    let k = *keys.get(i).ok_or_else(|| ScError::index_error("list index out of range"))?;
                    row.push(fnum(py_float(idx(q, i)?)? - self.centre_of_axis(k)?));
                }
                points.push(Value::Array(row));
            }
            let p = merged(&params, &json!({"profile": {"type": "polygon", "points": points}, "through": false}));
            return self.outside(&with_params(op, p), wanted);
        }
        if kind == "edge_break" {
            return self.edge_break(op, wanted);
        }
        if kind == "surface_finish" {
            return self.surface(op, wanted);
        }
        Err(ScError::value_error(format!("We have no plan rule yet for the step {kind}.")))
    }
}

/// `max(items, key=lambda poly: poly.area, default=None)`: the first of the largest.
fn largest(items: Vec<Geom>) -> ScResult<Option<Geom>> {
    let mut best: Option<(f64, Geom)> = None;
    for item in items {
        let area = item.area()?;
        match &best {
            Some((a, _)) if !(area > *a) => {}
            _ => best = Some((area, item)),
        }
    }
    Ok(best.map(|(_, g)| g))
}

/// A number argument that Python compares as it is (`None` or an int or float).
fn opt_num(v: &Value) -> ScResult<Option<f64>> {
    if v.is_null() {
        return Ok(None);
    }
    match real_number(v) {
        Some(x) => Ok(Some(x)),
        None => Err(ScError::type_error("'>' not supported between instances of 'float' and the value")),
    }
}

/// `np.maximum(a, b)` of two floats (NaN wins).
fn np_maximum(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if b > a {
        b
    } else {
        a
    }
}

/// `np.minimum(a, b)` of two floats (NaN wins).
fn np_minimum(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if b < a {
        b
    } else {
        a
    }
}

/// `np.max(values)` (NaN wins).
fn np_max(values: &[f64]) -> f64 {
    values.iter().copied().fold(f64::NEG_INFINITY, np_maximum)
}

/// `np.min(values)` (NaN wins).
fn np_min(values: &[f64]) -> f64 {
    values.iter().copied().fold(f64::INFINITY, np_minimum)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn side_corner_profile_emits_non_gouging_open_90_deg_arcs() {
        let plan = json!({
            "stock": {"length": 104.0, "width": 124.0, "height": 53.0, "stock_form": "block"},
            "finished_envelope": {"center_mm": {"x": 50.0, "y": 0.0, "z": 24.5}},
            "operations": []
        });
        let snapshot = json!({
            "tools": [{
                "assembly_id": "asm-em10",
                "cutter_tool_item_id": "em-10",
                "tool_type": "end_mill",
                "diameter_mm": 10.0,
                "flute_length_mm": 25.0,
                "stickout_mm": 35.0,
                "num_flutes": 3,
                "owned": true
            }]
        });
        let cutters = vec![json!({
            "id": "em-10",
            "category": "end_mill",
            "diameter_mm": 10.0,
            "flute_mm": 25.0,
            "reach_mm": 35.0,
            "flutes": 3,
            "source": "owned"
        })];
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 7.5});
        let cutting = json!({
            "end_mill": {
                "vc_m_min": 200.0,
                "feed_per_tooth_ratio": 0.006,
                "ap_ratio": 0.5,
                "ae_ratio": 0.35
            }
        });

        let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &cutters, &machine, &cutting)
            .expect("MathematicalProgram::__init__");
        let op = json!({
            "id": "op55_side_corner_01",
            "operation_type": "turned_profile",
            "status": "ready",
            "params": {
                "gap_step": true,
                "approach": "side_corner",
                "face_selector": ">X",
                "axis": "x",
                "depth": 15.0,
                "length": 15.0,
                "tool": {"assembly_id": "asm-em10", "id": "em-10", "diameter_mm": 10.0},
                "corners": [
                    {"face_id": "F10", "cu": 50.0, "cv": 39.0, "radius_mm": 10.0, "du": 1.0, "dv": 1.0, "span": [85.0, 100.0]},
                    {"face_id": "F11", "cu": -50.0, "cv": 39.0, "radius_mm": 10.0, "du": -1.0, "dv": 1.0, "span": [85.0, 100.0]}
                ]
            }
        });

        let paths = prog.generate(&op, None).expect("side_corner_profile operation");
        assert_eq!(paths.len(), 1);
        let moves = as_list(get(get(&paths[0], "toolpath"), "moves"));
        assert!(!moves.is_empty());

        let tool_r = 5.0;
        let radius = 10.0;
        // Centered coordinates: x_center = 50.0 (span -> [35, 50]), y_center = 0.0, z_center = 24.5 (cv -> 14.5).
        let centers = [(50.0_f64, 14.5_f64, 1.0_f64, 1.0_f64), (-50.0_f64, 14.5_f64, -1.0_f64, 1.0_f64)];
        let mut feed_count = 0usize;
        let mut plunge_count = 0usize;
        let mut current_chain: Vec<[f64; 3]> = vec![];
        let mut chain_count = 0usize;

        for m in moves {
            let kind = get_str(m, "type").unwrap_or("");
            let pos = as_list(get(m, "position"));
            let x = py_float(&pos[0]).unwrap();
            let y = py_float(&pos[1]).unwrap();
            let z = py_float(&pos[2]).unwrap();

            if kind == "plunge" {
                plunge_count += 1;
                // Plunge must be in air strictly outside the flange Y walls (|y| >= 60 + tool_r + 1.5).
                assert!(
                    y.abs() >= 60.0 + tool_r + 1.5,
                    "plunge at ({x}, {y}, {z}) must be in air outside flange"
                );
                assert!(x >= 35.0 - 1e-6 && x <= 50.0 + 1e-6, "plunge depth x={x} out of flange span");
                current_chain.clear();
                current_chain.push([x, y, z]);
            } else if kind == "feed" || kind == "arc" {
                feed_count += 1;
                current_chain.push([x, y, z]);
                assert!(x >= 35.0 - 1e-6 && x <= 50.0 + 1e-6, "cut x={x} out of flange span");
                // Must never gouge either R10 quarter-cylinder or the flange interior.
                let (cu, cv, du, dv) = if y >= 0.0 { centers[0] } else { centers[1] };
                let dist = ((y - cu).hypot(z - cv)) - (radius + tool_r);
                assert!(
                    dist >= -0.002,
                    "toolpath gouged R10 corner at ({x}, {y}, {z}): signed dist={dist}"
                );
                // Tool center must never enter the interior square of the flange (|y| < 60 + tool_r && z < 24.5 + tool_r)
                // except where outside the quarter-circle (checked above).
                let inside_y = du * (y - cu) < radius + tool_r - 0.002;
                let inside_z = dv * (z - cv) < radius + tool_r - 0.002;
                if inside_y && inside_z {
                    assert!(
                        dist >= -0.002,
                        "toolpath penetrated flange at ({x}, {y}, {z})"
                    );
                }
            } else if kind == "retract" && current_chain.len() >= 2 {
                chain_count += 1;
                let first = current_chain[0];
                let last = *current_chain.last().unwrap();
                let sep = (last[1] - first[1]).hypot(last[2] - first[2]);
                assert!(sep > 5.0, "side-corner contour must be an open 90-deg arc, not a closed loop");
                current_chain.clear();
            }
        }
        assert!(plunge_count >= 2, "expected plunges for both corners");
        assert!(feed_count > 20, "expected smooth arc chord feed moves");
        assert!(chain_count >= 2, "expected open arc chains for both corners");
    }

    #[test]
    fn raised_housing_open_profile_pocket_generates_non_gouging_cutter_paths() {
        // Reproduces PT-009190 (#2303): raised housing profile with narrow open side reliefs (3.0 mm wide,
        // 18 mm deep) around a central raised boss (upper_width=30, upper_length=50 in 36x60 stock).
        // A Ø10 end mill (reach 35 mm) must cut the open reliefs cleanly without failing closed-pocket width
        // checks or gouging inside |y| < 15.0 / |x| < 25.0.
        let dims = json!({
            "x_min": -28.0, "x_max": 28.0, "x_center": 0.0, "length": 56.0,
            "y_min": -18.0, "y_max": 18.0, "y_center": 0.0, "width": 36.0,
            "z_min": 0.0, "z_max": 26.0, "z_center": 13.0, "height": 26.0
        });
        let stock = json!({"length": 60.0, "width": 40.0, "height": 30.0, "stock_form": "block"});
        let side_bore = json!({"diameter": 14.0, "center": {"x": 0.0, "y": 0.0, "z": 16.0}});
        let raised = vec![json!({
            "id": "raised-1", "confidence": "exact",
            "base_height": 8.0, "upper_width": 30.0, "upper_length": 50.0
        })];
        let housing_plan = crate::machining_plan::_housing_profile_plan(
            &[&side_bore], &[], &[], &dims, &stock, Some(&raised),
        ).unwrap().expect("expected housing plan");

        let op = json!({
            "id": "op15_prismatic_housing_profile",
            "operation_type": "profile_pocket",
            "status": "ready",
            "params": housing_plan
        });
        let plan = json!({
            "stock": stock,
            "finished_envelope": {"length": 56.0, "width": 36.0, "height": 26.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 13.0}},
            "operations": [op.clone()]
        });
        let snapshot = json!({
            "tools": [{
                "assembly_id": "asm-em10",
                "cutter_tool_item_id": "em-10",
                "tool_type": "end_mill",
                "diameter_mm": 10.0,
                "flute_length_mm": 25.0,
                "stickout_mm": 35.0,
                "num_flutes": 4,
                "owned": true
            }]
        });
        let cutters = vec![json!({
            "id": "em-10", "category": "end_mill",
            "diameter_mm": 10.0, "flute_mm": 25.0, "reach_mm": 35.0, "flutes": 4, "source": "owned"
        })];
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 7.5});
        let cutting = json!({
            "end_mill": {"vc_m_min": 140.0, "feed_per_tooth_ratio": 0.005, "ap_ratio": 0.5, "ae_ratio": 0.4}
        });
        let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &cutters, &machine, &cutting)
            .expect("MathematicalProgram::__init__");
        let paths = prog.generate(&op, None).expect("raised housing profile must generate paths cleanly");
        assert_eq!(paths.len(), 4, "expected 2 side + 2 end relief paths, got {}", paths.len());
        for (idx, p) in paths.iter().enumerate() {
            let moves = as_list(get(get(p, "toolpath"), "moves"));
            assert!(!moves.is_empty(), "relief path {idx} must have moves");
            // Verify side reliefs (0, 1) keep cutter center outside |y| >= upper_width/2 + r = 20.0 mm (zero gouge).
            if idx < 2 {
                for m in moves {
                    if get_str(m, "kind") == Some("feed") {
                        let y = py_float(get(m, "y")).unwrap();
                        assert!(y.abs() >= 20.0 - 0.01, "side relief {idx} gouged raised boss wall at y={y}");
                    }
                }
            }
        }
    }

    #[test]
    fn drill_tool_selection_honors_per_cutter_tip_angle_and_fallback() {
        // Reproduces #142 Rank 1: a Ø40 x 148.3 mm through hole in a 152.3 mm stock has
        // 0 mm tip cone for a 180° indexable U-drill (fits 160 mm max_depth) whereas a hardcoded
        // 118° cone adds +12.02 mm = 164.32 mm > 160 mm and falsely rejects it.
        let op = json!({
            "id": "op20_drill_u40",
            "operation_type": "drill",
            "status": "ready",
            "params": {
                "face_selector": ">Z",
                "diameter": 40.0,
                "depth": 148.3,
                "cx": 0.0,
                "cy": 0.0,
                "through": true,
                "method": "drill",
                "tool": {
                    "id": "cat_01_udrill_4d",
                    "assembly_id": "CAT-WC40-4D",
                    "category": "drill_bit",
                    "diameter_mm": 40.0,
                    "flute_mm": 160.0,
                    "reach_mm": 164.0,
                    "max_depth_mm": 160.0,
                    "tip_angle_deg": 180.0
                }
            }
        });
        let plan = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 152.3, "stock_form": "block"},
            "finished_envelope": {"length": 100.0, "width": 100.0, "height": 148.3, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
            "operations": [op.clone()]
        });
        let snapshot = json!({
            "tools": [{
                "assembly_id": "CAT-WC40-4D",
                "cutter_tool_item_id": "cid-wc40-4d",
                "tool_type": "drill",
                "diameter_mm": 40.0,
                "flute_length_mm": 160.0,
                "reach_mm": 164.0,
                "max_depth_mm": 160.0,
                "tip_angle_deg": 180.0,
                "num_flutes": 2,
                "tool_material": "indexable_carbide",
                "source": "catalogue",
                "owned": false
            }]
        });
        let cutters = vec![json!({
            "id": "cat_01_udrill_4d",
            "assembly_id": "CAT-WC40-4D",
            "cutter_tool_item_id": "cid-wc40-4d",
            "category": "drill_bit",
            "diameter_mm": 40.0,
            "flute_mm": 160.0,
            "reach_mm": 164.0,
            "max_depth_mm": 160.0,
            "tip_angle_deg": 180.0,
            "flutes": 2,
            "source": "catalogue",
            "owned": false
        })];
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
        let cutting = json!({
            "drill": {"vc_m_min": 20.0, "feed_per_rev_ratio": 0.015}
        });
        let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &cutters, &machine, &cutting)
            .expect("MathematicalProgram::__init__");
        let paths = prog.generate(&op, None).expect("180-deg U-drill with 160 mm max_depth must clear 152.3 mm thru-hole");
        assert!(!paths.is_empty());

        // Also test unpinned drill fallback when the preferred 4D U-drill is slightly short
        // (165 mm stock) while a 5D U-drill (200 mm) is available in snapshot.
        let plan_deep = json!({
            "stock": {"length": 120.0, "width": 120.0, "height": 165.0, "stock_form": "block"},
            "finished_envelope": {"length": 100.0, "width": 100.0, "height": 161.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
            "operations": [op.clone()]
        });
        let snapshot_two = json!({
            "tools": [
                snapshot["tools"][0].clone(),
                {
                    "assembly_id": "CAT-WC40-5D",
                    "cutter_tool_item_id": "cid-wc40-5d",
                    "tool_type": "drill",
                    "diameter_mm": 40.0,
                    "flute_length_mm": 200.0,
                    "reach_mm": 204.0,
                    "max_depth_mm": 200.0,
                    "tip_angle_deg": 180.0,
                    "num_flutes": 2,
                    "tool_material": "indexable_carbide",
                    "source": "catalogue",
                    "owned": false
                }
            ]
        });
        let mut cutters_two = cutters.clone();
        cutters_two.push(json!({
            "id": "cat_01_udrill_5d",
            "assembly_id": "CAT-WC40-5D",
            "cutter_tool_item_id": "cid-wc40-5d",
            "category": "drill_bit",
            "diameter_mm": 40.0,
            "flute_mm": 200.0,
            "reach_mm": 204.0,
            "max_depth_mm": 200.0,
            "tip_angle_deg": 180.0,
            "flutes": 2,
            "source": "catalogue",
            "owned": false
        }));
        let mut prog_deep = MathematicalProgram::__init__(&plan_deep, json!({}), &snapshot_two, &cutters_two, &machine, &cutting)
            .expect("MathematicalProgram::__init__ deep");
        let paths_deep = prog_deep.generate(&op, None).expect("must fall back to 5D U-drill when preferred 4D is slightly short");
        assert!(!paths_deep.is_empty());
    }

    #[test]
    fn fast_drop_surface_bvh_matches_drop_surface_exactly() {
        // Build a curved dome + slanted roof triangle mesh with vertices, edges, and facets.
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        let n = 12usize;
        for j in 0..=n {
            for i in 0..=n {
                let x = (i as f64 - 6.0) * 5.0;
                let y = (j as f64 - 6.0) * 5.0;
                let r2 = x * x + y * y;
                let z = (20.0 - 0.015 * r2).max(0.0) + 0.1 * x;
                verts.push([x, y, z]);
            }
        }
        let stride = n + 1;
        for j in 0..n {
            for i in 0..n {
                let a = j * stride + i;
                let b = a + 1;
                let c = a + stride;
                let d = c + 1;
                tris.push([a, b, d]);
                tris.push([a, d, c]);
            }
        }
        let frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let ds = Rc::new(DropSurface::__init__(&verts, &tris, &frame));
        let fds = FastDropSurface::new(ds.clone());
        let target: Vec<bool> = (0..tris.len()).map(|t| t % 3 != 0).collect();
        let (cm, em) = ds.target_masks_arc(&target);
        let mut pts = Vec::new();
        for ix in -28..=28 {
            for iy in -28..=28 {
                if (ix + iy) % 3 == 0 {
                    pts.push([ix as f64 * 0.9, iy as f64 * 0.9]);
                }
            }
        }
        let radius = 5.0;
        let (ref_h, ref_m) = DropSurface::drop(&ds, &pts, radius, Some(&target));
        let (fast_h, fast_m) = fds.as_ref().drop_slice(&pts, radius, Some(&target), Some(cm.as_slice()), Some(em.as_slice()));
        assert_eq!(ref_h.len(), fast_h.len());
        let own_mm = crate::milling_ball_path::OWN_MM;
        let mut owned_count = 0usize;
        for i in 0..pts.len() {
            if ref_h[i].is_finite() || fast_h[i].is_finite() {
                assert!((ref_h[i] - fast_h[i]).abs() < 1e-9, "height mismatch at {i}: ref={} fast={}", ref_h[i], fast_h[i]);
            }
            let ref_owned = ref_m[i].is_finite() && ref_m[i] >= ref_h[i] - own_mm;
            let fast_owned = fast_m[i].is_finite() && fast_m[i] >= fast_h[i] - own_mm;
            assert_eq!(ref_owned, fast_owned, "ownership predicate mismatch at {i}: ref=({},{}) fast=({},{})", ref_h[i], ref_m[i], fast_h[i], fast_m[i]);
            if ref_owned {
                owned_count += 1;
                assert!((ref_m[i] - fast_m[i]).abs() < 1e-9, "owned z mismatch at {i}: ref={} fast={}", ref_m[i], fast_m[i]);
            }
        }
        assert!(owned_count > 50, "expected meaningful target ownership coverage, got {owned_count}");
    }

    #[test]
    fn edge_break_matches_raised_hexagonal_boss_deck_not_outer_base() {
        // Models NIST CTC-01: a 50 mm radius hexagonal boss at z=100 with a 5 mm 45-deg top
        // chamfer sitting on a much wider 800 x 450 mm base plate.
        let r_out = 50.0_f64;
        let r_in = 45.0_f64;
        let hex_pt = |r: f64, k: usize| -> (f64, f64) {
            let a = std::f64::consts::FRAC_PI_6 + (k as f64) * std::f64::consts::FRAC_PI_3;
            (r * a.cos(), r * a.sin())
        };
        let mut top_pts = Vec::new();
        for k in 0..6 {
            let (x, y) = hex_pt(r_in, k);
            top_pts.push(json!([x, y, 100.0]));
        }
        let mut faces = vec![json!({
            "id": "F1",
            "type": "plane",
            "axis": "z",
            "normal": {"x": 0.0, "y": 0.0, "z": 1.0},
            "bbox": {"x_min": -r_in, "x_max": r_in, "y_min": -r_in, "y_max": r_in, "z_min": 100.0, "z_max": 100.0},
            "loops": [{"points_3d": top_pts}]
        })];
        let mut face_ids = Vec::new();
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        for k in 0..6 {
            let (x0o, y0o) = hex_pt(r_out, k);
            let (x1o, y1o) = hex_pt(r_out, (k + 1) % 6);
            let (x0i, y0i) = hex_pt(r_in, k);
            let (x1i, y1i) = hex_pt(r_in, (k + 1) % 6);
            let mx = 0.5 * (x0o + x1o);
            let my = 0.5 * (y0o + y1o);
            let mlen = (mx * mx + my * my).sqrt();
            let (nx, ny) = (mx / mlen, my / mlen);
            let xs = [x0o, x1o, x0i, x1i];
            let ys = [y0o, y1o, y0i, y1i];
            let fid = format!("F{}", 112 + k);
            face_ids.push(json!(fid));
            faces.push(json!({
                "id": format!("F{}", 112 + k),
                "type": "plane",
                "outward_normal": {"x": nx * inv_s2, "y": ny * inv_s2, "z": inv_s2},
                "bbox": {
                    "x_min": xs.iter().copied().fold(f64::INFINITY, f64::min),
                    "x_max": xs.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                    "y_min": ys.iter().copied().fold(f64::INFINITY, f64::min),
                    "y_max": ys.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                    "z_min": 95.0,
                    "z_max": 100.0
                },
                "loops": [{"points_3d": [
                    [x0o, y0o, 95.0], [x1o, y1o, 95.0], [x1i, y1i, 100.0], [x0i, y0i, 100.0]
                ]}]
            }));
        }
        let op = json!({
            "id": "op55_edge_break_01",
            "operation_type": "edge_break",
            "params": {
                "face_selector": ">Z",
                "kind": "chamfer",
                "size_mm": 5.0,
                "length_mm": 300.0,
                "face_ids": face_ids,
                "blend_face_ids": []
            }
        });
        let plan = json!({
            "stock": {"length": 804.0, "width": 454.0, "height": 104.0, "stock_form": "block"},
            "finished_envelope": {"length": 800.0, "width": 450.0, "height": 100.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 50.0}},
            "operations": [op.clone()]
        });
        let part = json!({
            "bounding_box": {"x_min": -400.0, "x_max": 400.0, "y_min": -225.0, "y_max": 225.0, "z_min": 0.0, "z_max": 100.0},
            "faces": faces
        });
        let snapshot = json!({
            "tools": [{
                "assembly_id": "CM-16",
                "tool_type": "chamfer",
                "diameter_mm": 16.0,
                "tip_diameter_mm": 2.0,
                "tip_angle_deg": 90.0,
                "flute_length_mm": 10.0,
                "reach_mm": 30.0,
                "num_flutes": 2,
                "tool_material": "carbide"
            }]
        });
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
        let cutting = json!({"end_mill": {"vc_m_min": 180.0, "feed_per_tooth_ratio": 0.005}});
        let mut prog = MathematicalProgram::__init__(&plan, part, &snapshot, &[], &machine, &cutting)
            .expect("MathematicalProgram::__init__");
        let built = prog.edge_break(&op, None).expect("raised hexagonal boss edge break must match deck outline");
        assert_eq!(built.len(), 1);
        let moves = built[0]["toolpath"]["moves"].as_array().expect("moves");
        assert!(moves.len() >= 8, "expected closed 6-sided chamfer moves, got {}", moves.len());
    }

    #[test]
    fn non_convex_pocket_steps_down_to_smaller_fitting_cutter() {
        // L-shaped pocket with 30x30 bbox but narrow 7mm arms: initial Ø16/Ø12 end mill from bbox
        // does not fit inside offset polygon, so `pocket` must step down to Ø4 mm automatically.
        let l_pts = vec![
            json!([-15.0, -15.0]),
            json!([15.0, -15.0]),
            json!([15.0, -8.0]),
            json!([-8.0, -8.0]),
            json!([-8.0, 15.0]),
            json!([-15.0, 15.0]),
        ];
        let op = json!({
            "id": "op16_structured_pocket_01",
            "operation_type": "profile_pocket_exact",
            "params": {
                "face_selector": ">Z",
                "length": 30.0,
                "width": 30.0,
                "depth": 6.0,
                "profile": {"type": "polygon", "points": l_pts}
            }
        });
        let plan = json!({
            "stock": {"length": 60.0, "width": 60.0, "height": 20.0, "stock_form": "block"},
            "finished_envelope": {"length": 60.0, "width": 60.0, "height": 20.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 0.0}},
            "operations": [op.clone()]
        });
        let snapshot = json!({
            "tools": [
                {
                    "assembly_id": "EM-16", "tool_type": "flat_endmill",
                    "diameter_mm": 16.0, "flute_length_mm": 32.0, "reach_mm": 50.0, "num_flutes": 3, "tool_material": "carbide"
                },
                {
                    "assembly_id": "EM-10", "tool_type": "flat_endmill",
                    "diameter_mm": 10.0, "flute_length_mm": 25.0, "reach_mm": 40.0, "num_flutes": 3, "tool_material": "carbide"
                },
                {
                    "assembly_id": "EM-4", "tool_type": "flat_endmill",
                    "diameter_mm": 4.0, "flute_length_mm": 12.0, "reach_mm": 20.0, "num_flutes": 3, "tool_material": "carbide"
                }
            ]
        });
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
        let cutting = json!({"end_mill": {"vc_m_min": 180.0, "feed_per_tooth_ratio": 0.005}});
        let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &[], &machine, &cutting)
            .expect("MathematicalProgram::__init__");
        let built = prog.pocket(&op, None).expect("non-convex L-pocket must step down to Ø4 mm end mill");
        assert_eq!(built.len(), 1);
        assert_eq!(built[0]["tool"]["diameter_mm"], json!(4.0));
    }

    #[test]
    fn fast_scanline_and_row_pieces_1d_match_reference() {
        let poly = rc(Geometry::polygon(
            &[(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0), (0.0, 0.0)],
            &[vec![(12.0, 10.0), (28.0, 10.0), (28.0, 20.0), (12.0, 20.0), (12.0, 10.0)]],
        )
        .unwrap());
        let rings = vec![vec![
            poly.exterior_coords().unwrap(),
            poly.interiors_coords().unwrap()[0].clone(),
        ]];
        let prev = scanline_x_intervals(&rings, 15.0).expect("interior row y=15");
        assert_eq!(prev.len(), 2);
        assert!((prev[0].0 - 0.0).abs() < 1e-9 && (prev[0].1 - 12.0).abs() < 1e-9);
        assert!((prev[1].0 - 28.0).abs() < 1e-9 && (prev[1].1 - 40.0).abs() < 1e-9);

        let cur_pts = vec![(0.0, 21.0), (40.0, 21.0)];
        let (pts_1d, kinds_1d) = row_pieces_1d(&cur_pts, &prev, 6.0);
        let (pts_ref, kinds_ref) = MathematicalProgram::_row_pieces(&cur_pts, &poly, 6.0).unwrap();
        assert_eq!(kinds_1d, kinds_ref);
        assert_eq!(pts_1d.len(), pts_ref.len());
        for (a, b) in pts_1d.iter().zip(pts_ref.iter()) {
            assert!((a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6);
        }
    }

    #[test]
    fn countersink_accepts_near_90_small_chamfers_and_rejects_non_standard_cones() {
        let ok_op = json!({
            "id": "op25_countersinks",
            "operation_type": "countersink",
            "params": {
                "face_selector": ">Z",
                "countersinks": [
                    {
                        "id": "countersink:5",
                        "diameter": 4.0,
                        "countersink_diameter": 4.580645,
                        "depth": 0.30,
                        "countersink_angle": 88.122,
                        "cx": -15.0,
                        "cy": 0.0,
                        "face_selector": ">Z"
                    },
                    {
                        "id": "countersink:22",
                        "diameter": 10.5,
                        "countersink_diameter": 11.4804,
                        "depth": 0.50,
                        "countersink_angle": 88.865,
                        "cx": 0.0,
                        "cy": 0.0,
                        "face_selector": ">Z"
                    }
                ]
            }
        });
        let plan = json!({
            "stock": {"length": 80.0, "width": 80.0, "height": 12.0, "stock_form": "block"},
            "finished_envelope": {"length": 70.0, "width": 70.0, "height": 10.0, "center_mm": {"x": 0.0, "y": 0.0, "z": 5.0}},
            "operations": [ok_op.clone()]
        });
        let snapshot = json!({
            "tools": [{
                "assembly_id": "CM-16-90",
                "tool_type": "chamfer",
                "diameter_mm": 16.0,
                "tip_diameter_mm": 2.0,
                "tip_angle_deg": 90.0,
                "flute_length_mm": 10.0,
                "reach_mm": 30.0,
                "num_flutes": 2,
                "tool_material": "carbide"
            }]
        });
        let machine = json!({"maximum_spindle_speed_rpm": 12000.0, "max_power_kw": 11.0});
        let cutting = json!({"end_mill": {"vc_m_min": 120.0, "feed_per_tooth_ratio": 0.005}});
        let mut prog = MathematicalProgram::__init__(&plan, json!({}), &snapshot, &[], &machine, &cutting)
            .expect("MathematicalProgram::__init__");
        let built = prog
            .countersink(&ok_op, None)
            .expect("near-90° small chamfers (88.122° @ 0.3 mm, 88.865° @ 0.5 mm) must pass with 90° chamfer mill");
        assert_eq!(built.len(), 2);

        // Genuinely non-standard 73.7° cone MUST still be rejected.
        let bad_73 = json!({
            "id": "op25_countersinks_bad73",
            "operation_type": "countersink",
            "params": {
                "face_selector": ">Z",
                "countersinks": [{
                    "id": "csk-73",
                    "diameter": 6.0,
                    "countersink_diameter": 6.6,
                    "depth": 0.40,
                    "countersink_angle": 73.74,
                    "cx": 0.0,
                    "cy": 0.0,
                    "face_selector": ">Z"
                }]
            }
        });
        let err_73 = prog.countersink(&bad_73, None).expect_err("73.74° cone must be rejected");
        assert!(err_73.message().contains("differs from the countersink angle"), "unexpected error: {err_73:?}");

        // Large/deep 85° countersink (>0.05 mm deviation) MUST still be rejected.
        let bad_deep_85 = json!({
            "id": "op25_countersinks_bad85",
            "operation_type": "countersink",
            "params": {
                "face_selector": ">Z",
                "countersinks": [{
                    "id": "csk-85-deep",
                    "diameter": 6.0,
                    "countersink_diameter": 9.665,
                    "depth": 2.0,
                    "countersink_angle": 85.0,
                    "cx": 0.0,
                    "cy": 0.0,
                    "face_selector": ">Z"
                }]
            }
        });
        let err_85 = prog.countersink(&bad_deep_85, None).expect_err("deep 85° countersink must be rejected");
        assert!(err_85.message().contains("differs from the countersink angle"), "unexpected error: {err_85:?}");
    }
}
