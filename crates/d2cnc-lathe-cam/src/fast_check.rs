//! Fast 2D check of a planned turning job (Rajesh 2026-10-22: a lathe quote in less than 10 s).

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::fmt;
use std::sync::{Mutex, OnceLock};

use sc_py::MonotonicTimer;

use d2cnc_clipper::{
    Area, ClipType, Orientation, Path, Paths, Point, PyPolyNode, Pyclipper, PyclipperOffset,
    CT_DIFFERENCE, CT_INTERSECTION, CT_UNION, ET_CLOSEDPOLYGON, JT_MITER, PFT_EVENODD, PFT_NONZERO,
    PT_CLIP, PT_SUBJECT,
};
use sc_py::{
    py_round, py_round0, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::cam_resources::{MotionEvent, MotionStream, ToolContract};
use crate::tooling::known;
use crate::turning_arcs::{arc_geometry, circular_nose_radius};
use crate::turning_strategies::cutting_polygon;

// Integer units: 1 nm. Part sizes up to 1 m stay far inside 64-bit integers.
pub const SCALE: f64 = 1e6;
// A contact thinner than this is touching, not cutting (the replay's 1e-6 mm3 limit on a
// full revolution is of the same order for small parts).
pub const CONTACT_TOL_MM: f64 = 1e-3;
// Chord error of an arc turned into straight pieces.
pub const ARC_CHORD_MM: f64 = 1e-4;
// Acceptance of the final stock: the same numbers as geometry_service.ACCEPTANCE_BUDGETS.
pub const EMPTY_VOLUME_MM3: f64 = 1.0e-3;
pub const RESIDUAL_VOLUME_FRAC: f64 = 1.0e-4;
pub const RESIDUAL_EXTENT_MM: f64 = 0.25;
// A rapid that touches less stock than this section area is chord and offset noise, not a crash (d2o#151).
pub const RAPID_TOUCH_AREA_MM2: f64 = 1.0e-4;

/// Optional hook wired by `corner_deviations::_tool_body`.
pub type CornerToolBodyFn = fn(&JsonMap<String, Value>, &[(f64, f64)]) -> ScResult<Vec<(f64, f64)>>;
static CORNER_TOOL_BODY: OnceLock<CornerToolBodyFn> = OnceLock::new();
pub fn register_corner_tool_body(func: CornerToolBodyFn) {
    let _ = CORNER_TOOL_BODY.set(func);
}

/// Optional hook wired by `production_threads::thread_zone_bounds`.
pub type ThreadZoneBoundsFn = fn(&JsonMap<String, Value>) -> ScResult<(f64, f64, f64, f64)>;
static THREAD_ZONE_BOUNDS: OnceLock<ThreadZoneBoundsFn> = OnceLock::new();
pub fn register_thread_zone_bounds(func: ThreadZoneBoundsFn) {
    let _ = THREAD_ZONE_BOUNDS.set(func);
}

/// Optional hook wired by `tapping::tapping_motion`.
pub type TappingMotionFn = fn(
    &MotionStream,
    &IndexMap<String, ToolContract>,
) -> ScResult<(MotionEvent, JsonMap<String, Value>, f64, f64)>;
static TAPPING_MOTION: OnceLock<TappingMotionFn> = OnceLock::new();
pub fn register_tapping_motion(func: TappingMotionFn) {
    let _ = TAPPING_MOTION.set(func);
}

/// A case the fast check does not decide; the full replay decides it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unsupported(pub String);

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Unsupported {}

impl From<Unsupported> for ScError {
    fn from(value: Unsupported) -> Self {
        ScError::RuntimeError(format!("Unsupported: {}", value.0))
    }
}

#[derive(Debug, Clone)]
pub enum FastCheckError {
    Unsupported(Unsupported),
    Blocked(_Blocked),
    Sc(ScError),
}

impl fmt::Display for FastCheckError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FastCheckError::Unsupported(u) => write!(f, "{u}"),
            FastCheckError::Blocked(b) => write!(f, "{}", b.check_name),
            FastCheckError::Sc(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for FastCheckError {}

impl From<Unsupported> for FastCheckError {
    fn from(u: Unsupported) -> Self {
        FastCheckError::Unsupported(u)
    }
}

impl From<_Blocked> for FastCheckError {
    fn from(b: _Blocked) -> Self {
        FastCheckError::Blocked(b)
    }
}

impl From<ScError> for FastCheckError {
    fn from(e: ScError) -> Self {
        FastCheckError::Sc(e)
    }
}

static SHAPES_CACHE: OnceLock<Mutex<BTreeMap<Vec<(PyFloat, PyFloat)>, (bool, i64)>>> =
    OnceLock::new();

fn shapes_cache() -> &'static Mutex<BTreeMap<Vec<(PyFloat, PyFloat)>, (bool, i64)>> {
    SHAPES_CACHE.get_or_init(|| Mutex::new(BTreeMap::new()))
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    opt_f64(v).ok_or_else(|| ScError::TypeError("expected float".to_string()))
}

fn parse_pts(v: Option<&Value>) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::TypeError("expected point sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for pt in arr {
        let p = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected 2-element point".to_string()))?;
        if p.len() < 2 {
            return Err(ScError::ValueError("expected 2-element point".to_string()));
        }
        out.push((val_f64(p.first())?, val_f64(p.get(1))?));
    }
    Ok(out)
}

// py: lathe_cam/fast_check.py::_int @ e4f37973cbea
pub fn _int(path: &[(f64, f64)]) -> Path {
    path.iter()
        .map(|&(z, r)| {
            [
                py_round0(z * SCALE).unwrap_or(0),
                py_round0(r * SCALE).unwrap_or(0),
            ]
        })
        .collect()
}

// py: lathe_cam/fast_check.py::_mm @ f585790b5ebe
pub fn _mm(path: &[Point]) -> Vec<(f64, f64)> {
    path.iter()
        .map(|&[z, r]| (z as f64 / SCALE, r as f64 / SCALE))
        .collect()
}

// py: lathe_cam/fast_check.py::_clip @ 01769607d138
pub fn _clip(subject: &[Path], clip: &[Path], op: ClipType) -> Paths {
    if subject.is_empty() {
        return Vec::new();
    }
    if clip.is_empty() {
        return if matches!(op, CT_DIFFERENCE | CT_UNION) {
            subject.to_vec()
        } else {
            Vec::new()
        };
    }
    let mut c = Pyclipper::new();
    let _ = c.AddPaths(subject, PT_SUBJECT, true);
    let _ = c.AddPaths(clip, PT_CLIP, true);
    c.Execute(op, PFT_NONZERO, PFT_NONZERO).unwrap_or_default()
}

// py: lathe_cam/fast_check.py::_union @ 2dd5d40dea92
pub fn _union(paths: &[Path]) -> Paths {
    if paths.is_empty() {
        return Vec::new();
    }
    let mut c = Pyclipper::new();
    let _ = c.AddPaths(paths, PT_SUBJECT, true);
    c.Execute(CT_UNION, PFT_NONZERO, PFT_NONZERO)
        .unwrap_or_default()
}

// py: lathe_cam/fast_check.py::_offset @ 5ac8b96af9f4
pub fn _offset(paths: &[Path], delta_mm: f64) -> Paths {
    if paths.is_empty() {
        return Vec::new();
    }
    let mut o = PyclipperOffset::default();
    let _ = o.AddPaths(paths, JT_MITER, ET_CLOSEDPOLYGON);
    o.Execute(delta_mm * SCALE).unwrap_or_default()
}

// py: lathe_cam/fast_check.py::_box @ 6f9501d16b89
pub fn _box(paths: &[Path]) -> Option<(i64, i64, i64, i64)> {
    let mut min_x = i64::MAX;
    let mut min_y = i64::MAX;
    let mut max_x = i64::MIN;
    let mut max_y = i64::MIN;
    let mut any = false;
    for path in paths {
        for &[x, y] in path {
            any = true;
            if x < min_x {
                min_x = x;
            }
            if x > max_x {
                max_x = x;
            }
            if y < min_y {
                min_y = y;
            }
            if y > max_y {
                max_y = y;
            }
        }
    }
    any.then_some((min_x, min_y, max_x, max_y))
}

// py: lathe_cam/fast_check.py::_apart @ 432a2346c607
pub fn _apart(a: Option<(i64, i64, i64, i64)>, b: Option<(i64, i64, i64, i64)>) -> bool {
    let (Some(a), Some(b)) = (a, b) else {
        return true;
    };
    a.2 < b.0 || b.2 < a.0 || a.3 < b.1 || b.3 < a.1
}

// py: lathe_cam/fast_check.py::_area @ c281c40e4b2b
pub fn _area(paths: &[Path]) -> f64 {
    paths.iter().map(|p| Area(p)).sum::<f64>() / (SCALE * SCALE)
}

// py: lathe_cam/fast_check.py::_volume @ 289c750e4fc4
pub fn _volume(paths: &[Path]) -> f64 {
    // Volume of the revolved region (Pappus): the sum of signed area x 2 pi x centroid radius.
    let mut total = 0.0_f64;
    for path in paths {
        let pts = _mm(path);
        let n = pts.len();
        if n == 0 {
            continue;
        }
        let mut r_moment = 0.0_f64;
        for i in 0..n {
            let (z0, r0) = pts[i];
            let (z1, r1) = pts[(i + 1) % n];
            let cross = z0 * r1 - z1 * r0;
            r_moment += (r0 + r1) * cross;
        }
        total += 2.0 * PI * (r_moment / 6.0);
    }
    total.abs()
}

// py: lathe_cam/fast_check.py::_hull @ 342f2d8c036a
pub fn _hull(points: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let unique: BTreeSet<(PyFloat, PyFloat)> = points
        .iter()
        .map(|&(x, y)| (PyFloat(x), PyFloat(y)))
        .collect();
    let pts: Vec<(f64, f64)> = unique.into_iter().map(|(x, y)| (x.0, y.0)).collect();
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| -> f64 {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    if !lower.is_empty() {
        lower.pop();
    }
    if !upper.is_empty() {
        upper.pop();
    }
    lower.extend(upper);
    lower
}

// py: lathe_cam/fast_check.py::_positive @ 081c6d4d7347
pub fn _positive(mut path: Path) -> Path {
    // The path counter-clockwise: a union with the non-zero rule adds overlapping pieces only then.
    if !Orientation(&path) {
        path.reverse();
    }
    path
}

// py: lathe_cam/fast_check.py::_signed @ 0c2654ab2a89
pub fn _signed(hull_mm: &[(f64, f64)]) -> Paths {
    // A swept section in signed R: the part at R < 0 is reflected, as the replay does.
    let path = _positive(_int(hull_mm));
    let min_r = hull_mm
        .iter()
        .map(|&(_, r)| r)
        .fold(f64::INFINITY, f64::min);
    if min_r >= 0.0 {
        return vec![path];
    }
    let min_z = path.iter().map(|&[z, _]| z).min().unwrap_or(0);
    let max_z = path.iter().map(|&[z, _]| z).max().unwrap_or(0);
    let max_abs_r = path.iter().map(|&[_, r]| r.abs()).max().unwrap_or(0);
    let big = (max_abs_r as f64 + SCALE) as i64;
    let upper: Path = vec![
        [min_z - 1, 0],
        [max_z + 1, 0],
        [max_z + 1, big],
        [min_z - 1, big],
    ];
    let lower: Path = upper.iter().map(|&[x, y]| [x, -y]).collect();
    let plus = _clip(std::slice::from_ref(&path), &[upper], CT_INTERSECTION);
    let minus_raw = _clip(std::slice::from_ref(&path), &[lower], CT_INTERSECTION);
    let mut combined = plus;
    for p in minus_raw {
        combined.push(p.into_iter().rev().map(|[x, y]| [x, -y]).collect());
    }
    _union(&combined)
}

// py: lathe_cam/fast_check.py::_shoelace @ ef2937705a29
pub fn _shoelace(points: &[(f64, f64)]) -> f64 {
    let n = points.len();
    if n == 0 {
        return 0.0;
    }
    let mut sum = 0.0_f64;
    for i in 0..n {
        let p = points[i];
        let q = points[(i + 1) % n];
        sum += p.0 * q.1 - q.0 * p.1;
    }
    sum / 2.0
}

// py: lathe_cam/fast_check.py::_shape @ 81868b8792a3
pub fn _shape(polygon: &[(f64, f64)]) -> (bool, i64) {
    let key: Vec<(PyFloat, PyFloat)> = polygon
        .iter()
        .map(|&(z, r)| (PyFloat(z), PyFloat(r)))
        .collect();
    {
        let cache = shapes_cache().lock().unwrap();
        if let Some(&cached) = cache.get(&key) {
            return cached;
        }
    }
    let area = _shoelace(polygon);
    let hull = _shoelace(&_hull(polygon));
    let shape = (
        (area.abs() - hull).abs() <= 1e-9 * hull.max(1e-12),
        if area >= 0.0 { 1 } else { -1 },
    );
    let mut cache = shapes_cache().lock().unwrap();
    cache.insert(key, shape);
    shape
}

// py: lathe_cam/fast_check.py::_convex @ b6d76262f686
pub fn _convex(polygon: &[(f64, f64)]) -> bool {
    _shape(polygon).0
}

// py: lathe_cam/fast_check.py::sweep @ ccf82d68799c
pub fn sweep(polygon: &[(f64, f64)], a: (f64, f64), b: (f64, f64)) -> Paths {
    let (convex, sign) = _shape(polygon);
    if convex {
        let mut points: Vec<(f64, f64)> = Vec::with_capacity(polygon.len() * 2);
        for &p in polygon {
            points.push((p.0 + a.0, p.1 + a.1));
            points.push((p.0 + b.0, p.1 + b.1));
        }
        return _signed(&_hull(&points));
    }
    let d = (b.0 - a.0, b.1 - a.1);
    let mut pieces: Vec<Vec<(f64, f64)>> = vec![
        polygon.iter().map(|&p| (p.0 + a.0, p.1 + a.1)).collect(),
        polygon.iter().map(|&p| (p.0 + b.0, p.1 + b.1)).collect(),
    ];
    if sc_py::py_hypot(d.0, d.1) > 1e-12 {
        let n = polygon.len();
        let sign_f = sign as f64;
        for i in 0..n {
            let u = polygon[i];
            let v = polygon[(i + 1) % n];
            if sign_f * ((v.1 - u.1) * d.0 - (v.0 - u.0) * d.1) <= 0.0 {
                continue;
            }
            pieces.push(vec![
                (u.0 + a.0, u.1 + a.1),
                (v.0 + a.0, v.1 + a.1),
                (v.0 + b.0, v.1 + b.1),
                (u.0 + b.0, u.1 + b.1),
            ]);
        }
    }
    let mut paths: Paths = Vec::new();
    for piece in pieces {
        if piece.len() >= 3 {
            paths.extend(_signed(&piece));
        }
    }
    _union(&paths)
}

// py: lathe_cam/fast_check.py::arc_points @ dc9b2509fb92
pub fn arc_points(event: &MotionEvent) -> ScResult<Vec<(f64, f64)>> {
    let (c, radius, start, sweep_rad) = arc_geometry(event)?;
    let step = if radius > ARC_CHORD_MM {
        2.0 * (-1.0_f64).max(1.0 - ARC_CHORD_MM / radius).acos()
    } else {
        PI / 2.0
    };
    let count = (sweep_rad.abs() / step.max(1e-6)).ceil().max(1.0) as usize;
    Ok((0..=count)
        .map(|i| {
            let ang = start + sweep_rad * (i as f64) / (count as f64);
            (c.0 + radius * ang.cos(), c.1 + radius * ang.sin())
        })
        .collect())
}

// py: lathe_cam/fast_check.py::tool_shapes @ 9e37a2e991c1
pub fn tool_shapes(
    tool: &ToolContract,
) -> Result<(Vec<(f64, f64)>, Vec<(f64, f64)>), FastCheckError> {
    let radius = circular_nose_radius(tool)?;
    let cutter: Vec<(f64, f64)> = if let Some(r) = radius {
        let n = 96usize;
        (0..n)
            .map(|i| {
                let ang = 2.0 * PI * (i as f64) / (n as f64);
                (r * ang.cos(), r * ang.sin())
            })
            .collect()
    } else {
        cutting_polygon(tool)?
    };
    let holder = tool.noncutting.parameters.get("holder_zr_mm");
    if !known(holder) {
        return Err(Unsupported("turning holder unknown".to_string()).into());
    }
    let holder_pts = parse_pts(Some(&holder.unwrap().value))?;
    Ok((cutter, holder_pts))
}

// py: lathe_cam/fast_check.py::section_paths @ 6112de176a07
pub fn section_paths(material_regions: &JsonMap<String, Value>) -> ScResult<Paths> {
    let loops = material_regions
        .get("loops")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("loops".to_string()))?;
    let mut paths: Paths = Vec::new();
    for lp_val in loops {
        let Some(edges) = lp_val
            .as_object()
            .and_then(|l| l.get("edges"))
            .and_then(Value::as_array)
        else {
            continue;
        };
        let mut points: Vec<(f64, f64)> = Vec::new();
        for edge_val in edges {
            let Some(edge) = edge_val.as_object() else {
                continue;
            };
            let mut pts = parse_pts(edge.get("points_zr"))?;
            let centre_opt = edge
                .get("center_zr_mm")
                .and_then(Value::as_array)
                .and_then(|a| Some((opt_f64(a.first())?, opt_f64(a.get(1))?)));
            let sweep_opt = opt_f64(edge.get("sweep_rad"));
            if edge.get("kind").and_then(Value::as_str) == Some("arc") {
                if let (Some(centre), Some(sweep_rad)) = (centre_opt, sweep_opt) {
                    if let Some(&p0) = pts.first() {
                        let radius = sc_py::py_hypot(p0.0 - centre.0, p0.1 - centre.1);
                        let start = (p0.1 - centre.1).atan2(p0.0 - centre.0);
                        let step = 2.0 * (-1.0_f64).max(1.0 - ARC_CHORD_MM / radius).acos();
                        let count = (sweep_rad.abs() / step).ceil().max(1.0) as usize;
                        pts = (0..=count)
                            .map(|i| {
                                let ang = start + sweep_rad * (i as f64) / (count as f64);
                                (centre.0 + radius * ang.cos(), centre.1 + radius * ang.sin())
                            })
                            .collect();
                    }
                }
            }
            if points.is_empty() {
                points.extend(pts);
            } else if pts.len() > 1 {
                points.extend_from_slice(&pts[1..]);
            }
        }
        paths.push(_int(&points));
    }
    let mut c = Pyclipper::new();
    let _ = c.AddPaths(&paths, PT_SUBJECT, true);
    Ok(c.Execute(CT_UNION, PFT_EVENODD, PFT_EVENODD)
        .unwrap_or_default())
}

// py: lathe_cam/fast_check.py::stock_paths @ 60f8dd9a76b1
pub fn stock_paths(spec: &JsonMap<String, Value>) -> Result<Paths, FastCheckError> {
    let kind = spec.get("kind").and_then(Value::as_str).unwrap_or("");
    if kind == "cylinder" {
        let a = val_f64(spec.get("z_min_mm"))?;
        let b = val_f64(spec.get("z_max_mm"))?;
        let r = val_f64(spec.get("radius_mm"))?;
        return Ok(vec![_int(&[(a, 0.0), (b, 0.0), (b, r), (a, r)])]);
    }
    if kind == "hex_bar" {
        let a = val_f64(spec.get("z_min_mm"))?;
        let b = val_f64(spec.get("z_max_mm"))?;
        let r = val_f64(spec.get("across_flats_mm"))? / 3.0_f64.sqrt();
        return Ok(vec![_int(&[(a, 0.0), (b, 0.0), (b, r), (a, r)])]);
    }
    if kind == "axisymmetric_blank" {
        let a = val_f64(spec.get("z_min_mm"))?;
        let b = val_f64(spec.get("z_max_mm"))?;
        let lo = val_f64(spec.get("inner_radius_mm"))?;
        let hi = val_f64(spec.get("outer_radius_mm"))?;
        return Ok(vec![_int(&[(a, lo), (b, lo), (b, hi), (a, hi)])]);
    }
    if kind == "stepped_cylinder" {
        let a = val_f64(spec.get("z_min_mm"))?;
        let b = val_f64(spec.get("z_max_mm"))?;
        let r = val_f64(spec.get("radius_mm"))?;
        let step = val_f64(spec.get("z_step_mm"))?;
        let inner = val_f64(spec.get("inner_radius_mm"))?;
        return Ok(vec![_int(&[
            (a, inner),
            (step, inner),
            (step, 0.0),
            (b, 0.0),
            (b, r),
            (a, r),
        ])]);
    }
    if kind == "brep" {
        if let Some(regions) = spec.get("regions").and_then(Value::as_object) {
            return Ok(section_paths(regions)?);
        }
    }
    Err(Unsupported(format!("stock kind {kind} is not a solid of revolution")).into())
}

// py: lathe_cam/fast_check.py::_event_paths @ 9e31f0ea38b9
pub fn _event_paths(event: &MotionEvent) -> ScResult<Vec<((f64, f64), (f64, f64))>> {
    let start = event
        .start
        .as_ref()
        .ok_or_else(|| ScError::ValueError("event.start is None".to_string()))?;
    let end = event
        .end
        .as_ref()
        .ok_or_else(|| ScError::ValueError("event.end is None".to_string()))?;
    let a = (
        start
            .linear_mm
            .get("Z")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::KeyError("Z".to_string()))?,
        start
            .linear_mm
            .get("R")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::KeyError("R".to_string()))?,
    );
    let b = (
        end.linear_mm
            .get("Z")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::KeyError("Z".to_string()))?,
        end.linear_mm
            .get("R")
            .copied()
            .flatten()
            .ok_or_else(|| ScError::KeyError("R".to_string()))?,
    );
    if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
        let points = arc_points(event)?;
        return Ok(points.windows(2).map(|w| (w[0], w[1])).collect());
    }
    Ok(vec![(a, b)])
}

// py: lathe_cam/fast_check.py::components @ 1e9b3a67939a
pub fn components(paths: &[Path]) -> Vec<Paths> {
    let mut c = Pyclipper::new();
    let _ = c.AddPaths(paths, PT_SUBJECT, true);
    let Ok(tree) = c.Execute2(CT_UNION, PFT_NONZERO, PFT_NONZERO) else {
        return Vec::new();
    };
    let mut pieces: Vec<Paths> = Vec::new();
    fn walk(node: &PyPolyNode, pieces: &mut Vec<Paths>) {
        for outer in &node.Childs {
            let mut piece = Vec::with_capacity(1 + outer.Childs.len());
            piece.push(outer.Contour.clone());
            for hole in &outer.Childs {
                piece.push(hole.Contour.clone());
            }
            pieces.push(piece);
            for hole in &outer.Childs {
                walk(hole, pieces);
            }
        }
    }
    walk(&tree, &mut pieces);
    pieces
}

// py: lathe_cam/fast_check.py::workpiece @ b5a543b0ebe8
pub fn workpiece(stock: &[Path], part_inner: &[Path]) -> Paths {
    let mut out = Vec::new();
    for piece in components(stock) {
        if !_clip(&piece, part_inner, CT_INTERSECTION).is_empty() {
            out.extend(piece);
        }
    }
    out
}

// py: lathe_cam/fast_check.py::corner_allowance @ bbe0235faf7d
pub fn corner_allowance(
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
) -> Result<Paths, FastCheckError> {
    let mut allowed: Paths = Vec::new();
    for spec in specs {
        let Some(tool_body_fn) = CORNER_TOOL_BODY.get() else {
            return Err(
                Unsupported("corner_deviations._tool_body not registered".to_string()).into(),
            );
        };
        let tool_id = spec
            .get("tool_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
        let tool = tools
            .get(tool_id)
            .ok_or_else(|| ScError::KeyError(tool_id.to_string()))?;
        let (cutter, _) = tool_shapes(tool)?;
        let body_pts = tool_body_fn(spec, &cutter)?;
        let body = _int(&body_pts);
        let region_pts = parse_pts(spec.get("region_polygon_zr"))?;
        allowed.extend(_clip(&[_int(&region_pts)], &[body], CT_DIFFERENCE));
    }
    Ok(_union(&allowed))
}

// py: lathe_cam/fast_check.py::view_loops @ 0e4f109ca0ec
pub fn view_loops(paths: &[Path]) -> Value {
    let mut loops: Vec<Value> = Vec::new();
    for path in paths {
        let pts: Vec<[f64; 2]> = _mm(path)
            .into_iter()
            .map(|(z, r)| [py_round(z, 3), py_round(r, 3)])
            .collect();
        let mut closed = pts.clone();
        if let Some(&first) = pts.first() {
            closed.push(first);
        }
        loops.push(Value::Array(
            closed
                .iter()
                .map(|&[z, r]| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        ));
        loops.push(Value::Array(
            closed
                .iter()
                .map(|&[z, r]| Value::Array(vec![Value::from(z), Value::from(-r)]))
                .collect(),
        ));
    }
    Value::Array(loops)
}

// py: lathe_cam/fast_check.py::knurl_band @ fb0b07da1612
pub fn knurl_band(knurl: &JsonMap<String, Value>) -> ScResult<Paths> {
    let z0 = val_f64(knurl.get("z0_mm"))?;
    let z1 = val_f64(knurl.get("z1_mm"))?;
    let root_r = val_f64(knurl.get("root_diameter_mm"))? / 2.0;
    let tip_r = val_f64(knurl.get("tip_diameter_mm"))? / 2.0 + 1e-5;
    Ok(vec![_int(&[
        (z0, root_r),
        (z1, root_r),
        (z1, tip_r),
        (z0, tip_r),
    ])])
}

// py: lathe_cam/fast_check.py::thread_zone_paths @ b6e1164b4db1
pub fn thread_zone_paths(threads: &[JsonMap<String, Value>]) -> Result<Paths, FastCheckError> {
    let Some(bounds_fn) = THREAD_ZONE_BOUNDS.get() else {
        return Err(Unsupported(
            "production_threads.thread_zone_bounds not registered".to_string(),
        )
        .into());
    };
    let mut paths: Paths = Vec::new();
    for thread in threads {
        let (lo, hi, inner, outer) = bounds_fn(thread)?;
        let r_in = 0.0_f64.max(inner - 1e-6);
        let r_out = outer + 1e-6;
        paths.push(_int(&[(lo, r_in), (hi, r_in), (hi, r_out), (lo, r_out)]));
    }
    Ok(_union(&paths))
}

// py: lathe_cam/fast_check.py::_turning_moves @ 6ee25f61c0ca
pub fn _turning_moves(
    stream: &MotionStream,
    tools: &IndexMap<String, ToolContract>,
    stock_inner: &[Path],
) -> Result<Vec<(String, (f64, f64), (f64, f64), MotionEvent)>, FastCheckError> {
    let synchronized: Vec<&MotionEvent> = stream
        .events
        .iter()
        .filter(|e| e.synchronization.is_some())
        .collect();
    let mut feed_event_id: Option<String> = None;
    let mut overrun = 0.0_f64;

    if let Some(first_sync) = synchronized.first() {
        let tid = first_sync
            .tool_id
            .as_deref()
            .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
        let tool = tools
            .get(tid)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        if tool.role.as_deref() == Some("tap") {
            let Some(tap_fn) = TAPPING_MOTION.get() else {
                return Err(
                    Unsupported("tapping.tapping_motion not registered".to_string()).into(),
                );
            };
            let (feed, row, ov, depth) = tap_fn(stream, tools)?;
            let feed_z = feed
                .start
                .as_ref()
                .and_then(|p| p.linear_mm.get("Z").copied().flatten())
                .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
            let tap_r = val_f64(row.get("tap_drill_mm"))? / 2.0 - 1e-6;
            let core = vec![_int(&[
                (depth, 0.0),
                (feed_z, 0.0),
                (feed_z, tap_r),
                (depth, tap_r),
            ])];
            let overlap = _clip(&core, stock_inner, CT_INTERSECTION);
            if !overlap.is_empty() {
                return Err(_Blocked::__init__(
                    "collision",
                    "tap drill clearance",
                    &feed,
                    Some(&overlap),
                    Some("cutter"),
                    Some("stock"),
                    None,
                    None,
                )
                .into());
            }
            feed_event_id = Some(feed.event_id.clone());
            overrun = ov;
        } else {
            for e in &synchronized {
                let tag = e.parameters.get("thread_geometry");
                if tag.is_none()
                    || tag.unwrap().value.as_str() != Some("revolved_profile_approximation")
                    || !e.parameters.contains_key("g76_pass")
                {
                    return Err(Unsupported(
                        "synchronized motion without revolved G76 pass tags".to_string(),
                    )
                    .into());
                }
            }
        }
    }

    let mut moves: Vec<(String, (f64, f64), (f64, f64), MotionEvent)> = Vec::new();
    for e in &stream.events {
        if e.kind == "dwell" || e.start.is_none() || e.end.is_none() {
            continue;
        }
        let kind = if e.synchronization.is_some() {
            "linear".to_string()
        } else {
            e.kind.clone()
        };
        if !matches!(kind.as_str(), "rapid" | "linear" | "arc_cw" | "arc_ccw") {
            return Err(Unsupported(format!("motion kind {}", e.kind)).into());
        }
        let start = e.start.as_ref().unwrap();
        let end = e.end.as_ref().unwrap();
        let has_zr = start.linear_mm.len() == 2
            && start.linear_mm.contains_key("Z")
            && start.linear_mm.contains_key("R");
        if !start.rotary_deg.is_empty() || !end.rotary_deg.is_empty() || !has_zr {
            return Err(
                Unsupported("the move is not a full-revolution turning move".to_string()).into(),
            );
        }
        let mut pieces = _event_paths(e)?;
        if feed_event_id.as_deref() == Some(e.event_id.as_str()) && pieces.len() == 1 {
            let (a, b) = pieces[0];
            pieces = vec![(a, (b.0 - overrun, b.1))];
        }
        for (a, b) in pieces {
            moves.push((kind.clone(), a, b, e.clone()));
        }
    }
    Ok(moves)
}

#[derive(Debug, Clone)]
pub struct _Blocked {
    pub check_name: String,
    pub result: JsonMap<String, Value>,
}

impl _Blocked {
    // py: lathe_cam/fast_check.py::_Blocked.__init__ @ 42e4b15792a0
    #[allow(clippy::too_many_arguments)]
    pub fn __init__(
        reason: &str,
        check_name: &str,
        event: &MotionEvent,
        overlap: Option<&[Path]>,
        element: Option<&str>,
        obstacle: Option<&str>,
        stream: Option<usize>,
        place: Option<(f64, f64)>,
    ) -> Self {
        Self {
            check_name: check_name.to_string(),
            result: _fail(
                reason, check_name, event, overlap, element, obstacle, stream, place,
            ),
        }
    }
}

// py: lathe_cam/fast_check.py::obstacles @ cc6df9c4dbe4
pub fn obstacles(
    fixtures: Option<&[Value]>,
) -> ScResult<Vec<(String, Paths, Option<(i64, i64, i64, i64)>)>> {
    let mut out = Vec::new();
    for fixture in fixtures.unwrap_or(&[]) {
        let (name, pts) = if let Some(map) = fixture.as_object() {
            let obj_name = map
                .get("object")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("fixture")
                .to_string();
            (obj_name, parse_pts(map.get("section_zr_mm"))?)
        } else {
            ("fixture".to_string(), parse_pts(Some(fixture))?)
        };
        let paths = _offset(&[_int(&pts)], -CONTACT_TOL_MM);
        let b = _box(&paths);
        out.push((name, paths, b));
    }
    Ok(out)
}

// py: lathe_cam/fast_check.py::_fixture_overlap @ 19ea6ebdd35c
pub fn _fixture_overlap(
    cutter: &[Path],
    housing: &[Path],
    found: &[(String, Paths, Option<(i64, i64, i64, i64)>)],
) -> Option<(String, String, Paths)> {
    let housing_box = _box(housing);
    let cutter_box = _box(cutter);
    for (name, paths, b) in found {
        for (element, region, rbox) in [
            ("holder", housing, housing_box),
            ("cutter", cutter, cutter_box),
        ] {
            if _apart(rbox, *b) {
                continue;
            }
            let overlap = _clip(region, paths, CT_INTERSECTION);
            if !overlap.is_empty() {
                return Some((element.to_string(), name.clone(), overlap));
            }
        }
    }
    None
}

// py: lathe_cam/fast_check.py::fixture_hit @ 3aacb58d0370
pub fn fixture_hit(
    events: &[MotionEvent],
    tools: &IndexMap<String, ToolContract>,
    fixtures: Option<&[Value]>,
) -> Result<Option<JsonMap<String, Value>>, FastCheckError> {
    let found = obstacles(fixtures)?;
    if found.is_empty() {
        return Ok(None);
    }
    let mut shapes: BTreeMap<String, (Vec<(f64, f64)>, Vec<(f64, f64)>)> = BTreeMap::new();
    for event in events {
        if event.start.is_none()
            || event.end.is_none()
            || !matches!(
                event.kind.as_str(),
                "rapid" | "linear" | "arc_cw" | "arc_ccw"
            )
        {
            continue;
        }
        let start = event.start.as_ref().unwrap();
        let end = event.end.as_ref().unwrap();
        let s_zr = start.linear_mm.len() == 2
            && start.linear_mm.contains_key("Z")
            && start.linear_mm.contains_key("R");
        let e_zr = end.linear_mm.len() == 2
            && end.linear_mm.contains_key("Z")
            && end.linear_mm.contains_key("R");
        if !s_zr || !e_zr {
            return Err(Unsupported("the move is not a turning move".to_string()).into());
        }
        let tid = event
            .tool_id
            .as_deref()
            .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
        let tool = tools
            .get(tid)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        if !shapes.contains_key(&tool.tool_id) {
            shapes.insert(tool.tool_id.clone(), tool_shapes(tool)?);
        }
        let (cutter_poly, holder_poly) = &shapes[&tool.tool_id];
        for (a, b) in _event_paths(event)? {
            let hit =
                _fixture_overlap(&sweep(cutter_poly, a, b), &sweep(holder_poly, a, b), &found);
            if let Some((element, name, overlap)) = hit {
                return Ok(Some(_fail(
                    "collision",
                    &format!("{element} against {name}"),
                    event,
                    Some(&overlap),
                    Some(&element),
                    Some(&name),
                    None,
                    None,
                )));
            }
        }
    }
    Ok(None)
}

// py: lathe_cam/fast_check.py::check @ ed93b10d822f
#[allow(clippy::too_many_arguments)]
pub fn check(
    streams: &[MotionStream],
    tools: &IndexMap<String, ToolContract>,
    stock_spec: &JsonMap<String, Value>,
    material_regions: &JsonMap<String, Value>,
    corner_specs: &[JsonMap<String, Value>],
    budget_s: Option<f64>,
    mut sections: Option<&mut Vec<Value>>,
    knurls: Option<&[Option<JsonMap<String, Value>>]>,
    threads: &[JsonMap<String, Value>],
    fixtures: Option<&[Option<Vec<Value>>]>,
    point_zones: &[Vec<(f64, f64)>],
) -> Result<JsonMap<String, Value>, FastCheckError> {
    let started = MonotonicTimer::now();
    let mut shapes: BTreeMap<String, (Vec<(f64, f64)>, Vec<(f64, f64)>)> = BTreeMap::new();
    let mut stock = stock_paths(stock_spec)?;
    let initial_volume = _volume(&stock);
    let part = section_paths(material_regions)?;
    let zones = if threads.is_empty() {
        Vec::new()
    } else {
        thread_zone_paths(threads)?
    };

    let mut part_inner = _offset(&part, -CONTACT_TOL_MM);
    if !zones.is_empty() {
        part_inner = _clip(&part_inner, &zones, CT_DIFFERENCE);
    }
    let part_box = _box(&part_inner);
    let mut moves = 0usize;
    let mut stock_inner = _offset(&stock, -CONTACT_TOL_MM);
    let mut stock_box = _box(&stock_inner);
    let mut stock_outer_box = _box(&stock);

    for (number, stream) in streams.iter().enumerate() {
        let knurl = knurls
            .and_then(|ks| ks.get(number))
            .and_then(Option::as_ref);
        let guard = if let Some(k) = knurl {
            let mut combined = stock_inner.clone();
            combined.extend(part_inner.iter().cloned());
            Some(_clip(&_union(&combined), &knurl_band(k)?, CT_DIFFERENCE))
        } else {
            None
        };
        let stream_moves = match _turning_moves(stream, tools, &stock_inner) {
            Ok(m) => m,
            Err(FastCheckError::Blocked(mut blocked)) => {
                blocked
                    .result
                    .insert("stream".to_string(), Value::from(number as i64));
                return Ok(blocked.result);
            }
            Err(e) => return Err(e),
        };

        let stream_fixtures = fixtures
            .and_then(|fs| fs.get(number))
            .and_then(Option::as_deref);
        let found = obstacles(stream_fixtures)?;

        for (kind, a, b, event) in stream_moves {
            let tid = event
                .tool_id
                .as_deref()
                .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
            let tool = tools
                .get(tid)
                .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
            if !shapes.contains_key(&tool.tool_id) {
                shapes.insert(tool.tool_id.clone(), tool_shapes(tool)?);
            }
            let (cutter_poly, holder_poly) = &shapes[&tool.tool_id];
            moves += 1;
            let cutter = sweep(cutter_poly, a, b);
            let housing = sweep(holder_poly, a, b);
            if !_apart(_box(&housing), stock_box) {
                let overlap = _clip(&housing, &stock_inner, CT_INTERSECTION);
                if !overlap.is_empty() {
                    return Ok(_fail(
                        "collision",
                        "holder against stock",
                        &event,
                        Some(&overlap),
                        Some("holder"),
                        Some("stock"),
                        Some(number),
                        None,
                    ));
                }
            }
            if !found.is_empty() {
                if let Some((element, name, overlap)) = _fixture_overlap(&cutter, &housing, &found)
                {
                    return Ok(_fail(
                        "collision",
                        &format!("{element} against {name}"),
                        &event,
                        Some(&overlap),
                        Some(&element),
                        Some(&name),
                        Some(number),
                        None,
                    ));
                }
            }
            if kind == "rapid" {
                if !_apart(_box(&cutter), stock_box) {
                    let overlap = _clip(&cutter, &stock_inner, CT_INTERSECTION);
                    if !overlap.is_empty() && _area(&overlap).abs() > RAPID_TOUCH_AREA_MM2 {
                        return Ok(_fail(
                            "collision",
                            "rapid cutter against stock",
                            &event,
                            Some(&overlap),
                            Some("cutter"),
                            Some("stock"),
                            Some(number),
                            None,
                        ));
                    }
                }
                continue;
            }
            if let Some(ref g) = guard {
                let k = knurl.unwrap();
                let root_r = val_f64(k.get("root_diameter_mm"))? / 2.0;
                if a.1.min(b.1) < root_r - 1e-7 {
                    return Ok(_fail(
                        "gouge",
                        "knurl wheel beyond the root depth",
                        &event,
                        None,
                        Some("cutter"),
                        Some("part"),
                        Some(number),
                        Some(b),
                    ));
                }
                let overlap = _clip(&cutter, g, CT_INTERSECTION);
                if !overlap.is_empty() {
                    return Ok(_fail(
                        "gouge",
                        "knurl wheel outside the knurl band",
                        &event,
                        Some(&overlap),
                        Some("cutter"),
                        Some("part"),
                        Some(number),
                        None,
                    ));
                }
                continue;
            }
            if !_apart(_box(&cutter), part_box) {
                let overlap = _clip(&cutter, &part_inner, CT_INTERSECTION);
                if !overlap.is_empty() {
                    return Ok(_fail(
                        "gouge",
                        "cutter against source part",
                        &event,
                        Some(&overlap),
                        Some("cutter"),
                        Some("part"),
                        Some(number),
                        None,
                    ));
                }
            }
            if !_apart(_box(&cutter), stock_outer_box) {
                let cut = _clip(&stock, &cutter, CT_DIFFERENCE);
                if cut != stock {
                    stock = cut;
                    stock_inner = _offset(&stock, -CONTACT_TOL_MM);
                    stock_box = _box(&stock_inner);
                    stock_outer_box = _box(&stock);
                }
            }
            if let Some(budget) = budget_s {
                if started.elapsed().as_secs_f64() > budget {
                    return Err(
                        Unsupported("the fast check exceeded its time budget".to_string()).into(),
                    );
                }
            }
        }
        if let Some(secs) = sections.as_deref_mut() {
            secs.push(view_loops(&stock));
        }
    }

    let removed = initial_volume - _volume(&stock);
    stock = workpiece(&stock, &part_inner);
    let mut residual = _clip(&stock, &part, CT_DIFFERENCE);
    if !zones.is_empty() {
        residual = _clip(&residual, &zones, CT_DIFFERENCE);
    }
    if !corner_specs.is_empty() {
        let allow = corner_allowance(corner_specs, tools)?;
        residual = _clip(&residual, &allow, CT_DIFFERENCE);
    }
    if !point_zones.is_empty() {
        // A drill point that makes the drawn cone within axial_holes.POINT_LENGTH_MATCH_MM: the band between the two
        // cones is not compared. The drill cone stays inside the drawn cone, so the gouge check is unchanged.
        let mut band_paths: Paths = Vec::new();
        for zone in point_zones {
            band_paths.extend(_offset(&[_int(zone)], CONTACT_TOL_MM));
        }
        let bands = _union(&band_paths);
        residual = _clip(&residual, &bands, CT_DIFFERENCE);
    }
    residual = _offset(
        &_offset(&residual, -CONTACT_TOL_MM / 2.0),
        CONTACT_TOL_MM / 2.0,
    );
    let volume = _volume(&residual);
    let part_volume = _volume(&part);

    let mut extents: Vec<f64> = Vec::with_capacity(residual.len());
    for path in &residual {
        let pts = _mm(path);
        if pts.is_empty() {
            continue;
        }
        let z_min = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let z_max = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let r_max = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        extents.push((z_max - z_min).max(2.0 * r_max));
    }
    let ok = volume <= EMPTY_VOLUME_MM3
        || (volume <= RESIDUAL_VOLUME_FRAC * part_volume
            && extents.iter().all(|&e| e <= RESIDUAL_EXTENT_MM));

    if let Some(secs) = sections.as_deref_mut() {
        secs.insert(0, view_loops(&stock_paths(stock_spec)?));
        secs.push(view_loops(&part));
    }

    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String(if ok { "pass" } else { "fail" }.to_string()),
    );
    out.insert(
        "reason".to_string(),
        if ok {
            Value::Null
        } else {
            Value::String("uncut_stock".to_string())
        },
    );
    if !ok {
        let pieces: Vec<(f64, Option<(i64, i64, i64, i64)>)> = components(&residual)
            .into_iter()
            .map(|piece| {
                let v = _volume(&piece);
                let b = _box(&piece);
                (v, b)
            })
            .collect();
        let sorted = py_sorted_by_key(pieces, |&(v, _)| PyFloat(-v), false);
        let largest: Vec<Value> = sorted
            .into_iter()
            .take(3)
            .filter_map(|(v, b)| {
                let (x0, y0, x1, y1) = b?;
                let mut m = JsonMap::new();
                m.insert("volume_mm3".to_string(), Value::from(py_round(v, 4)));
                m.insert(
                    "box_zr_mm".to_string(),
                    Value::Array(vec![
                        Value::from(py_round(x0 as f64 / SCALE, 4)),
                        Value::from(py_round(y0 as f64 / SCALE, 4)),
                        Value::from(py_round(x1 as f64 / SCALE, 4)),
                        Value::from(py_round(y1 as f64 / SCALE, 4)),
                    ]),
                );
                Some(Value::Object(m))
            })
            .collect();
        if !largest.is_empty() {
            out.insert("residual_pieces".to_string(), Value::Array(largest));
        }
    }
    out.insert(
        "uncut_volume_mm3".to_string(),
        Value::from(py_round(volume, 6)),
    );
    out.insert(
        "part_volume_mm3".to_string(),
        Value::from(py_round(part_volume, 3)),
    );
    out.insert("removed_mm3".to_string(), Value::from(py_round(removed, 3)));
    let max_ext = extents
        .iter()
        .copied()
        .fold(None::<f64>, |acc, e| Some(acc.map_or(e, |m| m.max(e))))
        .map(|e| py_round(e, 6))
        .unwrap_or(0.0);
    out.insert("max_residual_extent_mm".to_string(), Value::from(max_ext));
    out.insert("moves".to_string(), Value::from(moves as i64));
    out.insert(
        "seconds".to_string(),
        Value::from(py_round(started.elapsed().as_secs_f64(), 3)),
    );
    Ok(out)
}

// py: lathe_cam/fast_check.py::_fail @ 28b4cb96bab9
#[allow(clippy::too_many_arguments)]
pub fn _fail(
    code: &str,
    check_name: &str,
    event: &MotionEvent,
    overlap: Option<&[Path]>,
    element: Option<&str>,
    obstacle: Option<&str>,
    stream: Option<usize>,
    mut place: Option<(f64, f64)>,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::String("fail".to_string()));
    out.insert("reason".to_string(), Value::String(code.to_string()));
    out.insert("check".to_string(), Value::String(check_name.to_string()));
    out.insert(
        "event_id".to_string(),
        Value::String(event.event_id.clone()),
    );
    if let Some(el) = element {
        out.insert("element".to_string(), Value::String(el.to_string()));
        out.insert(
            "object".to_string(),
            obstacle
                .map(|o| Value::String(o.to_string()))
                .unwrap_or(Value::Null),
        );
    }
    if let Some(s) = stream {
        out.insert("stream".to_string(), Value::from(s as i64));
    }
    if let Some(ov) = overlap.filter(|o| !o.is_empty()) {
        if let Some((x0, y0, x1, y1)) = _box(ov) {
            out.insert(
                "overlap_area_mm2".to_string(),
                Value::from(py_round(_area(ov).abs(), 6)),
            );
            out.insert(
                "overlap_box_zr_mm".to_string(),
                Value::Array(vec![
                    Value::from(py_round(x0 as f64 / SCALE, 4)),
                    Value::from(py_round(y0 as f64 / SCALE, 4)),
                    Value::from(py_round(x1 as f64 / SCALE, 4)),
                    Value::from(py_round(y1 as f64 / SCALE, 4)),
                ]),
            );
        }
        if let Some([z, r]) = ov
            .iter()
            .flat_map(|path| path.iter().copied())
            .max_by_key(|&[z, r]| (z, r))
        {
            place = Some((z as f64 / SCALE, r as f64 / SCALE));
        }
    }
    if let Some((pz, pr)) = place {
        out.insert(
            "place_zr_mm".to_string(),
            Value::Array(vec![
                Value::from(py_round(pz, 4)),
                Value::from(py_round(pr, 4)),
            ]),
        );
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::resource_adapters::adapt_tool;
    use crate::cam_resources::{DeclaredValue, FeedContract, MotionPoint, SourceRecord};
    use crate::iso_tooling::nominal_tool_geometry;
    use crate::tailstock::_revolved;
    use crate::turning_strategies::{plan_profile, PlanProfileOptions};
    use crate::v1_engine::part_07::{_step_bytes, run_v1_job};

    fn make_od_tool(tool_id: &str) -> ToolContract {
        let mut row: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "assembly_id": tool_id,
            "role": "od_rough",
            "holder_sku": "SVUBR-2525M-16",
            "insert_code": "VBGT160404-AR",
            "insert_grade": "carbide",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose"
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        row.insert(
            "holder_zr_mm".to_string(),
            serde_json::json!([
                [0.5, 6.0],
                [10.0, 6.0],
                [10.0, 26.0],
                [0.5, 26.0]
            ]),
        );
        row.insert("reference_point".to_string(), Value::String("tip".to_string()));
        adapt_tool(&row, "test", "iso_nominal", None, None)
    }

    #[test]
    fn stepped_mandrel_rapid_entry_exit_and_rising_retract_pass_fast_check() {
        let tool = make_od_tool("od_test");
        let mut tools = IndexMap::new();
        tools.insert(tool.tool_id.clone(), tool.clone());

        // Stepped mandrel: nose cylinder Ø24 (Z=0..-20) meeting rising shoulder to Ø48 (Z=-20..-50),
        // inside a Ø52 raw stock cylinder (R=26, Z=-50..0).
        // Deliberately pass `initial` with R=22 (< clearance_radius=30, < stock_radius=26!) at Z=15
        // to prove orthogonal entry/exit prevents diagonal crash through the stock front corner,
        // and pass `concave_neighbours_zr` with a rising shoulder at Z=-20 so forward retract avoids
        // rapiding radially through uncut stock behind the shoulder.
        let opts = PlanProfileOptions {
            concave_neighbours_zr: Some((None, Some((-20.0, 24.0)))),
            ..PlanProfileOptions::default()
        };
        let stream = plan_profile(
            &[(0.0, 12.0), (-20.0, 12.0)],
            "od",
            &tool,
            "od_nose",
            "turning",
            (15.0, 22.0),
            30.0,
            26.0,
            2.0,
            0.2,
            1200.0,
            &opts,
        )
        .expect("plan_profile");

        let stock_spec: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "kind": "cylinder",
            "z_min_mm": -50.0,
            "z_max_mm": 0.0,
            "radius_mm": 26.0
        }))
        .unwrap();
        let part_regions: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "loops": [{
                "edges": [
                    { "kind": "line", "points_zr": [[-50.0, 0.0], [0.0, 0.0]] },
                    { "kind": "line", "points_zr": [[0.0, 0.0], [0.0, 12.0]] },
                    { "kind": "line", "points_zr": [[0.0, 12.0], [-20.0, 12.0]] },
                    { "kind": "line", "points_zr": [[-20.0, 12.0], [-20.0, 24.0]] },
                    { "kind": "line", "points_zr": [[-20.0, 24.0], [-50.0, 24.0]] },
                    { "kind": "line", "points_zr": [[-50.0, 24.0], [-50.0, 0.0]] }
                ]
            }]
        }))
        .unwrap();

        let out = check(
            &[stream],
            &tools,
            &stock_spec,
            &part_regions,
            &[],
            None,
            None,
            None,
            &[],
            None,
            &[],
        )
        .expect("fast_check");
        // Residual stock on the back Ø48 step is expected (only the nose op was run);
        // crucially there must be NO collision or gouge!
        let reason = out.get("reason").and_then(Value::as_str).unwrap_or("");
        assert!(
            reason != "collision" && reason != "gouge",
            "expected collision-free rapid/retract, got: {out:?}"
        );

        // Negative test: verify a real rapid crash through the stock STILL triggers `collision`
        // (proving collision detection was NOT weakened).
        let mk_pt = |z: f64, r: f64| -> MotionPoint {
            let mut lin = IndexMap::new();
            lin.insert("Z".to_string(), Some(z));
            lin.insert("R".to_string(), Some(r));
            MotionPoint {
                frame_id: "original_spindle".to_string(),
                linear_mm: lin,
                rotary_deg: IndexMap::new(),
                spindle_phase_deg: None,
            }
        };
        let crash_event = MotionEvent {
            event_id: "crash:0".to_string(),
            kind: "rapid".to_string(),
            operation_id: Some("crash".to_string()),
            tool_id: Some(tool.tool_id.clone()),
            setup_id: Some("turning".to_string()),
            start: Some(mk_pt(10.0, 10.0)),
            end: Some(mk_pt(-15.0, 10.0)),
            feed: FeedContract {
                mode: "per_revolution".to_string(),
                value: Some(0.2),
                unit: Some("mm/rev".to_string()),
            },
            spindle_rpm: Some(1200.0),
            synchronization: None,
            reference_point: "tip".to_string(),
            compensation: DeclaredValue::default(),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters: IndexMap::new(),
        };
        let mut crash_stream = MotionStream {
            stream_id: "crash:motion".to_string(),
            events: vec![crash_event],
            source: SourceRecord::capture(&Value::Null, "test"),
            native_convention: "canonical_radius_z".to_string(),
            initial_position: Some(mk_pt(10.0, 10.0)),
            offset_applications: 0,
            limitations: Vec::new(),
            content_sha256: String::new(),
        };
        crash_stream.seal().unwrap();
        let crash_out = check(
            &[crash_stream],
            &tools,
            &stock_spec,
            &part_regions,
            &[],
            None,
            None,
            None,
            &[],
            None,
            &[],
        )
        .expect("crash fast_check");
        assert_eq!(
            crash_out.get("reason").and_then(Value::as_str),
            Some("collision"),
            "real rapid crash into stock must still fail collision: {crash_out:?}"
        );
    }

    #[test]
    fn id_soft_jaw_fixture_allows_od_turning_and_catches_real_spigot_collision() {
        let tool = make_od_tool("od_test");
        let mut tools = IndexMap::new();
        tools.insert(tool.tool_id.clone(), tool.clone());

        // Internal soft jaw holding a Ø32 bore (r=16) of a Ø60x20 roller (Z=-20..0), spigot Z=-20..-10
        let fixtures = vec![serde_json::json!({
            "object": "jaws",
            "section_zr_mm": [
                [-50.0, 0.0],
                [-10.0, 0.0],
                [-10.0, 16.0],
                [-20.0, 16.0],
                [-20.0, 96.0],
                [-50.0, 96.0]
            ]
        })];

        let mk_ev = |id: &str, a: (f64, f64), b: (f64, f64)| -> MotionEvent {
            let mk_pt = |(z, r): (f64, f64)| -> MotionPoint {
                let mut lin = IndexMap::new();
                lin.insert("Z".to_string(), Some(z));
                lin.insert("R".to_string(), Some(r));
                MotionPoint {
                    frame_id: "original_spindle".to_string(),
                    linear_mm: lin,
                    rotary_deg: IndexMap::new(),
                    spindle_phase_deg: None,
                }
            };
            MotionEvent {
                event_id: id.to_string(),
                kind: "linear".to_string(),
                operation_id: Some("op".to_string()),
                tool_id: Some(tool.tool_id.clone()),
                setup_id: Some("second_setup".to_string()),
                start: Some(mk_pt(a)),
                end: Some(mk_pt(b)),
                feed: FeedContract {
                    mode: "per_revolution".to_string(),
                    value: Some(0.2),
                    unit: Some("mm/rev".to_string()),
                },
                spindle_rpm: Some(1200.0),
                synchronization: None,
                reference_point: "tip".to_string(),
                compensation: DeclaredValue::default(),
                arc_center_offset_mm: IndexMap::new(),
                plane: None,
                requirement_ids: Vec::new(),
                source_path: String::new(),
                native_kind: None,
                parameters: IndexMap::new(),
            }
        };

        // Turning the Ø60 OD from Z=0 to Z=-17.5 (clear of back jaw face at Z=-20) must pass
        let safe_events = vec![mk_ev("safe", (0.0, 30.0), (-17.5, 30.0))];
        assert!(
            fixture_hit(&safe_events, &tools, Some(&fixtures))
                .expect("fixture_hit")
                .is_none(),
            "OD pass outside internal soft-jaw spigot must be collision-free"
        );

        // Entering inside the bore into the spigot at R=10, Z=-15 MUST still be caught!
        let bad_events = vec![mk_ev("hit_spigot", (0.0, 10.0), (-15.0, 10.0))];
        let hit = fixture_hit(&bad_events, &tools, Some(&fixtures))
            .expect("fixture_hit")
            .expect("tool entering internal jaw spigot must be caught");
        assert_eq!(hit.get("object").and_then(Value::as_str), Some("jaws"));
    }

    #[test]
    fn end_to_end_back_cap_mandrel_stepped_turning_passes_without_collision() {
        crate::init_runtime_hooks();
        // PT-008856 back_cap_mandrel: D2 Q&T stepped spinning mandrel
        // Forming nose Ø26x18 -> taper to Ø40 over 12mm -> body Ø40x20 -> shank Ø58x30
        let section = vec![
            (0.0, 0.0),
            (0.0, 13.0),
            (-18.0, 13.0),
            (-30.0, 20.0),
            (-50.0, 20.0),
            (-50.0, 29.0),
            (-80.0, 29.0),
            (-80.0, 0.0),
        ];
        let dir = crate::v1_engine::temp_dir_guard("pt008856_back_cap_mandrel").expect("temp dir");
        let shape = _revolved(&section).expect("revolve mandrel");
        let bytes = _step_bytes(&shape).expect("export mandrel STEP");
        let step_path = dir.path().join("pt008856_back_cap_mandrel.step");
        std::fs::write(&step_path, bytes).expect("write mandrel STEP");

        let req: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "routing": { "family": "turn_mill" },
            "client_ref": { "purpose": "quote" },
            "stock": {
                "form": "round_bar",
                "available_diameters_mm": [20.0, 25.0, 32.0, 40.0, 50.0, 63.0, 65.0, 75.0, 80.0, 100.0]
            },
            "material": {
                "family": "tool_steel",
                "grade": "D2",
                "name": "D2",
                "iso_group": "P"
            },
            "machine": {
                "controller": "syntec_22ta",
                "nc_dialect": "syntec_22ta_lathe",
                "max_spindle_rpm": 3500,
                "turret": { "insert_change_s": 120.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": {
                        "height_mm": 40.0,
                        "length_mm": 80.0,
                        "material": "mild_steel"
                    },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                },
                "tailstock": {
                    "present": true,
                    "max_slenderness_chuck_only": 3.5,
                    "max_slenderness_with_tailstock": 15.0,
                    "centre_body_diameter_mm": 40.0,
                    "centre_point_length_mm": 28.0,
                    "tailstock_stop_s": 30.0,
                    "centre_type": "live"
                }
            },
            "machines": {
                "saws": [{
                    "id": "supplier-cut-to-length",
                    "method": "saw",
                    "max_bar_diameter_mm": 1000.0,
                    "kerf_mm": 3.0,
                    "cut_accuracy_mm": 1.0,
                    "min_slice_mm": 10.0,
                    "materials": ["steel", "alloy_steel", "tool_steel", "stainless_steel", "aluminum", "brass"],
                    "cut_rate_mm2_min": 1000.0
                }]
            },
            "options": {
                "plan_only": false,
                "optimize": { "enabled": false },
                "procurable_tools": true,
                "standard_thread_profiles": true
            }
        }))
        .unwrap();

        let res = run_v1_job(
            &step_path.to_string_lossy(),
            &req,
            None,
            None,
            None,
            None,
        );
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-008856 back_cap_mandrel failed: verdict={verdict}, blockers={blockers}"
        );

        // Also test a tapered-nose mandrel meeting a steep vertical shoulder up to a larger shank,
        // exercising full-profile conservative axial limit clamping against rising shoulders.
        let tapered_section = vec![
            (0.0, 0.0),
            (0.0, 12.0),
            (-26.0, 17.5),
            (-26.0, 29.0),
            (-68.0, 29.0),
            (-68.0, 0.0),
        ];
        let dir2 = crate::v1_engine::temp_dir_guard("pt008856_taper_shoulder_mandrel")
            .expect("temp dir 2");
        let shape2 = _revolved(&tapered_section).expect("revolve tapered mandrel");
        let bytes2 = _step_bytes(&shape2).expect("export tapered mandrel STEP");
        let step_path2 = dir2.path().join("pt008856_taper_shoulder_mandrel.step");
        std::fs::write(&step_path2, bytes2).expect("write tapered mandrel STEP");
        let res2 = run_v1_job(
            &step_path2.to_string_lossy(),
            &req,
            None,
            None,
            None,
            None,
        );
        let verdict2 = res2.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers2 = res2.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict2, "verified",
            "tapered-shoulder back_cap_mandrel failed: verdict={verdict2}, blockers={blockers2}"
        );
    }

    #[test]
    fn end_to_end_pt012493_blind_bore_with_chamfered_central_stop_boss_passes_verified() {
        crate::init_runtime_hooks();
        // Exact PT-012493 (`front_head`, SS 304) meridian profile from live production DB:
        // - Front face R=16.900367..24.0 at Z=0.0
        // - 20 deg bore lead-in: (0.0, 16.900367) -> (-1.1, 16.5)
        // - Bore Ø33.0 cylinder: (-1.1, 16.5) -> (-16.775476, 16.5)
        // - Annular flat floor: (-16.775476, 16.5) -> (-16.775476, 6.244525)
        // - 45 deg chamfered central stop boss: (-16.775476, 6.244525) -> (-16.330951, 5.8)
        // - Central stop boss top face: (-16.330951, 5.8) -> (-16.330951, 0.0)
        // - OD Ø48.0 cylinder: (0.0, 24.0) -> (-28.851, 24.0) -> back face (-28.851, 0.0)
        let section = vec![
            (-16.330951, 0.0),
            (-16.330951, 5.8),
            (-16.775476, 6.244525),
            (-16.775476, 16.5),
            (-1.1, 16.5),
            (0.0, 16.900367),
            (0.0, 24.0),
            (-28.851, 24.0),
            (-28.851, 0.0),
        ];
        let dir = crate::v1_engine::temp_dir_guard("pt012493_front_head").expect("temp dir");
        let shape = _revolved(&section).expect("revolve PT-012493");
        let bytes = _step_bytes(&shape).expect("export PT-012493 STEP");
        let step_path = dir.path().join("pt012493_front_head.step");
        std::fs::write(&step_path, bytes).expect("write PT-012493 STEP");

        let req: JsonMap<String, Value> = serde_json::from_value(serde_json::json!({
            "routing": { "family": "turn_mill" },
            "client_ref": { "purpose": "quote" },
            "stock": {
                "form": "round_bar",
                "available_diameters_mm": [20.0, 25.0, 32.0, 40.0, 50.0, 55.0, 63.0, 65.0, 75.0, 80.0]
            },
            "material": {
                "family": "stainless_steel",
                "grade": "SS 304",
                "name": "SS 304",
                "iso_group": "M",
                "hardness_hb": 201.0
            },
            "machine": {
                "controller": "syntec_22ta",
                "nc_dialect": "syntec_22ta_lathe",
                "max_spindle_rpm": 3500,
                "turret": { "insert_change_s": 120.0 },
                "chuck": {
                    "clamp_force_kn": 35.0,
                    "min_grip_length_mm": 10.0,
                    "jaw_count": 3,
                    "reclamp_s": 45.0,
                    "work_zero_s": 30.0,
                    "jaw_sets": ["hard", "soft"],
                    "soft_jaw_blank": {
                        "height_mm": 40.0,
                        "length_mm": 80.0,
                        "material": "mild_steel"
                    },
                    "grip_ranges": [
                        { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                        { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                        { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                    ]
                },
                "tailstock": {
                    "present": true,
                    "max_slenderness_chuck_only": 3.5,
                    "max_slenderness_with_tailstock": 15.0,
                    "centre_body_diameter_mm": 40.0,
                    "centre_point_length_mm": 28.0,
                    "tailstock_stop_s": 30.0,
                    "centre_type": "live"
                }
            },
            "machines": {
                "saws": [{
                    "id": "supplier-cut-to-length",
                    "method": "saw",
                    "max_bar_diameter_mm": 1000.0,
                    "kerf_mm": 3.0,
                    "cut_accuracy_mm": 1.0,
                    "min_slice_mm": 10.0,
                    "materials": ["steel", "alloy_steel", "tool_steel", "stainless_steel", "aluminum", "brass"],
                    "cut_rate_mm2_min": 1000.0
                }]
            },
            "options": {
                "plan_only": false,
                "optimize": { "enabled": false },
                "procurable_tools": true,
                "standard_thread_profiles": true
            }
        }))
        .unwrap();

        let res = run_v1_job(
            &step_path.to_string_lossy(),
            &req,
            None,
            None,
            None,
            None,
        );
        let verdict = res.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers = res.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict, "verified",
            "PT-012493 front_head failed: verdict={verdict}, blockers={blockers}"
        );
        assert!(
            res.get("blockers")
                .and_then(Value::as_array)
                .is_some_and(|b| b.is_empty()),
            "PT-012493 must have zero blockers: {blockers}"
        );

        let ver = res
            .get("verification")
            .and_then(Value::as_object)
            .expect("verification object");
        let svs = ver
            .get("stock_vs_step")
            .and_then(Value::as_object)
            .expect("stock_vs_step");
        assert_eq!(svs.get("result").and_then(Value::as_str), Some("pass"), "svs={svs:?}");
        assert_eq!(svs.get("gouge").and_then(Value::as_bool), Some(false), "svs={svs:?}");
        assert_eq!(
            ver.get("collisions")
                .and_then(Value::as_object)
                .and_then(|c| c.get("result"))
                .and_then(Value::as_str),
            Some("pass")
        );

        let ops = res
            .get("operations")
            .and_then(Value::as_array)
            .expect("operations");
        let drill_op = ops
            .iter()
            .find(|o| o.get("flat_bottom_finish").and_then(Value::as_bool) == Some(true))
            .expect("flat-bottom drill op stopping at boss top");
        let drill_depth = drill_op
            .get("depth_mm")
            .and_then(Value::as_f64)
            .expect("drill depth_mm");
        assert!(
            (drill_depth - 16.330951).abs() < 0.01,
            "drill must stop at z_boss (-16.330951) and NEVER gouge boss; got depth={drill_depth}"
        );
        let fg_op = ops
            .iter()
            .find(|o| o.get("face_groove").is_some_and(Value::is_object))
            .expect("face_groove op for annular floor + boss chamfer");
        let fg = fg_op.get("face_groove").and_then(Value::as_object).unwrap();
        let fg_z_end = fg.get("z_end_mm").and_then(Value::as_f64).unwrap();
        assert!(
            (fg_z_end - (-16.775476)).abs() < 0.01,
            "face_groove must reach annular floor Z=-16.775476; got {fg_z_end}"
        );
        assert!(
            fg.get("boss_wall_zr_mm").and_then(Value::as_array).is_some_and(|a| a.len() >= 2),
            "face_groove must carry boss_wall_zr_mm contour for 45 deg boss chamfer"
        );
    }

    #[test]
    fn end_to_end_deeper_cylindrical_central_boss_inside_blind_bore() {
        crate::init_runtime_hooks();
        let make_req = || -> JsonMap<String, Value> {
            serde_json::from_value(serde_json::json!({
                "routing": { "family": "turn_mill" },
                "client_ref": { "purpose": "quote" },
                "stock": {
                    "form": "round_bar",
                    "available_diameters_mm": [20.0, 25.0, 32.0, 40.0, 50.0]
                },
                "material": {
                    "family": "stainless_steel",
                    "grade": "SS 304",
                    "name": "SS 304",
                    "iso_group": "M"
                },
                "machine": {
                    "controller": "syntec_22ta",
                    "nc_dialect": "syntec_22ta_lathe",
                    "max_spindle_rpm": 3500,
                    "turret": { "insert_change_s": 120.0 },
                    "chuck": {
                        "clamp_force_kn": 35.0,
                        "min_grip_length_mm": 10.0,
                        "jaw_count": 3,
                        "reclamp_s": 45.0,
                        "work_zero_s": 30.0,
                        "jaw_sets": ["hard", "soft"],
                        "soft_jaw_blank": {
                            "height_mm": 40.0,
                            "length_mm": 80.0,
                            "material": "mild_steel"
                        },
                        "grip_ranges": [
                            { "kind": "hard", "min_diameter_mm": 6.0, "max_diameter_mm": 160.0 },
                            { "kind": "soft_s", "min_diameter_mm": 6.0, "max_diameter_mm": 80.0 },
                            { "kind": "soft_l", "min_diameter_mm": 60.0, "max_diameter_mm": 160.0 }
                        ]
                    },
                    "tailstock": {
                        "present": true,
                        "max_slenderness_chuck_only": 3.5,
                        "max_slenderness_with_tailstock": 15.0,
                        "centre_body_diameter_mm": 40.0,
                        "centre_point_length_mm": 28.0,
                        "tailstock_stop_s": 30.0,
                        "centre_type": "live"
                    }
                },
                "machines": {
                    "saws": [{
                        "id": "supplier-cut-to-length",
                        "method": "saw",
                        "max_bar_diameter_mm": 1000.0,
                        "kerf_mm": 3.0,
                        "cut_accuracy_mm": 1.0,
                        "min_slice_mm": 10.0,
                        "materials": ["steel", "alloy_steel", "tool_steel", "stainless_steel", "aluminum", "brass"],
                        "cut_rate_mm2_min": 1000.0
                    }]
                },
                "options": {
                    "plan_only": false,
                    "optimize": { "enabled": false },
                    "procurable_tools": true,
                    "standard_thread_profiles": true
                }
            }))
            .unwrap()
        };

        // Case A: Reachable deeper cylindrical central boss (Ø4.0 boss Z=-5.0..-14.0 inside Ø16.0 blind bore).
        let reachable_section = vec![
            (-5.0, 0.0),
            (-5.0, 2.0),
            (-14.0, 2.0),
            (-14.0, 8.0),
            (0.0, 8.0),
            (0.0, 18.0),
            (-28.0, 18.0),
            (-28.0, 0.0),
        ];
        let dir_a = crate::v1_engine::temp_dir_guard("cyl_central_boss_reachable").expect("dir");
        let step_a = dir_a.path().join("cyl_boss_reachable.step");
        std::fs::write(&step_a, _step_bytes(&_revolved(&reachable_section).unwrap()).unwrap())
            .unwrap();
        let res_a = run_v1_job(&step_a.to_string_lossy(), &make_req(), None, None, None, None);
        let verdict_a = res_a.get("verdict").and_then(Value::as_str).unwrap_or("");
        let blockers_a = res_a.get("blockers").cloned().unwrap_or(Value::Null);
        assert_eq!(
            verdict_a, "verified",
            "reachable cylindrical central boss failed: verdict={verdict_a}, blockers={blockers_a}"
        );
        let svs_a = res_a
            .get("verification")
            .and_then(|v| v.get("stock_vs_step"))
            .and_then(Value::as_object)
            .expect("stock_vs_step");
        assert_eq!(svs_a.get("result").and_then(Value::as_str), Some("pass"));
        assert_eq!(svs_a.get("gouge").and_then(Value::as_bool), Some(false));

        // Case B: Sibling fleet part `8812` geometry (Ø4.0 central boss Z=-17.9..-30.0 inside Ø16..Ø20 blind bore).
        // 30mm deep narrow annulus exceeds max 20mm face-grooving blade reach — MUST fail with an accurate
        // tooling/clearance blocker (`tool_missing_for_feature`), NEVER `hole_profile_incomplete`!
        let deep_8812_section = vec![
            (-17.9, 0.0),
            (-17.9, 1.7),
            (-18.2, 2.0),
            (-30.0, 2.0),
            (-30.0, 8.0),
            (-20.0, 8.0),
            (-20.0, 9.0),
            (-10.0, 9.0),
            (-10.0, 10.0),
            (0.0, 10.0),
            (0.0, 18.0),
            (-42.0, 18.0),
            (-42.0, 0.0),
        ];
        let dir_b = crate::v1_engine::temp_dir_guard("part_8812_deep_central_boss").expect("dir");
        let step_b = dir_b.path().join("part_8812.step");
        std::fs::write(&step_b, _step_bytes(&_revolved(&deep_8812_section).unwrap()).unwrap())
            .unwrap();
        let res_b = run_v1_job(&step_b.to_string_lossy(), &make_req(), None, None, None, None);
        let blockers_b = res_b
            .get("blockers")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        assert!(
            !blockers_b.is_empty(),
            "30mm deep Ø16 annulus (part 8812) must report a tooling reach blocker"
        );
        for b in &blockers_b {
            let reason = b.get("reason").and_then(Value::as_str).unwrap_or("");
            let msg = b.get("message").and_then(Value::as_str).unwrap_or("");
            assert_ne!(
                reason, "hole_profile_incomplete",
                "part 8812 must NEVER misreport hole_profile_incomplete: {b:?}"
            );
            assert!(
                !msg.contains("no complete flat-bottom wall"),
                "part 8812 must NEVER report missing flat-bottom wall: {b:?}"
            );
        }
        assert!(
            blockers_b.iter().any(|b| {
                b.get("code").and_then(Value::as_str) == Some("tool_missing_for_feature")
            }),
            "expected tool_missing_for_feature blocker for 30mm deep annulus; got {blockers_b:?}"
        );
    }

    #[test]
    fn genuine_incomplete_blind_bore_still_fails_hole_profile_incomplete() {
        // An open/broken blind bore missing its floor wall (and an unclosed boss top that does NOT
        // reach R=0) must still be rejected cleanly with `hole_profile_incomplete`.
        let broken_bore: Vec<JsonMap<String, Value>> = serde_json::from_value(serde_json::json!([
            {
                "feature_id": "bore:broken",
                "kind": "bore",
                "topology": "blind",
                "side": "id",
                "z0_mm": -16.0,
                "z1_mm": 0.0,
                "diameter_min_mm": 30.0,
                "diameter_max_mm": 30.0,
                "points_zr": [[0.0, 15.0], [-16.0, 15.0]]
            },
            {
                "feature_id": "profile:floor",
                "kind": "shoulder",
                "side": "radial_wall",
                "z0_mm": -16.0,
                "z1_mm": -16.0,
                "points_zr": [[-16.0, 15.0], [-16.0, 6.0]]
            },
            {
                "feature_id": "profile:boss_wall",
                "kind": "chamfer",
                "side": "od",
                "z0_mm": -16.0,
                "z1_mm": -15.5,
                "points_zr": [[-16.0, 6.0], [-15.5, 5.5]]
            },
            {
                "feature_id": "profile:unclosed_top",
                "kind": "shoulder",
                "side": "radial_wall",
                "z0_mm": -15.5,
                "z1_mm": -15.5,
                "points_zr": [[-15.5, 5.5], [-15.5, 2.0]]
            }
        ]))
        .unwrap();
        let bores: Vec<JsonMap<String, Value>> = broken_bore
            .iter()
            .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
            .cloned()
            .collect();
        assert!(
            crate::axial_holes::find_blind_bore_central_boss(&broken_bore, &bores).is_none(),
            "boss top stopping at R=2.0 (not reaching axis R=0) must NOT match central boss"
        );
        let flat_bottoms = crate::axial_holes::flat_bottom_features(&broken_bore);
        assert!(
            flat_bottoms.is_empty(),
            "incomplete blind bore without closed central boss must NOT match flat_bottom_features: {flat_bottoms:?}"
        );
        let machine = crate::machine::load_machine(&crate::machine::default_machine_id())
            .expect("default machine");
        let config =
            crate::uploaded_turning::development_configuration(Some(&machine)).expect("dev config");
        let mat = serde_json::json!({ "name": "SS 304", "iso_group": "M" });
        let (_, blockers, _) = crate::axial_holes::select_hole_tools(
            &broken_bore,
            &config,
            &machine,
            &mat,
            0.0,
            "standard",
            None,
            None,
            Some(0.0),
        )
        .expect("select_hole_tools");
        assert!(
            blockers
                .iter()
                .any(|b| b.get("code").and_then(Value::as_str) == Some("hole_profile_incomplete")
                    || b.get("reason").and_then(Value::as_str) == Some("hole_profile_incomplete")),
            "incomplete blind bore without closed central boss must still emit hole_profile_incomplete: {blockers:?}"
        );
    }
}
