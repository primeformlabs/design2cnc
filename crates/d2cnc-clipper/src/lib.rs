//! Pure-Rust Clipper polygon clipping and offsetting compatible with `pyclipper==1.4.0`.
//!
//! Backed by `clipper2-rust` (zero C/C++ toolchain, `wasm32-unknown-unknown` ready) while
//! preserving all 25 `pyclipper` symbols, enum values, `i64` coordinate conventions,
//! winding/orientation semantics, and scaling helpers.

#![forbid(unsafe_code)]
#![allow(non_snake_case, non_camel_case_types)]

use clipper2_rust::{
    constants::MAX_COORD, strip_duplicates_path, trim_collinear_64, ClipType as C2ClipType,
    Clipper64, ClipperOffset as C2ClipperOffset, EndType as C2EndType, FillRule as C2FillRule,
    JoinType as C2JoinType, Path64, Paths64, Point64, PolyTree64,
};
use thiserror::Error;

/// Default scale factor used by `pyclipper.scale_to_clipper` / `scale_from_clipper` (`2 ** 31`).
pub const DEFAULT_SCALE: f64 = 2_147_483_648.0; // 2^31

/// Default vertex cleaning distance used by `pyclipper.CleanPolygon`.
pub const DEFAULT_CLEAN_DISTANCE: f64 = 1.415;

/// Default arc tolerance matching Clipper 6.4.2 (`def_arc_tolerance = 0.25`).
const DEFAULT_ARC_TOLERANCE: f64 = 0.25;

/// Maximum permitted absolute `i64` coordinate supported safely by `clipper2-rust`.
const MAX_COORD_ABS: u64 = MAX_COORD as u64;

pub type Point = [i64; 2];
pub type Path = Vec<Point>;
pub type Paths = Vec<Path>;

#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum ClipperException {
    #[error("ClipperException: {0}")]
    Error(String),
}

pub type ClipperError = ClipperException;

// Enum values matching ClipperLib (`clipper.hpp`) and `pyclipper`:
#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum ClipType {
    Intersection = 0,
    Union = 1,
    Difference = 2,
    Xor = 3,
}

pub const CT_INTERSECTION: ClipType = ClipType::Intersection;
pub const CT_UNION: ClipType = ClipType::Union;
pub const CT_DIFFERENCE: ClipType = ClipType::Difference;
pub const CT_XOR: ClipType = ClipType::Xor;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum PolyType {
    Subject = 0,
    Clip = 1,
}

pub const PT_SUBJECT: PolyType = PolyType::Subject;
pub const PT_CLIP: PolyType = PolyType::Clip;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum PolyFillType {
    EvenOdd = 0,
    NonZero = 1,
    Positive = 2,
    Negative = 3,
}

pub const PFT_EVENODD: PolyFillType = PolyFillType::EvenOdd;
pub const PFT_NONZERO: PolyFillType = PolyFillType::NonZero;
pub const PFT_POSITIVE: PolyFillType = PolyFillType::Positive;
pub const PFT_NEGATIVE: PolyFillType = PolyFillType::Negative;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum JoinType {
    Square = 0,
    Round = 1,
    Miter = 2,
}

pub const JT_SQUARE: JoinType = JoinType::Square;
pub const JT_ROUND: JoinType = JoinType::Round;
pub const JT_MITER: JoinType = JoinType::Miter;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum EndType {
    ClosedPolygon = 0,
    ClosedLine = 1,
    OpenButt = 2,
    OpenSquare = 3,
    OpenRound = 4,
}

pub const ET_CLOSEDPOLYGON: EndType = EndType::ClosedPolygon;
pub const ET_CLOSEDLINE: EndType = EndType::ClosedLine;
pub const ET_OPENBUTT: EndType = EndType::OpenButt;
pub const ET_OPENSQUARE: EndType = EndType::OpenSquare;
pub const ET_OPENROUND: EndType = EndType::OpenRound;

/// Rust equivalent of `pyclipper.PyPolyNode` returned by `Execute2`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PyPolyNode {
    pub Contour: Path,
    pub Childs: Vec<PyPolyNode>,
    pub IsHole: bool,
    pub IsOpen: bool,
}

impl PyPolyNode {
    pub fn depth(&self) -> usize {
        0
    }
}

// ---------------------------------------------------------------------------
// Conversion helpers between d2o-clipper types and clipper2-rust
// ---------------------------------------------------------------------------

#[inline]
fn to_c2_clip_type(ct: ClipType) -> C2ClipType {
    match ct {
        ClipType::Intersection => C2ClipType::Intersection,
        ClipType::Union => C2ClipType::Union,
        ClipType::Difference => C2ClipType::Difference,
        ClipType::Xor => C2ClipType::Xor,
    }
}

#[inline]
fn to_c2_fill_rule(ft: PolyFillType) -> C2FillRule {
    match ft {
        PolyFillType::EvenOdd => C2FillRule::EvenOdd,
        PolyFillType::NonZero => C2FillRule::NonZero,
        PolyFillType::Positive => C2FillRule::Positive,
        PolyFillType::Negative => C2FillRule::Negative,
    }
}

#[inline]
fn to_c2_join_type(jt: JoinType) -> C2JoinType {
    match jt {
        JoinType::Square => C2JoinType::Square,
        JoinType::Round => C2JoinType::Round,
        JoinType::Miter => C2JoinType::Miter,
    }
}

#[inline]
fn to_c2_end_type(et: EndType) -> C2EndType {
    match et {
        EndType::ClosedPolygon => C2EndType::Polygon,
        EndType::ClosedLine => C2EndType::Joined,
        EndType::OpenButt => C2EndType::Butt,
        EndType::OpenSquare => C2EndType::Square,
        EndType::OpenRound => C2EndType::Round,
    }
}

#[inline]
fn check_coord_range(pt: Point) -> Result<(), ClipperException> {
    if pt[0].unsigned_abs() > MAX_COORD_ABS || pt[1].unsigned_abs() > MAX_COORD_ABS {
        Err(ClipperException::Error(
            "Coordinate outside allowed range".to_string(),
        ))
    } else {
        Ok(())
    }
}

fn to_path64_checked(path: &[Point]) -> Result<Path64, ClipperException> {
    let mut out = Vec::with_capacity(path.len());
    for &pt in path {
        check_coord_range(pt)?;
        out.push(Point64::new(pt[0], pt[1]));
    }
    Ok(out)
}

#[inline]
fn from_path64(path: &Path64) -> Path {
    path.iter().map(|p| [p.x, p.y]).collect()
}

#[inline]
fn from_paths64(paths: &Paths64) -> Paths {
    paths.iter().map(from_path64).collect()
}

fn convert_polytree_node(tree: &PolyTree64, idx: usize) -> PyPolyNode {
    let node = &tree.nodes[idx];
    let childs = node
        .children()
        .iter()
        .map(|&child_idx| convert_polytree_node(tree, child_idx))
        .collect();
    PyPolyNode {
        Contour: from_path64(node.polygon()),
        Childs: childs,
        IsHole: tree.is_hole(idx),
        IsOpen: false,
    }
}

fn from_polytree64(tree: &PolyTree64, open_paths: &[Path64]) -> PyPolyNode {
    let root = &tree.nodes[0];
    let mut childs: Vec<PyPolyNode> = root
        .children()
        .iter()
        .map(|&child_idx| convert_polytree_node(tree, child_idx))
        .collect();
    for open in open_paths {
        if !open.is_empty() {
            childs.push(PyPolyNode {
                Contour: from_path64(open),
                Childs: Vec::new(),
                IsHole: false,
                IsOpen: true,
            });
        }
    }
    PyPolyNode {
        Contour: Vec::new(),
        Childs: childs,
        IsHole: true,
        IsOpen: false,
    }
}

fn normalize_paths_with_fill(
    paths: &Paths64,
    fill_type: PolyFillType,
    preserve_collinear: bool,
) -> Result<Paths64, ClipperException> {
    if paths.is_empty() {
        return Ok(Vec::new());
    }
    let mut c = Clipper64::new();
    c.set_preserve_collinear(preserve_collinear);
    c.add_subject(paths);
    let mut out = Paths64::new();
    if !c.execute(C2ClipType::Union, to_c2_fill_rule(fill_type), &mut out, None) {
        return Err(ClipperException::Error(
            "Execution of clipper did not succeed!".to_string(),
        ));
    }
    Ok(out)
}

#[inline]
fn path64_signed_area(path: &Path64) -> f64 {
    let size = path.len();
    if size < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    let mut j = size - 1;
    for i in 0..size {
        a += (path[j].x as f64 + path[i].x as f64) * (path[j].y as f64 - path[i].y as f64);
        j = i;
    }
    -a * 0.5
}

// ---------------------------------------------------------------------------
// Pyclipper
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct Pyclipper {
    subjects: Paths64,
    open_subjects: Paths64,
    clips: Paths64,
    preserve_collinear: bool,
    reverse_solution: bool,
    strictly_simple: bool,
}

impl Default for Pyclipper {
    fn default() -> Self {
        Self::new()
    }
}

impl Pyclipper {
    pub fn new() -> Self {
        Self {
            subjects: Vec::new(),
            open_subjects: Vec::new(),
            clips: Vec::new(),
            preserve_collinear: false,
            reverse_solution: false,
            strictly_simple: false,
        }
    }

    pub fn Clear(&mut self) {
        self.subjects.clear();
        self.open_subjects.clear();
        self.clips.clear();
    }

    pub fn PreserveCollinear(&mut self, value: bool) {
        self.preserve_collinear = value;
    }

    pub fn ReverseSolution(&mut self, value: bool) {
        self.reverse_solution = value;
    }

    pub fn StrictlySimple(&mut self, value: bool) {
        self.strictly_simple = value;
    }

    /// `pc.AddPath(path, poly_type, closed=True)`
    pub fn AddPath(
        &mut self,
        path: &[Point],
        poly_type: PolyType,
        closed: bool,
    ) -> Result<bool, ClipperException> {
        if !closed && poly_type == PolyType::Clip {
            return Err(ClipperException::Error(
                "AddPath: Open paths must be subject.".to_string(),
            ));
        }

        let mut pts = to_path64_checked(path)?;
        strip_duplicates_path(&mut pts, closed);

        if closed {
            if pts.len() < 3 {
                return Ok(false);
            }
            if !self.preserve_collinear {
                pts = trim_collinear_64(&pts, false);
                if pts.len() < 3 {
                    return Ok(false);
                }
            }
            match poly_type {
                PolyType::Subject => self.subjects.push(pts),
                PolyType::Clip => self.clips.push(pts),
            }
        } else {
            if pts.len() < 2 {
                return Ok(false);
            }
            self.open_subjects.push(pts);
        }

        Ok(true)
    }

    /// `pc.AddPaths(paths, poly_type, closed=True)`
    pub fn AddPaths(
        &mut self,
        paths: &[Path],
        poly_type: PolyType,
        closed: bool,
    ) -> Result<bool, ClipperException> {
        let mut added = false;
        for path in paths {
            if self.AddPath(path, poly_type, closed)? {
                added = true;
            }
        }
        Ok(added)
    }

    fn prepare_clipper(
        &self,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
        include_open: bool,
    ) -> Result<(Clipper64, C2FillRule), ClipperException> {
        let mut c = Clipper64::new();
        c.set_preserve_collinear(self.preserve_collinear);
        c.set_reverse_solution(self.reverse_solution);

        if subj_fill_type == clip_fill_type {
            if !self.subjects.is_empty() {
                c.add_subject(&self.subjects);
            }
            if include_open && !self.open_subjects.is_empty() {
                c.add_open_subject(&self.open_subjects);
            }
            if !self.clips.is_empty() {
                c.add_clip(&self.clips);
            }
            Ok((c, to_c2_fill_rule(subj_fill_type)))
        } else {
            let norm_subj =
                normalize_paths_with_fill(&self.subjects, subj_fill_type, self.preserve_collinear)?;
            let norm_clip =
                normalize_paths_with_fill(&self.clips, clip_fill_type, self.preserve_collinear)?;
            if !norm_subj.is_empty() {
                c.add_subject(&norm_subj);
            }
            if include_open && !self.open_subjects.is_empty() {
                c.add_open_subject(&self.open_subjects);
            }
            if !norm_clip.is_empty() {
                c.add_clip(&norm_clip);
            }
            Ok((c, C2FillRule::NonZero))
        }
    }

    /// `pc.Execute(clip_type, subj_fill_type=PFT_EVENODD, clip_fill_type=PFT_EVENODD)`
    pub fn Execute(
        &mut self,
        clip_type: ClipType,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
    ) -> Result<Paths, ClipperException> {
        if !self.open_subjects.is_empty() {
            return Err(ClipperException::Error(
                "Error: PolyTree struct is needed for open path clipping.".to_string(),
            ));
        }
        if self.subjects.is_empty() && self.clips.is_empty() {
            return Ok(Vec::new());
        }
        let (mut c, fill_rule) = self.prepare_clipper(subj_fill_type, clip_fill_type, false)?;
        let mut sol = Paths64::new();
        if !c.execute(to_c2_clip_type(clip_type), fill_rule, &mut sol, None) {
            return Err(ClipperException::Error(
                "Execution of clipper did not succeed!".to_string(),
            ));
        }
        Ok(from_paths64(&sol))
    }

    /// `pc.Execute2(clip_type, subj_fill_type=PFT_EVENODD, clip_fill_type=PFT_EVENODD)`
    pub fn Execute2(
        &mut self,
        clip_type: ClipType,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
    ) -> Result<PyPolyNode, ClipperException> {
        if self.subjects.is_empty() && self.open_subjects.is_empty() && self.clips.is_empty() {
            return Ok(PyPolyNode {
                Contour: Vec::new(),
                Childs: Vec::new(),
                IsHole: true,
                IsOpen: false,
            });
        }
        let (mut c, fill_rule) = self.prepare_clipper(subj_fill_type, clip_fill_type, true)?;
        let mut tree = PolyTree64::new();
        let mut open_out = Paths64::new();
        if !c.execute_tree(
            to_c2_clip_type(clip_type),
            fill_rule,
            &mut tree,
            &mut open_out,
        ) {
            return Err(ClipperException::Error(
                "Execution of clipper did not succeed!".to_string(),
            ));
        }
        Ok(from_polytree64(&tree, &open_out))
    }
}

// ---------------------------------------------------------------------------
// PyclipperOffset
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct OffsetEntry {
    path: Path64,
    join_type: JoinType,
    end_type: EndType,
}

#[derive(Debug, Clone)]
pub struct PyclipperOffset {
    miter_limit: f64,
    arc_tolerance: f64,
    entries: Vec<OffsetEntry>,
}

impl Default for PyclipperOffset {
    fn default() -> Self {
        Self::new(2.0, DEFAULT_ARC_TOLERANCE)
    }
}

impl PyclipperOffset {
    /// `PyclipperOffset(miter_limit=2.0, arc_tolerance=0.25)`
    pub fn new(miter_limit: f64, arc_tolerance: f64) -> Self {
        Self {
            miter_limit,
            arc_tolerance,
            entries: Vec::new(),
        }
    }

    pub fn Clear(&mut self) {
        self.entries.clear();
    }

    pub fn AddPath(
        &mut self,
        path: &[Point],
        join_type: JoinType,
        end_type: EndType,
    ) -> Result<(), ClipperException> {
        if path.is_empty() {
            return Ok(());
        }
        let mut pts = to_path64_checked(path)?;
        let is_closed = matches!(end_type, EndType::ClosedPolygon | EndType::ClosedLine);
        strip_duplicates_path(&mut pts, is_closed);
        if pts.is_empty() || (end_type == EndType::ClosedPolygon && pts.len() < 3) {
            return Ok(());
        }
        self.entries.push(OffsetEntry {
            path: pts,
            join_type,
            end_type,
        });
        Ok(())
    }

    pub fn AddPaths(
        &mut self,
        paths: &[Path],
        join_type: JoinType,
        end_type: EndType,
    ) -> Result<(), ClipperException> {
        for path in paths {
            self.AddPath(path, join_type, end_type)?;
        }
        Ok(())
    }

    /// Build a configured `clipper2_rust::ClipperOffset` matching Clipper 1's global
    /// orientation normalization (`FixOrientations`), arc tolerance clamping, miter limit
    /// floor, and negative-delta filtering.
    fn build_offsetter(&self, delta: f64) -> Option<C2ClipperOffset> {
        if self.entries.is_empty() || !delta.is_finite() {
            return None;
        }

        // Match Clipper 1 FixOrientations: find the closed polygon containing the globally
        // lowest vertex (max Y, tie-broken by min X). If its area is negative, flip all
        // ClosedPolygon entries so outer contours are positive (CCW) and holes are negative (CW).
        let mut lowest_pt = Point64::new(i64::MAX, i64::MIN);
        let mut lowest_neg_area = false;
        let mut found_closed = false;

        for entry in &self.entries {
            if entry.end_type != EndType::ClosedPolygon || entry.path.len() < 3 {
                continue;
            }
            let a = path64_signed_area(&entry.path);
            if a == 0.0 {
                continue;
            }
            for &pt in &entry.path {
                if pt.y > lowest_pt.y || (pt.y == lowest_pt.y && pt.x < lowest_pt.x) {
                    lowest_pt = pt;
                    lowest_neg_area = a < 0.0;
                    found_closed = true;
                }
            }
        }

        let flip_closed = found_closed && lowest_neg_area;

        // Group paths by (JoinType, EndType) so outer polygons and holes added via separate
        // `AddPath` calls share one Clipper2 `Group` and orient consistently.
        let mut groups: Vec<(JoinType, EndType, Paths64)> = Vec::new();
        for entry in &self.entries {
            // Clipper 1 skips open / ClosedLine / degenerate paths when delta <= 0.
            if delta <= 0.0 && (entry.end_type != EndType::ClosedPolygon || entry.path.len() < 3) {
                continue;
            }
            let mut p = entry.path.clone();
            if entry.end_type == EndType::ClosedPolygon && flip_closed {
                p.reverse();
            }
            if let Some((_, _, paths)) = groups
                .iter_mut()
                .find(|(jt, et, _)| *jt == entry.join_type && *et == entry.end_type)
            {
                paths.push(p);
            } else {
                groups.push((entry.join_type, entry.end_type, vec![p]));
            }
        }

        if groups.is_empty() {
            return None;
        }

        let abs_delta = delta.abs();
        // Clipper 1 clamps MiterLimit to >= 2.0 and ArcTolerance to <= |delta| * 0.25.
        let eff_miter_limit = self.miter_limit.max(2.0);
        let eff_arc_tol = if abs_delta > 0.0 {
            let max_tol = abs_delta * DEFAULT_ARC_TOLERANCE;
            if self.arc_tolerance <= 0.0 {
                DEFAULT_ARC_TOLERANCE.min(max_tol)
            } else {
                self.arc_tolerance.min(max_tol)
            }
        } else {
            0.0
        };

        let mut co = C2ClipperOffset::new(eff_miter_limit, eff_arc_tol, false, false);
        for (jt, et, paths) in &groups {
            co.add_paths(paths, to_c2_join_type(*jt), to_c2_end_type(*et));
        }
        Some(co)
    }

    pub fn Execute(&mut self, delta: f64) -> Result<Paths, ClipperException> {
        let Some(mut co) = self.build_offsetter(delta) else {
            return Ok(Vec::new());
        };
        let mut sol = Paths64::new();
        co.execute(delta, &mut sol);
        Ok(from_paths64(&sol))
    }

    pub fn Execute2(&mut self, delta: f64) -> Result<PyPolyNode, ClipperException> {
        let Some(mut co) = self.build_offsetter(delta) else {
            return Ok(PyPolyNode {
                Contour: Vec::new(),
                Childs: Vec::new(),
                IsHole: true,
                IsOpen: false,
            });
        };
        let mut tree = PolyTree64::new();
        co.execute_tree(delta, &mut tree);
        Ok(from_polytree64(&tree, &[]))
    }
}

// ---------------------------------------------------------------------------
// Free functions matching pyclipper
// ---------------------------------------------------------------------------

/// Signed area of a polygon matching `ClipperLib::Area` (positive for CCW, negative for CW).
pub fn Area(poly: &[Point]) -> f64 {
    let size = poly.len();
    if size < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    let mut j = size - 1;
    for i in 0..size {
        a += (poly[j][0] as f64 + poly[i][0] as f64) * (poly[j][1] as f64 - poly[i][1] as f64);
        j = i;
    }
    -a * 0.5
}

/// Returns `true` if `Area(poly) >= 0.0` (CCW / outer contour in Clipper convention).
pub fn Orientation(poly: &[Point]) -> bool {
    Area(poly) >= 0.0
}

/// Returns 0 if outside, 1 if inside, -1 if on boundary (matching `ClipperLib::PointInPolygon`).
pub fn PointInPolygon(point: Point, poly: &[Point]) -> i32 {
    let cnt = poly.len();
    if cnt < 3 {
        return 0;
    }
    let mut result = 0i32;
    let mut ip = poly[0];
    for i in 1..=cnt {
        let ip_next = if i == cnt { poly[0] } else { poly[i] };
        if ip_next[1] == point[1]
            && (ip_next[0] == point[0]
                || (ip[1] == point[1] && ((ip_next[0] > point[0]) == (ip[0] < point[0]))))
        {
            return -1;
        }
        if (ip[1] < point[1]) != (ip_next[1] < point[1]) {
            if ip[0] >= point[0] {
                if ip_next[0] > point[0] {
                    result = 1 - result;
                } else {
                    let d = (ip[0] as i128 - point[0] as i128)
                        * (ip_next[1] as i128 - point[1] as i128)
                        - (ip_next[0] as i128 - point[0] as i128)
                            * (ip[1] as i128 - point[1] as i128);
                    if d == 0 {
                        return -1;
                    }
                    if (d > 0) == (ip_next[1] > ip[1]) {
                        result = 1 - result;
                    }
                }
            } else if ip_next[0] > point[0] {
                let d = (ip[0] as i128 - point[0] as i128)
                    * (ip_next[1] as i128 - point[1] as i128)
                    - (ip_next[0] as i128 - point[0] as i128)
                        * (ip[1] as i128 - point[1] as i128);
                if d == 0 {
                    return -1;
                }
                if (d > 0) == (ip_next[1] > ip[1]) {
                    result = 1 - result;
                }
            }
        }
        ip = ip_next;
    }
    result
}

#[inline]
fn points_are_close(pt1: Point, pt2: Point, dist_sqrd: f64) -> bool {
    let dx = (pt1[0] as i128 - pt2[0] as i128) as f64;
    let dy = (pt1[1] as i128 - pt2[1] as i128) as f64;
    dx * dx + dy * dy <= dist_sqrd
}

#[inline]
fn distance_from_line_sqrd(pt: Point, ln1: Point, ln2: Point) -> f64 {
    let a = (ln1[1] as i128 - ln2[1] as i128) as f64;
    let b = (ln2[0] as i128 - ln1[0] as i128) as f64;
    let dx = (pt[0] as i128 - ln1[0] as i128) as f64;
    let dy = (pt[1] as i128 - ln1[1] as i128) as f64;
    let denom = a * a + b * b;
    if denom == 0.0 {
        return dx * dx + dy * dy;
    }
    let c = a * dx + b * dy;
    (c * c) / denom
}

#[inline]
fn slopes_near_collinear(pt1: Point, pt2: Point, pt3: Point, dist_sqrd: f64) -> bool {
    let dx = (pt1[0] as i128 - pt2[0] as i128).unsigned_abs();
    let dy = (pt1[1] as i128 - pt2[1] as i128).unsigned_abs();
    if dx > dy {
        if (pt1[0] > pt2[0]) == (pt1[0] < pt3[0]) {
            distance_from_line_sqrd(pt1, pt2, pt3) < dist_sqrd
        } else if (pt2[0] > pt1[0]) == (pt2[0] < pt3[0]) {
            distance_from_line_sqrd(pt2, pt1, pt3) < dist_sqrd
        } else {
            distance_from_line_sqrd(pt3, pt1, pt2) < dist_sqrd
        }
    } else if (pt1[1] > pt2[1]) == (pt1[1] < pt3[1]) {
        distance_from_line_sqrd(pt1, pt2, pt3) < dist_sqrd
    } else if (pt2[1] > pt1[1]) == (pt2[1] < pt3[1]) {
        distance_from_line_sqrd(pt2, pt1, pt3) < dist_sqrd
    } else {
        distance_from_line_sqrd(pt3, pt1, pt2) < dist_sqrd
    }
}

struct CleanNode {
    pt: Point,
    prev: usize,
    next: usize,
    visited: bool,
}

#[inline]
fn exclude_clean_node(nodes: &mut [CleanNode], idx: usize) -> usize {
    let prev = nodes[idx].prev;
    let next = nodes[idx].next;
    nodes[prev].next = next;
    nodes[next].prev = prev;
    nodes[prev].visited = false;
    prev
}

/// Remove vertices within `distance` of adjacent vertices or nearly collinear segments,
/// matching `ClipperLib::CleanPolygon`.
pub fn CleanPolygon(poly: &[Point], distance: f64) -> Result<Path, ClipperException> {
    let mut size = poly.len();
    if size == 0 {
        return Ok(Vec::new());
    }

    let mut nodes: Vec<CleanNode> = (0..size)
        .map(|i| CleanNode {
            pt: poly[i],
            prev: if i == 0 { size - 1 } else { i - 1 },
            next: if i + 1 == size { 0 } else { i + 1 },
            visited: false,
        })
        .collect();

    let dist_sqrd = distance * distance;
    let mut op = 0usize;
    while !nodes[op].visited && nodes[op].next != nodes[op].prev {
        let prev = nodes[op].prev;
        let next = nodes[op].next;
        if points_are_close(nodes[op].pt, nodes[prev].pt, dist_sqrd) {
            op = exclude_clean_node(&mut nodes, op);
            size -= 1;
        } else if points_are_close(nodes[prev].pt, nodes[next].pt, dist_sqrd) {
            exclude_clean_node(&mut nodes, next);
            op = exclude_clean_node(&mut nodes, op);
            size -= 2;
        } else if slopes_near_collinear(nodes[prev].pt, nodes[op].pt, nodes[next].pt, dist_sqrd) {
            op = exclude_clean_node(&mut nodes, op);
            size -= 1;
        } else {
            nodes[op].visited = true;
            op = next;
        }
    }

    if size < 3 {
        return Ok(Vec::new());
    }
    let mut out = Vec::with_capacity(size);
    for _ in 0..size {
        out.push(nodes[op].pt);
        op = nodes[op].next;
    }
    Ok(out)
}

pub fn CleanPolygons(polys: &[Path], distance: f64) -> Result<Paths, ClipperException> {
    let mut out = Vec::with_capacity(polys.len());
    for poly in polys {
        out.push(CleanPolygon(poly, distance)?);
    }
    Ok(out)
}

pub fn SimplifyPolygon(poly: &[Point], fill_type: PolyFillType) -> Result<Paths, ClipperException> {
    let mut c = Pyclipper::new();
    c.StrictlySimple(true);
    c.AddPath(poly, PolyType::Subject, true)?;
    c.Execute(ClipType::Union, fill_type, fill_type)
}

pub fn SimplifyPolygons(
    polys: &[Path],
    fill_type: PolyFillType,
) -> Result<Paths, ClipperException> {
    let mut c = Pyclipper::new();
    c.StrictlySimple(true);
    c.AddPaths(polys, PolyType::Subject, true)?;
    c.Execute(ClipType::Union, fill_type, fill_type)
}

pub fn ReversePath(poly: &[Point]) -> Path {
    let mut out = poly.to_vec();
    out.reverse();
    out
}

pub fn ReversePaths(polys: &[Path]) -> Paths {
    polys.iter().map(|p| ReversePath(p)).collect()
}

fn collect_polytree_paths(node: &PyPolyNode, want_open: Option<bool>, out: &mut Paths) {
    if !node.Contour.is_empty() {
        let include = match want_open {
            None => true,
            Some(true) => node.IsOpen,
            Some(false) => !node.IsOpen,
        };
        if include {
            out.push(node.Contour.clone());
        }
    }
    for child in &node.Childs {
        collect_polytree_paths(child, want_open, out);
    }
}

pub fn ClosedPathsFromPolyTree(poly_node: &PyPolyNode) -> Paths {
    let mut out = Vec::new();
    collect_polytree_paths(poly_node, Some(false), &mut out);
    out
}

pub fn OpenPathsFromPolyTree(poly_node: &PyPolyNode) -> Paths {
    let mut out = Vec::new();
    collect_polytree_paths(poly_node, Some(true), &mut out);
    out
}

pub fn PolyTreeToPaths(poly_node: &PyPolyNode) -> Paths {
    let mut out = Vec::new();
    collect_polytree_paths(poly_node, None, &mut out);
    out
}

// ---------------------------------------------------------------------------
// Scaling helpers matching pyclipper.scale_to_clipper / scale_from_clipper
// ---------------------------------------------------------------------------

/// Scale a single float coordinate to Clipper `i64` matching `pyclipper` (`<cInt>(<double>x * scale)`).
/// Uses `i128` clamping check when values exceed `i64` bounds.
#[inline]
pub fn scale_coord_to_clipper(x: f64, scale: f64) -> i64 {
    let scaled = x * scale;
    let wide = scaled as i128;
    wide.clamp(i64::MIN as i128, i64::MAX as i128) as i64
}

#[inline]
pub fn scale_coord_from_clipper(x: i64, scale: f64) -> f64 {
    (x as f64) / scale
}

pub fn scale_point_to_clipper(pt: [f64; 2], scale: f64) -> Point {
    [
        scale_coord_to_clipper(pt[0], scale),
        scale_coord_to_clipper(pt[1], scale),
    ]
}

pub fn scale_point_from_clipper(pt: Point, scale: f64) -> [f64; 2] {
    [
        scale_coord_from_clipper(pt[0], scale),
        scale_coord_from_clipper(pt[1], scale),
    ]
}

pub fn scale_to_clipper(path: &[[f64; 2]], scale: f64) -> Path {
    path.iter()
        .map(|&pt| scale_point_to_clipper(pt, scale))
        .collect()
}

pub fn scale_from_clipper(path: &[Point], scale: f64) -> Vec<[f64; 2]> {
    path.iter()
        .map(|&pt| scale_point_from_clipper(pt, scale))
        .collect()
}

pub fn scale_paths_to_clipper(paths: &[Vec<[f64; 2]>], scale: f64) -> Paths {
    paths.iter().map(|p| scale_to_clipper(p, scale)).collect()
}

pub fn scale_paths_from_clipper(paths: &[Path], scale: f64) -> Vec<Vec<[f64; 2]>> {
    paths.iter().map(|p| scale_from_clipper(p, scale)).collect()
}

// ---------------------------------------------------------------------------
// Unit tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn rect_ccw(x0: i64, y0: i64, x1: i64, y1: i64) -> Path {
        vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]]
    }

    fn rect_cw(x0: i64, y0: i64, x1: i64, y1: i64) -> Path {
        vec![[x0, y0], [x0, y1], [x1, y1], [x1, y0]]
    }

    fn total_signed_area(paths: &[Path]) -> f64 {
        paths.iter().map(|p| Area(p)).sum()
    }

    #[test]
    fn area_and_orientation_conventions() {
        let ccw = rect_ccw(0, 0, 100, 50);
        let cw = rect_cw(0, 0, 100, 50);
        assert!((Area(&ccw) - 5000.0).abs() < 1e-6);
        assert!((Area(&cw) + 5000.0).abs() < 1e-6);
        assert!(Orientation(&ccw));
        assert!(!Orientation(&cw));
        assert_eq!(Area(&[]), 0.0);
        assert_eq!(Area(&[[0, 0], [10, 0]]), 0.0);
    }

    #[test]
    fn point_in_polygon_inside_outside_boundary() {
        let sq = rect_ccw(0, 0, 100, 100);
        assert_eq!(PointInPolygon([50, 50], &sq), 1);
        assert_eq!(PointInPolygon([150, 50], &sq), 0);
        assert_eq!(PointInPolygon([-1, 50], &sq), 0);
        assert_eq!(PointInPolygon([0, 0], &sq), -1);
        assert_eq!(PointInPolygon([50, 0], &sq), -1);
        assert_eq!(PointInPolygon([100, 50], &sq), -1);
        assert_eq!(PointInPolygon([50, 100], &sq), -1);
        assert_eq!(PointInPolygon([0, 50], &sq), -1);
        assert_eq!(PointInPolygon([0, 0], &[]), 0);
    }

    #[test]
    fn boolean_union_intersection_difference_xor() {
        let a = rect_ccw(0, 0, 100, 100); // area 10_000
        let b = rect_ccw(50, 0, 150, 100); // area 10_000, overlap 5_000

        let mut pc = Pyclipper::new();
        assert!(pc.AddPath(&a, PT_SUBJECT, true).unwrap());
        assert!(pc.AddPath(&b, PT_CLIP, true).unwrap());

        let u = pc.Execute(CT_UNION, PFT_NONZERO, PFT_NONZERO).unwrap();
        assert!((total_signed_area(&u) - 15_000.0).abs() < 1e-6);
        assert!(Orientation(&u[0]));

        let i = pc
            .Execute(CT_INTERSECTION, PFT_NONZERO, PFT_NONZERO)
            .unwrap();
        assert!((total_signed_area(&i) - 5_000.0).abs() < 1e-6);

        let d = pc.Execute(CT_DIFFERENCE, PFT_NONZERO, PFT_NONZERO).unwrap();
        assert!((total_signed_area(&d) - 5_000.0).abs() < 1e-6);

        let x = pc.Execute(CT_XOR, PFT_NONZERO, PFT_NONZERO).unwrap();
        assert!((total_signed_area(&x) - 10_000.0).abs() < 1e-6);
    }

    #[test]
    fn boolean_different_subj_and_clip_fill_rules() {
        // Two overlapping identical squares as subject: EvenOdd -> empty; NonZero -> 10_000.
        let sq = rect_ccw(0, 0, 100, 100);
        let clip = rect_ccw(50, 0, 150, 100);
        let mut pc = Pyclipper::new();
        pc.AddPaths(&[sq.clone(), sq], PT_SUBJECT, true).unwrap();
        pc.AddPath(&clip, PT_CLIP, true).unwrap();

        let res = pc
            .Execute(CT_INTERSECTION, PFT_EVENODD, PFT_NONZERO)
            .unwrap();
        assert!(res.is_empty());

        let res_nz = pc
            .Execute(CT_INTERSECTION, PFT_NONZERO, PFT_EVENODD)
            .unwrap();
        assert!((total_signed_area(&res_nz) - 5_000.0).abs() < 1e-6);
    }

    #[test]
    fn hole_winding_and_polytree_hierarchy() {
        let outer = rect_ccw(0, 0, 100, 100);
        let hole = rect_ccw(20, 20, 80, 80);
        let island = rect_ccw(40, 40, 60, 60);

        let mut pc = Pyclipper::new();
        pc.AddPath(&outer, PT_SUBJECT, true).unwrap();
        pc.AddPath(&hole, PT_CLIP, true).unwrap();
        let ring = pc.Execute2(CT_DIFFERENCE, PFT_NONZERO, PFT_NONZERO).unwrap();

        assert_eq!(ring.Childs.len(), 1);
        let out_node = &ring.Childs[0];
        assert!(!out_node.IsHole);
        assert!(!out_node.IsOpen);
        assert!(Orientation(&out_node.Contour));
        assert!((Area(&out_node.Contour) - 10_000.0).abs() < 1e-6);

        assert_eq!(out_node.Childs.len(), 1);
        let hole_node = &out_node.Childs[0];
        assert!(hole_node.IsHole);
        assert!(!Orientation(&hole_node.Contour));
        assert!((Area(&hole_node.Contour) + 3_600.0).abs() < 1e-6);

        // Add island inside hole via union.
        let mut pc2 = Pyclipper::new();
        pc2.AddPaths(&ClosedPathsFromPolyTree(&ring), PT_SUBJECT, true)
            .unwrap();
        pc2.AddPath(&island, PT_CLIP, true).unwrap();
        let with_island = pc2.Execute2(CT_UNION, PFT_NONZERO, PFT_NONZERO).unwrap();
        let island_node = &with_island.Childs[0].Childs[0].Childs[0];
        assert!(!island_node.IsHole);
        assert!(Orientation(&island_node.Contour));
        assert!((Area(&island_node.Contour) - 400.0).abs() < 1e-6);
    }

    #[test]
    fn open_path_clipping_via_execute2() {
        let clip_box = rect_ccw(0, 0, 100, 100);
        let seg = vec![[-50, 50], [150, 50]];

        let mut pc = Pyclipper::new();
        assert!(pc.AddPath(&seg, PT_CLIP, false).is_err());
        assert!(pc.AddPath(&clip_box, PT_CLIP, true).unwrap());
        assert!(pc.AddPath(&seg, PT_SUBJECT, false).unwrap());

        // Execute (non-PolyTree) rejects open paths just like Clipper 1.
        assert!(pc
            .Execute(CT_INTERSECTION, PFT_NONZERO, PFT_NONZERO)
            .is_err());

        let tree = pc
            .Execute2(CT_INTERSECTION, PFT_NONZERO, PFT_NONZERO)
            .unwrap();
        let open = OpenPathsFromPolyTree(&tree);
        assert_eq!(open.len(), 1);
        assert!(ClosedPathsFromPolyTree(&tree).is_empty());
        let p = &open[0];
        let min_x = p.iter().map(|v| v[0]).min().unwrap();
        let max_x = p.iter().map(|v| v[0]).max().unwrap();
        assert_eq!(min_x, 0);
        assert_eq!(max_x, 100);
    }

    #[test]
    fn offset_closed_polygon_joins_and_hole_winding() {
        let sq = rect_ccw(0, 0, 1000, 1000);

        // Miter inflate: 1000x1000 + 100 -> 1200x1200 = 1_440_000
        let mut off_m = PyclipperOffset::new(2.0, 0.25);
        off_m.AddPath(&sq, JT_MITER, ET_CLOSEDPOLYGON).unwrap();
        let res_m = off_m.Execute(100.0).unwrap();
        assert_eq!(res_m.len(), 1);
        assert!(Orientation(&res_m[0]));
        assert!((Area(&res_m[0]) - 1_440_000.0).abs() < 10.0);

        // Shrink: 1000x1000 - 100 -> 800x800 = 640_000
        let res_shrink = off_m.Execute(-100.0).unwrap();
        assert_eq!(res_shrink.len(), 1);
        assert!(Orientation(&res_shrink[0]));
        assert!((Area(&res_shrink[0]) - 640_000.0).abs() < 10.0);

        // Round inflate: 1000*1000 + 4*1000*100 + pi*100^2 ~= 1_431_415.9
        let mut off_r = PyclipperOffset::new(2.0, 0.5);
        off_r.AddPath(&sq, JT_ROUND, ET_CLOSEDPOLYGON).unwrap();
        let res_r = off_r.Execute(100.0).unwrap();
        assert_eq!(res_r.len(), 1);
        assert!(Orientation(&res_r[0]));
        let expected_round = 1_000_000.0 + 400_000.0 + std::f64::consts::PI * 10_000.0;
        assert!((Area(&res_r[0]) - expected_round).abs() < 2_000.0);

        // Square join inflate: strictly between round and miter on a square (actually bevels 45deg corners)
        let mut off_s = PyclipperOffset::new(2.0, 0.25);
        off_s.AddPath(&sq, JT_SQUARE, ET_CLOSEDPOLYGON).unwrap();
        let res_s = off_s.Execute(100.0).unwrap();
        assert_eq!(res_s.len(), 1);
        assert!(Orientation(&res_s[0]));
        assert!(Area(&res_s[0]) > 1_400_000.0 && Area(&res_s[0]) < 1_440_000.0);

        // CW input square must still produce positive (CCW) inflated output (Clipper 1 FixOrientations).
        let sq_cw = rect_cw(0, 0, 1000, 1000);
        let mut off_cw = PyclipperOffset::new(2.0, 0.25);
        off_cw.AddPath(&sq_cw, JT_MITER, ET_CLOSEDPOLYGON).unwrap();
        let res_cw = off_cw.Execute(100.0).unwrap();
        assert_eq!(res_cw.len(), 1);
        assert!(Orientation(&res_cw[0]));
        assert!((Area(&res_cw[0]) - 1_440_000.0).abs() < 10.0);

        // Outer (CCW) + hole (CW) added via separate AddPath calls: inflate expands outer & shrinks hole.
        let hole_cw = rect_cw(300, 300, 700, 700); // 400x400 hole
        let mut off_hole = PyclipperOffset::new(2.0, 0.25);
        off_hole.AddPath(&sq, JT_MITER, ET_CLOSEDPOLYGON).unwrap();
        off_hole
            .AddPath(&hole_cw, JT_MITER, ET_CLOSEDPOLYGON)
            .unwrap();
        let tree = off_hole.Execute2(50.0).unwrap();
        assert_eq!(tree.Childs.len(), 1);
        let outer_node = &tree.Childs[0];
        assert!((Area(&outer_node.Contour) - 1_210_000.0).abs() < 10.0); // 1100x1100
        assert_eq!(outer_node.Childs.len(), 1);
        let hole_node = &outer_node.Childs[0];
        assert!(hole_node.IsHole);
        assert!((Area(&hole_node.Contour) + 90_000.0).abs() < 10.0); // 300x300 hole
    }

    #[test]
    fn offset_open_paths_butt_square_round_and_closed_line() {
        let line = vec![[0, 0], [1000, 0]];

        // Butt: width 1000, height 200 -> 200_000
        let mut off_butt = PyclipperOffset::default();
        off_butt.AddPath(&line, JT_MITER, ET_OPENBUTT).unwrap();
        let res_butt = off_butt.Execute(100.0).unwrap();
        assert_eq!(res_butt.len(), 1);
        assert!((Area(&res_butt[0]) - 200_000.0).abs() < 100.0);

        // Square: width 1200, height 200 -> 240_000
        let mut off_sq = PyclipperOffset::default();
        off_sq.AddPath(&line, JT_MITER, ET_OPENSQUARE).unwrap();
        let res_sq = off_sq.Execute(100.0).unwrap();
        assert_eq!(res_sq.len(), 1);
        assert!((Area(&res_sq[0]) - 240_000.0).abs() < 100.0);

        // Round: 200_000 + pi * 100^2 ~= 231_415.9
        let mut off_rnd = PyclipperOffset::new(2.0, 0.5);
        off_rnd.AddPath(&line, JT_ROUND, ET_OPENROUND).unwrap();
        let res_rnd = off_rnd.Execute(100.0).unwrap();
        assert_eq!(res_rnd.len(), 1);
        let expected = 200_000.0 + std::f64::consts::PI * 10_000.0;
        assert!((Area(&res_rnd[0]) - expected).abs() < 2_000.0);

        // Negative delta on open path returns empty (matching Clipper 1).
        assert!(off_butt.Execute(-50.0).unwrap().is_empty());

        // ClosedLine: hollow square frame of width 20 around 1000x1000 perimeter.
        let sq = rect_ccw(0, 0, 1000, 1000);
        let mut off_cl = PyclipperOffset::default();
        off_cl.AddPath(&sq, JT_MITER, ET_CLOSEDLINE).unwrap();
        let res_cl = off_cl.Execute(10.0).unwrap();
        // Outer 1020^2 - Inner 980^2 = 1_040_400 - 960_400 = 80_000
        assert!((total_signed_area(&res_cl) - 80_000.0).abs() < 50.0);
    }

    #[test]
    fn clean_and_simplify_polygon() {
        let noisy = vec![
            [0, 0],
            [500, 0], // collinear
            [501, 0], // close duplicate on edge
            [1000, 0],
            [1000, 1000],
            [0, 1000],
        ];
        let cleaned = CleanPolygon(&noisy, 2.0).unwrap();
        assert_eq!(cleaned.len(), 4);
        assert!((Area(&cleaned) - 1_000_000.0).abs() < 1e-6);

        // Bowtie self-intersecting polygon -> SimplifyPolygon splits into 2 non-overlapping triangles.
        let bowtie = vec![[0, 0], [100, 100], [100, 0], [0, 100]];
        let simplified = SimplifyPolygon(&bowtie, PFT_EVENODD).unwrap();
        assert_eq!(simplified.len(), 2);
        let area_sum: f64 = simplified.iter().map(|p| Area(p).abs()).sum();
        assert!((area_sum - 5_000.0).abs() < 1e-6);
    }

    #[test]
    fn degenerate_and_large_i64_coordinates() {
        // Empty / 1-pt / 2-pt / collinear closed paths return Ok(false) and empty solution.
        let mut pc = Pyclipper::new();
        assert!(!pc.AddPath(&[], PT_SUBJECT, true).unwrap());
        assert!(!pc.AddPath(&[[0, 0], [10, 0]], PT_SUBJECT, true).unwrap());
        assert!(!pc
            .AddPath(&[[0, 0], [5, 0], [10, 0]], PT_SUBJECT, true)
            .unwrap());
        assert!(pc
            .Execute(CT_UNION, PFT_NONZERO, PFT_NONZERO)
            .unwrap()
            .is_empty());

        // Large i64 coordinates (10^14 scale, like nm/um coordinates in D2O engines).
        let s: i64 = 100_000_000_000_000; // 1e14
        let big_a = rect_ccw(0, 0, 2 * s, 2 * s);
        let big_b = rect_ccw(s, 0, 3 * s, 2 * s);
        let mut pc_big = Pyclipper::new();
        pc_big.AddPath(&big_a, PT_SUBJECT, true).unwrap();
        pc_big.AddPath(&big_b, PT_CLIP, true).unwrap();
        let inter = pc_big
            .Execute(CT_INTERSECTION, PFT_NONZERO, PFT_NONZERO)
            .unwrap();
        assert_eq!(inter.len(), 1);
        let expected_area = (s as f64) * (2.0 * s as f64);
        assert!(((Area(&inter[0]) - expected_area) / expected_area).abs() < 1e-12);
        assert_eq!(PointInPolygon([s + s / 2, s], &inter[0]), 1);
        assert_eq!(PointInPolygon([s, s], &inter[0]), -1);

        // Out-of-range coordinate produces ClipperException instead of panicking.
        let mut pc_oob = Pyclipper::new();
        assert!(pc_oob
            .AddPath(&[[i64::MAX, 0], [0, 0], [0, 10]], PT_SUBJECT, true)
            .is_err());
    }

    #[test]
    fn preserve_collinear_and_reverse_solution() {
        let poly = vec![[0, 0], [50, 0], [100, 0], [100, 100], [0, 100]];
        let mut pc = Pyclipper::new();
        pc.PreserveCollinear(true);
        pc.AddPath(&poly, PT_SUBJECT, true).unwrap();
        let res = pc.Execute(CT_UNION, PFT_NONZERO, PFT_NONZERO).unwrap();
        assert_eq!(res.len(), 1);
        assert_eq!(res[0].len(), 5);

        let mut pc_rev = Pyclipper::new();
        pc_rev.ReverseSolution(true);
        pc_rev.AddPath(&rect_ccw(0, 0, 100, 100), PT_SUBJECT, true).unwrap();
        let res_rev = pc_rev.Execute(CT_UNION, PFT_NONZERO, PFT_NONZERO).unwrap();
        assert_eq!(res_rev.len(), 1);
        assert!(!Orientation(&res_rev[0]));
    }
}
