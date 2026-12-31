//! Pure-Rust 2D computational geometry engine implementing the Shapely 2 API.
//!
//! Replaces the legacy dynamic GEOS C library bridge with pure-Rust `geo`, `i_overlay`,
//! `rstar`, `polylabel`, `clipper2-rust`, and `cavalier_contours`. Zero C/C++ shared
//! libraries or runtime environment variables are required.

mod metrics;
mod ops;

use geo::{
    BoundingRect, Contains, Coord as GeoCoord, Geometry as GeoGeom, HasDimensions, Intersects,
    LineString, MultiLineString, MultiPoint, MultiPolygon, Point, Polygon, Relate,
};
use sc_py::{ScError, ScResult};

pub use metrics::{Prepared, StrTree};

pub type Coord = (f64, f64);

/// Shapely `BufferCapStyle`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cap {
    Round = 1,
    Flat = 2,
    Square = 3,
}

/// Shapely `BufferJoinStyle`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Join {
    Round = 1,
    Mitre = 2,
    Bevel = 3,
}

/// Legacy environment variable constant retained for call-site compatibility.
pub const GEOS_LIBRARY_ENV: &str = "D2O_GEOS_LIBRARY";

/// Compatibility no-op: pure-Rust geometry needs no external GEOS library.
pub fn set_library_from_env() -> Result<Option<String>, String> {
    Ok(None)
}

/// Compatibility no-op: pure-Rust geometry needs no external GEOS library.
pub fn set_library(_path: &str) -> Result<(), String> {
    Ok(())
}

/// Always `true`: the pure-Rust geometry engine is built in.
pub fn available() -> bool {
    true
}

/// One owned 2D geometry (Point, LineString, LinearRing, Polygon, Multi*, GeometryCollection).
#[derive(Clone)]
pub struct Geometry {
    pub(crate) inner: GeoGeom<f64>,
    pub(crate) is_ring: bool,
    /// True when polygonal contents are already OGC-valid, non-overlapping, and oriented
    /// (e.g. output of `wrap_multipolygon` or validated constructors), avoiding redundant
    /// `is_valid()` + `unary_union` repair passes before every boolean operation.
    pub(crate) validated: bool,
}

impl std::fmt::Debug for Geometry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Geometry({})", self.geom_type())
    }
}

fn closed(points: &[Coord]) -> Vec<GeoCoord<f64>> {
    let mut out: Vec<GeoCoord<f64>> = points.iter().map(|&(x, y)| GeoCoord { x, y }).collect();
    if out.first() != out.last() {
        if let Some(first) = out.first().copied() {
            out.push(first);
        }
    }
    out
}

impl Geometry {
    pub(crate) fn from_geo(inner: GeoGeom<f64>) -> Self {
        Self { inner, is_ring: false, validated: false }
    }

    pub(crate) fn from_geo_validated(inner: GeoGeom<f64>) -> Self {
        Self { inner, is_ring: false, validated: true }
    }

    pub(crate) fn empty_polygon_raw() -> Self {
        Self::from_geo_validated(GeoGeom::Polygon(Polygon::new(LineString::new(vec![]), vec![])))
    }

    pub(crate) fn is_empty_raw(&self) -> bool {
        match &self.inner {
            GeoGeom::Point(p) => !p.x().is_finite() || !p.y().is_finite(),
            GeoGeom::Polygon(p) => p.exterior().0.is_empty(),
            other => other.is_empty(),
        }
    }

    /// `Polygon(shell, holes)`.
    pub fn polygon(shell: &[Coord], holes: &[Vec<Coord>]) -> ScResult<Geometry> {
        if shell.is_empty() {
            return Geometry::empty_polygon();
        }
        let ext = closed(shell);
        if ext.len() < 4 {
            return Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: "LinearRing requires at least 4 coordinates".into(),
            });
        }
        let mut ints = Vec::with_capacity(holes.len());
        for h in holes {
            if h.is_empty() {
                continue;
            }
            let ring = closed(h);
            if ring.len() < 4 {
                return Err(ScError::Custom {
                    kind: "GEOSException".into(),
                    message: "Interior LinearRing requires at least 4 coordinates".into(),
                });
            }
            ints.push(LineString::new(ring));
        }
        Ok(Geometry::from_geo(GeoGeom::Polygon(Polygon::new(
            LineString::new(ext),
            ints,
        ))))
    }

    /// `Polygon()`.
    pub fn empty_polygon() -> ScResult<Geometry> {
        Ok(Geometry::empty_polygon_raw())
    }

    /// `MultiPolygon([p1, p2, ...])`.
    pub fn multi_polygon(polygons: Vec<Geometry>) -> ScResult<Geometry> {
        let mut out = Vec::with_capacity(polygons.len());
        for g in polygons {
            match g.inner {
                GeoGeom::Polygon(p) if !p.exterior().0.is_empty() => out.push(p),
                GeoGeom::MultiPolygon(mp) => out.extend(mp.0.into_iter().filter(|p| !p.exterior().0.is_empty())),
                _ => {}
            }
        }
        Ok(Geometry::from_geo(GeoGeom::MultiPolygon(MultiPolygon(out))))
    }

    /// `GeometryCollection([...])`.
    pub fn geometry_collection(parts: Vec<Geometry>) -> ScResult<Geometry> {
        let items: Vec<GeoGeom<f64>> = parts.into_iter().map(|g| g.inner).collect();
        Ok(Geometry::from_geo(GeoGeom::GeometryCollection(
            geo::GeometryCollection(items),
        )))
    }

    /// `LineString(coords)`.
    pub fn line_string(coords: &[Coord]) -> ScResult<Geometry> {
        let pts: Vec<GeoCoord<f64>> = coords.iter().map(|&(x, y)| GeoCoord { x, y }).collect();
        Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(pts))))
    }

    /// `LinearRing(coords)`.
    pub fn linear_ring(coords: &[Coord]) -> ScResult<Geometry> {
        if coords.is_empty() {
            let mut g = Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![])));
            g.is_ring = true;
            return Ok(g);
        }
        let ring = closed(coords);
        if ring.len() < 4 {
            return Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: "LinearRing requires at least 4 coordinates".into(),
            });
        }
        let mut g = Geometry::from_geo(GeoGeom::LineString(LineString::new(ring)));
        g.is_ring = true;
        Ok(g)
    }

    /// `Point(x, y)`.
    pub fn point(x: f64, y: f64) -> ScResult<Geometry> {
        Ok(Geometry::from_geo(GeoGeom::Point(Point::new(x, y))))
    }

    /// `MultiPoint(points)`.
    pub fn multi_point(points: &[Coord]) -> ScResult<Geometry> {
        let pts = points.iter().map(|&(x, y)| Point::new(x, y)).collect();
        Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(pts))))
    }

    /// `MultiLineString(lines)`.
    pub fn multi_line_string(lines: &[Vec<Coord>]) -> ScResult<Geometry> {
        let ls = lines
            .iter()
            .map(|l| LineString::new(l.iter().map(|&(x, y)| GeoCoord { x, y }).collect()))
            .collect();
        Ok(Geometry::from_geo(GeoGeom::MultiLineString(MultiLineString(ls))))
    }

    /// `g.geom_type`.
    pub fn geom_type(&self) -> &'static str {
        match &self.inner {
            GeoGeom::Point(_) => "Point",
            GeoGeom::LineString(_) => {
                if self.is_ring {
                    "LinearRing"
                } else {
                    "LineString"
                }
            }
            GeoGeom::Polygon(_) => "Polygon",
            GeoGeom::MultiPoint(_) => "MultiPoint",
            GeoGeom::MultiLineString(_) => "MultiLineString",
            GeoGeom::MultiPolygon(_) => "MultiPolygon",
            GeoGeom::GeometryCollection(_) => "GeometryCollection",
            _ => "Unknown",
        }
    }

    /// `g.is_empty`.
    pub fn is_empty(&self) -> ScResult<bool> {
        Ok(self.is_empty_raw())
    }

    /// `g.is_valid`.
    pub fn is_valid(&self) -> ScResult<bool> {
        Ok(metrics::is_valid(self))
    }

    /// `g.is_simple`.
    pub fn is_simple(&self) -> ScResult<bool> {
        Ok(metrics::is_simple(self))
    }

    /// `g.area`.
    pub fn area(&self) -> ScResult<f64> {
        Ok(metrics::area(self))
    }

    /// `g.length`.
    pub fn length(&self) -> ScResult<f64> {
        Ok(metrics::length(self))
    }

    /// `g.bounds`: `(minx, miny, maxx, maxy)`; `(nan, nan, nan, nan)` when empty.
    pub fn bounds(&self) -> ScResult<(f64, f64, f64, f64)> {
        if self.is_empty_raw() {
            return Ok((f64::NAN, f64::NAN, f64::NAN, f64::NAN));
        }
        Ok(metrics::bounds_opt(&self.inner).unwrap_or((f64::NAN, f64::NAN, f64::NAN, f64::NAN)))
    }

    /// `a.distance(b)`.
    pub fn distance(&self, other: &Geometry) -> ScResult<f64> {
        metrics::distance(self, other)
    }

    /// `a.hausdorff_distance(b)`.
    pub fn hausdorff_distance(&self, other: &Geometry) -> ScResult<f64> {
        metrics::hausdorff_distance(self, other)
    }

    /// `a.union(b)`.
    pub fn union(&self, other: &Geometry) -> ScResult<Geometry> {
        ops::union(self, other)
    }

    /// `a.intersection(b)`.
    pub fn intersection(&self, other: &Geometry) -> ScResult<Geometry> {
        ops::intersection(self, other)
    }

    /// `a.difference(b)`.
    pub fn difference(&self, other: &Geometry) -> ScResult<Geometry> {
        ops::difference(self, other)
    }

    /// `a.symmetric_difference(b)`.
    pub fn symmetric_difference(&self, other: &Geometry) -> ScResult<Geometry> {
        ops::symmetric_difference(self, other)
    }

    /// `a.intersects(b)`.
    pub fn intersects(&self, other: &Geometry) -> ScResult<bool> {
        if self.is_empty_raw() || other.is_empty_raw() {
            return Ok(false);
        }
        if let (Some(a), Some(b)) = (metrics::aabb_of(&self.inner), metrics::aabb_of(&other.inner)) {
            if metrics::aabb_distance(&a, &b) > 0.0 {
                return Ok(false);
            }
        }
        match (&self.inner, &other.inner) {
            (GeoGeom::Polygon(poly), GeoGeom::Point(pt))
            | (GeoGeom::Point(pt), GeoGeom::Polygon(poly)) => return Ok(poly.intersects(pt)),
            (GeoGeom::MultiPolygon(mp), GeoGeom::Point(pt))
            | (GeoGeom::Point(pt), GeoGeom::MultiPolygon(mp)) => return Ok(mp.intersects(pt)),
            _ => {}
        }
        Ok(self.inner.relate(&other.inner).is_intersects())
    }

    /// `a.contains(b)`.
    pub fn contains(&self, other: &Geometry) -> ScResult<bool> {
        if self.is_empty_raw() || other.is_empty_raw() {
            return Ok(false);
        }
        if let (Some(a), Some(b)) = (metrics::aabb_of(&self.inner), metrics::aabb_of(&other.inner)) {
            if metrics::aabb_distance(&a, &b) > 0.0 {
                return Ok(false);
            }
        }
        match (&self.inner, &other.inner) {
            (GeoGeom::Polygon(poly), GeoGeom::Point(pt)) => return Ok(poly.contains(pt)),
            (GeoGeom::MultiPolygon(mp), GeoGeom::Point(pt)) => return Ok(mp.contains(pt)),
            _ => {}
        }
        Ok(self.inner.relate(&other.inner).is_contains() && !line_leaves(&self.inner, &other.inner))
    }

    /// Vectorized `shapely.contains_xy(self, xs, ys)` using direct per-polygon AABB pre-filtering
    /// and O(V) winding-number checks (instead of building a full DE-9IM topology graph per point).
    pub fn contains_xy(&self, xs: &[f64], ys: &[f64]) -> ScResult<Vec<bool>> {
        let n = xs.len().min(ys.len());
        if n == 0 || self.is_empty_raw() {
            return Ok(vec![false; n]);
        }
        match &self.inner {
            GeoGeom::Polygon(poly) => {
                let Some(rect) = poly.bounding_rect() else {
                    return Ok(vec![false; n]);
                };
                let (minx, miny) = (rect.min().x, rect.min().y);
                let (maxx, maxy) = (rect.max().x, rect.max().y);
                Ok((0..n)
                    .map(|i| {
                        let (x, y) = (xs[i], ys[i]);
                        x > minx
                            && x < maxx
                            && y > miny
                            && y < maxy
                            && poly.contains(&Point::new(x, y))
                    })
                    .collect())
            }
            GeoGeom::MultiPolygon(mp) => {
                let indexed: Vec<((f64, f64, f64, f64), &Polygon<f64>)> = mp
                    .0
                    .iter()
                    .filter_map(|p| {
                        p.bounding_rect()
                            .map(|r| ((r.min().x, r.min().y, r.max().x, r.max().y), p))
                    })
                    .collect();
                if indexed.is_empty() {
                    return Ok(vec![false; n]);
                }
                let mut g_minx = f64::INFINITY;
                let mut g_miny = f64::INFINITY;
                let mut g_maxx = f64::NEG_INFINITY;
                let mut g_maxy = f64::NEG_INFINITY;
                for &((x0, y0, x1, y1), _) in &indexed {
                    if x0 < g_minx { g_minx = x0; }
                    if y0 < g_miny { g_miny = y0; }
                    if x1 > g_maxx { g_maxx = x1; }
                    if y1 > g_maxy { g_maxy = y1; }
                }
                Ok((0..n)
                    .map(|i| {
                        let (x, y) = (xs[i], ys[i]);
                        if !(x > g_minx && x < g_maxx && y > g_miny && y < g_maxy) {
                            return false;
                        }
                        let pt = Point::new(x, y);
                        indexed.iter().any(|&((x0, y0, x1, y1), p)| {
                            x > x0 && x < x1 && y > y0 && y < y1 && p.contains(&pt)
                        })
                    })
                    .collect())
            }
            _ => (0..n)
                .map(|i| self.contains(&Geometry::point(xs[i], ys[i])?))
                .collect(),
        }
    }

    /// `a.within(b)`.
    pub fn within(&self, other: &Geometry) -> ScResult<bool> {
        if self.is_empty_raw() || other.is_empty_raw() {
            return Ok(false);
        }
        if let (Some(a), Some(b)) = (metrics::aabb_of(&self.inner), metrics::aabb_of(&other.inner)) {
            if metrics::aabb_distance(&a, &b) > 0.0 {
                return Ok(false);
            }
        }
        match (&self.inner, &other.inner) {
            (GeoGeom::Point(pt), GeoGeom::Polygon(poly)) => return Ok(poly.contains(pt)),
            (GeoGeom::Point(pt), GeoGeom::MultiPolygon(mp)) => return Ok(mp.contains(pt)),
            _ => {}
        }
        Ok(self.inner.relate(&other.inner).is_within() && !line_leaves(&other.inner, &self.inner))
    }

    /// `a.covers(b)`.
    pub fn covers(&self, other: &Geometry) -> ScResult<bool> {
        if self.is_empty_raw() || other.is_empty_raw() {
            return Ok(false);
        }
        if let (Some(a), Some(b)) = (metrics::aabb_of(&self.inner), metrics::aabb_of(&other.inner)) {
            if metrics::aabb_distance(&a, &b) > 0.0 {
                return Ok(false);
            }
        }
        match (&self.inner, &other.inner) {
            (GeoGeom::Polygon(poly), GeoGeom::Point(pt)) => return Ok(poly.intersects(pt)),
            (GeoGeom::MultiPolygon(mp), GeoGeom::Point(pt)) => return Ok(mp.intersects(pt)),
            _ => {}
        }
        Ok(self.inner.relate(&other.inner).is_covers() && !line_leaves(&self.inner, &other.inner))
    }

    /// `a.touches(b)`.
    pub fn touches(&self, other: &Geometry) -> ScResult<bool> {
        if self.is_empty_raw() || other.is_empty_raw() {
            return Ok(false);
        }
        Ok(self.inner.relate(&other.inner).is_touches())
    }

    /// `a.equals(b)` (topological equality).
    pub fn equals(&self, other: &Geometry) -> ScResult<bool> {
        if self.is_empty_raw() && other.is_empty_raw() {
            return Ok(true);
        }
        if self.is_empty_raw() || other.is_empty_raw() {
            return Ok(false);
        }
        Ok(self.inner.relate(&other.inner).is_equal_topo())
    }

    /// `a.equals_exact(b, tolerance)`.
    pub fn equals_exact(&self, other: &Geometry, tolerance: f64) -> ScResult<bool> {
        Ok(metrics::equals_exact(self, other, tolerance))
    }

    /// `shapely.dwithin(a, b, distance)`.
    pub fn dwithin(&self, other: &Geometry, distance: f64) -> ScResult<bool> {
        metrics::dwithin(self, other, distance)
    }

    /// `g.buffer(distance, quad_segs, cap, join, mitre_limit)`.
    pub fn buffer(&self, distance: f64, quad_segs: i32, cap: Cap, join: Join, mitre_limit: f64) -> ScResult<Geometry> {
        ops::buffer(self, distance, quad_segs, cap, join, mitre_limit)
    }

    /// `g.simplify(tolerance, preserve_topology)`.
    pub fn simplify(&self, tolerance: f64, preserve_topology: bool) -> ScResult<Geometry> {
        metrics::simplify(self, tolerance, preserve_topology)
    }

    /// `g.envelope`.
    pub fn envelope(&self) -> ScResult<Geometry> {
        metrics::envelope(self)
    }

    /// `g.convex_hull`.
    pub fn convex_hull(&self) -> ScResult<Geometry> {
        metrics::convex_hull(self)
    }

    /// `shapely.line_merge(g, directed)`.
    pub fn line_merge(&self, directed: bool) -> ScResult<Geometry> {
        ops::line_merge(self, directed)
    }

    /// `g.minimum_rotated_rectangle`.
    pub fn minimum_rotated_rectangle(&self) -> ScResult<Geometry> {
        metrics::minimum_rotated_rectangle(self)
    }

    /// `shapely.maximum_inscribed_circle(g, tolerance)`.
    pub fn maximum_inscribed_circle(&self, tolerance: f64) -> ScResult<Geometry> {
        metrics::maximum_inscribed_circle(self, tolerance)
    }

    /// `g.offset_curve(distance, quad_segs, join, mitre_limit)`.
    pub fn offset_curve(&self, distance: f64, quad_segs: i32, join: Join, mitre_limit: f64) -> ScResult<Geometry> {
        ops::offset_curve(self, distance, quad_segs, join, mitre_limit)
    }

    /// `g.centroid`.
    pub fn centroid(&self) -> ScResult<Geometry> {
        metrics::centroid(self)
    }

    /// `g.representative_point()`.
    pub fn representative_point(&self) -> ScResult<Geometry> {
        metrics::representative_point(self)
    }

    /// `shapely.make_valid(g)`.
    pub fn make_valid(&self) -> ScResult<Geometry> {
        ops::make_valid(self)
    }

    /// `g.boundary`.
    pub fn boundary(&self) -> ScResult<Geometry> {
        metrics::boundary(self)
    }

    /// `shapely.normalize(g)`.
    pub fn normalize(&self) -> ScResult<Geometry> {
        metrics::normalize(self)
    }

    /// `shapely.ops.orient(g, sign)`.
    pub fn orient(&self, sign: f64) -> ScResult<Geometry> {
        metrics::orient(self, sign)
    }

    /// `line.interpolate(distance, normalized)`.
    pub fn interpolate(&self, distance: f64, normalized: bool) -> ScResult<Geometry> {
        metrics::interpolate(self, distance, normalized)
    }

    /// `line.project(point, normalized)`.
    pub fn project(&self, other: &Geometry, normalized: bool) -> ScResult<f64> {
        metrics::project(self, other, normalized)
    }

    /// `point.x`.
    pub fn x(&self) -> ScResult<f64> {
        match &self.inner {
            GeoGeom::Point(p) => Ok(p.x()),
            _ => Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: format!("{} has no x coordinate", self.geom_type()),
            }),
        }
    }

    /// `point.y`.
    pub fn y(&self) -> ScResult<f64> {
        match &self.inner {
            GeoGeom::Point(p) => Ok(p.y()),
            _ => Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: format!("{} has no y coordinate", self.geom_type()),
            }),
        }
    }

    /// `g.geoms`.
    pub fn geoms(&self) -> ScResult<Vec<Geometry>> {
        if self.is_empty_raw() {
            return Ok(vec![]);
        }
        Ok(match &self.inner {
            GeoGeom::MultiPoint(mp) => mp.0.iter().map(|p| Geometry::from_geo(GeoGeom::Point(*p))).collect(),
            GeoGeom::MultiLineString(mls) => mls.0.iter().map(|l| Geometry::from_geo(GeoGeom::LineString(l.clone()))).collect(),
            GeoGeom::MultiPolygon(mp) => mp.0.iter().map(|p| Geometry::from_geo(GeoGeom::Polygon(p.clone()))).collect(),
            GeoGeom::GeometryCollection(gc) => gc.0.iter().map(|g| Geometry::from_geo(g.clone())).collect(),
            _ => vec![self.clone()],
        })
    }

    /// `list(g.coords)` of a point, line, or ring.
    pub fn coords(&self) -> ScResult<Vec<Coord>> {
        if self.is_empty_raw() {
            return Ok(Vec::new());
        }
        match &self.inner {
            GeoGeom::Point(p) => Ok(vec![(p.x(), p.y())]),
            GeoGeom::LineString(ls) => Ok(ls.0.iter().map(|c| (c.x, c.y)).collect()),
            _ => Err(ScError::NotImplementedError(format!("{} has no coords", self.geom_type()))),
        }
    }

    /// `list(poly.exterior.coords)`.
    pub fn exterior_coords(&self) -> ScResult<Vec<Coord>> {
        if self.is_empty_raw() {
            return Ok(Vec::new());
        }
        match &self.inner {
            GeoGeom::Polygon(p) => Ok(p.exterior().0.iter().map(|c| (c.x, c.y)).collect()),
            _ => Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: format!("{} has no exterior ring", self.geom_type()),
            }),
        }
    }

    /// `[list(r.coords) for r in poly.interiors]`.
    pub fn interiors_coords(&self) -> ScResult<Vec<Vec<Coord>>> {
        if self.is_empty_raw() {
            return Ok(Vec::new());
        }
        match &self.inner {
            GeoGeom::Polygon(p) => Ok(p
                .interiors()
                .iter()
                .map(|r| r.0.iter().map(|c| (c.x, c.y)).collect())
                .collect()),
            _ => Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: format!("{} has no interior rings", self.geom_type()),
            }),
        }
    }

    fn origin(&self, origin: Origin) -> ScResult<Coord> {
        Ok(match origin {
            Origin::Center => {
                let (minx, miny, maxx, maxy) = self.bounds()?;
                ((maxx + minx) / 2.0, (maxy + miny) / 2.0)
            }
            Origin::Centroid => {
                let c = self.centroid()?;
                (c.x()?, c.y()?)
            }
            Origin::Point(x, y) => (x, y),
        })
    }

    /// `shapely.affinity.affine_transform(g, [a, b, d, e, xoff, yoff])`.
    pub fn affine_transform(&self, m: [f64; 6]) -> ScResult<Geometry> {
        let [a, b, d, e, xoff, yoff] = m;
        rebuild(self, &|x, y| (a * x + b * y + xoff, d * x + e * y + yoff))
    }

    /// `shapely.affinity.translate(g, xoff, yoff)`.
    pub fn translate(&self, xoff: f64, yoff: f64) -> ScResult<Geometry> {
        if self.is_empty_raw() {
            return Ok(self.clone());
        }
        self.affine_transform([1.0, 0.0, 0.0, 1.0, xoff, yoff])
    }

    /// `shapely.affinity.rotate(g, angle, origin, use_radians)`.
    pub fn rotate(&self, angle: f64, origin: Origin, use_radians: bool) -> ScResult<Geometry> {
        if self.is_empty_raw() {
            return Ok(self.clone());
        }
        let angle = if use_radians {
            angle
        } else {
            angle * std::f64::consts::PI / 180.0
        };
        let (mut cosp, mut sinp) = (angle.cos(), angle.sin());
        if cosp.abs() < 2.5e-16 {
            cosp = 0.0;
        }
        if sinp.abs() < 2.5e-16 {
            sinp = 0.0;
        }
        let (x0, y0) = self.origin(origin)?;
        self.affine_transform([
            cosp,
            -sinp,
            sinp,
            cosp,
            x0 - x0 * cosp + y0 * sinp,
            y0 - x0 * sinp - y0 * cosp,
        ])
    }

    /// `shapely.affinity.scale(g, xfact, yfact, origin)`.
    pub fn scale(&self, xfact: f64, yfact: f64, origin: Origin) -> ScResult<Geometry> {
        if self.is_empty_raw() {
            return Ok(self.clone());
        }
        let (x0, y0) = self.origin(origin)?;
        self.affine_transform([xfact, 0.0, 0.0, yfact, x0 - x0 * xfact, y0 - y0 * yfact])
    }
}

fn rebuild(g: &Geometry, f: &dyn Fn(f64, f64) -> (f64, f64)) -> ScResult<Geometry> {
    if g.is_empty_raw() {
        return Ok(g.clone());
    }
    let map_c = |c: &GeoCoord<f64>| {
        let (x, y) = f(c.x, c.y);
        GeoCoord { x, y }
    };
    let map_ls = |ls: &LineString<f64>| LineString::new(ls.0.iter().map(map_c).collect());
    let inner = match &g.inner {
        GeoGeom::Point(p) => {
            let (x, y) = f(p.x(), p.y());
            GeoGeom::Point(Point::new(x, y))
        }
        GeoGeom::LineString(ls) => GeoGeom::LineString(map_ls(ls)),
        GeoGeom::Polygon(p) => GeoGeom::Polygon(Polygon::new(
            map_ls(p.exterior()),
            p.interiors().iter().map(map_ls).collect(),
        )),
        GeoGeom::MultiPoint(mp) => GeoGeom::MultiPoint(MultiPoint(
            mp.0.iter()
                .map(|p| {
                    let (x, y) = f(p.x(), p.y());
                    Point::new(x, y)
                })
                .collect(),
        )),
        GeoGeom::MultiLineString(mls) => {
            GeoGeom::MultiLineString(MultiLineString(mls.0.iter().map(map_ls).collect()))
        }
        GeoGeom::MultiPolygon(mp) => GeoGeom::MultiPolygon(MultiPolygon(
            mp.0.iter()
                .map(|p| Polygon::new(map_ls(p.exterior()), p.interiors().iter().map(map_ls).collect()))
                .collect(),
        )),
        GeoGeom::GeometryCollection(gc) => GeoGeom::GeometryCollection(geo::GeometryCollection(
            gc.0.iter()
                .map(|part| rebuild(&Geometry::from_geo(part.clone()), f).map(|x| x.inner))
                .collect::<ScResult<Vec<_>>>()?,
        )),
        other => other.clone(),
    };
    Ok(Geometry {
        inner,
        is_ring: g.is_ring,
        validated: false,
    })
}

/// `shapely.ops.unary_union(geoms)`.
pub fn unary_union(geoms: &[Geometry]) -> ScResult<Geometry> {
    ops::unary_union(geoms)
}

/// `shapely.ops.polygonize(lines)`.
pub fn polygonize(lines: &[Geometry]) -> ScResult<Vec<Geometry>> {
    ops::polygonize(lines)
}

/// `shapely.box(xmin, ymin, xmax, ymax, ccw=True)`.
pub fn box_(xmin: f64, ymin: f64, xmax: f64, ymax: f64, ccw: bool) -> ScResult<Geometry> {
    if [xmin, ymin, xmax, ymax].iter().any(|v| v.is_nan()) {
        return Geometry::empty_polygon();
    }
    let ring = if ccw {
        vec![(xmax, ymin), (xmax, ymax), (xmin, ymax), (xmin, ymin), (xmax, ymin)]
    } else {
        vec![(xmin, ymin), (xmin, ymax), (xmax, ymax), (xmax, ymin), (xmin, ymin)]
    };
    Geometry::polygon(&ring, &[])
}

/// `shapely.ops.nearest_points(a, b)`.
pub fn nearest_points(a: &Geometry, b: &Geometry) -> ScResult<(Coord, Coord)> {
    metrics::nearest_points(a, b)
}

/// `shapely.shortest_line(a, b)` as its two endpoints.
pub fn shortest_line(a: &Geometry, b: &Geometry) -> ScResult<(Coord, Coord)> {
    nearest_points(a, b)
}

/// The origin argument of `rotate` and `scale`.
#[derive(Clone, Copy, Debug)]
pub enum Origin {
    Center,
    Centroid,
    Point(f64, f64),
}

/// Spatial predicate for `StrTree::query`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Predicate {
    Intersects,
    Within,
    Contains,
    Covers,
    Touches,
    DWithin(f64),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn boolean_ops_and_area() {
        let a = box_(0.0, 0.0, 10.0, 10.0, true).unwrap();
        let b = box_(5.0, 0.0, 15.0, 10.0, true).unwrap();
        assert!((a.area().unwrap() - 100.0).abs() < 1e-6);
        assert!((a.union(&b).unwrap().area().unwrap() - 150.0).abs() < 1e-6);
        assert!((a.intersection(&b).unwrap().area().unwrap() - 50.0).abs() < 1e-6);
        assert!((a.difference(&b).unwrap().area().unwrap() - 50.0).abs() < 1e-6);
        assert!((a.symmetric_difference(&b).unwrap().area().unwrap() - 100.0).abs() < 1e-6);
    }

    #[test]
    fn line_clipping_against_polygon() {
        let poly = box_(0.0, 0.0, 10.0, 10.0, true).unwrap();
        let line = Geometry::line_string(&[(-5.0, 5.0), (15.0, 5.0)]).unwrap();
        let inside = poly.intersection(&line).unwrap();
        assert!((inside.length().unwrap() - 10.0).abs() < 1e-6);
        let outside = line.difference(&poly).unwrap();
        assert!((outside.length().unwrap() - 10.0).abs() < 1e-6);
    }

    #[test]
    fn buffer_point_line_and_polygon_with_erode() {
        let pt = Geometry::point(0.0, 0.0).unwrap();
        let disk = pt.buffer(10.0, 16, Cap::Round, Join::Round, 5.0).unwrap();
        let expected_area = std::f64::consts::PI * 100.0;
        assert!((disk.area().unwrap() - expected_area).abs() < 1.0);

        let sq = box_(0.0, 0.0, 20.0, 20.0, true).unwrap();
        let shrunk = sq.buffer(-2.0, 8, Cap::Round, Join::Round, 5.0).unwrap();
        assert!((shrunk.area().unwrap() - 256.0).abs() < 1.0);

        let vanished = sq.buffer(-15.0, 8, Cap::Round, Join::Round, 5.0).unwrap();
        assert!(vanished.is_empty().unwrap());

        let grown = sq.buffer(1.0, 16, Cap::Round, Join::Mitre, 5.0).unwrap();
        assert!((grown.area().unwrap() - 484.0).abs() < 1.0);

        let seg = Geometry::line_string(&[(0.0, 0.0), (10.0, 0.0)]).unwrap();
        let pill = seg.buffer(1.0, 16, Cap::Round, Join::Round, 5.0).unwrap();
        let pill_expected = 20.0 + std::f64::consts::PI;
        assert!((pill.area().unwrap() - pill_expected).abs() < 0.15);
    }

    #[test]
    fn repair_bowtie_with_make_valid_and_buffer_zero() {
        let bowtie = Geometry::polygon(
            &[(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)],
            &[],
        )
        .unwrap();
        assert!(!bowtie.is_valid().unwrap());
        let fixed = bowtie.make_valid().unwrap();
        assert!(fixed.is_valid().unwrap());
        assert!((fixed.area().unwrap() - 50.0).abs() < 1e-4);

        let fixed2 = bowtie.buffer(0.0, 16, Cap::Round, Join::Round, 5.0).unwrap();
        assert!(fixed2.is_valid().unwrap());
        assert!((fixed2.area().unwrap() - 50.0).abs() < 1e-4);
    }

    #[test]
    fn offset_curve_signs_and_joins() {
        let line = Geometry::line_string(&[(0.0, 0.0), (10.0, 0.0)]).unwrap();
        let left = line.offset_curve(2.0, 8, Join::Round, 5.0).unwrap();
        let lc = left.coords().unwrap();
        assert!((lc[0].1 - 2.0).abs() < 1e-4 && (lc.last().unwrap().1 - 2.0).abs() < 1e-4);

        let right = line.offset_curve(-2.0, 8, Join::Mitre, 5.0).unwrap();
        let rc = right.coords().unwrap();
        assert!((rc[0].1 + 2.0).abs() < 1e-4 && (rc.last().unwrap().1 + 2.0).abs() < 1e-4);
    }

    #[test]
    fn str_tree_and_prepared_dwithin() {
        let polys = vec![
            box_(0.0, 0.0, 2.0, 2.0, true).unwrap(),
            box_(10.0, 10.0, 12.0, 12.0, true).unwrap(),
            box_(20.0, 20.0, 22.0, 22.0, true).unwrap(),
        ];
        let tree = StrTree::new(polys, 10).unwrap();
        let q = Geometry::point(3.0, 1.0).unwrap();
        let hit = tree.query(&q, Some(Predicate::DWithin(1.5))).unwrap();
        assert_eq!(hit, vec![0]);

        let nearest = tree.query_nearest(&[q], Some(5.0), false, false).unwrap();
        assert_eq!(nearest.len(), 1);
        assert_eq!(nearest[0].1, 0);
        assert!((nearest[0].2 - 1.0).abs() < 1e-6);

        let path = Geometry::multi_line_string(&[
            vec![(0.0, 0.0), (10.0, 0.0)],
            vec![(10.0, 0.0), (10.0, 10.0)],
        ])
        .unwrap();
        let prep = Prepared::new(&path).unwrap();
        assert!(prep.dwithin(&box_(4.0, 0.5, 6.0, 2.0, true).unwrap(), 1.0).unwrap());
        assert!(!prep.dwithin(&box_(4.0, 5.0, 6.0, 7.0, true).unwrap(), 1.0).unwrap());
    }

    #[test]
    fn line_merge_and_polygonize_and_mic() {
        let mls = Geometry::multi_line_string(&[
            vec![(0.0, 0.0), (1.0, 1.0)],
            vec![(2.0, 0.0), (1.0, 1.0)],
            vec![(2.0, 0.0), (3.0, 2.0)],
            vec![(5.0, 5.0), (6.0, 6.0)],
        ])
        .unwrap();
        let merged = mls.line_merge(false).unwrap();
        assert_eq!(merged.geoms().unwrap().len(), 2);

        let square_edges = vec![
            Geometry::line_string(&[(0.0, 0.0), (10.0, 0.0)]).unwrap(),
            Geometry::line_string(&[(10.0, 0.0), (10.0, 10.0)]).unwrap(),
            Geometry::line_string(&[(10.0, 10.0), (0.0, 10.0)]).unwrap(),
            Geometry::line_string(&[(0.0, 10.0), (0.0, 0.0)]).unwrap(),
        ];
        let faces = polygonize(&square_edges).unwrap();
        assert_eq!(faces.len(), 1);
        assert!((faces[0].area().unwrap() - 100.0).abs() < 1e-6);

        let mic = faces[0].maximum_inscribed_circle(0.01).unwrap();
        assert!((mic.length().unwrap() - 5.0).abs() < 0.05);
    }

    #[test]
    fn interpolate_project_and_orient() {
        let line = Geometry::line_string(&[(0.0, 0.0), (10.0, 0.0)]).unwrap();
        let mid = line.interpolate(5.0, false).unwrap();
        assert!((mid.x().unwrap() - 5.0).abs() < 1e-6);
        let d = line.project(&Geometry::point(3.0, 4.0).unwrap(), false).unwrap();
        assert!((d - 3.0).abs() < 1e-6);

        let cw = box_(0.0, 0.0, 5.0, 5.0, false).unwrap();
        let ccw = cw.orient(1.0).unwrap();
        assert!(ccw.is_valid().unwrap());
        assert!((ccw.area().unwrap() - 25.0).abs() < 1e-6);
    }
}

/// Does a line leave a polygon? Checked apart from `relate`, which calls a line across a hole covered
/// when both its ends lie on (within rounding of) the edge of the hole. False for other shapes.
fn line_leaves(area: &GeoGeom<f64>, line: &GeoGeom<f64>) -> bool {
    const NEAR: f64 = 1e-7;
    let polygons: Vec<&Polygon<f64>> = match area {
        GeoGeom::Polygon(p) => vec![p],
        GeoGeom::MultiPolygon(mp) => mp.0.iter().collect(),
        _ => return false,
    };
    let lines: Vec<&LineString<f64>> = match line {
        GeoGeom::LineString(l) => vec![l],
        GeoGeom::MultiLineString(ml) => ml.0.iter().collect(),
        _ => return false,
    };
    let edges: Vec<geo::Line<f64>> = polygons
        .iter()
        .flat_map(|p| std::iter::once(p.exterior()).chain(p.interiors()))
        .flat_map(|ring| ring.lines())
        .collect();
    let mut cuts: Vec<f64> = vec![];
    for seg in lines.iter().flat_map(|l| l.lines()) {
        let (a, dx, dy) = (seg.start, seg.dx(), seg.dy());
        let len2 = dx * dx + dy * dy;
        if len2 <= NEAR * NEAR {
            continue;
        }
        // where the segment meets the outline: between two neighbours it is all inside or all outside
        cuts.clear();
        cuts.extend([0.0, 1.0]);
        for e in &edges {
            let side = |c: GeoCoord<f64>| dx * (c.y - a.y) - dy * (c.x - a.x);
            let (s0, s1) = (side(e.start), side(e.end));
            let along = |c: GeoCoord<f64>| ((c.x - a.x) * dx + (c.y - a.y) * dy) / len2;
            let near = NEAR * len2.sqrt();
            if s0.abs() <= near {
                cuts.push(along(e.start));
            }
            if s1.abs() <= near {
                cuts.push(along(e.end));
            }
            if (s0 < 0.0) != (s1 < 0.0) {
                let f = s0 / (s0 - s1);
                cuts.push(along(GeoCoord { x: e.start.x + e.dx() * f, y: e.start.y + e.dy() * f }));
            }
        }
        cuts.retain(|t| (0.0..=1.0).contains(t));
        cuts.sort_by(f64::total_cmp);
        for w in cuts.windows(2) {
            if (w[1] - w[0]) * len2.sqrt() <= NEAR {
                continue;
            }
            let t = (w[0] + w[1]) / 2.0;
            let mid = GeoCoord { x: a.x + dx * t, y: a.y + dy * t };
            if polygons.iter().any(|p| p.intersects(&mid)) {
                continue;
            }
            let on_edge = edges.iter().any(|e| {
                let l2 = e.dx() * e.dx() + e.dy() * e.dy();
                let f = if l2 > 0.0 { (((mid.x - e.start.x) * e.dx() + (mid.y - e.start.y) * e.dy()) / l2).clamp(0.0, 1.0) } else { 0.0 };
                (e.start.x + e.dx() * f - mid.x).hypot(e.start.y + e.dy() * f - mid.y) <= NEAR
            });
            if !on_edge {
                return true;
            }
        }
    }
    false
}
