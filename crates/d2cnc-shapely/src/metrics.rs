//! Pure-Rust metrics, predicates, nearest-point queries, linear referencing,
//! simplification, spatial indexing (`StrTree`), and prepared geometries (`Prepared`).

use std::cmp::Ordering;

use geo::algorithm::orient::{Direction, Orient};
use geo::{
    Area, BoundingRect, Centroid, Closest, ClosestPoint, ConvexHull, Coord as GeoCoord, Distance,
    Euclidean, Geometry as GeoGeom, HausdorffDistance, InteriorPoint, InterpolatableLine, Length,
    LineLocatePoint, LineString, MinimumRotatedRect, MultiLineString, MultiPoint, MultiPolygon,
    Point, Polygon, Relate, Simplify, SimplifyVwPreserve, Validation,
};
use rstar::{RTree, RTreeObject, AABB};
use sc_py::{ScError, ScResult};

use crate::ops::{collect_lines, collect_points, collect_polygons, orient_poly, wrap_multipolygon};
use crate::{Coord, Geometry, Predicate};

pub(crate) fn bounds_opt(g: &GeoGeom<f64>) -> Option<(f64, f64, f64, f64)> {
    g.bounding_rect()
        .map(|r| (r.min().x, r.min().y, r.max().x, r.max().y))
}

pub(crate) fn aabb_of(g: &GeoGeom<f64>) -> Option<AABB<[f64; 2]>> {
    bounds_opt(g).map(|(minx, miny, maxx, maxy)| AABB::from_corners([minx, miny], [maxx, maxy]))
}

#[inline]
pub(crate) fn aabb_distance(a: &AABB<[f64; 2]>, b: &AABB<[f64; 2]>) -> f64 {
    let al = a.lower();
    let au = a.upper();
    let bl = b.lower();
    let bu = b.upper();
    let dx = (al[0] - bu[0]).max(bl[0] - au[0]).max(0.0);
    let dy = (al[1] - bu[1]).max(bl[1] - au[1]).max(0.0);
    dx.hypot(dy)
}

/// Exact distance between two geometries, matching Shapely (NaN if either is empty).
pub(crate) fn distance(a: &Geometry, b: &Geometry) -> ScResult<f64> {
    if a.is_empty_raw() || b.is_empty_raw() {
        return Ok(f64::NAN);
    }
    Ok(Euclidean.distance(&a.inner, &b.inner))
}

pub(crate) fn dwithin(a: &Geometry, b: &Geometry, dist: f64) -> ScResult<bool> {
    if dist < 0.0 || dist.is_nan() || a.is_empty_raw() || b.is_empty_raw() {
        return Ok(false);
    }
    if let (Some(ba), Some(bb)) = (aabb_of(&a.inner), aabb_of(&b.inner)) {
        if aabb_distance(&ba, &bb) > dist {
            return Ok(false);
        }
    }
    Ok(Euclidean.distance(&a.inner, &b.inner) <= dist)
}

pub(crate) fn hausdorff_distance(a: &Geometry, b: &Geometry) -> ScResult<f64> {
    if a.is_empty_raw() || b.is_empty_raw() {
        return Ok(f64::NAN);
    }
    // geo's HausdorffDistance works on Point/LineString/Polygon/Multi* — collect coordinates or delegate.
    let pa = collect_all_coords(&a.inner);
    let pb = collect_all_coords(&b.inner);
    if pa.is_empty() || pb.is_empty() {
        return Ok(f64::NAN);
    }
    let mpa = MultiPoint::from(pa);
    let mpb = MultiPoint::from(pb);
    // Compute directed discrete Hausdorff from vertices + exact distance to other geometry.
    let mut h = mpa.hausdorff_distance(&mpb);
    let mut max_ab = 0.0_f64;
    for pt in &mpa.0 {
        let d = Euclidean.distance(pt, &b.inner);
        if d > max_ab {
            max_ab = d;
        }
    }
    let mut max_ba = 0.0_f64;
    for pt in &mpb.0 {
        let d = Euclidean.distance(pt, &a.inner);
        if d > max_ba {
            max_ba = d;
        }
    }
    h = max_ab.max(max_ba).min(h);
    Ok(h)
}

fn collect_all_coords(g: &GeoGeom<f64>) -> Vec<Point<f64>> {
    let mut pts = Vec::new();
    match g {
        GeoGeom::Point(p) => pts.push(*p),
        GeoGeom::MultiPoint(mp) => pts.extend(mp.0.iter().copied()),
        GeoGeom::LineString(ls) => pts.extend(ls.0.iter().map(|c| Point(*c))),
        GeoGeom::MultiLineString(mls) => {
            for ls in &mls.0 {
                pts.extend(ls.0.iter().map(|c| Point(*c)));
            }
        }
        GeoGeom::Polygon(p) => {
            pts.extend(p.exterior().0.iter().map(|c| Point(*c)));
            for h in p.interiors() {
                pts.extend(h.0.iter().map(|c| Point(*c)));
            }
        }
        GeoGeom::MultiPolygon(mp) => {
            for p in &mp.0 {
                pts.extend(p.exterior().0.iter().map(|c| Point(*c)));
                for h in p.interiors() {
                    pts.extend(h.0.iter().map(|c| Point(*c)));
                }
            }
        }
        GeoGeom::GeometryCollection(gc) => {
            for part in &gc.0 {
                pts.extend(collect_all_coords(part));
            }
        }
        _ => {}
    }
    pts
}

fn point_to_segment_closest(p: Coord, a: Coord, b: Coord) -> (Coord, f64) {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-24 {
        return (a, (p.0 - a.0).hypot(p.1 - a.1));
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    let q = (a.0 + t * dx, a.1 + t * dy);
    (q, (p.0 - q.0).hypot(p.1 - q.1))
}

fn segment_to_segment_closest(a0: Coord, a1: Coord, b0: Coord, b1: Coord) -> (Coord, Coord, f64) {
    // Check intersection first
    let r = (a1.0 - a0.0, a1.1 - a0.1);
    let s = (b1.0 - b0.0, b1.1 - b0.1);
    let denom = r.0 * s.1 - r.1 * s.0;
    if denom.abs() > 1e-12 {
        let qp = (b0.0 - a0.0, b0.1 - a0.1);
        let t = (qp.0 * s.1 - qp.1 * s.0) / denom;
        let u = (qp.0 * r.1 - qp.1 * r.0) / denom;
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
            let p = (a0.0 + t * r.0, a0.1 + t * r.1);
            return (p, p, 0.0);
        }
    }
    let mut best = (a0, b0, f64::INFINITY);
    let (q, d) = point_to_segment_closest(a0, b0, b1);
    if d < best.2 {
        best = (a0, q, d);
    }
    let (q, d) = point_to_segment_closest(a1, b0, b1);
    if d < best.2 {
        best = (a1, q, d);
    }
    let (q, d) = point_to_segment_closest(b0, a0, a1);
    if d < best.2 {
        best = (q, b0, d);
    }
    let (q, d) = point_to_segment_closest(b1, a0, a1);
    if d < best.2 {
        best = (q, b1, d);
    }
    best
}

fn collect_segments_and_points(g: &GeoGeom<f64>, segs: &mut Vec<(Coord, Coord)>, pts: &mut Vec<Coord>) {
    match g {
        GeoGeom::Point(p) => pts.push((p.x(), p.y())),
        GeoGeom::MultiPoint(mp) => pts.extend(mp.0.iter().map(|p| (p.x(), p.y()))),
        GeoGeom::LineString(ls) => {
            if ls.0.len() == 1 {
                pts.push((ls.0[0].x, ls.0[0].y));
            } else {
                for w in ls.0.windows(2) {
                    segs.push(((w[0].x, w[0].y), (w[1].x, w[1].y)));
                }
            }
        }
        GeoGeom::MultiLineString(mls) => {
            for ls in &mls.0 {
                collect_segments_and_points(&GeoGeom::LineString(ls.clone()), segs, pts);
            }
        }
        GeoGeom::Polygon(p) => {
            for w in p.exterior().0.windows(2) {
                segs.push(((w[0].x, w[0].y), (w[1].x, w[1].y)));
            }
            for h in p.interiors() {
                for w in h.0.windows(2) {
                    segs.push(((w[0].x, w[0].y), (w[1].x, w[1].y)));
                }
            }
        }
        GeoGeom::MultiPolygon(mp) => {
            for p in &mp.0 {
                collect_segments_and_points(&GeoGeom::Polygon(p.clone()), segs, pts);
            }
        }
        GeoGeom::GeometryCollection(gc) => {
            for part in &gc.0 {
                collect_segments_and_points(part, segs, pts);
            }
        }
        _ => {}
    }
}

/// Exact nearest pair of points `(p_on_a, p_on_b)` between two geometries.
pub(crate) fn nearest_points(a: &Geometry, b: &Geometry) -> ScResult<(Coord, Coord)> {
    if a.is_empty_raw() || b.is_empty_raw() {
        return Err(ScError::Custom {
            kind: "GEOSException".into(),
            message: "nearest_points on empty geometry".into(),
        });
    }
    // Fast path: Point vs anything using geo::ClosestPoint
    if let GeoGeom::Point(pa) = &a.inner {
        if let Some(qb) = closest_coord_on(&b.inner, *pa) {
            return Ok(((pa.x(), pa.y()), qb));
        }
    }
    if let GeoGeom::Point(pb) = &b.inner {
        if let Some(qa) = closest_coord_on(&a.inner, *pb) {
            return Ok((qa, (pb.x(), pb.y())));
        }
    }

    // If geometries intersect, find an interior/shared point so distance == 0.
    if a.inner.relate(&b.inner).is_intersects() {
        for p in collect_all_coords(&a.inner) {
            if b.inner.relate(&p).is_intersects() {
                let c = (p.x(), p.y());
                return Ok((c, c));
            }
        }
        for p in collect_all_coords(&b.inner) {
            if a.inner.relate(&p).is_intersects() {
                let c = (p.x(), p.y());
                return Ok((c, c));
            }
        }
        if let Ok(inter) = crate::ops::intersection(a, b) {
            if !inter.is_empty_raw() {
                if let Ok(rep) = representative_point(&inter) {
                    if let (Ok(x), Ok(y)) = (rep.x(), rep.y()) {
                        return Ok(((x, y), (x, y)));
                    }
                }
            }
        }
    }

    let mut segs_a = Vec::new();
    let mut pts_a = Vec::new();
    collect_segments_and_points(&a.inner, &mut segs_a, &mut pts_a);
    let mut segs_b = Vec::new();
    let mut pts_b = Vec::new();
    collect_segments_and_points(&b.inner, &mut segs_b, &mut pts_b);

    let mut best = ((0.0, 0.0), (0.0, 0.0), f64::INFINITY);
    for &(a0, a1) in &segs_a {
        for &(b0, b1) in &segs_b {
            let (p, q, d) = segment_to_segment_closest(a0, a1, b0, b1);
            if d < best.2 {
                best = (p, q, d);
                if d == 0.0 {
                    return Ok((p, q));
                }
            }
        }
        for &pb in &pts_b {
            let (p, d) = point_to_segment_closest(pb, a0, a1);
            if d < best.2 {
                best = (p, pb, d);
            }
        }
    }
    for &pa in &pts_a {
        for &(b0, b1) in &segs_b {
            let (q, d) = point_to_segment_closest(pa, b0, b1);
            if d < best.2 {
                best = (pa, q, d);
            }
        }
        for &pb in &pts_b {
            let d = (pa.0 - pb.0).hypot(pa.1 - pb.1);
            if d < best.2 {
                best = (pa, pb, d);
            }
        }
    }
    if !best.2.is_finite() {
        return Err(ScError::Custom {
            kind: "GEOSException".into(),
            message: "nearest_points failed".into(),
        });
    }
    Ok((best.0, best.1))
}

fn closest_coord_on(g: &GeoGeom<f64>, p: Point<f64>) -> Option<Coord> {
    if g.relate(&p).is_intersects() {
        return Some((p.x(), p.y()));
    }
    match g.closest_point(&p) {
        Closest::Intersection(pt) | Closest::SinglePoint(pt) => Some((pt.x(), pt.y())),
        Closest::Indeterminate => None,
    }
}

pub(crate) fn area(g: &Geometry) -> f64 {
    g.inner.unsigned_area()
}

pub(crate) fn length(g: &Geometry) -> f64 {
    match &g.inner {
        GeoGeom::LineString(ls) => Euclidean.length(ls),
        GeoGeom::MultiLineString(mls) => Euclidean.length(mls),
        GeoGeom::Polygon(p) => {
            let mut total = Euclidean.length(p.exterior());
            for h in p.interiors() {
                total += Euclidean.length(h);
            }
            total
        }
        GeoGeom::MultiPolygon(mp) => mp
            .0
            .iter()
            .map(|p| {
                let mut t = Euclidean.length(p.exterior());
                for h in p.interiors() {
                    t += Euclidean.length(h);
                }
                t
            })
            .sum(),
        GeoGeom::GeometryCollection(gc) => gc
            .0
            .iter()
            .map(|item| length(&Geometry::from_geo(item.clone())))
            .sum(),
        _ => 0.0,
    }
}

pub(crate) fn centroid(g: &Geometry) -> ScResult<Geometry> {
    if g.is_empty_raw() {
        return Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![]))));
    }
    match g.inner.centroid() {
        Some(pt) => Ok(Geometry::from_geo(GeoGeom::Point(pt))),
        None => {
            let coords = collect_all_coords(&g.inner);
            if coords.is_empty() {
                Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![]))))
            } else {
                let n = coords.len() as f64;
                let sx: f64 = coords.iter().map(|p| p.x()).sum();
                let sy: f64 = coords.iter().map(|p| p.y()).sum();
                Ok(Geometry::from_geo(GeoGeom::Point(Point::new(sx / n, sy / n))))
            }
        }
    }
}

pub(crate) fn representative_point(g: &Geometry) -> ScResult<Geometry> {
    if g.is_empty_raw() {
        return Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![]))));
    }
    if let Some(pt) = g.inner.interior_point() {
        return Ok(Geometry::from_geo(GeoGeom::Point(pt)));
    }
    centroid(g)
}

pub(crate) fn envelope(g: &Geometry) -> ScResult<Geometry> {
    let Some((minx, miny, maxx, maxy)) = bounds_opt(&g.inner) else {
        return Ok(Geometry::empty_polygon_raw());
    };
    if (maxx - minx).abs() <= 1e-15 && (maxy - miny).abs() <= 1e-15 {
        return Ok(Geometry::from_geo(GeoGeom::Point(Point::new(minx, miny))));
    }
    if (maxx - minx).abs() <= 1e-15 || (maxy - miny).abs() <= 1e-15 {
        return Geometry::line_string(&[(minx, miny), (maxx, maxy)]);
    }
    crate::box_(minx, miny, maxx, maxy, true)
}

pub(crate) fn convex_hull(g: &Geometry) -> ScResult<Geometry> {
    if g.is_empty_raw() {
        return Ok(Geometry::empty_polygon_raw());
    }
    let pts = collect_all_coords(&g.inner);
    if pts.is_empty() {
        return Ok(Geometry::empty_polygon_raw());
    }
    if pts.len() == 1 {
        return Ok(Geometry::from_geo(GeoGeom::Point(pts[0])));
    }
    let mp = MultiPoint(pts);
    let hull = mp.convex_hull();
    if hull.unsigned_area() <= 1e-15 {
        // Collinear points: return segment between extreme points, matching GEOS.
        let mut sorted: Vec<Coord> = mp.0.iter().map(|p| (p.x(), p.y())).collect();
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
        let first = sorted[0];
        let last = *sorted.last().unwrap();
        if (last.0 - first.0).hypot(last.1 - first.1) <= 1e-15 {
            return Ok(Geometry::from_geo(GeoGeom::Point(Point::new(first.0, first.1))));
        }
        return Geometry::line_string(&[first, last]);
    }
    Ok(Geometry::from_geo(GeoGeom::Polygon(orient_poly(&hull))))
}

pub(crate) fn minimum_rotated_rectangle(g: &Geometry) -> ScResult<Geometry> {
    if g.is_empty_raw() {
        return Ok(Geometry::empty_polygon_raw());
    }
    let pts = collect_all_coords(&g.inner);
    if pts.is_empty() {
        return Ok(Geometry::empty_polygon_raw());
    }
    let mp = MultiPoint(pts);
    match mp.minimum_rotated_rect() {
        Some(rect) => Ok(Geometry::from_geo(GeoGeom::Polygon(orient_poly(&rect)))),
        None => convex_hull(g),
    }
}

pub(crate) fn maximum_inscribed_circle(g: &Geometry, tolerance: f64) -> ScResult<Geometry> {
    let mut polys = Vec::new();
    collect_polygons(&g.inner, &mut polys);
    if polys.is_empty() {
        return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
    }
    let tol = tolerance.max(1e-6);
    let mut best_center = Point::new(0.0, 0.0);
    let mut best_boundary = (0.0, 0.0);
    let mut best_radius = -1.0_f64;

    for poly in &polys {
        let Ok(center) = polylabel::polylabel(poly, &tol) else {
            continue;
        };
        // Distance from center to polygon boundary (exterior + interiors)
        let mut min_d = f64::INFINITY;
        let mut closest = (center.x(), center.y());
        let p = (center.x(), center.y());
        for w in poly.exterior().0.windows(2) {
            let (q, d) = point_to_segment_closest(p, (w[0].x, w[0].y), (w[1].x, w[1].y));
            if d < min_d {
                min_d = d;
                closest = q;
            }
        }
        for hole in poly.interiors() {
            for w in hole.0.windows(2) {
                let (q, d) = point_to_segment_closest(p, (w[0].x, w[0].y), (w[1].x, w[1].y));
                if d < min_d {
                    min_d = d;
                    closest = q;
                }
            }
        }
        if min_d.is_finite() && min_d > best_radius {
            best_radius = min_d;
            best_center = center;
            best_boundary = closest;
        }
    }
    if best_radius < 0.0 {
        return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
    }
    Geometry::line_string(&[(best_center.x(), best_center.y()), best_boundary])
}

fn clean_ring_zero_tol(ring: &LineString<f64>) -> LineString<f64> {
    let n = ring.0.len();
    if n < 4 {
        return ring.clone();
    }
    let open = &ring.0[..n - 1];
    let mut dedup: Vec<GeoCoord<f64>> = Vec::with_capacity(open.len());
    for &c in open {
        if dedup.last().is_none_or(|p| (p.x - c.x).hypot(p.y - c.y) > 1e-12) {
            dedup.push(c);
        }
    }
    if dedup.len() > 1 && (dedup[0].x - dedup.last().unwrap().x).hypot(dedup[0].y - dedup.last().unwrap().y) <= 1e-12 {
        dedup.pop();
    }
    if dedup.len() < 3 {
        return ring.clone();
    }
    // Drop strictly collinear intermediate vertices (matching GEOS simplify(0.0)).
    let mut kept: Vec<GeoCoord<f64>> = Vec::with_capacity(dedup.len());
    let m = dedup.len();
    for i in 0..m {
        let prev = dedup[(i + m - 1) % m];
        let curr = dedup[i];
        let next = dedup[(i + 1) % m];
        let ax = curr.x - prev.x;
        let ay = curr.y - prev.y;
        let bx = next.x - curr.x;
        let by = next.y - curr.y;
        let cross = ax * by - ay * bx;
        let dot = ax * bx + ay * by;
        let scale = ax.hypot(ay) * bx.hypot(by);
        if scale > 0.0 && cross.abs() <= 1e-12 * scale && dot > 0.0 {
            continue;
        }
        kept.push(curr);
    }
    if kept.len() < 3 {
        return ring.clone();
    }
    kept.push(kept[0]);
    LineString::new(kept)
}

pub(crate) fn simplify(g: &Geometry, tolerance: f64, preserve_topology: bool) -> ScResult<Geometry> {
    if g.is_empty_raw() {
        return Ok(g.clone());
    }
    if tolerance <= 0.0 {
        return match &g.inner {
            GeoGeom::Polygon(p) => {
                let ext = clean_ring_zero_tol(p.exterior());
                let ints = p.interiors().iter().map(clean_ring_zero_tol).collect();
                Ok(Geometry::from_geo(GeoGeom::Polygon(Polygon::new(ext, ints))))
            }
            GeoGeom::MultiPolygon(mp) => {
                let polys = mp
                    .0
                    .iter()
                    .map(|p| {
                        Polygon::new(
                            clean_ring_zero_tol(p.exterior()),
                            p.interiors().iter().map(clean_ring_zero_tol).collect(),
                        )
                    })
                    .collect();
                Ok(Geometry::from_geo(GeoGeom::MultiPolygon(MultiPolygon(polys))))
            }
            _ => Ok(g.clone()),
        };
    }
    let out = match &g.inner {
        GeoGeom::LineString(ls) => GeoGeom::LineString(if preserve_topology {
            ls.simplify_vw_preserve(tolerance * tolerance)
        } else {
            ls.simplify(tolerance)
        }),
        GeoGeom::MultiLineString(mls) => GeoGeom::MultiLineString(if preserve_topology {
            mls.simplify_vw_preserve(tolerance * tolerance)
        } else {
            mls.simplify(tolerance)
        }),
        GeoGeom::Polygon(p) => {
            let simp = if preserve_topology {
                p.simplify_vw_preserve(tolerance * tolerance)
            } else {
                p.simplify(tolerance)
            };
            GeoGeom::Polygon(simp)
        }
        GeoGeom::MultiPolygon(mp) => {
            let simp = if preserve_topology {
                mp.simplify_vw_preserve(tolerance * tolerance)
            } else {
                mp.simplify(tolerance)
            };
            GeoGeom::MultiPolygon(simp)
        }
        GeoGeom::GeometryCollection(gc) => {
            let parts = gc
                .0
                .iter()
                .map(|part| simplify(&Geometry::from_geo(part.clone()), tolerance, preserve_topology).map(|x| x.inner))
                .collect::<ScResult<Vec<_>>>()?;
            GeoGeom::GeometryCollection(geo::GeometryCollection(parts))
        }
        other => other.clone(),
    };
    Ok(Geometry::from_geo(out))
}

pub(crate) fn orient(g: &Geometry, sign: f64) -> ScResult<Geometry> {
    let dir = if sign < 0.0 {
        Direction::Reversed
    } else {
        Direction::Default
    };
    let out = match &g.inner {
        GeoGeom::Polygon(p) => GeoGeom::Polygon(p.orient(dir)),
        GeoGeom::MultiPolygon(mp) => GeoGeom::MultiPolygon(mp.orient(dir)),
        GeoGeom::GeometryCollection(gc) => {
            let parts = gc
                .0
                .iter()
                .map(|part| orient(&Geometry::from_geo(part.clone()), sign).map(|x| x.inner))
                .collect::<ScResult<Vec<_>>>()?;
            GeoGeom::GeometryCollection(geo::GeometryCollection(parts))
        }
        other => other.clone(),
    };
    Ok(Geometry::from_geo(out))
}

fn normalize_ring(ring: &LineString<f64>, ccw: bool) -> LineString<f64> {
    if ring.0.len() < 4 {
        return ring.clone();
    }
    let mut open: Vec<GeoCoord<f64>> = ring.0[..ring.0.len() - 1].to_vec();
    let poly = Polygon::new(ring.clone(), vec![]);
    let is_ccw = poly.signed_area() >= 0.0;
    if is_ccw != ccw {
        open.reverse();
    }
    if let Some((min_idx, _)) = open
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| a.x.total_cmp(&b.x).then_with(|| a.y.total_cmp(&b.y)))
    {
        open.rotate_left(min_idx);
    }
    open.push(open[0]);
    LineString::new(open)
}

fn cmp_coords(a: &[GeoCoord<f64>], b: &[GeoCoord<f64>]) -> Ordering {
    for (ca, cb) in a.iter().zip(b.iter()) {
        match ca.x.total_cmp(&cb.x).then_with(|| ca.y.total_cmp(&cb.y)) {
            Ordering::Equal => continue,
            ord => return ord,
        }
    }
    a.len().cmp(&b.len())
}

pub(crate) fn normalize(g: &Geometry) -> ScResult<Geometry> {
    let out = match &g.inner {
        GeoGeom::Polygon(p) => {
            if p.exterior().0.len() < 4 {
                GeoGeom::Polygon(p.clone())
            } else {
                // GEOS normalize puts exterior CW and interiors CCW, rotated to lexicographically smallest vertex.
                let ext = normalize_ring(p.exterior(), false);
                let mut ints: Vec<LineString<f64>> = p
                    .interiors()
                    .iter()
                    .map(|h| normalize_ring(h, true))
                    .collect();
                ints.sort_by(|a, b| cmp_coords(&a.0, &b.0));
                GeoGeom::Polygon(Polygon::new(ext, ints))
            }
        }
        GeoGeom::MultiPolygon(mp) => {
            let mut polys: Vec<Polygon<f64>> = mp
                .0
                .iter()
                .map(|p| {
                    let ext = normalize_ring(p.exterior(), false);
                    let mut ints: Vec<LineString<f64>> = p
                        .interiors()
                        .iter()
                        .map(|h| normalize_ring(h, true))
                        .collect();
                    ints.sort_by(|a, b| cmp_coords(&a.0, &b.0));
                    Polygon::new(ext, ints)
                })
                .collect();
            polys.sort_by(|a, b| cmp_coords(&a.exterior().0, &b.exterior().0));
            GeoGeom::MultiPolygon(MultiPolygon(polys))
        }
        GeoGeom::LineString(ls) => {
            let mut coords = ls.0.clone();
            if coords.len() >= 2 {
                let first = coords[0];
                let last = *coords.last().unwrap();
                if first.x.total_cmp(&last.x).then_with(|| first.y.total_cmp(&last.y)) == Ordering::Greater {
                    coords.reverse();
                }
            }
            GeoGeom::LineString(LineString::new(coords))
        }
        GeoGeom::MultiLineString(mls) => {
            let mut lines: Vec<LineString<f64>> = mls
                .0
                .iter()
                .map(|ls| {
                    let mut coords = ls.0.clone();
                    if coords.len() >= 2 {
                        let first = coords[0];
                        let last = *coords.last().unwrap();
                        if first.x.total_cmp(&last.x).then_with(|| first.y.total_cmp(&last.y)) == Ordering::Greater {
                            coords.reverse();
                        }
                    }
                    LineString::new(coords)
                })
                .collect();
            lines.sort_by(|a, b| cmp_coords(&a.0, &b.0));
            GeoGeom::MultiLineString(MultiLineString(lines))
        }
        GeoGeom::MultiPoint(mp) => {
            let mut pts = mp.0.clone();
            pts.sort_by(|a, b| a.x().total_cmp(&b.x()).then_with(|| a.y().total_cmp(&b.y())));
            GeoGeom::MultiPoint(MultiPoint(pts))
        }
        GeoGeom::GeometryCollection(gc) => {
            let parts = gc
                .0
                .iter()
                .map(|part| normalize(&Geometry::from_geo(part.clone())).map(|x| x.inner))
                .collect::<ScResult<Vec<_>>>()?;
            GeoGeom::GeometryCollection(geo::GeometryCollection(parts))
        }
        other => other.clone(),
    };
    Ok(Geometry::from_geo(out))
}

pub(crate) fn boundary(g: &Geometry) -> ScResult<Geometry> {
    match &g.inner {
        GeoGeom::Point(_) | GeoGeom::MultiPoint(_) => {
            Ok(Geometry::from_geo(GeoGeom::GeometryCollection(geo::GeometryCollection(vec![]))))
        }
        GeoGeom::LineString(ls) => {
            if ls.0.len() < 2 || ls.0.first() == ls.0.last() {
                Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![]))))
            } else {
                Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![
                    Point(ls.0[0]),
                    Point(*ls.0.last().unwrap()),
                ]))))
            }
        }
        GeoGeom::MultiLineString(mls) => {
            // Mod-2 rule for endpoints of a MultiLineString
            let mut pts = Vec::new();
            for ls in &mls.0 {
                if ls.0.len() >= 2 && ls.0.first() != ls.0.last() {
                    pts.push(Point(ls.0[0]));
                    pts.push(Point(*ls.0.last().unwrap()));
                }
            }
            Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(pts))))
        }
        GeoGeom::Polygon(p) => {
            if p.exterior().0.len() < 4 {
                return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
            }
            if p.interiors().is_empty() {
                let mut g = Geometry::from_geo(GeoGeom::LineString(p.exterior().clone()));
                g.is_ring = true;
                Ok(g)
            } else {
                let mut rings = vec![p.exterior().clone()];
                rings.extend(p.interiors().iter().cloned());
                Ok(Geometry::from_geo(GeoGeom::MultiLineString(MultiLineString(rings))))
            }
        }
        GeoGeom::MultiPolygon(mp) => {
            let mut rings = Vec::new();
            for p in &mp.0 {
                if p.exterior().0.len() >= 4 {
                    rings.push(p.exterior().clone());
                    rings.extend(p.interiors().iter().cloned());
                }
            }
            match rings.len() {
                0 => Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![])))),
                1 => {
                    let mut g = Geometry::from_geo(GeoGeom::LineString(rings.into_iter().next().unwrap()));
                    g.is_ring = true;
                    Ok(g)
                }
                _ => Ok(Geometry::from_geo(GeoGeom::MultiLineString(MultiLineString(rings)))),
            }
        }
        _ => Ok(Geometry::from_geo(GeoGeom::GeometryCollection(geo::GeometryCollection(vec![])))),
    }
}

pub(crate) fn is_valid(g: &Geometry) -> bool {
    if g.is_empty_raw() {
        return true;
    }
    g.inner.is_valid()
}

pub(crate) fn is_simple(g: &Geometry) -> bool {
    match &g.inner {
        GeoGeom::LineString(ls) => {
            let segs: Vec<(Coord, Coord)> = ls
                .0
                .windows(2)
                .map(|w| ((w[0].x, w[0].y), (w[1].x, w[1].y)))
                .collect();
            let n = segs.len();
            let closed = ls.0.len() >= 2 && ls.0.first() == ls.0.last();
            for i in 0..n {
                for j in (i + 2)..n {
                    if closed && i == 0 && j == n - 1 {
                        continue;
                    }
                    let (a0, a1) = segs[i];
                    let (b0, b1) = segs[j];
                    if sc_py::geos::has_interior_intersection(a0, a1, b0, b1) {
                        return false;
                    }
                }
            }
            true
        }
        _ => g.inner.is_valid(),
    }
}

fn coords_equal_tol(a: &[GeoCoord<f64>], b: &[GeoCoord<f64>], tol: f64) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b.iter())
            .all(|(ca, cb)| (ca.x - cb.x).hypot(ca.y - cb.y) <= tol)
}

pub(crate) fn equals_exact(a: &Geometry, b: &Geometry, tolerance: f64) -> bool {
    match (&a.inner, &b.inner) {
        (GeoGeom::Point(pa), GeoGeom::Point(pb)) => {
            (pa.x() - pb.x()).hypot(pa.y() - pb.y()) <= tolerance
        }
        (GeoGeom::LineString(la), GeoGeom::LineString(lb)) => {
            coords_equal_tol(&la.0, &lb.0, tolerance)
        }
        (GeoGeom::Polygon(pa), GeoGeom::Polygon(pb)) => {
            coords_equal_tol(&pa.exterior().0, &pb.exterior().0, tolerance)
                && pa.interiors().len() == pb.interiors().len()
                && pa
                    .interiors()
                    .iter()
                    .zip(pb.interiors().iter())
                    .all(|(ha, hb)| coords_equal_tol(&ha.0, &hb.0, tolerance))
        }
        (GeoGeom::MultiPoint(ma), GeoGeom::MultiPoint(mb)) => {
            ma.0.len() == mb.0.len()
                && ma
                    .0
                    .iter()
                    .zip(mb.0.iter())
                    .all(|(pa, pb)| (pa.x() - pb.x()).hypot(pa.y() - pb.y()) <= tolerance)
        }
        (GeoGeom::MultiLineString(ma), GeoGeom::MultiLineString(mb)) => {
            ma.0.len() == mb.0.len()
                && ma
                    .0
                    .iter()
                    .zip(mb.0.iter())
                    .all(|(la, lb)| coords_equal_tol(&la.0, &lb.0, tolerance))
        }
        (GeoGeom::MultiPolygon(ma), GeoGeom::MultiPolygon(mb)) => {
            ma.0.len() == mb.0.len()
                && ma.0.iter().zip(mb.0.iter()).all(|(pa, pb)| {
                    equals_exact(
                        &Geometry::from_geo(GeoGeom::Polygon(pa.clone())),
                        &Geometry::from_geo(GeoGeom::Polygon(pb.clone())),
                        tolerance,
                    )
                })
        }
        (GeoGeom::GeometryCollection(ga), GeoGeom::GeometryCollection(gb)) => {
            ga.0.len() == gb.0.len()
                && ga.0.iter().zip(gb.0.iter()).all(|(pa, pb)| {
                    equals_exact(
                        &Geometry::from_geo(pa.clone()),
                        &Geometry::from_geo(pb.clone()),
                        tolerance,
                    )
                })
        }
        _ => false,
    }
}

pub(crate) fn interpolate(g: &Geometry, distance: f64, normalized: bool) -> ScResult<Geometry> {
    let ls = match &g.inner {
        GeoGeom::LineString(ls) => ls.clone(),
        GeoGeom::MultiLineString(mls) => {
            // Interpolate across combined length of MultiLineString
            let total: f64 = mls.0.iter().map(|l| Euclidean.length(l)).sum();
            if total <= 0.0 {
                if let Some(c) = mls.0.first().and_then(|l| l.0.first()) {
                    return Geometry::point(c.x, c.y);
                }
                return Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![]))));
            }
            let target = if normalized {
                (distance.clamp(0.0, 1.0)) * total
            } else if distance < 0.0 {
                (total + distance).max(0.0)
            } else {
                distance.min(total)
            };
            let mut acc = 0.0;
            for l in &mls.0 {
                let len = Euclidean.length(l);
                if acc + len >= target && len > 0.0 {
                    let frac = ((target - acc) / len).clamp(0.0, 1.0);
                    if let Some(pt) = l.point_at_ratio_from_start(&Euclidean, frac) {
                        return Geometry::point(pt.x(), pt.y());
                    }
                }
                acc += len;
            }
            let last = mls.0.last().and_then(|l| l.0.last()).copied().unwrap();
            return Geometry::point(last.x, last.y);
        }
        _ => {
            return Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: format!("interpolate requires LineString, got {}", g.geom_type()),
            })
        }
    };
    if ls.0.is_empty() {
        return Ok(Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(vec![]))));
    }
    let total = Euclidean.length(&ls);
    if total <= 0.0 {
        return Geometry::point(ls.0[0].x, ls.0[0].y);
    }
    let frac = if normalized {
        if distance < 0.0 {
            (1.0 + distance).clamp(0.0, 1.0)
        } else {
            distance.clamp(0.0, 1.0)
        }
    } else if distance < 0.0 {
        ((total + distance) / total).clamp(0.0, 1.0)
    } else {
        (distance / total).clamp(0.0, 1.0)
    };
    match ls.point_at_ratio_from_start(&Euclidean, frac) {
        Some(pt) => Geometry::point(pt.x(), pt.y()),
        None => Geometry::point(ls.0[0].x, ls.0[0].y),
    }
}

pub(crate) fn project(g: &Geometry, other: &Geometry, normalized: bool) -> ScResult<f64> {
    let pt = match &other.inner {
        GeoGeom::Point(p) => *p,
        _ => {
            return Err(ScError::Custom {
                kind: "GEOSException".into(),
                message: "project requires Point".into(),
            })
        }
    };
    match &g.inner {
        GeoGeom::LineString(ls) => {
            let total = Euclidean.length(ls);
            if total <= 0.0 {
                return Ok(0.0);
            }
            let frac = ls.line_locate_point(&pt).unwrap_or(0.0);
            Ok(if normalized { frac } else { frac * total })
        }
        GeoGeom::MultiLineString(mls) => {
            let total: f64 = mls.0.iter().map(|l| Euclidean.length(l)).sum();
            if total <= 0.0 {
                return Ok(0.0);
            }
            let mut best_dist = f64::INFINITY;
            let mut best_pos = 0.0;
            let mut acc = 0.0;
            for l in &mls.0 {
                let len = Euclidean.length(l);
                let d = Euclidean.distance(l, &pt);
                if d < best_dist {
                    best_dist = d;
                    let frac = l.line_locate_point(&pt).unwrap_or(0.0);
                    best_pos = acc + frac * len;
                }
                acc += len;
            }
            Ok(if normalized { best_pos / total } else { best_pos })
        }
        _ => Err(ScError::Custom {
            kind: "GEOSException".into(),
            message: format!("project requires LineString, got {}", g.geom_type()),
        }),
    }
}

/// R*-tree item storing a geometry index and its 2D bounding envelope.
#[derive(Clone, Debug)]
struct TreeEntry {
    index: usize,
    envelope: AABB<[f64; 2]>,
}

impl RTreeObject for TreeEntry {
    type Envelope = AABB<[f64; 2]>;

    fn envelope(&self) -> Self::Envelope {
        self.envelope
    }
}

/// Pure-Rust spatial index backed by `rstar::RTree` (drop-in replacement for GEOS STRtree).
pub struct StrTree {
    tree: RTree<TreeEntry>,
    geoms: Vec<Geometry>,
    aabbs: Vec<Option<AABB<[f64; 2]>>>,
}

impl StrTree {
    pub fn new(geoms: Vec<Geometry>, _node_capacity: usize) -> ScResult<StrTree> {
        let mut entries = Vec::with_capacity(geoms.len());
        let mut aabbs = Vec::with_capacity(geoms.len());
        for (index, g) in geoms.iter().enumerate() {
            let env = if g.is_empty_raw() { None } else { aabb_of(&g.inner) };
            if let Some(envelope) = env {
                entries.push(TreeEntry { index, envelope });
            }
            aabbs.push(env);
        }
        let tree = RTree::bulk_load(entries);
        Ok(StrTree { tree, geoms, aabbs })
    }

    pub fn geometries(&self) -> &[Geometry] {
        &self.geoms
    }

    pub fn query(&self, g: &Geometry, predicate: Option<Predicate>) -> ScResult<Vec<usize>> {
        if g.is_empty_raw() {
            return Ok(Vec::new());
        }
        let Some((minx, miny, maxx, maxy)) = bounds_opt(&g.inner) else {
            return Ok(Vec::new());
        };
        let query_env = match predicate {
            Some(Predicate::DWithin(d)) => {
                if d < 0.0 || d.is_nan() {
                    return Ok(Vec::new());
                }
                AABB::from_corners([minx - d, miny - d], [maxx + d, maxy + d])
            }
            _ => AABB::from_corners([minx, miny], [maxx, maxy]),
        };
        let candidates: Vec<usize> = self
            .tree
            .locate_in_envelope_intersecting(&query_env)
            .map(|e| e.index)
            .collect();
        let Some(predicate) = predicate else {
            return Ok(candidates);
        };
        let mut out = Vec::with_capacity(candidates.len());
        for index in candidates {
            let t = &self.geoms[index];
            let keep = match predicate {
                Predicate::Intersects => g.intersects(t)?,
                Predicate::Within => g.within(t)?,
                Predicate::Contains => g.contains(t)?,
                Predicate::Covers => g.covers(t)?,
                Predicate::Touches => g.touches(t)?,
                Predicate::DWithin(d) => g.dwithin(t, d)?,
            };
            if keep {
                out.push(index);
            }
        }
        Ok(out)
    }

    pub fn query_many(&self, geoms: &[Geometry], predicate: Option<Predicate>) -> ScResult<Vec<(usize, usize)>> {
        let mut pairs = Vec::new();
        for (i, g) in geoms.iter().enumerate() {
            pairs.extend(self.query(g, predicate)?.into_iter().map(|t| (i, t)));
        }
        Ok(pairs)
    }

    pub fn query_nearest(
        &self,
        geoms: &[Geometry],
        max_distance: Option<f64>,
        exclusive: bool,
        all_matches: bool,
    ) -> ScResult<Vec<(usize, usize, f64)>> {
        let mut rows = Vec::new();
        if self.tree.size() == 0 {
            return Ok(rows);
        }
        for (i, g) in geoms.iter().enumerate() {
            if g.is_empty_raw() {
                continue;
            }
            let Some(q_env) = aabb_of(&g.inner) else {
                continue;
            };
            let mut min_dist = max_distance.filter(|&d| d > 0.0).unwrap_or(f64::INFINITY);
            let mut pairs: Vec<(usize, f64)> = Vec::new();

            // First gather candidate indices with envelope lower bound <= max_distance, sorted by envelope distance.
            let mut cands: Vec<(f64, usize)> = if let Some(max_d) = max_distance.filter(|&d| d > 0.0) {
                let lo = q_env.lower();
                let hi = q_env.upper();
                let expanded = AABB::from_corners([lo[0] - max_d, lo[1] - max_d], [hi[0] + max_d, hi[1] + max_d]);
                self.tree
                    .locate_in_envelope_intersecting(&expanded)
                    .map(|e| (aabb_distance(&q_env, &e.envelope), e.index))
                    .filter(|&(ed, _)| ed <= max_d)
                    .collect()
            } else {
                self.aabbs
                    .iter()
                    .enumerate()
                    .filter_map(|(idx, env)| env.map(|e| (aabb_distance(&q_env, &e), idx)))
                    .collect()
            };
            cands.sort_by(|a, b| a.0.total_cmp(&b.0));

            for (env_d, idx) in cands {
                if env_d > min_dist {
                    break;
                }
                let t = &self.geoms[idx];
                if exclusive && g.equals(t)? {
                    continue;
                }
                let d = Euclidean.distance(&g.inner, &t.inner);
                if let Some(max_d) = max_distance {
                    if max_d > 0.0 && d > max_d {
                        continue;
                    }
                }
                if d < min_dist {
                    min_dist = d;
                    pairs.clear();
                    pairs.push((idx, d));
                } else if (d - min_dist).abs() <= 1e-12 && pairs.first().is_some_and(|&(_, md)| (d - md).abs() <= 1e-12) {
                    pairs.push((idx, d));
                }
            }

            let take = if all_matches { pairs.len() } else { pairs.len().min(1) };
            rows.extend(pairs[..take].iter().map(|(t, d)| (i, *t, *d)));
        }
        Ok(rows)
    }
}

/// R*-tree item for fast prepared `dwithin` checks against a geometry's segments/primitives.
#[derive(Clone, Debug)]
struct PrimEntry {
    kind: PrimKind,
    envelope: AABB<[f64; 2]>,
}

#[derive(Clone, Debug)]
enum PrimKind {
    Segment(Coord, Coord),
    Point(Coord),
}

impl RTreeObject for PrimEntry {
    type Envelope = AABB<[f64; 2]>;

    fn envelope(&self) -> Self::Envelope {
        self.envelope
    }
}

/// Prepared geometry with an R*-tree over its constituent edges/primitives for fast repeated `dwithin` queries.
pub struct Prepared<'a> {
    geometry: &'a Geometry,
    aabb: Option<AABB<[f64; 2]>>,
    prim_tree: Option<RTree<PrimEntry>>,
    has_polygons: bool,
}

impl<'a> Prepared<'a> {
    pub fn new(geometry: &'a Geometry) -> ScResult<Prepared<'a>> {
        let aabb = if geometry.is_empty_raw() {
            None
        } else {
            aabb_of(&geometry.inner)
        };
        let mut polys = Vec::new();
        collect_polygons(&geometry.inner, &mut polys);
        let has_polygons = !polys.is_empty();

        // Build segment/point R*-tree for fast dwithin on large MultiLineStrings (e.g. toolpaths).
        let mut segs = Vec::new();
        let mut pts = Vec::new();
        collect_segments_and_points(&geometry.inner, &mut segs, &mut pts);
        let prim_tree = if segs.len() + pts.len() >= 16 {
            let mut items = Vec::with_capacity(segs.len() + pts.len());
            for (a, b) in segs {
                items.push(PrimEntry {
                    kind: PrimKind::Segment(a, b),
                    envelope: AABB::from_corners([a.0.min(b.0), a.1.min(b.1)], [a.0.max(b.0), a.1.max(b.1)]),
                });
            }
            for p in pts {
                items.push(PrimEntry {
                    kind: PrimKind::Point(p),
                    envelope: AABB::from_point([p.0, p.1]),
                });
            }
            Some(RTree::bulk_load(items))
        } else {
            None
        };

        Ok(Prepared {
            geometry,
            aabb,
            prim_tree,
            has_polygons,
        })
    }

    pub fn dwithin(&self, other: &Geometry, dist: f64) -> ScResult<bool> {
        if dist < 0.0 || dist.is_nan() || other.is_empty_raw() {
            return Ok(false);
        }
        let Some(ref my_aabb) = self.aabb else {
            return Ok(false);
        };
        let Some(other_aabb) = aabb_of(&other.inner) else {
            return Ok(false);
        };
        if aabb_distance(my_aabb, &other_aabb) > dist {
            return Ok(false);
        }
        // Fast indexed path when self is a large line/point geometry (like a milling toolpath).
        if let Some(ref tree) = self.prim_tree {
            if !self.has_polygons {
                let lo = other_aabb.lower();
                let hi = other_aabb.upper();
                let query = AABB::from_corners([lo[0] - dist, lo[1] - dist], [hi[0] + dist, hi[1] + dist]);
                for entry in tree.locate_in_envelope_intersecting(&query) {
                    let g_prim = match entry.kind {
                        PrimKind::Segment(a, b) => GeoGeom::LineString(LineString::new(vec![
                            GeoCoord { x: a.0, y: a.1 },
                            GeoCoord { x: b.0, y: b.1 },
                        ])),
                        PrimKind::Point(p) => GeoGeom::Point(Point::new(p.0, p.1)),
                    };
                    if Euclidean.distance(&g_prim, &other.inner) <= dist {
                        return Ok(true);
                    }
                }
                return Ok(false);
            }
        }
        Ok(Euclidean.distance(&self.geometry.inner, &other.inner) <= dist)
    }
}

// Keep unused imports clean if needed.
#[allow(dead_code)]
fn _keep_helpers(_: &Geometry) {
    let _ = (collect_lines, collect_points, wrap_multipolygon);
}
