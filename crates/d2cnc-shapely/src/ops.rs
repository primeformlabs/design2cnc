//! Pure-Rust 2D boolean operations, buffering, validity repair, line merging,
//! single-sided curve offsetting, and polygonization.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

use cavalier_contours::polyline::{PlineSource, PlineSourceMut, Polyline as CcPolyline};
use clipper2_rust::{inflate_paths_d, union_subjects_d, EndType, FillRule, JoinType, PathD, PointD};
use geo::algorithm::bool_ops::{BooleanOps, unary_union as geo_unary_union};
use geo::algorithm::buffer::{Buffer, BufferStyle, LineCap, LineJoin};
use geo::algorithm::orient::{Direction, Orient};
use geo::{
    Area, BoundingRect, Coord as GeoCoord, Geometry as GeoGeom, Intersects, LineString, MakeValid,
    MultiLineString, MultiPoint, MultiPolygon, Point, Polygon, Relate, Validation,
};
use sc_py::ScResult;

use crate::{Cap, Coord, Geometry, Join};

/// Ensure a polygon has standard OGC winding (CCW exterior, CW interiors).
pub(crate) fn orient_poly(p: &Polygon<f64>) -> Polygon<f64> {
    if p.exterior().0.len() < 4 {
        return p.clone();
    }
    p.orient(Direction::Default)
}

/// Extract all non-empty polygons from any geometry, oriented for OGC boolean ops.
pub(crate) fn collect_polygons(g: &GeoGeom<f64>, out: &mut Vec<Polygon<f64>>) {
    match g {
        GeoGeom::Polygon(p) => {
            if p.exterior().0.len() >= 4 {
                out.push(orient_poly(p));
            }
        }
        GeoGeom::MultiPolygon(mp) => {
            for p in &mp.0 {
                if p.exterior().0.len() >= 4 {
                    out.push(orient_poly(p));
                }
            }
        }
        GeoGeom::GeometryCollection(gc) => {
            for part in &gc.0 {
                collect_polygons(part, out);
            }
        }
        _ => {}
    }
}

/// Extract all non-empty line strings from any geometry.
pub(crate) fn collect_lines(g: &GeoGeom<f64>, out: &mut Vec<LineString<f64>>) {
    match g {
        GeoGeom::LineString(ls) => {
            if ls.0.len() >= 2 {
                out.push(ls.clone());
            }
        }
        GeoGeom::MultiLineString(mls) => {
            for ls in &mls.0 {
                if ls.0.len() >= 2 {
                    out.push(ls.clone());
                }
            }
        }
        GeoGeom::GeometryCollection(gc) => {
            for part in &gc.0 {
                collect_lines(part, out);
            }
        }
        _ => {}
    }
}

/// Extract all points from any geometry.
pub(crate) fn collect_points(g: &GeoGeom<f64>, out: &mut Vec<Point<f64>>) {
    match g {
        GeoGeom::Point(pt) => {
            if pt.x().is_finite() && pt.y().is_finite() {
                out.push(*pt);
            }
        }
        GeoGeom::MultiPoint(mp) => {
            for pt in &mp.0 {
                if pt.x().is_finite() && pt.y().is_finite() {
                    out.push(*pt);
                }
            }
        }
        GeoGeom::GeometryCollection(gc) => {
            for part in &gc.0 {
                collect_points(part, out);
            }
        }
        _ => {}
    }
}

/// Collapse a MultiPolygon following Shapely's convention (0 -> empty Polygon, 1 -> Polygon, N -> MultiPolygon).
/// Marks the result as `validated = true` (caller guarantees valid, non-overlapping polygons).
pub(crate) fn wrap_multipolygon(mp: MultiPolygon<f64>) -> Geometry {
    let valid: Vec<Polygon<f64>> = mp
        .0
        .into_iter()
        .filter(|p| p.exterior().0.len() >= 4 && p.unsigned_area() > 0.0)
        .map(|p| orient_poly(&p))
        .collect();
    match valid.len() {
        0 => Geometry::empty_polygon_raw(),
        1 => Geometry::from_geo_validated(GeoGeom::Polygon(valid.into_iter().next().unwrap())),
        _ => Geometry::from_geo_validated(GeoGeom::MultiPolygon(MultiPolygon(valid))),
    }
}

/// Same as `wrap_multipolygon`, but leaves `validated = false` when multiple polygons are present
/// (e.g. `geo::Buffer` outputs where buffered rings may overlap and require unioning).
fn wrap_buffered_multipolygon(mp: MultiPolygon<f64>) -> Geometry {
    let mut g = wrap_multipolygon(mp);
    if matches!(g.inner, GeoGeom::MultiPolygon(_)) {
        g.validated = false;
    }
    g
}

/// Collapse a MultiLineString following Shapely's convention.
pub(crate) fn wrap_multilinestring(mls: MultiLineString<f64>) -> Geometry {
    let valid: Vec<LineString<f64>> = mls
        .0
        .into_iter()
        .filter(|ls| ls.0.len() >= 2)
        .collect();
    match valid.len() {
        0 => Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))),
        1 => Geometry::from_geo(GeoGeom::LineString(valid.into_iter().next().unwrap())),
        _ => Geometry::from_geo(GeoGeom::MultiLineString(MultiLineString(valid))),
    }
}

fn wrap_multipoint(pts: Vec<Point<f64>>) -> Geometry {
    match pts.len() {
        0 => Geometry::from_geo(GeoGeom::GeometryCollection(geo::GeometryCollection(vec![]))),
        1 => Geometry::from_geo(GeoGeom::Point(pts[0])),
        _ => Geometry::from_geo(GeoGeom::MultiPoint(MultiPoint(pts))),
    }
}

fn combine_results(mut parts: Vec<Geometry>) -> Geometry {
    parts.retain(|g| !g.is_empty_raw());
    match parts.len() {
        0 => Geometry::from_geo(GeoGeom::GeometryCollection(geo::GeometryCollection(vec![]))),
        1 => parts.into_iter().next().unwrap(),
        _ => {
            let mut flat = Vec::new();
            for p in parts {
                match p.inner {
                    GeoGeom::GeometryCollection(gc) => flat.extend(gc.0),
                    other => flat.push(other),
                }
            }
            Geometry::from_geo(GeoGeom::GeometryCollection(geo::GeometryCollection(flat)))
        }
    }
}

/// Fast check whether a single polygon is a non-degenerate triangle (always OGC-valid with no holes).
#[inline]
fn is_simple_valid_triangle(p: &Polygon<f64>) -> bool {
    p.interiors().is_empty() && p.exterior().0.len() == 4 && p.unsigned_area() > 0.0
}

/// Repair a potentially invalid polygon/multipolygon into a valid MultiPolygon.
pub(crate) fn repair_multipolygon(mp: &MultiPolygon<f64>) -> MultiPolygon<f64> {
    if mp.0.is_empty() {
        return MultiPolygon(vec![]);
    }
    // Fast path: single already-valid polygon.
    if mp.0.len() == 1 && (is_simple_valid_triangle(&mp.0[0]) || mp.0[0].is_valid()) {
        let p = orient_poly(&mp.0[0]);
        return if p.unsigned_area() > 0.0 {
            MultiPolygon(vec![p])
        } else {
            MultiPolygon(vec![])
        };
    }
    // Repair each individual polygon if needed, then union them cleanly.
    let mut repaired: Vec<Polygon<f64>> = Vec::with_capacity(mp.0.len());
    for p in &mp.0 {
        if p.exterior().0.len() < 4 {
            continue;
        }
        if is_simple_valid_triangle(p) {
            repaired.push(orient_poly(p));
        } else if p.is_valid() {
            let op = orient_poly(p);
            if op.unsigned_area() > 0.0 {
                repaired.push(op);
            }
        } else if let Ok(fixed) = p.make_valid() {
            for fp in fixed.0 {
                let op = orient_poly(&fp);
                if op.unsigned_area() > 0.0 {
                    repaired.push(op);
                }
            }
        } else {
            // Fallback: clipper2-rust union with EvenOdd repairs self-intersections robustly.
            let mut paths: Vec<PathD> = Vec::new();
            let ring_to_path = |ls: &LineString<f64>| -> PathD {
                let mut pts: Vec<PointD> = ls.0.iter().map(|c| PointD::new(c.x, c.y)).collect();
                if pts.len() > 1 && pts.first() == pts.last() {
                    pts.pop();
                }
                pts
            };
            paths.push(ring_to_path(p.exterior()));
            for h in p.interiors() {
                paths.push(ring_to_path(h));
            }
            let fixed = union_subjects_d(&paths, FillRule::EvenOdd, 6);
            repaired.extend(clipper_paths_to_polygons(&fixed));
        }
    }
    if repaired.is_empty() {
        return MultiPolygon(vec![]);
    }
    if repaired.len() == 1 {
        return MultiPolygon(repaired);
    }
    union_valid_polygons(&repaired)
}

/// Union a slice of already-oriented valid polygons.
/// For multi-polygon batches (>= 4 polygons, e.g. mesh-triangle or wall-capsule footprints), uses
/// `clipper2-rust`'s integer-snapped Vatti sweep (`FillRule::NonZero`, 1e-6 mm precision),
/// avoiding pathological hangs in `i_overlay` when overlapping thin arcs coincide.
fn union_valid_polygons(polys: &[Polygon<f64>]) -> MultiPolygon<f64> {
    if polys.is_empty() {
        return MultiPolygon(vec![]);
    }
    if polys.len() == 1 {
        return MultiPolygon(vec![polys[0].clone()]);
    }
    if polys.len() >= 4 {
        let mut paths: Vec<PathD> = Vec::with_capacity(polys.len());
        let mut max_abs = 0.0_f64;
        let mut push_ring = |ls: &LineString<f64>| {
            let mut pts: Vec<PointD> = Vec::with_capacity(ls.0.len());
            for c in &ls.0 {
                max_abs = max_abs.max(c.x.abs()).max(c.y.abs());
                pts.push(PointD::new(c.x, c.y));
            }
            if pts.len() > 1 && pts.first() == pts.last() {
                pts.pop();
            }
            if pts.len() >= 3 {
                paths.push(pts);
            }
        };
        for p in polys {
            let op = orient_poly(p);
            push_ring(op.exterior());
            for h in op.interiors() {
                push_ring(h);
            }
        }
        if !paths.is_empty() && max_abs.is_finite() && max_abs <= 1e7 {
            let merged = union_subjects_d(&paths, FillRule::NonZero, 6);
            return MultiPolygon(clipper_paths_to_polygons(&merged));
        }
    }
    geo_unary_union(polys)
}

fn clipper_paths_to_polygons(paths: &[PathD]) -> Vec<Polygon<f64>> {
    let mut exteriors: Vec<LineString<f64>> = Vec::new();
    let mut holes: Vec<LineString<f64>> = Vec::new();
    for path in paths {
        if path.len() < 3 {
            continue;
        }
        let mut coords: Vec<GeoCoord<f64>> = path.iter().map(|p| GeoCoord { x: p.x, y: p.y }).collect();
        if coords.first() != coords.last() {
            coords.push(coords[0]);
        }
        let ls = LineString::new(coords);
        let poly = Polygon::new(ls.clone(), vec![]);
        if poly.signed_area() >= 0.0 {
            exteriors.push(ls);
        } else {
            holes.push(ls);
        }
    }
    let mut out: Vec<Polygon<f64>> = exteriors
        .into_iter()
        .map(|ext| Polygon::new(ext, vec![]))
        .collect();
    let bboxes: Vec<Option<(f64, f64, f64, f64)>> = out
        .iter()
        .map(|p| p.bounding_rect().map(|r| (r.min().x, r.min().y, r.max().x, r.max().y)))
        .collect();
    let areas: Vec<f64> = out.iter().map(|p| p.unsigned_area()).collect();
    for hole in holes {
        if let Some(first) = hole.0.first().copied() {
            let pt = Point(first);
            let mut best: Option<(usize, f64)> = None;
            for (i, poly) in out.iter().enumerate() {
                if let Some((x0, y0, x1, y1)) = bboxes[i] {
                    if first.x < x0 || first.x > x1 || first.y < y0 || first.y > y1 {
                        continue;
                    }
                }
                if poly.intersects(&pt) {
                    let area = areas[i];
                    if best.is_none_or(|(_, a)| area < a) {
                        best = Some((i, area));
                    }
                }
            }
            if let Some((idx, _)) = best {
                out[idx].interiors_push(hole);
            }
        }
    }
    out.into_iter().map(|p| orient_poly(&p)).collect()
}

pub(crate) fn make_valid(g: &Geometry) -> ScResult<Geometry> {
    match &g.inner {
        GeoGeom::Polygon(p) => {
            if p.exterior().0.len() < 4 {
                return Ok(Geometry::empty_polygon_raw());
            }
            let fixed = repair_multipolygon(&MultiPolygon(vec![p.clone()]));
            Ok(wrap_multipolygon(fixed))
        }
        GeoGeom::MultiPolygon(mp) => {
            let fixed = repair_multipolygon(mp);
            Ok(wrap_multipolygon(fixed))
        }
        GeoGeom::GeometryCollection(gc) => {
            let mut parts = Vec::with_capacity(gc.0.len());
            for item in &gc.0 {
                parts.push(make_valid(&Geometry::from_geo(item.clone()))?);
            }
            Ok(combine_results(parts))
        }
        _ => Ok(g.clone()),
    }
}

fn to_valid_mp_geom(g: &Geometry) -> MultiPolygon<f64> {
    if g.validated {
        match &g.inner {
            GeoGeom::Polygon(p) => {
                if p.exterior().0.len() >= 4 {
                    return MultiPolygon(vec![p.clone()]);
                }
                return MultiPolygon(vec![]);
            }
            GeoGeom::MultiPolygon(mp) => return mp.clone(),
            _ => {}
        }
    }
    to_valid_mp(&g.inner)
}

fn to_valid_mp(g: &GeoGeom<f64>) -> MultiPolygon<f64> {
    let mut polys = Vec::new();
    collect_polygons(g, &mut polys);
    repair_multipolygon(&MultiPolygon(polys))
}

fn has_polys(g: &GeoGeom<f64>) -> bool {
    match g {
        GeoGeom::Polygon(p) => p.exterior().0.len() >= 4,
        GeoGeom::MultiPolygon(mp) => mp.0.iter().any(|p| p.exterior().0.len() >= 4),
        GeoGeom::GeometryCollection(gc) => gc.0.iter().any(has_polys),
        _ => false,
    }
}

fn has_lines(g: &GeoGeom<f64>) -> bool {
    match g {
        GeoGeom::LineString(ls) => ls.0.len() >= 2,
        GeoGeom::MultiLineString(mls) => mls.0.iter().any(|ls| ls.0.len() >= 2),
        GeoGeom::GeometryCollection(gc) => gc.0.iter().any(has_lines),
        _ => false,
    }
}

fn has_points(g: &GeoGeom<f64>) -> bool {
    match g {
        GeoGeom::Point(pt) => pt.x().is_finite() && pt.y().is_finite(),
        GeoGeom::MultiPoint(mp) => mp.0.iter().any(|pt| pt.x().is_finite() && pt.y().is_finite()),
        GeoGeom::GeometryCollection(gc) => gc.0.iter().any(has_points),
        _ => false,
    }
}

/// Strictly disjoint AABBs (with zero overlap even on boundaries).
#[inline]
fn bounds_strictly_disjoint(a: &GeoGeom<f64>, b: &GeoGeom<f64>) -> bool {
    if let (Some((ax0, ay0, ax1, ay1)), Some((bx0, by0, bx1, by1))) =
        (crate::metrics::bounds_opt(a), crate::metrics::bounds_opt(b))
    {
        ax1 < bx0 || bx1 < ax0 || ay1 < by0 || by1 < ay0
    } else {
        false
    }
}

pub(crate) fn union(a: &Geometry, b: &Geometry) -> ScResult<Geometry> {
    if a.is_empty_raw() {
        return Ok(b.clone());
    }
    if b.is_empty_raw() {
        return Ok(a.clone());
    }
    let a_poly = has_polys(&a.inner);
    let b_poly = has_polys(&b.inner);
    let a_line = has_lines(&a.inner);
    let b_line = has_lines(&b.inner);
    let a_pt = has_points(&a.inner);
    let b_pt = has_points(&b.inner);

    if (a_poly || b_poly) && !a_line && !b_line && !a_pt && !b_pt {
        let mp_a = to_valid_mp_geom(a);
        let mp_b = to_valid_mp_geom(b);
        return Ok(wrap_multipolygon(mp_a.union(&mp_b)));
    }

    let mut results = Vec::new();
    let poly_union = if a_poly || b_poly {
        let mp_a = to_valid_mp_geom(a);
        let mp_b = to_valid_mp_geom(b);
        let u = mp_a.union(&mp_b);
        if !u.0.is_empty() {
            results.push(wrap_multipolygon(u.clone()));
        }
        Some(u)
    } else {
        None
    };

    if a_line || b_line {
        let mut lines = Vec::new();
        collect_lines(&a.inner, &mut lines);
        collect_lines(&b.inner, &mut lines);
        let mls = if let Some(ref pu) = poly_union {
            pu.clip(&MultiLineString(lines), true)
        } else {
            MultiLineString(lines)
        };
        if !mls.0.is_empty() {
            results.push(wrap_multilinestring(mls));
        }
    }

    if a_pt || b_pt {
        let mut pts = Vec::new();
        collect_points(&a.inner, &mut pts);
        collect_points(&b.inner, &mut pts);
        let kept: Vec<Point<f64>> = pts
            .into_iter()
            .filter(|pt| {
                poly_union
                    .as_ref()
                    .is_none_or(|pu| !pu.relate(pt).is_covers())
            })
            .collect();
        if !kept.is_empty() {
            results.push(wrap_multipoint(kept));
        }
    }

    Ok(combine_results(results))
}

pub(crate) fn unary_union(geoms: &[Geometry]) -> ScResult<Geometry> {
    let mut validated_polys: Vec<Polygon<f64>> = Vec::new();
    let mut unvalidated_polys: Vec<Polygon<f64>> = Vec::new();
    let mut lines: Vec<LineString<f64>> = Vec::new();
    let mut pts: Vec<Point<f64>> = Vec::new();
    let mut non_empty_count = 0usize;
    let mut single_validated_idx: Option<usize> = None;

    for (idx, g) in geoms.iter().enumerate() {
        if g.is_empty_raw() {
            continue;
        }
        non_empty_count += 1;
        if g.validated {
            match &g.inner {
                GeoGeom::Polygon(p) if p.exterior().0.len() >= 4 => {
                    validated_polys.push(p.clone());
                    single_validated_idx = Some(idx);
                    continue;
                }
                GeoGeom::MultiPolygon(mp) => {
                    validated_polys.extend(mp.0.iter().cloned());
                    single_validated_idx = Some(idx);
                    continue;
                }
                _ => {}
            }
        }
        collect_polygons(&g.inner, &mut unvalidated_polys);
        collect_lines(&g.inner, &mut lines);
        collect_points(&g.inner, &mut pts);
    }

    if validated_polys.is_empty() && unvalidated_polys.is_empty() && lines.is_empty() && pts.is_empty() {
        return Ok(Geometry::from_geo(GeoGeom::GeometryCollection(
            geo::GeometryCollection(vec![]),
        )));
    }

    if non_empty_count == 1 && unvalidated_polys.is_empty() && lines.is_empty() && pts.is_empty() {
        if let Some(idx) = single_validated_idx {
            return Ok(geoms[idx].clone());
        }
    }

    let merge_polys = |mut validated_polys: Vec<Polygon<f64>>, unvalidated_polys: Vec<Polygon<f64>>| -> MultiPolygon<f64> {
        if !unvalidated_polys.is_empty() {
            if validated_polys.is_empty() {
                return repair_multipolygon(&MultiPolygon(unvalidated_polys));
            }
            let repaired = repair_multipolygon(&MultiPolygon(unvalidated_polys));
            validated_polys.extend(repaired.0);
        }
        union_valid_polygons(&validated_polys)
    };

    if (!validated_polys.is_empty() || !unvalidated_polys.is_empty()) && lines.is_empty() && pts.is_empty() {
        let merged = merge_polys(validated_polys, unvalidated_polys);
        return Ok(wrap_multipolygon(merged));
    }

    let mut results = Vec::new();
    let poly_union = if !validated_polys.is_empty() || !unvalidated_polys.is_empty() {
        let u = merge_polys(validated_polys, unvalidated_polys);
        if !u.0.is_empty() {
            results.push(wrap_multipolygon(u.clone()));
        }
        Some(u)
    } else {
        None
    };

    if !lines.is_empty() {
        let noded = node_lines(&lines);
        let mls = if let Some(ref pu) = poly_union {
            pu.clip(&MultiLineString(noded), true)
        } else {
            MultiLineString(noded)
        };
        if !mls.0.is_empty() {
            results.push(wrap_multilinestring(mls));
        }
    }

    if !pts.is_empty() {
        let kept: Vec<Point<f64>> = pts
            .into_iter()
            .filter(|pt| {
                poly_union
                    .as_ref()
                    .is_none_or(|pu| !pu.relate(pt).is_covers())
            })
            .collect();
        if !kept.is_empty() {
            results.push(wrap_multipoint(kept));
        }
    }

    Ok(combine_results(results))
}

pub(crate) fn intersection(a: &Geometry, b: &Geometry) -> ScResult<Geometry> {
    if a.is_empty_raw() || b.is_empty_raw() {
        return Ok(Geometry::empty_polygon_raw());
    }
    let a_poly = has_polys(&a.inner);
    let b_poly = has_polys(&b.inner);
    let a_line = has_lines(&a.inner);
    let b_line = has_lines(&b.inner);
    let a_pt = has_points(&a.inner);
    let b_pt = has_points(&b.inner);

    // Pure Polygon ∩ Polygon
    if a_poly && b_poly && !a_line && !b_line && !a_pt && !b_pt {
        if bounds_strictly_disjoint(&a.inner, &b.inner) {
            return Ok(Geometry::empty_polygon_raw());
        }
        let mp_a = to_valid_mp_geom(a);
        let mp_b = to_valid_mp_geom(b);
        return Ok(wrap_multipolygon(mp_a.intersection(&mp_b)));
    }

    // Pure Polygon ∩ Line or Line ∩ Polygon
    if a_poly && b_line && !a_line && !b_poly && !a_pt && !b_pt {
        if bounds_strictly_disjoint(&a.inner, &b.inner) {
            return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
        }
        let mp = to_valid_mp_geom(a);
        let mut ls = Vec::new();
        collect_lines(&b.inner, &mut ls);
        return Ok(wrap_multilinestring(mp.clip(&MultiLineString(ls), false)));
    }
    if b_poly && a_line && !b_line && !a_poly && !a_pt && !b_pt {
        if bounds_strictly_disjoint(&a.inner, &b.inner) {
            return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
        }
        let mp = to_valid_mp_geom(b);
        let mut ls = Vec::new();
        collect_lines(&a.inner, &mut ls);
        return Ok(wrap_multilinestring(mp.clip(&MultiLineString(ls), false)));
    }

    let mut results = Vec::new();
    let mp_a = if a_poly { Some(to_valid_mp_geom(a)) } else { None };
    let mp_b = if b_poly { Some(to_valid_mp_geom(b)) } else { None };

    if let (Some(pa), Some(pb)) = (&mp_a, &mp_b) {
        let inter = pa.intersection(pb);
        if !inter.0.is_empty() {
            results.push(wrap_multipolygon(inter));
        }
    }

    let mut lines_a = Vec::new();
    let mut lines_b = Vec::new();
    if a_line {
        collect_lines(&a.inner, &mut lines_a);
    }
    if b_line {
        collect_lines(&b.inner, &mut lines_b);
    }

    if let Some(pa) = &mp_a {
        if !lines_b.is_empty() {
            let clipped = pa.clip(&MultiLineString(lines_b.clone()), false);
            if !clipped.0.is_empty() {
                results.push(wrap_multilinestring(clipped));
            }
        }
    }
    if let Some(pb) = &mp_b {
        if !lines_a.is_empty() {
            let clipped = pb.clip(&MultiLineString(lines_a.clone()), false);
            if !clipped.0.is_empty() {
                results.push(wrap_multilinestring(clipped));
            }
        }
    }

    // Line ∩ Line
    if !lines_a.is_empty() && !lines_b.is_empty() {
        let (seg_overlaps, pt_crossings) = intersect_linestrings(&lines_a, &lines_b);
        if !seg_overlaps.is_empty() {
            results.push(wrap_multilinestring(MultiLineString(seg_overlaps)));
        }
        if !pt_crossings.is_empty() {
            results.push(wrap_multipoint(pt_crossings));
        }
    }

    // Point intersections
    if a_pt {
        let mut pts = Vec::new();
        collect_points(&a.inner, &mut pts);
        let kept: Vec<Point<f64>> = pts
            .into_iter()
            .filter(|pt| b.inner.relate(pt).is_intersects())
            .collect();
        if !kept.is_empty() {
            results.push(wrap_multipoint(kept));
        }
    }
    if b_pt {
        let mut pts = Vec::new();
        collect_points(&b.inner, &mut pts);
        let kept: Vec<Point<f64>> = pts
            .into_iter()
            .filter(|pt| a.inner.relate(pt).is_intersects())
            .collect();
        if !kept.is_empty() {
            results.push(wrap_multipoint(kept));
        }
    }

    Ok(combine_results(results))
}

pub(crate) fn difference(a: &Geometry, b: &Geometry) -> ScResult<Geometry> {
    if a.is_empty_raw() {
        return Ok(a.clone());
    }
    if b.is_empty_raw() {
        return Ok(a.clone());
    }
    let a_poly = has_polys(&a.inner);
    let b_poly = has_polys(&b.inner);
    let a_line = has_lines(&a.inner);
    let a_pt = has_points(&a.inner);

    // Pure Polygon \ Polygon
    if a_poly && b_poly && !a_line && !a_pt {
        if bounds_strictly_disjoint(&a.inner, &b.inner) {
            return if a.validated {
                Ok(a.clone())
            } else {
                Ok(wrap_multipolygon(to_valid_mp_geom(a)))
            };
        }
        let mp_a = to_valid_mp_geom(a);
        let mp_b = to_valid_mp_geom(b);
        return Ok(wrap_multipolygon(mp_a.difference(&mp_b)));
    }

    // Pure Line \ Polygon
    if a_line && b_poly && !a_poly && !a_pt {
        if bounds_strictly_disjoint(&a.inner, &b.inner) {
            return Ok(a.clone());
        }
        let mp_b = to_valid_mp_geom(b);
        let mut ls = Vec::new();
        collect_lines(&a.inner, &mut ls);
        return Ok(wrap_multilinestring(mp_b.clip(&MultiLineString(ls), true)));
    }

    let mut results = Vec::new();
    let mp_b = if b_poly { Some(to_valid_mp_geom(b)) } else { None };

    if a_poly {
        let mp_a = to_valid_mp_geom(a);
        let diff = match &mp_b {
            Some(pb) => mp_a.difference(pb),
            None => mp_a,
        };
        if !diff.0.is_empty() {
            results.push(wrap_multipolygon(diff));
        }
    }

    if a_line {
        let mut ls = Vec::new();
        collect_lines(&a.inner, &mut ls);
        let diff_lines = match &mp_b {
            Some(pb) => pb.clip(&MultiLineString(ls), true),
            None => MultiLineString(ls),
        };
        if !diff_lines.0.is_empty() {
            results.push(wrap_multilinestring(diff_lines));
        }
    }

    if a_pt {
        let mut pts = Vec::new();
        collect_points(&a.inner, &mut pts);
        let kept: Vec<Point<f64>> = pts
            .into_iter()
            .filter(|pt| !b.inner.relate(pt).is_intersects())
            .collect();
        if !kept.is_empty() {
            results.push(wrap_multipoint(kept));
        }
    }

    Ok(combine_results(results))
}

pub(crate) fn symmetric_difference(a: &Geometry, b: &Geometry) -> ScResult<Geometry> {
    if a.is_empty_raw() {
        return Ok(b.clone());
    }
    if b.is_empty_raw() {
        return Ok(a.clone());
    }
    let a_poly = has_polys(&a.inner);
    let b_poly = has_polys(&b.inner);
    if a_poly && b_poly && !has_lines(&a.inner) && !has_lines(&b.inner) && !has_points(&a.inner) && !has_points(&b.inner) {
        let mp_a = to_valid_mp_geom(a);
        let mp_b = to_valid_mp_geom(b);
        return Ok(wrap_multipolygon(mp_a.xor(&mp_b)));
    }
    let d1 = difference(a, b)?;
    let d2 = difference(b, a)?;
    union(&d1, &d2)
}

fn buffer_style(distance: f64, quad_segs: i32, cap: Cap, join: Join, mitre_limit: f64) -> BufferStyle<f64> {
    let q = quad_segs.max(1) as f64;
    let round_angle = (PI / (2.0 * q)).clamp(0.01 * PI, 0.25 * PI);
    let line_cap = match cap {
        Cap::Round => LineCap::Round(round_angle),
        Cap::Flat => LineCap::Butt,
        Cap::Square => LineCap::Square,
    };
    let line_join = match join {
        Join::Round => LineJoin::Round(round_angle),
        Join::Bevel => LineJoin::Bevel,
        Join::Mitre => {
            let ratio = mitre_limit.max(1.0);
            let min_angle = 2.0 * (1.0 / ratio).asin();
            LineJoin::Miter(min_angle.clamp(0.01 * PI, 0.99 * PI))
        }
    };
    BufferStyle::new(distance)
        .line_cap(line_cap)
        .line_join(line_join)
}

fn point_circle(x: f64, y: f64, radius: f64, quad_segs: i32, cap: Cap) -> Geometry {
    if radius <= 0.0 || !x.is_finite() || !y.is_finite() {
        return Geometry::empty_polygon_raw();
    }
    match cap {
        Cap::Flat => Geometry::empty_polygon_raw(),
        Cap::Square => {
            let ring = vec![
                GeoCoord { x: x + radius, y: y - radius },
                GeoCoord { x: x + radius, y: y + radius },
                GeoCoord { x: x - radius, y: y + radius },
                GeoCoord { x: x - radius, y: y - radius },
                GeoCoord { x: x + radius, y: y - radius },
            ];
            Geometry::from_geo_validated(GeoGeom::Polygon(Polygon::new(LineString::new(ring), vec![])))
        }
        Cap::Round => {
            let n = (quad_segs.max(1) as usize) * 4;
            let mut coords = Vec::with_capacity(n + 1);
            for i in 0..n {
                let theta = 2.0 * PI * (i as f64) / (n as f64);
                coords.push(GeoCoord {
                    x: x + radius * theta.cos(),
                    y: y + radius * theta.sin(),
                });
            }
            coords.push(coords[0]);
            Geometry::from_geo_validated(GeoGeom::Polygon(Polygon::new(LineString::new(coords), vec![])))
        }
    }
}

/// Buffer paths via `clipper2-rust` (`inflate_paths_d`, 1e-6 mm precision), returning `None` if
/// coordinates exceed safe i64 scaling range so caller can fall back to `geo::Buffer`.
fn clipper_buffer_paths(
    paths: &Vec<PathD>,
    distance: f64,
    quad_segs: i32,
    cap: Cap,
    join: Join,
    mitre_limit: f64,
    is_polygon: bool,
) -> Option<Geometry> {
    if paths.is_empty() {
        return Some(Geometry::empty_polygon_raw());
    }
    let mut max_abs = distance.abs();
    for path in paths {
        for p in path {
            if !(p.x.is_finite() && p.y.is_finite()) {
                return None;
            }
            max_abs = max_abs.max(p.x.abs()).max(p.y.abs());
        }
    }
    if max_abs > 1e7 {
        return None;
    }
    let jt = match join {
        Join::Round => JoinType::Round,
        Join::Mitre => JoinType::Miter,
        Join::Bevel => JoinType::Bevel,
    };
    let et = if is_polygon {
        EndType::Polygon
    } else {
        match cap {
            Cap::Round => EndType::Round,
            Cap::Flat => EndType::Butt,
            Cap::Square => EndType::Square,
        }
    };
    let q = quad_segs.max(1) as f64;
    let arc_tol = (distance.abs() * (1.0 - (PI / (4.0 * q)).cos())).max(1e-6);
    let out_paths = inflate_paths_d(paths, distance, jt, et, mitre_limit.max(1.0), 6, arc_tol);
    let polys = clipper_paths_to_polygons(&out_paths);
    Some(wrap_multipolygon(MultiPolygon(polys)))
}

pub(crate) fn buffer(g: &Geometry, distance: f64, quad_segs: i32, cap: Cap, join: Join, mitre_limit: f64) -> ScResult<Geometry> {
    if g.is_empty_raw() || !distance.is_finite() {
        return Ok(Geometry::empty_polygon_raw());
    }
    if distance == 0.0 {
        let mp = to_valid_mp_geom(g);
        return Ok(wrap_multipolygon(mp));
    }
    let style = buffer_style(distance, quad_segs, cap, join, mitre_limit);
    match &g.inner {
        GeoGeom::Point(pt) => Ok(point_circle(pt.x(), pt.y(), distance, quad_segs, cap)),
        GeoGeom::MultiPoint(mp) => {
            if distance <= 0.0 {
                return Ok(Geometry::empty_polygon_raw());
            }
            let circles: Vec<Geometry> = mp
                .0
                .iter()
                .map(|p| point_circle(p.x(), p.y(), distance, quad_segs, cap))
                .collect();
            unary_union(&circles)
        }
        GeoGeom::LineString(ls) => {
            if distance <= 0.0 {
                return Ok(Geometry::empty_polygon_raw());
            }
            let path: PathD = ls.0.iter().map(|c| PointD::new(c.x, c.y)).collect();
            if path.len() >= 2 {
                let paths = vec![path];
                if let Some(res) = clipper_buffer_paths(&paths, distance, quad_segs, cap, join, mitre_limit, false) {
                    return Ok(res);
                }
            }
            let mp = ls.buffer_with_style(style);
            Ok(wrap_buffered_multipolygon(mp))
        }
        GeoGeom::MultiLineString(mls) => {
            if distance <= 0.0 {
                return Ok(Geometry::empty_polygon_raw());
            }
            let paths: Vec<PathD> = mls
                .0
                .iter()
                .filter(|ls| ls.0.len() >= 2)
                .map(|ls| ls.0.iter().map(|c| PointD::new(c.x, c.y)).collect())
                .collect();
            if let Some(res) = clipper_buffer_paths(&paths, distance, quad_segs, cap, join, mitre_limit, false) {
                return Ok(res);
            }
            let mp = mls.buffer_with_style(style);
            Ok(wrap_buffered_multipolygon(mp))
        }
        GeoGeom::Polygon(_) | GeoGeom::MultiPolygon(_) => {
            let valid = to_valid_mp_geom(g);
            if valid.0.is_empty() {
                return Ok(Geometry::empty_polygon_raw());
            }
            let mut paths: Vec<PathD> = Vec::with_capacity(valid.0.len());
            let push_ring = |ls: &LineString<f64>, paths: &mut Vec<PathD>| {
                let mut pts: Vec<PointD> = ls.0.iter().map(|c| PointD::new(c.x, c.y)).collect();
                if pts.len() > 1 && pts.first() == pts.last() {
                    pts.pop();
                }
                if pts.len() >= 3 {
                    paths.push(pts);
                }
            };
            for p in &valid.0 {
                let op = orient_poly(p);
                push_ring(op.exterior(), &mut paths);
                for h in op.interiors() {
                    push_ring(h, &mut paths);
                }
            }
            if let Some(res) = clipper_buffer_paths(&paths, distance, quad_segs, cap, join, mitre_limit, true) {
                return Ok(res);
            }
            let mp = valid.buffer_with_style(style);
            Ok(wrap_buffered_multipolygon(mp))
        }
        GeoGeom::GeometryCollection(gc) => {
            let mut buffered = Vec::with_capacity(gc.0.len());
            for part in &gc.0 {
                let b = buffer(&Geometry::from_geo(part.clone()), distance, quad_segs, cap, join, mitre_limit)?;
                if !b.is_empty_raw() {
                    buffered.push(b);
                }
            }
            if buffered.is_empty() {
                Ok(Geometry::empty_polygon_raw())
            } else {
                unary_union(&buffered)
            }
        }
        _ => {
            let mp = g.inner.buffer_with_style(style);
            Ok(wrap_multipolygon(mp))
        }
    }
}

/// Single-sided offset curve of a LineString or MultiLineString.
///
/// Sign convention matches GEOS/Shapely:
/// - `distance > 0.0`: offset to the **left** of the directed curve
/// - `distance < 0.0`: offset to the **right** of the directed curve
pub(crate) fn offset_curve(g: &Geometry, distance: f64, quad_segs: i32, join: Join, mitre_limit: f64) -> ScResult<Geometry> {
    if g.is_empty_raw() || distance == 0.0 {
        return Ok(g.clone());
    }
    let mut lines = Vec::new();
    collect_lines(&g.inner, &mut lines);
    if lines.is_empty() {
        return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
    }
    let mut out_lines: Vec<LineString<f64>> = Vec::new();
    for ls in &lines {
        out_lines.extend(offset_single_linestring(ls, distance, quad_segs, join, mitre_limit));
    }
    Ok(wrap_multilinestring(MultiLineString(out_lines)))
}

fn offset_single_linestring(
    ls: &LineString<f64>,
    distance: f64,
    quad_segs: i32,
    join: Join,
    mitre_limit: f64,
) -> Vec<LineString<f64>> {
    // Deduplicate consecutive identical points.
    let mut pts: Vec<Coord> = Vec::with_capacity(ls.0.len());
    for c in &ls.0 {
        let p = (c.x, c.y);
        if pts.last().is_none_or(|&prev| (prev.0 - p.0).hypot(prev.1 - p.1) > 1e-12) {
            pts.push(p);
        }
    }
    if pts.len() < 2 {
        return vec![];
    }

    let is_closed = pts.len() >= 4
        && (pts[0].0 - pts[pts.len() - 1].0).hypot(pts[0].1 - pts[pts.len() - 1].1) < 1e-9;

    // For round joins (and closed rings), cavalier_contours gives exact trimmed parallel offsets with arc bulges.
    if join == Join::Round {
        let mut pline = CcPolyline::new();
        if is_closed {
            pline.set_is_closed(true);
            for &(x, y) in &pts[..pts.len() - 1] {
                pline.add(x, y, 0.0);
            }
        } else {
            for &(x, y) in &pts {
                pline.add(x, y, 0.0);
            }
        }
        // In cavalier_contours, positive offset shifts to the left of a directed polyline,
        // matching GEOS/Shapely (+ = left, - = right).
        let cc_results = pline.parallel_offset(distance);
        let q = quad_segs.max(2) as f64;
        let max_angle = (PI / (2.0 * q)).max(1e-3);
        let mut out = Vec::new();
        for res in cc_results {
            let coords = sample_cc_polyline(&res, max_angle);
            if coords.len() >= 2 {
                out.push(LineString::new(
                    coords.into_iter().map(|(x, y)| GeoCoord { x, y }).collect(),
                ));
            }
        }
        if !out.is_empty() {
            return out;
        }
    }

    // Analytic single-sided offset with Mitre / Bevel / Round fallback.
    let n_segs = pts.len() - 1;
    let mut segs: Vec<(Coord, Coord, Coord)> = Vec::with_capacity(n_segs);
    for i in 0..n_segs {
        let (x0, y0) = pts[i];
        let (x1, y1) = pts[i + 1];
        let dx = x1 - x0;
        let dy = y1 - y0;
        let len = dx.hypot(dy);
        if len <= 1e-12 {
            continue;
        }
        // Left unit normal = (-dy/len, dx/len); multiplied by distance gives +left / -right.
        let nx = -dy / len;
        let ny = dx / len;
        let p0 = (x0 + nx * distance, y0 + ny * distance);
        let p1 = (x1 + nx * distance, y1 + ny * distance);
        segs.push((p0, p1, (nx, ny)));
    }
    if segs.is_empty() {
        return vec![];
    }

    let abs_d = distance.abs();
    let max_mitre_dist = abs_d * mitre_limit.max(1.0);
    let mut out: Vec<Coord> = Vec::new();
    out.push(segs[0].0);

    for i in 0..segs.len() - 1 {
        let (a0, a1, n1) = segs[i];
        let (b0, b1, n2) = segs[i + 1];
        let vertex = pts[i + 1];
        // Cross product of segment directions determines inner vs outer corner.
        let d1 = (a1.0 - a0.0, a1.1 - a0.1);
        let d2 = (b1.0 - b0.0, b1.1 - b0.1);
        let cross = d1.0 * d2.1 - d1.1 * d2.0;
        let is_outer = (cross * distance) < 0.0;

        if !is_outer {
            // Inner corner: intersect offset lines if they cross cleanly.
            if let Some(ip) = line_line_intersection(a0, a1, b0, b1) {
                out.push(ip);
            } else {
                out.push(a1);
                out.push(b0);
            }
        } else {
            match join {
                Join::Bevel => {
                    out.push(a1);
                    out.push(b0);
                }
                Join::Mitre => {
                    if let Some(ip) = line_line_intersection(a0, a1, b0, b1) {
                        let md = (ip.0 - vertex.0).hypot(ip.1 - vertex.1);
                        if md <= max_mitre_dist {
                            out.push(ip);
                        } else {
                            out.push(a1);
                            out.push(b0);
                        }
                    } else {
                        out.push(a1);
                        out.push(b0);
                    }
                }
                Join::Round => {
                    let a_start = (n1.1 * distance.signum()).atan2(n1.0 * distance.signum());
                    let a_end = (n2.1 * distance.signum()).atan2(n2.0 * distance.signum());
                    let mut sweep = a_end - a_start;
                    if distance > 0.0 {
                        while sweep > 0.0 {
                            sweep -= 2.0 * PI;
                        }
                    } else {
                        while sweep < 0.0 {
                            sweep += 2.0 * PI;
                        }
                    }
                    let steps = ((sweep.abs() / (PI / (2.0 * quad_segs.max(1) as f64))).ceil() as usize).max(1);
                    out.push(a1);
                    for s in 1..steps {
                        let ang = a_start + sweep * (s as f64) / (steps as f64);
                        out.push((vertex.0 + abs_d * ang.cos(), vertex.1 + abs_d * ang.sin()));
                    }
                    out.push(b0);
                }
            }
        }
    }
    out.push(segs.last().unwrap().1);

    // For closed polylines, close back to start cleanly.
    if is_closed && out.len() >= 3 {
        let first = out[0];
        if (out.last().unwrap().0 - first.0).hypot(out.last().unwrap().1 - first.1) > 1e-9 {
            out.push(first);
        }
    }

    vec![LineString::new(
        out.into_iter().map(|(x, y)| GeoCoord { x, y }).collect(),
    )]
}

fn sample_cc_polyline(pline: &CcPolyline<f64>, max_angle: f64) -> Vec<Coord> {
    let n = pline.vertex_data.len();
    if n < 2 {
        return vec![];
    }
    let closed = pline.is_closed();
    let seg_count = if closed { n } else { n - 1 };
    let mut out = Vec::new();
    for i in 0..seg_count {
        let v0 = pline.vertex_data[i];
        let v1 = pline.vertex_data[(i + 1) % n];
        if i == 0 {
            out.push((v0.x, v0.y));
        }
        if v0.bulge.abs() <= 1e-9 {
            out.push((v1.x, v1.y));
        } else {
            let sweep = 4.0 * v0.bulge.atan();
            let steps = ((sweep.abs() / max_angle).ceil() as usize).max(1);
            let chord_dx = v1.x - v0.x;
            let chord_dy = v1.y - v0.y;
            let chord = chord_dx.hypot(chord_dy);
            if chord <= 1e-12 {
                out.push((v1.x, v1.y));
                continue;
            }
            let half_sweep = sweep * 0.5;
            let radius = (chord * 0.5) / half_sweep.sin().abs();
            let mid_x = (v0.x + v1.x) * 0.5;
            let mid_y = (v0.y + v1.y) * 0.5;
            let dist_to_center = (radius * radius - (chord * 0.5).powi(2)).max(0.0).sqrt();
            let sign = if v0.bulge > 0.0 { 1.0 } else { -1.0 };
            let dir_sign = if sweep.abs() > PI { -sign } else { sign };
            let nx = -chord_dy / chord;
            let ny = chord_dx / chord;
            let cx = mid_x + dir_sign * dist_to_center * nx;
            let cy = mid_y + dir_sign * dist_to_center * ny;
            let a0 = (v0.y - cy).atan2(v0.x - cx);
            for s in 1..steps {
                let ang = a0 + sweep * (s as f64) / (steps as f64);
                out.push((cx + radius * ang.cos(), cy + radius * ang.sin()));
            }
            out.push((v1.x, v1.y));
        }
    }
    out
}

fn line_line_intersection(a0: Coord, a1: Coord, b0: Coord, b1: Coord) -> Option<Coord> {
    let r = (a1.0 - a0.0, a1.1 - a0.1);
    let s = (b1.0 - b0.0, b1.1 - b0.1);
    let denom = r.0 * s.1 - r.1 * s.0;
    if denom.abs() < 1e-12 {
        return None;
    }
    let qp = (b0.0 - a0.0, b0.1 - a0.1);
    let t = (qp.0 * s.1 - qp.1 * s.0) / denom;
    Some((a0.0 + t * r.0, a0.1 + t * r.1))
}

#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct KeyPt(i64, i64);

fn key_pt(c: Coord) -> KeyPt {
    KeyPt((c.0 * 1e9).round() as i64, (c.1 * 1e9).round() as i64)
}

/// Merge connected LineStrings end-to-end (equivalent to `shapely.line_merge`).
pub(crate) fn line_merge(g: &Geometry, directed: bool) -> ScResult<Geometry> {
    let mut raw_lines = Vec::new();
    collect_lines(&g.inner, &mut raw_lines);
    if raw_lines.is_empty() {
        return Ok(Geometry::from_geo(GeoGeom::LineString(LineString::new(vec![]))));
    }

    let mut chains: Vec<Vec<Coord>> = raw_lines
        .into_iter()
        .filter_map(|ls| {
            let pts: Vec<Coord> = ls.0.into_iter().map(|c| (c.x, c.y)).collect();
            if pts.len() >= 2 { Some(pts) } else { None }
        })
        .collect();

    if chains.len() <= 1 {
        return Ok(wrap_multilinestring(MultiLineString(
            chains
                .into_iter()
                .map(|c| LineString::new(c.into_iter().map(|(x, y)| GeoCoord { x, y }).collect()))
                .collect(),
        )));
    }

    // Count endpoint degrees to only merge through valence-2 nodes (matching GEOS LineMerger).
    let mut changed = true;
    while changed {
        changed = false;
        let mut degree: HashMap<KeyPt, usize> = HashMap::new();
        for ch in &chains {
            let s = key_pt(ch[0]);
            let e = key_pt(*ch.last().unwrap());
            if s != e {
                *degree.entry(s).or_insert(0) += 1;
                *degree.entry(e).or_insert(0) += 1;
            }
        }
        'outer: for i in 0..chains.len() {
            let s_i = key_pt(chains[i][0]);
            let e_i = key_pt(*chains[i].last().unwrap());
            if s_i == e_i {
                continue;
            }
            for j in (i + 1)..chains.len() {
                let s_j = key_pt(chains[j][0]);
                let e_j = key_pt(*chains[j].last().unwrap());
                if s_j == e_j {
                    continue;
                }
                if e_i == s_j && degree.get(&e_i).copied().unwrap_or(0) == 2 {
                    let mut b = chains.remove(j);
                    chains[i].extend(b.drain(1..));
                    changed = true;
                    break 'outer;
                }
                if e_j == s_i && degree.get(&s_i).copied().unwrap_or(0) == 2 {
                    let b = chains.remove(j);
                    let mut merged = b;
                    merged.extend(chains[i].drain(1..));
                    chains[i] = merged;
                    changed = true;
                    break 'outer;
                }
                if !directed {
                    if e_i == e_j && degree.get(&e_i).copied().unwrap_or(0) == 2 {
                        let mut b = chains.remove(j);
                        b.reverse();
                        chains[i].extend(b.drain(1..));
                        changed = true;
                        break 'outer;
                    }
                    if s_i == s_j && degree.get(&s_i).copied().unwrap_or(0) == 2 {
                        let mut b = chains.remove(j);
                        b.reverse();
                        b.extend(chains[i].drain(1..));
                        chains[i] = b;
                        changed = true;
                        break 'outer;
                    }
                }
            }
        }
    }

    let mls = MultiLineString(
        chains
            .into_iter()
            .map(|c| LineString::new(c.into_iter().map(|(x, y)| GeoCoord { x, y }).collect()))
            .collect(),
    );
    Ok(wrap_multilinestring(mls))
}

/// Segment-segment intersection helper for noding and line intersection.
fn segment_intersection_params(a0: Coord, a1: Coord, b0: Coord, b1: Coord) -> Option<(f64, f64)> {
    let r = (a1.0 - a0.0, a1.1 - a0.1);
    let s = (b1.0 - b0.0, b1.1 - b0.1);
    let denom = r.0 * s.1 - r.1 * s.0;
    if denom.abs() < 1e-12 {
        return None;
    }
    let qp = (b0.0 - a0.0, b0.1 - a0.1);
    let t = (qp.0 * s.1 - qp.1 * s.0) / denom;
    let u = (qp.0 * r.1 - qp.1 * r.0) / denom;
    if (-1e-12..=1.0 + 1e-12).contains(&t) && (-1e-12..=1.0 + 1e-12).contains(&u) {
        Some((t.clamp(0.0, 1.0), u.clamp(0.0, 1.0)))
    } else {
        None
    }
}

/// Split lines at all mutual intersection points (planar noding).
fn node_lines(lines: &[LineString<f64>]) -> Vec<LineString<f64>> {
    let mut segs: Vec<(Coord, Coord)> = Vec::new();
    for ls in lines {
        for w in ls.0.windows(2) {
            let a = (w[0].x, w[0].y);
            let b = (w[1].x, w[1].y);
            if (b.0 - a.0).hypot(b.1 - a.1) > 1e-12 {
                segs.push((a, b));
            }
        }
    }
    let n = segs.len();
    if n == 0 {
        return vec![];
    }
    let mut splits: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; n];
    for i in 0..n {
        let (a0, a1) = segs[i];
        let ax_min = a0.0.min(a1.0) - 1e-9;
        let ax_max = a0.0.max(a1.0) + 1e-9;
        let ay_min = a0.1.min(a1.1) - 1e-9;
        let ay_max = a0.1.max(a1.1) + 1e-9;
        for j in (i + 1)..n {
            let (b0, b1) = segs[j];
            if b0.0.max(b1.0) < ax_min
                || b0.0.min(b1.0) > ax_max
                || b0.1.max(b1.1) < ay_min
                || b0.1.min(b1.1) > ay_max
            {
                continue;
            }
            if let Some((t, u)) = segment_intersection_params(a0, a1, b0, b1) {
                if t > 1e-9 && t < 1.0 - 1e-9 {
                    splits[i].push(t);
                }
                if u > 1e-9 && u < 1.0 - 1e-9 {
                    splits[j].push(u);
                }
            }
        }
    }
    let mut seen: HashSet<(KeyPt, KeyPt)> = HashSet::new();
    let mut out = Vec::new();
    for (i, &(a, b)) in segs.iter().enumerate() {
        let ts = &mut splits[i];
        ts.sort_by(|x, y| x.total_cmp(y));
        ts.dedup_by(|x, y| (*x - *y).abs() < 1e-9);
        for w in ts.windows(2) {
            let p0 = (a.0 + (b.0 - a.0) * w[0], a.1 + (b.1 - a.1) * w[0]);
            let p1 = (a.0 + (b.0 - a.0) * w[1], a.1 + (b.1 - a.1) * w[1]);
            let k0 = key_pt(p0);
            let k1 = key_pt(p1);
            if k0 == k1 {
                continue;
            }
            let edge_key = if k0 < k1 { (k0, k1) } else { (k1, k0) };
            if seen.insert(edge_key) {
                out.push(LineString::new(vec![
                    GeoCoord { x: p0.0, y: p0.1 },
                    GeoCoord { x: p1.0, y: p1.1 },
                ]));
            }
        }
    }
    out
}

fn intersect_linestrings(
    lines_a: &[LineString<f64>],
    lines_b: &[LineString<f64>],
) -> (Vec<LineString<f64>>, Vec<Point<f64>>) {
    let mut overlaps = Vec::new();
    let mut points = Vec::new();
    let mut seen_pts: HashSet<KeyPt> = HashSet::new();
    for la in lines_a {
        for wa in la.0.windows(2) {
            let a0 = (wa[0].x, wa[0].y);
            let a1 = (wa[1].x, wa[1].y);
            for lb in lines_b {
                for wb in lb.0.windows(2) {
                    let b0 = (wb[0].x, wb[0].y);
                    let b1 = (wb[1].x, wb[1].y);
                    if let Some((t, _)) = segment_intersection_params(a0, a1, b0, b1) {
                        let p = (a0.0 + (a1.0 - a0.0) * t, a0.1 + (a1.1 - a0.1) * t);
                        if seen_pts.insert(key_pt(p)) {
                            points.push(Point::new(p.0, p.1));
                        }
                    } else {
                        // Check collinear overlap
                        let r = (a1.0 - a0.0, a1.1 - a0.1);
                        let r2 = r.0 * r.0 + r.1 * r.1;
                        if r2 > 1e-18 {
                            let c0 = (b0.0 - a0.0) * r.1 - (b0.1 - a0.1) * r.0;
                            let c1 = (b1.0 - a0.0) * r.1 - (b1.1 - a0.1) * r.0;
                            let tol = 1e-9 * r2.sqrt();
                            if c0.abs() <= tol && c1.abs() <= tol {
                                let t0 = ((b0.0 - a0.0) * r.0 + (b0.1 - a0.1) * r.1) / r2;
                                let t1 = ((b1.0 - a0.0) * r.0 + (b1.1 - a0.1) * r.1) / r2;
                                let lo = t0.min(t1).max(0.0);
                                let hi = t0.max(t1).min(1.0);
                                if hi > lo + 1e-9 {
                                    let p0 = (a0.0 + r.0 * lo, a0.1 + r.1 * lo);
                                    let p1 = (a0.0 + r.0 * hi, a0.1 + r.1 * hi);
                                    overlaps.push(LineString::new(vec![
                                        GeoCoord { x: p0.0, y: p0.1 },
                                        GeoCoord { x: p1.0, y: p1.1 },
                                    ]));
                                } else if (hi - lo).abs() <= 1e-9 && (0.0..=1.0).contains(&lo) {
                                    let p = (a0.0 + r.0 * lo, a0.1 + r.1 * lo);
                                    if seen_pts.insert(key_pt(p)) {
                                        points.push(Point::new(p.0, p.1));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    (overlaps, points)
}

/// Polygonize a set of line geometries into minimal closed planar faces (equivalent to `shapely.ops.polygonize`).
pub(crate) fn polygonize(lines: &[Geometry]) -> ScResult<Vec<Geometry>> {
    let mut raw_lines = Vec::new();
    for g in lines {
        collect_lines(&g.inner, &mut raw_lines);
    }
    if raw_lines.is_empty() {
        return Ok(vec![]);
    }
    let noded = node_lines(&raw_lines);
    if noded.is_empty() {
        return Ok(vec![]);
    }

    // Build planar graph with canonical vertex coordinates.
    let mut pt_map: BTreeMap<KeyPt, Coord> = BTreeMap::new();
    let mut adj: HashMap<KeyPt, Vec<KeyPt>> = HashMap::new();
    for ls in &noded {
        let p0 = (ls.0[0].x, ls.0[0].y);
        let p1 = (ls.0[1].x, ls.0[1].y);
        let k0 = key_pt(p0);
        let k1 = key_pt(p1);
        if k0 == k1 {
            continue;
        }
        pt_map.entry(k0).or_insert(p0);
        pt_map.entry(k1).or_insert(p1);
        adj.entry(k0).or_default().push(k1);
        adj.entry(k1).or_default().push(k0);
    }

    // Iteratively prune dangling edges (degree <= 1).
    let mut pruned = true;
    while pruned {
        pruned = false;
        let dangles: Vec<KeyPt> = adj
            .iter()
            .filter(|(_, nbrs)| nbrs.len() <= 1)
            .map(|(&k, _)| k)
            .collect();
        for k in dangles {
            if let Some(nbrs) = adj.remove(&k) {
                for n in nbrs {
                    if let Some(list) = adj.get_mut(&n) {
                        list.retain(|&x| x != k);
                    }
                }
                pruned = true;
            }
        }
    }

    // Sort neighbors CCW around each vertex.
    for (&v, nbrs) in &mut adj {
        let vp = pt_map[&v];
        nbrs.sort_by(|a, b| {
            let pa = pt_map[a];
            let pb = pt_map[b];
            let aa = (pa.1 - vp.1).atan2(pa.0 - vp.0);
            let ab = (pb.1 - vp.1).atan2(pb.0 - vp.0);
            aa.total_cmp(&ab)
        });
        nbrs.dedup();
    }

    // Trace minimal CCW faces via half-edge traversal.
    let mut visited: HashSet<(KeyPt, KeyPt)> = HashSet::new();
    let mut polygons: Vec<Geometry> = Vec::new();
    let vertices: Vec<KeyPt> = adj.keys().copied().collect();

    for u in vertices {
        let nbrs = adj[&u].clone();
        for v in nbrs {
            if visited.contains(&(u, v)) {
                continue;
            }
            let mut ring: Vec<Coord> = Vec::new();
            let mut curr_u = u;
            let mut curr_v = v;
            let mut closed_ok = false;
            for _ in 0..100_000 {
                if !visited.insert((curr_u, curr_v)) {
                    break;
                }
                ring.push(pt_map[&curr_u]);
                let nbrs_v = match adj.get(&curr_v) {
                    Some(l) if !l.is_empty() => l,
                    _ => break,
                };
                // Find incoming edge (curr_v -> curr_u) in CCW-sorted neighbors of curr_v,
                // and take the previous neighbor (clockwise turn = minimal CCW interior face).
                let pos = match nbrs_v.iter().position(|&x| x == curr_u) {
                    Some(p) => p,
                    None => break,
                };
                let next_idx = if pos == 0 { nbrs_v.len() - 1 } else { pos - 1 };
                let next_v = nbrs_v[next_idx];
                curr_u = curr_v;
                curr_v = next_v;
                if curr_u == u && curr_v == v {
                    closed_ok = true;
                    break;
                }
            }
            if closed_ok && ring.len() >= 3 {
                ring.push(ring[0]);
                let ls = LineString::new(ring.into_iter().map(|(x, y)| GeoCoord { x, y }).collect());
                let poly = Polygon::new(ls, vec![]);
                if poly.signed_area() > 1e-12 {
                    polygons.push(Geometry::from_geo(GeoGeom::Polygon(poly)));
                }
            }
        }
    }

    Ok(polygons)
}
