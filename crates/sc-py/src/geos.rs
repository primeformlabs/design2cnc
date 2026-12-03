//! GEOS 3.13 predicates that shapely results depend on, ported operation for operation (the same rounding).
//!
//! - `Distance::pointToSegment`, `Distance::segmentToSegment` (`algorithm/Distance.cpp`).
//! - `Orientation::index` with the exact sign (GEOS uses a double-double fallback, exact for real coordinates).
//! - `Envelope` with its `distanceSquared` formula (the full span less the two widths).
//! - `RayCrossingCounter` (`algorithm/RayCrossingCounter.cpp`).
//! - `RobustLineIntersector::computeIntersection` + `isInteriorIntersection` for two segments.
//!
//! A point is `(x, y)`.

pub type GeosPt = (f64, f64);

/// `CoordinateXY::distance`.
#[inline]
pub fn coord_distance(p: GeosPt, q: GeosPt) -> f64 {
    let dx = p.0 - q.0;
    let dy = p.1 - q.1;
    (dx * dx + dy * dy).sqrt()
}

/// `Distance::pointToSegment(p, a, b)`.
pub fn point_to_segment(p: GeosPt, a: GeosPt, b: GeosPt) -> f64 {
    if a == b {
        return coord_distance(p, a);
    }
    let len2 = (b.0 - a.0) * (b.0 - a.0) + (b.1 - a.1) * (b.1 - a.1);
    let r = ((p.0 - a.0) * (b.0 - a.0) + (p.1 - a.1) * (b.1 - a.1)) / len2;
    if r <= 0.0 {
        return coord_distance(p, a);
    }
    if r >= 1.0 {
        return coord_distance(p, b);
    }
    let s = ((a.1 - p.1) * (b.0 - a.0) - (a.0 - p.0) * (b.1 - a.1)) / len2;
    s.abs() * len2.sqrt()
}

/// `Envelope::intersects(p1, p2, q1, q2)`: the boxes of two segments touch.
pub fn segment_envelopes_intersect(p1: GeosPt, p2: GeosPt, q1: GeosPt, q2: GeosPt) -> bool {
    let minq = q1.0.min(q2.0);
    let maxq = q1.0.max(q2.0);
    let minp = p1.0.min(p2.0);
    let maxp = p1.0.max(p2.0);
    if minp > maxq || maxp < minq {
        return false;
    }
    let minq = q1.1.min(q2.1);
    let maxq = q1.1.max(q2.1);
    let minp = p1.1.min(p2.1);
    let maxp = p1.1.max(p2.1);
    !(minp > maxq || maxp < minq)
}

/// `Envelope::intersects(p1, p2, q)`: the point `q` is in the box of the segment.
pub fn segment_envelope_contains(p1: GeosPt, p2: GeosPt, q: GeosPt) -> bool {
    q.0 >= p1.0.min(p2.0) && q.0 <= p1.0.max(p2.0) && q.1 >= p1.1.min(p2.1) && q.1 <= p1.1.max(p2.1)
}

/// `Distance::segmentToSegment(a, b, c, d)`.
pub fn segment_to_segment(a: GeosPt, b: GeosPt, c: GeosPt, d: GeosPt) -> f64 {
    if a == b {
        return point_to_segment(a, c, d);
    }
    if c == d {
        return point_to_segment(d, a, b);
    }
    let mut no_intersection = false;
    if !segment_envelopes_intersect(a, b, c, d) {
        no_intersection = true;
    } else {
        let denom = (b.0 - a.0) * (d.1 - c.1) - (b.1 - a.1) * (d.0 - c.0);
        if denom == 0.0 {
            no_intersection = true;
        } else {
            let r_num = (a.1 - c.1) * (d.0 - c.0) - (a.0 - c.0) * (d.1 - c.1);
            let s_num = (a.1 - c.1) * (b.0 - a.0) - (a.0 - c.0) * (b.1 - a.1);
            let s = s_num / denom;
            let r = r_num / denom;
            if r < 0.0 || r > 1.0 || s < 0.0 || s > 1.0 {
                no_intersection = true;
            }
        }
    }
    if no_intersection {
        return point_to_segment(a, c, d).min(
            point_to_segment(b, c, d).min(point_to_segment(c, a, b).min(point_to_segment(d, a, b))),
        );
    }
    0.0
}

/// A GEOS `Envelope` (never null here).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Envelope {
    pub min_x: f64,
    pub max_x: f64,
    pub min_y: f64,
    pub max_y: f64,
}

impl Envelope {
    pub fn of_segment(p: GeosPt, q: GeosPt) -> Self {
        Envelope {
            min_x: p.0.min(q.0),
            max_x: p.0.max(q.0),
            min_y: p.1.min(q.1),
            max_y: p.1.max(q.1),
        }
    }

    /// The box of the points (at least one point).
    pub fn of_points(points: &[GeosPt]) -> Self {
        let mut env = Envelope::of_segment(points[0], points[0]);
        for &p in points {
            env.expand(p);
        }
        env
    }

    pub fn expand(&mut self, p: GeosPt) {
        self.min_x = self.min_x.min(p.0);
        self.max_x = self.max_x.max(p.0);
        self.min_y = self.min_y.min(p.1);
        self.max_y = self.max_y.max(p.1);
    }

    /// `Envelope::distanceSquared`: the gap is the full span less the two widths (in this order). Its rounding
    /// differs from `other.min - self.max`, and so it filters out other segment pairs.
    pub fn distance_squared(&self, other: &Envelope) -> f64 {
        let dx = 0.0f64.max(
            self.max_x.max(other.max_x)
                - self.min_x.min(other.min_x)
                - (self.max_x - self.min_x)
                - (other.max_x - other.min_x),
        );
        let dy = 0.0f64.max(
            self.max_y.max(other.max_y)
                - self.min_y.min(other.min_y)
                - (self.max_y - self.min_y)
                - (other.max_y - other.min_y),
        );
        dx * dx + dy * dy
    }

    /// `Envelope::distance`.
    pub fn distance(&self, other: &Envelope) -> f64 {
        self.distance_squared(other).sqrt()
    }

    pub fn contains_point(&self, p: GeosPt) -> bool {
        p.0 >= self.min_x && p.0 <= self.max_x && p.1 >= self.min_y && p.1 <= self.max_y
    }

    pub fn intersects(&self, other: &Envelope) -> bool {
        !(other.min_x > self.max_x
            || other.max_x < self.min_x
            || other.min_y > self.max_y
            || other.max_y < self.min_y)
    }
}

/// Exact `a + b` as (sum, error).
#[inline]
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let s = a + b;
    let bv = s - a;
    let av = s - bv;
    (s, (a - av) + (b - bv))
}

/// Exact `a * b` as (product, error), by the fused multiply-add.
#[inline]
fn two_product(a: f64, b: f64) -> (f64, f64) {
    let p = a * b;
    (p, a.mul_add(b, -p))
}

/// `Orientation::index(p1, p2, q)`: the exact sign of `(p2 - p1) x (q - p2)`; 1 left (counter-clockwise),
/// -1 right, 0 collinear.
pub fn orientation_index(p1: GeosPt, p2: GeosPt, q: GeosPt) -> i32 {
    let dx1 = two_sum(p2.0, -p1.0);
    let dy1 = two_sum(p2.1, -p1.1);
    let dx2 = two_sum(q.0, -p2.0);
    let dy2 = two_sum(q.1, -p2.1);
    // det = dx1 * dy2 - dy1 * dx2, with each difference as two exact parts: 8 products of 2 exact parts each.
    let mut terms = [0.0f64; 16];
    let mut n = 0;
    for &(x, y, sign) in &[(dx1, dy2, 1.0), (dy1, dx2, -1.0)] {
        for &a in &[x.0, x.1] {
            for &b in &[y.0, y.1] {
                let (p, e) = two_product(a, b);
                terms[n] = sign * p;
                terms[n + 1] = sign * e;
                n += 2;
            }
        }
    }
    // Shewchuk grow-expansion: an exact sum as parts that do not overlap, smallest first.
    let mut expansion = [0.0f64; 16];
    let mut len = 0;
    for &t in &terms {
        let mut q = t;
        for slot in expansion.iter_mut().take(len) {
            let (s, err) = two_sum(q, *slot);
            *slot = err;
            q = s;
        }
        expansion[len] = q;
        len += 1;
    }
    match expansion[..len].iter().rev().find(|v| **v != 0.0) {
        Some(v) if *v > 0.0 => 1,
        Some(_) => -1,
        None => 0,
    }
}

/// `RayCrossingCounter`: the crossings of a ray from `point` in the +X direction.
#[derive(Clone, Copy, Debug)]
pub struct RayCrossingCounter {
    pub point: GeosPt,
    pub crossings: usize,
    pub on_segment: bool,
}

impl RayCrossingCounter {
    pub fn new(point: GeosPt) -> Self {
        RayCrossingCounter {
            point,
            crossings: 0,
            on_segment: false,
        }
    }

    /// `RayCrossingCounter::countSegment(p1, p2)`.
    pub fn count_segment(&mut self, p1: GeosPt, p2: GeosPt) {
        let p = self.point;
        if p1.0 < p.0 && p2.0 < p.0 {
            return;
        }
        if p.0 == p2.0 && p.1 == p2.1 {
            self.on_segment = true;
            return;
        }
        if p1.1 == p.1 && p2.1 == p.1 {
            let (min_x, max_x) = if p1.0 > p2.0 {
                (p2.0, p1.0)
            } else {
                (p1.0, p2.0)
            };
            if p.0 >= min_x && p.0 <= max_x {
                self.on_segment = true;
            }
            return;
        }
        if (p1.1 > p.1 && p2.1 <= p.1) || (p2.1 > p.1 && p1.1 <= p.1) {
            let mut orient = orientation_index(p1, p2, p);
            if orient == 0 {
                self.on_segment = true;
                return;
            }
            if p2.1 < p1.1 {
                orient = -orient;
            }
            if orient == 1 {
                self.crossings += 1;
            }
        }
    }
}

/// `PointLocator::locate(p, polygon) != EXTERIOR` for one closed ring (`PointLocation::locateInRing` after the
/// envelope test of `locateInPolygonRing`).
pub fn not_exterior_of_ring(p: GeosPt, closed_ring: &[GeosPt], env: &Envelope) -> bool {
    if !env.contains_point(p) {
        return false;
    }
    let mut rcc = RayCrossingCounter::new(p);
    for i in 1..closed_ring.len() {
        rcc.count_segment(closed_ring[i], closed_ring[i - 1]);
        if rcc.on_segment {
            return true;
        }
    }
    rcc.crossings % 2 == 1
}

/// `LineIntersector::computeIntersection(p1, p2, q1, q2)` then `isInteriorIntersection()`: the segments meet at a
/// point that is not an end point of both of them. A proper crossing counts as interior (GEOS computes the point
/// and it is an end point only for a crossing at an end point, which the orientation tests find first).
pub fn has_interior_intersection(p1: GeosPt, p2: GeosPt, q1: GeosPt, q2: GeosPt) -> bool {
    if !segment_envelopes_intersect(p1, p2, q1, q2) {
        return false;
    }
    let pq1 = orientation_index(p1, p2, q1);
    let pq2 = orientation_index(p1, p2, q2);
    if (pq1 > 0 && pq2 > 0) || (pq1 < 0 && pq2 < 0) {
        return false;
    }
    let qp1 = orientation_index(q1, q2, p1);
    let qp2 = orientation_index(q1, q2, p2);
    if (qp1 > 0 && qp2 > 0) || (qp1 < 0 && qp2 < 0) {
        return false;
    }
    let interior = |points: &[GeosPt]| {
        points.iter().any(|&pt| !(pt == p1 || pt == p2))
            || points.iter().any(|&pt| !(pt == q1 || pt == q2))
    };
    if pq1 == 0 && pq2 == 0 && qp1 == 0 && qp2 == 0 {
        // computeCollinearIntersection.
        let q1_in_p = segment_envelope_contains(p1, p2, q1);
        let q2_in_p = segment_envelope_contains(p1, p2, q2);
        let p1_in_q = segment_envelope_contains(q1, q2, p1);
        let p2_in_q = segment_envelope_contains(q1, q2, p2);
        let points: Vec<GeosPt> = if q1_in_p && q2_in_p {
            vec![q1, q2]
        } else if p1_in_q && p2_in_q {
            vec![p1, p2]
        } else if q1_in_p && p1_in_q {
            if q1 == p1 && !q2_in_p && !p2_in_q {
                vec![q1]
            } else {
                vec![q1, p1]
            }
        } else if q1_in_p && p2_in_q {
            if q1 == p2 && !q2_in_p && !p1_in_q {
                vec![q1]
            } else {
                vec![q1, p2]
            }
        } else if q2_in_p && p1_in_q {
            if q2 == p1 && !q1_in_p && !p2_in_q {
                vec![q2]
            } else {
                vec![q2, p1]
            }
        } else if q2_in_p && p2_in_q {
            if q2 == p2 && !q1_in_p && !p1_in_q {
                vec![q2]
            } else {
                vec![q2, p2]
            }
        } else {
            return false;
        };
        return interior(&points);
    }
    if pq1 == 0 || pq2 == 0 || qp1 == 0 || qp2 == 0 {
        let pt = if p1 == q1 || p1 == q2 {
            p1
        } else if p2 == q1 || p2 == q2 {
            p2
        } else if pq1 == 0 {
            q1
        } else if pq2 == 0 {
            q2
        } else if qp1 == 0 {
            p1
        } else {
            p2
        };
        return interior(&[pt]);
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orientation_sign_is_exact() {
        assert_eq!(orientation_index((0.0, 0.0), (1.0, 0.0), (0.5, 1e-300)), 1);
        assert_eq!(
            orientation_index((0.0, 0.0), (1.0, 0.0), (0.5, -1e-300)),
            -1
        );
        assert_eq!(orientation_index((0.0, 0.0), (1.0, 1.0), (2.0, 2.0)), 0);
    }

    #[test]
    fn interior_intersection_cases() {
        // Cross, T-junction, shared end point, collinear overlap.
        assert!(has_interior_intersection(
            (0.0, 0.0),
            (2.0, 2.0),
            (0.0, 2.0),
            (2.0, 0.0)
        ));
        assert!(has_interior_intersection(
            (0.0, 0.0),
            (2.0, 0.0),
            (1.0, 0.0),
            (1.0, 1.0)
        ));
        assert!(!has_interior_intersection(
            (0.0, 0.0),
            (2.0, 0.0),
            (2.0, 0.0),
            (3.0, 1.0)
        ));
        assert!(has_interior_intersection(
            (0.0, 0.0),
            (2.0, 0.0),
            (1.0, 0.0),
            (3.0, 0.0)
        ));
        assert!(!has_interior_intersection(
            (0.0, 0.0),
            (2.0, 0.0),
            (0.0, 1.0),
            (2.0, 1.0)
        ));
    }
}
