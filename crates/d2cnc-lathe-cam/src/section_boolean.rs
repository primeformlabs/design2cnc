//! Exact 2D Booleans of meridian (Z, R) sections made of lines and circle arcs.
//! Ported 1:1 from `lathe_cam/section_boolean.py`.

use std::f64::consts::PI;

use sc_py::{
    py_mod_f64, py_round0, py_sort_by_key, py_sum_f64, BTreeSet, IndexMap, JsonMap, PyFloat,
    ScError, ScResult, Value,
};

// Two points nearer than this are one vertex (mm).
pub const VERTEX_TOL_MM: f64 = 1e-9;
// A point nearer than this to an edge lies on it (mm).
pub const ON_EDGE_TOL_MM: f64 = 1e-9;
// A piece shorter than this is dropped (mm).
pub const MIN_PIECE_MM: f64 = 1e-10;

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn pt_key(p: (f64, f64)) -> (u64, u64) {
    let x = if p.0 == 0.0 { 0.0_f64 } else { p.0 };
    let y = if p.1 == 0.0 { 0.0_f64 } else { p.1 };
    (x.to_bits(), y.to_bits())
}

// py: lathe_cam/section_boolean.py::_cross @ 81cc907bee89
pub fn _cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

// py: lathe_cam/section_boolean.py::_sub @ bd54abd26935
pub fn _sub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

// py: lathe_cam/section_boolean.py::_angle @ b0a54ca5d912
pub fn _angle(c: (f64, f64), p: (f64, f64)) -> f64 {
    (p.1 - c.1).atan2(p.0 - c.0)
}

#[derive(Debug, Clone, PartialEq)]
pub struct Edge {
    pub kind: String,
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub c: Option<(f64, f64)>,
    pub radius: Option<f64>,
    pub sweep: Option<f64>,
    pub face_ids: Vec<i64>,
    pub axis: bool,
}

impl Edge {
    // py: lathe_cam/section_boolean.py::Edge.t0 @ a993c61c084f
    pub fn t0(&self) -> f64 {
        _angle(self.c.expect("arc center"), self.a)
    }

    // py: lathe_cam/section_boolean.py::Edge.reversed @ c8b1f9557404
    pub fn reversed(&self) -> Self {
        Self {
            kind: self.kind.clone(),
            a: self.b,
            b: self.a,
            c: self.c,
            radius: self.radius,
            sweep: self.sweep.map(|s| -s),
            face_ids: self.face_ids.clone(),
            axis: self.axis,
        }
    }

    // py: lathe_cam/section_boolean.py::Edge.point @ 4213d86f69bf
    pub fn point(&self, u: f64) -> (f64, f64) {
        if self.kind == "line" {
            return (
                self.a.0 + (self.b.0 - self.a.0) * u,
                self.a.1 + (self.b.1 - self.a.1) * u,
            );
        }
        let c = self.c.expect("arc center");
        let r = self.radius.expect("arc radius");
        let sweep = self.sweep.expect("arc sweep");
        let t = self.t0() + sweep * u;
        (c.0 + r * t.cos(), c.1 + r * t.sin())
    }

    // py: lathe_cam/section_boolean.py::Edge.length @ 1b08a44a5d7d
    pub fn length(&self) -> f64 {
        if self.kind == "line" {
            return dist2(self.a, self.b);
        }
        self.radius.expect("arc radius") * self.sweep.expect("arc sweep").abs()
    }

    // py: lathe_cam/section_boolean.py::Edge.param @ 452f9697783e
    pub fn param(&self, p: (f64, f64)) -> f64 {
        if self.kind == "line" {
            let d = _sub(self.b, self.a);
            let n = d.0 * d.0 + d.1 * d.1;
            return if n == 0.0 {
                0.0
            } else {
                ((p.0 - self.a.0) * d.0 + (p.1 - self.a.1) * d.1) / n
            };
        }
        let c = self.c.expect("arc center");
        let sweep = self.sweep.expect("arc sweep");
        let two_pi = 2.0 * PI;
        let mut delta = _angle(c, p) - self.t0();
        if sweep > 0.0 {
            delta = py_mod_f64(delta, two_pi).unwrap_or(delta);
            if delta > sweep + (two_pi - sweep) / 2.0 {
                delta -= two_pi;
            }
        } else {
            delta = -py_mod_f64(-delta, two_pi).unwrap_or(-delta);
            if -delta > -sweep + (two_pi + sweep) / 2.0 {
                delta += two_pi;
            }
        }
        delta / sweep
    }

    // py: lathe_cam/section_boolean.py::Edge.distance @ 59e6875d04a6
    pub fn distance(&self, p: (f64, f64)) -> f64 {
        if self.kind == "line" {
            let u = self.param(p).clamp(0.0, 1.0);
            return dist2(p, self.point(u));
        }
        let u = self.param(p);
        if (0.0..=1.0).contains(&u) {
            return (dist2(p, self.c.expect("arc center")) - self.radius.expect("arc radius"))
                .abs();
        }
        dist2(p, self.a).min(dist2(p, self.b))
    }

    // py: lathe_cam/section_boolean.py::Edge.box @ 6abf80b8ad86
    pub fn r#box(&self) -> (f64, f64, f64, f64) {
        let mut zs = vec![self.a.0, self.b.0];
        let mut rs = vec![self.a.1, self.b.1];
        if self.kind == "arc" {
            let c = self.c.expect("arc center");
            let r = self.radius.expect("arc radius");
            let sweep = self.sweep.expect("arc sweep");
            let t0 = self.t0();
            let t1 = t0 + sweep;
            let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
            for k in -8..=8 {
                let angle = (k as f64) * PI / 2.0;
                if lo < angle && angle < hi {
                    zs.push(c.0 + r * angle.cos());
                    rs.push(c.1 + r * angle.sin());
                }
            }
        }
        let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
        let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let r_min = rs.iter().copied().fold(f64::INFINITY, f64::min);
        let r_max = rs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        (z_min, z_max, r_min, r_max)
    }

    // py: lathe_cam/section_boolean.py::Edge.piece @ 884522bc2ebc
    pub fn piece(&self, p: (f64, f64), q: (f64, f64)) -> Self {
        if self.kind == "line" {
            return Self {
                kind: "line".to_string(),
                a: p,
                b: q,
                c: None,
                radius: None,
                sweep: None,
                face_ids: self.face_ids.clone(),
                axis: self.axis,
            };
        }
        let u0 = self.param(p);
        let u1 = self.param(q);
        Self {
            kind: "arc".to_string(),
            a: p,
            b: q,
            c: self.c,
            radius: self.radius,
            sweep: self.sweep.map(|s| s * (u1 - u0)),
            face_ids: self.face_ids.clone(),
            axis: self.axis,
        }
    }

    // py: lathe_cam/section_boolean.py::Edge.angle_sum @ a856a0790f19
    pub fn angle_sum(&self, p: (f64, f64)) -> f64 {
        let va = _sub(self.a, p);
        let vb = _sub(self.b, p);
        let chord = _cross(va, vb).atan2(va.0 * vb.0 + va.1 * vb.1);
        if self.kind == "line" {
            return chord;
        }
        let c = self.c.expect("arc center");
        let r = self.radius.expect("arc radius");
        let sweep = self.sweep.expect("arc sweep");
        if dist2(p, c) >= r {
            return chord;
        }
        let m = self.point(0.5);
        let side = _cross(_sub(self.b, self.a), _sub(p, self.a));
        let arc_side = _cross(_sub(self.b, self.a), _sub(m, self.a));
        if side * arc_side > 0.0 {
            return chord + (2.0 * PI).copysign(sweep);
        }
        chord
    }
}

// py: lathe_cam/section_boolean.py::signed_area @ 8026c5a54131
pub fn signed_area(r#loop: &[Edge]) -> f64 {
    let mut total = 0.0_f64;
    for e in r#loop {
        if e.kind == "line" {
            total += _cross(e.a, e.b) / 2.0;
        } else {
            let c = e.c.expect("arc center");
            let r = e.radius.expect("arc radius");
            let sweep = e.sweep.expect("arc sweep");
            total += _cross(c, _sub(e.b, e.a)) / 2.0 + r * r * sweep / 2.0;
        }
    }
    total
}

// py: lathe_cam/section_boolean.py::winding @ 5edb1881ac00
pub fn winding(loops: &[Vec<Edge>], p: (f64, f64)) -> i64 {
    let sum = py_sum_f64(
        loops
            .iter()
            .flat_map(|lp| lp.iter())
            .map(|e| e.angle_sum(p)),
        0.0,
    );
    py_round0(sum / (2.0 * PI)).unwrap_or(0)
}

// py: lathe_cam/section_boolean.py::on_boundary @ cefe226d057b
pub fn on_boundary(loops: &[Vec<Edge>], p: (f64, f64), tol: f64) -> bool {
    loops
        .iter()
        .flat_map(|lp| lp.iter())
        .any(|e| e.distance(p) <= tol)
}

// py: lathe_cam/section_boolean.py::directed @ 2cf32082617f
pub fn directed(loops: &[Vec<Edge>]) -> Vec<Vec<Edge>> {
    let mut out = Vec::with_capacity(loops.len());
    for (i, lp) in loops.iter().enumerate() {
        let probe = lp[0].point(0.5);
        let mut depth = 0usize;
        for (j, other) in loops.iter().enumerate() {
            if j != i && winding(std::slice::from_ref(other), probe) != 0 {
                depth += 1;
            }
        }
        let hole = depth % 2 == 1;
        let oriented = if (signed_area(lp) > 0.0) == hole {
            lp.iter().rev().map(Edge::reversed).collect()
        } else {
            lp.clone()
        };
        out.push(oriented);
    }
    out
}

// --- intersections ------------------------------------------------------------------------

// py: lathe_cam/section_boolean.py::_line_circle @ d8c7b0d3d3a5
pub fn _line_circle(a: (f64, f64), b: (f64, f64), c: (f64, f64), radius: f64) -> Vec<(f64, f64)> {
    let d = _sub(b, a);
    let f = _sub(a, c);
    let qa = d.0 * d.0 + d.1 * d.1;
    let qb = 2.0 * (f.0 * d.0 + f.1 * d.1);
    let qc = f.0 * f.0 + f.1 * f.1 - radius * radius;
    let disc = qb * qb - 4.0 * qa * qc;
    if qa == 0.0 {
        return Vec::new();
    }
    let t = -qb / (2.0 * qa);
    let p = (a.0 + d.0 * t, a.1 + d.1 * t);
    if (dist2(p, c) - radius).abs() <= ON_EDGE_TOL_MM {
        return vec![p];
    }
    if disc < 0.0 {
        return Vec::new();
    }
    let s = disc.sqrt();
    let t1 = (-qb - s) / (2.0 * qa);
    let t2 = (-qb + s) / (2.0 * qa);
    if t1 == t2 {
        vec![(a.0 + d.0 * t1, a.1 + d.1 * t1)]
    } else {
        vec![
            (a.0 + d.0 * t1, a.1 + d.1 * t1),
            (a.0 + d.0 * t2, a.1 + d.1 * t2),
        ]
    }
}

// py: lathe_cam/section_boolean.py::_circle_circle @ 826b3d3054e7
pub fn _circle_circle(c0: (f64, f64), r0: f64, c1: (f64, f64), r1: f64) -> Vec<(f64, f64)> {
    let d = dist2(c0, c1);
    if d < 1e-12 || d > r0 + r1 + ON_EDGE_TOL_MM || d < (r0 - r1).abs() - ON_EDGE_TOL_MM {
        return Vec::new();
    }
    let x = (d * d + r0 * r0 - r1 * r1) / (2.0 * d);
    let h2 = r0 * r0 - x * x;
    let h = h2.max(0.0).sqrt();
    let ux = (c1.0 - c0.0) / d;
    let uy = (c1.1 - c0.1) / d;
    let base = (c0.0 + ux * x, c0.1 + uy * x);
    vec![
        (base.0 - uy * h, base.1 + ux * h),
        (base.0 + uy * h, base.1 - ux * h),
    ]
}

// py: lathe_cam/section_boolean.py::_crossings @ 74cb0cc75ae3
pub fn _crossings(e: &Edge, f: &Edge) -> Vec<(f64, f64)> {
    if e.kind == "line" && f.kind == "line" {
        let d1 = _sub(e.b, e.a);
        let d2 = _sub(f.b, f.a);
        let den = _cross(d1, d2);
        if den.abs() <= 1e-15 * (sc_py::py_hypot(d1.0, d1.1) * sc_py::py_hypot(d2.0, d2.1)) {
            return Vec::new();
        }
        let t = _cross(_sub(f.a, e.a), d2) / den;
        return vec![(e.a.0 + d1.0 * t, e.a.1 + d1.1 * t)];
    }
    if e.kind == "line" {
        return _line_circle(
            e.a,
            e.b,
            f.c.expect("arc center"),
            f.radius.expect("arc radius"),
        );
    }
    if f.kind == "line" {
        return _line_circle(
            f.a,
            f.b,
            e.c.expect("arc center"),
            e.radius.expect("arc radius"),
        );
    }
    let ec = e.c.expect("arc center");
    let er = e.radius.expect("arc radius");
    let fc = f.c.expect("arc center");
    let fr = f.radius.expect("arc radius");
    if dist2(ec, fc) <= VERTEX_TOL_MM && (er - fr).abs() <= VERTEX_TOL_MM {
        return Vec::new();
    }
    _circle_circle(ec, er, fc, fr)
}

// py: lathe_cam/section_boolean.py::_boxes_meet @ 87b1e1798174
pub fn _boxes_meet(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64), tol: f64) -> bool {
    !(a.1 < b.0 - tol || b.1 < a.0 - tol || a.3 < b.2 - tol || b.3 < a.2 - tol)
}

#[derive(Debug, Clone, Default)]
pub struct _Vertices {
    pub points: Vec<(f64, f64)>,
}

impl _Vertices {
    // py: lathe_cam/section_boolean.py::_Vertices.__init__ @ 6fe8b1d4e895
    pub fn __init__() -> Self {
        Self { points: Vec::new() }
    }

    // py: lathe_cam/section_boolean.py::_Vertices.get @ f1f470d14911
    pub fn get(&mut self, p: (f64, f64)) -> (f64, f64) {
        for &q in &self.points {
            if dist2(p, q) <= VERTEX_TOL_MM {
                return q;
            }
        }
        self.points.push(p);
        p
    }
}

// py: lathe_cam/section_boolean.py::_split @ 427557425a94
pub fn _split(
    edges_a: &[Edge],
    edges_b: &[Edge],
    vertices: &mut _Vertices,
) -> (Vec<Vec<Edge>>, Vec<Vec<Edge>>) {
    let na = edges_a.len();
    let nb = edges_b.len();
    let mut cuts_a: Vec<Vec<(f64, f64)>> = vec![Vec::new(); na];
    let mut cuts_b: Vec<Vec<(f64, f64)>> = vec![Vec::new(); nb];

    for (ia, e) in edges_a.iter().enumerate() {
        let box_e = e.r#box();
        for (ib, f) in edges_b.iter().enumerate() {
            if !_boxes_meet(box_e, f.r#box(), 10.0 * ON_EDGE_TOL_MM) {
                continue;
            }
            let mut points = Vec::new();
            for p in [e.a, e.b] {
                if f.distance(p) <= ON_EDGE_TOL_MM {
                    points.push(p);
                }
            }
            for p in [f.a, f.b] {
                if e.distance(p) <= ON_EDGE_TOL_MM {
                    points.push(p);
                }
            }
            for p in _crossings(e, f) {
                if e.distance(p) <= ON_EDGE_TOL_MM && f.distance(p) <= ON_EDGE_TOL_MM {
                    points.push(p);
                }
            }
            for p in points {
                let snapped = vertices.get(p);
                cuts_a[ia].push(snapped);
                cuts_b[ib].push(snapped);
            }
        }
    }

    let build_chains =
        |edges: &[Edge], cuts: &[Vec<(f64, f64)>], verts: &mut _Vertices| -> Vec<Vec<Edge>> {
            let mut out = Vec::with_capacity(edges.len());
            for (i, e) in edges.iter().enumerate() {
                let a = verts.get(e.a);
                let b = verts.get(e.b);
                let mut inner_map: IndexMap<(u64, u64), (f64, f64)> = IndexMap::new();
                for &p in &cuts[i] {
                    if p != a && p != b {
                        inner_map.insert(pt_key(p), p);
                    }
                }
                let mut inner: Vec<(f64, f64)> = inner_map.into_values().collect();
                py_sort_by_key(&mut inner, |&p| PyFloat(e.param(p)), false);
                inner.retain(|&p| {
                    let u = e.param(p);
                    u > 0.0 && u < 1.0
                });
                let has_inner = !inner.is_empty();
                let mut chain = Vec::new();
                let mut prev = a;
                for p in inner.into_iter().chain(std::iter::once(b)) {
                    if dist2(prev, p) > MIN_PIECE_MM || (e.kind == "arc" && prev == p && !has_inner)
                    {
                        let piece = if (prev, p) != (e.a, e.b) {
                            e.piece(prev, p)
                        } else {
                            Edge {
                                kind: e.kind.clone(),
                                a,
                                b,
                                c: e.c,
                                radius: e.radius,
                                sweep: e.sweep,
                                face_ids: e.face_ids.clone(),
                                axis: e.axis,
                            }
                        };
                        chain.push(piece);
                    }
                    prev = p;
                }
                for piece in &mut chain {
                    piece.a = verts.get(piece.a);
                    piece.b = verts.get(piece.b);
                }
                out.push(chain);
            }
            out
        };

    let out_a = build_chains(edges_a, &cuts_a, vertices);
    let out_b = build_chains(edges_b, &cuts_b, vertices);
    (out_a, out_b)
}

// py: lathe_cam/section_boolean.py::_same_curve @ cd584e9c1a55
pub fn _same_curve(e: &Edge, f: &Edge) -> bool {
    if e.kind != f.kind {
        return false;
    }
    if e.kind == "arc" {
        return dist2(e.c.expect("arc center"), f.c.expect("arc center")) <= 1e-7
            && (e.radius.expect("arc radius") - f.radius.expect("arc radius")).abs() <= 1e-7;
    }
    true
}

// py: lathe_cam/section_boolean.py::_common @ 0f4385268499
pub fn _common(piece: &Edge, others: &[Edge]) -> Option<&'static str> {
    let m = piece.point(0.5);
    for o in others {
        if !_same_curve(piece, o) || o.distance(m) > 1e-7 {
            continue;
        }
        if (o.a, o.b) == (piece.a, piece.b) {
            return Some("same");
        }
        if (o.a, o.b) == (piece.b, piece.a) {
            return Some("opposite");
        }
    }
    None
}

// py: lathe_cam/section_boolean.py::_classify @ e7afc6edd8e4
pub fn _classify(
    pieces: &[Edge],
    other_pieces: &[Edge],
    other_loops: &[Vec<Edge>],
) -> ScResult<Vec<&'static str>> {
    let mut out = Vec::with_capacity(pieces.len());
    for piece in pieces {
        if let Some(common) = _common(piece, other_pieces) {
            out.push(common);
            continue;
        }
        let m = piece.point(0.5);
        if on_boundary(other_loops, m, 1e-7) {
            return Err(ScError::custom(
                "Unsupported",
                "A section piece touches the other boundary at its middle point.".to_string(),
            ));
        }
        out.push(if winding(other_loops, m) != 0 {
            "inside"
        } else {
            "outside"
        });
    }
    Ok(out)
}

// py: lathe_cam/section_boolean.py::boolean @ fe5b05ce84a8
pub fn boolean(
    kind: &str,
    loops_a: &[Vec<Edge>],
    loops_b: &[Vec<Edge>],
) -> ScResult<Vec<Vec<Edge>>> {
    let loops_a = directed(loops_a);
    let loops_b = directed(loops_b);
    let mut vertices = _Vertices::__init__();
    let edges_a: Vec<Edge> = loops_a.iter().flat_map(|lp| lp.iter().cloned()).collect();
    let edges_b: Vec<Edge> = loops_b.iter().flat_map(|lp| lp.iter().cloned()).collect();
    let (split_a, split_b) = _split(&edges_a, &edges_b, &mut vertices);
    let pieces_a: Vec<Edge> = split_a.into_iter().flatten().collect();
    let pieces_b: Vec<Edge> = split_b.into_iter().flatten().collect();
    let class_a = _classify(&pieces_a, &pieces_b, &loops_b)?;
    let class_b = _classify(&pieces_b, &pieces_a, &loops_a)?;
    let mut keep = Vec::new();
    for (piece, where_) in pieces_a.into_iter().zip(class_a.into_iter()) {
        if (kind == "cut" && matches!(where_, "outside" | "opposite"))
            || (kind == "fuse" && matches!(where_, "outside" | "same"))
            || (kind == "common" && matches!(where_, "inside" | "same"))
        {
            keep.push(piece);
        }
    }
    for (piece, where_) in pieces_b.into_iter().zip(class_b.into_iter()) {
        if kind == "cut" && where_ == "inside" {
            keep.push(piece.reversed());
        } else if (kind == "fuse" && where_ == "outside")
            || (kind == "common" && where_ == "inside")
        {
            keep.push(piece);
        }
    }
    _link(&keep)
}

// py: lathe_cam/section_boolean.py::_direction @ 9f5d0dbb7eeb
pub fn _direction(e: &Edge, at_start: bool) -> (f64, f64) {
    let d = if e.kind == "line" {
        _sub(e.b, e.a)
    } else {
        let p = if at_start { e.a } else { e.b };
        let radial = _sub(p, e.c.expect("arc center"));
        if e.sweep.expect("arc sweep") > 0.0 {
            (-radial.1, radial.0)
        } else {
            (radial.1, -radial.0)
        }
    };
    let n = sc_py::py_hypot(d.0, d.1);
    (d.0 / n, d.1 / n)
}

// py: lathe_cam/section_boolean.py::_link @ fee808379340
pub fn _link(pieces: &[Edge]) -> ScResult<Vec<Vec<Edge>>> {
    let mut outgoing: IndexMap<(u64, u64), Vec<usize>> = IndexMap::new();
    for (i, p) in pieces.iter().enumerate() {
        outgoing.entry(pt_key(p.a)).or_default().push(i);
    }
    let mut used = vec![false; pieces.len()];
    let mut loops = Vec::new();
    let two_pi = 2.0 * PI;
    for start in 0..pieces.len() {
        if used[start] {
            continue;
        }
        let mut r#loop = Vec::new();
        let mut i = start;
        loop {
            used[i] = true;
            r#loop.push(pieces[i].clone());
            let end = pieces[i].b;
            if end == pieces[start].a {
                break;
            }
            let mut options: Vec<usize> = outgoing
                .get(&pt_key(end))
                .map(|v| v.iter().copied().filter(|&j| !used[j]).collect())
                .unwrap_or_default();
            if options.is_empty() {
                return Err(ScError::custom(
                    "Unsupported",
                    "The result section does not close.".to_string(),
                ));
            }
            if options.len() > 1 {
                let back_raw = _direction(&pieces[i], false);
                let back = (-back_raw.0, -back_raw.1);
                py_sort_by_key(
                    &mut options,
                    |&j| {
                        let d = _direction(&pieces[j], true);
                        let raw = _cross(d, back).atan2(d.0 * back.0 + d.1 * back.1);
                        let ang = py_mod_f64(raw, two_pi).unwrap_or(raw);
                        PyFloat(ang)
                    },
                    false,
                );
            }
            i = options[0];
        }
        loops.push(r#loop);
    }
    Ok(loops)
}

// py: lathe_cam/section_boolean.py::unify @ c7574de82861
pub fn unify(r#loop: &[Edge]) -> Vec<Edge> {
    let joinable = |e: &Edge, f: &Edge| -> bool {
        if e.kind != f.kind || e.axis != f.axis {
            return false;
        }
        if e.kind == "line" {
            let d1 = _sub(e.b, e.a);
            let d2 = _sub(f.b, f.a);
            let n1 = sc_py::py_hypot(d1.0, d1.1);
            let n2 = sc_py::py_hypot(d2.0, d2.1);
            return _cross(d1, d2).abs() <= 1e-12 * n1 * n2 && d1.0 * d2.0 + d1.1 * d2.1 > 0.0;
        }
        let ec = e.c.expect("arc center");
        let fc = f.c.expect("arc center");
        let er = e.radius.expect("arc radius");
        let fr = f.radius.expect("arc radius");
        let es = e.sweep.expect("arc sweep");
        let fs = f.sweep.expect("arc sweep");
        dist2(ec, fc) <= 1e-7
            && (er - fr).abs() <= 1e-7
            && es * fs > 0.0
            && (es + fs).abs() < 2.0 * PI - 1e-9
    };

    let joined = |e: &Edge, f: &Edge| -> Edge {
        let mut face_set: BTreeSet<i64> = BTreeSet::new();
        for &id in e.face_ids.iter().chain(f.face_ids.iter()) {
            face_set.insert(id);
        }
        let faces: Vec<i64> = face_set.into_iter().collect();
        if e.kind == "line" {
            Edge {
                kind: "line".to_string(),
                a: e.a,
                b: f.b,
                c: None,
                radius: None,
                sweep: None,
                face_ids: faces,
                axis: e.axis,
            }
        } else {
            Edge {
                kind: "arc".to_string(),
                a: e.a,
                b: f.b,
                c: e.c,
                radius: e.radius,
                sweep: Some(e.sweep.expect("arc sweep") + f.sweep.expect("arc sweep")),
                face_ids: faces,
                axis: e.axis,
            }
        }
    };

    let mut edges = r#loop.to_vec();
    let mut changed = true;
    while changed && edges.len() > 1 {
        changed = false;
        let len = edges.len();
        for i in 0..len {
            let j = (i + 1) % len;
            if i != j && joinable(&edges[i], &edges[j]) {
                edges[i] = joined(&edges[i], &edges[j]);
                edges.remove(j);
                changed = true;
                break;
            }
        }
    }
    edges
}

// --- conversion from and to the section edge records --------------------------------------

// py: lathe_cam/section_boolean.py::from_section @ 509a36acfc94
pub fn from_section(loops_data: &[JsonMap<String, Value>]) -> ScResult<Vec<Vec<Edge>>> {
    let mut loops = Vec::new();
    for lp in loops_data {
        let mut edges = Vec::new();
        let records = lp
            .get("edges")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("edges".to_string()))?;
        for rec_val in records {
            let record = rec_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("edge record must be object".to_string()))?;
            let pts_arr = record
                .get("points_zr")
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("points_zr".to_string()))?;
            let parse_pt = |v: &Value| -> ScResult<(f64, f64)> {
                let arr = v
                    .as_array()
                    .ok_or_else(|| ScError::TypeError("point must be array".to_string()))?;
                Ok((
                    arr[0].as_f64().unwrap_or(0.0),
                    arr[1].as_f64().unwrap_or(0.0),
                ))
            };
            let a = parse_pt(&pts_arr[0])?;
            let b = parse_pt(&pts_arr[pts_arr.len() - 1])?;
            let mut max_abs_r = 0.0_f64;
            for pv in pts_arr {
                let pt = parse_pt(pv)?;
                if pt.1.abs() > max_abs_r {
                    max_abs_r = pt.1.abs();
                }
            }
            let axis = max_abs_r < 1e-8;
            let face_ids: Vec<i64> = record
                .get("face_ids")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
                .unwrap_or_default();
            match record.get("kind").and_then(Value::as_str) {
                Some("line") => {
                    edges.push(Edge {
                        kind: "line".to_string(),
                        a,
                        b,
                        c: None,
                        radius: None,
                        sweep: None,
                        face_ids,
                        axis,
                    });
                }
                Some("arc") => {
                    let center = parse_pt(
                        record
                            .get("center_zr_mm")
                            .ok_or_else(|| ScError::KeyError("center_zr_mm".to_string()))?,
                    )?;
                    let radius = record["radius_mm"].as_f64().unwrap_or(0.0);
                    let sweep = record["sweep_rad"].as_f64().unwrap_or(0.0);
                    edges.push(Edge {
                        kind: "arc".to_string(),
                        a,
                        b,
                        c: Some(center),
                        radius: Some(radius),
                        sweep: Some(sweep),
                        face_ids,
                        axis: false,
                    });
                }
                _ => {
                    return Err(ScError::custom(
                        "Unsupported",
                        "The section has a curve that is not a line or an arc.".to_string(),
                    ));
                }
            }
        }
        loops.push(edges);
    }
    Ok(loops)
}

// py: lathe_cam/section_boolean.py::polygon @ de4c4fe2f086
pub fn polygon(points: &[(f64, f64)], face_ids: &[i64]) -> Vec<Vec<Edge>> {
    let mut edges = Vec::new();
    let n = points.len();
    for i in 0..n {
        let a = points[i];
        let b = points[(i + 1) % n];
        if dist2(a, b) > MIN_PIECE_MM {
            edges.push(Edge {
                kind: "line".to_string(),
                a,
                b,
                c: None,
                radius: None,
                sweep: None,
                face_ids: face_ids.to_vec(),
                axis: a.1.abs() < 1e-12 && b.1.abs() < 1e-12,
            });
        }
    }
    vec![edges]
}
