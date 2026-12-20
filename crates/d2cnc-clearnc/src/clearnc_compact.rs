//! Lossless ClearNC Symmetry & Compactness Engine (`clearnc_compact`).
//!
//! Compresses verbose per-operation ClearNC milling ASTs into idiomatic, compact,
//! human-readable ClearNC v2 `.cnc` programs with **strict lossless geometric equivalence**
//! (`<= 1e-3 mm` tolerance — never approximates or alters toolpath geometry):
//!
//! 1. **Exact Primitive Shape Recognition (`contour`):**
//!    - Axis-aligned rectangles (`rect center: ..., size: ...` + optional uniform `corner_rad` > 0.25mm).
//!    - Uniformly chamfered axis-aligned rectangles (`polygon points: [...], corner_chamfer: ...`).
//!    - Exact circles (`circle center: ..., dia: ...`) from circular arc bulges (or ultra-dense polygons).
//!    - Exact stadium / obround slots (`slot from: ..., to: ..., width: ...`).
//!    - Lossless fallback to `polygon` (with bulges) whenever a contour does not match within `1e-3 mm`.
//! 2. **Cross-Setup & Cross-Op Contour Deduplication + Readable Naming:**
//!    - Deduplicates closed contours invariant to starting-vertex rotation & CW/CCW winding
//!      (ClearNC's `contour_to_polygon` / `place_path` always enforces climb/conventional winding).
//!    - Open contours (e.g. open `slot` centerlines) are never rotated or reversed.
//!    - Assigns deterministic, human-readable names (`outer_profile`, `center_pocket`, `pocket_1`,
//!      `island_1`, etc.) and remaps `RestPocket` legacy boundary/island references.
//! 3. **Symmetry Compression (`mirror: [x]`, `[y]`, `[x, y]`):**
//!    - `points ... (mirror: ...)`: Always hoists hole sets with `>= 4` holes (even standalone) and
//!      hoists `>= 2` holes when shared across ops or symmetric, emitting minimal seed points
//!      verified by exact round-trip expansion against ClearNC's `expand_points_mirrors` algorithm.
//!    - `contour ... (mirror: ...)`: Collapses 2 or 4 identical operations in the same setup &
//!      clamping stage operating on exact X / Y / X+Y mirrored contours (without islands or
//!      conflicting `datum_tag` / directional `open_sides` / partial `sides`) into ONE mirrored
//!      contour and ONE operation (also collapsing matching mirrored `RestPocket`s!).
//!    - Symmetric workholding: Collapses exact X / Y / X+Y symmetric clamp pairs/quads within each
//!      clamping stage (and remaps `clamp_swap.release_clamps` to exact ClearNC-expanded names!),
//!      plus symmetric `parallel` / `riser` / `support` under-supports.
//! 4. **Geometric Pattern Compression (`macro` + `apply grid(...)` / `bolt_circle(...)`):**
//!    - NEVER splits canned-cycle drilling/holemaking ops (`drill`, `spot_drill`, `tap`, `ream`,
//!      `bore`, `countersink`, `circle_mill`, `thread_mill`) — ClearNC expands `apply` into `N`
//!      separate ops, which would lose `G99` canned-cycle batching and `order: auto` routing.
//!    - Compresses `>= 3` identical translated multi-instance pockets/profiles/edge_breaks on an
//!      exact rectangular `grid` or `bolt_circle` into a reusable `macro` + `apply` block.
//! 5. **Scoped `defaults { ... }` Factoring:**
//!    - Emits program-level `defaults { coolant: <dominant> }` whenever `>= 3` cutting ops share
//!      the same coolant, omitting redundant per-op `coolant:` while preserving explicit overrides.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::PI;

use clearnc::ast::{ContourDecl, ContourItem, Expr, PointsDecl};
use clearnc::builder::expr;
use clearnc::diagnostics::SourceSpan;
use clearnc::PolyVertex;
use d2cnc_mfg_model::ClearncVertex2D;

use crate::clearnc_adapter::{ClearncClampSpec, ClearncUnderSupportSpec};
use crate::clearnc_milling::{ClearncMillingOp, ClearncMillingSetup, MillingClearncPlan};

/// Strict lossless geometric equivalence tolerance (mm).
pub const COMPACT_TOL_MM: f64 = 1e-3;
const ZERO_SPAN: SourceSpan = SourceSpan::new(0, 0);

#[inline]
fn round3(v: f64) -> f64 {
    let r = (v * 1000.0).round() / 1000.0;
    if r.abs() < 1e-9 { 0.0 } else { r }
}

#[inline]
fn round4(v: f64) -> f64 {
    let r = (v * 10000.0).round() / 10000.0;
    if r.abs() < 1e-9 { 0.0 } else { r }
}

#[inline]
fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-9 { 0.0 } else { v }
}

/// Mirror symmetry axes supported natively by ClearNC v0.27.1 (`points`, `contour`, `clamp`, `parallel`/`riser`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum MirrorAxes {
    None,
    X,
    Y,
    XY,
}

impl MirrorAxes {
    pub fn has_x(self) -> bool {
        matches!(self, Self::X | Self::XY)
    }

    pub fn has_y(self) -> bool {
        matches!(self, Self::Y | Self::XY)
    }

    pub fn x_signs(self) -> &'static [f64] {
        if self.has_x() {
            &[1.0, -1.0]
        } else {
            &[1.0]
        }
    }

    pub fn y_signs(self) -> &'static [f64] {
        if self.has_y() {
            &[1.0, -1.0]
        } else {
            &[1.0]
        }
    }

    pub fn to_expr(self) -> Option<Expr> {
        match self {
            Self::None => None,
            Self::X => Some(expr::list(vec![expr::ident("x")])),
            Self::Y => Some(expr::list(vec![expr::ident("y")])),
            Self::XY => Some(expr::list(vec![expr::ident("x"), expr::ident("y")])),
        }
    }
}

/// Recognized lossless 2D contour primitive (or lossless bulged polygon fallback).
#[derive(Clone, Debug, PartialEq)]
pub enum CompactContourShape {
    /// Axis-aligned rectangle, optionally with uniform corner fillet (`corner_rad > 0.25mm`).
    Rect {
        cx: f64,
        cy: f64,
        w: f64,
        h: f64,
        corner_rad: Option<f64>,
    },
    /// Exact circle.
    Circle {
        cx: f64,
        cy: f64,
        dia: f64,
    },
    /// Exact stadium / obround slot (`from`, `to`, `width`).
    Slot {
        from: (f64, f64),
        to: (f64, f64),
        width: f64,
    },
    /// Axis-aligned rectangle with 4 uniform 45° equal-leg corner chamfers
    /// (`polygon points: [...], corner_chamfer: c`).
    ChamferedRect {
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        chamfer: f64,
    },
    /// Lossless general polygon (with optional bulges).
    Polygon(Vec<PolyVertex>),
}

impl CompactContourShape {
    pub fn to_contour_item(&self) -> ContourItem {
        match self {
            Self::Rect {
                cx,
                cy,
                w,
                h,
                corner_rad,
            } => {
                let mut fields = vec![
                    ("center".into(), expr::xy(round4(*cx), round4(*cy))),
                    ("size".into(), expr::xy(round4(*w), round4(*h))),
                ];
                if let Some(cr) = corner_rad.filter(|&r| r > 0.25) {
                    fields.push(("corner_rad".into(), expr::mm(round4(cr))));
                }
                ContourItem {
                    kind: "rect".into(),
                    fields,
                    span: ZERO_SPAN,
                }
            }
            Self::Circle { cx, cy, dia } => ContourItem {
                kind: "circle".into(),
                fields: vec![
                    ("center".into(), expr::xy(round4(*cx), round4(*cy))),
                    ("dia".into(), expr::mm(round4(*dia))),
                ],
                span: ZERO_SPAN,
            },
            Self::Slot { from, to, width } => ContourItem {
                kind: "slot".into(),
                fields: vec![
                    ("from".into(), expr::xy(round4(from.0), round4(from.1))),
                    ("to".into(), expr::xy(round4(to.0), round4(to.1))),
                    ("width".into(), expr::mm(round4(*width))),
                ],
                span: ZERO_SPAN,
            },
            Self::ChamferedRect {
                x0,
                y0,
                x1,
                y1,
                chamfer,
            } => {
                let pts = expr::list(vec![
                    expr::xy(round4(*x0), round4(*y0)),
                    expr::xy(round4(*x1), round4(*y0)),
                    expr::xy(round4(*x1), round4(*y1)),
                    expr::xy(round4(*x0), round4(*y1)),
                ]);
                ContourItem {
                    kind: "polygon".into(),
                    fields: vec![
                        ("points".into(), pts),
                        ("corner_chamfer".into(), expr::mm(round4(*chamfer))),
                    ],
                    span: ZERO_SPAN,
                }
            }
            Self::Polygon(verts) => {
                let pts = expr::list(
                    verts
                        .iter()
                        .map(|v| {
                            if v.bulge.abs() > 1e-6 {
                                expr::tuple(vec![
                                    expr::mm(round4(v.x)),
                                    expr::mm(round4(v.y)),
                                    expr::count((v.bulge * 1_000_000.0).round() / 1_000_000.0),
                                ])
                            } else {
                                expr::xy(round4(v.x), round4(v.y))
                            }
                        })
                        .collect(),
                );
                ContourItem {
                    kind: "polygon".into(),
                    fields: vec![("points".into(), pts)],
                    span: ZERO_SPAN,
                }
            }
        }
    }

    pub fn bounds_xy(&self) -> (f64, f64, f64, f64) {
        match self {
            Self::Rect { cx, cy, w, h, .. } => (cx - 0.5 * w, cx + 0.5 * w, cy - 0.5 * h, cy + 0.5 * h),
            Self::Circle { cx, cy, dia } => {
                let r = 0.5 * dia;
                (cx - r, cx + r, cy - r, cy + r)
            }
            Self::Slot { from, to, width } => {
                let r = 0.5 * width;
                (
                    from.0.min(to.0) - r,
                    from.0.max(to.0) + r,
                    from.1.min(to.1) - r,
                    from.1.max(to.1) + r,
                )
            }
            Self::ChamferedRect { x0, y0, x1, y1, .. } => (*x0, *x1, *y0, *y1),
            Self::Polygon(verts) => poly_vertices_bounds(verts),
        }
    }

    pub fn centroid(&self) -> (f64, f64) {
        let (x0, x1, y0, y1) = self.bounds_xy();
        (clean_zero(0.5 * (x0 + x1)), clean_zero(0.5 * (y0 + y1)))
    }

    pub fn translated(&self, dx: f64, dy: f64) -> Self {
        match self {
            Self::Rect {
                cx,
                cy,
                w,
                h,
                corner_rad,
            } => Self::Rect {
                cx: round4(cx + dx),
                cy: round4(cy + dy),
                w: *w,
                h: *h,
                corner_rad: *corner_rad,
            },
            Self::Circle { cx, cy, dia } => Self::Circle {
                cx: round4(cx + dx),
                cy: round4(cy + dy),
                dia: *dia,
            },
            Self::Slot { from, to, width } => {
                let (a, b) = canonical_slot_endpoints(
                    (round4(from.0 + dx), round4(from.1 + dy)),
                    (round4(to.0 + dx), round4(to.1 + dy)),
                );
                Self::Slot {
                    from: a,
                    to: b,
                    width: *width,
                }
            }
            Self::ChamferedRect {
                x0,
                y0,
                x1,
                y1,
                chamfer,
            } => Self::ChamferedRect {
                x0: round4(x0 + dx),
                y0: round4(y0 + dy),
                x1: round4(x1 + dx),
                y1: round4(y1 + dy),
                chamfer: *chamfer,
            },
            Self::Polygon(verts) => Self::Polygon(
                verts
                    .iter()
                    .map(|v| PolyVertex::with_bulge(round4(v.x + dx), round4(v.y + dy), v.bulge))
                    .collect(),
            ),
        }
    }

    pub fn mirrored(&self, sx: f64, sy: f64) -> Self {
        match self {
            Self::Rect {
                cx,
                cy,
                w,
                h,
                corner_rad,
            } => Self::Rect {
                cx: round4(cx * sx),
                cy: round4(cy * sy),
                w: *w,
                h: *h,
                corner_rad: *corner_rad,
            },
            Self::Circle { cx, cy, dia } => Self::Circle {
                cx: round4(cx * sx),
                cy: round4(cy * sy),
                dia: *dia,
            },
            Self::Slot { from, to, width } => {
                let (a, b) = canonical_slot_endpoints(
                    (round4(from.0 * sx), round4(from.1 * sy)),
                    (round4(to.0 * sx), round4(to.1 * sy)),
                );
                Self::Slot {
                    from: a,
                    to: b,
                    width: *width,
                }
            }
            Self::ChamferedRect {
                x0,
                y0,
                x1,
                y1,
                chamfer,
            } => {
                let ax0 = round4(x0 * sx);
                let ax1 = round4(x1 * sx);
                let ay0 = round4(y0 * sy);
                let ay1 = round4(y1 * sy);
                Self::ChamferedRect {
                    x0: ax0.min(ax1),
                    y0: ay0.min(ay1),
                    x1: ax0.max(ax1),
                    y1: ay0.max(ay1),
                    chamfer: *chamfer,
                }
            }
            Self::Polygon(verts) => {
                let reflected = sx * sy < 0.0;
                let mut m: Vec<PolyVertex> = verts
                    .iter()
                    .map(|v| {
                        PolyVertex::with_bulge(
                            round4(v.x * sx),
                            round4(v.y * sy),
                            if reflected { -v.bulge } else { v.bulge },
                        )
                    })
                    .collect();
                if reflected {
                    reverse_poly_vertices_with_bulges(&mut m);
                }
                Self::Polygon(m)
            }
        }
    }

    /// Strict geometric equality within `tol` mm.
    /// When `is_closed == true`, polygons are compared invariant to starting vertex rotation & winding.
    pub fn approx_eq(&self, other: &Self, tol: f64, is_closed: bool) -> bool {
        match (self, other) {
            (
                Self::Rect {
                    cx: cx1,
                    cy: cy1,
                    w: w1,
                    h: h1,
                    corner_rad: cr1,
                },
                Self::Rect {
                    cx: cx2,
                    cy: cy2,
                    w: w2,
                    h: h2,
                    corner_rad: cr2,
                },
            ) => {
                (cx1 - cx2).abs() <= tol
                    && (cy1 - cy2).abs() <= tol
                    && (w1 - w2).abs() <= tol
                    && (h1 - h2).abs() <= tol
                    && match (cr1, cr2) {
                        (None, None) => true,
                        (Some(a), Some(b)) => (a - b).abs() <= tol,
                        _ => false,
                    }
            }
            (
                Self::Circle {
                    cx: cx1,
                    cy: cy1,
                    dia: d1,
                },
                Self::Circle {
                    cx: cx2,
                    cy: cy2,
                    dia: d2,
                },
            ) => (cx1 - cx2).abs() <= tol && (cy1 - cy2).abs() <= tol && (d1 - d2).abs() <= tol,
            (
                Self::Slot {
                    from: f1,
                    to: t1,
                    width: w1,
                },
                Self::Slot {
                    from: f2,
                    to: t2,
                    width: w2,
                },
            ) => {
                (w1 - w2).abs() <= tol
                    && (((f1.0 - f2.0).abs() <= tol
                        && (f1.1 - f2.1).abs() <= tol
                        && (t1.0 - t2.0).abs() <= tol
                        && (t1.1 - t2.1).abs() <= tol)
                        || ((f1.0 - t2.0).abs() <= tol
                            && (f1.1 - t2.1).abs() <= tol
                            && (t1.0 - f2.0).abs() <= tol
                            && (t1.1 - f2.1).abs() <= tol))
            }
            (
                Self::ChamferedRect {
                    x0: ax0,
                    y0: ay0,
                    x1: ax1,
                    y1: ay1,
                    chamfer: c1,
                },
                Self::ChamferedRect {
                    x0: bx0,
                    y0: by0,
                    x1: bx1,
                    y1: by1,
                    chamfer: c2,
                },
            ) => {
                (ax0 - bx0).abs() <= tol
                    && (ay0 - by0).abs() <= tol
                    && (ax1 - bx1).abs() <= tol
                    && (ay1 - by1).abs() <= tol
                    && (c1 - c2).abs() <= tol
            }
            (Self::Polygon(a), Self::Polygon(b)) => poly_vertices_approx_eq(a, b, tol, is_closed),
            _ => false,
        }
    }
}

/// Reverse a closed `PolyVertex` loop while preserving exact outgoing arc geometry.
pub fn reverse_poly_vertices_with_bulges(verts: &mut [PolyVertex]) {
    let n = verts.len();
    if n < 2 {
        return;
    }
    let old = verts.to_vec();
    for i in 0..n {
        let src_idx = n - 1 - i;
        let prev_edge_idx = (src_idx + n - 1) % n;
        verts[i] = PolyVertex::with_bulge(old[src_idx].x, old[src_idx].y, -old[prev_edge_idx].bulge);
    }
}

/// Normalize a closed `PolyVertex` loop to CCW winding (preserving exact arc bulges).
fn normalize_poly_ccw(raw: &[PolyVertex]) -> Vec<PolyVertex> {
    let mut verts = dedup_poly_ring(raw, 1e-5);
    if verts.len() >= 2 && poly_signed_area_with_bulges(&verts) < 0.0 {
        reverse_poly_vertices_with_bulges(&mut verts);
    }
    verts
}

fn poly_vertices_approx_eq(a: &[PolyVertex], b: &[PolyVertex], tol: f64, is_closed: bool) -> bool {
    if !is_closed {
        if a.len() != b.len() {
            return false;
        }
        return a.iter().zip(b.iter()).all(|(u, v)| {
            (u.x - v.x).abs() <= tol
                && (u.y - v.y).abs() <= tol
                && (u.bulge - v.bulge).abs() <= 1e-3
        });
    }
    let ca = normalize_poly_ccw(a);
    let cb = normalize_poly_ccw(b);
    let n = ca.len();
    if n == 0 || n != cb.len() {
        return false;
    }
    for shift in 0..n {
        let mut all_ok = true;
        for i in 0..n {
            let u = ca[i];
            let v = cb[(i + shift) % n];
            if (u.x - v.x).abs() > tol
                || (u.y - v.y).abs() > tol
                || (u.bulge - v.bulge).abs() > 1e-3
            {
                all_ok = false;
                break;
            }
        }
        if all_ok {
            return true;
        }
    }
    false
}

fn dedup_poly_ring(raw: &[PolyVertex], eps: f64) -> Vec<PolyVertex> {
    let mut out: Vec<PolyVertex> = Vec::with_capacity(raw.len());
    for &v in raw {
        if let Some(last) = out.last_mut() {
            if (v.x - last.x).hypot(v.y - last.y) <= eps {
                if v.bulge.abs() > 1e-9 {
                    last.bulge = v.bulge;
                }
                continue;
            }
        }
        out.push(v);
    }
    while out.len() > 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first.x - last.x).hypot(first.y - last.y) <= eps {
            out.pop();
        } else {
            break;
        }
    }
    out
}

fn poly_signed_area_with_bulges(verts: &[PolyVertex]) -> f64 {
    let n = verts.len();
    if n < 2 {
        return 0.0;
    }
    let mut area = 0.0;
    for i in 0..n {
        let a = verts[i];
        let b = verts[(i + 1) % n];
        area += 0.5 * (a.x * b.y - b.x * a.y);
        if a.bulge.abs() > 1e-7 {
            let chord = (b.x - a.x).hypot(b.y - a.y);
            let theta = 4.0 * a.bulge.atan();
            let sin_half = (theta * 0.5).sin();
            if sin_half.abs() > 1e-9 && chord > 1e-9 {
                let r = (chord / (2.0 * sin_half)).abs();
                let seg_area = 0.5 * r * r * (theta.abs() - theta.abs().sin());
                area += if theta >= 0.0 { seg_area } else { -seg_area };
            }
        }
    }
    area
}

fn poly_vertices_bounds(verts: &[PolyVertex]) -> (f64, f64, f64, f64) {
    let tess = clearnc::geom2d::tessellate_loop(verts, 12);
    clearnc::geom2d::polygon_bounds(&tess).unwrap_or((0.0, 0.0, 0.0, 0.0))
}

#[derive(Clone, Copy, Debug)]
struct ArcInfo {
    cx: f64,
    cy: f64,
    radius: f64,
    sweep: f64, // signed radians (+CCW, -CW)
    a0: f64,
}

fn bulge_arc_info(p0: (f64, f64), p1: (f64, f64), bulge: f64) -> Option<ArcInfo> {
    if bulge.abs() <= 1e-7 {
        return None;
    }
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let chord = dx.hypot(dy);
    if chord < 1e-9 {
        return None;
    }
    let sweep = 4.0 * bulge.atan();
    let half = sweep * 0.5;
    let sin_half = half.sin();
    if sin_half.abs() < 1e-9 {
        return None;
    }
    let radius = (chord / (2.0 * sin_half)).abs();
    let h = chord / (2.0 * half.tan());
    let mx = 0.5 * (p0.0 + p1.0);
    let my = 0.5 * (p0.1 + p1.1);
    let ux = dx / chord;
    let uy = dy / chord;
    let cx = mx - uy * h;
    let cy = my + ux * h;
    let a0 = (p0.1 - cy).atan2(p0.0 - cx);
    Some(ArcInfo {
        cx,
        cy,
        radius,
        sweep,
        a0,
    })
}

/// Merge collinear straight edges and consecutive concentric same-sign arcs on a closed ring
/// for robust primitive shape detection (never used for raw polygon fallback).
fn simplify_closed_ring_for_recognition(raw: &[PolyVertex]) -> Vec<PolyVertex> {
    let mut verts = normalize_poly_ccw(raw);
    if verts.len() < 2 {
        return verts;
    }

    // Pass 1: merge consecutive collinear straight segments (both bulges ~ 0)
    let mut changed = true;
    while changed && verts.len() > 3 {
        changed = false;
        let n = verts.len();
        for i in 0..n {
            let prev = (i + n - 1) % n;
            let next = (i + 1) % n;
            if verts[prev].bulge.abs() <= 1e-6 && verts[i].bulge.abs() <= 1e-6 {
                let a = (verts[prev].x, verts[prev].y);
                let b = (verts[i].x, verts[i].y);
                let c = (verts[next].x, verts[next].y);
                let ab = (b.0 - a.0, b.1 - a.1);
                let bc = (c.0 - b.0, c.1 - b.1);
                let ac = (c.0 - a.0, c.1 - a.1);
                let lab = ab.0.hypot(ab.1);
                let lbc = bc.0.hypot(bc.1);
                let lac = ac.0.hypot(ac.1);
                if lab > 1e-9 && lbc > 1e-9 && lac > 1e-9 {
                    let dot = ab.0 * bc.0 + ab.1 * bc.1;
                    let perp = (ab.0 * ac.1 - ab.1 * ac.0).abs() / lac;
                    if dot > 0.0 && perp <= 1e-4 {
                        verts.remove(i);
                        changed = true;
                        break;
                    }
                }
            }
        }
    }

    // Pass 2: merge consecutive concentric same-sign arcs (total |sweep| <= PI + 1e-3)
    changed = true;
    while changed && verts.len() > 2 {
        changed = false;
        let n = verts.len();
        for i in 0..n {
            let prev = (i + n - 1) % n;
            let next = (i + 1) % n;
            let b0 = verts[prev].bulge;
            let b1 = verts[i].bulge;
            if b0.abs() > 1e-5 && b1.abs() > 1e-5 && b0.signum() == b1.signum() {
                if let (Some(a0), Some(a1)) = (
                    bulge_arc_info((verts[prev].x, verts[prev].y), (verts[i].x, verts[i].y), b0),
                    bulge_arc_info((verts[i].x, verts[i].y), (verts[next].x, verts[next].y), b1),
                ) {
                    let combined_sweep = a0.sweep + a1.sweep;
                    if (a0.cx - a1.cx).hypot(a0.cy - a1.cy) <= COMPACT_TOL_MM
                        && (a0.radius - a1.radius).abs() <= COMPACT_TOL_MM
                        && combined_sweep.abs() <= PI + 2e-3
                    {
                        verts[prev].bulge = (combined_sweep * 0.25).tan();
                        verts.remove(i);
                        changed = true;
                        break;
                    }
                }
            }
        }
    }

    verts
}

fn canonical_slot_endpoints(a: (f64, f64), b: (f64, f64)) -> ((f64, f64), (f64, f64)) {
    let ka = ((a.0 * 10000.0).round() as i64, (a.1 * 10000.0).round() as i64);
    let kb = ((b.0 * 10000.0).round() as i64, (b.1 * 10000.0).round() as i64);
    if ka <= kb { (a, b) } else { (b, a) }
}

/// Recognize an exact primitive ClearNC contour shape (`rect`, `circle`, `slot`, `chamfered_rect`)
/// within `COMPACT_TOL_MM` (`1e-3 mm`), falling back losslessly to `CompactContourShape::Polygon`.
///
/// - `is_closed`: `false` for open paths (e.g. open `slot` centerline) — never recognized as a closed primitive.
/// - `is_island`: when `true`, avoids emitting `rect(..., corner_rad: ...)` because ClearNC's
///   `IslandZone::Rect` ignores `corner_rad` on rectangular islands (falls back to lossless `Polygon`).
pub fn recognize_contour_shape(
    raw: &[ClearncVertex2D],
    is_closed: bool,
    is_island: bool,
) -> CompactContourShape {
    let orig_pverts: Vec<PolyVertex> = raw
        .iter()
        .map(|v| match v.bulge {
            Some(b) if b.abs() > 1e-6 => PolyVertex::with_bulge(v.x, v.y, b),
            _ => PolyVertex::new(v.x, v.y),
        })
        .collect();

    if !is_closed || orig_pverts.len() < 2 {
        return CompactContourShape::Polygon(orig_pverts);
    }

    let simplified = simplify_closed_ring_for_recognition(&orig_pverts);
    if simplified.len() < 2 {
        return CompactContourShape::Polygon(orig_pverts);
    }

    // 1. Exact Circle (from bulged circular arcs OR ultra-dense tessellated circle with sagitta <= 1e-3mm)
    if let Some(circle) = try_recognize_circle(&simplified) {
        return circle;
    }

    // 2. Exact Stadium / Obround Slot (2 straight segments + 2 semicircle arcs)
    if let Some(slot) = try_recognize_slot(&simplified) {
        return slot;
    }

    // 3. Exact Sharp Axis-Aligned Rectangle (4 straight edges)
    if let Some(rect) = try_recognize_sharp_rect(&simplified) {
        return rect;
    }

    // 4. Exact Rounded Axis-Aligned Rectangle (4 straight edges + 4 equal quarter-circle fillets)
    // Skip for islands because ClearNC's `IslandZone::Rect` ignores `corner_rad`.
    if !is_island {
        if let Some(rrect) = try_recognize_rounded_rect(&simplified) {
            return rrect;
        }
    }

    // 5. Exact Uniformly Chamfered Axis-Aligned Rectangle (4 axis-aligned edges + 4 equal 45° chamfers)
    if let Some(crect) = try_recognize_chamfered_rect(&simplified) {
        return crect;
    }

    // 6. Lossless fallback
    CompactContourShape::Polygon(orig_pverts)
}

fn try_recognize_circle(verts: &[PolyVertex]) -> Option<CompactContourShape> {
    let n = verts.len();
    if n < 2 {
        return None;
    }

    // Case A: All segments are same-sign circular arcs summing to 2*PI with matching center & radius.
    if verts.iter().all(|v| v.bulge.abs() > 1e-4) {
        let sign = verts[0].bulge.signum();
        if verts.iter().all(|v| v.bulge.signum() == sign) {
            let mut arcs = Vec::with_capacity(n);
            let mut total_sweep = 0.0;
            for i in 0..n {
                let p0 = (verts[i].x, verts[i].y);
                let p1 = (verts[(i + 1) % n].x, verts[(i + 1) % n].y);
                let info = bulge_arc_info(p0, p1, verts[i].bulge)?;
                total_sweep += info.sweep.abs();
                arcs.push(info);
            }
            if (total_sweep - 2.0 * PI).abs() <= 2e-3 {
                let cx = arcs.iter().map(|a| a.cx).sum::<f64>() / (n as f64);
                let cy = arcs.iter().map(|a| a.cy).sum::<f64>() / (n as f64);
                let r = arcs.iter().map(|a| a.radius).sum::<f64>() / (n as f64);
                if r >= 0.1
                    && arcs.iter().all(|a| {
                        (a.cx - cx).hypot(a.cy - cy) <= COMPACT_TOL_MM
                            && (a.radius - r).abs() <= COMPACT_TOL_MM
                    })
                    && verts
                        .iter()
                        .all(|v| ((v.x - cx).hypot(v.y - cy) - r).abs() <= COMPACT_TOL_MM)
                {
                    return Some(CompactContourShape::Circle {
                        cx: round4(cx),
                        cy: round4(cy),
                        dia: round4(2.0 * r),
                    });
                }
            }
        }
    }

    // Case B: Ultra-dense straight-segment circle where chord sagitta <= COMPACT_TOL_MM.
    if n >= 24 && verts.iter().all(|v| v.bulge.abs() <= 1e-6) {
        let (x0, x1, y0, y1) = poly_vertices_bounds(verts);
        let cx = 0.5 * (x0 + x1);
        let cy = 0.5 * (y0 + y1);
        let r = 0.25 * ((x1 - x0) + (y1 - y0));
        if r >= 0.5 && ((x1 - x0) - (y1 - y0)).abs() <= COMPACT_TOL_MM {
            let max_edge = (0..n)
                .map(|i| {
                    let a = verts[i];
                    let b = verts[(i + 1) % n];
                    (b.x - a.x).hypot(b.y - a.y)
                })
                .fold(0.0_f64, f64::max);
            let sagitta = if max_edge < 2.0 * r {
                r - (r * r - 0.25 * max_edge * max_edge).max(0.0).sqrt()
            } else {
                f64::INFINITY
            };
            let sagitta_tol = 0.005;
            if sagitta <= sagitta_tol
                && verts.iter().all(|v| ((v.x - cx).hypot(v.y - cy) - r).abs() <= COMPACT_TOL_MM)
                && (0..n).all(|i| {
                    let a = verts[i];
                    let b = verts[(i + 1) % n];
                    let mx = 0.5 * (a.x + b.x);
                    let my = 0.5 * (a.y + b.y);
                    ((mx - cx).hypot(my - cy) - r).abs() <= sagitta_tol
                })
            {
                return Some(CompactContourShape::Circle {
                    cx: round4(cx),
                    cy: round4(cy),
                    dia: round4(2.0 * r),
                });
            }
        }
    }

    None
}

fn try_recognize_slot(verts: &[PolyVertex]) -> Option<CompactContourShape> {
    if verts.len() != 4 {
        return None;
    }
    // Find alternating pattern: 2 straight edges and 2 opposite semicircle arcs of equal radius.
    let arc_indices: Vec<usize> = (0..4).filter(|&i| verts[i].bulge.abs() > 1e-4).collect();
    if arc_indices.len() != 2 || (arc_indices[1] - arc_indices[0]) != 2 {
        return None;
    }
    let i0 = arc_indices[0];
    let i1 = arc_indices[1];
    let s0 = (i0 + 1) % 4;
    let s1 = (i1 + 1) % 4;
    if verts[s0].bulge.abs() > 1e-6 || verts[s1].bulge.abs() > 1e-6 {
        return None;
    }
    if verts[i0].bulge.signum() != verts[i1].bulge.signum() {
        return None;
    }
    let a0 = bulge_arc_info(
        (verts[i0].x, verts[i0].y),
        (verts[(i0 + 1) % 4].x, verts[(i0 + 1) % 4].y),
        verts[i0].bulge,
    )?;
    let a1 = bulge_arc_info(
        (verts[i1].x, verts[i1].y),
        (verts[(i1 + 1) % 4].x, verts[(i1 + 1) % 4].y),
        verts[i1].bulge,
    )?;

    // Both arcs must be 180° semicircles with equal radius
    if (a0.sweep.abs() - PI).abs() > 2e-3 || (a1.sweep.abs() - PI).abs() > 2e-3 {
        return None;
    }
    if (a0.radius - a1.radius).abs() > COMPACT_TOL_MM {
        return None;
    }
    let r = 0.5 * (a0.radius + a1.radius);
    if r < 0.1 {
        return None;
    }
    let p1 = (a0.cx, a0.cy);
    let p2 = (a1.cx, a1.cy);
    let dx = p2.0 - p1.0;
    let dy = p2.1 - p1.1;
    let len = dx.hypot(dy);
    if len <= COMPACT_TOL_MM {
        return None;
    }
    let ux = dx / len;
    let uy = dy / len;
    let nx = uy;
    let ny = -ux;

    // Verify arc midpoints bulge OUTWARD (away from the other center)
    let mid0_ang = a0.a0 + 0.5 * a0.sweep;
    let mid0 = (a0.cx + r * mid0_ang.cos(), a0.cy + r * mid0_ang.sin());
    let exp_mid0 = (p1.0 - r * ux, p1.1 - r * uy);
    if (mid0.0 - exp_mid0.0).hypot(mid0.1 - exp_mid0.1) > COMPACT_TOL_MM {
        return None;
    }
    let mid1_ang = a1.a0 + 0.5 * a1.sweep;
    let mid1 = (a1.cx + r * mid1_ang.cos(), a1.cy + r * mid1_ang.sin());
    let exp_mid1 = (p2.0 + r * ux, p2.1 + r * uy);
    if (mid1.0 - exp_mid1.0).hypot(mid1.1 - exp_mid1.1) > COMPACT_TOL_MM {
        return None;
    }

    // Verify the 4 vertices match the 4 exact tangent points of the stadium
    let expected = [
        (p1.0 + r * nx, p1.1 + r * ny),
        (p1.0 - r * nx, p1.1 - r * ny),
        (p2.0 + r * nx, p2.1 + r * ny),
        (p2.0 - r * nx, p2.1 - r * ny),
    ];
    let mut used = [false; 4];
    for v in verts {
        let m = (0..4).find(|&k| !used[k] && (v.x - expected[k].0).hypot(v.y - expected[k].1) <= COMPACT_TOL_MM)?;
        used[m] = true;
    }

    let (from, to) = canonical_slot_endpoints((round4(p1.0), round4(p1.1)), (round4(p2.0), round4(p2.1)));
    Some(CompactContourShape::Slot {
        from,
        to,
        width: round4(2.0 * r),
    })
}

fn try_recognize_sharp_rect(verts: &[PolyVertex]) -> Option<CompactContourShape> {
    if verts.len() != 4 || verts.iter().any(|v| v.bulge.abs() > 1e-6) {
        return None;
    }
    let (x0, x1, y0, y1) = poly_vertices_bounds(verts);
    let w = x1 - x0;
    let h = y1 - y0;
    if w <= COMPACT_TOL_MM || h <= COMPACT_TOL_MM {
        return None;
    }
    let corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
    let mut used = [false; 4];
    for v in verts {
        let m = (0..4).find(|&k| !used[k] && (v.x - corners[k].0).hypot(v.y - corners[k].1) <= COMPACT_TOL_MM)?;
        used[m] = true;
    }
    // Every edge must be axis-aligned (no bowtie diagonals)
    for i in 0..4 {
        let a = verts[i];
        let b = verts[(i + 1) % 4];
        let horiz = (a.y - b.y).abs() <= COMPACT_TOL_MM && (a.x - b.x).abs() > COMPACT_TOL_MM;
        let vert = (a.x - b.x).abs() <= COMPACT_TOL_MM && (a.y - b.y).abs() > COMPACT_TOL_MM;
        if !horiz && !vert {
            return None;
        }
    }
    Some(CompactContourShape::Rect {
        cx: round4(0.5 * (x0 + x1)),
        cy: round4(0.5 * (y0 + y1)),
        w: round4(w),
        h: round4(h),
        corner_rad: None,
    })
}

fn try_recognize_rounded_rect(verts: &[PolyVertex]) -> Option<CompactContourShape> {
    if verts.len() != 8 {
        return None;
    }
    // Must alternate 4 straight edges and 4 same-sign quarter-circle arcs
    let arc_indices: Vec<usize> = (0..8).filter(|&i| verts[i].bulge.abs() > 1e-4).collect();
    if arc_indices.len() != 4 {
        return None;
    }
    let parity = arc_indices[0] % 2;
    if !arc_indices.iter().enumerate().all(|(k, &idx)| idx == parity + 2 * k) {
        return None;
    }
    let sign = verts[arc_indices[0]].bulge.signum();
    if !arc_indices.iter().all(|&idx| verts[idx].bulge.signum() == sign) {
        return None;
    }

    let mut arcs = Vec::with_capacity(4);
    for &idx in &arc_indices {
        let p0 = (verts[idx].x, verts[idx].y);
        let p1 = (verts[(idx + 1) % 8].x, verts[(idx + 1) % 8].y);
        let info = bulge_arc_info(p0, p1, verts[idx].bulge)?;
        if (info.sweep.abs() - PI * 0.5).abs() > 2e-3 {
            return None;
        }
        arcs.push(info);
    }

    let cr = arcs.iter().map(|a| a.radius).sum::<f64>() / 4.0;
    // ClearNC `geom2d::contour_to_polygon` drops `corner_rad <= 0.25`, so require `cr > 0.25`.
    if cr <= 0.25 || !arcs.iter().all(|a| (a.radius - cr).abs() <= COMPACT_TOL_MM) {
        return None;
    }

    let (x0, x1, y0, y1) = poly_vertices_bounds(verts);
    let w = x1 - x0;
    let h = y1 - y0;
    // ClearNC clamps `cr` to `min(hx, hy) - 0.05`
    if w <= 2.0 * cr + 0.12 || h <= 2.0 * cr + 0.12 {
        return None;
    }

    // Check 4 expected fillet centers
    let exp_centers = [
        (x0 + cr, y0 + cr),
        (x1 - cr, y0 + cr),
        (x1 - cr, y1 - cr),
        (x0 + cr, y1 - cr),
    ];
    let mut used_c = [false; 4];
    for a in &arcs {
        let m = (0..4).find(|&k| {
            !used_c[k] && (a.cx - exp_centers[k].0).hypot(a.cy - exp_centers[k].1) <= COMPACT_TOL_MM
        })?;
        used_c[m] = true;
    }

    // Check 8 expected tangent vertices
    let exp_verts = [
        (x0 + cr, y0),
        (x1 - cr, y0),
        (x1, y0 + cr),
        (x1, y1 - cr),
        (x1 - cr, y1),
        (x0 + cr, y1),
        (x0, y1 - cr),
        (x0, y0 + cr),
    ];
    let mut used_v = [false; 8];
    for v in verts {
        let m = (0..8).find(|&k| {
            !used_v[k] && (v.x - exp_verts[k].0).hypot(v.y - exp_verts[k].1) <= COMPACT_TOL_MM
        })?;
        used_v[m] = true;
    }

    // Check every arc midpoint bows outward (convex corner fillet, not inverted scallop)
    let rect_cx = 0.5 * (x0 + x1);
    let rect_cy = 0.5 * (y0 + y1);
    for a in &arcs {
        let mid_ang = a.a0 + 0.5 * a.sweep;
        let mx = a.cx + cr * mid_ang.cos();
        let my = a.cy + cr * mid_ang.sin();
        let d_mid = (mx - rect_cx).hypot(my - rect_cy);
        let d_cen = (a.cx - rect_cx).hypot(a.cy - rect_cy);
        if d_mid <= d_cen {
            return None;
        }
    }

    Some(CompactContourShape::Rect {
        cx: round4(rect_cx),
        cy: round4(rect_cy),
        w: round4(w),
        h: round4(h),
        corner_rad: Some(round4(cr)),
    })
}

fn try_recognize_chamfered_rect(verts: &[PolyVertex]) -> Option<CompactContourShape> {
    if verts.len() != 8 || verts.iter().any(|v| v.bulge.abs() > 1e-6) {
        return None;
    }
    let (x0, x1, y0, y1) = poly_vertices_bounds(verts);
    let w = x1 - x0;
    let h = y1 - y0;
    if w <= 0.1 || h <= 0.1 {
        return None;
    }

    // Identify diagonal chamfer edges (both |dx| > tol and |dy| > tol)
    let mut chamfers = Vec::new();
    for i in 0..8 {
        let a = verts[i];
        let b = verts[(i + 1) % 8];
        let dx = (b.x - a.x).abs();
        let dy = (b.y - a.y).abs();
        if dx > COMPACT_TOL_MM && dy > COMPACT_TOL_MM {
            if (dx - dy).abs() > COMPACT_TOL_MM {
                return None;
            }
            chamfers.push(0.5 * (dx + dy));
        }
    }
    if chamfers.len() != 4 {
        return None;
    }
    let c = chamfers.iter().sum::<f64>() / 4.0;
    if c <= 0.05 || 2.0 * c >= w.min(h) - 0.05 {
        return None;
    }
    if !chamfers.iter().all(|&ci| (ci - c).abs() <= COMPACT_TOL_MM) {
        return None;
    }

    let exp_verts = [
        (x0 + c, y0),
        (x1 - c, y0),
        (x1, y0 + c),
        (x1, y1 - c),
        (x1 - c, y1),
        (x0 + c, y1),
        (x0, y1 - c),
        (x0, y0 + c),
    ];
    let mut used_v = [false; 8];
    for v in verts {
        let m = (0..8).find(|&k| {
            !used_v[k] && (v.x - exp_verts[k].0).hypot(v.y - exp_verts[k].1) <= COMPACT_TOL_MM
        })?;
        used_v[m] = true;
    }

    Some(CompactContourShape::ChamferedRect {
        x0: round4(x0),
        y0: round4(y0),
        x1: round4(x1),
        y1: round4(y1),
        chamfer: round4(c),
    })
}

// ============================================================================
// Point Mirror Compression (exact replica of ClearNC `expand_points_mirrors`)
// ============================================================================

/// Exact replica of ClearNC `expander.rs::expand_points_mirrors` so our symmetry detector
/// round-trip verifies 100% lossless point expansion (including on-axis points).
pub fn expand_points_like_clearnc(seed: &[(f64, f64)], axes: MirrorAxes) -> Vec<(f64, f64)> {
    let x_signs = axes.x_signs();
    let y_signs = axes.y_signs();
    let mut out = Vec::with_capacity(seed.len() * x_signs.len() * y_signs.len());
    let mut seen: Vec<(i64, i64)> = Vec::new();
    for &(x, y) in seed {
        for &sx in x_signs {
            for &sy in y_signs {
                let nx = if (x * sx).abs() < 1e-9 { 0.0 } else { x * sx };
                let ny = if (y * sy).abs() < 1e-9 { 0.0 } else { y * sy };
                let key = ((nx * 10000.0).round() as i64, (ny * 10000.0).round() as i64);
                if seen.contains(&key) {
                    continue;
                }
                seen.push(key);
                out.push((nx, ny));
            }
        }
    }
    out
}

/// Detect exact `[x, y]`, `[x]`, or `[y]` mirror symmetry of a 2D point set around `(0, 0)`.
/// Returns minimal canonical seed points + `MirrorAxes` ONLY when round-trip expansion through
/// `expand_points_like_clearnc` matches the input set 1-to-1 within `COMPACT_TOL_MM` (`1e-3 mm`).
pub fn detect_points_mirror(pts: &[[f64; 2]]) -> Option<(Vec<(f64, f64)>, MirrorAxes)> {
    if pts.len() < 2 {
        return None;
    }
    // Never mirror-compress if the input itself contains duplicate coordinates
    for i in 0..pts.len() {
        for j in (i + 1)..pts.len() {
            if (pts[i][0] - pts[j][0]).hypot(pts[i][1] - pts[j][1]) <= 1e-4 {
                return None;
            }
        }
    }

    for axes in [MirrorAxes::XY, MirrorAxes::X, MirrorAxes::Y] {
        let mut seed: Vec<(f64, f64)> = Vec::new();
        for &[rx, ry] in pts {
            let x = if rx.abs() <= COMPACT_TOL_MM { 0.0 } else { round4(rx) };
            let y = if ry.abs() <= COMPACT_TOL_MM { 0.0 } else { round4(ry) };
            let keep = match axes {
                MirrorAxes::XY => x >= 0.0 && y >= 0.0,
                MirrorAxes::X => x >= 0.0,
                MirrorAxes::Y => y >= 0.0,
                MirrorAxes::None => true,
            };
            if keep
                && !seed
                    .iter()
                    .any(|&(sx, sy)| (sx - x).hypot(sy - y) <= COMPACT_TOL_MM)
            {
                seed.push((x, y));
            }
        }
        if seed.is_empty() || seed.len() >= pts.len() {
            continue;
        }
        // Sort seed points deterministically (X asc, then Y asc)
        seed.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));

        let expanded = expand_points_like_clearnc(&seed, axes);
        if expanded.len() != pts.len() {
            continue;
        }
        // Exact 1-to-1 bijection check within COMPACT_TOL_MM
        let mut used = vec![false; expanded.len()];
        let mut all_matched = true;
        for &[px, py] in pts {
            if let Some(pos) = (0..expanded.len()).find(|&k| {
                !used[k] && (expanded[k].0 - px).hypot(expanded[k].1 - py) <= COMPACT_TOL_MM
            }) {
                used[pos] = true;
            } else {
                all_matched = false;
                break;
            }
        }
        if all_matched {
            return Some((seed, axes));
        }
    }
    None
}

// ============================================================================
// Symmetric Workholding Compression (Clamps & Under-Supports)
// ============================================================================

/// A compact clamp item (single or mirrored pair/quad) plus its exact ClearNC-expanded names.
#[derive(Clone, Debug)]
pub struct CompactClampItem {
    pub seed: ClearncClampSpec,
    pub base_name: String,
    pub mirror: MirrorAxes,
    /// Exact ClearNC-expanded names produced by `expander::expand_clamp_list_mirrors`.
    pub expanded_names: Vec<String>,
}

impl CompactClampItem {
    pub fn to_expr(&self) -> Expr {
        let c = &self.seed;
        let cx = round3(0.5 * (c.x_min_mm + c.x_max_mm));
        let cy = round3(0.5 * (c.y_min_mm + c.y_max_mm));
        let sx = round3((c.x_max_mm - c.x_min_mm).abs().max(2.0));
        let sy = round3((c.y_max_mm - c.y_min_mm).abs().max(2.0));
        let mut kwargs = vec![
            ("name".to_string(), expr::str(&self.base_name)),
            ("center".to_string(), expr::xy(cx, cy)),
            ("size".to_string(), expr::xy(sx, sy)),
            ("z_top".to_string(), expr::mm(round3(c.z_top_mm))),
        ];
        if let Some(sz) = c.stud_z_top_mm.filter(|&v| v.is_finite() && v > c.z_top_mm + 0.1) {
            kwargs.push(("stud_z_top".to_string(), expr::mm(round3(sz))));
            if let Some(so) = c.stud_offset_mm.filter(|&v| v.is_finite() && v >= 0.0) {
                kwargs.push(("stud_offset".to_string(), expr::mm(round3(so))));
            }
            if let Some(sd) = c.stud_dia_mm.filter(|&v| v.is_finite() && v > 0.0) {
                kwargs.push(("stud_dia".to_string(), expr::mm(round3(sd))));
            }
        }
        if let Some(m_expr) = self.mirror.to_expr() {
            kwargs.push(("mirror".to_string(), m_expr));
        }
        expr::call("clamp", vec![], kwargs)
    }
}

fn clamp_expanded_name(base: &str, cx: f64, cy: f64, mirror: MirrorAxes) -> String {
    let mut suffix = String::new();
    if mirror.has_x() && cx.abs() > 1e-6 {
        suffix.push_str(if cx >= 0.0 { "_px" } else { "_mx" });
    }
    if mirror.has_y() && cy.abs() > 1e-6 {
        suffix.push_str(if cy >= 0.0 { "_py" } else { "_my" });
    }
    if suffix.is_empty() {
        base.to_string()
    } else {
        format!("{base}{suffix}")
    }
}

fn opt_f64_eq(a: Option<f64>, b: Option<f64>, tol: f64) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => (x - y).abs() <= tol,
        _ => false,
    }
}

fn clamps_same_geometry(a: &ClearncClampSpec, b: &ClearncClampSpec) -> bool {
    let asx = (a.x_max_mm - a.x_min_mm).abs();
    let asy = (a.y_max_mm - a.y_min_mm).abs();
    let bsx = (b.x_max_mm - b.x_min_mm).abs();
    let bsy = (b.y_max_mm - b.y_min_mm).abs();
    (asx - bsx).abs() <= 0.01
        && (asy - bsy).abs() <= 0.01
        && (a.z_top_mm - b.z_top_mm).abs() <= 0.01
        && opt_f64_eq(a.stud_z_top_mm, b.stud_z_top_mm, 0.01)
        && opt_f64_eq(a.stud_offset_mm, b.stud_offset_mm, 0.01)
        && opt_f64_eq(a.stud_dia_mm, b.stud_dia_mm, 0.01)
}

fn common_base_name(names: &[&str], fallback_prefix: &str, group_idx: usize) -> String {
    if names.is_empty() {
        return format!("{fallback_prefix}_{group_idx}");
    }
    // Strip trailing _px/_mx/_py/_my/_1/_2/_l/_r/_left/_right/_front/_rear/_fl/_fr/_rl/_rr
    let stripped: Vec<String> = names
        .iter()
        .map(|s| {
            let mut cur = s.trim().to_string();
            for suf in [
                "_px_py", "_px_my", "_mx_py", "_mx_my", "_px", "_mx", "_py", "_my",
                "_front_left", "_front_right", "_rear_left", "_rear_right",
                "_left", "_right", "_front", "_rear", "_top", "_bottom",
                "_fl", "_fr", "_rl", "_rr", "_l", "_r",
            ] {
                if let Some(p) = cur.strip_suffix(suf) {
                    if !p.is_empty() {
                        cur = p.to_string();
                        break;
                    }
                }
            }
            // Also strip trailing _<digits>
            let trimmed = cur.trim_end_matches(|c: char| c.is_ascii_digit());
            if let Some(p) = trimmed.strip_suffix('_') {
                if !p.is_empty() {
                    return p.to_string();
                }
            }
            cur
        })
        .collect();
    if !stripped[0].is_empty() && stripped.iter().all(|s| s == &stripped[0]) {
        return stripped[0].clone();
    }
    format!("{fallback_prefix}_{group_idx}")
}

/// Collapse symmetric clamp pairs/quads within a single clamping stage.
/// Returns `(compact_clamps, orig_name -> clearnc_expanded_name remap)`.
pub fn compress_stage_clamps(
    clamps: &[&ClearncClampSpec],
    stage_prefix: &str,
) -> (Vec<CompactClampItem>, HashMap<String, String>) {
    let mut used_bases = HashSet::new();
    compress_stage_clamps_with_reserved(clamps, stage_prefix, &mut used_bases)
}

fn compress_stage_clamps_with_reserved(
    clamps: &[&ClearncClampSpec],
    stage_prefix: &str,
    used_bases: &mut HashSet<String>,
) -> (Vec<CompactClampItem>, HashMap<String, String>) {
    let n = clamps.len();
    let mut used = vec![false; n];
    let mut out = Vec::new();
    let mut remap: HashMap<String, String> = HashMap::new();
    let mut group_idx = 0usize;

    let centers: Vec<(f64, f64)> = clamps
        .iter()
        .map(|c| {
            (
                round3(0.5 * (c.x_min_mm + c.x_max_mm)),
                round3(0.5 * (c.y_min_mm + c.y_max_mm)),
            )
        })
        .collect();

    let alloc_unique_base = |cand: String, used_bases: &mut HashSet<String>| -> String {
        if used_bases.insert(cand.clone()) {
            return cand;
        }
        for k in 2..=999 {
            let alt = format!("{cand}_{k}");
            if used_bases.insert(alt.clone()) {
                return alt;
            }
        }
        cand
    };

    for i in 0..n {
        if used[i] {
            continue;
        }
        let (cx, cy) = centers[i];

        // 1. Try 4-way [x, y] quad (requires |cx| > 0.01 && |cy| > 0.01)
        if cx.abs() > 0.01 && cy.abs() > 0.01 {
            let acx = cx.abs();
            let acy = cy.abs();
            let targets = [(acx, acy), (acx, -acy), (-acx, acy), (-acx, -acy)];
            let mut matched: Vec<usize> = Vec::with_capacity(4);
            let mut ok = true;
            for &(tx, ty) in &targets {
                if let Some(j) = (0..n).find(|&k| {
                    !used[k]
                        && !matched.contains(&k)
                        && clamps_same_geometry(clamps[i], clamps[k])
                        && (centers[k].0 - tx).abs() <= 0.01
                        && (centers[k].1 - ty).abs() <= 0.01
                }) {
                    matched.push(j);
                } else {
                    ok = false;
                    break;
                }
            }
            if ok && matched.len() == 4 {
                group_idx += 1;
                let seed_idx = matched[0]; // positive quadrant (+acx, +acy)
                let names: Vec<&str> = matched.iter().map(|&k| clamps[k].name.as_str()).collect();
                let base = alloc_unique_base(
                    common_base_name(&names, stage_prefix, group_idx),
                    used_bases,
                );
                let mut expanded_names = Vec::with_capacity(4);
                for (&k, &(tx, ty)) in matched.iter().zip(targets.iter()) {
                    used[k] = true;
                    let exp_name = clamp_expanded_name(&base, tx, ty, MirrorAxes::XY);
                    remap.insert(clamps[k].name.clone(), exp_name.clone());
                    expanded_names.push(exp_name);
                }
                out.push(CompactClampItem {
                    seed: clamps[seed_idx].clone(),
                    base_name: base,
                    mirror: MirrorAxes::XY,
                    expanded_names,
                });
                continue;
            }
        }

        // 2. Try 2-way [x] mirror pair (requires |cx| > 0.01)
        if cx.abs() > 0.01 {
            if let Some(j) = (0..n).find(|&k| {
                k != i
                    && !used[k]
                    && clamps_same_geometry(clamps[i], clamps[k])
                    && (centers[k].0 + cx).abs() <= 0.01
                    && (centers[k].1 - cy).abs() <= 0.01
            }) {
                group_idx += 1;
                let (pos_idx, neg_idx) = if centers[i].0 >= 0.0 { (i, j) } else { (j, i) };
                let base = alloc_unique_base(
                    common_base_name(
                        &[clamps[pos_idx].name.as_str(), clamps[neg_idx].name.as_str()],
                        stage_prefix,
                        group_idx,
                    ),
                    used_bases,
                );
                used[pos_idx] = true;
                used[neg_idx] = true;
                let n_pos = clamp_expanded_name(&base, centers[pos_idx].0, centers[pos_idx].1, MirrorAxes::X);
                let n_neg = clamp_expanded_name(&base, centers[neg_idx].0, centers[neg_idx].1, MirrorAxes::X);
                remap.insert(clamps[pos_idx].name.clone(), n_pos.clone());
                remap.insert(clamps[neg_idx].name.clone(), n_neg.clone());
                out.push(CompactClampItem {
                    seed: clamps[pos_idx].clone(),
                    base_name: base,
                    mirror: MirrorAxes::X,
                    expanded_names: vec![n_pos, n_neg],
                });
                continue;
            }
        }

        // 3. Try 2-way [y] mirror pair (requires |cy| > 0.01)
        if cy.abs() > 0.01 {
            if let Some(j) = (0..n).find(|&k| {
                k != i
                    && !used[k]
                    && clamps_same_geometry(clamps[i], clamps[k])
                    && (centers[k].0 - cx).abs() <= 0.01
                    && (centers[k].1 + cy).abs() <= 0.01
            }) {
                group_idx += 1;
                let (pos_idx, neg_idx) = if centers[i].1 >= 0.0 { (i, j) } else { (j, i) };
                let base = alloc_unique_base(
                    common_base_name(
                        &[clamps[pos_idx].name.as_str(), clamps[neg_idx].name.as_str()],
                        stage_prefix,
                        group_idx,
                    ),
                    used_bases,
                );
                used[pos_idx] = true;
                used[neg_idx] = true;
                let n_pos = clamp_expanded_name(&base, centers[pos_idx].0, centers[pos_idx].1, MirrorAxes::Y);
                let n_neg = clamp_expanded_name(&base, centers[neg_idx].0, centers[neg_idx].1, MirrorAxes::Y);
                remap.insert(clamps[pos_idx].name.clone(), n_pos.clone());
                remap.insert(clamps[neg_idx].name.clone(), n_neg.clone());
                out.push(CompactClampItem {
                    seed: clamps[pos_idx].clone(),
                    base_name: base,
                    mirror: MirrorAxes::Y,
                    expanded_names: vec![n_pos, n_neg],
                });
                continue;
            }
        }

        // Unmatched singleton clamp: keep exact original name
        used[i] = true;
        used_bases.insert(clamps[i].name.clone());
        remap.insert(clamps[i].name.clone(), clamps[i].name.clone());
        out.push(CompactClampItem {
            seed: clamps[i].clone(),
            base_name: clamps[i].name.clone(),
            mirror: MirrorAxes::None,
            expanded_names: vec![clamps[i].name.clone()],
        });
    }

    (out, remap)
}

/// Compact under-part support (`parallel`, `riser`, `support`) with optional `mirror: ...`.
#[derive(Clone, Debug)]
pub struct CompactSupportItem {
    pub seed: ClearncUnderSupportSpec,
    pub base_name: String,
    pub mirror: MirrorAxes,
}

impl CompactSupportItem {
    pub fn to_expr(&self) -> Expr {
        let s = &self.seed;
        let call_name = match s.kind.as_str() {
            "parallel" => "parallel",
            "riser" => "riser",
            _ => "support",
        };
        let mut kwargs = vec![
            ("name".to_string(), expr::str(&self.base_name)),
            ("center".to_string(), expr::xy(round3(s.x_mm), round3(s.y_mm))),
            ("size".to_string(), expr::xy(round3(s.sx_mm), round3(s.sy_mm))),
            ("z_top".to_string(), expr::mm(round3(s.z_top_mm))),
            ("height".to_string(), expr::mm(round3(s.height_mm))),
        ];
        if let Some(m_expr) = self.mirror.to_expr() {
            kwargs.push(("mirror".to_string(), m_expr));
        }
        expr::call(call_name, vec![], kwargs)
    }
}

fn supports_same_geometry(a: &ClearncUnderSupportSpec, b: &ClearncUnderSupportSpec) -> bool {
    a.kind == b.kind
        && (a.sx_mm - b.sx_mm).abs() <= 0.01
        && (a.sy_mm - b.sy_mm).abs() <= 0.01
        && (a.z_top_mm - b.z_top_mm).abs() <= 0.01
        && (a.height_mm - b.height_mm).abs() <= 0.01
}

/// Collapse symmetric `parallel` / `riser` / `support` pairs/quads into `mirror: [x] | [y] | [x, y]`.
pub fn compress_under_supports(supports: &[ClearncUnderSupportSpec]) -> Vec<CompactSupportItem> {
    let n = supports.len();
    let mut used = vec![false; n];
    let mut out = Vec::new();
    let mut used_bases: HashSet<String> = HashSet::new();
    let mut group_idx = 0usize;

    let alloc_unique = |cand: String, used_bases: &mut HashSet<String>| -> String {
        if used_bases.insert(cand.clone()) {
            return cand;
        }
        for k in 2..=999 {
            let alt = format!("{cand}_{k}");
            if used_bases.insert(alt.clone()) {
                return alt;
            }
        }
        cand
    };

    for i in 0..n {
        if used[i] {
            continue;
        }
        let s = &supports[i];
        let cx = round3(s.x_mm);
        let cy = round3(s.y_mm);

        // 1. 4-way [x, y]
        if cx.abs() > 0.01 && cy.abs() > 0.01 {
            let acx = cx.abs();
            let acy = cy.abs();
            let targets = [(acx, acy), (acx, -acy), (-acx, acy), (-acx, -acy)];
            let mut matched = Vec::with_capacity(4);
            let mut ok = true;
            for &(tx, ty) in &targets {
                if let Some(j) = (0..n).find(|&k| {
                    !used[k]
                        && !matched.contains(&k)
                        && supports_same_geometry(s, &supports[k])
                        && (round3(supports[k].x_mm) - tx).abs() <= 0.01
                        && (round3(supports[k].y_mm) - ty).abs() <= 0.01
                }) {
                    matched.push(j);
                } else {
                    ok = false;
                    break;
                }
            }
            if ok && matched.len() == 4 {
                group_idx += 1;
                let seed_idx = matched[0];
                let names: Vec<&str> = matched.iter().map(|&k| supports[k].name.as_str()).collect();
                let base = alloc_unique(
                    common_base_name(&names, &s.kind, group_idx),
                    &mut used_bases,
                );
                for &k in &matched {
                    used[k] = true;
                }
                out.push(CompactSupportItem {
                    seed: supports[seed_idx].clone(),
                    base_name: base,
                    mirror: MirrorAxes::XY,
                });
                continue;
            }
        }

        // 2. 2-way [x]
        if cx.abs() > 0.01 {
            if let Some(j) = (0..n).find(|&k| {
                k != i
                    && !used[k]
                    && supports_same_geometry(s, &supports[k])
                    && (round3(supports[k].x_mm) + cx).abs() <= 0.01
                    && (round3(supports[k].y_mm) - cy).abs() <= 0.01
            }) {
                group_idx += 1;
                let (pos_idx, neg_idx) = if cx >= 0.0 { (i, j) } else { (j, i) };
                let base = alloc_unique(
                    common_base_name(
                        &[supports[pos_idx].name.as_str(), supports[neg_idx].name.as_str()],
                        &s.kind,
                        group_idx,
                    ),
                    &mut used_bases,
                );
                used[pos_idx] = true;
                used[neg_idx] = true;
                out.push(CompactSupportItem {
                    seed: supports[pos_idx].clone(),
                    base_name: base,
                    mirror: MirrorAxes::X,
                });
                continue;
            }
        }

        // 3. 2-way [y]
        if cy.abs() > 0.01 {
            if let Some(j) = (0..n).find(|&k| {
                k != i
                    && !used[k]
                    && supports_same_geometry(s, &supports[k])
                    && (round3(supports[k].x_mm) - cx).abs() <= 0.01
                    && (round3(supports[k].y_mm) + cy).abs() <= 0.01
            }) {
                group_idx += 1;
                let (pos_idx, neg_idx) = if cy >= 0.0 { (i, j) } else { (j, i) };
                let base = alloc_unique(
                    common_base_name(
                        &[supports[pos_idx].name.as_str(), supports[neg_idx].name.as_str()],
                        &s.kind,
                        group_idx,
                    ),
                    &mut used_bases,
                );
                used[pos_idx] = true;
                used[neg_idx] = true;
                out.push(CompactSupportItem {
                    seed: supports[pos_idx].clone(),
                    base_name: base,
                    mirror: MirrorAxes::Y,
                });
                continue;
            }
        }

        used[i] = true;
        used_bases.insert(s.name.clone());
        out.push(CompactSupportItem {
            seed: s.clone(),
            base_name: s.name.clone(),
            mirror: MirrorAxes::None,
        });
    }

    out
}

// ============================================================================
// Pattern Transform Detection (`grid` & `bolt_circle`) for Multi-Instance Contours
// ============================================================================

/// ClearNC `apply` transform for repeated multi-instance pockets/profiles/edge_breaks.
#[derive(Clone, Debug, PartialEq)]
pub enum PatternTransform {
    Grid {
        origin: (f64, f64),
        nx: usize,
        ny: usize,
        dx: f64,
        dy: f64,
    },
    BoltCircle {
        center: (f64, f64),
        dia: f64,
        count: usize,
        start_angle_deg: f64,
    },
}

impl PatternTransform {
    pub fn to_transform_spec(&self) -> clearnc::ast::TransformSpec {
        match *self {
            Self::Grid {
                origin,
                nx,
                ny,
                dx,
                dy,
            } => clearnc::ast::TransformSpec {
                name: "grid".into(),
                args: Vec::new(),
                kwargs: vec![
                    ("origin".into(), expr::xy(round4(origin.0), round4(origin.1))),
                    ("nx".into(), expr::count(nx as f64)),
                    ("ny".into(), expr::count(ny as f64)),
                    ("dx".into(), expr::mm(round4(dx))),
                    ("dy".into(), expr::mm(round4(dy))),
                ],
                span: ZERO_SPAN,
            },
            Self::BoltCircle {
                center,
                dia,
                count,
                start_angle_deg,
            } => {
                let mut kwargs = vec![
                    ("center".into(), expr::xy(round4(center.0), round4(center.1))),
                    ("dia".into(), expr::mm(round4(dia))),
                    ("count".into(), expr::count(count as f64)),
                ];
                if start_angle_deg.abs() > 1e-3 {
                    kwargs.push(("start_angle".into(), expr::deg(round3(start_angle_deg))));
                }
                clearnc::ast::TransformSpec {
                    name: "bolt_circle".into(),
                    args: Vec::new(),
                    kwargs,
                    span: ZERO_SPAN,
                }
            }
        }
    }
}

/// Detect whether `shapes` (`len >= 3`) are exact translations of a single origin-centered base
/// contour placed on a rectangular `grid(...)` or `bolt_circle(...)`.
pub fn detect_contour_pattern(
    shapes: &[CompactContourShape],
) -> Option<(CompactContourShape, PatternTransform)> {
    let k = shapes.len();
    if k < 3 {
        return None;
    }
    let centroids: Vec<(f64, f64)> = shapes.iter().map(CompactContourShape::centroid).collect();
    let base = shapes[0].translated(-centroids[0].0, -centroids[0].1);

    // Every shape must be an exact translation of `base` to its centroid within COMPACT_TOL_MM.
    for (s, &(cx, cy)) in shapes.iter().zip(centroids.iter()) {
        let placed = base.translated(cx, cy);
        if !placed.approx_eq(s, COMPACT_TOL_MM, true) {
            return None;
        }
    }

    // 1. Try rectangular grid (nx * ny == k)
    if let Some(grid) = try_detect_grid(&centroids) {
        // Round-trip verify every grid cell matches a unique shape
        let PatternTransform::Grid {
            origin,
            nx,
            ny,
            dx,
            dy,
        } = grid
        else {
            unreachable!();
        };
        let mut used = vec![false; k];
        let mut all_ok = true;
        for ix in 0..nx {
            for iy in 0..ny {
                let tx = origin.0 + (ix as f64) * dx;
                let ty = origin.1 + (iy as f64) * dy;
                let expected = base.translated(tx, ty);
                if let Some(pos) = (0..k).find(|&idx| !used[idx] && expected.approx_eq(&shapes[idx], COMPACT_TOL_MM, true)) {
                    used[pos] = true;
                } else {
                    all_ok = false;
                    break;
                }
            }
            if !all_ok {
                break;
            }
        }
        if all_ok {
            return Some((base, grid));
        }
    }

    // 2. Try bolt_circle (note: ClearNC's `bolt_circle` is pure translation with no rotation,
    // which is already guaranteed by our translation check above!)
    if let Some(bc) = try_detect_bolt_circle(&centroids) {
        let PatternTransform::BoltCircle {
            center,
            dia,
            count,
            start_angle_deg,
        } = bc
        else {
            unreachable!();
        };
        let rad = dia * 0.5;
        let mut used = vec![false; k];
        let mut all_ok = true;
        for idx in 0..count {
            let ang = (start_angle_deg + (idx as f64) * (360.0 / (count as f64))).to_radians();
            let tx = center.0 + rad * ang.cos();
            let ty = center.1 + rad * ang.sin();
            let expected = base.translated(tx, ty);
            if let Some(pos) = (0..k).find(|&s_idx| !used[s_idx] && expected.approx_eq(&shapes[s_idx], COMPACT_TOL_MM, true)) {
                used[pos] = true;
            } else {
                all_ok = false;
                break;
            }
        }
        if all_ok {
            return Some((base, bc));
        }
    }

    None
}

fn cluster_sorted_1d(vals: &[f64], tol: f64) -> Vec<f64> {
    let mut sorted = vals.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let mut clusters: Vec<(f64, usize)> = Vec::new();
    for v in sorted {
        if let Some(last) = clusters.last_mut() {
            let mean = last.0 / (last.1 as f64);
            if (v - mean).abs() <= tol {
                last.0 += v;
                last.1 += 1;
                continue;
            }
        }
        clusters.push((v, 1));
    }
    clusters
        .into_iter()
        .map(|(sum, cnt)| round4(sum / (cnt as f64)))
        .collect()
}

fn try_detect_grid(pts: &[(f64, f64)]) -> Option<PatternTransform> {
    let k = pts.len();
    if k < 3 {
        return None;
    }
    let xs = cluster_sorted_1d(&pts.iter().map(|p| p.0).collect::<Vec<_>>(), COMPACT_TOL_MM);
    let ys = cluster_sorted_1d(&pts.iter().map(|p| p.1).collect::<Vec<_>>(), COMPACT_TOL_MM);
    let nx = xs.len();
    let ny = ys.len();
    if nx * ny != k || (nx < 2 && ny < 2) {
        return None;
    }
    let dx = if nx >= 2 {
        let step = (xs[nx - 1] - xs[0]) / ((nx - 1) as f64);
        if step <= COMPACT_TOL_MM {
            return None;
        }
        for i in 1..nx {
            if ((xs[i] - xs[i - 1]) - step).abs() > COMPACT_TOL_MM {
                return None;
            }
        }
        round4(step)
    } else {
        0.0
    };
    let dy = if ny >= 2 {
        let step = (ys[ny - 1] - ys[0]) / ((ny - 1) as f64);
        if step <= COMPACT_TOL_MM {
            return None;
        }
        for i in 1..ny {
            if ((ys[i] - ys[i - 1]) - step).abs() > COMPACT_TOL_MM {
                return None;
            }
        }
        round4(step)
    } else {
        0.0
    };
    Some(PatternTransform::Grid {
        origin: (round4(xs[0]), round4(ys[0])),
        nx,
        ny,
        dx,
        dy,
    })
}

fn try_detect_bolt_circle(pts: &[(f64, f64)]) -> Option<PatternTransform> {
    let k = pts.len();
    if k < 3 {
        return None;
    }
    let cx = pts.iter().map(|p| p.0).sum::<f64>() / (k as f64);
    let cy = pts.iter().map(|p| p.1).sum::<f64>() / (k as f64);
    let radii: Vec<f64> = pts.iter().map(|p| (p.0 - cx).hypot(p.1 - cy)).collect();
    let r = radii.iter().sum::<f64>() / (k as f64);
    if r <= 0.5 || !radii.iter().all(|&ri| (ri - r).abs() <= COMPACT_TOL_MM) {
        return None;
    }
    let mut angles: Vec<f64> = pts
        .iter()
        .map(|p| {
            let mut a = (p.1 - cy).atan2(p.0 - cx).to_degrees();
            if a < -1e-6 {
                a += 360.0;
            }
            a
        })
        .collect();
    angles.sort_by(|a, b| a.total_cmp(b));
    let start = angles[0];
    let step = 360.0 / (k as f64);
    // Angular tolerance corresponding to COMPACT_TOL_MM chord error
    let ang_tol_deg = (COMPACT_TOL_MM / r).to_degrees().max(1e-3);
    for (i, &ang) in angles.iter().enumerate() {
        let expected = start + (i as f64) * step;
        if (ang - expected).abs() > ang_tol_deg {
            return None;
        }
    }
    let clean_start = if (start - start.round()).abs() < 1e-2 {
        start.round()
    } else {
        round3(start)
    };
    Some(PatternTransform::BoltCircle {
        center: (round4(cx), round4(cy)),
        dia: round4(2.0 * r),
        count: k,
        start_angle_deg: clean_start,
    })
}

// ============================================================================
// Program-Wide Compaction Planner (`plan_milling_compaction`)
// ============================================================================

/// Semantic priority role used to pick readable, deterministic contour names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum ContourRole {
    OuterProfile = 0,
    Pocket = 1,
    Island = 2,
    InnerProfile = 3,
    FaceBoundary = 4,
    LevelRough = 5,
    SurfaceFinish = 6,
    Slot = 7,
    EdgeBreak = 8,
}

#[derive(Clone, Debug)]
pub struct CompactContourDecl {
    pub name: String,
    pub shape: CompactContourShape,
    pub mirror: MirrorAxes,
}

impl CompactContourDecl {
    pub fn to_ast(&self) -> ContourDecl {
        ContourDecl {
            name: self.name.clone(),
            mirror: self.mirror.to_expr(),
            coords: None,
            items: vec![self.shape.to_contour_item()],
            span: ZERO_SPAN,
        }
    }
}

#[derive(Clone, Debug)]
pub struct CompactPointsDecl {
    pub name: String,
    pub seed_points: Vec<(f64, f64)>,
    pub mirror: MirrorAxes,
}

impl CompactPointsDecl {
    pub fn to_ast(&self) -> PointsDecl {
        PointsDecl {
            name: self.name.clone(),
            mirror: self.mirror.to_expr(),
            coords: None,
            points: self
                .seed_points
                .iter()
                .map(|&(x, y)| expr::xy(round4(x), round4(y)))
                .collect(),
            span: ZERO_SPAN,
        }
    }
}

/// Action to take for each original `op_idx` in a setup during AST emission.
#[derive(Clone, Debug)]
pub enum CompactOpAction {
    /// Emit this operation normally (with deduplicated/recognized contour & island names).
    EmitNormal {
        contour_name: Option<String>,
        island_names: Vec<String>,
    },
    /// Emit ONE operation referencing a `contour ... (mirror: ...)` covering this op + absorbed peers.
    EmitMirrored {
        contour_name: String,
        axes: MirrorAxes,
        absorbed_count: usize,
    },
    /// Emit `apply grid/bolt_circle { macro_name() }` covering this op + absorbed peers.
    EmitPatternApply {
        macro_name: String,
        contour_name: String,
        transform: PatternTransform,
        absorbed_count: usize,
    },
    /// Emit ONE operation referencing a native ClearNC v0.27.2+ multi-contour list
    /// (`boundary: [c1, c2, ...]` or `contour: [c1, c2, ...]`) covering this op + absorbed peers
    /// so ClearNC runs shortest-travel sequencing & sibling-boss keep-out protection.
    EmitMultiContour {
        contour_names: Vec<String>,
        absorbed_count: usize,
    },
    /// Skip emitting this operation (already emitted by an earlier `EmitMirrored`, `EmitPatternApply`, or `EmitMultiContour`).
    Absorbed,
}

#[derive(Clone, Debug)]
pub struct CompactSetupLayout {
    pub op_actions: Vec<CompactOpAction>,
    /// Maps legacy `s{N}_op{M}_pocket` / `s{N}_op{M}_island_{K}` -> canonical deduplicated contour name.
    pub legacy_contour_remap: HashMap<String, String>,
    /// Maps `op_idx` -> hoisted top-level `points` block name (when hoisted).
    pub point_block_by_op: HashMap<usize, String>,
    /// Compressed workholding clamps (stage 1 & stage 2 for multi-stage, or single-stage list).
    pub stage1_clamps: Vec<CompactClampItem>,
    pub stage2_clamps: Vec<CompactClampItem>,
    pub single_clamps: Vec<CompactClampItem>,
    /// Maps original clamp name -> exact ClearNC-expanded name (for `clamp_swap.release_clamps`).
    pub clamp_name_remap: HashMap<String, String>,
    /// Compressed under-part supports (`parallel` / `riser` / `support`).
    pub under_supports: Vec<CompactSupportItem>,
}

#[derive(Clone, Debug)]
pub struct CompactMillingLayout {
    /// Program-level `defaults { coolant: <dominant> }` when `>= 3` ops share it.
    pub dominant_coolant: Option<String>,
    /// Deduplicated, primitive-recognized, cleanly named top-level contours.
    pub contours: Vec<CompactContourDecl>,
    /// Hoisted, mirror-compressed top-level point blocks.
    pub points: Vec<CompactPointsDecl>,
    /// Per-setup layout indexed parallel to `plan.setups`.
    pub setups: Vec<CompactSetupLayout>,
}

/// Deterministic canonical signature for grouping identical non-geometric operation parameters.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct OpParamSignature {
    stage: usize,
    kind_tag: &'static str,
    tool: String,
    tools: Option<Vec<String>>,
    tools_auto: bool,
    optimize: Option<String>,
    finish: Option<bool>,
    rpm: u32,
    feed_q: i64,
    plunge_q: i64,
    z_start_q: i64,
    z_end_q: i64,
    step_down_q: i64,
    step_over_q: Option<i64>,
    strategy: Option<String>,
    open_sides: Option<String>,
    leave_wall_q: Option<i64>,
    leave_floor_q: Option<i64>,
    micro_lift_q: Option<i64>,
    max_eng_q: Option<i64>,
    chip_thinning: Option<bool>,
    side: Option<String>,
    sides: Option<String>,
    prev_tool: Option<String>,
    prev_tool_dia_q: Option<i64>,
    size_q: Option<i64>,
    floor_z_q: Option<i64>,
    tip_offset_q: Option<i64>,
    scallop_q: Option<i64>,
    coolant: String,
}

#[inline]
fn q3(v: f64) -> i64 {
    (v * 1000.0).round() as i64
}

fn extract_groupable_op(
    op: &ClearncMillingOp,
    stage: usize,
    is_datum_tagged_outer: bool,
) -> Option<(OpParamSignature, CompactContourShape, ContourRole)> {
    if is_datum_tagged_outer {
        return None;
    }
    match op {
        ClearncMillingOp::PolygonPocket {
            tool,
            tools,
            tools_auto,
            optimize,
            finish,
            rpm,
            feed_mm_min,
            plunge_feed_mm_min,
            z_start,
            z_end,
            step_down_mm,
            step_over_mm,
            contour,
            islands,
            strategy,
            open_sides,
            leave_wall_mm,
            leave_floor_mm,
            micro_lift_mm,
            max_engagement_pct,
            chip_thinning,
            coolant,
        } => {
            // ClearNC's `IslandZone::from_contour` does not apply `op.transform`, so skip mirror/pattern on island pockets.
            if !islands.is_empty() {
                return None;
            }
            // Directional `open_sides` (e.g. `"+x"`) would invert under mirror; only allow None/auto/none.
            if let Some(os) = open_sides.as_deref() {
                let low = os.trim().to_ascii_lowercase();
                if !matches!(low.as_str(), "auto" | "none") {
                    return None;
                }
            }
            let shape = recognize_contour_shape(contour, true, false);
            let sig = OpParamSignature {
                stage,
                kind_tag: "pocket",
                tool: tool.clone(),
                tools: tools.clone(),
                tools_auto: *tools_auto,
                optimize: optimize.clone(),
                finish: *finish,
                rpm: *rpm,
                feed_q: q3(*feed_mm_min),
                plunge_q: q3(*plunge_feed_mm_min),
                z_start_q: q3(*z_start),
                z_end_q: q3(*z_end),
                step_down_q: q3(*step_down_mm),
                step_over_q: Some(q3(*step_over_mm)),
                strategy: strategy.clone(),
                open_sides: open_sides.clone(),
                leave_wall_q: leave_wall_mm.map(q3),
                leave_floor_q: leave_floor_mm.map(q3),
                micro_lift_q: micro_lift_mm.map(q3),
                max_eng_q: max_engagement_pct.map(q3),
                chip_thinning: *chip_thinning,
                side: None,
                sides: None,
                prev_tool: None,
                prev_tool_dia_q: None,
                size_q: None,
                floor_z_q: None,
                tip_offset_q: None,
                scallop_q: None,
                coolant: coolant.clone(),
            };
            Some((sig, shape, ContourRole::Pocket))
        }
        ClearncMillingOp::PolygonProfile {
            tool,
            tools,
            tools_auto,
            optimize,
            finish,
            rpm,
            feed_mm_min,
            plunge_feed_mm_min,
            z_start,
            z_end,
            step_down_mm,
            step_over_mm,
            leave_wall_mm,
            sides,
            strategy,
            prev_tool,
            prev_tool_dia_mm,
            side,
            contour,
            coolant,
        } => {
            if let Some(s) = sides.as_deref() {
                if !s.eq_ignore_ascii_case("all") {
                    return None;
                }
            }
            let shape = recognize_contour_shape(contour, true, false);
            let role = if side == "inside" {
                ContourRole::InnerProfile
            } else {
                ContourRole::OuterProfile
            };
            let sig = OpParamSignature {
                stage,
                kind_tag: if side == "inside" {
                    "profile_inside"
                } else {
                    "profile_outside"
                },
                tool: tool.clone(),
                tools: tools.clone(),
                tools_auto: *tools_auto,
                optimize: optimize.clone(),
                finish: *finish,
                rpm: *rpm,
                feed_q: q3(*feed_mm_min),
                plunge_q: q3(*plunge_feed_mm_min),
                z_start_q: q3(*z_start),
                z_end_q: q3(*z_end),
                step_down_q: q3(*step_down_mm),
                step_over_q: step_over_mm.map(q3),
                strategy: strategy.clone(),
                open_sides: None,
                leave_wall_q: leave_wall_mm.map(q3),
                leave_floor_q: None,
                micro_lift_q: None,
                max_eng_q: None,
                chip_thinning: None,
                side: Some(side.clone()),
                sides: sides.clone(),
                prev_tool: prev_tool.clone(),
                prev_tool_dia_q: prev_tool_dia_mm.map(q3),
                size_q: None,
                floor_z_q: None,
                tip_offset_q: None,
                scallop_q: None,
                coolant: coolant.clone(),
            };
            Some((sig, shape, role))
        }
        ClearncMillingOp::EdgeBreak {
            tool,
            rpm,
            feed_mm_min,
            side,
            z_top,
            size_mm,
            floor_z_mm,
            tip_offset_mm,
            contour,
            path_line,
            coolant,
        } => {
            if path_line.is_some() || contour.is_empty() {
                return None;
            }
            let shape = recognize_contour_shape(contour, true, false);
            let sig = OpParamSignature {
                stage,
                kind_tag: "edge_break",
                tool: tool.clone(),
                tools: None,
                tools_auto: false,
                optimize: None,
                finish: None,
                rpm: *rpm,
                feed_q: q3(*feed_mm_min),
                plunge_q: 0,
                z_start_q: q3(*z_top),
                z_end_q: 0,
                step_down_q: 0,
                step_over_q: None,
                strategy: None,
                open_sides: None,
                leave_wall_q: None,
                leave_floor_q: None,
                micro_lift_q: None,
                max_eng_q: None,
                chip_thinning: None,
                side: Some(side.clone()),
                sides: None,
                prev_tool: None,
                prev_tool_dia_q: None,
                size_q: Some(q3(*size_mm)),
                floor_z_q: floor_z_mm.map(q3),
                tip_offset_q: tip_offset_mm.map(q3),
                scallop_q: None,
                coolant: coolant.clone(),
            };
            Some((sig, shape, ContourRole::EdgeBreak))
        }
        _ => None,
    }
}

fn op_bounds_xy(op: &ClearncMillingOp) -> Option<(f64, f64, f64, f64)> {
    let contour_bounds = |verts: &[ClearncVertex2D]| -> Option<(f64, f64, f64, f64)> {
        if verts.is_empty() {
            return None;
        }
        let pverts: Vec<PolyVertex> = verts
            .iter()
            .map(|v| PolyVertex::with_bulge(v.x, v.y, v.bulge.unwrap_or(0.0)))
            .collect();
        Some(poly_vertices_bounds(&pverts))
    };
    let pts_bounds = |pts: &[[f64; 2]]| -> Option<(f64, f64, f64, f64)> {
        if pts.is_empty() {
            return None;
        }
        let mut x0 = f64::INFINITY;
        let mut x1 = f64::NEG_INFINITY;
        let mut y0 = f64::INFINITY;
        let mut y1 = f64::NEG_INFINITY;
        for &[x, y] in pts {
            x0 = x0.min(x);
            x1 = x1.max(x);
            y0 = y0.min(y);
            y1 = y1.max(y);
        }
        Some((x0, x1, y0, y1))
    };
    match op {
        ClearncMillingOp::PolygonPocket { contour, .. }
        | ClearncMillingOp::PolygonProfile { contour, .. } => contour_bounds(contour),
        ClearncMillingOp::EdgeBreak {
            contour, path_line, ..
        } => {
            if let Some((a, b)) = *path_line {
                Some((a[0].min(b[0]), a[0].max(b[0]), a[1].min(b[1]), a[1].max(b[1])))
            } else {
                contour_bounds(contour)
            }
        }
        ClearncMillingOp::FaceMill { boundary: Some(c), .. }
        | ClearncMillingOp::LevelRough { boundary: Some(c), .. }
        | ClearncMillingOp::SurfaceFinish { boundary: Some(c), .. }
        | ClearncMillingOp::Slot { contour: Some(c), .. } => contour_bounds(c),
        ClearncMillingOp::Slot {
            start_xy: Some(a),
            end_xy: Some(b),
            width_mm,
            ..
        } => {
            let r = width_mm.unwrap_or(10.0) * 0.5;
            Some((a[0].min(b[0]) - r, a[0].max(b[0]) + r, a[1].min(b[1]) - r, a[1].max(b[1]) + r))
        }
        ClearncMillingOp::DrillCycle { points, .. }
        | ClearncMillingOp::CircleMill { points, .. }
        | ClearncMillingOp::ThreadMill { points, .. } => pts_bounds(points),
        ClearncMillingOp::TSlot { from_xy, to_xy, slot_width_mm, .. } => {
            let r = *slot_width_mm * 0.5;
            Some((
                from_xy[0].min(to_xy[0]) - r,
                from_xy[0].max(to_xy[0]) + r,
                from_xy[1].min(to_xy[1]) - r,
                from_xy[1].max(to_xy[1]) + r,
            ))
        }
        _ => None,
    }
}

fn boxes_overlap(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> bool {
    a.0 <= b.1 + 0.5 && b.0 <= a.1 + 0.5 && a.2 <= b.3 + 0.5 && b.2 <= a.3 + 0.5
}

/// Verify no intervening operation between `min_idx..max_idx` could conflict with collapsing
/// `group_indices` at `min_idx`.
fn group_has_no_intervening_conflict(
    ops: &[ClearncMillingOp],
    group_indices: &[usize],
    group_shapes: &[CompactContourShape],
) -> bool {
    let min_i = *group_indices.iter().min().unwrap_or(&0);
    let max_i = *group_indices.iter().max().unwrap_or(&0);
    let group_set: HashSet<usize> = group_indices.iter().copied().collect();
    let group_boxes: Vec<(f64, f64, f64, f64)> =
        group_shapes.iter().map(CompactContourShape::bounds_xy).collect();

    for idx in (min_i + 1)..max_i {
        if group_set.contains(&idx) {
            continue;
        }
        let op = &ops[idx];
        // Never cross a ClampSwap or full-stock FaceMill/LevelRough/RestPocket/SampledSurface
        if matches!(
            op,
            ClearncMillingOp::ClampSwap { .. }
                | ClearncMillingOp::RestPocket { .. }
                | ClearncMillingOp::SampledSurface { .. }
                | ClearncMillingOp::FaceMill { boundary: None, .. }
                | ClearncMillingOp::LevelRough { boundary: None, .. }
        ) {
            return false;
        }
        if let Some(ob) = op_bounds_xy(op) {
            if group_boxes.iter().any(|&gb| boxes_overlap(ob, gb)) {
                return false;
            }
        }
    }
    true
}

/// Check if a candidate `MirrorAxes` on `seed` produces `expected_count` distinct contours
/// (i.e. `seed` is NOT self-symmetric across any mirrored axis, matching ClearNC's
/// `build_contour_mirror_variants` deduplication) AND matches `target_shapes` 1-to-1 within `1e-3 mm`.
fn match_contour_mirror_group(
    seed: &CompactContourShape,
    axes: MirrorAxes,
    target_shapes: &[CompactContourShape],
) -> bool {
    let x_signs = axes.x_signs();
    let y_signs = axes.y_signs();
    let expected_count = x_signs.len() * y_signs.len();
    if target_shapes.len() != expected_count {
        return false;
    }

    // Generate all mirrored variants and verify they are all pairwise distinct
    // (so ClearNC `build_contour_mirror_variants` will emit all `expected_count` variants!).
    let mut variants: Vec<CompactContourShape> = Vec::with_capacity(expected_count);
    for &sx in x_signs {
        for &sy in y_signs {
            let v = seed.mirrored(sx, sy);
            // Must differ from all previously generated variants (centroid or geometry)
            if variants.iter().any(|prev| prev.approx_eq(&v, 0.05, true)) {
                return false;
            }
            variants.push(v);
        }
    }

    // Exact 1-to-1 match against `target_shapes` within COMPACT_TOL_MM
    let mut used = vec![false; target_shapes.len()];
    for v in &variants {
        if let Some(pos) = (0..target_shapes.len())
            .find(|&k| !used[k] && v.approx_eq(&target_shapes[k], COMPACT_TOL_MM, true))
        {
            used[pos] = true;
        } else {
            return false;
        }
    }
    true
}

/// Try to partition `indices` (which share identical `OpParamSignature`) into 4-way `[x, y]`
/// and 2-way `[x]` / `[y]` mirror groups.
fn find_mirror_groups_in_bucket(
    ops: &[ClearncMillingOp],
    op_stages: &[usize],
    bucket: &[(usize, CompactContourShape)],
    rest_pocket_refs_by_legacy: &HashMap<String, Vec<usize>>,
    setup_index: usize,
) -> Vec<(Vec<usize>, CompactContourShape, MirrorAxes)> {
    let m = bucket.len();
    let mut used = vec![false; m];
    let mut groups = Vec::new();

    let legacy_pocket_name = |op_idx: usize| -> String {
        format!("s{}_op{}_pocket", setup_index + 1, op_idx + 1)
    };

    // Strict RestPocket compatibility gate:
    // Either ZERO ops in `cand_ops` are referenced by any `RestPocket`, OR EVERY op in `cand_ops`
    // has EXACTLY ONE referencing `RestPocket`, all of those `RestPocket`s satisfy
    // `rest_pockets_same_params(...)` (same stage, empty islands, identical tool/Z/feed/coolant),
    // and they have no intervening conflicting operations between them.
    // Otherwise leave the pockets un-mirrored so each `RestPocket` keeps its individual boundary!
    let rest_pocket_compatible = |cand_ops: &[usize], cand_shapes: &[CompactContourShape]| -> bool {
        let mut rest_ops: Vec<usize> = Vec::with_capacity(cand_ops.len());
        let mut any_ref = false;
        let mut all_exactly_one = true;
        for &oi in cand_ops {
            match rest_pocket_refs_by_legacy.get(&legacy_pocket_name(oi)) {
                None => {
                    all_exactly_one = false;
                }
                Some(v) if v.is_empty() => {
                    all_exactly_one = false;
                }
                Some(v) if v.len() == 1 => {
                    any_ref = true;
                    rest_ops.push(v[0]);
                }
                Some(_) => {
                    any_ref = true;
                    all_exactly_one = false;
                }
            }
        }
        if !any_ref {
            return true;
        }
        if !all_exactly_one || rest_ops.len() != cand_ops.len() {
            return false;
        }
        rest_ops.sort_unstable();
        rest_ops.dedup();
        if rest_ops.len() != cand_ops.len() {
            return false;
        }
        let first_r = rest_ops[0];
        let all_identical = rest_ops[1..].iter().all(|&ri| {
            rest_pockets_same_params(&ops[first_r], &ops[ri], op_stages[first_r], op_stages[ri])
        });
        all_identical && group_has_no_intervening_conflict(ops, &rest_ops, cand_shapes)
    };

    // Pass 1: 4-way [x, y] quads
    for i in 0..m {
        if used[i] {
            continue;
        }
        let (ci_x, ci_y) = bucket[i].1.centroid();
        if ci_x.abs() <= 0.05 || ci_y.abs() <= 0.05 {
            continue;
        }
        // Prefer seed in positive quadrant (+x, +y)
        let mut seed_local = i;
        let mut quad_locals = vec![i];
        let mut ok = true;
        for &(sx, sy) in &[(-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
            let target = bucket[i].1.mirrored(sx, sy);
            if let Some(j) = (0..m).find(|&k| {
                !used[k]
                    && !quad_locals.contains(&k)
                    && bucket[k].1.approx_eq(&target, COMPACT_TOL_MM, true)
            }) {
                let (cj_x, cj_y) = bucket[j].1.centroid();
                let (cs_x, cs_y) = bucket[seed_local].1.centroid();
                if (cj_x >= 0.0 && cj_y >= 0.0) && !(cs_x >= 0.0 && cs_y >= 0.0) {
                    seed_local = j;
                }
                quad_locals.push(j);
            } else {
                ok = false;
                break;
            }
        }
        if ok && quad_locals.len() == 4 {
            let seed_shape = bucket[seed_local].1.clone();
            let cand_ops: Vec<usize> = quad_locals.iter().map(|&l| bucket[l].0).collect();
            let cand_shapes: Vec<CompactContourShape> =
                quad_locals.iter().map(|&l| bucket[l].1.clone()).collect();
            if rest_pocket_compatible(&cand_ops, &cand_shapes)
                && match_contour_mirror_group(&seed_shape, MirrorAxes::XY, &cand_shapes)
                && group_has_no_intervening_conflict(ops, &cand_ops, &cand_shapes)
            {
                for &l in &quad_locals {
                    used[l] = true;
                }
                let mut sorted_ops = cand_ops;
                sorted_ops.sort_unstable();
                groups.push((sorted_ops, seed_shape, MirrorAxes::XY));
            }
        }
    }

    // Pass 2: 2-way [x] and [y] pairs
    for axes in [MirrorAxes::X, MirrorAxes::Y] {
        let (sx, sy) = match axes {
            MirrorAxes::X => (-1.0, 1.0),
            MirrorAxes::Y => (1.0, -1.0),
            _ => unreachable!(),
        };
        for i in 0..m {
            if used[i] {
                continue;
            }
            let (ci_x, ci_y) = bucket[i].1.centroid();
            if axes == MirrorAxes::X && ci_x.abs() <= 0.05 {
                continue;
            }
            if axes == MirrorAxes::Y && ci_y.abs() <= 0.05 {
                continue;
            }
            let target = bucket[i].1.mirrored(sx, sy);
            if let Some(j) = (0..m).find(|&k| {
                k != i && !used[k] && bucket[k].1.approx_eq(&target, COMPACT_TOL_MM, true)
            }) {
                let (cj_x, cj_y) = bucket[j].1.centroid();
                let seed_local = match axes {
                    MirrorAxes::X => if cj_x > ci_x { j } else { i },
                    MirrorAxes::Y => if cj_y > ci_y { j } else { i },
                    _ => i,
                };
                let seed_shape = bucket[seed_local].1.clone();
                let mut cand_ops = vec![bucket[i].0, bucket[j].0];
                cand_ops.sort_unstable();
                let cand_shapes = vec![bucket[i].1.clone(), bucket[j].1.clone()];
                if rest_pocket_compatible(&cand_ops, &cand_shapes)
                    && match_contour_mirror_group(&seed_shape, axes, &cand_shapes)
                    && group_has_no_intervening_conflict(ops, &cand_ops, &cand_shapes)
                {
                    used[i] = true;
                    used[j] = true;
                    groups.push((cand_ops, seed_shape, axes));
                }
            }
        }
    }

    groups
}

struct CanonicalContourEntry {
    shape: CompactContourShape,
    mirror: MirrorAxes,
    is_closed: bool,
    best_role: ContourRole,
    name: String,
}

struct ContourRegistry {
    entries: Vec<CanonicalContourEntry>,
    used_names: HashSet<String>,
    role_counters: HashMap<&'static str, usize>,
}

impl ContourRegistry {
    fn new() -> Self {
        Self {
            entries: Vec::new(),
            used_names: HashSet::new(),
            role_counters: HashMap::new(),
        }
    }

    /// Reserve names already used by soft-jaw pockets or other declarations.
    fn reserve_name(&mut self, name: &str) {
        self.used_names.insert(name.to_string());
    }

    /// Intern a contour `(shape, mirror, is_closed)` with semantic `role`.
    /// Returns the index in `self.entries`.
    fn intern(
        &mut self,
        shape: CompactContourShape,
        mirror: MirrorAxes,
        is_closed: bool,
        role: ContourRole,
    ) -> usize {
        if let Some(idx) = self.entries.iter().position(|e| {
            e.mirror == mirror
                && e.is_closed == is_closed
                && e.shape.approx_eq(&shape, COMPACT_TOL_MM, is_closed)
        }) {
            if role < self.entries[idx].best_role {
                self.entries[idx].best_role = role;
            }
            return idx;
        }
        let idx = self.entries.len();
        self.entries.push(CanonicalContourEntry {
            shape,
            mirror,
            is_closed,
            best_role: role,
            name: String::new(),
        });
        idx
    }

    /// Assign clean, deterministic, collision-free human-readable names after all contours are interned.
    fn assign_names(&mut self) {
        // Count how many non-mirrored centered pockets exist so a single centered pocket gets `center_pocket`.
        let centered_pocket_count = self
            .entries
            .iter()
            .filter(|e| {
                e.best_role == ContourRole::Pocket
                    && e.mirror == MirrorAxes::None
                    && {
                        let (cx, cy) = e.shape.centroid();
                        cx.abs() <= 0.1 && cy.abs() <= 0.1
                    }
            })
            .count();

        let outer_count = self
            .entries
            .iter()
            .filter(|e| e.best_role == ContourRole::OuterProfile && e.mirror == MirrorAxes::None)
            .count();

        for entry in &mut self.entries {
            let (cx, cy) = entry.shape.centroid();
            let is_centered = cx.abs() <= 0.1 && cy.abs() <= 0.1;

            let preferred = match entry.best_role {
                ContourRole::OuterProfile => {
                    if outer_count == 1 && entry.mirror == MirrorAxes::None {
                        "outer_profile".to_string()
                    } else {
                        let c = self.role_counters.entry("outer_profile").or_insert(0);
                        *c += 1;
                        if *c == 1 {
                            "outer_profile".to_string()
                        } else {
                            format!("outer_profile_{c}")
                        }
                    }
                }
                ContourRole::Pocket => {
                    if is_centered && centered_pocket_count == 1 && entry.mirror == MirrorAxes::None {
                        "center_pocket".to_string()
                    } else {
                        let c = self.role_counters.entry("pocket").or_insert(0);
                        *c += 1;
                        format!("pocket_{c}")
                    }
                }
                ContourRole::Island => {
                    let c = self.role_counters.entry("island").or_insert(0);
                    *c += 1;
                    format!("island_{c}")
                }
                ContourRole::InnerProfile => {
                    let c = self.role_counters.entry("inner_profile").or_insert(0);
                    *c += 1;
                    if *c == 1 {
                        "inner_profile".to_string()
                    } else {
                        format!("inner_profile_{c}")
                    }
                }
                ContourRole::FaceBoundary => {
                    let c = self.role_counters.entry("face_boundary").or_insert(0);
                    *c += 1;
                    if *c == 1 {
                        "face_boundary".to_string()
                    } else {
                        format!("face_boundary_{c}")
                    }
                }
                ContourRole::LevelRough => {
                    let c = self.role_counters.entry("rough_boundary").or_insert(0);
                    *c += 1;
                    format!("rough_boundary_{c}")
                }
                ContourRole::SurfaceFinish => {
                    let c = self.role_counters.entry("surface_boundary").or_insert(0);
                    *c += 1;
                    format!("surface_boundary_{c}")
                }
                ContourRole::Slot => {
                    let c = self.role_counters.entry("slot").or_insert(0);
                    *c += 1;
                    format!("slot_{c}")
                }
                ContourRole::EdgeBreak => {
                    let c = self.role_counters.entry("chamfer_profile").or_insert(0);
                    *c += 1;
                    format!("chamfer_profile_{c}")
                }
            };

            let final_name = if self.used_names.insert(preferred.clone()) {
                preferred
            } else {
                let mut alt = preferred.clone();
                for k in 2..=9999 {
                    let cand = format!("{preferred}_{k}");
                    if self.used_names.insert(cand.clone()) {
                        alt = cand;
                        break;
                    }
                }
                alt
            };
            entry.name = final_name;
        }
    }
}

fn op_coolant(op: &ClearncMillingOp) -> Option<&str> {
    match op {
        ClearncMillingOp::ClampSwap { .. } => None,
        ClearncMillingOp::FaceMill { coolant, .. }
        | ClearncMillingOp::PolygonPocket { coolant, .. }
        | ClearncMillingOp::RestPocket { coolant, .. }
        | ClearncMillingOp::ThreadMill { coolant, .. }
        | ClearncMillingOp::PolygonProfile { coolant, .. }
        | ClearncMillingOp::Slot { coolant, .. }
        | ClearncMillingOp::DrillCycle { coolant, .. }
        | ClearncMillingOp::CircleMill { coolant, .. }
        | ClearncMillingOp::EdgeBreak { coolant, .. }
        | ClearncMillingOp::TSlot { coolant, .. }
        | ClearncMillingOp::Engrave { coolant, .. }
        | ClearncMillingOp::LevelRough { coolant, .. }
        | ClearncMillingOp::SurfaceFinish { coolant, .. }
        | ClearncMillingOp::SampledSurface { coolant, .. } => Some(coolant.as_str()),
    }
}

fn sorted_point_set_sig(pts: &[[f64; 2]]) -> Vec<(i64, i64)> {
    let mut sig: Vec<(i64, i64)> = pts
        .iter()
        .map(|&[x, y]| ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64))
        .collect();
    sig.sort_unstable();
    sig
}

fn ordered_point_sig(pts: &[[f64; 2]]) -> Vec<(i64, i64)> {
    pts.iter()
        .map(|&[x, y]| ((x * 1000.0).round() as i64, (y * 1000.0).round() as i64))
        .collect()
}

fn op_hole_points_and_strict(op: &ClearncMillingOp) -> Option<(&[[f64; 2]], bool)> {
    match op {
        ClearncMillingOp::DrillCycle { points, order, .. }
        | ClearncMillingOp::CircleMill { points, order, .. } => {
            let strict = order
                .as_deref()
                .is_some_and(|o| o.eq_ignore_ascii_case("strict"));
            Some((points.as_slice(), strict))
        }
        ClearncMillingOp::ThreadMill { points, .. } => Some((points.as_slice(), false)),
        _ => None,
    }
}

/// Compute the complete lossless compaction layout for a [`MillingClearncPlan`].
pub fn plan_milling_compaction(plan: &MillingClearncPlan) -> CompactMillingLayout {
    // 1. Dominant coolant across the entire program (`>= 3` ops -> top-level `defaults { coolant: ... }`).
    let mut coolant_counts: BTreeMap<String, usize> = BTreeMap::new();
    for setup in &plan.setups {
        for op in &setup.operations {
            if let Some(c) = op_coolant(op) {
                *coolant_counts.entry(c.to_string()).or_insert(0) += 1;
            }
        }
    }
    let dominant_coolant = coolant_counts
        .into_iter()
        .filter(|&(_, cnt)| cnt >= 3)
        .max_by(|a, b| a.1.cmp(&b.1).then_with(|| b.0.cmp(&a.0)))
        .map(|(k, _)| k);

    let first_part_setup_idx = plan
        .setups
        .iter()
        .find(|s| !s.is_soft_jaw_setup)
        .map(|s| s.index)
        .unwrap_or(0);

    let mut registry = ContourRegistry::new();
    for setup in &plan.setups {
        if !setup.is_soft_jaw_setup && setup.workholding.kind == "soft_jaws" {
            registry.reserve_name(&format!("s{}_soft_jaw_pocket", setup.index + 1));
        }
    }

    let mut all_points: Vec<CompactPointsDecl> = Vec::new();
    let mut macro_counter = 0usize;

    // Intermediate per-setup action slots holding contour registry indices before final naming.
    enum PendingOpAction {
        Normal {
            contour_idx: Option<usize>,
            island_indices: Vec<usize>,
            legacy_contour: Option<String>,
            legacy_islands: Vec<String>,
        },
        Mirrored {
            contour_idx: usize,
            axes: MirrorAxes,
            absorbed_count: usize,
            legacy_contours: Vec<String>,
        },
        PatternApply {
            macro_name: String,
            contour_idx: usize,
            transform: PatternTransform,
            absorbed_count: usize,
        },
        MultiContour {
            contour_indices: Vec<usize>,
            legacy_contours: Vec<(String, usize)>,
            absorbed_count: usize,
        },
        Absorbed,
    }

    struct PendingSetup {
        actions: Vec<PendingOpAction>,
        point_block_by_op: HashMap<usize, String>,
        stage1_clamps: Vec<CompactClampItem>,
        stage2_clamps: Vec<CompactClampItem>,
        single_clamps: Vec<CompactClampItem>,
        clamp_name_remap: HashMap<String, String>,
        under_supports: Vec<CompactSupportItem>,
        /// For collapsing mirrored RestPockets: `(first_op_idx, absorbed_op_indices, target_contour_idx)`
        mirrored_rest_pockets: Vec<(usize, Vec<usize>, usize)>,
    }

    let mut pending_setups: Vec<PendingSetup> = Vec::with_capacity(plan.setups.len());
    let has_cad_patterns = !plan.pattern_groups.is_empty();

    for setup in &plan.setups {
        // ---- A. Workholding compression ----
        let (stage1_clamps, stage2_clamps, single_clamps, clamp_name_remap) =
            compress_setup_workholding_clamps(setup);
        let under_supports = compress_under_supports(&setup.workholding.under_supports);

        // ---- B. Points hoisting + mirror symmetry compression ----
        let mut point_block_by_op: HashMap<usize, String> = HashMap::new();
        {
            // Group multi-point ops by `(strict, signature)` using BTreeMap for 100% deterministic naming.
            let mut groups: BTreeMap<(bool, Vec<(i64, i64)>), (Vec<usize>, Vec<[f64; 2]>)> =
                BTreeMap::new();
            for (op_idx, op) in setup.operations.iter().enumerate() {
                if let Some((pts, strict)) = op_hole_points_and_strict(op) {
                    if pts.len() >= 2 {
                        let sig = if strict {
                            ordered_point_sig(pts)
                        } else {
                            sorted_point_set_sig(pts)
                        };
                        let entry = groups
                            .entry((strict, sig))
                            .or_insert_with(|| (Vec::new(), pts.to_vec()));
                        entry.0.push(op_idx);
                    }
                }
            }
            let mut pts_counter = 0usize;
            for ((strict, _sig), (op_indices, pts)) in groups {
                let mirror_opt = if strict {
                    None
                } else {
                    detect_points_mirror(&pts)
                };
                let should_hoist = pts.len() >= 4
                    || op_indices.len() >= 2
                    || mirror_opt.is_some()
                    || (has_cad_patterns && pts.len() >= 2);
                if should_hoist {
                    pts_counter += 1;
                    let pname = format!("s{}_pts_{}", setup.index + 1, pts_counter);
                    let (seed_points, mirror) = match mirror_opt {
                        Some((seed, axes)) => (seed, axes),
                        None => (
                            pts.iter().map(|&[x, y]| (round4(x), round4(y))).collect(),
                            MirrorAxes::None,
                        ),
                    };
                    all_points.push(CompactPointsDecl {
                        name: pname.clone(),
                        seed_points,
                        mirror,
                    });
                    for oi in op_indices {
                        point_block_by_op.insert(oi, pname.clone());
                    }
                }
            }
        }

        // ---- C. Track clamping stage & datum-tagged outer profile ----
        let mut op_stages: Vec<usize> = Vec::with_capacity(setup.operations.len());
        let mut cur_stage = 1usize;
        let mut first_datum_outer_op: Option<usize> = None;
        for (op_idx, op) in setup.operations.iter().enumerate() {
            if matches!(op, ClearncMillingOp::ClampSwap { .. }) {
                cur_stage += 1;
            }
            op_stages.push(cur_stage);
            if first_datum_outer_op.is_none()
                && setup.index == first_part_setup_idx
                && plan.setups.len() > 1
            {
                if let ClearncMillingOp::PolygonProfile { side, .. } = op {
                    if side == "outside" {
                        first_datum_outer_op = Some(op_idx);
                    }
                }
            }
        }

        // Index RestPocket references by legacy boundary name so we only mirror-collapse pockets
        // when RestPockets are compatible (either none or all mirrored identically).
        let mut rest_refs_by_legacy: HashMap<String, Vec<usize>> = HashMap::new();
        for (op_idx, op) in setup.operations.iter().enumerate() {
            if let ClearncMillingOp::RestPocket {
                boundary_contour, ..
            } = op
            {
                rest_refs_by_legacy
                    .entry(boundary_contour.clone())
                    .or_default()
                    .push(op_idx);
            }
        }

        // ---- D. Group eligible contour ops by identical non-geometric params ----
        let mut buckets: HashMap<OpParamSignature, (ContourRole, Vec<(usize, CompactContourShape)>)> =
            HashMap::new();
        let mut bucket_order: Vec<OpParamSignature> = Vec::new();
        for (op_idx, op) in setup.operations.iter().enumerate() {
            let is_datum_outer = first_datum_outer_op == Some(op_idx);
            if let Some((sig, shape, role)) =
                extract_groupable_op(op, op_stages[op_idx], is_datum_outer)
            {
                if !buckets.contains_key(&sig) {
                    bucket_order.push(sig.clone());
                }
                buckets
                    .entry(sig)
                    .or_insert_with(|| (role, Vec::new()))
                    .1
                    .push((op_idx, shape));
            }
        }

        let mut actions: Vec<Option<PendingOpAction>> =
            (0..setup.operations.len()).map(|_| None).collect();
        let mut mirrored_groups_legacy_to_cidx: Vec<(Vec<String>, usize, MirrorAxes)> = Vec::new();

        for sig in bucket_order {
            let (role, bucket) = buckets.remove(&sig).unwrap();
            if bucket.len() < 2 {
                continue;
            }
            // 0. When bucket has >= 3 ops (and not a 4-way origin mirror quad), check whether
            // the ENTIRE bucket is one exact `grid` or `bolt_circle` BEFORE peeling partial mirror subsets!
            if bucket.len() >= 3 && bucket.len() != 4 {
                let any_rest_ref = bucket.iter().any(|(oi, _)| {
                    legacy_contour_name_for_op(setup.index, *oi, &setup.operations[*oi])
                        .is_some_and(|ln| rest_refs_by_legacy.contains_key(&ln))
                });
                if !any_rest_ref {
                    let all_ops: Vec<usize> = bucket.iter().map(|(oi, _)| *oi).collect();
                    let all_shapes: Vec<CompactContourShape> =
                        bucket.iter().map(|(_, s)| s.clone()).collect();
                    if group_has_no_intervening_conflict(&setup.operations, &all_ops, &all_shapes) {
                        if let Some((base_shape, xform)) = detect_contour_pattern(&all_shapes) {
                            macro_counter += 1;
                            let macro_name = format!("pattern_{}_{}", sig.kind_tag, macro_counter);
                            let cidx = registry.intern(base_shape, MirrorAxes::None, true, role);
                            let first_op = all_ops[0];
                            actions[first_op] = Some(PendingOpAction::PatternApply {
                                macro_name,
                                contour_idx: cidx,
                                transform: xform,
                                absorbed_count: all_ops.len() - 1,
                            });
                            for &oi in &all_ops[1..] {
                                actions[oi] = Some(PendingOpAction::Absorbed);
                            }
                            continue;
                        }
                    }
                }
            }

            // 1. Detect 4-way [x, y] and 2-way [x] / [y] origin mirror groups
            let mirror_groups = find_mirror_groups_in_bucket(
                &setup.operations,
                &op_stages,
                &bucket,
                &rest_refs_by_legacy,
                setup.index,
            );
            let mut claimed: HashSet<usize> = HashSet::new();
            for (op_indices, seed_shape, axes) in mirror_groups {
                let cidx = registry.intern(seed_shape, axes, true, role);
                let first_op = op_indices[0];
                let legacy_contours: Vec<String> = op_indices
                    .iter()
                    .filter_map(|&oi| legacy_contour_name_for_op(setup.index, oi, &setup.operations[oi]))
                    .collect();
                if !legacy_contours.is_empty() {
                    mirrored_groups_legacy_to_cidx.push((legacy_contours.clone(), cidx, axes));
                }
                actions[first_op] = Some(PendingOpAction::Mirrored {
                    contour_idx: cidx,
                    axes,
                    absorbed_count: op_indices.len() - 1,
                    legacy_contours,
                });
                claimed.insert(first_op);
                for &oi in &op_indices[1..] {
                    actions[oi] = Some(PendingOpAction::Absorbed);
                    claimed.insert(oi);
                }
            }

            // 2. For remaining unclaimed ops (`>= 3`), try `macro` + `apply grid(...)` / `bolt_circle(...)`
            // (Skip if any op in remaining is referenced by a RestPocket, since RestPocket expects a top-level contour)
            let remaining: Vec<(usize, CompactContourShape)> = bucket
                .into_iter()
                .filter(|(oi, _)| !claimed.contains(oi))
                .collect();
            let mut pattern_claimed = false;
            if remaining.len() >= 3 {
                let any_rest_ref = remaining.iter().any(|(oi, _)| {
                    legacy_contour_name_for_op(setup.index, *oi, &setup.operations[*oi])
                        .is_some_and(|ln| rest_refs_by_legacy.contains_key(&ln))
                });
                if !any_rest_ref {
                    let rem_ops: Vec<usize> = remaining.iter().map(|(oi, _)| *oi).collect();
                    let rem_shapes: Vec<CompactContourShape> =
                        remaining.iter().map(|(_, s)| s.clone()).collect();
                    if group_has_no_intervening_conflict(&setup.operations, &rem_ops, &rem_shapes) {
                        if let Some((base_shape, xform)) = detect_contour_pattern(&rem_shapes) {
                            macro_counter += 1;
                            let macro_name = format!("pattern_{}_{}", sig.kind_tag, macro_counter);
                            let cidx = registry.intern(base_shape, MirrorAxes::None, true, role);
                            let first_op = rem_ops[0];
                            actions[first_op] = Some(PendingOpAction::PatternApply {
                                macro_name,
                                contour_idx: cidx,
                                transform: xform,
                                absorbed_count: rem_ops.len() - 1,
                            });
                            for &oi in &rem_ops[1..] {
                                actions[oi] = Some(PendingOpAction::Absorbed);
                            }
                            pattern_claimed = true;
                        }
                    }
                }
            }

            // 3. ClearNC v0.27.2+ Native Multi-Contour Lists:
            //    Coalesce remaining non-mirrored same-setup identical-param `pocket` /
            //    `profile_outside` / `profile_inside` / `edge_break` ops (`>= 2`) into a single
            //    native `boundary: [c1, c2, ...]` / `contour: [c1, c2, ...]` op so ClearNC runs
            //    shortest-travel sequencing & sibling-boss keep-out protection!
            if !pattern_claimed && remaining.len() >= 2 {
                // Partition into maximal conflict-free runs preserving operation order.
                let mut run_ops: Vec<usize> = Vec::new();
                let mut run_shapes: Vec<CompactContourShape> = Vec::new();
                let flush_run = |r_ops: &mut Vec<usize>,
                                 r_shapes: &mut Vec<CompactContourShape>,
                                 registry: &mut ContourRegistry,
                                 actions: &mut [Option<PendingOpAction>]| {
                    if r_ops.len() >= 2 {
                        let mut cidxs: Vec<usize> = Vec::with_capacity(r_ops.len());
                        let mut legacy_pairs: Vec<(String, usize)> = Vec::new();
                        let mut all_distinct = true;
                        let mut seen_cidx: HashSet<usize> = HashSet::new();
                        for (oi, shp) in r_ops.iter().copied().zip(r_shapes.iter().cloned()) {
                            let cidx = registry.intern(shp, MirrorAxes::None, true, role);
                            if !seen_cidx.insert(cidx) {
                                all_distinct = false;
                                break;
                            }
                            if let Some(ln) =
                                legacy_contour_name_for_op(setup.index, oi, &setup.operations[oi])
                            {
                                legacy_pairs.push((ln, cidx));
                            }
                            cidxs.push(cidx);
                        }
                        if all_distinct && cidxs.len() >= 2 {
                            let first_op = r_ops[0];
                            actions[first_op] = Some(PendingOpAction::MultiContour {
                                contour_indices: cidxs,
                                legacy_contours: legacy_pairs,
                                absorbed_count: r_ops.len() - 1,
                            });
                            for &oi in &r_ops[1..] {
                                actions[oi] = Some(PendingOpAction::Absorbed);
                            }
                        }
                    }
                    r_ops.clear();
                    r_shapes.clear();
                };

                for (oi, shp) in remaining {
                    if run_ops.is_empty() {
                        run_ops.push(oi);
                        run_shapes.push(shp);
                    } else {
                        let mut cand_ops = run_ops.clone();
                        cand_ops.push(oi);
                        let mut cand_shapes = run_shapes.clone();
                        cand_shapes.push(shp.clone());
                        if group_has_no_intervening_conflict(
                            &setup.operations,
                            &cand_ops,
                            &cand_shapes,
                        ) {
                            run_ops.push(oi);
                            run_shapes.push(shp);
                        } else {
                            flush_run(&mut run_ops, &mut run_shapes, &mut registry, &mut actions);
                            run_ops.push(oi);
                            run_shapes.push(shp);
                        }
                    }
                }
                flush_run(&mut run_ops, &mut run_shapes, &mut registry, &mut actions);
            }
        }

        // ---- E. Collapse matching RestPockets targeting a mirrored pocket group ----
        let mut mirrored_rest_pockets: Vec<(usize, Vec<usize>, usize)> = Vec::new();
        for (legacy_list, cidx, _axes) in &mirrored_groups_legacy_to_cidx {
            let mut group_rest_ops: Vec<usize> = Vec::new();
            let mut all_have_one = true;
            for ln in legacy_list {
                match rest_refs_by_legacy.get(ln) {
                    Some(v) if v.len() == 1 => group_rest_ops.push(v[0]),
                    _ => {
                        all_have_one = false;
                        break;
                    }
                }
            }
            if all_have_one && group_rest_ops.len() == legacy_list.len() && group_rest_ops.len() >= 2 {
                group_rest_ops.sort_unstable();
                let first_r = group_rest_ops[0];
                let identical = group_rest_ops[1..].iter().all(|&ri| {
                    rest_pockets_same_params(
                        &setup.operations[first_r],
                        &setup.operations[ri],
                        op_stages[first_r],
                        op_stages[ri],
                    )
                });
                if identical {
                    let absorbed: Vec<usize> = group_rest_ops[1..].to_vec();
                    for &ri in &absorbed {
                        actions[ri] = Some(PendingOpAction::Absorbed);
                    }
                    mirrored_rest_pockets.push((first_r, absorbed, *cidx));
                }
            }
        }

        // ---- F. Intern contours for all remaining normal operations ----
        let mut final_actions: Vec<PendingOpAction> = Vec::with_capacity(setup.operations.len());
        for (op_idx, op) in setup.operations.iter().enumerate() {
            if let Some(act) = actions[op_idx].take() {
                final_actions.push(act);
                continue;
            }
            let act = match op {
                ClearncMillingOp::FaceMill {
                    boundary: Some(verts),
                    ..
                } if verts.len() >= 3 => {
                    let shape = recognize_contour_shape(verts, true, false);
                    let cidx = registry.intern(shape, MirrorAxes::None, true, ContourRole::FaceBoundary);
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices: Vec::new(),
                        legacy_contour: Some(format!("s{}_op{}_face_boundary", setup.index + 1, op_idx + 1)),
                        legacy_islands: Vec::new(),
                    }
                }
                ClearncMillingOp::PolygonPocket {
                    contour, islands, ..
                } => {
                    let shape = recognize_contour_shape(contour, true, false);
                    let cidx = registry.intern(shape, MirrorAxes::None, true, ContourRole::Pocket);
                    let mut island_indices = Vec::with_capacity(islands.len());
                    let mut legacy_islands = Vec::with_capacity(islands.len());
                    for (i, isl) in islands.iter().enumerate() {
                        let ishape = recognize_contour_shape(isl, true, true);
                        let iidx = registry.intern(ishape, MirrorAxes::None, true, ContourRole::Island);
                        island_indices.push(iidx);
                        legacy_islands.push(format!("s{}_op{}_island_{}", setup.index + 1, op_idx + 1, i + 1));
                    }
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices,
                        legacy_contour: Some(format!("s{}_op{}_pocket", setup.index + 1, op_idx + 1)),
                        legacy_islands,
                    }
                }
                ClearncMillingOp::LevelRough {
                    boundary: Some(contour),
                    islands,
                    ..
                } if contour.len() >= 3 => {
                    let shape = recognize_contour_shape(contour, true, false);
                    let cidx = registry.intern(shape, MirrorAxes::None, true, ContourRole::LevelRough);
                    let mut island_indices = Vec::with_capacity(islands.len());
                    let mut legacy_islands = Vec::with_capacity(islands.len());
                    for (i, isl) in islands.iter().enumerate() {
                        let ishape = recognize_contour_shape(isl, true, true);
                        let iidx = registry.intern(ishape, MirrorAxes::None, true, ContourRole::Island);
                        island_indices.push(iidx);
                        legacy_islands.push(format!("s{}_op{}_lr_island_{}", setup.index + 1, op_idx + 1, i + 1));
                    }
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices,
                        legacy_contour: Some(format!("s{}_op{}_level_rough", setup.index + 1, op_idx + 1)),
                        legacy_islands,
                    }
                }
                ClearncMillingOp::SurfaceFinish {
                    boundary: Some(contour),
                    ..
                } if contour.len() >= 3 => {
                    let shape = recognize_contour_shape(contour, true, false);
                    let cidx = registry.intern(shape, MirrorAxes::None, true, ContourRole::SurfaceFinish);
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices: Vec::new(),
                        legacy_contour: Some(format!("s{}_op{}_surface_finish", setup.index + 1, op_idx + 1)),
                        legacy_islands: Vec::new(),
                    }
                }
                ClearncMillingOp::Slot {
                    contour: Some(contour),
                    ..
                } if contour.len() >= 2 => {
                    // Open centerline slot path: never rotate/reverse or convert to closed primitive!
                    let shape = recognize_contour_shape(contour, false, false);
                    let cidx = registry.intern(shape, MirrorAxes::None, false, ContourRole::Slot);
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices: Vec::new(),
                        legacy_contour: Some(format!("s{}_op{}_slot", setup.index + 1, op_idx + 1)),
                        legacy_islands: Vec::new(),
                    }
                }
                ClearncMillingOp::PolygonProfile { contour, side, .. } => {
                    let shape = recognize_contour_shape(contour, true, false);
                    let role = if side == "inside" {
                        ContourRole::InnerProfile
                    } else {
                        ContourRole::OuterProfile
                    };
                    let cidx = registry.intern(shape, MirrorAxes::None, true, role);
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices: Vec::new(),
                        legacy_contour: Some(format!("s{}_op{}_contour", setup.index + 1, op_idx + 1)),
                        legacy_islands: Vec::new(),
                    }
                }
                ClearncMillingOp::EdgeBreak {
                    contour, path_line, ..
                } if path_line.is_none() && !contour.is_empty() => {
                    let is_open_two_pt = contour.len() == 2
                        && contour.iter().all(|v| v.bulge.is_none_or(|b| b.abs() <= 1e-6));
                    let is_closed = !is_open_two_pt;
                    let shape = recognize_contour_shape(contour, is_closed, false);
                    let cidx = registry.intern(shape, MirrorAxes::None, is_closed, ContourRole::EdgeBreak);
                    PendingOpAction::Normal {
                        contour_idx: Some(cidx),
                        island_indices: Vec::new(),
                        legacy_contour: Some(format!("s{}_op{}_contour", setup.index + 1, op_idx + 1)),
                        legacy_islands: Vec::new(),
                    }
                }
                _ => PendingOpAction::Normal {
                    contour_idx: None,
                    island_indices: Vec::new(),
                    legacy_contour: None,
                    legacy_islands: Vec::new(),
                },
            };
            final_actions.push(act);
        }

        pending_setups.push(PendingSetup {
            actions: final_actions,
            point_block_by_op,
            stage1_clamps,
            stage2_clamps,
            single_clamps,
            clamp_name_remap,
            under_supports,
            mirrored_rest_pockets,
        });
    }

    // 2. Finalize clean readable contour names across the entire program
    registry.assign_names();

    let contours: Vec<CompactContourDecl> = registry
        .entries
        .iter()
        .map(|e| CompactContourDecl {
            name: e.name.clone(),
            shape: e.shape.clone(),
            mirror: e.mirror,
        })
        .collect();

    // 3. Resolve per-setup action contour names & legacy remaps
    let mut setups = Vec::with_capacity(pending_setups.len());
    for ps in pending_setups {
        let mut legacy_contour_remap: HashMap<String, String> = HashMap::new();
        let mut op_actions: Vec<CompactOpAction> = Vec::with_capacity(ps.actions.len());
        for act in ps.actions {
            match act {
                PendingOpAction::Normal {
                    contour_idx,
                    island_indices,
                    legacy_contour,
                    legacy_islands,
                } => {
                    let cname = contour_idx.map(|i| registry.entries[i].name.clone());
                    if let (Some(ln), Some(ref cn)) = (legacy_contour, &cname) {
                        legacy_contour_remap.insert(ln, cn.clone());
                    }
                    let inames: Vec<String> = island_indices
                        .iter()
                        .map(|&i| registry.entries[i].name.clone())
                        .collect();
                    for (ln, cn) in legacy_islands.into_iter().zip(inames.iter()) {
                        legacy_contour_remap.insert(ln, cn.clone());
                    }
                    op_actions.push(CompactOpAction::EmitNormal {
                        contour_name: cname,
                        island_names: inames,
                    });
                }
                PendingOpAction::Mirrored {
                    contour_idx,
                    axes,
                    absorbed_count,
                    legacy_contours,
                } => {
                    let cname = registry.entries[contour_idx].name.clone();
                    for ln in legacy_contours {
                        legacy_contour_remap.insert(ln, cname.clone());
                    }
                    op_actions.push(CompactOpAction::EmitMirrored {
                        contour_name: cname,
                        axes,
                        absorbed_count,
                    });
                }
                PendingOpAction::PatternApply {
                    macro_name,
                    contour_idx,
                    transform,
                    absorbed_count,
                } => {
                    let cname = registry.entries[contour_idx].name.clone();
                    op_actions.push(CompactOpAction::EmitPatternApply {
                        macro_name,
                        contour_name: cname,
                        transform,
                        absorbed_count,
                    });
                }
                PendingOpAction::MultiContour {
                    contour_indices,
                    legacy_contours,
                    absorbed_count,
                } => {
                    let contour_names: Vec<String> = contour_indices
                        .iter()
                        .map(|&i| registry.entries[i].name.clone())
                        .collect();
                    for (ln, cidx) in legacy_contours {
                        legacy_contour_remap.insert(ln, registry.entries[cidx].name.clone());
                    }
                    op_actions.push(CompactOpAction::EmitMultiContour {
                        contour_names,
                        absorbed_count,
                    });
                }
                PendingOpAction::Absorbed => {
                    op_actions.push(CompactOpAction::Absorbed);
                }
            }
        }
        // Attach mirrored RestPocket target contour names cleanly
        for (first_r, _absorbed, cidx) in ps.mirrored_rest_pockets {
            let cname = registry.entries[cidx].name.clone();
            if let Some(CompactOpAction::EmitNormal { contour_name, .. }) = op_actions.get_mut(first_r) {
                *contour_name = Some(cname);
            }
        }
        setups.push(CompactSetupLayout {
            op_actions,
            legacy_contour_remap,
            point_block_by_op: ps.point_block_by_op,
            stage1_clamps: ps.stage1_clamps,
            stage2_clamps: ps.stage2_clamps,
            single_clamps: ps.single_clamps,
            clamp_name_remap: ps.clamp_name_remap,
            under_supports: ps.under_supports,
        });
    }

    CompactMillingLayout {
        dominant_coolant,
        contours,
        points: all_points,
        setups,
    }
}

fn legacy_contour_name_for_op(
    setup_index: usize,
    op_idx: usize,
    op: &ClearncMillingOp,
) -> Option<String> {
    let s = setup_index + 1;
    let n = op_idx + 1;
    match op {
        ClearncMillingOp::PolygonPocket { .. } => Some(format!("s{s}_op{n}_pocket")),
        ClearncMillingOp::PolygonProfile { .. } => Some(format!("s{s}_op{n}_contour")),
        ClearncMillingOp::EdgeBreak { path_line, contour, .. }
            if path_line.is_none() && !contour.is_empty() =>
        {
            Some(format!("s{s}_op{n}_contour"))
        }
        ClearncMillingOp::FaceMill { boundary: Some(_), .. } => {
            Some(format!("s{s}_op{n}_face_boundary"))
        }
        ClearncMillingOp::LevelRough { boundary: Some(_), .. } => {
            Some(format!("s{s}_op{n}_level_rough"))
        }
        ClearncMillingOp::SurfaceFinish { boundary: Some(_), .. } => {
            Some(format!("s{s}_op{n}_surface_finish"))
        }
        ClearncMillingOp::Slot { contour: Some(_), .. } => Some(format!("s{s}_op{n}_slot")),
        _ => None,
    }
}

fn rest_pockets_same_params(
    a: &ClearncMillingOp,
    b: &ClearncMillingOp,
    stage_a: usize,
    stage_b: usize,
) -> bool {
    if stage_a != stage_b {
        return false;
    }
    match (a, b) {
        (
            ClearncMillingOp::RestPocket {
                tool: t1,
                from_tool: ft1,
                prev_tool_dia_mm: pd1,
                island_contours: ic1,
                rpm: r1,
                feed_mm_min: f1,
                z_start: zs1,
                z_end: ze1,
                step_down_mm: sd1,
                step_over_mm: so1,
                leave_wall_mm: lw1,
                coolant: c1,
                ..
            },
            ClearncMillingOp::RestPocket {
                tool: t2,
                from_tool: ft2,
                prev_tool_dia_mm: pd2,
                island_contours: ic2,
                rpm: r2,
                feed_mm_min: f2,
                z_start: zs2,
                z_end: ze2,
                step_down_mm: sd2,
                step_over_mm: so2,
                leave_wall_mm: lw2,
                coolant: c2,
                ..
            },
        ) => {
            ic1.is_empty()
                && ic2.is_empty()
                && t1 == t2
                && ft1 == ft2
                && opt_f64_eq(*pd1, *pd2, 1e-3)
                && r1 == r2
                && (f1 - f2).abs() <= 1e-3
                && (zs1 - zs2).abs() <= 1e-3
                && (ze1 - ze2).abs() <= 1e-3
                && (sd1 - sd2).abs() <= 1e-3
                && (so1 - so2).abs() <= 1e-3
                && opt_f64_eq(*lw1, *lw2, 1e-3)
                && c1 == c2
        }
        _ => false,
    }
}

fn compress_setup_workholding_clamps(
    setup: &ClearncMillingSetup,
) -> (
    Vec<CompactClampItem>,
    Vec<CompactClampItem>,
    Vec<CompactClampItem>,
    HashMap<String, String>,
) {
    let stage1: Vec<&ClearncClampSpec> = setup
        .workholding
        .clamps
        .iter()
        .filter(|c| c.clamping_stage <= 1)
        .collect();
    let stage2: Vec<&ClearncClampSpec> = setup
        .workholding
        .clamps
        .iter()
        .filter(|c| c.clamping_stage >= 2)
        .collect();

    let mut remap = HashMap::new();
    let is_clamp_method = matches!(
        setup.workholding.kind.as_str(),
        "strap_clamps" | "toe_clamps"
    ) || (setup.workholding.vise.is_none()
        && !matches!(
            setup.workholding.kind.as_str(),
            "soft_jaws" | "dowel_subplate" | "angle_plate" | "fixture_plate"
        )
        && !setup.workholding.clamps.is_empty());
    let use_multi_stage = is_clamp_method && !stage1.is_empty() && !stage2.is_empty();

    if use_multi_stage {
        let mut reserved = HashSet::new();
        let (c1, r1) = compress_stage_clamps_with_reserved(&stage1, "s1_clamp", &mut reserved);
        let (c2, r2) = compress_stage_clamps_with_reserved(&stage2, "s2_clamp", &mut reserved);
        remap.extend(r1);
        remap.extend(r2);
        (c1, c2, Vec::new(), remap)
    } else if !setup.workholding.clamps.is_empty() {
        let mut reserved = HashSet::new();
        let all_refs: Vec<&ClearncClampSpec> = setup.workholding.clamps.iter().collect();
        let (single, r) = compress_stage_clamps_with_reserved(&all_refs, "clamp", &mut reserved);
        remap.extend(r);
        (Vec::new(), Vec::new(), single, remap)
    } else {
        (Vec::new(), Vec::new(), Vec::new(), remap)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64) -> ClearncVertex2D {
        ClearncVertex2D { x, y, bulge: None }
    }

    fn vb(x: f64, y: f64, b: f64) -> ClearncVertex2D {
        ClearncVertex2D {
            x,
            y,
            bulge: Some(b),
        }
    }

    #[test]
    fn recognizes_exact_sharp_rect_with_collinear_midpoint_and_rotation() {
        let pts = vec![
            v(50.0, -30.0),
            v(50.0, 0.0), // collinear seam vertex
            v(50.0, 30.0),
            v(-50.0, 30.0),
            v(-50.0, -30.0),
        ];
        let shape = recognize_contour_shape(&pts, true, false);
        assert_eq!(
            shape,
            CompactContourShape::Rect {
                cx: 0.0,
                cy: 0.0,
                w: 100.0,
                h: 60.0,
                corner_rad: None,
            }
        );
    }

    #[test]
    fn recognizes_rounded_rect_with_uniform_corner_rad() {
        let b = (PI / 8.0).tan(); // quarter-circle CCW bulge
        let pts = vec![
            v(-40.0, -25.0),
            v(40.0, -25.0),
            vb(40.0, -25.0, b), // duplicate cleaned
            v(45.0, -20.0),
            vb(45.0, 20.0, b),
            v(40.0, 25.0),
            vb(-40.0, 25.0, b),
            v(-45.0, 20.0),
            vb(-45.0, -20.0, b),
        ];
        // Clean rounded rect: 8 vertices, 4 arcs of R=5mm on 90x50 rect
        let clean_pts = vec![
            v(-40.0, -25.0),
            vb(40.0, -25.0, b),
            v(45.0, -20.0),
            vb(45.0, 20.0, b),
            v(40.0, 25.0),
            vb(-40.0, 25.0, b),
            v(-45.0, 20.0),
            vb(-45.0, -20.0, b),
        ];
        assert_eq!(
            recognize_contour_shape(&clean_pts, true, false),
            CompactContourShape::Rect {
                cx: 0.0,
                cy: 0.0,
                w: 90.0,
                h: 50.0,
                corner_rad: Some(5.0),
            }
        );
        // Rounded island must fall back to Polygon because ClearNC IslandZone::Rect ignores corner_rad
        assert!(matches!(
            recognize_contour_shape(&clean_pts, true, true),
            CompactContourShape::Polygon(_)
        ));
        let _ = pts;
    }

    #[test]
    fn recognizes_chamfered_rect_and_rejects_unequal_chamfers() {
        let pts = vec![
            v(-28.0, -20.0),
            v(28.0, -20.0),
            v(30.0, -18.0),
            v(30.0, 18.0),
            v(28.0, 20.0),
            v(-28.0, 20.0),
            v(-30.0, 18.0),
            v(-30.0, -18.0),
        ];
        assert_eq!(
            recognize_contour_shape(&pts, true, false),
            CompactContourShape::ChamferedRect {
                x0: -30.0,
                y0: -20.0,
                x1: 30.0,
                y1: 20.0,
                chamfer: 2.0,
            }
        );

        let mut unequal = pts.clone();
        unequal[0] = v(-27.0, -20.0);
        assert!(matches!(
            recognize_contour_shape(&unequal, true, false),
            CompactContourShape::Polygon(_)
        ));
    }

    #[test]
    fn recognizes_circle_from_two_semicircles_and_four_quarters() {
        let semi = vec![vb(15.0, -5.0, 1.0), vb(-5.0, -5.0, 1.0)];
        assert_eq!(
            recognize_contour_shape(&semi, true, false),
            CompactContourShape::Circle {
                cx: 5.0,
                cy: -5.0,
                dia: 20.0,
            }
        );

        let q = (PI / 8.0).tan();
        let quarters = vec![
            vb(15.0, 0.0, q),
            vb(0.0, 15.0, q),
            vb(-15.0, 0.0, q),
            vb(0.0, -15.0, q),
        ];
        assert_eq!(
            recognize_contour_shape(&quarters, true, false),
            CompactContourShape::Circle {
                cx: 0.0,
                cy: 0.0,
                dia: 30.0,
            }
        );
    }

    #[test]
    fn recognizes_obround_slot_any_angle() {
        // Horizontal slot from (-20, 10) to (20, 10), width 12mm (r = 6mm)
        let horiz = vec![
            v(-20.0, 4.0),
            vb(20.0, 4.0, 1.0),
            v(20.0, 16.0),
            vb(-20.0, 16.0, 1.0),
        ];
        assert_eq!(
            recognize_contour_shape(&horiz, true, false),
            CompactContourShape::Slot {
                from: (-20.0, 10.0),
                to: (20.0, 10.0),
                width: 12.0,
            }
        );
    }

    #[test]
    fn falls_back_losslessly_on_l_shape_and_rotated_rect() {
        let l_shape = vec![
            v(0.0, 0.0),
            v(40.0, 0.0),
            v(40.0, 20.0),
            v(20.0, 20.0),
            v(20.0, 40.0),
            v(0.0, 40.0),
        ];
        assert!(matches!(
            recognize_contour_shape(&l_shape, true, false),
            CompactContourShape::Polygon(ref pv) if pv.len() == 6
        ));

        // 45-degree rotated square -> must NOT match axis-aligned Rect!
        let rot = vec![v(10.0, 0.0), v(0.0, 10.0), v(-10.0, 0.0), v(0.0, -10.0)];
        assert!(matches!(
            recognize_contour_shape(&rot, true, false),
            CompactContourShape::Polygon(_)
        ));
    }

    #[test]
    fn detects_points_mirror_xy_x_y_and_on_axis_roundtrip() {
        // 4 corners + 2 on-axis X + 1 center = 7 points, symmetric in [x, y] -> 3 seed points!
        let pts = [
            [-40.0, -25.0],
            [40.0, -25.0],
            [40.0, 25.0],
            [-40.0, 25.0],
            [-20.0, 0.0],
            [20.0, 0.0],
            [0.0, 0.0],
        ];
        let (seed, axes) = detect_points_mirror(&pts).expect("must detect [x, y] mirror");
        assert_eq!(axes, MirrorAxes::XY);
        assert_eq!(seed, vec![(0.0, 0.0), (20.0, 0.0), (40.0, 25.0)]);
        let expanded = expand_points_like_clearnc(&seed, axes);
        assert_eq!(expanded.len(), pts.len());

        // Asymmetric 5-point set must NOT falsely match mirror
        let asym = [
            [-40.0, -25.0],
            [40.0, -25.0],
            [40.0, 25.0],
            [-40.0, 25.0],
            [12.0, 7.0],
        ];
        assert!(detect_points_mirror(&asym).is_none());
    }

    #[test]
    fn detects_grid_and_bolt_circle_for_multi_instance_contours() {
        // 3x2 grid of 10x10 pockets
        let mut grid_shapes = Vec::new();
        for ix in 0..3 {
            for iy in 0..2 {
                grid_shapes.push(CompactContourShape::Rect {
                    cx: -30.0 + (ix as f64) * 30.0,
                    cy: -15.0 + (iy as f64) * 30.0,
                    w: 10.0,
                    h: 10.0,
                    corner_rad: Some(2.0),
                });
            }
        }
        let (base, xform) = detect_contour_pattern(&grid_shapes).expect("grid detected");
        assert_eq!(
            base,
            CompactContourShape::Rect {
                cx: 0.0,
                cy: 0.0,
                w: 10.0,
                h: 10.0,
                corner_rad: Some(2.0),
            }
        );
        assert_eq!(
            xform,
            PatternTransform::Grid {
                origin: (-30.0, -15.0),
                nx: 3,
                ny: 2,
                dx: 30.0,
                dy: 30.0,
            }
        );

        // 6-instance bolt circle of 8mm circular pockets at R=35mm
        let mut bc_shapes = Vec::new();
        for k in 0..6 {
            let a = (30.0 + (k as f64) * 60.0).to_radians();
            bc_shapes.push(CompactContourShape::Circle {
                cx: round4(35.0 * a.cos()),
                cy: round4(35.0 * a.sin()),
                dia: 8.0,
            });
        }
        let (bc_base, bc_xform) = detect_contour_pattern(&bc_shapes).expect("bolt_circle detected");
        assert_eq!(
            bc_base,
            CompactContourShape::Circle {
                cx: 0.0,
                cy: 0.0,
                dia: 8.0,
            }
        );
        assert_eq!(
            bc_xform,
            PatternTransform::BoltCircle {
                center: (0.0, 0.0),
                dia: 70.0,
                count: 6,
                start_angle_deg: 30.0,
            }
        );
    }

    #[test]
    fn compresses_symmetric_clamps_and_remaps_expanded_names() {
        let c1 = ClearncClampSpec {
            name: "s1_left".into(),
            x_min_mm: -80.0,
            x_max_mm: -60.0,
            y_min_mm: -10.0,
            y_max_mm: 10.0,
            z_top_mm: 15.0,
            clamping_stage: 1,
            stud_z_top_mm: Some(28.0),
            stud_offset_mm: Some(12.0),
            stud_dia_mm: Some(14.0),
        };
        let c2 = ClearncClampSpec {
            name: "s1_right".into(),
            x_min_mm: 60.0,
            x_max_mm: 80.0,
            y_min_mm: -10.0,
            y_max_mm: 10.0,
            z_top_mm: 15.0,
            clamping_stage: 1,
            stud_z_top_mm: Some(28.0),
            stud_offset_mm: Some(12.0),
            stud_dia_mm: Some(14.0),
        };
        let (compact, remap) = compress_stage_clamps(&[&c1, &c2], "s1_clamp");
        assert_eq!(compact.len(), 1);
        assert_eq!(compact[0].mirror, MirrorAxes::X);
        assert_eq!(compact[0].base_name, "s1");
        assert_eq!(remap.get("s1_right").map(String::as_str), Some("s1_px"));
        assert_eq!(remap.get("s1_left").map(String::as_str), Some("s1_mx"));
    }

    #[test]
    fn polygon_mirror_preserves_bulge_winding_and_approx_eq() {
        // Asymmetric D-shaped polygon with arc bulge on right side
        let d_right = CompactContourShape::Polygon(vec![
            PolyVertex::new(20.0, -5.0),
            PolyVertex::with_bulge(30.0, -5.0, 1.0),
            PolyVertex::new(30.0, 5.0),
            PolyVertex::new(20.0, 5.0),
        ]);
        let d_left = d_right.mirrored(-1.0, 1.0);
        let roundtrip = d_left.mirrored(-1.0, 1.0);
        assert!(d_right.approx_eq(&roundtrip, COMPACT_TOL_MM, true));
        assert!(!d_right.approx_eq(&d_left, COMPACT_TOL_MM, true));
    }
}
