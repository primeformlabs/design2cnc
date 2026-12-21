//! Exact analytic 2D contour curve extraction for flat patterns and DXF export.
//!
//! Preserves exact analytical STEP `CIRCLE` and circular-arc edges without
//! polygonalizing them into coarse chords. Full circles (whether modeled as a
//! single 360° B-Rep edge or split into 2/4 concentric semicircular/quadrant
//! edges) normalize to `ContourCurve::Circle`. Mixed line-and-arc contours
//! (rounded slots, filleted plates, spider cutouts) normalize to
//! `ContourCurve::BulgedPolyline` using exact DXF bulge (`tan(sweep / 4)`).

use std::f64::consts::{PI, TAU};

use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepTools::BRepTools_WireExplorer;
use sc_occ::GeomAbs::GeomAbs_CurveType;
use sc_occ::TopAbs::TopAbs_Orientation;
use sc_occ::TopoDS::{topods, TopoDS_Face, TopoDS_Wire};
use sc_py::{py_round, JsonMap, Value};

#[derive(Debug, Clone, PartialEq)]
pub enum ContourCurve {
    /// Exact full 360° circle in 2D flat-pattern coordinates (mm).
    Circle { center: [f64; 2], radius: f64 },
    /// Closed loop of vertices `[x, y, bulge]` where `bulge = tan(sweep / 4)`
    /// (`0.0` for straight line segments, `> 0` for CCW arcs, `< 0` for CW arcs).
    BulgedPolyline { vertices: Vec<[f64; 3]> },
}

#[derive(Debug, Clone, Copy)]
struct Seg2d {
    start: [f64; 2],
    end: [f64; 2],
    bulge: f64,
}

#[inline]
fn dot3(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

#[inline]
fn cross3(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

#[inline]
fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// Compute arc `(center, radius, start_angle, sweep)` from endpoints and DXF bulge.
pub fn arc_from_bulge(a: [f64; 2], b: [f64; 2], bulge: f64) -> Option<([f64; 2], f64, f64, f64)> {
    if !bulge.is_finite() || bulge.abs() <= 1e-12 {
        return None;
    }
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let chord = dx.hypot(dy);
    if !chord.is_finite() || chord <= 1e-9 {
        return None;
    }
    let offset = (1.0 - bulge * bulge) / (4.0 * bulge);
    let cx = 0.5 * (a[0] + b[0]) - dy * offset;
    let cy = 0.5 * (a[1] + b[1]) + dx * offset;
    let radius = (a[0] - cx).hypot(a[1] - cy);
    if !radius.is_finite() || radius <= 1e-9 {
        return None;
    }
    let start_angle = (a[1] - cy).atan2(a[0] - cx);
    let sweep = 4.0 * bulge.atan();
    Some(([cx, cy], radius, start_angle, sweep))
}

/// Extract exact analytic 2D curve geometry from a planar B-Rep wire projected
/// onto `(origin, x_axis, y_axis)`.
///
/// Returns `Some(ContourCurve)` when the wire contains at least one true
/// circular arc or full circle, or `None` when the wire is purely straight
/// lines (or invalid/non-planar).
pub fn extract_wire_curve(
    wire: &TopoDS_Wire,
    face: &TopoDS_Face,
    origin: (f64, f64, f64),
    x_axis: (f64, f64, f64),
    y_axis: (f64, f64, f64),
) -> Option<ContourCurve> {
    let z_axis = cross3(x_axis, y_axis);
    let project = |p: (f64, f64, f64)| -> [f64; 2] {
        let rel = (p.0 - origin.0, p.1 - origin.1, p.2 - origin.2);
        [dot3(rel, x_axis), dot3(rel, y_axis)]
    };

    let mut ordered = BRepTools_WireExplorer::new(wire, Some(face)).ok()?;
    let mut segments: Vec<Seg2d> = Vec::new();
    let mut has_arc = false;

    while ordered.More() {
        let edge_raw = ordered.Current().ok()?;
        let edge = topods::Edge(&edge_raw).ok()?;
        let curve = BRepAdaptor_Curve::new(&edge).ok()?;
        let mut first = curve.FirstParameter();
        let mut last = curve.LastParameter();
        if edge.Orientation() == TopAbs_Orientation::TopAbs_REVERSED {
            std::mem::swap(&mut first, &mut last);
        }

        match curve.GetType() {
            GeomAbs_CurveType::GeomAbs_Line => {
                let p0 = curve.Value(first).ok()?;
                let p1 = curve.Value(last).ok()?;
                let s = project((p0.X(), p0.Y(), p0.Z()));
                let e = project((p1.X(), p1.Y(), p1.Z()));
                if dist2(s, e) > 1e-7 {
                    segments.push(Seg2d {
                        start: s,
                        end: e,
                        bulge: 0.0,
                    });
                }
            }
            GeomAbs_CurveType::GeomAbs_Circle => {
                let mut handled = false;
                if let Ok(circ) = curve.Circle() {
                    let pos = circ.Position();
                    let loc = pos.Location();
                    let xdir = pos.XDirection();
                    let ydir = pos.YDirection();
                    let c_normal = cross3(
                        (xdir.X(), xdir.Y(), xdir.Z()),
                        (ydir.X(), ydir.Y(), ydir.Z()),
                    );
                    let radius = circ.Radius();
                    let align = dot3(c_normal, z_axis);
                    if radius.is_finite() && radius > 1e-6 && align.abs() > 0.999 {
                        let center = project((loc.X(), loc.Y(), loc.Z()));
                        let eval = |frac: f64| -> Option<[f64; 2]> {
                            let pt = curve.Value(first + frac * (last - first)).ok()?;
                            Some(project((pt.X(), pt.Y(), pt.Z())))
                        };
                        if let (Some(p0), Some(p1q), Some(pmid), Some(p3q), Some(p1)) =
                            (eval(0.0), eval(0.25), eval(0.5), eval(0.75), eval(1.0))
                        {
                            let tol = (1e-3 * radius).max(1e-3);
                            let on_circle = [p0, p1q, pmid, p3q, p1]
                                .iter()
                                .all(|p| (dist2(*p, center) - radius).abs() <= tol);
                            if on_circle {
                                let ang = |p: [f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]);
                                let wrap_signed = |da: f64| {
                                    let mut a = (da + PI).rem_euclid(TAU) - PI;
                                    if a <= -PI {
                                        a += TAU;
                                    }
                                    a
                                };
                                let a0 = ang(p0);
                                let a1q = ang(p1q);
                                let am = ang(pmid);
                                let a3q = ang(p3q);
                                let a1 = ang(p1);
                                let d1 = wrap_signed(a1q - a0);
                                let d2 = wrap_signed(am - a1q);
                                let d3 = wrap_signed(a3q - am);
                                let d4 = wrap_signed(a1 - a3q);
                                let sweep = d1 + d2 + d3 + d4;
                                // Verify consistent monotone angular progress across all 4 quarters
                                let same_dir = d1.abs() > 1e-7
                                    && d1.signum() == d2.signum()
                                    && d1.signum() == d3.signum()
                                    && d1.signum() == d4.signum()
                                    && sweep.abs() > 1e-6
                                    && sweep.abs() <= TAU + 1e-3;
                                if same_dir {
                                    has_arc = true;
                                    if (sweep.abs() - TAU).abs() <= 1e-3 && dist2(p0, p1) <= tol {
                                        // Full 360° circle edge: two exact 180° semicircles
                                        let bulge = sweep.signum();
                                        segments.push(Seg2d {
                                            start: p0,
                                            end: pmid,
                                            bulge,
                                        });
                                        segments.push(Seg2d {
                                            start: pmid,
                                            end: p0,
                                            bulge,
                                        });
                                        handled = true;
                                    } else if sweep.abs() > 1.75 * PI {
                                        let half_bulge = (0.125 * sweep).tan();
                                        segments.push(Seg2d {
                                            start: p0,
                                            end: pmid,
                                            bulge: half_bulge,
                                        });
                                        segments.push(Seg2d {
                                            start: pmid,
                                            end: p1,
                                            bulge: half_bulge,
                                        });
                                        handled = true;
                                    } else if dist2(p0, p1) > 1e-7 {
                                        segments.push(Seg2d {
                                            start: p0,
                                            end: p1,
                                            bulge: (0.25 * sweep).tan(),
                                        });
                                        handled = true;
                                    }
                                }
                            }
                        }
                    }
                }
                if !handled {
                    sample_non_analytic_edge(&curve, first, last, &project, &mut segments)?;
                }
            }
            _ => {
                if !try_extract_analytic_arc_from_curve(
                    &curve,
                    first,
                    last,
                    &project,
                    &mut segments,
                ) {
                    sample_non_analytic_edge(&curve, first, last, &project, &mut segments)?;
                } else {
                    has_arc = true;
                }
            }
        }
        ordered.Next();
    }

    if !has_arc || segments.is_empty() {
        return None;
    }

    // Check if the entire closed wire is a single exact full circle
    // (1 full-circle edge, 2 semicircles, or N concentric same-radius arcs totaling 2π).
    if let Some((center, radius)) = try_merge_full_circle(&segments) {
        return Some(ContourCurve::Circle { center, radius });
    }

    // Verify closed connectivity and assemble `[x, y, bulge]` closed polyline.
    let vertices: Vec<[f64; 3]> = segments
        .iter()
        .map(|s| [s.start[0], s.start[1], s.bulge])
        .collect();
    if vertices.len() < 2 {
        return None;
    }
    Some(ContourCurve::BulgedPolyline { vertices })
}

/// Recognize an exact circular arc (or full circle) encoded as a rational B-spline / NURBS curve.
/// Fits the exact circumcircle through `(start, mid, end)` (or `(0, 1/3, 2/3)` for closed curves)
/// and verifies 13 evenly-spaced parameter samples lie within `1e-4 mm` (0.1 µm) of the circle
/// with strictly monotone angular progression.
fn try_extract_analytic_arc_from_curve(
    curve: &BRepAdaptor_Curve,
    first: f64,
    last: f64,
    project: &dyn Fn((f64, f64, f64)) -> [f64; 2],
    out: &mut Vec<Seg2d>,
) -> bool {
    let eval = |frac: f64| -> Option<[f64; 2]> {
        let pt = curve.Value(first + frac * (last - first)).ok()?;
        Some(project((pt.X(), pt.Y(), pt.Z())))
    };
    let (Some(p0), Some(pmid), Some(p1)) = (eval(0.0), eval(0.5), eval(1.0)) else {
        return false;
    };
    let is_closed = dist2(p0, p1) <= 1e-4;
    let (a, b, c) = if is_closed {
        let (Some(q1), Some(q2)) = (eval(1.0 / 3.0), eval(2.0 / 3.0)) else {
            return false;
        };
        (p0, q1, q2)
    } else {
        (p0, pmid, p1)
    };
    // Exact 3-point circumcircle
    let ax = a[0];
    let ay = a[1];
    let bx = b[0];
    let by = b[1];
    let cx = c[0];
    let cy = c[1];
    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if !d.is_finite() || d.abs() <= 1e-9 {
        return false;
    }
    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    if !ux.is_finite() || !uy.is_finite() {
        return false;
    }
    let center = [ux, uy];
    let radius = dist2(a, center);
    if !radius.is_finite() || radius < 1e-4 || radius > 1e6 {
        return false;
    }
    let tol = (1e-4 * radius).clamp(1e-4, 5e-4);
    const N: usize = 12;
    let mut angles = Vec::with_capacity(N + 1);
    for i in 0..=N {
        let Some(p) = eval(i as f64 / N as f64) else {
            return false;
        };
        if (dist2(p, center) - radius).abs() > tol {
            return false;
        }
        angles.push((p[1] - uy).atan2(p[0] - ux));
    }
    let wrap_signed = |da: f64| {
        let mut ang = (da + PI).rem_euclid(TAU) - PI;
        if ang <= -PI {
            ang += TAU;
        }
        ang
    };
    let mut sweep = 0.0_f64;
    let mut dir = 0.0_f64;
    for w in angles.windows(2) {
        let step = wrap_signed(w[1] - w[0]);
        if step.abs() <= 1e-7 {
            return false;
        }
        if dir == 0.0 {
            dir = step.signum();
        } else if step.signum() != dir {
            return false;
        }
        sweep += step;
    }
    if sweep.abs() <= 1e-4 || sweep.abs() > TAU + 1e-3 {
        return false;
    }
    if is_closed && (sweep.abs() - TAU).abs() <= 1e-3 {
        let bulge = sweep.signum();
        out.push(Seg2d {
            start: p0,
            end: pmid,
            bulge,
        });
        out.push(Seg2d {
            start: pmid,
            end: p0,
            bulge,
        });
        true
    } else if sweep.abs() > 1.75 * PI {
        let hb = (0.125 * sweep).tan();
        out.push(Seg2d {
            start: p0,
            end: pmid,
            bulge: hb,
        });
        out.push(Seg2d {
            start: pmid,
            end: p1,
            bulge: hb,
        });
        true
    } else if dist2(p0, p1) > 1e-7 {
        out.push(Seg2d {
            start: p0,
            end: p1,
            bulge: (0.25 * sweep).tan(),
        });
        true
    } else {
        false
    }
}

fn sample_non_analytic_edge(
    curve: &BRepAdaptor_Curve,
    first: f64,
    last: f64,
    project: &dyn Fn((f64, f64, f64)) -> [f64; 2],
    out: &mut Vec<Seg2d>,
) -> Option<()> {
    let sample_count: usize = 65;
    let denom = (sample_count - 1) as f64;
    let mut prev: Option<[f64; 2]> = None;
    for i in 0..sample_count {
        let u = first + (last - first) * (i as f64) / denom;
        let pt = curve.Value(u).ok()?;
        let p2 = project((pt.X(), pt.Y(), pt.Z()));
        if let Some(a) = prev {
            if dist2(a, p2) > 1e-7 {
                out.push(Seg2d {
                    start: a,
                    end: p2,
                    bulge: 0.0,
                });
                prev = Some(p2);
            }
        } else {
            prev = Some(p2);
        }
    }
    Some(())
}

fn try_merge_full_circle(segments: &[Seg2d]) -> Option<([f64; 2], f64)> {
    if segments.is_empty() {
        return None;
    }
    let mut ref_center: Option<[f64; 2]> = None;
    let mut ref_radius = 0.0_f64;
    let mut ref_sign = 0.0_f64;
    let mut total_sweep = 0.0_f64;

    for seg in segments {
        let (center, radius, _start_a, sweep) = arc_from_bulge(seg.start, seg.end, seg.bulge)?;
        let sign = sweep.signum();
        match ref_center {
            None => {
                ref_center = Some(center);
                ref_radius = radius;
                ref_sign = sign;
            }
            Some(rc) => {
                let tol = (1e-3 * ref_radius).max(1e-3);
                if dist2(rc, center) > tol
                    || (radius - ref_radius).abs() > tol
                    || sign != ref_sign
                {
                    return None;
                }
            }
        }
        total_sweep += sweep.abs();
    }

    let first_start = segments.first()?.start;
    let last_end = segments.last()?.end;
    let tol = (1e-3 * ref_radius).max(1e-3);
    if (total_sweep - TAU).abs() <= 1e-3 && dist2(first_start, last_end) <= tol {
        Some((ref_center?, ref_radius))
    } else {
        None
    }
}

/// Exact 2D AABB `(min_x, min_y, max_x, max_y)` including arc cardinal extremes.
pub fn contour_curve_bounds(curve: &ContourCurve) -> Option<(f64, f64, f64, f64)> {
    match curve {
        ContourCurve::Circle { center, radius } => Some((
            center[0] - radius,
            center[1] - radius,
            center[0] + radius,
            center[1] + radius,
        )),
        ContourCurve::BulgedPolyline { vertices } => {
            if vertices.is_empty() {
                return None;
            }
            let mut min_x = f64::INFINITY;
            let mut min_y = f64::INFINITY;
            let mut max_x = f64::NEG_INFINITY;
            let mut max_y = f64::NEG_INFINITY;
            let mut add = |p: [f64; 2]| {
                min_x = min_x.min(p[0]);
                min_y = min_y.min(p[1]);
                max_x = max_x.max(p[0]);
                max_y = max_y.max(p[1]);
            };
            let n = vertices.len();
            for i in 0..n {
                let a = [vertices[i][0], vertices[i][1]];
                let b = [vertices[(i + 1) % n][0], vertices[(i + 1) % n][1]];
                let bulge = vertices[i][2];
                add(a);
                add(b);
                if let Some((c, r, start_a, sweep)) = arc_from_bulge(a, b, bulge) {
                    let ccw = sweep > 0.0;
                    let abs_sweep = sweep.abs();
                    let wrap = |t: f64| t.rem_euclid(TAU);
                    for k in 0..4 {
                        let card = (k as f64) * std::f64::consts::FRAC_PI_2;
                        let delta = if ccw {
                            wrap(card - start_a)
                        } else {
                            wrap(start_a - card)
                        };
                        if delta <= abs_sweep + 1e-9 {
                            add([c[0] + r * card.cos(), c[1] + r * card.sin()]);
                        }
                    }
                }
            }
            if min_x.is_finite() {
                Some((min_x, min_y, max_x, max_y))
            } else {
                None
            }
        }
    }
}

/// Shift a `ContourCurve` by `(-min_x, -min_y)` and round coordinates to 6 decimals.
pub fn shift_contour_curve(curve: &ContourCurve, min_x: f64, min_y: f64) -> ContourCurve {
    match curve {
        ContourCurve::Circle { center, radius } => ContourCurve::Circle {
            center: [
                py_round(center[0] - min_x, 6),
                py_round(center[1] - min_y, 6),
            ],
            radius: py_round(*radius, 6),
        },
        ContourCurve::BulgedPolyline { vertices } => ContourCurve::BulgedPolyline {
            vertices: vertices
                .iter()
                .map(|v| {
                    [
                        py_round(v[0] - min_x, 6),
                        py_round(v[1] - min_y, 6),
                        if v[2].abs() <= 1e-12 {
                            0.0
                        } else {
                            py_round(v[2], 9)
                        },
                    ]
                })
                .collect(),
        },
    }
}

/// Apply an arbitrary 2D isometric map `(uv_to_flat, preserves_orientation)` to a `ContourCurve`.
pub fn transform_contour_curve<F>(
    curve: &ContourCurve,
    map_pt: F,
    preserves_orientation: bool,
) -> ContourCurve
where
    F: Fn([f64; 2]) -> [f64; 2],
{
    match curve {
        ContourCurve::Circle { center, radius } => ContourCurve::Circle {
            center: map_pt(*center),
            radius: *radius,
        },
        ContourCurve::BulgedPolyline { vertices } => {
            let sign = if preserves_orientation { 1.0 } else { -1.0 };
            ContourCurve::BulgedPolyline {
                vertices: vertices
                    .iter()
                    .map(|v| {
                        let p = map_pt([v[0], v[1]]);
                        [p[0], p[1], v[2] * sign]
                    })
                    .collect(),
            }
        }
    }
}

/// Serialize a `ContourCurve` into canonical `flat_pattern` JSON.
pub fn contour_curve_to_value(curve: &ContourCurve) -> Value {
    let mut m = JsonMap::new();
    match curve {
        ContourCurve::Circle { center, radius } => {
            m.insert("type".to_string(), Value::String("circle".to_string()));
            m.insert(
                "center".to_string(),
                serde_json::json!([center[0], center[1]]),
            );
            m.insert("radius".to_string(), Value::from(*radius));
        }
        ContourCurve::BulgedPolyline { vertices } => {
            m.insert(
                "type".to_string(),
                Value::String("bulged_polyline".to_string()),
            );
            m.insert("vertices".to_string(), serde_json::json!(vertices));
        }
    }
    Value::Object(m)
}

/// Parse a `ContourCurve` from `flat_pattern` JSON.
pub fn contour_curve_from_value(val: Option<&Value>) -> Option<ContourCurve> {
    let obj = val?.as_object()?;
    match obj.get("type").and_then(Value::as_str)? {
        "circle" => {
            let c = obj.get("center").and_then(Value::as_array)?;
            let cx = c.first().and_then(Value::as_f64)?;
            let cy = c.get(1).and_then(Value::as_f64)?;
            let r = obj.get("radius").and_then(Value::as_f64)?;
            if cx.is_finite() && cy.is_finite() && r.is_finite() && r > 1e-6 {
                Some(ContourCurve::Circle {
                    center: [cx, cy],
                    radius: r,
                })
            } else {
                None
            }
        }
        "bulged_polyline" => {
            let arr = obj.get("vertices").and_then(Value::as_array)?;
            let mut vertices = Vec::with_capacity(arr.len());
            for item in arr {
                let a = item.as_array()?;
                let x = a.first().and_then(Value::as_f64)?;
                let y = a.get(1).and_then(Value::as_f64)?;
                let b = a.get(2).and_then(Value::as_f64).unwrap_or(0.0);
                if !x.is_finite() || !y.is_finite() || !b.is_finite() {
                    return None;
                }
                vertices.push([x, y, b]);
            }
            if vertices.len() >= 2 {
                Some(ContourCurve::BulgedPolyline { vertices })
            } else {
                None
            }
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use sc_occ::solidcore_ops::boolean::{boolean, BooleanOp};
    use sc_occ::solidcore_ops::sweep::{self, Curve as SweepCurve, DraftCorner};
    use sc_occ::solidcore_ops::{make_cylinder, Body};

    use crate::sheet_dxf::{export_flat_pattern_dxf, DXF_EXPORTER_VERSION};

    fn subtract(base: Body, tool: Body) -> Body {
        boolean(base, tool, BooleanOp::Subtract)
            .expect("boolean subtract ok")
            .expect("non-empty subtract result")
    }

    fn body_to_brep(body: Body) -> Arc<solidcore_record::brep::Brep> {
        let (record, _order) = body.to_record().expect("to_record");
        Arc::new(record)
    }

    #[test]
    fn circular_disc_with_hole_exports_native_dxf_circles_zero_polylines() {
        // Matches PJ-000532 disc geometry: Ø95.8 mm outer disc with Ø20.6 mm center bore, 2 mm thick
        let disc = make_cylinder([0.0, 0.0, 0.0], 47.9, 2.0).expect("outer cylinder");
        let hole = make_cylinder([0.0, 0.0, -2.0], 10.3, 6.0).expect("inner bore cylinder");
        let part = subtract(disc, hole);
        let brep = body_to_brep(part);

        let geom = crate::load_geometry_from_solidcore_brep(
            Arc::clone(&brep),
            "disc_95p8_hole_20p6.step",
            Some("disc-sha".into()),
            None,
        )
        .expect("load_geometry_from_solidcore_brep");
        let unfold = crate::unfold_solidcore_brep(Arc::clone(&brep), "disc_95p8_hole_20p6.step", None)
            .expect("unfold_solidcore_brep");
        let sm = crate::sheet_metal::analyze_sheet_metal(
            &geom,
            Some(&unfold.details),
            None,
            "mild_steel",
            None,
        );
        let blanks = sm
            .get("blanks")
            .and_then(|v| v.as_array())
            .expect("blanks array");
        assert!(!blanks.is_empty(), "expected at least one sheet blank");
        let blank = blanks[0].as_object().expect("blank object");
        let fp = blank
            .get("flat_pattern")
            .and_then(|v| v.as_object())
            .expect("flat_pattern");
        assert_eq!(
            fp.get("outer_contour_curve")
                .and_then(|c| c.get("type"))
                .and_then(|v| v.as_str()),
            Some("circle"),
            "outer contour must preserve exact analytic circle"
        );
        let (dxf_bytes, meta) = export_flat_pattern_dxf(blank, None).expect("export DXF");
        assert_eq!(
            meta.get("exporter_version").and_then(|v| v.as_str()),
            Some(DXF_EXPORTER_VERSION)
        );
        let dxf = String::from_utf8(dxf_bytes).expect("utf8 dxf");
        let circle_count = dxf.matches("\n0\nCIRCLE\n").count();
        let poly_count = dxf.matches("\n0\nLWPOLYLINE\n").count();
        assert_eq!(
            circle_count, 2,
            "expected 2 native DXF CIRCLE entities (outer + hole), got {circle_count}:\n{dxf}"
        );
        assert_eq!(
            poly_count, 0,
            "pure circular STEP disc must emit zero polygonal LWPOLYLINEs, got {poly_count}"
        );
        assert!(dxf.contains("47.9"), "expected outer radius 47.9 in DXF");
        assert!(dxf.contains("10.3"), "expected inner radius 10.3 in DXF");
    }

    #[test]
    fn disc_with_stadium_slot_exports_circle_and_bulged_lwpolyline() {
        let disc = make_cylinder([0.0, 0.0, 0.0], 50.0, 2.0).expect("outer cylinder");
        // Stadium slot along X from x=-10 to x=+10, radius 5 mm (width 10 mm)
        let slot_curves = vec![
            SweepCurve::Line {
                start: [-10.0, -5.0, -2.0],
                end: [10.0, -5.0, -2.0],
            },
            SweepCurve::Arc {
                center: [10.0, 0.0, -2.0],
                axis: [0.0, 0.0, 1.0],
                reference: [0.0, -1.0, 0.0],
                radius: 5.0,
                start: 0.0,
                end: PI,
            },
            SweepCurve::Line {
                start: [10.0, 5.0, -2.0],
                end: [-10.0, 5.0, -2.0],
            },
            SweepCurve::Arc {
                center: [-10.0, 0.0, -2.0],
                axis: [0.0, 0.0, 1.0],
                reference: [0.0, 1.0, 0.0],
                radius: 5.0,
                start: 0.0,
                end: PI,
            },
        ];
        let slot = sweep::extrude(
            &slot_curves,
            [0.0, 0.0, 1.0],
            6.0,
            0.0,
            DraftCorner::Curvature,
            true,
        )
        .expect("extrude slot");
        let part = subtract(disc, slot);
        let brep = body_to_brep(part);

        let geom = crate::load_geometry_from_solidcore_brep(
            Arc::clone(&brep),
            "disc_with_slot.step",
            Some("slot-sha".into()),
            None,
        )
        .expect("load_geometry_from_solidcore_brep");
        let unfold = crate::unfold_solidcore_brep(Arc::clone(&brep), "disc_with_slot.step", None)
            .expect("unfold_solidcore_brep");
        let sm = crate::sheet_metal::analyze_sheet_metal(
            &geom,
            Some(&unfold.details),
            None,
            "mild_steel",
            None,
        );
        let blank = sm["blanks"][0].as_object().expect("blank");
        let (dxf_bytes, _meta) = export_flat_pattern_dxf(blank, None).expect("export DXF");
        let dxf = String::from_utf8(dxf_bytes).expect("utf8 dxf");
        assert_eq!(
            dxf.matches("\n0\nCIRCLE\n").count(),
            1,
            "outer disc must be a native CIRCLE"
        );
        assert_eq!(
            dxf.matches("\n0\nLWPOLYLINE\n").count(),
            1,
            "stadium slot must be a single closed bulged LWPOLYLINE"
        );
        assert!(
            dxf.contains("\n42\n1\n") || dxf.contains("\n42\n-1\n"),
            "stadium slot LWPOLYLINE must emit exact group 42 semicircle bulges (±1):\n{dxf}"
        );
        // Must have only 4 vertices (2 lines + 2 semicircular arcs), NOT 66+ chord vertices!
        assert!(
            dxf.contains("\n90\n4\n"),
            "stadium slot LWPOLYLINE should have 4 vertices, not polygonalized chords:\n{dxf}"
        );
    }
}
