//! Projection bounds of complete trimmed boundaries, including curved extrema (no OCC box).

use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_py::IndexMap;

use crate::mesh2d::part_mesh;
use crate::models::{EdgeFeature, FaceFeature, OpaqueShape, StepGeometry};
use crate::profile_geometry::{dot, edges_by_index, face_points, interval, points, unit};

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ConicData {
    pub curve_origin: Option<(f64, f64, f64)>,
    pub curve_x_direction: Option<(f64, f64, f64)>,
    pub curve_y_direction: Option<(f64, f64, f64)>,
    pub parameter_range: Option<(f64, f64)>,
    pub radius: Option<f64>,
    pub minor_radius: Option<f64>,
}

const _INTERVALS_CACHE_KEY: &str = "_boundary_intervals_cache";

struct BoundaryIntervalCache {
    shape: Option<OpaqueShape>,
    intervals: Mutex<IndexMap<(Option<i64>, [u64; 3]), (f64, f64)>>,
}

fn axis_bits(axis: (f64, f64, f64)) -> [u64; 3] {
    let norm_zero = |v: f64| {
        if v == 0.0 {
            0.0_f64.to_bits()
        } else {
            v.to_bits()
        }
    };
    [norm_zero(axis.0), norm_zero(axis.1), norm_zero(axis.2)]
}

// py: classifier/boundary_extent.py::_mesh_interval @ 0ee08fcf2201
pub fn _mesh_interval(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
    face_id: Option<i64>,
) -> Option<(f64, f64)> {
    geometry.shape_ref()?;
    let mesh = part_mesh(geometry, false)?;
    let owned_nodes;
    let nodes: &[[f64; 3]] = if let Some(fid) = face_id {
        owned_nodes = mesh.face_nodes(fid)?;
        &owned_nodes
    } else {
        &mesh.vertices
    };
    if nodes.is_empty() {
        return None;
    }
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for node in nodes {
        let val = node[0] * axis.0 + node[1] * axis.1 + node[2] * axis.2;
        if val < lo {
            lo = val;
        }
        if val > hi {
            hi = val;
        }
    }
    Some((lo, hi))
}

// py: classifier/boundary_extent.py::conic_data @ 8f9655c6d93c
pub fn conic_data(curve: &BRepAdaptor_Curve, kind: &str) -> ConicData {
    if kind != "circle" && kind != "ellipse" {
        return ConicData::default();
    }
    if kind == "circle" {
        let Ok(primitive) = curve.Circle() else {
            return ConicData::default();
        };
        let position = primitive.Position();
        let loc = position.Location();
        let xdir = position.XDirection();
        let ydir = position.YDirection();
        let r = primitive.Radius();
        ConicData {
            curve_origin: Some((loc.X(), loc.Y(), loc.Z())),
            curve_x_direction: Some((xdir.X(), xdir.Y(), xdir.Z())),
            curve_y_direction: Some((ydir.X(), ydir.Y(), ydir.Z())),
            parameter_range: Some((curve.FirstParameter(), curve.LastParameter())),
            radius: Some(r),
            minor_radius: Some(r),
        }
    } else {
        let Ok(primitive) = curve.Ellipse() else {
            return ConicData::default();
        };
        let position = primitive.Position();
        let loc = position.Location();
        let xdir = position.XDirection();
        let ydir = position.YDirection();
        ConicData {
            curve_origin: Some((loc.X(), loc.Y(), loc.Z())),
            curve_x_direction: Some((xdir.X(), xdir.Y(), xdir.Z())),
            curve_y_direction: Some((ydir.X(), ydir.Y(), ydir.Z())),
            parameter_range: _ellipse_angles(
                curve,
                (loc.X(), loc.Y(), loc.Z()),
                (xdir.X(), xdir.Y(), xdir.Z()),
                (ydir.X(), ydir.Y(), ydir.Z()),
                primitive.MajorRadius(),
                primitive.MinorRadius(),
            )
            .or(Some((curve.FirstParameter(), curve.LastParameter()))),
            radius: Some(primitive.MajorRadius()),
            minor_radius: Some(primitive.MinorRadius()),
        }
    }
}

/// The angles of the two ends of an elliptical edge (no Python counterpart).
///
/// SolidCore gives the range of an ellipse in its own curve parameter (a half turn is 2), not as an
/// angle. Read as an angle, the arc lies on another part of the ellipse: a hole through a chamfer
/// then reached above the top of the part. The angles come from points of the edge. `None` when the
/// points do not lie on the ellipse.
fn _ellipse_angles(
    curve: &BRepAdaptor_Curve,
    origin: (f64, f64, f64),
    x_axis: (f64, f64, f64),
    y_axis: (f64, f64, f64),
    major: f64,
    minor: f64,
) -> Option<(f64, f64)> {
    const STEPS: usize = 16;
    if major <= 0.0 || minor <= 0.0 {
        return None;
    }
    let (first, last) = (curve.FirstParameter(), curve.LastParameter());
    let mut start = 0.0;
    let mut angle = 0.0;
    for step in 0..=STEPS {
        let point = curve
            .Value(first + (last - first) * (step as f64) / (STEPS as f64))
            .ok()?;
        let offset = (
            point.X() - origin.0,
            point.Y() - origin.1,
            point.Z() - origin.2,
        );
        let (x, y) = (dot(offset, x_axis) / major, dot(offset, y_axis) / minor);
        if (x * x + y * y - 1.0).abs() > 1e-4 {
            return None;
        }
        let raw = y.atan2(x);
        if step == 0 {
            start = raw;
            angle = raw;
        } else {
            // The same turn as the point before: each step is far less than half a turn.
            angle += (raw - angle + PI).rem_euclid(2.0 * PI) - PI;
        }
    }
    Some((start, angle))
}

// py: classifier/boundary_extent.py::_conic_interval @ 9e277ac5e4ba
pub fn _conic_interval(edge: &EdgeFeature, axis: (f64, f64, f64)) -> Option<(f64, f64)> {
    if edge.curve_type != "circle" && edge.curve_type != "ellipse" {
        return None;
    }
    let curve_origin = edge.curve_origin?;
    let curve_x_direction = edge.curve_x_direction?;
    let curve_y_direction = edge.curve_y_direction?;
    let parameter_range = edge.parameter_range?;
    let radius = edge.radius?;
    let (lo, hi) = if parameter_range.0 <= parameter_range.1 {
        (parameter_range.0, parameter_range.1)
    } else {
        (parameter_range.1, parameter_range.0)
    };
    let center = dot(curve_origin, axis);
    let a = radius * dot(curve_x_direction, axis);
    let minor = edge.minor_radius.filter(|&v| v != 0.0).unwrap_or(radius);
    let b = minor * dot(curve_y_direction, axis);
    let mut parameters = vec![lo, hi];
    let phase = b.atan2(a);
    let two_pi = 2.0 * PI;
    for base in [phase, phase + PI] {
        let first = ((lo - base) / two_pi - 1e-12).ceil() as i64;
        let last = ((hi - base) / two_pi + 1e-12).floor() as i64;
        for k in first..=last {
            parameters.push(base + (k as f64) * two_pi);
        }
    }
    let mut vmin = f64::INFINITY;
    let mut vmax = f64::NEG_INFINITY;
    for u in parameters {
        let val = center + a * u.cos() + b * u.sin();
        if val < vmin {
            vmin = val;
        }
        if val > vmax {
            vmax = val;
        }
    }
    Some((vmin, vmax))
}

// py: classifier/boundary_extent.py::boundary_interval @ c53f871ac58b
pub fn boundary_interval(
    geometry: &StepGeometry,
    axis: (f64, f64, f64),
    face: Option<&FaceFeature>,
) -> Option<(f64, f64)> {
    let axis = unit(axis)?;
    let face_id = face.map(|f| f.index);
    let key = (face_id, axis_bits(axis));

    let cache = match geometry.cache_get::<BoundaryIntervalCache>(_INTERVALS_CACHE_KEY) {
        Some(c) if geometry.shape_ptr_eq(c.shape.as_ref()) => c,
        _ => {
            let fresh = Arc::new(BoundaryIntervalCache {
                shape: geometry.shape.clone(),
                intervals: Mutex::new(IndexMap::new()),
            });
            geometry.cache_set(_INTERVALS_CACHE_KEY, Arc::clone(&fresh));
            fresh
        }
    };

    if let Ok(guard) = cache.intervals.lock() {
        if let Some(&cached) = guard.get(&key) {
            return Some(cached);
        }
    }

    let mut spans: Vec<(f64, f64)> = Vec::new();
    let measured = _mesh_interval(geometry, axis, face_id);
    if let Some(m) = measured {
        spans.push(m);
    }
    let vertices = if let Some(f) = face {
        face_points(geometry, f)
    } else {
        points(geometry)
    };
    if let Some(span) = interval(&vertices, axis) {
        spans.push(span);
    }
    if let Some(f) = face {
        let edges = edges_by_index(geometry);
        if let Some(edge_ids) = geometry.face_edges.get(&f.index) {
            for edge_id in edge_ids {
                if let Some(edge) = edges.get(edge_id) {
                    if let Some(span) = _conic_interval(edge, axis) {
                        spans.push(span);
                    }
                }
            }
        }
    } else {
        for edge in &geometry.edge_features {
            if let Some(span) = _conic_interval(edge, axis) {
                spans.push(span);
            }
        }
    }
    let result = if spans.is_empty() {
        None
    } else {
        let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
        let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
        Some((lo, hi))
    };
    if let (Some(res), Some(_)) = (result, measured) {
        if let Ok(mut guard) = cache.intervals.lock() {
            guard.insert(key, res);
        }
    }
    result
}
