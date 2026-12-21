//! The meridian section of a solid by 2D math on its faces (no Boolean).
//!
//! The section is the cut of the solid with one half plane H that holds the spindle axis:
//! H = {origin + z*axis + r*radial : r >= 0}. It is given in (Z, R).
//! Ported 1:1 from `lathe_cam/meridian_section.py`.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::hash::Hash;
use std::sync::{Arc, Mutex, OnceLock, Weak};

use d2cnc_classifier::mesh2d::part_mesh;
use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::{
    gp_Cone, gp_Cylinder, gp_Dir, gp_Dir2d, gp_Pln, gp_Pnt, gp_Pnt2d, gp_Sphere, gp_Torus,
};
use sc_occ::BRep::BRep_Tool;
use sc_occ::BRepAdaptor::BRepAdaptor_Surface;
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepTools::breptools;
use sc_occ::BRepTopAdaptor::BRepTopAdaptor_FClass2d;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::ElSLib::elslib;
use sc_occ::Geom2d::{Geom2d_Curve, Geom2d_Line, Geom2d_TrimmedCurve};
use sc_occ::Geom2dAPI::Geom2dAPI_InterCurveCurve;
use sc_occ::GeomAbs::{
    GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere, GeomAbs_Torus,
};
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_IN, TopAbs_ON};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Face, TopoDS_Shape};
use sc_py::{py_round0, IndexMap, JsonMap, ScError, ScResult, Value};

// Two piece ends nearer than this are one point (mm).
pub const JOIN_TOL_MM: f64 = 1e-6;
// A point this near to the axis is on the axis (mm).
pub const AXIS_TOL_MM: f64 = 1e-7;
// Directions this near to parallel are parallel (sine of the angle).
pub const PARALLEL_TOL: f64 = 1e-9;
// A surface axis this near to the spindle axis is on it (mm).
pub const COAXIAL_TOL_MM: f64 = 1e-6;
// Parameter steps for a point beside a (u, v) boundary, smallest first.
pub const UV_STEPS: [f64; 3] = [1e-6, 1e-5, 1e-4];
// The largest chord error of an ellipse polyline (mm).
pub const ELLIPSE_BOUND_MM: f64 = 1e-3;
// Samples along an ellipse before bisection of each in/out change.
pub const CURVE_SAMPLES: usize = 512;
// A point this near to a face surface lies on it (mm), as the face links of the register had it.
pub const ON_FACE_TOL_MM: f64 = 1e-3;

pub trait HasXyz {
    fn coord_xyz(&self) -> (f64, f64, f64);
}

impl HasXyz for gp_Pnt {
    fn coord_xyz(&self) -> (f64, f64, f64) {
        (self.X(), self.Y(), self.Z())
    }
}

impl HasXyz for gp_Dir {
    fn coord_xyz(&self) -> (f64, f64, f64) {
        (self.X(), self.Y(), self.Z())
    }
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

// py: lathe_cam/meridian_section.py::_dot @ 97c9c303188a
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: lathe_cam/meridian_section.py::_sub @ 46045f2c050e
pub fn _sub(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

// py: lathe_cam/meridian_section.py::_cross @ 31fbb969da64
pub fn _cross(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (
        a.1 * b.2 - a.2 * b.1,
        a.2 * b.0 - a.0 * b.2,
        a.0 * b.1 - a.1 * b.0,
    )
}

// py: lathe_cam/meridian_section.py::_xyz @ c575987d4234
pub fn _xyz<T: HasXyz>(p: &T) -> (f64, f64, f64) {
    p.coord_xyz()
}

/// One section curve of one face, in (Z, R), from `a` to `b`.
#[derive(Debug, Clone)]
pub struct Piece {
    pub kind: String, // line | arc | curve
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub face_ids: Vec<i64>,
    pub center: Option<(f64, f64)>,
    pub radius: Option<f64>,
    pub sweep: Option<f64>, // signed, from a to b, in the (Z, R) plane
    pub points: Option<Vec<(f64, f64)>>, // curve: the polyline from a to b
    pub bound: Option<f64>, // curve: the largest distance to the true section curve
    pub curve: Option<String>, // curve: 'ellipse' or 'mesh'
    pub exact_ends: bool,
    pub axis: bool,
}

impl Piece {
    pub fn line(a: (f64, f64), b: (f64, f64), face_ids: Vec<i64>, axis: bool) -> Self {
        Self {
            kind: "line".to_string(),
            a,
            b,
            face_ids,
            center: None,
            radius: None,
            sweep: None,
            points: None,
            bound: Some(0.0),
            curve: None,
            exact_ends: true,
            axis,
        }
    }

    pub fn arc(
        a: (f64, f64),
        b: (f64, f64),
        face_ids: Vec<i64>,
        center: (f64, f64),
        radius: f64,
        sweep: f64,
    ) -> Self {
        Self {
            kind: "arc".to_string(),
            a,
            b,
            face_ids,
            center: Some(center),
            radius: Some(radius),
            sweep: Some(sweep),
            points: None,
            bound: Some(0.0),
            curve: None,
            exact_ends: true,
            axis: false,
        }
    }

    // py: lathe_cam/meridian_section.py::Piece.reversed @ 9f018bc84874
    pub fn reversed(&self) -> Self {
        Self {
            kind: self.kind.clone(),
            a: self.b,
            b: self.a,
            face_ids: self.face_ids.clone(),
            center: self.center,
            radius: self.radius,
            sweep: self.sweep.map(|s| -s),
            points: self
                .points
                .as_ref()
                .map(|pts| pts.iter().copied().rev().collect()),
            bound: self.bound,
            curve: self.curve.clone(),
            exact_ends: self.exact_ends,
            axis: self.axis,
        }
    }
}

#[derive(Debug, Clone)]
pub struct FaceClass {
    pub index: i64,
    pub kind: String, // plane_across | cylinder | cone | torus | sphere | other
    pub coaxial: bool,
    pub surface: String,
}

#[derive(Debug, Clone, Default)]
pub struct Section {
    pub loops: Vec<Vec<Piece>>, // [[Piece, ...]] in walk order; an open chain ends on no piece
    pub open_chains: usize,
    pub faces: Vec<FaceClass>, // FaceClass per B-rep face
    pub mesh_bound_mm: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
pub struct _Frame {
    pub o: (f64, f64, f64),
    pub a: (f64, f64, f64),
    pub r: (f64, f64, f64),
    pub n: (f64, f64, f64),
}

impl _Frame {
    // py: lathe_cam/meridian_section.py::_Frame.__init__ @ c7327a49f307
    pub fn __init__(
        origin: (f64, f64, f64),
        axis: (f64, f64, f64),
        radial: (f64, f64, f64),
    ) -> Self {
        Self {
            o: origin,
            a: axis,
            r: radial,
            n: _cross(axis, radial),
        }
    }

    // py: lathe_cam/meridian_section.py::_Frame.zr @ 71049df5a63d
    pub fn zr(&self, p: (f64, f64, f64)) -> (f64, f64) {
        let v = _sub(p, self.o);
        (_dot(v, self.a), _dot(v, self.r))
    }

    // py: lathe_cam/meridian_section.py::_Frame.signed @ bdbc7a5701fa
    pub fn signed(&self, p: (f64, f64, f64)) -> (f64, f64, f64) {
        // (z, r, distance to the plane of H).
        let v = _sub(p, self.o);
        (_dot(v, self.a), _dot(v, self.r), _dot(v, self.n))
    }
}

// py: lathe_cam/meridian_section.py::_faces @ 4be4935688a6
pub fn _faces(shape: &TopoDS_Shape) -> ScResult<Vec<TopoDS_Face>> {
    let mut out = Vec::new();
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_FACE)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    while explorer.More() {
        let cur = explorer
            .Current()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let face = topods::Face(&cur).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        out.push(face);
        explorer.Next();
    }
    Ok(out)
}

/// The (u, v) domain of one face: boundary pcurves and a 2D point classifier.
pub struct _Domain {
    pub face: TopoDS_Face,
    pub bounds: (f64, f64, f64, f64),
    pub classifier: BRepTopAdaptor_FClass2d,
    pub curves: Vec<Geom2d_Curve>,
}

impl _Domain {
    // py: lathe_cam/meridian_section.py::_Domain.__init__ @ 018309f0a9b6
    pub fn __init__(face: &TopoDS_Face) -> ScResult<Self> {
        let bounds =
            breptools::UVBounds(face).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let classifier = BRepTopAdaptor_FClass2d::new(face, 1e-9)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut curves: Vec<Geom2d_Curve> = Vec::new();
        let mut explorer = TopExp_Explorer::new(face, TopAbs_EDGE)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        while explorer.More() {
            let cur = explorer
                .Current()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let edge =
                topods::Edge(&cur).map_err(|e| ScError::custom("OccError", e.to_string()))?;
            if let Ok((Some(curve), first, last)) = BRep_Tool::CurveOnSurface(&edge, face) {
                if last > first {
                    match Geom2d_TrimmedCurve::new(&curve, first, last) {
                        Ok(trimmed) => curves.push(trimmed),
                        Err(_) => {
                            // A pcurve whose edge range runs a little past the bounded curve (a turned-around modeled
                            // thread, step-classifier#273): trim it to the curve's own range.
                            let f = first.max(curve.FirstParameter());
                            let l = last.min(curve.LastParameter());
                            if l > f {
                                if let Ok(trimmed) = Geom2d_TrimmedCurve::new(&curve, f, l) {
                                    curves.push(trimmed);
                                }
                            }
                        }
                    }
                }
            }
            explorer.Next();
        }
        Ok(Self {
            face: face.clone(),
            bounds,
            classifier,
            curves,
        })
    }

    // py: lathe_cam/meridian_section.py::_Domain.state @ d2ade384be2a
    pub fn state(&self, u: f64, v: f64) -> ScResult<&'static str> {
        // 'in', 'on' or 'out'.
        let state = self
            .classifier
            .Perform(&gp_Pnt2d::new(u, v), false)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        Ok(if state == TopAbs_IN {
            "in"
        } else if state == TopAbs_ON {
            "on"
        } else {
            "out"
        })
    }

    // py: lathe_cam/meridian_section.py::_Domain.line_intervals @ 7589f0ed137a
    pub fn line_intervals(&self, p0: (f64, f64), d: (f64, f64)) -> ScResult<Vec<(f64, f64)>> {
        // Parameter intervals of the line p0 + t*d (d a unit vector) that lie in the face.
        let dir2d =
            gp_Dir2d::new(d.0, d.1).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let line = Geom2d_Line::new(&gp_Pnt2d::new(p0.0, p0.1), &dir2d)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let mut ts: Vec<f64> = Vec::new();
        for curve in &self.curves {
            let inter = Geom2dAPI_InterCurveCurve::new(&line, curve, 1e-10)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            for i in 1..=inter.NbPoints() {
                let p = inter
                    .Point(i)
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?;
                ts.push((p.X() - p0.0) * d.0 + (p.Y() - p0.1) * d.1);
            }
            if inter.NbSegments() > 0 {
                // The curve runs along the line: its overlap ends bound the intervals.
                for i in 1..=inter.NbSegments() {
                    if let Ok((p1, p2)) = inter.SegmentParams(i) {
                        if p1.is_finite() {
                            ts.push(p1);
                        }
                        if p2.is_finite() {
                            ts.push(p2);
                        }
                    }
                }
            }
        }
        ts.sort_by(|a, b| a.total_cmp(b));
        let mut merged: Vec<f64> = Vec::new();
        for t in ts {
            if merged.last().is_none_or(|&prev| t - prev > 1e-11) {
                merged.push(t);
            }
        }
        let mut out: Vec<(f64, f64)> = Vec::new();
        for pair in merged.windows(2) {
            let (t0, t1) = (pair[0], pair[1]);
            if t1 - t0 <= 1e-10 {
                continue;
            }
            let tm = (t0 + t1) / 2.0;
            let (u, v) = (p0.0 + tm * d.0, p0.1 + tm * d.1);
            let mut st = self.state(u, v)?;
            if st == "on" {
                st = self._beside(u, v, d)?;
            }
            if st == "in" {
                if let Some(last) = out.last_mut() {
                    if (last.1 - t0).abs() <= 1e-11 {
                        last.1 = t1;
                        continue;
                    }
                }
                out.push((t0, t1));
            }
        }
        Ok(out)
    }

    // py: lathe_cam/meridian_section.py::_Domain._beside @ f035cf54ded7
    pub fn _beside(&self, u: f64, v: f64, d: (f64, f64)) -> ScResult<&'static str> {
        // The line runs along the boundary (a seam or an edge in the half plane): the face is
        // on one side of it. 'in' when a point beside the line on either side is in the face.
        for step in UV_STEPS {
            let s0 = self.state(u - d.1 * step, v + d.0 * step)?;
            let s1 = self.state(u + d.1 * step, v - d.0 * step)?;
            if s0 == "in" || s1 == "in" {
                return Ok("in");
            }
            if s0 == "out" && s1 == "out" {
                return Ok("out");
            }
        }
        Ok("out")
    }

    // py: lathe_cam/meridian_section.py::_Domain.curve_intervals @ fd7b06572f14
    pub fn curve_intervals<F>(&self, uv: F, t0: f64, t1: f64) -> ScResult<Vec<(f64, f64)>>
    where
        F: Fn(f64) -> (f64, f64),
    {
        // Parameter intervals of the (u, v) curve uv(t), t in [t0, t1], that lie in the face.
        let n = CURVE_SAMPLES;
        let ts: Vec<f64> = (0..=n)
            .map(|i| t0 + (t1 - t0) * (i as f64) / (n as f64))
            .collect();
        let mut inside: Vec<bool> = Vec::with_capacity(n + 1);
        for &t in &ts {
            let (u, v) = uv(t);
            inside.push(self.state(u, v)? != "out");
        }
        let edge = |mut a: f64, mut b: f64, a_in: bool| -> ScResult<f64> {
            for _ in 0..60 {
                let m = (a + b) / 2.0;
                let (u, v) = uv(m);
                if (self.state(u, v)? != "out") == a_in {
                    a = m;
                } else {
                    b = m;
                }
            }
            Ok((a + b) / 2.0)
        };
        let mut out: Vec<(f64, f64)> = Vec::new();
        let mut start: Option<f64> = if inside[0] { Some(t0) } else { None };
        for i in 0..n {
            if inside[i] && !inside[i + 1] {
                if let Some(s) = start.take() {
                    out.push((s, edge(ts[i], ts[i + 1], true)?));
                }
            } else if !inside[i] && inside[i + 1] {
                start = Some(edge(ts[i], ts[i + 1], false)?);
            }
        }
        if let Some(s) = start {
            out.push((s, t1));
        }
        Ok(out.into_iter().filter(|&(a, b)| b - a > 1e-12).collect())
    }
}

// py: lathe_cam/meridian_section.py::classify_faces @ 259f593e315e
pub fn classify_faces(shape: &TopoDS_Shape, frame: &_Frame) -> ScResult<Vec<FaceClass>> {
    // FaceClass for each B-rep face, in explorer order (the loader's face ids).
    let mut out = Vec::new();
    for (index, face) in _faces(shape)?.iter().enumerate() {
        let surface = BRepAdaptor_Surface::new(face)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let stype = surface.GetType();
        let name = if stype == GeomAbs_Plane {
            "plane"
        } else if stype == GeomAbs_Cylinder {
            "cylinder"
        } else if stype == GeomAbs_Cone {
            "cone"
        } else if stype == GeomAbs_Sphere {
            "sphere"
        } else if stype == GeomAbs_Torus {
            "torus"
        } else {
            "other"
        };
        let mut kind = name;
        let mut coaxial = false;
        if name == "plane" {
            let normal = _xyz(
                &surface
                    .Plane()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Axis()
                    .Direction(),
            );
            coaxial = (_dot(normal, frame.a).abs() - 1.0).abs() <= PARALLEL_TOL;
            kind = if coaxial { "plane_across" } else { "plane" };
        } else if matches!(name, "cylinder" | "cone" | "torus" | "sphere") {
            let position = match name {
                "cylinder" => surface
                    .Cylinder()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Position(),
                "cone" => surface
                    .Cone()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Position(),
                "torus" => surface
                    .Torus()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Position(),
                _ => surface
                    .Sphere()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?
                    .Position(),
            };
            let centre = _xyz(&position.Location());
            let offset = _sub(centre, frame.o);
            let along = _dot(offset, frame.a);
            let off_axis = (_dot(offset, offset) - along * along).max(0.0).sqrt();
            if name == "sphere" {
                coaxial = off_axis <= COAXIAL_TOL_MM;
            } else {
                let direction = _xyz(&position.Direction());
                coaxial = (_dot(direction, frame.a).abs() - 1.0).abs() <= PARALLEL_TOL
                    && off_axis <= COAXIAL_TOL_MM;
            }
        }
        out.push(FaceClass {
            index: index as i64,
            kind: kind.to_string(),
            coaxial,
            surface: name.to_string(),
        });
    }
    Ok(out)
}

// py: lathe_cam/meridian_section.py::_arc_from @ 553a516a07e4
pub fn _arc_from(
    center: (f64, f64),
    radius: f64,
    phi0: f64,
    sweep: f64,
) -> ((f64, f64), (f64, f64)) {
    let a = (
        center.0 + radius * phi0.cos(),
        center.1 + radius * phi0.sin(),
    );
    let b = (
        center.0 + radius * (phi0 + sweep).cos(),
        center.1 + radius * (phi0 + sweep).sin(),
    );
    (a, b)
}

// py: lathe_cam/meridian_section.py::_coaxial_pieces @ 8133b3e9737e
pub fn _coaxial_pieces(
    _face: &TopoDS_Face,
    index: i64,
    surface: &BRepAdaptor_Surface,
    kind: &str,
    frame: &_Frame,
    domain: &_Domain,
) -> ScResult<Option<Vec<Piece>>> {
    // Pieces of a face of revolution about the spindle axis.
    let mut pieces: Vec<Piece> = Vec::new();
    if kind == "plane_across" {
        let plane = surface
            .Plane()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let pos = plane.Position();
        let loc = _xyz(&pos.Location());
        let x = _xyz(&pos.XDirection());
        let y = _xyz(&pos.YDirection());
        let z0 = _dot(_sub(loc, frame.o), frame.a);
        // The axis point of the plane, in (u, v), and the ray direction along radial.
        let foot = (
            frame.o.0 + frame.a.0 * z0,
            frame.o.1 + frame.a.1 * z0,
            frame.o.2 + frame.a.2 * z0,
        );
        let p0 = (_dot(_sub(foot, loc), x), _dot(_sub(foot, loc), y));
        let d_raw = (_dot(frame.r, x), _dot(frame.r, y));
        let norm = sc_py::py_hypot(d_raw.0, d_raw.1);
        let d = (d_raw.0 / norm, d_raw.1 / norm);
        for (mut t0, mut t1) in domain.line_intervals(p0, d)? {
            t0 = t0.max(0.0);
            t1 = t1.max(0.0);
            if t1 - t0 > 1e-10 {
                pieces.push(Piece::line((z0, t0), (z0, t1), vec![index], false));
            }
        }
        return Ok(Some(pieces));
    }

    let pos = match kind {
        "cylinder" => surface
            .Cylinder()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Position(),
        "cone" => surface
            .Cone()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Position(),
        "torus" => surface
            .Torus()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Position(),
        _ => surface
            .Sphere()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Position(),
    };
    let loc = _xyz(&pos.Location());
    let x = _xyz(&pos.XDirection());
    let y = _xyz(&pos.YDirection());
    let zdir = _xyz(&pos.Direction());
    let zl = _dot(_sub(loc, frame.o), frame.a);
    if kind == "sphere" {
        // The sphere axis may lie anywhere; its meridians through the spindle axis are great circles.
        if (_dot(zdir, frame.a).abs() - 1.0).abs() > PARALLEL_TOL {
            return Ok(None);
        }
        let sphere = surface
            .Sphere()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        return Ok(Some(_sphere_pieces(
            &sphere,
            index,
            frame,
            domain,
            zl,
            _dot(zdir, frame.a),
            x,
            y,
        )?));
    }
    let s = if _dot(zdir, frame.a) > 0.0 { 1.0 } else { -1.0 };
    let u_theta = _dot(frame.r, y).atan2(_dot(frame.r, x));
    // A (u, v) domain wider than one period has two meridian values (d2o#1309). Their v intervals can overlap (a
    // domain a little wider than the period): the union is the face on the meridian.
    let mut raw_intervals: Vec<(f64, f64)> = Vec::new();
    for u in _periodic_values(u_theta, domain.bounds.0, domain.bounds.1) {
        raw_intervals.extend(domain.line_intervals((u, 0.0), (0.0, 1.0))?);
    }
    raw_intervals.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    let mut intervals: Vec<(f64, f64)> = Vec::new();
    for (v0, v1) in raw_intervals {
        if let Some(last) = intervals.last_mut() {
            if v0 < last.1 - 1e-9 {
                last.1 = last.1.max(v1);
                continue;
            }
        }
        intervals.push((v0, v1));
    }
    match kind {
        "cylinder" => {
            let rr = surface
                .Cylinder()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?
                .Radius();
            for (v0, v1) in intervals {
                pieces.push(Piece::line(
                    (zl + s * v0, rr),
                    (zl + s * v1, rr),
                    vec![index],
                    false,
                ));
            }
        }
        "cone" => {
            let cone = surface
                .Cone()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let alpha = cone.SemiAngle();
            let rr = cone.RefRadius();
            for (v0, v1) in intervals {
                let e0 = (zl + s * v0 * alpha.cos(), rr + v0 * alpha.sin());
                let e1 = (zl + s * v1 * alpha.cos(), rr + v1 * alpha.sin());
                pieces.extend(_clip_line(e0, e1, &[index]));
            }
        }
        _ => {
            let torus = surface
                .Torus()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let major = torus.MajorRadius();
            let minor = torus.MinorRadius();
            let center = (zl, major);
            for (v0, v1) in intervals {
                let phi0 = PI / 2.0 - s * v0;
                let sweep = -s * (v1 - v0);
                let (a, b) = _arc_from(center, minor, phi0, sweep);
                pieces.push(Piece::arc(a, b, vec![index], center, minor, sweep));
            }
        }
    }
    Ok(Some(pieces))
}

// py: lathe_cam/meridian_section.py::_sphere_pieces @ 45aa827cc5bd
#[allow(clippy::too_many_arguments)]
pub fn _sphere_pieces(
    sphere: &gp_Sphere,
    index: i64,
    frame: &_Frame,
    domain: &_Domain,
    zl: f64,
    s: f64,
    x: (f64, f64, f64),
    y: (f64, f64, f64),
) -> ScResult<Vec<Piece>> {
    let mut pieces = Vec::new();
    let radius = sphere.Radius();
    let u_theta = _dot(frame.r, y).atan2(_dot(frame.r, x));
    for u in _periodic_values(u_theta, domain.bounds.0, domain.bounds.1) {
        for (v0, v1) in domain.line_intervals((u, 0.0), (0.0, 1.0))? {
            let center = (zl, 0.0);
            let phi0 = PI / 2.0 - s * v0;
            let sweep = -s * (v1 - v0);
            let (a, b) = _arc_from(center, radius, phi0, sweep);
            pieces.push(Piece::arc(a, b, vec![index], center, radius, sweep));
        }
    }
    Ok(pieces)
}

// py: lathe_cam/meridian_section.py::_periodic_values @ d57e9cccd888
pub fn _periodic_values(u: f64, lo: f64, hi: f64) -> Vec<f64> {
    // u + 2*pi*k inside [lo, hi] (a value on a bound is a line along the boundary).
    let mut out: Vec<f64> = Vec::new();
    let mut k = ((lo - u) / (2.0 * PI)).floor() as i64 - 1;
    loop {
        let value = u + 2.0 * PI * (k as f64);
        if value > hi + 1e-9 {
            break;
        }
        if value >= lo - 1e-9 {
            out.push(value.max(lo).min(hi));
        }
        k += 1;
    }
    // Both ends of a full period are one meridian. A face whose (u, v) domain is wider than one period (two merged
    // cylinders with their seams at other angles, d2o#1309) has a different part of the face at each value.
    if out.len() == 2 && out[1] - out[0] > 2.0 * PI - 1e-6 && hi - lo <= 2.0 * PI + 1e-6 {
        out.truncate(1);
    }
    out
}

// py: lathe_cam/meridian_section.py::_clip_line @ f093c01b3eb6
pub fn _clip_line(mut a: (f64, f64), mut b: (f64, f64), face_ids: &[i64]) -> Vec<Piece> {
    // The part of the segment a-b with R >= 0.
    if a.1 < 0.0 && b.1 < 0.0 {
        return Vec::new();
    }
    if a.1 < 0.0 || b.1 < 0.0 {
        let t = a.1 / (a.1 - b.1);
        let m = (a.0 + (b.0 - a.0) * t, 0.0);
        if a.1 < 0.0 {
            a = m;
        } else {
            b = m;
        }
    }
    if dist2(a, b) <= 1e-10 {
        return Vec::new();
    }
    vec![Piece::line(a, b, face_ids.to_vec(), false)]
}

// py: lathe_cam/meridian_section.py::_plane_pieces @ e0113b716b44
pub fn _plane_pieces(
    surface: &BRepAdaptor_Surface,
    index: i64,
    frame: &_Frame,
    domain: &_Domain,
) -> ScResult<Option<Vec<Piece>>> {
    // A plane that is not across the axis: its line with the plane of H.
    let plane = surface
        .Plane()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let pos = plane.Position();
    let loc = _xyz(&pos.Location());
    let x = _xyz(&pos.XDirection());
    let y = _xyz(&pos.YDirection());
    let normal = _xyz(&pos.Direction());
    let line_dir_raw = _cross(normal, frame.n);
    let norm = _dot(line_dir_raw, line_dir_raw).sqrt();
    if norm <= PARALLEL_TOL {
        // The face lies in the plane of H (or parallel to it): no crossing line.
        if _dot(_sub(loc, frame.o), frame.n).abs() <= COAXIAL_TOL_MM {
            return Ok(None);
        }
        return Ok(Some(Vec::new()));
    }
    let line_dir = (
        line_dir_raw.0 / norm,
        line_dir_raw.1 / norm,
        line_dir_raw.2 / norm,
    );
    // A point on both planes: solve in the plane spanned by the two normals.
    let (n1, n2) = (normal, frame.n);
    let (d1, d2) = (_dot(n1, loc), _dot(n2, frame.o));
    let c12 = _dot(n1, n2);
    let det = 1.0 - c12 * c12;
    let (k1, k2) = ((d1 - d2 * c12) / det, (d2 - d1 * c12) / det);
    let point = (
        k1 * n1.0 + k2 * n2.0,
        k1 * n1.1 + k2 * n2.1,
        k1 * n1.2 + k2 * n2.2,
    );
    let p0 = (_dot(_sub(point, loc), x), _dot(_sub(point, loc), y));
    let d = (_dot(line_dir, x), _dot(line_dir, y));
    let mut pieces = Vec::new();
    for (t0, t1) in domain.line_intervals(p0, d)? {
        let e0 = frame.zr((
            point.0 + line_dir.0 * t0,
            point.1 + line_dir.1 * t0,
            point.2 + line_dir.2 * t0,
        ));
        let e1 = frame.zr((
            point.0 + line_dir.0 * t1,
            point.1 + line_dir.1 * t1,
            point.2 + line_dir.2 * t1,
        ));
        pieces.extend(_clip_line(e0, e1, &[index]));
    }
    Ok(Some(pieces))
}

// py: lathe_cam/meridian_section.py::_cylinder_pieces @ 148917078875
pub fn _cylinder_pieces(
    surface: &BRepAdaptor_Surface,
    index: i64,
    frame: &_Frame,
    domain: &_Domain,
) -> ScResult<Vec<Piece>> {
    // A cylinder off the spindle axis: two lines or an ellipse (a circle) in the plane of H.
    let cyl = surface
        .Cylinder()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let pos = cyl.Position();
    let loc = _xyz(&pos.Location());
    let x = _xyz(&pos.XDirection());
    let y = _xyz(&pos.YDirection());
    let zdir = _xyz(&pos.Direction());
    let radius = cyl.Radius();
    let a_coef = _dot(x, frame.n);
    let b_coef = _dot(y, frame.n);
    let c_coef = _dot(zdir, frame.n);
    let dist = _dot(_sub(frame.o, loc), frame.n);
    let mut pieces = Vec::new();
    if c_coef.abs() <= PARALLEL_TOL {
        // Axis parallel to the plane: R*(A cos u + B sin u) = dist, two iso-u lines.
        let amp = sc_py::py_hypot(a_coef, b_coef);
        if amp * radius <= dist.abs() + 1e-12 {
            return Ok(Vec::new());
        }
        let phi = b_coef.atan2(a_coef);
        let delta = (dist / (amp * radius)).clamp(-1.0, 1.0).acos();
        for u_root in [phi + delta, phi - delta] {
            for u in _periodic_values(u_root, domain.bounds.0, domain.bounds.1) {
                let cu = u.cos();
                let su = u.sin();
                let base = (
                    loc.0 + radius * (cu * x.0 + su * y.0),
                    loc.1 + radius * (cu * x.1 + su * y.1),
                    loc.2 + radius * (cu * x.2 + su * y.2),
                );
                for (v0, v1) in domain.line_intervals((u, 0.0), (0.0, 1.0))? {
                    let e0 = frame.zr((
                        base.0 + zdir.0 * v0,
                        base.1 + zdir.1 * v0,
                        base.2 + zdir.2 * v0,
                    ));
                    let e1 = frame.zr((
                        base.0 + zdir.0 * v1,
                        base.1 + zdir.1 * v1,
                        base.2 + zdir.2 * v1,
                    ));
                    pieces.extend(_clip_line(e0, e1, &[index]));
                }
            }
        }
        return Ok(pieces);
    }

    // v(u) on the plane; the curve in (Z, R) is centre + p cos u + q sin u.
    let za = _dot(zdir, frame.a);
    let zr_ = _dot(zdir, frame.r);
    let lz = _sub(loc, frame.o);
    let centre = (
        _dot(lz, frame.a) + dist / c_coef * za,
        _dot(lz, frame.r) + dist / c_coef * zr_,
    );
    let p = (
        radius * (_dot(x, frame.a) - a_coef / c_coef * za),
        radius * (_dot(x, frame.r) - a_coef / c_coef * zr_),
    );
    let q = (
        radius * (_dot(y, frame.a) - b_coef / c_coef * za),
        radius * (_dot(y, frame.r) - b_coef / c_coef * zr_),
    );
    let vu = |u: f64| -> f64 { (dist - radius * (a_coef * u.cos() + b_coef * u.sin())) / c_coef };
    let uv = |t: f64| -> (f64, f64) { (t, vu(t)) };
    let zr = |t: f64| -> (f64, f64) {
        (
            centre.0 + p.0 * t.cos() + q.0 * t.sin(),
            centre.1 + p.1 * t.cos() + q.1 * t.sin(),
        )
    };
    let (lo, hi) = (domain.bounds.0, domain.bounds.1);
    let circle = _dot2(p, q).abs() <= 1e-12 * radius * radius
        && (sc_py::py_hypot(p.0, p.1) - sc_py::py_hypot(q.0, q.1)).abs() <= 1e-12 * radius;
    for (t0, t1) in domain.curve_intervals(uv, lo, hi)? {
        // Split at R = 0 (the half plane ends at the axis).
        for (s0, s1) in _positive_r(&zr, centre, p, q, t0, t1) {
            let (a, b) = (zr(s0), zr(s1));
            if circle {
                // Orientation of the (cos, sin) parameter in (Z, R).
                let sign = if p.0 * q.1 - p.1 * q.0 > 0.0 {
                    1.0
                } else {
                    -1.0
                };
                pieces.push(Piece::arc(
                    a,
                    b,
                    vec![index],
                    centre,
                    sc_py::py_hypot(p.0, p.1),
                    sign * (s1 - s0),
                ));
            } else {
                // Enough chords for a bound of ELLIPSE_BOUND_MM (at least 32).
                let mut n: usize = 32;
                while n < 4096 && _ellipse_bound(p, q, (s1 - s0) / (n as f64)) > ELLIPSE_BOUND_MM {
                    n *= 2;
                }
                let pts: Vec<(f64, f64)> = (0..=n)
                    .map(|i| zr(s0 + (s1 - s0) * (i as f64) / (n as f64)))
                    .collect();
                pieces.push(Piece {
                    kind: "curve".to_string(),
                    a,
                    b,
                    face_ids: vec![index],
                    center: None,
                    radius: None,
                    sweep: None,
                    points: Some(pts),
                    bound: Some(_ellipse_bound(p, q, (s1 - s0) / (n as f64))),
                    curve: Some("ellipse".to_string()),
                    exact_ends: true,
                    axis: false,
                });
            }
        }
    }
    Ok(pieces)
}

// py: lathe_cam/meridian_section.py::_dot2 @ ee60beb1b55c
pub fn _dot2(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

// py: lathe_cam/meridian_section.py::_ellipse_bound @ f6799bdd66c1
pub fn _ellipse_bound(p: (f64, f64), q: (f64, f64), step: f64) -> f64 {
    // Largest distance from an ellipse arc to its chords for a parameter step `step`.
    //
    // With semi-axes a >= b the curvature is at most a/b^2 and the speed at most a, so a chord of
    // parameter step h has a sagitta of at most (a/b^2)*(a*h)^2/8.
    // Semi-axes: the singular values of the 2x2 matrix [p q].
    let s1 = p.0 * p.0 + p.1 * p.1 + q.0 * q.0 + q.1 * q.1;
    let det = (p.0 * q.1 - p.1 * q.0).abs();
    let root = (s1 * s1 / 4.0 - det * det).max(0.0).sqrt();
    let (a2, b2) = (s1 / 2.0 + root, s1 / 2.0 - root);
    if b2 <= 0.0 {
        return a2.sqrt() * step;
    }
    a2.powf(1.5) * step * step / (8.0 * b2)
}

// py: lathe_cam/meridian_section.py::_positive_r @ 4535497b57b8
pub fn _positive_r<F>(
    zr: &F,
    centre: (f64, f64),
    p: (f64, f64),
    q: (f64, f64),
    t0: f64,
    t1: f64,
) -> Vec<(f64, f64)>
where
    F: Fn(f64) -> (f64, f64),
{
    // Sub-intervals of [t0, t1] where R(t) = c + p_r cos t + q_r sin t >= 0.
    let amp = sc_py::py_hypot(p.1, q.1);
    let mut roots: Vec<f64> = Vec::new();
    if amp > 1e-15 && centre.1.abs() < amp {
        let phi = q.1.atan2(p.1);
        let delta = (-centre.1 / amp).acos();
        for base in [phi + delta, phi - delta] {
            let k = ((t0 - base) / (2.0 * PI)).floor() as i64;
            for j in k..(k + 3) {
                let value = base + 2.0 * PI * (j as f64);
                if t0 < value && value < t1 {
                    roots.push(value);
                }
            }
        }
    }
    roots.sort_by(|a, b| a.total_cmp(b));
    let mut cuts = Vec::with_capacity(roots.len() + 2);
    cuts.push(t0);
    cuts.extend(roots);
    cuts.push(t1);
    cuts.windows(2)
        .filter_map(|w| {
            let (a, b) = (w[0], w[1]);
            if b - a > 1e-12 && zr((a + b) / 2.0).1 > 0.0 {
                Some((a, b))
            } else {
                None
            }
        })
        .collect()
}

// py: lathe_cam/meridian_section.py::_mesh_pieces @ 1999bc72e4da
pub fn _mesh_pieces(
    geometry: &StepGeometry,
    frame: &_Frame,
    face_ids: &BTreeSet<i64>,
) -> (Vec<Piece>, Option<f64>) {
    // Pieces of the faces `face_ids` from the part mesh section, with R >= 0.
    // The coarse mesh (shared with the spin test and the rays): its deflection is the bound.
    let Some(mesh) = part_mesh(geometry, false) else {
        return (Vec::new(), None);
    };
    let mut out: Vec<Piece> = Vec::new();
    let origin = [frame.o.0, frame.o.1, frame.o.2];
    let normal = [frame.n.0, frame.n.1, frame.n.2];
    for (face, points) in mesh.section_polylines(origin, normal) {
        if !face_ids.contains(&face) {
            continue;
        }
        let mut runs: Vec<Vec<(f64, f64)>> = Vec::new();
        let mut run: Vec<(f64, f64)> = Vec::new();
        let mut prev: Option<(f64, f64)> = None;
        for p in points {
            let cur = frame.zr(p);
            if let Some(pr) = prev {
                if (pr.1 < 0.0) != (cur.1 < 0.0) {
                    let t = pr.1 / (pr.1 - cur.1);
                    let crossing = (pr.0 + (cur.0 - pr.0) * t, 0.0);
                    if pr.1 >= 0.0 {
                        run.push(crossing);
                        runs.push(run);
                        run = Vec::new();
                    } else {
                        run = vec![crossing];
                    }
                }
            }
            if cur.1 >= 0.0 {
                run.push(cur);
            }
            prev = Some(cur);
        }
        runs.push(run);
        for r in runs {
            if r.len() >= 2 {
                let a = r[0];
                let b = *r.last().unwrap();
                out.push(Piece {
                    kind: "curve".to_string(),
                    a,
                    b,
                    face_ids: vec![face],
                    center: None,
                    radius: None,
                    sweep: None,
                    points: Some(r),
                    bound: Some(mesh.deflection),
                    curve: Some("mesh".to_string()),
                    exact_ends: false,
                    axis: false,
                });
            }
        }
    }
    (out, Some(mesh.deflection))
}

struct CachedFaceBBoxes {
    shape_weak: Weak<dyn std::any::Any + Send + Sync>,
    boxes: Vec<Option<[f64; 6]>>,
}

struct CachedClassifiedFaces {
    shape_weak: Weak<dyn std::any::Any + Send + Sync>,
    origin: [u64; 3],
    axis: [u64; 3],
    faces: Vec<FaceClass>,
}

const SHAPE_CACHE_CAP: usize = 32;

fn face_bboxes_cache() -> &'static Mutex<Vec<(usize, Arc<CachedFaceBBoxes>)>> {
    static CACHE: OnceLock<Mutex<Vec<(usize, Arc<CachedFaceBBoxes>)>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(Vec::new()))
}

fn classified_faces_cache() -> &'static Mutex<Vec<(usize, Arc<CachedClassifiedFaces>)>> {
    static CACHE: OnceLock<Mutex<Vec<(usize, Arc<CachedClassifiedFaces>)>>> = OnceLock::new();
    CACHE.get_or_init(|| Mutex::new(Vec::new()))
}

fn norm_f64_bits(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

fn _face_bboxes(
    geometry: &StepGeometry,
    faces: &[TopoDS_Face],
) -> ScResult<Arc<CachedFaceBBoxes>> {
    let shape_arc = geometry.shape.as_ref().map(|s| &s.0);
    let shape_ptr = shape_arc.map(|a| Arc::as_ptr(a) as *const () as usize);
    if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
        if let Ok(guard) = face_bboxes_cache().lock() {
            if let Some((_, cached)) = guard.iter().find(|(p, entry)| {
                *p == ptr
                    && entry.boxes.len() == faces.len()
                    && entry
                        .shape_weak
                        .upgrade()
                        .is_some_and(|live| Arc::ptr_eq(&live, arc))
            }) {
                return Ok(Arc::clone(cached));
            }
        }
    }
    let mut boxes = Vec::with_capacity(faces.len());
    for (idx, face) in faces.iter().enumerate() {
        // For planar faces bounded exclusively by straight line edges, the vertex AABB is
        // exact and avoids expensive B-Rep tessellation inside `brepbndlib::Add_with`.
        let is_polygonal_plane = geometry
            .face_features
            .get(idx)
            .is_some_and(|ff| ff.index == idx as i64 && ff.surface_type == "plane")
            && geometry.face_edges.get(&(idx as i64)).is_some_and(|eids| {
                !eids.is_empty()
                    && eids.iter().all(|&eid| {
                        geometry
                            .edge_features
                            .get(eid as usize)
                            .is_some_and(|ef| ef.index == eid && ef.curve_type == "line")
                    })
            });
        if is_polygonal_plane {
            let verts = crate::milling_features::face_vertices(geometry, idx as i64);
            if !verts.is_empty() {
                let mut x0 = f64::INFINITY;
                let mut y0 = f64::INFINITY;
                let mut z0 = f64::INFINITY;
                let mut x1 = f64::NEG_INFINITY;
                let mut y1 = f64::NEG_INFINITY;
                let mut z1 = f64::NEG_INFINITY;
                for (x, y, z) in verts {
                    x0 = x0.min(x);
                    y0 = y0.min(y);
                    z0 = z0.min(z);
                    x1 = x1.max(x);
                    y1 = y1.max(y);
                    z1 = z1.max(z);
                }
                boxes.push(Some([x0, y0, z0, x1, y1, z1]));
                continue;
            }
        }
        let mut b = Bnd_Box::new();
        brepbndlib::Add_with(face, &mut b, false)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        if b.IsVoid() {
            boxes.push(None);
        } else {
            let (x0, y0, z0, x1, y1, z1) = b
                .Get()
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            boxes.push(Some([x0, y0, z0, x1, y1, z1]));
        }
    }
    let weak = shape_arc
        .map(Arc::downgrade)
        .unwrap_or_else(|| Weak::<()>::new() as Weak<dyn std::any::Any + Send + Sync>);
    let cached = Arc::new(CachedFaceBBoxes {
        shape_weak: weak,
        boxes,
    });
    if let Some(ptr) = shape_ptr {
        if let Ok(mut guard) = face_bboxes_cache().lock() {
            guard.retain(|(_, e)| e.shape_weak.strong_count() > 0);
            if guard.len() >= SHAPE_CACHE_CAP {
                guard.remove(0);
            }
            guard.push((ptr, Arc::clone(&cached)));
        }
    }
    Ok(cached)
}

fn _classified_faces(
    geometry: &StepGeometry,
    shape: &TopoDS_Shape,
    frame: &_Frame,
) -> ScResult<Vec<FaceClass>> {
    let origin_key = [
        norm_f64_bits(frame.o.0),
        norm_f64_bits(frame.o.1),
        norm_f64_bits(frame.o.2),
    ];
    let axis_key = [
        norm_f64_bits(frame.a.0),
        norm_f64_bits(frame.a.1),
        norm_f64_bits(frame.a.2),
    ];
    let shape_arc = geometry.shape.as_ref().map(|s| &s.0);
    let shape_ptr = shape_arc.map(|a| Arc::as_ptr(a) as *const () as usize);
    if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
        if let Ok(guard) = classified_faces_cache().lock() {
            if let Some((_, cached)) = guard.iter().find(|(p, entry)| {
                *p == ptr
                    && entry.origin == origin_key
                    && entry.axis == axis_key
                    && entry
                        .shape_weak
                        .upgrade()
                        .is_some_and(|live| Arc::ptr_eq(&live, arc))
            }) {
                return Ok(cached.faces.clone());
            }
        }
    }
    let faces = classify_faces(shape, frame)?;
    if let (Some(arc), Some(ptr)) = (shape_arc, shape_ptr) {
        let cached = Arc::new(CachedClassifiedFaces {
            shape_weak: Arc::downgrade(arc),
            origin: origin_key,
            axis: axis_key,
            faces: faces.clone(),
        });
        if let Ok(mut guard) = classified_faces_cache().lock() {
            guard.retain(|(_, e)| e.shape_weak.strong_count() > 0);
            if guard.len() >= SHAPE_CACHE_CAP {
                guard.remove(0);
            }
            guard.push((ptr, cached));
        }
    }
    Ok(faces)
}

// py: lathe_cam/meridian_section.py::section @ 4b9c67e44c0f
pub fn section(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<Section> {
    // The meridian section of `geometry.shape` (Section).
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry shape missing".to_string()))?;
    let frame = _Frame::__init__(origin, axis, radial);
    let mut result = Section::default();
    let faces = _faces(shape)?;
    result.faces = _classified_faces(geometry, shape, &frame)?;
    let bboxes = _face_bboxes(geometry, &faces)?;
    let mut pieces: Vec<Piece> = Vec::new();
    let mut mesh_faces: BTreeSet<i64> = BTreeSet::new();
    for (index, (face, cls)) in faces.iter().zip(result.faces.iter()).enumerate() {
        let index_i64 = index as i64;
        // Conservative AABB check against the meridian half-plane H = {n == 0, r >= 0}.
        // Also filters partial-arc coaxial faces (e.g., Hirth tooth/chamfer arcs spanning 10 deg)
        // before constructing BRepAdaptor_Surface or _Domain (BRepTopAdaptor_FClass2d).
        if let Some([x0, y0, z0, x1, y1, z1]) = bboxes.boxes[index] {
            let mut min_n = f64::INFINITY;
            let mut max_n = f64::NEG_INFINITY;
            let mut max_r = f64::NEG_INFINITY;
            for cx in [x0, x1] {
                for cy in [y0, y1] {
                    for cz in [z0, z1] {
                        let (_, r, n) = frame.signed((cx, cy, cz));
                        if n < min_n {
                            min_n = n;
                        }
                        if n > max_n {
                            max_n = n;
                        }
                        if r > max_r {
                            max_r = r;
                        }
                    }
                }
            }
            let margin = if cls.coaxial { 1e-4 } else { 1e-7 };
            if min_n > margin || max_n < -margin || max_r < -margin {
                continue;
            }
        } else if !cls.coaxial {
            continue;
        }
        let surface = BRepAdaptor_Surface::new(face)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let domain = _Domain::__init__(face)?;
        let got: Option<Vec<Piece>> = if cls.coaxial {
            _coaxial_pieces(face, index_i64, &surface, &cls.kind, &frame, &domain)?
        } else if cls.kind == "plane" {
            _plane_pieces(&surface, index_i64, &frame, &domain)?
        } else if cls.kind == "cylinder" {
            Some(_cylinder_pieces(&surface, index_i64, &frame, &domain)?)
        } else {
            None
        };
        match got {
            None => {
                mesh_faces.insert(index_i64);
            }
            Some(ps) => {
                pieces.extend(ps);
            }
        }
    }
    if !mesh_faces.is_empty() {
        let (got, bound) = _mesh_pieces(geometry, &frame, &mesh_faces);
        pieces.extend(got);
        result.mesh_bound_mm = bound;
    }
    pieces = _merge_duplicates(pieces);
    let (loops, open_chains) = _join(pieces, result.mesh_bound_mm);
    result.loops = loops;
    result.open_chains = open_chains;
    Ok(result)
}

// py: lathe_cam/meridian_section.py::_same_piece @ e88bffcc0cad
pub fn _same_piece(p: &Piece, q: &Piece) -> Option<bool> {
    let tol = 1e-7;
    if p.kind != q.kind {
        return None;
    }
    let forward = if dist2(p.a, q.a) <= tol && dist2(p.b, q.b) <= tol {
        true
    } else if dist2(p.a, q.b) <= tol && dist2(p.b, q.a) <= tol {
        false
    } else {
        return None;
    };
    if p.kind == "arc" {
        let (Some(pc), Some(qc), Some(ps), Some(qs)) = (p.center, q.center, p.sweep, q.sweep)
        else {
            return None;
        };
        if dist2(pc, qc) > tol || (ps.abs() - qs.abs()).abs() > 1e-9 {
            return None;
        }
    }
    Some(forward)
}

// py: lathe_cam/meridian_section.py::_merge_duplicates @ 8e6baefbd109
pub fn _merge_duplicates(pieces: Vec<Piece>) -> Vec<Piece> {
    // One piece for two faces that meet H along the same curve (a split surface or a seam).
    let mut out: Vec<Piece> = Vec::new();
    for piece in pieces {
        let mut merged = false;
        for kept in &mut out {
            if _same_piece(kept, &piece).is_some() {
                let mut ids: BTreeSet<i64> = kept.face_ids.iter().copied().collect();
                ids.extend(piece.face_ids.iter().copied());
                kept.face_ids = ids.into_iter().collect();
                merged = true;
                break;
            }
        }
        if !merged {
            out.push(piece);
        }
    }
    out
}

// py: lathe_cam/meridian_section.py::_join @ 6d33929f3ac5
pub fn _join(mut pieces: Vec<Piece>, mesh_bound: Option<f64>) -> (Vec<Vec<Piece>>, usize) {
    // Closed loops from the pieces; the axis closes the chains that end on it.
    let mut ends: Vec<(usize, usize)> = Vec::with_capacity(pieces.len() * 2);
    let mut points: Vec<(f64, f64)> = Vec::with_capacity(pieces.len() * 2);
    for (i, piece) in pieces.iter().enumerate() {
        ends.push((i, 0));
        points.push(piece.a);
        ends.push((i, 1));
        points.push(piece.b);
    }
    // Cluster the end points: exact ends within JOIN_TOL_MM; a mesh end goes to the nearest exact end.
    let mut parent: Vec<usize> = (0..points.len()).collect();
    let find = |parent: &mut Vec<usize>, mut i: usize| -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    };
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&a, &b| {
        points[a]
            .0
            .total_cmp(&points[b].0)
            .then_with(|| points[a].1.total_cmp(&points[b].1))
    });
    let exact: Vec<bool> = (0..points.len())
        .map(|i| pieces[ends[i].0].exact_ends)
        .collect();
    let mesh_tol = 4.0 * mesh_bound.unwrap_or(0.0) + JOIN_TOL_MM;
    for (idx, &i) in order.iter().enumerate() {
        for &j in &order[idx + 1..] {
            let max_dx = JOIN_TOL_MM.max(if exact[i] && exact[j] { 0.0 } else { mesh_tol });
            if points[j].0 - points[i].0 > max_dx {
                break;
            }
            let tol = if exact[i] && exact[j] {
                JOIN_TOL_MM
            } else {
                mesh_tol
            };
            if dist2(points[i], points[j]) <= tol {
                let ri = find(&mut parent, i);
                let rj = find(&mut parent, j);
                parent[ri] = rj;
            }
        }
    }
    let mut clusters: IndexMap<usize, Vec<usize>> = IndexMap::new();
    for i in 0..points.len() {
        let root = find(&mut parent, i);
        clusters.entry(root).or_default().push(i);
    }
    // The point of each cluster: the mean of its exact ends (else of all ends); axis points get R = 0.
    let mut node_of: Vec<usize> = vec![0; points.len()];
    let mut node_point: Vec<(f64, f64)> = Vec::with_capacity(clusters.len());
    for members in clusters.values() {
        let exact_pts: Vec<(f64, f64)> = members
            .iter()
            .copied()
            .filter(|&i| exact[i])
            .map(|i| points[i])
            .collect();
        let chosen: Vec<(f64, f64)> = if !exact_pts.is_empty() {
            exact_pts
        } else {
            members.iter().map(|&i| points[i]).collect()
        };
        let z = chosen.iter().map(|p| p.0).sum::<f64>() / (chosen.len() as f64);
        let mut r = chosen.iter().map(|p| p.1).sum::<f64>() / (chosen.len() as f64);
        if r.abs() <= AXIS_TOL_MM {
            r = 0.0;
        }
        let nid = node_point.len();
        for &i in members {
            node_of[i] = nid;
        }
        node_point.push((z, r));
    }
    for (i, piece) in pieces.iter_mut().enumerate() {
        piece.a = node_point[node_of[2 * i]];
        piece.b = node_point[node_of[2 * i + 1]];
        if piece.kind == "arc" {
            if let (Some(c0), Some(r0), Some(sweep0)) = (piece.center, piece.radius, piece.sweep) {
                if (dist2(piece.a, c0) - r0).abs() > 1e-9 || (dist2(piece.b, c0) - r0).abs() > 1e-9
                {
                    let dz = piece.b.0 - piece.a.0;
                    let dr = piece.b.1 - piece.a.1;
                    let chord = sc_py::py_hypot(dz, dr);
                    if chord > 1e-9 && r0 > 0.0 {
                        let mid = (
                            (piece.a.0 + piece.b.0) * 0.5,
                            (piece.a.1 + piece.b.1) * 0.5,
                        );
                        let (c_new, r_new) = if r0 >= chord * 0.5 {
                            let h = (r0 * r0 - 0.25 * chord * chord).max(0.0).sqrt();
                            let n = (-dr / chord, dz / chord);
                            let c1 = (mid.0 + h * n.0, mid.1 + h * n.1);
                            let c2 = (mid.0 - h * n.0, mid.1 - h * n.1);
                            let best = if dist2(c1, c0) <= dist2(c2, c0) { c1 } else { c2 };
                            (best, r0)
                        } else if chord * 0.5 - r0 <= 1e-4 {
                            (mid, chord * 0.5)
                        } else {
                            (c0, r0)
                        };
                        if dist2(c_new, c0) <= 5e-3 {
                            let a0 = (piece.a.1 - c_new.1).atan2(piece.a.0 - c_new.0);
                            let a1 = (piece.b.1 - c_new.1).atan2(piece.b.0 - c_new.0);
                            let tau = 2.0 * std::f64::consts::PI;
                            let mut sw = if sweep0 > 0.0 {
                                (a1 - a0).rem_euclid(tau)
                            } else {
                                -((a0 - a1).rem_euclid(tau))
                            };
                            if sw.abs() < 1e-10 {
                                sw = sweep0;
                            }
                            piece.center = Some(c_new);
                            piece.radius = Some(r_new);
                            piece.sweep = Some(sw);
                        }
                    }
                }
            }
        }
        if let Some(ref mut pts) = piece.points {
            if !pts.is_empty() {
                pts[0] = piece.a;
                let last = pts.len() - 1;
                pts[last] = piece.b;
            }
        }
    }
    // A line of zero length is no edge; a closed arc or curve (a hole across the plane) is a loop.
    pieces.retain(|p| p.kind != "line" || dist2(p.a, p.b) > 1e-10);
    // Rebuild the node incidence after removing zero pieces.
    let pt_key = |p: (f64, f64)| -> (u64, u64) {
        let norm = |v: f64| {
            if v == 0.0 {
                0.0_f64.to_bits()
            } else {
                v.to_bits()
            }
        };
        (norm(p.0), norm(p.1))
    };
    let mut nodes: IndexMap<(u64, u64), Vec<(usize, usize)>> = IndexMap::new();
    for (i, piece) in pieces.iter().enumerate() {
        nodes.entry(pt_key(piece.a)).or_default().push((i, 0));
        nodes.entry(pt_key(piece.b)).or_default().push((i, 1));
    }
    let mut axis_nodes: Vec<(f64, f64)> = nodes
        .iter()
        .filter(|(p, items)| f64::from_bits(p.1) == 0.0 && items.len() % 2 == 1)
        .map(|(p, _)| (f64::from_bits(p.0), f64::from_bits(p.1)))
        .collect();
    axis_nodes.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    for pair in axis_nodes.chunks_exact(2) {
        let (z0, z1) = (pair[0], pair[1]);
        let idx = pieces.len();
        let piece = Piece::line(z0, z1, Vec::new(), true);
        nodes.entry(pt_key(z0)).or_default().push((idx, 0));
        nodes.entry(pt_key(z1)).or_default().push((idx, 1));
        pieces.push(piece);
    }
    let mut used: Vec<bool> = vec![false; pieces.len()];
    let mut loops: Vec<Vec<Piece>> = Vec::new();
    let mut open_chains: usize = 0;

    let walk = |start_piece: usize,
                forward: bool,
                pieces: &[Piece],
                nodes: &IndexMap<(u64, u64), Vec<(usize, usize)>>,
                used: &mut [bool]|
     -> Vec<Piece> {
        let mut chain = Vec::new();
        let (mut i, mut fwd) = (start_piece, forward);
        loop {
            used[i] = true;
            let piece = if fwd {
                pieces[i].clone()
            } else {
                pieces[i].reversed()
            };
            let end_key = pt_key(piece.b);
            chain.push(piece);
            let nxt = nodes
                .get(&end_key)
                .and_then(|items| items.iter().copied().find(|&(j, _)| !used[j]));
            match nxt {
                None => return chain,
                Some((j, k)) => {
                    i = j;
                    fwd = k == 0;
                }
            }
        }
    };

    // Chains from odd nodes first (open), then the closed loops.
    for items in nodes.values() {
        if items.len() % 2 == 1 {
            for &(i, k) in items {
                if !used[i] {
                    open_chains += 1;
                    loops.push(walk(i, k == 0, &pieces, &nodes, &mut used));
                }
            }
        }
    }
    for i in 0..pieces.len() {
        if !used[i] {
            loops.push(walk(i, true, &pieces, &nodes, &mut used));
        }
    }
    (loops, open_chains)
}

pub enum AnalyticPrimitive {
    Plane(gp_Pln),
    Cylinder(gp_Cylinder),
    Cone(gp_Cone),
    Sphere(gp_Sphere),
    Torus(gp_Torus),
}

// py: lathe_cam/meridian_section.py::faces_containing @ 6b16461ba9c1
pub fn faces_containing(
    geometry: &StepGeometry,
    points: &[(f64, f64, f64)],
    tol: f64,
) -> ScResult<Vec<BTreeSet<i64>>> {
    // For each 3D point, the ids of the analytic B-rep faces of `geometry` that hold it.
    //
    // The (u, v) of a point on a plane, cylinder, cone, sphere or torus is closed-form (ElSLib);
    // the point is on the surface when the surface point at (u, v) is within `tol`, and on the
    // face when the 2D classifier of the face domain says in or on. A B-spline face is not tested.
    let shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry shape missing".to_string()))?;
    if points.is_empty() {
        return Ok(Vec::new());
    }
    let faces = _faces(shape)?;
    let bboxes = _face_bboxes(geometry, &faces)?;

    let mut prepared: Vec<(
        i64,
        BRepAdaptor_Surface,
        AnalyticPrimitive,
        [f64; 6],
        TopoDS_Face,
    )> = Vec::new();
    for (index, face) in faces.into_iter().enumerate() {
        let Some([x0, y0, z0, x1, y1, z1]) = bboxes.boxes[index] else {
            continue;
        };
        let b = [x0 - tol, y0 - tol, z0 - tol, x1 + tol, y1 + tol, z1 + tol];
        let any_pt_in_box = points.iter().any(|&(px, py, pz)| {
            px >= b[0] && px <= b[3] && py >= b[1] && py <= b[4] && pz >= b[2] && pz <= b[5]
        });
        if !any_pt_in_box {
            continue;
        }
        let surface = BRepAdaptor_Surface::new(&face)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let stype = surface.GetType();
        let primitive = if stype == GeomAbs_Plane {
            AnalyticPrimitive::Plane(
                surface
                    .Plane()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?,
            )
        } else if stype == GeomAbs_Cylinder {
            AnalyticPrimitive::Cylinder(
                surface
                    .Cylinder()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?,
            )
        } else if stype == GeomAbs_Cone {
            AnalyticPrimitive::Cone(
                surface
                    .Cone()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?,
            )
        } else if stype == GeomAbs_Sphere {
            AnalyticPrimitive::Sphere(
                surface
                    .Sphere()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?,
            )
        } else if stype == GeomAbs_Torus {
            AnalyticPrimitive::Torus(
                surface
                    .Torus()
                    .map_err(|e| ScError::custom("OccError", e.to_string()))?,
            )
        } else {
            continue;
        };
        prepared.push((index as i64, surface, primitive, b, face));
    }

    let mut domains: BTreeMap<i64, _Domain> = BTreeMap::new();
    let mut out: Vec<BTreeSet<i64>> = Vec::with_capacity(points.len());
    for &(px, py, pz) in points {
        let pnt = gp_Pnt::new(px, py, pz);
        let mut found: BTreeSet<i64> = BTreeSet::new();
        for (index, surface, primitive, b, face) in &prepared {
            if px < b[0] || px > b[3] || py < b[1] || py > b[4] || pz < b[2] || pz > b[5] {
                continue;
            }
            let args = _shape_args(primitive);
            let (u, v) = match primitive {
                AnalyticPrimitive::Plane(pln) => elslib::PlaneParameters(&pln.Position(), &pnt),
                AnalyticPrimitive::Cylinder(cyl) => {
                    elslib::CylinderParameters(&cyl.Position(), args[0], &pnt)
                }
                AnalyticPrimitive::Cone(cone) => {
                    elslib::ConeParameters(&cone.Position(), args[0], args[1], &pnt)
                }
                AnalyticPrimitive::Sphere(sph) => {
                    elslib::SphereParameters(&sph.Position(), args[0], &pnt)
                }
                AnalyticPrimitive::Torus(tor) => {
                    elslib::TorusParameters(&tor.Position(), args[0], args[1], &pnt)
                }
            }
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            let surf_pt = surface
                .Value(u, v)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            if surf_pt.Distance(&pnt) > tol {
                continue;
            }
            if !domains.contains_key(index) {
                domains.insert(*index, _Domain::__init__(face)?);
            }
            let domain = &domains[index];
            let u_period = if surface.IsUPeriodic() {
                surface.UPeriod().ok()
            } else {
                None
            };
            let v_period = if surface.IsVPeriodic() {
                surface.VPeriod().ok()
            } else {
                None
            };
            let us = _periodic_candidates(u, u_period, domain.bounds.0, domain.bounds.1);
            let vs = _periodic_candidates(v, v_period, domain.bounds.2, domain.bounds.3);
            let mut inside = false;
            'check: for &cu in &us {
                for &cv in &vs {
                    if domain.state(cu, cv)? != "out" {
                        inside = true;
                        break 'check;
                    }
                }
            }
            if inside {
                found.insert(*index);
            }
        }
        out.push(found);
    }
    Ok(out)
}

// py: lathe_cam/meridian_section.py::_periodic_candidates @ 9acf2324d94a
pub fn _periodic_candidates(value: f64, period: Option<f64>, lo: f64, hi: f64) -> Vec<f64> {
    // value + k*period inside [lo, hi] (the value only, for a parameter that is not periodic).
    let Some(period) = period.filter(|&p| p != 0.0) else {
        return vec![value];
    };
    let shifted = value + period * ((lo - value) / period + 1e-12).floor();
    let mut cands: Vec<f64> = [shifted, shifted + period]
        .into_iter()
        .filter(|&c| lo - 1e-9 <= c && c <= hi + 1e-9)
        .collect();
    if cands.is_empty() {
        cands.push(shifted);
    }
    cands
}

// py: lathe_cam/meridian_section.py::_shape_args @ f81dfdf54672
pub fn _shape_args(primitive: &AnalyticPrimitive) -> Vec<f64> {
    // The size arguments of ElSLib.<Kind>Parameters after the position.
    match primitive {
        AnalyticPrimitive::Plane(_) => Vec::new(),
        AnalyticPrimitive::Cylinder(c) => vec![c.Radius()],
        AnalyticPrimitive::Cone(c) => vec![c.RefRadius(), c.SemiAngle()],
        AnalyticPrimitive::Sphere(s) => vec![s.Radius()],
        AnalyticPrimitive::Torus(t) => vec![t.MajorRadius(), t.MinorRadius()],
    }
}

// py: lathe_cam/meridian_section.py::link_section_edges @ 5fa21455ac3b
pub fn link_section_edges<K>(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
    edges: &IndexMap<K, JsonMap<String, Value>>,
    tol: f64,
) -> ScResult<IndexMap<K, Vec<i64>>>
where
    K: Eq + Hash + Clone,
{
    // Face ids of `geometry` for the section edges of another solid of this frame.
    //
    // Each edge is tested at 1/4, 1/2 and 3/4 of its length (a curve: at its middle point); an
    // edge links to every face that holds one of its points.
    let frame = _Frame::__init__(origin, axis, radial);
    let keys: Vec<K> = edges.keys().cloned().collect();
    let mut points: Vec<(f64, f64, f64)> = Vec::new();
    let mut owner: Vec<usize> = Vec::new();
    for (k_idx, key) in keys.iter().enumerate() {
        for (z, r) in _edge_samples(&edges[key])? {
            points.push((
                frame.o.0 + frame.a.0 * z + frame.r.0 * r,
                frame.o.1 + frame.a.1 * z + frame.r.1 * r,
                frame.o.2 + frame.a.2 * z + frame.r.2 * r,
            ));
            owner.push(k_idx);
        }
    }
    let mut links: Vec<BTreeSet<i64>> = vec![BTreeSet::new(); keys.len()];
    let contained = faces_containing(geometry, &points, tol)?;
    for (k_idx, found) in owner.into_iter().zip(contained.into_iter()) {
        links[k_idx].extend(found);
    }
    let mut out = IndexMap::with_capacity(keys.len());
    for (key, set) in keys.into_iter().zip(links.into_iter()) {
        out.insert(key, set.into_iter().collect());
    }
    Ok(out)
}

// py: lathe_cam/meridian_section.py::_edge_samples @ a2e831496426
pub fn _edge_samples(edge: &JsonMap<String, Value>) -> ScResult<Vec<(f64, f64)>> {
    let pts_arr = edge
        .get("points_zr")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("points_zr".to_string()))?;
    let mut points: Vec<(f64, f64)> = Vec::with_capacity(pts_arr.len());
    for pt in pts_arr {
        let pair = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("point must be a 2-sequence".to_string()))?;
        points.push((
            pair[0]
                .as_f64()
                .ok_or_else(|| ScError::TypeError("z must be numeric".to_string()))?,
            pair[1]
                .as_f64()
                .ok_or_else(|| ScError::TypeError("r must be numeric".to_string()))?,
        ));
    }
    if points.len() < 2 {
        return Ok(points);
    }
    let kind = edge.get("kind").and_then(Value::as_str);
    if !matches!(kind, Some("line") | Some("arc")) {
        return Ok(vec![points[points.len() / 2]]);
    }
    if kind == Some("line") || points.len() == 2 {
        let a = points[0];
        let b = *points.last().unwrap();
        return Ok([0.25, 0.5, 0.75]
            .into_iter()
            .map(|t| (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t))
            .collect());
    }
    let last = (points.len() - 1) as i64;
    let mut out = Vec::with_capacity(3);
    for t in [0.25, 0.5, 0.75] {
        let r = py_round0((last as f64) * t)?;
        let idx = r.clamp(1, last - 1) as usize;
        out.push(points[idx]);
    }
    Ok(out)
}
