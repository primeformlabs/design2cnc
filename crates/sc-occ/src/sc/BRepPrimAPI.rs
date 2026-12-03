//! Pure-Rust SolidCore implementation of `OCC.Core.BRepPrimAPI`
//! (`MakeBox`, `MakeCylinder`, `MakeCone`, `MakeRevol`, `MakePrism`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
#[cfg(feature = "solid-modeling")]
use crate::sc::gp::v3_norm;
use crate::sc::gp::{gp_Ax1, gp_Ax2, gp_Pnt, gp_Trsf, gp_Vec};
use crate::sc::BRepBuilderAPI::{
    edge_to_sweep_curve, face_to_sweep_loops, wire_to_sweep_curves,
};
use crate::sc::TopoDS::{ShapeKind, TopoDS_Shape};
use solidcore_ops::boolean::{boolean, BooleanOp};
use solidcore_ops::sweep::{self, Curve as SweepCurve, DraftCorner};
#[cfg(feature = "solid-modeling")]
use solidcore_ops::{make_box, make_cone, make_cylinder};
use solidcore_ops::Body;
use std::f64::consts::TAU;

/// Build a rigid `gp_Trsf` mapping standard `(+X, +Y, +Z)` at origin to `ax2`.
fn ax2_trsf(ax2: &gp_Ax2) -> gp_Trsf {
    let o = ax2.Location().as_array();
    let x = ax2.XDirection().as_array();
    let y = ax2.YDirection().as_array();
    let z = ax2.Direction().as_array();
    gp_Trsf {
        m: [
            [x[0], y[0], z[0], o[0]],
            [x[1], y[1], z[1], o[1]],
            [x[2], y[2], z[2], o[2]],
        ],
    }
}

fn transform_body_to_ax2(body: Body, ax2: &gp_Ax2) -> OccResult<Body> {
    let trsf = ax2_trsf(ax2);
    if !trsf.is_identity() {
        let mat = trsf.to_solidcore_matrix();
        body.transform(&mat)
            .map_err(|e| OccError::Runtime(format!("BRepPrimAPI transform to Ax2: {e}")))?;
    }
    Ok(body)
}

// ---------------------------------------------------------------------------
// BRepPrimAPI_MakeBox
// ---------------------------------------------------------------------------

pub struct BRepPrimAPI_MakeBox {
    shape: TopoDS_Shape,
}

impl BRepPrimAPI_MakeBox {
    pub fn new(dx: f64, dy: f64, dz: f64) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (dx, dy, dz);
            return Err(OccError::Runtime("BRepPrimAPI_MakeBox disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let body = make_box([0.0, 0.0, 0.0], [dx, dy, dz])
            .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeBox::new: {e}")))?;
        Ok(Self {
            shape: TopoDS_Shape::from_solidcore_body(body)?,
        })
        }
    }

    pub fn from_pnts(p1: &gp_Pnt, p2: &gp_Pnt) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (p1, p2);
            return Err(OccError::Runtime("BRepPrimAPI_MakeBox disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let a = p1.as_array();
        let b = p2.as_array();
        let lo = [a[0].min(b[0]), a[1].min(b[1]), a[2].min(b[2])];
        let size = [
            (a[0] - b[0]).abs(),
            (a[1] - b[1]).abs(),
            (a[2] - b[2]).abs(),
        ];
        let body = make_box(lo, size)
            .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeBox::from_pnts: {e}")))?;
        Ok(Self {
            shape: TopoDS_Shape::from_solidcore_body(body)?,
        })
        }
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        Ok(self.shape.clone())
    }
}

// ---------------------------------------------------------------------------
// BRepPrimAPI_MakeCylinder
// ---------------------------------------------------------------------------

pub struct BRepPrimAPI_MakeCylinder {
    shape: TopoDS_Shape,
}

impl BRepPrimAPI_MakeCylinder {
    pub fn new(ax2: &gp_Ax2, r: f64, h: f64) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (ax2, r, h);
            return Err(OccError::Runtime("BRepPrimAPI_MakeCylinder disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let body = make_cylinder([0.0, 0.0, 0.0], r, h)
            .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeCylinder::new: {e}")))?;
        let body = transform_body_to_ax2(body, ax2)?;
        Ok(Self {
            shape: TopoDS_Shape::from_solidcore_body(body)?,
        })
        }
    }

    pub fn new_angle(ax2: &gp_Ax2, r: f64, h: f64, angle: f64) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (ax2, r, h, angle);
            return Err(OccError::Runtime("BRepPrimAPI_MakeCylinder disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        if !angle.is_finite() || angle <= 0.0 {
            return Err(OccError::Runtime(format!(
                "BRepPrimAPI_MakeCylinder::new_angle: invalid angle {angle}"
            )));
        }
        if angle >= TAU - 1e-9 {
            return Self::new(ax2, r, h);
        }
        let p_start = [r, 0.0, 0.0];
        let p_end = [r * angle.cos(), r * angle.sin(), 0.0];
        let profile = vec![
            SweepCurve::Line {
                start: [0.0, 0.0, 0.0],
                end: p_start,
            },
            SweepCurve::Arc {
                center: [0.0, 0.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                reference: [1.0, 0.0, 0.0],
                radius: r,
                start: 0.0,
                end: angle,
            },
            SweepCurve::Line {
                start: p_end,
                end: [0.0, 0.0, 0.0],
            },
        ];
        let body = sweep::extrude(
            &profile,
            [0.0, 0.0, 1.0],
            h,
            0.0,
            DraftCorner::Curvature,
            true,
        )
        .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeCylinder::new_angle: {e}")))?;
        let body = transform_body_to_ax2(body, ax2)?;
        Ok(Self {
            shape: TopoDS_Shape::from_solidcore_body(body)?,
        })
        }
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        Ok(self.shape.clone())
    }
}

// ---------------------------------------------------------------------------
// BRepPrimAPI_MakeCone
// ---------------------------------------------------------------------------

pub struct BRepPrimAPI_MakeCone {
    shape: TopoDS_Shape,
}

impl BRepPrimAPI_MakeCone {
    pub fn new(ax2: &gp_Ax2, r1: f64, r2: f64, h: f64) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (ax2, r1, r2, h);
            return Err(OccError::Runtime("BRepPrimAPI_MakeCone disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        if !(r1.is_finite() && r2.is_finite() && h.is_finite() && r1 >= 0.0 && r2 >= 0.0 && h > 0.0)
        {
            return Err(OccError::Runtime(format!(
                "BRepPrimAPI_MakeCone::new: invalid params r1={r1}, r2={r2}, h={h}"
            )));
        }
        let body = if (r1 - r2).abs() <= 1e-12 {
            if r1 <= 1e-12 {
                return Err(OccError::Runtime(
                    "BRepPrimAPI_MakeCone::new: zero radii".into(),
                ));
            }
            make_cylinder([0.0, 0.0, 0.0], r1, h)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeCone cyl: {e}")))?
        } else if r1 <= 1e-12 {
            // SolidCore make_cone requires base_radius > 0; build inverted cone at z=0 and flip z -> h - z!
            let b = make_cone([0.0, 0.0, 0.0], r2, 0.0, h)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeCone inverted: {e}")))?;
            // Rigid 180-deg rotation around X axis followed by translation (0, 0, h):
            // (x, y, z) -> (x, -y, h - z), det = +1.
            let flip = gp_Trsf {
                m: [
                    [1.0, 0.0, 0.0, 0.0],
                    [0.0, -1.0, 0.0, 0.0],
                    [0.0, 0.0, -1.0, h],
                ],
            };
            b.transform(&flip.to_solidcore_matrix())
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeCone flip: {e}")))?;
            b
        } else {
            make_cone([0.0, 0.0, 0.0], r1, r2, h)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeCone::new: {e}")))?
        };
        let body = transform_body_to_ax2(body, ax2)?;
        Ok(Self {
            shape: TopoDS_Shape::from_solidcore_body(body)?,
        })
        }
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        Ok(self.shape.clone())
    }
}

// ---------------------------------------------------------------------------
// BRepPrimAPI_MakeRevol
// ---------------------------------------------------------------------------

pub struct BRepPrimAPI_MakeRevol {
    shape: Option<TopoDS_Shape>,
}

impl BRepPrimAPI_MakeRevol {
    pub fn new(shape: &TopoDS_Shape, ax1: &gp_Ax1, angle: f64, _copy: bool) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (shape, ax1, angle);
            return Err(OccError::Runtime("BRepPrimAPI_MakeRevol disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let origin = ax1.Location().as_array();
        let axis = ax1.Direction().as_array();
        let built = build_revol(shape, origin, axis, angle)?;
        Ok(Self { shape: Some(built) })
        }
    }

    pub fn new_full(shape: &TopoDS_Shape, ax1: &gp_Ax1, copy: bool) -> OccResult<Self> {
        Self::new(shape, ax1, TAU, copy)
    }

    pub fn Build(&mut self) -> OccResult<()> {
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.shape.is_some()
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        self.shape
            .clone()
            .ok_or_else(|| OccError::Runtime("BRepPrimAPI_MakeRevol::Shape: not done".into()))
    }
}

fn build_revol(
    shape: &TopoDS_Shape,
    origin: [f64; 3],
    axis: [f64; 3],
    angle: f64,
) -> OccResult<TopoDS_Shape> {
    let (angle_pos, axis_eff) = if angle < 0.0 {
        (-angle, [-axis[0], -axis[1], -axis[2]])
    } else {
        (angle, axis)
    };
    let angle_clamped = angle_pos.min(TAU);
    match &shape.kind {
        ShapeKind::Face { .. } | ShapeKind::StandaloneFace(_) => {
            let loops = face_to_sweep_loops(shape)?;
            let flat: Vec<SweepCurve> = loops.iter().flatten().cloned().collect();
            let body = match sweep::revolve(&flat, origin, axis_eff, angle_clamped, true) {
                Ok(b) => b,
                Err(_) if loops.len() > 1 => {
                    // Fallback for faces with holes: revolve outer loop and subtract revolved holes.
                    let mut outer = sweep::revolve(&loops[0], origin, axis_eff, angle_clamped, true)
                        .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeRevol outer: {e}")))?;
                    for hole in &loops[1..] {
                        if let Ok(hb) = sweep::revolve(hole, origin, axis_eff, angle_clamped, true) {
                            if let Ok(Some(cut)) = boolean(outer.copy().unwrap(), hb, BooleanOp::Subtract) {
                                outer = cut;
                            }
                        }
                    }
                    outer
                }
                Err(e) => {
                    return Err(OccError::Runtime(format!("BRepPrimAPI_MakeRevol: {e}")));
                }
            };
            TopoDS_Shape::from_solidcore_body(body)
        }
        ShapeKind::Wire { .. } | ShapeKind::StandaloneWire { .. } => {
            let curves = wire_to_sweep_curves(shape)?;
            let body = sweep::revolve(&curves, origin, axis_eff, angle_clamped, false)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeRevol wire: {e}")))?;
            TopoDS_Shape::from_solidcore_body(body)
        }
        ShapeKind::Edge { .. } | ShapeKind::StandaloneEdge(_) => {
            let curve = edge_to_sweep_curve(shape)?;
            let body = sweep::revolve(&[curve], origin, axis_eff, angle_clamped, false)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakeRevol edge: {e}")))?;
            TopoDS_Shape::from_solidcore_body(body)
        }
        ShapeKind::Compound { children, .. } => {
            let mut res = Vec::new();
            for ch in children {
                let placed = TopoDS_Shape {
                    kind: ch.kind.clone(),
                    location: shape.location.Multiplied(&ch.location),
                    orientation: ch.orientation,
                };
                res.push(build_revol(&placed, origin, axis_eff, angle_clamped)?);
            }
            Ok(TopoDS_Shape::from_compound(res))
        }
        _ => Err(OccError::Runtime(format!(
            "BRepPrimAPI_MakeRevol: unsupported shape {:?}",
            shape.ShapeType()
        ))),
    }
}

// ---------------------------------------------------------------------------
// BRepPrimAPI_MakePrism
// ---------------------------------------------------------------------------

pub struct BRepPrimAPI_MakePrism {
    shape: Option<TopoDS_Shape>,
}

impl BRepPrimAPI_MakePrism {
    pub fn new(shape: &TopoDS_Shape, vec: &gp_Vec, _copy: bool) -> OccResult<Self> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = (shape, vec);
            return Err(OccError::Runtime("BRepPrimAPI_MakePrism disabled without solid-modeling".into()));
        }
        #[cfg(feature = "solid-modeling")]
        {
        let v = vec.as_array();
        let dist = v3_norm(v);
        if !dist.is_finite() || dist <= 1e-12 {
            return Err(OccError::Runtime(
                "BRepPrimAPI_MakePrism::new: zero extrusion vector".into(),
            ));
        }
        let dir = [v[0] / dist, v[1] / dist, v[2] / dist];
        let built = build_prism(shape, dir, dist)?;
        Ok(Self { shape: Some(built) })
        }
    }

    pub fn Build(&mut self) -> OccResult<()> {
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.shape.is_some()
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        self.shape
            .clone()
            .ok_or_else(|| OccError::Runtime("BRepPrimAPI_MakePrism::Shape: not done".into()))
    }
}

fn build_prism(shape: &TopoDS_Shape, dir: [f64; 3], dist: f64) -> OccResult<TopoDS_Shape> {
    match &shape.kind {
        ShapeKind::Face { .. } | ShapeKind::StandaloneFace(_) => {
            let loops = face_to_sweep_loops(shape)?;
            let flat: Vec<SweepCurve> = loops.iter().flatten().cloned().collect();
            let body = match sweep::extrude(&flat, dir, dist, 0.0, DraftCorner::Curvature, true) {
                Ok(b) => b,
                Err(_) if loops.len() > 1 => {
                    let mut outer = sweep::extrude(
                        &loops[0],
                        dir,
                        dist,
                        0.0,
                        DraftCorner::Curvature,
                        true,
                    )
                    .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakePrism outer: {e}")))?;
                    for hole in &loops[1..] {
                        if let Ok(hb) =
                            sweep::extrude(hole, dir, dist, 0.0, DraftCorner::Curvature, true)
                        {
                            if let Ok(Some(cut)) =
                                boolean(outer.copy().unwrap(), hb, BooleanOp::Subtract)
                            {
                                outer = cut;
                            }
                        }
                    }
                    outer
                }
                Err(e) => {
                    return Err(OccError::Runtime(format!("BRepPrimAPI_MakePrism: {e}")));
                }
            };
            TopoDS_Shape::from_solidcore_body(body)
        }
        ShapeKind::Wire { .. } | ShapeKind::StandaloneWire { .. } => {
            let curves = wire_to_sweep_curves(shape)?;
            let body = sweep::extrude(&curves, dir, dist, 0.0, DraftCorner::Curvature, false)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakePrism wire: {e}")))?;
            TopoDS_Shape::from_solidcore_body(body)
        }
        ShapeKind::Edge { .. } | ShapeKind::StandaloneEdge(_) => {
            let curve = edge_to_sweep_curve(shape)?;
            let body = sweep::extrude(&[curve], dir, dist, 0.0, DraftCorner::Curvature, false)
                .map_err(|e| OccError::Runtime(format!("BRepPrimAPI_MakePrism edge: {e}")))?;
            TopoDS_Shape::from_solidcore_body(body)
        }
        ShapeKind::Compound { children, .. } => {
            let mut res = Vec::new();
            for ch in children {
                let placed = TopoDS_Shape {
                    kind: ch.kind.clone(),
                    location: shape.location.Multiplied(&ch.location),
                    orientation: ch.orientation,
                };
                res.push(build_prism(&placed, dir, dist)?);
            }
            Ok(TopoDS_Shape::from_compound(res))
        }
        _ => Err(OccError::Runtime(format!(
            "BRepPrimAPI_MakePrism: unsupported shape {:?}",
            shape.ShapeType()
        ))),
    }
}
