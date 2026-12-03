//! Pure-Rust `OCC.Core.BRepLib` (`breplib`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::gp::{v3_dot, v3_sub};
use crate::sc::TopoDS::{ShapeKind, TopoDS_Edge, TopoDS_Face, TopoDS_Shape, TopoDS_Solid};
use solidcore_record::brep::{Curve, Curve2, Surface};

pub struct breplib;

impl breplib {
    /// SolidCore edges always carry 3D curves; this is a successful no-op.
    pub fn BuildCurve3d(_edge: &TopoDS_Edge, _tol: f64) -> OccResult<bool> {
        Ok(true)
    }

    /// SolidCore shapes always carry 3D curves on all edges; this is a successful no-op.
    pub fn BuildCurves3d(_shape: &TopoDS_Shape, _tol: f64) -> OccResult<bool> {
        Ok(true)
    }

    /// Build a 2D pcurve for a standalone edge projected onto a planar face.
    pub fn BuildPCurveForEdgeOnPlane(edge: &TopoDS_Edge, face: &TopoDS_Face) -> OccResult<()> {
        let ShapeKind::StandaloneEdge(e) = &edge.kind else {
            // SolidCore Body edges already carry pcurves on their faces.
            return Ok(());
        };
        let Ok((surface, _, _)) = face.face_surface_and_domain() else {
            return Ok(());
        };
        let (origin, u_axis, v_axis) = match surface {
            Surface::Plane {
                origin,
                u_axis,
                v_axis,
            } => (origin, u_axis, v_axis),
            Surface::PlaneThrough {
                origin,
                u_point,
                v_point,
            } => (origin, v3_sub(u_point, origin), v3_sub(v_point, origin)),
            _ => return Ok(()),
        };
        let proj = |p: [f64; 3]| -> [f64; 2] {
            let d = v3_sub(p, origin);
            [v3_dot(d, u_axis), v3_dot(d, v_axis)]
        };
        let [t0, t1] = e.interval;
        let pcurve = match &e.curve {
            Curve::Line { start, end } => Curve2::Spline {
                knots: vec![t0, t0, t1, t1],
                points: vec![proj(*start), proj(*end)],
            },
            _ => {
                // Sample curve into a piecewise-linear 2D spline fallback.
                let kcurve = solidcore_convert::curve(&e.curve).ok();
                let eval = kcurve.and_then(|kc| solidcore::eval::CurveEval::new(&kc).ok());
                let n = 16usize;
                let mut pts = Vec::with_capacity(n + 1);
                let mut knots = Vec::with_capacity(n + 3);
                knots.push(t0);
                for i in 0..=n {
                    let t = t0 + (t1 - t0) * (i as f64 / n as f64);
                    knots.push(t);
                    let p = eval
                        .as_ref()
                        .and_then(|ev| ev.point(t))
                        .map_or([0.0; 3], |v| [v.x, v.y, v.z]);
                    pts.push(proj(p));
                }
                knots.push(t1);
                Curve2::Spline { knots, points: pts }
            }
        };
        let mut guard = e.pcurves.lock().unwrap_or_else(|err| err.into_inner());
        guard.insert(face.tshape_id(), (pcurve, t0, t1));
        Ok(())
    }

    /// Orient a closed solid outward (SolidCore solids imported/built via `Body` are already oriented outward).
    pub fn OrientClosedSolid(solid: &mut TopoDS_Solid) -> OccResult<bool> {
        if let ShapeKind::Solid { body, .. } = &solid.kind {
            if let Ok((kbody, _)) = body.body_and_order() {
                if let Ok(vol) = kbody.volume(1e-5) {
                    if vol < 0.0 {
                        *solid = solid.Reversed();
                    }
                }
            }
            return Ok(true);
        }
        Ok(false)
    }
}
