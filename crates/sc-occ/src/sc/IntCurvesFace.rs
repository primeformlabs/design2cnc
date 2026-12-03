//! Pure-Rust SolidCore implementation of `OCC.Core.IntCurvesFace` (`IntCurvesFace_ShapeIntersector`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{occ_or_panic, OccError, OccResult};
use crate::sc::gp::{gp_Lin, gp_Pnt, gp_Trsf, v3_cross, v3_dot, v3_norm, v3_sub};
use crate::sc::TopAbs::TopAbs_FACE;
use crate::sc::TopExp::topexp;
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Face, TopoDS_Shape};
use solidcore_record::brep::Surface;
use std::sync::Arc;

struct LoadedFace {
    shape: TopoDS_Face,
    body: Arc<ShapeBody>,
    face_idx: usize,
    loc: TopLoc_Location,
    inv_trsf: Option<gp_Trsf>,
}

struct Hit {
    w: f64,
    u: f64,
    v: f64,
    pnt: [f64; 3],
    face: TopoDS_Face,
}

pub struct IntCurvesFace_ShapeIntersector {
    loaded: Vec<LoadedFace>,
    tol: f64,
    done: bool,
    hits: Vec<Hit>,
}

impl Default for IntCurvesFace_ShapeIntersector {
    fn default() -> Self {
        Self::new()
    }
}

impl IntCurvesFace_ShapeIntersector {
    pub fn new() -> Self {
        Self {
            loaded: Vec::new(),
            tol: 1e-7,
            done: false,
            hits: Vec::new(),
        }
    }

    pub fn Load(&mut self, shape: &TopoDS_Shape, tol: f64) -> OccResult<()> {
        self.loaded.clear();
        self.hits.clear();
        self.done = false;
        self.tol = if tol.is_finite() && tol > 0.0 {
            tol
        } else {
            1e-7
        };
        let mut face_map = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(shape, TopAbs_FACE, &mut face_map)?;
        for i in 1..=face_map.Size() {
            let f = face_map.FindKey(i)?;
            if let ShapeKind::Face { body, face_idx } = &f.kind {
                let inv_trsf = if f.location.IsIdentity() {
                    None
                } else {
                    Some(f.location.Transformation().Inverted()?)
                };
                self.loaded.push(LoadedFace {
                    shape: f.clone(),
                    body: Arc::clone(body),
                    face_idx: *face_idx,
                    loc: f.location,
                    inv_trsf,
                });
            }
        }
        Ok(())
    }

    pub fn Perform(&mut self, lin: &gp_Lin, pinf: f64, psup: f64) -> OccResult<()> {
        self.hits.clear();
        self.done = false;
        let orig = lin.Location().as_array();
        let dir = lin.Direction().as_array();
        let (w_lo, w_hi) = if pinf <= psup {
            (pinf, psup)
        } else {
            (psup, pinf)
        };
        let pad = self.tol.max(1e-7);

        for lf in &self.loaded {
            let (local_o, local_d) = match &lf.inv_trsf {
                Some(inv) => (inv.apply_point(orig), inv.apply_vec(dir)),
                None => (orig, dir),
            };
            let d_len = v3_norm(local_d);
            if d_len <= 1e-15 {
                continue;
            }
            let (sc_body, order) = lf.body.body_and_order()?;
            let Ok(line_hits) = sc_body.face_line_hits(order, lf.face_idx, local_o, local_d) else {
                continue;
            };
            let surface = &lf.body.brep.faces[lf.face_idx].surface;
            for h in line_hits {
                // SolidCore `face_line_hits` parameter is along unit(local_d); convert back to `lin` parameter `w`.
                let w = h.parameter / d_len;
                if w < w_lo - pad || w > w_hi + pad {
                    continue;
                }
                let p_world = if lf.loc.IsIdentity() {
                    h.point
                } else {
                    lf.loc.Transformation().apply_point(h.point)
                };
                let [u, v] = analytic_uv_or_raw(surface, h.point, h.uv);
                self.hits.push(Hit {
                    w,
                    u,
                    v,
                    pnt: p_world,
                    face: lf.shape.clone(),
                });
            }
        }

        self.hits.sort_by(|a, b| a.w.total_cmp(&b.w));
        self.done = true;
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn NbPnt(&self) -> i32 {
        self.hits.len() as i32
    }

    fn hit(&self, idx: i32, who: &str) -> OccResult<&Hit> {
        let i = usize::try_from(idx - 1)
            .map_err(|_| OccError::Runtime(format!("{who}: invalid index {idx}")))?;
        self.hits
            .get(i)
            .ok_or_else(|| OccError::Runtime(format!("{who}: index {idx} out of range")))
    }

    pub fn Pnt(&self, idx: i32) -> OccResult<gp_Pnt> {
        Ok(gp_Pnt::from_array(
            self.hit(idx, "IntCurvesFace_ShapeIntersector::Pnt")?.pnt,
        ))
    }

    pub fn UParameter(&self, idx: i32) -> f64 {
        occ_or_panic(
            self.try_UParameter(idx),
            "IntCurvesFace_ShapeIntersector::UParameter",
        )
    }

    pub fn try_UParameter(&self, idx: i32) -> OccResult<f64> {
        Ok(self
            .hit(idx, "IntCurvesFace_ShapeIntersector::UParameter")?
            .u)
    }

    pub fn VParameter(&self, idx: i32) -> f64 {
        occ_or_panic(
            self.try_VParameter(idx),
            "IntCurvesFace_ShapeIntersector::VParameter",
        )
    }

    pub fn try_VParameter(&self, idx: i32) -> OccResult<f64> {
        Ok(self
            .hit(idx, "IntCurvesFace_ShapeIntersector::VParameter")?
            .v)
    }

    pub fn WParameter(&self, idx: i32) -> f64 {
        occ_or_panic(
            self.try_WParameter(idx),
            "IntCurvesFace_ShapeIntersector::WParameter",
        )
    }

    pub fn try_WParameter(&self, idx: i32) -> OccResult<f64> {
        Ok(self
            .hit(idx, "IntCurvesFace_ShapeIntersector::WParameter")?
            .w)
    }

    pub fn Face(&self, idx: i32) -> OccResult<TopoDS_Face> {
        Ok(self
            .hit(idx, "IntCurvesFace_ShapeIntersector::Face")?
            .face
            .clone())
    }
}

/// Convert a 3D hit point on an analytic surface to OCCT's `(u, v)` convention (radians / axial),
/// falling back to the kernel's raw `uv` for spline/general surfaces.
fn analytic_uv_or_raw(surface: &Surface, p: [f64; 3], raw_uv: [f64; 2]) -> [f64; 2] {
    match surface {
        Surface::Plane {
            origin,
            u_axis,
            v_axis,
        } => {
            let d = v3_sub(p, *origin);
            let ul2 = v3_dot(*u_axis, *u_axis).max(1e-30);
            let vl2 = v3_dot(*v_axis, *v_axis).max(1e-30);
            [v3_dot(d, *u_axis) / ul2, v3_dot(d, *v_axis) / vl2]
        }
        Surface::Cylinder { frame, .. } => {
            let z = unit_z(frame.x_axis, frame.y_axis);
            let d = v3_sub(p, frame.origin);
            let u = v3_dot(d, frame.y_axis)
                .atan2(v3_dot(d, frame.x_axis))
                .rem_euclid(std::f64::consts::TAU);
            let v = v3_dot(d, z);
            [u, v]
        }
        Surface::Cone {
            frame, half_angle, ..
        } => {
            let z = unit_z(frame.x_axis, frame.y_axis);
            let d = v3_sub(p, frame.origin);
            let u = v3_dot(d, frame.y_axis)
                .atan2(v3_dot(d, frame.x_axis))
                .rem_euclid(std::f64::consts::TAU);
            let v = v3_dot(d, z) / half_angle.cos().max(1e-12);
            [u, v]
        }
        Surface::Sphere { frame, .. } => {
            let z = unit_z(frame.x_axis, frame.y_axis);
            let d = v3_sub(p, frame.origin);
            let x = v3_dot(d, frame.x_axis);
            let y = v3_dot(d, frame.y_axis);
            let h = v3_dot(d, z);
            let u = y.atan2(x).rem_euclid(std::f64::consts::TAU);
            let v = h.atan2(x.hypot(y));
            [u, v]
        }
        Surface::Torus {
            frame,
            major_radius,
            ..
        } => {
            let z = unit_z(frame.x_axis, frame.y_axis);
            let d = v3_sub(p, frame.origin);
            let x = v3_dot(d, frame.x_axis);
            let y = v3_dot(d, frame.y_axis);
            let h = v3_dot(d, z);
            let u = y.atan2(x).rem_euclid(std::f64::consts::TAU);
            let v = h.atan2(x.hypot(y) - major_radius).rem_euclid(std::f64::consts::TAU);
            [u, v]
        }
        _ => raw_uv,
    }
}

fn unit_z(x: [f64; 3], y: [f64; 3]) -> [f64; 3] {
    let c = v3_cross(x, y);
    let n = v3_norm(c);
    if n > 1e-15 {
        [c[0] / n, c[1] / n, c[2] / n]
    } else {
        [0.0, 0.0, 1.0]
    }
}
