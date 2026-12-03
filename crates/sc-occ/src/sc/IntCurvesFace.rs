//! Pure-Rust SolidCore implementation of `OCC.Core.IntCurvesFace` (`IntCurvesFace_ShapeIntersector`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{occ_or_panic, OccError, OccResult};
use crate::sc::gp::{gp_Lin, gp_Pnt, gp_Trsf, v3_cross, v3_dot, v3_norm, v3_sub};
use crate::sc::TopAbs::TopAbs_FACE;
use crate::sc::TopExp::topexp;
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Face, TopoDS_Shape};
use solidcore::query::api_queries::face_bounding_box;
use solidcore::{Brep as KernelBrep, FaceId, Kernel, Point3, Vec3};
use solidcore_convert::brep::{to_kernel, Order as KernelOrder};
use solidcore_record::brep::Surface;
use std::collections::HashMap;
use std::sync::Arc;

struct CachedBody {
    brep: KernelBrep,
    order: KernelOrder,
}

struct LoadedFace {
    shape: TopoDS_Face,
    body: Arc<ShapeBody>,
    cached_body_idx: Option<usize>,
    face_id: Option<FaceId>,
    face_idx: usize,
    loc: TopLoc_Location,
    inv_trsf: Option<gp_Trsf>,
    local_aabb: Option<([f64; 3], [f64; 3])>,
    aabb_margin: f64,
}

struct Hit {
    w: f64,
    u: f64,
    v: f64,
    pnt: [f64; 3],
    face: TopoDS_Face,
}

pub struct IntCurvesFace_ShapeIntersector {
    kernel: Kernel,
    bodies: Vec<CachedBody>,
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
            kernel: Kernel::default(),
            bodies: Vec::new(),
            loaded: Vec::new(),
            tol: 1e-7,
            done: false,
            hits: Vec::new(),
        }
    }

    pub fn Load(&mut self, shape: &TopoDS_Shape, tol: f64) -> OccResult<()> {
        self.bodies.clear();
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
        let mut body_slots: HashMap<u64, Option<usize>> = HashMap::new();
        for i in 1..=face_map.Size() {
            let f = face_map.FindKey(i)?;
            if let ShapeKind::Face { body, face_idx } = &f.kind {
                let inv_trsf = if f.location.IsIdentity() {
                    None
                } else {
                    Some(f.location.Transformation().Inverted()?)
                };
                let cached_body_idx = *body_slots.entry(body.body_id).or_insert_with(|| {
                    to_kernel(&mut self.kernel, &body.brep, true)
                        .or_else(|_| to_kernel(&mut self.kernel, &body.brep, false))
                        .ok()
                        .map(|(brep, order)| {
                            let idx = self.bodies.len();
                            self.bodies.push(CachedBody { brep, order });
                            idx
                        })
                });
                let face_id = cached_body_idx
                    .and_then(|bi| self.bodies[bi].order.faces.get(*face_idx).copied());
                let local_aabb = match (cached_body_idx, face_id) {
                    (Some(bi), Some(fid)) => {
                        face_bounding_box(&self.kernel, &self.bodies[bi].brep, fid, true)
                            .ok()
                            .and_then(|ext| {
                                let lo = ext.min();
                                let hi = ext.max();
                                let bmin = [lo.x, lo.y, lo.z];
                                let bmax = [hi.x, hi.y, hi.z];
                                if bmin.iter().all(|v| v.is_finite())
                                    && bmax.iter().all(|v| v.is_finite())
                                    && bmin[0] <= bmax[0]
                                    && bmin[1] <= bmax[1]
                                    && bmin[2] <= bmax[2]
                                {
                                    Some((bmin, bmax))
                                } else {
                                    None
                                }
                            })
                    }
                    _ => None,
                };
                let aabb_margin = body.brep.tolerance.max(self.tol).max(1e-3);
                self.loaded.push(LoadedFace {
                    shape: f.clone(),
                    body: Arc::clone(body),
                    cached_body_idx,
                    face_id,
                    face_idx: *face_idx,
                    loc: f.location,
                    inv_trsf,
                    local_aabb,
                    aabb_margin,
                });
            }
        }
        Ok(())
    }

    /// Retain only loaded faces whose world-space AABB overlaps `[bounds_min, bounds_max]`
    /// (plus any face whose 0-based record index is in `always_keep_face_indices`).
    /// Faces with unknown AABBs are conservatively kept.
    pub fn retain_faces_in_world_bounds(
        &mut self,
        bounds_min: [f64; 3],
        bounds_max: [f64; 3],
        always_keep_face_indices: &std::collections::BTreeSet<i64>,
    ) {
        self.loaded.retain(|lf| {
            if always_keep_face_indices.contains(&(lf.face_idx as i64)) {
                return true;
            }
            let Some((bmin, bmax)) = lf.local_aabb else {
                return true;
            };
            let (wmin, wmax) = if lf.loc.IsIdentity() {
                (bmin, bmax)
            } else {
                let trsf = lf.loc.Transformation();
                let mut lo = [f64::INFINITY; 3];
                let mut hi = [f64::NEG_INFINITY; 3];
                for sx in [bmin[0], bmax[0]] {
                    for sy in [bmin[1], bmax[1]] {
                        for sz in [bmin[2], bmax[2]] {
                            let p = trsf.apply_point([sx, sy, sz]);
                            for k in 0..3 {
                                lo[k] = lo[k].min(p[k]);
                                hi[k] = hi[k].max(p[k]);
                            }
                        }
                    }
                }
                (lo, hi)
            };
            let m = lf.aabb_margin;
            wmin[0] - m <= bounds_max[0]
                && wmax[0] + m >= bounds_min[0]
                && wmin[1] - m <= bounds_max[1]
                && wmax[1] + m >= bounds_min[1]
                && wmin[2] - m <= bounds_max[2]
                && wmax[2] + m >= bounds_min[2]
        });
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
            let unit_d = [
                local_d[0] / d_len,
                local_d[1] / d_len,
                local_d[2] / d_len,
            ];
            let t_lo = if w_lo.is_finite() {
                (w_lo - pad) * d_len
            } else {
                f64::NEG_INFINITY
            };
            let t_hi = if w_hi.is_finite() {
                (w_hi + pad) * d_len
            } else {
                f64::INFINITY
            };
            if let Some((bmin, bmax)) = lf.local_aabb {
                if !ray_aabb_intersects(
                    local_o,
                    unit_d,
                    t_lo,
                    t_hi,
                    bmin,
                    bmax,
                    lf.aabb_margin.max(pad),
                ) {
                    continue;
                }
            }

            let surface = &lf.body.brep.faces[lf.face_idx].surface;
            if let (Some(bi), Some(fid)) = (lf.cached_body_idx, lf.face_id) {
                let Ok(line_hits) = solidcore::query::face_line_hits(
                    &self.kernel,
                    &mut self.bodies[bi].brep,
                    fid,
                    Point3::new(local_o[0], local_o[1], local_o[2]),
                    Vec3::new(unit_d[0], unit_d[1], unit_d[2]),
                ) else {
                    continue;
                };
                for h in line_hits {
                    let w = h.parameter / d_len;
                    if w < w_lo - pad || w > w_hi + pad {
                        continue;
                    }
                    let pt = [h.point.x, h.point.y, h.point.z];
                    let p_world = if lf.loc.IsIdentity() {
                        pt
                    } else {
                        lf.loc.Transformation().apply_point(pt)
                    };
                    let [u, v] = analytic_uv_or_raw(surface, pt, [h.uv.x, h.uv.y]);
                    self.hits.push(Hit {
                        w,
                        u,
                        v,
                        pnt: p_world,
                        face: lf.shape.clone(),
                    });
                }
            } else {
                let (sc_body, order) = lf.body.body_and_order()?;
                let Ok(line_hits) = sc_body.face_line_hits(order, lf.face_idx, local_o, local_d)
                else {
                    continue;
                };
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

/// Conservative Kay-Kajiya ray-segment vs. AABB slab intersection test in face-local coordinates.
fn ray_aabb_intersects(
    o: [f64; 3],
    unit_d: [f64; 3],
    t_lo: f64,
    t_hi: f64,
    min: [f64; 3],
    max: [f64; 3],
    margin: f64,
) -> bool {
    let mut tmin = t_lo;
    let mut tmax = t_hi;
    for axis in 0..3 {
        let lo = min[axis] - margin;
        let hi = max[axis] + margin;
        let da = unit_d[axis];
        if da.abs() < 1e-15 {
            if o[axis] < lo || o[axis] > hi {
                return false;
            }
        } else {
            let inv = 1.0 / da;
            let mut t0 = (lo - o[axis]) * inv;
            let mut t1 = (hi - o[axis]) * inv;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
            }
            if t0 > tmin {
                tmin = t0;
            }
            if t1 < tmax {
                tmax = t1;
            }
            if tmin > tmax {
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sc::gp::{gp_Ax2, gp_Dir, gp_Pnt, gp_Vec};
    use crate::sc::BRepPrimAPI::BRepPrimAPI_MakeCylinder;

    #[test]
    fn ray_aabb_culling_and_single_brep_hits_match_cylinder_geometry() {
        let ax = gp_Ax2::new(
            &gp_Pnt::new(0.0, 0.0, 0.0),
            &gp_Dir::new(0.0, 0.0, 1.0).unwrap(),
        )
        .unwrap();
        let mut cyl = BRepPrimAPI_MakeCylinder::new(&ax, 10.0, 25.0).unwrap();
        let shape = cyl.Shape().unwrap();

        let mut isec = IntCurvesFace_ShapeIntersector::new();
        isec.Load(&shape, 1e-7).unwrap();
        assert_eq!(isec.bodies.len(), 1, "should cache one owned kernel Brep per body");
        assert!(isec.loaded.iter().all(|lf| lf.local_aabb.is_some()));

        // Radial ray from axis at z = 12.5 along +X should hit cylindrical wall at w = 10.0.
        let lin = gp_Lin::new(&gp_Pnt::new(0.0, 0.0, 12.5), &gp_Dir::new(1.0, 0.0, 0.0).unwrap());
        isec.Perform(&lin, 0.0, 20.0).unwrap();
        assert!(isec.IsDone());
        assert_eq!(isec.NbPnt(), 1);
        let w = isec.WParameter(1);
        assert!((w - 10.0).abs() < 1e-6, "expected w=10.0, got {w}");
        let p = isec.Pnt(1).unwrap();
        assert!((p.X() - 10.0).abs() < 1e-6 && p.Y().abs() < 1e-6 && (p.Z() - 12.5).abs() < 1e-6);

        // Full infinite ray should hit both -X and +X walls (w = -10 and +10).
        isec.Perform(&lin, -100.0, 100.0).unwrap();
        assert_eq!(isec.NbPnt(), 2);
        assert!((isec.WParameter(1) - (-10.0)).abs() < 1e-6);
        assert!((isec.WParameter(2) - 10.0).abs() < 1e-6);

        // Ray outside cylinder Z range (z = 40.0) should be culled by AABB and return 0 hits.
        let miss = gp_Lin::new(&gp_Pnt::new(0.0, 0.0, 40.0), &gp_Dir::new(1.0, 0.0, 0.0).unwrap());
        isec.Perform(&miss, -100.0, 100.0).unwrap();
        assert_eq!(isec.NbPnt(), 0);

        // Ray whose [pinf, psup] stops short of wall (w in [0, 5]) should return 0 hits.
        isec.Perform(&lin, 0.0, 5.0).unwrap();
        assert_eq!(isec.NbPnt(), 0);

        // Translated shape should return exact world coordinates.
        let mut trsf = gp_Trsf::new();
        trsf.SetTranslation(&gp_Vec::new(5.0, -3.0, 10.0)).unwrap();
        let moved = shape.Located(&TopLoc_Location::from_trsf(&trsf));
        let mut isec_moved = IntCurvesFace_ShapeIntersector::new();
        isec_moved.Load(&moved, 1e-7).unwrap();
        let lin_moved =
            gp_Lin::new(&gp_Pnt::new(5.0, -3.0, 22.5), &gp_Dir::new(1.0, 0.0, 0.0).unwrap());
        isec_moved.Perform(&lin_moved, 0.0, 20.0).unwrap();
        assert_eq!(isec_moved.NbPnt(), 1);
        let pm = isec_moved.Pnt(1).unwrap();
        assert!((pm.X() - 15.0).abs() < 1e-6 && (pm.Y() + 3.0).abs() < 1e-6 && (pm.Z() - 22.5).abs() < 1e-6);
    }
}
