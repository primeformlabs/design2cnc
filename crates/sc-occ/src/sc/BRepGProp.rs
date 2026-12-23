//! Pure-Rust SolidCore implementation of `OCC.Core.BRepGProp` (`brepgprop`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pnt, gp_Trsf, gp_Vec, v3_cross, v3_dot, v3_norm, v3_sub};
use crate::sc::BRepAdaptor::BRepAdaptor_Surface;
use crate::sc::GProp::GProp_GProps;
use crate::sc::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED};
use crate::sc::TopExp::topexp;
use crate::sc::TopLoc::TopLoc_Location;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Face, TopoDS_Shape};
use solidcore::eval::CurveEval;
use solidcore::mass::integrator::properties::{
    face_area as kernel_face_area, face_centroid as kernel_face_centroid,
};
use solidcore::Kernel;
use solidcore_record::brep::{Curve, Surface};
use std::collections::HashSet;

const DEFAULT_ACCURACY: f64 = 1e-7;

pub struct brepgprop;

impl brepgprop {
    pub fn VolumeProperties(shape: &TopoDS_Shape, props: &mut GProp_GProps) -> OccResult<()> {
        Self::VolumeProperties_with(shape, props, false)
    }

    pub fn VolumeProperties_with(
        shape: &TopoDS_Shape,
        props: &mut GProp_GProps,
        only_closed: bool,
    ) -> OccResult<()> {
        let _ = Self::VolumeProperties_eps(shape, props, DEFAULT_ACCURACY, only_closed, false)?;
        Ok(())
    }

    pub fn VolumeProperties_eps(
        shape: &TopoDS_Shape,
        props: &mut GProp_GProps,
        eps: f64,
        only_closed: bool,
        _skip_shared: bool,
    ) -> OccResult<f64> {
        *props = GProp_GProps::new();
        if shape.IsNull() {
            return Ok(0.0);
        }
        let accuracy = if eps.is_finite() && eps > 0.0 {
            eps.clamp(1e-8, 1e-1)
        } else {
            DEFAULT_ACCURACY
        };
        let mut bodies = Vec::new();
        shape.collect_bodies(&mut bodies);
        let mut seen: HashSet<(u64, [i64; 12])> = HashSet::new();
        let coarse_accuracy = (accuracy * 100.0).clamp(1e-6, 1e-2);
        let mut total_vol = 0.0_f64;
        let mut total_abs_diff = 0.0_f64;
        for (body, loc) in bodies {
            if only_closed && !body.has_closed_solid() {
                continue;
            }
            let key = (body.body_id, loc_quantized(&loc));
            if !seen.insert(key) {
                continue;
            }
            if !body.has_closed_solid() {
                continue;
            }
            let target = if loc.IsIdentity() {
                body
            } else {
                body.transformed(&loc.Transformation())?
            };
            let (sc_body, _) = target.body_and_order()?;
            match sc_body.mass_properties(accuracy) {
                Ok(mp) => {
                    let vol = mp.volume.abs();
                    if vol.is_finite() && vol > 0.0 {
                        props.combine(vol, mp.centroid, mp.inertia_tensor());
                        total_vol += vol;
                        // Estimate actual achieved relative integration error (matching OCCT
                        // `BRepGProp::VolumeProperties(S, VProps, Eps)`): compare against a
                        // 100x coarser tolerance instead of returning the requested `eps` cap.
                        if coarse_accuracy > accuracy {
                            if let Ok(mp_coarse) = sc_body.mass_properties(coarse_accuracy) {
                                let coarse_vol = mp_coarse.volume.abs();
                                if coarse_vol.is_finite() {
                                    total_abs_diff += (vol - coarse_vol).abs();
                                }
                            }
                        }
                    }
                }
                Err(e) => {
                    // SolidCore's `mass_properties` divides by volume for centroid/inertia and
                    // errors with "nonpositive mass or volume" on degenerate zero-thickness slivers
                    // (e.g. a boolean `common` of a grazing cutter tangent to a part face). Real
                    // OCCT `BRepGProp::VolumeProperties` returns ~0 mass instead of throwing.
                    // Verify via `Body::volume` that the signed volume really is negligible
                    // (`<= 1e-6 mm^3`) so genuine inverted solids still fail closed.
                    let msg = e.to_string();
                    if msg.contains("nonpositive mass or volume") {
                        if let Ok(v) = sc_body.volume(accuracy) {
                            if v.is_finite() && v.abs() <= 1e-6 {
                                let vol = v.abs();
                                if vol > 0.0 {
                                    props.combine(vol, [0.0; 3], [[0.0; 3]; 3]);
                                    total_vol += vol;
                                }
                                continue;
                            }
                        }
                    }
                    return Err(OccError::Runtime(format!(
                        "brepgprop::VolumeProperties: {e}"
                    )));
                }
            }
        }
        let achieved_rel = if total_vol > 0.0 {
            total_abs_diff / total_vol
        } else {
            0.0
        };
        Ok(achieved_rel)
    }

    pub fn SurfaceProperties(shape: &TopoDS_Shape, props: &mut GProp_GProps) -> OccResult<()> {
        *props = GProp_GProps::new();
        if shape.IsNull() {
            return Ok(());
        }
        let mut face_map = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(shape, TopAbs_FACE, &mut face_map)?;
        for i in 1..=face_map.Size() {
            let face = face_map.FindKey(i)?;
            add_face_surface_props(&face, props)?;
        }
        Ok(())
    }

    pub fn LinearProperties(shape: &TopoDS_Shape, props: &mut GProp_GProps) -> OccResult<()> {
        *props = GProp_GProps::new();
        if shape.IsNull() {
            return Ok(());
        }
        let mut edge_map = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(shape, TopAbs_EDGE, &mut edge_map)?;
        for i in 1..=edge_map.Size() {
            let edge = edge_map.FindKey(i)?;
            add_edge_linear_props(&edge, props)?;
        }
        Ok(())
    }
}

/// Pure-Rust `BRepGProp_Face(face, IsUseSpan=False)`.
#[derive(Debug, Clone)]
pub struct BRepGProp_Face {
    surface: BRepAdaptor_Surface,
    reversed: bool,
}

impl BRepGProp_Face {
    /// `BRepGProp_Face(face)`.
    pub fn new(face: &TopoDS_Face) -> OccResult<Self> {
        Self::new_with_span(face, false)
    }

    /// `BRepGProp_Face(face, IsUseSpan)`.
    pub fn new_with_span(face: &TopoDS_Face, _is_use_span: bool) -> OccResult<Self> {
        let surface = BRepAdaptor_Surface::new(face)?;
        let reversed = face.Orientation() == TopAbs_REVERSED;
        Ok(Self { surface, reversed })
    }

    /// `BRepGProp_Face.Normal(u, v, P, VNor)`: evaluates surface point `p` and normal vector
    /// `vn = D1U x D1V` (negated when the face orientation is reversed; not normalized).
    pub fn Normal(&self, u: f64, v: f64, p: &mut gp_Pnt, vn: &mut gp_Vec) -> OccResult<()> {
        let mut d1u = gp_Vec::default();
        let mut d1v = gp_Vec::default();
        self.surface.D1(u, v, p, &mut d1u, &mut d1v)?;
        let mut n = v3_cross(d1u.as_array(), d1v.as_array());
        if self.reversed {
            n = [-n[0], -n[1], -n[2]];
        }
        *vn = gp_Vec::from_array(n);
        Ok(())
    }
}

fn loc_quantized(loc: &TopLoc_Location) -> [i64; 12] {
    let m = &loc.Transformation().m;
    let mut out = [0i64; 12];
    for r in 0..3 {
        for c in 0..4 {
            out[r * 4 + c] = (m[r][c] * 1e9).round() as i64;
        }
    }
    out
}

fn add_face_surface_props(face: &TopoDS_Shape, props: &mut GProp_GProps) -> OccResult<()> {
    let trsf = face.location.Transformation();
    let is_id = face.location.IsIdentity();
    let scale_area = if is_id {
        1.0
    } else {
        // For rigid transforms det == +-1; for uniform scale det^(2/3) scales area.
        let det = trsf.determinant().abs();
        if (det - 1.0).abs() < 1e-9 {
            1.0
        } else {
            det.powf(2.0 / 3.0)
        }
    };
    match &face.kind {
        ShapeKind::Face { body, face_idx } => {
            let cached = cached_face_surface_props(body)?;
            if let Some(Some((raw_area, raw_com))) = cached.get(*face_idx) {
                let area = raw_area.abs() * scale_area;
                let com = if is_id {
                    *raw_com
                } else {
                    trsf.apply_point(*raw_com)
                };
                if area.is_finite() && area > 0.0 {
                    props.combine(area, com, [[0.0; 3]; 3]);
                }
            }
            Ok(())
        }
        ShapeKind::StandaloneFace(f) => {
            if let Some((area, com)) = standalone_face_area_centroid(&f.surface, f.domain, &f.wires, &trsf, is_id) {
                if area > 0.0 {
                    props.combine(area, com, [[0.0; 3]; 3]);
                }
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

fn cached_face_surface_props(body: &ShapeBody) -> OccResult<&[Option<(f64, [f64; 3])>]> {
    if let Some(cached) = body.face_surface_props.get() {
        return Ok(cached.as_slice());
    }
    let (sc_body, order) = body.body_and_order()?;
    let (measure, measure_order) = sc_body
        .copy_with_order(order)
        .map_err(|e| OccError::Runtime(format!("BRepGProp copy_with_order: {e}")))?;
    let kernel = Kernel::default();
    let mut kb = measure.kernel();
    let id_trsf = gp_Trsf::new();
    let mut out = Vec::with_capacity(measure_order.faces.len());
    for (fi, &fid) in measure_order.faces.iter().enumerate() {
        let entry = match kernel_face_centroid(&kernel, &mut kb, fid, DEFAULT_ACCURACY) {
            Ok((area, pt)) if area.is_finite() && area.abs() > 0.0 && pt.x.is_finite() && pt.y.is_finite() && pt.z.is_finite() => {
                Some((area.abs(), [pt.x, pt.y, pt.z]))
            }
            _ => match kernel_face_area(&kernel, &mut kb, fid, DEFAULT_ACCURACY) {
                Ok(area) if area.is_finite() && area.abs() > 0.0 => {
                    let com = face_fallback_center(body, fi, &id_trsf, true);
                    Some((area.abs(), com))
                }
                _ => None,
            },
        };
        out.push(entry);
    }
    let _ = body.face_surface_props.set(out);
    Ok(body
        .face_surface_props
        .get()
        .map(Vec::as_slice)
        .unwrap_or(&[]))
}

fn face_fallback_center(body: &ShapeBody, face_idx: usize, trsf: &gp_Trsf, is_id: bool) -> [f64; 3] {
    if let Some(f) = body.brep.faces.get(face_idx) {
        let mut sum = [0.0; 3];
        let mut n = 0usize;
        for lp in &f.loops {
            if let solidcore_record::brep::Loop::Edges { edges } = lp {
                for oe in edges {
                    if let Some(e) = body.brep.edges.get(oe.edge as usize) {
                        if let Some(v) = body.brep.vertices.get(e.vertices[0] as usize) {
                            let p = if is_id { v.point } else { trsf.apply_point(v.point) };
                            sum[0] += p[0];
                            sum[1] += p[1];
                            sum[2] += p[2];
                            n += 1;
                        }
                    }
                }
            }
        }
        if n > 0 {
            return [sum[0] / n as f64, sum[1] / n as f64, sum[2] / n as f64];
        }
    }
    [0.0; 3]
}

fn standalone_face_area_centroid(
    surface: &Surface,
    domain: [[f64; 2]; 2],
    wires: &[TopoDS_Shape],
    trsf: &gp_Trsf,
    is_id: bool,
) -> Option<(f64, [f64; 3])> {
    if let Surface::Plane {
        origin,
        u_axis,
        v_axis,
    } = surface
    {
        if wires.is_empty() {
            let [[u0, u1], [v0, v1]] = domain;
            if u0.is_finite()
                && u1.is_finite()
                && v0.is_finite()
                && v1.is_finite()
                && (u1 - u0).abs() < 1e50
                && (v1 - v0).abs() < 1e50
            {
                let du = (u1 - u0).abs();
                let dv = (v1 - v0).abs();
                let ux = if is_id { *u_axis } else { trsf.apply_vec(*u_axis) };
                let vx = if is_id { *v_axis } else { trsf.apply_vec(*v_axis) };
                let area = du * dv * v3_norm(v3_cross(ux, vx));
                let um = 0.5 * (u0 + u1);
                let vm = 0.5 * (v0 + v1);
                let local = [
                    origin[0] + um * u_axis[0] + vm * v_axis[0],
                    origin[1] + um * u_axis[1] + vm * v_axis[1],
                    origin[2] + um * u_axis[2] + vm * v_axis[2],
                ];
                let com = if is_id { local } else { trsf.apply_point(local) };
                return Some((area, com));
            }
            return None;
        }
        // Planar polygon/curve loop area via Green's theorem in plane (u, v).
        let n_vec = v3_cross(*u_axis, *v_axis);
        let n_len = v3_norm(n_vec);
        if n_len <= 1e-15 {
            return None;
        }
        let u_len2 = v3_dot(*u_axis, *u_axis).max(1e-30);
        let v_len2 = v3_dot(*v_axis, *v_axis).max(1e-30);
        let mut total_area = 0.0_f64;
        let mut cx_acc = 0.0_f64;
        let mut cy_acc = 0.0_f64;
        for (idx, w) in wires.iter().enumerate() {
            let pts3 = sample_wire_points(w);
            if pts3.len() < 3 {
                continue;
            }
            let pts2: Vec<[f64; 2]> = pts3
                .iter()
                .map(|&p| {
                    let d = v3_sub(p, *origin);
                    [v3_dot(d, *u_axis) / u_len2, v3_dot(d, *v_axis) / v_len2]
                })
                .collect();
            let mut a2 = 0.0_f64;
            let mut cx = 0.0_f64;
            let mut cy = 0.0_f64;
            for k in 0..pts2.len() {
                let p0 = pts2[k];
                let p1 = pts2[(k + 1) % pts2.len()];
                let cross = p0[0] * p1[1] - p1[0] * p0[1];
                a2 += cross;
                cx += (p0[0] + p1[0]) * cross;
                cy += (p0[1] + p1[1]) * cross;
            }
            let signed_area = 0.5 * a2;
            let abs_a = signed_area.abs();
            if abs_a <= 1e-15 {
                continue;
            }
            let (lx, ly) = (cx / (3.0 * a2), cy / (3.0 * a2));
            let sign = if idx == 0 { 1.0 } else { -1.0 };
            total_area += sign * abs_a;
            cx_acc += sign * abs_a * lx;
            cy_acc += sign * abs_a * ly;
        }
        if total_area.abs() > 1e-15 {
            let lu = cx_acc / total_area;
            let lv = cy_acc / total_area;
            let local = [
                origin[0] + lu * u_axis[0] + lv * v_axis[0],
                origin[1] + lu * u_axis[1] + lv * v_axis[1],
                origin[2] + lu * u_axis[2] + lv * v_axis[2],
            ];
            let com = if is_id { local } else { trsf.apply_point(local) };
            let scale = if is_id {
                1.0
            } else {
                trsf.determinant().abs().powf(2.0 / 3.0)
            };
            return Some((total_area.abs() * n_len * scale, com));
        }
    }
    None
}

fn sample_wire_points(wire: &TopoDS_Shape) -> Vec<[f64; 3]> {
    let mut pts = Vec::new();
    let mut edge_map = TopTools_IndexedMapOfShape::new();
    if topexp::MapShapes(wire, TopAbs_EDGE, &mut edge_map).is_err() {
        return pts;
    }
    for i in 1..=edge_map.Size() {
        let Ok(edge) = edge_map.FindKey(i) else { continue };
        let Ok((curve, [t0, t1], nurbs)) = edge.edge_curve_and_interval() else {
            continue;
        };
        let rev = edge.Orientation() == TopAbs_REVERSED;
        let trsf = edge.location.Transformation();
        let is_id = edge.location.IsIdentity();
        let segs = match curve {
            Curve::Line { .. } => 1usize,
            Curve::Circle { .. } | Curve::Ellipse { .. } => 32usize,
            _ => 16usize,
        };
        let eval_curve = nurbs.as_ref().unwrap_or(&curve);
        if let Ok(kc) = solidcore_convert::curve(eval_curve) {
            if let Ok(ev) = CurveEval::new(&kc) {
                for s in 0..segs {
                    let frac = s as f64 / segs as f64;
                    let t = if rev {
                        t1 + (t0 - t1) * frac
                    } else {
                        t0 + (t1 - t0) * frac
                    };
                    if let Some(p) = ev.point(t) {
                        let xyz = if is_id {
                            [p.x, p.y, p.z]
                        } else {
                            trsf.apply_point([p.x, p.y, p.z])
                        };
                        pts.push(xyz);
                    }
                }
            }
        }
    }
    pts
}

fn add_edge_linear_props(edge: &TopoDS_Shape, props: &mut GProp_GProps) -> OccResult<()> {
    let trsf = edge.location.Transformation();
    let is_id = edge.location.IsIdentity();
    let scale_len = if is_id {
        1.0
    } else {
        let det = trsf.determinant().abs();
        if (det - 1.0).abs() < 1e-9 {
            1.0
        } else {
            det.cbrt()
        }
    };
    match &edge.kind {
        ShapeKind::Edge { body, edge_idx } => {
            if let Some(edge_rec) = body.brep.edges.get(*edge_idx) {
                if edge_rec.nurbs.is_none()
                    && matches!(edge_rec.curve, Curve::Line { .. } | Curve::Circle { .. })
                {
                    let (len, com) =
                        curve_length_and_centroid(&edge_rec.curve, edge_rec.interval, &trsf, is_id);
                    if len.is_finite() && len > 0.0 {
                        props.combine(len, com, [[0.0; 3]; 3]);
                    }
                    return Ok(());
                }
            }
            let (sc_body, order) = body.body_and_order()?;
            let len = sc_body
                .edge_length(order, *edge_idx, DEFAULT_ACCURACY)
                .map(|l| l.abs() * scale_len)
                .unwrap_or(0.0);
            if len.is_finite() && len > 0.0 {
                let mid = sc_body.edge_middle(order, *edge_idx).unwrap_or([0.0; 3]);
                let com = if is_id { mid } else { trsf.apply_point(mid) };
                props.combine(len, com, [[0.0; 3]; 3]);
            }
            Ok(())
        }
        ShapeKind::StandaloneEdge(e) => {
            if e.degenerated {
                return Ok(());
            }
            let (len, mid) = curve_length_and_centroid(&e.curve, e.interval, &trsf, is_id);
            if len.is_finite() && len > 0.0 {
                props.combine(len, mid, [[0.0; 3]; 3]);
            }
            Ok(())
        }
        _ => Ok(()),
    }
}

pub(crate) fn curve_length_and_centroid(
    curve: &Curve,
    interval: [f64; 2],
    trsf: &gp_Trsf,
    is_id: bool,
) -> (f64, [f64; 3]) {
    let [t0, t1] = interval;
    if !t0.is_finite() || !t1.is_finite() || (t1 - t0).abs() <= 1e-15 {
        return (0.0, [0.0; 3]);
    }
    let pt_fn = |p: [f64; 3]| if is_id { p } else { trsf.apply_point(p) };
    if let Curve::Line { start, end } = curve {
        let dir = v3_sub(*end, *start);
        let p0 = pt_fn([
            start[0] + dir[0] * t0,
            start[1] + dir[1] * t0,
            start[2] + dir[2] * t0,
        ]);
        let p1 = pt_fn([
            start[0] + dir[0] * t1,
            start[1] + dir[1] * t1,
            start[2] + dir[2] * t1,
        ]);
        let len = v3_norm(v3_sub(p1, p0));
        let mid = [
            0.5 * (p0[0] + p1[0]),
            0.5 * (p0[1] + p1[1]),
            0.5 * (p0[2] + p1[2]),
        ];
        return (len, mid);
    }
    if let Curve::Circle { frame, radius } = curve {
        let span = (t1 - t0).abs();
        let scale = if is_id {
            1.0
        } else {
            v3_norm(trsf.apply_vec(frame.x_axis))
        };
        let len = radius * span * scale;
        let tm = 0.5 * (t0 + t1);
        let factor = if span > 1e-9 {
            (0.5 * span).sin() / (0.5 * span)
        } else {
            1.0
        };
        let r_c = radius * factor;
        let local = [
            frame.origin[0] + r_c * (tm.cos() * frame.x_axis[0] + tm.sin() * frame.y_axis[0]),
            frame.origin[1] + r_c * (tm.cos() * frame.x_axis[1] + tm.sin() * frame.y_axis[1]),
            frame.origin[2] + r_c * (tm.cos() * frame.x_axis[2] + tm.sin() * frame.y_axis[2]),
        ];
        return (len, pt_fn(local));
    }
    if let Ok(kc) = solidcore_convert::curve(curve) {
        if let Ok(eval) = CurveEval::new(&kc) {
            let n = 64usize;
            let mut total = 0.0_f64;
            let mut acc = [0.0; 3];
            let mut prev = eval.point(t0).map(|p| pt_fn([p.x, p.y, p.z]));
            for i in 1..=n {
                let t = t0 + (t1 - t0) * (i as f64 / n as f64);
                let curr = eval.point(t).map(|p| pt_fn([p.x, p.y, p.z]));
                if let (Some(a), Some(b)) = (prev, curr) {
                    let seg = v3_norm(v3_sub(b, a));
                    total += seg;
                    acc[0] += seg * 0.5 * (a[0] + b[0]);
                    acc[1] += seg * 0.5 * (a[1] + b[1]);
                    acc[2] += seg * 0.5 * (a[2] + b[2]);
                }
                prev = curr;
            }
            if total > 0.0 {
                return (total, [acc[0] / total, acc[1] / total, acc[2] / total]);
            }
        }
    }
    (0.0, [0.0; 3])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sc::gp::{gp_Ax2, gp_Dir, gp_Pnt};
    use crate::sc::BRepPrimAPI::BRepPrimAPI_MakeCylinder;

    #[test]
    fn volume_properties_eps_returns_achieved_relative_error_not_input_eps() {
        let dir = gp_Dir::new(0.0, 0.0, 1.0).expect("dir");
        let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir).expect("ax2");
        let cyl = BRepPrimAPI_MakeCylinder::new(&ax2, 15.0, 150.0)
            .expect("cylinder")
            .Shape()
            .expect("shape");
        let mut props = GProp_GProps::new();
        let rel = brepgprop::VolumeProperties_eps(&cyl, &mut props, 1e-7, true, true)
            .expect("volume properties");
        let expected = std::f64::consts::PI * 15.0 * 15.0 * 150.0;
        assert!((props.Mass() - expected).abs() < 1e-3);
        assert!(
            rel < 1e-10,
            "achieved relative error ({rel}) must reflect actual convergence, not input eps 1e-7"
        );
    }

    #[test]
    fn linear_properties_respects_nurbs_backed_circle_edges() {
        use crate::sc::BRepAlgoAPI::BRepAlgoAPI_Cut;
        use crate::sc::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
        use crate::sc::BRepPrimAPI::{BRepPrimAPI_MakeBox, BRepPrimAPI_MakeRevol};
        use crate::sc::TopAbs::TopAbs_EDGE;
        use crate::sc::TopExp::topexp;
        use crate::sc::gp::gp_Ax1;

        let mut poly = BRepBuilderAPI_MakePolygon::new();
        for &(z, r) in &[(0.0, 0.0), (0.0, 9.5), (45.0, 9.5), (45.0, 12.5), (90.0, 12.5), (90.0, 0.0)] {
            poly.Add(&gp_Pnt::new(r, 0.0, z)).expect("add pt");
        }
        poly.Close().expect("close poly");
        let face = BRepBuilderAPI_MakeFace::from_wire(&poly.Wire().expect("wire"), true)
            .expect("face")
            .Face()
            .expect("face shape");
        let axis = gp_Ax1::new(&gp_Pnt::new(0.0, 0.0, 0.0), &gp_Dir::new(0.0, 0.0, 1.0).unwrap());
        let shaft = BRepPrimAPI_MakeRevol::new(&face, &axis, std::f64::consts::TAU, true)
            .expect("revol")
            .Shape()
            .expect("revolved shape");
        let slot = BRepPrimAPI_MakeBox::from_pnts(&gp_Pnt::new(-3.0, -14.0, -1.0), &gp_Pnt::new(3.0, -6.5, 45.0))
            .expect("box")
            .Shape()
            .expect("box shape");
        let cut = BRepAlgoAPI_Cut::new(&shaft, &slot).expect("cut").Shape().expect("cut shape");

        let mut edges = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(&cut, TopAbs_EDGE, &mut edges).expect("map edges");
        let mut max_circle_len = 0.0_f64;
        for i in 1..=edges.Size() {
            let e = edges.FindKey(i).expect("edge");
            if let ShapeKind::Edge { body, edge_idx } = &e.kind {
                let (sc_body, order) = body.body_and_order().expect("body");
                let kernel_len = sc_body.edge_length(order, *edge_idx, DEFAULT_ACCURACY).expect("edge_length").abs();
                let mut props = GProp_GProps::new();
                brepgprop::LinearProperties(&e, &mut props).expect("linear props");
                assert!(
                    (props.Mass() - kernel_len).abs() < 1e-3,
                    "edge {edge_idx}: LinearProperties={} != kernel_len={kernel_len}",
                    props.Mass()
                );
                if matches!(body.brep.edges[*edge_idx].curve, Curve::Circle { .. }) {
                    max_circle_len = max_circle_len.max(props.Mass());
                }
            }
        }
        assert!(
            (max_circle_len - std::f64::consts::TAU * 12.5).abs() < 1e-3,
            "expected full Ø25 circle edge length {:.4}, got {max_circle_len:.4}",
            std::f64::consts::TAU * 12.5
        );
    }
}
