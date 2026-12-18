//! Pure-Rust SolidCore implementation of `OCC.Core.BRepAlgoAPI`
//! (`Fuse`, `Cut`, `Common`, `Section`, `Defeaturing`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Pln, v3_cross, v3_dot, v3_norm, v3_normalize, v3_sub};
use crate::sc::BOPAlgo::BOPAlgo_PaveFiller;
use crate::sc::BRepAdaptor::BRepAdaptor_Surface;
use crate::sc::BRepBndLib::brepbndlib;
use crate::sc::BRepBuilderAPI::{
    make_standalone_edge, make_standalone_vertex, shape_to_solidcore_body,
};
use crate::sc::BRepClass::BRepClass_FaceClassifier;
use crate::sc::BRepGProp::brepgprop;
use crate::sc::Bnd::Bnd_Box;
use crate::sc::GProp::GProp_GProps;
use crate::sc::GeomAbs::{
    GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Sphere, GeomAbs_Torus,
};
use crate::sc::TopAbs::{TopAbs_FACE, TopAbs_IN, TopAbs_OUT};
use crate::sc::TopExp::topexp;
use crate::sc::TopTools::{TopTools_IndexedMapOfShape, TopTools_ListOfShape};
use crate::sc::TopoDS::{ShapeBody, ShapeKind, TopoDS_Face, TopoDS_Shape};
use solidcore::blend::feature_executive::{
    remove_patch_rims, FeatureExecutive, RebuildBrepType,
};
use solidcore::curve::curve::{Curve as KCurve, CurveKind};
use solidcore::kernel::Kernel;
use solidcore::topology::brep::planar_section::{
    create_planar_section_curves, PlanarSectionOptions, SectionOutputs,
};
use solidcore::topology::FaceId;
use solidcore::{Point3, Vec3};
use solidcore_ops::boolean::{boolean, boolean2d, union_all, BooleanOp};
use solidcore_ops::{Body, Order};
use solidcore_record::brep::{Curve, Loop, Surface};
use std::collections::{HashMap, HashSet, VecDeque};

// ---------------------------------------------------------------------------
// Shared Boolean Engine for Fuse / Cut / Common
// ---------------------------------------------------------------------------

struct BooleanEngine {
    op: BooleanOp,
    args: Vec<TopoDS_Shape>,
    tools: Vec<TopoDS_Shape>,
    non_destructive: bool,
    run_parallel: bool,
    built: bool,
    done: bool,
    errors: Vec<String>,
    warnings: Vec<String>,
    result: Option<TopoDS_Shape>,
}

impl BooleanEngine {
    fn new(op: BooleanOp) -> Self {
        Self {
            op,
            args: Vec::new(),
            tools: Vec::new(),
            non_destructive: true,
            run_parallel: false,
            built: false,
            done: false,
            errors: Vec::new(),
            warnings: Vec::new(),
            result: None,
        }
    }

    fn set_arguments(&mut self, list: &TopTools_ListOfShape) {
        self.args = list.as_slice().to_vec();
        self.built = false;
        self.done = false;
    }

    fn set_tools(&mut self, list: &TopTools_ListOfShape) {
        self.tools = list.as_slice().to_vec();
        self.built = false;
        self.done = false;
    }

    fn build(&mut self) -> OccResult<()> {
        if self.built {
            return if self.done {
                Ok(())
            } else {
                Err(OccError::Runtime(
                    self.errors
                        .first()
                        .cloned()
                        .unwrap_or_else(|| "BRepAlgoAPI: operation failed".into()),
                ))
            };
        }
        self.built = true;
        #[cfg(not(feature = "solid-modeling"))]
        {
            self.done = false;
            self.errors
                .push("3D boolean modeling disabled without solid-modeling feature".into());
            return Err(OccError::Runtime(
                "BRepAlgoAPI boolean disabled without solid-modeling feature".into(),
            ));
        }
        #[cfg(feature = "solid-modeling")]
        {
        self.done = false;
        self.errors.clear();
        self.warnings.clear();
        self.result = None;

        if self.args.is_empty() {
            self.result = Some(TopoDS_Shape::from_compound(Vec::new()));
            self.done = true;
            return Ok(());
        }

        // Special-case 3D face-vs-face / face-vs-compound-of-faces Common (e.g. checking if a
        // removed face survives on a defeatured solid's boundary compound of faces).
        if self.op == BooleanOp::Intersect
            && !self.tools.is_empty()
            && self.args.iter().all(is_face_or_face_compound)
            && self.tools.iter().all(is_face_or_face_compound)
        {
            match intersect_face_collections(&self.args, &self.tools) {
                Ok(shape) => {
                    self.result = Some(shape);
                    self.done = true;
                    return Ok(());
                }
                Err(e) => {
                    self.errors.push(e.to_string());
                    self.done = false;
                    return Err(e);
                }
            }
        }

        // Convert arguments to SolidCore bodies.
        let mut arg_bodies = Vec::new();
        for a in &self.args {
            if !a.IsNull() {
                if let Ok(b) = shape_to_solidcore_body(a) {
                    arg_bodies.push(b);
                }
            }
        }
        let mut tool_bodies = Vec::new();
        for t in &self.tools {
            if !t.IsNull() {
                if let Ok(b) = shape_to_solidcore_body(t) {
                    tool_bodies.push(b);
                }
            }
        }

        if arg_bodies.is_empty() {
            self.result = Some(TopoDS_Shape::from_compound(Vec::new()));
            self.done = true;
            return Ok(());
        }
        if tool_bodies.is_empty() {
            let res = match self.op {
                BooleanOp::Union | BooleanOp::Subtract => combine_union_bodies(arg_bodies)?,
                BooleanOp::Intersect => None,
            };
            self.result = Some(match res {
                Some(b) => TopoDS_Shape::from_solidcore_body(b)?,
                None => TopoDS_Shape::from_compound(Vec::new()),
            });
            self.done = true;
            return Ok(());
        }

        // Detect planar 2D sheet boolean (e.g. fusing coplanar section faces in through_profile.rs).
        let is_sheet_op = arg_bodies
            .iter()
            .chain(tool_bodies.iter())
            .all(|b| !b.is_manifold_solid().unwrap_or(true));

        let final_body = if is_sheet_op {
            run_sheet_boolean(arg_bodies, tool_bodies, self.op)
        } else {
            run_solid_boolean(arg_bodies, tool_bodies, self.op)
        };

        match final_body {
            Ok(Some(b)) => {
                let shape = body_to_boolean_result_shape(b, is_sheet_op)?;
                self.result = Some(shape);
                self.done = true;
                Ok(())
            }
            Ok(None) => {
                self.result = Some(TopoDS_Shape::from_compound(Vec::new()));
                self.done = true;
                Ok(())
            }
            Err(e) => {
                self.errors.push(e.to_string());
                self.done = false;
                Err(e)
            }
        }
        }
    }

    fn shape(&self) -> OccResult<TopoDS_Shape> {
        if !self.done {
            return Err(OccError::Runtime("BRepAlgoAPI: operation not done".into()));
        }
        self.result
            .clone()
            .ok_or_else(|| OccError::Runtime("BRepAlgoAPI: no result shape".into()))
    }

    fn report_dump(&self) -> String {
        let mut lines = Vec::new();
        for e in &self.errors {
            lines.push(format!("Error: {e}"));
        }
        for w in &self.warnings {
            lines.push(format!("Warning: {w}"));
        }
        lines.join("\n")
    }
}

fn body_to_boolean_result_shape(body: Body, is_sheet: bool) -> OccResult<TopoDS_Shape> {
    let sb = ShapeBody::from_body(body)?;
    if is_sheet && sb.brep.faces.len() == 1 && !sb.has_closed_solid() {
        return Ok(TopoDS_Shape::from_kind(ShapeKind::Face {
            body: sb,
            face_idx: 0,
        }));
    }
    Ok(TopoDS_Shape::from_body(sb))
}

fn combine_union_bodies(mut bodies: Vec<Body>) -> OccResult<Option<Body>> {
    if bodies.is_empty() {
        return Ok(None);
    }
    if bodies.len() == 1 {
        return Ok(bodies.pop());
    }
    let all_solids = bodies
        .iter()
        .all(|b| b.is_manifold_solid().unwrap_or(false));
    if all_solids {
        union_all(bodies)
            .map(Some)
            .map_err(|e| OccError::Runtime(format!("BRepAlgoAPI union_all: {e}")))
    } else {
        let mut acc = bodies.remove(0);
        for next in bodies {
            acc = match boolean2d(acc, next, BooleanOp::Union) {
                Ok(Some(u)) => u,
                Ok(None) => return Ok(None),
                Err(e) => return Err(OccError::Runtime(format!("BRepAlgoAPI boolean2d: {e}"))),
            };
        }
        Ok(Some(acc))
    }
}

fn run_sheet_boolean(
    mut args: Vec<Body>,
    tools: Vec<Body>,
    op: BooleanOp,
) -> OccResult<Option<Body>> {
    let mut acc = args.remove(0);
    for a in args {
        acc = match boolean2d_or_3d(acc, a, BooleanOp::Union) {
            Ok(Some(u)) => u,
            Ok(None) => return Ok(None),
            Err(e) => return Err(OccError::Runtime(format!("BRepAlgoAPI sheet union: {e}"))),
        };
    }
    for t in tools {
        if op == BooleanOp::Subtract && aabb_disjoint(&acc, &t) {
            continue;
        }
        if op == BooleanOp::Intersect && aabb_disjoint(&acc, &t) {
            return Ok(None);
        }
        match boolean2d_or_3d(acc, t, op) {
            Ok(Some(next)) => acc = next,
            Ok(None) => return Ok(None),
            Err(e) => return Err(OccError::Runtime(format!("BRepAlgoAPI sheet op: {e}"))),
        }
    }
    Ok(Some(acc))
}

fn boolean2d_or_3d(a: Body, b: Body, op: BooleanOp) -> Result<Option<Body>, String> {
    let a_copy = a.copy().ok();
    let b_copy = b.copy().ok();
    match boolean2d(a, b, op) {
        Ok(res) => Ok(res),
        Err(e2d) => {
            if let (Some(ac), Some(bc)) = (a_copy, b_copy) {
                boolean(ac, bc, op).map_err(|e3d| format!("{e2d}; 3d fallback: {e3d}"))
            } else {
                Err(e2d.to_string())
            }
        }
    }
}

fn is_face_or_face_compound(shape: &TopoDS_Shape) -> bool {
    match &shape.kind {
        ShapeKind::Face { .. } | ShapeKind::StandaloneFace(_) => true,
        ShapeKind::Compound { children, .. } => {
            !children.is_empty() && children.iter().all(is_face_or_face_compound)
        }
        _ => false,
    }
}

fn collect_faces_from_shapes(shapes: &[TopoDS_Shape]) -> OccResult<Vec<TopoDS_Face>> {
    let mut out = Vec::new();
    for s in shapes {
        if s.IsNull() {
            continue;
        }
        let mut map = TopTools_IndexedMapOfShape::new();
        topexp::MapShapes(s, TopAbs_FACE, &mut map)?;
        for i in 1..=map.Size() {
            out.push(map.FindKey(i)?);
        }
    }
    Ok(out)
}

fn face_aabb(face: &TopoDS_Face) -> Option<(f64, f64, f64, f64, f64, f64)> {
    let mut b = Bnd_Box::new();
    brepbndlib::AddOptimal_with(face, &mut b, false, false).ok()?;
    b.Get().ok()
}

fn aabbs_overlap(
    a: (f64, f64, f64, f64, f64, f64),
    b: (f64, f64, f64, f64, f64, f64),
    pad: f64,
) -> bool {
    !(a.3 + pad < b.0
        || b.3 + pad < a.0
        || a.4 + pad < b.1
        || b.4 + pad < a.1
        || a.5 + pad < b.2
        || b.5 + pad < a.2)
}

fn point_to_line_dist(p: [f64; 3], line_o: [f64; 3], line_d: [f64; 3]) -> f64 {
    let d = v3_sub(p, line_o);
    let proj = v3_dot(d, line_d);
    let perp = [
        d[0] - proj * line_d[0],
        d[1] - proj * line_d[1],
        d[2] - proj * line_d[2],
    ];
    v3_norm(perp)
}

/// Returns `Some(true)` if both faces lie on the same planar surface, `Some(false)` if they lie
/// on the same curved/other surface, or `None` if their underlying surfaces cannot share 2D area.
fn same_surface_kind(sa: &BRepAdaptor_Surface, sb: &BRepAdaptor_Surface) -> Option<bool> {
    let ta = sa.GetType();
    let tb = sb.GetType();
    if ta != tb {
        return None;
    }
    if ta == GeomAbs_Plane {
        let pa = sa.Plane().ok()?;
        let pb = sb.Plane().ok()?;
        let na = pa.Axis().Direction().as_array();
        let nb = pb.Axis().Direction().as_array();
        if v3_dot(na, nb).abs() < 1.0 - 1e-4 {
            return None;
        }
        let dist = v3_dot(v3_sub(pb.Location().as_array(), pa.Location().as_array()), na).abs();
        return (dist <= 1e-3).then_some(true);
    }
    if ta == GeomAbs_Cylinder {
        let ca = sa.Cylinder().ok()?;
        let cb = sb.Cylinder().ok()?;
        if (ca.Radius() - cb.Radius()).abs() > 1e-3 {
            return None;
        }
        let da = ca.Axis().Direction().as_array();
        let db = cb.Axis().Direction().as_array();
        if v3_dot(da, db).abs() < 1.0 - 1e-4 {
            return None;
        }
        let dist = point_to_line_dist(cb.Location().as_array(), ca.Location().as_array(), da);
        return (dist <= 1e-3).then_some(false);
    }
    if ta == GeomAbs_Cone {
        let ca = sa.Cone().ok()?;
        let cb = sb.Cone().ok()?;
        let da = ca.Axis().Direction().as_array();
        let db = cb.Axis().Direction().as_array();
        if v3_dot(da, db).abs() < 1.0 - 1e-4 {
            return None;
        }
        let dist = point_to_line_dist(cb.Location().as_array(), ca.Location().as_array(), da);
        if dist > 1e-3 {
            return None;
        }
        if (ca.SemiAngle().abs() - cb.SemiAngle().abs()).abs() > 1e-3 {
            return None;
        }
        // Check apex distance match along the axis.
        let apex_a = ca.Apex().as_array();
        let apex_b = cb.Apex().as_array();
        return (v3_norm(v3_sub(apex_a, apex_b)) <= 1e-2).then_some(false);
    }
    if ta == GeomAbs_Sphere {
        let spa = sa.Sphere().ok()?;
        let spb = sb.Sphere().ok()?;
        if (spa.Radius() - spb.Radius()).abs() > 1e-3 {
            return None;
        }
        let d = v3_norm(v3_sub(spa.Location().as_array(), spb.Location().as_array()));
        return (d <= 1e-3).then_some(false);
    }
    if ta == GeomAbs_Torus {
        let toa = sa.Torus().ok()?;
        let tob = sb.Torus().ok()?;
        if (toa.MajorRadius() - tob.MajorRadius()).abs() > 1e-3
            || (toa.MinorRadius() - tob.MinorRadius()).abs() > 1e-3
        {
            return None;
        }
        let da = toa.Axis().Direction().as_array();
        let db = tob.Axis().Direction().as_array();
        if v3_dot(da, db).abs() < 1.0 - 1e-4 {
            return None;
        }
        let d = v3_norm(v3_sub(toa.Location().as_array(), tob.Location().as_array()));
        return (d <= 1e-3).then_some(false);
    }
    // BSpline / Revolution / Other: potentially overlapping.
    Some(false)
}

fn face_area_est(face: &TopoDS_Face) -> f64 {
    let mut gp = GProp_GProps::new();
    if brepgprop::SurfaceProperties(face, &mut gp).is_ok() {
        gp.Mass().abs()
    } else {
        0.0
    }
}

/// Check if two faces on the same underlying surface share interior 2D area by sampling interior
/// points on each face and classifying them against the other face.
fn same_surface_faces_overlap(
    fa: &TopoDS_Face,
    sa: &BRepAdaptor_Surface,
    fb: &TopoDS_Face,
    sb: &BRepAdaptor_Surface,
) -> bool {
    let probe = |src_f: &TopoDS_Face, src_s: &BRepAdaptor_Surface, dst_f: &TopoDS_Face| -> bool {
        let (u0, u1, v0, v1) = src_s.Bounds();
        if !u0.is_finite() || !u1.is_finite() || !v0.is_finite() || !v1.is_finite() {
            return false;
        }
        if u0.abs() > 1e50 || u1.abs() > 1e50 || v0.abs() > 1e50 || v1.abs() > 1e50 {
            return false;
        }
        let steps = 5usize;
        for iu in 0..steps {
            let u = u0 + (u1 - u0) * ((iu as f64 + 0.5) / steps as f64);
            for iv in 0..steps {
                let v = v0 + (v1 - v0) * ((iv as f64 + 0.5) / steps as f64);
                let Ok(pt) = src_s.Value(u, v) else {
                    continue;
                };
                let on_src = BRepClass_FaceClassifier::new(src_f, &pt, 1e-3)
                    .map(|c| c.State() == TopAbs_IN)
                    .unwrap_or(false);
                if !on_src {
                    continue;
                }
                let on_dst = BRepClass_FaceClassifier::new(dst_f, &pt, 1e-3)
                    .map(|c| c.State() != TopAbs_OUT)
                    .unwrap_or(false);
                if on_dst {
                    return true;
                }
            }
        }
        false
    };
    probe(fa, sa, fb) || probe(fb, sb, fa)
}

fn intersect_face_collections(
    args: &[TopoDS_Shape],
    tools: &[TopoDS_Shape],
) -> OccResult<TopoDS_Shape> {
    let faces_a = collect_faces_from_shapes(args)?;
    let faces_b = collect_faces_from_shapes(tools)?;
    if faces_a.is_empty() || faces_b.is_empty() {
        return Ok(TopoDS_Shape::from_compound(Vec::new()));
    }

    let meta_b: Vec<(
        Option<(f64, f64, f64, f64, f64, f64)>,
        Option<BRepAdaptor_Surface>,
    )> = faces_b
        .iter()
        .map(|f| (face_aabb(f), BRepAdaptor_Surface::new(f).ok()))
        .collect();

    let mut out_faces: Vec<TopoDS_Shape> = Vec::new();
    for fa in &faces_a {
        let aabb_a = face_aabb(fa);
        let Ok(sa) = BRepAdaptor_Surface::new(fa) else {
            continue;
        };
        for (fb, (aabb_b, sb_opt)) in faces_b.iter().zip(meta_b.iter()) {
            if let (Some(ba), Some(bb)) = (aabb_a, *aabb_b) {
                if !aabbs_overlap(ba, bb, 1e-4) {
                    continue;
                }
            }
            let Some(sb) = sb_opt.as_ref() else {
                continue;
            };
            let Some(is_coplanar_plane) = same_surface_kind(&sa, sb) else {
                continue;
            };
            if is_coplanar_plane {
                if let (Ok(ba), Ok(bb)) =
                    (shape_to_solidcore_body(fa), shape_to_solidcore_body(fb))
                {
                    match boolean2d(ba, bb, BooleanOp::Intersect) {
                        Ok(Some(inter)) => {
                            if let Ok(sh) = body_to_boolean_result_shape(inter, true) {
                                out_faces.push(sh);
                                continue;
                            }
                        }
                        Ok(None) => {
                            // Exact 2D coplanar boolean proved the two planar faces are disjoint;
                            // do not fall through to the 50-point sampling fallback.
                            continue;
                        }
                        Err(_) => {}
                    }
                }
            } else {
                // Coincident curved/general surface faces: try exact SolidCore sheet intersection
                // first, then verify interior 2D overlap so surviving curved faces are never missed.
                if let (Ok(ba), Ok(bb)) =
                    (shape_to_solidcore_body(fa), shape_to_solidcore_body(fb))
                {
                    if let Ok(Some(inter)) = boolean(ba, bb, BooleanOp::Intersect) {
                        if let Ok(sh) = body_to_boolean_result_shape(inter, true) {
                            if face_area_est(&sh) > 1e-9 {
                                out_faces.push(sh);
                                continue;
                            }
                        }
                    }
                }
            }
            if same_surface_faces_overlap(fa, &sa, fb, sb) {
                let chosen = if face_area_est(fa) <= face_area_est(fb) {
                    fa.clone()
                } else {
                    fb.clone()
                };
                out_faces.push(chosen);
            }
        }
    }

    if out_faces.len() == 1 {
        Ok(out_faces.pop().unwrap())
    } else {
        Ok(TopoDS_Shape::from_compound(out_faces))
    }
}

fn aabb_disjoint(a: &Body, b: &Body) -> bool {
    let (Ok((alo, ahi)), Ok((blo, bhi))) = (a.bounds(), b.bounds()) else {
        return false;
    };
    let tol = 1e-6;
    (0..3).any(|i| ahi[i] + tol < blo[i] || bhi[i] + tol < alo[i])
}

fn run_solid_boolean(
    args: Vec<Body>,
    tools: Vec<Body>,
    op: BooleanOp,
) -> OccResult<Option<Body>> {
    match op {
        BooleanOp::Union => {
            let mut all = args;
            all.extend(tools);
            union_all(all)
                .map(Some)
                .map_err(|e| OccError::Runtime(format!("BRepAlgoAPI_Fuse: {e}")))
        }
        BooleanOp::Subtract => {
            let Some(mut acc) = combine_union_bodies(args)? else {
                return Ok(None);
            };
            for t in tools {
                if aabb_disjoint(&acc, &t) {
                    continue;
                }
                match boolean(acc, t, BooleanOp::Subtract) {
                    Ok(Some(next)) => acc = next,
                    Ok(None) => return Ok(None),
                    Err(e) => return Err(OccError::Runtime(format!("BRepAlgoAPI_Cut: {e}"))),
                }
            }
            Ok(Some(acc))
        }
        BooleanOp::Intersect => {
            let Some(acc) = combine_union_bodies(args)? else {
                return Ok(None);
            };
            let Some(tool) = combine_union_bodies(tools)? else {
                return Ok(None);
            };
            if aabb_disjoint(&acc, &tool) {
                return Ok(None);
            }
            if matches!(acc.interiors_disjoint(&tool), Ok(Some(true))) {
                return Ok(None);
            }
            boolean(acc, tool, BooleanOp::Intersect)
                .map_err(|e| OccError::Runtime(format!("BRepAlgoAPI_Common: {e}")))
        }
    }
}

// ---------------------------------------------------------------------------
// BRepAlgoAPI_Fuse
// ---------------------------------------------------------------------------

pub struct BRepAlgoAPI_Fuse {
    inner: BooleanEngine,
}

impl Default for BRepAlgoAPI_Fuse {
    fn default() -> Self {
        Self::empty()
    }
}

impl BRepAlgoAPI_Fuse {
    pub fn empty() -> Self {
        Self {
            inner: BooleanEngine::new(BooleanOp::Union),
        }
    }

    pub fn new(s1: &TopoDS_Shape, s2: &TopoDS_Shape) -> OccResult<Self> {
        let mut op = Self::empty();
        op.inner.args = vec![s1.clone()];
        op.inner.tools = vec![s2.clone()];
        let _ = op.inner.build();
        Ok(op)
    }

    pub fn SetArguments(&mut self, list: &TopTools_ListOfShape) {
        self.inner.set_arguments(list);
    }
    pub fn SetTools(&mut self, list: &TopTools_ListOfShape) {
        self.inner.set_tools(list);
    }
    pub fn SetNonDestructive(&mut self, v: bool) {
        self.inner.non_destructive = v;
    }
    pub fn SetRunParallel(&mut self, v: bool) {
        self.inner.run_parallel = v;
    }
    pub fn Build(&mut self) -> OccResult<()> {
        let _ = self.inner.build();
        Ok(())
    }
    pub fn IsDone(&self) -> bool {
        self.inner.done
    }
    pub fn HasErrors(&self) -> bool {
        !self.inner.errors.is_empty()
    }
    pub fn HasWarnings(&self) -> bool {
        !self.inner.warnings.is_empty()
    }
    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        self.inner.shape()
    }
    pub fn GetReportDump(&self) -> OccResult<String> {
        Ok(self.inner.report_dump())
    }
    pub fn GetReport(&self) -> OccResult<Vec<String>> {
        Ok(self
            .inner
            .report_dump()
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(str::to_string)
            .collect())
    }
}

// ---------------------------------------------------------------------------
// BRepAlgoAPI_Cut
// ---------------------------------------------------------------------------

pub struct BRepAlgoAPI_Cut {
    inner: BooleanEngine,
}

impl Default for BRepAlgoAPI_Cut {
    fn default() -> Self {
        Self::empty()
    }
}

impl BRepAlgoAPI_Cut {
    pub fn empty() -> Self {
        Self {
            inner: BooleanEngine::new(BooleanOp::Subtract),
        }
    }

    pub fn new(s1: &TopoDS_Shape, s2: &TopoDS_Shape) -> OccResult<Self> {
        let mut op = Self::empty();
        op.inner.args = vec![s1.clone()];
        op.inner.tools = vec![s2.clone()];
        let _ = op.inner.build();
        Ok(op)
    }

    pub fn new_with_filler(
        s1: &TopoDS_Shape,
        s2: &TopoDS_Shape,
        _filler: &BOPAlgo_PaveFiller,
    ) -> OccResult<Self> {
        Self::new(s1, s2)
    }

    pub fn SetArguments(&mut self, list: &TopTools_ListOfShape) {
        self.inner.set_arguments(list);
    }
    pub fn SetTools(&mut self, list: &TopTools_ListOfShape) {
        self.inner.set_tools(list);
    }
    pub fn SetNonDestructive(&mut self, v: bool) {
        self.inner.non_destructive = v;
    }
    pub fn SetRunParallel(&mut self, v: bool) {
        self.inner.run_parallel = v;
    }
    pub fn Build(&mut self) -> OccResult<()> {
        let _ = self.inner.build();
        Ok(())
    }
    pub fn IsDone(&self) -> bool {
        self.inner.done
    }
    pub fn HasErrors(&self) -> bool {
        !self.inner.errors.is_empty()
    }
    pub fn HasWarnings(&self) -> bool {
        !self.inner.warnings.is_empty()
    }
    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        self.inner.shape()
    }
    pub fn GetReportDump(&self) -> OccResult<String> {
        Ok(self.inner.report_dump())
    }
    pub fn GetReport(&self) -> OccResult<Vec<String>> {
        Ok(self
            .inner
            .report_dump()
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(str::to_string)
            .collect())
    }
}

// ---------------------------------------------------------------------------
// BRepAlgoAPI_Common
// ---------------------------------------------------------------------------

pub struct BRepAlgoAPI_Common {
    inner: BooleanEngine,
}

impl Default for BRepAlgoAPI_Common {
    fn default() -> Self {
        Self::empty()
    }
}

impl BRepAlgoAPI_Common {
    pub fn empty() -> Self {
        Self {
            inner: BooleanEngine::new(BooleanOp::Intersect),
        }
    }

    pub fn new(s1: &TopoDS_Shape, s2: &TopoDS_Shape) -> OccResult<Self> {
        let mut op = Self::empty();
        op.inner.args = vec![s1.clone()];
        op.inner.tools = vec![s2.clone()];
        let _ = op.inner.build();
        Ok(op)
    }

    pub fn SetArguments(&mut self, list: &TopTools_ListOfShape) {
        self.inner.set_arguments(list);
    }
    pub fn SetTools(&mut self, list: &TopTools_ListOfShape) {
        self.inner.set_tools(list);
    }
    pub fn SetNonDestructive(&mut self, v: bool) {
        self.inner.non_destructive = v;
    }
    pub fn SetRunParallel(&mut self, v: bool) {
        self.inner.run_parallel = v;
    }
    pub fn Build(&mut self) -> OccResult<()> {
        let _ = self.inner.build();
        Ok(())
    }
    pub fn IsDone(&self) -> bool {
        self.inner.done
    }
    pub fn HasErrors(&self) -> bool {
        !self.inner.errors.is_empty()
    }
    pub fn HasWarnings(&self) -> bool {
        !self.inner.warnings.is_empty()
    }
    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        self.inner.shape()
    }
    pub fn GetReportDump(&self) -> OccResult<String> {
        Ok(self.inner.report_dump())
    }
    pub fn GetReport(&self) -> OccResult<Vec<String>> {
        Ok(self
            .inner
            .report_dump()
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(str::to_string)
            .collect())
    }
}

// ---------------------------------------------------------------------------
// BRepAlgoAPI_Section
// ---------------------------------------------------------------------------

enum SectionTarget {
    Plane { origin: [f64; 3], normal: [f64; 3] },
    Shape(TopoDS_Shape),
}

pub struct BRepAlgoAPI_Section {
    s1: TopoDS_Shape,
    target: SectionTarget,
    approx: bool,
    compute_pcurve1: bool,
    done: bool,
    result: Option<TopoDS_Shape>,
}

impl BRepAlgoAPI_Section {
    pub fn new_shapes(s1: &TopoDS_Shape, s2: &TopoDS_Shape, perform_now: bool) -> OccResult<Self> {
        let target = if let Some((origin, normal)) = extract_plane_from_shape(s2) {
            SectionTarget::Plane { origin, normal }
        } else {
            SectionTarget::Shape(s2.clone())
        };
        let mut s = Self {
            s1: s1.clone(),
            target,
            approx: false,
            compute_pcurve1: false,
            done: false,
            result: None,
        };
        if perform_now {
            s.Build()?;
        }
        Ok(s)
    }

    pub fn new_plane(s1: &TopoDS_Shape, pln: &gp_Pln, perform_now: bool) -> OccResult<Self> {
        let mut s = Self {
            s1: s1.clone(),
            target: SectionTarget::Plane {
                origin: pln.Location().as_array(),
                normal: pln.Direction().as_array(),
            },
            approx: false,
            compute_pcurve1: false,
            done: false,
            result: None,
        };
        if perform_now {
            s.Build()?;
        }
        Ok(s)
    }

    pub fn Approximation(&mut self, v: bool) {
        self.approx = v;
    }

    pub fn ComputePCurveOn1(&mut self, v: bool) {
        self.compute_pcurve1 = v;
    }

    pub fn Build(&mut self) -> OccResult<()> {
        self.done = false;
        self.result = None;
        let (origin, normal) = match &self.target {
            SectionTarget::Plane { origin, normal } => (*origin, *normal),
            SectionTarget::Shape(s2) => {
                if let Some(p) = extract_plane_from_shape(s2) {
                    p
                } else {
                    return Err(OccError::Runtime(
                        "BRepAlgoAPI_Section: non-planar shape-shape section not supported".into(),
                    ));
                }
            }
        };

        let mut bodies = Vec::new();
        self.s1.collect_bodies(&mut bodies);
        #[cfg(feature = "solid-modeling")]
        if bodies.is_empty() {
            if let Ok(b) = shape_to_solidcore_body(&self.s1) {
                if let Ok(sb) = ShapeBody::from_body(b) {
                    bodies.push((sb, crate::sc::TopLoc::TopLoc_Location::new()));
                }
            }
        }

        let mut edges = Vec::new();
        let kernel = Kernel::default();
        let opts = PlanarSectionOptions {
            approx_tol_3d: Some(1e-5),
            outputs: SectionOutputs {
                curves_3d: true,
                uv_curves: true,
                faces: false,
            },
            force_uv_classify: true,
            ..PlanarSectionOptions::default()
        };

        for (body, loc) in bodies {
            let mat = if loc.IsIdentity() {
                body
            } else {
                body.transformed(&loc.Transformation())?
            };
            let cloned = mat.cloned_body()?;
            let mut kb = cloned.kernel();
            let sec = create_planar_section_curves(
                &kernel,
                &mut kb,
                Point3::new(origin[0], origin[1], origin[2]),
                Vec3::new(normal[0], normal[1], normal[2]),
                &opts,
            )
            .map_err(|e| OccError::Runtime(format!("BRepAlgoAPI_Section: {e}")))?;
            if let Some(curves) = sec.curves_3d {
                for kc in curves {
                    if let Some(edge) = kernel_curve_to_edge(&kernel, &kc) {
                        edges.push(edge);
                    }
                }
            }
        }

        self.result = Some(TopoDS_Shape::from_compound(edges));
        self.done = true;
        Ok(())
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        if !self.done {
            return Err(OccError::Runtime(
                "BRepAlgoAPI_Section::Shape: not done".into(),
            ));
        }
        self.result
            .clone()
            .ok_or_else(|| OccError::Runtime("BRepAlgoAPI_Section::Shape: empty".into()))
    }
}

fn extract_plane_from_shape(shape: &TopoDS_Shape) -> Option<([f64; 3], [f64; 3])> {
    let (surf, _, _) = shape.face_surface_and_domain().ok()?;
    let (o, u, v) = match surf {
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
        _ => return None,
    };
    let n_local = v3_normalize(v3_cross(u, v))?;
    if shape.location.IsIdentity() {
        Some((o, n_local))
    } else {
        let trsf = shape.location.Transformation();
        let o_w = trsf.apply_point(o);
        let n_w = v3_normalize(trsf.apply_vec(n_local))?;
        Some((o_w, n_w))
    }
}

fn kernel_curve_to_edge(k: &Kernel, kc: &KCurve) -> Option<TopoDS_Shape> {
    let ivl = kc.natural_interval();
    let (t0, t1) = (ivl.min(), ivl.max());
    if !t0.is_finite() || !t1.is_finite() || (t1 - t0).abs() <= 1e-12 {
        return None;
    }
    let p0 = kc.evaluate_point(k, t0).ok()?;
    let p1 = kc.evaluate_point(k, t1).ok()?;
    let a = [p0.x, p0.y, p0.z];
    let b = [p1.x, p1.y, p1.z];
    let v0 = make_standalone_vertex(a);
    let v1 = if v3_norm(v3_sub(a, b)) <= 1e-9 {
        v0.clone()
    } else {
        make_standalone_vertex(b)
    };

    let (rec_curve, rec_ivl) = match kc.kind() {
        CurveKind::Line(_) => {
            if v3_norm(v3_sub(b, a)) <= 1e-12 {
                return None;
            }
            (Curve::Line { start: a, end: b }, [0.0, 1.0])
        }
        CurveKind::BSpline(bs) => bspline_to_record(bs, [t0, t1])?,
        CurveKind::Ellipse(el) => bspline_to_record(el.base(), [t0, t1])?,
        _ => {
            // Sample 32 points as polyline/spline fallback.
            let n = 32usize;
            let mut pts = Vec::with_capacity(n + 1);
            let mut knots = Vec::with_capacity(n + 3);
            knots.push(t0);
            for i in 0..=n {
                let t = t0 + (t1 - t0) * (i as f64 / n as f64);
                let p = kc.evaluate_point(k, t).ok()?;
                pts.push([p.x, p.y, p.z]);
                knots.push(t);
            }
            knots.push(t1);
            (Curve::Spline { knots, points: pts }, [t0, t1])
        }
    };

    Some(make_standalone_edge(rec_curve, rec_ivl, v0, v1))
}

fn bspline_to_record(
    bs: &solidcore::nurbs::b_spline_curve::BSplineCurve,
    ivl: [f64; 2],
) -> Option<(Curve, [f64; 2])> {
    let can = bs.canonical().ok()?;
    let mut knots = Vec::new();
    for (&u, &m) in can.knots.iter().zip(&can.knot_multiplicities) {
        knots.extend(std::iter::repeat_n(u, m));
    }
    let has_weights = can.weights.iter().any(|&w| (w - 1.0).abs() > 1e-12);
    if has_weights && can.weights.len() == can.control_points.len() {
        let homogeneous = can
            .control_points
            .iter()
            .zip(&can.weights)
            .map(|(p, &w)| [p.x * w, p.y * w, p.z * w, w])
            .collect();
        Some((Curve::RationalSpline { knots, homogeneous }, ivl))
    } else {
        let points = can
            .control_points
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect();
        Some((Curve::Spline { knots, points }, ivl))
    }
}

// ---------------------------------------------------------------------------
// BRepAlgoAPI_Defeaturing
// ---------------------------------------------------------------------------

pub struct BRepAlgoAPI_Defeaturing {
    shape: Option<TopoDS_Shape>,
    faces_to_remove: Vec<TopoDS_Shape>,
    done: bool,
    errors: Vec<String>,
    warnings: Vec<String>,
    result: Option<TopoDS_Shape>,
}

impl Default for BRepAlgoAPI_Defeaturing {
    fn default() -> Self {
        Self::new()
    }
}

impl BRepAlgoAPI_Defeaturing {
    pub fn new() -> Self {
        Self {
            shape: None,
            faces_to_remove: Vec::new(),
            done: false,
            errors: Vec::new(),
            warnings: Vec::new(),
            result: None,
        }
    }

    pub fn SetShape(&mut self, s: &TopoDS_Shape) {
        self.shape = Some(s.clone());
        self.done = false;
    }

    pub fn AddFaceToRemove(&mut self, f: &TopoDS_Shape) {
        self.faces_to_remove.push(f.clone());
        self.done = false;
    }

    pub fn Build(&mut self) -> OccResult<()> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            self.done = false;
            self.errors
                .push("BRepAlgoAPI_Defeaturing disabled without solid-modeling feature".into());
            return Ok(());
        }
        #[cfg(feature = "solid-modeling")]
        {
        self.done = false;
        self.errors.clear();
        self.warnings.clear();
        self.result = None;
        let Some(ref shape) = self.shape else {
            self.errors.push("No input shape set".into());
            return Ok(());
        };
        if self.faces_to_remove.is_empty() {
            self.result = Some(shape.clone());
            self.done = true;
            return Ok(());
        }
        let Some(sb) = shape.materialized_body()? else {
            self.errors.push("Input shape has no SolidCore body".into());
            return Ok(());
        };
        // Collect unique face indices belonging to `sb`.
        let mut remove_set: HashSet<usize> = HashSet::new();
        let mut remove_indices = Vec::new();
        for f in &self.faces_to_remove {
            if let ShapeKind::Face { body, face_idx } = &f.kind {
                if (body.body_id == sb.body_id || sb.brep.faces.len() == body.brep.faces.len())
                    && *face_idx < sb.brep.faces.len()
                    && remove_set.insert(*face_idx)
                {
                    remove_indices.push(*face_idx);
                }
            }
        }
        if remove_indices.is_empty() {
            self.result = Some(shape.clone());
            self.done = true;
            return Ok(());
        }

        // Partition selected faces into edge-connected components, because SolidCore's
        // `FeatureExecutive::add_feature` flood-fills one connected feature per call.
        let components = connected_face_components(&sb, &remove_indices);
        let (sc_body, order) = sb.body_and_order()?;

        let defeatured = run_defeature_batch(sc_body, order, &components, RebuildBrepType::ExtendSurface)
            .or_else(|e1| {
                if components.len() == 1 {
                    run_defeature_batch(sc_body, order, &components, RebuildBrepType::PlanarCap)
                        .map_err(|e2| format!("{e1}; planar cap fallback: {e2}"))
                } else {
                    run_defeature_sequential(sc_body, order, &components)
                        .map_err(|e2| format!("{e1}; sequential fallback: {e2}"))
                }
            });

        match defeatured {
            Ok(out_body) => match ShapeBody::from_body(out_body) {
                Ok(out_sb) => {
                    self.result = Some(TopoDS_Shape::from_body(out_sb));
                    self.done = true;
                }
                Err(e) => {
                    self.errors.push(e.to_string());
                }
            },
            Err(err) => {
                self.errors.push(err);
            }
        }
        Ok(())
        }
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn HasErrors(&self) -> bool {
        !self.errors.is_empty()
    }

    pub fn HasWarnings(&self) -> bool {
        !self.warnings.is_empty()
    }

    pub fn Shape(&self) -> OccResult<TopoDS_Shape> {
        if !self.done {
            return Err(OccError::Runtime(
                "BRepAlgoAPI_Defeaturing::Shape: not done".into(),
            ));
        }
        self.result
            .clone()
            .ok_or_else(|| OccError::Runtime("BRepAlgoAPI_Defeaturing::Shape: empty".into()))
    }

    pub fn GetReportDump(&self) -> OccResult<String> {
        Ok(self.errors.join("\n"))
    }

    pub fn GetReport(&self) -> OccResult<Vec<String>> {
        Ok(self.errors.clone())
    }
}

fn connected_face_components(sb: &ShapeBody, indices: &[usize]) -> Vec<Vec<usize>> {
    let selected: HashSet<usize> = indices.iter().copied().collect();
    let mut edge_to_faces: HashMap<u32, Vec<usize>> = HashMap::new();
    for &fi in indices {
        if let Some(face) = sb.brep.faces.get(fi) {
            for lp in &face.loops {
                if let Loop::Edges { edges } = lp {
                    for oe in edges {
                        edge_to_faces.entry(oe.edge).or_default().push(fi);
                    }
                }
            }
        }
    }
    let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
    for fs in edge_to_faces.values() {
        for &a in fs {
            for &b in fs {
                if a != b && selected.contains(&a) && selected.contains(&b) {
                    adj.entry(a).or_default().push(b);
                }
            }
        }
    }
    let mut visited: HashSet<usize> = HashSet::new();
    let mut components = Vec::new();
    for &start in indices {
        if !visited.insert(start) {
            continue;
        }
        let mut comp = Vec::new();
        let mut queue = VecDeque::new();
        queue.push_back(start);
        while let Some(u) = queue.pop_front() {
            comp.push(u);
            if let Some(neighbors) = adj.get(&u) {
                for &v in neighbors {
                    if visited.insert(v) {
                        queue.push_back(v);
                    }
                }
            }
        }
        components.push(comp);
    }
    components
}

fn run_defeature_batch(
    sc_body: &Body,
    order: &Order,
    components: &[Vec<usize>],
    rb_type: RebuildBrepType,
) -> Result<Body, String> {
    let (copy, copy_order) = sc_body
        .copy_with_order(order)
        .map_err(|e| format!("Defeaturing copy failed: {e}"))?;
    let orig_faces: Vec<FaceId> = copy_order.faces.clone();
    let orig_set: HashSet<FaceId> = orig_faces.iter().copied().collect();

    let mut kernel = Kernel::default();
    {
        let mut kb = copy.kernel();
        let mut ex = FeatureExecutive::new(&mut kernel, &mut kb)
            .map_err(|e| format!("FeatureExecutive::new: {e}"))?;
        let mut added = 0usize;
        for comp in components {
            let fids: Vec<FaceId> = comp
                .iter()
                .filter_map(|&fi| copy_order.faces.get(fi).copied())
                .collect();
            if fids.is_empty() {
                continue;
            }
            let made = ex
                .add_feature(&mut kernel, &fids, rb_type, RebuildBrepType::FromOtherBrep)
                .map_err(|e| format!("FeatureExecutive::add_feature: {e}"))?;
            if made.is_none() {
                return Err("Feature edges do not partition the body".into());
            }
            added += 1;
        }
        if added == 0 {
            return Err("No feature faces added".into());
        }
        let kept = ex
            .do_defeature(&mut kernel)
            .map_err(|e| format!("FeatureExecutive::do_defeature: {e}"))?;
        if !kept.is_empty() {
            return Err(format!(
                "Defeaturing kept {} unpatched feature(s)",
                kept.len()
            ));
        }
        drop(ex);

        let patch_faces: Vec<FaceId> = kb
            .face_list()
            .iter()
            .copied()
            .filter(|f| !orig_set.contains(f))
            .collect();
        if !patch_faces.is_empty() {
            let _ = remove_patch_rims(&mut kernel, &mut kb, &orig_faces, &patch_faces);
        }
        kb.refresh_cached_topology();
    }

    if !copy.is_manifold_solid().unwrap_or(false) {
        return Err("Defeaturing result is not a closed manifold solid".into());
    }
    Ok(copy)
}

fn run_defeature_sequential(
    sc_body: &Body,
    order: &Order,
    components: &[Vec<usize>],
) -> Result<Body, String> {
    let (copy, copy_order) = sc_body
        .copy_with_order(order)
        .map_err(|e| format!("Defeaturing copy failed: {e}"))?;
    let orig_faces: Vec<FaceId> = copy_order.faces.clone();
    let orig_set: HashSet<FaceId> = orig_faces.iter().copied().collect();

    let mut kernel = Kernel::default();
    let mut removed_any = false;
    {
        let mut kb = copy.kernel();
        for comp in components {
            let fids: Vec<FaceId> = comp
                .iter()
                .filter_map(|&fi| copy_order.faces.get(fi).copied())
                .filter(|&fid| kb.face(fid).is_ok())
                .collect();
            if fids.is_empty() {
                continue;
            }
            let mut ok = false;
            for rb_type in [RebuildBrepType::ExtendSurface, RebuildBrepType::PlanarCap] {
                if let Ok(mut ex) = FeatureExecutive::new(&mut kernel, &mut kb) {
                    if let Ok(Some(_)) = ex.add_feature(
                        &mut kernel,
                        &fids,
                        rb_type,
                        RebuildBrepType::FromOtherBrep,
                    ) {
                        if let Ok(kept) = ex.do_defeature(&mut kernel) {
                            if kept.is_empty() {
                                ok = true;
                                removed_any = true;
                                break;
                            }
                        }
                    }
                }
            }
            if !ok {
                return Err("Sequential defeaturing failed for a feature component".into());
            }
            kb.refresh_cached_topology();
        }
        let patch_faces: Vec<FaceId> = kb
            .face_list()
            .iter()
            .copied()
            .filter(|f| !orig_set.contains(f))
            .collect();
        if !patch_faces.is_empty() {
            let _ = remove_patch_rims(&mut kernel, &mut kb, &orig_faces, &patch_faces);
        }
        kb.refresh_cached_topology();
    }

    if !removed_any || !copy.is_manifold_solid().unwrap_or(false) {
        return Err("Sequential defeaturing did not produce a valid closed solid".into());
    }
    Ok(copy)
}
