//! Full-revolution turning replay on the meridian section (step-classifier#52).
//!
//! A full spindle revolution of a cutter or holder section about the spindle axis is a
//! solid of revolution. When the stock and the protected target are solids of revolution
//! too, every occupancy test and every cut of turning_solid_replay.replay equals the same
//! test on the half-plane (Z, R) sections: volume = 2*pi * first moment of area about the
//! axis (Pappus). This module runs those tests in 2D and revolves the final section once.
//!
//! It answers only when every occupancy is clearly empty and every Boolean succeeds without
//! warnings. On any doubt it returns None and the caller runs the 3D replay, so a failed
//! check keeps the verdict and issue text of the 3D replay. A section is known only for a
//! cylinder blank, for stock that this module produced, and for a target whose section
//! reconstruction was verified (registry keyed by the B-rep checksum).
//! Ported 1:1 from `lathe_cam/meridian_replay.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::sync::{LazyLock, Mutex};

use sc_occ::gp::gp_Pnt;
use sc_occ::BRep::BRep_Builder;
use sc_occ::BRepAdaptor::BRepAdaptor_Curve;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Common, BRepAlgoAPI_Cut};
use sc_occ::BRepBndLib::brepbndlib;
use sc_occ::BRepBuilderAPI::{
    BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire,
};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepTools::breptools;
use sc_occ::Bnd::Bnd_Box;
use sc_occ::GProp::GProp_GProps;
use sc_occ::GeomAbs::{GeomAbs_Circle, GeomAbs_Line};
use sc_occ::ShapeFix::ShapeFix_Face;
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID, TopAbs_WIRE};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopoDS::{topods, TopoDS_Compound, TopoDS_Face, TopoDS_Shape, TopoDS_Wire};
use sc_occ::GC::GC_MakeArcOfCircle;
use sc_py::{py_sha256_hex, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, MotionStream, ToolContract};
use crate::geometry_service::{
    budget_value, register_meridian_compare, register_meridian_compare_fallback,
    GeometryServiceResult, ACCEPTANCE_BUDGETS,
};
use crate::material_regions::revolve_section;
use crate::region_replay::sweep_polygon;
use crate::section_boolean::{self, Edge as SecEdge};
use crate::teaching_replay::rectangle;
use crate::tooling::known;
use crate::turning_arcs::{
    circular_nose_radius, positive_radius_section, rounded_insert_geometry, sweep_arc_polygon,
    sweep_cutting_tool,
};
use crate::turning_solid_replay::{holder_section, SolidReplayResult};
use crate::turning_strategies::cutting_polygon;
use crate::volume_check::{BooleanAlgo, _alerts, ACCEPTANCE_MM3};

// The 3D replay accepts up to 1e-6 mm3 of common volume; the 2D path decides clear cases only.
pub const EMPTY_MM3: f64 = 1e-9;
pub const BALANCE_RELATIVE: f64 = 1e-10;
/// Relative balance bound for 3D adaptive solid quadrature (`volume_check::REFINE_EPS` refines to 1e-7,
/// so summing 3 solid uncertainty bounds can legitimately reach ~2e-7 * V even when |balance| ~ 1e-9 mm3).
pub const SOLID_BALANCE_RELATIVE: f64 = 5e-7;
pub const SCOPE: &str = "finite_full_revolution_cutter_on_actual_3d_stock";
pub const _LIMIT: usize = 512;

// OCC reports BadPositioning when a section has edges shorter than its tolerance range (the polygon of a nose
// radius sweep has 0.014 mm edges), and NotSplittableEdge for such an edge on a shared boundary. The result can
// still be exact: a cut with only these warnings is accepted when the Pappus balance proves it
// (step-classifier#186, the aluminium collar).
pub const _BALANCE_PROVED_ALERTS: [&str; 2] = [
    "BOPAlgo_AlertBadPositioning",
    "BOPAlgo_AlertNotSplittableEdge",
];

pub type MeridianBasis = ((f64, f64, f64), (f64, f64, f64));
pub type MeridianEntry = (TopoDS_Shape, MeridianBasis, String);

struct RegistryState {
    objects: Vec<(TopoDS_Shape, TopoDS_Shape, MeridianBasis, String)>,
    texts: IndexMap<String, MeridianEntry>,
    meridian: i64,
    no_section: i64,
    meridian_conservation: i64,
    meridian_compare: i64,
    balance_proved_cuts: i64,
    doubt: IndexMap<String, i64>,
}

static STATE: LazyLock<Mutex<RegistryState>> = LazyLock::new(|| {
    Mutex::new(RegistryState {
        objects: Vec::new(),
        texts: IndexMap::new(),
        meridian: 0,
        no_section: 0,
        meridian_conservation: 0,
        meridian_compare: 0,
        balance_proved_cuts: 0,
        doubt: IndexMap::new(),
    })
});

/// Snapshot of diagnostic counts mirroring `meridian_replay.STATS`.
pub fn stats_snapshot() -> JsonMap<String, Value> {
    let guard = STATE.lock().unwrap();
    let mut doubt_map = JsonMap::new();
    for (k, &v) in &guard.doubt {
        doubt_map.insert(k.clone(), Value::from(v));
    }
    let mut out = JsonMap::new();
    out.insert("meridian".to_string(), Value::from(guard.meridian));
    out.insert("no_section".to_string(), Value::from(guard.no_section));
    out.insert("doubt".to_string(), Value::Object(doubt_map));
    if guard.meridian_conservation > 0 {
        out.insert(
            "meridian_conservation".to_string(),
            Value::from(guard.meridian_conservation),
        );
    }
    if guard.meridian_compare > 0 {
        out.insert(
            "meridian_compare".to_string(),
            Value::from(guard.meridian_compare),
        );
    }
    if guard.balance_proved_cuts > 0 {
        out.insert(
            "balance_proved_cuts".to_string(),
            Value::from(guard.balance_proved_cuts),
        );
    }
    out
}

/// The 2D path cannot decide; the 3D replay decides.
#[derive(Debug, Clone)]
pub struct _Doubt(pub String);

impl std::fmt::Display for _Doubt {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl From<ScError> for _Doubt {
    fn from(exc: ScError) -> Self {
        let msg = match exc {
            ScError::ValueError(m)
            | ScError::RuntimeError(m)
            | ScError::KeyError(m)
            | ScError::TypeError(m) => m,
            ScError::Custom { kind, message } if kind == "OccError" => message,
            other => other.to_string(),
        };
        Self(msg)
    }
}

fn parse_holder_polygon(v: &Value) -> Result<Vec<(f64, f64)>, _Doubt> {
    let arr = v
        .as_array()
        .ok_or_else(|| _Doubt("holder polygon must be array".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for p in arr {
        let pair = p
            .as_array()
            .ok_or_else(|| _Doubt("holder point must be array".to_string()))?;
        if pair.len() < 2 {
            return Err(_Doubt("holder point length < 2".to_string()));
        }
        let z = pair[0]
            .as_f64()
            .ok_or_else(|| _Doubt("holder z must be float".to_string()))?;
        let r = pair[1]
            .as_f64()
            .ok_or_else(|| _Doubt("holder r must be float".to_string()))?;
        out.push((z, r));
    }
    Ok(out)
}

// py: lathe_cam/meridian_replay.py::enabled @ 62f0d88eebd4
pub fn enabled() -> bool {
    register_meridian_compare(compare);
    register_meridian_compare_fallback(compare_verified_revolutions);
    std::env::var("LATHE_CAM_MERIDIAN_REPLAY")
        .map(|v| v != "0")
        .unwrap_or(true)
}

// py: lathe_cam/meridian_replay.py::_key @ 4f857186d9db
pub fn _key(shape: &TopoDS_Shape) -> ScResult<String> {
    let text =
        breptools::WriteToString(shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    Ok(py_sha256_hex(text.as_bytes()))
}

// py: lathe_cam/meridian_replay.py::_basis @ ab58dfd3d353
pub fn _basis(origin: (f64, f64, f64), axis: (f64, f64, f64)) -> MeridianBasis {
    (origin, axis)
}

// py: lathe_cam/meridian_replay.py::_remember @ 0986de223225
pub fn _remember(shape: &TopoDS_Shape, section: &TopoDS_Shape, basis: MeridianBasis, kind: &str) {
    let mut guard = STATE.lock().unwrap();
    guard
        .objects
        .push((shape.clone(), section.clone(), basis, kind.to_string()));
    if guard.objects.len() > _LIMIT {
        let drop_n = guard.objects.len() - _LIMIT;
        guard.objects.drain(0..drop_n);
    }
}

// py: lathe_cam/meridian_replay.py::register @ 4ee6113d4758
pub fn register(
    shape: &TopoDS_Shape,
    section: &TopoDS_Shape,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    kind: &str,
) -> ScResult<String> {
    // Record that `shape` is exactly the revolution of `section` about this axis.
    //
    // `kind` 'target' marks the original part (from a verified section reconstruction);
    // a comparison with the target always stays in 3D (compare).
    register_meridian_compare(compare);
    register_meridian_compare_fallback(compare_verified_revolutions);
    let basis = _basis(origin, axis);
    _remember(shape, section, basis, kind);
    let key = _key(shape)?;
    let mut guard = STATE.lock().unwrap();
    guard.texts.shift_remove(&key);
    guard
        .texts
        .insert(key.clone(), (section.clone(), basis, kind.to_string()));
    while guard.texts.len() > _LIMIT {
        guard.texts.shift_remove_index(0);
    }
    Ok(key)
}

// py: lathe_cam/meridian_replay.py::_known @ 52cf28f71d8e
pub fn _known(shape: &TopoDS_Shape) -> Option<MeridianEntry> {
    // A mesh added later (volume or comparison checks) changes the B-rep text but not the
    // shape object, so the object test comes first.
    let guard = STATE.lock().unwrap();
    for (known_shape, section, basis, kind) in guard.objects.iter().rev() {
        if known_shape.IsSame(shape) {
            return Some((section.clone(), *basis, kind.clone()));
        }
    }
    None
}

// py: lathe_cam/meridian_replay.py::section_of @ 06b2ba81e268
pub fn section_of(
    shape: Option<&TopoDS_Shape>,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> Option<TopoDS_Shape> {
    let shape = shape?;
    let entry = _known(shape).or_else(|| {
        let key = _key(shape).ok()?;
        let guard = STATE.lock().unwrap();
        guard.texts.get(&key).cloned()
    })?;
    if entry.1 != _basis(origin, axis) {
        return None;
    }
    Some(entry.0)
}

/// Return the registered meridian section ONLY when `shape` is a verified `"stock"` revolution
/// about `(origin, axis)` (never `"target"`, which may carry non-axisymmetric features).
pub fn stock_section_of(
    shape: Option<&TopoDS_Shape>,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> Option<TopoDS_Shape> {
    let shape = shape?;
    let entry = _known(shape).or_else(|| {
        let key = _key(shape).ok()?;
        let guard = STATE.lock().unwrap();
        guard.texts.get(&key).cloned()
    })?;
    if entry.1 != _basis(origin, axis) || entry.2 != "stock" {
        return None;
    }
    Some(entry.0)
}

/// Exact Pappus revolved volume (mm³) for a registered `"stock"` solid of revolution; returns
/// `None` for any unknown or target shape so the caller runs 3D volume integration.
pub fn stock_volume(shape: &TopoDS_Shape) -> Option<f64> {
    let entry = _known(shape).or_else(|| {
        let key = _key(shape).ok()?;
        let guard = STATE.lock().unwrap();
        guard.texts.get(&key).cloned()
    })?;
    if entry.2 != "stock" {
        return None;
    }
    revolved_volume(&entry.0).ok()
}

/// Carry over the 2D meridian section of a separated solid component (`retained_components::select_component`)
/// when `source_shape` is a registered revolution (e.g. a parted-off bar split into retained shaft + stub).
/// Fails closed (registers nothing) unless exactly one face of `source_shape`'s meridian section
/// contains the projected `retained_point` in `(Z, R)`.
pub fn register_retained_component(
    source_shape: &TopoDS_Shape,
    kept_shape: &TopoDS_Shape,
    retained_point: (f64, f64, f64),
) -> bool {
    let Some((section, (origin, axis), kind)) = _known(source_shape).or_else(|| {
        let key = _key(source_shape).ok()?;
        let guard = STATE.lock().unwrap();
        guard.texts.get(&key).cloned()
    }) else {
        return false;
    };
    let a_len = (axis.0 * axis.0 + axis.1 * axis.1 + axis.2 * axis.2).sqrt();
    if !a_len.is_finite() || a_len <= 1e-12 {
        return false;
    }
    let a = (axis.0 / a_len, axis.1 / a_len, axis.2 / a_len);
    let d = (
        retained_point.0 - origin.0,
        retained_point.1 - origin.1,
        retained_point.2 - origin.2,
    );
    let z_pt = d.0 * a.0 + d.1 * a.1 + d.2 * a.2;
    let rx = d.0 - z_pt * a.0;
    let ry = d.1 - z_pt * a.1;
    let rz = d.2 - z_pt * a.2;
    let r_pt = (rx * rx + ry * ry + rz * rz).sqrt();
    if !z_pt.is_finite() || !r_pt.is_finite() {
        return false;
    }
    let pt2d = sc_occ::gp::gp_Pnt::new(z_pt, r_pt, 0.0);
    let Ok(mut exp) =
        sc_occ::TopExp::TopExp_Explorer::new(&section, sc_occ::TopAbs::TopAbs_FACE)
    else {
        return false;
    };
    let mut matched_faces: Vec<TopoDS_Shape> = Vec::new();
    while exp.More() {
        if let Ok(cur) = exp.Current() {
            if let Ok(face) = sc_occ::TopoDS::topods::Face(&cur) {
                if let Ok(clf) =
                    sc_occ::BRepClass::BRepClass_FaceClassifier::new(&face, &pt2d, 1e-6)
                {
                    if clf.State() == sc_occ::TopAbs::TopAbs_IN {
                        matched_faces.push(face);
                    }
                }
            }
        }
        exp.Next();
    }
    if matched_faces.len() != 1 {
        return false;
    }
    register(kept_shape, &matched_faces[0], origin, axis, &kind).is_ok()
}

/// Exact closed-form Pappus volume `2π ∬ r dz dr = 2π ∮ (-r²/2) dz` of directed `(Z, R)` loops
/// made of lines and circular arcs. Returns `None` if any point reaches `r < -1e-9` or is non-finite.
fn loops_revolved_volume(loops: &[Vec<SecEdge>]) -> Option<f64> {
    let mut moment = 0.0_f64;
    for lp in loops {
        for e in lp {
            if e.a.1 < -1e-9 || e.b.1 < -1e-9 {
                return None;
            }
            if e.kind == "line" {
                let dz = e.b.0 - e.a.0;
                let r0 = e.a.1;
                let r1 = e.b.1;
                moment += -dz * (r0 * r0 + r0 * r1 + r1 * r1) / 6.0;
            } else if e.kind == "arc" {
                let c = e.c?;
                let r = e.radius?;
                let sweep = e.sweep?;
                if !r.is_finite() || !sweep.is_finite() || r <= 0.0 {
                    return None;
                }
                let t0 = e.t0();
                let t1 = t0 + sweep;
                // Check lowest point of arc for negative radius.
                let mid = e.point(0.5);
                if mid.1 < -1e-9 {
                    return None;
                }
                // F(t) = (R/2) * [ -cr^2 cos(t) + 2 cr R (t/2 - sin(2t)/4) + R^2 (-cos(t) + cos^3(t)/3) ]
                let cr = c.1;
                let prim = |t: f64| -> f64 {
                    let ct = t.cos();
                    let s2t = (2.0 * t).sin();
                    0.5 * r
                        * (-cr * cr * ct
                            + 2.0 * cr * r * (0.5 * t - 0.25 * s2t)
                            + r * r * (-ct + ct * ct * ct / 3.0))
                };
                moment += prim(t1) - prim(t0);
            } else {
                return None;
            }
        }
    }
    if !moment.is_finite() {
        return None;
    }
    Some((2.0 * PI * moment).max(0.0))
}

fn loops_bbox(loops: &[Vec<SecEdge>]) -> Option<(f64, f64, f64, f64)> {
    let (mut z0, mut z1, mut r0, mut r1) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for lp in loops {
        for e in lp {
            let (ez0, ez1, er0, er1) = e.r#box();
            z0 = z0.min(ez0);
            z1 = z1.max(ez1);
            r0 = r0.min(er0);
            r1 = r1.max(er1);
        }
    }
    if z0.is_finite() && z1.is_finite() && r0.is_finite() && r1.is_finite() {
        Some((z0, z1, r0, r1))
    } else {
        None
    }
}

fn bboxes_apart(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> bool {
    !section_boolean::_boxes_meet(a, b, 1e-6)
}

/// Extract directed 2D `(Z, R)` `section_boolean` loops from a planar Z=0 meridian `TopoDS_Shape`
/// composed strictly of `GeomAbs_Line` and `GeomAbs_Circle` edges. Fails closed (`None`) on any
/// non-line/arc curve, non-planar edge, link error, or Pappus volume discrepancy.
fn shape_to_section_loops(shape: &TopoDS_Shape) -> Option<Vec<Vec<SecEdge>>> {
    if shape.IsNull() {
        return None;
    }
    let mut fexp = TopExp_Explorer::new(shape, TopAbs_FACE).ok()?;
    let mut all_loops: Vec<Vec<SecEdge>> = Vec::new();
    let mut face_count = 0usize;
    while fexp.More() {
        face_count += 1;
        let fshape = fexp.Current().ok()?;
        let face = topods::Face(&fshape).ok()?;
        let mut wexp = TopExp_Explorer::new(&face, TopAbs_WIRE).ok()?;
        while wexp.More() {
            let wshape = wexp.Current().ok()?;
            let mut eexp = TopExp_Explorer::new(&wshape, TopAbs_EDGE).ok()?;
            let mut wire_edges: Vec<SecEdge> = Vec::new();
            while eexp.More() {
                let eshape = eexp.Current().ok()?;
                let edge = topods::Edge(&eshape).ok()?;
                let curve = BRepAdaptor_Curve::new(&edge).ok()?;
                let mut u0 = curve.FirstParameter();
                let mut u1 = curve.LastParameter();
                if !u0.is_finite() || !u1.is_finite() {
                    return None;
                }
                if edge.Orientation() == TopAbs_REVERSED {
                    std::mem::swap(&mut u0, &mut u1);
                }
                let ctype = curve.GetType();
                if ctype == GeomAbs_Line {
                    let p0 = curve.Value(u0).ok()?;
                    let p1 = curve.Value(u1).ok()?;
                    if p0.Z().abs() > 1e-6 || p1.Z().abs() > 1e-6 {
                        return None;
                    }
                    let a = (p0.X(), p0.Y());
                    let b = (p1.X(), p1.Y());
                    if sc_py::py_hypot(b.0 - a.0, b.1 - a.1) <= 1e-10 {
                        eexp.Next();
                        continue;
                    }
                    wire_edges.push(SecEdge {
                        kind: "line".to_string(),
                        a,
                        b,
                        c: None,
                        radius: None,
                        sweep: None,
                        face_ids: Vec::new(),
                        axis: a.1.abs() <= 1e-9 && b.1.abs() <= 1e-9,
                    });
                } else if ctype == GeomAbs_Circle {
                    let circ = curve.Circle().ok()?;
                    let loc = circ.Location();
                    let dir = circ.Axis().Direction();
                    let r = circ.Radius();
                    if loc.Z().abs() > 1e-6 || dir.Z().abs() < 1.0 - 1e-6 || !r.is_finite() || r <= 1e-9 {
                        return None;
                    }
                    let c = (loc.X(), loc.Y());
                    if (u1 - u0).abs() <= 1e-10 {
                        eexp.Next();
                        continue;
                    }
                    let p_start = curve.Value(u0).ok()?;
                    let p_end = curve.Value(u1).ok()?;
                    // Split closed/full circles into two arcs so endpoints are distinct.
                    let spans: Vec<(f64, f64)> =
                        if sc_py::py_hypot(p_end.X() - p_start.X(), p_end.Y() - p_start.Y()) <= 1e-5 {
                            let um = 0.5 * (u0 + u1);
                            vec![(u0, um), (um, u1)]
                        } else {
                            vec![(u0, u1)]
                        };
                    for (sa, sb) in spans {
                        let p0 = curve.Value(sa).ok()?;
                        let p1 = curve.Value(sb).ok()?;
                        let pm = curve.Value(0.5 * (sa + sb)).ok()?;
                        if p0.Z().abs() > 1e-6 || p1.Z().abs() > 1e-6 || pm.Z().abs() > 1e-6 {
                            return None;
                        }
                        let t0 = (p0.Y() - c.1).atan2(p0.X() - c.0);
                        let tm = (pm.Y() - c.1).atan2(pm.X() - c.0);
                        let t1 = (p1.Y() - c.1).atan2(p1.X() - c.0);
                        let ccw_m = (tm - t0).rem_euclid(2.0 * PI);
                        let ccw_1 = (t1 - t0).rem_euclid(2.0 * PI);
                        if ccw_1 <= 1e-10 || (2.0 * PI - ccw_1) <= 1e-10 {
                            continue;
                        }
                        let sw = if ccw_m < ccw_1 { ccw_1 } else { ccw_1 - 2.0 * PI };
                        let cand = SecEdge {
                            kind: "arc".to_string(),
                            a: (p0.X(), p0.Y()),
                            b: (p1.X(), p1.Y()),
                            c: Some(c),
                            radius: Some(r),
                            sweep: Some(sw),
                            face_ids: Vec::new(),
                            axis: false,
                        };
                        if cand.distance((pm.X(), pm.Y())) > 1e-4 {
                            return None;
                        }
                        wire_edges.push(cand);
                    }
                } else {
                    return None;
                }
                eexp.Next();
            }
            if !wire_edges.is_empty() {
                // Weld nearly-coincident curve endpoints (e.g. line-to-arc 1e-15 ULP drift)
                // so `section_boolean::_link`'s exact-bit vertex lookup matches every shared vertex.
                let mut canonical: Vec<(f64, f64)> = Vec::new();
                let mut weld = |p: (f64, f64)| -> (f64, f64) {
                    for &q in &canonical {
                        if sc_py::py_hypot(p.0 - q.0, p.1 - q.1) <= 1e-7 {
                            return q;
                        }
                    }
                    canonical.push(p);
                    p
                };
                for e in &mut wire_edges {
                    e.a = weld(e.a);
                    e.b = weld(e.b);
                }
                let linked = section_boolean::_link(&wire_edges).ok()?;
                all_loops.extend(linked);
            }
            wexp.Next();
        }
        fexp.Next();
    }
    if face_count == 0 {
        return Some(Vec::new());
    }
    let directed = section_boolean::directed(&all_loops);
    // Cross-check extracted Pappus volume against the B-rep's revolved_volume to fail closed
    // on any orientation, shared-edge, or overlapping-face anomaly.
    let v_brep = revolved_volume(shape).ok()?;
    let v_loops = loops_revolved_volume(&directed)?;
    let tol = 1e-5_f64.max(1e-6 * v_brep.abs());
    if (v_brep - v_loops).abs() > tol {
        return None;
    }
    Some(directed)
}

/// Extract directed 2D `(Z, R)` `section_boolean` loops from a planar `Z = 0` sheet/face
/// `TopoDS_Shape` composed strictly of `GeomAbs_Line` and `GeomAbs_Circle` edges (including
/// signed `R < 0` coordinates used before axis reflection in `turning_arcs`). Fails closed
/// (`None`) on any 3D solid, non-planar edge, unsupported curve, or area discrepancy.
fn shape_to_planar_loops(shape: &TopoDS_Shape) -> Option<Vec<Vec<SecEdge>>> {
    if shape.IsNull() {
        return None;
    }
    if TopExp_Explorer::new(shape, TopAbs_SOLID).ok()?.More() {
        return None;
    }
    let mut fexp = TopExp_Explorer::new(shape, TopAbs_FACE).ok()?;
    let mut all_loops: Vec<Vec<SecEdge>> = Vec::new();
    let mut face_count = 0usize;
    while fexp.More() {
        face_count += 1;
        let fshape = fexp.Current().ok()?;
        let face = topods::Face(&fshape).ok()?;
        let mut wexp = TopExp_Explorer::new(&face, TopAbs_WIRE).ok()?;
        while wexp.More() {
            let wshape = wexp.Current().ok()?;
            let mut eexp = TopExp_Explorer::new(&wshape, TopAbs_EDGE).ok()?;
            let mut wire_edges: Vec<SecEdge> = Vec::new();
            while eexp.More() {
                let eshape = eexp.Current().ok()?;
                let edge = topods::Edge(&eshape).ok()?;
                let curve = BRepAdaptor_Curve::new(&edge).ok()?;
                let mut u0 = curve.FirstParameter();
                let mut u1 = curve.LastParameter();
                if !u0.is_finite() || !u1.is_finite() {
                    return None;
                }
                if edge.Orientation() == TopAbs_REVERSED {
                    std::mem::swap(&mut u0, &mut u1);
                }
                let ctype = curve.GetType();
                if ctype == GeomAbs_Line {
                    let p0 = curve.Value(u0).ok()?;
                    let p1 = curve.Value(u1).ok()?;
                    if p0.Z().abs() > 1e-6 || p1.Z().abs() > 1e-6 {
                        return None;
                    }
                    let a = (p0.X(), p0.Y());
                    let b = (p1.X(), p1.Y());
                    if sc_py::py_hypot(b.0 - a.0, b.1 - a.1) <= 1e-10 {
                        eexp.Next();
                        continue;
                    }
                    wire_edges.push(SecEdge {
                        kind: "line".to_string(),
                        a,
                        b,
                        c: None,
                        radius: None,
                        sweep: None,
                        face_ids: Vec::new(),
                        axis: a.1.abs() <= 1e-9 && b.1.abs() <= 1e-9,
                    });
                } else if ctype == GeomAbs_Circle {
                    let circ = curve.Circle().ok()?;
                    let loc = circ.Location();
                    let dir = circ.Axis().Direction();
                    let r = circ.Radius();
                    if loc.Z().abs() > 1e-6
                        || dir.Z().abs() < 1.0 - 1e-6
                        || !r.is_finite()
                        || r <= 1e-9
                    {
                        return None;
                    }
                    let c = (loc.X(), loc.Y());
                    if (u1 - u0).abs() <= 1e-10 {
                        eexp.Next();
                        continue;
                    }
                    let p_start = curve.Value(u0).ok()?;
                    let p_end = curve.Value(u1).ok()?;
                    let spans: Vec<(f64, f64)> =
                        if sc_py::py_hypot(p_end.X() - p_start.X(), p_end.Y() - p_start.Y()) <= 1e-5 {
                            let um = 0.5 * (u0 + u1);
                            vec![(u0, um), (um, u1)]
                        } else {
                            vec![(u0, u1)]
                        };
                    for (sa, sb) in spans {
                        let p0 = curve.Value(sa).ok()?;
                        let p1 = curve.Value(sb).ok()?;
                        let pm = curve.Value(0.5 * (sa + sb)).ok()?;
                        if p0.Z().abs() > 1e-6 || p1.Z().abs() > 1e-6 || pm.Z().abs() > 1e-6 {
                            return None;
                        }
                        let t0 = (p0.Y() - c.1).atan2(p0.X() - c.0);
                        let tm = (pm.Y() - c.1).atan2(pm.X() - c.0);
                        let t1 = (p1.Y() - c.1).atan2(p1.X() - c.0);
                        let ccw_m = (tm - t0).rem_euclid(2.0 * PI);
                        let ccw_1 = (t1 - t0).rem_euclid(2.0 * PI);
                        if ccw_1 <= 1e-10 || (2.0 * PI - ccw_1) <= 1e-10 {
                            continue;
                        }
                        let sw = if ccw_m < ccw_1 { ccw_1 } else { ccw_1 - 2.0 * PI };
                        let cand = SecEdge {
                            kind: "arc".to_string(),
                            a: (p0.X(), p0.Y()),
                            b: (p1.X(), p1.Y()),
                            c: Some(c),
                            radius: Some(r),
                            sweep: Some(sw),
                            face_ids: Vec::new(),
                            axis: false,
                        };
                        if cand.distance((pm.X(), pm.Y())) > 1e-4 {
                            return None;
                        }
                        wire_edges.push(cand);
                    }
                } else {
                    return None;
                }
                eexp.Next();
            }
            if !wire_edges.is_empty() {
                let mut canonical: Vec<(f64, f64)> = Vec::new();
                let mut weld = |p: (f64, f64)| -> (f64, f64) {
                    for &q in &canonical {
                        if sc_py::py_hypot(p.0 - q.0, p.1 - q.1) <= 1e-7 {
                            return q;
                        }
                    }
                    canonical.push(p);
                    p
                };
                for e in &mut wire_edges {
                    e.a = weld(e.a);
                    e.b = weld(e.b);
                }
                let linked = section_boolean::_link(&wire_edges).ok()?;
                all_loops.extend(linked);
            }
            wexp.Next();
        }
        fexp.Next();
    }
    if face_count == 0 {
        return Some(Vec::new());
    }
    let directed = section_boolean::directed(&all_loops);
    let mut props = GProp_GProps::new();
    brepgprop::SurfaceProperties(shape, &mut props).ok()?;
    let area_brep = props.Mass().abs();
    let area_loops: f64 = directed.iter().map(|lp| section_boolean::signed_area(lp)).sum();
    if !area_loops.is_finite() || area_loops < -1e-6 {
        return None;
    }
    let tol = 1e-5_f64.max(1e-5 * area_brep);
    if (area_brep - area_loops.abs()).abs() > tol {
        return None;
    }
    Some(directed)
}

fn wire_from_section_loop(lp: &[SecEdge]) -> Option<TopoDS_Wire> {
    let mut builder = BRepBuilderAPI_MakeWire::new();
    let pnt = |q: (f64, f64)| gp_Pnt::new(q.0, q.1, 0.0);
    let mut added = 0usize;
    for e in lp {
        if e.kind == "line" {
            if sc_py::py_hypot(e.b.0 - e.a.0, e.b.1 - e.a.1) <= 1e-10 {
                continue;
            }
            let oc_edge = BRepBuilderAPI_MakeEdge::from_pnts(&pnt(e.a), &pnt(e.b))
                .ok()?
                .Edge()
                .ok()?;
            builder.Add(&oc_edge).ok()?;
            added += 1;
        } else if e.kind == "arc" {
            let sweep = e.sweep?;
            if !sweep.is_finite() || sweep.abs() <= 1e-10 {
                continue;
            }
            // Split reflex/full arcs (>180 deg) so 3-point arc construction stays well-conditioned.
            let n_sub = if sweep.abs() > PI { 2usize } else { 1usize };
            for i in 0..n_sub {
                let u0 = (i as f64) / (n_sub as f64);
                let u1 = ((i + 1) as f64) / (n_sub as f64);
                let um = 0.5 * (u0 + u1);
                let p0 = if i == 0 { e.a } else { e.point(u0) };
                let pm = e.point(um);
                let p1 = if i + 1 == n_sub { e.b } else { e.point(u1) };
                let curve = GC_MakeArcOfCircle::from_3pnts(&pnt(p0), &pnt(pm), &pnt(p1))
                    .ok()?
                    .Value()
                    .ok()?;
                let oc_edge = BRepBuilderAPI_MakeEdge::from_curve(&curve)
                    .ok()?
                    .Edge()
                    .ok()?;
                builder.Add(&oc_edge).ok()?;
                added += 1;
            }
        } else {
            return None;
        }
    }
    if added == 0 || !builder.IsDone() {
        return None;
    }
    builder.Wire().ok()
}

fn section_loops_to_shape(loops: &[Vec<SecEdge>]) -> Option<TopoDS_Shape> {
    if loops.is_empty() {
        return Some(TopoDS_Compound::new().into());
    }
    let mut outers: Vec<(&[SecEdge], f64, TopoDS_Wire)> = Vec::new();
    let mut holes: Vec<(&[SecEdge], TopoDS_Wire)> = Vec::new();
    for lp in loops {
        if lp.is_empty() {
            continue;
        }
        let area = section_boolean::signed_area(lp);
        if area.abs() <= 1e-12 {
            continue;
        }
        let wire = wire_from_section_loop(lp)?;
        if area > 0.0 {
            outers.push((lp.as_slice(), area, wire));
        } else {
            holes.push((lp.as_slice(), wire));
        }
    }
    if outers.is_empty() {
        return None;
    }
    let mut hole_owners: Vec<Vec<usize>> = vec![Vec::new(); outers.len()];
    for (hi, (hlp, _)) in holes.iter().enumerate() {
        let probe = hlp[0].point(0.5);
        let mut best: Option<(usize, f64)> = None;
        for (oi, (olp, oarea, _)) in outers.iter().enumerate() {
            if section_boolean::winding(&[olp.to_vec()], probe) > 0 {
                if best.is_none_or(|(_, ba)| *oarea < ba) {
                    best = Some((oi, *oarea));
                }
            }
        }
        let (owner, _) = best?;
        hole_owners[owner].push(hi);
    }

    let mut faces: Vec<TopoDS_Face> = Vec::with_capacity(outers.len());
    for (oi, (_, _, outer_wire)) in outers.iter().enumerate() {
        let mut maker = BRepBuilderAPI_MakeFace::from_wire(outer_wire, true).ok()?;
        for &hi in &hole_owners[oi] {
            maker.Add(&holes[hi].1).ok()?;
        }
        if !maker.IsDone() {
            return None;
        }
        let raw_face = maker.Face().ok()?;
        let mut fix = ShapeFix_Face::new(&raw_face).ok()?;
        let _ = fix.FixOrientation();
        let _ = fix.Perform();
        faces.push(fix.Face().ok()?);
    }

    let shape: TopoDS_Shape = if faces.len() == 1 {
        faces.into_iter().next().unwrap().into()
    } else {
        let mut comp = TopoDS_Compound::new();
        let builder = BRep_Builder::new();
        builder.MakeCompound(&mut comp).ok()?;
        for f in &faces {
            builder.Add(&mut comp, f).ok()?;
        }
        comp.into()
    };

    if !BRepCheck_Analyzer::new(&shape).ok()?.IsValid() {
        return None;
    }
    let expected_area: f64 = loops.iter().map(|lp| section_boolean::signed_area(lp)).sum();
    let mut props = GProp_GProps::new();
    brepgprop::SurfaceProperties(&shape, &mut props).ok()?;
    let actual_area = props.Mass().abs();
    let tol = 1e-4_f64.max(1e-4 * expected_area.abs());
    if (actual_area - expected_area.abs()).abs() > tol {
        return None;
    }
    Some(shape)
}

/// Exact fail-closed 2D line/arc Boolean fallback for planar `Z = 0` meridian sheet shapes when
/// `BRepAlgoAPI` sheet classification fails on tangent circular arcs (e.g. `turning_arcs` sweeps).
/// Returns `None` for any 3D solid, non-planar shape, unsupported curve, or verification mismatch.
pub fn planar_section_boolean(
    kind: &str,
    a: &TopoDS_Shape,
    b: &TopoDS_Shape,
) -> Option<TopoDS_Shape> {
    if !matches!(kind, "fuse" | "cut" | "common") {
        return None;
    }
    let la = shape_to_planar_loops(a)?;
    let lb = shape_to_planar_loops(b)?;
    let raw = section_boolean::boolean(kind, &la, &lb).ok()?;
    let unified: Vec<Vec<SecEdge>> = raw
        .into_iter()
        .map(|lp| section_boolean::unify(&lp))
        .filter(|lp| !lp.is_empty())
        .collect();
    if unified.is_empty() && kind == "fuse" && (!la.is_empty() || !lb.is_empty()) {
        return None;
    }
    section_loops_to_shape(&unified)
}

fn empty_loops(
    a: &[Vec<SecEdge>],
    a_box: Option<(f64, f64, f64, f64)>,
    b: &[Vec<SecEdge>],
    b_box: Option<(f64, f64, f64, f64)>,
) -> Option<bool> {
    let (Some(ab), Some(bb)) = (a_box, b_box) else {
        return Some(true);
    };
    if bboxes_apart(ab, bb) {
        return Some(true);
    }
    let common = section_boolean::boolean("common", a, b).ok()?;
    let vol = loops_revolved_volume(&common)?;
    Some(vol <= EMPTY_MM3)
}

/// Fail-closed 2D Pappus check proving two meridian sections on the same axis are strictly disjoint.
/// Returns `true` only when `_empty` proves zero overlap without warnings; `false` means the caller
/// must decide in 3D.
pub fn section_disjoint(a: &TopoDS_Shape, b: &TopoDS_Shape) -> bool {
    if let (Some(la), Some(lb)) = (shape_to_section_loops(a), shape_to_section_loops(b)) {
        if empty_loops(&la, loops_bbox(&la), &lb, loops_bbox(&lb)) == Some(true) {
            return true;
        }
    }
    _empty(a, b, None).is_ok()
}

/// Fail-closed 2D Pappus check proving `inner` is contained in `outer` (both meridian sections on
/// the same axis): `V(inner \ outer) <= EMPTY_MM3`. Returns `false` on any doubt so the caller
/// decides in 3D.
pub fn section_contained(inner: &TopoDS_Shape, outer: &TopoDS_Shape) -> bool {
    if let (Some(li), Some(lo)) = (shape_to_section_loops(inner), shape_to_section_loops(outer)) {
        if let Ok(outside) = section_boolean::boolean("cut", &li, &lo) {
            if loops_revolved_volume(&outside).is_some_and(|v| v <= EMPTY_MM3) {
                return true;
            }
        }
    }
    let run = (|| -> Result<bool, _Doubt> {
        let outside = _boolean("cut", inner, outer)?;
        Ok(revolved_volume(&outside)? <= EMPTY_MM3)
    })();
    matches!(run, Ok(true))
}

// py: lathe_cam/meridian_replay.py::remember_text @ f7a73bccef66
pub fn remember_text(shape: &TopoDS_Shape, text_sha256: &str) -> bool {
    // The artifact store wrote `shape` as this text (StockArtifacts.put).
    let entry = _known(shape);
    if let Some(entry) = entry {
        let mut guard = STATE.lock().unwrap();
        guard.texts.shift_remove(text_sha256);
        guard.texts.insert(text_sha256.to_string(), entry);
        return true;
    }
    false
}

// py: lathe_cam/meridian_replay.py::remember_read @ 58ab9798accb
pub fn remember_read(shape: &TopoDS_Shape, text_sha256: &str) -> bool {
    // The artifact store read `shape` from this verified text (StockArtifacts.get).
    let entry = {
        let guard = STATE.lock().unwrap();
        guard.texts.get(text_sha256).cloned()
    };
    if let Some((sec, basis, kind)) = entry {
        _remember(shape, &sec, basis, &kind);
        return true;
    }
    false
}

// py: lathe_cam/meridian_replay.py::conservation @ ceb93e3b0d25
pub fn conservation(
    before: Option<&TopoDS_Shape>,
    after: Option<&TopoDS_Shape>,
) -> Option<JsonMap<String, Value>> {
    // verify_material_conservation for two registered stocks on one axis: no added material, and
    // V(before) - V(after) - V(before - after) = 0 on the sections (Pappus).
    //
    // Returns None (the 3D check decides) for an unknown shape or anything but a clear pass.
    if !enabled() {
        return None;
    }
    let (Some(before), Some(after)) = (before, after) else {
        return None;
    };
    let lookup = |s: &TopoDS_Shape| -> Option<MeridianEntry> {
        _known(s).or_else(|| {
            let k = _key(s).ok()?;
            let guard = STATE.lock().unwrap();
            guard.texts.get(&k).cloned()
        })
    };
    let run = (|| -> Result<Option<JsonMap<String, Value>>, _Doubt> {
        let first = lookup(before);
        let second = lookup(after);
        let (Some(first), Some(second)) = (first, second) else {
            return Ok(None);
        };
        if first.1 != second.1 || first.2 == "target" || second.2 == "target" {
            return Ok(None);
        }
        let (initial, final_v, removed, added) = if let (Some(la), Some(lb)) = (
            shape_to_section_loops(&first.0),
            shape_to_section_loops(&second.0),
        ) {
            if let (Some(vi), Some(vf), Ok(rem_l), Ok(add_l)) = (
                loops_revolved_volume(&la),
                loops_revolved_volume(&lb),
                section_boolean::boolean("cut", &la, &lb),
                section_boolean::boolean("cut", &lb, &la),
            ) {
                if let (Some(vr), Some(va)) = (
                    loops_revolved_volume(&rem_l),
                    loops_revolved_volume(&add_l),
                ) {
                    (vi, vf, vr, va)
                } else {
                    (
                        revolved_volume(&first.0)?,
                        revolved_volume(&second.0)?,
                        revolved_volume(&_boolean("cut", &first.0, &second.0)?)?,
                        revolved_volume(&_boolean("cut", &second.0, &first.0)?)?,
                    )
                }
            } else {
                (
                    revolved_volume(&first.0)?,
                    revolved_volume(&second.0)?,
                    revolved_volume(&_boolean("cut", &first.0, &second.0)?)?,
                    revolved_volume(&_boolean("cut", &second.0, &first.0)?)?,
                )
            }
        } else {
            (
                revolved_volume(&first.0)?,
                revolved_volume(&second.0)?,
                revolved_volume(&_boolean("cut", &first.0, &second.0)?)?,
                revolved_volume(&_boolean("cut", &second.0, &first.0)?)?,
            )
        };
        let balance = initial - final_v - removed;
        // Three revolved volumes of a large part carry a float error near 1e-11 of the volume: the limit grows
        // with it, so a 0.1 m3 part is not sent to the slower, noisier 3D check (step-classifier#175, L1-403).
        // A loose slug or a missing ring is many orders larger.
        let limit = ACCEPTANCE_MM3.max(BALANCE_RELATIVE * initial);
        if added > EMPTY_MM3 || balance.abs() > limit {
            return Ok(None);
        }
        {
            let mut guard = STATE.lock().unwrap();
            guard.meridian_conservation += 1;
        }
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(true));
        out.insert("status".to_string(), Value::String("passed".to_string()));
        out.insert("balance_mm3".to_string(), Value::from(balance));
        out.insert("uncertainty_mm3".to_string(), Value::from(0.0));
        out.insert("added_mm3".to_string(), Value::from(added));
        out.insert("limit_mm3".to_string(), Value::from(limit));
        out.insert(
            "scope".to_string(),
            Value::String("meridian_section_balance".to_string()),
        );
        out.insert(
            "method".to_string(),
            Value::String("meridian_section".to_string()),
        );
        Ok(Some(out))
    })();
    run.ok().flatten()
}

// py: lathe_cam/meridian_replay.py::compare @ 3bc5df90e5cc
pub fn compare(
    original: &TopoDS_Shape,
    reconstructed: &TopoDS_Shape,
) -> Option<GeometryServiceResult> {
    // compare_solids for two registered stocks on one axis, when their sections agree.
    //
    // Returns None (the 3D comparison decides) for a target, an unknown shape, or any
    // difference above the empty-volume budget: only clear agreement is decided here.
    if !enabled() || original.IsNull() || reconstructed.IsNull() {
        return None;
    }
    let lookup = |s: &TopoDS_Shape| -> Option<MeridianEntry> {
        _known(s).or_else(|| {
            let k = _key(s).ok()?;
            let guard = STATE.lock().unwrap();
            guard.texts.get(&k).cloned()
        })
    };
    let run = (|| -> Result<Option<GeometryServiceResult>, _Doubt> {
        let first = lookup(original);
        let second = lookup(reconstructed);
        let (Some(first), Some(second)) = (first, second) else {
            return Ok(None);
        };
        if first.1 != second.1 || first.2 != "stock" || second.2 != "stock" {
            return Ok(None);
        }
        let empty = ACCEPTANCE_BUDGETS
            .iter()
            .find(|&&(k, _)| k == "boolean_empty_volume_mm3")
            .map(|&(_, v)| v)
            .unwrap_or(1e-3);
        let (missing, excess, orig_vol) = if let (Some(la), Some(lb)) = (
            shape_to_section_loops(&first.0),
            shape_to_section_loops(&second.0),
        ) {
            if let (Some(vo), Ok(miss_l), Ok(exc_l)) = (
                loops_revolved_volume(&la),
                section_boolean::boolean("cut", &la, &lb),
                section_boolean::boolean("cut", &lb, &la),
            ) {
                if let (Some(vm), Some(ve)) = (
                    loops_revolved_volume(&miss_l),
                    loops_revolved_volume(&exc_l),
                ) {
                    (vm, ve, vo)
                } else {
                    (
                        revolved_volume(&_boolean("cut", &first.0, &second.0)?)?,
                        revolved_volume(&_boolean("cut", &second.0, &first.0)?)?,
                        revolved_volume(&first.0)?,
                    )
                }
            } else {
                (
                    revolved_volume(&_boolean("cut", &first.0, &second.0)?)?,
                    revolved_volume(&_boolean("cut", &second.0, &first.0)?)?,
                    revolved_volume(&first.0)?,
                )
            }
        } else {
            (
                revolved_volume(&_boolean("cut", &first.0, &second.0)?)?,
                revolved_volume(&_boolean("cut", &second.0, &first.0)?)?,
                revolved_volume(&first.0)?,
            )
        };
        if missing > empty || excess > empty {
            return Ok(None);
        }
        {
            let mut guard = STATE.lock().unwrap();
            guard.meridian_compare += 1;
        }
        let side = |volume: f64| -> Value {
            let mut m = JsonMap::new();
            m.insert("op_status".to_string(), Value::String("ok".to_string()));
            m.insert("volume_mm3".to_string(), Value::from(volume));
            m.insert("max_extent_mm".to_string(), Value::from(0.0));
            m.insert(
                "method".to_string(),
                Value::String("meridian_section".to_string()),
            );
            Value::Object(m)
        };
        let mut budgets = JsonMap::new();
        for (k, v) in ACCEPTANCE_BUDGETS {
            budgets.insert(k.to_string(), Value::from(v));
        }
        let mut res =
            GeometryServiceResult::new("ok", "boolean_within_acceptance_or_empty_agreement");
        res.diagnostics
            .insert("original_volume_mm3".to_string(), Value::from(orig_vol));
        res.diagnostics.insert("missing".to_string(), side(missing));
        res.diagnostics.insert("excess".to_string(), side(excess));
        res.diagnostics
            .insert("missing_empty_agreement".to_string(), Value::Bool(true));
        res.diagnostics
            .insert("excess_empty_agreement".to_string(), Value::Bool(true));
        res.diagnostics
            .insert("acceptance_budgets".to_string(), Value::Object(budgets));
        res.diagnostics.insert(
            "method".to_string(),
            Value::String("meridian_section".to_string()),
        );
        res.payload
            .insert("agreement".to_string(), Value::Bool(true));
        Ok(Some(res))
    })();
    run.ok().flatten()
}

/// Exact 2D meridian comparison fallback for `geometry_service::compare_solids` when 3D
/// `BRepAlgoAPI_Cut` itself fails (`op_status != "ok"`, e.g. on coincident knife-edge cones).
/// Decides ONLY when both shapes are verified solids of revolution registered on the exact same
/// `(origin, axis)` (including `"target"` whose coaxial faces and Pappus volume were verified by
/// `validate_region_reconstruction`). Applies the exact same `ACCEPTANCE_BUDGETS` as 3D comparison
/// and returns `"incomplete"` (never falsely passes) if residuals exceed acceptance.
pub fn compare_verified_revolutions(
    original: &TopoDS_Shape,
    reconstructed: &TopoDS_Shape,
) -> Option<GeometryServiceResult> {
    if !enabled() || original.IsNull() || reconstructed.IsNull() {
        return None;
    }
    let lookup = |s: &TopoDS_Shape| -> Option<MeridianEntry> {
        _known(s).or_else(|| {
            let k = _key(s).ok()?;
            let guard = STATE.lock().unwrap();
            guard.texts.get(&k).cloned()
        })
    };
    let run = (|| -> Result<Option<GeometryServiceResult>, _Doubt> {
        let first = lookup(original);
        let second = lookup(reconstructed);
        let (Some(first), Some(second)) = (first, second) else {
            return Ok(None);
        };
        if first.1 != second.1
            || !matches!(first.2.as_str(), "stock" | "target")
            || !matches!(second.2.as_str(), "stock" | "target")
        {
            return Ok(None);
        }
        let extent_from_loops = |loops: &[Vec<SecEdge>]| -> f64 {
            match loops_bbox(loops) {
                Some((z0, z1, _r0, r1)) => (z1 - z0).max(2.0 * r1.max(0.0)).max(0.0),
                None => 0.0,
            }
        };
        let extent_from_shape = |sec: &TopoDS_Shape| -> Result<f64, _Doubt> {
            let mut bnd = Bnd_Box::new();
            brepbndlib::Add(sec, &mut bnd).map_err(|e| _Doubt(e.to_string()))?;
            if bnd.IsVoid() {
                return Ok(0.0);
            }
            let (z0, _r0, _, z1, r1, _) = bnd.Get().map_err(|e| _Doubt(e.to_string()))?;
            Ok((z1 - z0).max(2.0 * r1.max(0.0)).max(0.0))
        };

        let (miss_v, miss_ext, exc_v, exc_ext, orig_vol) = if let (Some(la), Some(lb)) = (
            shape_to_section_loops(&first.0),
            shape_to_section_loops(&second.0),
        ) {
            if let (Some(vo), Ok(miss_l), Ok(exc_l)) = (
                loops_revolved_volume(&la),
                section_boolean::boolean("cut", &la, &lb),
                section_boolean::boolean("cut", &lb, &la),
            ) {
                if let (Some(vm), Some(ve)) = (
                    loops_revolved_volume(&miss_l),
                    loops_revolved_volume(&exc_l),
                ) {
                    (
                        vm,
                        extent_from_loops(&miss_l),
                        ve,
                        extent_from_loops(&exc_l),
                        vo,
                    )
                } else {
                    let ms = _boolean("cut", &first.0, &second.0)?;
                    let es = _boolean("cut", &second.0, &first.0)?;
                    (
                        revolved_volume(&ms)?,
                        extent_from_shape(&ms)?,
                        revolved_volume(&es)?,
                        extent_from_shape(&es)?,
                        revolved_volume(&first.0)?,
                    )
                }
            } else {
                let ms = _boolean("cut", &first.0, &second.0)?;
                let es = _boolean("cut", &second.0, &first.0)?;
                (
                    revolved_volume(&ms)?,
                    extent_from_shape(&ms)?,
                    revolved_volume(&es)?,
                    extent_from_shape(&es)?,
                    revolved_volume(&first.0)?,
                )
            }
        } else {
            let ms = _boolean("cut", &first.0, &second.0)?;
            let es = _boolean("cut", &second.0, &first.0)?;
            (
                revolved_volume(&ms)?,
                extent_from_shape(&ms)?,
                revolved_volume(&es)?,
                extent_from_shape(&es)?,
                revolved_volume(&first.0)?,
            )
        };

        let vol = orig_vol.max(1e-12);
        let empty_tol = budget_value("boolean_empty_volume_mm3");
        let frac_tol = budget_value("boolean_residual_volume_frac");
        let extent_tol = budget_value("boolean_residual_max_component_extent_mm");

        let miss_empty = miss_v <= empty_tol;
        let exc_empty = exc_v <= empty_tol;
        let miss_ok = miss_empty || (miss_v / vol <= frac_tol && miss_ext <= extent_tol);
        let exc_ok = exc_empty || (exc_v / vol <= frac_tol && exc_ext <= extent_tol);

        {
            let mut guard = STATE.lock().unwrap();
            guard.meridian_compare += 1;
        }
        let side = |volume: f64, extent: f64, is_empty: bool| -> Value {
            let mut m = JsonMap::new();
            m.insert("op_status".to_string(), Value::String("ok".to_string()));
            m.insert("volume_mm3".to_string(), Value::from(volume));
            m.insert(
                "max_extent_mm".to_string(),
                Value::from(if is_empty { 0.0 } else { extent }),
            );
            m.insert("empty_result".to_string(), Value::Bool(is_empty));
            m.insert(
                "method".to_string(),
                Value::String("meridian_section_fallback".to_string()),
            );
            Value::Object(m)
        };
        let mut budgets = JsonMap::new();
        for (k, v) in ACCEPTANCE_BUDGETS {
            budgets.insert(k.to_string(), Value::from(v));
        }
        let mut res = if miss_ok && exc_ok {
            GeometryServiceResult::new("ok", "boolean_within_acceptance_or_empty_agreement")
        } else {
            GeometryServiceResult::new("incomplete", "boolean_residual_exceeds_acceptance")
        };
        res.diagnostics
            .insert("original_volume_mm3".to_string(), Value::from(orig_vol));
        res.diagnostics
            .insert("missing".to_string(), side(miss_v, miss_ext, miss_empty));
        res.diagnostics
            .insert("excess".to_string(), side(exc_v, exc_ext, exc_empty));
        res.diagnostics
            .insert("missing_empty_agreement".to_string(), Value::Bool(miss_empty));
        res.diagnostics
            .insert("excess_empty_agreement".to_string(), Value::Bool(exc_empty));
        res.diagnostics
            .insert("acceptance_budgets".to_string(), Value::Object(budgets));
        res.diagnostics.insert(
            "method".to_string(),
            Value::String("meridian_section_fallback".to_string()),
        );
        res.payload
            .insert("agreement".to_string(), Value::Bool(miss_ok && exc_ok));
        Ok(Some(res))
    })();
    run.ok().flatten()
}

// py: lathe_cam/meridian_replay.py::register_cylinder @ 40de6371bc04
pub fn register_cylinder(
    shape: &TopoDS_Shape,
    z_min: f64,
    z_max: f64,
    radius: f64,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
) -> ScResult<String> {
    let rect = rectangle(z_min, z_max, 0.0, radius)?;
    register(shape, &rect, origin, axis, "stock")
}

// py: lathe_cam/meridian_replay.py::revolved_volume @ c3c40a3020da
pub fn revolved_volume(section: &TopoDS_Shape) -> Result<f64, _Doubt> {
    // Volume of the full revolution of a section with R >= 0 (Pappus).
    let mut props = GProp_GProps::new();
    brepgprop::SurfaceProperties(section, &mut props).map_err(|e| _Doubt(e.to_string()))?;
    let area = props.Mass().abs();
    if area == 0.0 {
        return Ok(0.0);
    }
    let com = props.CentreOfMass().map_err(|e| _Doubt(e.to_string()))?;
    let radius = com.Y();
    if radius < -1e-9 {
        return Err(_Doubt("negative-radius section".to_string()));
    }
    Ok(2.0 * PI * area * radius.max(0.0))
}

// py: lathe_cam/meridian_replay.py::_build @ b7cb050851ef
pub fn _build(
    kind: &str,
    a: &TopoDS_Shape,
    b: &TopoDS_Shape,
) -> Result<(TopoDS_Shape, BTreeSet<String>), _Doubt> {
    if kind == "common" {
        let mut op = BRepAlgoAPI_Common::new(a, b).map_err(|e| _Doubt(e.to_string()))?;
        op.Build().map_err(|e| _Doubt(e.to_string()))?;
        if !op.IsDone() || op.HasErrors() {
            return Err(_Doubt(format!("2D Boolean {kind} unresolved")));
        }
        let shape = op.Shape().map_err(|e| _Doubt(e.to_string()))?;
        let warnings: BTreeSet<String> = if op.HasWarnings() {
            _alerts(BooleanAlgo::Common(&op)).into_iter().collect()
        } else {
            BTreeSet::new()
        };
        Ok((shape, warnings))
    } else {
        let mut op = BRepAlgoAPI_Cut::new(a, b).map_err(|e| _Doubt(e.to_string()))?;
        op.Build().map_err(|e| _Doubt(e.to_string()))?;
        if !op.IsDone() || op.HasErrors() {
            return Err(_Doubt(format!("2D Boolean {kind} unresolved")));
        }
        let shape = op.Shape().map_err(|e| _Doubt(e.to_string()))?;
        let warnings: BTreeSet<String> = if op.HasWarnings() {
            _alerts(BooleanAlgo::Cut(&op)).into_iter().collect()
        } else {
            BTreeSet::new()
        };
        Ok((shape, warnings))
    }
}

// py: lathe_cam/meridian_replay.py::_boolean @ 2f83c6b0ace6
pub fn _boolean(kind: &str, a: &TopoDS_Shape, b: &TopoDS_Shape) -> Result<TopoDS_Shape, _Doubt> {
    let (shape, warnings) = _build(kind, a, b)?;
    let warnings_allowed = warnings
        .iter()
        .all(|w| _BALANCE_PROVED_ALERTS.contains(&w.as_str()));
    if !warnings.is_empty() && (kind != "cut" || !warnings_allowed) {
        return Err(_Doubt(format!("2D Boolean {kind} unresolved")));
    }
    // An empty Compound is the valid result of `cut(after, before)` when `after ⊆ before`
    // (conservation / equality checks). OpenCASCADE's BRepCheck_Analyzer treats an empty compound
    // as valid, whereas `sc_occ::BRepCheck_Analyzer` returns false on empty compounds.
    let is_empty_compound = !shape.IsNull()
        && matches!(shape.ShapeType(), sc_occ::TopAbs::TopAbs_COMPOUND)
        && !sc_occ::TopExp::TopExp_Explorer::new(&shape, sc_occ::TopAbs::TopAbs_VERTEX)
            .map_err(|e| _Doubt(e.to_string()))?
            .More();
    if kind == "cut"
        && !is_empty_compound
        && !BRepCheck_Analyzer::new(&shape)
            .map_err(|e| _Doubt(e.to_string()))?
            .IsValid()
    {
        return Err(_Doubt("2D cut result invalid".to_string()));
    }
    if !warnings.is_empty() {
        // V(a) = V(a - b) + V(a & b), and a - b adds nothing outside a.
        let (common, other) = _build("common", a, b)?;
        let (added, more) = _build("cut", &shape, a)?;
        let all_allowed = other
            .union(&more)
            .all(|w| _BALANCE_PROVED_ALERTS.contains(&w.as_str()));
        if !all_allowed {
            return Err(_Doubt("2D Boolean cut unresolved".to_string()));
        }
        let initial = revolved_volume(a)?;
        let balance = initial - revolved_volume(&shape)? - revolved_volume(&common)?;
        if revolved_volume(&added)? > EMPTY_MM3
            || balance.abs() > EMPTY_MM3.max(BALANCE_RELATIVE * initial)
        {
            return Err(_Doubt("2D Boolean cut unresolved".to_string()));
        }
        let mut guard = STATE.lock().unwrap();
        guard.balance_proved_cuts += 1;
    }
    Ok(shape)
}

// py: lathe_cam/meridian_replay.py::_box @ 21e1f811528e
pub fn _box(shape: &TopoDS_Shape) -> Result<Bnd_Box, _Doubt> {
    // A box that contains the section (BRepBndLib.Add is never smaller than the shape).
    let mut bnd = Bnd_Box::new();
    brepbndlib::Add(shape, &mut bnd).map_err(|e| _Doubt(e.to_string()))?;
    bnd.Enlarge(1e-6);
    Ok(bnd)
}

// py: lathe_cam/meridian_replay.py::_apart @ 7f64a630a323
pub fn _apart(
    shape: &TopoDS_Shape,
    obstacle: &TopoDS_Shape,
    obstacle_box: Option<&Bnd_Box>,
) -> Result<bool, _Doubt> {
    // True when the boxes do not overlap: then the common is empty, exactly.
    let sbox = _box(shape)?;
    match obstacle_box {
        Some(obox) => Ok(obox.IsOut(&sbox)),
        None => Ok(_box(obstacle)?.IsOut(&sbox)),
    }
}

/// Conservative 2D edge-AABB index for a single-face planar meridian section in Z=0.
/// Proves strict disjointness from any query shape whose bounding rectangle does not meet
/// any boundary edge box and has a corner classified strictly `TopAbs_OUT` (Jordan curve theorem).
/// Always fails closed (`false`) so the caller falls back to the exact 2D Boolean.
struct MeridianFaceIndex {
    face: TopoDS_Shape,
    z0: f64,
    r0: f64,
    z1: f64,
    r1: f64,
    edge_boxes: Vec<(f64, f64, f64, f64)>,
}

impl MeridianFaceIndex {
    fn try_build(shape: &TopoDS_Shape) -> Option<Self> {
        let mut fexp =
            sc_occ::TopExp::TopExp_Explorer::new(shape, sc_occ::TopAbs::TopAbs_FACE).ok()?;
        let mut face: Option<TopoDS_Shape> = None;
        while fexp.More() {
            if face.is_some() {
                return None;
            }
            let cur = fexp.Current().ok()?;
            face = Some(sc_occ::TopoDS::topods::Face(&cur).ok()?);
            fexp.Next();
        }
        let face = face?;
        let mut eexp =
            sc_occ::TopExp::TopExp_Explorer::new(&face, sc_occ::TopAbs::TopAbs_EDGE).ok()?;
        let mut edge_boxes = Vec::new();
        let (mut z0, mut r0, mut z1, mut r1) = (
            f64::INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NEG_INFINITY,
        );
        const PAD: f64 = 1e-4;
        while eexp.More() {
            let cur = eexp.Current().ok()?;
            let mut eb = Bnd_Box::new();
            brepbndlib::Add(&cur, &mut eb).ok()?;
            let (ez0, er0, _, ez1, er1, _) = eb.Get().ok()?;
            if ![ez0, er0, ez1, er1].iter().all(|v| v.is_finite()) {
                return None;
            }
            let (ez0, er0, ez1, er1) = (ez0 - PAD, er0 - PAD, ez1 + PAD, er1 + PAD);
            z0 = z0.min(ez0);
            r0 = r0.min(er0);
            z1 = z1.max(ez1);
            r1 = r1.max(er1);
            edge_boxes.push((ez0, er0, ez1, er1));
            eexp.Next();
        }
        if edge_boxes.is_empty() {
            return None;
        }
        Some(Self {
            face,
            z0,
            r0,
            z1,
            r1,
            edge_boxes,
        })
    }

    fn strictly_disjoint(&self, query_box: &Bnd_Box) -> bool {
        let Ok((qx0, qy0, _, qx1, qy1, _)) = query_box.Get() else {
            return false;
        };
        if ![qx0, qy0, qx1, qy1].iter().all(|v| v.is_finite()) {
            return false;
        }
        if qx1 < self.z0 || qx0 > self.z1 || qy1 < self.r0 || qy0 > self.r1 {
            return true;
        }
        for &(ez0, er0, ez1, er1) in &self.edge_boxes {
            if !(qx1 < ez0 || qx0 > ez1 || qy1 < er0 || qy0 > er1) {
                return false;
            }
        }
        let pt = sc_occ::gp::gp_Pnt::new(qx0, qy0, 0.0);
        sc_occ::BRepClass::BRepClass_FaceClassifier::new(&self.face, &pt, 1e-4)
            .map(|clf| clf.State() == sc_occ::TopAbs::TopAbs_OUT)
            .unwrap_or(false)
    }
}

// py: lathe_cam/meridian_replay.py::_empty @ 98df6c978edb
pub fn _empty(
    shape: &TopoDS_Shape,
    obstacle: &TopoDS_Shape,
    obstacle_box: Option<&Bnd_Box>,
) -> Result<(), _Doubt> {
    _empty_indexed(shape, obstacle, obstacle_box, None)
}

fn _empty_indexed(
    shape: &TopoDS_Shape,
    obstacle: &TopoDS_Shape,
    obstacle_box: Option<&Bnd_Box>,
    obstacle_index: Option<&MeridianFaceIndex>,
) -> Result<(), _Doubt> {
    let sbox = _box(shape)?;
    let apart = match obstacle_box {
        Some(obox) => obox.IsOut(&sbox),
        None => _box(obstacle)?.IsOut(&sbox),
    };
    if apart {
        return Ok(());
    }
    if let Some(idx) = obstacle_index {
        if idx.strictly_disjoint(&sbox) {
            return Ok(());
        }
    }
    if revolved_volume(&_boolean("common", shape, obstacle)?)? > EMPTY_MM3 {
        return Err(_Doubt("occupancy not clearly empty".to_string()));
    }
    Ok(())
}

// py: lathe_cam/meridian_replay.py::_unify @ 5715629d6867
pub fn _unify(section: &TopoDS_Shape) -> Result<TopoDS_Shape, _Doubt> {
    let mut unified = ShapeUpgrade_UnifySameDomain::new(section, true, true, false)
        .map_err(|e| _Doubt(e.to_string()))?;
    unified.Build().map_err(|e| _Doubt(e.to_string()))?;
    let shape = unified.Shape().map_err(|e| _Doubt(e.to_string()))?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| _Doubt(e.to_string()))?
        .IsValid()
    {
        return Err(_Doubt("unified stock section invalid".to_string()));
    }
    Ok(shape)
}

// py: lathe_cam/meridian_replay.py::replay @ 6d09a60d483f
#[allow(clippy::too_many_arguments)]
pub fn replay(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> Option<SolidReplayResult> {
    // The 3D replay's result from 2D sections, or None when the 3D replay must decide.
    if !enabled() {
        return None;
    }
    let section = section_of(Some(stock), origin, axis);
    let guard_sec = protected.and_then(|p| section_of(Some(p), origin, axis));
    // A fixture is decided in 2D only when it is a registered revolution (the live centre).
    let obstacles_opt: Vec<Option<TopoDS_Shape>> = fixtures
        .iter()
        .map(|f| section_of(Some(f), origin, axis))
        .collect();
    if section.is_none()
        || (protected.is_some() && guard_sec.is_none())
        || obstacles_opt.iter().any(Option::is_none)
    {
        let reason = if section.is_none() {
            "no stock section"
        } else if obstacles_opt.iter().any(Option::is_none) {
            "no fixture section"
        } else {
            "no target section"
        };
        let mut st = STATE.lock().unwrap();
        st.no_section += 1;
        *st.doubt.entry(reason.to_string()).or_insert(0) += 1;
        return None;
    }
    let obstacles: Vec<TopoDS_Shape> = obstacles_opt.into_iter().map(Option::unwrap).collect();
    match _replay(
        stream,
        section.unwrap(),
        guard_sec.as_ref(),
        tools,
        origin,
        axis,
        radial,
        &obstacles,
    ) {
        Ok(result) => {
            let mut st = STATE.lock().unwrap();
            st.meridian += 1;
            Some(result)
        }
        Err(exc) => {
            let reason: String = exc.0.chars().take(80).collect();
            let mut st = STATE.lock().unwrap();
            *st.doubt.entry(reason).or_insert(0) += 1;
            None
        }
    }
}

// py: lathe_cam/meridian_replay.py::_replay @ b1575ab9e67a
#[allow(clippy::too_many_arguments)]
pub fn _replay(
    stream: &MotionStream,
    mut current: TopoDS_Shape,
    guard: Option<&TopoDS_Shape>,
    tools: &IndexMap<String, ToolContract>,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
    obstacles: &[TopoDS_Shape],
) -> Result<SolidReplayResult, _Doubt> {
    // Mirror of turning_solid_replay.replay with 2D occupancies; a failure is a doubt.
    let mut position = stream.initial_position.clone();
    let mut history: Vec<JsonMap<String, Value>> = Vec::new();
    let mut cleared: BTreeSet<(
        Option<String>,
        ((PyFloat, PyFloat), (PyFloat, PyFloat)),
        String,
        Vec<(String, Option<PyFloat>)>,
    )> = BTreeSet::new();
    let mut current_box = _box(&current)?;
    let mut current_index: Option<Option<MeridianFaceIndex>> = None;
    let guard_box = match guard {
        Some(g) => Some(_box(g)?),
        None => None,
    };
    let guard_index = guard.and_then(MeridianFaceIndex::try_build);
    let mut obstacle_boxes: Vec<(&TopoDS_Shape, Bnd_Box, Option<MeridianFaceIndex>)> =
        Vec::with_capacity(obstacles.len());
    for obs in obstacles {
        obstacle_boxes.push((obs, _box(obs)?, MeridianFaceIndex::try_build(obs)));
    }
    if stream.current_identity()? != stream.content_sha256 {
        return Err(_Doubt("motion identity changed".to_string()));
    }
    for event in &stream.events {
        if event.kind == "dwell" {
            let tool_id = event
                .tool_id
                .as_deref()
                .ok_or_else(|| _Doubt("tool_id".to_string()))?;
            let tool = tools
                .get(tool_id)
                .ok_or_else(|| _Doubt(tool_id.to_string()))?;
            if tool.role.as_deref() == Some("form_knurl") {
                let seconds = event.parameters.get("seconds");
                if !known(seconds)
                    || !seconds.is_some_and(|s| finite(&s.value))
                    || seconds
                        .and_then(|s| s.value.as_f64())
                        .is_none_or(|v| v <= 0.0)
                {
                    return Err(_Doubt("positive knurl dwell required".to_string()));
                }
                let mut h = JsonMap::new();
                h.insert(
                    "event_id".to_string(),
                    Value::String(event.event_id.clone()),
                );
                h.insert("status".to_string(), Value::String("passed".to_string()));
                history.push(h);
                continue;
            }
        }
        let kind_ok = matches!(
            event.kind.as_str(),
            "rapid" | "linear" | "arc_cw" | "arc_ccw"
        );
        if !kind_ok || event.start != position || event.end.is_none() {
            return Err(_Doubt(
                "full-revolution linear turning motion required".to_string(),
            ));
        }
        let start_pt = event.start.as_ref().unwrap();
        let end_pt = event.end.as_ref().unwrap();
        let start_keys_ok = start_pt.linear_mm.len() == 2
            && start_pt.linear_mm.contains_key("Z")
            && start_pt.linear_mm.contains_key("R");
        let end_keys_ok = end_pt.linear_mm.len() == 2
            && end_pt.linear_mm.contains_key("Z")
            && end_pt.linear_mm.contains_key("R");
        if start_pt.frame_id != end_pt.frame_id
            || event.synchronization.is_some()
            || !start_pt.rotary_deg.is_empty()
            || !end_pt.rotary_deg.is_empty()
            || !start_keys_ok
            || !end_keys_ok
        {
            return Err(_Doubt(
                "full-revolution linear turning motion required".to_string(),
            ));
        }
        let (Some(az), Some(ar), Some(bz), Some(br)) = (
            start_pt.linear_mm["Z"],
            start_pt.linear_mm["R"],
            end_pt.linear_mm["Z"],
            end_pt.linear_mm["R"],
        ) else {
            return Err(_Doubt("nonfinite turning position".to_string()));
        };
        let a = (az, ar);
        let b = (bz, br);
        if ![a.0, a.1, b.0, b.1].iter().all(|&x| finite_f64(x)) {
            return Err(_Doubt("nonfinite turning position".to_string()));
        }
        let tool_id = event
            .tool_id
            .as_deref()
            .ok_or_else(|| _Doubt("tool_id".to_string()))?;
        let tool = tools
            .get(tool_id)
            .ok_or_else(|| _Doubt(tool_id.to_string()))?;
        let cutter = if circular_nose_radius(tool)?.is_some()
            || rounded_insert_geometry(tool)?.is_some()
        {
            positive_radius_section(&sweep_cutting_tool(tool, event)?, true)?
        } else if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            let reflect = matches!(tool.role.as_deref(), Some("bore" | "groove_internal"));
            positive_radius_section(&sweep_arc_polygon(&cutting_polygon(tool)?, event)?, reflect)?
        } else {
            sweep_polygon(&cutting_polygon(tool)?, a, b, Some(tool))?
        };
        let holder = tool.noncutting.parameters.get("holder_zr_mm");
        if !known(holder) {
            return Err(_Doubt("turning holder unknown".to_string()));
        }
        let holder_poly = parse_holder_polygon(&holder.unwrap().value)?;
        let housing = if matches!(event.kind.as_str(), "arc_cw" | "arc_ccw") {
            positive_radius_section(&sweep_arc_polygon(&holder_poly, event)?, true)?
        } else {
            holder_section(&holder_poly, a, b)?
        };
        if !_apart(&housing, &current, Some(&current_box))? {
            let cidx = current_index
                .get_or_insert_with(|| MeridianFaceIndex::try_build(&current))
                .as_ref();
            _empty_indexed(&housing, &current, Some(&current_box), cidx)?;
        }
        for (obstacle, obox, oidx) in &obstacle_boxes {
            _empty_indexed(&housing, obstacle, Some(obox), oidx.as_ref())?;
            _empty_indexed(&cutter, obstacle, Some(obox), oidx.as_ref())?;
        }
        if event.kind == "rapid" {
            if !_apart(&cutter, &current, Some(&current_box))? {
                let cidx = current_index
                    .get_or_insert_with(|| MeridianFaceIndex::try_build(&current))
                    .as_ref();
                _empty_indexed(&cutter, &current, Some(&current_box), cidx)?;
            }
        } else {
            if event.feed.mode != "per_revolution"
                || !event.feed.value.is_some_and(|v| finite_f64(v) && v > 0.0)
                || !event.spindle_rpm.is_some_and(|v| finite_f64(v) && v > 0.0)
            {
                return Err(_Doubt("turning cutting data unknown".to_string()));
            }
            if let Some(g) = guard {
                _empty_indexed(&cutter, g, guard_box.as_ref(), guard_index.as_ref())?;
            }
            let ka = (PyFloat(a.0), PyFloat(a.1));
            let kb = (PyFloat(b.0), PyFloat(b.1));
            let sorted_pair = if ka <= kb { (ka, kb) } else { (kb, ka) };
            let mut arc_items: Vec<(String, Option<PyFloat>)> = event
                .arc_center_offset_mm
                .iter()
                .map(|(k, v)| (k.clone(), v.map(PyFloat)))
                .collect();
            arc_items.sort();
            let signature = (
                event.tool_id.clone(),
                sorted_pair,
                event.kind.clone(),
                arc_items,
            );
            if !cleared.contains(&signature) && tool.role.as_deref() != Some("form_knurl") {
                // A cutter apart from the stock removes nothing: skip the Boolean.
                let cutter_box = _box(&cutter)?;
                if !current_box.IsOut(&cutter_box) {
                    let cidx = current_index
                        .get_or_insert_with(|| MeridianFaceIndex::try_build(&current))
                        .as_ref();
                    if !cidx.is_some_and(|idx| idx.strictly_disjoint(&cutter_box)) {
                        current = _boolean("cut", &current, &cutter)?;
                        current_box = _box(&current)?;
                        current_index = None;
                    }
                }
                cleared.insert(signature);
            }
        }
        let mut h = JsonMap::new();
        h.insert(
            "event_id".to_string(),
            Value::String(event.event_id.clone()),
        );
        h.insert("status".to_string(), Value::String("passed".to_string()));
        history.push(h);
        position = event.end.clone();
    }
    current = _unify(&current)?;
    let shape = revolve_section(&current, origin, axis, radial)?;
    if !BRepCheck_Analyzer::new(&shape)
        .map_err(|e| _Doubt(e.to_string()))?
        .IsValid()
    {
        return Err(_Doubt("revolved stock invalid".to_string()));
    }
    register(&shape, &current, origin, axis, "stock")?;
    let mut report = JsonMap::new();
    report.insert("ok".to_string(), Value::Bool(true));
    report.insert("status".to_string(), Value::String("passed".to_string()));
    report.insert(
        "events".to_string(),
        Value::Array(history.into_iter().map(Value::Object).collect()),
    );
    report.insert("issues".to_string(), Value::Array(Vec::new()));
    report.insert("scope".to_string(), Value::String(SCOPE.to_string()));
    report.insert("physical_machine_ready".to_string(), Value::Bool(false));
    report.insert(
        "method".to_string(),
        Value::String("meridian_section".to_string()),
    );
    Ok(SolidReplayResult { report, shape })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::teaching_replay::face;
    use crate::turning_arcs::circle_face;

    #[test]
    fn planar_section_boolean_fuses_overlapping_circle_and_rect_with_signed_r() {
        let rect = rectangle(-4.0, 4.0, -2.0, 2.0).expect("rect face");
        let disk = circle_face((4.0, 0.0), 2.0).expect("circle face");
        let fused = planar_section_boolean("fuse", &rect, &disk)
            .expect("exact 2D planar line/arc fuse should succeed");
        let mut props = GProp_GProps::new();
        brepgprop::SurfaceProperties(&fused, &mut props).expect("surface area");
        // Rectangle area 8*4 = 32 plus half-disk area 0.5*pi*4 = 2*pi
        let expected = 32.0 + 2.0 * PI;
        assert!(
            (props.Mass().abs() - expected).abs() < 1e-3,
            "fused area {} differed from expected {}",
            props.Mass().abs(),
            expected
        );
    }

    #[test]
    fn planar_section_boolean_rejects_3d_solids() {
        let sec = rectangle(0.0, 10.0, 0.0, 5.0).expect("rect");
        let solid = revolve_section(&sec, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))
            .expect("revolve");
        assert!(planar_section_boolean("fuse", &solid, &solid).is_none());
    }

    #[test]
    fn compare_verified_revolutions_accepts_matching_target_and_rejects_residual() {
        let origin = (0.0, 0.0, 0.0);
        let axis = (0.0, 0.0, 1.0);
        let radial = (1.0, 0.0, 0.0);
        // Hollow cone cross-section with knife-edge at (z=10, r=5), matching alibre/cone.stp
        let cone_sec = face(&[(0.0, 5.0), (0.0, 15.0), (10.0, 5.0)]).expect("cone sec");
        let cone_target = revolve_section(&cone_sec, origin, axis, radial).expect("revolve target");
        let cone_stock = revolve_section(&cone_sec, origin, axis, radial).expect("revolve stock");
        register(&cone_target, &cone_sec, origin, axis, "target").expect("reg target");
        register(&cone_stock, &cone_sec, origin, axis, "stock").expect("reg stock");

        let ok_res = compare_verified_revolutions(&cone_target, &cone_stock)
            .expect("verified revolution fallback should resolve");
        assert_eq!(ok_res.status, "ok", "matching cone should pass: {ok_res:?}");

        // Slightly oversized stock must be rejected as incomplete (never falsely pass)
        let bad_sec = face(&[(0.0, 5.0), (0.0, 16.0), (10.0, 5.0)]).expect("bad cone sec");
        let bad_stock = revolve_section(&bad_sec, origin, axis, radial).expect("revolve bad");
        register(&bad_stock, &bad_sec, origin, axis, "stock").expect("reg bad");
        let bad_res = compare_verified_revolutions(&cone_target, &bad_stock)
            .expect("verified revolution fallback should resolve mismatch");
        assert_eq!(
            bad_res.status, "incomplete",
            "mismatched cone must fail: {bad_res:?}"
        );
    }
}
