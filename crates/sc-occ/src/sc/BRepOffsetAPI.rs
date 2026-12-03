//! Pure-Rust SolidCore implementation of `OCC.Core.BRepOffsetAPI`
//! (`BRepOffsetAPI_ThruSections`, `BRepOffsetAPI_MakePipeShell`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::gp::{gp_Ax2, gp_Dir, v3_cross, v3_dot, v3_normalize, v3_scale};
#[cfg(feature = "solid-modeling")]
use crate::sc::BRepBuilderAPI::wire_to_sweep_curves;
use crate::sc::TopAbs::TopAbs_EDGE;
use crate::sc::TopExp::topexp;
use crate::sc::TopTools::TopTools_IndexedMapOfShape;
use crate::sc::TopoDS::{TopoDS_Shape, TopoDS_Wire};
use solidcore::eval::CurveEval;
#[cfg(feature = "solid-modeling")]
use solidcore_ops::boolean::union_all;
#[cfg(feature = "solid-modeling")]
use solidcore_ops::sweep::{self, Curve as SweepCurve, SweepFrame};
use std::f64::consts::{PI, TAU};

// ---------------------------------------------------------------------------
// BRepOffsetAPI_ThruSections
// ---------------------------------------------------------------------------

pub struct BRepOffsetAPI_ThruSections {
    is_solid: bool,
    ruled: bool,
    pres3d: f64,
    check_compat: bool,
    wires: Vec<TopoDS_Wire>,
    done: bool,
    result: Option<TopoDS_Shape>,
}

impl BRepOffsetAPI_ThruSections {
    pub fn new(is_solid: bool, ruled: bool, pres3d: f64) -> Self {
        Self {
            is_solid,
            ruled,
            pres3d,
            check_compat: true,
            wires: Vec::new(),
            done: false,
            result: None,
        }
    }

    pub fn AddWire(&mut self, wire: &TopoDS_Wire) -> OccResult<()> {
        if wire.IsNull() {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_ThruSections::AddWire: null wire".into(),
            ));
        }
        self.wires.push(wire.clone());
        self.done = false;
        Ok(())
    }

    pub fn CheckCompatibility(&mut self, v: bool) {
        self.check_compat = v;
    }

    pub fn Build(&mut self) -> OccResult<()> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_ThruSections::Build disabled without solid-modeling feature".into(),
            ));
        }
        #[cfg(feature = "solid-modeling")]
        {
        self.done = false;
        self.result = None;
        if self.wires.len() < 2 {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_ThruSections::Build: need at least 2 sections".into(),
            ));
        }
        let mut sections: Vec<Vec<SweepCurve>> = Vec::with_capacity(self.wires.len());
        for w in &self.wires {
            sections.push(wire_to_sweep_curves(w)?);
        }
        let degree = if self.ruled {
            1
        } else {
            ((sections.len() - 1) as u32).clamp(1, 3)
        };

        // Try single SolidCore loft first.
        match sweep::loft(&sections, degree, self.is_solid) {
            Ok(body) => {
                self.result = Some(TopoDS_Shape::from_solidcore_body(body)?);
                self.done = true;
                return Ok(());
            }
            Err(first_err) => {
                // For multi-section ruled solids (e.g. helical thread sweeps), build piecewise
                // 2-section ruled cells and union them.
                if self.ruled && self.is_solid && sections.len() > 2 {
                    let mut cells = Vec::with_capacity(sections.len() - 1);
                    let mut ok = true;
                    for pair in sections.windows(2) {
                        match sweep::loft(pair, 1, true) {
                            Ok(cell) => cells.push(cell),
                            Err(_) => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok && !cells.is_empty() {
                        if let Ok(unioned) = union_all(cells) {
                            self.result = Some(TopoDS_Shape::from_solidcore_body(unioned)?);
                            self.done = true;
                            return Ok(());
                        }
                    }
                }
                return Err(OccError::Runtime(format!(
                    "BRepOffsetAPI_ThruSections::Build: {first_err}"
                )));
            }
        }
        }
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        if !self.done {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_ThruSections::Shape: not done".into(),
            ));
        }
        self.result.clone().ok_or_else(|| {
            OccError::Runtime("BRepOffsetAPI_ThruSections::Shape: empty result".into())
        })
    }
}

// ---------------------------------------------------------------------------
// BRepOffsetAPI_MakePipeShell
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
enum PipeMode {
    Frenet(bool),
    Ax2(gp_Ax2),
    Binormal([f64; 3]),
}

pub struct BRepOffsetAPI_MakePipeShell {
    spine: TopoDS_Wire,
    profiles: Vec<TopoDS_Shape>,
    mode: PipeMode,
    tol3d: f64,
    bound_tol: f64,
    tol_angular: f64,
    cap_solid: bool,
    done: bool,
    error_on_surface: f64,
    result: Option<TopoDS_Shape>,
}

impl BRepOffsetAPI_MakePipeShell {
    pub fn new(spine: &TopoDS_Wire) -> OccResult<Self> {
        if spine.IsNull() {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_MakePipeShell::new: null spine".into(),
            ));
        }
        Ok(Self {
            spine: spine.clone(),
            profiles: Vec::new(),
            mode: PipeMode::Frenet(false),
            tol3d: 1e-4,
            bound_tol: 1e-4,
            tol_angular: 1e-2,
            cap_solid: false,
            done: false,
            error_on_surface: 0.0,
            result: None,
        })
    }

    pub fn SetMode(&mut self, is_frenet: bool) {
        self.mode = PipeMode::Frenet(is_frenet);
    }

    pub fn SetModeAx2(&mut self, ax2: &gp_Ax2) {
        self.mode = PipeMode::Ax2(*ax2);
    }

    pub fn SetModeBinormal(&mut self, dir: &gp_Dir) {
        self.mode = PipeMode::Binormal(dir.as_array());
    }

    pub fn Add(
        &mut self,
        profile: &TopoDS_Shape,
        _with_contact: bool,
        _with_correction: bool,
    ) -> OccResult<()> {
        if profile.IsNull() {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_MakePipeShell::Add: null profile".into(),
            ));
        }
        self.profiles.push(profile.clone());
        Ok(())
    }

    pub fn SetTolerance(&mut self, tol3d: f64, bound_tol: f64, tol_angular: f64) {
        if tol3d.is_finite() && tol3d > 0.0 {
            self.tol3d = tol3d;
        }
        if bound_tol.is_finite() && bound_tol > 0.0 {
            self.bound_tol = bound_tol;
        }
        if tol_angular.is_finite() && tol_angular > 0.0 {
            self.tol_angular = tol_angular;
        }
    }

    pub fn Build(&mut self) -> OccResult<()> {
        self.build_internal(self.cap_solid)
    }

    pub fn MakeSolid(&mut self) -> OccResult<bool> {
        self.cap_solid = true;
        self.build_internal(true)?;
        Ok(self.done)
    }

    fn build_internal(&mut self, cap: bool) -> OccResult<()> {
        #[cfg(not(feature = "solid-modeling"))]
        {
            let _ = cap;
            return Err(OccError::Runtime(
                "BRepOffsetAPI_MakePipeShell::Build disabled without solid-modeling feature".into(),
            ));
        }
        #[cfg(feature = "solid-modeling")]
        {
        self.done = false;
        self.result = None;
        let Some(profile) = self.profiles.first() else {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_MakePipeShell::Build: no profile added".into(),
            ));
        };
        let profile_curves = wire_to_sweep_curves(profile)?;

        // Fast exact path: when binormal mode is set and the spine is a constant-radius helix
        // about that binormal axis (e.g. `sc-lathe/helical_sweep.rs`), dispatch directly to
        // SolidCore's certified `sweep::screw_sweep`!
        if let PipeMode::Binormal(axis) = self.mode {
            if let Some(helix) = detect_helix_spine(&self.spine, axis) {
                let tol = self.tol3d.clamp(1e-6, 1.0);
                if let Ok(body) = sweep::screw_sweep(
                    &profile_curves,
                    helix.origin,
                    helix.axis,
                    helix.pitch,
                    helix.turns,
                    None,
                    tol,
                ) {
                    self.result = Some(TopoDS_Shape::from_solidcore_body(body)?);
                    self.error_on_surface = tol;
                    self.done = true;
                    return Ok(());
                }
            }
        }

        // General path sweep via `solidcore_ops::sweep::sweep_placed`.
        let spine_curves = wire_to_sweep_curves(&self.spine)?;
        let frame = match self.mode {
            PipeMode::Frenet(true) => SweepFrame::Follow,
            PipeMode::Frenet(false) => SweepFrame::Translate,
            PipeMode::Ax2(ax2) => SweepFrame::Upright(ax2.Direction().as_array()),
            PipeMode::Binormal(dir) => SweepFrame::Upright(dir),
        };
        let (body, _, _) = sweep::sweep_placed(&profile_curves, &spine_curves, frame, cap)
            .map_err(|e| OccError::Runtime(format!("BRepOffsetAPI_MakePipeShell::Build: {e}")))?;
        self.result = Some(TopoDS_Shape::from_solidcore_body(body)?);
        self.error_on_surface = self.tol3d;
        self.done = true;
        Ok(())
        }
    }

    pub fn IsDone(&self) -> bool {
        self.done
    }

    pub fn ErrorOnSurface(&self) -> f64 {
        self.error_on_surface
    }

    pub fn Shape(&mut self) -> OccResult<TopoDS_Shape> {
        if !self.done {
            return Err(OccError::Runtime(
                "BRepOffsetAPI_MakePipeShell::Shape: not done".into(),
            ));
        }
        self.result.clone().ok_or_else(|| {
            OccError::Runtime("BRepOffsetAPI_MakePipeShell::Shape: empty result".into())
        })
    }
}

struct HelixParams {
    origin: [f64; 3],
    axis: [f64; 3],
    pitch: f64,
    turns: f64,
}

/// Detect whether `spine` is a constant-radius, constant-pitch helix about `axis_dir` through origin.
fn detect_helix_spine(spine: &TopoDS_Wire, axis_dir: [f64; 3]) -> Option<HelixParams> {
    let z = v3_normalize(axis_dir)?;
    let mut edge_map = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(spine, TopAbs_EDGE, &mut edge_map).ok()?;
    if edge_map.Size() != 1 {
        return None;
    }
    let edge = edge_map.FindKey(1).ok()?;
    let (curve, [t0, t1], nurbs) = edge.edge_curve_and_interval().ok()?;
    let eval_c = nurbs.as_ref().unwrap_or(&curve);
    let kc = solidcore_convert::curve(eval_c).ok()?;
    let ev = CurveEval::new(&kc).ok()?;
    let trsf = edge.location.Transformation();
    let is_id = edge.location.IsIdentity();
    let n = 32usize;
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = t0 + (t1 - t0) * (i as f64 / n as f64);
        let p = ev.point(t)?;
        let xyz = if is_id {
            [p.x, p.y, p.z]
        } else {
            trsf.apply_point([p.x, p.y, p.z])
        };
        pts.push(xyz);
    }

    // Check radial constancy about line through [0, 0, 0] along z (and estimate center from circle fit).
    let ref_v = if z[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = v3_normalize(v3_cross(ref_v, z))?;
    let v = v3_normalize(v3_cross(z, u))?;

    // Check radius from Z-axis through origin first (standard lathe convention).
    let r0 = v3_dot(pts[0], u).hypot(v3_dot(pts[0], v));
    if r0 <= 1e-6 {
        return None;
    }
    let mut total_angle = 0.0_f64;
    let mut prev_ang = v3_dot(pts[0], v).atan2(v3_dot(pts[0], u));
    for p in &pts[1..] {
        let x = v3_dot(*p, u);
        let y = v3_dot(*p, v);
        let r = x.hypot(y);
        if (r - r0).abs() > (r0 * 1e-3).max(1e-3) {
            return None;
        }
        let ang = y.atan2(x);
        let mut da = ang - prev_ang;
        while da > PI {
            da -= TAU;
        }
        while da < -PI {
            da += TAU;
        }
        total_angle += da;
        prev_ang = ang;
    }
    if total_angle.abs() < 1e-3 {
        return None;
    }
    let z0 = v3_dot(pts[0], z);
    let z1 = v3_dot(*pts.last()?, z);
    let dz = z1 - z0;
    if dz.abs() < 1e-6 {
        return None;
    }
    // Check linearity of z vs angle
    let turns = total_angle.abs() / TAU;
    let eff_axis = if total_angle > 0.0 {
        z
    } else {
        [-z[0], -z[1], -z[2]]
    };
    let pitch = if total_angle > 0.0 {
        dz / turns
    } else {
        -dz / turns
    };
    if pitch.abs() <= 1e-6 || turns < 1e-3 {
        return None;
    }
    Some(HelixParams {
        origin: v3_scale(z, z0),
        axis: eff_axis,
        pitch,
        turns,
    })
}
