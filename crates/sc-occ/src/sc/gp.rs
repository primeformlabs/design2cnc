//! Pure-Rust `OCC.Core.gp` geometric primitives (`gp_Pnt`, `gp_Dir`, `gp_Vec`, `gp_Ax1/2/3`,
//! `gp_Pln`, `gp_Lin`, `gp_Circ`, `gp_Trsf`, `gp_Pnt2d`, `gp_Dir2d`,
//! `gp_Cylinder/Cone/Sphere/Torus/Elips`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};

const DIR_EPS: f64 = 1e-15;

#[inline]
pub(crate) fn v3_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub(crate) fn v3_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub(crate) fn v3_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub(crate) fn v3_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub(crate) fn v3_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub(crate) fn v3_norm(a: [f64; 3]) -> f64 {
    v3_dot(a, a).sqrt()
}

#[inline]
pub(crate) fn v3_normalize(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = v3_norm(a);
    if n.is_finite() && n > DIR_EPS {
        Some([a[0] / n, a[1] / n, a[2] / n])
    } else {
        None
    }
}

fn default_x_for_normal(n: [f64; 3]) -> [f64; 3] {
    let (ax, ay, az) = (n[0].abs(), n[1].abs(), n[2].abs());
    let ref_v = if ax <= ay && ax <= az {
        [1.0, 0.0, 0.0]
    } else if ay <= az {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    v3_normalize(v3_cross(n, ref_v)).unwrap_or([1.0, 0.0, 0.0])
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Pnt {
    pub(crate) xyz: [f64; 3],
}

impl Default for gp_Pnt {
    fn default() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
}

impl gp_Pnt {
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { xyz: [x, y, z] }
    }
    pub(crate) fn from_array(xyz: [f64; 3]) -> Self {
        Self { xyz }
    }
    pub(crate) fn as_array(&self) -> [f64; 3] {
        self.xyz
    }
    pub fn X(&self) -> f64 {
        self.xyz[0]
    }
    pub fn Y(&self) -> f64 {
        self.xyz[1]
    }
    pub fn Z(&self) -> f64 {
        self.xyz[2]
    }
    pub fn Distance(&self, other: &gp_Pnt) -> f64 {
        v3_norm(v3_sub(self.xyz, other.xyz))
    }
    pub fn Transformed(&self, t: &gp_Trsf) -> gp_Pnt {
        gp_Pnt::from_array(t.apply_point(self.xyz))
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Pnt2d {
    pub(crate) xy: [f64; 2],
}

impl Default for gp_Pnt2d {
    fn default() -> Self {
        Self::new(0.0, 0.0)
    }
}

impl gp_Pnt2d {
    pub fn new(x: f64, y: f64) -> Self {
        Self { xy: [x, y] }
    }
    pub(crate) fn from_array(xy: [f64; 2]) -> Self {
        Self { xy }
    }
    pub(crate) fn as_array(&self) -> [f64; 2] {
        self.xy
    }
    pub fn X(&self) -> f64 {
        self.xy[0]
    }
    pub fn Y(&self) -> f64 {
        self.xy[1]
    }
    pub fn Distance(&self, other: &gp_Pnt2d) -> f64 {
        (self.xy[0] - other.xy[0]).hypot(self.xy[1] - other.xy[1])
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Dir {
    pub(crate) xyz: [f64; 3],
}

impl gp_Dir {
    pub fn new(x: f64, y: f64, z: f64) -> OccResult<Self> {
        let n = (x * x + y * y + z * z).sqrt();
        if !n.is_finite() || n <= DIR_EPS {
            return Err(OccError::Runtime("gp_Dir: null direction vector".into()));
        }
        Ok(Self {
            xyz: [x / n, y / n, z / n],
        })
    }
    pub(crate) fn from_unit(xyz: [f64; 3]) -> Self {
        Self { xyz }
    }
    pub(crate) fn from_array(xyz: [f64; 3]) -> OccResult<Self> {
        Self::new(xyz[0], xyz[1], xyz[2])
    }
    pub(crate) fn as_array(&self) -> [f64; 3] {
        self.xyz
    }
    pub fn X(&self) -> f64 {
        self.xyz[0]
    }
    pub fn Y(&self) -> f64 {
        self.xyz[1]
    }
    pub fn Z(&self) -> f64 {
        self.xyz[2]
    }
    pub fn Dot(&self, other: &gp_Dir) -> f64 {
        v3_dot(self.xyz, other.xyz)
    }
    pub fn Reversed(&self) -> gp_Dir {
        Self {
            xyz: [-self.xyz[0], -self.xyz[1], -self.xyz[2]],
        }
    }
    pub fn Transformed(&self, t: &gp_Trsf) -> gp_Dir {
        let d = t.apply_vec(self.xyz);
        v3_normalize(d).map(Self::from_unit).unwrap_or(*self)
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Dir2d {
    pub(crate) xy: [f64; 2],
}

impl gp_Dir2d {
    pub fn new(x: f64, y: f64) -> OccResult<Self> {
        let n = x.hypot(y);
        if !n.is_finite() || n <= DIR_EPS {
            return Err(OccError::Runtime("gp_Dir2d: null 2D direction".into()));
        }
        Ok(Self {
            xy: [x / n, y / n],
        })
    }
    pub(crate) fn from_unit(xy: [f64; 2]) -> Self {
        Self { xy }
    }
    pub(crate) fn as_array(&self) -> [f64; 2] {
        self.xy
    }
    pub fn X(&self) -> f64 {
        self.xy[0]
    }
    pub fn Y(&self) -> f64 {
        self.xy[1]
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Vec {
    pub(crate) xyz: [f64; 3],
}

impl Default for gp_Vec {
    fn default() -> Self {
        Self::new(0.0, 0.0, 0.0)
    }
}

impl gp_Vec {
    pub fn new(x: f64, y: f64, z: f64) -> Self {
        Self { xyz: [x, y, z] }
    }
    pub(crate) fn from_array(xyz: [f64; 3]) -> Self {
        Self { xyz }
    }
    pub(crate) fn as_array(&self) -> [f64; 3] {
        self.xyz
    }
    pub fn from_pnts(p1: &gp_Pnt, p2: &gp_Pnt) -> Self {
        Self {
            xyz: v3_sub(p2.xyz, p1.xyz),
        }
    }
    pub fn X(&self) -> f64 {
        self.xyz[0]
    }
    pub fn Y(&self) -> f64 {
        self.xyz[1]
    }
    pub fn Z(&self) -> f64 {
        self.xyz[2]
    }
    pub fn Magnitude(&self) -> f64 {
        v3_norm(self.xyz)
    }
    pub fn Normalize(&mut self) -> OccResult<()> {
        let n = self.Magnitude();
        if !n.is_finite() || n <= DIR_EPS {
            return Err(OccError::Runtime("gp_Vec::Normalize: null vector".into()));
        }
        self.xyz = [self.xyz[0] / n, self.xyz[1] / n, self.xyz[2] / n];
        Ok(())
    }
    pub fn Subtracted(&self, other: &gp_Vec) -> gp_Vec {
        Self {
            xyz: v3_sub(self.xyz, other.xyz),
        }
    }
    pub fn Crossed(&self, other: &gp_Vec) -> gp_Vec {
        Self {
            xyz: v3_cross(self.xyz, other.xyz),
        }
    }
    pub fn Dot(&self, other: &gp_Vec) -> f64 {
        v3_dot(self.xyz, other.xyz)
    }
    pub fn Transformed(&self, t: &gp_Trsf) -> gp_Vec {
        Self {
            xyz: t.apply_vec(self.xyz),
        }
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Ax1 {
    pub(crate) loc: gp_Pnt,
    pub(crate) dir: gp_Dir,
}

impl gp_Ax1 {
    pub fn new(p: &gp_Pnt, d: &gp_Dir) -> Self {
        Self { loc: *p, dir: *d }
    }
    pub fn Location(&self) -> gp_Pnt {
        self.loc
    }
    pub fn Direction(&self) -> gp_Dir {
        self.dir
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Ax2 {
    pub(crate) loc: gp_Pnt,
    pub(crate) dir: gp_Dir,
    pub(crate) xdir: gp_Dir,
    pub(crate) ydir: gp_Dir,
}

impl gp_Ax2 {
    pub fn new(p: &gp_Pnt, n: &gp_Dir) -> OccResult<Self> {
        let x = default_x_for_normal(n.xyz);
        let y = v3_normalize(v3_cross(n.xyz, x))
            .ok_or_else(|| OccError::Runtime("gp_Ax2::new: degenerate normal".into()))?;
        Ok(Self {
            loc: *p,
            dir: *n,
            xdir: gp_Dir::from_unit(x),
            ydir: gp_Dir::from_unit(y),
        })
    }
    pub fn new_with_vx(p: &gp_Pnt, n: &gp_Dir, vx: &gp_Dir) -> OccResult<Self> {
        let proj = v3_sub(vx.xyz, v3_scale(n.xyz, v3_dot(vx.xyz, n.xyz)));
        let x = v3_normalize(proj).ok_or_else(|| {
            OccError::Runtime("gp_Ax2::new_with_vx: vx parallel to normal".into())
        })?;
        let y = v3_normalize(v3_cross(n.xyz, x))
            .ok_or_else(|| OccError::Runtime("gp_Ax2::new_with_vx: degenerate basis".into()))?;
        Ok(Self {
            loc: *p,
            dir: *n,
            xdir: gp_Dir::from_unit(x),
            ydir: gp_Dir::from_unit(y),
        })
    }
    pub(crate) fn from_frame(frame: &solidcore_record::brep::Frame) -> Self {
        let x = v3_normalize(frame.x_axis).unwrap_or([1.0, 0.0, 0.0]);
        let y_raw = v3_sub(frame.y_axis, v3_scale(x, v3_dot(frame.y_axis, x)));
        let y = v3_normalize(y_raw).unwrap_or_else(|| default_x_for_normal(x));
        let z = v3_normalize(v3_cross(x, y)).unwrap_or([0.0, 0.0, 1.0]);
        Self {
            loc: gp_Pnt::from_array(frame.origin),
            dir: gp_Dir::from_unit(z),
            xdir: gp_Dir::from_unit(x),
            ydir: gp_Dir::from_unit(y),
        }
    }
    pub(crate) fn to_frame(&self) -> solidcore_record::brep::Frame {
        solidcore_record::brep::Frame {
            origin: self.loc.xyz,
            x_axis: self.xdir.xyz,
            y_axis: self.ydir.xyz,
        }
    }
    pub fn Location(&self) -> gp_Pnt {
        self.loc
    }
    pub fn Direction(&self) -> gp_Dir {
        self.dir
    }
    pub fn XDirection(&self) -> gp_Dir {
        self.xdir
    }
    pub fn YDirection(&self) -> gp_Dir {
        self.ydir
    }
    pub fn Axis(&self) -> gp_Ax1 {
        gp_Ax1::new(&self.loc, &self.dir)
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Ax3 {
    pub(crate) loc: gp_Pnt,
    pub(crate) dir: gp_Dir,
    pub(crate) xdir: gp_Dir,
    pub(crate) ydir: gp_Dir,
    pub(crate) direct: bool,
}

impl gp_Ax3 {
    pub fn new(p: &gp_Pnt, n: &gp_Dir, vx: &gp_Dir) -> OccResult<Self> {
        let ax2 = gp_Ax2::new_with_vx(p, n, vx)?;
        Ok(Self::from_ax2(&ax2))
    }
    pub fn new_pn(p: &gp_Pnt, n: &gp_Dir) -> OccResult<Self> {
        let ax2 = gp_Ax2::new(p, n)?;
        Ok(Self::from_ax2(&ax2))
    }
    pub fn from_ax2(ax2: &gp_Ax2) -> Self {
        Self {
            loc: ax2.loc,
            dir: ax2.dir,
            xdir: ax2.xdir,
            ydir: ax2.ydir,
            direct: true,
        }
    }
    pub(crate) fn from_axes(loc: [f64; 3], x: [f64; 3], y: [f64; 3], z: [f64; 3]) -> Self {
        let ux = v3_normalize(x).unwrap_or([1.0, 0.0, 0.0]);
        let uy = v3_normalize(y).unwrap_or([0.0, 1.0, 0.0]);
        let uz = v3_normalize(z).unwrap_or([0.0, 0.0, 1.0]);
        let direct = v3_dot(v3_cross(ux, uy), uz) >= 0.0;
        Self {
            loc: gp_Pnt::from_array(loc),
            dir: gp_Dir::from_unit(uz),
            xdir: gp_Dir::from_unit(ux),
            ydir: gp_Dir::from_unit(uy),
            direct,
        }
    }
    pub(crate) fn from_frame(frame: &solidcore_record::brep::Frame) -> Self {
        Self::from_ax2(&gp_Ax2::from_frame(frame))
    }
    pub(crate) fn to_frame(&self) -> solidcore_record::brep::Frame {
        solidcore_record::brep::Frame {
            origin: self.loc.xyz,
            x_axis: self.xdir.xyz,
            y_axis: self.ydir.xyz,
        }
    }
    pub(crate) fn transformed(&self, t: &gp_Trsf) -> Self {
        let loc = t.apply_point(self.loc.xyz);
        let x = v3_normalize(t.apply_vec(self.xdir.xyz)).unwrap_or(self.xdir.xyz);
        let y = v3_normalize(t.apply_vec(self.ydir.xyz)).unwrap_or(self.ydir.xyz);
        let z = v3_normalize(t.apply_vec(self.dir.xyz)).unwrap_or(self.dir.xyz);
        Self::from_axes(loc, x, y, z)
    }
    pub fn Location(&self) -> gp_Pnt {
        self.loc
    }
    pub fn Direction(&self) -> gp_Dir {
        self.dir
    }
    pub fn XDirection(&self) -> gp_Dir {
        self.xdir
    }
    pub fn YDirection(&self) -> gp_Dir {
        self.ydir
    }
    pub fn Axis(&self) -> gp_Ax1 {
        gp_Ax1::new(&self.loc, &self.dir)
    }
    pub fn Direct(&self) -> bool {
        self.direct
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Pln {
    pub(crate) pos: gp_Ax3,
}

impl gp_Pln {
    pub fn new(p: &gp_Pnt, d: &gp_Dir) -> Self {
        let pos = gp_Ax3::new_pn(p, d).unwrap_or_else(|_| {
            gp_Ax3::from_axes(p.xyz, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
        });
        Self { pos }
    }
    pub fn from_ax3(ax3: &gp_Ax3) -> Self {
        Self { pos: *ax3 }
    }
    pub fn Axis(&self) -> gp_Ax1 {
        self.pos.Axis()
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Direction(&self) -> gp_Dir {
        self.pos.Direction()
    }
    pub fn Position(&self) -> gp_Ax3 {
        self.pos
    }
    pub fn Distance(&self, pnt: &gp_Pnt) -> f64 {
        v3_dot(v3_sub(pnt.xyz, self.pos.loc.xyz), self.pos.dir.xyz).abs()
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Lin {
    pub(crate) loc: gp_Pnt,
    pub(crate) dir: gp_Dir,
}

impl gp_Lin {
    pub fn new(p: &gp_Pnt, d: &gp_Dir) -> Self {
        Self { loc: *p, dir: *d }
    }
    pub fn Location(&self) -> gp_Pnt {
        self.loc
    }
    pub fn Direction(&self) -> gp_Dir {
        self.dir
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Circ {
    pub(crate) pos: gp_Ax2,
    pub(crate) radius: f64,
}

impl gp_Circ {
    pub fn new(ax2: &gp_Ax2, r: f64) -> OccResult<Self> {
        if !r.is_finite() || r < 0.0 {
            return Err(OccError::Runtime(format!("gp_Circ: invalid radius {r}")));
        }
        Ok(Self {
            pos: *ax2,
            radius: r,
        })
    }
    pub fn Radius(&self) -> f64 {
        self.radius
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Axis(&self) -> gp_Ax1 {
        self.pos.Axis()
    }
    pub fn Position(&self) -> gp_Ax2 {
        self.pos
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Cylinder {
    pub(crate) pos: gp_Ax3,
    pub(crate) radius: f64,
}

impl gp_Cylinder {
    pub fn new(pos: &gp_Ax3, radius: f64) -> OccResult<Self> {
        if !radius.is_finite() || radius < 0.0 {
            return Err(OccError::Runtime(format!(
                "gp_Cylinder: invalid radius {radius}"
            )));
        }
        Ok(Self { pos: *pos, radius })
    }
    pub fn Radius(&self) -> f64 {
        self.radius
    }
    pub fn Axis(&self) -> gp_Ax1 {
        self.pos.Axis()
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Position(&self) -> gp_Ax3 {
        self.pos
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Cone {
    pub(crate) pos: gp_Ax3,
    pub(crate) semi_angle: f64,
    pub(crate) ref_radius: f64,
}

impl gp_Cone {
    pub fn new(pos: &gp_Ax3, semi_angle: f64, ref_radius: f64) -> OccResult<Self> {
        if !semi_angle.is_finite() || !ref_radius.is_finite() || ref_radius < 0.0 {
            return Err(OccError::Runtime("gp_Cone: invalid parameters".into()));
        }
        Ok(Self {
            pos: *pos,
            semi_angle,
            ref_radius,
        })
    }
    pub fn SemiAngle(&self) -> f64 {
        self.semi_angle
    }
    pub fn RefRadius(&self) -> f64 {
        self.ref_radius
    }
    pub fn Axis(&self) -> gp_Ax1 {
        self.pos.Axis()
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Apex(&self) -> gp_Pnt {
        let t = self.semi_angle.tan();
        if t.abs() < 1e-15 {
            return self.pos.loc;
        }
        let d = -self.ref_radius / t;
        gp_Pnt::from_array(v3_add(self.pos.loc.xyz, v3_scale(self.pos.dir.xyz, d)))
    }
    pub fn Position(&self) -> gp_Ax3 {
        self.pos
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Sphere {
    pub(crate) pos: gp_Ax3,
    pub(crate) radius: f64,
}

impl gp_Sphere {
    pub fn new(pos: &gp_Ax3, radius: f64) -> OccResult<Self> {
        if !radius.is_finite() || radius < 0.0 {
            return Err(OccError::Runtime(format!(
                "gp_Sphere: invalid radius {radius}"
            )));
        }
        Ok(Self { pos: *pos, radius })
    }
    pub fn Radius(&self) -> f64 {
        self.radius
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Position(&self) -> gp_Ax3 {
        self.pos
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Torus {
    pub(crate) pos: gp_Ax3,
    pub(crate) major_radius: f64,
    pub(crate) minor_radius: f64,
}

impl gp_Torus {
    pub fn new(pos: &gp_Ax3, major_radius: f64, minor_radius: f64) -> OccResult<Self> {
        if !major_radius.is_finite() || !minor_radius.is_finite() || minor_radius < 0.0 {
            return Err(OccError::Runtime("gp_Torus: invalid radii".into()));
        }
        Ok(Self {
            pos: *pos,
            major_radius,
            minor_radius,
        })
    }
    pub fn MajorRadius(&self) -> f64 {
        self.major_radius
    }
    pub fn MinorRadius(&self) -> f64 {
        self.minor_radius
    }
    pub fn Axis(&self) -> gp_Ax1 {
        self.pos.Axis()
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Position(&self) -> gp_Ax3 {
        self.pos
    }
}

#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Elips {
    pub(crate) pos: gp_Ax2,
    pub(crate) major_radius: f64,
    pub(crate) minor_radius: f64,
}

impl gp_Elips {
    pub fn new(pos: &gp_Ax2, major_radius: f64, minor_radius: f64) -> OccResult<Self> {
        if !major_radius.is_finite()
            || !minor_radius.is_finite()
            || minor_radius < 0.0
            || major_radius < minor_radius
        {
            return Err(OccError::Runtime("gp_Elips: invalid radii".into()));
        }
        Ok(Self {
            pos: *pos,
            major_radius,
            minor_radius,
        })
    }
    pub fn MajorRadius(&self) -> f64 {
        self.major_radius
    }
    pub fn MinorRadius(&self) -> f64 {
        self.minor_radius
    }
    pub fn Location(&self) -> gp_Pnt {
        self.pos.Location()
    }
    pub fn Axis(&self) -> gp_Ax1 {
        self.pos.Axis()
    }
    pub fn Position(&self) -> gp_Ax2 {
        self.pos
    }
}

/// 3x4 affine transformation matrix (column-vector convention: `p' = M * p + t`,
/// matching OCCT's `gp_Trsf::Value(1..=3, 1..=4)`).
#[derive(Debug, Copy, Clone, PartialEq)]
pub struct gp_Trsf {
    pub(crate) m: [[f64; 4]; 3],
}

impl Default for gp_Trsf {
    fn default() -> Self {
        Self::new()
    }
}

impl gp_Trsf {
    pub fn new() -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        }
    }

    pub(crate) fn is_identity(&self) -> bool {
        let id = Self::new().m;
        (0..3).all(|r| (0..4).all(|c| (self.m[r][c] - id[r][c]).abs() <= 1e-12))
    }

    /// True iff this transformation is a proper (right-handed, unit-scale) rigid motion:
    /// all 12 entries finite, `R^T * R == I` within tight tolerance, and `det(R) == +1`.
    /// Reflections (`det < 0`), uniform/non-uniform scaling, and shears strictly return `false`.
    pub(crate) fn is_rigid_proper(&self) -> bool {
        const EPS: f64 = 1e-9;
        let m = &self.m;
        if !m.iter().flatten().all(|v| v.is_finite()) {
            return false;
        }
        let col = |c: usize| [m[0][c], m[1][c], m[2][c]];
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let c0 = col(0);
        let c1 = col(1);
        let c2 = col(2);
        if (dot(c0, c0) - 1.0).abs() > EPS
            || (dot(c1, c1) - 1.0).abs() > EPS
            || (dot(c2, c2) - 1.0).abs() > EPS
        {
            return false;
        }
        if dot(c0, c1).abs() > EPS || dot(c0, c2).abs() > EPS || dot(c1, c2).abs() > EPS {
            return false;
        }
        let det = self.determinant();
        det.is_finite() && (det - 1.0).abs() <= EPS
    }

    pub(crate) fn approx_eq(&self, other: &Self, tol: f64) -> bool {
        (0..3).all(|r| (0..4).all(|c| (self.m[r][c] - other.m[r][c]).abs() <= tol))
    }

    pub(crate) fn determinant(&self) -> f64 {
        let m = &self.m;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    pub(crate) fn apply_point(&self, p: [f64; 3]) -> [f64; 3] {
        let m = &self.m;
        [
            m[0][0] * p[0] + m[0][1] * p[1] + m[0][2] * p[2] + m[0][3],
            m[1][0] * p[0] + m[1][1] * p[1] + m[1][2] * p[2] + m[1][3],
            m[2][0] * p[0] + m[2][1] * p[1] + m[2][2] * p[2] + m[2][3],
        ]
    }

    pub(crate) fn apply_vec(&self, v: [f64; 3]) -> [f64; 3] {
        let m = &self.m;
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }

    /// Convert to SolidCore's row-vector 4x4 convention (`p' = p * A + t`, translation in row 3).
    pub(crate) fn to_solidcore_matrix(&self) -> [[f64; 4]; 4] {
        let m = &self.m;
        [
            [m[0][0], m[1][0], m[2][0], 0.0],
            [m[0][1], m[1][1], m[2][1], 0.0],
            [m[0][2], m[1][2], m[2][2], 0.0],
            [m[0][3], m[1][3], m[2][3], 1.0],
        ]
    }

    /// Convert from SolidCore's row-vector 4x4 convention (`p' = p * A + t`).
    pub(crate) fn from_solidcore_matrix(sc: &[[f64; 4]; 4]) -> Self {
        Self {
            m: [
                [sc[0][0], sc[1][0], sc[2][0], sc[3][0]],
                [sc[0][1], sc[1][1], sc[2][1], sc[3][1]],
                [sc[0][2], sc[1][2], sc[2][2], sc[3][2]],
            ],
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn SetValues(
        &mut self,
        a11: f64,
        a12: f64,
        a13: f64,
        a14: f64,
        a21: f64,
        a22: f64,
        a23: f64,
        a24: f64,
        a31: f64,
        a32: f64,
        a33: f64,
        a34: f64,
    ) -> OccResult<()> {
        let candidate = Self {
            m: [
                [a11, a12, a13, a14],
                [a21, a22, a23, a24],
                [a31, a32, a33, a34],
            ],
        };
        if !candidate.determinant().is_finite() || candidate.determinant().abs() < 1e-15 {
            return Err(OccError::Runtime("gp_Trsf::SetValues: singular matrix".into()));
        }
        *self = candidate;
        Ok(())
    }

    /// Planar mirror across the plane defined by `ax2` (origin `Location()`, normal `Direction()`).
    pub fn SetMirror(&mut self, ax2: &gp_Ax2) -> OccResult<()> {
        let o = ax2.loc.xyz;
        let n = ax2.dir.xyz;
        let d = 2.0 * v3_dot(n, o);
        self.m = [
            [1.0 - 2.0 * n[0] * n[0], -2.0 * n[0] * n[1], -2.0 * n[0] * n[2], d * n[0]],
            [-2.0 * n[1] * n[0], 1.0 - 2.0 * n[1] * n[1], -2.0 * n[1] * n[2], d * n[1]],
            [-2.0 * n[2] * n[0], -2.0 * n[2] * n[1], 1.0 - 2.0 * n[2] * n[2], d * n[2]],
        ];
        Ok(())
    }

    /// Transformation from `from_sys` coordinates to `to_sys` coordinates (matches OCCT `gp_Trsf::SetTransformation(A1, A2)`).
    pub fn SetTransformation(&mut self, from_sys: &gp_Ax3, to_sys: &gp_Ax3) -> OccResult<()> {
        let a1 = [from_sys.xdir.xyz, from_sys.ydir.xyz, from_sys.dir.xyz];
        let a2 = [to_sys.xdir.xyz, to_sys.ydir.xyz, to_sys.dir.xyz];
        let diff = v3_sub(from_sys.loc.xyz, to_sys.loc.xyz);
        for r in 0..3 {
            for c in 0..3 {
                self.m[r][c] = v3_dot(a2[r], a1[c]);
            }
            self.m[r][3] = v3_dot(a2[r], diff);
        }
        Ok(())
    }

    /// Transformation from the global Cartesian system to `to_sys` (matches OCCT `gp_Trsf::SetTransformation(ToSystem)`).
    pub fn SetTransformationFrom(&mut self, to_sys: &gp_Ax3) -> OccResult<()> {
        let axes = [to_sys.xdir.xyz, to_sys.ydir.xyz, to_sys.dir.xyz];
        let o = to_sys.loc.xyz;
        for r in 0..3 {
            self.m[r][0] = axes[r][0];
            self.m[r][1] = axes[r][1];
            self.m[r][2] = axes[r][2];
            self.m[r][3] = -v3_dot(axes[r], o);
        }
        Ok(())
    }

    pub fn SetTranslation(&mut self, vec: &gp_Vec) -> OccResult<()> {
        self.m = [
            [1.0, 0.0, 0.0, vec.xyz[0]],
            [0.0, 1.0, 0.0, vec.xyz[1]],
            [0.0, 0.0, 1.0, vec.xyz[2]],
        ];
        Ok(())
    }

    pub fn SetRotation(&mut self, ax1: &gp_Ax1, angle: f64) -> OccResult<()> {
        if !angle.is_finite() {
            return Err(OccError::Runtime("gp_Trsf::SetRotation: non-finite angle".into()));
        }
        let [ux, uy, uz] = ax1.dir.xyz;
        let c = angle.cos();
        let s = angle.sin();
        let t = 1.0 - c;
        let r00 = t * ux * ux + c;
        let r01 = t * ux * uy - s * uz;
        let r02 = t * ux * uz + s * uy;
        let r10 = t * ux * uy + s * uz;
        let r11 = t * uy * uy + c;
        let r12 = t * uy * uz - s * ux;
        let r20 = t * ux * uz - s * uy;
        let r21 = t * uy * uz + s * ux;
        let r22 = t * uz * uz + c;
        let o = ax1.loc.xyz;
        let tx = o[0] - (r00 * o[0] + r01 * o[1] + r02 * o[2]);
        let ty = o[1] - (r10 * o[0] + r11 * o[1] + r12 * o[2]);
        let tz = o[2] - (r20 * o[0] + r21 * o[1] + r22 * o[2]);
        self.m = [
            [r00, r01, r02, tx],
            [r10, r11, r12, ty],
            [r20, r21, r22, tz],
        ];
        Ok(())
    }

    pub fn Value(&self, row: i32, col: i32) -> f64 {
        crate::sc::ffi::occ_or_panic(self.try_Value(row, col), "gp_Trsf::Value")
    }

    pub fn try_Value(&self, row: i32, col: i32) -> OccResult<f64> {
        if !(1..=3).contains(&row) || !(1..=4).contains(&col) {
            return Err(OccError::Runtime(format!(
                "gp_Trsf::Value out of range ({row}, {col})"
            )));
        }
        Ok(self.m[(row - 1) as usize][(col - 1) as usize])
    }

    pub fn Inverted(&self) -> OccResult<gp_Trsf> {
        let m = &self.m;
        let det = self.determinant();
        if !det.is_finite() || det.abs() < 1e-15 {
            return Err(OccError::Runtime("gp_Trsf::Inverted: singular transform".into()));
        }
        let inv_det = 1.0 / det;
        let c00 = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv_det;
        let c01 = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv_det;
        let c02 = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv_det;
        let c10 = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv_det;
        let c11 = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv_det;
        let c12 = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv_det;
        let c20 = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv_det;
        let c21 = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv_det;
        let c22 = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv_det;
        let t0 = -(c00 * m[0][3] + c01 * m[1][3] + c02 * m[2][3]);
        let t1 = -(c10 * m[0][3] + c11 * m[1][3] + c12 * m[2][3]);
        let t2 = -(c20 * m[0][3] + c21 * m[1][3] + c22 * m[2][3]);
        Ok(Self {
            m: [[c00, c01, c02, t0], [c10, c11, c12, t1], [c20, c21, c22, t2]],
        })
    }

    pub fn Multiplied(&self, other: &gp_Trsf) -> gp_Trsf {
        let a = &self.m;
        let b = &other.m;
        let mut out = [[0.0; 4]; 3];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
            }
            out[r][3] = a[r][0] * b[0][3] + a[r][1] * b[1][3] + a[r][2] * b[2][3] + a[r][3];
        }
        Self { m: out }
    }
}
