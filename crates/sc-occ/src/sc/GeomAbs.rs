//! Pure-Rust `OCC.Core.GeomAbs` enums.

#![allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    dead_code
)]

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum GeomAbs_SurfaceType {
    GeomAbs_Plane = 0,
    GeomAbs_Cylinder = 1,
    GeomAbs_Cone = 2,
    GeomAbs_Sphere = 3,
    GeomAbs_Torus = 4,
    GeomAbs_BezierSurface = 5,
    GeomAbs_BSplineSurface = 6,
    GeomAbs_SurfaceOfRevolution = 7,
    GeomAbs_SurfaceOfExtrusion = 8,
    GeomAbs_OffsetSurface = 9,
    GeomAbs_OtherSurface = 10,
}

impl GeomAbs_SurfaceType {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::GeomAbs_Plane,
            1 => Self::GeomAbs_Cylinder,
            2 => Self::GeomAbs_Cone,
            3 => Self::GeomAbs_Sphere,
            4 => Self::GeomAbs_Torus,
            5 => Self::GeomAbs_BezierSurface,
            6 => Self::GeomAbs_BSplineSurface,
            7 => Self::GeomAbs_SurfaceOfRevolution,
            8 => Self::GeomAbs_SurfaceOfExtrusion,
            9 => Self::GeomAbs_OffsetSurface,
            _ => Self::GeomAbs_OtherSurface,
        }
    }
}

pub const GeomAbs_Plane: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_Plane;
pub const GeomAbs_Cylinder: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_Cylinder;
pub const GeomAbs_Cone: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_Cone;
pub const GeomAbs_Sphere: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_Sphere;
pub const GeomAbs_Torus: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_Torus;
pub const GeomAbs_BezierSurface: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_BezierSurface;
pub const GeomAbs_BSplineSurface: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_BSplineSurface;
pub const GeomAbs_SurfaceOfRevolution: GeomAbs_SurfaceType =
    GeomAbs_SurfaceType::GeomAbs_SurfaceOfRevolution;
pub const GeomAbs_SurfaceOfExtrusion: GeomAbs_SurfaceType =
    GeomAbs_SurfaceType::GeomAbs_SurfaceOfExtrusion;
pub const GeomAbs_OffsetSurface: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_OffsetSurface;
pub const GeomAbs_OtherSurface: GeomAbs_SurfaceType = GeomAbs_SurfaceType::GeomAbs_OtherSurface;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum GeomAbs_CurveType {
    GeomAbs_Line = 0,
    GeomAbs_Circle = 1,
    GeomAbs_Ellipse = 2,
    GeomAbs_Hyperbola = 3,
    GeomAbs_Parabola = 4,
    GeomAbs_BezierCurve = 5,
    GeomAbs_BSplineCurve = 6,
    GeomAbs_OffsetCurve = 7,
    GeomAbs_OtherCurve = 8,
}

impl GeomAbs_CurveType {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::GeomAbs_Line,
            1 => Self::GeomAbs_Circle,
            2 => Self::GeomAbs_Ellipse,
            3 => Self::GeomAbs_Hyperbola,
            4 => Self::GeomAbs_Parabola,
            5 => Self::GeomAbs_BezierCurve,
            6 => Self::GeomAbs_BSplineCurve,
            7 => Self::GeomAbs_OffsetCurve,
            _ => Self::GeomAbs_OtherCurve,
        }
    }
}

pub const GeomAbs_Line: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_Line;
pub const GeomAbs_Circle: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_Circle;
pub const GeomAbs_Ellipse: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_Ellipse;
pub const GeomAbs_Hyperbola: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_Hyperbola;
pub const GeomAbs_Parabola: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_Parabola;
pub const GeomAbs_BezierCurve: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_BezierCurve;
pub const GeomAbs_BSplineCurve: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_BSplineCurve;
pub const GeomAbs_OffsetCurve: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_OffsetCurve;
pub const GeomAbs_OtherCurve: GeomAbs_CurveType = GeomAbs_CurveType::GeomAbs_OtherCurve;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum GeomAbs_Shape {
    GeomAbs_C0 = 0,
    GeomAbs_G1 = 1,
    GeomAbs_C1 = 2,
    GeomAbs_G2 = 3,
    GeomAbs_C2 = 4,
    GeomAbs_C3 = 5,
    GeomAbs_CN = 6,
}

pub const GeomAbs_C0: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_C0;
pub const GeomAbs_G1: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_G1;
pub const GeomAbs_C1: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_C1;
pub const GeomAbs_G2: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_G2;
pub const GeomAbs_C2: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_C2;
pub const GeomAbs_C3: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_C3;
pub const GeomAbs_CN: GeomAbs_Shape = GeomAbs_Shape::GeomAbs_CN;
