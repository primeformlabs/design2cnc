//! Pure-Rust `OCC.Core.TopAbs` enums and orientation composition helpers.

#![allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    dead_code
)]

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum TopAbs_ShapeEnum {
    TopAbs_COMPOUND = 0,
    TopAbs_COMPSOLID = 1,
    TopAbs_SOLID = 2,
    TopAbs_SHELL = 3,
    TopAbs_FACE = 4,
    TopAbs_WIRE = 5,
    TopAbs_EDGE = 6,
    TopAbs_VERTEX = 7,
    TopAbs_SHAPE = 8,
}

impl TopAbs_ShapeEnum {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::TopAbs_COMPOUND,
            1 => Self::TopAbs_COMPSOLID,
            2 => Self::TopAbs_SOLID,
            3 => Self::TopAbs_SHELL,
            4 => Self::TopAbs_FACE,
            5 => Self::TopAbs_WIRE,
            6 => Self::TopAbs_EDGE,
            7 => Self::TopAbs_VERTEX,
            _ => Self::TopAbs_SHAPE,
        }
    }
}

pub const TopAbs_COMPOUND: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_COMPOUND;
pub const TopAbs_COMPSOLID: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_COMPSOLID;
pub const TopAbs_SOLID: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_SOLID;
pub const TopAbs_SHELL: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_SHELL;
pub const TopAbs_FACE: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_FACE;
pub const TopAbs_WIRE: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_WIRE;
pub const TopAbs_EDGE: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_EDGE;
pub const TopAbs_VERTEX: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_VERTEX;
pub const TopAbs_SHAPE: TopAbs_ShapeEnum = TopAbs_ShapeEnum::TopAbs_SHAPE;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum TopAbs_Orientation {
    TopAbs_FORWARD = 0,
    TopAbs_REVERSED = 1,
    TopAbs_INTERNAL = 2,
    TopAbs_EXTERNAL = 3,
}

impl TopAbs_Orientation {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::TopAbs_FORWARD,
            1 => Self::TopAbs_REVERSED,
            2 => Self::TopAbs_INTERNAL,
            _ => Self::TopAbs_EXTERNAL,
        }
    }
}

pub const TopAbs_FORWARD: TopAbs_Orientation = TopAbs_Orientation::TopAbs_FORWARD;
pub const TopAbs_REVERSED: TopAbs_Orientation = TopAbs_Orientation::TopAbs_REVERSED;
pub const TopAbs_INTERNAL: TopAbs_Orientation = TopAbs_Orientation::TopAbs_INTERNAL;
pub const TopAbs_EXTERNAL: TopAbs_Orientation = TopAbs_Orientation::TopAbs_EXTERNAL;

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum TopAbs_State {
    TopAbs_IN = 0,
    TopAbs_OUT = 1,
    TopAbs_ON = 2,
    TopAbs_UNKNOWN = 3,
}

impl TopAbs_State {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::TopAbs_IN,
            1 => Self::TopAbs_OUT,
            2 => Self::TopAbs_ON,
            _ => Self::TopAbs_UNKNOWN,
        }
    }
}

pub const TopAbs_IN: TopAbs_State = TopAbs_State::TopAbs_IN;
pub const TopAbs_OUT: TopAbs_State = TopAbs_State::TopAbs_OUT;
pub const TopAbs_ON: TopAbs_State = TopAbs_State::TopAbs_ON;
pub const TopAbs_UNKNOWN: TopAbs_State = TopAbs_State::TopAbs_UNKNOWN;

pub fn TopAbs_Reverse(orient: TopAbs_Orientation) -> TopAbs_Orientation {
    match orient {
        TopAbs_FORWARD => TopAbs_REVERSED,
        TopAbs_REVERSED => TopAbs_FORWARD,
        TopAbs_INTERNAL => TopAbs_INTERNAL,
        TopAbs_EXTERNAL => TopAbs_EXTERNAL,
    }
}

pub fn TopAbs_Compose(o1: TopAbs_Orientation, o2: TopAbs_Orientation) -> TopAbs_Orientation {
    // Matches OCCT TopAbs::Compose truth table.
    match (o1, o2) {
        (TopAbs_FORWARD, x) => x,
        (TopAbs_REVERSED, x) => TopAbs_Reverse(x),
        (TopAbs_INTERNAL, _) => TopAbs_INTERNAL,
        (TopAbs_EXTERNAL, _) => TopAbs_EXTERNAL,
    }
}
