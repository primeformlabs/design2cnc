//! Pure-Rust `OCC.Core.ChFiDS` edge concavity enum.

#![allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    dead_code
)]

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum ChFiDS_TypeOfConcavity {
    ChFiDS_Concave = 0,
    ChFiDS_Convex = 1,
    ChFiDS_Tangential = 2,
    ChFiDS_FreeBound = 3,
    ChFiDS_Other = 4,
    ChFiDS_Mixed = 5,
}

impl ChFiDS_TypeOfConcavity {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::ChFiDS_Concave,
            1 => Self::ChFiDS_Convex,
            2 => Self::ChFiDS_Tangential,
            3 => Self::ChFiDS_FreeBound,
            4 => Self::ChFiDS_Other,
            _ => Self::ChFiDS_Mixed,
        }
    }
}

pub const ChFiDS_Concave: ChFiDS_TypeOfConcavity = ChFiDS_TypeOfConcavity::ChFiDS_Concave;
pub const ChFiDS_Convex: ChFiDS_TypeOfConcavity = ChFiDS_TypeOfConcavity::ChFiDS_Convex;
pub const ChFiDS_Tangential: ChFiDS_TypeOfConcavity = ChFiDS_TypeOfConcavity::ChFiDS_Tangential;
pub const ChFiDS_FreeBound: ChFiDS_TypeOfConcavity = ChFiDS_TypeOfConcavity::ChFiDS_FreeBound;
pub const ChFiDS_Other: ChFiDS_TypeOfConcavity = ChFiDS_TypeOfConcavity::ChFiDS_Other;
pub const ChFiDS_Mixed: ChFiDS_TypeOfConcavity = ChFiDS_TypeOfConcavity::ChFiDS_Mixed;
