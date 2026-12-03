//! Pure-Rust `OCC.Core.IFSelect` return status enum.

#![allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    dead_code
)]

#[repr(i32)]
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum IFSelect_ReturnStatus {
    IFSelect_RetVoid = 0,
    IFSelect_RetDone = 1,
    IFSelect_RetError = 2,
    IFSelect_RetFail = 3,
    IFSelect_RetStop = 4,
}

impl IFSelect_ReturnStatus {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::IFSelect_RetVoid,
            1 => Self::IFSelect_RetDone,
            2 => Self::IFSelect_RetError,
            3 => Self::IFSelect_RetFail,
            _ => Self::IFSelect_RetStop,
        }
    }
}

pub const IFSelect_RetVoid: IFSelect_ReturnStatus = IFSelect_ReturnStatus::IFSelect_RetVoid;
pub const IFSelect_RetDone: IFSelect_ReturnStatus = IFSelect_ReturnStatus::IFSelect_RetDone;
pub const IFSelect_RetError: IFSelect_ReturnStatus = IFSelect_ReturnStatus::IFSelect_RetError;
pub const IFSelect_RetFail: IFSelect_ReturnStatus = IFSelect_ReturnStatus::IFSelect_RetFail;
pub const IFSelect_RetStop: IFSelect_ReturnStatus = IFSelect_ReturnStatus::IFSelect_RetStop;
