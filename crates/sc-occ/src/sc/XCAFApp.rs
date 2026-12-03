//! Pure-Rust `OCC.Core.XCAFApp` (`XCAFApp_Application`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::TDocStd::TDocStd_Document;

#[derive(Debug, Default, Clone)]
pub struct XCAFApp_Application;

impl XCAFApp_Application {
    pub fn GetApplication() -> OccResult<Self> {
        Ok(Self)
    }

    pub fn InitDocument(&mut self, _doc: &mut TDocStd_Document) -> OccResult<()> {
        Ok(())
    }
}
