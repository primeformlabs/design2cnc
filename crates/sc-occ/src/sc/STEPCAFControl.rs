//! Pure-Rust `OCC.Core.STEPCAFControl` (`STEPCAFControl_Reader`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::IFSelect::IFSelect_ReturnStatus;
use crate::sc::STEPControl::STEPControl_Reader;
use crate::sc::TDocStd::TDocStd_Document;

pub struct STEPCAFControl_Reader {
    inner: STEPControl_Reader,
    gdt_mode: bool,
    name_mode: bool,
    color_mode: bool,
    layer_mode: bool,
    props_mode: bool,
}

impl Default for STEPCAFControl_Reader {
    fn default() -> Self {
        Self::new()
    }
}

impl STEPCAFControl_Reader {
    pub fn new() -> Self {
        Self {
            inner: STEPControl_Reader::new(),
            gdt_mode: true,
            name_mode: true,
            color_mode: true,
            layer_mode: true,
            props_mode: true,
        }
    }

    pub fn try_new() -> OccResult<Self> {
        Ok(Self::new())
    }

    pub fn SetGDTMode(&mut self, v: bool) {
        self.gdt_mode = v;
    }
    pub fn SetNameMode(&mut self, v: bool) {
        self.name_mode = v;
    }
    pub fn SetColorMode(&mut self, v: bool) {
        self.color_mode = v;
    }
    pub fn SetLayerMode(&mut self, v: bool) {
        self.layer_mode = v;
    }
    pub fn SetPropsMode(&mut self, v: bool) {
        self.props_mode = v;
    }

    pub fn ReadBytes(&mut self, bytes: &[u8]) -> OccResult<IFSelect_ReturnStatus> {
        self.inner.ReadBytes(bytes)
    }

    pub fn ReadFile(&mut self, path: &str) -> OccResult<IFSelect_ReturnStatus> {
        self.inner.ReadFile(path)
    }

    pub fn Transfer(&mut self, doc: &mut TDocStd_Document) -> OccResult<bool> {
        let count = self.inner.TransferRoots()?;
        let (shapes, one_shape) = {
            let st = self.inner.state.lock().unwrap_or_else(|e| e.into_inner());
            (st.shapes.clone(), st.one_shape.clone())
        };
        let mut d = doc.data.lock().unwrap_or_else(|e| e.into_inner());
        d.free_shapes = shapes;
        d.one_shape = one_shape;
        Ok(count > 0)
    }

    /// Borrowed/shared handle to the underlying `STEPControl_Reader`.
    pub fn Reader(&mut self) -> STEPControl_Reader {
        self.inner.clone()
    }
}
