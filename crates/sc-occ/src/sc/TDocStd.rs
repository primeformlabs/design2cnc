//! Pure-Rust `OCC.Core.TDocStd` (`TDocStd_Document`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::TDF::{LabelKind, TDF_Label, XcafDocData};
use std::sync::{Arc, Mutex};

#[derive(Debug, Clone)]
pub struct TDocStd_Document {
    pub(crate) format: String,
    pub(crate) data: Arc<Mutex<XcafDocData>>,
}

impl TDocStd_Document {
    pub fn new(format: &str) -> OccResult<Self> {
        Ok(Self {
            format: format.to_string(),
            data: Arc::new(Mutex::new(XcafDocData::default())),
        })
    }

    pub fn Main(&self) -> OccResult<TDF_Label> {
        Ok(TDF_Label::from_kind(LabelKind::Main(Arc::clone(&self.data))))
    }
}
