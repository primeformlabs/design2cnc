//! Pure-Rust `OCC.Core.TDF` (`TDF_Label`, `TDF_LabelSequence`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::TopoDS::TopoDS_Shape;
use crate::sc::XCAFDimTolObjects::{
    XCAFDimTolObjects_DatumObject, XCAFDimTolObjects_DimensionObject,
    XCAFDimTolObjects_GeomToleranceObject,
};
use std::sync::{Arc, Mutex};

#[derive(Debug, Default)]
pub(crate) struct XcafDocData {
    pub(crate) free_shapes: Vec<TopoDS_Shape>,
    pub(crate) one_shape: TopoDS_Shape,
    pub(crate) dimensions: Vec<XcafDimEntry>,
    pub(crate) geom_tols: Vec<XcafGeomTolEntry>,
    pub(crate) datums: Vec<XcafDatumEntry>,
}

#[derive(Debug, Clone)]
pub(crate) struct XcafDimEntry {
    pub(crate) obj: XCAFDimTolObjects_DimensionObject,
    pub(crate) first_shapes: Vec<TopoDS_Shape>,
    pub(crate) second_shapes: Vec<TopoDS_Shape>,
}

#[derive(Debug, Clone)]
pub(crate) struct XcafGeomTolEntry {
    pub(crate) obj: XCAFDimTolObjects_GeomToleranceObject,
    pub(crate) ref_shapes: Vec<TopoDS_Shape>,
    pub(crate) datum_indices: Vec<usize>,
}

#[derive(Debug, Clone)]
pub(crate) struct XcafDatumEntry {
    pub(crate) obj: XCAFDimTolObjects_DatumObject,
    pub(crate) ref_shapes: Vec<TopoDS_Shape>,
}

#[derive(Debug, Clone)]
pub(crate) enum LabelKind {
    Null,
    Main(Arc<Mutex<XcafDocData>>),
    Shape(TopoDS_Shape),
    Dimension(Arc<Mutex<XcafDocData>>, usize),
    GeomTol(Arc<Mutex<XcafDocData>>, usize),
    Datum(Arc<Mutex<XcafDocData>>, usize),
}

#[derive(Debug, Clone)]
pub struct TDF_Label {
    pub(crate) kind: LabelKind,
}

impl Default for TDF_Label {
    fn default() -> Self {
        Self::new()
    }
}

impl TDF_Label {
    pub fn new() -> Self {
        Self {
            kind: LabelKind::Null,
        }
    }

    pub(crate) fn from_kind(kind: LabelKind) -> Self {
        Self { kind }
    }

    pub fn IsNull(&self) -> bool {
        matches!(self.kind, LabelKind::Null)
    }
}

#[derive(Debug, Clone, Default)]
pub struct TDF_LabelSequence {
    pub(crate) items: Vec<TDF_Label>,
}

impl TDF_LabelSequence {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn Length(&self) -> i32 {
        self.items.len() as i32
    }

    /// 1-based OCCT index.
    pub fn Value(&self, idx: i32) -> OccResult<TDF_Label> {
        let i = usize::try_from(idx - 1)
            .map_err(|_| OccError::Runtime(format!("TDF_LabelSequence::Value invalid idx {idx}")))?;
        self.items.get(i).cloned().ok_or_else(|| {
            OccError::Runtime(format!("TDF_LabelSequence::Value {idx} out of range"))
        })
    }
}
