//! Pure-Rust `OCC.Core.XCAFDoc` (`XCAFDoc_DocumentTool`, `XCAFDoc_ShapeTool`,
//! `XCAFDoc_DimTolTool`, `XCAFDoc_Dimension`, `XCAFDoc_Datum`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::TopoDS::TopoDS_Shape;
use crate::sc::XCAFDimTolObjects::{XCAFDimTolObjects_DatumObject, XCAFDimTolObjects_DimensionObject};
use crate::sc::TDF::{LabelKind, TDF_Label, TDF_LabelSequence, XcafDocData};
use std::sync::{Arc, Mutex};

pub struct XCAFDoc_DocumentTool;

impl XCAFDoc_DocumentTool {
    pub fn ShapeTool(main_label: &TDF_Label) -> OccResult<XCAFDoc_ShapeTool> {
        let LabelKind::Main(data) = &main_label.kind else {
            return Err(OccError::Runtime(
                "XCAFDoc_DocumentTool::ShapeTool: expected document main label".into(),
            ));
        };
        Ok(XCAFDoc_ShapeTool {
            data: Arc::clone(data),
        })
    }

    pub fn DimTolTool(main_label: &TDF_Label) -> OccResult<XCAFDoc_DimTolTool> {
        let LabelKind::Main(data) = &main_label.kind else {
            return Err(OccError::Runtime(
                "XCAFDoc_DocumentTool::DimTolTool: expected document main label".into(),
            ));
        };
        Ok(XCAFDoc_DimTolTool {
            data: Arc::clone(data),
        })
    }
}

pub struct XCAFDoc_ShapeTool {
    data: Arc<Mutex<XcafDocData>>,
}

impl XCAFDoc_ShapeTool {
    pub fn GetFreeShapes(&self, seq: &mut TDF_LabelSequence) -> OccResult<()> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        seq.items = guard
            .free_shapes
            .iter()
            .map(|s| TDF_Label::from_kind(LabelKind::Shape(s.clone())))
            .collect();
        Ok(())
    }

    pub fn GetShape(&self, label: &TDF_Label) -> OccResult<TopoDS_Shape> {
        match &label.kind {
            LabelKind::Shape(s) => Ok(s.clone()),
            _ => Ok(TopoDS_Shape::new()),
        }
    }

    pub fn GetOneShape(&self) -> OccResult<TopoDS_Shape> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        Ok(guard.one_shape.clone())
    }
}

pub struct XCAFDoc_DimTolTool {
    data: Arc<Mutex<XcafDocData>>,
}

impl XCAFDoc_DimTolTool {
    pub fn GetDimensionLabels(&self, seq: &mut TDF_LabelSequence) -> OccResult<()> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        seq.items = (0..guard.dimensions.len())
            .map(|i| TDF_Label::from_kind(LabelKind::Dimension(Arc::clone(&self.data), i)))
            .collect();
        Ok(())
    }

    pub fn GetDatumLabels(&self, seq: &mut TDF_LabelSequence) -> OccResult<()> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        seq.items = (0..guard.datums.len())
            .map(|i| TDF_Label::from_kind(LabelKind::Datum(Arc::clone(&self.data), i)))
            .collect();
        Ok(())
    }

    pub fn GetGeomToleranceLabels(&self, seq: &mut TDF_LabelSequence) -> OccResult<()> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        seq.items = (0..guard.geom_tols.len())
            .map(|i| TDF_Label::from_kind(LabelKind::GeomTol(Arc::clone(&self.data), i)))
            .collect();
        Ok(())
    }

    pub fn GetRefShapeLabel(
        &self,
        label: &TDF_Label,
        seq: &mut TDF_LabelSequence,
    ) -> OccResult<bool> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        let shapes: Vec<TopoDS_Shape> = match &label.kind {
            LabelKind::Dimension(_, i) => guard
                .dimensions
                .get(*i)
                .map(|d| d.first_shapes.clone())
                .unwrap_or_default(),
            LabelKind::GeomTol(_, i) => guard
                .geom_tols
                .get(*i)
                .map(|g| g.ref_shapes.clone())
                .unwrap_or_default(),
            LabelKind::Datum(_, i) => guard
                .datums
                .get(*i)
                .map(|d| d.ref_shapes.clone())
                .unwrap_or_default(),
            _ => Vec::new(),
        };
        seq.items = shapes
            .into_iter()
            .map(|s| TDF_Label::from_kind(LabelKind::Shape(s)))
            .collect();
        Ok(!seq.items.is_empty())
    }

    pub fn GetRefShapeLabel_pair(
        &self,
        label: &TDF_Label,
        first: &mut TDF_LabelSequence,
        second: &mut TDF_LabelSequence,
    ) -> OccResult<bool> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        if let LabelKind::Dimension(_, i) = &label.kind {
            if let Some(dim) = guard.dimensions.get(*i) {
                first.items = dim
                    .first_shapes
                    .iter()
                    .map(|s| TDF_Label::from_kind(LabelKind::Shape(s.clone())))
                    .collect();
                second.items = dim
                    .second_shapes
                    .iter()
                    .map(|s| TDF_Label::from_kind(LabelKind::Shape(s.clone())))
                    .collect();
                return Ok(!first.items.is_empty() || !second.items.is_empty());
            }
        }
        first.items.clear();
        second.items.clear();
        Ok(false)
    }

    pub fn GetDatumWithObjectOfTolerLabels(
        &self,
        label: &TDF_Label,
        seq: &mut TDF_LabelSequence,
    ) -> OccResult<bool> {
        let guard = self.data.lock().unwrap_or_else(|e| e.into_inner());
        if let LabelKind::GeomTol(_, i) = &label.kind {
            if let Some(gt) = guard.geom_tols.get(*i) {
                seq.items = gt
                    .datum_indices
                    .iter()
                    .map(|&di| TDF_Label::from_kind(LabelKind::Datum(Arc::clone(&self.data), di)))
                    .collect();
                return Ok(!seq.items.is_empty());
            }
        }
        seq.items.clear();
        Ok(false)
    }
}

pub struct XCAFDoc_Dimension;

impl XCAFDoc_Dimension {
    pub fn Set_GetObject(
        label: &TDF_Label,
    ) -> OccResult<Option<XCAFDimTolObjects_DimensionObject>> {
        if let LabelKind::Dimension(data, i) = &label.kind {
            let guard = data.lock().unwrap_or_else(|e| e.into_inner());
            return Ok(guard.dimensions.get(*i).map(|d| d.obj.clone()));
        }
        Ok(None)
    }
}

pub struct XCAFDoc_Datum;

impl XCAFDoc_Datum {
    pub fn Set_GetObject(label: &TDF_Label) -> OccResult<Option<XCAFDimTolObjects_DatumObject>> {
        if let LabelKind::Datum(data, i) = &label.kind {
            let guard = data.lock().unwrap_or_else(|e| e.into_inner());
            return Ok(guard.datums.get(*i).map(|d| d.obj.clone()));
        }
        Ok(None)
    }
}
