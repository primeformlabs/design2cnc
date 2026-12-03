//! Pure-Rust `OCC.Core.TransferBRep` (`transferbrep`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};
use crate::sc::STEPControl::STEPControl_Reader;
use crate::sc::TopoDS::TopoDS_Shape;

pub struct transferbrep;

impl transferbrep {
    /// 1-based entity index into the reader's transferred entity table.
    pub fn ShapeResult(
        reader: &STEPControl_Reader,
        entity_num: i32,
    ) -> OccResult<Option<TopoDS_Shape>> {
        reader.entity_shape(entity_num)
    }

    pub fn ModelNbEntities(reader: &STEPControl_Reader) -> i32 {
        reader.model_nb_entities()
    }

    pub fn EntityIdentLabel(reader: &STEPControl_Reader, entity_num: i32) -> i32 {
        crate::sc::ffi::occ_or_panic(
            Self::try_EntityIdentLabel(reader, entity_num),
            "EntityIdentLabel",
        )
    }

    pub fn try_EntityIdentLabel(
        reader: &STEPControl_Reader,
        entity_num: i32,
    ) -> OccResult<i32> {
        reader.entity_ident_label(entity_num).ok_or_else(|| {
            OccError::Runtime(format!(
                "transferbrep::EntityIdentLabel: index {entity_num} out of range"
            ))
        })
    }
}
