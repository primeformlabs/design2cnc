//! Pure-Rust `OCC.Core.TopLoc` (`TopLoc_Location`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::OccResult;
use crate::sc::gp::gp_Trsf;
use std::hash::{Hash, Hasher};

#[derive(Debug, Copy, Clone)]
pub struct TopLoc_Location {
    pub(crate) trsf: gp_Trsf,
    pub(crate) is_identity: bool,
}

impl Default for TopLoc_Location {
    fn default() -> Self {
        Self::new()
    }
}

impl TopLoc_Location {
    pub fn new() -> Self {
        Self {
            trsf: gp_Trsf::new(),
            is_identity: true,
        }
    }

    pub fn from_trsf(trsf: &gp_Trsf) -> Self {
        let is_identity = trsf.is_identity();
        Self {
            trsf: if is_identity { gp_Trsf::new() } else { *trsf },
            is_identity,
        }
    }

    pub fn IsIdentity(&self) -> bool {
        self.is_identity
    }

    pub fn Transformation(&self) -> gp_Trsf {
        self.trsf
    }

    pub fn Inverted(&self) -> TopLoc_Location {
        crate::sc::ffi::occ_or_panic(self.try_Inverted(), "TopLoc_Location::Inverted")
    }

    pub fn try_Inverted(&self) -> OccResult<TopLoc_Location> {
        if self.is_identity {
            return Ok(Self::new());
        }
        Ok(Self::from_trsf(&self.trsf.Inverted()?))
    }

    pub fn Multiplied(&self, other: &TopLoc_Location) -> TopLoc_Location {
        crate::sc::ffi::occ_or_panic(self.try_Multiplied(other), "TopLoc_Location::Multiplied")
    }

    pub fn try_Multiplied(&self, other: &TopLoc_Location) -> OccResult<TopLoc_Location> {
        if self.is_identity {
            return Ok(*other);
        }
        if other.is_identity {
            return Ok(*self);
        }
        Ok(Self::from_trsf(&self.trsf.Multiplied(&other.trsf)))
    }

    pub(crate) fn approx_eq(&self, other: &Self) -> bool {
        if self.is_identity && other.is_identity {
            return true;
        }
        self.trsf.approx_eq(&other.trsf, 1e-11)
    }

    pub(crate) fn hash_quantized<H: Hasher>(&self, state: &mut H) {
        if self.is_identity {
            0u8.hash(state);
            return;
        }
        1u8.hash(state);
        for row in &self.trsf.m {
            for &v in row {
                let q = (v * 1e9).round() as i64;
                q.hash(state);
            }
        }
    }
}
