//! Pure-Rust `OCC.Core.TColStd` (`TColStd_Array1OfReal`).

#![allow(non_camel_case_types, non_snake_case, dead_code)]

use crate::sc::ffi::{OccError, OccResult};

#[derive(Debug, Clone)]
pub struct TColStd_Array1OfReal {
    lower: i32,
    data: Vec<f64>,
}

impl TColStd_Array1OfReal {
    pub fn new(lower: i32, upper: i32) -> OccResult<Self> {
        if upper < lower {
            return Err(OccError::Runtime(format!(
                "TColStd_Array1OfReal invalid bounds [{lower}, {upper}]"
            )));
        }
        let len = (upper - lower + 1) as usize;
        Ok(Self {
            lower,
            data: vec![0.0; len],
        })
    }

    pub(crate) fn from_slice(lower: i32, values: &[f64]) -> Self {
        Self {
            lower,
            data: values.to_vec(),
        }
    }

    pub fn Lower(&self) -> i32 {
        self.lower
    }

    pub fn Upper(&self) -> i32 {
        self.lower + self.data.len() as i32 - 1
    }

    pub fn Length(&self) -> i32 {
        self.data.len() as i32
    }

    pub fn Value(&self, idx: i32) -> OccResult<f64> {
        let offset = idx - self.lower;
        if offset < 0 || (offset as usize) >= self.data.len() {
            return Err(OccError::Runtime(format!(
                "TColStd_Array1OfReal index {idx} out of bounds [{}, {}]",
                self.Lower(),
                self.Upper()
            )));
        }
        Ok(self.data[offset as usize])
    }

    pub fn SetValue(&mut self, idx: i32, val: f64) -> OccResult<()> {
        let offset = idx - self.lower;
        if offset < 0 || (offset as usize) >= self.data.len() {
            return Err(OccError::Runtime(format!(
                "TColStd_Array1OfReal index {idx} out of bounds [{}, {}]",
                self.Lower(),
                self.Upper()
            )));
        }
        self.data[offset as usize] = val;
        Ok(())
    }

    pub(crate) fn as_slice(&self) -> &[f64] {
        &self.data
    }
}
