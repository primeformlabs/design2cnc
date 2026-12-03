//! Error types for `d2o-mfg-model`.

use thiserror::Error;

/// Errors produced when constructing or interrogating a [`crate::MfgPartModel`].
#[derive(Debug, Error)]
pub enum MfgModelError {
    /// SolidCore kernel or B-Rep conversion/measurement error.
    #[error("geometry error: {0}")]
    Geometry(String),

    /// SolidCore tessellation planning or evaluation error.
    #[error("tessellation error: {0}")]
    Tessellation(String),

    /// Malformed or unsupported B-Rep record.
    #[error("invalid brep: {0}")]
    InvalidBrep(String),
}

/// Crate-local result alias.
pub type Result<T> = std::result::Result<T, MfgModelError>;
