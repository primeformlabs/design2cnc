//! Shared error and version types for the pure-Rust SolidCore backend of `sc-occ`.

use thiserror::Error;

#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum OccError {
    #[error("OccError: {0}")]
    Runtime(String),
}

pub type OccResult<T> = Result<T, OccError>;

pub fn occt_version() -> String {
    "solidcore-1.0.1".to_string()
}

#[track_caller]
pub(crate) fn occ_or_panic<T>(r: OccResult<T>, what: &str) -> T {
    r.unwrap_or_else(|e| panic!("{what}: {e}"))
}
