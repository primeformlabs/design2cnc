use thiserror::Error;

/// Unified error type returned by `d2o-occt` operations.
#[derive(Debug, Error)]
pub enum OcctError {
    /// Crate was compiled without the `occt` feature.
    #[error("OpenCASCADE support is not enabled (compile with `--features occt`)")]
    OcctDisabled,

    /// STEP file could not be read, parsed, or transferred into geometry.
    #[error("invalid STEP input: {0}")]
    InvalidStep(String),

    /// STEP document contained only loose surfaces/shells and no solid body.
    #[error("STEP document contains no solid body")]
    NoSolid,

    /// STEP document exceeded the configured part-count limit.
    #[error("STEP document has {count} parts ({solids} solids), exceeding limit {limit}")]
    TooManyParts {
        count: usize,
        limit: usize,
        solids: usize,
    },

    /// Requested node/solid selector was not found in the loaded document.
    #[error("STEP node not found: {0}")]
    NodeNotFound(String),

    /// Requested face index was out of range for the selected shape.
    #[error("face index {face_id} out of range for node {node_id}")]
    FaceNotFound { node_id: String, face_id: u32 },

    /// Tessellation failed or produced invalid triangulation.
    #[error("tessellation failed: {0}")]
    TessellationFailed(String),

    /// Exporting a shape to STEP bytes failed.
    #[error("STEP export failed: {0}")]
    ExportFailed(String),

    /// Geometric kernel query (boolean, extrema, classifier, topology) failed.
    #[error("geometry operation failed: {0}")]
    GeometryError(String),

    /// Filesystem I/O error.
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    /// JSON serialization/deserialization error across the FFI boundary.
    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),

    /// Internal FFI error.
    #[error("OCCT FFI error: {0}")]
    Ffi(String),
}

pub type Result<T> = std::result::Result<T, OcctError>;
