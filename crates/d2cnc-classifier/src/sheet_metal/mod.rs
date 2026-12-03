//! Geometry-only sheet-metal analysis contract (directory module for `classifier/sheet_metal.py`).

pub const SHEET_METAL_ANALYSIS_VERSION: &str = "sheet-metal-analysis/v21";
// A bend that the CAD models with inside radius 0 gets an assumed radius only between these angles
// (degrees, step-classifier#20): below 1 it is no bend, from 175 it is a hem with its own rule.
pub const ASSUMED_RADIUS_ANGLE_RANGE: (f64, f64) = (1.0, 175.0);
// Geometric tolerance of a contour point on the bend edge (mm), not a shop value.
pub const ASSUMED_RADIUS_EDGE_TOL_MM: f64 = 0.02;

pub mod part_01;
pub mod part_02;

pub use part_01::*;
pub use part_02::*;
