//! Pure-Rust SolidCore 1.0.1 geometry kernel layer for D2O (`d2o-classifier`, `d2o-bend-engine`,
//! `d2o-edm-engine`, `d2o-lathe-engine`, `d2o-milling-review`, `d2o-occt`).
//!
//! 100% pure Rust — zero C++, zero OpenCASCADE, zero `cc` build dependency.

#![allow(non_snake_case, non_camel_case_types, dead_code)]

pub use solidcore_ops;
pub use solidcore_record;

pub mod sc;
pub use sc::*;

#[cfg(test)]
mod calls_tests;
