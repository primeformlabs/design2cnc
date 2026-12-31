//! Pure, DB-free ClearNC CAM integration layer (`d2o-clearnc-cam`).
//!
//! Zero `sqlx`, `d2o-db`, `axum`, `tokio`, `reqwest`, or `tracing` dependencies.
//! Consumed both in-process by D2O (`d2o-tooling`, `d2o-operations`) and by the
//! closed-source `d2o-step-to-nc` native CLI & WebAssembly facade.

pub mod clearnc_adapter;
pub mod clearnc_compact;
pub mod clearnc_geom_verify;
mod clearnc_contacts;
pub mod clearnc_holding;
pub mod clearnc_lathe;
pub mod clearnc_milling;
pub mod clearnc_pipeline;
pub mod clearnc_sampled_paths;
pub mod clearnc_verify;
