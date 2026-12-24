//! Open-source `STEP + Material + Machine/Tooling -> ClearNC -> Verified NC` engine (`design2cnc`).
//!
//! Ships three artifacts from one pure-Rust codebase with zero database/HTTP/Python dependencies:
//! 1. **Native `rlib`** (`default = ["native"]`): Staged zero-overhead API consumed in-process with
//!    full `rayon`, `parking_lot`, and `MfgModelCache` reuse.
//! 2. **Standalone CLI binary (`design2cnc`)** (`--features cli`): One-shot binary for offline,
//!    shop-floor, or CI STEP-to-NC execution.
//! 3. **WebAssembly `cdylib`** (`--target wasm32-unknown-unknown --no-default-features --features wasm`):
//!    Zero-dependency C-ABI (`alloc`/`free`/`result_ptr`/`result_len`/`step_to_nc_eval`) for
//!    browser & Node.js client-side STEP-to-NC execution.

pub mod cad_mesh;
pub mod oneshot;
pub mod presets;
pub mod session;
pub mod wasm_abi;

use thiserror::Error;

pub use clearnc::{
    normalize_gcode_crlf, sanitize_controller_filename, AutoDefaultsAudit, CertificationReport,
    CompiledGcode, LathePostOptions, Mill3PostOptions, Mill5PostOptions, MultiToolPlanSummary,
    PreFlightSetupCard, ProcessHealthReport, ThreadCycleMode, ToolSetupOptions,
};
pub use d2cnc_5axis_cam::{
    Mill5CoverageSummary, Mill5Kinematics, Mill5MachineSpec, Mill5PlanRequest, Mill5ProgramPlan,
    Mill5StockForm, Mill5ToolCribEntry, Mill5ToolKind,
};
pub use d2cnc_classifier::five_axis::{
    detect_five_axis_from_mfg_model, FiveAxisAssessment, FiveAxisMode,
};
pub use d2cnc_classifier::models::{ClassificationResult, ProcessFamily};
pub use d2cnc_clearnc::clearnc_adapter::ClearncToolOffset;
#[cfg(feature = "clearnc-compile")]
pub use d2cnc_clearnc::clearnc_geom_verify::{ClearncGeomVerifyReport, GeomVerifyTolerances};
pub use d2cnc_clearnc::clearnc_lathe::{render_lathe_clearnc, LatheClearncPlan};
pub use d2cnc_clearnc::clearnc_mill5::{render_mill5_clearnc, Mill5ClearncPlan};
pub use d2cnc_clearnc::clearnc_milling::{render_milling_clearnc, MillingClearncPlan};
#[cfg(feature = "clearnc-compile")]
pub use d2cnc_clearnc::clearnc_pipeline::{
    compile_clearnc_source_with_config, controller_export_filename, ordered_compiled_setup_nc,
    simulate_clearnc_source, validate_clearnc_source, ClearncCompileConfig, ClearncCompileOutcome,
};
#[cfg(feature = "clearnc-compile")]
pub use d2cnc_clearnc::clearnc_verify::{ClearncGcodeVerifySummary, ClearncReplaySummary};
pub use d2cnc_mfg_model::{ClearncMfgBridge, MfgPartModel};

pub use cad_mesh::{build_cad_mesh, CadMeshBbox, CadMeshDimensions, CadMeshPayload};
pub use oneshot::{
    step_to_nc, ClassificationSummary, ProcessOverride, StepToNcRequest, StepToNcResult,
};
pub use presets::{
    build_lathe_request, build_mill5_setup, build_milling_setup, default_mill5_tools,
    internal_shop_m80_milling_tools, Mill5MachineSetup, MillingMachineSetup, PresetOverrides,
};
#[cfg(feature = "clearnc-compile")]
pub use session::{compile_and_verify, CompileAndVerifyOptions};
pub use session::{
    translate_lathe_to_clearnc, translate_mill5_to_clearnc, translate_milling_to_clearnc,
    Mill5PlanConfig, Mill5PlanOutput, MillingPlanConfig, MillingPlanOutput, StepSession,
};

#[derive(Debug, Error)]
pub enum StepToNcError {
    #[error("STEP geometry load failed: {0}")]
    StepLoad(String),
    #[error("Part classification failed: {0}")]
    Classification(String),
    #[error("Milling planning failed: {0}")]
    MillingPlan(String),
    #[error("5-axis milling planning failed: {0}")]
    Mill5Plan(String),
    #[error("Lathe planning failed: {0}")]
    LathePlan(String),
    #[error("ClearNC translation failed: {0}")]
    Translation(String),
    #[error("Invalid request: {0}")]
    InvalidRequest(String),
}

pub type Result<T> = std::result::Result<T, StepToNcError>;
