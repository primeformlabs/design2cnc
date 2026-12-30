//! Pure-Rust 3-axis CNC milling CAM engine (`d2cnc-milling-cam`).
//!
//! Contains geometry feature recognition, pocket/contour/slot/hole/surface planning,
//! multi-setup workholding, vise calibration, datum planning, cutting-data modeling,
//! NC post-processing & replay verification, and feature-level manufacturability analysis.
//!
//! Shop-specific multi-process extensions (e.g. laser-cut pre-blanks, wire-EDM handover,
//! mould blanks, surface grinding, quoting) are cleanly decoupled via [`hooks::MillingCamHooks`].

#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

pub use d2cnc_milling_math::cutting_forces;
pub mod hooks;
pub mod mfg_model_bridge;
pub mod shared;

pub mod brep_feature_extractor;
pub mod brep_pockets;
pub mod cnc_stock;
pub mod cutting_data_model;
pub mod face_check;
pub mod face_steps;
pub mod feature_intents;
pub mod feature_manufacturability;
pub mod feature_tolerance_binding;
pub mod feature_tolerances;
pub mod hole_floors;
pub mod machine_process_kind;
pub mod machine_reach;
pub mod machining_feature_recognition;
pub mod machining_frame;
pub mod machining_math_review;
pub mod machining_plan;
pub mod machining_route_plan;
pub mod machining_source_analysis;
pub mod machining_target;
pub mod manufacturing_process_authority;
pub mod material_class_model;
pub mod milling_ball_path;
pub mod milling_catalogue;
pub mod milling_clamp_order;
pub mod milling_contour_plan;
pub mod milling_corners;
pub mod milling_cutting_data;
pub mod milling_datum_plan;
pub mod milling_datums;
pub mod milling_edge_breaks;
pub mod milling_end_mill_rule;
pub mod milling_face_gaps;
pub mod milling_fast_check;
pub mod milling_holder_limit;
pub mod milling_holding_force;
pub mod milling_holding_solids;
pub mod milling_hole_finishing_plan;
pub mod milling_hole_methods;
pub mod milling_job_tooling;
pub mod milling_magazine_plan;
pub mod milling_math_program;
pub mod milling_nc_post;
pub mod milling_next_tool;
pub mod milling_partial;
pub mod milling_placement;
pub mod milling_plan_match;
pub mod milling_program;
pub mod milling_program_check;
pub mod milling_release_programs;
pub mod milling_roughing;
pub mod milling_setup_frame;
pub mod milling_setup_plan;
pub mod milling_setup_stock;
pub mod milling_slot_plan;
pub mod milling_soft_jaws;
pub mod milling_step_document;
pub mod milling_stock;
pub mod milling_surface_extraction;
pub mod milling_surface_finish;
pub mod milling_surface_plan;
pub mod milling_tapping;
pub mod milling_thread_mill;
pub mod milling_time;
pub mod oriented_box;
pub mod part_holes;
pub mod part_record_store;
pub mod part_size;
pub mod production_operation_classification;
pub mod setup_catalog;
pub mod sheet_feature_classification;
pub mod single_part_check;
pub mod standard_stock_sizes;
pub mod step_sorter_parts;
pub mod stock_forms;
pub mod thickness_bands;
pub mod tolerance_capability;
pub mod tool_catalog;
pub mod tool_catalogue;
pub mod tool_wear;
pub mod turned_features;
pub mod vise_calibration;
