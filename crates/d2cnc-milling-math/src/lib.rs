//! Milling time formulas, cutting data resolution, roughing selection, tapping,
//! hole methods, and hole finishing plans (`d2o-milling-math`).

pub mod cutting_data;
pub mod cutting_forces;
pub mod end_mill_rule;
pub mod hole_finishing;
pub mod hole_methods;
pub mod plan_shared;
pub mod relief;
pub mod roughing;
pub mod tapping;
pub mod time_formula;
pub mod util;

pub use plan_shared::{
    finish_masking, finish_masking_kind, DerivedToolLife, FinishMaskingKind, FinishMaskingPlan,
    DEFAULT_MACHINING_PLAN_VERSION,
};

pub use cutting_data::{
    machine_values, over_limit_warning, power_seconds, resolve, stiffest, tightest_tolerance_mm,
    tool_kind, Feeds, ResolveOptions,
};
pub use end_mill_rule::{
    fits, flute, hole_floor_fits, hole_reach, pocket_fits, pocket_width, reach, reach_reason,
    reason, two_sided_depth, wall_reach,
};
pub use hole_finishing::{all_holes, apply_hole_finishing, bind_hole_geometry, hole_key};
pub use hole_methods::{
    assumed_holder_diameter, best_cutter, chamfer_height, cheaper_hole_method, choose_purchase,
    cut_of, cutter_cost, cutter_flute, cutter_record, cutters_for_material, floor_cone_mm,
    floor_method, hole_cost, hole_length, hole_method, is_catalogue, local_reach_region,
    milling_hole_seconds, milling_holes_time, missing_tool_summary, reach_status, summarize_tool,
    ReachInput,
};
pub use roughing::{
    assumed_tool_life, choose, compare, cutting_for_group, is_solid_end_mill, kind,
    milling_roughing_rate, power_limit, purchase_price, purchase_rule, purchases, seat,
    specific_cutting_force, tool_purchase_price, wear_per_minute, CompareResult, Cutters,
};
pub use tapping::{
    assumed_words, blind_thread_depth, blind_tip_refusal, bsp_thread, imperial_thread, made_thread,
    metric_thread, minor_band, npt_thread, own_depth, parse_thread_spec, pilot_refusal,
    rigid_tapping, standard_pilot, standard_thread_reach, tap_cutting, tap_cutter, tap_kind,
    tap_life_minutes, tap_rank, tap_reach_needed, tap_refusal, tap_stroke, tap_thread_reach,
    tap_timing, tap_values, tapping_seconds, thread_is_open_exit, thread_size, thread_through,
    thread_words, TappingTiming, ThreadSpec,
};
pub use time_formula::{
    closed_width, end_mills, finish_row, formula_program, level_pockets_row, pocket_row,
    polygon_area, polygon_length, scallop_step, FormulaFeeds, FormulaInput,
};
pub use util::{
    catalogue_tool_group, cutter_material, milling_cutting_group, owned_cutter_id, tool_speed,
};
