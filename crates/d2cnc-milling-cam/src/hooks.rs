//! Optional host-platform extension hooks for multi-process factories (e.g. Design2Order).
//!
//! Standalone `Design2CNC` uses [`DefaultMillingCamHooks`], which implements pure 3-axis CNC
//! milling semantics with zero external process/quoting dependencies. Host platforms like D2O
//! register their own implementation once at startup via [`register_hooks`] to enable
//! laser-then-milling pre-blanks, wire-EDM handover, mould blanks, surface grinding, and
//! custom quoting/review workflows with zero runtime overhead.

use std::collections::HashSet;
use std::sync::OnceLock;

use crate::machining_plan::{MachiningGeometryPlan, MachiningPlanOperation};
use crate::shared::prelude::*;

pub const SHAPE_PREPARING: &str =
    "Making the shape of your part with the changes that you accepted. Try again in a few minutes.";
pub const SHAPE_FAILED: &str =
    "The changes that you accepted cannot be made on your part. Choose sharp corners, \
     or replace the STEP file on the project page.";
pub const SHAPE_FAILED_NO_SHARP: &str =
    "The changes that you accepted cannot be made on your part. \
     Replace the STEP file on the project page.";

/// Customer-facing message when rebuilding the accepted STEP fails on a milled part.
/// Only suggests `"Choose sharp corners"` when an EDM sharp-corner option is actually available.
pub fn shape_failed_message(sharp_available: bool) -> &'static str {
    if sharp_available {
        SHAPE_FAILED
    } else {
        SHAPE_FAILED_NO_SHARP
    }
}
pub const EDM_CORNER_KINDS: &[&str] = &["sharp_internal_corner"];
pub const EDM_SLOT_KINDS: &[&str] = &["narrow_slot", "deep_rib_slot", "narrow_gap"];
pub const LATHE_MAKES_EVERY_FACE_KEY: &str = "lathe_makes_every_face";
pub const GRIND_KIND_WORDS: &[(&str, &str)] = &[
    ("flatness", "flatness"),
    ("perpendicularity_parallelism", "parallelism"),
    ("surface_finish_ra", "surface finish"),
];

pub trait MillingCamHooks: Send + Sync {
    // ---- Accepted shape / part changes ----
    fn milling_shape_state(&self, _groups: &[Value], _corners: Option<&Value>, _config: &Value) -> ScResult<String> {
        Ok("none".to_string())
    }
    fn make_groups(&self, _rows: &[Vec<Value>]) -> ScResult<Vec<Value>> {
        Ok(vec![])
    }
    fn open_groups(&self, _groups: &[Value], _config: &Value) -> ScResult<Vec<Value>> {
        Ok(vec![])
    }

    // ---- Wire EDM handover ----
    fn part_edm_features(&self, _step_sorter: &Value) -> Vec<Value> {
        vec![]
    }
    fn sharp_corners_chosen(&self, _config: &Value) -> bool {
        false
    }
    fn edm_slots_chosen(&self, _config: &Value) -> bool {
        false
    }
    fn route_edm_features(
        &self,
        _geometry: &Value,
        _node_id: Option<&str>,
        _config: Option<&Value>,
    ) -> ScResult<Vec<Value>> {
        Ok(vec![])
    }
    fn edm_face_names(&self, _features: &[Value]) -> HashSet<String> {
        HashSet::new()
    }
    fn edm_face_methods(&self, _features: &[Value]) -> IndexMap<String, String> {
        IndexMap::new()
    }
    fn edm_handed_region(&self, _region_faces: &[String], _features: &[Value]) -> Option<Value> {
        None
    }
    fn edm_is_outside_profile(&self, _faces: &HashSet<String>, _part: &Value) -> bool {
        false
    }

    // ---- Laser-then-milling & gas-cut pre-blanks ----
    fn is_laser_then_milling(&self, _config: &Value) -> bool {
        false
    }
    fn part_through_profile(&self, _geometry: &Value, _node_id: &str, _config: Option<&Value>) -> Option<Value> {
        None
    }
    fn laser_stock(&self, _block: &Value, _bbox: &Value) -> Option<Value> {
        None
    }
    fn filter_residual_operations(
        &self,
        operations: &[MachiningPlanOperation],
        _block: &Value,
        _part: &Value,
        _blank: &Value,
    ) -> ScResult<(Vec<MachiningPlanOperation>, IndexSet<String>)> {
        Ok((operations.to_vec(), IndexSet::new()))
    }
    fn residual_plan(
        &self,
        plan: MachiningGeometryPlan,
        _block: &Value,
        _part: &Value,
    ) -> ScResult<MachiningGeometryPlan> {
        Ok(plan)
    }
    fn laser_blank_setups(&self, _plan: &MachiningGeometryPlan) -> ScResult<Option<Vec<Value>>> {
        Ok(None)
    }
    fn laser_part_thickness(&self, _config: &Value) -> Option<f64> {
        None
    }
    fn apply_gas_cut_blank_plan(
        &self,
        _body: &Value,
        _node_id: Option<&str>,
        _cfg: &Value,
        plan: MachiningGeometryPlan,
    ) -> ScResult<MachiningGeometryPlan> {
        Ok(plan)
    }

    // ---- Mould supplier blanks ----
    fn purchased_blank(&self, _cfg: &Value) -> Option<Value> {
        None
    }
    fn supplier_lines(&self, _blank: Option<&Value>) -> Vec<Value> {
        vec![]
    }
    fn is_supplier_hole(&self, _hole: &Value, _lines: &[Value]) -> bool {
        false
    }
    fn blank_at_size(&self, _stock: &Value, _dims: &Value) -> bool {
        false
    }
    fn stock_holes(&self, _blank: Option<&Value>, _origin: &Value) -> Vec<Value> {
        vec![]
    }

    // ---- Sheet bends & surface grinding ----
    fn part_bends(&self, _geometry: &Value, _node_id: Option<&str>) -> Value {
        json!({"count": 0, "bends": []})
    }
    fn grindable_answer(&self, _aspect: &Value, _feature_kind: &Value) -> bool {
        false
    }
    fn grinding_capability_rows(&self, _record: &Value, _recorded_on: Option<&Value>) -> ScResult<Vec<Value>> {
        Ok(vec![])
    }
    fn grinding_holds_part(&self, _record: &Value, _part: &Value) -> ScResult<(bool, Option<String>)> {
        Ok((false, None))
    }
    fn grinding_price_values(&self, _record: &Value) -> Value {
        json!({})
    }

    // ---- Product designer, standard parts, quoting, preview/review host ----
    fn relief_facts(&self, _geometry_data: &Value) -> Option<Value> {
        None
    }
    fn shaped_ends_message(
        &self,
        _geometry: Option<&Value>,
        _node_id: &str,
        _config: Option<&Value>,
    ) -> Option<String> {
        None
    }
    fn quote_time_check(&self, _quote: &Value, _program: &Value) -> ScResult<Option<Value>> {
        Ok(None)
    }
    fn milling_feature_geometry(&self, _preview: &Value, _geometry: &Value) -> IndexMap<String, Vec<i64>> {
        IndexMap::new()
    }
    fn body_snapshot(&self, body: &Value) -> ScResult<Value> {
        Ok(body.clone())
    }
    fn classifier_routes(&self, classification: &Value) -> ScResult<Option<Vec<Value>>> {
        let routes = get(classification, "process_routes");
        if let Some(arr) = routes.as_array() {
            Ok(Some(arr.clone()))
        } else {
            Ok(None)
        }
    }

    // ---- Process review / configuration helpers (pure-CNC defaults) ----
    fn digest(&self, value: &Value) -> ScResult<String> {
        let encoded = py_json_dumps_canonical(value);
        Ok(sc_py::py_sha256_hex(encoded.as_bytes()))
    }
    fn operation_face_ids(&self, source: &Value) -> Vec<i64> {
        let empty = json!({});
        let params = if is_dict(get(source, "params")) {
            get(source, "params")
        } else {
            &empty
        };
        let mut out = Vec::new();
        for key in ["face_ids", "source_face_ids", "target_face_ids"] {
            if let Some(arr) = get(params, key).as_array() {
                for item in arr {
                    if let Some(n) = item.as_i64() {
                        out.push(n);
                    }
                }
            }
        }
        out
    }
    fn selected_configuration(&self, body: &Value, node_id: Option<&str>) -> Value {
        let geometry = get(body, "geometry_data");
        let configs = get(geometry, "node_configs");
        let key = node_id.filter(|n| !n.is_empty()).unwrap_or("__body__");
        if let Some(cfg) = get(configs, key).as_object() {
            return Value::Object(cfg.clone());
        }
        let mut fallback = JsonMap::new();
        for k in ["process", "process_type", "material", "material_family", "material_grade"] {
            let v = get(body, k);
            if !v.is_null() {
                let target_k = if k == "process_type" { "process" } else { k };
                fallback.entry(target_k.to_string()).or_insert_with(|| v.clone());
            }
        }
        fallback.entry("process".to_string()).or_insert_with(|| json!("cnc_milling"));
        Value::Object(fallback)
    }
    fn review_config_key(
        &self,
        body: &Value,
        node_id: Option<&str>,
        analysis_revision: &Value,
        cutters: &Value,
        lathe_run: &Value,
        legacy: Option<bool>,
    ) -> ScResult<String> {
        let cfg = self.selected_configuration(body, node_id);
        let payload = json!({
            "node_id": node_id.unwrap_or("__body__"),
            "analysis_revision": analysis_revision,
            "cutters": cutters,
            "lathe_run": lathe_run,
            "legacy": legacy.unwrap_or(false),
            "config": cfg,
        });
        self.digest(&payload)
    }
    fn process_input_signature(&self, body: &Value, cfg: &Value, node_id: Option<&str>) -> ScResult<String> {
        let payload = json!({
            "body_id": get(body, "id"),
            "node_id": node_id.unwrap_or("__body__"),
            "config": cfg,
        });
        self.digest(&payload)
    }
    fn process_occurrences(&self, body: &Value, cfg: &Value, _node_id: Option<&str>) -> ScResult<Vec<Value>> {
        if let Some(arr) = get(cfg, "process_route").as_array() {
            if !arr.is_empty() {
                return Ok(arr.clone());
            }
        }
        let process = get_str(cfg, "process")
            .or_else(|| get_str(body, "process_type"))
            .unwrap_or("cnc_milling");
        Ok(vec![json!({
            "process": process,
            "occurrence": 1,
        })])
    }
    fn validate_setup_context(&self, context: &Value) -> Vec<String> {
        if !is_dict(context) {
            return vec!["The process setup context must contain named setup values.".into()];
        }
        vec![]
    }
    fn installed_file_storage_root(&self) -> Option<String> {
        None
    }
}

pub struct DefaultMillingCamHooks;
impl MillingCamHooks for DefaultMillingCamHooks {}

static HOOKS: OnceLock<&'static dyn MillingCamHooks> = OnceLock::new();
static DEFAULT_HOOKS: DefaultMillingCamHooks = DefaultMillingCamHooks;

/// Register a host-platform [`MillingCamHooks`] implementation (call once at startup).
pub fn register_hooks(impl_ref: &'static dyn MillingCamHooks) -> bool {
    HOOKS.set(impl_ref).is_ok()
}

/// Access the active [`MillingCamHooks`] implementation (defaults to [`DefaultMillingCamHooks`]).
#[inline]
pub fn hooks() -> &'static dyn MillingCamHooks {
    HOOKS.get().copied().unwrap_or(&DEFAULT_HOOKS)
}

// ---- Ergonomic free-function wrappers delegating to `hooks()` ----

pub fn milling_shape_state(groups: &[Value], corners: Option<&Value>, config: &Value) -> ScResult<String> {
    hooks().milling_shape_state(groups, corners, config)
}
pub fn make_groups(rows: &[Vec<Value>]) -> ScResult<Vec<Value>> {
    hooks().make_groups(rows)
}
pub fn open_groups(groups: &[Value], config: &Value) -> ScResult<Vec<Value>> {
    hooks().open_groups(groups, config)
}
pub fn part_edm_features(step_sorter: &Value) -> Vec<Value> {
    hooks().part_edm_features(step_sorter)
}
pub fn sharp_corners_chosen(config: &Value) -> bool {
    hooks().sharp_corners_chosen(config)
}
pub fn edm_slots_chosen(config: &Value) -> bool {
    hooks().edm_slots_chosen(config)
}
pub fn route_edm_features(geometry: &Value, node_id: Option<&str>, config: Option<&Value>) -> ScResult<Vec<Value>> {
    hooks().route_edm_features(geometry, node_id, config)
}
pub fn edm_face_names(features: &[Value]) -> HashSet<String> {
    hooks().edm_face_names(features)
}
pub fn edm_face_methods(features: &[Value]) -> IndexMap<String, String> {
    hooks().edm_face_methods(features)
}
pub fn edm_handed_region(region_faces: &[String], features: &[Value]) -> Option<Value> {
    hooks().edm_handed_region(region_faces, features)
}
pub fn edm_is_outside_profile(faces: &HashSet<String>, part: &Value) -> bool {
    hooks().edm_is_outside_profile(faces, part)
}
pub fn is_laser_then_milling(config: &Value) -> bool {
    hooks().is_laser_then_milling(config)
}
pub fn part_through_profile(geometry: &Value, node_id: &str, config: Option<&Value>) -> Option<Value> {
    hooks().part_through_profile(geometry, node_id, config)
}
pub fn laser_stock(block: &Value, bbox: &Value) -> Option<Value> {
    hooks().laser_stock(block, bbox)
}
pub fn filter_residual_operations(
    operations: &[MachiningPlanOperation],
    block: &Value,
    part: &Value,
    blank: &Value,
) -> ScResult<(Vec<MachiningPlanOperation>, IndexSet<String>)> {
    hooks().filter_residual_operations(operations, block, part, blank)
}
pub fn residual_plan(
    plan: MachiningGeometryPlan,
    block: &Value,
    part: &Value,
) -> ScResult<MachiningGeometryPlan> {
    hooks().residual_plan(plan, block, part)
}
pub fn laser_blank_setups(plan: &MachiningGeometryPlan) -> ScResult<Option<Vec<Value>>> {
    hooks().laser_blank_setups(plan)
}
pub fn laser_part_thickness(config: &Value) -> Option<f64> {
    hooks().laser_part_thickness(config)
}
pub fn apply_gas_cut_blank_plan(
    body: &Value,
    node_id: Option<&str>,
    cfg: &Value,
    plan: MachiningGeometryPlan,
) -> ScResult<MachiningGeometryPlan> {
    hooks().apply_gas_cut_blank_plan(body, node_id, cfg, plan)
}
pub fn purchased_blank(cfg: &Value) -> Option<Value> {
    hooks().purchased_blank(cfg)
}
pub fn supplier_lines(blank: Option<&Value>) -> Vec<Value> {
    hooks().supplier_lines(blank)
}
pub fn is_supplier_hole(hole: &Value, lines: &[Value]) -> bool {
    hooks().is_supplier_hole(hole, lines)
}
pub fn blank_at_size(stock: &Value, dims: &Value) -> bool {
    hooks().blank_at_size(stock, dims)
}
pub fn stock_holes(blank: Option<&Value>, origin: &Value) -> Vec<Value> {
    hooks().stock_holes(blank, origin)
}
pub fn part_bends(geometry: &Value, node_id: Option<&str>) -> Value {
    hooks().part_bends(geometry, node_id)
}
pub fn grindable_answer(aspect: &Value, feature_kind: &Value) -> bool {
    hooks().grindable_answer(aspect, feature_kind)
}
pub fn grinding_capability_rows(record: &Value, recorded_on: Option<&Value>) -> ScResult<Vec<Value>> {
    hooks().grinding_capability_rows(record, recorded_on)
}
pub fn grinding_holds_part(record: &Value, part: &Value) -> ScResult<(bool, Option<String>)> {
    hooks().grinding_holds_part(record, part)
}
pub fn grinding_price_values(record: &Value) -> Value {
    hooks().grinding_price_values(record)
}
pub fn relief_facts(geometry_data: &Value) -> Option<Value> {
    hooks().relief_facts(geometry_data)
}
pub fn shaped_ends_message(geometry: Option<&Value>, node_id: &str, config: Option<&Value>) -> Option<String> {
    hooks().shaped_ends_message(geometry, node_id, config)
}
pub fn quote_time_check(quote: &Value, program: &Value) -> ScResult<Option<Value>> {
    hooks().quote_time_check(quote, program)
}
pub fn milling_feature_geometry(preview: &Value, geometry: &Value) -> IndexMap<String, Vec<i64>> {
    hooks().milling_feature_geometry(preview, geometry)
}
pub fn body_snapshot(body: &Value) -> ScResult<Value> {
    hooks().body_snapshot(body)
}
pub fn classifier_routes(classification: &Value) -> ScResult<Option<Vec<Value>>> {
    hooks().classifier_routes(classification)
}
pub fn digest(value: &Value) -> ScResult<String> {
    hooks().digest(value)
}
pub fn operation_face_ids(source: &Value) -> Vec<i64> {
    hooks().operation_face_ids(source)
}
pub fn selected_configuration(body: &Value, node_id: Option<&str>) -> Value {
    hooks().selected_configuration(body, node_id)
}
pub fn review_config_key(
    body: &Value,
    node_id: Option<&str>,
    analysis_revision: &Value,
    cutters: &Value,
    lathe_run: &Value,
    legacy: Option<bool>,
) -> ScResult<String> {
    hooks().review_config_key(body, node_id, analysis_revision, cutters, lathe_run, legacy)
}
pub fn process_input_signature(body: &Value, cfg: &Value, node_id: Option<&str>) -> ScResult<String> {
    hooks().process_input_signature(body, cfg, node_id)
}
pub fn process_occurrences(body: &Value, cfg: &Value, node_id: Option<&str>) -> ScResult<Vec<Value>> {
    hooks().process_occurrences(body, cfg, node_id)
}
pub fn validate_setup_context(context: &Value) -> Vec<String> {
    hooks().validate_setup_context(context)
}
pub fn installed_file_storage_root() -> Option<String> {
    hooks().installed_file_storage_root()
}
