//! 1:1 Rust port of `backend/app/services/machining_plan.py` (3734 lines, 72 functions in the scope).
//! Reference: Python as merged into claude/rust-modules. Keep the Python function names and their order.
//! Each function has the marker `// py: <file>::<qualname> @ <sha12>` (rust/tools/milling_ledger.py).
//!
//! Port notes:
//! - A `Body` is a dict `Value` with the keys `id`, `geometry_data`, `bounding_box`, `material` and `process_type`
//!   (Python reads the SQLAlchemy model and gives its data to Rust).
//! - The planning cutters are `OwnedCutters` (`milling_hole_methods`): a plain Python list is `OwnedCutters` with a
//!   None `context`.
//! - Python `id(hole)` keys are the addresses of the hole values in one list that does not change (`hole_id`).
//! - Where Python calls `.get` on a value that is no dict (an AttributeError in Python), the port reads None.
//! - The private constants `FACES`, `OPPOSITE` and the method names of `milling_hole_methods` are copies of the
//!   Python constants of those modules (their Rust modules have no constants yet).
#![allow(unused, non_snake_case, non_camel_case_types, dead_code, clippy::all)]

mod build;
mod geometry;

use std::collections::HashMap;

use crate::milling_corners::RestRadii;
use crate::milling_hole_methods::{OwnedCutters, Reach};
use crate::shared::prelude::*;


pub const SMALL_CNC_HOLE_REVIEW_MM: f64 = 0.5;
pub const CNC_STOCK_ALLOWANCE_MM: f64 = 2.0;
pub const PLAN_VERSION: &str = "machining-geometry-plan-v36";
pub const PROFILE_OVERLAP_MM: f64 = 0.5;
pub const TWO_SIDED_OVERLAP_MM: f64 = 0.5;
pub const TURNED_AXIS_KEY: &str = "turned_axis";
pub const AFTER_TURNING_KEY: &str = "milling_after_turning";
pub const TWO_SIDED_STEPDOWN_MM: f64 = 5.0;
pub const DEFAULT_PRESS_BRAKE_MACHINE_ID: &str = "default_110t_3m_press_brake";
pub const DEFAULT_PRESS_BRAKE_TOOL_ID: &str = "default_air_bend_v_die";
pub const DEFAULT_PRESS_BRAKE_PUNCH_ID: &str = "default_88deg_r1_punch";
pub const DEFAULT_PRESS_BRAKE_DIE_V_OPENING_MM: f64 = 16.0;
pub const DEFAULT_PRESS_BRAKE_FINGER_WIDTH_MM: f64 = 35.0;
pub const DEFAULT_PRESS_BRAKE_FINGER_SPACING_MM: f64 = 180.0;
pub const DEFAULT_SHEET_K_FACTOR: f64 = 0.33;
pub const SHAPE_CRITICAL_FEATURE_BUCKETS: &[&str] = &[
    "pockets",
    "slots",
    "profiles",
    "raised_profiles",
    "planar_steps",
    "cylindrical_grooves",
    "side_bores",
    "counterbores",
    "milling_contours",
    "milling_slots",
];
pub const SHAPE_CRITICAL_FEATURE_TYPES: &[&str] = &[
    "pocket",
    "slot",
    "outer_profile",
    "raised_profile",
    "planar_step",
    "semi_cylindrical_groove",
    "side_bore",
    "counterbore",
    "plane",
    "dome",
];
/// The part box is a little larger than its faces (the STEP tolerance): an end face within this distance is at the end.
pub const END_TOLERANCE_MM: f64 = 0.01;
/// The spot cone (B6): 90 % of the hole diameter.
pub const SPOT_DIAMETER_RATIO: f64 = 0.9;
pub const SPOT_STEP_TYPES: &[&str] = &["drill", "side_drill"];
/// SubCAD keeps this radial finish allowance on each side of a pocket wall.
pub const POCKET_FINISH_ALLOWANCE_MM: f64 = 0.1;

/// `milling_setup_plan.FACES`.
pub const FACES: [&str; 6] = [">Z", "<Z", ">X", "<X", ">Y", "<Y"];
/// `milling_hole_methods.DRILL`, `INTERPOLATION`, `MISSING`.
pub const DRILL: &str = "drill";
pub const INTERPOLATION: &str = "circular_interpolation";
pub const MISSING: &str = "missing_tool";
/// `milling_catalogue.WHEN_NEEDED`.
pub const WHEN_NEEDED: &str = "when_needed";
/// `hole_floors.TOLERANCE_MM`.
pub const FLOOR_TOLERANCE_MM: f64 = 0.05;

/// `inventory_valuation.FAMILY_DENSITY` (a copy: the module is not in the port scope).
pub const FAMILY_DENSITY: &[(&str, f64)] = &[
    ("steel", 7.85), ("mild_steel", 7.85), ("carbon_steel", 7.85), ("alloy_steel", 7.85), ("gi", 7.85),
    ("galvanized", 7.85), ("galvanized_steel", 7.85), ("stainless", 8.0), ("stainless_steel", 8.0),
    ("tool_steel", 7.8), ("spring_steel", 7.85), ("cast_iron", 7.2), ("aluminum", 2.7), ("aluminium", 2.7),
    ("brass", 8.5), ("copper", 8.96), ("bronze", 8.8), ("titanium", 4.5), ("magnesium", 1.8), ("zinc", 7.1),
    ("nickel", 8.9),
];

/// The `drill` of `step_parser.METRIC_THREADS` (a copy: the module is not in the port scope).
pub const METRIC_THREAD_DRILLS: &[(&str, f64)] = &[
    ("M2", 1.6), ("M2.5", 2.05), ("M3", 2.5), ("M4", 3.3), ("M5", 4.2), ("M6", 5.0), ("M8", 6.8), ("M10", 8.5),
    ("M12", 10.2), ("M14", 12.0), ("M16", 14.0), ("M20", 17.5), ("M24", 21.0), ("M30", 26.5),
];

// ---- private helpers of the port -------------------------------------------------------------------------------

/// `milling_setup_plan.OPPOSITE[face]` (KeyError for another face).
pub fn opposite(face: &str) -> ScResult<String> {
    Ok(match face {
        ">Z" => "<Z".to_string(),
        "<Z" => ">Z".to_string(),
        ">X" => "<X".to_string(),
        "<X" => ">X".to_string(),
        ">Y" => "<Y".to_string(),
        "<Y" => ">Y".to_string(),
        other => {
            if let Some(opp) = crate::milling_setup_frame::opposite_indexed_face(other) {
                return Ok(opp);
            }
            return Err(ScError::key_error(py_repr(&json!(other))));
        }
    })
}

pub fn is_face(face: &str) -> bool {
    FACES.contains(&face) || crate::milling_setup_frame::is_indexed_face(face)
}

/// `dims[key]` of a dims dict that this module made (all keys are numbers).
pub fn dk(dims: &Value, key: &str) -> f64 {
    get(dims, key).as_f64().unwrap_or(0.0)
}

/// `d[key]` (KeyError when the key is missing).
pub fn item<'a>(d: &'a Value, key: &str) -> ScResult<&'a Value> {
    match d {
        Value::Object(map) => map.get(key).ok_or_else(|| ScError::key_error(py_repr(&json!(key)))),
        _ => Err(ScError::type_error(format!("{} object is not subscriptable", py_repr(d)))),
    }
}

/// `float(d[key])`.
pub fn fitem(d: &Value, key: &str) -> ScResult<f64> {
    py_float(item(d, key)?)
}

/// `str(d.get(key) or default)`.
pub fn str_or(d: &Value, key: &str, default: &str) -> String {
    let v = get(d, key);
    if truthy(v) {
        py_str(v)
    } else {
        default.to_string()
    }
}

/// `x or y` on two values, as an owned value.
pub fn or_v(a: &Value, b: Value) -> Value {
    if truthy(a) {
        a.clone()
    } else {
        b
    }
}

/// `Value` of an optional float (None for None).
pub fn opt_f(x: Option<f64>) -> Value {
    x.map(num_f).unwrap_or(Value::Null)
}

/// `{**a, k: v, ...}`.
pub fn merged(base: &Value, pairs: Vec<(&str, Value)>) -> Value {
    let mut map = as_dict(base).cloned().unwrap_or_default();
    for (k, v) in pairs {
        map.insert(k.to_string(), v);
    }
    Value::Object(map)
}

/// `d[key] = value` on a dict value.
pub fn set(d: &mut Value, key: &str, value: Value) {
    if let Value::Object(map) = d {
        map.insert(key.to_string(), value);
    }
}

/// The identity of a value in a list that does not change (Python `id(...)`).
pub fn hole_id(v: &Value) -> usize {
    v as *const Value as usize
}

/// An owned Python `reach` value: a number (or None), or a function of the cutter (the `LocalReach` of `build`).
/// `as_reach` lends it as the `milling_hole_methods.Reach` argument.
#[derive(Clone)]
pub enum OwnedReach<'a> {
    Num(Option<f64>),
    Func(std::rc::Rc<dyn Fn(&Value) -> Option<f64> + 'a>),
}

impl<'a> OwnedReach<'a> {
    pub fn as_reach(&self) -> Reach<'_> {
        match self {
            OwnedReach::Num(value) => Reach::Num(*value),
            OwnedReach::Func(f) => Reach::Func(&**f),
        }
    }
}

/// The `reach` argument of a value that can be None (`reach=None`).
pub fn reach_of<'b>(reach: Option<&'b OwnedReach<'_>>) -> Reach<'b> {
    match reach {
        Some(r) => r.as_reach(),
        None => Reach::Num(None),
    }
}

/// The plan operations of a module that gives them as their `to_dict()` values.
pub fn operations_of(values: Vec<Value>) -> ScResult<Vec<MachiningPlanOperation>> {
    values.iter().map(MachiningPlanOperation::from_dict).collect()
}

/// The plan operations as their `to_dict()` values, for a module that reads them as dicts.
pub fn operation_dicts(operations: &[MachiningPlanOperation]) -> Vec<Value> {
    operations.iter().map(|operation| operation.to_dict()).collect()
}

/// `dims` as the float dict of a module that takes `dict[str, float]` (each value that is a number).
pub fn float_dims(dims: &Value) -> IndexMap<String, f64> {
    as_dict(dims)
        .map(|map| map.iter().filter_map(|(key, value)| value.as_f64().map(|x| (key.clone(), x))).collect())
        .unwrap_or_default()
}

/// `None` for a JSON null (`d.get(key)` that is None), else the value.
pub fn non_null(value: &Value) -> Option<&Value> {
    if value.is_null() { None } else { Some(value) }
}

/// A plain list of cutters as `OwnedCutters` (no `not_assembled`, a None `context`).
pub fn plain_cutters(items: Vec<Value>) -> OwnedCutters {
    OwnedCutters { items, not_assembled: vec![], context: None }
}

/// `round(x, n)` as a JSON float.
pub fn rnd(x: f64, n: i32) -> Value {
    num_f(py_round(x, n))
}

fn plural(count: usize) -> &'static str {
    if count != 1 {
        "s"
    } else {
        ""
    }
}

// ---- dataclasses -----------------------------------------------------------------------------------------------

/// `@dataclass MachiningPlanOperation`.
#[derive(Debug, Clone)]
pub struct MachiningPlanOperation {
    pub id: String,
    pub sequence: i64,
    pub operation_type: String,
    pub label: String,
    pub description: String,
    pub params: Value,
    pub route_step_id: String,
    pub status: String,
    pub confidence: String,
    pub feature_ids: Vec<String>,
    pub coverage_note: Value,
    pub preview_mode: String,
    pub geometry_source: String,
    pub can_affect_final_shape: bool,
    pub validation_status: String,
    pub sub_operations: Vec<Value>,
}

impl MachiningPlanOperation {
    /// The dataclass constructor with its defaults (route_step_id "cnc_milling_route_summary", status "ready",
    /// confidence "inferred", no feature ids, no coverage note, preview_mode "approximate", geometry_source
    /// "inferred_geometry", can_affect_final_shape True, validation_status "not_run", no sub-operations).
    pub fn new(id: impl Into<String>, sequence: i64, operation_type: impl Into<String>, label: impl Into<String>,
               description: impl Into<String>, params: Value) -> Self {
        MachiningPlanOperation {
            id: id.into(),
            sequence,
            operation_type: operation_type.into(),
            label: label.into(),
            description: description.into(),
            params,
            route_step_id: "cnc_milling_route_summary".into(),
            status: "ready".into(),
            confidence: "inferred".into(),
            feature_ids: vec![],
            coverage_note: Value::Null,
            preview_mode: "approximate".into(),
            geometry_source: "inferred_geometry".into(),
            can_affect_final_shape: true,
            validation_status: "not_run".into(),
            sub_operations: vec![],
        }
    }

    // py: backend/app/services/machining_plan.py::MachiningPlanOperation.to_dict @ f5a8c002ed77
    pub fn to_dict(&self) -> Value {
        let mut payload = JsonMap::new();
        payload.insert("id".into(), json!(self.id));
        payload.insert("sequence".into(), json!(self.sequence));
        payload.insert("route_step_id".into(), json!(self.route_step_id));
        payload.insert("label".into(), json!(self.label));
        payload.insert("description".into(), json!(self.description));
        payload.insert("operation_type".into(), json!(self.operation_type));
        payload.insert("status".into(), json!(self.status));
        payload.insert("confidence".into(), json!(self.confidence));
        payload.insert("preview_mode".into(), json!(self.preview_mode));
        payload.insert("geometry_source".into(), json!(self.geometry_source));
        payload.insert("can_affect_final_shape".into(), json!(self.can_affect_final_shape));
        payload.insert("validation_status".into(), json!(self.validation_status));
        payload.insert("feature_ids".into(), json!(self.feature_ids));
        payload.insert("params".into(), self.params.clone());
        if !self.sub_operations.is_empty() {
            payload.insert("sub_operations".into(), Value::Array(self.sub_operations.clone()));
        }
        if truthy(&self.coverage_note) {
            payload.insert("coverage_note".into(), self.coverage_note.clone());
        }
        Value::Object(payload)
    }

    // py: backend/app/services/machining_plan.py::MachiningPlanOperation.from_dict @ b9e4e29826d8
    /// The operation of a stored plan (`to_dict`); a field that an older plan did not write gets its default.
    /// Port note: a stored str field that is no str is kept as its `str()`, and `feature_ids` items as their `str()`.
    pub fn from_dict(data: &Value) -> ScResult<Self> {
        let params = get(data, "params");
        let mut op = MachiningPlanOperation::new(
            py_str(item(data, "id")?),
            py_int_of(or(get(data, "sequence"), &json!(0)))?,
            str_or(data, "operation_type", ""),
            str_or(data, "label", ""),
            str_or(data, "description", ""),
            if truthy(params) { Value::Object(as_dict(params).cloned().unwrap_or_default()) } else { json!({}) },
        );
        let present = |name: &str| !get(data, name).is_null();
        if present("route_step_id") {
            op.route_step_id = py_str(get(data, "route_step_id"));
        }
        if present("status") {
            op.status = py_str(get(data, "status"));
        }
        if present("confidence") {
            op.confidence = py_str(get(data, "confidence"));
        }
        if present("feature_ids") {
            op.feature_ids = as_list(get(data, "feature_ids")).iter().map(py_str).collect();
        }
        if present("coverage_note") {
            op.coverage_note = get(data, "coverage_note").clone();
        }
        if present("preview_mode") {
            op.preview_mode = py_str(get(data, "preview_mode"));
        }
        if present("geometry_source") {
            op.geometry_source = py_str(get(data, "geometry_source"));
        }
        if present("can_affect_final_shape") {
            op.can_affect_final_shape = truthy(get(data, "can_affect_final_shape"));
        }
        if present("validation_status") {
            op.validation_status = py_str(get(data, "validation_status"));
        }
        if present("sub_operations") {
            op.sub_operations = as_list(get(data, "sub_operations")).to_vec();
        }
        Ok(op)
    }
}

/// `@dataclass MachiningGeometryPlan`.
#[derive(Debug, Clone)]
pub struct MachiningGeometryPlan {
    pub status: String,
    pub message: String,
    pub body_id: String,
    pub node_id: Value,
    pub stock: Value,
    pub finished_envelope: Value,
    pub operations: Vec<MachiningPlanOperation>,
    pub limitations: Vec<Value>,
    pub coverage: Value,
    pub units: String,
    pub version: String,
}

impl MachiningGeometryPlan {
    /// The dataclass constructor with its defaults (no limitations, an empty coverage, units "mm", PLAN_VERSION).
    pub fn new(status: impl Into<String>, message: impl Into<String>, body_id: impl Into<String>, node_id: Value,
               stock: Value, finished_envelope: Value, operations: Vec<MachiningPlanOperation>) -> Self {
        MachiningGeometryPlan {
            status: status.into(),
            message: message.into(),
            body_id: body_id.into(),
            node_id,
            stock,
            finished_envelope,
            operations,
            limitations: vec![],
            coverage: json!({}),
            units: "mm".into(),
            version: PLAN_VERSION.into(),
        }
    }

    // py: backend/app/services/machining_plan.py::MachiningGeometryPlan.to_dict @ 34bbf25fa704
    pub fn to_dict(&self) -> Value {
        let mut out = JsonMap::new();
        out.insert("status".into(), json!(self.status));
        out.insert("message".into(), json!(self.message));
        out.insert("body_id".into(), json!(self.body_id));
        out.insert("node_id".into(), self.node_id.clone());
        out.insert("units".into(), json!(self.units));
        out.insert("version".into(), json!(self.version));
        out.insert("stock".into(), self.stock.clone());
        out.insert("finished_envelope".into(), self.finished_envelope.clone());
        out.insert("operations".into(), Value::Array(self.operations.iter().map(|op| op.to_dict()).collect()));
        out.insert("limitations".into(), Value::Array(self.limitations.clone()));
        out.insert("coverage".into(), self.coverage.clone());
        Value::Object(out)
    }

    // py: backend/app/services/machining_plan.py::MachiningGeometryPlan.signature @ a86556f6f491
    pub fn signature(&self) -> String {
        let encoded = py_json_dumps(&self.to_dict(), true, None, true);
        sc_py::py_sha256_hex(encoded.as_bytes())[..16].to_string()
    }

    // py: backend/app/services/machining_plan.py::MachiningGeometryPlan.from_dict @ 308cf17a81fb
    /// The plan of a stored machining review (`geometry_plan`, `to_dict`). A field that an older plan did not write
    /// gets its default.
    pub fn from_dict(data: &Value) -> ScResult<Self> {
        let dict_of = |key: &str| {
            let v = get(data, key);
            if truthy(v) { Value::Object(as_dict(v).cloned().unwrap_or_default()) } else { json!({}) }
        };
        let mut operations = vec![];
        for item in items_if_list(get(data, "operations")) {
            if is_dict(item) && truthy(get(item, "id")) {
                operations.push(MachiningPlanOperation::from_dict(item)?);
            }
        }
        let mut plan = MachiningGeometryPlan::new(
            str_or(data, "status", ""),
            str_or(data, "message", ""),
            str_or(data, "body_id", ""),
            get(data, "node_id").clone(),
            dict_of("stock"),
            dict_of("finished_envelope"),
            operations,
        );
        plan.limitations = as_list(get(data, "limitations")).to_vec();
        plan.coverage = dict_of("coverage");
        plan.units = str_or(data, "units", "mm");
        plan.version = str_or(data, "version", PLAN_VERSION);
        Ok(plan)
    }
}

// ---- module functions ------------------------------------------------------------------------------------------

// py: backend/app/services/machining_plan.py::side_bore_rough_diameter @ 2d6f68fa5129
/// The rough bore of a milled side bore: 12 % of the diameter, at most 2 mm, left for the finish bore.
pub fn side_bore_rough_diameter(diameter: f64) -> f64 {
    py_max2(diameter * 0.88, diameter - 2.0)
}

// py: backend/app/services/machining_plan.py::_number @ 0e517b90004b
pub fn _number(value: &Value) -> Option<f64> {
    if value.is_null() {
        return None;
    }
    py_float(value).ok()
}

// py: backend/app/services/machining_plan.py::_grip_band @ 3924b96a6721
/// The height under the deepest cut at the vise jaws that a Z setup of this stock keeps.
pub fn _grip_band(stock: &Value, cutters: Option<&OwnedCutters>) -> ScResult<f64> {
    let context = cutters.and_then(|c| c.context.as_ref()).filter(|c| truthy(c)).cloned().unwrap_or_else(|| json!({}));
    crate::milling_placement::vise_grip_band(
        (fitem(stock, "length")?, fitem(stock, "width")?),
        fitem(stock, "height")?,
        as_list(get(&context, "vises")),
        get(&context, "rates"),
    )
}

// py: backend/app/services/machining_plan.py::_opposite_face @ 404a9fcf00fb
pub fn _opposite_face(face: &str) -> ScResult<String> {
    opposite(face)
}

// py: backend/app/services/machining_plan.py::_bottom_pocket_payload @ 540c6bde94f1
/// A top pocket payload moved to the <Z setup: the depth is measured from the bottom face.
pub fn _bottom_pocket_payload(payload: &Value, depth: f64) -> Value {
    merged(payload, vec![("face_selector", json!("<Z")), ("depth", num_f(py_max2(depth, 0.1)))])
}

// py: backend/app/services/machining_plan.py::_int @ c995fd9b774c
pub fn _int(value: &Value) -> ScResult<i64> {
    if value.is_null() {
        return Ok(0);
    }
    match py_int_of(value) {
        Ok(v) => Ok(v),
        Err(e) if matches!(e.py_type(), "TypeError" | "ValueError") => Ok(0),
        Err(e) => Err(e),
    }
}

// py: backend/app/services/machining_plan.py::_press_brake_axis_rotation_deg @ 5f731965810c
pub fn _press_brake_axis_rotation_deg(axis: &str) -> i64 {
    let normalized = sc_py::py_upper(axis);
    if normalized == "X" {
        return 0;
    }
    if normalized == "Y" {
        return 90;
    }
    0
}

// py: backend/app/services/machining_plan.py::_press_brake_finger_positions @ 7697377d32da
pub fn _press_brake_finger_positions(bend: &Value, position: f64, bend_length: Option<f64>) -> Vec<Value> {
    let length = or_num(
        or_num(or_num(bend_length, _number(get(bend, "length"))), _number(get(bend, "length_mm"))),
        Some(DEFAULT_PRESS_BRAKE_FINGER_SPACING_MM),
    )
    .unwrap();
    let mut half_span = py_min2(
        py_max2(length * 0.3, DEFAULT_PRESS_BRAKE_FINGER_SPACING_MM / 2.0),
        py_max2(length / 2.0 - DEFAULT_PRESS_BRAKE_FINGER_WIDTH_MM, DEFAULT_PRESS_BRAKE_FINGER_WIDTH_MM),
    );
    if !num_truthy(Some(length)) || length < DEFAULT_PRESS_BRAKE_FINGER_WIDTH_MM * 3.0 {
        half_span = DEFAULT_PRESS_BRAKE_FINGER_WIDTH_MM;
    }
    vec![
        json!({"id": "left_default_finger", "offset_along_bend_mm": rnd(-half_span, 3), "x_target_mm": rnd(position, 3), "source": "solver_inferred"}),
        json!({"id": "right_default_finger", "offset_along_bend_mm": rnd(half_span, 3), "x_target_mm": rnd(position, 3), "source": "solver_inferred"}),
    ]
}

// py: backend/app/services/machining_plan.py::_enrich_press_brake_bend_params @ f435ae9a1b9f
pub fn _enrich_press_brake_bend_params(bend: &Value, sequence: i64) -> ScResult<Value> {
    let g = |k: &str| get(bend, k);
    let axis = str_or(bend, "axis", "Y");
    let position = or_num(_number(or(g("position"), g("bend_position"))), Some(0.0)).unwrap();
    let angle = or_num(_number(or(g("angle"), g("angle_deg"))), Some(90.0)).unwrap();
    let side = py_str(or(or(g("side"), g("moving_side")), &json!("negative")));
    let radius = or_num(_number(or(g("radius"), g("inside_radius_mm"))), Some(1.0)).unwrap();
    let bend_length = or_num(
        or_num(or_num(_number(g("bend_length")), _number(g("bend_length_mm"))), _number(g("length"))),
        _number(g("length_mm")),
    );
    let rotation_deg = _number(g("rotation_deg"));
    let support_required = g("support_required");
    let mut enriched = JsonMap::new();
    enriched.insert("axis".into(), json!(axis));
    enriched.insert("position".into(), num_f(position));
    enriched.insert("angle".into(), num_f(angle));
    enriched.insert("side".into(), json!(side));
    enriched.insert("radius".into(), num_f(radius));
    enriched.insert("axis_z".into(), opt_f(_number(g("axis_z"))));
    enriched.insert("tooling".into(), json!(str_or(bend, "tooling", "air_bend_v_die")));
    enriched.insert("machine_id".into(), or_v(g("machine_id"), json!(DEFAULT_PRESS_BRAKE_MACHINE_ID)));
    enriched.insert("tool_id".into(), or_v(g("tool_id"), json!(DEFAULT_PRESS_BRAKE_TOOL_ID)));
    enriched.insert("punch_id".into(), or_v(g("punch_id"), json!(DEFAULT_PRESS_BRAKE_PUNCH_ID)));
    enriched.insert(
        "die_v_opening".into(),
        num_f(or_num(_number(or(g("die_v_opening"), g("die_v_opening_mm"))), Some(DEFAULT_PRESS_BRAKE_DIE_V_OPENING_MM)).unwrap()),
    );
    enriched.insert(
        "backgauge_target".into(),
        if !g("backgauge_target").is_null() {
            g("backgauge_target").clone()
        } else {
            json!({"x_mm": rnd(position.abs(), 3), "face": "fixed_flange", "source": "solver_inferred"})
        },
    );
    enriched.insert(
        "backgauge_finger_positions".into(),
        or_v(g("backgauge_finger_positions"), Value::Array(_press_brake_finger_positions(bend, position.abs(), bend_length))),
    );
    enriched.insert("operator_face".into(), or_v(g("operator_face"), json!("front")));
    enriched.insert("insertion_side".into(), or_v(g("insertion_side"), json!("front")));
    enriched.insert("bend_order".into(), json!(_int(or(g("bend_order"), &json!(sequence)))?));
    enriched.insert("flip_required".into(), json!(truthy(g("flip_required"))));
    enriched.insert(
        "rotation_deg".into(),
        json!(match rotation_deg {
            Some(r) => py_int(r)?,
            None => _press_brake_axis_rotation_deg(&axis),
        }),
    );
    enriched.insert(
        "support_required".into(),
        json!(if !support_required.is_null() {
            truthy(support_required)
        } else {
            num_truthy(bend_length) && bend_length.unwrap() > 900.0
        }),
    );
    let explicit_moving_side = sc_py::py_lower(&str_or(bend, "moving_side", ""));
    if explicit_moving_side == "positive" || explicit_moving_side == "negative" {
        // SubCAD's `side` is the moving side.
        enriched.insert("side".into(), json!(explicit_moving_side));
    }
    let rich_passthrough = [
        "bend_id",
        "bend_length",
        "bend_length_mm",
        "length",
        "length_mm",
        "bend_zone_width",
        "bend_zone_width_mm",
        "fixed_side",
        "moving_side",
        "flange_length",
        "flange_length_mm",
    ];
    for key in rich_passthrough {
        if !g(key).is_null() {
            enriched.insert(key.into(), g(key).clone());
        }
    }
    let mut field_sources = JsonMap::new();
    for key in enriched.keys() {
        if key == "field_sources" {
            continue;
        }
        let source = if !g(key).is_null()
            || (key == "die_v_opening" && (!g("die_v_opening").is_null() || !g("die_v_opening_mm").is_null()))
        {
            "input_geometry"
        } else if ["machine_id", "tool_id", "punch_id", "die_v_opening", "tooling"].contains(&key.as_str()) {
            "catalog_selected"
        } else if [
            "backgauge_target",
            "backgauge_finger_positions",
            "operator_face",
            "insertion_side",
            "bend_order",
            "flip_required",
            "rotation_deg",
            "support_required",
        ]
        .contains(&key.as_str())
        {
            "solver_inferred"
        } else {
            "default_assumption"
        };
        field_sources.insert(key.clone(), json!(source));
    }
    if let Some(existing) = as_dict(g("field_sources")) {
        for (k, v) in existing {
            field_sources.insert(k.clone(), v.clone());
        }
    }
    enriched.insert("field_sources".into(), Value::Object(field_sources));
    Ok(Value::Object(enriched))
}

// py: backend/app/services/machining_plan.py::_bbox_value @ 41b44c592dac
pub fn _bbox_value(bbox: &Value, key: &str) -> Option<f64> {
    _number(get(bbox, key))
}

// py: backend/app/services/machining_plan.py::_bbox_dims @ d5cc1c0a2a23
pub fn _bbox_dims(bbox: &Value) -> Option<Value> {
    let x_min = _bbox_value(bbox, "x_min")?;
    let x_max = _bbox_value(bbox, "x_max")?;
    let y_min = _bbox_value(bbox, "y_min")?;
    let y_max = _bbox_value(bbox, "y_max")?;
    let z_min = _bbox_value(bbox, "z_min")?;
    let z_max = _bbox_value(bbox, "z_max")?;
    Some(json!({
        "x_min": num_f(x_min),
        "x_max": num_f(x_max),
        "y_min": num_f(y_min),
        "y_max": num_f(y_max),
        "z_min": num_f(z_min),
        "z_max": num_f(z_max),
        "length": num_f(py_max2(x_max - x_min, 0.1)),
        "width": num_f(py_max2(y_max - y_min, 0.1)),
        "height": num_f(py_max2(z_max - z_min, 0.1)),
        "x_center": num_f((x_min + x_max) / 2.0),
        "y_center": num_f((y_min + y_max) / 2.0),
        "z_center": num_f((z_min + z_max) / 2.0),
    }))
}

/// `low, high = (feature.get("through_range_mm") or [None, None])[:2]` (ValueError for fewer than two values).
fn through_range(feature: &Value) -> ScResult<(Value, Value)> {
    let raw = get(feature, "through_range_mm");
    let items: Vec<Value> = if truthy(raw) {
        match raw {
            Value::Array(a) => a.iter().take(2).cloned().collect(),
            _ => return Err(ScError::type_error("through_range_mm is not subscriptable")),
        }
    } else {
        vec![Value::Null, Value::Null]
    };
    if items.len() < 2 {
        return Err(ScError::value_error(format!(
            "not enough values to unpack (expected 2, got {})",
            items.len()
        )));
    }
    Ok((items[0].clone(), items[1].clone()))
}

// py: backend/app/services/machining_plan.py::_two_sided_pocket @ b9ee258cda33
/// The two halves of an opening through the part that no end mill cuts from one side (#878).
pub fn _two_sided_pocket(feature: &Value, payload: &Value, dims: &Value, cutters: Option<&OwnedCutters>)
    -> ScResult<Option<(Value, Value)>> {
    let (low, high) = through_range(feature)?;
    let (low, high) = (_number(&low), _number(&high));
    let face = str_or(payload, "face_selector", "");
    let cutters = match cutters {
        Some(c) => c,
        None => return Ok(None),
    };
    let (low, high) = match (low, high) {
        (Some(l), Some(h)) if truthy(get(feature, "through")) && h > l && is_face(&face) => (l, h),
        _ => return Ok(None),
    };
    let length = high - low;
    let narrow = py_min2(fitem(payload, "length")?, fitem(payload, "width")?);
    let half = crate::milling_end_mill_rule::two_sided_depth(
        length,
        Some(&cutters.items),
        crate::milling_end_mill_rule::pocket_width(Some(narrow), false),
        TWO_SIDED_OVERLAP_MM,
    );
    if half >= length - 1e-6 {
        return Ok(None);
    }
    let middle = (low + high) / 2.0;
    let mut halves = vec![];
    for side in [face.clone(), _opposite_face(&face)?] {
        let floor = if side.starts_with('>') { middle - TWO_SIDED_OVERLAP_MM } else { middle + TWO_SIDED_OVERLAP_MM };
        let through = _through_feature(feature, &side)?;
        let built = _structured_planar_feature_payload(&merged(&through, vec![("floor_coordinate_mm", num_f(floor))]), dims)?;
        let built = match built {
            Some(b) if truthy(&b) => b,
            _ => return Ok(None),
        };
        halves.push(merged(&built, vec![("depth", num_f(half)), ("two_sided", json!(true))]));
    }
    let second = halves.pop().unwrap();
    let first = halves.pop().unwrap();
    Ok(Some((first, second)))
}

// py: backend/app/services/machining_plan.py::_second_side @ ae9565484cf9
/// The second half of a two-sided through pocket or slot (`_two_sided_pocket`): its step from the opposite face and
/// its rest passes; the first half's step gets "(first half)" in its label. `payload` is changed in place by the rest
/// passes, as the Python dict is.
pub fn _second_side(operations: &mut Vec<MachiningPlanOperation>, base_id: &str, feature: &Value,
                    payload: Option<&mut Value>, cutters: Option<&OwnedCutters>, rest_pocket_ids: &RestRadii,
                    planes: Option<&[Value]>, dims: Option<&Value>, faces: Option<&Value>)
    -> ScResult<Vec<MachiningPlanOperation>> {
    let payload = match payload {
        Some(p) if truthy(p) => p,
        _ => return Ok(vec![]),
    };
    let first = operations
        .iter_mut()
        .find(|operation| operation.id == base_id)
        .ok_or_else(|| ScError::StopIteration(String::new()))?;
    first.label = format!("{} (first half)", first.label);
    let mut second = MachiningPlanOperation::new(
        format!("{base_id}_second_side"),
        first.sequence,
        first.operation_type.clone(),
        first.label.replace("(first half)", "(second half)"),
        "Cut the other half of the opening from the opposite face: no end mill cuts its whole wall.",
        Value::Null,
    );
    second.confidence = first.confidence.clone();
    second.feature_ids = first.feature_ids.clone();
    second.coverage_note = first.coverage_note.clone();
    second.preview_mode = first.preview_mode.clone();
    second.geometry_source = first.geometry_source.clone();
    let sequence = first.sequence;
    let rest = _rest_operations(&second.id, sequence, feature, payload, cutters, rest_pocket_ids, planes, dims, faces)?;
    // `params=payload`: the same dict, so the rest passes' change shows in it.
    second.params = payload.clone();
    let mut out = vec![second];
    out.extend(rest);
    Ok(out)
}

// py: backend/app/services/machining_plan.py::_rest_operations @ 9d6f86467239
/// Rest machining of one pocket or slot (#748): after the largest cutter, smaller owned cutters remove what it
/// left; the last one makes the inside corners with its radius (`milling_corners.rest_ladder`). `payload` is changed
/// in place (`max_tool_diameter`), as the Python dict is.
pub fn _rest_operations(base_id: &str, sequence: i64, feature: &Value, payload: &mut Value,
                        cutters: Option<&OwnedCutters>, rest_pocket_ids: &RestRadii, planes: Option<&[Value]>,
                        dims: Option<&Value>, faces: Option<&Value>) -> ScResult<Vec<MachiningPlanOperation>> {
    let pocket_id = str_or(feature, "id", "");
    let cutters = match cutters {
        Some(c) if truthy(get(payload, "profile")) && rest_pocket_ids.items.contains_key(&pocket_id) => c,
        _ => return Ok(vec![]),
    };
    // The first cutter passes every island gap (`island_gap_limit`); the ladder starts at or below it.
    let islands = or_v(get(payload, "islands"), json!([]));
    let cap = island_gap_limit(item(payload, "profile")?, &islands)?;
    let local = crate::milling_corners::pocket_reach_for_part(
        payload,
        None,
        planes.map(|planes| planes.to_vec()),
        dims.cloned(),
        faces.map(|faces| as_list(faces).to_vec()),
    )?;
    let reach = match &local {
        Some(local) => crate::milling_corners::Reach::Local(&**local),
        None => crate::milling_corners::Reach::No,
    };
    let region = crate::milling_corners::profile_region(get(payload, "profile"), None, get(payload, "islands").as_array().map(|a| a.as_slice()))?;
    let ladder = crate::milling_corners::rest_ladder(
        payload,
        &cutters.items,
        rest_pocket_ids.items[&pocket_id],
        region.as_ref(),
        rest_pocket_ids.iso.as_deref(),
        cap,
        reach,
    )?;
    if !ladder.is_empty() {
        set(payload, "max_tool_diameter", num_f(ladder[0]));
    } else if let Some(cutter) = crate::milling_corners::step_cutter(payload, &cutters.items, false, reach)?.filter(|c| truthy(c)) {
        // No flat end mill fits for the corners: the cutter of the corner change cuts the pocket (#1493).
        let diameter = fitem(&cutter, "diameter_mm")?;
        set(payload, "max_tool_diameter", num_f(match cap {
            Some(cap) => py_min2(diameter, cap),
            None => diameter,
        }));
    }
    let mut out = vec![];
    for (index, pair) in ladder.windows(2).enumerate() {
        let (previous, diameter) = (pair[0], pair[1]);
        let step = index + 1;
        let mut op = MachiningPlanOperation::new(
            format!("{base_id}_rest_{step:02}"),
            sequence,
            "profile_pocket_exact",
            format!("Clean the corners with the {} mm end mill", fmt_g(diameter)),
            format!("Rest machining: cut the material that the {} mm end mill left in the corners.", fmt_g(previous)),
            merged(payload, vec![
                ("max_tool_diameter", num_f(diameter)),
                ("rest_from_diameter", num_f(previous)),
                ("finish_allowance", json!(0.0)),
            ]),
        );
        op.confidence = str_or(feature, "confidence", "inferred");
        op.feature_ids = vec![pocket_id.clone()];
        op.coverage_note = get(feature, "coverage_note").clone();
        op.preview_mode = "approximate".into();
        op.geometry_source = "brep_profile_loop".into();
        out.push(op);
    }
    Ok(out)
}

fn family_text(v: &Value) -> String {
    sc_py::py_lower(&sc_py::py_strip(&py_str(v), None).replace(' ', "_"))
}

// py: backend/app/services/machining_plan.py::_family_density @ 6162dfb878d9
/// The typical density (g/cm3) of the part's material family, None when the family is not known.
pub fn _family_density(cfg: &Value, body: Option<&Value>) -> Option<f64> {
    let raw = get(cfg, "material_family");
    let mut family = if truthy(raw) { family_text(raw) } else { String::new() };
    if family.is_empty() {
        if let Some(body) = body {
            let empty = json!({});
            let configs = get(or(get(body, "geometry_data"), &empty), "node_configs");
            let mut families: IndexSet<String> = IndexSet::new();
            if let Some(map) = as_dict(configs) {
                for item in map.values() {
                    if is_dict(item) && truthy(get(item, "material_family")) {
                        families.insert(family_text(get(item, "material_family")));
                    }
                }
            }
            family = if families.len() == 1 { families.pop().unwrap() } else { String::new() };
        }
    }
    if let Some((_, value)) = FAMILY_DENSITY.iter().find(|(key, _)| *key == family) {
        return Some(*value);
    }
    FAMILY_DENSITY
        .iter()
        .find(|(key, _)| !family.is_empty() && family.starts_with(key))
        .map(|(_, value)| *value)
}

// py: backend/app/services/machining_plan.py::_material_key @ 7cb580ffe6af
pub fn _material_key(body: &Value, cfg: &Value) -> String {
    let family = sc_py::py_lower(&str_or(cfg, "material_family", "").replace(' ', "_"));
    let grade = sc_py::py_lower(&str_or(cfg, "material_grade", "").replace(' ', "_"));
    if !family.is_empty() && !grade.is_empty() {
        return if grade.starts_with(&format!("{family}_")) { grade } else { format!("{family}_{grade}") };
    }
    if !grade.is_empty() {
        return grade;
    }
    if !family.is_empty() {
        return family;
    }
    sc_py::py_lower(&str_or(body, "material", "aluminum_6061").replace(' ', "_"))
}

// py: backend/app/services/machining_plan.py::_all_holes @ 9d1c0b35f208
pub fn _all_holes(geometry: &Value) -> Vec<Value> {
    as_list(get(geometry, "holes"))
        .iter()
        .filter(|hole| {
            is_dict(hole)
                && num_truthy(_number(get(hole, "diameter")))
                && or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() >= SMALL_CNC_HOLE_REVIEW_MM
                && is_dict(get(hole, "center"))
        })
        .cloned()
        .collect()
}

// py: backend/app/services/machining_plan.py::_is_top_access_hole @ f89846807a11
pub fn _is_top_access_hole(hole: &Value) -> bool {
    let axis = get(hole, "axis");
    if !is_dict(axis) {
        return true;
    }
    match _number(get(axis, "z")) {
        None => true,
        Some(z) => z.abs() >= 0.75,
    }
}

// py: backend/app/services/machining_plan.py::_hole_key @ f6304dfbbbea
pub fn _hole_key(hole: &Value, index: usize) -> String {
    let v = or(get(hole, "id"), get(hole, "face_id"));
    if truthy(v) {
        py_str(v)
    } else {
        format!("hole-{index}")
    }
}

// py: backend/app/services/machining_plan.py::_hole_center_value @ ef28b154008f
pub fn _hole_center_value(hole: &Value, axis: &str) -> Option<f64> {
    let center = get(hole, "center");
    if !is_dict(center) {
        return None;
    }
    _number(get(center, axis))
}

// py: backend/app/services/machining_plan.py::_top_face_coords @ eaefdb630360
pub fn _top_face_coords(hole: &Value, dims: &Value) -> (f64, f64) {
    let center = get(hole, "center");
    let (x, y) = (_number(get(center, "x")), _number(get(center, "y")));
    let cx = x.unwrap_or(dk(dims, "x_center")) - dk(dims, "x_center");
    let cy = y.unwrap_or(dk(dims, "y_center")) - dk(dims, "y_center");
    (cx, cy)
}

// py: backend/app/services/machining_plan.py::_side_face_coords @ c9fe486044a4
pub fn _side_face_coords(hole: &Value, dims: &Value) -> Option<(String, f64, f64)> {
    let center = get(hole, "center");
    let axis = get(hole, "axis");
    let ax = or_num(_number(get(axis, "x")), Some(0.0)).unwrap();
    let ay = or_num(_number(get(axis, "y")), Some(0.0)).unwrap();
    let az = or_num(_number(get(axis, "z")), Some(0.0)).unwrap();
    let x = _number(get(center, "x")).unwrap_or(dk(dims, "x_center"));
    let y = _number(get(center, "y")).unwrap_or(dk(dims, "y_center"));
    let z = _number(get(center, "z")).unwrap_or(dk(dims, "z_center"));
    let max3 = |a: f64, b: f64, c: f64| py_max2(py_max2(a, b), c);
    if ax.abs() >= max3(ay.abs(), az.abs(), 0.35) {
        let selector = if ax >= 0.0 { ">X" } else { "<X" };
        return Some((selector.into(), y - dk(dims, "y_center"), z - dk(dims, "z_center")));
    }
    if ay.abs() >= max3(ax.abs(), az.abs(), 0.35) {
        let selector = if ay >= 0.0 { ">Y" } else { "<Y" };
        return Some((selector.into(), x - dk(dims, "x_center"), z - dk(dims, "z_center")));
    }
    if az.abs() >= max3(ax.abs(), ay.abs(), 0.35) {
        let selector = if az >= 0.0 { ">Z" } else { "<Z" };
        return Some((selector.into(), x - dk(dims, "x_center"), y - dk(dims, "y_center")));
    }
    let distances = [
        ("<X", (x - dk(dims, "x_min")).abs()),
        (">X", (x - dk(dims, "x_max")).abs()),
        ("<Y", (y - dk(dims, "y_min")).abs()),
        (">Y", (y - dk(dims, "y_max")).abs()),
    ];
    let selector = py_min_by_key(distances.iter(), |item| PyFloat(item.1)).unwrap().0;
    if selector == ">X" || selector == "<X" {
        return Some((selector.into(), y - dk(dims, "y_center"), z - dk(dims, "z_center")));
    }
    Some((selector.into(), x - dk(dims, "x_center"), z - dk(dims, "z_center")))
}

// py: backend/app/services/machining_plan.py::_hole_by_id @ 91eb8da2d9ea
pub fn _hole_by_id<'a>(holes: &[&'a Value]) -> IndexMap<String, &'a Value> {
    let mut mapped = IndexMap::new();
    for hole in holes {
        for key in [get(hole, "id"), get(hole, "face_id")] {
            if truthy(key) {
                mapped.insert(py_str(key), *hole);
            }
        }
    }
    mapped
}

// py: backend/app/services/machining_plan.py::_operation_feature_ids @ b9991b217808
pub fn _operation_feature_ids(operation: &MachiningPlanOperation) -> IndexSet<String> {
    let mut ids: IndexSet<String> = operation.feature_ids.iter().filter(|v| !v.is_empty()).cloned().collect();
    let params = &operation.params;
    for collection_key in ["holes", "countersinks", "threads"] {
        for item in items_if_list(get(params, collection_key)) {
            if !is_dict(item) {
                continue;
            }
            for key in ["id", "feature_id", "hole_id", "linked_hole_id", "source_face_id", "source_region_id"] {
                let value = get(item, key);
                if truthy(value) {
                    ids.insert(py_str(value));
                }
            }
        }
    }
    let profile = get(params, "profile");
    if is_dict(profile) {
        for key in ["id", "source_region_id", "source_face_id"] {
            let value = get(profile, key);
            if truthy(value) {
                ids.insert(py_str(value));
            }
        }
    }
    ids
}

// py: backend/app/services/machining_plan.py::_operation_supports_feature_type @ 592610e46442
pub fn _operation_supports_feature_type(operation_type: &str, feature_type: &str, source_bucket: &str) -> bool {
    let is = |set: &[&str]| set.contains(&operation_type);
    if source_bucket == "milling_slots" {
        return operation_type == "slot_mill";
    }
    if source_bucket == "milling_contours" {
        return operation_type == "profile_contour";
    }
    if source_bucket == "holes" || source_bucket == "side_bores" {
        return is(&["drill", "side_drill", "side_bore_rough", "side_bore_finish", "mill_cross_hole", "ream_hole", "fine_bore"]);
    }
    if source_bucket == "threads" {
        return operation_type == "threading";
    }
    if source_bucket == "countersinks" || source_bucket == "counterbores" {
        return operation_type == "countersink";
    }
    if source_bucket == "pockets" || source_bucket == "slots" {
        return is(&["pocket", "profile_pocket", "profile_pocket_exact"]);
    }
    if ["profiles", "raised_profiles", "planar_steps"].contains(&source_bucket) {
        return is(&["profile_pocket", "profile_pocket_exact", "finish_envelope"]);
    }
    if source_bucket == "cylindrical_grooves" || feature_type == "semi_cylindrical_groove" {
        return operation_type == "semi_cylindrical_groove";
    }
    false
}

// py: backend/app/services/machining_plan.py::_operation_can_cover_indirect_shape @ e09d00339648
pub fn _operation_can_cover_indirect_shape(operation: &MachiningPlanOperation, source_bucket: &str) -> bool {
    if ["profiles", "raised_profiles", "planar_steps"].contains(&source_bucket) {
        return operation.can_affect_final_shape
            && operation.preview_mode == "exact"
            && (operation.operation_type == "profile_pocket_exact" || operation.operation_type == "finish_envelope");
    }
    operation.can_affect_final_shape && operation.preview_mode == "exact"
}

// py: backend/app/services/machining_plan.py::_is_shape_critical_feature @ 8472013091d4
pub fn _is_shape_critical_feature(item: &Value) -> bool {
    let source_bucket = str_or(item, "source_bucket", "");
    let feature_type = if truthy(get(item, "type")) { py_str(get(item, "type")) } else { source_bucket.clone() };
    if !get(item, "shape_critical").is_null() {
        return truthy(get(item, "shape_critical"));
    }
    SHAPE_CRITICAL_FEATURE_BUCKETS.contains(&source_bucket.as_str())
        || SHAPE_CRITICAL_FEATURE_TYPES.contains(&feature_type.as_str())
}

// py: backend/app/services/machining_plan.py::_annotate_feature_ledger @ d92afd257270
pub fn _annotate_feature_ledger(ledger: &[Value], operations: &[MachiningPlanOperation])
    -> (Vec<Value>, Value, Vec<Value>) {
    let mut operation_ids_by_feature_id: HashMap<String, Vec<String>> = HashMap::new();
    let mut operation_types_by_feature_id: HashMap<String, IndexSet<String>> = HashMap::new();
    let mut operations_by_id: HashMap<&str, &MachiningPlanOperation> = HashMap::new();
    for operation in operations {
        operations_by_id.insert(operation.id.as_str(), operation);
    }
    for operation in operations {
        for feature_id in _operation_feature_ids(operation) {
            operation_ids_by_feature_id.entry(feature_id.clone()).or_default().push(operation.id.clone());
            operation_types_by_feature_id.entry(feature_id).or_default().insert(operation.operation_type.clone());
        }
    }

    let mut annotated: Vec<Value> = vec![];
    let mut status_counts: IndexMap<String, i64> =
        [("previewed", 0), ("planned_indirect", 0), ("unplanned", 0)].iter().map(|(k, v)| (k.to_string(), *v)).collect();
    let mut unplanned: Vec<Value> = vec![];
    let mut unreliable_shape_features: Vec<Value> = vec![];
    for item in ledger {
        if !is_dict(item) {
            continue;
        }
        let feature_id = str_or(item, "id", "");
        let source_bucket = str_or(item, "source_bucket", "");
        let feature_type = if truthy(get(item, "type")) { py_str(get(item, "type")) } else { source_bucket.clone() };
        let shape_critical = _is_shape_critical_feature(item);
        let mut operation_ids = operation_ids_by_feature_id.get(&feature_id).cloned().unwrap_or_default();
        let mut status = "unplanned";
        let mut note = get(item, "coverage_note").clone();
        if !operation_ids.is_empty() {
            status = "previewed";
        } else {
            let matching: Vec<String> = operations
                .iter()
                .filter(|operation| {
                    _operation_supports_feature_type(&operation.operation_type, &feature_type, &source_bucket)
                        && _operation_can_cover_indirect_shape(operation, &source_bucket)
                })
                .map(|operation| operation.id.clone())
                .collect();
            if !matching.is_empty() && ["profiles", "raised_profiles", "planar_steps"].contains(&source_bucket.as_str()) {
                status = "planned_indirect";
                operation_ids = matching.into_iter().take(2).collect();
                note = or_v(&note, json!("Previewed through a broader profile/envelope operation rather than a one-to-one feature cut."));
            }
        }

        let shape_preview_reliable = !shape_critical
            || operation_ids.iter().any(|operation_id| {
                operations_by_id
                    .get(operation_id.as_str())
                    .map(|operation| _operation_can_cover_indirect_shape(operation, &source_bucket))
                    .unwrap_or(false)
            });
        *status_counts.entry(status.to_string()).or_insert(0) += 1;
        if status == "unplanned" {
            unplanned.push(json!({
                "id": feature_id,
                "source_bucket": source_bucket,
                "type": feature_type,
                "access_side": get(item, "access_side"),
                "dimensions": or_v(get(item, "dimensions"), json!({})),
                "center": get(item, "center"),
                "shape_critical": shape_critical,
                "reason": _unplanned_feature_reason(item, &operation_types_by_feature_id),
            }));
        }
        if shape_critical && !shape_preview_reliable {
            unreliable_shape_features.push(json!({
                "id": feature_id,
                "source_bucket": source_bucket,
                "type": feature_type,
                "access_side": get(item, "access_side"),
                "dimensions": or_v(get(item, "dimensions"), json!({})),
                "center": get(item, "center"),
                "preview_status": status,
                "preview_operation_ids": operation_ids,
                "reason": if status == "unplanned" {
                    _unplanned_feature_reason(item, &operation_types_by_feature_id)
                } else {
                    "Shape-critical feature is only covered by approximate or non-final-shape preview operation(s).".to_string()
                },
            }));
        }

        let unmapped_reason = if status == "unplanned" && !unplanned.is_empty() {
            get(unplanned.last().unwrap(), "reason").clone()
        } else {
            Value::Null
        };
        annotated.push(merged(item, vec![
            ("preview_status", json!(status)),
            ("preview_operation_ids", json!(operation_ids)),
            ("coverage_note", note),
            ("shape_critical", json!(shape_critical)),
            ("shape_preview_reliable", json!(shape_preview_reliable)),
            ("unmapped_reason", unmapped_reason),
        ]));
    }

    let total = annotated.len();
    let unplanned_shape_features: Vec<Value> =
        unplanned.iter().filter(|item| truthy(get(item, "shape_critical"))).cloned().collect();
    let count = |k: &str| *status_counts.get(k).unwrap_or(&0);
    let summary = json!({
        "total_feature_count": total,
        "previewed_feature_count": count("previewed"),
        "planned_indirect_feature_count": count("planned_indirect"),
        "unplanned_feature_count": count("unplanned"),
        "unplanned_shape_feature_count": unplanned_shape_features.len(),
        "unreliable_shape_feature_count": unreliable_shape_features.len(),
        "previewed_ratio": if total > 0 {
            rnd((count("previewed") + count("planned_indirect")) as f64 / total as f64, 4)
        } else {
            Value::Null
        },
        "status_counts": Value::Object(status_counts.iter().map(|(k, v)| (k.clone(), json!(v))).collect()),
        "unplanned_features": unplanned.iter().take(25).cloned().collect::<Vec<_>>(),
        "unplanned_shape_features": unplanned_shape_features.iter().take(25).cloned().collect::<Vec<_>>(),
        "unreliable_shape_features": unreliable_shape_features.iter().take(25).cloned().collect::<Vec<_>>(),
    });
    (annotated, summary, unplanned)
}

// py: backend/app/services/machining_plan.py::_unplanned_feature_reason @ 68bbd18b6945
pub fn _unplanned_feature_reason(item: &Value, operation_types_by_feature_id: &HashMap<String, IndexSet<String>>) -> String {
    let source_bucket = str_or(item, "source_bucket", "");
    let feature_type = if truthy(get(item, "type")) { py_str(get(item, "type")) } else { source_bucket.clone() };
    let feature_id = str_or(item, "id", "");
    let b = source_bucket.as_str();
    if operation_types_by_feature_id.get(&feature_id).map(|s| !s.is_empty()).unwrap_or(false) {
        return "Feature id is referenced by an operation but the operation type is not considered a one-to-one preview for this feature.".into();
    }
    if ["profiles", "raised_profiles", "planar_steps"].contains(&b) {
        return "Profile/step feature is only previewed when an exact boundary/profile is available or it is covered by a broader profile operation.".into();
    }
    if b == "pockets" || b == "slots" {
        return "Pocket/slot feature is missing a reliable bounded floor/profile payload for SubCAD replay.".into();
    }
    if b == "cylindrical_grooves" || feature_type == "semi_cylindrical_groove" {
        return "Cylindrical groove feature could not be grouped into a reliable open groove operation.".into();
    }
    if b == "holes" || b == "side_bores" {
        return "Hole feature is missing reliable axis, center, or diameter data for SubCAD placement.".into();
    }
    if b == "countersinks" || b == "counterbores" {
        return "Countersink/counterbore feature is not linked to a reliable top-access base hole.".into();
    }
    if b == "threads" {
        return "Thread requirement is not linked to a reliable tap-drill hole.".into();
    }
    "No supported SubCAD preview operation is available for this feature yet.".into()
}

// py: backend/app/services/machining_plan.py::_find_nearest_hole @ a32e64abd631
/// Python default: `max_distance=0.75`.
pub fn _find_nearest_hole<'a>(feature: &Value, holes: &[&'a Value], max_distance: Option<f64>) -> Option<&'a Value> {
    let max_distance = max_distance.unwrap_or(0.75);
    let center = get(feature, "center");
    if !is_dict(center) {
        return None;
    }
    let cx = _number(get(center, "x"))?;
    let cy = _number(get(center, "y"))?;
    let cz = _number(get(center, "z"))?;
    let mut best: Option<(f64, &'a Value)> = None;
    for hole in holes {
        let hole_center = get(hole, "center");
        if !is_dict(hole_center) {
            continue;
        }
        let (hx, hy, hz) = match (_number(get(hole_center, "x")), _number(get(hole_center, "y")), _number(get(hole_center, "z"))) {
            (Some(x), Some(y), Some(z)) => (x, y, z),
            _ => continue,
        };
        let distance = ((cx - hx).powf(2.0) + (cy - hy).powf(2.0) + (cz - hz).powf(2.0)).powf(0.5);
        if distance <= max_distance && best.map_or(true, |b| distance < b.0) {
            best = Some((distance, *hole));
        }
    }
    best.map(|b| b.1)
}

// py: backend/app/services/machining_plan.py::_thread_list @ ff77a585a24c
pub fn _thread_list(cfg: &Value, geometry: &Value) -> Vec<Value> {
    crate::part_holes::model_threads(or(get(cfg, "thread_list"), get(geometry, "threads")))
}

fn is_unit(direction: &Value, a: &str) -> bool {
    (or_num(_number(get(direction, a)), Some(0.0)).unwrap().abs() - 1.0).abs() < 1e-6
}

fn _thread_expected_diameters(thread: &Value) -> (Option<f64>, Option<f64>) {
    let size = sc_py::py_upper(&py_str(or(or(get(thread, "thread_size"), get(thread, "size")), &json!(""))))
        .replace(' ', "")
        .replace('×', "X");
    let base_size = size.split('X').next().unwrap_or(&size);
    let table_drill = METRIC_THREAD_DRILLS.iter().find(|(name, _)| *name == base_size).map(|(_, drill)| *drill);
    let drill = or_num(_number(get(thread, "drill_diameter")), table_drill);
    let (nominal, _pitch) = crate::milling_tapping::thread_size(thread);
    let nominal = or_num(nominal, _number(get(thread, "diameter")));
    (drill, nominal)
}

fn _hole_axial_span(hole: &Value, axial: &str, faces: &[Value]) -> Option<(f64, f64)> {
    let direct = as_list(get(hole, "axial_range_mm"));
    if direct.len() == 2 {
        if let (Some(a), Some(b)) = (_number(&direct[0]), _number(&direct[1])) {
            return Some((py_min2(a, b), py_max2(a, b)));
        }
    }
    if !faces.is_empty() {
        let mut fids: Vec<String> = as_list(get(hole, "source_face_ids"))
            .iter()
            .filter(|v| truthy(v))
            .map(py_str)
            .collect();
        if fids.is_empty() && truthy(get(hole, "face_id")) {
            fids.push(py_str(get(hole, "face_id")));
        }
        if fids.is_empty() && truthy(get(hole, "id")) {
            fids.push(py_str(get(hole, "id")));
        }
        let mut span: Option<(f64, f64)> = None;
        for fid in &fids {
            if let Some(pf) = faces.iter().find(|f| is_dict(f) && py_str(get(f, "id")) == *fid) {
                let ar = as_list(get(get(pf, "analytic_geometry"), "axial_range_mm"));
                let pair = if ar.len() == 2 {
                    match (_number(&ar[0]), _number(&ar[1])) {
                        (Some(a), Some(b)) => Some((py_min2(a, b), py_max2(a, b))),
                        _ => None,
                    }
                } else {
                    let fb = get(pf, "bbox");
                    match (_number(get(fb, &format!("{axial}_min"))), _number(get(fb, &format!("{axial}_max")))) {
                        (Some(a), Some(b)) => Some((py_min2(a, b), py_max2(a, b))),
                        _ => None,
                    }
                };
                if let Some((lo, hi)) = pair {
                    span = Some(match span {
                        Some((p0, p1)) => (py_min2(p0, lo), py_max2(p1, hi)),
                        None => (lo, hi),
                    });
                }
            }
        }
        if span.is_some() {
            return span;
        }
    }
    let hb = get(hole, "bbox");
    if let (Some(a), Some(b)) = (_number(get(hb, &format!("{axial}_min"))), _number(get(hb, &format!("{axial}_max")))) {
        return Some((py_min2(a, b), py_max2(a, b)));
    }
    None
}

fn _point_to_interval_distance(p: f64, lo: f64, hi: f64) -> f64 {
    if p < lo {
        lo - p
    } else if p > hi {
        p - hi
    } else {
        0.0
    }
}

fn _disambiguate_coaxial_holes<'a>(
    thread: &Value,
    matches: &[&'a Value],
    axial: Option<&str>,
    faces: &[Value],
) -> Option<&'a Value> {
    if matches.is_empty() {
        return None;
    }
    if matches.len() == 1 {
        return Some(matches[0]);
    }

    // Stage 1: Diameter filter — prefer holes matching thread.drill_diameter (within 0.35 mm),
    // falling back to the minor..nominal diameter band (separates tap drills from coaxial counterbores).
    let (expected_drill, nominal) = _thread_expected_diameters(thread);
    let mut pool: Vec<&'a Value> = matches.to_vec();
    if let Some(drill) = expected_drill {
        let tight: Vec<&'a Value> = pool
            .iter()
            .copied()
            .filter(|h| _number(get(h, "diameter")).is_some_and(|d| (d - drill).abs() <= 0.35))
            .collect();
        if !tight.is_empty() {
            pool = tight;
        } else if let Some(nom) = nominal {
            let lo = py_min2(drill, nom) - 0.35;
            let hi = py_max2(drill, nom) + 0.35;
            let band: Vec<&'a Value> = pool
                .iter()
                .copied()
                .filter(|h| _number(get(h, "diameter")).is_some_and(|d| d >= lo && d <= hi))
                .collect();
            if !band.is_empty() {
                pool = band;
            }
        }
    } else if let Some(nom) = nominal {
        let lo = nom * 0.70 - 0.35;
        let hi = nom + 0.35;
        let band: Vec<&'a Value> = pool
            .iter()
            .copied()
            .filter(|h| _number(get(h, "diameter")).is_some_and(|d| d >= lo && d <= hi))
            .collect();
        if !band.is_empty() {
            pool = band;
        }
    }
    if pool.len() == 1 {
        return Some(pool[0]);
    }

    // Stage 2: Axial interval proximity / overlap along the hole axis (separates opposite radial
    // holes +X vs -X / +Y vs -Y and axially separated coaxial holes).
    let axial = axial?;
    let tc = _number(get(get(thread, "center"), axial))?;
    let t_depth = _number(get(thread, "depth")).filter(|d| *d > 0.0);
    let (t_lo, t_hi) = match t_depth {
        Some(d) => (tc - d * 0.5, tc + d * 0.5),
        None => (tc, tc),
    };

    let mut scored: Vec<((f64, f64, f64), &'a Value)> = Vec::with_capacity(pool.len());
    for hole in &pool {
        if let Some((h_lo, h_hi)) = _hole_axial_span(hole, axial, faces) {
            let pt_dist = _point_to_interval_distance(tc, h_lo, h_hi);
            let overlap = (py_min2(t_hi, h_hi) - py_max2(t_lo, h_lo)).max(0.0);
            let mid_dist = (tc - 0.5 * (h_lo + h_hi)).abs();
            scored.push(((pt_dist, -overlap, mid_dist), *hole));
        } else if let Some(hc) = _number(get(get(hole, "center"), axial)) {
            let end_dist = _point_to_interval_distance(hc, t_lo, t_hi);
            let center_dist = (hc - tc).abs();
            scored.push(((end_dist, 0.0, center_dist), *hole));
        }
    }
    if scored.len() != pool.len() || scored.len() < 2 {
        return None;
    }
    scored.sort_by(|a, b| {
        a.0 .0
            .total_cmp(&b.0 .0)
            .then_with(|| a.0 .1.total_cmp(&b.0 .1))
            .then_with(|| a.0 .2.total_cmp(&b.0 .2))
    });
    let best = scored[0].0;
    let second = scored[1].0;
    let distinct = (second.0 - best.0) > 0.25
        || ((second.0 - best.0).abs() <= 0.25 && (second.1 - best.1) > 0.25)
        || ((second.0 - best.0).abs() <= 0.25
            && (second.1 - best.1).abs() <= 0.25
            && (second.2 - best.2) > 0.25);
    if distinct {
        Some(scored[0].1)
    } else {
        None
    }
}

// py: backend/app/services/machining_plan.py::_thread_holes @ 7b53970b6e8f
pub fn _thread_holes<'t, 'a>(threads: &'t [Value], holes: &[&'a Value]) -> Vec<(&'t Value, Option<&'a Value>)> {
    _thread_holes_with_faces(threads, holes, &[])
}

pub fn _thread_holes_with_faces<'t, 'a>(
    threads: &'t [Value],
    holes: &[&'a Value],
    faces: &[Value],
) -> Vec<(&'t Value, Option<&'a Value>)> {
    let holes_by_id = _hole_by_id(holes);
    let mut pairs = vec![];
    for thread in threads {
        let mut linked: Option<&'a Value> = None;
        let linked_id = get(thread, "linked_hole_id");
        if truthy(linked_id) {
            linked = holes_by_id.get(&py_str(linked_id)).copied();
        }
        if is_dict(get(thread, "center")) {
            // The classifier identifies its own holes. Its axis point can be at either end.
            let center = get(thread, "center");
            let direction = or(get(thread, "axis"), &NONE);
            let axial = ["x", "y", "z"].into_iter().find(|a| is_unit(direction, a));
            let is_cardinal = axial.is_some()
                && ["x", "y", "z"].iter().filter(|a| Some(**a) != axial).all(|a| {
                    or_num(_number(get(direction, a)), Some(0.0)).unwrap().abs() < 1e-6
                });
            let matches: Vec<&'a Value> = if is_cardinal {
                let axial = axial.unwrap();
                holes
                    .iter()
                    .filter(|hole| {
                        let (point, axis) = (get(hole, "center"), get(hole, "axis"));
                        if (or_num(_number(get(axis, axial)), Some(0.0)).unwrap().abs() - 1.0).abs() > 1e-6 {
                            return false;
                        }
                        ["x", "y", "z"].iter().filter(|a| **a != axial).all(|a| {
                            match (_number(get(point, a)), _number(get(center, a))) {
                                (Some(p), Some(c)) => (p - c).abs() < 0.01,
                                _ => false,
                            }
                        })
                    })
                    .copied()
                    .collect()
            } else {
                holes.iter().filter(|hole| _find_nearest_hole(thread, &[**hole], Some(0.01)).is_some()).copied().collect()
            };
            let inside = linked.map_or(false, |l| matches.iter().any(|m| std::ptr::eq(*m, l) || py_eq(m, l)));
            if !inside {
                linked = _disambiguate_coaxial_holes(thread, &matches, if is_cardinal { axial } else { None }, faces);
            }
        }
        pairs.push((thread, linked));
    }
    pairs
}

fn internal_thread(thread: &Value) -> bool {
    let kind = get(thread, "thread_type");
    kind.is_null() || kind.as_str() == Some("internal")
}

// py: backend/app/services/machining_plan.py::_thread_hole_keys @ 2ee19abfe63f
pub fn _thread_hole_keys(threads: &[Value], holes: &[&Value]) -> IndexSet<String> {
    _thread_hole_keys_with_faces(threads, holes, &[])
}

pub fn _thread_hole_keys_with_faces(threads: &[Value], holes: &[&Value], faces: &[Value]) -> IndexSet<String> {
    let mut keys = IndexSet::new();
    for (index, (thread, hole)) in _thread_holes_with_faces(threads, holes, faces).into_iter().enumerate() {
        if !internal_thread(thread) {
            continue;
        }
        if let Some(hole) = hole.filter(|h| truthy(h)) {
            keys.insert(_hole_key(hole, index + 1));
        }
    }
    keys
}

// py: backend/app/services/machining_plan.py::_tap_drill_diameters @ 756d89d0806a
/// The drill of each tapped hole: the standard tap drill of its thread, not the hole diameter in the CAD.
pub fn _tap_drill_diameters(threads: &[Value], holes: &[&Value]) -> IndexMap<String, f64> {
    _tap_drill_diameters_with_faces(threads, holes, &[])
}

pub fn _tap_drill_diameters_with_faces(threads: &[Value], holes: &[&Value], faces: &[Value]) -> IndexMap<String, f64> {
    let mut drills = IndexMap::new();
    for (index, (thread, hole)) in _thread_holes_with_faces(threads, holes, faces).into_iter().enumerate() {
        let hole = match hole.filter(|h| truthy(h)) {
            Some(h) if internal_thread(thread) => h,
            _ => continue,
        };
        let size = sc_py::py_upper(&py_str(or(or(get(thread, "thread_size"), get(thread, "size")), &json!("")))).replace(' ', "");
        let table = METRIC_THREAD_DRILLS.iter().find(|(name, _)| *name == size).map(|(_, drill)| *drill);
        let drill = or_num(_number(get(thread, "drill_diameter")), table);
        if num_truthy(drill) {
            drills.insert(_hole_key(hole, index + 1), drill.unwrap());
        }
    }
    drills
}

// py: backend/app/services/machining_plan.py::_side_bore_candidates @ 583129d034cb
pub fn _side_bore_candidates<'a>(holes: &[&'a Value], dims: &Value) -> Vec<&'a Value> {
    let smallest = py_min2(py_min2(dk(dims, "length"), dk(dims, "width")), dk(dims, "height"));
    let threshold = py_max2(8.0, smallest * 0.35);
    let kept: Vec<&'a Value> = holes
        .iter()
        .filter(|hole| {
            !_is_top_access_hole(hole)
                && or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() >= threshold
                && _side_face_coords(hole, dims).is_some()
        })
        .copied()
        .collect();
    py_sorted_by_key(kept, |hole| PyFloat(or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap()), true)
}

// py: backend/app/services/machining_plan.py::_clamp @ 907f4e8786bd
pub fn _clamp(value: f64, minimum: f64, maximum: f64) -> f64 {
    py_max2(minimum, py_min2(maximum, value))
}

// py: backend/app/services/machining_plan.py::_find_dimension_payload @ 8d1af8863e71
pub fn _find_dimension_payload(value: &Value) -> Option<Value> {
    let map = as_dict(value)?;
    let keys = ["length", "width", "height"];
    if keys.iter().all(|key| map.contains_key(*key) || map.contains_key(&format!("{key}_mm"))) {
        let mut dimensions = JsonMap::new();
        for key in keys {
            let raw = if map.contains_key(key) { &map[key] } else { &map[&format!("{key}_mm")] };
            dimensions.insert(key.into(), if raw.is_boolean() { raw.clone() } else { opt_f(_number(raw)) });
        }
        return Some(Value::Object(dimensions));
    }
    for key in [
        "suggested_blank_mm",
        "blank_size_mm",
        "stock_size_mm",
        "stock",
        "stock_plan",
        "material_prep",
        "assumed_release_sections",
        "released_setup_values",
    ] {
        if let Some(found) = _find_dimension_payload(get(value, key)) {
            if truthy(&found) {
                return Some(found);
            }
        }
    }
    None
}

// py: backend/app/services/machining_plan.py::_stock_dimensions @ 40fca02b1db8
pub fn _stock_dimensions(body: &Value, geometry: &Value, cfg: &Value, dims: &Value) -> Value {
    let body_data = or_v(get(body, "geometry_data"), json!({}));
    for (source_name, source) in [("node_config", cfg), ("geometry", geometry), ("body", &body_data)] {
        if let Some(found) = _find_dimension_payload(source).filter(|f| truthy(f)) {
            return merged(&found, vec![("source", json!(source_name)), ("confidence", json!("exact"))]);
        }
    }
    json!({
        "length": num_f(dk(dims, "length") + (CNC_STOCK_ALLOWANCE_MM * 2.0)),
        "width": num_f(dk(dims, "width") + (CNC_STOCK_ALLOWANCE_MM * 2.0)),
        "height": num_f(dk(dims, "height") + (CNC_STOCK_ALLOWANCE_MM * 2.0)),
        "source": "finished_bbox_allowance",
        "confidence": "inferred",
        "allowance_per_side_mm": CNC_STOCK_ALLOWANCE_MM,
    })
}

fn first_axis_letter(v: &Value) -> String {
    let text = sc_py::py_upper(&py_str(v));
    text.chars().take(1).collect()
}

// py: backend/app/services/machining_plan.py::_turn_axis_from_geometry @ 51ee5d344958
pub fn _turn_axis_from_geometry(geometry: &Value, dims: &Value, cfg: &Value) -> String {
    let configured = first_axis_letter(or(or(get(cfg, "turn_axis"), get(cfg, "axis")), &json!("")));
    if ["X", "Y", "Z"].contains(&configured.as_str()) {
        return configured;
    }
    let derived = get(geometry, "derived_features");
    let dominant = first_axis_letter(or(get(derived, "dominant_turn_axis"), &json!("")));
    if ["X", "Y", "Z"].contains(&dominant.as_str()) {
        return dominant;
    }
    // Most shaft STEP exports use X as the lathe axis; fall back to longest bbox axis.
    let axis_lengths = [("X", dk(dims, "length")), ("Y", dk(dims, "width")), ("Z", dk(dims, "height"))];
    py_max_by_key(axis_lengths.iter(), |item| PyFloat(item.1)).unwrap().0.to_string()
}

// py: backend/app/services/machining_plan.py::_turn_axis_dimensions @ 727d3bc9c2a9
pub fn _turn_axis_dimensions(dims: &Value, axis: &str) -> (f64, f64) {
    if axis == "Y" {
        return (dk(dims, "width"), py_max2(dk(dims, "length"), dk(dims, "height")));
    }
    if axis == "Z" {
        return (dk(dims, "height"), py_max2(dk(dims, "length"), dk(dims, "width")));
    }
    (dk(dims, "length"), py_max2(dk(dims, "width"), dk(dims, "height")))
}

// py: backend/app/services/machining_plan.py::_turning_profile_from_geometry @ 102dc3b20a99
pub fn _turning_profile_from_geometry(geometry: &Value, dims: &Value, axis: &str) -> (Vec<Value>, String) {
    // A bore or cross hole is not an outside Turning profile.
    let mut points: Vec<(f64, f64)> = vec![];
    let profile = get(geometry, "turning_profile");
    if is_dict(profile) {
        for station in items_if_list(get(profile, "stations")) {
            if !is_dict(station) {
                continue;
            }
            let axial = _number(get(station, "axial_mm"));
            let radius = _number(get(station, "radius_mm"));
            if let (Some(axial), Some(radius)) = (axial, radius) {
                if radius > 0.0 {
                    points.push((axial, radius));
                }
            }
        }
    }
    let (origin, min_pos, max_pos, fallback_radius) = if axis == "X" {
        (dk(dims, "x_center"), dk(dims, "x_min"), dk(dims, "x_max"), py_max2(dk(dims, "width"), dk(dims, "height")) / 2.0)
    } else if axis == "Y" {
        (dk(dims, "y_center"), dk(dims, "y_min"), dk(dims, "y_max"), py_max2(dk(dims, "length"), dk(dims, "height")) / 2.0)
    } else {
        (dk(dims, "z_center"), dk(dims, "z_min"), dk(dims, "z_max"), py_max2(dk(dims, "length"), dk(dims, "width")) / 2.0)
    };
    let envelope = || {
        vec![
            json!({"x": num_f(min_pos - origin), "radius": num_f(fallback_radius)}),
            json!({"x": num_f(max_pos - origin), "radius": num_f(fallback_radius)}),
        ]
    };

    if points.is_empty() {
        if let Some(native_profile) = _native_cylindrical_turning_profile(geometry, dims, axis) {
            if !native_profile.is_empty() {
                return (native_profile, "analytic_external_cylinder_profile".into());
            }
        }
        return (envelope(), "finished_bbox_turning_envelope".into());
    }

    // Preserve exact station positions and shoulders.
    let profile: Vec<Value> =
        points.iter().map(|(axial, radius)| json!({"x": num_f(axial - origin), "radius": num_f(*radius)})).collect();
    if profile.len() >= 2 {
        return (profile, "structured_outer_turning_profile".into());
    }
    (envelope(), "finished_bbox_turning_envelope".into())
}

fn finite_number(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64().filter(|x| x.is_finite()),
        _ => None,
    }
}

// py: backend/app/services/machining_plan.py::_native_cylindrical_turning_profile @ e99421abf2df
/// The outer turning profile from the external cylinders on the turning axis (#1322).
pub fn _native_cylindrical_turning_profile(geometry: &Value, dims: &Value, axis: &str) -> Option<Vec<Value>> {
    let features = or(get(geometry, "machining_features"), &NONE);
    if get_str(features, "source") != Some("pythonocc_topology") {
        return None;
    }
    let coordinate = ["X", "Y", "Z"].iter().position(|a| *a == axis)?;
    let key = sc_py::py_lower(axis);
    let (low_end, high_end, centre) =
        (dk(dims, &format!("{key}_min")), dk(dims, &format!("{key}_max")), dk(dims, &format!("{key}_center")));
    let faces = as_list(get(features, "faces"));
    let mut cylinders: Vec<(f64, f64, f64)> = vec![];
    for face in faces {
        if get_str(face, "type") != Some("cylinder") || get_str(face, "material_side") != Some("external") {
            continue;
        }
        let analytic = get(face, "analytic_geometry");
        let (direction, origin, limits) =
            (get(analytic, "axis_direction"), get(analytic, "axis_origin_mm"), get(analytic, "axial_range_mm"));
        let radius = _number(get(analytic, "radius_mm"));
        let shapes_ok = [(direction, 3), (origin, 3), (limits, 2)]
            .iter()
            .all(|(value, count)| matches!(value, Value::Array(a) if a.len() == *count));
        let radius = match radius {
            Some(r) if shapes_ok && !get(analytic, "radius_mm").is_boolean() && r.is_finite() && r > 0.0 => r,
            _ => continue,
        };
        let values: Vec<Option<f64>> =
            as_list(direction).iter().chain(as_list(origin)).chain(as_list(limits)).map(finite_number).collect();
        if values.iter().any(|v| v.is_none()) {
            continue;
        }
        let direction: Vec<f64> = as_list(direction).iter().map(|v| v.as_f64().unwrap()).collect();
        let origin: Vec<f64> = as_list(origin).iter().map(|v| v.as_f64().unwrap()).collect();
        if direction.iter().enumerate().any(|(index, value)| {
            if index == coordinate { (value.abs() - 1.0).abs() > 1e-8 } else { value.abs() > 1e-8 }
        }) {
            continue;
        }
        if ["x", "y", "z"].iter().enumerate().any(|(index, name)| {
            index != coordinate && (origin[index] - dk(dims, &format!("{name}_center"))).abs() > 1e-6
        }) {
            continue;
        }
        let mut limits: Vec<f64> = as_list(limits).iter().map(|v| v.as_f64().unwrap()).collect();
        limits = py_sorted_by_key(limits, |v| PyFloat(*v), false);
        let (low, high) = (py_max2(limits[0], low_end), py_min2(limits[1], high_end));
        if high - low > 1e-6 {
            cylinders.push((low, high, radius));
        }
    }
    if cylinders.is_empty() {
        return None;
    }
    // The largest radius over each axial interval.
    let mut unique: Vec<f64> = vec![];
    for (low, high, _) in &cylinders {
        for value in [*low, *high] {
            if !unique.iter().any(|u| *u == value) {
                unique.push(value);
            }
        }
    }
    let cuts = py_sorted_by_key(unique, |v| PyFloat(*v), false);
    let mut steps: Vec<(f64, f64, f64)> = vec![];
    for pair in cuts.windows(2) {
        let (low, high) = (pair[0], pair[1]);
        let radii: Vec<f64> = cylinders
            .iter()
            .filter(|(c_low, c_high, _)| *c_low <= low + 1e-6 && *c_high >= high - 1e-6)
            .map(|c| c.2)
            .collect();
        if !radii.is_empty() {
            let largest = radii.iter().skip(1).fold(radii[0], |a, b| py_max2(a, *b));
            steps.push((low, high, largest));
        }
    }
    if steps.is_empty() {
        return None;
    }

    let end_radius = |position: f64| -> Option<f64> {
        let mut found: Vec<f64> = vec![];
        for face in faces {
            if get_str(face, "type") != Some("plane")
                || get_str(face, "axis") != Some(key.as_str())
                || (or_num(_number(get(face, "coordinate")), Some(1e9)).unwrap() - position).abs() > END_TOLERANCE_MM
            {
                continue;
            }
            let bbox = get(face, "bbox");
            let spans: Vec<f64> = ["x", "y", "z"]
                .iter()
                .filter(|name| **name != key)
                .map(|name| {
                    let c = dk(dims, &format!("{name}_center"));
                    py_max2(
                        (or_num(_number(get(bbox, &format!("{name}_max"))), Some(0.0)).unwrap() - c).abs(),
                        (or_num(_number(get(bbox, &format!("{name}_min"))), Some(0.0)).unwrap() - c).abs(),
                    )
                })
                .collect();
            found.push(spans.iter().skip(1).fold(spans[0], |a, b| py_max2(a, *b)));
        }
        if found.is_empty() {
            None
        } else {
            Some(found.iter().skip(1).fold(found[0], |a, b| py_max2(a, *b)))
        }
    };

    let mut points: Vec<(f64, f64)> = vec![];
    let (first, last) = (steps[0], steps[steps.len() - 1]);
    if first.0 > low_end + END_TOLERANCE_MM {
        points.push((low_end, or_num(end_radius(low_end), Some(first.2)).unwrap()));
    }
    for (low, high, radius) in &steps {
        points.push((*low, *radius));
        points.push((*high, *radius));
    }
    if last.1 < high_end - END_TOLERANCE_MM {
        points.push((high_end, or_num(end_radius(high_end), Some(last.2)).unwrap()));
    }
    let mut profile: Vec<(f64, f64)> = vec![];
    for (axial, radius) in points {
        if let Some(prev) = profile.last() {
            if (prev.0 - (axial - centre)).abs() <= END_TOLERANCE_MM && (prev.1 - radius).abs() <= 1e-6 {
                continue;
            }
        }
        profile.push((axial - centre, radius));
    }
    if profile.len() >= 2 {
        Some(profile.iter().map(|(x, r)| json!({"x": num_f(*x), "radius": num_f(*r)})).collect())
    } else {
        None
    }
}

// py: backend/app/services/machining_plan.py::spot_drill_cutters @ a346b5a6373f
/// The spot drills of the planning cutters: an owned spot drill item or a catalogue spot drill, with its point angle.
pub fn spot_drill_cutters(cutters: &[Value]) -> Vec<Value> {
    cutters
        .iter()
        .filter(|cutter| {
            truthy(get(cutter, "spot_drill"))
                && num_truthy(_number(get(cutter, "tip_angle_deg")))
                && num_truthy(_number(get(cutter, "diameter_mm")))
        })
        .cloned()
        .collect()
}

// py: backend/app/services/machining_plan.py::_self_centering @ c99f402b245e
/// A drill whose point needs no spot (a split or self-centering point), when its record says so.
pub fn _self_centering(tool: &Value) -> bool {
    let point = sc_py::py_lower(&str_or(tool, "point_type", "")).replace('-', "_");
    truthy(get(tool, "self_centering")) || ["split", "self_centering", "split_point"].contains(&point.as_str())
}

// py: backend/app/services/machining_plan.py::_spot_items @ e7f1b5215cdb
pub fn _spot_items(holes: &[Value], cutter: &Value) -> ScResult<Vec<Value>> {
    let angle = fitem(cutter, "tip_angle_deg")?;
    let mut items = vec![];
    for hole in holes {
        let width = py_round(py_min2(SPOT_DIAMETER_RATIO * fitem(hole, "diameter")?, fitem(cutter, "diameter_mm")?), 4);
        let id = item(hole, "id")?;
        let face = item(hole, "face_selector")?;
        items.push(json!({
            "id": format!("spot-{}-{}", py_str(id), py_str(face)),
            "hole_id": id,
            "face_ids": [],
            "diameter": num_f(fitem(hole, "diameter")?),
            "countersink_diameter": num_f(width),
            "depth": rnd(width / 2.0 / (angle / 2.0).to_radians().tan(), 4),
            "countersink_angle": num_f(angle),
            "cx": item(hole, "cx")?,
            "cy": item(hole, "cy")?,
            "face_selector": face,
            "spot": true,
            "confidence": "exact",
        }));
    }
    Ok(items)
}

// py: backend/app/services/machining_plan.py::_spot_drill_operations @ 7ebdffa10ce5
/// The spot drill steps of a plan (B6). `reaches(items, face, cutter)` is the Python `reaches(items, face)(cutter)`.
pub fn _spot_drill_operations(operations: &[MachiningPlanOperation], cutters: &OwnedCutters,
                              reaches: &dyn Fn(&[Value], &str, &Value) -> ScResult<bool>,
                              entry_gap: &dyn Fn(&str, &str) -> Option<f64>) -> ScResult<Vec<MachiningPlanOperation>> {
    let spots = spot_drill_cutters(&cutters.items);
    if spots.is_empty() {
        return Ok(vec![]);
    }
    let mut by_face: IndexMap<String, Vec<Value>> = IndexMap::new();
    for operation in operations {
        if !SPOT_STEP_TYPES.contains(&operation.operation_type.as_str()) {
            continue;
        }
        for hole in items_if_list(get(&operation.params, "holes")) {
            if !is_dict(hole) {
                return Err(ScError::AttributeError(format!("{} object has no attribute 'get'", py_repr(hole))));
            }
            let face = or(get(hole, "face_selector"), get(&operation.params, "face_selector"));
            let face_text = face.as_str().unwrap_or("");
            if get_str(hole, "method") != Some(DRILL)
                || _self_centering(get(hole, "tool"))
                || !face.is_string()
                || !is_face(face_text)
                || !num_truthy(_number(get(hole, "diameter")))
            {
                continue;
            }
            let gap = entry_gap(&py_str(get(hole, "id")), face_text);
            match gap {
                Some(g) if g <= 0.01 && !truthy(get(hole, "depth_from_face")) => {}
                _ => continue,
            }
            by_face
                .entry(face_text.to_string())
                .or_default()
                .push(merged(hole, vec![("face_selector", json!(face_text))]));
        }
    }
    let mut result = vec![];
    let material = cutters
        .items
        .iter()
        .find(|cutter| truthy(get(cutter, "selected_material")))
        .map(|cutter| get(cutter, "selected_material").clone())
        .unwrap_or(Value::Null);
    for (face, holes) in &by_face {
        let mut fitting = vec![];
        for cutter in &spots {
            let fits = (|| -> ScResult<bool> {
                let items = _spot_items(holes, cutter)?;
                let depth = items
                    .iter()
                    .map(|item| get(item, "depth").as_f64().unwrap_or(0.0))
                    .fold(f64::NAN, |a, b| if a.is_nan() { b } else { py_max2(a, b) });
                let reach = or_num(or_num(_number(get(cutter, "reach_mm")), _number(get(cutter, "flute_mm"))), Some(0.0)).unwrap();
                let tip = py_float(or(get(cutter, "tip_diameter_mm"), &json!(0.0)))?;
                let mut smallest = f64::NAN;
                for hole in holes.iter() {
                    let d = fitem(hole, "diameter")?;
                    smallest = if smallest.is_nan() { d } else { py_min2(smallest, d) };
                }
                Ok(tip <= smallest + 1e-6 && reach >= depth - 1e-6 && reaches(&items, face, cutter)?)
            })()?;
            if fits {
                fitting.push(cutter.clone());
            }
        }
        let owned: Vec<Value> =
            fitting.iter().filter(|c| !crate::milling_catalogue::is_catalogue(c)).cloned().collect();
        let market: Vec<Value> = fitting.iter().filter(|c| crate::milling_catalogue::is_catalogue(c)).cloned().collect();
        let mut widest = f64::NAN;
        for hole in holes.iter() {
            let w = SPOT_DIAMETER_RATIO * fitem(hole, "diameter")?;
            widest = if widest.is_nan() { w } else { py_max2(widest, w) };
        }
        // The owned spot drill that plunges every spot (body at least as wide), the smallest such; else the widest.
        let mut owned_sized = vec![];
        for cutter in &owned {
            owned_sized.push((fitem(cutter, "diameter_mm")?, cutter));
        }
        let wide_enough = py_min_by_key(
            owned_sized.iter().filter(|(d, _)| *d >= widest - 1e-6),
            |(d, _)| PyFloat(*d),
        )
        .map(|(_, c)| (*c).clone());
        let owned_choice = match wide_enough.filter(|c| truthy(c)) {
            Some(c) => Some(c),
            None => py_max_by_key(owned_sized.iter(), |(d, _)| PyFloat(*d)).map(|(_, c)| (*c).clone()),
        };
        let bought = if !market.is_empty() {
            crate::milling_catalogue::best_cutter(&market, material.as_str(), 1.0, None, true, 1.0, None)?
        } else {
            None
        };
        let context = if cutters.has_context() {
            cutters.context.clone().unwrap_or(Value::Null)
        } else {
            crate::milling_catalogue::cost_context_of(bought.as_ref().unwrap_or(&NONE)).clone()
        };
        let chosen = crate::milling_catalogue::choose_purchase(
            owned_choice.as_ref(),
            bought.as_ref(),
            Some(&context),
            material.as_str(),
            1.0,
            None,
            holes.len() as f64,
        )?;
        let chosen = match chosen {
            Some(c) => c.clone(),
            None => continue,
        };
        let items = _spot_items(holes, &chosen)?;
        let side = face != ">Z" && face != "<Z";
        let mut op = MachiningPlanOperation::new(
            format!("op19_spot_drill_{}", face.replace('>', "pos").replace('<', "neg")),
            if side { 40 } else { 20 },
            "countersink",
            format!(
                "Spot drill {} hole{} with the Ø{} mm spot drill",
                items.len(),
                plural(items.len()),
                fmt_g(fitem(&chosen, "diameter_mm")?)
            ),
            "Spot each drilled hole so the drill starts on its centre.",
            json!({
                "countersinks": items,
                "face_selector": face,
                "spot_drill": true,
                "tool": crate::milling_hole_methods::_tool(&chosen),
            }),
        );
        op.confidence = "exact".into();
        op.feature_ids = items.iter().map(|item| py_str(get(item, "hole_id"))).collect();
        op.preview_mode = "exact".into();
        op.geometry_source = "hole_axis_center_diameter".into();
        result.push(op);
    }
    Ok(result)
}

// py: backend/app/services/machining_plan.py::_countersink_tool @ d03a54887b77
/// The chamfer mill of a countersink step (`milling_catalogue.countersink_cutter`, #1323).
pub fn _countersink_tool(items: &[Value], cutters: Option<&OwnedCutters>, stock: &Value) -> ScResult<Option<Value>> {
    let items = Value::Array(items.to_vec());
    let cutter = crate::milling_catalogue::countersink_cutter(&items, cutters.map(|c| c.items.as_slice()), get(stock, "material").as_str())?;
    Ok(cutter.filter(|c| truthy(c)).map(|c| crate::milling_hole_methods::_tool(&c)))
}

// py: backend/app/services/machining_plan.py::_tap_tool @ 463cf47749a0
/// (the machine tap of a threading step, why there is none) (`milling_catalogue.tap_cutter`, d2o#2056).
pub fn _tap_tool(threads: &[Value], cutters: Option<&OwnedCutters>, stock: &Value) -> ScResult<(Option<Value>, Option<String>)> {
    let threads = Value::Array(threads.to_vec());
    let (cutter, reason) = crate::milling_catalogue::tap_cutter(&threads, cutters.map(|c| c.items.as_slice()), get(stock, "material").as_str())?;
    Ok(match cutter.filter(|c| truthy(c)) {
        Some(cutter) => (Some(crate::milling_hole_methods::_tool(&cutter)), None),
        None => (
            None,
            Some(reason.filter(|r| !r.is_empty()).unwrap_or_else(|| "No machine tap for these threads that we have or can buy.".into())),
        ),
    })
}

// py: backend/app/services/machining_plan.py::_turning_hole_payload @ 80752bd4899b
pub fn _turning_hole_payload(hole: &Value, dims: &Value, index: usize, axis: &str) -> Option<Value> {
    let mut payload = _drill_feature_payload(hole, dims, index, false)?;
    set(&mut payload, "turn_axis", json!(axis));
    Some(payload)
}

// py: backend/app/services/machining_plan.py::_turning_geometry_plan @ ce5355fd9c10
pub fn _turning_geometry_plan(body: &Value, node_id: Option<&str>, geometry: &Value, cfg: &Value, dims: &Value,
                              machining_features: &Value, stock: &Value, finished_envelope: &Value,
                              limitations: &[Value]) -> ScResult<MachiningGeometryPlan> {
    let axis = _turn_axis_from_geometry(geometry, dims, cfg);
    let (length, diameter) = _turn_axis_dimensions(dims, &axis);
    let (stock_length, stock_diameter);
    if num_truthy(_number(get(stock, "diameter"))) {
        // A bar with its own diameter: its length is along the bar.
        stock_length = or_num(_number(get(stock, "length")), Some(length + CNC_STOCK_ALLOWANCE_MM * 2.0)).unwrap();
        stock_diameter = _number(get(stock, "diameter")).unwrap();
    } else {
        // A box stock is X, Y, Z (length, width, height): the bar length is the side along the turning axis and the
        // diameter the larger of the two others (#1322).
        let along = match axis.as_str() {
            "X" => "length",
            "Y" => "width",
            _ => "height",
        };
        stock_length = or_num(_number(get(stock, along)), Some(length + CNC_STOCK_ALLOWANCE_MM * 2.0)).unwrap();
        let others: Vec<f64> = ["length", "width", "height"]
            .iter()
            .filter(|key| **key != along)
            .map(|key| or_num(_number(get(stock, key)), Some(0.0)).unwrap())
            .collect();
        let largest = py_max2(others[0], others[1]);
        stock_diameter = or_num(Some(largest), Some(diameter + CNC_STOCK_ALLOWANCE_MM * 2.0)).unwrap();
    }
    let stock = merged(stock, vec![
        ("length", num_f(stock_length)),
        ("width", num_f(stock_diameter)),
        ("height", num_f(stock_diameter)),
        ("diameter", num_f(stock_diameter)),
        ("stock_form", json!("round_bar")),
        ("process_family", json!("cnc_turning")),
        ("axis", json!(axis)),
    ]);

    let (profile_points, profile_source) = _turning_profile_from_geometry(geometry, dims, &axis);
    let turning = |id: &str, sequence: i64, kind: &str, label: &str, description: &str, params: Value| {
        let mut op = MachiningPlanOperation::new(id, sequence, kind, label, description, params);
        op.route_step_id = "cnc_turning_route_summary".into();
        op
    };
    let mut front = turning("op05_turn_front_face", 5, "turn_face", "Face the front end",
        "Remove the front stock allowance at the finished axial datum.",
        json!({"z": num_f(length / 2.0), "side": "front", "axis": axis}));
    front.geometry_source = "finished_bbox_axial_datum".into();
    front.preview_mode = "approximate".into();
    front.coverage_note = json!("The front face needs fixture and clamp-clearance verification.");
    let mut rough = turning("op10_turn_rough_profile", 10, "turn_rough_profile", "Rough turn shaft/profile envelope",
        "Remove round-bar stock toward the detected turned profile, leaving finishing allowance.",
        json!({"axis": axis, "profile_points": profile_points, "profile_source": profile_source}));
    rough.confidence = "inferred".into();
    rough.preview_mode = "approximate".into();
    rough.geometry_source = profile_source.clone();
    let mut finish = turning("op20_turn_finish_profile", 20, "turn_finish_profile", "Finish turn shaft/profile envelope",
        "Finish the turned diameters, shoulders, tapers, and blended profile regions represented in the STEP envelope.",
        json!({"axis": axis, "profile_points": profile_points, "profile_source": profile_source}));
    finish.confidence = "inferred".into();
    finish.preview_mode = "approximate".into();
    finish.geometry_source = profile_source.clone();
    let mut rear = turning("op25_turn_rear_face", 25, "turn_face", "Face the rear end",
        "Remove the rear stock allowance at the finished axial datum.",
        json!({"z": num_f(-length / 2.0), "side": "back", "axis": axis}));
    rear.geometry_source = "finished_bbox_axial_datum".into();
    rear.preview_mode = "approximate".into();
    rear.coverage_note = json!("The rear face requires a verified re-clamping plan and fixture clearance.");
    let mut operations = vec![front, rough, finish, rear];

    let holes = _all_holes(geometry);
    let key = sc_py::py_lower(&axis);
    let cross_holes: Vec<&Value> = holes
        .iter()
        .filter(|hole| {
            let hole_axis = get(hole, "axis");
            is_dict(hole_axis) && {
                let along = _number(get(hole_axis, &key));
                !(num_truthy(along) && or_num(along, Some(0.0)).unwrap().abs() >= 0.75)
            }
        })
        .collect();
    let drill_payloads: Vec<Value> = cross_holes
        .iter()
        .enumerate()
        .filter_map(|(index, hole)| _turning_hole_payload(hole, dims, index + 1, &axis).filter(|p| truthy(p)))
        .take(24)
        .collect();
    if !drill_payloads.is_empty() {
        let mut op = MachiningPlanOperation::new(
            "op30_second_operation_milling_cross_features",
            30,
            "mill_cross_hole",
            format!("Drill or mill {} cross/off-axis feature{}", drill_payloads.len(), plural(drill_payloads.len())),
            "Preview metadata for cross features machined in a separate CNC milling setup after turning.",
            json!({"holes": drill_payloads, "spot_drill": false}),
        );
        op.route_step_id = "cnc_milling_route_summary".into();
        op.confidence = "inferred".into();
        op.feature_ids = drill_payloads.iter().map(|p| py_str(get(p, "id"))).collect();
        op.coverage_note = json!("Cross-hole placement on turned stock is approximate in SubCAD preview.");
        op.preview_mode = "approximate".into();
        op.geometry_source = "hole_axis_center_diameter".into();
        operations.push(op);
    }

    let mut limitations: Vec<Value> = limitations.to_vec();
    limitations.push(json!("CNC turning preview uses a revolved profile approximation; exact CAM, runout, threads, and surface-finish requirements still need released drawings/setup data."));
    if profile_source != "structured_outer_turning_profile" && profile_source != "analytic_external_cylinder_profile" {
        limitations.push(json!("No exact turning profile was extracted; preview uses the finished bounding envelope."));
    }

    let exact_count = operations.iter().filter(|op| op.confidence == "exact").count();
    let inferred_count = operations.iter().filter(|op| op.confidence == "inferred").count();
    let mut plan = MachiningGeometryPlan::new(
        "ready",
        "CNC turning preview plan generated from shaft envelope and detected circular/cylindrical features.",
        py_str(get(body, "id")),
        opt_str(node_id),
        stock,
        finished_envelope.clone(),
        vec![],
    );
    plan.limitations = limitations;
    plan.coverage = json!({
        "source": "turning_geometry_plan",
        "primary_process": "cnc_turning",
        "turn_axis": axis,
        "turn_profile_source": profile_source,
        "turn_profile_point_count": profile_points.len(),
        "cross_feature_count": drill_payloads.len(),
        "operation_count": operations.len(),
        "exact_operation_count": exact_count,
        "inferred_operation_count": inferred_count,
        "feature_recognition": or_v(get(machining_features, "coverage"), json!({})),
        "final_replay_can_match_step": false,
        "can_complete_final_shape": false,
    });
    plan.operations = operations;
    Ok(plan)
}

/// `node_id` as a JSON value (None for None).
pub fn opt_str(node_id: Option<&str>) -> Value {
    node_id.map(|n| json!(n)).unwrap_or(Value::Null)
}

// py: backend/app/services/machining_plan.py::_housing_profile_plan @ ac232f586dd5
/// Python default: `raised_profiles=None`.
pub fn _housing_profile_plan(side_bores: &[&Value], top_holes: &[&Value], threads: &[Value], dims: &Value,
                             stock_dims: &Value, raised_profiles: Option<&[Value]>) -> ScResult<Option<Value>> {
    if side_bores.is_empty() {
        return Ok(None);
    }
    let bore = side_bores[0];
    let diameter = or_num(_number(get(bore, "diameter")), Some(0.0)).unwrap();
    if diameter <= 0.0 {
        return Ok(None);
    }

    let stock_length = fitem(stock_dims, "length")?;
    let stock_width = fitem(stock_dims, "width")?;
    let stock_height = fitem(stock_dims, "height")?;
    let recognized_profile = raised_profiles.unwrap_or(&[]).iter().find(|item| is_dict(item));
    // A bore and a hole pattern do not prove a raised housing shape.
    let recognized_profile = match recognized_profile {
        Some(p) if truthy(p) && get_str(p, "confidence") == Some("exact") => p,
        _ => return Ok(None),
    };
    let mut required = IndexMap::new();
    for key in ["base_height", "upper_width", "upper_length"] {
        match _number(get(recognized_profile, key)) {
            Some(v) if v > 0.0 => {
                required.insert(key, v);
            }
            _ => return Ok(None),
        }
    }
    if required["base_height"] >= dk(dims, "height")
        || required["upper_width"] > dk(dims, "width")
        || required["upper_length"] > dk(dims, "length")
    {
        return Ok(None);
    }
    // A raised housing profile only exists when the upper body is genuinely narrower or shorter
    // than the finished part envelope; otherwise the 2 mm stock margin around the full outer
    // perimeter belongs to `finish_envelope`, not a raised housing relief pocket.
    let width_step = dk(dims, "width") - required["upper_width"];
    let length_step = dk(dims, "length") - required["upper_length"];
    if width_step < 1.0 && length_step < 1.0 {
        return Ok(None);
    }

    let center_z = _hole_center_value(bore, "z");
    let mut base_height = _number(get(recognized_profile, "base_height"));
    if base_height.is_none() {
        if let Some(center_z) = center_z {
            let bore_bottom_clearance = py_max2(diameter * 0.10, dk(dims, "height") * 0.04);
            base_height = Some(center_z - dk(dims, "z_min") - (diameter / 2.0) - bore_bottom_clearance);
        }
        match base_height {
            Some(b) if !(b <= 0.0 || b >= dk(dims, "height") * 0.65) => {}
            _ => base_height = Some(dk(dims, "height") * 0.22),
        }
    }
    let base_height = base_height.unwrap();

    let recognized_upper_width = _number(get(recognized_profile, "upper_width"));
    let upper_width = or_num(
        recognized_upper_width,
        Some(_clamp(diameter + dk(dims, "width") * 0.18, dk(dims, "width") * 0.45, dk(dims, "width") * 0.86)),
    )
    .unwrap();
    let upper_width = _clamp(upper_width, dk(dims, "width") * 0.25, stock_width);

    let threaded_top_holes: Vec<&Value> = _thread_holes(threads, top_holes)
        .into_iter()
        .filter_map(|(_, hole)| hole.filter(|h| truthy(h) && _is_top_access_hole(h)))
        .collect();
    let recognized_upper_length = _number(get(recognized_profile, "upper_length"));
    let upper_length = if num_truthy(recognized_upper_length) {
        recognized_upper_length.unwrap()
    } else {
        let span_holes: &[&Value] = if !threaded_top_holes.is_empty() { &threaded_top_holes } else { top_holes };
        let xs: Vec<f64> = span_holes.iter().filter_map(|hole| _hole_center_value(hole, "x")).collect();
        if xs.len() >= 2 {
            let span = xs.iter().skip(1).fold(xs[0], |a, b| py_max2(a, *b)) - xs.iter().skip(1).fold(xs[0], |a, b| py_min2(a, *b));
            span + py_max2(diameter * 1.05, dk(dims, "length") * 0.12)
        } else {
            diameter * 2.2
        }
    };
    let upper_length = _clamp(upper_length, dk(dims, "length") * 0.25, stock_length);

    let side_width = py_max2((stock_width - upper_width) / 2.0, 0.0);
    let end_length = py_max2((stock_length - upper_length) / 2.0, 0.0);
    let relief_depth = py_max2(stock_height - CNC_STOCK_ALLOWANCE_MM - (base_height + CNC_STOCK_ALLOWANCE_MM), 0.0);
    if relief_depth < 1.0 {
        return Ok(None);
    }

    let mut pockets: Vec<Value> = vec![];
    if width_step >= 1.0 && side_width >= 2.0 {
        let side_center = (upper_width / 2.0) + (side_width / 2.0);
        let len = stock_length + 0.5;
        pockets.push(json!({
            "width": num_f(side_width), "length": num_f(len), "depth": num_f(relief_depth),
            "cx": 0.0, "cy": num_f(side_center), "face_selector": ">Z", "open_sides": ["+y", "+x", "-x"],
            "profile": {"type": "rect", "length": num_f(len), "width": num_f(side_width), "cx": 0.0, "cy": num_f(side_center)},
        }));
        pockets.push(json!({
            "width": num_f(side_width), "length": num_f(len), "depth": num_f(relief_depth),
            "cx": 0.0, "cy": num_f(-side_center), "face_selector": ">Z", "open_sides": ["-y", "+x", "-x"],
            "profile": {"type": "rect", "length": num_f(len), "width": num_f(side_width), "cx": 0.0, "cy": num_f(-side_center)},
        }));
    }
    if length_step >= 1.0 && end_length >= 2.0 {
        let end_center = (upper_length / 2.0) + (end_length / 2.0);
        let wid = upper_width + 0.5;
        pockets.push(json!({
            "width": num_f(wid), "length": num_f(end_length), "depth": num_f(relief_depth),
            "cx": num_f(end_center), "cy": 0.0, "face_selector": ">Z", "open_sides": ["+x"],
            "profile": {"type": "rect", "length": num_f(end_length), "width": num_f(wid), "cx": num_f(end_center), "cy": 0.0},
        }));
        pockets.push(json!({
            "width": num_f(wid), "length": num_f(end_length), "depth": num_f(relief_depth),
            "cx": num_f(-end_center), "cy": 0.0, "face_selector": ">Z", "open_sides": ["-x"],
            "profile": {"type": "rect", "length": num_f(end_length), "width": num_f(wid), "cx": num_f(-end_center), "cy": 0.0},
        }));
    }
    if pockets.is_empty() {
        return Ok(None);
    }

    Ok(Some(json!({
        "face_selector": ">Z",
        "base_height": num_f(base_height),
        "upper_width": num_f(upper_width),
        "upper_length": num_f(upper_length),
        "relief_depth": num_f(relief_depth),
        "pockets": pockets,
        "confidence": or_v(get(recognized_profile, "confidence"), json!("inferred")),
        "source_feature_id": get(recognized_profile, "id"),
    })))
}

// py: backend/app/services/machining_plan.py::_top_seat_plan @ cdabb5813413
pub fn _top_seat_plan(top_holes: &[&Value], threads: &[Value], dims: &Value, housing_plan: Option<&Value>)
    -> ScResult<Option<Value>> {
    let hole_pairs = _thread_holes(threads, top_holes);
    let mut seat_holes: Vec<&Value> =
        hole_pairs.iter().filter_map(|(_, hole)| hole.filter(|h| truthy(h) && _is_top_access_hole(h))).collect();
    if seat_holes.len() < 2 {
        let top_diameters = py_sorted_by_key(
            top_holes.iter().map(|hole| or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap()),
            |v| PyFloat(*v),
            false,
        );
        let median = if top_diameters.is_empty() { 0.0 } else { top_diameters[top_diameters.len() / 2] };
        seat_holes = top_holes
            .iter()
            .filter(|hole| {
                or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() <= py_max2(median, 8.0)
                    && (or_num(_hole_center_value(hole, "y"), Some(dk(dims, "y_center"))).unwrap() - dk(dims, "y_center")).abs()
                        <= dk(dims, "width") * 0.28
            })
            .copied()
            .collect();
    }
    if seat_holes.len() < 2 {
        return Ok(None);
    }

    let xs: Vec<Option<f64>> = seat_holes.iter().map(|hole| _hole_center_value(hole, "x")).collect();
    let ys: Vec<Option<f64>> = seat_holes.iter().map(|hole| _hole_center_value(hole, "y")).collect();
    let diameters: Vec<f64> = seat_holes.iter().map(|hole| or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap()).collect();
    if xs.iter().any(|v| v.is_none()) || ys.iter().any(|v| v.is_none()) {
        return Ok(None);
    }
    let xs: Vec<f64> = xs.into_iter().flatten().collect();
    let ys: Vec<f64> = ys.into_iter().flatten().collect();
    let min_x = xs.iter().skip(1).fold(xs[0], |a, b| py_min2(a, *b));
    let max_x = xs.iter().skip(1).fold(xs[0], |a, b| py_max2(a, *b));
    let center_x = (min_x + max_x) / 2.0 - dk(dims, "x_center");
    let center_y = (py_sum_f64(ys.iter().copied(), 0.0) / ys.len() as f64) - dk(dims, "y_center");
    let max_diameter = if diameters.is_empty() { 6.0 } else { diameters.iter().skip(1).fold(diameters[0], |a, b| py_max2(a, *b)) };
    let upper_width = match housing_plan {
        Some(h) if truthy(h) => fitem(h, "upper_width")?,
        _ => dk(dims, "width"),
    };
    let span = max_x - min_x;
    let (l, w, h) = (dk(dims, "length"), dk(dims, "width"), dk(dims, "height"));
    let length = _clamp(span + py_max2(max_diameter * 2.5, l * 0.09), l * 0.18, l * 0.5);
    let width = _clamp(upper_width * 0.46, py_max2(max_diameter * 2.25, 8.0), w * 0.55);
    let depth = _clamp(h * 0.055, 1.0, py_min2(4.0, h * 0.16));
    Ok(Some(json!({
        "width": num_f(width),
        "length": num_f(length),
        "depth": num_f(depth),
        "cx": num_f(center_x),
        "cy": num_f(center_y),
        "face_selector": ">Z",
        "confidence": "inferred",
    })))
}

// py: backend/app/services/machining_plan.py::_structured_planar_feature_payload @ 553b02ec6fba
pub fn _structured_planar_feature_payload(feature: &Value, dims: &Value) -> ScResult<Option<Value>> {
    let length = _number(get(feature, "length"));
    let width = _number(get(feature, "width"));
    let depth = _number(get(feature, "depth"));
    let center = get(feature, "center");
    if !num_truthy(length) || !num_truthy(width) || !num_truthy(depth) || !is_dict(center) || !truthy(center) {
        return Ok(None);
    }
    let (length, width, depth) = (length.unwrap(), width.unwrap(), depth.unwrap());
    if length <= 0.0 || width <= 0.0 || depth <= 0.0 {
        return Ok(None);
    }
    let side = py_str(or(or(get(feature, "face_selector"), get(feature, "side")), &json!(">Z")));
    let selector = side.replace('+', ">").replace('-', "<");
    let (u, v, axis, sign) = match crate::milling_setup_frame::face_axes(&selector) {
        Ok(axes) => axes,
        Err(e) if e.py_type() == "ValueError" => return Ok(None),
        Err(e) => return Err(e),
    };
    let (center_x, center_y) = (_number(get(center, &u)), _number(get(center, &v)));
    let uc = dk(dims, &format!("{u}_center"));
    let vc = dk(dims, &format!("{v}_center"));
    let cx = center_x.unwrap_or(uc) - uc;
    let cy = center_y.unwrap_or(vc) - vc;
    let dimension = |a: &str| match a {
        "x" => "length",
        "y" => "width",
        _ => "height",
    };
    let max_length = dk(dims, dimension(&u)) + (CNC_STOCK_ALLOWANCE_MM * 2.0);
    let max_width = dk(dims, dimension(&v)) + (CNC_STOCK_ALLOWANCE_MM * 2.0);
    let max_depth = dk(dims, dimension(&axis)) + CNC_STOCK_ALLOWANCE_MM;
    let mut payload = json!({
        "length": num_f(_clamp(length, 0.1, max_length)),
        "width": num_f(_clamp(width, 0.1, max_width)),
        "depth": num_f(_clamp(depth, 0.1, max_depth)),
        "cx": num_f(cx),
        "cy": num_f(cy),
        "face_selector": selector,
    });
    if let Some(floor) = _number(get(feature, "floor_coordinate_mm")) {
        set(&mut payload, "floor_plane_mm", num_f(sign as f64 * (floor - dk(dims, &format!("{axis}_center")))));
        // The reach of the pocket (#878): from the highest part face near it down to its floor.
        let top = match _number(get(feature, "reach_top_mm")) {
            Some(t) => t,
            None => {
                if sign > 0 {
                    dk(dims, &format!("{axis}_max"))
                } else {
                    dk(dims, &format!("{axis}_min"))
                }
            }
        };
        set(&mut payload, "reach_floor_depth", rnd((top - floor).abs(), 4));
        let mut reach_center = JsonMap::new();
        reach_center.insert(u.clone(), num_f(uc + cx));
        reach_center.insert(v.clone(), num_f(vc + cy));
        set(&mut payload, "reach_center", Value::Object(reach_center));
        set(&mut payload, "reach_radius", rnd(py_hypot_n(&[length, width]) / 2.0, 4));
    }
    let profile = get(feature, "profile");
    if is_dict(profile) && items_if_list(get(profile, "points")).len() >= 3 {
        set(&mut payload, "profile", profile.clone());
        let islands = Value::Array(as_list(get(feature, "islands")).to_vec());
        set(&mut payload, "islands", islands.clone());
        if let Some(limit) = island_gap_limit(profile, &islands)? {
            set(&mut payload, "max_tool_diameter", num_f(limit));
        }
        if num_truthy(_number(get(feature, "rest_from_diameter"))) {
            // The rest of a larger step (`turned_features.lug_pockets`): contours of the small end mill.
            set(&mut payload, "rest_from_diameter", opt_f(_number(get(feature, "rest_from_diameter"))));
            set(&mut payload, "finish_allowance", json!(0.0));
        }
    }
    Ok(Some(payload))
}

// py: backend/app/services/machining_plan.py::island_gap_limit @ e3b30ae037a3
/// The largest first cutter of a pocket with islands (SubCAD `pocket_tool_limit`, #878). None without islands.
/// Port note: the distances are the GEOS facet distances, written in Rust (`geometry`); `make_valid` keeps a valid
/// outline as it is, and the port does not repair an invalid outline.
pub fn island_gap_limit(profile: &Value, islands: &Value) -> ScResult<Option<f64>> {
    const CAUGHT: [&str; 3] = ["TypeError", "ValueError", "IndexError"];
    let mut shapes: Vec<shapely::Geometry> = vec![];
    for item in items_if_list(islands) {
        let points = if is_dict(item) { get(item, "points") } else { &NONE };
        if let Value::Array(list) = points {
            if list.len() >= 3 {
                match geometry::polygon_of(points).and_then(|polygon| polygon.make_valid()) {
                    Ok(shape) => shapes.push(shape),
                    Err(error) if geometry::caught(&error, &CAUGHT) => continue,
                    Err(error) => return Err(error),
                }
            }
        }
    }
    if shapes.is_empty() {
        return Ok(None);
    }
    let wall = match item(profile, "points")
        .and_then(geometry::polygon_of)
        .and_then(|polygon| polygon.make_valid())
        .and_then(|shape| shape.boundary())
    {
        Ok(wall) => wall,
        Err(error) if geometry::caught(&error, &["TypeError", "ValueError", "IndexError", "KeyError"]) => return Ok(None),
        Err(error) => return Err(error),
    };
    let mut gaps: Vec<f64> = vec![];
    for shape in &shapes {
        gaps.push(wall.distance(shape)?);
    }
    for (index, first) in shapes.iter().enumerate() {
        for second in &shapes[index + 1..] {
            gaps.push(first.distance(second)?);
        }
    }
    let positive: Vec<f64> = gaps.into_iter().filter(|gap| *gap > 1e-6).collect();
    if positive.is_empty() {
        return Ok(None);
    }
    let smallest = positive.iter().skip(1).fold(positive[0], |a, b| py_min2(a, *b));
    let limit = smallest - 2.0 * POCKET_FINISH_ALLOWANCE_MM;
    Ok(if limit > 0.0 { Some(py_round(limit, 4)) } else { None })
}

// py: backend/app/services/machining_plan.py::_through_feature @ 9e7ee9546690
/// An opening through the part (#1493) cut from `face`: its far end is the other end of its range.
pub fn _through_feature(feature: &Value, face: &str) -> ScResult<Value> {
    let (low, high) = through_range(feature)?;
    let far = if face.starts_with('>') { low } else { high };
    let mut pairs = vec![("face_selector", json!(face))];
    if _number(&far).is_some() {
        pairs.push(("floor_coordinate_mm", far));
    }
    Ok(merged(feature, pairs))
}

// py: backend/app/services/machining_plan.py::_structured_planar_features @ 8db21990496d
pub fn _structured_planar_features(features: &[Value], dims: &Value) -> ScResult<Vec<(Value, Value)>> {
    let mut planned = vec![];
    for feature in features {
        if !is_dict(feature) {
            continue;
        }
        let payload = match _structured_planar_feature_payload(feature, dims)? {
            Some(p) if truthy(&p) => p,
            _ => continue,
        };
        if get_str(get(feature, "boundary_check"), "status") != Some("enclosed")
            && dk(&payload, "length") >= dk(dims, "length") * 0.98
            && dk(&payload, "width") >= dk(dims, "width") * 0.98
        {
            // Skipped as a broad planar face; not specific enough for a standalone pocket preview.
            continue;
        }
        planned.push((feature.clone(), payload));
    }
    Ok(planned)
}

// py: backend/app/services/machining_plan.py::_rectangular_outer_profile @ 03282450c05c
/// Python default: `legacy_brep_order=False`.
pub fn _rectangular_outer_profile(profile: &Value, legacy_brep_order: bool) -> Option<Value> {
    let points = get(profile, "points");
    let segments = or(get(profile, "segments"), &NONE);
    let segments: &[Value] = match (points, segments) {
        (Value::Array(_), Value::Array(s)) => s,
        (Value::Array(_), Value::Null) => &[],
        _ => return None,
    };
    if segments.iter().any(|segment| !is_dict(segment) || get_str(segment, "type") != Some("line")) {
        return None;
    }
    let mut coordinates: Vec<(f64, f64)> = vec![];
    for point in as_list(points) {
        let pair = match point {
            Value::Array(a) if a.len() == 2 && !a.iter().any(|v| v.is_boolean()) => a,
            _ => return None,
        };
        let x = _number(&pair[0]).filter(|v| v.is_finite())?;
        let y = _number(&pair[1]).filter(|v| v.is_finite())?;
        coordinates.push((x, y));
    }
    if !coordinates.is_empty() && coordinates[0] == coordinates[coordinates.len() - 1] {
        coordinates.pop();
    }
    // v4 traversed native wires in order but sampled reversed edges backwards.
    if legacy_brep_order {
        let mut unique: Vec<(f64, f64)> = vec![];
        for c in coordinates {
            if !unique.contains(&c) {
                unique.push(c);
            }
        }
        coordinates = unique;
    }
    let distinct = |values: Vec<f64>| {
        let mut out: Vec<f64> = vec![];
        for v in values {
            if !out.contains(&v) {
                out.push(v);
            }
        }
        py_sorted_by_key(out, |v| PyFloat(*v), false)
    };
    let unique_count = {
        let mut seen: Vec<(f64, f64)> = vec![];
        for c in &coordinates {
            if !seen.contains(c) {
                seen.push(*c);
            }
        }
        seen.len()
    };
    if coordinates.len() != 4 || unique_count != 4 {
        return None;
    }
    let xs = distinct(coordinates.iter().map(|p| p.0).collect());
    let ys = distinct(coordinates.iter().map(|p| p.1).collect());
    if xs.len() != 2 || ys.len() != 2 {
        return None;
    }
    let corners: Vec<(f64, f64)> = xs.iter().flat_map(|x| ys.iter().map(move |y| (*x, *y))).collect();
    if !(coordinates.iter().all(|c| corners.contains(c)) && corners.iter().all(|c| coordinates.contains(c))) {
        return None;
    }
    if !legacy_brep_order {
        let n = coordinates.len();
        if (0..n).any(|i| {
            let (first, second) = (coordinates[i], coordinates[(i + 1) % n]);
            first.0 != second.0 && first.1 != second.1
        }) {
            return None;
        }
    }
    Some(json!({
        "type": "rect",
        "length": num_f(xs[1] - xs[0]),
        "width": num_f(ys[1] - ys[0]),
        "cx": num_f((xs[0] + xs[1]) / 2.0),
        "cy": num_f((ys[0] + ys[1]) / 2.0),
    }))
}

/// `math.dist(a[:2], b[:2])` (TypeError for a value that is no number).
fn dist2(a: &[Value], b: &[Value]) -> ScResult<f64> {
    let n = a.len().min(2).min(b.len());
    if a.len().min(2) != b.len().min(2) {
        return Err(ScError::value_error("both points must have the same number of dimensions"));
    }
    let mut diffs = vec![];
    for i in 0..n {
        let (p, q) = (&a[i], &b[i]);
        if !is_number(p) || !is_number(q) {
            return Err(ScError::type_error("must be real number"));
        }
        diffs.push(py_float(p)? - py_float(q)?);
    }
    Ok(py_hypot_n(&diffs))
}

// py: backend/app/services/machining_plan.py::_distinct_points @ 1af23d8929f7
/// The outline points with no two neighbours nearer than `gap` mm (SubCAD refuses repeated vertices, #878).
/// Python default: `gap=0.02`.
pub fn _distinct_points(points: &Value, gap: Option<f64>) -> ScResult<Vec<Value>> {
    let gap = gap.unwrap_or(0.02);
    let mut result: Vec<Vec<Value>> = vec![];
    for point in as_list(points) {
        let point = match point {
            Value::Array(a) if a.len() >= 2 => a,
            _ => continue,
        };
        if result.is_empty() || dist2(result.last().unwrap(), point)? > gap {
            result.push(point.clone());
        }
    }
    if result.len() >= 2 && dist2(&result[0], result.last().unwrap())? <= gap {
        result.pop();
    }
    Ok(result.into_iter().map(Value::Array).collect())
}

// py: backend/app/services/machining_plan.py::_outer_profile_payload @ 6a31eab25ab7
/// The outline of the outside profile: the first profile whose box covers the part box `span`.
/// Python defaults: `legacy_brep_order=False`, `span=None`.
pub fn _outer_profile_payload(profiles: &[Value], legacy_brep_order: bool, span: Option<(f64, f64)>)
    -> ScResult<Option<Value>> {
    for feature in profiles {
        if !is_dict(feature) {
            continue;
        }
        let profile = get(feature, "profile");
        if !is_dict(profile) {
            continue;
        }
        let points = _distinct_points(get(profile, "points"), None)?;
        if let Some(span) = span {
            if points.len() >= 3 {
                let coords = |i: usize| -> ScResult<Vec<f64>> {
                    points.iter().map(|p| py_float(&as_list(p)[i])).collect()
                };
                let (xs, ys) = (coords(0)?, coords(1)?);
                let extent = |v: &[f64]| {
                    v.iter().skip(1).fold(v[0], |a, b| py_max2(a, *b)) - v.iter().skip(1).fold(v[0], |a, b| py_min2(a, *b))
                };
                if extent(&xs) < span.0 - 0.5 || extent(&ys) < span.1 - 0.5 {
                    continue;
                }
            }
        }
        if points.len() >= 3 {
            let profile = merged(profile, vec![("points", Value::Array(points))]);
            let rect = _rectangular_outer_profile(&profile, legacy_brep_order);
            let feature_id = or(or(get(feature, "id"), get(feature, "source_region_id")), &json!("outer-profile")).clone();
            return Ok(Some(json!({
                "profile": rect.filter(|r| truthy(r)).unwrap_or(profile),
                "feature_id": py_str(&feature_id),
                "confidence": str_or(feature, "confidence", "exact"),
                "coverage_note": get(feature, "coverage_note"),
            })));
        }
    }
    Ok(None)
}

// py: backend/app/services/machining_plan.py::_group_holes @ fae14c59390d
pub fn _group_holes(holes: &[Value], dims: &Value, top: bool) -> Vec<Value> {
    let mut groups: IndexMap<String, Value> = IndexMap::new();
    for (index, hole) in holes.iter().enumerate() {
        let index = index + 1;
        let diameter = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
        let depth = or_num(_number(get(hole, "depth")), Some(dk(dims, "height"))).unwrap();
        let access = if top { "top" } else { "side" };
        let mut selector = ">Z".to_string();
        if !top {
            selector = _side_face_coords(hole, dims).map(|s| s.0).unwrap_or_else(|| "side-review".into());
        }
        let largest = py_max2(py_max2(dk(dims, "length"), dk(dims, "width")), dk(dims, "height"));
        let through = if top { depth >= dk(dims, "height") * 0.85 } else { depth >= largest * 0.5 };
        let key = format!(
            "{access}|{selector}|{}|{}|{}",
            py_float_repr(py_round(diameter, 3)),
            py_float_repr(py_round(depth, 3)),
            if through { "True" } else { "False" }
        );
        let group = groups.entry(key).or_insert_with(|| {
            json!({"diameter": num_f(diameter), "depth": num_f(depth), "through": through, "selector": selector, "holes": []})
        });
        if let Value::Array(list) = &mut group["holes"] {
            list.push(json!([index, hole]));
        }
    }
    groups.into_values().collect()
}

// py: backend/app/services/machining_plan.py::_drill_feature_payload @ fa4d4736f94c
pub fn _drill_feature_payload(hole: &Value, dims: &Value, index: usize, top: bool) -> Option<Value> {
    let diameter = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
    if diameter <= 0.0 {
        return None;
    }
    let largest = py_max2(py_max2(dk(dims, "length"), dk(dims, "width")), dk(dims, "height"));
    let depth = or_num(_number(get(hole, "depth")), Some(if top { dk(dims, "height") } else { largest })).unwrap();
    if top {
        let (cx, cy) = _top_face_coords(hole, dims);
        return Some(json!({
            "id": _hole_key(hole, index),
            "diameter": num_f(diameter),
            "depth": num_f(py_min2(py_max2(depth, 0.1), dk(dims, "height") + 2.0)),
            "cx": num_f(cx),
            "cy": num_f(cy),
            "through": depth >= dk(dims, "height") * 0.85,
            "face_selector": ">Z",
        }));
    }
    let (selector, cx, cy) = _side_face_coords(hole, dims)?;
    Some(json!({
        "id": _hole_key(hole, index),
        "diameter": num_f(diameter),
        "depth": num_f(py_max2(depth, 0.1)),
        "cx": num_f(cx),
        "cy": num_f(cy),
        "through": depth >= largest * 0.5,
        "face_selector": selector,
    }))
}

fn _open_side_direction(open_side: Option<&str>) -> Option<[f64; 3]> {
    let trimmed = open_side?.trim();
    if trimmed.len() != 2 {
        return None;
    }
    let sign = match trimmed.as_bytes()[0] {
        b'+' | b'>' => 1.0,
        b'-' | b'<' => -1.0,
        _ => return None,
    };
    match trimmed.as_bytes()[1].to_ascii_lowercase() {
        b'x' => Some([sign, 0.0, 0.0]),
        b'y' => Some([0.0, sign, 0.0]),
        b'z' => Some([0.0, 0.0, sign]),
        _ => None,
    }
}

fn _open_side_selector(open_side: Option<&str>) -> Option<String> {
    let trimmed = open_side?.trim();
    if trimmed.len() != 2 {
        return None;
    }
    let prefix = match trimmed.as_bytes()[0] {
        b'+' | b'>' => '>',
        b'-' | b'<' => '<',
        _ => return None,
    };
    let axis = trimmed.as_bytes()[1].to_ascii_uppercase() as char;
    if matches!(axis, 'X' | 'Y' | 'Z') {
        Some(format!("{prefix}{axis}"))
    } else {
        None
    }
}

// py: backend/app/services/machining_plan.py::_hole_on_countersink_axis @ 91f53ba16523
/// The hole of the countersink's diameter whose axis is the countersink axis (#462).
pub fn _hole_on_countersink_axis<'a>(countersink: &Value, center: (f64, f64, f64), holes: &[&'a Value]) -> Option<&'a Value> {
    let cs_dir: Option<[f64; 3]> = {
        let axis = get(countersink, "axis");
        if is_dict(axis) {
            match (_number(get(axis, "x")), _number(get(axis, "y")), _number(get(axis, "z"))) {
                (Some(x), Some(y), Some(z)) => {
                    let norm = (x * x + y * y + z * z).sqrt();
                    if norm > 0.0 { Some([x / norm, y / norm, z / norm]) } else { None }
                }
                _ => _open_side_direction(get_str(countersink, "open_side")),
            }
        } else {
            _open_side_direction(get_str(countersink, "open_side"))
        }
    };
    let minor_opt = _number(get(countersink, "minor_diameter")).filter(|v| *v > 0.0);
    let major_opt = _number(or(
        or(get(countersink, "major_diameter"), get(countersink, "countersink_diameter")),
        get(countersink, "outer_diameter"),
    ))
    .filter(|v| *v > 0.0);
    let diam_opt = _number(get(countersink, "diameter")).filter(|v| *v > 0.0);
    // Pilot diameter is explicit `minor_diameter`, or `diameter` when distinct from and smaller than `major_diameter`.
    let pilot_opt = minor_opt.or_else(|| match (diam_opt, major_opt) {
        (Some(d), Some(m)) if d < m - 1e-6 => Some(d),
        (Some(d), None) => Some(d),
        _ => None,
    });
    let upper_bound = major_opt.or(diam_opt);
    let center = [center.0, center.1, center.2];
    let mut best_fallback: Option<(f64, &'a Value)> = None;
    for hole in holes {
        let hole_center = get(hole, "center");
        let point: Vec<Option<f64>> = ["x", "y", "z"].iter().map(|key| _number(get(hole_center, key))).collect();
        if point.iter().any(|v| v.is_none()) {
            continue;
        }
        let hole_d = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
        if hole_d <= 0.0 {
            continue;
        }
        let point: Vec<f64> = point.into_iter().flatten().collect();
        let hole_axis = get(hole, "axis");
        let hole_dir: Option<[f64; 3]> = if is_dict(hole_axis) && truthy(hole_axis) {
            let values: Vec<f64> =
                ["x", "y", "z"].iter().map(|key| or_num(_number(get(hole_axis, key)), Some(0.0)).unwrap()).collect();
            let size = py_sum_f64(values.iter().map(|v| v * v), 0.0).sqrt();
            if size > 0.0 { Some([values[0] / size, values[1] / size, values[2] / size]) } else { None }
        } else {
            None
        };
        let direction = match (cs_dir, hole_dir) {
            (Some(cd), Some(hd)) => {
                if (cd[0] * hd[0] + cd[1] * hd[1] + cd[2] * hd[2]).abs() < 0.999 {
                    continue;
                }
                cd
            }
            (Some(cd), None) => cd,
            (None, Some(hd)) => hd,
            (None, None) => continue,
        };
        let offset = [point[0] - center[0], point[1] - center[1], point[2] - center[2]];
        let along = offset[0] * direction[0] + offset[1] * direction[1] + offset[2] * direction[2];
        let perp = py_max2(offset[0] * offset[0] + offset[1] * offset[1] + offset[2] * offset[2] - along * along, 0.0).sqrt();
        if perp > 0.05 {
            continue;
        }
        if let Some(pilot) = pilot_opt {
            if (hole_d - pilot).abs() <= 0.05 {
                return Some(*hole);
            }
        }
        // Fallback when `countersink["diameter"]` stores the major cone diameter or pilot differs slightly:
        // match the nearest coaxial hole narrower than the cone's major diameter within the hole's axial span.
        if let Some(upper) = upper_bound {
            if hole_d < upper + 0.05 {
                let hole_depth = or_num(_number(get(hole, "depth")), Some(50.0)).unwrap();
                let dist = along.abs();
                if dist <= hole_depth * 0.5 + 3.0
                    && best_fallback.map_or(true, |(best_d, _)| dist < best_d)
                {
                    best_fallback = Some((dist, *hole));
                }
            }
        }
    }
    best_fallback.map(|(_, h)| h)
}

// py: backend/app/services/machining_plan.py::_find_hole_for_countersink @ c35d35bfc5da
pub fn _find_hole_for_countersink<'a>(countersink: &Value, holes: &[&'a Value]) -> Option<&'a Value> {
    let linked_id = get(countersink, "linked_hole_id");
    if truthy(linked_id) {
        let linked_str = py_str(linked_id);
        for hole in holes {
            if py_eq(get(hole, "id"), linked_id)
                || py_eq(get(hole, "face_id"), linked_id)
                || py_eq(get(hole, "feature_id"), linked_id)
                || as_list(get(hole, "source_face_ids")).iter().any(|fid| py_str(fid) == linked_str)
            {
                return Some(*hole);
            }
        }
    }
    let center = get(countersink, "center");
    if !is_dict(center) {
        return None;
    }
    let cx = _number(get(center, "x"))?;
    let cy = _number(get(center, "y"))?;
    let cz = _number(get(center, "z"))?;
    if let Some(on_axis) = _hole_on_countersink_axis(countersink, (cx, cy, cz), holes) {
        return Some(on_axis);
    }
    for hole in holes {
        let hole_center = get(hole, "center");
        let (hx, hy, hz) = match (_number(get(hole_center, "x")), _number(get(hole_center, "y")), _number(get(hole_center, "z"))) {
            (Some(x), Some(y), Some(z)) => (x, y, z),
            _ => continue,
        };
        if (cx - hx).abs() <= 0.75 && (cy - hy).abs() <= 0.75 && (cz - hz).abs() <= 0.75 {
            return Some(*hole);
        }
    }
    None
}

fn key_of_hole(key_of: &HashMap<usize, String>, hole: &Value) -> ScResult<String> {
    key_of.get(&hole_id(hole)).cloned().ok_or_else(|| ScError::key_error(format!("{}", hole_id(hole))))
}

/// Filter `cutters` for `key`, falling back to canonical family aliases when no cutter
/// explicitly lists `key` (e.g. STEP metadata `alloy_steel_4140` vs shop crib `steel_4140`).
pub(crate) fn cutters_for_material_aliased(
    cutters: Option<&OwnedCutters>,
    key: Option<&str>,
) -> Option<OwnedCutters> {
    let cutters = cutters?;
    let Some(raw) = key.filter(|k| !k.is_empty()) else {
        return crate::milling_hole_methods::cutters_for_material(Some(cutters), key);
    };
    let has_exact_match = cutters.items.iter().any(|cutter| {
        as_dict(cutter).map_or(false, |map| map.contains_key("materials"))
            && as_list(get(cutter, "materials")).iter().any(|v| v.as_str() == Some(raw))
    });
    if has_exact_match {
        return crate::milling_hole_methods::cutters_for_material(Some(cutters), Some(raw));
    }
    let canonical = if let Some(grade) = raw.strip_prefix("alloy_steel_") {
        Some(format!("steel_{grade}"))
    } else if let Some(grade) = raw.strip_prefix("carbon_steel_") {
        Some(format!("steel_{grade}"))
    } else if let Some(grade) = raw.strip_prefix("mild_steel_") {
        Some(format!("steel_{grade}"))
    } else if let Some(grade) = raw.strip_prefix("stainless_steel_") {
        Some(format!("stainless_{grade}"))
    } else if let Some(grade) = raw.strip_prefix("aluminium_") {
        Some(format!("aluminum_{grade}"))
    } else if let Some(grade) = raw.strip_prefix("copper_alloy_") {
        Some(format!("copper_{grade}"))
    } else {
        None
    };
    if let Some(alt) = canonical.as_deref() {
        let has_alt_match = cutters.items.iter().any(|cutter| {
            as_dict(cutter).map_or(false, |map| map.contains_key("materials"))
                && as_list(get(cutter, "materials")).iter().any(|v| v.as_str() == Some(alt))
        });
        if has_alt_match {
            return crate::milling_hole_methods::cutters_for_material(Some(cutters), Some(alt));
        }
    }
    crate::milling_hole_methods::cutters_for_material(Some(cutters), Some(raw))
}

// py: backend/app/services/machining_plan.py::_entry_cone_items @ fa44fe4cd37e
/// The entry chamfer of each end of each planned hole (d2o#1363). A countersink item of the same hole and size takes
/// the cones of that end instead (its `face_ids`, changed in place in `countersinks`).
pub fn _entry_cone_items(part_faces: &[Value], holes: &[&Value], countersinks: &mut Vec<Value>, dims: &Value,
                         hole_face: &dyn Fn(&Value) -> Option<String>, placed: &dyn Fn(&Value, &str) -> ScResult<(f64, f64)>,
                         key_of: &HashMap<usize, String>) -> ScResult<Vec<Value>> {
    let cones: Vec<&Value> = part_faces
        .iter()
        .filter(|face| is_dict(face) && get_str(face, "type") == Some("cone") && truthy(get(face, "id")))
        .collect();
    // The cones that a countersink item names already: by its face ids, or by its own id.
    let mut taken: IndexSet<String> = IndexSet::new();
    for item in countersinks.iter() {
        for face in as_list(get(item, "face_ids")) {
            taken.insert(py_str(face));
        }
    }
    for item in countersinks.iter() {
        if let Some(face) = crate::face_check::_face_number(get(item, "id")).filter(|f| !f.is_empty()) {
            taken.insert(face);
        }
    }
    let faces_value = Value::Array(part_faces.to_vec());
    let mut items: Vec<Value> = vec![];
    for hole in holes {
        let face = hole_face(hole);
        let diameter = _number(get(hole, "diameter"));
        let (face, diameter) = match (face, diameter) {
            (Some(f), Some(d)) if d != 0.0 => (f, d),
            _ => continue,
        };
        let axis = face[1..2].to_lowercase();
        // Collect the linked hole's actual axial span from its B-rep cylinder faces so recessed
        // entry cones on stepped surfaces choose the end of the hole they sit on rather than the
        // nearest face of the overall part bounding box.
        let hole_face_ids: IndexSet<String> = {
            let source = get(hole, "source_face_ids");
            if truthy(source) {
                as_list(source).iter().filter(|v| truthy(v)).map(py_str).collect()
            } else if truthy(get(hole, "face_id")) {
                [py_str(get(hole, "face_id"))].into_iter().collect()
            } else {
                IndexSet::new()
            }
        };
        let mut hole_span: Option<(f64, f64)> = None;
        for pf in part_faces {
            if !is_dict(pf) || !hole_face_ids.contains(&py_str(get(pf, "id"))) {
                continue;
            }
            let axial = as_list(get(get(pf, "analytic_geometry"), "axial_range_mm"));
            let (a, b) = if axial.len() == 2 {
                match (_number(&axial[0]), _number(&axial[1])) {
                    (Some(x), Some(y)) => (py_min2(x, y), py_max2(x, y)),
                    _ => continue,
                }
            } else {
                let b = get(pf, "bbox");
                match (_number(get(b, &format!("{axis}_min"))), _number(get(b, &format!("{axis}_max")))) {
                    (Some(x), Some(y)) => (py_min2(x, y), py_max2(x, y)),
                    _ => continue,
                }
            };
            hole_span = Some(match hole_span {
                Some((lo, hi)) => (py_min2(lo, a), py_max2(hi, b)),
                None => (a, b),
            });
        }
        let part = json!({"faces": faces_value, "holes": [hole]});
        let mut ends: IndexMap<String, Vec<&Value>> = IndexMap::new();
        for cone in &cones {
            if taken.contains(&py_str(get(cone, "id"))) {
                continue;
            }
            let (found, role) = crate::face_check::_hole_cone(cone, &part, &json!({}))?;
            if !(found.map_or(false, |f| py_eq(f, hole)) && role.as_deref() == Some("entry")) {
                continue;
            }
            // Reject steep structural/collet tapers (e.g. 10° Morse/collet bore tapers) and unrelated coaxial
            // cones whose minor diameter is far larger than this hole's diameter (d2o#2303, PT-009515).
            let cone_analytic = get(cone, "analytic_geometry");
            if let Some(inc_deg) = _number(get(cone_analytic, "included_angle_deg"))
                .or_else(|| _number(get(cone, "angle")))
                .filter(|a| *a > 0.0)
            {
                if !(45.0..=150.0).contains(&inc_deg) {
                    continue;
                }
            }
            if let Some(minor_d) = _number(get(cone_analytic, "minor_diameter_mm"))
                .or_else(|| _number(get(cone_analytic, "minor_radius_mm")).map(|r| r * 2.0))
            {
                if minor_d > diameter + 2.0 {
                    continue;
                }
            }
            let bbox = get(cone, "bbox");
            let (low, high) = match (_number(get(bbox, &format!("{axis}_min"))), _number(get(bbox, &format!("{axis}_max")))) {
                (Some(l), Some(h)) => (l, h),
                _ => continue,
            };
            let open_side_str = get_str(cone, "open_side")
                .or_else(|| get_str(get(cone, "analytic_geometry"), "open_side"));
            let side = if let Some(open_side) = open_side_str {
                let trimmed = open_side.trim();
                if trimmed.len() == 2 && trimmed[1..2].eq_ignore_ascii_case(&axis) && trimmed.starts_with('+') {
                    ">"
                } else if trimmed.len() == 2 && trimmed[1..2].eq_ignore_ascii_case(&axis) && trimmed.starts_with('-') {
                    "<"
                } else {
                    let middle = (low + high) / 2.0;
                    if let Some((h_lo, h_hi)) = hole_span {
                        if (h_hi - middle).abs() <= (middle - h_lo).abs() { ">" } else { "<" }
                    } else if dk(dims, &format!("{axis}_max")) - middle <= middle - dk(dims, &format!("{axis}_min")) {
                        ">"
                    } else {
                        "<"
                    }
                }
            } else {
                // Pick the end of the hole the cone sits on (handles recessed steps), falling back to dims.
                let middle = (low + high) / 2.0;
                if let Some((h_lo, h_hi)) = hole_span {
                    if (h_hi - middle).abs() <= (middle - h_lo).abs() { ">" } else { "<" }
                } else if dk(dims, &format!("{axis}_max")) - middle <= middle - dk(dims, &format!("{axis}_min")) {
                    ">"
                } else {
                    "<"
                }
            };
            ends.entry(format!("{side}{}", axis.to_uppercase())).or_default().push(cone);
        }
        for (selector, found) in ends {
            let widths: Vec<f64> = found
                .iter()
                .map(|cone| {
                    let bbox = get(cone, "bbox");
                    let spans: Vec<f64> = ["x", "y", "z"]
                        .iter()
                        .filter(|other| **other != axis)
                        .map(|other| {
                            or_num(_number(get(bbox, &format!("{other}_max"))), Some(0.0)).unwrap()
                                - or_num(_number(get(bbox, &format!("{other}_min"))), Some(0.0)).unwrap()
                        })
                        .collect();
                    py_max2(spans[0], spans[1])
                })
                .collect();
            let width = widths.iter().skip(1).fold(widths[0], |a, b| py_max2(a, *b));
            let face_ids = py_sorted_by_key(
                found.iter().map(|cone| py_str(get(cone, "id"))),
                |name: &String| {
                    let rest: String = name.chars().skip(1).collect();
                    if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                        rest.parse::<i128>().unwrap_or(0)
                    } else {
                        0
                    }
                },
                false,
            );
            let key = key_of_hole(key_of, hole)?;
            let same = countersinks.iter_mut().find(|item| {
                get(item, "hole_id").as_str() == Some(key.as_str())
                    && get(item, "face_selector").as_str() == Some(selector.as_str())
                    && !truthy(get(item, "face_ids"))
                    && (or_num(_number(get(item, "countersink_diameter")), Some(0.0)).unwrap() - width).abs()
                        <= py_max2(0.3, 0.05 * width)
            });
            if let Some(same) = same {
                set(same, "face_ids", json!(face_ids));
                continue;
            }
            let cone_angle = found
                .iter()
                .find_map(|cone| {
                    _number(get(get(cone, "analytic_geometry"), "included_angle_deg"))
                        .or_else(|| _number(get(cone, "angle")))
                        .filter(|a| *a > 1.0 && *a < 179.0)
                });
            let angle = cone_angle.unwrap_or(90.0);
            let angle_assumed = cone_angle.is_none();
            let cone_depth = (width - diameter) / 2.0 / (angle / 2.0).to_radians().tan();
            let (cx, cy) = placed(hole, &selector)?;
            items.push(json!({
                "id": format!("entry-chamfer-{key}-{selector}"),
                "hole_id": key,
                "face_ids": face_ids,
                "diameter": num_f(diameter),
                "countersink_diameter": rnd(width, 4),
                "depth": num_f(py_max2(cone_depth, 0.05)),
                "countersink_angle": rnd(angle, 1),
                "angle_assumed": angle_assumed,
                "cx": num_f(cx),
                "cy": num_f(cy),
                "face_selector": selector,
                "confidence": "exact",
            }));
            taken.extend(face_ids);
        }
    }
    Ok(items)
}

/// Merge verified B-rep countersinks (both full-depth through-countersinks and exact linked
/// hole countersinks, e.g. on side/recessed holes) even when `step_classifier` owns `countersink_list`.
pub(crate) fn merge_through_countersinks(mut explicit: Vec<Value>, geometry: &Value, holes: &[&Value]) -> Vec<Value> {
    let mut existing_ids: IndexSet<String> = IndexSet::new();
    let mut existing_faces: IndexSet<String> = IndexSet::new();
    let mut existing_linked_sides: IndexSet<(String, String)> = IndexSet::new();
    for c in &explicit {
        if !is_dict(c) {
            continue;
        }
        if truthy(get(c, "id")) {
            let cid = py_str(get(c, "id"));
            if let Some(fnum) = crate::face_check::_face_number(get(c, "id")) {
                existing_faces.insert(fnum);
            }
            existing_ids.insert(cid);
        }
        for fid in as_list(get(c, "face_ids")) {
            if truthy(fid) {
                existing_faces.insert(py_str(fid));
            }
        }
        let linked_val = or(get(c, "linked_hole_id"), get(c, "hole_id"));
        if truthy(linked_val) {
            let linked = py_str(linked_val);
            let side = get_str(c, "open_side")
                .or_else(|| get_str(c, "face_selector"))
                .map(|s| s.trim().to_uppercase().replace('>', "+").replace('<', "-"))
                .unwrap_or_default();
            existing_linked_sides.insert((linked, side));
        }
    }
    for item in items_if_list(get(geometry, "countersinks")) {
        if !is_dict(item) || get_str(item, "confidence") != Some("exact") {
            continue;
        }
        let linked_hole = _find_hole_for_countersink(item, holes);
        let Some(linked_hole) = linked_hole else { continue };
        let item_id = if truthy(get(item, "id")) { Some(py_str(get(item, "id"))) } else { None };
        if item_id.as_ref().map_or(false, |id| existing_ids.contains(id)) {
            continue;
        }
        let item_face_num = crate::face_check::_face_number(get(item, "id"));
        if item_face_num.as_ref().map_or(false, |f| existing_faces.contains(f)) {
            continue;
        }
        let item_faces: Vec<String> = as_list(get(item, "face_ids")).iter().filter(|f| truthy(f)).map(py_str).collect();
        if !item_faces.is_empty() && item_faces.iter().all(|f| existing_faces.contains(f)) {
            continue;
        }
        let linked_key = {
            let lid = get(item, "linked_hole_id");
            if truthy(lid) {
                py_str(lid)
            } else {
                let hid = or(get(linked_hole, "feature_id"), get(linked_hole, "face_id"));
                py_str(hid)
            }
        };
        let side = get_str(item, "open_side").unwrap_or("").trim().to_uppercase();
        if !linked_key.is_empty() && existing_linked_sides.contains(&(linked_key.clone(), side.clone())) {
            continue;
        }
        if let Some(id) = item_id {
            existing_ids.insert(id);
        }
        if let Some(fnum) = item_face_num {
            existing_faces.insert(fnum);
        }
        existing_faces.extend(item_faces);
        if !linked_key.is_empty() {
            existing_linked_sides.insert((linked_key, side));
        }
        explicit.push(item.clone());
    }
    explicit
}

// py: backend/app/services/machining_plan.py::_countersink_features @ 4c557c0131e6
/// Countersinks on the setup face of their linked hole (docs/MILLING_SETUP_PLAN.md).
pub fn _countersink_features(cfg: &Value, geometry: &Value, dims: &Value, holes: &[&Value], top_holes: &[&Value],
                             thread_keys: &IndexSet<String>, hole_face: &dyn Fn(&Value) -> Option<String>,
                             placed: &dyn Fn(&Value, &str) -> ScResult<(f64, f64)>, key_of: &HashMap<usize, String>)
    -> ScResult<(Vec<Value>, Option<String>)> {
    let explicit = merge_through_countersinks(
        crate::part_holes::part_countersinks(cfg, &[get(cfg, "countersink_list"), get(geometry, "countersinks")]),
        geometry,
        holes,
    );
    let mut features: Vec<Value> = vec![];
    if !explicit.is_empty() {
        for countersink in &explicit {
            if !is_dict(countersink) {
                continue;
            }
            let linked = match _find_hole_for_countersink(countersink, holes) {
                Some(l) => l,
                None => continue,
            };
            let linked_face = hole_face(linked).filter(|f| !f.is_empty());
            let open_sel = _open_side_selector(get_str(countersink, "open_side"));
            let face = match (open_sel, linked_face) {
                (Some(os), Some(lf)) if os.len() == 2 && lf.len() == 2 && os[1..2].eq_ignore_ascii_case(&lf[1..2]) => os,
                (Some(os), None) => os,
                (_, Some(lf)) => lf,
                (None, None) => continue,
            };
            let major = _number(or(
                or(
                    or(get(countersink, "major_diameter"), get(countersink, "countersink_diameter")),
                    get(countersink, "outer_diameter"),
                ),
                get(countersink, "diameter"),
            ));
            let hole_diameter = _number(get(linked, "diameter"));
            let (major, hole_diameter) = match (major, hole_diameter) {
                (Some(m), Some(h)) if m != 0.0 && h != 0.0 && m > h => (m, h),
                _ => continue,
            };
            let (cx, cy) = placed(linked, &face)?;
            let (face_angle, face_minor_d, face_external) = {
                let mut fids: Vec<String> = as_list(get(countersink, "face_ids"))
                    .iter()
                    .filter(|v| truthy(v))
                    .map(py_str)
                    .collect();
                if fids.is_empty() {
                    if let Some(fid) = get_str(countersink, "face_id").filter(|s| !s.is_empty()) {
                        fids.push(fid.to_string());
                    } else if let Some(fnum) = crate::face_check::_face_number(get(countersink, "id")) {
                        fids.push(fnum);
                    }
                }
                let pfaces = as_list(or(get(get(geometry, "machining_features"), "faces"), get(geometry, "faces")));
                let matched = fids.iter().find_map(|fid| {
                    pfaces
                        .iter()
                        .find(|pf| is_dict(pf) && py_str(get(pf, "id")) == *fid)
                });
                let ang = matched.and_then(|pf| _number(get(get(pf, "analytic_geometry"), "included_angle_deg")));
                let md = matched.and_then(|pf| {
                    let ag = get(pf, "analytic_geometry");
                    _number(get(ag, "minor_diameter_mm"))
                        .or_else(|| _number(get(ag, "minor_radius_mm")).map(|r| r * 2.0))
                });
                let ext = matched.and_then(|pf| get_str(pf, "material_side")) == Some("external");
                (ang, md, ext)
            };
            if face_external || face_minor_d.is_some_and(|md| md > hole_diameter + 1.0) {
                continue;
            }
            let angle = or_num(
                _number(get(countersink, "angle"))
                    .or(face_angle)
                    .or_else(|| _number(get(cfg, "countersink_angle"))),
                Some(90.0),
            )
            .unwrap();
            let key = key_of_hole(key_of, linked)?;
            let id = if truthy(get(countersink, "id")) { py_str(get(countersink, "id")) } else { format!("countersink-{key}") };
            let cone_depth = if 0.0 < angle && angle < 180.0 {
                (major - hole_diameter) / 2.0 / (angle / 2.0).to_radians().tan()
            } else {
                (major - hole_diameter) / 2.0
            };
            let depth = or_num(_number(get(countersink, "depth")), Some(py_max2(cone_depth, 0.2))).unwrap();
            let mut item = json!({
                "id": id,
                "hole_id": key,
                "diameter": num_f(hole_diameter),
                "countersink_diameter": num_f(major),
                "depth": num_f(py_max2(depth, 0.05)),
                "countersink_angle": num_f(angle),
                "cx": num_f(cx),
                "cy": num_f(cy),
                "face_selector": face,
                "confidence": "exact",
            });
            let mut fids: Vec<String> = as_list(get(countersink, "face_ids"))
                .iter()
                .filter(|v| truthy(v))
                .map(py_str)
                .collect();
            if fids.is_empty() {
                if let Some(fid) = get_str(countersink, "face_id").filter(|s| !s.is_empty()) {
                    fids.push(fid.to_string());
                } else if let Some(fnum) = crate::face_check::_face_number(get(countersink, "id")) {
                    fids.push(fnum);
                }
            }
            if !fids.is_empty() {
                set(&mut item, "face_ids", json!(fids));
            }
            features.push(item);
        }
        return Ok((features, None));
    }

    // The customer's count only: a cone face is not always a countersink (#462).
    let requested_count = _int(get(cfg, "countersink_count"))?;
    if requested_count <= 0 {
        return Ok((vec![], None));
    }

    let mut non_thread_top_holes = vec![];
    for hole in top_holes {
        if !thread_keys.contains(&key_of_hole(key_of, hole)?) {
            non_thread_top_holes.push(*hole);
        }
    }
    let candidates: Vec<&Value> = if !non_thread_top_holes.is_empty() { non_thread_top_holes } else { top_holes.to_vec() };
    let candidates: Vec<&Value> = py_sorted_by_key(
        candidates,
        |hole| PyFloat(or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap()),
        true,
    )
    .into_iter()
    .take(requested_count as usize)
    .collect();
    if candidates.is_empty() {
        return Ok((
            vec![],
            Some(format!("{requested_count} countersink/chamfer requirement(s) exist, but we could not link them to top-access holes.")),
        ));
    }

    let angle = or_num(_number(get(cfg, "countersink_angle")), Some(90.0)).unwrap();
    for hole in candidates {
        let hole_diameter = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
        if hole_diameter <= 0.0 {
            continue;
        }
        let major = or_num(
            _number(or(get(cfg, "countersink_major_diameter"), get(cfg, "countersink_diameter"))),
            Some(py_max2(hole_diameter * 2.0, hole_diameter + 4.0)),
        )
        .unwrap();
        let (cx, cy) = placed(hole, ">Z")?;
        let key = key_of_hole(key_of, hole)?;
        features.push(json!({
            "id": format!("inferred-countersink-{key}"),
            "hole_id": key,
            "diameter": num_f(hole_diameter),
            "countersink_diameter": num_f(major),
            "depth": num_f(py_max2((major - hole_diameter) / 2.0, 0.2)),
            "countersink_angle": num_f(angle),
            "cx": num_f(cx),
            "cy": num_f(cy),
            "face_selector": ">Z",
            "confidence": "inferred",
        }));
    }

    let note = format!(
        "{} countersink/chamfer preview(s) inferred from configured count/conical faces; major diameter is estimated because linked countersink geometry is not persisted yet.",
        features.len()
    );
    Ok((features, Some(note)))
}

// py: backend/app/services/machining_plan.py::_revolution_in_frame @ 3bd8218280d4
/// Turn `TURNED_AXIS_KEY` into the plan's machining frame when it is still in file axes (#2218).
pub fn _revolution_in_frame(turned: &Value, rotation: &Value) -> Option<Value> {
    if !is_dict(turned) {
        return None;
    }
    let axis = sc_py::py_lower(&str_or(turned, "axis", ""));
    if !["x", "y", "z"].contains(&axis.as_str()) {
        return None;
    }
    let centre = if is_dict(get(turned, "centre")) { get(turned, "centre").clone() } else { json!({}) };
    if !truthy(rotation) || truthy(get(turned, "in_frame")) {
        return Some(json!({"axis": axis, "centre": centre}));
    }
    let rows: Vec<Vec<f64>> = match rotation {
        Value::Array(rows) => {
            let mut out = vec![];
            for row in rows {
                match row {
                    Value::Array(values) => {
                        let mut parsed = vec![];
                        for value in values {
                            parsed.push(py_float(value).ok()?);
                        }
                        out.push(parsed);
                    }
                    _ => return None,
                }
            }
            out
        }
        _ => return None,
    };
    if rows.len() != 3 || rows.iter().any(|row| row.len() != 3) {
        return None;
    }
    let direction: Vec<f64> = ["x", "y", "z"].iter().map(|key| if *key == axis { 1.0 } else { 0.0 }).collect();
    let origin: Vec<f64> = ["x", "y", "z"].iter().map(|key| or_num(_number(get(&centre, key)), Some(0.0)).unwrap()).collect();
    let rotated_dir: Vec<f64> =
        rows.iter().map(|row| py_sum_f64(row.iter().zip(&direction).map(|(w, v)| w * v), 0.0)).collect();
    let rotated_origin: Vec<f64> =
        rows.iter().map(|row| py_sum_f64(row.iter().zip(&origin).map(|(w, v)| w * v), 0.0)).collect();
    let size = py_sum_f64(rotated_dir.iter().map(|v| v * v), 0.0).sqrt();
    if size <= 1e-9 {
        return None;
    }
    let best = py_max_by_key(0..3usize, |idx| PyFloat(rotated_dir[*idx].abs())).unwrap();
    if rotated_dir[best].abs() / size < 1.0 - 1e-6 {
        return None;
    }
    let new_axis = ["x", "y", "z"][best];
    let mut centre_out = JsonMap::new();
    for (idx, key) in ["x", "y", "z"].iter().enumerate() {
        if *key != new_axis {
            centre_out.insert(key.to_string(), num_f(rotated_origin[idx]));
        }
    }
    Some(json!({"axis": new_axis, "centre": Value::Object(centre_out)}))
}

fn _extract_2d_points(value: &Value) -> Vec<(f64, f64)> {
    as_list(value)
        .iter()
        .filter_map(|pt| {
            let arr = pt.as_array()?;
            if arr.len() < 2 {
                return None;
            }
            let x = _number(&arr[0])?;
            let y = _number(&arr[1])?;
            Some((x, y))
        })
        .collect()
}

fn _signed_area_2x(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let n = pts.len();
    let mut sum = 0.0;
    for i in 0..n {
        let j = (i + 1) % n;
        sum += pts[i].0 * pts[j].1 - pts[j].0 * pts[i].1;
    }
    sum
}

fn _dedup_polyline(pts: &[(f64, f64)], closed: bool) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(pts.len());
    for &(x, y) in pts {
        if let Some(&(lx, ly)) = out.last() {
            if (x - lx).hypot(y - ly) <= 1e-9 {
                continue;
            }
        }
        out.push((x, y));
    }
    if closed && out.len() >= 2 {
        let (fx, fy) = out[0];
        let (lx, ly) = out[out.len() - 1];
        if (fx - lx).hypot(fy - ly) <= 1e-6 {
            out.pop();
        }
    }
    out
}

fn _min_concave_in_polyline(raw_pts: &[(f64, f64)], closed: bool, sign: f64) -> Option<f64> {
    const CHORD_WINDOW_MM: f64 = 0.20;
    let pts = _dedup_polyline(raw_pts, closed);
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let mut min_r: Option<f64> = None;
    let eval_triple = |p_prev: (f64, f64), p_i: (f64, f64), p_next: (f64, f64), min_r: &mut Option<f64>| {
        let v1 = (p_i.0 - p_prev.0, p_i.1 - p_prev.1);
        let v2 = (p_next.0 - p_i.0, p_next.1 - p_i.1);
        let cross = v1.0 * v2.1 - v1.1 * v2.0;
        if cross * sign < -1e-9 {
            let a = v1.0.hypot(v1.1);
            let b = v2.0.hypot(v2.1);
            let c = (p_next.0 - p_prev.0).hypot(p_next.1 - p_prev.1);
            let r = (a * b * c) / (2.0 * cross.abs());
            if r.is_finite() && r > 0.0 {
                *min_r = Some(min_r.map_or(r, |best| best.min(r)));
            }
        }
    };
    if closed {
        let max_step = (n - 1) / 2;
        if max_step == 0 {
            return None;
        }
        for i in 0..n {
            let p_i = pts[i];
            let mut prev_step = 1usize;
            while prev_step < max_step {
                let cand = pts[(i + n - prev_step) % n];
                if (cand.0 - p_i.0).hypot(cand.1 - p_i.1) >= CHORD_WINDOW_MM {
                    break;
                }
                prev_step += 1;
            }
            let mut next_step = 1usize;
            while next_step < max_step {
                let cand = pts[(i + next_step) % n];
                if (cand.0 - p_i.0).hypot(cand.1 - p_i.1) >= CHORD_WINDOW_MM {
                    break;
                }
                next_step += 1;
            }
            let prev_idx = (i + n - prev_step) % n;
            let next_idx = (i + next_step) % n;
            if prev_idx == next_idx || prev_idx == i || next_idx == i {
                continue;
            }
            eval_triple(pts[prev_idx], p_i, pts[next_idx], &mut min_r);
        }
    } else {
        for i in 1..(n - 1) {
            let p_i = pts[i];
            let mut prev_idx = i - 1;
            while prev_idx > 0 && (pts[prev_idx].0 - p_i.0).hypot(pts[prev_idx].1 - p_i.1) < CHORD_WINDOW_MM {
                prev_idx -= 1;
            }
            let mut next_idx = i + 1;
            while next_idx + 1 < n && (pts[next_idx].0 - p_i.0).hypot(pts[next_idx].1 - p_i.1) < CHORD_WINDOW_MM {
                next_idx += 1;
            }
            if (pts[prev_idx].0 - p_i.0).hypot(pts[prev_idx].1 - p_i.1) < 1e-4
                || (pts[next_idx].0 - p_i.0).hypot(pts[next_idx].1 - p_i.1) < 1e-4
            {
                continue;
            }
            eval_triple(pts[prev_idx], p_i, pts[next_idx], &mut min_r);
        }
    }
    min_r
}

/// Compute the minimum concave valley radius along the 2D outer profile spline segments (using a
/// chord window >= 0.20 mm on each side and Menger circumradius) combined with the exact B-rep
/// `brep_concave_r` from `SLProps` curvature. Returns `None` for convex-only contours.
pub fn outer_profile_min_concave_radius(profile: &Value, brep_concave_r: Option<f64>) -> Option<f64> {
    let profile_pts = _dedup_polyline(&_extract_2d_points(get(profile, "points")), true);
    let mut min_r_2d: Option<f64> = None;
    let area2 = _signed_area_2x(&profile_pts);
    if profile_pts.len() >= 3 && area2.abs() > 1e-12 {
        let sign = if area2 > 0.0 { 1.0 } else { -1.0 };
        let segments = as_list(get(profile, "segments"));
        if !segments.is_empty() {
            for seg in segments {
                if !is_dict(seg) {
                    continue;
                }
                if get_str(seg, "type") != Some("curve_tessellated") {
                    continue;
                }
                if get_str(seg, "source_curve_type") == Some("circle") {
                    continue;
                }
                let seg_pts = _extract_2d_points(get(seg, "points"));
                if seg_pts.len() < 3 {
                    continue;
                }
                let closed = (seg_pts[0].0 - seg_pts[seg_pts.len() - 1].0)
                    .hypot(seg_pts[0].1 - seg_pts[seg_pts.len() - 1].1)
                    <= 1e-3;
                let seg_sign = if closed {
                    let seg_clean = _dedup_polyline(&seg_pts, true);
                    let a2 = _signed_area_2x(&seg_clean);
                    if a2.abs() > 1e-12 {
                        if a2 > 0.0 { 1.0 } else { -1.0 }
                    } else {
                        sign
                    }
                } else {
                    sign
                };
                if let Some(r) = _min_concave_in_polyline(&seg_pts, closed, seg_sign) {
                    min_r_2d = Some(min_r_2d.map_or(r, |best| best.min(r)));
                }
            }
        } else {
            min_r_2d = _min_concave_in_polyline(&profile_pts, true, sign);
        }
    }
    let brep_r = brep_concave_r.filter(|r| r.is_finite() && *r > 0.0);
    let combined = match (min_r_2d, brep_r) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    };
    combined.map(|r| py_round(r, 4))
}

/// Strictly verify that a Z-vertical extruded wall lies on the outer silhouette boundary (`<= 0.15 mm`
/// for every sample) AND has outward normals pointing outside the outer-profile polygon (`>= 90%`).
/// Rejects internal spline pockets, holes, and stepped inner spline bosses.
pub fn is_outer_profile_extruded_wall(
    info: &crate::milling_surface_finish::ExtrudedWallInfo,
    outer_profile_geom: &Value,
    x_center: f64,
    y_center: f64,
) -> ScResult<bool> {
    use crate::shared::shapely::Geometry;
    const BOUNDARY_TOL_MM: f64 = 0.15;
    const NORMAL_PROBE_MM: f64 = 0.05;
    if info.axis != "z"
        || info.sample_points.len() < 4
        || info.sample_points.len() != info.sample_normals.len()
    {
        return Ok(false);
    }
    let local_pts = _dedup_polyline(&_extract_2d_points(get(outer_profile_geom, "points")), true);
    let ring: Vec<(f64, f64)> = if local_pts.len() >= 3 {
        local_pts.into_iter().map(|(x, y)| (x + x_center, y + y_center)).collect()
    } else if get_str(outer_profile_geom, "type") == Some("rect") {
        let (Some(length), Some(width)) = (
            _number(get(outer_profile_geom, "length")),
            _number(get(outer_profile_geom, "width")),
        ) else {
            return Ok(false);
        };
        let (hl, hw) = (length / 2.0, width / 2.0);
        vec![
            (x_center - hl, y_center - hw),
            (x_center + hl, y_center - hw),
            (x_center + hl, y_center + hw),
            (x_center - hl, y_center + hw),
        ]
    } else {
        return Ok(false);
    };
    let poly = Geometry::polygon(&ring, &[])?;
    let boundary = Geometry::linear_ring(&ring)?;
    if poly.is_empty()? || boundary.is_empty()? {
        return Ok(false);
    }
    let mut probe_xs = Vec::with_capacity(info.sample_points.len());
    let mut probe_ys = Vec::with_capacity(info.sample_points.len());
    for (p, n) in info.sample_points.iter().zip(&info.sample_normals) {
        let pt = Geometry::point(p[0], p[1])?;
        let dist = boundary.distance(&pt)?;
        if !dist.is_finite() || dist > BOUNDARY_TOL_MM {
            return Ok(false);
        }
        let n_xy = n[0].hypot(n[1]);
        if !n_xy.is_finite() || n_xy <= 1e-6 {
            return Ok(false);
        }
        probe_xs.push(p[0] + NORMAL_PROBE_MM * (n[0] / n_xy));
        probe_ys.push(p[1] + NORMAL_PROBE_MM * (n[1] / n_xy));
    }
    let inside = poly.contains_xy(&probe_xs, &probe_ys)?;
    let outward_count = inside.iter().filter(|&&is_in| !is_in).count();
    Ok(outward_count * 10 >= inside.len() * 9)
}

/// Deepest single-pass flute/reach among `end_mill` cutters whose diameter fits `max_tool_diameter`.
pub fn envelope_deepest_reach(mills: &[&Value], max_tool_diameter: Option<f64>) -> Option<f64> {
    let mut best: Option<f64> = None;
    for cutter in mills {
        if let Some(cap) = max_tool_diameter {
            if _number(get(cutter, "diameter_mm")).map_or(true, |d| d > cap + 1e-6) {
                continue;
            }
        }
        let Some(flute) = crate::milling_hole_methods::cutter_flute(cutter).filter(|&v| v > 0.0) else {
            continue;
        };
        let reach = or_num(_number(get(cutter, "reach_mm")), Some(flute)).unwrap();
        let value = py_min2(flute, reach);
        best = Some(best.map_or(value, |b| py_max2(b, value)));
    }
    best
}

pub struct MachiningGeometryPlanBuilder;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::milling_hole_methods::OwnedCutters;

    #[test]
    fn through_slot_blocked_by_tall_wall_flips_from_top_to_bottom_setup() {
        // L-bracket: 100 x 120 x 49 mm with 15 mm base plate (Z in [0, 15]) and tall vertical flange
        // (X in [85, 100], Z in [0, 49]). A 105 x 9 mm through-slot in the base plate near the flange
        // defaults to side="+Z" (>Z, 49 mm reach), which no <=7.2 mm end mill can reach, so the
        // setup planner must flip it to <Z (15 mm reach) and step_check must mark it ready.
        let bbox = json!({
            "x_min": 0.0, "x_max": 100.0,
            "y_min": -60.0, "y_max": 60.0,
            "z_min": 0.0, "z_max": 49.0,
            "length": 100.0, "width": 120.0, "height": 49.0,
            "x_center": 50.0, "y_center": 0.0, "z_center": 24.5
        });
        let faces = json!([
            {
                "id": "F1", "type": "plane", "axis": "z", "outward_side": "-Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}, "coordinate": 0.0, "area": 11000.0,
                "bbox": {"x_min": 0.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 0.0}
            },
            {
                "id": "F2", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 15.0, "area": 9000.0,
                "bbox": {"x_min": 0.0, "x_max": 85.0, "y_min": -60.0, "y_max": 60.0, "z_min": 15.0, "z_max": 15.0}
            },
            {
                "id": "F3", "type": "plane", "axis": "z", "outward_side": "+Z",
                "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "coordinate": 49.0, "area": 1800.0,
                "bbox": {"x_min": 85.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 49.0, "z_max": 49.0}
            },
            {
                "id": "F4", "type": "plane", "axis": "x", "outward_side": "+X",
                "outward_normal": {"x": 1.0, "y": 0.0, "z": 0.0}, "coordinate": 100.0, "area": 5880.0,
                "bbox": {"x_min": 100.0, "x_max": 100.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 49.0}
            },
            {
                "id": "F5", "type": "plane", "axis": "x", "outward_side": "-X",
                "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "coordinate": 0.0, "area": 1800.0,
                "bbox": {"x_min": 0.0, "x_max": 0.0, "y_min": -60.0, "y_max": 60.0, "z_min": 0.0, "z_max": 15.0}
            }
        ]);
        let through_slot = json!({
            "id": "through-slot-F1-1",
            "type": "slot",
            "through": true,
            "source_region_id": "F1",
            "side": "+Z",
            "face_selector": ">Z",
            "length": 105.0,
            "width": 9.0,
            "depth": 15.0,
            "floor_coordinate_mm": 0.0,
            "through_range_mm": [0.0, 15.0],
            "center": {"x": 70.0, "y": 0.0, "z": 7.5},
            "bbox": {"x_min": 65.5, "x_max": 74.5, "y_min": -52.5, "y_max": 52.5, "z_min": 0.0, "z_max": 15.0},
            "confidence": "exact",
            "boundary_check": {"status": "enclosed", "method": "brep_through_walls_v1", "wall_face_ids": ["F20", "F21"]}
        });
        let analysis = json!({
            "bounding_box": bbox,
            "volume": 240_000.0,
            "faces": faces,
            "holes": [],
            "pockets": [],
            "slots": [through_slot]
        });
        let analysis_sha256 = crate::machining_source_analysis::_analysis_digest(&analysis, None).unwrap();
        let body = json!({
            "id": "test-through-slot-flip",
            "process_type": "cnc_milling",
            "material": "Aluminium",
            "bounding_box": bbox,
            "geometry_data": {
                "step_sha256": "slotflip123",
                "bounding_box": bbox,
                "volume": 240_000.0,
                "node_configs": {
                    "__body__": {"process": "cnc_milling", "material_family": "aluminium_6061"}
                },
                "machining_part_analysis": {
                    "__body__": {
                        "node_id": "__body__",
                        "source_sha256": "slotflip123",
                        "extractor_version": crate::brep_feature_extractor::BREP_FEATURE_EXTRACTOR_VERSION,
                        "analysis_sha256": analysis_sha256,
                        "analysis": analysis
                    }
                }
            }
        });
        let end_mills = vec![
            json!({"id": "em-6", "category": "end_mill", "diameter_mm": 6.0, "flute_mm": 18.0, "reach_mm": 24.0, "holder_diameter_mm": 32.0, "source": "owned"}),
            json!({"id": "em-12", "category": "end_mill", "diameter_mm": 12.0, "flute_mm": 26.0, "reach_mm": 35.0, "holder_diameter_mm": 40.0, "source": "owned"}),
        ];
        let cutters = OwnedCutters {
            items: end_mills.clone(),
            not_assembled: vec![],
            context: None,
        };

        let engine: crate::cnc_stock::CncStockBlankFn = std::sync::Arc::new(|_, _, _| Ok(None));
        let plan = crate::cnc_stock::with_planning_engine(engine, || {
            MachiningGeometryPlanBuilder.build(&body, Some("__body__"), Some(&cutters), "")
        })
        .expect("build machining plan");
        let slot_op = plan
            .operations
            .iter()
            .find(|op| op.feature_ids.iter().any(|f| f == "through-slot-F1-1"))
            .expect("through-slot operation must exist");
        assert_eq!(
            get_str(&slot_op.params, "face_selector"),
            Some("<Z"),
            "obstructed through-slot must flip from >Z to <Z"
        );
        let reach_depth = _number(get(&slot_op.params, "reach_floor_depth")).expect("reach_floor_depth");
        assert!((reach_depth - 15.0).abs() <= 0.1, "expected 15 mm reach from <Z, got {reach_depth}");

        let dims = _bbox_dims(&bbox).unwrap();
        let part_faces_vec = as_list(&faces).to_vec();
        let planes = crate::milling_setup_plan::_planes(&part_faces_vec);
        let (status, reason, _tools) = crate::machining_math_review::step_check(
            &slot_op.to_dict(),
            &end_mills,
            &plan.stock,
            Some(&planes),
            Some(&dims),
            Some(&part_faces_vec),
        )
        .expect("step_check");
        assert_eq!(status, "ready", "flipped through-slot must pass step_check, got reason: {reason}");
    }

    #[test]
    fn outer_profile_concave_radius_ellipse_cycloid_and_tight_cusp() {
        // 1. Convex ellipse -> None
        let ellipse_pts: Vec<Value> = (0..180)
            .map(|i| {
                let t = 2.0 * std::f64::consts::PI * (i as f64) / 180.0;
                json!([40.0 * t.cos(), 25.0 * t.sin()])
            })
            .collect();
        let ellipse = json!({
            "type": "polygon",
            "points": ellipse_pts,
            "segments": [{
                "type": "curve_tessellated",
                "source_curve_type": "ellipse",
                "points": ellipse_pts,
            }]
        });
        assert_eq!(outer_profile_min_concave_radius(&ellipse, None), None);

        // 2. 24-lobe cycloid: r(t) = 55.45 + 1.20 * cos(24*t), analytical valley R_min = 4.619 mm
        let n_cyc = 960usize;
        let mut cyc_pts: Vec<Value> = (0..n_cyc)
            .map(|i| {
                let t = 2.0 * std::f64::consts::PI * (i as f64) / (n_cyc as f64);
                let r = 55.45 + 1.20 * (24.0 * t).cos();
                json!([r * t.cos(), r * t.sin()])
            })
            .collect();
        let mut cyc_seg_pts = cyc_pts.clone();
        cyc_seg_pts.push(cyc_pts[0].clone());
        let cycloid = json!({
            "type": "polygon",
            "points": cyc_pts,
            "segments": [{
                "type": "curve_tessellated",
                "source_curve_type": "bspline",
                "points": cyc_seg_pts,
            }]
        });
        let r_cyc = outer_profile_min_concave_radius(&cycloid, None).expect("cycloid valley radius");
        assert!((r_cyc - 4.62).abs() < 0.15, "expected ~4.62 mm cycloid valley radius, got {r_cyc}");

        // 3. Tight concave cusp (R = 0.30 mm circular notch in outer boundary)
        let mut cusp_pts: Vec<Value> = Vec::new();
        cusp_pts.push(json!([-10.0, -10.0]));
        cusp_pts.push(json!([10.0, -10.0]));
        cusp_pts.push(json!([10.0, 10.0]));
        // Concave semicircle of radius 0.30 mm dipping inward at top edge (x in [0.3, -0.3])
        for k in 0..=24 {
            let angle = std::f64::consts::PI * (k as f64) / 24.0;
            let x = 0.30 * angle.cos();
            let y = 10.0 - 0.30 * angle.sin();
            cusp_pts.push(json!([x, y]));
        }
        cusp_pts.push(json!([-10.0, 10.0]));
        let cusp = json!({
            "type": "polygon",
            "points": cusp_pts,
        });
        let r_cusp = outer_profile_min_concave_radius(&cusp, None).expect("tight cusp radius");
        assert!(r_cusp <= 0.35 && r_cusp >= 0.25, "expected ~0.30 mm tight cusp radius, got {r_cusp}");
    }

    #[test]
    fn outer_profile_extruded_wall_rejects_internal_spline_and_inward_normals() {
        use crate::milling_surface_finish::ExtrudedWallInfo;
        // Outer circular/spline profile centered at (10, 20), radius 50 mm
        let n = 120usize;
        let pts: Vec<Value> = (0..n)
            .map(|i| {
                let t = 2.0 * std::f64::consts::PI * (i as f64) / (n as f64);
                json!([50.0 * t.cos(), 50.0 * t.sin()])
            })
            .collect();
        let outer = json!({"type": "polygon", "points": pts});

        let make_wall = |radius: f64, outward: bool| -> ExtrudedWallInfo {
            let sign = if outward { 1.0 } else { -1.0 };
            let mut sample_points = Vec::new();
            let mut sample_normals = Vec::new();
            for i in 0..16 {
                let t = 2.0 * std::f64::consts::PI * (i as f64) / 16.0;
                sample_points.push([10.0 + radius * t.cos(), 20.0 + radius * t.sin(), (i % 4) as f64 * 2.0]);
                sample_normals.push([sign * t.cos(), sign * t.sin(), 0.0]);
            }
            ExtrudedWallInfo {
                axis: "z".into(),
                surface_kind: "bspline".into(),
                concave_radius_mm: None,
                axial_min_mm: 0.0,
                axial_max_mm: 6.0,
                sample_points,
                sample_normals,
            }
        };

        assert!(
            is_outer_profile_extruded_wall(&make_wall(50.0, true), &outer, 10.0, 20.0).unwrap(),
            "outer perimeter wall with outward normals must pass"
        );
        assert!(
            !is_outer_profile_extruded_wall(&make_wall(20.0, false), &outer, 10.0, 20.0).unwrap(),
            "internal spline pocket wall must be rejected"
        );
        assert!(
            !is_outer_profile_extruded_wall(&make_wall(20.0, true), &outer, 10.0, 20.0).unwrap(),
            "internal spline boss wall must be rejected"
        );
        assert!(
            !is_outer_profile_extruded_wall(&make_wall(50.0, false), &outer, 10.0, 20.0).unwrap(),
            "wall with inward normals must be rejected"
        );
    }

    #[test]
    fn envelope_deepest_reach_respects_max_tool_diameter_for_two_sided_split() {
        let em20 = json!({"id": "em-20", "category": "end_mill", "diameter_mm": 20.0, "flute_mm": 32.0, "reach_mm": 40.0});
        let em3 = json!({"id": "em-3", "category": "end_mill", "diameter_mm": 3.0, "flute_mm": 12.0, "reach_mm": 12.0});
        let mills: Vec<&Value> = vec![&em20, &em3];

        // Uncapped: Ø20 mm reaches 32 mm (single-sided for 16 mm tall part)
        assert_eq!(envelope_deepest_reach(&mills, None), Some(32.0));
        // Capped at Ø3.0 mm (R_min = 1.5 mm): deepest is 12.0 mm (< 16.0 mm, >= 8.5 mm -> triggers 2-sided split)
        let capped_reach = envelope_deepest_reach(&mills, Some(3.0)).expect("capped reach");
        assert_eq!(capped_reach, 12.0);
        let height = 16.0;
        let half = height / 2.0 + PROFILE_OVERLAP_MM;
        assert!(capped_reach < height - 1e-6 && capped_reach >= half - 1e-6);
        // Capped below smallest mill (R_min = 0.2 mm -> cap 0.4 mm): no mill fits
        assert_eq!(envelope_deepest_reach(&mills, Some(0.4)), None);
    }

    #[test]
    fn merge_through_countersinks_preserves_verified_cone_holes_when_classifier_owns_countersinks() {
        let cfg = json!({"countersink_source": "step_classifier", "countersink_list": []});
        let hole = json!({
            "feature_id": "F10", "face_id": "F10", "diameter": 4.0, "depth": 2.0,
            "source": "through_countersink"
        });
        let geometry = json!({
            "countersinks": [
                {
                    "id": "countersink-face-10", "linked_hole_id": "F10", "face_ids": ["F10", "F11"],
                    "diameter": 4.0, "major_diameter": 8.0, "depth": 2.0, "angle": 90.0,
                    "open_side": "-Z", "confidence": "exact"
                },
                {
                    "id": "countersink-face-99", "linked_hole_id": null,
                    "major_diameter": 12.0, "confidence": "inferred"
                }
            ]
        });
        let base = crate::part_holes::part_countersinks(&cfg, &[get(&cfg, "countersink_list"), get(&geometry, "countersinks")]);
        assert!(base.is_empty(), "step_classifier with empty countersink_list returns empty base");
        let merged = merge_through_countersinks(base, &geometry, &[&hole]);
        assert_eq!(merged.len(), 1);
        assert_eq!(get_str(&merged[0], "linked_hole_id"), Some("F10"));
        assert_eq!(get_str(&merged[0], "open_side"), Some("-Z"));
    }

    #[test]
    fn side_and_recessed_countersinks_plan_on_true_setup_face_without_dropping() {
        // Reproduces PT-009091 (#2303): exact B-rep countersinks on a recessed stepped hole and
        // on the opposite (-Z) end of a through hole must not be dropped when step_classifier owns countersinks.
        let cfg = json!({"countersink_source": "step_classifier", "countersink_list": []});
        let dims = json!({
            "x_min": 0.0, "x_max": 60.0, "x_center": 30.0, "length": 60.0,
            "y_min": 0.0, "y_max": 40.0, "y_center": 20.0, "width": 40.0,
            "z_min": 0.0, "z_max": 40.0, "z_center": 20.0, "height": 40.0
        });
        let thru_hole = json!({
            "feature_id": "H1", "face_id": "F10", "source_face_ids": ["F10"],
            "diameter": 6.0, "depth": 40.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 20.0, "y": 20.0, "z": 20.0}
        });
        let recessed_hole = json!({
            "feature_id": "H2", "face_id": "F20", "source_face_ids": ["F20"],
            "diameter": 5.0, "depth": 10.0,
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 45.0, "y": 20.0, "z": 10.0}
        });
        let geometry = json!({
            "countersinks": [
                {
                    "id": "countersink-F12", "linked_hole_id": "H1", "face_id": "F12",
                    "diameter": 6.0, "major_diameter": 10.0, "angle": 90.0,
                    "open_side": "-Z", "center": {"x": 20.0, "y": 20.0, "z": 0.5}, "confidence": "exact"
                }
            ]
        });
        let hole_refs = vec![&thru_hole, &recessed_hole];
        let mut key_of = HashMap::new();
        key_of.insert(hole_id(&thru_hole), "H1".to_string());
        key_of.insert(hole_id(&recessed_hole), "H2".to_string());
        let hole_face = |_: &Value| -> Option<String> { Some(">Z".to_string()) };
        let placed = |h: &Value, _sel: &str| -> ScResult<(f64, f64)> {
            Ok((
                _number(get(get(h, "center"), "x")).unwrap_or(0.0) - 30.0,
                _number(get(get(h, "center"), "y")).unwrap_or(0.0) - 20.0,
            ))
        };
        let (mut csks, _) = _countersink_features(
            &cfg, &geometry, &dims, &hole_refs, &hole_refs, &IndexSet::new(), &hole_face, &placed, &key_of,
        ).unwrap();
        assert_eq!(csks.len(), 1, "exact -Z countersink must be merged even when classifier countersink_list is empty");
        assert_eq!(get_str(&csks[0], "face_selector"), Some("<Z"), "open_side -Z must place countersink on <Z, not >Z");
        assert_eq!(get(&csks[0], "face_ids"), &json!(["F12"]));

        // Now test _entry_cone_items on recessed blind hole H2 (Z=5..15 inside a Z=0..40 block):
        // cone at Z=14..15 is closer to z_min=0 (14.5) than z_max=40 (25.5), yet sits at the +Z end of H2 -> must pick >Z!
        let part_faces = vec![
            json!({
                "id": "F20", "type": "cylinder", "material_side": "internal", "diameter": 5.0,
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 45.0, "y": 20.0, "z": 10.0},
                "analytic_geometry": {"axis_origin_mm": [45.0, 20.0, 10.0], "radius_mm": 2.5, "axial_range_mm": [5.0, 15.0]},
                "bbox": {"x_min": 42.5, "x_max": 47.5, "y_min": 17.5, "y_max": 22.5, "z_min": 5.0, "z_max": 15.0}
            }),
            json!({
                "id": "F21", "type": "cone", "material_side": "internal",
                "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "center": {"x": 45.0, "y": 20.0, "z": 14.5},
                "bbox": {"x_min": 41.0, "x_max": 49.0, "y_min": 16.0, "y_max": 24.0, "z_min": 14.0, "z_max": 15.0}
            }),
        ];
        let entries = _entry_cone_items(&part_faces, &hole_refs, &mut csks, &dims, &hole_face, &placed, &key_of).unwrap();
        assert_eq!(entries.len(), 1, "recessed entry cone F21 must emit an entry-chamfer item");
        assert_eq!(get_str(&entries[0], "face_selector"), Some(">Z"), "recessed cone at top of H2 must pick >Z, not <Z");
        assert_eq!(get(&entries[0], "face_ids"), &json!(["F21"]));
    }
}
