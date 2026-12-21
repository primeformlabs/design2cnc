//! Confirmed ISO metric and trapezoidal (Tr, external) threads on recognized production cylinders.
//!
//! The G76 replay represents the tool sweep as a revolved profile. It cannot prove
//! the helical thread form. The comparison excludes only bounded annular zones;
//! ordinary stage stock agreement and all collision checks remain mandatory.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::OnceLock;

use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_format, py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::cam_resources::{
    declared, finite, finite_f64, FeedContract, MotionEvent, MotionPoint, MotionStream,
    SourceRecord, SpindleSynchronization, ToolContract,
};
use crate::cutting_data::load_cutting_data;
use crate::geometry_service::{compare_solids, GeometryServiceResult};
use crate::machine_capabilities::evaluate_machine_support;
use crate::milling_sweep::boolean;
use crate::nc_dialects::dialects;
use crate::nc_interpreter::NCInitialState;
use crate::procurable_tools::tool_rows;
use crate::resource_adapters::adapt_machine;
use crate::thread_cycle::{
    external_axial_limit_declared, plan_g76, servo_time_constant_s, G76Options, SpecOrStr,
    ToolOrRow, LAG_FACTOR, MIN_THREAD_RPM, WORM_INFEED_ANGLE_DEG,
};
use crate::thread_spec::{
    normalize_side, parse_thread_spec, thread_depth_mm, thread_form, ThreadSpec,
};
use crate::tool_availability::{purchase_cost, tier_rank};
use crate::tooling::known;
use crate::turning_solid_replay::{replay, SolidReplayResult};

// The machine value (seconds) of the Z servo lag in synchronized threading (the Fanuc/Syntec time constant).
pub const SERVO_TIME_CONSTANT_KEY: &str = "machine.threading.z_servo_time_constant_s";
// The machine values that a right-hand thread cut toward +Z needs (M04 in G76, an inverted tool on the turret).
pub const REVERSE_THREADING_KEYS: [&str; 2] = [
    "machine.threading.spindle_reverse_g76",
    "machine.threading.inverted_tool_station",
];
// Clearance (mm) between the worm tool flank and a collar at the start of the cut.
pub const RUN_IN_CLEARANCE_MM: f64 = 0.1;

#[derive(Debug, Clone)]
pub struct TappingHookError {
    pub code: String,
    pub message: String,
    pub values: JsonMap<String, Value>,
}

pub type AccessRadiusFn = fn(&[JsonMap<String, Value>], f64) -> Option<f64>;

#[derive(Clone, Copy)]
pub struct TappingHooks {
    pub below_thread_bar_limit:
        fn(&JsonMap<String, Value>, &JsonMap<String, Value>, &[JsonMap<String, Value>]) -> bool,
    pub select_tap: fn(
        &ThreadSpec,
        &str,
        &[JsonMap<String, Value>],
        &Value,
    ) -> Result<JsonMap<String, Value>, TappingHookError>,
    pub hole_limits: fn(
        &JsonMap<String, Value>,
        &[JsonMap<String, Value>],
    ) -> Result<JsonMap<String, Value>, TappingHookError>,
    pub plan_tapping: fn(
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        &ToolContract,
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        &Value,
    ) -> Result<JsonMap<String, Value>, TappingHookError>,
}

#[derive(Clone, Copy)]
pub struct UploadedTurningThreadHooks {
    pub quantity: fn(&JsonMap<String, Value>, &str) -> Option<Value>,
    pub tool_from_configuration:
        fn(&JsonMap<String, Value>, &JsonMap<String, Value>, &Value) -> ScResult<ToolContract>,
    pub cutting_polygon: fn(&JsonMap<String, Value>, &str) -> ScResult<Vec<(f64, f64)>>,
}

static ACCESS_RADIUS_HOOK: OnceLock<AccessRadiusFn> = OnceLock::new();
static TAPPING_HOOKS: OnceLock<TappingHooks> = OnceLock::new();
static UPLOADED_TURNING_THREAD_HOOKS: OnceLock<UploadedTurningThreadHooks> = OnceLock::new();

pub fn register_access_radius(func: AccessRadiusFn) {
    let _ = ACCESS_RADIUS_HOOK.set(func);
}

pub fn register_tapping_hooks(hooks: TappingHooks) {
    let _ = TAPPING_HOOKS.set(hooks);
}

pub fn register_uploaded_turning_thread_hooks(hooks: UploadedTurningThreadHooks) {
    let _ = UPLOADED_TURNING_THREAD_HOOKS.set(hooks);
}

fn fmt_g(v: f64) -> String {
    py_format("g", v).unwrap_or_else(|_| format!("{v}"))
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn value_is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().is_some_and(|x| x != 0.0),
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

fn pts_zr(obj: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    obj.get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| {
            let a = v.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

fn req_f64(map: &JsonMap<String, Value>, key: &str) -> ScResult<f64> {
    val_f64(map.get(key)).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn req_str<'a>(map: &'a JsonMap<String, Value>, key: &str) -> ScResult<&'a str> {
    map.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn default_quantity(configured: &JsonMap<String, Value>, name: &str) -> Option<Value> {
    let raw = configured.get(name)?;
    if let Some(obj) = raw.as_object() {
        let st = obj.get("state").and_then(Value::as_str).unwrap_or("");
        if st == "unknown" || st == "unset" {
            return None;
        }
        return obj.get("value").filter(|v| !v.is_null()).cloned();
    }
    if raw.is_null() {
        None
    } else {
        Some(raw.clone())
    }
}

// py: lathe_cam/production_threads.py::resolve_threads @ 0958fbb41bea
pub fn resolve_threads(
    items: &[Value],
    features: &[JsonMap<String, Value>],
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let mut resolved: Vec<JsonMap<String, Value>> = Vec::new();
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();
    let _ = thread_form;

    for (index, item_val) in items.iter().enumerate() {
        let Some(item) = item_val.as_object() else {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("invalid_request".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "threads[{index}]: The thread item must be an object."
                )),
            );
            b.insert("feature_ids".to_string(), Value::Array(Vec::new()));
            blockers.push(b);
            continue;
        };
        let desig_label = item
            .get("designation")
            .and_then(Value::as_str)
            .unwrap_or("unnamed");
        let name = format!("threads[{index}] ({desig_label})");
        if item.get("confirmed") != Some(&Value::Bool(true)) {
            continue;
        }

        let parsed: ScResult<(String, ThreadSpec, String, f64, f64, f64, Option<f64>)> = (|| {
            let side_raw = item.get("side").and_then(Value::as_str).ok_or_else(|| {
                ScError::ValueError("thread side must be od/external or id/internal".to_string())
            })?;
            let side = normalize_side(side_raw)?;
            let mut designation = item
                .get("designation")
                .and_then(Value::as_str)
                .ok_or_else(|| ScError::KeyError("designation".to_string()))?
                .to_string();
            if let Some(cls) = item
                .get("class")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
            {
                if !designation.contains('-') {
                    designation.push('-');
                    designation.push_str(cls);
                }
            }
            let form = item.get("form").and_then(Value::as_str);
            let spec = parse_thread_spec(&designation, Some(side), form)?;
            let hand = item
                .get("hand")
                .and_then(Value::as_str)
                .unwrap_or("right")
                .to_string();
            if !matches!(hand.as_str(), "right" | "left") {
                return Err(ScError::ValueError(
                    "The thread hand must be right or left.".to_string(),
                ));
            }
            if matches!(spec.form.as_str(), "trapezoidal" | "worm") && side != "od" {
                return Err(ScError::ValueError(
                    if spec.form == "trapezoidal" {
                        "The engine plans external trapezoidal threads only."
                    } else {
                        "The engine plans external worms only."
                    }
                    .to_string(),
                ));
            }
            let a_val = item
                .get("z_from_mm")
                .ok_or_else(|| ScError::KeyError("z_from_mm".to_string()))?;
            let b_val = item
                .get("z_to_mm")
                .ok_or_else(|| ScError::KeyError("z_to_mm".to_string()))?;
            let (Some(mut a), Some(mut b)) = (val_f64(Some(a_val)), val_f64(Some(b_val))) else {
                return Err(ScError::ValueError(
                    "The thread needs two different finite Z limits.".to_string(),
                ));
            };
            if !finite(a_val) || !finite(b_val) || a == b {
                return Err(ScError::ValueError(
                    "The thread needs two different finite Z limits.".to_string(),
                ));
            }
            // Positive request limits are depths from the facing end (§5.3).
            // Candidate limits use signed canonical Z coordinates.
            if a.min(b) >= 0.0 && a.max(b) > 0.0 {
                a = -a;
                b = -b;
            }
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            let diameter = if side == "od" {
                spec.major_mm
            } else {
                spec.internal_minor_mm
            };
            if let Some(d_val) = item.get("diameter_mm") {
                let d_ok = finite(d_val)
                    && val_f64(Some(d_val)).is_some_and(|dv| (dv - diameter).abs() <= 0.2 + 1e-9);
                if !d_ok {
                    return Err(ScError::ValueError(
                        "The request diameter does not match the thread basic diameter within 0.2 mm."
                            .to_string(),
                    ));
                }
            }
            let explicit_depth = match item.get("thread_depth_mm") {
                None | Some(Value::Null) => None,
                Some(v) => match val_f64(Some(v)) {
                    Some(d) if finite(v) && d > 0.0 => Some(d),
                    _ => {
                        return Err(ScError::ValueError(
                            "thread_depth_mm must be a positive finite number.".to_string(),
                        ));
                    }
                },
            };
            Ok((side.to_string(), spec, hand, lo, hi, diameter, explicit_depth))
        })();

        let (side, spec, hand, lo, hi, diameter, explicit_depth) = match parsed {
            Ok(v) => v,
            Err(exc) => {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("invalid_request".to_string()),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(format!("{name}: {}", exc.message())),
                );
                b.insert("feature_ids".to_string(), Value::Array(Vec::new()));
                blockers.push(b);
                continue;
            }
        };

        let mut matches: Vec<(f64, bool, &JsonMap<String, Value>)> = Vec::new();
        for feature in features {
            let points = pts_zr(feature);
            let f_side = feature.get("side").and_then(Value::as_str).unwrap_or("");
            let f_kind = feature.get("kind").and_then(Value::as_str).unwrap_or("");
            if f_side != side || !matches!(f_kind, "cylinder" | "bore") || points.len() < 2 {
                continue;
            }
            let r_max = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let r_min = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            if r_max - r_min > 1e-7 {
                continue;
            }
            let f_lo = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let f_hi = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let overlap = hi.min(f_hi) - lo.max(f_lo);
            if (2.0 * points[0].1 - diameter).abs() <= 0.2 + 1e-9 && overlap > 1e-7 {
                matches.push((overlap, f_kind == "cylinder", feature));
            }
        }
        if matches.is_empty() {
            let mut vals = JsonMap::new();
            vals.insert("thread_diameter_mm".to_string(), Value::from(diameter));
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("thread_feature_not_found".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{name}: No {side} cylinder matches diameter {} mm and the Z range.",
                    fmt_g(diameter)
                )),
            );
            b.insert("feature_ids".to_string(), Value::Array(Vec::new()));
            b.insert("values".to_string(), Value::Object(vals));
            blockers.push(b);
            continue;
        }
        let feature = sc_py::py_max_by_key(matches, |m| (sc_py::PyFloat(m.0), m.1))
            .unwrap()
            .2;
        let points = pts_zr(feature);
        let feat_id = feature
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let f_lo = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let f_hi = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let mut start = hi.min(f_hi);
        let mut end = lo.max(f_lo);
        // Do not silently shorten a confirmed customer thread.
        if start < hi - 1e-7 || end > lo + 1e-7 {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("thread_feature_not_found".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{name}: The matching feature {feat_id} does not contain the complete thread range."
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(vec![Value::String(feat_id.to_string())]),
            );
            blockers.push(b);
            continue;
        }
        if let Some(d) = explicit_depth {
            if side == "id" {
                let bore_len = start - end;
                if d < bore_len - 1e-7 {
                    if hand == "left" {
                        start = end + d;
                    } else {
                        end = start - d;
                    }
                }
            }
        }
        let shoulder = f_lo;
        let radius = points[0].1;
        let walls: Vec<&JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                if f.get("side").and_then(Value::as_str) != Some("radial_wall") {
                    return false;
                }
                let wp = pts_zr(f);
                let touches = wp
                    .iter()
                    .any(|p| (p.0 - shoulder).abs() < 1e-7 && (p.1 - radius).abs() < 1e-7);
                let outward = wp.iter().any(|p| {
                    if side == "od" {
                        p.1 > radius + 1e-7
                    } else {
                        p.1 < radius - 1e-7
                    }
                });
                touches && outward
            })
            .collect();
        let relief = features.iter().any(|f| {
            f.get("kind").and_then(Value::as_str) == Some("groove")
                && f.get("side").and_then(Value::as_str) == Some(side.as_str())
                && val_f64(f.get("z1_mm")).is_some_and(|z1| (z1 - shoulder).abs() < 1e-7)
                && val_f64(f.get("width_mm")).is_some_and(|w| w > 0.0)
                && val_f64(f.get("radius_mm")).is_some_and(|r| {
                    if side == "od" {
                        r <= spec.external_minor_mm / 2.0
                    } else {
                        r >= spec.major_mm / 2.0
                    }
                })
        });
        let mut tap_only: Option<JsonMap<String, Value>> = None;
        if hand == "left" {
            // A left-hand thread runs to positive Z: its run-in is at the low end, its run-out at the high end.
            if let Some(issue) =
                _left_hand_access(features, feature, &spec, &side, start, end, &name)
            {
                blockers.push(issue);
                continue;
            }
        } else if !walls.is_empty()
            && end - shoulder < 2.0 * spec.pitch_mm - 1e-7
            && !relief
            && side == "id"
            && _tap_size(&spec)
        {
            // PT-008117: an internal thread of tap size that runs to a shoulder (a blind hole bottom) needs
            // no relief groove. A tap cuts it: the drill goes deeper than the thread by the tap chamfer and the
            // spindle overrun (plan_tapping, tap_drill_depth_v1), the last full thread ends before the hole bottom.
            // Only a single-point thread needs the relief groove or 2 pitches: add_thread_operations uses no bar.
            let mut to = JsonMap::new();
            to.insert(
                "shoulder_feature_id".to_string(),
                walls[0].get("feature_id").cloned().unwrap_or(Value::Null),
            );
            to.insert(
                "required_runout_mm".to_string(),
                Value::from(2.0 * spec.pitch_mm),
            );
            to.insert(
                "available_runout_mm".to_string(),
                Value::from(py_round((end - shoulder).max(0.0), 6)),
            );
            tap_only = Some(to);
        } else if !walls.is_empty() && end - shoulder < 2.0 * spec.pitch_mm - 1e-7 && !relief {
            let wall_id = walls[0]
                .get("feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let mut vals = JsonMap::new();
            vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
            vals.insert(
                "required_runout_mm".to_string(),
                Value::from(2.0 * spec.pitch_mm),
            );
            vals.insert(
                "available_runout_mm".to_string(),
                Value::from((end - shoulder).max(0.0)),
            );
            vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("thread_runout_missing".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{name}: Feature {feat_id} needs a relief groove or {} mm before shoulder {wall_id}.",
                    fmt_g(2.0 * spec.pitch_mm)
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                serde_json::json!([feat_id, wall_id]),
            );
            b.insert("values".to_string(), Value::Object(vals));
            blockers.push(b);
            continue;
        }

        let overlap = resolved.iter().find(|t| {
            t.get("side").and_then(Value::as_str) == Some(side.as_str())
                && t.get("feature_id").and_then(Value::as_str) == Some(feat_id)
                && start.min(val_f64(t.get("z_start")).unwrap_or(0.0))
                    > end.max(val_f64(t.get("z_end")).unwrap_or(0.0)) + 1e-7
        });
        if let Some(ov) = overlap {
            let ov_item = ov.get("request_item").and_then(Value::as_str).unwrap_or("");
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("invalid_request".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{name}: The thread overlaps {ov_item} on feature {feat_id}."
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(vec![Value::String(feat_id.to_string())]),
            );
            blockers.push(b);
            continue;
        }

        let mut row = JsonMap::new();
        row.insert("request_item".to_string(), Value::String(name.clone()));
        row.insert("feature_id".to_string(), Value::String(feat_id.to_string()));
        row.insert("side".to_string(), Value::String(side.clone()));
        row.insert("spec".to_string(), Value::Object(spec.to_dict()));
        row.insert("z_start".to_string(), Value::from(start));
        row.insert("z_end".to_string(), Value::from(end));
        row.insert(
            "thread_depth_explicit".to_string(),
            Value::Bool(explicit_depth.is_some()),
        );
        if let Some(d) = explicit_depth {
            row.insert("requested_thread_depth_mm".to_string(), Value::from(d));
        }
        row.insert("source_radius_mm".to_string(), Value::from(radius));
        if hand == "left" {
            row.insert("hand".to_string(), Value::String("left".to_string()));
        }
        if let Some(to) = tap_only {
            row.insert("tap_only".to_string(), Value::Object(to));
        }
        if spec.form == "worm" {
            // step-classifier#217: a worm between collars starts its cut in the relief before the collar.
            if let Some(run_in) = worm_run_in_mm(features, &spec, start, end, &hand) {
                row.insert("run_in_mm".to_string(), Value::from(run_in));
            }
        }
        // trapezoidal_thread_v1: the thread starts or ends in a thread groove (part_grooves).
        for key in ["lead_in_groove", "g76_runout_groove"] {
            if value_is_truthy(item.get(key)) {
                row.insert(key.to_string(), Value::Bool(true));
            }
        }
        if let Some(req_z) = item
            .get("requested_z_mm")
            .filter(|v| value_is_truthy(Some(v)))
        {
            if let Some(arr) = req_z.as_array() {
                row.insert("requested_z_mm".to_string(), Value::Array(arr.clone()));
            }
        }
        let grooved =
            hand != "left" && spec.form != "worm" && _start_groove(features, &side, start, &spec);
        if grooved && value_is_truthy(row.get("lead_in_groove")) {
            // The NC replay resolves an outside thread again with its lead_in_groove mark: the same lead-in.
            if let Some(lead) = start_groove_lead_in_mm(features, &side, start, &spec) {
                row.insert("run_in_mm".to_string(), Value::from(lead));
            }
        }
        if grooved && !value_is_truthy(row.get("lead_in_groove")) {
            let run_in = _start_run_in(features, &side, start, &spec);
            let need = 3.0 * spec.pitch_mm + tool_tip_reach_mm(&spec);
            if run_in < need - 1e-7 {
                let reverse = _end_run_in(features, &side, end, &spec);
                let mut vals = JsonMap::new();
                vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
                vals.insert(
                    "required_run_in_mm".to_string(),
                    Value::from(py_round(need, 6)),
                );
                vals.insert(
                    "available_run_in_mm".to_string(),
                    Value::from(py_round(run_in.max(0.0), 6)),
                );
                vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
                vals.insert(
                    "reverse_available_run_in_mm".to_string(),
                    Value::from(py_round(reverse.max(0.0), 6)),
                );
                if reverse >= need - 1e-7 {
                    let mut b = JsonMap::new();
                    b.insert(
                        "code".to_string(),
                        Value::String("thread_runout_missing".to_string()),
                    );
                    b.insert(
                        "detail".to_string(),
                        Value::String("thread_reverse_direction_unconfirmed".to_string()),
                    );
                    b.insert(
                        "message".to_string(),
                        Value::String(format!(
                            "{name}: The thread starts in a relief groove at Z{} with a shoulder behind it. \
                             It can be cut toward +Z from Z{} (M04, inverted tool). The machine data has no \
                             value for: {}.",
                            fmt_g(start),
                            fmt_g(end),
                            REVERSE_THREADING_KEYS.join(", ")
                        )),
                    );
                    b.insert(
                        "feature_ids".to_string(),
                        Value::Array(vec![Value::String(feat_id.to_string())]),
                    );
                    b.insert("values".to_string(), Value::Object(vals));
                    b.insert(
                        "missing_machine_data".to_string(),
                        Value::Array(
                            REVERSE_THREADING_KEYS
                                .iter()
                                .map(|s| Value::String((*s).to_string()))
                                .collect(),
                        ),
                    );
                    blockers.push(b);
                    continue;
                }
                let Some(lead) = start_groove_lead_in_mm(features, &side, start, &spec) else {
                    let mut b = JsonMap::new();
                    b.insert(
                        "code".to_string(),
                        Value::String("thread_runout_missing".to_string()),
                    );
                    b.insert(
                        "detail".to_string(),
                        Value::String("start_groove_run_in".to_string()),
                    );
                    b.insert(
                        "message".to_string(),
                        Value::String(start_groove_message(
                            &name, start, end, need, run_in, reverse, true,
                        )),
                    );
                    b.insert(
                        "feature_ids".to_string(),
                        Value::Array(vec![Value::String(feat_id.to_string())]),
                    );
                    b.insert("values".to_string(), Value::Object(vals));
                    blockers.push(b);
                    continue;
                };
                // A lower spindle speed shortens the Z lag (start_groove_speed_limit, from the machine data).
                row.insert("run_in_mm".to_string(), Value::from(lead));
            }
            row.insert(
                if side == "od" {
                    "lead_in_groove"
                } else {
                    "start_groove"
                }
                .to_string(),
                Value::Bool(true),
            );
        }
        if side == "od"
            && hand != "left"
            && !value_is_truthy(row.get("lead_in_groove"))
            && _higher_in_front(features, start, spec.major_mm / 2.0)
        {
            row.insert("axial_approach".to_string(), Value::Bool(true));
            if spec.form != "worm" && row.get("run_in_mm").is_none_or(Value::is_null) {
                if let Some(lead) = free_start_lead_in_mm(features, start, &spec) {
                    row.insert("run_in_mm".to_string(), Value::from(lead));
                }
            }
        }
        resolved.push(row);
    }
    (resolved, blockers)
}

// py: lathe_cam/production_threads.py::_higher_in_front @ 82a4a3e53b04
pub fn _higher_in_front(features: &[JsonMap<String, Value>], start: f64, radius: f64) -> bool {
    features.iter().any(|f| {
        matches!(
            f.get("side").and_then(Value::as_str),
            Some("od" | "radial_wall")
        ) && pts_zr(f)
            .iter()
            .any(|p| p.0 > start + 1e-6 && p.1 > radius + 1e-6)
    })
}

// py: lathe_cam/production_threads.py::_start_groove @ fc88c37f52bf
pub fn _start_groove(
    features: &[JsonMap<String, Value>],
    side: &str,
    start: f64,
    spec: &ThreadSpec,
) -> bool {
    features.iter().any(|f| {
        f.get("kind").and_then(Value::as_str) == Some("groove")
            && f.get("side").and_then(Value::as_str) == Some(side)
            && val_f64(f.get("z0_mm")).is_some_and(|z0| (z0 - start).abs() < 1e-6)
            && val_f64(f.get("width_mm")).unwrap_or(0.0) > 0.0
            && val_f64(f.get("radius_mm")).is_some_and(|r| {
                if side == "od" {
                    r <= spec.external_minor_mm / 2.0
                } else {
                    r >= spec.major_mm / 2.0
                }
            })
    })
}

// py: lathe_cam/production_threads.py::start_groove_message @ 1ed7e3d91a33
pub fn start_groove_message(
    name: &str,
    start: f64,
    end: f64,
    need: f64,
    run_in: f64,
    reverse: f64,
    groove: bool,
) -> String {
    let where_str = if groove {
        format!(
            "in a relief groove at Z{} with a shoulder behind it",
            fmt_g(start)
        )
    } else {
        format!(
            "at Z{} with a larger part surface in front of it",
            fmt_g(start)
        )
    };
    format!(
        "{name}: The thread starts {where_str}. \
         The G76 needs {} mm run-in there (3 pitches and the tooth); {} mm is free. \
         From the other end Z{}, {} mm is free.",
        fmt_g(need),
        fmt_g(run_in),
        fmt_g(end),
        fmt_g(reverse.max(0.0))
    )
}

// py: lathe_cam/production_threads.py::start_groove_lead_in_mm @ a22201915fd0
pub fn start_groove_lead_in_mm(
    features: &[JsonMap<String, Value>],
    side: &str,
    start: f64,
    spec: &ThreadSpec,
) -> Option<f64> {
    let run_in = _start_run_in(features, side, start, spec);
    if run_in >= 3.0 * spec.pitch_mm + tool_tip_reach_mm(spec) - 1e-7 {
        return None;
    }
    let angle = if spec.form == "worm" {
        WORM_INFEED_ANGLE_DEG as f64
    } else {
        spec.profile_angle_deg
    };
    let depth = thread_depth_mm(spec, side).ok()?;
    let shift = depth * (angle / 2.0).to_radians().tan();
    let lead = py_round(
        run_in - tool_tip_reach_mm(spec) - RUN_IN_CLEARANCE_MM - shift,
        6,
    );
    if lead > 0.0 {
        Some(lead)
    } else {
        None
    }
}

// py: lathe_cam/production_threads.py::start_groove_speed_limit @ eea56d625f80
pub fn start_groove_speed_limit(
    thread: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    features: &[JsonMap<String, Value>],
    machine: &JsonMap<String, Value>,
) -> Option<JsonMap<String, Value>> {
    let run_in_lead = val_f64(thread.get("run_in_mm"))?;
    if spec.form == "worm" {
        return None;
    }
    let side = thread.get("side").and_then(Value::as_str)?;
    let start = val_f64(thread.get("z_start"))?;
    let end = val_f64(thread.get("z_end"))?;
    let feat_id = thread
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let free = if value_is_truthy(thread.get("lead_in_groove"))
        || value_is_truthy(thread.get("start_groove"))
    {
        None
    } else {
        free_start_run_in(features, start, spec)
    };
    let run_in = match free {
        None => _start_run_in(features, side, start, spec),
        Some(f) => f,
    };
    let need = 3.0 * spec.pitch_mm + tool_tip_reach_mm(spec);
    let reverse = _end_run_in(features, side, end, spec);
    let mut values = JsonMap::new();
    values.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
    values.insert(
        "required_run_in_mm".to_string(),
        Value::from(py_round(need, 6)),
    );
    values.insert(
        "available_run_in_mm".to_string(),
        Value::from(py_round(run_in.max(0.0), 6)),
    );
    values.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
    values.insert(
        "reverse_available_run_in_mm".to_string(),
        Value::from(py_round(reverse.max(0.0), 6)),
    );
    values.insert("lead_in_mm".to_string(), Value::from(run_in_lead));
    let label = thread
        .get("request_item")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(feat_id);
    let message = start_groove_message(label, start, end, need, run_in, reverse, free.is_none());
    let lag = servo_time_constant_s(Some(machine));
    let Some(lag_s) = lag else {
        let mut out = JsonMap::new();
        out.insert(
            "code".to_string(),
            Value::String("thread_runout_missing".to_string()),
        );
        out.insert(
            "detail".to_string(),
            Value::String("start_groove_run_in".to_string()),
        );
        out.insert(
            "feature_ids".to_string(),
            Value::Array(vec![Value::String(feat_id.to_string())]),
        );
        out.insert(
            "message".to_string(),
            Value::String(format!(
                "{message} A lower spindle speed can start the thread in the groove; \
                 the machine data has no value for: {SERVO_TIME_CONSTANT_KEY}."
            )),
        );
        out.insert("values".to_string(), Value::Object(values));
        out.insert(
            "missing_machine_data".to_string(),
            Value::Array(vec![Value::String(SERVO_TIME_CONSTANT_KEY.to_string())]),
        );
        return Some(out);
    };
    let rpm = thread_run_in_rpm(run_in_lead, spec.pitch_mm, lag_s);
    if rpm < MIN_THREAD_RPM as f64 {
        values.insert("z_servo_time_constant_s".to_string(), Value::from(lag_s));
        values.insert("max_rpm".to_string(), Value::from(py_round(rpm, 3)));
        values.insert("min_rpm".to_string(), Value::from(MIN_THREAD_RPM));
        let lag_need = run_in_lag_mm(MIN_THREAD_RPM as f64, spec.pitch_mm, lag_s);
        let mut out = JsonMap::new();
        out.insert(
            "code".to_string(),
            Value::String("thread_runout_missing".to_string()),
        );
        out.insert(
            "detail".to_string(),
            Value::String("start_groove_run_in".to_string()),
        );
        out.insert(
            "feature_ids".to_string(),
            Value::Array(vec![Value::String(feat_id.to_string())]),
        );
        out.insert(
            "message".to_string(),
            Value::String(format!(
                "{message} At {MIN_THREAD_RPM} rpm the Z lag ({} s) needs {lag_need:.3} mm lead-in; \
                 {} mm is free.",
                fmt_g(lag_s),
                fmt_g(run_in_lead)
            )),
        );
        out.insert("values".to_string(), Value::Object(values));
        return Some(out);
    }
    None
}

// py: lathe_cam/production_threads.py::run_in_lag_mm @ ba20122be393
pub fn run_in_lag_mm(rpm: f64, lead: f64, lag: f64) -> f64 {
    lag * lead * rpm / 60.0 * LAG_FACTOR
}

// py: lathe_cam/production_threads.py::thread_run_in_rpm @ db4fca186eba
pub fn thread_run_in_rpm(run_in: f64, lead: f64, lag: f64) -> f64 {
    60.0 * run_in / (lag * lead * LAG_FACTOR)
}

// py: lathe_cam/production_threads.py::_end_run_in @ a880e7a834dd
pub fn _end_run_in(
    features: &[JsonMap<String, Value>],
    side: &str,
    end: f64,
    spec: &ThreadSpec,
) -> f64 {
    let blank = if side == "od" {
        spec.external_minor_mm / 2.0
    } else {
        spec.major_mm / 2.0
    };
    let inside = |r: f64| -> bool {
        if side == "od" {
            r > blank + 1e-7
        } else {
            r < blank - 1e-7
        }
    };
    let part_low = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min);
    let mut best_stop = part_low;
    for f in features {
        let f_side = f.get("side").and_then(Value::as_str).unwrap_or("");
        let f_kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
        if (f_side != side && f_side != "radial_wall") || matches!(f_kind, "groove" | "bore") {
            continue;
        }
        let pts = pts_zr(f);
        if f_kind == "chamfer" && pts.iter().any(|p| (p.0 - end).abs() < 1e-6) {
            continue; // The start chamfer at the thread end: the passes cut through it.
        }
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.0.min(b.0) < end - 1e-7 && (inside(a.1) || inside(b.1)) {
                best_stop = best_stop.max(end.min(a.0.max(b.0)));
            }
        }
    }
    end - best_stop
}

// py: lathe_cam/production_threads.py::_start_run_in @ 6477076fc705
pub fn _start_run_in(
    features: &[JsonMap<String, Value>],
    side: &str,
    start: f64,
    spec: &ThreadSpec,
) -> f64 {
    let blank = if side == "od" {
        spec.external_minor_mm / 2.0
    } else {
        spec.major_mm / 2.0
    };
    let inside = |r: f64| -> bool {
        if side == "od" {
            r > blank + 1e-7
        } else {
            r < blank - 1e-7
        }
    };
    let part_high = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut best_stop = part_high;
    for f in features {
        let f_side = f.get("side").and_then(Value::as_str).unwrap_or("");
        let f_kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
        if (f_side != side && f_side != "radial_wall") || matches!(f_kind, "groove" | "bore") {
            continue;
        }
        let pts = pts_zr(f);
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.0.max(b.0) > start + 1e-7 && (inside(a.1) || inside(b.1)) {
                best_stop = best_stop.min(start.max(a.0.min(b.0)));
            }
        }
    }
    best_stop - start
}

// py: lathe_cam/production_threads.py::free_start_run_in @ a05bc6d26537
pub fn free_start_run_in(
    features: &[JsonMap<String, Value>],
    start: f64,
    spec: &ThreadSpec,
) -> Option<f64> {
    let blank = spec.external_minor_mm / 2.0;
    let mut lead_in: HashSet<String> = HashSet::new();
    let mut edge = start;
    loop {
        let chamfer = features.iter().find(|f| {
            let fid = f.get("feature_id").and_then(Value::as_str).unwrap_or("");
            if f.get("kind").and_then(Value::as_str) != Some("chamfer")
                || f.get("side").and_then(Value::as_str) != Some("od")
                || lead_in.contains(fid)
            {
                return false;
            }
            let pts = pts_zr(f);
            if pts.len() < 2 {
                return false;
            }
            let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            (min_z - edge).abs() < 1e-6 && max_r <= spec.major_mm / 2.0 + 1e-6
        });
        let Some(ch) = chamfer else {
            break;
        };
        let fid = ch
            .get("feature_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        lead_in.insert(fid);
        edge = pts_zr(ch)
            .iter()
            .map(|p| p.0)
            .fold(f64::NEG_INFINITY, f64::max);
    }
    let part_front = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::NEG_INFINITY, f64::max);
    let mut stops: Vec<f64> = Vec::new();
    for f in features {
        let f_side = f.get("side").and_then(Value::as_str).unwrap_or("");
        let f_kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
        let fid = f.get("feature_id").and_then(Value::as_str).unwrap_or("");
        if !matches!(f_side, "od" | "radial_wall")
            || matches!(f_kind, "groove" | "bore")
            || lead_in.contains(fid)
        {
            continue;
        }
        let points = pts_zr(f);
        for w in points.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.0.max(b.0) > start + 1e-7 && (a.1 > blank + 1e-7 || b.1 > blank + 1e-7) {
                if f_side == "radial_wall" && a.0.min(b.0) >= part_front - 1e-7 {
                    continue; // the part front end: air in front of it
                }
                stops.push(start.max(a.0.min(b.0)));
            }
        }
    }
    if stops.is_empty() {
        None
    } else {
        Some(stops.into_iter().fold(f64::INFINITY, f64::min) - start)
    }
}

// py: lathe_cam/production_threads.py::free_start_lead_in_mm @ c6f15f0c1c3a
pub fn free_start_lead_in_mm(
    features: &[JsonMap<String, Value>],
    start: f64,
    spec: &ThreadSpec,
) -> Option<f64> {
    let run_in = free_start_run_in(features, start, spec)?;
    if run_in >= 3.0 * spec.pitch_mm + tool_tip_reach_mm(spec) - 1e-7 {
        return None;
    }
    let depth = thread_depth_mm(spec, "od").ok()?;
    let shift = depth * (spec.profile_angle_deg / 2.0).to_radians().tan();
    let lead = py_round(
        run_in - tool_tip_reach_mm(spec) - RUN_IN_CLEARANCE_MM - shift,
        6,
    );
    if lead > 0.0 {
        Some(lead)
    } else {
        None
    }
}

// py: lathe_cam/production_threads.py::_left_hand_access @ f54594bbd9d5
pub fn _left_hand_access(
    features: &[JsonMap<String, Value>],
    feature: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    side: &str,
    start: f64,
    end: f64,
    name: &str,
) -> Option<JsonMap<String, Value>> {
    let points = pts_zr(feature);
    let low = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let top = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let radius = points[0].1;
    let feat_id = feature
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let blank = if side == "od" {
        spec.external_minor_mm / 2.0
    } else {
        spec.major_mm / 2.0
    };
    let outward = |r: f64| -> bool {
        if side == "od" {
            r > radius + 1e-7
        } else {
            r < radius - 1e-7
        }
    };
    let wall_at = |z: f64| -> bool {
        features.iter().any(|f| {
            if f.get("side").and_then(Value::as_str) != Some("radial_wall") {
                return false;
            }
            let wp = pts_zr(f);
            wp.iter()
                .any(|p| (p.0 - z).abs() < 1e-7 && (p.1 - radius).abs() < 1e-7)
                && wp.iter().any(|p| outward(p.1))
        })
    };
    let groove_at = |edge_key: &str| -> bool {
        let target = if edge_key == "z1_mm" { low } else { top };
        features.iter().any(|f| {
            f.get("kind").and_then(Value::as_str) == Some("groove")
                && f.get("side").and_then(Value::as_str) == Some(side)
                && val_f64(f.get("width_mm")).unwrap_or(0.0) > 0.0
                && val_f64(f.get(edge_key)).is_some_and(|e| (e - target).abs() < 1e-7)
                && val_f64(f.get("radius_mm")).is_some_and(|r| {
                    if side == "od" {
                        r <= blank
                    } else {
                        r >= blank
                    }
                })
        })
    };
    let part_low = features
        .iter()
        .flat_map(pts_zr)
        .map(|p| p.0)
        .fold(f64::INFINITY, f64::min);
    let need = 3.0 * spec.pitch_mm + tool_tip_reach_mm(spec);
    let inside = |r: f64| -> bool {
        if side == "od" {
            r > blank + 1e-7
        } else {
            r < blank - 1e-7
        }
    };
    let mut max_stop = part_low;
    for f in features {
        let f_side = f.get("side").and_then(Value::as_str).unwrap_or("");
        let f_kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
        if (f_side != side && f_side != "radial_wall") || matches!(f_kind, "groove" | "bore") {
            continue;
        }
        let pts = pts_zr(f);
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let z0 = a.0.min(b.0);
            let z1 = a.0.max(b.0);
            if z0 < end - 1e-7 && (inside(a.1) || inside(b.1)) {
                max_stop = max_stop.max(z1.min(end));
            }
        }
    }
    let available = end - max_stop;
    if available < need - 1e-7 {
        let mut vals = JsonMap::new();
        vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
        vals.insert(
            "required_run_in_mm".to_string(),
            Value::from(py_round(need, 6)),
        );
        vals.insert(
            "available_run_in_mm".to_string(),
            Value::from(py_round(available.max(0.0), 6)),
        );
        vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
        let mut out = JsonMap::new();
        out.insert(
            "code".to_string(),
            Value::String("thread_runout_missing".to_string()),
        );
        out.insert(
            "detail".to_string(),
            Value::String("left_hand_run_in".to_string()),
        );
        out.insert(
            "message".to_string(),
            Value::String(format!(
                "{name}: A left-hand thread starts at its low end Z{}. It needs {} mm free \
                 before it (3 pitches and the tooth): a relief groove or a step down. {} mm is free.",
                fmt_g(end),
                fmt_g(need),
                fmt_g(available)
            )),
        );
        out.insert(
            "feature_ids".to_string(),
            Value::Array(vec![Value::String(feat_id.to_string())]),
        );
        out.insert("values".to_string(), Value::Object(vals));
        return Some(out);
    }
    if wall_at(top) && top - start < 2.0 * spec.pitch_mm - 1e-7 && !groove_at("z0_mm") {
        let mut vals = JsonMap::new();
        vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
        vals.insert(
            "required_runout_mm".to_string(),
            Value::from(2.0 * spec.pitch_mm),
        );
        vals.insert(
            "available_runout_mm".to_string(),
            Value::from((top - start).max(0.0)),
        );
        vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
        let mut out = JsonMap::new();
        out.insert(
            "code".to_string(),
            Value::String("thread_runout_missing".to_string()),
        );
        out.insert(
            "detail".to_string(),
            Value::String("left_hand_run_out".to_string()),
        );
        out.insert(
            "message".to_string(),
            Value::String(format!(
                "{name}: Feature {feat_id} needs a relief groove or {} mm after the left-hand thread end Z{}.",
                fmt_g(2.0 * spec.pitch_mm),
                fmt_g(start)
            )),
        );
        out.insert(
            "feature_ids".to_string(),
            Value::Array(vec![Value::String(feat_id.to_string())]),
        );
        out.insert("values".to_string(), Value::Object(vals));
        return Some(out);
    }
    None
}

// py: lathe_cam/production_threads.py::_tap_size @ 5d209778ef0c
pub fn _tap_size(spec: &ThreadSpec) -> bool {
    // True when the tap catalogue has a blind 6H tap of this ISO metric thread (DIN 371 / DIN 376).
    if spec.form != "metric" || !matches!(spec.tolerance_class.as_deref(), None | Some("6H")) {
        return false;
    }
    let Ok(rows) = crate::procurable_tools::catalogue_rows() else {
        return false;
    };
    rows.iter().any(|r| {
        r.get("role").and_then(Value::as_str) == Some("tap")
            && r.get("hole_type").and_then(Value::as_str) == Some("blind")
            && r.get("tolerance_class").and_then(Value::as_str) == Some("6H")
            && val_f64(r.get("thread_diameter_mm")) == Some(spec.major_mm)
            && val_f64(r.get("pitch_mm")) == Some(spec.pitch_mm)
    })
}

// py: lathe_cam/production_threads.py::tool_tip_reach_mm @ e00db760563f
pub fn tool_tip_reach_mm(spec: &ThreadSpec) -> f64 {
    if spec.form == "worm" {
        let depth = (spec.major_mm - spec.external_minor_mm) / 2.0;
        return spec.root_flat_mm() / 2.0
            + depth * (spec.profile_angle_deg / 2.0).to_radians().tan();
    }
    if spec.form == "trapezoidal" {
        let depth = 0.5 * spec.pitch_mm + spec.crest_clearance_mm;
        return spec.root_flat_mm() / 2.0
            + (depth + spec.crest_clearance_mm) * (15.0_f64).to_radians().tan();
    }
    2.0 / 3.0_f64.sqrt()
}

// py: lathe_cam/production_threads.py::g76_end_z @ ec4e68cfc064
pub fn g76_end_z(thread: &JsonMap<String, Value>, spec: &ThreadSpec) -> f64 {
    let z_end = val_f64(thread.get("z_end")).unwrap_or(0.0);
    if value_is_truthy(thread.get("g76_runout_groove")) {
        z_end - spec.pitch_mm
    } else {
        z_end
    }
}

// py: lathe_cam/production_threads.py::thread_access_requirements @ 5aedf6f94cf1
pub fn thread_access_requirements(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> ScResult<JsonMap<String, Value>> {
    let side = req_str(thread, "side")?;
    let z_start = req_f64(thread, "z_start")?;
    let z_end = req_f64(thread, "z_end")?;
    if side != "id" {
        let depth = z_start - z_end;
        let mut out = JsonMap::new();
        out.insert("reach_mm".to_string(), Value::from(depth));
        out.insert("depth_mm".to_string(), Value::from(depth));
        return Ok(out);
    }
    let entrances: Vec<f64> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("kind").and_then(Value::as_str) != Some("groove")
        })
        .flat_map(pts_zr)
        .filter(|p| finite_f64(p.0))
        .map(|p| p.0)
        .collect();
    if entrances.is_empty() {
        return Err(ScError::ValueError(
            "The internal thread has no recovered bore entrance.".to_string(),
        ));
    }
    let max_ent = entrances.into_iter().fold(f64::NEG_INFINITY, f64::max);
    let depth = (max_ent - z_end).max(0.0);
    let boundaries: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("kind").and_then(Value::as_str) != Some("groove")
                && pts_zr(f).len() >= 2
        })
        .cloned()
        .collect();
    let access_fn = ACCESS_RADIUS_HOOK.get().ok_or_else(|| {
        ScError::RuntimeError("axial_holes::_access_radius hook not registered".to_string())
    })?;
    let Some(radius) = access_fn(&boundaries, z_end) else {
        return Err(ScError::ValueError(
            "The internal thread has no recovered bore access diameter.".to_string(),
        ));
    };
    let mut out = JsonMap::new();
    out.insert("reach_mm".to_string(), Value::from(depth));
    out.insert("depth_mm".to_string(), Value::from(depth));
    out.insert("entry_diameter_mm".to_string(), Value::from(2.0 * radius));
    Ok(out)
}

// py: lathe_cam/production_threads.py::_check_thread_access @ f97e4a0fc243
pub fn _check_thread_access(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    tool: &ToolContract,
) -> ScResult<()> {
    let side = req_str(thread, "side")?;
    let reqs = thread_access_requirements(thread, features)?;
    for (requirement, needed_val) in reqs {
        let needed = val_f64(Some(&needed_val)).unwrap_or(0.0);
        if requirement == "entry_diameter_mm" {
            let limit = tool.limits.get("min_bore_mm");
            let lval = limit
                .filter(|l| known(Some(l)) && finite(&l.value))
                .and_then(|l| val_f64(Some(&l.value)))
                .filter(|&v| v > 0.0);
            let Some(lv) = lval else {
                return Err(ScError::ValueError(
                    "The thread tool minimum bore is unknown or invalid.".to_string(),
                ));
            };
            if needed < lv - 1e-9 {
                return Err(ScError::ValueError(format!(
                    "The insertion path bore is {} mm; the tool needs at least {} mm.",
                    fmt_g(needed),
                    fmt_g(lv)
                )));
            }
            continue;
        }
        let name = if requirement == "depth_mm" {
            "max_depth_mm"
        } else {
            requirement.as_str()
        };
        if side == "od" && !external_axial_limit_declared(Some(tool), name) {
            // Not tool data: the development assumption never limits an external thread (thread_cycle).
            continue;
        }
        let limit = tool.limits.get(name);
        let lval = limit
            .filter(|l| known(Some(l)) && finite(&l.value))
            .and_then(|l| val_f64(Some(&l.value)))
            .filter(|&v| v > 0.0);
        let Some(lv) = lval else {
            return Err(ScError::ValueError(format!(
                "Internal thread insertion requires {} mm; tool {name} is unknown.",
                fmt_g(needed)
            )));
        };
        if needed > lv + 1e-9 {
            return Err(ScError::ValueError(format!(
                "Internal thread insertion requires {} mm; tool {name} allows {} mm.",
                fmt_g(needed),
                fmt_g(lv)
            )));
        }
    }
    Ok(())
}

// py: lathe_cam/production_threads.py::thread_relief_features @ 197c505b922a
pub fn thread_relief_features(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> ScResult<Vec<String>> {
    let side = req_str(thread, "side")?;
    let desig = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
    let spec = parse_thread_spec(desig, Some(side), None)?;
    let z_end = req_f64(thread, "z_end")?;
    let z_start = req_f64(thread, "z_start")?;
    let starts_groove = value_is_truthy(thread.get("lead_in_groove"))
        || value_is_truthy(thread.get("start_groove"));
    let mut out = Vec::new();
    for f in features {
        if f.get("kind").and_then(Value::as_str) != Some("groove")
            || f.get("side").and_then(Value::as_str) != Some(side)
        {
            continue;
        }
        let (Some(z0), Some(z1), Some(w), Some(r)) = (
            val_f64(f.get("z0_mm")),
            val_f64(f.get("z1_mm")),
            val_f64(f.get("width_mm")),
            val_f64(f.get("radius_mm")),
        ) else {
            continue;
        };
        let end_match = -1e-7 <= z_end - z1 && z_end - z1 < 2.0 * spec.pitch_mm - 1e-7;
        let start_match = starts_groove && (z0 - z_start).abs() < 1e-6;
        let depth_ok = if side == "od" {
            r <= spec.external_minor_mm / 2.0
        } else {
            r >= spec.major_mm / 2.0
        };
        if (end_match || start_match) && w > 0.0 && depth_ok {
            if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
                out.push(fid.to_string());
            }
        }
    }
    Ok(out)
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
enum ReliefSpan {
    Geom(Option<String>, PyFloat, PyFloat),
    Id(String),
}

// py: lathe_cam/production_threads.py::missing_reliefs @ 5d4e9290c2c7
pub fn missing_reliefs(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    grooves: &[String],
) -> ScResult<BTreeSet<String>> {
    let span = |fid: &str| -> ReliefSpan {
        for f in features {
            if f.get("feature_id").and_then(Value::as_str) == Some(fid) {
                if let (Some(z0), Some(z1)) = (val_f64(f.get("z0_mm")), val_f64(f.get("z1_mm"))) {
                    return ReliefSpan::Geom(
                        f.get("side").and_then(Value::as_str).map(str::to_string),
                        PyFloat(py_round(z0, 6)),
                        PyFloat(py_round(z1, 6)),
                    );
                }
            }
        }
        ReliefSpan::Id(fid.to_string())
    };
    let cut: BTreeSet<ReliefSpan> = grooves.iter().map(|g| span(g)).collect();
    let mut out = BTreeSet::new();
    for fid in thread_relief_features(thread, features)? {
        if !cut.contains(&span(&fid)) {
            out.insert(fid);
        }
    }
    Ok(out)
}

// py: lathe_cam/production_threads.py::add_thread_operations @ cc95c9db4b33
#[allow(clippy::too_many_arguments)]
pub fn add_thread_operations(
    planned: &mut JsonMap<String, Value>,
    threads: &mut [JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    stock: &JsonMap<String, Value>,
    cutting_material: Option<&Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if !threads.is_empty() {
        let mc = adapt_machine(Some(machine), None);
        let req_caps = vec!["turning".to_string(), "spindle_synchronization".to_string()];
        let support = evaluate_machine_support(Some(&mc), &req_caps);
        if support.get("ok") != Some(&Value::Bool(true)) {
            let missing: Vec<String> = support
                .get("requirements")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_object)
                .filter(|r| r.get("status").and_then(Value::as_str) != Some("supported"))
                .map(|r| {
                    format!(
                        "{}={}",
                        r.get("capability").and_then(Value::as_str).unwrap_or(""),
                        r.get("status").and_then(Value::as_str).unwrap_or("")
                    )
                })
                .collect();
            let fids: Vec<Value> = threads
                .iter()
                .filter_map(|t| t.get("feature_id").cloned())
                .collect();
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("spindle_limit".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "The machine cannot cut the confirmed threads: {}",
                    missing.join(", ")
                )),
            );
            b.insert("feature_ids".to_string(), Value::Array(fids));
            return Ok(vec![b]);
        }
    }

    let ut_hooks = UPLOADED_TURNING_THREAD_HOOKS.get().copied();
    let get_qty = |cfg: &JsonMap<String, Value>, name: &str| -> Option<Value> {
        match ut_hooks {
            Some(h) => (h.quantity)(cfg, name),
            None => default_quantity(cfg, name),
        }
    };
    let all_rows = tool_rows(machine)?;
    let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for r in all_rows {
        if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
            rows.insert(aid.to_string(), r);
        }
    }
    let empty_map = JsonMap::new();
    let config_tools = config
        .get("tools")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let cut_mat = cutting_material.unwrap_or(material);

    let mut additions: Vec<(usize, Vec<JsonMap<String, Value>>)> = Vec::new();
    let mut blockers: Vec<JsonMap<String, Value>> = Vec::new();

    let mut ops_vec: Vec<JsonMap<String, Value>> = planned
        .get("operations")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut selected_tools: Vec<Value> = planned
        .get("selected_tools")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();

    let row_items: Vec<(String, JsonMap<String, Value>)> =
        rows.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
    let sorted_rows = py_sorted_by_key(
        row_items,
        |(_, r)| (tier_rank(Some(r)), PyFloat(purchase_cost(Some(r)))),
        false,
    );
    let all_rows_vec: Vec<JsonMap<String, Value>> = rows.values().cloned().collect();

    for thread in threads.iter_mut() {
        let side = req_str(thread, "side")?.to_string();
        let desig = thread
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
        let spec = parse_thread_spec(desig, Some(&side), None)?;
        let feat_id = req_str(thread, "feature_id")?.to_string();
        let req_item = thread
            .get("request_item")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();

        // A start groove shorter than the usual run-in: the spindle speed from the machine Z lag (step-classifier#237).
        if let Some(limit) = start_groove_speed_limit(thread, &spec, features, machine) {
            blockers.push(limit);
            continue;
        }

        let mut selected: Option<String> = None;
        let mut plan: Option<JsonMap<String, Value>> = None;
        let mut reasons: Vec<String> = Vec::new();
        let expected_role = if side == "od" {
            "thread_external"
        } else {
            "thread_internal"
        };

        for (aid, row) in &sorted_rows {
            if row.get("role").and_then(Value::as_str) != Some(expected_role) {
                continue;
            }
            if value_is_truthy(thread.get("tap_only")) {
                // A single-point thread to the shoulder needs a relief groove (resolve_threads): the tap cuts it.
                break;
            }
            let tool_cfg = config_tools
                .get(aid)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(aid.clone()))?;
            if let Some(mats_val) = row.get("materials").filter(|v| value_is_truthy(Some(v))) {
                let ok_mat = mats_val
                    .as_array()
                    .is_some_and(|arr| arr.iter().any(|m| m == material));
                if !ok_mat {
                    let m_str = material.as_str().unwrap_or("");
                    reasons.push(format!(
                        "{aid}: The declared materials do not include {m_str}."
                    ));
                    continue;
                }
            }
            if let Some(suit) = get_qty(tool_cfg, "material_suitability") {
                let ok_suit = match &suit {
                    Value::Array(arr) => arr.iter().any(|m| m == material),
                    other => other == material,
                };
                if !ok_suit {
                    let m_str = material.as_str().unwrap_or("");
                    reasons.push(format!(
                        "{aid}: The configured material does not include {m_str}."
                    ));
                    continue;
                }
            }
            if side == "id" {
                let mb = get_qty(tool_cfg, "min_bore_mm").and_then(|v| val_f64(Some(&v)));
                if mb.is_none_or(|v| v > spec.internal_minor_mm) {
                    reasons.push(format!("{aid}: The minimum entry bore does not fit."));
                    continue;
                }
            }
            let Some(h) = ut_hooks else {
                return Err(ScError::RuntimeError(
                    "uploaded_turning thread hooks not registered".to_string(),
                ));
            };
            let try_plan = (|| -> ScResult<JsonMap<String, Value>> {
                let contract = (h.tool_from_configuration)(tool_cfg, row, material)?;
                _check_thread_access(thread, features, &contract)?;
                let mut opts = G76Options::default();
                opts.hand = thread
                    .get("hand")
                    .and_then(Value::as_str)
                    .unwrap_or("right")
                    .to_string();
                opts.run_in_mm = val_f64(thread.get("run_in_mm"));
                plan_g76(
                    SpecOrStr::Spec(&spec),
                    &side,
                    req_f64(thread, "z_start")?,
                    g76_end_z(thread, &spec),
                    ToolOrRow::Contract(&contract),
                    cut_mat,
                    Some(machine),
                    &opts,
                )
            })();
            match try_plan {
                Ok(p) => {
                    selected = Some(aid.clone());
                    plan = Some(p);
                    break;
                }
                Err(exc) => {
                    reasons.push(format!("{aid}: {}", exc.message()));
                    continue;
                }
            }
        }

        let (Some(sel_aid), Some(plan_map)) = (selected, plan) else {
            if let Some(tap_hooks) = TAPPING_HOOKS.get().copied() {
                if spec.form == "metric"
                    && (tap_hooks.below_thread_bar_limit)(thread, config, &all_rows_vec)
                {
                    let tap_res: Result<(), TappingHookError> = (|| {
                        let hole = (tap_hooks.hole_limits)(thread, features)?;
                        let topology = hole.get("topology").and_then(Value::as_str).unwrap_or("");
                        let tap_row =
                            (tap_hooks.select_tap)(&spec, topology, &all_rows_vec, material)?;
                        let tap_aid = tap_row
                            .get("assembly_id")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .to_string();
                        let holder_id = tap_row
                            .get("holder_id")
                            .and_then(Value::as_str)
                            .unwrap_or("");
                        let tap_drill = val_f64(tap_row.get("tap_drill_mm")).unwrap_or(0.0);
                        let drill_end_z = val_f64(hole.get("drill_end_z_mm")).unwrap_or(0.0);
                        let h = ut_hooks.ok_or_else(|| TappingHookError {
                            code: "runtime_error".to_string(),
                            message: "uploaded_turning hooks not registered".to_string(),
                            values: JsonMap::new(),
                        })?;
                        let tap_cfg = config_tools
                            .get(&tap_aid)
                            .and_then(Value::as_object)
                            .ok_or_else(|| TappingHookError {
                                code: "tool_missing_for_feature".to_string(),
                                message: format!("missing config for {tap_aid}"),
                                values: JsonMap::new(),
                            })?;
                        let contract = (h.tool_from_configuration)(tap_cfg, &tap_row, material)
                            .map_err(|e| TappingHookError {
                                code: "tool_missing_for_feature".to_string(),
                                message: e.message().to_string(),
                                values: JsonMap::new(),
                            })?;
                        let holder_row = rows.get(holder_id).ok_or_else(|| TappingHookError {
                            code: "tool_missing_for_feature".to_string(),
                            message: format!("missing tap holder {holder_id}"),
                            values: JsonMap::new(),
                        })?;
                        let tap_plan = (tap_hooks.plan_tapping)(
                            thread, &hole, &contract, holder_row, machine, cut_mat,
                        )?;
                        let owners: Vec<usize> = ops_vec
                            .iter()
                            .enumerate()
                            .filter(|(_, task)| {
                                if task.get("strategy").and_then(Value::as_str)
                                    != Some("pilot_drilling")
                                {
                                    return false;
                                }
                                let Some(tid) = task.get("tool_id").and_then(Value::as_str) else {
                                    return false;
                                };
                                let Some(tcfg) = config_tools.get(tid).and_then(Value::as_object)
                                else {
                                    return false;
                                };
                                let dd = get_qty(tcfg, "drill_dia_mm")
                                    .and_then(|v| val_f64(Some(&v)))
                                    .unwrap_or(f64::NAN);
                                let fdez = val_f64(task.get("full_diameter_end_z_mm"))
                                    .unwrap_or(f64::INFINITY);
                                (dd - tap_drill).abs() < 1e-7 && fdez <= drill_end_z + 1e-7
                            })
                            .map(|(i, _)| i)
                            .collect();
                        if owners.is_empty() {
                            return Err(TappingHookError {
                                code: "tool_missing_for_feature".to_string(),
                                message: format!(
                                    "The id thread pitch {} mm needs a {} mm tap drill operation.",
                                    fmt_g(spec.pitch_mm),
                                    fmt_g(tap_drill)
                                ),
                                values: JsonMap::new(),
                            });
                        }
                        let overrun = val_f64(tap_plan.get("overrun_allowance_mm")).unwrap_or(0.0);
                        let prog_len =
                            val_f64(tap_plan.get("programmed_thread_length_mm")).unwrap_or(0.0);
                        let tap_rpm = tap_plan.get("rpm").cloned().unwrap_or(Value::Null);
                        let mut tap_meta = JsonMap::new();
                        // Python keeps the source values as they are (row['tap_drill_mm'] is an int 14, not 14.0).
                        tap_meta.insert(
                            "chamfer_length_mm".to_string(),
                            tap_plan
                                .get("chamfer_length_mm")
                                .cloned()
                                .unwrap_or(Value::Null),
                        );
                        tap_meta.insert(
                            "overrun_allowance_mm".to_string(),
                            tap_plan
                                .get("overrun_allowance_mm")
                                .cloned()
                                .unwrap_or(Value::Null),
                        );
                        tap_meta.insert(
                            "tap_drill_mm".to_string(),
                            tap_row.get("tap_drill_mm").cloned().unwrap_or(Value::Null),
                        );
                        thread.insert("tapping".to_string(), Value::Object(tap_meta));

                        let anchors: Vec<usize> = ops_vec
                            .iter()
                            .enumerate()
                            .filter(|(_, task)| {
                                if task.get("strategy").and_then(Value::as_str) == Some("parting") {
                                    return false;
                                }
                                let direct = task.get("feature_id").and_then(Value::as_str)
                                    == Some(feat_id.as_str());
                                let covered = task
                                    .get("covered_feature_ids")
                                    .and_then(Value::as_array)
                                    .is_some_and(|a| {
                                        a.iter().any(|v| v.as_str() == Some(feat_id.as_str()))
                                    });
                                direct || covered
                            })
                            .map(|(i, _)| i)
                            .collect();
                        let anchor = owners.into_iter().chain(anchors).max().unwrap_or(0);
                        let stock_z_max = val_f64(stock.get("z_max_mm")).unwrap_or(0.0);
                        let mut cut_obj = JsonMap::new();
                        cut_obj.insert("feed".to_string(), Value::from(spec.pitch_mm));
                        cut_obj.insert("rpm".to_string(), tap_rpm);
                        let mut task = JsonMap::new();
                        task.insert("feature_id".to_string(), Value::String(feat_id.clone()));
                        task.insert("setup_id".to_string(), Value::String("turning".to_string()));
                        task.insert("strategy".to_string(), Value::String("tapping".to_string()));
                        task.insert(
                            "operation_kind".to_string(),
                            Value::String("tap".to_string()),
                        );
                        task.insert("tool_id".to_string(), Value::String(tap_aid.clone()));
                        task.insert("tool_code".to_string(), Value::from(102));
                        task.insert(
                            "initial_position_zr".to_string(),
                            serde_json::json!([py_round(stock_z_max + 12.0, 6), 0.0]),
                        );
                        task.insert("entry_diameter_mm".to_string(), Value::from(tap_drill));
                        task.insert("thread".to_string(), Value::Object(thread.clone()));
                        task.insert("tapping_hole".to_string(), Value::Object(hole));
                        task.insert("tapping_material".to_string(), material.clone());
                        task.insert("tapping_plan".to_string(), Value::Object(tap_plan));
                        task.insert("cutting".to_string(), Value::Object(cut_obj));
                        task.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
                        task.insert(
                            "notes".to_string(),
                            serde_json::json!([format!(
                                "The spindle overrun allowance is {} mm. The programmed thread length is {} mm.",
                                fmt_g(overrun),
                                fmt_g(prog_len)
                            )]),
                        );
                        additions.push((anchor, vec![task]));
                        let mut sel_entry = JsonMap::new();
                        sel_entry.insert("assembly_id".to_string(), Value::String(tap_aid));
                        sel_entry.insert("duty".to_string(), Value::String("tap".to_string()));
                        sel_entry.insert("role".to_string(), Value::String("tap".to_string()));
                        selected_tools.push(Value::Object(sel_entry));
                        Ok(())
                    })();
                    if let Err(exc) = tap_res {
                        let mut vals = JsonMap::new();
                        for (k, v) in exc.values {
                            if k != "required_drill_end_z_mm" {
                                vals.insert(k, v);
                            }
                        }
                        let mut b = JsonMap::new();
                        b.insert("code".to_string(), Value::String(exc.code));
                        b.insert(
                            "message".to_string(),
                            Value::String(format!("{req_item}: {}", exc.message)),
                        );
                        b.insert(
                            "feature_ids".to_string(),
                            Value::Array(vec![Value::String(feat_id.clone())]),
                        );
                        if !vals.is_empty() {
                            b.insert("values".to_string(), Value::Object(vals));
                        }
                        blockers.push(b);
                    }
                    continue;
                }
            }

            let mut vals = JsonMap::new();
            vals.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
            vals.insert("thread_diameter_mm".to_string(), Value::from(spec.major_mm));
            vals.insert(
                "profile_angle_deg".to_string(),
                Value::from(spec.profile_angle_deg),
            );
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert(
                "detail".to_string(),
                Value::String("thread_tool_unavailable".to_string()),
            );
            b.insert(
                "tool_role".to_string(),
                Value::String(format!("thread_{side}")),
            );
            b.insert("values".to_string(), Value::Object(vals));
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{req_item}: No {side} {} thread tool ({} degrees) can cut pitch {} mm. {}",
                    spec.form,
                    fmt_g(spec.profile_angle_deg),
                    fmt_g(spec.pitch_mm),
                    reasons.join(" ")
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(vec![Value::String(feat_id.clone())]),
            );
            blockers.push(b);
            continue;
        };

        let surface = if side == "od" {
            spec.major_mm / 2.0
        } else {
            spec.internal_minor_mm / 2.0
        };
        let src_r = req_f64(thread, "source_radius_mm")?;
        if (side == "od" && src_r < surface - 1e-7) || (side == "id" && src_r > surface + 1e-7) {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("invalid_request".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{req_item}: Feature {feat_id} has no material for the basic thread blank diameter {} mm.",
                    fmt_g(2.0 * surface)
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(vec![Value::String(feat_id.clone())]),
            );
            blockers.push(b);
            continue;
        }

        let anchors: Vec<usize> = ops_vec
            .iter()
            .enumerate()
            .filter(|(_, task)| {
                let strat = task.get("strategy").and_then(Value::as_str).unwrap_or("");
                if matches!(strat, "parting" | "pilot_drilling" | "drilling") {
                    return false;
                }
                let direct =
                    task.get("feature_id").and_then(Value::as_str) == Some(feat_id.as_str());
                let covered = task
                    .get("covered_feature_ids")
                    .and_then(Value::as_array)
                    .is_some_and(|a| a.iter().any(|v| v.as_str() == Some(feat_id.as_str())));
                direct || covered
            })
            .map(|(i, _)| i)
            .collect();
        if anchors.is_empty() {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("thread_feature_not_found".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{req_item}: Feature {feat_id} has no diameter finishing operation."
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(vec![Value::String(feat_id.clone())]),
            );
            blockers.push(b);
            continue;
        }
        let orig_anchor = *anchors.iter().max().unwrap();
        let relief_ids = thread_relief_features(thread, features)?;
        let relief_tasks: Vec<usize> = ops_vec
            .iter()
            .enumerate()
            .filter(|(_, task)| {
                task.get("strategy").and_then(Value::as_str) == Some("groove")
                    && task
                        .get("feature_id")
                        .and_then(Value::as_str)
                        .is_some_and(|fid| relief_ids.iter().any(|r| r == fid))
            })
            .map(|(i, _)| i)
            .collect();
        let cut_groove_fids: Vec<String> = relief_tasks
            .iter()
            .filter_map(|&i| {
                ops_vec[i]
                    .get("feature_id")
                    .and_then(Value::as_str)
                    .map(str::to_string)
            })
            .collect();
        let missing = missing_reliefs(thread, features, &cut_groove_fids)?;
        if !missing.is_empty() {
            let sorted_missing: Vec<String> = missing.into_iter().collect();
            let mut fids = vec![Value::String(feat_id.clone())];
            fids.extend(sorted_missing.iter().cloned().map(Value::String));
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("thread_runout_missing".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "{req_item}: The relief groove has no machining operation: {}.",
                    sorted_missing.join(", ")
                )),
            );
            b.insert("feature_ids".to_string(), Value::Array(fids));
            blockers.push(b);
            continue;
        }

        let owner_has_profile = value_is_truthy(ops_vec[orig_anchor].get("profile_feature_ids"));
        let mut owner = ops_vec[orig_anchor].clone();
        let anchor = relief_tasks.into_iter().fold(orig_anchor, usize::max);
        let prep_aid = req_str(&owner, "tool_id")?.to_string();
        if side == "od" {
            let Some(h) = ut_hooks else {
                return Err(ScError::RuntimeError(
                    "uploaded_turning thread hooks not registered".to_string(),
                ));
            };
            let prep_cfg = config_tools
                .get(&prep_aid)
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError(prep_aid.clone()))?;
            let prep_role = rows
                .get(&prep_aid)
                .and_then(|r| r.get("role"))
                .and_then(Value::as_str)
                .unwrap_or("");
            let polygon = (h.cutting_polygon)(prep_cfg, prep_role)?;
            let max_r = polygon
                .iter()
                .map(|p| p.1)
                .fold(f64::NEG_INFINITY, f64::max);
            let min_r = polygon.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let span = max_r - min_r;
            if let Some(cut) = owner.get_mut("cutting").and_then(Value::as_object_mut) {
                let cur = val_f64(cut.get("radial_step_mm")).unwrap_or(span * 0.95);
                cut.insert(
                    "radial_step_mm".to_string(),
                    Value::from(cur.min(span * 0.95)),
                );
            }
            if !owner_has_profile {
                ops_vec[orig_anchor] = owner.clone();
            }
        }

        let stock_z_max = req_f64(stock, "z_max_mm")?;
        let initial_z = py_round(stock_z_max + 12.0, 6);
        let clearance = req_f64(&owner, "clearance_radius_mm")?;
        let mut common_cutting = owner
            .get("cutting")
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        common_cutting.insert("finish_allowance_mm".to_string(), Value::from(0.0));
        let mut common = JsonMap::new();
        common.insert("feature_id".to_string(), Value::String(feat_id.clone()));
        common.insert("setup_id".to_string(), Value::String("turning".to_string()));
        common.insert("tool_id".to_string(), Value::String(prep_aid));
        common.insert(
            "tool_code".to_string(),
            owner.get("tool_code").cloned().unwrap_or(Value::Null),
        );
        common.insert(
            "initial_position_zr".to_string(),
            serde_json::json!([initial_z, clearance]),
        );
        common.insert("clearance_radius_mm".to_string(), Value::from(clearance));
        common.insert(
            "entry_diameter_mm".to_string(),
            owner
                .get("entry_diameter_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        common.insert("thread".to_string(), Value::Object(thread.clone()));
        common.insert("cutting".to_string(), Value::Object(common_cutting));

        let mut start_r = if side == "od" {
            val_f64(stock.get("radius_mm")).unwrap_or(src_r)
        } else {
            src_r
        };
        let tp = thread_profile(thread, false)?;
        let part_min_z = features
            .iter()
            .flat_map(pts_zr)
            .map(|p| p.0)
            .fold(f64::INFINITY, f64::min);
        if side == "od" && tp.last().is_some_and(|p| p.0 >= part_min_z - 1e-9) {
            let cd = load_cutting_data()?;
            let fa = val_f64(cd.get("finish_allowance_mm")).unwrap_or(0.0);
            start_r = start_r.min(src_r.max(surface) + fa);
        }

        let mut preparation = common.clone();
        preparation.insert(
            "strategy".to_string(),
            Value::String("thread_prepare".to_string()),
        );
        preparation.insert(
            "operation_kind".to_string(),
            Value::String(
                if side == "od" {
                    "od_finish"
                } else {
                    "id_finish"
                }
                .to_string(),
            ),
        );
        preparation.insert("start_radius_mm".to_string(), Value::from(start_r));

        let mut chamfer = common;
        chamfer.insert(
            "strategy".to_string(),
            Value::String("thread_chamfer".to_string()),
        );
        chamfer.insert(
            "operation_kind".to_string(),
            Value::String("chamfer".to_string()),
        );
        chamfer.insert("start_radius_mm".to_string(), Value::from(surface));

        let init_r = if value_is_truthy(thread.get("lead_in_groove")) {
            (surface + 6.0).max(val_f64(stock.get("radius_mm")).unwrap_or(0.0) + 2.0)
        } else if side == "od" {
            surface + 6.0
        } else {
            surface - 1.0
        };
        let z_start = req_f64(thread, "z_start")?;
        let z_end = req_f64(thread, "z_end")?;
        let covered: Vec<Value> = features
            .iter()
            .filter(|f| {
                let f_side = f.get("side").and_then(Value::as_str).unwrap_or("");
                let f_kind = f.get("kind").and_then(Value::as_str).unwrap_or("");
                if f_side != side || !matches!(f_kind, "cylinder" | "bore") {
                    return false;
                }
                let pts = pts_zr(f);
                if pts.len() < 2 {
                    return false;
                }
                let r_ok = pts.iter().all(|p| (p.1 - src_r).abs() < 1e-7);
                let z_min = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let z_max = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                r_ok && z_min <= z_end + 1e-7 && z_max >= z_start - 1e-7
            })
            .filter_map(|f| f.get("feature_id").cloned())
            .collect();

        let mut task_cut = JsonMap::new();
        task_cut.insert("feed".to_string(), Value::from(spec.pitch_mm));
        task_cut.insert(
            "rpm".to_string(),
            plan_map.get("rpm").cloned().unwrap_or(Value::Null),
        );
        let g76_passes = plan_map
            .get("passes")
            .and_then(Value::as_array)
            .map(|a| a.len() as i64)
            .unwrap_or(0);
        let mut task = JsonMap::new();
        task.insert("feature_id".to_string(), Value::String(feat_id));
        task.insert("setup_id".to_string(), Value::String("turning".to_string()));
        task.insert("strategy".to_string(), Value::String("g76".to_string()));
        task.insert(
            "operation_kind".to_string(),
            Value::String(format!("thread_{side}")),
        );
        task.insert("tool_id".to_string(), Value::String(sel_aid.clone()));
        task.insert("tool_code".to_string(), Value::from(102));
        task.insert(
            "initial_position_zr".to_string(),
            serde_json::json!([initial_z, init_r]),
        );
        task.insert("entry_diameter_mm".to_string(), Value::from(2.0 * surface));
        task.insert("thread".to_string(), Value::Object(thread.clone()));
        task.insert("cutting".to_string(), Value::Object(task_cut));
        task.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
        task.insert("g76_passes".to_string(), Value::from(g76_passes));
        task.insert("covered_feature_ids".to_string(), Value::Array(covered));

        let starts_in_groove = value_is_truthy(thread.get("lead_in_groove"))
            || value_is_truthy(thread.get("start_groove"));
        let chamfered = side == "od" && modelled_lead_chamfer(thread, &spec, features).is_some();
        let batch = if starts_in_groove || chamfered {
            vec![preparation, task]
        } else {
            vec![preparation, chamfer, task]
        };
        additions.push((anchor, batch));
        let mut sel_entry = JsonMap::new();
        sel_entry.insert("assembly_id".to_string(), Value::String(sel_aid.clone()));
        sel_entry.insert("duty".to_string(), Value::String(format!("thread_{side}")));
        sel_entry.insert(
            "role".to_string(),
            rows.get(&sel_aid)
                .and_then(|r| r.get("role"))
                .cloned()
                .unwrap_or(Value::Null),
        );
        selected_tools.push(Value::Object(sel_entry));
    }

    let sorted_additions = py_sorted_by_key(additions, |a| a.0, true);
    for (anchor, tasks) in sorted_additions {
        let pos = (anchor + 1).min(ops_vec.len());
        ops_vec.splice(pos..pos, tasks);
    }
    planned.insert(
        "operations".to_string(),
        Value::Array(ops_vec.into_iter().map(Value::Object).collect()),
    );
    planned.insert("selected_tools".to_string(), Value::Array(selected_tools));
    Ok(blockers)
}

// py: lathe_cam/production_threads.py::modelled_lead_chamfer @ c4ff4230b543
pub fn modelled_lead_chamfer<'a>(
    thread: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    features: &'a [JsonMap<String, Value>],
) -> Option<&'a JsonMap<String, Value>> {
    let start = val_f64(thread.get("z_start"))?;
    let end = val_f64(thread.get("z_end"))?;
    let src_r = val_f64(thread.get("source_radius_mm"))?;
    let radius = spec.major_mm / 2.0;
    let size = (spec.pitch_mm / 2.0).min((start - end) / 4.0);
    for f in features {
        let points = pts_zr(f);
        if f.get("kind").and_then(Value::as_str) != Some("chamfer")
            || f.get("side").and_then(Value::as_str) != Some("od")
            || points.len() != 2
        {
            continue;
        }
        let near = if (points[0].0 - start).abs() <= (points[1].0 - start).abs() {
            points[0]
        } else {
            points[1]
        };
        let far = if points[0].0 >= points[1].0 {
            points[0]
        } else {
            points[1]
        };
        if (near.0 - start).abs() < 1e-6
            && (near.1 - src_r).abs() < 1e-6
            && far.0 > start + 1e-7
            && far.1 <= radius - size + 1e-7
        {
            return Some(f);
        }
    }
    None
}

// py: lathe_cam/production_threads.py::thread_profile @ d6bf14158308
pub fn thread_profile(thread: &JsonMap<String, Value>, chamfer: bool) -> ScResult<Vec<(f64, f64)>> {
    let side = req_str(thread, "side")?;
    let desig = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
    let spec = parse_thread_spec(desig, Some(side), None)?;
    let radius = if side == "od" {
        spec.major_mm / 2.0
    } else {
        spec.internal_minor_mm / 2.0
    };
    let start = req_f64(thread, "z_start")?;
    let mut end = req_f64(thread, "z_end")?;
    let mut points = if chamfer {
        let size = (spec.pitch_mm / 2.0).min((start - end) / 4.0);
        let r0 = radius + if side == "od" { -size } else { size };
        vec![(start, r0), (start - size, radius)]
    } else {
        if side == "od" {
            end = g76_end_z(thread, &spec) - tool_tip_reach_mm(&spec);
        }
        vec![(start, radius), (end, radius)]
    };
    if side != "od" {
        points.reverse();
    }
    Ok(points)
}

// py: lathe_cam/production_threads.py::thread_zone_bounds @ e37c5d73b054
pub fn thread_zone_bounds(thread: &JsonMap<String, Value>) -> ScResult<(f64, f64, f64, f64)> {
    if let Some(cb) = thread
        .get("carried_bounds_mm")
        .and_then(Value::as_array)
        .filter(|a| a.len() == 4)
    {
        return Ok((
            val_f64(cb.first()).unwrap_or(0.0),
            val_f64(cb.get(1)).unwrap_or(0.0),
            val_f64(cb.get(2)).unwrap_or(0.0),
            val_f64(cb.get(3)).unwrap_or(0.0),
        ));
    }
    let side = req_str(thread, "side")?;
    let desig = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
    let spec = parse_thread_spec(desig, Some(side), None)?;
    let source = req_f64(thread, "source_radius_mm")?;
    let (mut inner, outer) = if side == "od" {
        (
            (spec.external_minor_mm / 2.0).min(spec.major_mm / 2.0 - spec.pitch_mm / 2.0),
            source.max(spec.major_mm / 2.0),
        )
    } else {
        (
            source.min(spec.internal_minor_mm / 2.0),
            (spec.major_mm / 2.0).max(spec.internal_minor_mm / 2.0 + spec.pitch_mm / 2.0),
        )
    };
    let z_start = req_f64(thread, "z_start")?;
    let mut lo = g76_end_z(thread, &spec) - tool_tip_reach_mm(&spec);
    let hi = z_start + 3.0;
    if let Some(tap) = thread.get("tapping").and_then(Value::as_object) {
        let tap_drill = val_f64(tap.get("tap_drill_mm")).unwrap_or(0.0);
        let chamfer_len = val_f64(tap.get("chamfer_length_mm")).unwrap_or(0.0);
        let overrun = val_f64(tap.get("overrun_allowance_mm")).unwrap_or(0.0);
        inner = inner.min(tap_drill / 2.0);
        lo = req_f64(thread, "z_end")? - chamfer_len - overrun;
    }
    Ok((lo, hi, inner, outer))
}

// py: lathe_cam/production_threads.py::carried_thread_zones @ 66666cf168e3
pub fn carried_thread_zones(
    threads: &[JsonMap<String, Value>],
    length: f64,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut out = Vec::with_capacity(threads.len());
    for thread in threads {
        let (lo, hi, inner, outer) = thread_zone_bounds(thread)?;
        let mut entry = JsonMap::new();
        entry.insert(
            "request_item".to_string(),
            thread.get("request_item").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "feature_id".to_string(),
            thread.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "side".to_string(),
            thread.get("side").cloned().unwrap_or(Value::Null),
        );
        entry.insert(
            "spec".to_string(),
            thread.get("spec").cloned().unwrap_or(Value::Null),
        );
        entry.insert("setup_id".to_string(), Value::String("turning".to_string()));
        entry.insert(
            "carried_bounds_mm".to_string(),
            serde_json::json!([-hi - length, -lo - length, inner, outer]),
        );
        out.push(entry);
    }
    Ok(out)
}

// py: lathe_cam/production_threads.py::thread_zone_shape @ 22dd3877d424
pub fn thread_zone_shape(threads: &[JsonMap<String, Value>]) -> ScResult<Option<TopoDS_Shape>> {
    let mut shape: Option<TopoDS_Shape> = None;
    let z_dir =
        gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::custom("OccError", e.to_string()))?;
    for thread in threads {
        let (lo, hi, inner, outer) = thread_zone_bounds(thread)?;
        let axis = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, lo), &z_dir)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let outer_cyl = BRepPrimAPI_MakeCylinder::new(&axis, outer + 1e-6, hi - lo)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let inner_cyl = BRepPrimAPI_MakeCylinder::new(&axis, (inner - 1e-6).max(1e-6), hi - lo)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?
            .Shape()
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let annulus = boolean("cut", &outer_cyl, &inner_cyl)?;
        shape = match shape {
            None => Some(annulus),
            Some(prev) => Some(boolean("fuse", &prev, &annulus)?),
        };
    }
    Ok(shape)
}

// py: lathe_cam/production_threads.py::protected_thread_target @ 821388ef8bb5
pub fn protected_thread_target(
    target_shape: &TopoDS_Shape,
    threads: &[JsonMap<String, Value>],
) -> ScResult<TopoDS_Shape> {
    if threads.is_empty() {
        return Ok(target_shape.clone());
    }
    match thread_zone_shape(threads)? {
        Some(zone) => boolean("cut", target_shape, &zone),
        None => Ok(target_shape.clone()),
    }
}

// py: lathe_cam/production_threads.py::compare_thread_zones @ a79137016b22
pub fn compare_thread_zones(
    target_shape: &TopoDS_Shape,
    target_volume: Option<f64>,
    stock: &TopoDS_Shape,
    threads: &[JsonMap<String, Value>],
) -> ScResult<GeometryServiceResult> {
    if threads.is_empty() {
        return Ok(compare_solids(
            Some(target_shape),
            Some(stock),
            target_volume,
        ));
    }
    let Some(zone) = thread_zone_shape(threads)? else {
        return Ok(compare_solids(
            Some(target_shape),
            Some(stock),
            target_volume,
        ));
    };
    let cut_target = boolean("cut", target_shape, &zone)?;
    let cut_stock = boolean("cut", stock, &zone)?;
    let mut comparison = compare_solids(Some(&cut_target), Some(&cut_stock), None);
    comparison.diagnostics.insert(
        "thread_zones".to_string(),
        Value::Array(threads.iter().cloned().map(Value::Object).collect()),
    );
    comparison.diagnostics.insert(
        "thread_geometry".to_string(),
        Value::String("revolved_profile_approximation".to_string()),
    );
    comparison
        .diagnostics
        .insert("thread_form_checked".to_string(), Value::Bool(false));
    Ok(comparison)
}

// py: lathe_cam/production_threads.py::worm_run_in_mm @ 4028f6974e12
pub fn worm_run_in_mm(
    features: &[JsonMap<String, Value>],
    spec: &ThreadSpec,
    start: f64,
    end: f64,
    hand: &str,
) -> Option<f64> {
    let root = spec.external_minor_mm / 2.0;
    let sign = if hand != "left" { 1.0 } else { -1.0 };
    let origin = if hand != "left" { start } else { end };
    let reach = 3.0 * spec.pitch_mm;
    let half = spec.root_flat_mm() / 2.0;
    let tangent = (spec.profile_angle_deg / 2.0).to_radians().tan();
    let mut best: Option<f64> = None;
    for feature in features {
        if !matches!(
            feature.get("side").and_then(Value::as_str),
            Some("od" | "radial_wall")
        ) {
            continue;
        }
        let points = pts_zr(feature);
        for w in points.windows(2) {
            for &(z, r) in &[w[0], w[1]] {
                let distance = sign * (z - origin);
                if 1e-7 < distance && distance <= reach + 1e-7 && r > root + 1e-7 {
                    let clear = distance - half - (r - root) * tangent - RUN_IN_CLEARANCE_MM;
                    best = Some(match best {
                        None => clear,
                        Some(b) => b.min(clear),
                    });
                }
            }
        }
    }
    best.map(|b| b.max(0.0))
}

// py: lathe_cam/production_threads.py::g76_stage_request @ 9b6865a30c07
pub fn g76_stage_request(
    thread: &JsonMap<String, Value>,
    material: &Value,
) -> ScResult<JsonMap<String, Value>> {
    let side = req_str(thread, "side")?;
    let desig = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
    let spec = parse_thread_spec(desig, Some(side), None)?;
    let mut request = JsonMap::new();
    request.insert("spec".to_string(), Value::String(desig.to_string()));
    request.insert("side".to_string(), Value::String(side.to_string()));
    request.insert(
        "z_start".to_string(),
        Value::from(req_f64(thread, "z_start")?),
    );
    request.insert("z_end".to_string(), Value::from(g76_end_z(thread, &spec)));
    request.insert("material".to_string(), material.clone());
    if thread.get("hand").and_then(Value::as_str) == Some("left") {
        request.insert("hand".to_string(), Value::String("left".to_string()));
    }
    if value_is_truthy(thread.get("lead_in_groove"))
        || value_is_truthy(thread.get("axial_approach"))
    {
        request.insert("axial_approach".to_string(), Value::Bool(true));
    }
    if value_is_truthy(thread.get("start_groove")) {
        request.insert("axial_retract".to_string(), Value::Bool(true));
    }
    if let Some(ri) = thread.get("run_in_mm").filter(|v| !v.is_null()) {
        request.insert("run_in_mm".to_string(), ri.clone());
    }
    Ok(request)
}

// py: lathe_cam/production_threads.py::g76_approach @ 4b9f8b4a490c
pub fn g76_approach(
    start_zr: (f64, f64),
    entry: &JsonMap<String, Value>,
    axial: bool,
) -> ScResult<Vec<(f64, f64)>> {
    let ez = req_f64(entry, "Z")?;
    let ex = req_f64(entry, "X")?;
    let a = (ez, ex / 2.0);
    if axial && start_zr.1 > a.1 + 1e-9 && (start_zr.0 - a.0).abs() > 1e-9 {
        Ok(vec![(a.0, start_zr.1), a])
    } else {
        Ok(vec![a])
    }
}

// py: lathe_cam/production_threads.py::planned_g76_stream @ 3c7687fc6d97
pub fn planned_g76_stream(
    plan: &JsonMap<String, Value>,
    initial: &NCInitialState,
    operation: &str,
    axial_approach: bool,
    axial_retract: bool,
) -> ScResult<MotionStream> {
    let dialect_map = dialects();
    let syntec = dialect_map
        .get("syntec_22ta_lathe")
        .ok_or_else(|| ScError::KeyError("syntec_22ta_lathe".to_string()))?;
    let tool =
        initial.tools.values().next().ok_or_else(|| {
            ScError::ValueError("initial state has no installed tool".to_string())
        })?;
    let mut position = initial.position.clone();
    let mut events: Vec<MotionEvent> = Vec::new();
    let sb = plan
        .get("second_block")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("second_block".to_string()))?;
    let entry = plan
        .get("start")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("start".to_string()))?;
    let pitch = req_f64(sb, "F")?;
    let sb_z = req_f64(sb, "Z")?;
    let entry_z = req_f64(entry, "Z")?;
    let entry_x = req_f64(entry, "X")?;
    let plan_rpm = req_f64(plan, "rpm")?;
    let way = if sb_z > entry_z { 1.0 } else { -1.0 };
    let signed = -way * pitch * (syntec.g32_m4_phase_sign as f64);
    let mut phase: Option<f64> = None;
    let ref_pt = tool
        .reference_point
        .value
        .as_str()
        .unwrap_or("unresolved")
        .to_string();

    let init_z = position
        .linear_mm
        .get("Z")
        .copied()
        .flatten()
        .unwrap_or(0.0);
    let init_r = position
        .linear_mm
        .get("R")
        .copied()
        .flatten()
        .unwrap_or(0.0);

    let mut do_move = |kind: &str,
                       x_diam: f64,
                       z_coord: f64,
                       segment: Option<&str>,
                       pass_info: Option<&JsonMap<String, Value>>| {
        let mut linear = IndexMap::new();
        linear.insert("Z".to_string(), Some(z_coord));
        linear.insert("R".to_string(), Some(x_diam / 2.0));
        let mut end = MotionPoint {
            frame_id: position.frame_id.clone(),
            linear_mm: linear,
            rotary_deg: IndexMap::new(),
            spindle_phase_deg: None,
        };
        let mut sync: Option<SpindleSynchronization> = None;
        if kind == "synchronized" {
            let prev_z = position
                .linear_mm
                .get("Z")
                .copied()
                .flatten()
                .unwrap_or(0.0);
            let next_phase = phase.unwrap_or(0.0) + 360.0 * (z_coord - prev_z) / signed;
            phase = Some(next_phase);
            end.spindle_phase_deg = Some(next_phase);
            let pass_idx = pass_info
                .and_then(|pi| pi.get("pass_index"))
                .and_then(Value::as_i64);
            sync = Some(SpindleSynchronization {
                spindle_id: "main".to_string(),
                lead_mm: Some(pitch),
                signed_lead_mm: Some(signed),
                start_index: Some(0),
                pass_index: pass_idx,
            });
        } else if segment == Some("infeed") {
            phase = Some(0.0);
            end.spindle_phase_deg = Some(0.0);
        } else {
            phase = None;
        }
        let mut parameters = IndexMap::new();
        if let Some(pi) = pass_info {
            parameters.insert(
                "thread_geometry".to_string(),
                declared(
                    Some(Value::String("revolved_profile_approximation".to_string())),
                    None,
                    None,
                    None,
                    None,
                ),
            );
            parameters.insert(
                "thread_form_checked".to_string(),
                declared(Some(Value::Bool(false)), None, None, None, None),
            );
            parameters.insert(
                "g76_pass".to_string(),
                declared(Some(Value::Object(pi.clone())), None, None, None, None),
            );
            parameters.insert(
                "segment".to_string(),
                declared(
                    segment.map(|s| Value::String(s.to_string())),
                    None,
                    None,
                    None,
                    None,
                ),
            );
        }
        let feed_mode = if sync.is_some() {
            "synchronized_lead"
        } else {
            "per_revolution"
        };
        events.push(MotionEvent {
            event_id: format!("{operation}:{}", events.len()),
            kind: kind.to_string(),
            operation_id: Some(operation.to_string()),
            tool_id: Some(tool.tool_id.clone()),
            setup_id: Some(initial.setup_id.clone()),
            start: Some(position.clone()),
            end: Some(end.clone()),
            feed: FeedContract {
                mode: feed_mode.to_string(),
                value: Some(pitch),
                unit: Some("mm/rev".to_string()),
            },
            spindle_rpm: Some(plan_rpm),
            synchronization: sync,
            reference_point: ref_pt.clone(),
            compensation: declared(None, None, None, None, None),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters,
        });
        position = end;
    };

    for (z, r) in g76_approach((init_z, init_r), entry, axial_approach)? {
        do_move("rapid", 2.0 * r, z, None, None);
    }
    if let Some(passes) = plan.get("passes").and_then(Value::as_array) {
        for pv in passes {
            let Some(p) = pv.as_object() else {
                continue;
            };
            let p_start = p
                .get("start")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("pass.start".to_string()))?;
            let p_cut_end = p
                .get("cut_end")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("pass.cut_end".to_string()))?;
            let p_end = p
                .get("end")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("pass.end".to_string()))?;
            let ps_x = req_f64(p_start, "X")?;
            let ps_z = req_f64(p_start, "Z")?;
            let pce_x = req_f64(p_cut_end, "X")?;
            let pce_z = req_f64(p_cut_end, "Z")?;
            let pe_x = req_f64(p_end, "X")?;
            let pe_z = req_f64(p_end, "Z")?;
            do_move("rapid", entry_x, ps_z, Some("position"), Some(p));
            do_move("rapid", ps_x, ps_z, Some("infeed"), Some(p));
            do_move("synchronized", pce_x, pce_z, Some("cut"), Some(p));
            if p_end != p_cut_end {
                do_move("synchronized", pe_x, pe_z, Some("chamfer"), Some(p));
            }
            do_move("rapid", entry_x, pe_z, Some("retract"), Some(p));
            do_move("rapid", entry_x, entry_z, Some("return"), Some(p));
        }
    }
    do_move("rapid", entry_x, entry_z, None, None);
    if axial_retract {
        // Out of the bore along Z at the start radius (post_syntec axial_retract_z), then home.
        do_move("rapid", entry_x, init_z, None, None);
    }
    let home = initial
        .machine_home_position
        .as_ref()
        .ok_or_else(|| ScError::ValueError("machine_home_position required".to_string()))?;
    let home_r = home.linear_mm.get("R").copied().flatten().unwrap_or(0.0);
    let home_z = home.linear_mm.get("Z").copied().flatten().unwrap_or(0.0);
    let cur_z = if axial_retract { init_z } else { entry_z };
    do_move("rapid", 2.0 * home_r, cur_z, None, None);
    do_move("rapid", 2.0 * home_r, home_z, None, None);

    let mut stream = MotionStream {
        stream_id: operation.to_string(),
        events,
        source: SourceRecord::capture(&Value::Object(plan.clone()), "thread_cycle.plan_g76"),
        native_convention: initial.dialect.clone(),
        initial_position: Some(initial.position.clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/production_threads.py::replay_g76 @ c96abe5aaa9d
#[allow(clippy::too_many_arguments)]
pub fn replay_g76(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<SolidReplayResult> {
    let mut events: Vec<MotionEvent> = Vec::with_capacity(stream.events.len());
    for ev in &stream.events {
        let mut e = ev.clone();
        if e.synchronization.is_some() {
            let tag = e.parameters.get("thread_geometry");
            if tag.is_none_or(|t| t.value.as_str() != Some("revolved_profile_approximation"))
                || !e.parameters.contains_key("g76_pass")
            {
                return Err(ScError::ValueError(
                    "Revolved thread replay requires interpreter-expanded G76 motion.".to_string(),
                ));
            }
            e.kind = "linear".to_string();
            e.synchronization = None;
            e.feed = FeedContract {
                mode: "per_revolution".to_string(),
                value: e.feed.value,
                unit: Some("mm/rev".to_string()),
            };
        }
        if let Some(ref mut s) = e.start {
            s.spindle_phase_deg = None;
        }
        if let Some(ref mut end) = e.end {
            end.spindle_phase_deg = None;
        }
        events.push(e);
    }
    let mut approx = stream.clone();
    approx.events = events;
    if let Some(ref mut ip) = approx.initial_position {
        ip.spindle_phase_deg = None;
    }
    approx.content_sha256 = String::new();
    approx.seal()?;

    let mut result = replay(
        &approx, stock, tools, protected, fixtures, origin, axis, radial,
    );
    let ev_by_id: HashMap<&str, &MotionEvent> = approx
        .events
        .iter()
        .map(|e| (e.event_id.as_str(), e))
        .collect();
    if let Some(issues) = result
        .report
        .get_mut("issues")
        .and_then(Value::as_array_mut)
    {
        for iv in issues.iter_mut() {
            let Some(issue) = iv.as_object_mut() else {
                continue;
            };
            let ev_opt = issue
                .get("event_id")
                .and_then(Value::as_str)
                .and_then(|id| ev_by_id.get(id).copied());
            if let Some(ev) = ev_opt {
                if let Some(ref st) = ev.start {
                    issue.insert(
                        "start_zr".to_string(),
                        serde_json::to_value(&st.linear_mm).unwrap_or(Value::Null),
                    );
                }
                if let Some(ref en) = ev.end {
                    issue.insert(
                        "end_zr".to_string(),
                        serde_json::to_value(&en.linear_mm).unwrap_or(Value::Null),
                    );
                }
                let seg = ev
                    .parameters
                    .get("segment")
                    .map(|d| d.value.clone())
                    .unwrap_or(Value::Null);
                issue.insert("g76_segment".to_string(), seg);
            }
        }
    }
    result.report.insert(
        "thread_geometry".to_string(),
        Value::String("revolved_profile_approximation".to_string()),
    );
    result
        .report
        .insert("thread_form_checked".to_string(), Value::Bool(false));
    Ok(result)
}
