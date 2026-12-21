//! Confirmed ID taps with G32 and a tension-compression holder.
//!
//! The stop model is an engineering assumption, not a measured TL460 brake curve.
//! NC replay proves the axial envelope and reversal, not the helical form or 6H fit.

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::fmt;
use std::sync::OnceLock;

use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_occ::BRepExtrema::BRepExtrema_DistShapeShape;
use sc_occ::TopAbs::TopAbs_FACE;
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_format, py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::cam_resources::{
    declared, finite, finite_f64, FeedContract, MotionEvent, MotionPoint, MotionStream,
    SourceRecord, SpindleSynchronization, ToolContract,
};
use crate::machine_capabilities::evaluate_machine_support;
use crate::material_regions::revolve_section;
use crate::milling_sweep::{boolean, volume};
use crate::nc_interpreter::NCInitialState;
use crate::procurable_tools::{catalogue_rows, tool_rows};
use crate::production_threads::resolve_threads;
use crate::resource_adapters::adapt_machine;
use crate::tailstock::_revolved;
use crate::teaching_replay::rectangle;
use crate::thread_cycle::{machine_spindle_max_rpm, SpecOrStr, ToolOrRow};
use crate::thread_spec::{parse_thread_spec, ThreadSpec};
use crate::tool_availability::{purchase_cost, tier_rank};
use crate::turning_features::drill_cylinder;
use crate::turning_solid_replay::{replay, SolidReplayResult};
use crate::uploaded_turning::{_candidates, _quantity, tool_from_configuration};

pub const HOLDER_COMPRESSION_STROKE_MM: f64 = 7.5;
pub const HOLDER_STROKE_SOURCE: &str = "https://www.bilzusa.com/parts_info.php?tool=tapping_WFLC_chuck_cylindrical (WFLC 115/MS25, C=7.5, T=7.5 mm)";
pub const SPINDLE_STOP_REFERENCE_RPM: f64 = 100.0;
pub const SPINDLE_STOP_REVOLUTIONS: f64 = 1.0;
pub const SPINDLE_STOP_SOURCE: &str = "L8 conservative engineering assumption: one revolution to stop at 100 RPM; revolutions scale with RPM; 1.2 s linear deceleration; measure before production";
pub const SPINDLE_STOP_DWELL_S: f64 = 2.0;
pub const SYNTEC_DWELL_SOURCE: &str = "https://mini-turn-series.keenchief.com/_media/en/lathe_programming_manual.pdf (Syntec, section 1.5; G04 P in integer milliseconds)";
pub const PROVE_OUT_MAX_RPM: i64 = 150;
pub const WARNING: &str = "Tapping uses G32 with a tension-compression holder and spindle reversal. Prove the depth on the first part.";
pub const TAP_DEPTH_KIND: &str = "tap_drill_depth";

pub type TapHoleSelection = (
    JsonMap<String, Value>,
    Vec<JsonMap<String, Value>>,
    Option<JsonMap<String, Value>>,
);

#[derive(Clone, Copy)]
pub struct TappingAxialHolesHooks {
    pub drill_reaches: fn(&JsonMap<String, Value>, &JsonMap<String, Value>, f64) -> bool,
    pub pilot_fits_envelope: fn(&[JsonMap<String, Value>], f64, f64, f64) -> bool,
    pub spot_tools: fn(
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        &Value,
        f64,
    ) -> ScResult<Vec<JsonMap<String, Value>>>,
    pub flat_bottom_operations: fn(
        &[JsonMap<String, Value>],
        &JsonMap<String, Value>,
        &JsonMap<String, Value>,
        f64,
        &JsonMap<String, Value>,
    ) -> ScResult<Vec<JsonMap<String, Value>>>,
}

static AXIAL_HOLES_HOOKS: OnceLock<TappingAxialHolesHooks> = OnceLock::new();

pub fn register_axial_holes_hooks(hooks: TappingAxialHolesHooks) {
    let _ = AXIAL_HOLES_HOOKS.set(hooks);
}

#[derive(Debug, Clone)]
pub struct TappingError {
    pub message: String,
    pub code: String,
    pub values: JsonMap<String, Value>,
}

impl TappingError {
    // py: lathe_cam/tapping.py::TappingError.__init__ @ 3e96373d983b
    pub fn new(
        message: impl Into<String>,
        code: Option<&str>,
        values: Option<JsonMap<String, Value>>,
    ) -> Self {
        let code_str = code.unwrap_or("tool_missing_for_feature").to_string();
        let vals = values.unwrap_or_default();
        let msg = message.into();
        Self {
            message: msg,
            code: code_str,
            values: vals,
        }
    }
}

impl fmt::Display for TappingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for TappingError {}

impl From<TappingError> for ScError {
    fn from(err: TappingError) -> Self {
        ScError::ValueError(err.message)
    }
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

fn pts_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

fn has_opening(feature: &JsonMap<String, Value>, sign: i64) -> bool {
    feature
        .get("openings")
        .and_then(Value::as_array)
        .is_some_and(|arr| arr.iter().any(|v| v.as_i64() == Some(sign)))
}

fn geometry_shape(geometry: &StepGeometry) -> ScResult<&TopoDS_Shape> {
    geometry
        .shape
        .as_ref()
        .and_then(|o| o.0.downcast_ref::<TopoDS_Shape>())
        .ok_or_else(|| ScError::ValueError("StepGeometry missing TopoDS_Shape".to_string()))
}

// py: lathe_cam/tapping.py::_positive @ b4cd0a8dcd5f
pub fn _positive(value: Option<&Value>, name: &str) -> Result<f64, TappingError> {
    let Some(v) = value else {
        return Err(TappingError::new(
            format!("{name} must be finite and positive."),
            None,
            None,
        ));
    };
    if !finite(v) {
        return Err(TappingError::new(
            format!("{name} must be finite and positive."),
            None,
            None,
        ));
    }
    let num = val_f64(Some(v)).unwrap_or(f64::NAN);
    if !finite_f64(num) || num <= 0.0 {
        return Err(TappingError::new(
            format!("{name} must be finite and positive."),
            None,
            None,
        ));
    }
    Ok(num)
}

// py: lathe_cam/tapping.py::select_tap @ a5588b4cb064
pub fn select_tap(
    spec: &SpecOrStr<'_>,
    topology: &str,
    rows: &[JsonMap<String, Value>],
    material: &Value,
) -> Result<JsonMap<String, Value>, TappingError> {
    let parsed: ThreadSpec = match spec {
        SpecOrStr::Designation(s) => parse_thread_spec(s, Some("id"), None)
            .map_err(|e| TappingError::new(e.message().to_string(), None, None))?,
        SpecOrStr::Spec(sp) => (*sp).clone(),
    };
    if !matches!(parsed.tolerance_class.as_deref(), None | Some("6H")) {
        return Err(TappingError::new(
            "The tap catalogue supports the 6H class only.",
            None,
            None,
        ));
    }
    let candidates: Vec<JsonMap<String, Value>> = rows
        .iter()
        .filter(|r| {
            r.get("role").and_then(Value::as_str) == Some("tap")
                && r.get("hole_type").and_then(Value::as_str) == Some(topology)
                && crate::material_classes::materials_match(r, material)
                && val_f64(r.get("thread_diameter_mm")) == Some(parsed.major_mm)
                && val_f64(r.get("pitch_mm")) == Some(parsed.pitch_mm)
                && r.get("tolerance_class").and_then(Value::as_str) == Some("6H")
        })
        .cloned()
        .collect();
    if candidates.is_empty() {
        let mat_str = material
            .as_str()
            .map(ToString::to_string)
            .unwrap_or_else(|| material.to_string());
        return Err(TappingError::new(
            format!(
                "No {topology} {} 6H tap supports {mat_str}.",
                parsed.designation
            ),
            None,
            None,
        ));
    }
    let sorted = py_sorted_by_key(
        &candidates,
        |r| {
            (
                tier_rank(Some(r)),
                PyFloat(purchase_cost(Some(r))),
                r.get("stocked") == Some(&Value::Bool(false)),
                r.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    );
    Ok((*sorted.into_iter().next().unwrap()).clone())
}

// py: lathe_cam/tapping.py::tap_drill_mm @ 89a0bad5fbff
pub fn tap_drill_mm(
    spec: &SpecOrStr<'_>,
    topology: Option<&str>,
    material: Option<&Value>,
) -> Result<f64, TappingError> {
    let rows =
        catalogue_rows().map_err(|e| TappingError::new(e.message().to_string(), None, None))?;
    let default_mat = Value::String("mild_steel".to_string());
    let tap = select_tap(
        spec,
        topology.unwrap_or("blind"),
        &rows,
        material.unwrap_or(&default_mat),
    )?;
    val_f64(tap.get("tap_drill_mm"))
        .ok_or_else(|| TappingError::new("tap_drill_mm missing on tap row.", None, None))
}

// py: lathe_cam/tapping.py::below_thread_bar_limit @ 7016b8b65536
pub fn below_thread_bar_limit(
    thread: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    rows: &[JsonMap<String, Value>],
) -> ScResult<bool> {
    // Route only geometric minimum-bore failure, not material or reach failure. A thread of tap size that runs to a
    // shoulder without a relief groove (`tap_only`, production_threads.resolve_threads) is always tapped.
    if thread.get("side").and_then(Value::as_str) != Some("id") {
        return Ok(false);
    }
    if thread.get("tap_only").is_some_and(|v| match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Object(m) => !m.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::String(s) => !s.is_empty(),
        Value::Number(n) => n.as_f64().unwrap_or(0.0) != 0.0,
    }) {
        return Ok(true);
    }
    let designation = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("designation".to_string()))?;
    let bore = parse_thread_spec(designation, Some("id"), None)?.internal_minor_mm;
    let bars: Vec<&JsonMap<String, Value>> = rows
        .iter()
        .filter(|r| r.get("role").and_then(Value::as_str) == Some("thread_internal"))
        .collect();
    if bars.is_empty() {
        return Ok(false);
    }
    let tools = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    for r in bars {
        let aid = r
            .get("assembly_id")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("assembly_id".to_string()))?;
        let tool = tools
            .get(aid)
            .and_then(Value::as_object)
            .ok_or_else(|| ScError::KeyError(aid.to_string()))?;
        let qv = _quantity(tool, "min_bore_mm");
        let Some(val) = qv.as_ref() else {
            return Ok(false);
        };
        if !finite(val) || val_f64(Some(val)).is_none_or(|x| x <= bore) {
            return Ok(false);
        }
    }
    Ok(true)
}

// py: lathe_cam/tapping.py::_stepped_limits @ 93d7fea94584
pub fn _stepped_limits(
    bore: &JsonMap<String, Value>,
    thread: &JsonMap<String, Value>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let points = pts_zr(bore);
    let z_end =
        val_f64(thread.get("z_end")).ok_or_else(|| ScError::KeyError("z_end".to_string()))?;
    let z_start =
        val_f64(thread.get("z_start")).ok_or_else(|| ScError::KeyError("z_start".to_string()))?;
    let (lo, hi) = if z_end <= z_start {
        (z_end, z_start)
    } else {
        (z_start, z_end)
    };
    let segment = points.windows(2).find_map(|w| {
        let (a, b) = (w[0], w[1]);
        if (a.1 - b.1).abs() < 1e-7
            && a.1 > 0.0
            && a.0.min(b.0) <= lo + 1e-7
            && a.0.max(b.0) >= hi - 1e-7
        {
            Some((a, b))
        } else {
            None
        }
    });
    let Some((seg_a, seg_b)) = segment else {
        return Ok(None);
    };
    if bore.get("topology").and_then(Value::as_str) != Some("blind")
        || points.len() < 3
        || points[0].1 > 1e-7
    {
        return Ok(None);
    }
    let designation = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("designation".to_string()))?;
    let spec = parse_thread_spec(designation, Some("id"), None)?;
    let radius = (spec.major_mm - spec.pitch_mm) / 2.0;
    let (apex, _) = points[0];
    let (z1, r1) = points[1];
    if !(0.0 < r1 && r1 <= radius + 1e-7) || z1 <= apex {
        return Ok(None);
    }
    let full_end = apex + radius * (z1 - apex) / r1;
    let seg_min_z = seg_a.0.min(seg_b.0);
    if points[2..]
        .iter()
        .any(|&(z, r)| z > full_end + 1e-7 && z < seg_min_z - 1e-7 && r < radius - 1e-7)
    {
        return Ok(None);
    }
    let r = seg_a.1;
    let entrance_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let mut out = bore.clone();
    out.insert("z0_mm".to_string(), Value::from(seg_a.0.min(seg_b.0)));
    out.insert("z1_mm".to_string(), Value::from(seg_a.0.max(seg_b.0)));
    out.insert("diameter_min_mm".to_string(), Value::from(2.0 * r));
    out.insert("diameter_max_mm".to_string(), Value::from(2.0 * r));
    out.insert("entrance_z_mm".to_string(), Value::from(entrance_z));
    out.insert("drill_end_z_mm".to_string(), Value::from(full_end));
    Ok(Some(out))
}

// py: lathe_cam/tapping.py::thread_bores @ 987958d953bb
pub fn thread_bores(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    // The bore runs that hold the thread zone. Another bore of the part (a bore at the other end, PT-008117) is
    // another cavity: it does not limit the tap and the tap drill does not cut it. No such run: all bores.
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .cloned()
        .collect();
    let z_end = val_f64(thread.get("z_end")).unwrap_or(0.0);
    let z_start = val_f64(thread.get("z_start")).unwrap_or(0.0);
    let (lo, hi) = if z_end <= z_start {
        (z_end, z_start)
    } else {
        (z_start, z_end)
    };
    let held: Vec<JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| {
            let pts = pts_zr(f);
            if pts.is_empty() {
                return false;
            }
            let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            min_z < hi - 1e-7 && max_z > lo + 1e-7
        })
        .cloned()
        .collect();
    if held.is_empty() {
        bores
    } else {
        held
    }
}

// py: lathe_cam/tapping.py::hole_limits @ ac82c7c58e6b
pub fn hole_limits(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> Result<JsonMap<String, Value>, TappingError> {
    // A bore run holds the cylinder and its drill cone; tap against the cylinder.
    let bores: Vec<JsonMap<String, Value>> = thread_bores(thread, features)
        .iter()
        .map(drill_cylinder)
        .collect();
    let mut stepped: Vec<JsonMap<String, Value>> = Vec::new();
    for f in &bores {
        let dmin = val_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
        let dmax = val_f64(f.get("diameter_max_mm")).unwrap_or(0.0);
        if (dmin - dmax).abs() >= 1e-7 {
            if let Some(s) = _stepped_limits(f, thread)
                .map_err(|e| TappingError::new(e.message().to_string(), None, None))?
            {
                stepped.push(s);
            }
        }
    }
    if !stepped.is_empty() && bores.len() == 1 {
        let hole = &stepped[0];
        if !has_opening(hole, 1) {
            return Err(TappingError::new(
                "The tap needs a recognized bore with facing-end access.",
                None,
                None,
            ));
        }
        let mut out = JsonMap::new();
        out.insert("topology".to_string(), Value::String("blind".to_string()));
        out.insert(
            "entrance_z_mm".to_string(),
            hole.get("entrance_z_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "drill_end_z_mm".to_string(),
            hole.get("drill_end_z_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert("stepped".to_string(), Value::Bool(true));
        return Ok(out);
    }
    let z_end = val_f64(thread.get("z_end")).unwrap_or(0.0);
    let z_start = val_f64(thread.get("z_start")).unwrap_or(0.0);
    let matching: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| {
            let pts = pts_zr(f);
            if pts.is_empty() {
                return false;
            }
            let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let dmin = val_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
            let dmax = val_f64(f.get("diameter_max_mm")).unwrap_or(0.0);
            min_z <= z_end + 1e-7 && max_z >= z_start - 1e-7 && (dmin - dmax).abs() < 1e-7
        })
        .collect();
    if matching.is_empty() || matching.iter().any(|f| !has_opening(f, 1)) {
        return Err(TappingError::new(
            "The tap needs a recognized bore with facing-end access.",
            None,
            None,
        ));
    }
    let through = bores
        .iter()
        .all(|f| f.get("topology").and_then(Value::as_str) == Some("through"));
    let cylinders: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| {
            let dmin = val_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
            let dmax = val_f64(f.get("diameter_max_mm")).unwrap_or(0.0);
            dmin > 0.0 && (dmin - dmax).abs() < 1e-7
        })
        .collect();
    let entrance_z = bores
        .iter()
        .filter_map(|f| val_f64(f.get("z1_mm")))
        .fold(f64::NEG_INFINITY, f64::max);
    let drill_end_z = cylinders
        .iter()
        .filter_map(|f| val_f64(f.get("z0_mm")))
        .fold(f64::INFINITY, f64::min);
    let mut out = JsonMap::new();
    out.insert(
        "topology".to_string(),
        Value::String((if through { "through" } else { "blind" }).to_string()),
    );
    out.insert("entrance_z_mm".to_string(), Value::from(entrance_z));
    out.insert("drill_end_z_mm".to_string(), Value::from(drill_end_z));
    Ok(out)
}

// py: lathe_cam/tapping.py::_catalogue @ 3ed0f36f6e0f
pub fn _catalogue(tool: &ToolOrRow<'_>) -> Result<JsonMap<String, Value>, TappingError> {
    match tool {
        ToolOrRow::Row(row) => Ok((*row).clone()),
        ToolOrRow::Contract(contract) => {
            let payload = contract
                .source
                .restore()
                .map_err(|e| TappingError::new(e.message().to_string(), None, None))?;
            let mut row = payload
                .as_object()
                .and_then(|p| p.get("iso_assembly"))
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            if contract.role.as_deref() != Some("tap")
                || row.get("role").and_then(Value::as_str) != Some("tap")
            {
                return Err(TappingError::new(
                    "The G32 tapping stage needs a catalogue tap.",
                    None,
                    None,
                ));
            }
            for name in ["reach_mm", "max_depth_mm", "max_rpm", "maximum_feed"] {
                if let Some(limit) = contract.limits.get(name) {
                    if limit.state != "unknown" {
                        let lval =
                            _positive(Some(&limit.value), &format!("Configured tap {name}"))?;
                        let cur = val_f64(row.get(name)).unwrap_or(lval);
                        row.insert(name.to_string(), Value::from(cur.min(lval)));
                        if name == "maximum_feed" && limit.unit.as_deref() != Some("mm/rev") {
                            return Err(TappingError::new(
                                "The tap feed limit must use mm/rev.",
                                None,
                                None,
                            ));
                        }
                    }
                }
            }
            let allowed_strs: Vec<String> = contract
                .materials
                .value
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|v| v.as_str().map(ToString::to_string))
                .collect();
            let allowed_classes = crate::material_classes::row_material_classes(&allowed_strs);
            let filtered: Vec<Value> = row
                .get("materials")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter(|m| {
                    m.as_str().is_some_and(|s| {
                        allowed_strs.iter().any(|a| a == s)
                            || crate::material_classes::row_material_classes(&[s.to_string()])
                                .iter()
                                .any(|c| allowed_classes.contains(c))
                    })
                })
                .cloned()
                .collect();
            row.insert("materials".to_string(), Value::Array(filtered));
            Ok(row)
        }
    }
}

// py: lathe_cam/tapping.py::plan_tapping @ 8bac9f107eda
pub fn plan_tapping(
    thread: &JsonMap<String, Value>,
    hole: &JsonMap<String, Value>,
    tool: &ToolOrRow<'_>,
    holder: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
) -> Result<JsonMap<String, Value>, TappingError> {
    let req_caps = vec!["turning".to_string(), "spindle_synchronization".to_string()];
    let support = evaluate_machine_support(Some(&adapt_machine(Some(machine), None)), &req_caps);
    if support.get("ok") != Some(&Value::Bool(true)) {
        return Err(TappingError::new(
            "G32 tapping needs declared spindle synchronization.",
            Some("spindle_limit"),
            None,
        ));
    }
    let row = _catalogue(tool)?;
    let designation = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| TappingError::new("Missing thread designation.", None, None))?;
    let spec = parse_thread_spec(designation, Some("id"), None)
        .map_err(|e| TappingError::new(e.message().to_string(), None, None))?;
    let group: Option<String> = crate::material_classes::resolve_material(material)
        .ok()
        .and_then(|mc| mc.iso_group);
    let hole_topology = hole.get("topology").and_then(Value::as_str);
    if thread.get("side").and_then(Value::as_str) != Some("id")
        || !matches!(spec.tolerance_class.as_deref(), None | Some("6H"))
        || row.get("role").and_then(Value::as_str) != Some("tap")
        || val_f64(row.get("thread_diameter_mm")) != Some(spec.major_mm)
        || val_f64(row.get("pitch_mm")) != Some(spec.pitch_mm)
        || row.get("tolerance_class").and_then(Value::as_str) != Some("6H")
        || row.get("orientation").and_then(Value::as_str) != Some("right_hand")
        || row.get("hole_type").and_then(Value::as_str) != hole_topology
    {
        return Err(TappingError::new(
            "The tap size, pitch, class, hand, or hole type does not match.",
            None,
            None,
        ));
    }
    let group_str = group.as_deref();
    if !matches!(group_str, Some("P" | "M"))
        || !crate::material_classes::materials_match(&row, material)
    {
        return Err(TappingError::new(
            "The tap has no cutting data for this material.",
            None,
            None,
        ));
    }
    if holder.get("role").and_then(Value::as_str) != Some("tap_holder")
        || holder.get("assembly_id") != row.get("holder_id")
    {
        return Err(TappingError::new(
            "The tap needs its specified tension-compression holder.",
            None,
            None,
        ));
    }
    let tap_min = val_f64(holder.get("tap_min_mm")).unwrap_or(f64::INFINITY);
    let tap_max = val_f64(holder.get("tap_max_mm")).unwrap_or(f64::NEG_INFINITY);
    if !(tap_min <= spec.major_mm && spec.major_mm <= tap_max) {
        return Err(TappingError::new(
            "The tap does not fit the holder capacity.",
            None,
            None,
        ));
    }
    if let Some(socket) = machine
        .get("turret")
        .and_then(Value::as_object)
        .and_then(|t| t.get("max_boring_bar_mm"))
        .filter(|v| !v.is_null())
    {
        let shank_d = val_f64(holder.get("shank_diameter_mm")).unwrap_or(0.0);
        if _positive(Some(socket), "Turret axial socket")? < shank_d {
            return Err(TappingError::new(
                "The turret axial socket does not admit the tapping holder shank.",
                None,
                None,
            ));
        }
    }
    let stroke = HOLDER_COMPRESSION_STROKE_MM
        .min(_positive(
            holder.get("compression_stroke_mm"),
            "Holder compression stroke",
        )?)
        .min(_positive(
            holder.get("tension_stroke_mm"),
            "Holder tension stroke",
        )?);
    let vc_val = row
        .get("tapping_vc_m_min")
        .and_then(Value::as_object)
        .and_then(|m| group_str.and_then(|g| m.get(g)));
    let vc = _positive(vc_val, "Tap cutting speed")?;
    // Strictly less than half stroke, including integer RPM quantization.
    let stroke_rpm = (stroke / 2.0 / spec.pitch_mm * SPINDLE_STOP_REFERENCE_RPM
        / SPINDLE_STOP_REVOLUTIONS)
        .ceil()
        - 1.0;
    let spindle_max = machine_spindle_max_rpm(machine)
        .map_err(|e| TappingError::new(e.message().to_string(), None, None))?;
    let mut maximum = spindle_max.min(PROVE_OUT_MAX_RPM as f64).min(stroke_rpm);
    if let Some(v) = row.get("max_rpm") {
        maximum = maximum.min(_positive(Some(v), "Tap max_rpm")?);
    }
    let empty_map = JsonMap::new();
    let env_map = machine
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let sp_map = machine
        .get("spindle")
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let main_sp = machine
        .get("spindles")
        .and_then(Value::as_object)
        .and_then(|s| s.get("main"))
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    for limits in [machine, env_map, sp_map, main_sp] {
        if let Some(v) = limits.get("max_thread_rpm") {
            maximum = maximum.min(_positive(Some(v), "Machine thread RPM")?);
        }
        if let Some(v) = limits.get("max_thread_feed_mm_min") {
            maximum = maximum.min(_positive(Some(v), "Machine thread feed")? / spec.pitch_mm);
        }
    }
    if let Some(v) = row.get("maximum_feed") {
        if spec.pitch_mm > _positive(Some(v), "Tap maximum feed")? {
            return Err(TappingError::new(
                "The thread pitch exceeds the tap feed limit.",
                None,
                None,
            ));
        }
    }
    let rpm = maximum.min(1000.0 * vc / (PI * spec.major_mm)).floor() as i64;
    if rpm < 1 {
        return Err(TappingError::new(
            "The holder stroke permits less than one RPM.",
            Some("spindle_limit"),
            None,
        ));
    }
    let overrun =
        spec.pitch_mm * SPINDLE_STOP_REVOLUTIONS * (rpm as f64) / SPINDLE_STOP_REFERENCE_RPM;
    let chamfer = spec.pitch_mm * _positive(row.get("chamfer_pitches_max"), "Tap chamfer pitches")?;
    let z_start = val_f64(thread.get("z_start")).unwrap_or(f64::NAN);
    let entrance_z = val_f64(hole.get("entrance_z_mm")).unwrap_or(0.0);
    let drill_end_z = val_f64(hole.get("drill_end_z_mm")).unwrap_or(0.0);
    let thread_depth_explicit = thread
        .get("thread_depth_explicit")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let mut z_end = val_f64(thread.get("z_end")).unwrap_or(f64::NAN);
    if thread_depth_explicit {
        if let Some(req_d) = val_f64(thread.get("requested_thread_depth_mm")).filter(|&d| d > 0.0) {
            z_end = (entrance_z - req_d).min(z_end);
        }
    }
    if hole_topology == Some("blind") && z_end - chamfer - overrun < drill_end_z - 1e-7 {
        let maximum_depth = entrance_z - drill_end_z - chamfer - overrun;
        let min_viable_full_thread = (3.0 * spec.pitch_mm).max(overrun + 1e-3);
        if !thread_depth_explicit && maximum_depth >= min_viable_full_thread - 1e-7 {
            // Standard blind tapping (d2o#2353): when the customer confirms an internal thread
            // without specifying an explicit thread depth, fit the full thread depth inside the
            // modeled bore (leaving tap chamfer + spindle overrun clearance) instead of demanding
            // extra drilling on every iteration.
            z_end = drill_end_z + chamfer + overrun;
        } else {
            let needed_full_thread = if thread_depth_explicit {
                entrance_z - z_end
            } else {
                min_viable_full_thread
            };
            let required_drill_end_z = entrance_z - needed_full_thread - chamfer - overrun;
            let mut vals = JsonMap::new();
            vals.insert(
                "full_thread_needed_mm".to_string(),
                Value::from(py_round(needed_full_thread, 6)),
            );
            vals.insert(
                "full_thread_allowed_mm".to_string(),
                Value::from(py_round(maximum_depth, 6)),
            );
            vals.insert(
                "chamfer_length_mm".to_string(),
                Value::from(py_round(chamfer, 6)),
            );
            vals.insert(
                "overrun_allowance_mm".to_string(),
                Value::from(py_round(overrun, 6)),
            );
            vals.insert(
                "drill_end_z_mm".to_string(),
                Value::from(py_round(drill_end_z, 6)),
            );
            vals.insert(
                "required_drill_end_z_mm".to_string(),
                Value::from(required_drill_end_z),
            );
            return Err(TappingError::new(
                format!(
                    "The blind hole permits {} mm full-thread depth from the entrance; the request needs {} mm. The tap needs {} mm chamfer and {} mm overrun clearance.",
                    fmt_g(maximum_depth),
                    fmt_g(needed_full_thread),
                    fmt_g(chamfer),
                    fmt_g(overrun),
                ),
                Some("tapping_depth_insufficient"),
                Some(vals),
            ));
        }
    }
    let usable = z_start - z_end;
    if !finite_f64(usable) || usable <= overrun {
        return Err(TappingError::new(
            "The usable thread length must exceed the spindle overrun allowance.",
            Some("tapping_depth_insufficient"),
            None,
        ));
    }
    let full_end = z_end + overrun;
    let tip_end = full_end - chamfer;
    let depth = entrance_z - tip_end + overrun;
    for name in ["reach_mm", "max_depth_mm"] {
        let limit = _positive(row.get(name), &format!("Tap {name}"))?;
        if depth > limit {
            return Err(TappingError::new(
                format!(
                    "The tap needs {} mm insertion; {name} permits {} mm.",
                    fmt_g(depth),
                    fmt_g(limit),
                ),
                None,
                None,
            ));
        }
    }
    let mut out = JsonMap::new();
    out.insert("rpm".to_string(), Value::from(rpm));
    out.insert("max_rpm".to_string(), Value::from(maximum));
    out.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
    out.insert(
        "start_z_mm".to_string(),
        Value::from(entrance_z + 3.0 * spec.pitch_mm),
    );
    out.insert("tip_end_z_mm".to_string(), Value::from(tip_end));
    out.insert(
        "programmed_full_thread_end_z_mm".to_string(),
        Value::from(full_end),
    );
    out.insert("usable_thread_length_mm".to_string(), Value::from(usable));
    out.insert(
        "programmed_thread_length_mm".to_string(),
        Value::from(usable - overrun),
    );
    out.insert("chamfer_length_mm".to_string(), Value::from(chamfer));
    out.insert("overrun_allowance_mm".to_string(), Value::from(overrun));
    out.insert(
        "stop_revolutions".to_string(),
        Value::from(overrun / spec.pitch_mm),
    );
    out.insert(
        "stop_source".to_string(),
        Value::String(SPINDLE_STOP_SOURCE.to_string()),
    );
    out.insert(
        "holder_compression_stroke_mm".to_string(),
        Value::from(stroke),
    );
    out.insert(
        "holder_source".to_string(),
        Value::String(HOLDER_STROKE_SOURCE.to_string()),
    );
    out.insert("dwell_s".to_string(), Value::from(SPINDLE_STOP_DWELL_S));
    out.insert(
        "tap_drill_mm".to_string(),
        row.get("tap_drill_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "dwell_source".to_string(),
        Value::String(SYNTEC_DWELL_SOURCE.to_string()),
    );
    out.insert("vc_m_min".to_string(), Value::from(vc));
    out.insert(
        "cutting_data_source".to_string(),
        row.get("cutting_data_source")
            .cloned()
            .unwrap_or(Value::Null),
    );
    Ok(out)
}

// py: lathe_cam/tapping.py::select_tap_hole_tools @ c4cd5a0f5083
pub fn select_tap_hole_tools(
    threads: &[JsonMap<String, Value>],
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    original: TapHoleSelection,
) -> ScResult<TapHoleSelection> {
    // Replace bore finishing only for one complete, straight tap-drill cavity.
    // Every drill still passes its existing envelope and usable-depth checks.
    let hooks = AXIAL_HOLES_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("tapping axial_holes hooks not registered".to_string())
    })?;
    let rows = tool_rows(machine)?;
    let mut routed: Vec<&JsonMap<String, Value>> = Vec::new();
    for t in threads {
        if below_thread_bar_limit(t, config, &rows)? {
            routed.push(t);
        }
    }
    if routed.len() != 1 {
        return Ok(original);
    }
    let (old_tools, old_issues, _old_hole) = &original;
    if old_issues.iter().any(|i| {
        i.get("message")
            .and_then(Value::as_str)
            .unwrap_or("")
            .contains("smallest turret drill shank")
    }) {
        return Ok(original);
    }
    let thread = routed[0];
    let designation = thread
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .unwrap_or("");
    let (hole, tap) = match hole_limits(thread, features).and_then(|h| {
        let topo = h.get("topology").and_then(Value::as_str).unwrap_or("");
        let t = select_tap(&SpecOrStr::Designation(designation), topo, &rows, material)?;
        Ok((h, t))
    }) {
        Ok(pair) => pair,
        Err(_) => return Ok(original),
    };
    if hole
        .get("stepped")
        .and_then(Value::as_bool)
        .unwrap_or(false)
    {
        return Ok(original);
    }
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .cloned()
        .collect();
    let size = val_f64(tap.get("tap_drill_mm")).unwrap_or(0.0);
    if bores.iter().any(|f| {
        let dmin = val_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
        let dmax = val_f64(f.get("diameter_max_mm")).unwrap_or(0.0);
        dmin > 1e-7 && ((dmin - size).abs() > 1e-7 || (dmax - size).abs() > 1e-7)
    }) {
        return Ok(original);
    }
    let by_id: IndexMap<String, &JsonMap<String, Value>> = rows
        .iter()
        .filter_map(|r| {
            r.get("assembly_id")
                .and_then(Value::as_str)
                .map(|id| (id.to_string(), r))
        })
        .collect();
    let entrance_z = val_f64(hole.get("entrance_z_mm")).unwrap_or(0.0);
    let drill_end_z = val_f64(hole.get("drill_end_z_mm")).unwrap_or(0.0);
    let topology = hole.get("topology").and_then(Value::as_str).unwrap_or("");
    let z_end_thread = val_f64(thread.get("z_end")).unwrap_or(0.0);
    let tap_pitch = val_f64(tap.get("pitch_mm")).unwrap_or(0.0);
    let tap_chamfer = val_f64(tap.get("chamfer_pitches_max")).unwrap_or(0.0);
    // A drawn drill point (a cone bottom): only a drill whose point makes it (point_matches) leaves no stock in it.
    let cone = if topology == "blind" {
        _drawn_cone(&bores, size / 2.0)
    } else {
        None
    };
    let drawn = cone.as_ref().map(|c| {
        let z0 = val_f64(c.get("z0_mm")).unwrap_or(0.0);
        let z1 = val_f64(c.get("z1_mm")).unwrap_or(0.0);
        (2.0 * (size / 2.0).atan2(z1 - z0)).to_degrees()
    });
    let mut pool: Vec<JsonMap<String, Value>> = Vec::new();
    let mut ends: IndexMap<String, f64> = IndexMap::new();
    for tool in _candidates(config, machine, "drill", material)? {
        let d_val = _quantity(&tool, "drill_dia_mm");
        let a_val = _quantity(&tool, "point_angle_deg");
        let Some(d) = val_f64(d_val.as_ref()) else {
            continue;
        };
        let Some(a_v) = a_val.as_ref() else {
            continue;
        };
        if d != size || !finite(a_v) {
            continue;
        }
        let a = val_f64(Some(a_v)).unwrap_or(0.0);
        if !(0.0 < a && a < 180.0) {
            continue;
        }
        if let Some(drawn_ang) = drawn {
            if !crate::axial_holes::point_matches(size, drawn_ang, a) {
                continue;
            }
        }
        let point = (d / 2.0) / (a / 2.0).to_radians().tan();
        let mut end = match (cone.as_ref(), drawn) {
            (Some(c), Some(drawn_ang)) => crate::axial_holes::_point_end(c, size, drawn_ang, a),
            _ => drill_end_z,
        };
        if topology == "through" {
            // Attached bar stock remains behind a through hole until parting.
            // The full-diameter pilot must clear the floating tap's deepest tip.
            end = end.min(z_end_thread - tap_pitch * tap_chamfer) - 1.0;
        }
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = by_id.get(aid) else {
            continue;
        };
        if (hooks.drill_reaches)(&tool, row, entrance_z + 2.0 - end + point)
            && (hooks.pilot_fits_envelope)(&bores, d / 2.0, end, a)
        {
            ends.insert(aid.to_string(), end);
            pool.push(tool);
        }
    }
    if pool.is_empty() {
        let mut vals = JsonMap::new();
        vals.insert("drill_diameter_mm".to_string(), Value::from(size));
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(format!(
                "The tap needs a {} mm drill with complete bore clearance and usable depth.",
                fmt_g(size)
            )),
        );
        blocker.insert(
            "feature_ids".to_string(),
            Value::Array(vec![thread
                .get("feature_id")
                .cloned()
                .unwrap_or(Value::Null)]),
        );
        blocker.insert(
            "detail".to_string(),
            Value::String("tap_drill_unavailable".to_string()),
        );
        blocker.insert("tool_role".to_string(), Value::String("drill".to_string()));
        blocker.insert("values".to_string(), Value::Object(vals));
        return Ok((JsonMap::new(), vec![blocker], None));
    }
    let sorted = py_sorted_by_key(
        &pool,
        |t| {
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                t.get("procurement").is_some_and(|p| !p.is_null()),
                t.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    );
    let drill = (*sorted.into_iter().next().unwrap()).clone();
    let mut selected = JsonMap::new();
    selected.insert("drill".to_string(), Value::Object(drill.clone()));
    if topology == "blind"
        && !bores
            .iter()
            .any(|f| val_f64(f.get("diameter_min_mm")).unwrap_or(1.0) < 1e-7)
    {
        if !old_tools.contains_key("flat_bottom_finish") {
            return Ok(original);
        }
        selected.insert(
            "flat_bottom_finish".to_string(),
            old_tools["flat_bottom_finish"].clone(),
        );
    }
    let spots = (hooks.spot_tools)(config, machine, material, size / 2.0)?;
    if let Some(first_spot) = spots.into_iter().next() {
        selected.insert("center_drill".to_string(), Value::Object(first_spot));
    }
    let cylinders: Vec<JsonMap<String, Value>> = bores
        .iter()
        .map(drill_cylinder)
        .filter(|c| {
            let dmin = val_f64(c.get("diameter_min_mm")).unwrap_or(0.0);
            let dmax = val_f64(c.get("diameter_max_mm")).unwrap_or(0.0);
            (dmin - size).abs() < 1e-7 && (dmax - size).abs() < 1e-7
        })
        .collect();
    let drill_aid = drill
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let end = ends.get(drill_aid).copied().unwrap_or(drill_end_z);
    let a_val = _quantity(&drill, "point_angle_deg");
    let a = val_f64(a_val.as_ref()).unwrap_or(0.0);
    let mut hole_out = JsonMap::new();
    hole_out.insert("pilot_radius_mm".to_string(), Value::from(size / 2.0));
    hole_out.insert("entry_z_mm".to_string(), Value::from(entrance_z + 2.0));
    hole_out.insert("full_end_z_mm".to_string(), Value::from(end));
    hole_out.insert("point_angle_deg".to_string(), a_val.unwrap_or(Value::Null));
    hole_out.insert("through".to_string(), Value::Bool(topology == "through"));
    hole_out.insert(
        "depth_mm".to_string(),
        Value::from(entrance_z - drill_end_z),
    );
    hole_out.insert(
        "bore_feature_id".to_string(),
        cylinders
            .first()
            .and_then(|c| c.get("feature_id"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    hole_out.insert("tapping".to_string(), Value::Bool(true));
    if let (Some(c), Some(drawn_ang)) = (cone.as_ref(), drawn) {
        if (a - drawn_ang).abs() > 1e-5 {
            // The band between the drawn cone and the drill cone is not compared (axial_holes._select_blind_size_tool).
            let tip = end - size / 2.0 / (a / 2.0).to_radians().tan();
            let c_z0 = val_f64(c.get("z0_mm")).unwrap_or(0.0);
            let c_z1 = val_f64(c.get("z1_mm")).unwrap_or(0.0);
            hole_out.insert(
                "point_zone_zr".to_string(),
                Value::Array(vec![
                    Value::Array(vec![Value::from(py_round(c_z0, 6)), Value::from(0.0)]),
                    Value::Array(vec![
                        Value::from(py_round(c_z1, 6)),
                        Value::from(py_round(size / 2.0, 6)),
                    ]),
                    Value::Array(vec![
                        Value::from(py_round(end, 6)),
                        Value::from(py_round(size / 2.0, 6)),
                    ]),
                    Value::Array(vec![Value::from(py_round(tip, 6)), Value::from(0.0)]),
                ]),
            );
        }
    }
    Ok((selected, Vec::new(), Some(hole_out)))
}

// py: lathe_cam/tapping.py::_drawn_cone @ ea064ea435f0
pub fn _drawn_cone(
    bores: &[JsonMap<String, Value>],
    radius: f64,
) -> Option<JsonMap<String, Value>> {
    // The drawn drill point of a blind bore run that opens at +Z: {z0_mm (apex), z1_mm (full diameter)}, or None.
    // A bore run record carries its cone in `points_zr`; a separate cone record has diameter_min_mm 0.
    for f in bores {
        let points = pts_zr(f);
        let apex: Vec<(f64, f64)> = points
            .iter()
            .copied()
            .filter(|p| p.1.abs() < 1e-7)
            .collect();
        let top: Vec<(f64, f64)> = points
            .iter()
            .copied()
            .filter(|p| (p.1 - radius).abs() < 1e-6)
            .collect();
        if apex.len() != 1 || top.is_empty() {
            continue;
        }
        let z0 = apex[0].0;
        let z1 = top
            .iter()
            .map(|p| p.0)
            .min_by(|a, b| (a - z0).abs().total_cmp(&(b - z0).abs()))?;
        if z1 > z0 + 1e-7 {
            let mut out = JsonMap::new();
            out.insert("z0_mm".to_string(), Value::from(z0));
            out.insert("z1_mm".to_string(), Value::from(z1));
            return Some(out);
        }
    }
    None
}

// py: lathe_cam/tapping.py::tap_tool_geometry @ a028c9969050
pub fn tap_tool_geometry(
    row: &JsonMap<String, Value>,
    holder: &JsonMap<String, Value>,
) -> ScResult<(Vec<[f64; 2]>, Vec<[f64; 2]>)> {
    let get = |m: &JsonMap<String, Value>, k: &str| -> ScResult<f64> {
        val_f64(m.get(k)).ok_or_else(|| ScError::KeyError(k.to_string()))
    };
    let chamfer = get(row, "pitch_mm")? * get(row, "chamfer_pitches_max")?;
    let radius = get(row, "thread_diameter_mm")? / 2.0;
    let lead = get(row, "tap_drill_mm")? / 2.0;
    let thread_len = get(row, "thread_length_mm")?;
    let cutter = vec![
        [0.0, 0.0],
        [0.0, lead],
        [chamfer, radius],
        [thread_len, radius],
        [thread_len, 0.0],
    ];
    let projection = get(row, "overall_length_mm")? - 32.0;
    let holder_end = projection + get(holder, "body_length_mm")? + get(holder, "shank_length_mm")?;
    let body_r = get(holder, "body_diameter_mm")? / 2.0;
    let shank_r = get(row, "shank_diameter_mm")? / 2.0;
    let reach = get(row, "reach_mm")?;
    let neck_r = get(row, "neck_diameter_mm")? / 2.0;
    let body = vec![
        [thread_len, 0.0],
        [holder_end, 0.0],
        [holder_end, body_r],
        [projection, body_r],
        [projection, shank_r],
        [reach, shank_r],
        [reach, neck_r],
        [thread_len, neck_r],
    ];
    Ok((cutter, body))
}

// py: lathe_cam/tapping.py::tap_hole_operations @ 63f191abca40
pub fn tap_hole_operations(
    features: &[JsonMap<String, Value>],
    selection: &JsonMap<String, Value>,
    hole: &JsonMap<String, Value>,
    stock: &JsonMap<String, Value>,
    cutting: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let hooks = AXIAL_HOLES_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("tapping axial_holes hooks not registered".to_string())
    })?;
    let drill = selection
        .get("drill")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("drill".to_string()))?;
    let initial = val_f64(stock.get("z_max_mm"))
        .ok_or_else(|| ScError::KeyError("z_max_mm".to_string()))?
        + 12.0;
    let covered: Vec<Value> = features
        .iter()
        .filter(|f| f.get("side").and_then(Value::as_str) == Some("id"))
        .filter_map(|f| f.get("feature_id").cloned())
        .collect();
    let entry_z = val_f64(hole.get("entry_z_mm")).unwrap_or(0.0);
    let pilot_radius = val_f64(hole.get("pilot_radius_mm")).unwrap_or(0.0);
    let bore_fid = hole.get("bore_feature_id").cloned().unwrap_or(Value::Null);
    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    if let Some(spot) = selection.get("center_drill").and_then(Value::as_object) {
        let spot_dia = val_f64(_quantity(spot, "drill_dia_mm").as_ref()).unwrap_or(0.0);
        let mut spot_cut = cutting.clone();
        spot_cut.insert("peck_mm".to_string(), Value::from(10.0));
        let mut op = JsonMap::new();
        op.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op.insert("feature_id".to_string(), bore_fid.clone());
        op.insert(
            "strategy".to_string(),
            Value::String("pilot_drilling".to_string()),
        );
        op.insert(
            "operation_kind".to_string(),
            Value::String("center_drill".to_string()),
        );
        op.insert(
            "tool_id".to_string(),
            spot.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        op.insert("tool_code".to_string(), Value::from(106));
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(vec![Value::from(initial), Value::from(0.0)]),
        );
        op.insert("entry_z_mm".to_string(), Value::from(entry_z + 4.0));
        op.insert(
            "full_diameter_end_z_mm".to_string(),
            Value::from(entry_z - 2.0 + spot_dia / 2.0 - 2.0_f64.min(pilot_radius)),
        );
        op.insert("point_angle_deg".to_string(), Value::from(90.0));
        op.insert("cutting".to_string(), Value::Object(spot_cut));
        operations.push(op);
    }
    let drill_max_depth =
        val_f64(_quantity(drill, "max_depth_mm").as_ref()).unwrap_or(f64::INFINITY);
    let mut drill_cut = cutting.clone();
    drill_cut.insert(
        "peck_mm".to_string(),
        Value::from((2.0 * pilot_radius).min(drill_max_depth)),
    );
    let mut op = JsonMap::new();
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert("feature_id".to_string(), bore_fid);
    op.insert("covered_feature_ids".to_string(), Value::Array(covered));
    op.insert(
        "strategy".to_string(),
        Value::String("pilot_drilling".to_string()),
    );
    op.insert(
        "operation_kind".to_string(),
        Value::String("drill".to_string()),
    );
    op.insert(
        "tool_id".to_string(),
        drill.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert("tool_code".to_string(), Value::from(103));
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![Value::from(initial), Value::from(0.0)]),
    );
    op.insert("entry_z_mm".to_string(), Value::from(entry_z));
    op.insert(
        "full_diameter_end_z_mm".to_string(),
        hole.get("full_end_z_mm").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "point_angle_deg".to_string(),
        hole.get("point_angle_deg").cloned().unwrap_or(Value::Null),
    );
    op.insert("cutting".to_string(), Value::Object(drill_cut));
    if let Some(pz) = hole
        .get("point_zone_zr")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    {
        op.insert("point_zone_zr".to_string(), Value::Array(pz.clone()));
    }
    operations.push(op);
    let mut flat_ops = (hooks.flat_bottom_operations)(features, selection, hole, initial, cutting)?;
    operations.append(&mut flat_ops);
    Ok(operations)
}

// py: lathe_cam/tapping.py::planned_tapping_stream @ fb23d101cbec
pub fn planned_tapping_stream(
    plan: &JsonMap<String, Value>,
    initial: &NCInitialState,
    operation: &str,
) -> ScResult<MotionStream> {
    let tool = initial
        .tools
        .values()
        .next()
        .ok_or_else(|| ScError::ValueError("initial state has no tools".to_string()))?;
    let pitch =
        val_f64(plan.get("pitch_mm")).ok_or_else(|| ScError::KeyError("pitch_mm".to_string()))?;
    let rpm = val_f64(plan.get("rpm")).ok_or_else(|| ScError::KeyError("rpm".to_string()))?;
    let start_z = val_f64(plan.get("start_z_mm"))
        .ok_or_else(|| ScError::KeyError("start_z_mm".to_string()))?;
    let tip_end_z = val_f64(plan.get("tip_end_z_mm"))
        .ok_or_else(|| ScError::KeyError("tip_end_z_mm".to_string()))?;
    let dwell_s =
        val_f64(plan.get("dwell_s")).ok_or_else(|| ScError::KeyError("dwell_s".to_string()))?;

    let mut position = initial.position.clone();
    let mut phase = 0.0_f64;
    let mut events: Vec<MotionEvent> = Vec::new();
    let ref_pt = tool
        .reference_point
        .value
        .as_str()
        .unwrap_or("unresolved")
        .to_string();

    let mut do_move =
        |events: &mut Vec<MotionEvent>, kind: &str, z: f64, r: f64, direction: Option<i64>| {
            let mut start = position.clone();
            let mut lin = IndexMap::new();
            lin.insert("Z".to_string(), Some(z));
            lin.insert("R".to_string(), Some(r));
            let mut end = MotionPoint {
                frame_id: position.frame_id.clone(),
                linear_mm: lin,
                rotary_deg: IndexMap::new(),
                spindle_phase_deg: None,
            };
            if kind == "rapid" && start == end {
                position = end;
                return;
            }
            let mut sync = None;
            let mut params = IndexMap::new();
            if kind == "synchronized" {
                start.spindle_phase_deg = Some(phase);
                let start_z_val = start.linear_mm.get("Z").and_then(|v| *v).unwrap_or(0.0);
                phase += 360.0 * (z - start_z_val) / pitch;
                end.spindle_phase_deg = Some(phase);
                sync = Some(SpindleSynchronization {
                    spindle_id: "main".to_string(),
                    lead_mm: Some(pitch),
                    signed_lead_mm: Some(pitch),
                    start_index: None,
                    pass_index: None,
                });
                params.insert(
                    "spindle_direction".to_string(),
                    declared(direction.map(Value::from), None, None, None, None),
                );
                params.insert(
                    "spindle_stopped_before_start".to_string(),
                    declared(Some(Value::Bool(true)), None, None, None, None),
                );
            }
            let feed_mode = if sync.is_some() {
                "synchronized_lead"
            } else {
                "per_revolution"
            };
            let event_id = format!("{operation}:{}", events.len());
            events.push(MotionEvent {
                event_id,
                kind: kind.to_string(),
                operation_id: Some(operation.to_string()),
                tool_id: Some(tool.tool_id.clone()),
                setup_id: Some(initial.setup_id.clone()),
                start: Some(start),
                end: Some(end.clone()),
                feed: FeedContract {
                    mode: feed_mode.to_string(),
                    value: Some(pitch),
                    unit: Some("mm/rev".to_string()),
                },
                spindle_rpm: Some(rpm),
                synchronization: sync,
                reference_point: ref_pt.clone(),
                compensation: crate::cam_resources::DeclaredValue::default(),
                arc_center_offset_mm: IndexMap::new(),
                plane: None,
                requirement_ids: Vec::new(),
                source_path: String::new(),
                native_kind: None,
                parameters: params,
            });
            position = end;
        };

    let make_dwell = |suffix: &str| -> MotionEvent {
        let mut params = IndexMap::new();
        params.insert(
            "seconds".to_string(),
            declared(Some(Value::from(dwell_s)), None, None, None, None),
        );
        MotionEvent {
            event_id: format!("{operation}{suffix}"),
            kind: "dwell".to_string(),
            operation_id: Some(operation.to_string()),
            tool_id: Some(tool.tool_id.clone()),
            setup_id: Some(initial.setup_id.clone()),
            start: None,
            end: None,
            feed: FeedContract::default(),
            spindle_rpm: None,
            synchronization: None,
            reference_point: "unresolved".to_string(),
            compensation: crate::cam_resources::DeclaredValue::default(),
            arc_center_offset_mm: IndexMap::new(),
            plane: None,
            requirement_ids: Vec::new(),
            source_path: String::new(),
            native_kind: None,
            parameters: params,
        }
    };

    do_move(&mut events, "rapid", start_z, 0.0, None);
    do_move(&mut events, "synchronized", tip_end_z, 0.0, Some(-1));
    events.push(make_dwell(":stop-dwell"));
    do_move(&mut events, "synchronized", start_z, 0.0, Some(1));
    events.push(make_dwell(":return-dwell"));
    let home_pt = initial
        .machine_home_position
        .as_ref()
        .ok_or_else(|| ScError::ValueError("machine_home_position missing".to_string()))?;
    let home_z = home_pt.linear_mm.get("Z").and_then(|v| *v).unwrap_or(0.0);
    let home_r = home_pt.linear_mm.get("R").and_then(|v| *v).unwrap_or(0.0);
    do_move(&mut events, "rapid", start_z, home_r, None);
    do_move(&mut events, "rapid", home_z, home_r, None);

    let mut stream = MotionStream {
        stream_id: operation.to_string(),
        events,
        source: SourceRecord::capture(&Value::Object(plan.clone()), "tapping.plan_tapping"),
        native_convention: initial.dialect.clone(),
        initial_position: Some(initial.position.clone()),
        offset_applications: 0,
        limitations: Vec::new(),
        content_sha256: String::new(),
    };
    stream.seal()?;
    Ok(stream)
}

// py: lathe_cam/tapping.py::tapping_motion @ c674e672b087
pub fn tapping_motion(
    stream: &MotionStream,
    tools: &IndexMap<String, ToolContract>,
) -> ScResult<(usize, JsonMap<String, Value>, f64, f64)> {
    // Check the synchronization, pitch, phase, spindle stop and reversal of a tapping stream.
    let cuts: Vec<(usize, &MotionEvent)> = stream
        .events
        .iter()
        .enumerate()
        .filter(|(_, e)| e.synchronization.is_some())
        .collect();
    if cuts.len() != 2 || cuts[0].1.tool_id != cuts[1].1.tool_id {
        return Err(ScError::ValueError(
            "Tapping replay needs exactly two synchronized moves for one tap.".to_string(),
        ));
    }
    let tid = cuts[0]
        .1
        .tool_id
        .as_deref()
        .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
    let tool = tools
        .get(tid)
        .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
    let row = _catalogue(&ToolOrRow::Contract(tool)).map_err(ScError::from)?;
    let pitch =
        val_f64(row.get("pitch_mm")).ok_or_else(|| ScError::KeyError("pitch_mm".to_string()))?;
    let (ia, a) = cuts[0];
    let (ib, b) = cuts[1];
    for (e, direction) in [(a, -1_i64), (b, 1_i64)] {
        let sync = e.synchronization.as_ref().unwrap();
        let dir_ok = e
            .parameters
            .get("spindle_direction")
            .and_then(|d| d.value.as_i64())
            == Some(direction);
        let stopped_ok = e
            .parameters
            .get("spindle_stopped_before_start")
            .is_some_and(|d| d.value == Value::Bool(true));
        let (Some(start), Some(end)) = (e.start.as_ref(), e.end.as_ref()) else {
            return Err(ScError::ValueError(
                "Tapping replay pitch, phase, axis, stop, or spindle reversal is invalid."
                    .to_string(),
            ));
        };
        let sr = start
            .linear_mm
            .get("R")
            .and_then(|v| *v)
            .unwrap_or(f64::NAN);
        let er = end.linear_mm.get("R").and_then(|v| *v).unwrap_or(f64::NAN);
        let sz = start
            .linear_mm
            .get("Z")
            .and_then(|v| *v)
            .unwrap_or(f64::NAN);
        let ez = end.linear_mm.get("Z").and_then(|v| *v).unwrap_or(f64::NAN);
        let (Some(sp), Some(ep)) = (start.spindle_phase_deg, end.spindle_phase_deg) else {
            return Err(ScError::ValueError(
                "Tapping replay pitch, phase, axis, stop, or spindle reversal is invalid."
                    .to_string(),
            ));
        };
        if e.kind != "synchronized"
            || e.feed.mode != "synchronized_lead"
            || e.feed.unit.as_deref() != Some("mm/rev")
            || e.feed.value != Some(pitch)
            || sync.lead_mm != Some(pitch)
            || sync.signed_lead_mm != Some(pitch)
            || !dir_ok
            || !stopped_ok
            || sr != 0.0
            || er != 0.0
            || ((ep - sp) - 360.0 * (ez - sz) / pitch).abs() > 1e-6
        {
            return Err(ScError::ValueError(
                "Tapping replay pitch, phase, axis, stop, or spindle reversal is invalid."
                    .to_string(),
            ));
        }
    }
    let a_start = a.start.as_ref().unwrap();
    let a_end = a.end.as_ref().unwrap();
    let b_start = b.start.as_ref().unwrap();
    let b_end = b.end.as_ref().unwrap();
    let a_end_z = a_end.linear_mm.get("Z").and_then(|v| *v).unwrap_or(0.0);
    let a_start_z = a_start.linear_mm.get("Z").and_then(|v| *v).unwrap_or(0.0);
    if a_end.linear_mm != b_start.linear_mm
        || a_start.linear_mm != b_end.linear_mm
        || a_end.spindle_phase_deg != b_start.spindle_phase_deg
        || a_end_z >= a_start_z
        || a.spindle_rpm != b.spindle_rpm
    {
        return Err(ScError::ValueError(
            "Tapping reversal does not retrace the same thread.".to_string(),
        ));
    }
    let a_rpm = a.spindle_rpm.unwrap_or(0.0);
    let overrun = pitch * SPINDLE_STOP_REVOLUTIONS * a_rpm / SPINDLE_STOP_REFERENCE_RPM;
    if a_rpm > (PROVE_OUT_MAX_RPM as f64) || overrun >= HOLDER_COMPRESSION_STROKE_MM / 2.0 {
        return Err(ScError::ValueError(
            "Tapping replay exceeds the spindle stop allowance.".to_string(),
        ));
    }
    let dwell_sum: f64 = stream.events[ia + 1..ib]
        .iter()
        .filter(|e| e.kind == "dwell")
        .filter_map(|e| {
            e.parameters
                .get("seconds")
                .and_then(|d| val_f64(Some(&d.value)))
        })
        .sum();
    if dwell_sum < SPINDLE_STOP_DWELL_S {
        return Err(ScError::ValueError(
            "Tapping reversal needs the spindle stop dwell.".to_string(),
        ));
    }
    Ok((ia, row, overrun, a_end_z - overrun))
}

// py: lathe_cam/tapping.py::replay_tapping @ c714c02d77c1
#[allow(clippy::too_many_arguments)]
pub fn replay_tapping(
    stream: &MotionStream,
    stock: &TopoDS_Shape,
    tools: &IndexMap<String, ToolContract>,
    protected: Option<&TopoDS_Shape>,
    fixtures: &[&TopoDS_Shape],
    origin: Option<(f64, f64, f64)>,
    axis: Option<(f64, f64, f64)>,
    radial: Option<(f64, f64, f64)>,
) -> ScResult<SolidReplayResult> {
    let orig = origin.unwrap_or((0.0, 0.0, 0.0));
    let ax = axis.unwrap_or((0.0, 0.0, 1.0));
    let rad = radial.unwrap_or((1.0, 0.0, 0.0));
    let (ia, row, overrun, depth) = tapping_motion(stream, tools)?;
    let pitch =
        val_f64(row.get("pitch_mm")).ok_or_else(|| ScError::KeyError("pitch_mm".to_string()))?;
    let tap_drill = val_f64(row.get("tap_drill_mm"))
        .ok_or_else(|| ScError::KeyError("tap_drill_mm".to_string()))?;
    let a_start_z = stream.events[ia]
        .start
        .as_ref()
        .and_then(|p| p.linear_mm.get("Z").and_then(|v| *v))
        .unwrap_or(0.0);
    let core = revolve_section(
        &rectangle(depth, a_start_z, 0.0, tap_drill / 2.0 - 1e-6)?,
        orig,
        ax,
        rad,
    )?;
    let (nominal, error) = volume(&boolean("common", &core, stock)?)?;
    if nominal + error > 1e-6 {
        return Err(ScError::ValueError(format!(
            "Tapping needs complete tap drill clearance to Z{}, including chamfer and overrun.",
            fmt_g(depth)
        )));
    }
    let init_pos = stream
        .initial_position
        .as_ref()
        .ok_or_else(|| ScError::ValueError("stream missing initial_position".to_string()))?;
    let mut position = init_pos.clone();
    position.spindle_phase_deg = None;
    let mut events: Vec<MotionEvent> = Vec::new();
    for (idx, e) in stream.events.iter().enumerate() {
        let (Some(_st), Some(en)) = (e.start.as_ref(), e.end.as_ref()) else {
            continue;
        };
        let mut end = en.clone();
        end.spindle_phase_deg = None;
        if idx == ia {
            // The axis remains at the programmed depth. Bound the floating tap's
            // additional travel while the spindle stops, including its holder.
            if let Some(Some(z)) = end.linear_mm.get("Z").copied() {
                end.linear_mm.insert("Z".to_string(), Some(z - overrun));
            }
        }
        let mut ev = e.clone();
        ev.kind = if e.synchronization.is_some() {
            "linear".to_string()
        } else {
            e.kind.clone()
        };
        ev.start = Some(position.clone());
        ev.end = Some(end.clone());
        ev.synchronization = None;
        ev.feed = FeedContract {
            mode: "per_revolution".to_string(),
            value: Some(pitch),
            unit: Some("mm/rev".to_string()),
        };
        events.push(ev);
        position = end;
    }
    let mut approx_init = init_pos.clone();
    approx_init.spindle_phase_deg = None;
    let mut approximation = stream.clone();
    approximation.events = events;
    approximation.initial_position = Some(approx_init);
    approximation.content_sha256 = String::new();
    approximation.seal()?;

    let mut result = replay(
        &approximation,
        stock,
        tools,
        protected,
        fixtures,
        orig,
        ax,
        rad,
    );
    result.report.insert(
        "thread_geometry".to_string(),
        Value::String("revolved_profile_approximation".to_string()),
    );
    result
        .report
        .insert("thread_form_checked".to_string(), Value::Bool(false));
    result.report.insert(
        "tapping_overrun_allowance_mm".to_string(),
        Value::from(overrun),
    );
    Ok(result)
}

// py: lathe_cam/tapping.py::deeper_tap_drills @ cef0df0c1525
pub fn deeper_tap_drills(
    request: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    geometry: &StepGeometry,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    cutting_material: Option<&Value>,
) -> ScResult<(Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>)> {
    let items: Vec<Value> = request
        .get("threads")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    let (threads, _issues) = resolve_threads(&items, features);
    let all_rows = tool_rows(machine)?;
    let rows_map: IndexMap<String, &JsonMap<String, Value>> = all_rows
        .iter()
        .filter_map(|r| {
            r.get("assembly_id")
                .and_then(Value::as_str)
                .map(|id| (id.to_string(), r))
        })
        .collect();
    let tools_map = config
        .get("tools")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("tools".to_string()))?;
    let mut changes: Vec<JsonMap<String, Value>> = Vec::new();
    let mut limits: Vec<JsonMap<String, Value>> = Vec::new();
    for thread in &threads {
        if thread.get("side").and_then(Value::as_str) != Some("id") {
            continue;
        }
        let designation = thread
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .and_then(Value::as_str)
            .unwrap_or("");
        let spec = parse_thread_spec(designation, Some("id"), None)?;
        if spec.form != "metric" || !below_thread_bar_limit(thread, config, &all_rows)? {
            continue;
        }
        let hole = match hole_limits(thread, features) {
            Ok(h) => h,
            Err(_) => continue,
        };
        if hole.get("topology").and_then(Value::as_str) != Some("blind") {
            continue;
        }
        let row = match select_tap(&SpecOrStr::Spec(&spec), "blind", &all_rows, material) {
            Ok(r) => r,
            Err(_) => continue,
        };
        let aid = row.get("assembly_id").and_then(Value::as_str).unwrap_or("");
        let Some(tool_cfg) = tools_map.get(aid).and_then(Value::as_object) else {
            continue;
        };
        let contract = tool_from_configuration(tool_cfg, &row, material, false)?;
        let holder_id = row.get("holder_id").and_then(Value::as_str).unwrap_or("");
        let Some(holder_row) = rows_map.get(holder_id) else {
            continue;
        };
        let values = match plan_tapping(
            thread,
            &hole,
            &ToolOrRow::Contract(&contract),
            holder_row,
            machine,
            cutting_material.unwrap_or(material),
        ) {
            Ok(_) => continue,
            Err(exc) => {
                if exc.code != "tapping_depth_insufficient"
                    || !exc.values.contains_key("required_drill_end_z_mm")
                {
                    continue;
                }
                exc.values
            }
        };
        let mut bore = _tapped_bore(thread, features);
        if let Some(ref mut b) = bore {
            let tap_drill_d = val_f64(row.get("tap_drill_mm")).unwrap_or(0.0);
            if b.get("flat_bottom") == Some(&Value::Bool(true)) {
                let ang = _drill_point_angle(config, machine, material, tap_drill_d)?;
                b.insert("point_angle_deg".to_string(), Value::from(ang));
            } else {
                let angs = _drill_point_angles(config, machine, material, tap_drill_d)?;
                b.insert(
                    "drill_point_angles".to_string(),
                    Value::Array(angs.into_iter().map(Value::from).collect()),
                );
            }
        }
        let change = match bore {
            None => None,
            Some(ref b) => _deeper_drill(geometry, b, thread, &spec, &row, &hole, &values)?,
        };
        if let Some(ch) = change {
            changes.push(ch);
        } else {
            let mut lim = JsonMap::new();
            lim.insert(
                "feature_id".to_string(),
                thread.get("feature_id").cloned().unwrap_or(Value::Null),
            );
            lim.insert("values".to_string(), Value::Object(values));
            limits.push(lim);
        }
    }
    Ok((changes, limits))
}

// py: lathe_cam/tapping.py::_tapped_bore @ 5f7a113d9dbf
pub fn _tapped_bore(
    thread: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    // The blind bore with a drill cone at the axis that holds the thread, or a straight blind bore with a flat
    // bottom (a radial wall from the bore to the axis at its low end, PT-008117): `flat_bottom` True.
    let z_end = val_f64(thread.get("z_end"))?;
    let z_start = val_f64(thread.get("z_start"))?;
    let (lo, hi) = if z_end <= z_start {
        (z_end, z_start)
    } else {
        (z_start, z_end)
    };
    for f in features {
        let points = pts_zr(f);
        if f.get("kind").and_then(Value::as_str) != Some("bore")
            || f.get("topology").and_then(Value::as_str) != Some("blind")
            || points.len() < 2
        {
            continue;
        }
        let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        if min_z > lo + 1e-7 || max_z < hi - 1e-7 {
            continue;
        }
        let pts_val = Value::Array(
            points
                .iter()
                .map(|&(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        );
        if points.len() >= 3 && points[0].1 < 1e-7 && points[1].1 > 0.0 && points[1].0 > points[0].0
        {
            let mut out = f.clone();
            out.insert("points_zr".to_string(), pts_val);
            return Some(out);
        }
        let (bottom, radius) = points[0];
        let wall = features.iter().find(|w| {
            w.get("side").and_then(Value::as_str) == Some("radial_wall")
                && _flat_bottom(w, bottom, radius)
        });
        if radius > 0.0
            && points.iter().all(|p| (p.1 - radius).abs() < 1e-7)
            && points[points.len() - 1].0 > bottom
        {
            if let Some(w) = wall {
                let mut out = f.clone();
                out.insert("points_zr".to_string(), pts_val);
                out.insert("flat_bottom".to_string(), Value::Bool(true));
                out.insert(
                    "floor_feature_id".to_string(),
                    w.get("feature_id").cloned().unwrap_or(Value::Null),
                );
                return Some(out);
            }
        }
    }
    None
}

// py: lathe_cam/tapping.py::_flat_bottom @ 791e54cbe339
pub fn _flat_bottom(wall: &JsonMap<String, Value>, z: f64, radius: f64) -> bool {
    // True when `wall` is the plane at `z` from the axis to `radius`.
    let points = pts_zr(wall);
    points.len() >= 2
        && points.iter().all(|p| (p.0 - z).abs() < 1e-7)
        && points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) < 1e-7
        && (points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - radius).abs() < 1e-7
}

// py: lathe_cam/tapping.py::_drill_point_angles @ 645422acc55a
pub fn _drill_point_angles(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    diameter: f64,
) -> ScResult<Vec<f64>> {
    // The point angles of the tap drills in the order that the hole tools take them (tier, price;
    // select_tap_hole_tools).
    let mut pool: Vec<JsonMap<String, Value>> = _candidates(config, machine, "drill", material)?
        .into_iter()
        .filter(|t| {
            let d = val_f64(_quantity(t, "drill_dia_mm").as_ref());
            let a_val = _quantity(t, "point_angle_deg");
            let a_ok = a_val.as_ref().is_some_and(|v| {
                finite(v) && val_f64(Some(v)).is_some_and(|a| 0.0 < a && a < 180.0)
            });
            d == Some(diameter) && a_ok
        })
        .collect();
    pool = py_sorted_by_key(
        pool,
        |t| {
            let has_proc = t.get("procurement").is_some_and(|v| match v {
                Value::Null => false,
                Value::Bool(b) => *b,
                Value::Object(m) => !m.is_empty(),
                Value::Array(a) => !a.is_empty(),
                Value::String(s) => !s.is_empty(),
                Value::Number(n) => n.as_f64().unwrap_or(0.0) != 0.0,
            });
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                has_proc,
                t.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    );
    let mut out: Vec<f64> = Vec::new();
    for t in &pool {
        if let Some(a) = val_f64(_quantity(t, "point_angle_deg").as_ref()) {
            if !out.contains(&a) {
                out.push(a);
            }
        }
    }
    Ok(out)
}

// py: lathe_cam/tapping.py::_drill_point_angle @ e2587cc9d4c8
pub fn _drill_point_angle(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    diameter: f64,
) -> ScResult<f64> {
    // The point angle of the tap drill that the hole tools take first, else 118 degrees (DIN 338). A flat drawn
    // bottom gets the point of this drill (PT-008117).
    Ok(_drill_point_angles(config, machine, material, diameter)?
        .into_iter()
        .next()
        .unwrap_or(118.0))
}

// py: lathe_cam/tapping.py::tap_drill_apex @ a4366c91e43b
pub fn tap_drill_apex(end: f64, radius: f64, point_angle: f64) -> f64 {
    // The apex Z of a drill point that reaches its full radius at `end`.
    end - radius / (point_angle / 2.0).to_radians().tan()
}

// py: lathe_cam/tapping.py::hole_walls @ ed060636bd7d
pub fn hole_walls(
    geometry: &StepGeometry,
    cavity: &TopoDS_Shape,
    drawn: &TopoDS_Shape,
    made: &TopoDS_Shape,
) -> ScResult<(f64, f64)> {
    // (drawn wall, made wall): the least distance from the drawn hole end and from the made hole end to every
    // surface of the part but the turned faces of the hole (`cavity`): the outside, other holes, other bores.
    // A SectionTarget forwards `shape` and `face_features` to its 3D geometry (SectionTarget.__getattr__).
    let geometry_3d;
    let geometry: &StepGeometry =
        match geometry.cache_get::<crate::section_target::SectionTarget>("section_target") {
            Some(target) => {
                geometry_3d = target.geometry()?;
                &geometry_3d
            }
            None => geometry,
        };
    let mut shapes = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(geometry_shape(geometry)?, TopAbs_FACE, &mut shapes)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    let distance = |a: &TopoDS_Shape, b: &TopoDS_Shape| -> f64 {
        match BRepExtrema_DistShapeShape::new(a, b) {
            Ok(dist) if dist.IsDone() => dist.Value().unwrap_or(0.0),
            _ => 0.0,
        }
    };

    let turned = |face: &FaceFeature| -> bool {
        if face.surface_type == "plane" {
            return face.normal.is_some_and(|n| n.2.abs() > 1.0 - 1e-7);
        }
        matches!(
            face.surface_type.as_str(),
            "cylinder" | "cone" | "torus" | "sphere"
        ) && face
            .axis_origin
            .is_some_and(|o| sc_py::py_hypot(o.0, o.1) < 1e-6)
            && (face.surface_type == "sphere"
                || face.axis_direction.is_some_and(|d| d.2.abs() > 1.0 - 1e-7))
    };

    let mut others: Vec<TopoDS_Shape> = Vec::new();
    for f in &geometry.face_features {
        let face_shape = shapes
            .FindKey((f.index + 1) as i32)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !(turned(f) && distance(&face_shape, cavity) < 1e-6) {
            others.push(face_shape);
        }
    }

    let wall = |shape: &TopoDS_Shape| -> f64 {
        others
            .iter()
            .map(|face| distance(shape, face))
            .fold(f64::INFINITY, f64::min)
    };
    Ok((wall(drawn), wall(made)))
}

// py: lathe_cam/tapping.py::_deeper_drill @ 122565dbf844
pub fn _deeper_drill(
    geometry: &StepGeometry,
    bore: &JsonMap<String, Value>,
    thread: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    row: &JsonMap<String, Value>,
    hole: &JsonMap<String, Value>,
    values: &JsonMap<String, Value>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let points = pts_zr(bore);
    if points.len() < 2 {
        return Ok(None);
    }
    let tap_drill = val_f64(row.get("tap_drill_mm"))
        .ok_or_else(|| ScError::KeyError("tap_drill_mm".to_string()))?;
    let radius = tap_drill / 2.0;
    let mut top = val_f64(hole.get("drill_end_z_mm"))
        .ok_or_else(|| ScError::KeyError("drill_end_z_mm".to_string()))?;
    let req_end = val_f64(values.get("required_drill_end_z_mm"))
        .ok_or_else(|| ScError::KeyError("required_drill_end_z_mm".to_string()))?;
    let end = (req_end * 1000.0).floor() / 1000.0;
    let flat = bore.get("flat_bottom") == Some(&Value::Bool(true));
    let (apex, point_angle) = if flat {
        // A flat drawn bottom (PT-008117): the drill goes through it with its own point. The drawn hole has no apex.
        top = points[0].0;
        let pa = py_round(val_f64(bore.get("point_angle_deg")).unwrap_or(118.0), 2);
        (points[0].0, pa)
    } else {
        let (ap, _) = points[0];
        let (z1, r1) = points[1];
        // The drill cuts its own point: the drawn point angle to 0.01 degree (118), as the cut of the part change.
        // A drill whose point makes the drawn point (axial_holes.point_matches) gives its own angle: a 5 mm hole
        // drawn with a 1.5 mm cone (118.07 degrees) gets the 118 degree point of the drill (PT-008592).
        let drawn = 2.0 * (r1 / (z1 - ap)).atan().to_degrees();
        let pa = bore
            .get("drill_point_angles")
            .and_then(Value::as_array)
            .and_then(|arr| {
                arr.iter()
                    .filter_map(|v| val_f64(Some(v)))
                    .find(|&a| crate::axial_holes::point_matches(2.0 * r1, drawn, a))
            })
            .unwrap_or_else(|| py_round(drawn, 2));
        (ap, pa)
    };
    let made_apex = tap_drill_apex(end, radius, point_angle);
    if end >= top - 1e-9 {
        return Ok(None);
    }
    let z_end = val_f64(thread.get("z_end")).unwrap_or(0.0);
    let z_start = val_f64(thread.get("z_start")).unwrap_or(0.0);
    let (lo, hi) = if z_end <= z_start {
        (z_end, z_start)
    } else {
        (z_start, z_end)
    };
    let bore_radius = points.windows(2).find_map(|w| {
        let (a, b) = (w[0], w[1]);
        if (a.1 - b.1).abs() < 1e-7
            && a.1 > 0.0
            && a.0.min(b.0) <= lo + 1e-7
            && a.0.max(b.0) >= hi - 1e-7
        {
            Some(a.1)
        } else {
            None
        }
    });
    let Some(bore_r) = bore_radius else {
        return Ok(None);
    };
    if bore_r > radius + 1e-7 {
        return Ok(None);
    }
    let extension = _revolved(&[(made_apex, 0.0), (end, radius), (top, radius), (top, 0.0)])?;
    // The drawn bottom: its drill cone, or a thin disc on the flat bottom (the wall below the bottom plane).
    let drawn = if flat {
        _revolved(&[
            (top, 0.0),
            (top, bore_r),
            (top + 1e-3, bore_r),
            (top + 1e-3, 0.0),
        ])?
    } else {
        _revolved(&[
            (apex, 0.0),
            (top, points[1].1 * (top - apex) / (points[1].0 - apex)),
            (top, 0.0),
        ])?
    };
    let mut cavity_pts = points.clone();
    cavity_pts.push((points[points.len() - 1].0, 0.0));
    let cavity = _revolved(&cavity_pts)?;
    let (drawn_wall, made_wall) = hole_walls(geometry, &cavity, &drawn, &extension)?;
    if made_wall <= 1e-6 || made_wall < drawn_wall - 1e-6 {
        return Ok(None);
    }
    let entrance = val_f64(hole.get("entrance_z_mm")).unwrap_or(0.0);
    let mut out = JsonMap::new();
    out.insert(
        "kind".to_string(),
        Value::String(TAP_DEPTH_KIND.to_string()),
    );
    out.insert(
        "feature_id".to_string(),
        bore.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "thread_feature_id".to_string(),
        thread.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "designation".to_string(),
        Value::String(spec.designation.clone()),
    );
    out.insert("side".to_string(), Value::String("id".to_string()));
    out.insert(
        "tap".to_string(),
        row.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    out.insert("drill_diameter_mm".to_string(), Value::from(tap_drill));
    out.insert("point_angle_deg".to_string(), Value::from(point_angle));
    out.insert(
        "modelled_full_diameter_depth_mm".to_string(),
        Value::from(py_round(entrance - top, 6)),
    );
    out.insert(
        "made_full_diameter_depth_mm".to_string(),
        Value::from(py_round(entrance - end, 6)),
    );
    out.insert(
        "modelled_apex_depth_mm".to_string(),
        Value::from(py_round(entrance - apex, 6)),
    );
    out.insert(
        "made_apex_depth_mm".to_string(),
        Value::from(py_round(entrance - made_apex, 6)),
    );
    out.insert(
        "modelled_bottom".to_string(),
        Value::String(if flat { "flat" } else { "drill_point" }.to_string()),
    );
    if flat {
        out.insert(
            "floor_feature_id".to_string(),
            bore.get("floor_feature_id").cloned().unwrap_or(Value::Null),
        );
    }
    out.insert(
        "extra_depth_mm".to_string(),
        Value::from(py_round(top - end, 6)),
    );
    out.insert(
        "modelled_wall_mm".to_string(),
        Value::from(py_round(drawn_wall, 6)),
    );
    out.insert(
        "made_wall_mm".to_string(),
        Value::from(py_round(made_wall, 6)),
    );
    out.insert(
        "full_thread_mm".to_string(),
        values
            .get("full_thread_needed_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "chamfer_length_mm".to_string(),
        values
            .get("chamfer_length_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "overrun_allowance_mm".to_string(),
        values
            .get("overrun_allowance_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("z_from_mm".to_string(), Value::from(py_round(made_apex, 6)));
    out.insert("z_to_mm".to_string(), Value::from(py_round(top, 6)));
    out.insert("drill_end_z_mm".to_string(), Value::from(py_round(end, 6)));
    out.insert(
        "bore_diameter_mm".to_string(),
        Value::from(py_round(2.0 * bore_r, 6)),
    );
    out.insert("apex_z_mm".to_string(), Value::from(py_round(made_apex, 6)));
    out.insert(
        "modelled_drill_end_z_mm".to_string(),
        Value::from(py_round(top, 6)),
    );
    out.insert(
        "modelled_apex_z_mm".to_string(),
        Value::from(py_round(apex, 6)),
    );
    out.insert("face_ids".to_string(), Value::Array(Vec::new()));
    out.insert("edge_ids".to_string(), Value::Array(Vec::new()));
    Ok(Some(out))
}
