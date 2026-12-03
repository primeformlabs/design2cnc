//! Simple production G76 planning; no modelled-helix engine dependencies.
//!
//! Plans carry the quantized controller words as well as independently calculated
//! passes. A post must re-plan for its actual machine, rather than trust a cached RPM.

use std::collections::{BTreeSet, HashSet};
use std::f64::consts::PI;

use sc_py::{py_format, py_round, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::{finite, finite_f64, ToolContract};
use crate::cutting_data::{lookup_cutting_data, material_key as cutting_material_key};
use crate::iso_tooling::decode_insert;
use crate::machine::load_machine;
use crate::machine_capabilities::evaluate_machine_support;
use crate::post_syntec::post_error;
use crate::resource_adapters::adapt_machine;
use crate::thread_spec::{
    normalize_side, parse_thread_spec, thread_depth_mm, trapezoidal_crest_clearance_mm, worm_spec,
    ThreadSpec,
};
use crate::tooling::known;

// The development configuration fills unknown installation values (uploaded_turning._PROVISIONAL).
// They are not tool data: they never limit the axial travel of an external thread tool. Only a
// value in the tool row (the catalogue, the machine table or D2O) does.
pub const AXIAL_LIMITS: [&str; 2] = ["reach_mm", "max_depth_mm"];

// A full-profile trapezoidal insert cuts the root with its flat tip. A tip that differs from the
// ISO 2904 root width moves both flanks: the insert must be made for the pitch.
pub const TIP_WIDTH_TOLERANCE_MM: f64 = 0.02;
// The smallest radial cut of a trapezoidal pass: the flat tip cuts over its whole width.
pub const TRAPEZOIDAL_MIN_CUT_MM: f64 = 0.1;
// The G76 infeed angle (aa) of a 40-degree worm form tool (step-classifier#217).
pub const WORM_INFEED_ANGLE_DEG: i64 = 30;
// The servo lag factor -1 - ln(a) for a = 1 percent lead error at the start of the cut.
pub const LAG_FACTOR: f64 = 3.605_170_185_988_091;
// rpm x lead (mm) for 1 mm of incomplete lead: 1800 / 3.605 (servo lag, 1 percent lead error).
pub const RUN_IN_LAG_RPM_MM: f64 = 1800.0 / 3.605;
// The lowest G76 spindle speed of the planner.
pub const MIN_THREAD_RPM: i64 = 50;

#[derive(Clone, Copy)]
pub enum ToolOrRow<'a> {
    Contract(&'a ToolContract),
    Row(&'a JsonMap<String, Value>),
}

#[derive(Clone, Copy)]
pub enum SpecOrStr<'a> {
    Spec(&'a ThreadSpec),
    Designation(&'a str),
}

#[derive(Debug, Clone)]
pub struct G76Options {
    pub chamfer: i64,
    pub min_cut_mm: Option<f64>,
    pub finish_allowance_mm: f64,
    pub finishing_passes: i64,
    pub hand: String,
    pub run_in_mm: Option<f64>,
}

impl Default for G76Options {
    fn default() -> Self {
        Self {
            chamfer: 10,
            min_cut_mm: None,
            finish_allowance_mm: 0.0,
            finishing_passes: 1,
            hand: "right".to_string(),
            run_in_mm: None,
        }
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

// py: lathe_cam/thread_cycle.py::_error @ 2d5757263010
pub fn _error(message: &str) -> ScError {
    // Lazy import avoids a post/planner import cycle; public failures are PostError.
    post_error(message)
}

// py: lathe_cam/thread_cycle.py::_positive @ ee236b719804
pub fn _positive(value: Option<&Value>, name: &str) -> ScResult<f64> {
    let Some(v) = value else {
        return Err(_error(&format!("{name} must be finite and positive")));
    };
    if !finite(v) {
        return Err(_error(&format!("{name} must be finite and positive")));
    }
    let Some(num) = val_f64(Some(v)) else {
        return Err(_error(&format!("{name} must be finite and positive")));
    };
    if num <= 0.0 {
        return Err(_error(&format!("{name} must be finite and positive")));
    }
    Ok(num)
}

// py: lathe_cam/thread_cycle.py::_tool_row @ c99c68c23443
pub fn _tool_row(tool: ToolOrRow<'_>) -> ScResult<JsonMap<String, Value>> {
    match tool {
        ToolOrRow::Row(dict) => {
            let mut out = dict
                .get("inventory")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            for (k, v) in dict {
                out.insert(k.clone(), v.clone());
            }
            Ok(out)
        }
        ToolOrRow::Contract(contract) => {
            let restored = contract.source.restore()?;
            let raw = restored
                .as_object()
                .ok_or_else(|| _error("thread tool source must be an object"))?;
            let mut row = raw
                .get("inventory")
                .and_then(Value::as_object)
                .cloned()
                .unwrap_or_default();
            for (k, v) in raw {
                row.insert(k.clone(), v.clone());
            }
            for (key, value) in &contract.limits {
                if !value.value.is_null() && value.state != "unknown" {
                    row.insert(key.clone(), value.value.clone());
                }
            }
            for key in AXIAL_LIMITS {
                if !external_axial_limit_declared(Some(contract), key) {
                    // An external tool travels along Z over the part. Only its tool data limits that travel.
                    row.shift_remove(key);
                }
            }
            row.insert(
                "role".to_string(),
                contract
                    .role
                    .as_ref()
                    .map(|r| Value::String(r.clone()))
                    .unwrap_or(Value::Null),
            );
            if let Some(feed) = contract.limits.get("maximum_feed") {
                if row.get("maximum_feed").is_some_and(|v| !v.is_null()) {
                    row.insert(
                        "maximum_feed_unit".to_string(),
                        feed.unit
                            .as_ref()
                            .map(|u| Value::String(u.clone()))
                            .unwrap_or(Value::Null),
                    );
                }
            }
            Ok(row)
        }
    }
}

// py: lathe_cam/thread_cycle.py::machine_spindle_max_rpm @ 1ada285c7f4f
pub fn machine_spindle_max_rpm(machine: &JsonMap<String, Value>) -> ScResult<f64> {
    // Use the tightest declared main-spindle RPM limit.
    let empty = JsonMap::new();
    let env = machine
        .get("envelope")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let sp = machine
        .get("spindle")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let main = machine
        .get("spindles")
        .and_then(Value::as_object)
        .and_then(|s| s.get("main"))
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let sources: [(&JsonMap<String, Value>, &str); 3] =
        [(env, "max_spindle_rpm"), (sp, "max_rpm"), (main, "max_rpm")];
    let mut limits: Vec<f64> = Vec::new();
    for (row, key) in sources {
        if let Some(val) = row.get(key) {
            limits.push(_positive(Some(val), &format!("machine {key}"))?);
        }
    }
    if limits.is_empty() {
        return Err(_error("machine max rpm must be finite and positive"));
    }
    Ok(limits.into_iter().fold(f64::INFINITY, f64::min))
}

// py: lathe_cam/thread_cycle.py::external_axial_limit_declared @ 8278328cb081
pub fn external_axial_limit_declared(tool: Option<&ToolContract>, name: &str) -> bool {
    // True when the tool row states this axial limit (thread_external only; see AXIAL_LIMITS).
    let Some(t) = tool else {
        return true;
    };
    if t.role.as_deref() != Some("thread_external") || !AXIAL_LIMITS.contains(&name) {
        return true;
    }
    t.source
        .restore()
        .ok()
        .and_then(|v| {
            v.as_object()
                .and_then(|m| m.get("inventory"))
                .and_then(Value::as_object)
                .and_then(|inv| inv.get(name))
                .map(|val| !val.is_null())
        })
        .unwrap_or(false)
}

// py: lathe_cam/thread_cycle.py::servo_time_constant_s @ a4775e961176
pub fn servo_time_constant_s(machine: Option<&JsonMap<String, Value>>) -> Option<f64> {
    // The Z servo time constant (s) of synchronized threading from the machine data, else None.
    let val = machine
        .and_then(|m| m.get("threading"))
        .and_then(Value::as_object)
        .and_then(|t| t.get("z_servo_time_constant_s"))?;
    let f = val_f64(Some(val))?;
    if f > 0.0 && f < 1.0 {
        Some(f)
    } else {
        None
    }
}

// py: lathe_cam/thread_cycle.py::thread_tool_angle @ c5c59a07e987
pub fn thread_tool_angle(
    row: &JsonMap<String, Value>,
    insert: Option<&JsonMap<String, Value>>,
) -> ScResult<Option<f64>> {
    // Profile angle from the tool data (profile_angle_deg, thread_angle_deg) or the insert code.
    let decoded;
    let ins = match insert {
        Some(i) => i,
        None => {
            let code = row
                .get("insert_code")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| row.get("insert_iso").and_then(Value::as_str));
            decoded = decode_insert(code);
            &decoded
        }
    };
    let mut values: BTreeSet<PyFloat> = BTreeSet::new();
    for k in ["profile_angle_deg", "profile_angle", "thread_angle_deg"] {
        if let Some(v) = row.get(k).filter(|v| !v.is_null()) {
            if finite(v) {
                if let Some(f) = val_f64(Some(v)) {
                    values.insert(PyFloat(f));
                }
            }
        }
    }
    if let Some(coded) = val_f64(ins.get("thread_angle_deg")) {
        values.insert(PyFloat(coded));
    }
    if values.len() > 1 {
        return Err(_error(
            "the thread insert profile angle in the tool data conflicts with the insert code",
        ));
    }
    Ok(values.into_iter().next().map(|pf| pf.0))
}

// py: lathe_cam/thread_cycle.py::thread_tool_tip_width_mm @ b26571ec3a36
pub fn thread_tool_tip_width_mm(
    row: &JsonMap<String, Value>,
    insert: Option<&JsonMap<String, Value>>,
) -> ScResult<Option<f64>> {
    // Tip width from the tool data, or the root width of a full-profile Tr or ZA worm code.
    if let Some(v) = row.get("tip_width_mm").filter(|v| !v.is_null()) {
        return Ok(Some(_positive(Some(v), "tool tip_width_mm")?));
    }
    let decoded;
    let ins = match insert {
        Some(i) => i,
        None => {
            let code = row
                .get("insert_code")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .or_else(|| row.get("insert_iso").and_then(Value::as_str));
            decoded = decode_insert(code);
            &decoded
        }
    };
    let form = ins.get("thread_form").and_then(Value::as_str);
    if form == Some("trapezoidal") {
        if let Some(pitch) = val_f64(ins.get("thread_pitch_mm")).filter(|&p| p != 0.0) {
            return Ok(Some(
                0.366025 * pitch - 0.535898 * trapezoidal_crest_clearance_mm(pitch)?,
            ));
        }
    }
    if form == Some("worm") {
        if let Some(module) = val_f64(ins.get("thread_module_mm")).filter(|&m| m != 0.0) {
            return Ok(Some(worm_spec(module, 100.0, "od")?.root_flat_mm()));
        }
    }
    Ok(None)
}

// py: lathe_cam/thread_cycle.py::validate_thread_tool @ 9b864cb74b5f
pub fn validate_thread_tool(
    tool: ToolOrRow<'_>,
    spec: &ThreadSpec,
    side: &str,
    hand: &str,
) -> ScResult<JsonMap<String, Value>> {
    // hand 'R' or 'L': the insert hand that cuts the thread.
    let row = _tool_row(tool)?;
    let code = row
        .get("insert_code")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            row.get("insert_iso")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
        });
    let Some(code_str) = code else {
        return Err(_error("thread insert ISO code required"));
    };
    let insert = decode_insert(Some(code_str));
    let angle = thread_tool_angle(&row, Some(&insert))?;
    if matches!(spec.form.as_str(), "trapezoidal" | "worm") {
        if angle != Some(spec.profile_angle_deg) {
            let what = if spec.form == "trapezoidal" {
                "threading insert; the insert"
            } else {
                "worm tool; the tool"
            };
            let got = match angle {
                None => "unknown".to_string(),
                Some(a) => format!("{} degrees", fmt_g(a)),
            };
            return Err(_error(&format!(
                "a {} thread needs a {} degree {what} profile is {got}",
                spec.form,
                fmt_g(spec.profile_angle_deg)
            )));
        }
    } else if insert.get("family").and_then(Value::as_str) != Some("threading")
        || angle != Some(60.0)
    {
        return Err(_error(
            "ISO metric G76 requires a 60 degree threading insert (AG60)",
        ));
    }
    let expected = if side == "od" { "external" } else { "internal" };
    if insert.get("side").and_then(Value::as_str) != Some(expected)
        || insert.get("hand").and_then(Value::as_str) != Some(hand)
    {
        return Err(_error(&format!(
            "thread insert side/hand incompatible with {}-hand G76 stage",
            if hand == "L" { "left" } else { "right" }
        )));
    }
    let expected_role = format!("thread_{expected}");
    if let Some(r) = row.get("role").filter(|v| !v.is_null()) {
        if r.as_str() != Some(expected_role.as_str()) {
            return Err(_error("thread tool role conflicts with side"));
        }
    }

    let bounds_val: Option<Value> = if matches!(spec.form.as_str(), "trapezoidal" | "worm") {
        // A full-profile Tr insert (step-classifier#138) or worm form tool (#217) is made for one pitch: its tip is the root.
        let coded = val_f64(insert.get("thread_pitch_mm")).filter(|&p| p != 0.0);
        let bounds = match row.get("pitch_range_mm") {
            Some(v) if !v.is_null() => Some(v.clone()),
            Some(_) => None,
            None => coded.map(|c| serde_json::json!([c, c])),
        };
        if bounds.is_none() {
            return Err(_error(if spec.form == "trapezoidal" {
                "the trapezoidal insert has no pitch range in the tool data"
            } else {
                "the worm tool has no pitch range in the tool data"
            }));
        }
        let tip = thread_tool_tip_width_mm(&row, Some(&insert))?;
        let Some(tip_mm) = tip else {
            return Err(_error(if spec.form == "trapezoidal" {
                "the trapezoidal insert has no tip width in the tool data"
            } else {
                "the worm tool has no tip width in the tool data"
            }));
        };
        let root_flat = spec.root_flat_mm();
        if (tip_mm - root_flat).abs() > TIP_WIDTH_TOLERANCE_MM {
            return Err(_error(&format!(
                "the insert tip width {} mm does not fit the {} root width {root_flat:.3} mm",
                fmt_g(tip_mm),
                spec.designation
            )));
        }
        bounds
    } else {
        // Shop AG60 nominal range is provisional, never installed geometry evidence.
        match row.get("pitch_range_mm") {
            Some(v) if !v.is_null() => Some(v.clone()),
            Some(_) => None,
            None => {
                if insert.get("size_code").and_then(Value::as_str) == Some("16") {
                    Some(serde_json::json!([0.5, 3.0]))
                } else {
                    None
                }
            }
        }
    };
    let Some(arr) = bounds_val.as_ref().and_then(Value::as_array) else {
        return Err(_error(
            "thread insert pitch range must contain minimum and maximum",
        ));
    };
    if arr.len() != 2 {
        return Err(_error(
            "thread insert pitch range must contain minimum and maximum",
        ));
    }
    let (Some(low), Some(high)) = (val_f64(arr.first()), val_f64(arr.get(1))) else {
        return Err(_error("invalid thread insert pitch range"));
    };
    if !finite_f64(low) || !finite_f64(high) || low <= 0.0 || high < low {
        return Err(_error("invalid thread insert pitch range"));
    }
    if !(low <= spec.pitch_mm && spec.pitch_mm <= high) {
        return Err(_error(&format!(
            "pitch {} mm outside selected insert pitch range {}\u{2013}{} mm",
            fmt_g(spec.pitch_mm),
            fmt_g(low),
            fmt_g(high)
        )));
    }
    Ok(row)
}

// py: lathe_cam/thread_cycle.py::_cutting_data @ 9e0db88d85c5
pub fn _cutting_data(material: &Value, side: &str) -> ScResult<(f64, f64)> {
    if let Some(obj) = material.as_object() {
        if let Some(vc_val) = obj.get("threading_vc_m_min") {
            let vc = _positive(Some(vc_val), "threading cutting speed")?;
            let first_val = obj
                .get("threading_first_cut_mm")
                .cloned()
                .unwrap_or_else(|| Value::from(0.2));
            let first = 0.35_f64.min(_positive(Some(&first_val), "first cut")?);
            return Ok((vc, first));
        }
    }
    if !material.is_string() && !material.is_object() {
        return Err(_error(
            "thread material must be a material name or material dictionary",
        ));
    }
    let cut = lookup_cutting_data(material, "thread", "carbide")?;
    let vc_arr = cut
        .get("vc_m_min")
        .and_then(Value::as_array)
        .ok_or_else(|| _error("missing vc_m_min in thread cutting data"))?;
    let low = val_f64(vc_arr.first()).unwrap_or(0.0);
    let high = val_f64(vc_arr.get(1)).unwrap_or(0.0);
    let max_ap = val_f64(cut.get("max_ap_mm")).unwrap_or(0.35);
    let frac = if side == "id" { 0.25 } else { 0.5 };
    Ok((low + (high - low) * frac, 0.35_f64.min(max_ap)))
}

// py: lathe_cam/thread_cycle.py::_check_cutting_limits @ b8a0d4a80ef4
pub fn _check_cutting_limits(
    row: &JsonMap<String, Value>,
    passes: &[JsonMap<String, Value>],
    z_start: f64,
) -> ScResult<()> {
    let mut limits: Vec<(&str, f64)> = Vec::new();
    for name in ["maximum_doc", "reach_mm", "max_depth_mm"] {
        if let Some(val) = row.get(name).filter(|v| !v.is_null()) {
            limits.push((name, _positive(Some(val), &format!("tool {name}"))?));
        }
    }
    let mut previous = 0.0_f64;
    for p in passes {
        let depth_mm = val_f64(p.get("depth_mm")).unwrap_or(0.0);
        let doc = depth_mm - previous;
        let min_z = ["start", "cut_end", "end"]
            .iter()
            .filter_map(|k| {
                p.get(*k)
                    .and_then(Value::as_object)
                    .and_then(|m| val_f64(m.get("Z")))
            })
            .fold(f64::INFINITY, f64::min);
        let penetration = (z_start - min_z).max(0.0);
        let pass_idx = p.get("pass_index").and_then(Value::as_i64).unwrap_or(0);
        for &(name, limit) in &limits {
            let needed = if name == "maximum_doc" {
                doc
            } else {
                penetration
            };
            if needed > limit + 1e-12 {
                return Err(_error(&format!(
                    "G76 pass {} exceeds tool {name}: {} mm required, {} mm allowed",
                    pass_idx + 1,
                    fmt_g(needed),
                    fmt_g(limit)
                )));
            }
        }
        previous = depth_mm;
    }
    Ok(())
}

// py: lathe_cam/thread_cycle.py::_mirrored @ 74e19a6c953b
pub fn _mirrored(plan: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    // A G76 plan in the Z-mirrored frame: Z changes sign, X stays.
    let flip_z = |pt: &JsonMap<String, Value>| -> JsonMap<String, Value> {
        let mut out = pt.clone();
        if let Some(z) = val_f64(pt.get("Z")) {
            out.insert("Z".to_string(), Value::from(-z));
        }
        out
    };
    let mut out = plan.clone();
    if let Some(zs) = val_f64(plan.get("z_start_mm")) {
        out.insert("z_start_mm".to_string(), Value::from(-zs));
    }
    if let Some(ze) = val_f64(plan.get("z_end_mm")) {
        out.insert("z_end_mm".to_string(), Value::from(-ze));
    }
    if let Some(sb) = plan.get("second_block").and_then(Value::as_object) {
        out.insert("second_block".to_string(), Value::Object(flip_z(sb)));
    }
    if let Some(st) = plan.get("start").and_then(Value::as_object) {
        out.insert("start".to_string(), Value::Object(flip_z(st)));
    }
    if let Some(passes) = plan.get("passes").and_then(Value::as_array) {
        let mirrored_passes: Vec<Value> = passes
            .iter()
            .map(|pv| {
                let Some(pm) = pv.as_object() else {
                    return pv.clone();
                };
                let mut mp = pm.clone();
                for k in ["start", "cut_end", "end"] {
                    if let Some(pt) = pm.get(k).and_then(Value::as_object) {
                        mp.insert(k.to_string(), Value::Object(flip_z(pt)));
                    }
                }
                Value::Object(mp)
            })
            .collect();
        out.insert("passes".to_string(), Value::Array(mirrored_passes));
    }
    out
}

// py: lathe_cam/thread_cycle.py::plan_g76 @ fd1aba4e2d7e
#[allow(clippy::too_many_arguments)]
pub fn plan_g76(
    spec_in: SpecOrStr<'_>,
    side_in: &str,
    z_start: f64,
    z_end: f64,
    tool: ToolOrRow<'_>,
    material: &Value,
    machine: Option<&JsonMap<String, Value>>,
    options: &G76Options,
) -> ScResult<JsonMap<String, Value>> {
    let hand = options.hand.as_str();
    if !matches!(hand, "right" | "left" | "R" | "L") {
        return Err(_error("thread hand must be right or left"));
    }
    if hand == "left" {
        if !finite_f64(z_start) || !finite_f64(z_end) || z_end >= z_start {
            return Err(_error(
                "G76 requires finite z_start > z_end (the thread limits)",
            ));
        }
        let mut opts_l = options.clone();
        opts_l.hand = "L".to_string();
        let plan = plan_g76(
            spec_in, side_in, -z_end, -z_start, tool, material, machine, &opts_l,
        )?;
        // The thread limits stay as given; the travel runs from z_end to z_start.
        let mut mirrored = _mirrored(&plan);
        mirrored.insert("z_start_mm".to_string(), Value::from(z_start));
        mirrored.insert("z_end_mm".to_string(), Value::from(z_end));
        mirrored.insert("hand".to_string(), Value::String("left".to_string()));
        return Ok(mirrored);
    }

    let side = normalize_side(side_in).map_err(|e| _error(e.message()))?;
    let spec: ThreadSpec = match spec_in {
        SpecOrStr::Spec(s) => s.clone(),
        SpecOrStr::Designation(desig) => {
            parse_thread_spec(desig, Some(side), None).map_err(|e| _error(e.message()))?
        }
    };
    let min_cut_mm = options.min_cut_mm.unwrap_or_else(|| {
        if matches!(spec.form.as_str(), "trapezoidal" | "worm") {
            TRAPEZOIDAL_MIN_CUT_MM
        } else {
            0.05
        }
    });
    // The G76 aa word sets the flank infeed (aa/2 from radial). A 40-degree worm tool takes the 30-degree
    // infeed (15 degrees): the trailing flank stays clear, and the dialect posts 60 and 30 only (#217).
    let angle: i64 = if spec.form == "worm" {
        WORM_INFEED_ANGLE_DEG
    } else {
        spec.profile_angle_deg as i64
    };
    let depth = thread_depth_mm(&spec, side).map_err(|e| _error(e.message()))?;
    if !finite_f64(z_start) || !finite_f64(z_end) || z_end >= z_start {
        return Err(_error(
            "G76 requires finite z_start > z_end (right-hand negative-Z production subset)",
        ));
    }
    let row = validate_thread_tool(tool, &spec, side, if hand == "L" { "L" } else { "R" })?;

    let compatibility_key = |v: &Value| -> ScResult<String> {
        let (group, _) = cutting_material_key(v).map_err(|e| _error(e.message()))?;
        Ok(group)
    };
    let contract_opt = match tool {
        ToolOrRow::Contract(c) => Some(c),
        ToolOrRow::Row(_) => None,
    };
    let contract_has_mats = contract_opt
        .is_some_and(|c| known(Some(&c.materials)) && value_is_truthy(Some(&c.materials.value)));
    let restricted = value_is_truthy(row.get("materials")) || contract_has_mats;
    let mat_key = if restricted {
        Some(compatibility_key(material)?)
    } else {
        None
    };
    if let Some(mats) = row.get("materials").and_then(Value::as_array) {
        if !mats.is_empty() {
            let mut allowed: HashSet<String> = HashSet::new();
            for m in mats {
                allowed.insert(compatibility_key(m)?);
            }
            if !mat_key.as_ref().is_some_and(|k| allowed.contains(k)) {
                return Err(_error(&format!(
                    "thread tool material incompatible with {}",
                    mat_key.as_deref().unwrap_or("")
                )));
            }
        }
    }
    if let Some(c) = contract_opt {
        if contract_has_mats {
            if let Some(mats) = c.materials.value.as_array() {
                let mut allowed: HashSet<String> = HashSet::new();
                for m in mats {
                    allowed.insert(compatibility_key(m)?);
                }
                if !mat_key.as_ref().is_some_and(|k| allowed.contains(k)) {
                    return Err(_error(&format!(
                        "thread tool material incompatible with {}",
                        mat_key.as_deref().unwrap_or("")
                    )));
                }
            }
        }
    }
    if let Some(max_feed_val) = row.get("maximum_feed") {
        if let Some(unit) = row.get("maximum_feed_unit") {
            if unit.as_str() != Some("mm/rev") {
                return Err(_error("tool maximum_feed unit must be mm/rev for G76"));
            }
        }
        let limit = _positive(Some(max_feed_val), "tool maximum_feed")?;
        if spec.pitch_mm > limit {
            return Err(_error(&format!(
                "thread pitch feed {} mm/rev exceeds tool maximum_feed {} mm/rev",
                fmt_g(spec.pitch_mm),
                fmt_g(limit)
            )));
        }
    }
    let (vc, first) = _cutting_data(material, side)?;
    let loaded_machine;
    let mach: &JsonMap<String, Value> = match machine {
        Some(m) => m,
        None => {
            loaded_machine = load_machine(&crate::machine::default_machine_id())?;
            &loaded_machine
        }
    };
    let mc = adapt_machine(Some(mach), None);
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
        return Err(_error(&format!(
            "G76 machine capability unsupported or unknown: {}",
            missing.join(", ")
        )));
    }
    let empty = JsonMap::new();
    let spindle = mach
        .get("spindle")
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let main_spindle = mach
        .get("spindles")
        .and_then(Value::as_object)
        .and_then(|s| s.get("main"))
        .and_then(Value::as_object)
        .unwrap_or(&empty);
    let mut maximum = machine_spindle_max_rpm(mach)?;
    let mut thread_sources: Vec<f64> = Vec::new();
    for r in [spindle, main_spindle] {
        if let Some(v) = r.get("max_thread_rpm") {
            thread_sources.push(_positive(Some(v), "machine max threading rpm")?);
        }
    }
    let thread_max = if thread_sources.is_empty() {
        maximum
    } else {
        thread_sources.into_iter().fold(f64::INFINITY, f64::min)
    };
    let mut feed_sources: Vec<f64> = Vec::new();
    for r in [mach, spindle, main_spindle] {
        if let Some(v) = r.get("max_thread_feed_mm_min") {
            feed_sources.push(_positive(Some(v), "max thread feed")?);
        }
    }
    let feed_max = if feed_sources.is_empty() {
        3000.0
    } else {
        feed_sources.into_iter().fold(f64::INFINITY, f64::min)
    };
    if let Some(tool_max) = row.get("max_rpm") {
        maximum = maximum.min(_positive(Some(tool_max), "tool max rpm")?);
    }
    let mut limits = vec![
        maximum,
        thread_max,
        feed_max / spec.pitch_mm,
        1000.0 * vc / (PI * spec.major_mm),
    ];
    if let Some(run_in) = options.run_in_mm {
        if !finite_f64(run_in) || run_in <= 0.0 {
            return Err(_error(
                "the thread run-in before the start must be a positive distance",
            ));
        }
        let lag = servo_time_constant_s(Some(mach));
        let rate = match lag {
            None => RUN_IN_LAG_RPM_MM,
            Some(t) => 60.0 / (t * LAG_FACTOR),
        };
        limits.push(rate * run_in.min(3.0 * spec.pitch_mm) / spec.pitch_mm);
    }
    let rpm = limits.into_iter().fold(f64::INFINITY, f64::min).floor() as i64;
    if rpm < MIN_THREAD_RPM {
        return Err(_error(
            "no threading rpm >= 50 satisfies cutting speed, machine rpm and rpm \u{00d7} pitch feed limits",
        ));
    }
    let chamfer = options.chamfer;
    if !(0..=99).contains(&chamfer) {
        return Err(_error(
            "G76 chamfer rr must be integer 00\u{2013}99 in 0.1 lead units",
        ));
    }
    let finishing_passes = options.finishing_passes;
    if !(1..=99).contains(&finishing_passes) {
        return Err(_error(
            "G76 finishing passes mm must be integer 01\u{2013}99",
        ));
    }
    let height_um = py_round(depth * 1000.0, 0) as i64;
    let height = (height_um as f64) / 1000.0;
    let finish_allowance_mm = options.finish_allowance_mm;
    if !finite_f64(finish_allowance_mm)
        || !(0.0 <= finish_allowance_mm && finish_allowance_mm < height)
    {
        return Err(_error(
            "G76 finish allowance must be nonnegative and below thread height",
        ));
    }
    let qmin = py_round(
        _positive(Some(&Value::from(min_cut_mm)), "minimum cut")? * 1000.0,
        0,
    ) as i64;
    let qfirst = (py_round(first * 1000.0, 0) as i64)
        .min(py_round((height - finish_allowance_mm) * 1000.0, 0) as i64);
    if !(0 < qmin && qmin <= qfirst && qfirst <= 350) {
        return Err(_error(
            "G76 cut depths require 0 < min <= first <= 350 micrometres",
        ));
    }

    let surface = if side == "od" {
        spec.major_mm
    } else {
        spec.internal_minor_mm
    };
    let sense = if side == "od" { -1.0 } else { 1.0 };
    let final_d = if side == "od" {
        spec.external_minor_mm
    } else {
        spec.major_mm
    };
    let clear = surface - sense * 2.0;
    if clear <= 0.0 {
        return Err(_error(
            "ID thread too small for 2 mm diameter start clearance",
        ));
    }
    if side == "id" {
        if let Some(mb) = row.get("min_bore_mm").filter(|v| !v.is_null()) {
            let minimum_bore = _positive(Some(mb), "tool min_bore_mm")?;
            if surface < minimum_bore {
                return Err(_error("thread pre-bore below selected tool minimum bore"));
            }
        }
    }
    let entry_z = z_start
        + match options.run_in_mm {
            None => 3.0 * spec.pitch_mm,
            Some(ri) => ri.min(3.0 * spec.pitch_mm),
        };
    let runout = (chamfer as f64) * 0.1 * spec.pitch_mm;
    if runout >= z_start - z_end {
        return Err(_error(
            "G76 chamfer consumes the entire specified thread length",
        ));
    }

    let mut first_block = JsonMap::new();
    first_block.insert(
        "P".to_string(),
        Value::from(finishing_passes * 10000 + chamfer * 100 + angle),
    );
    first_block.insert("Q".to_string(), Value::from(qmin));
    first_block.insert("R".to_string(), Value::from(finish_allowance_mm));

    let mut second_block = JsonMap::new();
    second_block.insert("X".to_string(), Value::from(final_d));
    second_block.insert("Z".to_string(), Value::from(z_end));
    second_block.insert("R".to_string(), Value::from(0.0));
    second_block.insert("P".to_string(), Value::from(height_um));
    second_block.insert("Q".to_string(), Value::from(qfirst));
    second_block.insert("F".to_string(), Value::from(spec.pitch_mm));

    // Independent planned depth sequence; the NC interpreter does not consume it.
    let rough = height - finish_allowance_mm;
    let mut depths: Vec<f64> = Vec::new();
    let mut previous = 0.0_f64;
    let mut n = 1usize;
    while previous < rough - 1e-12 {
        let increment = ((qmin as f64) / 1000.0)
            .max((qfirst as f64) / 1000.0 * ((n as f64).sqrt() - ((n - 1) as f64).sqrt()));
        previous = rough.min(previous + increment);
        depths.push(previous);
        n += 1;
    }
    let rough_count = depths.len();
    for j in 1..=(finishing_passes as usize) {
        depths.push(
            (rough * rough
                + (height * height - rough * rough) * (j as f64) / (finishing_passes as f64))
                .sqrt(),
        );
    }

    let half_angle_tan = ((angle as f64) / 2.0).to_radians().tan();
    let mut passes: Vec<JsonMap<String, Value>> = Vec::with_capacity(depths.len());
    for (i, d) in depths.into_iter().enumerate() {
        let shift = (height - d) * half_angle_tan;
        let x = final_d - sense * 2.0 * (height - d);
        let end_x = x - sense * 2.0 * runout;
        if end_x <= 0.0 {
            return Err(_error("G76 chamfer crosses the spindle axis"));
        }
        let mut p = JsonMap::new();
        p.insert("pass_index".to_string(), Value::from(i as i64));
        p.insert("depth_mm".to_string(), Value::from(d));
        p.insert("z_offset_mm".to_string(), Value::from(shift));
        let mut pt_start = JsonMap::new();
        pt_start.insert("X".to_string(), Value::from(x));
        pt_start.insert("Z".to_string(), Value::from(entry_z + shift));
        let mut pt_cut_end = JsonMap::new();
        pt_cut_end.insert("X".to_string(), Value::from(x));
        pt_cut_end.insert("Z".to_string(), Value::from(z_end + runout));
        let mut pt_end = JsonMap::new();
        pt_end.insert("X".to_string(), Value::from(end_x));
        pt_end.insert("Z".to_string(), Value::from(z_end));
        p.insert("start".to_string(), Value::Object(pt_start));
        p.insert("cut_end".to_string(), Value::Object(pt_cut_end));
        p.insert("end".to_string(), Value::Object(pt_end));
        p.insert(
            "spring".to_string(),
            Value::Bool(i >= rough_count && finish_allowance_mm == 0.0),
        );
        passes.push(p);
    }
    _check_cutting_limits(&row, &passes, z_start)?;

    let mut start_obj = JsonMap::new();
    start_obj.insert("X".to_string(), Value::from(clear));
    start_obj.insert("Z".to_string(), Value::from(entry_z));

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("g76-plan/v1".to_string()),
    );
    out.insert("spec".to_string(), Value::Object(spec.to_dict()));
    out.insert("side".to_string(), Value::String(side.to_string()));
    out.insert("z_start_mm".to_string(), Value::from(z_start));
    out.insert("z_end_mm".to_string(), Value::from(z_end));
    out.insert("tool".to_string(), Value::Object(row));
    out.insert("material".to_string(), material.clone());
    out.insert("first_block".to_string(), Value::Object(first_block));
    out.insert("second_block".to_string(), Value::Object(second_block));
    out.insert("start".to_string(), Value::Object(start_obj));
    out.insert("rpm".to_string(), Value::from(rpm));
    out.insert("thread_height_mm".to_string(), Value::from(height));
    out.insert(
        "passes".to_string(),
        Value::Array(passes.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "spring_passes".to_string(),
        Value::from(if finish_allowance_mm == 0.0 {
            finishing_passes
        } else {
            0
        }),
    );
    out.insert(
        "thread_geometry".to_string(),
        Value::String("revolved_profile_approximation".to_string()),
    );
    out.insert("thread_form_checked".to_string(), Value::Bool(false));
    out.insert("physical_machine_ready".to_string(), Value::Bool(false));
    out.insert("hand".to_string(), Value::String("right".to_string()));
    if let Some(ri) = options.run_in_mm {
        out.insert(
            "run_in_mm".to_string(),
            Value::from(ri.min(3.0 * spec.pitch_mm)),
        );
    }
    Ok(out)
}
