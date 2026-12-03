//! Fail-closed OCC volume/Boolean checks for local thread verification.
//!
//! Production stock Booleans still live in thread_sweep._boolean. This module does not
//! change cutter geometry. A BRepCheck-valid result is not sufficient: warnings,
//! partition identity, sequential monotonicity, and integration error are checked
//! separately. Inconsistent calculations are unresolved; their remaining volumes are
//! not established results.

use std::collections::BTreeSet;
use std::fmt;

use sc_occ::BOPAlgo::BOPAlgo_CheckerSI;
use sc_occ::BRepAlgoAPI::{BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse};
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID, TopAbs_ShapeEnum};
use sc_occ::TopExp::TopExp_Explorer;
use sc_occ::TopTools::TopTools_ListOfShape;
use sc_occ::TopoDS::{topods, TopoDS_Shape, TopoDS_Solid};
use sc_py::{py_sum_f64, JsonMap, ScError, ScResult, Value};

use crate::intermediate::EMPTY_MM3;

pub const ACCEPTANCE_MM3: f64 = EMPTY_MM3; // 1e-6; not relaxed for thin solids.
pub const HARMLESS_ALERTS: &[&str] = &["BOPAlgo_AlertEmptyShape"];
// Valid helical stock cuts often leave unused section edges. That does not
// establish a gouge/completion volume; volume Booleans still treat it as harmful.
pub const CONSTRUCTION_HARMLESS_ALERTS: &[&str] = &[
    "BOPAlgo_AlertEmptyShape",
    "BOPAlgo_AlertFaceBuilderUnusedEdges",
];
pub const HEAVY_FACE_LIMIT: i64 = 80;
pub const HEAVY_EDGE_LIMIT: i64 = 400;
pub const SELF_INTERSECTION_MARKERS: &[&str] = &[
    "SelfInterfer",
    "SelfIntersection",
    "AcquiredSelf",
    "BadPositioning",
];

pub const REFINE_EPS: &[f64] = &[1e-5, 1e-6, 1e-7];

#[derive(Debug, Clone)]
pub struct VolumeUnresolved {
    pub message: String,
    pub reasons: Vec<String>,
    pub alerts: Vec<String>,
    pub volume: Option<JsonMap<String, Value>>,
}

impl VolumeUnresolved {
    // py: lathe_cam/volume_check.py::VolumeUnresolved.__init__ @ ae07de5d027d
    pub fn __init__(
        message: impl Into<String>,
        reasons: Option<Vec<String>>,
        alerts: Option<Vec<String>>,
        volume: Option<JsonMap<String, Value>>,
    ) -> Self {
        Self {
            message: message.into(),
            reasons: reasons.unwrap_or_default(),
            alerts: alerts.unwrap_or_default(),
            volume,
        }
    }
}

impl fmt::Display for VolumeUnresolved {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for VolumeUnresolved {}

impl From<VolumeUnresolved> for ScError {
    fn from(value: VolumeUnresolved) -> Self {
        ScError::ValueError(value.message)
    }
}

pub enum BooleanAlgo<'a> {
    Cut(&'a BRepAlgoAPI_Cut),
    Common(&'a BRepAlgoAPI_Common),
    Fuse(&'a BRepAlgoAPI_Fuse),
}

pub struct BooleanOpResult {
    pub status: String,
    pub kind: String,
    pub reasons: Vec<String>,
    pub alerts: Vec<String>,
    pub shape: Option<TopoDS_Shape>,
    pub volume: Option<JsonMap<String, Value>>,
    pub self_intersection: JsonMap<String, Value>,
}

impl BooleanOpResult {
    pub fn summary_dict(&self) -> JsonMap<String, Value> {
        let mut m = JsonMap::new();
        m.insert("status".to_string(), Value::from(self.status.as_str()));
        m.insert(
            "reasons".to_string(),
            Value::Array(self.reasons.iter().cloned().map(Value::from).collect()),
        );
        m.insert(
            "alerts".to_string(),
            Value::Array(self.alerts.iter().cloned().map(Value::from).collect()),
        );
        m.insert(
            "volume".to_string(),
            self.volume
                .clone()
                .map(Value::Object)
                .unwrap_or(Value::Null),
        );
        m
    }
}

pub struct SequentialCutsResult {
    pub status: String,
    pub reasons: Vec<String>,
    pub steps: Vec<JsonMap<String, Value>>,
    pub remaining_volume_established: bool,
    pub final_abs_mm3: Option<f64>,
    pub _remaining_shape: Option<TopoDS_Shape>,
}

impl SequentialCutsResult {
    pub fn to_dict(&self) -> JsonMap<String, Value> {
        let mut m = JsonMap::new();
        m.insert("status".to_string(), Value::from(self.status.as_str()));
        m.insert(
            "reasons".to_string(),
            Value::Array(self.reasons.iter().cloned().map(Value::from).collect()),
        );
        m.insert(
            "steps".to_string(),
            Value::Array(self.steps.iter().cloned().map(Value::Object).collect()),
        );
        m.insert(
            "remaining_volume_established".to_string(),
            Value::from(self.remaining_volume_established),
        );
        m.insert(
            "final_abs_mm3".to_string(),
            self.final_abs_mm3.map(Value::from).unwrap_or(Value::Null),
        );
        m
    }
}

fn value_truthy(v: &Value) -> bool {
    match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(m) => !m.is_empty(),
    }
}

fn vol_f64(m: &JsonMap<String, Value>, k: &str) -> f64 {
    m.get(k).and_then(Value::as_f64).unwrap_or(0.0)
}

// py: lathe_cam/volume_check.py::unique_solids @ 1240bef9e2d9
pub fn unique_solids(shape: &TopoDS_Shape) -> ScResult<Vec<TopoDS_Solid>> {
    let mut parts: Vec<TopoDS_Solid> = Vec::new();
    let mut exp = TopExp_Explorer::new(shape, TopAbs_SOLID)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    while exp.More() {
        let cur = exp
            .Current()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let solid = topods::Solid(&cur).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !parts.iter().any(|existing| solid.IsSame(existing)) {
            parts.push(solid);
        }
        exp.Next();
    }
    Ok(parts)
}

// py: lathe_cam/volume_check.py::_adaptive_volume @ 078e07361ad8
pub fn _adaptive_volume(shape: &TopoDS_Shape, eps: f64) -> ScResult<(f64, f64, Option<f64>)> {
    let mut props = GProp_GProps::new();
    let relative = brepgprop::VolumeProperties_eps(shape, &mut props, eps, true, true)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mass = props.Mass();
    let abs_error = if relative < 0.0 {
        None
    } else {
        Some(mass.abs() * relative)
    };
    Ok((mass, relative, abs_error))
}

// py: lathe_cam/volume_check.py::adaptive_solid_volume @ 768aea6a32db
pub fn adaptive_solid_volume(solid: &TopoDS_Shape) -> ScResult<JsonMap<String, Value>> {
    let mut rows: Vec<JsonMap<String, Value>> = Vec::new();
    for &eps in REFINE_EPS {
        let (mass, relative, abs_error) = _adaptive_volume(solid, eps)?;
        let mut row = JsonMap::new();
        row.insert("eps".to_string(), Value::from(eps));
        row.insert("mass_mm3".to_string(), Value::from(mass));
        row.insert("relative_error".to_string(), Value::from(relative));
        row.insert(
            "abs_error_mm3".to_string(),
            abs_error.map(Value::from).unwrap_or(Value::Null),
        );
        rows.push(row);
        if relative < 0.0 {
            let mut out = JsonMap::new();
            out.insert("status".to_string(), Value::from("unresolved"));
            out.insert(
                "reasons".to_string(),
                Value::Array(vec![Value::from("volume_integration_failed")]),
            );
            out.insert("signed_mm3".to_string(), Value::from(mass));
            out.insert("uncertainty_mm3".to_string(), Value::Null);
            out.insert(
                "refinement".to_string(),
                Value::Array(rows.into_iter().map(Value::Object).collect()),
            );
            return Ok(out);
        }
    }
    let masses: Vec<f64> = rows.iter().map(|r| vol_f64(r, "mass_mm3")).collect();
    let max_m = masses.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let min_m = masses.iter().copied().fold(f64::INFINITY, f64::min);
    let last = rows.last().unwrap();
    let last_mass = vol_f64(last, "mass_mm3");
    let last_err = last
        .get("abs_error_mm3")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let uncertainty = (max_m - min_m).max(last_err);
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::from("resolved"));
    out.insert("reasons".to_string(), Value::Array(Vec::new()));
    out.insert("signed_mm3".to_string(), Value::from(last_mass));
    out.insert("uncertainty_mm3".to_string(), Value::from(uncertainty));
    out.insert(
        "refinement".to_string(),
        Value::Array(rows.into_iter().map(Value::Object).collect()),
    );
    Ok(out)
}

// py: lathe_cam/volume_check.py::shape_counts @ 3a780a0ad76a
pub fn shape_counts(shape: &TopoDS_Shape) -> ScResult<JsonMap<String, Value>> {
    let count = |kind: TopAbs_ShapeEnum| -> ScResult<i64> {
        let mut exp =
            TopExp_Explorer::new(shape, kind).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut total: i64 = 0;
        while exp.More() {
            total += 1;
            exp.Next();
        }
        Ok(total)
    };
    let mut m = JsonMap::new();
    m.insert("solids".to_string(), Value::from(count(TopAbs_SOLID)?));
    m.insert("faces".to_string(), Value::from(count(TopAbs_FACE)?));
    m.insert("edges".to_string(), Value::from(count(TopAbs_EDGE)?));
    Ok(m)
}

// py: lathe_cam/volume_check.py::shape_is_empty @ 9a735b3e62b8
pub fn shape_is_empty(shape: Option<&TopoDS_Shape>) -> ScResult<bool> {
    let Some(s) = shape else {
        return Ok(true);
    };
    if s.IsNull() {
        return Ok(true);
    }
    let counts = shape_counts(s)?;
    Ok(counts.get("faces").and_then(Value::as_i64).unwrap_or(0) == 0)
}

// py: lathe_cam/volume_check.py::diagnostics_bounded @ 78ad8e38f4b8
pub fn diagnostics_bounded(shape: Option<&TopoDS_Shape>) -> ScResult<bool> {
    let Some(s) = shape else {
        return Ok(true);
    };
    if s.IsNull() {
        return Ok(true);
    }
    let counts = shape_counts(s)?;
    let faces = counts.get("faces").and_then(Value::as_i64).unwrap_or(0);
    let edges = counts.get("edges").and_then(Value::as_i64).unwrap_or(0);
    Ok(faces <= HEAVY_FACE_LIMIT && edges <= HEAVY_EDGE_LIMIT)
}

// py: lathe_cam/volume_check.py::_empty_volume @ 2d5410c1e658
pub fn _empty_volume() -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("signed_mm3".to_string(), Value::from(0.0));
    m.insert("abs_mm3".to_string(), Value::from(0.0));
    m.insert("solid_count".to_string(), Value::from(0_i64));
    m.insert("sum_signed_solids_mm3".to_string(), Value::from(0.0));
    m.insert("compound_minus_solid_sum_mm3".to_string(), Value::from(0.0));
    m.insert("gk_mass_mm3".to_string(), Value::from(0.0));
    m.insert("gk_error_mm3".to_string(), Value::from(0.0));
    m.insert("gk_relative_error".to_string(), Value::from(0.0));
    m.insert("uncertainty_mm3".to_string(), Value::from(0.0));
    m.insert(
        "interval_mm3".to_string(),
        Value::Array(vec![Value::from(0.0), Value::from(0.0)]),
    );
    m.insert("eps_masses_mm3".to_string(), Value::Object(JsonMap::new()));
    m.insert("eps_spread_mm3".to_string(), Value::from(0.0));
    m.insert(
        "gk_error_exceeds_acceptance".to_string(),
        Value::from(false),
    );
    m.insert("negative_solid_count".to_string(), Value::from(0_i64));
    m.insert("solids".to_string(), Value::Array(Vec::new()));
    m
}

// py: lathe_cam/volume_check.py::measure_volume @ 75bbd83c8105
pub fn measure_volume(shape: Option<&TopoDS_Shape>) -> ScResult<JsonMap<String, Value>> {
    if shape_is_empty(shape)? {
        return Ok(_empty_volume());
    }
    let shape = shape.unwrap();
    let mut parts = unique_solids(shape)?;
    if parts.is_empty() {
        parts.push(shape.clone());
    }
    let mut solid_rows: Vec<JsonMap<String, Value>> = Vec::new();
    let mut signed_parts: Vec<f64> = Vec::new();
    let mut uncertainties: Vec<f64> = Vec::new();
    let mut reasons: Vec<String> = Vec::new();
    for solid in &parts {
        let measured = adaptive_solid_volume(solid)?;
        if measured.get("status").and_then(Value::as_str) != Some("resolved") {
            if let Some(rs) = measured.get("reasons").and_then(Value::as_array) {
                for r in rs {
                    if let Some(s) = r.as_str() {
                        reasons.push(s.to_string());
                    }
                }
            }
            solid_rows.push(measured);
            continue;
        }
        signed_parts.push(vol_f64(&measured, "signed_mm3"));
        uncertainties.push(vol_f64(&measured, "uncertainty_mm3"));
        solid_rows.push(measured);
    }
    if !reasons.is_empty() || signed_parts.len() != parts.len() {
        let signed = py_sum_f64(signed_parts.iter().copied(), 0.0);
        let mut m = JsonMap::new();
        m.insert("signed_mm3".to_string(), Value::from(signed));
        m.insert("abs_mm3".to_string(), Value::from(signed.abs()));
        m.insert("solid_count".to_string(), Value::from(parts.len() as i64));
        m.insert("sum_signed_solids_mm3".to_string(), Value::from(signed));
        m.insert("compound_minus_solid_sum_mm3".to_string(), Value::from(0.0));
        m.insert("gk_mass_mm3".to_string(), Value::Null);
        m.insert("gk_error_mm3".to_string(), Value::Null);
        m.insert("gk_relative_error".to_string(), Value::Null);
        m.insert("uncertainty_mm3".to_string(), Value::Null);
        m.insert("interval_mm3".to_string(), Value::Null);
        m.insert("eps_masses_mm3".to_string(), Value::Object(JsonMap::new()));
        m.insert("eps_spread_mm3".to_string(), Value::from(0.0));
        m.insert("gk_error_exceeds_acceptance".to_string(), Value::from(true));
        m.insert("negative_solid_count".to_string(), Value::from(0_i64));
        m.insert(
            "solids".to_string(),
            Value::Array(solid_rows.into_iter().map(Value::Object).collect()),
        );
        m.insert(
            "reasons".to_string(),
            Value::Array(reasons.into_iter().map(Value::from).collect()),
        );
        return Ok(m);
    }
    let signed = py_sum_f64(signed_parts.iter().copied(), 0.0);
    let uncertainty = py_sum_f64(uncertainties.iter().copied(), 0.0);
    let (lo, hi) = (signed - uncertainty, signed + uncertainty);
    let rel = if signed == 0.0 {
        0.0
    } else {
        uncertainty / signed.abs()
    };
    let negative_count = solid_rows
        .iter()
        .filter(|row| {
            row.get("status").and_then(Value::as_str) == Some("resolved")
                && vol_f64(row, "signed_mm3") + vol_f64(row, "uncertainty_mm3") < -ACCEPTANCE_MM3
        })
        .count();
    let max_unc = uncertainties.into_iter().reduce(f64::max).unwrap_or(0.0);
    let mut m = JsonMap::new();
    m.insert("signed_mm3".to_string(), Value::from(signed));
    m.insert("abs_mm3".to_string(), Value::from(signed.abs()));
    m.insert("solid_count".to_string(), Value::from(parts.len() as i64));
    m.insert("sum_signed_solids_mm3".to_string(), Value::from(signed));
    m.insert("compound_minus_solid_sum_mm3".to_string(), Value::from(0.0));
    m.insert("gk_mass_mm3".to_string(), Value::from(signed));
    m.insert("gk_error_mm3".to_string(), Value::from(uncertainty));
    m.insert("gk_relative_error".to_string(), Value::from(rel));
    m.insert("uncertainty_mm3".to_string(), Value::from(uncertainty));
    m.insert(
        "interval_mm3".to_string(),
        Value::Array(vec![Value::from(lo), Value::from(hi)]),
    );
    m.insert("eps_masses_mm3".to_string(), Value::Object(JsonMap::new()));
    m.insert("eps_spread_mm3".to_string(), Value::from(max_unc));
    m.insert(
        "gk_error_exceeds_acceptance".to_string(),
        Value::from(uncertainty > ACCEPTANCE_MM3 && lo <= ACCEPTANCE_MM3),
    );
    m.insert(
        "negative_solid_count".to_string(),
        Value::from(negative_count as i64),
    );
    m.insert(
        "solids".to_string(),
        Value::Array(solid_rows.into_iter().map(Value::Object).collect()),
    );
    Ok(m)
}

// py: lathe_cam/volume_check.py::_alerts @ 8aff20912122
pub fn _alerts(op: BooleanAlgo<'_>) -> Vec<String> {
    let dump = match op {
        BooleanAlgo::Cut(c) => c.GetReportDump().unwrap_or_default(),
        BooleanAlgo::Common(c) => c.GetReportDump().unwrap_or_default(),
        BooleanAlgo::Fuse(f) => f.GetReportDump().unwrap_or_default(),
    };
    dump.lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .map(ToString::to_string)
        .collect()
}

// py: lathe_cam/volume_check.py::harmful_alerts @ f4bbf721bd41
pub fn harmful_alerts(alerts: &[String]) -> Vec<String> {
    alerts
        .iter()
        .filter(|item| !HARMLESS_ALERTS.contains(&item.as_str()))
        .cloned()
        .collect()
}

// py: lathe_cam/volume_check.py::self_intersection_report @ b44ab0853af1
pub fn self_intersection_report(shape: Option<&TopoDS_Shape>) -> ScResult<JsonMap<String, Value>> {
    if shape_is_empty(shape)? {
        let mut m = JsonMap::new();
        m.insert("skipped".to_string(), Value::from(false));
        m.insert("alerts".to_string(), Value::Array(Vec::new()));
        m.insert("self_interfering".to_string(), Value::from(false));
        return Ok(m);
    }
    if !diagnostics_bounded(shape)? {
        let mut m = JsonMap::new();
        m.insert("skipped".to_string(), Value::from(true));
        m.insert("alerts".to_string(), Value::Array(Vec::new()));
        m.insert("self_interfering".to_string(), Value::Null);
        return Ok(m);
    }
    let shape = shape.unwrap();
    let mut chk = BOPAlgo_CheckerSI::new();
    let mut args = TopTools_ListOfShape::new();
    args.Append(shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    chk.SetArguments(&args);
    chk.SetRunParallel(false);
    chk.Perform()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let alerts: Vec<String> = chk
        .GetReport()
        .unwrap_or_default()
        .into_iter()
        .map(|l| l.trim().to_string())
        .filter(|l| !l.is_empty())
        .collect();
    let self_interfering = alerts.iter().any(|item| {
        SELF_INTERSECTION_MARKERS
            .iter()
            .any(|marker| item.contains(marker))
    });
    let mut m = JsonMap::new();
    m.insert("skipped".to_string(), Value::from(false));
    m.insert(
        "alerts".to_string(),
        Value::Array(alerts.into_iter().map(Value::from).collect()),
    );
    m.insert(
        "self_interfering".to_string(),
        Value::from(self_interfering),
    );
    Ok(m)
}

// py: lathe_cam/volume_check.py::_volume_reasons @ ca55db5f8fb5
pub fn _volume_reasons(volume: &JsonMap<String, Value>) -> Vec<String> {
    let mut reasons: Vec<String> = Vec::new();
    if let Some(rs) = volume.get("reasons").and_then(Value::as_array) {
        for r in rs {
            if let Some(s) = r.as_str() {
                reasons.push(s.to_string());
            }
        }
    }
    let interval = volume.get("interval_mm3").and_then(Value::as_array);
    let lo_le_acc = match interval {
        None => true,
        Some(arr) => arr
            .first()
            .and_then(Value::as_f64)
            .is_none_or(|lo| lo <= ACCEPTANCE_MM3),
    };
    if volume
        .get("gk_error_exceeds_acceptance")
        .map(value_truthy)
        .unwrap_or(false)
        && lo_le_acc
    {
        reasons.push("volume_integration_error_exceeds_acceptance".to_string());
    }
    if volume
        .get("negative_solid_count")
        .map(value_truthy)
        .unwrap_or(false)
    {
        reasons.push("negative_solid_orientation".to_string());
    } else if let Some(solids) = volume.get("solids").and_then(Value::as_array) {
        let has_neg = solids.iter().filter_map(Value::as_object).any(|row| {
            row.get("status").and_then(Value::as_str) == Some("resolved")
                && row.get("signed_mm3").and_then(Value::as_f64).is_some()
                && row.get("uncertainty_mm3").and_then(Value::as_f64).is_some()
                && vol_f64(row, "signed_mm3") + vol_f64(row, "uncertainty_mm3") < -ACCEPTANCE_MM3
        });
        if has_neg {
            reasons.push("negative_solid_orientation".to_string());
        }
    }
    reasons
}

// py: lathe_cam/volume_check.py::boolean_op @ 77ac8ca40f47
pub fn boolean_op(
    kind: &str,
    a: &TopoDS_Shape,
    b: &[&TopoDS_Shape],
    measure: bool,
    inspect_self_intersection: bool,
    harmless: Option<&[&str]>,
) -> ScResult<BooleanOpResult> {
    let harmless = harmless.unwrap_or(HARMLESS_ALERTS);
    let mut args = TopTools_ListOfShape::new();
    args.Append(a)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut tools = TopTools_ListOfShape::new();
    for tool in b {
        tools
            .Append(tool)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }

    let (done, raw, alerts) = match kind {
        "cut" => {
            let mut op = BRepAlgoAPI_Cut::empty();
            op.SetArguments(&args);
            op.SetTools(&tools);
            op.SetNonDestructive(true);
            // Parallel mode can acquire self-intersections that a serial build of the
            // same arguments does not. The Boolean stays fail-closed on a real warning.
            op.SetRunParallel(false);
            op.Build()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let done = op.IsDone();
            let raw = if done { op.Shape().ok() } else { None };
            let alerts = _alerts(BooleanAlgo::Cut(&op));
            (done, raw, alerts)
        }
        "common" => {
            let mut op = BRepAlgoAPI_Common::empty();
            op.SetArguments(&args);
            op.SetTools(&tools);
            op.SetNonDestructive(true);
            op.SetRunParallel(false);
            op.Build()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let done = op.IsDone();
            let raw = if done { op.Shape().ok() } else { None };
            let alerts = _alerts(BooleanAlgo::Common(&op));
            (done, raw, alerts)
        }
        "fuse" => {
            let mut op = BRepAlgoAPI_Fuse::empty();
            op.SetArguments(&args);
            op.SetTools(&tools);
            op.SetNonDestructive(true);
            op.SetRunParallel(false);
            op.Build()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let done = op.IsDone();
            let raw = if done { op.Shape().ok() } else { None };
            let alerts = _alerts(BooleanAlgo::Fuse(&op));
            (done, raw, alerts)
        }
        other => return Err(ScError::KeyError(other.to_string())),
    };

    let is_null = raw.as_ref().is_none_or(|s| s.IsNull());
    let shape = if is_null { None } else { raw };
    let empty = if is_null {
        true
    } else {
        shape_is_empty(shape.as_ref())?
    };
    let harmful: Vec<String> = alerts
        .iter()
        .filter(|item| !harmless.contains(&item.as_str()))
        .cloned()
        .collect();
    let mut reasons: Vec<String> = Vec::new();
    let mut volume: Option<JsonMap<String, Value>> = None;
    let mut self_intersection = JsonMap::new();
    self_intersection.insert("skipped".to_string(), Value::from(true));
    self_intersection.insert("alerts".to_string(), Value::Array(Vec::new()));
    self_intersection.insert("self_interfering".to_string(), Value::Null);

    if !done {
        reasons.push("boolean_not_done".to_string());
    }
    if !harmful.is_empty() {
        let unique: BTreeSet<String> = harmful.into_iter().collect();
        let joined = unique.into_iter().collect::<Vec<_>>().join(",");
        reasons.push(format!("boolean_warnings:{joined}"));
    }
    let valid = if empty && done {
        if measure {
            volume = Some(_empty_volume());
        }
        true
    } else if is_null {
        reasons.push("null_shape".to_string());
        false
    } else {
        let v = BRepCheck_Analyzer::new(shape.as_ref().unwrap())
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
            .IsValid();
        if !v {
            reasons.push("brepcheck_invalid".to_string());
        }
        v
    };

    if done && !is_null && valid && !empty && measure {
        if diagnostics_bounded(shape.as_ref())? {
            let vol = measure_volume(shape.as_ref())?;
            reasons.extend(_volume_reasons(&vol));
            volume = Some(vol);
        } else {
            let mut props = GProp_GProps::new();
            brepgprop::VolumeProperties(shape.as_ref().unwrap(), &mut props)
                .map_err(|e| ScError::RuntimeError(e.to_string()))?;
            let signed = props.Mass();
            let mut vol = JsonMap::new();
            vol.insert("signed_mm3".to_string(), Value::from(signed));
            vol.insert("abs_mm3".to_string(), Value::from(signed.abs()));
            vol.insert("solid_count".to_string(), Value::Null);
            vol.insert("sum_signed_solids_mm3".to_string(), Value::Null);
            vol.insert("compound_minus_solid_sum_mm3".to_string(), Value::Null);
            vol.insert("gk_mass_mm3".to_string(), Value::Null);
            vol.insert("gk_error_mm3".to_string(), Value::Null);
            vol.insert("eps_masses_mm3".to_string(), Value::Object(JsonMap::new()));
            vol.insert("eps_spread_mm3".to_string(), Value::Null);
            vol.insert("gk_error_exceeds_acceptance".to_string(), Value::Null);
            vol.insert("skipped_gk".to_string(), Value::from(true));
            volume = Some(vol);
            if signed.abs() <= ACCEPTANCE_MM3 {
                reasons.push("volume_diagnostics_unbounded".to_string());
            }
        }
    }
    if done && !is_null && valid && inspect_self_intersection && !empty {
        self_intersection = self_intersection_report(shape.as_ref())?;
        if self_intersection
            .get("self_interfering")
            .map(value_truthy)
            .unwrap_or(false)
        {
            reasons.push("self_intersecting_result".to_string());
        }
    }
    let status = if reasons.is_empty() {
        "resolved".to_string()
    } else {
        "unresolved".to_string()
    };
    Ok(BooleanOpResult {
        status,
        kind: kind.to_string(),
        reasons,
        alerts,
        shape: if done && !is_null && valid {
            shape
        } else {
            None
        },
        volume,
        self_intersection,
    })
}

// py: lathe_cam/volume_check.py::require_resolved_volume @ 9e01b78bb16d
pub fn require_resolved_volume(
    result: &BooleanOpResult,
    label: &str,
) -> Result<f64, VolumeUnresolved> {
    if result.status == "resolved" {
        if let Some(ref vol) = result.volume {
            return Ok(vol_f64(vol, "abs_mm3"));
        }
    }
    let reasons = if result.reasons.is_empty() {
        vec!["unresolved".to_string()]
    } else {
        result.reasons.clone()
    };
    let msg = format!("Thread {label} volume unresolved: {}", reasons.join(", "));
    Err(VolumeUnresolved::__init__(
        msg,
        Some(reasons),
        Some(result.alerts.clone()),
        result.volume.clone(),
    ))
}

// py: lathe_cam/volume_check.py::established_abs_volume @ 2d8ce819a7b9
pub fn established_abs_volume(
    shape: Option<&TopoDS_Shape>,
    label: &str,
) -> Result<f64, VolumeUnresolved> {
    let empty = shape_is_empty(shape)
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    if empty {
        return Ok(0.0);
    }
    let report = self_intersection_report(shape)
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    let volume = measure_volume(shape)
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    let mut reasons = _volume_reasons(&volume);
    if report
        .get("self_interfering")
        .map(value_truthy)
        .unwrap_or(false)
    {
        reasons.push("self_intersecting_shape".to_string());
    }
    let parts = unique_solids(shape.unwrap())
        .map_err(|e| VolumeUnresolved::__init__(e.message().to_string(), None, None, None))?;
    for (i, first) in parts.iter().enumerate() {
        for second in &parts[i + 1..] {
            let overlap =
                boolean_op("common", first, &[second], true, false, None).map_err(|e| {
                    VolumeUnresolved::__init__(e.message().to_string(), None, None, None)
                })?;
            if overlap.status != "resolved" {
                let rs = if overlap.reasons.is_empty() {
                    vec!["unresolved".to_string()]
                } else {
                    overlap.reasons
                };
                for r in rs {
                    reasons.push(format!("overlap_{r}"));
                }
            } else if let Some(ref ov) = overlap.volume {
                if vol_f64(ov, "abs_mm3") > ACCEPTANCE_MM3 {
                    reasons.push("disjoint_solids_overlap".to_string());
                }
            }
        }
    }
    let interval = volume.get("interval_mm3").and_then(Value::as_array);
    if interval.is_none() {
        reasons.push("volume_interval_unavailable".to_string());
    }
    let rep_alerts: Vec<String> = report
        .get("alerts")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_str().map(ToString::to_string))
                .collect()
        })
        .unwrap_or_default();
    if !reasons.is_empty() {
        let msg = format!("Thread {label} volume unresolved: {}", reasons.join(", "));
        return Err(VolumeUnresolved::__init__(
            msg,
            Some(reasons),
            Some(rep_alerts),
            Some(volume),
        ));
    }
    let arr = interval.unwrap();
    let lo = arr[0].as_f64().unwrap_or(0.0);
    let hi = arr[1].as_f64().unwrap_or(0.0);
    let signed = vol_f64(&volume, "signed_mm3");
    // Signed interval, not |mass|: a reversed solid is not leftover material.
    if lo >= -ACCEPTANCE_MM3 && hi <= ACCEPTANCE_MM3 {
        return Ok(signed.abs());
    }
    if lo > ACCEPTANCE_MM3 {
        return Ok(signed);
    }
    if hi < -ACCEPTANCE_MM3 {
        return Err(VolumeUnresolved::__init__(
            format!("Thread {label} volume unresolved: negative_solid_orientation"),
            Some(vec!["negative_solid_orientation".to_string()]),
            Some(rep_alerts),
            Some(volume),
        ));
    }
    Err(VolumeUnresolved::__init__(
        format!("Thread {label} volume unresolved: decision_interval_crosses_acceptance"),
        Some(vec!["decision_interval_crosses_acceptance".to_string()]),
        Some(rep_alerts),
        Some(volume),
    ))
}

// py: lathe_cam/volume_check.py::scoped_difference @ 1401edbfe739
pub fn scoped_difference(
    stock: &TopoDS_Shape,
    original: &TopoDS_Shape,
    region: &TopoDS_Shape,
) -> ScResult<BooleanOpResult> {
    let clipped = boolean_op("common", stock, &[region], true, false, None)?;
    if clipped.status != "resolved" || clipped.shape.is_none() {
        return Ok(clipped);
    }
    if shape_is_empty(clipped.shape.as_ref())? {
        return Ok(clipped);
    }
    boolean_op(
        "cut",
        clipped.shape.as_ref().unwrap(),
        &[original],
        true,
        false,
        None,
    )
}

// py: lathe_cam/volume_check.py::partition @ 608417dc80a1
pub fn partition(stock: &TopoDS_Shape, tool: &TopoDS_Shape) -> ScResult<JsonMap<String, Value>> {
    let stock_v = measure_volume(Some(stock))?;
    let mut reasons: Vec<String> = Vec::new();
    if stock_v
        .get("gk_error_exceeds_acceptance")
        .map(value_truthy)
        .unwrap_or(false)
    {
        reasons.push("stock_volume_integration_error_exceeds_acceptance".to_string());
    }
    if vol_f64(&stock_v, "compound_minus_solid_sum_mm3").abs() > ACCEPTANCE_MM3 {
        reasons.push("stock_failed_accounting".to_string());
    }
    let inter = boolean_op("common", stock, &[tool], true, false, None)?;
    let diff = boolean_op("cut", stock, &[tool], true, false, None)?;
    if inter.status != "resolved" {
        let rs = if inter.reasons.is_empty() {
            vec!["unresolved".to_string()]
        } else {
            inter.reasons.clone()
        };
        for r in rs {
            reasons.push(format!("intersection_{r}"));
        }
    }
    if diff.status != "resolved" {
        let rs = if diff.reasons.is_empty() {
            vec!["unresolved".to_string()]
        } else {
            diff.reasons.clone()
        };
        for r in rs {
            reasons.push(format!("difference_{r}"));
        }
    }
    if inter.status != "resolved" || diff.status != "resolved" || !reasons.is_empty() {
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::from("unresolved"));
        out.insert(
            "reasons".to_string(),
            Value::Array(reasons.into_iter().map(Value::from).collect()),
        );
        out.insert("stock".to_string(), Value::Object(stock_v));
        out.insert(
            "intersection".to_string(),
            Value::Object(inter.summary_dict()),
        );
        out.insert("difference".to_string(), Value::Object(diff.summary_dict()));
        out.insert("identity_deficit_mm3".to_string(), Value::Null);
        out.insert("overlap_mm3".to_string(), Value::Null);
        out.insert(
            "remaining_volume_established".to_string(),
            Value::from(false),
        );
        return Ok(out);
    }
    let inter_signed = inter
        .volume
        .as_ref()
        .map(|v| vol_f64(v, "signed_mm3"))
        .unwrap_or(0.0);
    let diff_signed = diff
        .volume
        .as_ref()
        .map(|v| vol_f64(v, "signed_mm3"))
        .unwrap_or(0.0);
    let identity = vol_f64(&stock_v, "signed_mm3") - (inter_signed + diff_signed);
    let overlap = boolean_op(
        "common",
        inter.shape.as_ref().unwrap(),
        &[diff.shape.as_ref().unwrap()],
        true,
        false,
        None,
    )?;
    if overlap.status != "resolved" {
        let rs = if overlap.reasons.is_empty() {
            vec!["unresolved".to_string()]
        } else {
            overlap.reasons.clone()
        };
        for r in rs {
            reasons.push(format!("overlap_{r}"));
        }
    } else if overlap
        .volume
        .as_ref()
        .is_some_and(|v| vol_f64(v, "abs_mm3") > ACCEPTANCE_MM3)
    {
        reasons.push("intersection_and_difference_overlap".to_string());
    }
    if identity.abs() > ACCEPTANCE_MM3 {
        reasons.push("partition_identity_exceeds_acceptance".to_string());
    }
    let status = if reasons.is_empty() {
        "resolved"
    } else {
        "unresolved"
    };
    let overlap_mm3 = overlap
        .volume
        .as_ref()
        .map(|v| Value::from(vol_f64(v, "abs_mm3")))
        .unwrap_or(Value::Null);
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::from(status));
    out.insert(
        "reasons".to_string(),
        Value::Array(reasons.into_iter().map(Value::from).collect()),
    );
    out.insert("stock".to_string(), Value::Object(stock_v));
    out.insert(
        "intersection".to_string(),
        Value::Object(inter.summary_dict()),
    );
    out.insert("difference".to_string(), Value::Object(diff.summary_dict()));
    out.insert("identity_deficit_mm3".to_string(), Value::from(identity));
    out.insert("overlap_mm3".to_string(), overlap_mm3);
    out.insert(
        "remaining_volume_established".to_string(),
        Value::from(status == "resolved"),
    );
    Ok(out)
}

// py: lathe_cam/volume_check.py::sequential_cuts @ 77af0bf82d39
pub fn sequential_cuts(
    stock: &TopoDS_Shape,
    tools: &[&TopoDS_Shape],
) -> ScResult<SequentialCutsResult> {
    let mut remaining = stock.clone();
    let mut steps: Vec<JsonMap<String, Value>> = Vec::new();
    let mut prev = vol_f64(&measure_volume(Some(stock))?, "abs_mm3");
    let mut reasons: Vec<String> = Vec::new();
    for (index, tool) in tools.iter().enumerate() {
        let result = boolean_op("cut", &remaining, &[tool], true, false, None)?;
        let mut step = JsonMap::new();
        step.insert("index".to_string(), Value::from(index as i64));
        step.insert("status".to_string(), Value::from(result.status.as_str()));
        step.insert(
            "reasons".to_string(),
            Value::Array(result.reasons.iter().cloned().map(Value::from).collect()),
        );
        step.insert(
            "alerts".to_string(),
            Value::Array(result.alerts.iter().cloned().map(Value::from).collect()),
        );
        step.insert(
            "volume".to_string(),
            result
                .volume
                .clone()
                .map(Value::Object)
                .unwrap_or(Value::Null),
        );
        if result.status != "resolved" {
            let rs = if result.reasons.is_empty() {
                vec!["unresolved".to_string()]
            } else {
                result.reasons
            };
            for r in rs {
                reasons.push(format!("step{index}_{r}"));
            }
            steps.push(step);
            return Ok(SequentialCutsResult {
                status: "unresolved".to_string(),
                reasons,
                steps,
                remaining_volume_established: false,
                final_abs_mm3: None,
                _remaining_shape: None,
            });
        }
        let now = result
            .volume
            .as_ref()
            .map(|v| vol_f64(v, "abs_mm3"))
            .unwrap_or(0.0);
        if now > prev + ACCEPTANCE_MM3 {
            reasons.push(format!("step{index}_remaining_increased"));
            step.insert("remaining_increased".to_string(), Value::from(true));
            steps.push(step);
            return Ok(SequentialCutsResult {
                status: "unresolved".to_string(),
                reasons,
                steps,
                remaining_volume_established: false,
                final_abs_mm3: None,
                _remaining_shape: None,
            });
        }
        step.insert("remaining_increased".to_string(), Value::from(false));
        steps.push(step);
        remaining = result.shape.unwrap_or_else(TopoDS_Shape::new);
        prev = now;
    }
    Ok(SequentialCutsResult {
        status: "resolved".to_string(),
        reasons: Vec::new(),
        steps,
        remaining_volume_established: true,
        final_abs_mm3: Some(prev),
        _remaining_shape: Some(remaining),
    })
}

// py: lathe_cam/volume_check.py::fuse_then_cut @ 4f49ed2273ef
pub fn fuse_then_cut(
    stock: &TopoDS_Shape,
    tools: &[&TopoDS_Shape],
) -> ScResult<JsonMap<String, Value>> {
    if tools.is_empty() {
        return Err(ScError::IndexError("tools must not be empty".to_string()));
    }
    let mut combined = tools[0].clone();
    for (offset, tool) in tools[1..].iter().enumerate() {
        let index = offset + 1;
        let fused = boolean_op("fuse", &combined, &[tool], true, false, None)?;
        if fused.status != "resolved" {
            let rs = if fused.reasons.is_empty() {
                vec!["unresolved".to_string()]
            } else {
                fused.reasons
            };
            let mut out = JsonMap::new();
            out.insert("status".to_string(), Value::from("unresolved"));
            out.insert(
                "reasons".to_string(),
                Value::Array(
                    rs.into_iter()
                        .map(|r| Value::from(format!("fuse{index}_{r}")))
                        .collect(),
                ),
            );
            out.insert(
                "remaining_volume_established".to_string(),
                Value::from(false),
            );
            out.insert("final_abs_mm3".to_string(), Value::Null);
            return Ok(out);
        }
        combined = fused.shape.unwrap_or_else(TopoDS_Shape::new);
    }
    let cut = boolean_op("cut", stock, &[&combined], true, false, None)?;
    if cut.status != "resolved" {
        let rs = if cut.reasons.is_empty() {
            vec!["unresolved".to_string()]
        } else {
            cut.reasons
        };
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::from("unresolved"));
        out.insert(
            "reasons".to_string(),
            Value::Array(
                rs.into_iter()
                    .map(|r| Value::from(format!("fuse_cut_{r}")))
                    .collect(),
            ),
        );
        out.insert(
            "remaining_volume_established".to_string(),
            Value::from(false),
        );
        out.insert("final_abs_mm3".to_string(), Value::Null);
        return Ok(out);
    }
    let final_abs = cut
        .volume
        .as_ref()
        .map(|v| vol_f64(v, "abs_mm3"))
        .unwrap_or(0.0);
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::from("resolved"));
    out.insert("reasons".to_string(), Value::Array(Vec::new()));
    out.insert(
        "remaining_volume_established".to_string(),
        Value::from(true),
    );
    out.insert("final_abs_mm3".to_string(), Value::from(final_abs));
    out.insert(
        "volume".to_string(),
        cut.volume.map(Value::Object).unwrap_or(Value::Null),
    );
    Ok(out)
}

// py: lathe_cam/volume_check.py::compare_sequential_and_fuse @ 592d328633f4
pub fn compare_sequential_and_fuse(
    stock: &TopoDS_Shape,
    tools: &[&TopoDS_Shape],
) -> ScResult<JsonMap<String, Value>> {
    let sequential = sequential_cuts(stock, tools)?;
    let combined = fuse_then_cut(stock, tools)?;
    let mut reasons: Vec<String> = Vec::new();
    if sequential.status != "resolved" {
        for r in &sequential.reasons {
            reasons.push(format!("sequential_{r}"));
        }
    }
    if combined.get("status").and_then(Value::as_str) != Some("resolved") {
        if let Some(rs) = combined.get("reasons").and_then(Value::as_array) {
            for r in rs {
                if let Some(s) = r.as_str() {
                    reasons.push(format!("fuse_{s}"));
                }
            }
        }
    }
    if sequential.status == "resolved"
        && combined.get("status").and_then(Value::as_str) == Some("resolved")
    {
        let comb_final = vol_f64(&combined, "final_abs_mm3");
        let first_step_abs = sequential
            .steps
            .first()
            .and_then(|s| s.get("volume"))
            .and_then(Value::as_object)
            .map(|v| vol_f64(v, "abs_mm3"))
            .unwrap_or(0.0);
        if comb_final > first_step_abs + ACCEPTANCE_MM3 {
            reasons.push("fuse_remaining_exceeds_first_individual_cut".to_string());
        }
        let seq_final = sequential.final_abs_mm3.unwrap_or(0.0);
        if (comb_final - seq_final).abs() > ACCEPTANCE_MM3 {
            reasons.push("fuse_and_sequential_disagree".to_string());
        }
    }
    let status = if reasons.is_empty() {
        "resolved"
    } else {
        "unresolved"
    };
    let mut out = JsonMap::new();
    out.insert("status".to_string(), Value::from(status));
    out.insert(
        "reasons".to_string(),
        Value::Array(reasons.into_iter().map(Value::from).collect()),
    );
    out.insert(
        "sequential".to_string(),
        Value::Object(sequential.to_dict()),
    );
    out.insert("fuse_then_cut".to_string(), Value::Object(combined));
    out.insert(
        "remaining_volume_established".to_string(),
        Value::from(status == "resolved"),
    );
    Ok(out)
}
