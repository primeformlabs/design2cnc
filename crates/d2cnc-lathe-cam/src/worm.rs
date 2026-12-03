//! A modeled cylindrical worm on a shaft, measured from its axial sections (step-classifier#198, #217).

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::fmt;
use std::sync::OnceLock;

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_round, py_round0, py_sorted_by_key, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::hex_section::_z_range;
use crate::material_regions::extract_section_loops;

pub const VERSION: &str = "worm_measurement_v1";
// ISO 54 modules (series I and II), mm.
pub const MODULES_MM: &[f64] = &[
    0.5, 0.6, 0.7, 0.75, 0.8, 0.9, 1.0, 1.125, 1.25, 1.375, 1.5, 1.75, 2.0, 2.25, 2.5, 2.75, 3.0,
    3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 14.0, 16.0, 18.0, 20.0,
];
// The standard axial pressure angle of a ZA worm (DIN 3975): a 40 degree included form.
pub const STANDARD_AXIAL_ANGLE_DEG: f64 = 20.0;
pub const RADIUS_TOL_MM: f64 = 1e-4;
// The section extractor approximates a flank curve within about 0.02 mm (its mesh bound).
pub const STRAIGHT_TOL_MM: f64 = 0.01;
pub const ANGLE_TOL_DEG: f64 = 0.05;
pub const PITCH_TOL_MM: f64 = 0.005;
pub const SECTION_ANGLES: [f64; 3] = [0.0, 2.0 * PI / 3.0, 4.0 * PI / 3.0];

// The engine's lowest threading spindle speed (thread_cycle.plan_g76).
pub const MIN_THREAD_RPM: i64 = 50;

/// Optional hook wired by `thread_cycle::machine_spindle_max_rpm`.
pub type MachineSpindleMaxRpmFn = fn(&JsonMap<String, Value>) -> ScResult<f64>;

static MACHINE_SPINDLE_MAX_RPM: OnceLock<MachineSpindleMaxRpmFn> = OnceLock::new();

pub fn register_machine_spindle_max_rpm(func: MachineSpindleMaxRpmFn) {
    let _ = MACHINE_SPINDLE_MAX_RPM.set(func);
}

fn fallback_machine_spindle_max_rpm(machine: &JsonMap<String, Value>) -> ScResult<f64> {
    let envelope = machine.get("envelope").and_then(Value::as_object);
    let spindle = machine.get("spindle").and_then(Value::as_object);
    let main = machine
        .get("spindles")
        .and_then(Value::as_object)
        .and_then(|s| s.get("main"))
        .and_then(Value::as_object);
    let sources = [
        (envelope, "max_spindle_rpm", "machine max_spindle_rpm"),
        (spindle, "max_rpm", "machine max_rpm"),
        (main, "max_rpm", "machine max_rpm"),
    ];
    let mut limits: Vec<f64> = Vec::new();
    for (row, key, label) in sources {
        if let Some(val) = row.and_then(|m| m.get(key)) {
            let num = opt_f64(Some(val));
            let Some(v) = num.filter(|&x| x.is_finite() && x > 0.0) else {
                return Err(ScError::ValueError(format!(
                    "{label} must be finite and positive"
                )));
            };
            limits.push(v);
        }
    }
    if limits.is_empty() {
        return Err(ScError::ValueError(
            "machine max rpm must be finite and positive".to_string(),
        ));
    }
    Ok(limits.into_iter().fold(f64::INFINITY, f64::min))
}

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

/// The region is not a measurable worm; `reason` names the check.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NotAWorm {
    pub reason: String,
    pub message: String,
}

impl NotAWorm {
    // py: lathe_cam/worm.py::NotAWorm.__init__ @ f004beb7f075
    pub fn __init__(reason: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            reason: reason.into(),
            message: message.into(),
        }
    }
}

impl fmt::Display for NotAWorm {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for NotAWorm {}

impl From<NotAWorm> for ScError {
    fn from(value: NotAWorm) -> Self {
        ScError::ValueError(value.message)
    }
}

#[derive(Debug, Clone)]
pub enum WormError {
    NotAWorm(NotAWorm),
    Sc(ScError),
}

impl fmt::Display for WormError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            WormError::NotAWorm(e) => write!(f, "{e}"),
            WormError::Sc(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for WormError {}

impl From<NotAWorm> for WormError {
    fn from(e: NotAWorm) -> Self {
        WormError::NotAWorm(e)
    }
}

impl From<ScError> for WormError {
    fn from(e: ScError) -> Self {
        WormError::Sc(e)
    }
}

// py: lathe_cam/worm.py::_fit @ 0c264df2e846
pub fn _fit(points: &[(f64, f64)]) -> (f64, f64, f64) {
    // z = a + b r by least squares: (a, b, largest residual).
    let n = points.len() as f64;
    let mr = points.iter().map(|p| p.1).sum::<f64>() / n;
    let mz = points.iter().map(|p| p.0).sum::<f64>() / n;
    let srr: f64 = points.iter().map(|p| (p.1 - mr) * (p.1 - mr)).sum();
    let b = points.iter().map(|p| (p.1 - mr) * (p.0 - mz)).sum::<f64>() / srr;
    let a = mz - b * mr;
    let residual = points
        .iter()
        .map(|p| (p.0 - a - b * p.1).abs())
        .fold(0.0_f64, f64::max);
    (a, b, residual)
}

// py: lathe_cam/worm.py::_section_rows @ d64cc1c76c62
pub fn _section_rows(
    geometry: &StepGeometry,
    faces: &BTreeSet<i64>,
    angle: f64,
) -> ScResult<(Vec<(f64, f64, f64)>, Vec<Vec<(f64, f64)>>)> {
    let model = extract_section_loops(
        geometry,
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        Some((angle.cos(), angle.sin(), 0.0)),
        None,
    )?;
    let mut lines: Vec<(f64, f64, f64)> = Vec::new();
    let mut flanks: Vec<Vec<(f64, f64)>> = Vec::new();
    for lp in &model.loops {
        let Some(edges) = lp.get("edges").and_then(Value::as_array) else {
            continue;
        };
        for edge_val in edges {
            let Some(edge) = edge_val.as_object() else {
                continue;
            };
            let ids: BTreeSet<i64> = edge
                .get("face_ids")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_i64)
                .collect();
            if ids.is_empty() || !ids.is_subset(faces) {
                continue;
            }
            let points: Vec<(f64, f64)> = edge
                .get("points_zr")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(|p| {
                    let a = p.as_array()?;
                    Some((opt_f64(a.first())?, opt_f64(a.get(1))?))
                })
                .collect();
            if points.is_empty() {
                continue;
            }
            let min_r = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let max_r = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            if max_r - min_r <= RADIUS_TOL_MM {
                let mean_r = points.iter().map(|p| p.1).sum::<f64>() / points.len() as f64;
                let min_z = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_z = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                lines.push((mean_r, min_z, max_z));
            } else {
                flanks.push(points);
            }
        }
    }
    Ok((lines, flanks))
}

// py: lathe_cam/worm.py::measure_worm @ 66540d74150e
pub fn measure_worm(
    geometry: &StepGeometry,
    region: &JsonMap<String, Value>,
) -> Result<JsonMap<String, Value>, WormError> {
    let props = region
        .get("properties")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("properties".to_string()))?;
    let prop_val = |k: &str| {
        props
            .get(k)
            .and_then(Value::as_object)
            .and_then(|m| m.get("value"))
    };
    let lead_opt = opt_f64(prop_val("lead_mm")).filter(|&v| v != 0.0);
    let hand = prop_val("handedness").and_then(Value::as_str);
    let side = prop_val("side").and_then(Value::as_str);
    let (Some(lead), Some(hand), Some("external")) = (
        lead_opt,
        hand.filter(|&h| h == "left" || h == "right"),
        side,
    ) else {
        return Err(NotAWorm::__init__(
            "worm_side_hand_or_lead_unresolved",
            "The worm side, hand or lead is unresolved.",
        )
        .into());
    };

    let faces: BTreeSet<i64> = region
        .get("face_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .collect();
    let source_face_ids: Vec<i64> = region
        .get("source_face_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .collect();
    let (low, high) = _z_range(geometry, &source_face_ids)?;

    let mut tips: Vec<f64> = Vec::new();
    let mut roots: Vec<f64> = Vec::new();
    let mut angles: Vec<f64> = Vec::new();
    let mut residuals: Vec<f64> = Vec::new();
    let mut rising: Vec<(f64, f64)> = Vec::new();
    let mut crests: Vec<f64> = Vec::new();

    for angle in SECTION_ANGLES {
        let (lines, flanks) = _section_rows(geometry, &faces, angle)?;
        if lines.is_empty() || flanks.len() < 4 {
            return Err(NotAWorm::__init__(
                "worm_section_unresolved",
                "An axial section shows no complete worm tooth.",
            )
            .into());
        }
        let tip = lines
            .iter()
            .map(|&(r, _, _)| r)
            .fold(f64::NEG_INFINITY, f64::max);
        let root = lines
            .iter()
            .map(|&(r, _, _)| r)
            .fold(f64::INFINITY, f64::min);
        if lines
            .iter()
            .any(|&(r, _, _)| (r - tip).abs().min((r - root).abs()) > RADIUS_TOL_MM)
            || tip - root < 1e-3
        {
            return Err(NotAWorm::__init__(
                "worm_cylinders_vary",
                "The worm crest and root are not two cylinders.",
            )
            .into());
        }
        tips.push(tip);
        roots.push(root);
        for points in &flanks {
            let z_min = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let z_max = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            if z_min < low + lead || z_max > high - lead {
                continue;
            }
            let r_min = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let r_max = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let (a, b, residual) = _fit(points);
            residuals.push(residual);
            angles.push(b.abs().atan().to_degrees());
            if r_min <= root + RADIUS_TOL_MM && r_max >= tip - RADIUS_TOL_MM && b < 0.0 {
                rising.push((angle, a + b * (tip + root) / 2.0));
            }
        }
        for &(r, z0, z1) in &lines {
            if (r - tip).abs() <= RADIUS_TOL_MM && z0 >= low + lead && z1 <= high - lead {
                crests.push(z1 - z0);
            }
        }
    }

    let tip = tips.iter().sum::<f64>() / tips.len() as f64;
    let root = roots.iter().sum::<f64>() / roots.len() as f64;
    let tip_span = tips.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - tips.iter().copied().fold(f64::INFINITY, f64::min);
    let root_span = roots.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - roots.iter().copied().fold(f64::INFINITY, f64::min);
    if tip_span > RADIUS_TOL_MM || root_span > RADIUS_TOL_MM {
        return Err(NotAWorm::__init__(
            "worm_cylinders_vary",
            "The worm crest or root differs between axial sections.",
        )
        .into());
    }
    if residuals.is_empty() {
        return Err(NotAWorm::__init__(
            "worm_section_unresolved",
            "The worm has no complete tooth one lead inside its ends.",
        )
        .into());
    }
    let max_res = residuals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if max_res > STRAIGHT_TOL_MM {
        return Err(NotAWorm::__init__(
            "worm_flank_not_straight",
            format!("A worm flank is {max_res:.4} mm from a straight line in the axial section."),
        )
        .into());
    }
    let flank = angles.iter().sum::<f64>() / angles.len() as f64;
    let angle_span = angles.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - angles.iter().copied().fold(f64::INFINITY, f64::min);
    if angle_span > 2.0 * ANGLE_TOL_DEG {
        return Err(NotAWorm::__init__(
            "worm_flank_angles_differ",
            "The worm flanks have different angles in the axial section.",
        )
        .into());
    }

    let mut pitches: Vec<f64> = Vec::new();
    for angle in SECTION_ANGLES {
        let zs = py_sorted_by_key(
            rising.iter().filter(|&&(a, _)| a == angle).map(|&(_, z)| z),
            |&z| PyFloat(z),
            false,
        );
        for w in zs.windows(2) {
            pitches.push(w[1] - w[0]);
        }
    }
    let pitch_span = if pitches.is_empty() {
        f64::INFINITY
    } else {
        pitches.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            - pitches.iter().copied().fold(f64::INFINITY, f64::min)
    };
    if pitches.is_empty() || pitch_span > 2.0 * PITCH_TOL_MM {
        return Err(NotAWorm::__init__(
            "worm_pitch_varies",
            "The axial pitch of the worm teeth is not constant.",
        )
        .into());
    }
    let pitch_mean = pitches.iter().sum::<f64>() / pitches.len() as f64;
    let starts = py_round0(lead / pitch_mean).map_err(WormError::Sc)?;
    if starts < 1 || (lead - (starts as f64) * pitch_mean).abs() > PITCH_TOL_MM * (starts as f64) {
        return Err(NotAWorm::__init__(
            "worm_starts_unresolved",
            "The lead is not a whole number of axial pitches.",
        )
        .into());
    }
    let pitch = lead / (starts as f64);
    let module = pitch / PI;
    let mut standard = MODULES_MM[0];
    let mut best_diff = (standard - module).abs();
    for &m in &MODULES_MM[1..] {
        let diff = (m - module).abs();
        if diff < best_diff {
            best_diff = diff;
            standard = m;
        }
    }
    if (standard - module).abs() > 1e-3 {
        return Err(NotAWorm::__init__(
            "worm_module_not_standard",
            format!("The axial module {module:.4} mm is not an ISO 54 module."),
        )
        .into());
    }

    let crest = if crests.is_empty() {
        None
    } else {
        Some(crests.iter().sum::<f64>() / crests.len() as f64)
    };
    let pitch_diameter = 2.0 * tip - 2.0 * standard;
    let slope = flank.to_radians().tan();

    let mut out = JsonMap::new();
    out.insert("version".to_string(), Value::String(VERSION.to_string()));
    out.insert("form".to_string(), Value::String("worm_za".to_string()));
    out.insert("side".to_string(), Value::String("od".to_string()));
    out.insert("hand".to_string(), Value::String(hand.to_string()));
    out.insert("module_mm".to_string(), Value::from(standard));
    out.insert(
        "measured_module_mm".to_string(),
        Value::from(py_round(module, 6)),
    );
    out.insert("lead_mm".to_string(), Value::from(py_round(lead, 6)));
    out.insert(
        "axial_pitch_mm".to_string(),
        Value::from(py_round(pitch, 6)),
    );
    out.insert("starts".to_string(), Value::from(starts));
    out.insert(
        "tip_diameter_mm".to_string(),
        Value::from(py_round(2.0 * tip, 6)),
    );
    out.insert(
        "root_diameter_mm".to_string(),
        Value::from(py_round(2.0 * root, 6)),
    );
    out.insert(
        "pitch_diameter_mm".to_string(),
        Value::from(py_round(pitch_diameter, 6)),
    );
    out.insert(
        "pitch_diameter_basis".to_string(),
        Value::String("tip diameter - 2 x module".to_string()),
    );
    out.insert(
        "whole_depth_mm".to_string(),
        Value::from(py_round(tip - root, 6)),
    );
    out.insert(
        "axial_flank_angle_deg".to_string(),
        Value::from(py_round(flank, 4)),
    );
    out.insert(
        "included_angle_deg".to_string(),
        Value::from(py_round(2.0 * flank, 4)),
    );
    out.insert(
        "standard_axial_flank_angle_deg".to_string(),
        Value::from(STANDARD_AXIAL_ANGLE_DEG),
    );
    out.insert(
        "crest_width_mm".to_string(),
        crest
            .map(|c| Value::from(py_round(c, 6)))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "axial_tooth_thickness_mm".to_string(),
        crest
            .map(|c| Value::from(py_round(c + 2.0 * standard * slope, 6)))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "lead_angle_deg".to_string(),
        Value::from(py_round(
            (lead / (PI * pitch_diameter)).atan().to_degrees(),
            4,
        )),
    );
    out.insert("z_from_mm".to_string(), Value::from(py_round(low, 6)));
    out.insert("z_to_mm".to_string(), Value::from(py_round(high, 6)));
    out.insert(
        "length_mm".to_string(),
        Value::from(py_round(high - low, 6)),
    );
    out.insert(
        "flank_straightness_mm".to_string(),
        Value::from(py_round(max_res, 6)),
    );
    out.insert(
        "method".to_string(),
        Value::String(
            "axial sections at 0, 120 and 240 degrees; straight-line flank fit".to_string(),
        ),
    );
    Ok(out)
}

// py: lathe_cam/worm.py::lathe_threading_check @ 3342849086f5
pub fn lathe_threading_check(
    machine: &JsonMap<String, Value>,
    lead_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    let spindle = machine.get("spindle").and_then(Value::as_object);
    let main = machine
        .get("spindles")
        .and_then(Value::as_object)
        .and_then(|s| s.get("main"))
        .and_then(Value::as_object);

    let mut feeds: Vec<(f64, &str)> = Vec::new();
    for (row, path) in [
        (Some(machine), "machine"),
        (spindle, "machine.spindle"),
        (main, "machine.spindles.main"),
    ] {
        if let Some(v) = row.and_then(|r| opt_f64(r.get("max_thread_feed_mm_min"))) {
            feeds.push((v, path));
        }
    }
    let (feed, feed_path) = if feeds.is_empty() {
        (3000.0, "engine default")
    } else {
        let mut best = feeds[0];
        for item in &feeds[1..] {
            if (PyFloat(item.0), item.1) < (PyFloat(best.0), best.1) {
                best = *item;
            }
        }
        best
    };

    let maximum = match MACHINE_SPINDLE_MAX_RPM.get() {
        Some(hook) => hook(machine)?,
        None => fallback_machine_spindle_max_rpm(machine)?,
    };
    let mut thread_max = maximum;
    for row in [spindle, main].into_iter().flatten() {
        if let Some(v) = opt_f64(row.get("max_thread_rpm")) {
            thread_max = thread_max.min(v);
        }
    }
    let rpm = maximum.min(thread_max).min(feed / lead_mm);

    let mut leads: Vec<f64> = Vec::new();
    for row in [Some(machine), spindle, main].into_iter().flatten() {
        if let Some(v) = opt_f64(row.get("max_thread_lead_mm")) {
            leads.push(v);
        }
    }
    let largest = if leads.is_empty() {
        None
    } else {
        Some(leads.into_iter().fold(f64::INFINITY, f64::min))
    };

    let mut reasons: Vec<Value> = Vec::new();
    if let Some(l) = largest {
        if lead_mm > l {
            reasons.push(Value::String(
                "lead_above_machine_max_thread_lead".to_string(),
            ));
        }
    }
    if rpm < MIN_THREAD_RPM as f64 {
        reasons.push(Value::String("thread_rpm_below_minimum".to_string()));
    }

    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(reasons.is_empty()));
    out.insert("reasons".to_string(), Value::Array(reasons));
    out.insert("lead_mm".to_string(), Value::from(py_round(lead_mm, 6)));
    out.insert("max_thread_feed_mm_min".to_string(), Value::from(feed));
    out.insert(
        "max_thread_feed_source".to_string(),
        Value::String(feed_path.to_string()),
    );
    out.insert(
        "max_thread_feed_basis".to_string(),
        machine
            .get("max_thread_feed_basis")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert("max_spindle_rpm".to_string(), Value::from(maximum));
    out.insert("max_rpm_at_lead".to_string(), Value::from(py_round(rpm, 3)));
    out.insert(
        "max_thread_lead_mm".to_string(),
        largest.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "cycle".to_string(),
        Value::String("G76 (Syntec 22TA, flank infeed word 30)".to_string()),
    );
    out.insert("min_thread_rpm".to_string(), Value::from(MIN_THREAD_RPM));
    Ok(out)
}
