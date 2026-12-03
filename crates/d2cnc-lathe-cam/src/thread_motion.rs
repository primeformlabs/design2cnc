//! Geometry-derived synchronized teaching motion; no controller/tolerance approval.
//! Ported 1:1 from `lathe_cam/thread_motion.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use d2cnc_classifier::models::StepGeometry;
use sc_np::{np_linspace, np_max, np_min};
use sc_py::{py_ceil, JsonMap, ScError, ScResult, Value};

use crate::helix_geometry::resolve_phase;
use crate::thread_extraction::{_Sections, _groups};
use crate::thread_geometry::detect_modeled_threads;

pub const SAMPLING_SHRUNK_DIAGNOSTIC_BASELINE: &str = "sampling_shrunk_diagnostic_baseline";
pub const DECLARED_DEVELOPMENT: &str = "declared_development";

// py: lathe_cam/thread_motion.py::geometry_parameters @ 9077a98f641a
pub fn geometry_parameters(
    geometry: &StepGeometry,
    region: &JsonMap<String, Value>,
    phase_sampling_steps: i64,
) -> ScResult<JsonMap<String, Value>> {
    let mut v = region
        .get("teaching_geometry_values")
        .and_then(Value::as_object)
        .cloned()
        .ok_or_else(|| ScError::KeyError("teaching_geometry_values".to_string()))?;
    let lead = v
        .get("lead_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("lead_mm".to_string()))?;
    let pitch = v
        .get("pitch_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("pitch_mm".to_string()))?;
    let starts = match v.get("starts") {
        Some(Value::Number(n)) if n.is_i64() => n.as_i64(),
        _ => None,
    };
    let Some(starts) = starts else {
        return Err(ScError::ValueError(
            "Lead must equal pitch times independently measured integer starts".to_string(),
        ));
    };
    if !(lead > 0.0 && pitch > 0.0 && starts > 0 && (lead - pitch * (starts as f64)).abs() < 0.005)
    {
        return Err(ScError::ValueError(
            "Lead must equal pitch times independently measured integer starts".to_string(),
        ));
    }
    let handedness = v
        .get("handedness")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    if handedness != "right" && handedness != "left" {
        return Err(ScError::ValueError("Unresolved handedness".to_string()));
    }
    if !(8..=10000).contains(&phase_sampling_steps) {
        return Err(ScError::ValueError(
            "Invalid phase sampling step count".to_string(),
        ));
    }
    let steps = phase_sampling_steps as usize;
    let detected = detect_modeled_threads(geometry, false)?;
    let groups = _groups(&detected);
    let reg_faces: BTreeSet<i64> = region
        .get("face_ids")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    let group = groups
        .into_iter()
        .find(|g| {
            let gf: BTreeSet<i64> = g
                .iter()
                .flat_map(|e| {
                    e.get("face_ids")
                        .and_then(Value::as_array)
                        .into_iter()
                        .flat_map(|arr| arr.iter().filter_map(Value::as_i64))
                })
                .collect();
            gf == reg_faces
        })
        .ok_or_else(|| ScError::RuntimeError("matching thread group not found".to_string()))?;
    let mut sampler = _Sections::__init__(geometry, &group)?;
    let ext = v
        .get("axial_extent_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?;
    let low = ext[0].as_f64().unwrap();
    let high = ext[1].as_f64().unwrap();
    let z = (low + high) / 2.0;
    // Recover phase directly from trimmed B-rep in the same right-handed frame.
    let mut samples: Vec<f64> = Vec::with_capacity(steps);
    let thetas = np_linspace(0.0, 2.0 * PI, steps + 1, true);
    for &theta in &thetas[..steps] {
        let Some(hit) = sampler.at(z, theta)? else {
            return Err(ScError::ValueError(
                "Thread phase cannot be established from trimmed B-rep".to_string(),
            ));
        };
        samples.push(hit.0);
    }
    let side = v
        .get("side")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let extreme = if side == "external" {
        np_min(&samples)
    } else {
        np_max(&samples)
    };
    let mask: Vec<bool> = samples
        .iter()
        .map(|&x| (x - extreme).abs() < 1e-5)
        .collect();
    // Pick the centre of a flat groove, including a flat crossing angular zero.
    let edges: Vec<usize> = (0..steps)
        .filter(|&i| mask[i] && !mask[(i + steps - 1) % steps])
        .collect();
    let mut plateau_counts: Vec<usize> = Vec::with_capacity(edges.len());
    for &edge in &edges {
        let mut count = 0usize;
        while count < steps && mask[(edge + count) % steps] {
            count += 1;
        }
        plateau_counts.push(count);
    }
    let signed = lead * (if handedness == "right" { 1.0 } else { -1.0 });
    let frame_u: Vec<Value> = sampler.u.iter().copied().map(Value::from).collect();
    let frame_v: Vec<Value> = sampler.v.iter().copied().map(Value::from).collect();

    if edges.len() != (starts as usize) || plateau_counts.iter().any(|&c| c < 3) {
        let phase_val = resolve_phase(
            |theta: f64| sampler.at(z, theta).ok().flatten().map(|h| h.0),
            z,
            signed,
            starts,
            &side,
            steps,
            1e-6,
        )?;
        if let Some(obj) = phase_val.as_object() {
            for (k, val) in obj {
                v.insert(k.clone(), val.clone());
            }
        }
        v.insert("measured_groove_flat_mm".to_string(), Value::from(0.0));
        v.insert("frame_u".to_string(), Value::Array(frame_u));
        v.insert("frame_v".to_string(), Value::Array(frame_v));
        v.insert("signed_lead_mm".to_string(), Value::from(signed));
        return Ok(v);
    }

    let mut widths: Vec<f64> = Vec::with_capacity(edges.len());
    let mut centres: Vec<f64> = Vec::with_capacity(edges.len());
    for &i in &edges {
        let mut count = 0usize;
        while count < steps && mask[(i + count) % steps] {
            count += 1;
        }
        widths.push((count as f64) / (steps as f64) * lead);
        centres.push(((i as f64) + ((count - 1) as f64) / 2.0) / (steps as f64) * 2.0 * PI);
    }
    let mean_width = widths.iter().sum::<f64>() / (widths.len() as f64);
    v.insert(
        "phase_z_mm".to_string(),
        Value::from(z - signed * centres[0] / (2.0 * PI)),
    );
    v.insert(
        "phase_uncertainty_mm".to_string(),
        Value::from(lead / (steps as f64)),
    );
    v.insert(
        "phase_sampling_steps".to_string(),
        Value::from(steps as i64),
    );
    v.insert(
        "measured_groove_flat_mm".to_string(),
        Value::from(mean_width),
    );
    v.insert("frame_u".to_string(), Value::Array(frame_u));
    v.insert("frame_v".to_string(), Value::Array(frame_v));
    v.insert("signed_lead_mm".to_string(), Value::from(signed));
    Ok(v)
}

// py: lathe_cam/thread_motion.py::_insert_polygon @ 4804b7e7d93b
pub fn _insert_polygon(v: &JsonMap<String, Value>, flat: f64) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let side = v.get("side").and_then(Value::as_str).unwrap_or("");
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let major = v["major_diameter_mm"].as_f64().unwrap();
    let minor = v["minor_diameter_mm"].as_f64().unwrap();
    let angle = v["flank_angle_deg"].as_f64().unwrap();
    let height = (major - minor) / 2.0 + 0.5;
    let width = flat / 2.0 + height * (angle / 2.0).to_radians().tan();
    let profile = vec![
        [-flat / 2.0, 0.0],
        [flat / 2.0, 0.0],
        [width, sign * height],
        [-width, sign * height],
    ];
    let holder = vec![
        [width + 0.2, sign * height],
        [width + 5.0, sign * height],
        [width + 5.0, sign * (height + 2.0)],
        [width + 0.2, sign * (height + 2.0)],
    ];
    (profile, holder)
}

// py: lathe_cam/thread_motion.py::synthetic_tool @ f8e9a2d2e95d
pub fn synthetic_tool(
    v: &JsonMap<String, Value>,
    construction: Option<&str>,
    tip_flat_mm: Option<f64>,
) -> ScResult<JsonMap<String, Value>> {
    // Development cutter. Default remains the sampling-shrunk diagnostic baseline.
    let construction = construction.unwrap_or(if tip_flat_mm.is_none() {
        SAMPLING_SHRUNK_DIAGNOSTIC_BASELINE
    } else {
        DECLARED_DEVELOPMENT
    });
    let (flat, scope) = if construction == SAMPLING_SHRUNK_DIAGNOSTIC_BASELINE {
        if tip_flat_mm.is_some() {
            return Err(ScError::ValueError(
                "Sampling-shrunk diagnostic baseline does not take a declared tip_flat_mm"
                    .to_string(),
            ));
        }
        let mgf = v["measured_groove_flat_mm"].as_f64().unwrap();
        let pu = v["phase_uncertainty_mm"].as_f64().unwrap();
        (
            (0.01_f64).max(mgf - 2.0 * pu),
            "Synthetic sampling-shrunk diagnostic baseline: tip flat is measured_groove_flat minus 2*phase_uncertainty. Not a physical insert and not installed-tool feasibility.",
        )
    } else if construction == DECLARED_DEVELOPMENT {
        let Some(f) = tip_flat_mm else {
            return Err(ScError::ValueError(
                "declared_development requires an explicit tip_flat_mm".to_string(),
            ));
        };
        if !f.is_finite() || f < 0.01 {
            return Err(ScError::ValueError(
                "Invalid declared development tip flat".to_string(),
            ));
        }
        (
            f,
            "Declared development cutter polygon; tip_flat_mm is explicit. phase_uncertainty and sweep error are stored separately. Not 16ER-AG60 and not installed-tool feasibility.",
        )
    } else {
        return Err(ScError::ValueError(
            "Unknown cutter construction".to_string(),
        ));
    };

    let (profile, holder) = _insert_polygon(v, flat);
    let side = v["side"].as_str().unwrap_or("");
    let to_val_poly = |pts: Vec<[f64; 2]>| -> Value {
        Value::Array(
            pts.into_iter()
                .map(|p| Value::Array(vec![Value::from(p[0]), Value::from(p[1])]))
                .collect(),
        )
    };
    let mut out = JsonMap::new();
    out.insert(
        "assembly_id".to_string(),
        Value::String(format!("development_{side}")),
    );
    out.insert(
        "basis".to_string(),
        Value::String("synthetic_geometry_tool".to_string()),
    );
    out.insert("inventory_approved".to_string(), Value::Bool(false));
    out.insert("side".to_string(), Value::String(side.to_string()));
    out.insert("angle_deg".to_string(), v["flank_angle_deg"].clone());
    out.insert(
        "pitch_range_mm".to_string(),
        Value::Array(vec![v["pitch_mm"].clone(), v["pitch_mm"].clone()]),
    );
    out.insert("min_bore_mm".to_string(), Value::from(0.0));
    out.insert("profile_zr_mm".to_string(), to_val_poly(profile));
    out.insert("holder_zr_mm".to_string(), to_val_poly(holder));
    out.insert(
        "construction".to_string(),
        Value::String(construction.to_string()),
    );
    out.insert("declared_tip_flat_mm".to_string(), Value::from(flat));
    out.insert(
        "measurement_uncertainty_mm".to_string(),
        Value::from(v["phase_uncertainty_mm"].as_f64().unwrap()),
    );
    out.insert(
        "phase_sampling_steps".to_string(),
        Value::from(
            v.get("phase_sampling_steps")
                .and_then(Value::as_i64)
                .unwrap_or(720),
        ),
    );
    out.insert("profile_error_mm".to_string(), Value::from(0.0));
    out.insert("physical_evidence".to_string(), Value::Bool(false));
    out.insert(
        "insert_label_establishes_geometry".to_string(),
        Value::Bool(false),
    );
    out.insert("scope".to_string(), Value::String(scope.to_string()));
    Ok(out)
}

fn parse_poly2(v: &Value) -> ScResult<Vec<[f64; 2]>> {
    let Some(arr) = v.as_array() else {
        return Err(ScError::ValueError(
            "Invalid finite tool envelope".to_string(),
        ));
    };
    let mut out = Vec::with_capacity(arr.len());
    for pt in arr {
        let Some(p) = pt.as_array() else {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        };
        if p.len() != 2 {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        }
        let (Some(x), Some(y)) = (p[0].as_f64(), p[1].as_f64()) else {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        };
        if !x.is_finite() || !y.is_finite() {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        }
        out.push([x, y]);
    }
    Ok(out)
}

// py: lathe_cam/thread_motion.py::validate_tool @ 7208e2c28a01
pub fn validate_tool(
    tool: &JsonMap<String, Value>,
    v: &JsonMap<String, Value>,
    stock_bore_mm: f64,
) -> ScResult<()> {
    if !matches!(
        tool.get("basis").and_then(Value::as_str),
        Some("synthetic_geometry_tool" | "declared_inventory_envelope")
    ) {
        return Err(ScError::ValueError(
            "Explicit cutter and holder geometry is required".to_string(),
        ));
    }
    let angle_deg = tool
        .get("angle_deg")
        .and_then(Value::as_f64)
        .unwrap_or(f64::NAN);
    if !angle_deg.is_finite() || !(0.0 < angle_deg && angle_deg < 180.0) {
        return Err(ScError::ValueError(
            "Invalid finite tool flank angle".to_string(),
        ));
    }
    let min_bore = tool
        .get("min_bore_mm")
        .and_then(Value::as_f64)
        .unwrap_or(f64::NAN);
    if !min_bore.is_finite() || min_bore < 0.0 {
        return Err(ScError::ValueError(
            "Invalid finite tool minimum bore".to_string(),
        ));
    }
    let v_side = v.get("side").and_then(Value::as_str).unwrap_or("");
    let v_angle = v["flank_angle_deg"].as_f64().unwrap();
    if tool.get("side").and_then(Value::as_str) != Some(v_side) || (angle_deg - v_angle).abs() > 0.5
    {
        return Err(ScError::ValueError(
            "Incompatible thread tool side or flank angle".to_string(),
        ));
    }
    let pitch_range = tool
        .get("pitch_range_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("pitch_range_mm".to_string()))?;
    let v_pitch = v["pitch_mm"].as_f64().unwrap();
    if !(pitch_range[0].as_f64().unwrap() <= v_pitch && v_pitch <= pitch_range[1].as_f64().unwrap())
    {
        return Err(ScError::ValueError(
            "Thread pitch outside tool range".to_string(),
        ));
    }
    if v_side == "internal" && stock_bore_mm < min_bore {
        return Err(ScError::ValueError(
            "Actual entry bore is below the tool minimum; restriction retained".to_string(),
        ));
    }
    for key in ["profile_zr_mm", "holder_zr_mm"] {
        let p = parse_poly2(
            tool.get(key)
                .ok_or_else(|| ScError::KeyError(key.to_string()))?,
        )?;
        if p.len() < 3 {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        }
        let n = p.len();
        let mut turns = Vec::with_capacity(n);
        for i in 0..n {
            let a = p[i];
            let b = p[(i + 1) % n];
            let c = p[(i + 2) % n];
            turns.push((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]));
        }
        if !(turns.iter().all(|&x| x > 1e-10) || turns.iter().all(|&x| x < -1e-10)) {
            return Err(ScError::ValueError(
                "Tool envelope must be a nondegenerate convex polygon".to_string(),
            ));
        }
    }
    let p = parse_poly2(&tool["profile_zr_mm"])?;
    let sign = if v_side == "external" { 1.0 } else { -1.0 };
    let height = p
        .iter()
        .map(|pt| sign * pt[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let min_sr = p
        .iter()
        .map(|pt| sign * pt[1])
        .fold(f64::INFINITY, f64::min);
    let min_abs_r = p.iter().map(|pt| pt[1].abs()).fold(f64::INFINITY, f64::min);
    let symmetric = p.iter().all(|pt| {
        p.iter()
            .any(|q| (pt[0] + q[0]).abs() < 1e-8 && (pt[1] - q[1]).abs() < 1e-8)
    });
    if min_sr < -1e-8 || min_abs_r > 1e-8 || height <= 0.0 || !symmetric {
        return Err(ScError::ValueError(
            "Thread tip must have symmetric flank angles and the declared radial orientation"
                .to_string(),
        ));
    }
    let mut flanks: Vec<f64> = Vec::new();
    let n = p.len();
    for i in 0..n {
        let a = p[i];
        let b = p[(i + 1) % n];
        let dz = b[0] - a[0];
        let dr = b[1] - a[1];
        if dr.abs() >= height * 0.25 && dz.abs() > 1e-10 {
            let measured = 2.0 * dz.abs().atan2(dr.abs()).to_degrees();
            if (measured - angle_deg).abs() <= 0.5 {
                flanks.push(dz * dr);
            }
        }
    }
    if !(flanks.iter().any(|&x| x < 0.0) && flanks.iter().any(|&x| x > 0.0)) {
        return Err(ScError::ValueError(
            "Cutting polygon flank angle disagrees with declared tool".to_string(),
        ));
    }
    let error = tool
        .get("profile_error_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    if !error.is_finite() || error < 0.0 {
        return Err(ScError::ValueError(
            "Invalid finite cutter profile error bound".to_string(),
        ));
    }
    Ok(())
}

// py: lathe_cam/thread_motion.py::plan @ ee37e38810dd
#[allow(clippy::too_many_arguments)]
pub fn plan(
    v: &JsonMap<String, Value>,
    tool: &JsonMap<String, Value>,
    start_radius_mm: f64,
    radial_step_mm: f64,
    allowance_mm: f64,
    clearance_mm: f64,
    entry_strategy: &str,
) -> ScResult<JsonMap<String, Value>> {
    if ![radial_step_mm, allowance_mm, clearance_mm, start_radius_mm]
        .iter()
        .all(|x| x.is_finite())
    {
        return Err(ScError::ValueError(
            "Threading allowances and start radius must be finite numbers".to_string(),
        ));
    }
    if radial_step_mm <= 0.0 || allowance_mm < 0.0 || clearance_mm <= 0.0 {
        return Err(ScError::ValueError(
            "Invalid threading allowances".to_string(),
        ));
    }
    let side = v.get("side").and_then(Value::as_str).unwrap_or("");
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let major = v["major_diameter_mm"].as_f64().unwrap();
    let minor = v["minor_diameter_mm"].as_f64().unwrap();
    let root = (if sign == 1.0 { minor } else { major }) / 2.0;
    let crest = (if sign == 1.0 { major } else { minor }) / 2.0;
    if sign * (start_radius_mm - crest) > allowance_mm + 0.05 {
        return Err(ScError::ValueError(
            "Actual replayed stock is not a thread blank; verified local OD profiling / bore preparation is required before synchronized threading"
                .to_string(),
        ));
    }
    let final_r = root + sign * allowance_mm;
    let depth = sign * (start_radius_mm - final_r);
    if depth <= 0.0 {
        return Err(ScError::ValueError(
            "No radial threading material".to_string(),
        ));
    }
    let count = py_ceil(depth / radial_step_mm)?;
    let starts = v["starts"].as_i64().unwrap();
    if count > 64 || count * starts > 256 {
        return Err(ScError::ValueError(
            "Thread blank requires excessive passes; add verified pre-thread profiling".to_string(),
        ));
    }
    let ext = v["axial_extent_mm"].as_array().unwrap();
    let (low, high) = (ext[0].as_f64().unwrap(), ext[1].as_f64().unwrap());
    let lead = v["signed_lead_mm"].as_f64().unwrap();
    let prof = parse_poly2(&tool["profile_zr_mm"])?;
    let half = prof.iter().map(|p| p[0].abs()).fold(0.0_f64, f64::max);
    let mut entry = low - lead.abs().max(half + clearance_mm);
    let mut exit_z = high + lead.abs().max(half + clearance_mm);
    let mut cut_start = entry;
    let mut cut_end = high;
    let mut entry_mode = "rapid";
    let mut strategy = entry_strategy;
    // An internal bore is material. Reaching depth before the groove cuts that
    // bore. Enter on a synchronized ramp inside the modeled interval instead.
    if strategy == "outside" && sign < 0.0 {
        let ramp_entry = low + half + 1e-4;
        let ramp_exit = high - half - 1e-4;
        if ramp_exit - lead.abs() > ramp_entry + lead.abs() {
            strategy = "interior_ramp";
        }
    }
    if strategy == "interior_ramp" {
        entry = low + half + 1e-4;
        exit_z = high - half - 1e-4;
        cut_start = entry + lead.abs();
        cut_end = exit_z - lead.abs();
        if cut_end <= cut_start {
            return Err(ScError::ValueError(
                "Insufficient modeled length for protected interior entry and pullout".to_string(),
            ));
        }
        entry_mode = "synchronized";
    } else if strategy == "high_end_interior_pullout" {
        // Enter through the high-Z opening and retract before the low-end
        // termination. Reversing axial travel also reverses spindle travel;
        // this remains an explicit teaching dialect, not installed-tool approval.
        entry = high + lead.abs().max(half + clearance_mm);
        exit_z = low + half + 1e-4;
        cut_start = entry;
        cut_end = exit_z + lead.abs();
        if cut_end >= high {
            return Err(ScError::ValueError(
                "Insufficient modeled length for high-end entry and protected pullout".to_string(),
            ));
        }
    } else if strategy != "outside" {
        return Err(ScError::ValueError(
            "Unknown thread entry strategy".to_string(),
        ));
    }

    let inward = tool
        .get("holder_zr_mm")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
        .map(|arr| {
            arr.iter()
                .filter_map(|p| p.as_array().and_then(|a| a.get(1)).and_then(Value::as_f64))
                .fold(f64::INFINITY, f64::min)
        })
        .unwrap_or(0.0);
    let minimum_return = (-inward) + 1e-4;
    let configured_return = tool.get("return_radius_mm").and_then(Value::as_f64);
    let clear = configured_return.unwrap_or(start_radius_mm + sign * clearance_mm);
    if clear + inward <= 0.0 {
        return Err(ScError::ValueError(format!(
            "Rapid tool envelope crosses spindle axis: return {clear:.6} mm is inside holder inward {inward:.6} mm; minimum return {minimum_return:.6} mm"
        )));
    }
    if sign < 0.0 && clear > start_radius_mm + 1e-9 {
        return Err(ScError::ValueError(format!(
            "Configured return {clear:.6} mm enters the bore wall at {start_radius_mm:.6} mm"
        )));
    }
    if sign > 0.0 && clear < start_radius_mm - 1e-9 {
        return Err(ScError::ValueError(format!(
            "Configured return {clear:.6} mm enters the stock at {start_radius_mm:.6} mm"
        )));
    }

    let phase_z_mm = v["phase_z_mm"].as_f64().unwrap();
    let pitch_mm = v["pitch_mm"].as_f64().unwrap();
    let mut passes: Vec<JsonMap<String, Value>> = Vec::new();
    for start in 0..starts {
        let phase = phase_z_mm + (start as f64) * pitch_mm;
        for depth_index in 0..count {
            let radius =
                start_radius_mm - sign * depth.min(((depth_index + 1) as f64) * radial_step_mm);
            let angle = |z: f64| 360.0 * (z - phase) / lead;
            // Entry reaches depth outside the target; synchronized pullout keeps
            // dz/dtheta through the last material. Whole sweeps are checked.
            let pt = |z: f64, r: f64| -> Value {
                Value::Array(vec![Value::from(z), Value::from(r), Value::from(angle(z))])
            };
            let mut pass = JsonMap::new();
            pass.insert("start_index".to_string(), Value::from(start));
            pass.insert("pass_index".to_string(), Value::from(depth_index));
            pass.insert(
                "entry_mode".to_string(),
                Value::String(entry_mode.to_string()),
            );
            pass.insert(
                "points".to_string(),
                Value::Array(vec![
                    pt(entry, clear),
                    pt(cut_start, radius),
                    pt(cut_end, radius),
                    pt(exit_z, clear),
                ]),
            );
            pass.insert("return_point".to_string(), pt(entry, clear));
            pass.insert("lead_mm".to_string(), Value::from(lead.abs()));
            pass.insert("signed_lead_mm".to_string(), Value::from(lead));
            passes.push(pass);
        }
    }
    let mut parameters = v.clone();
    parameters.insert(
        "axial_direction".to_string(),
        Value::from(if strategy == "high_end_interior_pullout" {
            -1_i64
        } else {
            1_i64
        }),
    );

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("synchronized-thread-ir/v1".to_string()),
    );
    out.insert("parameters".to_string(), Value::Object(parameters));
    out.insert("tool".to_string(), Value::Object(tool.clone()));
    out.insert(
        "passes".to_string(),
        Value::Array(passes.into_iter().map(Value::Object).collect()),
    );
    out.insert("allowance_mm".to_string(), Value::from(allowance_mm));
    out.insert(
        "scope".to_string(),
        Value::String(
            "Rough synchronized teaching passes; original STEP remains the target; no thread standard conformity"
                .to_string(),
        ),
    );
    Ok(out)
}
