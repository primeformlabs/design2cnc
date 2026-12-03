//! Declared-tool threading strategies; no diagnostic candidate selects verification.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_round, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_contracts::StockRef;
use crate::cam_resources::{finite_f64, ToolContract};
use crate::thread_extraction::{_Sections, _groups};
use crate::thread_geometry::detect_modeled_threads;
use crate::thread_motion::{plan as plan_native, validate_tool};
use crate::tooling::known;
use crate::turning_strategies::cutting_polygon;

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    let v = v.ok_or_else(|| ScError::KeyError("missing float".to_string()))?;
    if v.is_boolean() {
        return Err(ScError::TypeError("expected number, got bool".to_string()));
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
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

fn val_i64(v: Option<&Value>) -> ScResult<i64> {
    let v = v.ok_or_else(|| ScError::KeyError("missing int".to_string()))?;
    if v.is_boolean() {
        return Err(ScError::TypeError("expected int, got bool".to_string()));
    }
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
        .ok_or_else(|| ScError::TypeError(format!("expected int, got {v}")))
}

fn parse_poly_pairs(v: &Value) -> ScResult<Vec<(f64, f64)>> {
    let arr = v
        .as_array()
        .ok_or_else(|| ScError::TypeError("expected polygon sequence".to_string()))?;
    let mut out = Vec::with_capacity(arr.len());
    for pt in arr {
        let p = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected 2-element point".to_string()))?;
        if p.len() != 2 {
            return Err(ScError::ValueError("expected 2-element point".to_string()));
        }
        out.push((val_f64(p.first())?, val_f64(p.get(1))?));
    }
    Ok(out)
}

fn parse_pair(v: Option<&Value>) -> ScResult<(f64, f64)> {
    let arr = v
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::TypeError("expected 2-element sequence".to_string()))?;
    if arr.len() != 2 {
        return Err(ScError::ValueError(
            "expected 2-element sequence".to_string(),
        ));
    }
    Ok((val_f64(arr.first())?, val_f64(arr.get(1))?))
}

// py: lathe_cam/thread_strategies.py::plan_pass_schedule @ 366fb50270e1
pub fn plan_pass_schedule(
    depth_mm: f64,
    maximum_radial_step_mm: f64,
    minimum_chip_mm: f64,
    infeed: &str,
    spring_passes: i64,
) -> ScResult<Vec<f64>> {
    if ![depth_mm, maximum_radial_step_mm, minimum_chip_mm]
        .iter()
        .all(|&v| finite_f64(v) && v > 0.0)
    {
        return Err(ScError::ValueError(
            "explicit positive material/tool cutting limits required".to_string(),
        ));
    }
    if minimum_chip_mm > maximum_radial_step_mm || !matches!(infeed, "radial" | "constant_area") {
        return Err(ScError::ValueError(
            "unsupported infeed or chip limits".to_string(),
        ));
    }
    if !(0..=10).contains(&spring_passes) {
        return Err(ScError::ValueError("invalid spring-pass count".to_string()));
    }
    let mut depths: Vec<f64> = Vec::new();
    let mut current = 0.0_f64;
    while current < depth_mm - 1e-12 {
        let increment = if infeed == "radial" {
            maximum_radial_step_mm
        } else {
            maximum_radial_step_mm.min(minimum_chip_mm.max(
                (current * current + maximum_radial_step_mm * maximum_radial_step_mm).sqrt()
                    - current,
            ))
        };
        current = depth_mm.min(current + increment);
        depths.push(current);
        if depths.len() > 256 {
            return Err(ScError::ValueError(
                "thread pass budget exceeded".to_string(),
            ));
        }
    }
    for _ in 0..spring_passes {
        depths.push(depth_mm);
    }
    Ok(depths)
}

// py: lathe_cam/thread_strategies.py::plan_entry_exit @ 36695e1b0292
pub fn plan_entry_exit(
    parameters: &JsonMap<String, Value>,
    tool: &JsonMap<String, Value>,
    accessible_z: (f64, f64),
    clearance_mm: f64,
    direction: i64,
    policy: &str,
) -> ScResult<JsonMap<String, Value>> {
    if policy != "full_modeled_extent" || !(direction == -1 || direction == 1) {
        return Err(ScError::ValueError(
            "unsupported termination strategy".to_string(),
        ));
    }
    let (low, high) = parse_pair(parameters.get("axial_extent_mm"))?;
    let profile = parse_poly_pairs(
        tool.get("profile_zr_mm")
            .ok_or_else(|| ScError::KeyError("profile_zr_mm".to_string()))?,
    )?;
    let half = profile
        .iter()
        .map(|&(z, _)| z.abs())
        .fold(0.0_f64, f64::max);
    let signed_lead = val_f64(parameters.get("signed_lead_mm"))?;
    let margin = signed_lead.abs().max(half + clearance_mm);
    let bounds = (low - margin, high + margin);
    if accessible_z.0 > bounds.0 || accessible_z.1 < bounds.1 {
        return Err(ScError::ValueError(
            "full thread ends inaccessible; relief/regrip required".to_string(),
        ));
    }
    let mut out = JsonMap::new();
    out.insert(
        "entry_z_mm".to_string(),
        Value::from(if direction == 1 { bounds.0 } else { bounds.1 }),
    );
    out.insert(
        "exit_z_mm".to_string(),
        Value::from(if direction == 1 { bounds.1 } else { bounds.0 }),
    );
    out.insert(
        "cut_start_z_mm".to_string(),
        Value::from(if direction == 1 {
            low - half
        } else {
            high + half
        }),
    );
    out.insert(
        "cut_end_z_mm".to_string(),
        Value::from(if direction == 1 {
            high + half
        } else {
            low - half
        }),
    );
    out.insert("axial_direction".to_string(), Value::from(direction));
    out.insert(
        "termination_scope".to_string(),
        Value::String("full_modeled_extent".to_string()),
    );
    Ok(out)
}

// py: lathe_cam/thread_strategies.py::_profile_samples @ b91a8a085cdc
pub fn _profile_samples(profile: &[(f64, f64)], count: usize) -> Vec<(f64, f64)> {
    let mut samples = Vec::new();
    let n = profile.len();
    for i in 0..n {
        let left = profile[i];
        let right = profile[(i + 1) % n];
        for index in 0..count {
            let t = index as f64 / count as f64;
            samples.push((
                left.0 + (right.0 - left.0) * t,
                left.1 + (right.1 - left.1) * t,
            ));
        }
    }
    samples
}

// py: lathe_cam/thread_strategies.py::_pose_fits @ f23cfbfe9880
pub fn _pose_fits<F>(
    samples: &[(f64, f64)],
    z: f64,
    radius: f64,
    theta: f64,
    section: &mut F,
    side: &str,
) -> bool
where
    F: FnMut(f64, f64) -> Option<f64>,
{
    // True when every profile sample lies in air or on the void side of the finished section.
    for &(dz, dr) in samples {
        let Some(local) = section(z + dz, theta) else {
            continue;
        };
        let world = radius + dr;
        if side == "internal" && world > local + 1e-9 {
            return false;
        }
        if side == "external" && world < local - 1e-9 {
            return false;
        }
    }
    true
}

// py: lathe_cam/thread_strategies.py::_fitted_interval @ 60d51f22acc3
#[allow(clippy::too_many_arguments)]
pub fn _fitted_interval<F, T>(
    samples: &[(f64, f64)],
    radius: f64,
    section: &mut F,
    side: &str,
    low: f64,
    high: f64,
    theta_of: T,
) -> ScResult<(f64, f64)>
where
    F: FnMut(f64, f64) -> Option<f64>,
    T: Fn(f64) -> f64,
{
    let step = ((high - low) / 100.0).max(1e-3);
    let mut stations: Vec<f64> = Vec::new();
    let mut z = low;
    while z < high - 1e-15 {
        stations.push(z);
        z += step;
    }
    stations.push(high);

    let opened: Vec<bool> = stations
        .iter()
        .map(|&zv| _pose_fits(samples, zv, radius, theta_of(zv), section, side))
        .collect();
    let Some(first) = opened.iter().position(|&b| b) else {
        return Err(ScError::ValueError(
            "cutting profile does not fit inside the finished thread".to_string(),
        ));
    };
    let last = opened.iter().rposition(|&b| b).unwrap();
    if !opened[first..=last].iter().all(|&b| b) {
        return Err(ScError::ValueError(
            "finished thread section is interrupted along the cutting helix".to_string(),
        ));
    }

    let mut refine_enter = |mut z0: f64, mut z1: f64| -> f64 {
        if _pose_fits(samples, z0, radius, theta_of(z0), section, side) {
            return z0;
        }
        for _ in 0..12 {
            let mid = (z0 + z1) / 2.0;
            if _pose_fits(samples, mid, radius, theta_of(mid), section, side) {
                z1 = mid;
            } else {
                z0 = mid;
            }
        }
        z1
    };
    let enter = refine_enter(
        if first > 0 {
            stations[first - 1]
        } else {
            stations[0]
        },
        stations[first],
    );

    let mut refine_leave = |mut z0: f64, mut z1: f64| -> f64 {
        if _pose_fits(samples, z1, radius, theta_of(z1), section, side) {
            return z1;
        }
        for _ in 0..12 {
            let mid = (z0 + z1) / 2.0;
            if _pose_fits(samples, mid, radius, theta_of(mid), section, side) {
                z0 = mid;
            } else {
                z1 = mid;
            }
        }
        z0
    };
    let leave = refine_leave(
        stations[last],
        if last + 1 < stations.len() {
            stations[last + 1]
        } else {
            stations[last]
        },
    );
    Ok((enter, leave))
}

// py: lathe_cam/thread_strategies.py::finished_section_radius @ 549a16d4cf9a
pub fn finished_section_radius(
    geometry: &StepGeometry,
    region: &JsonMap<String, Value>,
) -> ScResult<impl FnMut(f64, f64) -> Option<f64>> {
    let edges = detect_modeled_threads(geometry, false)?;
    let groups = _groups(&edges);
    let wanted: BTreeSet<i64> = region
        .get("face_ids")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("face_ids".to_string()))?
        .iter()
        .filter_map(|v| v.as_i64())
        .collect();
    let group = groups
        .into_iter()
        .find(|item| {
            let gset: BTreeSet<i64> = item
                .iter()
                .filter_map(|edge| edge.get("face_ids").and_then(Value::as_array))
                .flatten()
                .filter_map(Value::as_i64)
                .collect();
            gset == wanted
        })
        .ok_or_else(|| ScError::StopIteration("matching thread group not found".to_string()))?;
    let mut sampler = _Sections::__init__(geometry, &group)?;
    let mut cache: BTreeMap<(PyFloat, PyFloat), Option<f64>> = BTreeMap::new();

    Ok(move |z: f64, theta: f64| -> Option<f64> {
        let key = (
            PyFloat(py_round(z, 5)),
            PyFloat(py_round(theta.rem_euclid(2.0 * PI), 5)),
        );
        if let Some(&cached) = cache.get(&key) {
            return cached;
        }
        let hit = sampler.at(z, theta).ok().flatten();
        let val = hit.map(|(r, _)| r);
        cache.insert(key, val);
        val
    })
}

// py: lathe_cam/thread_strategies.py::plan_flank_finish @ 870b2791e29b
#[allow(clippy::too_many_arguments)]
pub fn plan_flank_finish(
    parameters: &JsonMap<String, Value>,
    tool: &JsonMap<String, Value>,
    start_radius_mm: f64,
    stock_bore_mm: f64,
    accessible_z: (f64, f64),
    maximum_radial_step_mm: f64,
    minimum_chip_mm: f64,
    clearance_mm: f64,
    infeed: &str,
    spring_passes: i64,
    direction: i64,
    mut section_radius: Option<&mut dyn FnMut(f64, f64) -> Option<f64>>,
) -> ScResult<JsonMap<String, Value>> {
    let taper = opt_f64(parameters.get("taper_dr_dz")).unwrap_or(0.0);
    let var_lead = parameters
        .get("variable_lead")
        .is_some_and(|v| !v.is_null() && v.as_bool() != Some(false));
    let interrupted = parameters
        .get("interrupted")
        .is_some_and(|v| !v.is_null() && v.as_bool() != Some(false));
    if taper != 0.0 || var_lead || interrupted {
        return Err(ScError::ValueError(
            "changing or interrupted helix requires a qualified strategy and verifier".to_string(),
        ));
    }
    if spring_passes != 0 {
        return Err(ScError::ValueError(
            "spring-pass replay is not qualified; repeated-depth passes remain unsupported"
                .to_string(),
        ));
    }
    if tool.get("construction").and_then(Value::as_str)
        == Some("sampling_shrunk_diagnostic_baseline")
    {
        return Err(ScError::ValueError(
            "sampling-dependent diagnostic cutter cannot be used for finishing".to_string(),
        ));
    }
    validate_tool(tool, parameters, stock_bore_mm)?;
    let ends = plan_entry_exit(
        parameters,
        tool,
        accessible_z,
        clearance_mm,
        direction,
        "full_modeled_extent",
    )?;
    let side = parameters
        .get("side")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("side".to_string()))?;
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let root = if sign == 1.0 {
        val_f64(parameters.get("minor_diameter_mm"))? / 2.0
    } else {
        val_f64(parameters.get("major_diameter_mm"))? / 2.0
    };
    let depths = plan_pass_schedule(
        sign * (start_radius_mm - root),
        maximum_radial_step_mm,
        minimum_chip_mm,
        infeed,
        spring_passes,
    )?;
    let mut ir = plan_native(
        parameters,
        tool,
        start_radius_mm,
        maximum_radial_step_mm,
        0.0,
        clearance_mm,
        "outside",
    )?;
    ir.insert("passes".to_string(), Value::Array(Vec::new()));
    if let Some(params_obj) = ir.get_mut("parameters").and_then(Value::as_object_mut) {
        params_obj.insert("axial_direction".to_string(), Value::from(direction));
    }

    let lead = val_f64(parameters.get("signed_lead_mm"))?;
    let (low, high) = parse_pair(parameters.get("axial_extent_mm"))?;
    let profile_zr = parse_poly_pairs(
        tool.get("profile_zr_mm")
            .ok_or_else(|| ScError::KeyError("profile_zr_mm".to_string()))?,
    )?;
    let samples = _profile_samples(&profile_zr, 8);
    let half = profile_zr
        .iter()
        .map(|&(z, _)| z.abs())
        .fold(0.0_f64, f64::max);
    let starts = val_i64(parameters.get("starts"))?;
    let phase_z = val_f64(parameters.get("phase_z_mm"))?;
    let pitch = val_f64(parameters.get("pitch_mm"))?;

    let mut passes_out: Vec<Value> = Vec::new();
    for start in 0..starts {
        let phase = phase_z + (start as f64) * pitch;
        let angle = |z: f64| 360.0 * (z - phase) / lead;
        let theta_of = |z: f64| (360.0 * (z - phase) / lead).to_radians();
        for (index, &depth) in depths.iter().enumerate() {
            let radius = start_radius_mm - sign * depth;
            let clear = start_radius_mm + sign * clearance_mm;
            let (entry_z, cut_start_z, cut_end_z, exit_z) = if let Some(sec) =
                section_radius.as_deref_mut()
            {
                let mut wrapper = |z: f64, t: f64| sec(z, t);
                let (mut z_enter, mut z_leave) =
                    _fitted_interval(&samples, radius, &mut wrapper, side, low, high, theta_of)?;
                z_enter += 1e-4;
                z_leave -= 1e-4;
                if z_leave - z_enter <= 2e-4 {
                    return Err(ScError::ValueError(
                        "cutting profile does not fit inside the finished thread".to_string(),
                    ));
                }
                let back = lead.abs().min((z_leave - z_enter) / 2.0);
                if direction == 1 {
                    (z_enter, z_enter + back, z_leave - back, z_leave)
                } else {
                    (z_leave, z_leave - back, z_enter + back, z_enter)
                }
            } else if sign < 0.0 {
                let entry_z = if direction == 1 {
                    low + half + 1e-4
                } else {
                    high - half - 1e-4
                };
                let exit_z = if direction == 1 {
                    high - half - 1e-4
                } else {
                    low + half + 1e-4
                };
                if (exit_z - entry_z) * (direction as f64) <= 2.0 * lead.abs() {
                    return Err(ScError::ValueError(
                        "Insufficient modeled length for protected interior entry and pullout"
                            .to_string(),
                    ));
                }
                let cut_start_z = entry_z + (direction as f64) * lead.abs();
                let cut_end_z = exit_z - (direction as f64) * lead.abs();
                (entry_z, cut_start_z, cut_end_z, exit_z)
            } else {
                (
                    val_f64(ends.get("entry_z_mm"))?,
                    val_f64(ends.get("cut_start_z_mm"))?,
                    val_f64(ends.get("cut_end_z_mm"))?,
                    val_f64(ends.get("exit_z_mm"))?,
                )
            };

            let p0 = vec![
                Value::from(entry_z),
                Value::from(clear),
                Value::from(angle(entry_z)),
            ];
            let points = vec![
                Value::Array(p0.clone()),
                Value::Array(vec![
                    Value::from(cut_start_z),
                    Value::from(radius),
                    Value::from(angle(cut_start_z)),
                ]),
                Value::Array(vec![
                    Value::from(cut_end_z),
                    Value::from(radius),
                    Value::from(angle(cut_end_z)),
                ]),
                Value::Array(vec![
                    Value::from(exit_z),
                    Value::from(clear),
                    Value::from(angle(exit_z)),
                ]),
            ];
            let mut pass = JsonMap::new();
            pass.insert("start_index".to_string(), Value::from(start));
            pass.insert("pass_index".to_string(), Value::from(index as i64));
            pass.insert(
                "entry_mode".to_string(),
                Value::String("synchronized".to_string()),
            );
            pass.insert("points".to_string(), Value::Array(points));
            pass.insert("return_point".to_string(), Value::Array(p0));
            pass.insert("lead_mm".to_string(), Value::from(lead.abs()));
            pass.insert("signed_lead_mm".to_string(), Value::from(lead));
            passes_out.push(Value::Object(pass));
        }
    }

    ir.insert("passes".to_string(), Value::Array(passes_out));
    ir.insert(
        "scope".to_string(),
        Value::String(
            "Candidate full modeled thread including ends; completion requires original-target verification"
                .to_string(),
        ),
    );
    ir.insert(
        "strategy".to_string(),
        Value::String("declared_full_thread".to_string()),
    );
    ir.insert("termination".to_string(), Value::Object(ends));
    let mut sched = JsonMap::new();
    sched.insert("infeed".to_string(), Value::String(infeed.to_string()));
    sched.insert(
        "depths_mm".to_string(),
        Value::Array(depths.into_iter().map(Value::from).collect()),
    );
    ir.insert("cutting_schedule".to_string(), Value::Object(sched));
    Ok(ir)
}

// py: lathe_cam/thread_strategies.py::_number @ 0432acbe45be
pub fn _number(value: Option<&Value>) -> bool {
    opt_f64(value).is_some_and(|v| v.is_finite())
}

// py: lathe_cam/thread_strategies.py::_tool_parameter @ 7b31a89a9b1d
pub fn _tool_parameter<'a>(tool: &'a ToolContract, group: &str, name: &str) -> ScResult<&'a Value> {
    let declared = match group {
        "limits" => tool.limits.get(name),
        "cutting" => tool.cutting.parameters.get(name),
        "noncutting" => tool.noncutting.parameters.get(name),
        "mounting" => tool.mounting.get(name),
        _ => None,
    };
    if !known(declared) {
        return Err(ScError::ValueError(format!(
            "thread tool {} unresolved",
            name.replace('_', " ")
        )));
    }
    Ok(&declared.unwrap().value)
}

// py: lathe_cam/thread_strategies.py::validate_common_thread_tool @ 29b4f242fc1a
pub fn validate_common_thread_tool(
    tool: &ToolContract,
    feature: &JsonMap<String, Value>,
    start_radius_mm: f64,
    clearance_mm: f64,
    depth_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    if !finite_f64(clearance_mm) || clearance_mm <= 0.0 {
        return Err(ScError::ValueError(
            "thread tool clearance unresolved".to_string(),
        ));
    }
    if !finite_f64(depth_mm) || depth_mm <= 0.0 || !finite_f64(start_radius_mm) {
        return Err(ScError::ValueError(
            "thread tool reach unresolved".to_string(),
        ));
    }
    let construction = tool.cutting.parameters.get("construction");
    if known(construction)
        && construction.unwrap().value.as_str() == Some("sampling_shrunk_diagnostic_baseline")
    {
        return Err(ScError::ValueError(
            "sampling-dependent diagnostic cutter cannot be used for finishing".to_string(),
        ));
    }

    let polygon = cutting_polygon(tool)?;
    let holder_val = _tool_parameter(tool, "noncutting", "holder_zr_mm")?;
    let angle = val_f64(Some(_tool_parameter(tool, "cutting", "angle_deg")?))?;
    let pitch_range_val = _tool_parameter(tool, "limits", "pitch_range_mm")?;
    let profile_error = val_f64(Some(_tool_parameter(tool, "cutting", "profile_error_mm")?))?;

    for field in ["reach_mm", "max_depth_mm"] {
        let limit_val = _tool_parameter(tool, "limits", field)?;
        let Some(limit) = opt_f64(Some(limit_val)).filter(|&v| v.is_finite()) else {
            return Err(ScError::ValueError(
                "thread tool reach unresolved".to_string(),
            ));
        };
        if limit < depth_mm - 1e-9 {
            return Err(ScError::ValueError(
                "thread tool reach unresolved".to_string(),
            ));
        }
    }

    let side = match tool.role.as_deref() {
        Some("thread_external") => Some("external"),
        Some("thread_internal") => Some("internal"),
        _ => None,
    };
    if side != feature.get("side").and_then(Value::as_str) {
        return Err(ScError::ValueError(
            "Incompatible thread tool side or flank angle".to_string(),
        ));
    }
    let side = side.unwrap();

    let uncertainty_val = feature.get("flank_angle_uncertainty_deg");
    let Some(uncertainty) = opt_f64(uncertainty_val).filter(|&u| u.is_finite() && u >= 0.0) else {
        return Err(ScError::ValueError(
            "thread flank angle uncertainty unresolved".to_string(),
        ));
    };
    if uncertainty > 0.5 {
        return Err(ScError::ValueError(
            "thread flank angle uncertainty exceeds tool agreement".to_string(),
        ));
    }
    let feat_angle = val_f64(feature.get("flank_angle_deg"))?;
    if !angle.is_finite() || !(angle > 0.0 && angle < 180.0) || (angle - feat_angle).abs() > 0.5 {
        return Err(ScError::ValueError(
            "Incompatible thread tool side or flank angle".to_string(),
        ));
    }

    let pitch_range = pitch_range_val.as_array();
    let feat_pitch = val_f64(feature.get("pitch_mm"))?;
    let pitch_ok = pitch_range.is_some_and(|arr| {
        arr.len() == 2
            && _number(arr.first())
            && _number(arr.get(1))
            && opt_f64(arr.first()).unwrap() <= feat_pitch
            && feat_pitch <= opt_f64(arr.get(1)).unwrap()
    });
    if !pitch_ok {
        return Err(ScError::ValueError(
            "Thread pitch outside tool range".to_string(),
        ));
    }

    let min_bore_val = _tool_parameter(tool, "limits", "min_bore_mm")?;
    let Some(min_bore) = opt_f64(Some(min_bore_val)).filter(|&v| v.is_finite() && v >= 0.0) else {
        return Err(ScError::ValueError(
            "Invalid finite tool minimum bore".to_string(),
        ));
    };
    if side == "internal" && 2.0 * start_radius_mm < min_bore {
        return Err(ScError::ValueError(
            "Actual entry bore is below the tool minimum; restriction retained".to_string(),
        ));
    }

    let holder_pts: Vec<(f64, f64)> = {
        let Some(arr) = holder_val.as_array() else {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        };
        let mut pts = Vec::with_capacity(arr.len());
        for pt in arr {
            let Some(pair) = pt.as_array() else {
                return Err(ScError::ValueError(
                    "Invalid finite tool envelope".to_string(),
                ));
            };
            if pair.len() != 2 || !_number(pair.first()) || !_number(pair.get(1)) {
                return Err(ScError::ValueError(
                    "Invalid finite tool envelope".to_string(),
                ));
            }
            pts.push((
                opt_f64(pair.first()).unwrap(),
                opt_f64(pair.get(1)).unwrap(),
            ));
        }
        pts
    };

    for points in [&polygon, &holder_pts] {
        if points.len() < 3
            || points
                .iter()
                .any(|&(z, r)| !z.is_finite() || !r.is_finite())
        {
            return Err(ScError::ValueError(
                "Invalid finite tool envelope".to_string(),
            ));
        }
        let n = points.len();
        let mut all_pos = true;
        let mut all_neg = true;
        for i in 0..n {
            let a = points[i];
            let b = points[(i + 1) % n];
            let c = points[(i + 2) % n];
            let turn = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
            if turn <= 1e-10 {
                all_pos = false;
            }
            if turn >= -1e-10 {
                all_neg = false;
            }
        }
        if !(all_pos || all_neg) {
            return Err(ScError::ValueError(
                "Tool envelope must be a nondegenerate convex polygon".to_string(),
            ));
        }
    }

    let sign = if side == "external" { 1.0 } else { -1.0 };
    let height = polygon
        .iter()
        .map(|&(_, r)| sign * r)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_signed = polygon
        .iter()
        .map(|&(_, r)| sign * r)
        .fold(f64::INFINITY, f64::min);
    let min_abs_r = polygon
        .iter()
        .map(|&(_, r)| r.abs())
        .fold(f64::INFINITY, f64::min);
    let symmetric = polygon.iter().all(|&(z, r)| {
        polygon
            .iter()
            .any(|&(zz, rr)| (z + zz).abs() < 1e-8 && (r - rr).abs() < 1e-8)
    });
    if min_signed < -1e-8 || min_abs_r > 1e-8 || height <= 0.0 || !symmetric {
        return Err(ScError::ValueError(
            "Thread tip must have symmetric flank angles and the declared radial orientation"
                .to_string(),
        ));
    }

    let mut flanks: Vec<f64> = Vec::new();
    let n = polygon.len();
    for i in 0..n {
        let a = polygon[i];
        let b = polygon[(i + 1) % n];
        let dz = b.0 - a.0;
        let dr = b.1 - a.1;
        if dr.abs() >= height * 0.25 && dz.abs() > 1e-10 {
            let measured = 2.0 * dz.abs().atan2(dr.abs()).to_degrees();
            if (measured - angle).abs() <= 0.5 {
                flanks.push(dz * dr);
            }
        }
    }
    if !(flanks.iter().any(|&v| v < 0.0) && flanks.iter().any(|&v| v > 0.0)) {
        return Err(ScError::ValueError(
            "Cutting polygon flank angle disagrees with declared tool".to_string(),
        ));
    }
    if !profile_error.is_finite() || profile_error < 0.0 {
        return Err(ScError::ValueError(
            "Invalid finite cutter profile error bound".to_string(),
        ));
    }
    let root = if sign == 1.0 {
        val_f64(feature.get("minor_diameter_mm"))? / 2.0
    } else {
        val_f64(feature.get("major_diameter_mm"))? / 2.0
    };
    let local = holder_pts
        .iter()
        .map(|&(_, r)| r)
        .fold(f64::INFINITY, f64::min);
    if side == "external" && root + local < start_radius_mm + clearance_mm {
        return Err(ScError::ValueError(
            "thread tool clearance unresolved".to_string(),
        ));
    }
    if side == "internal" && root + local < clearance_mm {
        return Err(ScError::ValueError(
            "thread tool clearance unresolved".to_string(),
        ));
    }

    let mut record = JsonMap::new();
    record.insert(
        "profile_zr_mm".to_string(),
        Value::Array(
            polygon
                .into_iter()
                .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        ),
    );
    record.insert(
        "holder_zr_mm".to_string(),
        Value::Array(
            holder_pts
                .into_iter()
                .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        ),
    );
    record.insert("angle_deg".to_string(), Value::from(angle));
    record.insert("profile_error_mm".to_string(), Value::from(profile_error));
    Ok(record)
}

// py: lathe_cam/thread_strategies.py::plan_common_thread_passes @ 64d36e55fefa
#[allow(clippy::too_many_arguments)]
pub fn plan_common_thread_passes(
    feature: &JsonMap<String, Value>,
    tool: &ToolContract,
    start_radius_mm: f64,
    accessible_z: (f64, f64),
    maximum_radial_step_mm: f64,
    minimum_chip_mm: f64,
    clearance_mm: f64,
    infeed: &str,
    spring_passes: i64,
    direction: i64,
    runout_style: &str,
) -> ScResult<JsonMap<String, Value>> {
    if spring_passes != 0 {
        return Err(ScError::ValueError(
            "spring-pass replay is not qualified; repeated-depth passes remain unsupported"
                .to_string(),
        ));
    }
    let modeled_runout = feature.get("modeled_runout_style");
    let runout_ok = match modeled_runout {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) => matches!(s.as_str(), "unresolved" | "full_modeled_extent"),
        _ => false,
    };
    if runout_style != "full_modeled_extent" || !runout_ok {
        return Err(ScError::ValueError(
            "thread runout strategy unsupported".to_string(),
        ));
    }
    let taper_bad = match feature.get("taper_dr_dz") {
        None | Some(Value::Null) => false,
        Some(v) => opt_f64(Some(v)).is_none_or(|x| x != 0.0),
    };
    let var_lead = feature
        .get("variable_lead")
        .is_some_and(|v| !v.is_null() && v.as_bool() != Some(false));
    let interrupted = feature
        .get("interrupted")
        .is_some_and(|v| !v.is_null() && v.as_bool() != Some(false));
    if taper_bad || var_lead || interrupted {
        return Err(ScError::ValueError(
            "changing or interrupted helix requires a qualified strategy and verifier".to_string(),
        ));
    }

    let mut missing: Vec<&str> = Vec::new();
    if feature.get("starts_status").and_then(Value::as_str) != Some("measured")
        || matches!(feature.get("pitch_mm"), None | Some(Value::Null))
        || matches!(feature.get("starts"), None | Some(Value::Null))
    {
        missing.push("pitch_mm");
    }
    for key in [
        "signed_lead_mm",
        "side",
        "major_diameter_mm",
        "minor_diameter_mm",
        "axial_extent_mm",
        "phase_z_mm",
        "flank_angle_deg",
    ] {
        let value = feature.get(key);
        if matches!(value, None | Some(Value::Null))
            || value.and_then(Value::as_str) == Some("unresolved")
        {
            missing.push(key);
        }
    }
    let elements = feature.get("element_status").and_then(Value::as_object);
    for name in [
        "root",
        "crest",
        "flank_positive",
        "flank_negative",
        "entry",
        "exit",
    ] {
        if elements.and_then(|e| e.get(name)).and_then(Value::as_str) != Some("accepted") {
            missing.push(name);
        }
    }
    let counts = feature
        .get("starts_evidence")
        .and_then(Value::as_object)
        .and_then(|ev| ev.get("angular_counts"))
        .and_then(Value::as_array);
    let starts_val = feature.get("starts");
    let counts_bad = match counts {
        Some(arr) if !arr.is_empty() => arr.iter().any(|item| Some(item) != starts_val),
        _ => true,
    };
    if counts_bad {
        missing.push("starts_evidence");
    }
    let uncertainty_opt = opt_f64(feature.get("pitch_uncertainty_mm"));
    if !uncertainty_opt.is_some_and(|u| u.is_finite() && u >= 0.0) {
        missing.push("pitch_uncertainty_mm");
    }
    if !missing.is_empty() {
        return Err(ScError::ValueError(format!(
            "thread planning geometry unresolved: {}",
            missing.join(",")
        )));
    }

    let uncertainty = uncertainty_opt.unwrap();
    let lead = val_f64(feature.get("signed_lead_mm"))?;
    let pitch = val_f64(feature.get("pitch_mm"))?;
    let starts = val_i64(feature.get("starts"))?;
    if lead == 0.0
        || starts < 1
        || (lead.abs() - pitch * (starts as f64)).abs() > (0.005_f64).max(uncertainty)
    {
        return Err(ScError::ValueError(
            "measured lead disagrees with pitch times starts".to_string(),
        ));
    }
    let side = feature.get("side").and_then(Value::as_str).unwrap_or("");
    if !matches!(side, "external" | "internal") || !(direction == -1 || direction == 1) {
        return Err(ScError::ValueError("thread side unresolved".to_string()));
    }
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let major_d = val_f64(feature.get("major_diameter_mm"))?;
    let minor_d = val_f64(feature.get("minor_diameter_mm"))?;
    let root = if sign == 1.0 { minor_d } else { major_d } / 2.0;
    let crest = if sign == 1.0 { major_d } else { minor_d } / 2.0;
    if !finite_f64(start_radius_mm)
        || sign * (start_radius_mm - root) <= 0.0
        || sign * (crest - root) <= 0.0
    {
        return Err(ScError::ValueError(
            "thread planning geometry unresolved: root_crest_depth".to_string(),
        ));
    }

    let depth = sign * (start_radius_mm - root);
    let record = validate_common_thread_tool(tool, feature, start_radius_mm, clearance_mm, depth)?;
    let mut entry_params = JsonMap::new();
    entry_params.insert(
        "axial_extent_mm".to_string(),
        feature
            .get("axial_extent_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    entry_params.insert("signed_lead_mm".to_string(), Value::from(lead));
    let mut entry_tool = JsonMap::new();
    entry_tool.insert(
        "profile_zr_mm".to_string(),
        record.get("profile_zr_mm").cloned().unwrap_or(Value::Null),
    );
    let ends = plan_entry_exit(
        &entry_params,
        &entry_tool,
        accessible_z,
        clearance_mm,
        direction,
        "full_modeled_extent",
    )?;
    let depths = plan_pass_schedule(depth, maximum_radial_step_mm, minimum_chip_mm, infeed, 0)?;

    let entry_z = val_f64(ends.get("entry_z_mm"))?;
    let cut_start_z = val_f64(ends.get("cut_start_z_mm"))?;
    let cut_end_z = val_f64(ends.get("cut_end_z_mm"))?;
    let exit_z = val_f64(ends.get("exit_z_mm"))?;
    let phase_z = val_f64(feature.get("phase_z_mm"))?;

    let mut passes: Vec<JsonMap<String, Value>> = Vec::new();
    let mut pass_points: Vec<(i64, Vec<[f64; 3]>)> = Vec::new();
    for start in 0..starts {
        let phase_offset = phase_z + (start as f64) * pitch;
        let phase = |z: f64| 360.0 * (z - phase_offset) / lead;
        for (index, &pass_depth) in depths.iter().enumerate() {
            let radius = start_radius_mm - sign * pass_depth;
            let clear = start_radius_mm + sign * clearance_mm;
            let pts = vec![
                [entry_z, clear, phase(entry_z)],
                [cut_start_z, radius, phase(cut_start_z)],
                [cut_end_z, radius, phase(cut_end_z)],
                [exit_z, clear, phase(exit_z)],
            ];
            let pts_val = Value::Array(
                pts.iter()
                    .map(|p| {
                        Value::Array(vec![
                            Value::from(p[0]),
                            Value::from(p[1]),
                            Value::from(p[2]),
                        ])
                    })
                    .collect(),
            );
            let mut item = JsonMap::new();
            item.insert("sequence".to_string(), Value::from(passes.len() as i64));
            item.insert("start_index".to_string(), Value::from(start));
            item.insert("pass_index".to_string(), Value::from(index as i64));
            item.insert(
                "role".to_string(),
                Value::String(
                    if index == depths.len() - 1 {
                        "finish"
                    } else {
                        "rough"
                    }
                    .to_string(),
                ),
            );
            item.insert("depth_mm".to_string(), Value::from(pass_depth));
            item.insert("radius_mm".to_string(), Value::from(radius));
            item.insert("points".to_string(), pts_val);
            item.insert("lead_mm".to_string(), Value::from(lead.abs()));
            item.insert("signed_lead_mm".to_string(), Value::from(lead));
            passes.push(item);
            pass_points.push((start, pts));
        }
    }

    let mut chains: Vec<Value> = Vec::new();
    for start in 0..starts {
        let mut chain: Vec<[f64; 3]> = Vec::new();
        for (st, pts) in &pass_points {
            if *st == start {
                chain.extend_from_slice(pts);
            }
        }
        for w in chain.windows(2) {
            let (left, right) = (w[0], w[1]);
            if ((right[0] - left[0]) - lead * (right[2] - left[2]) / 360.0).abs() > 1e-6 {
                return Err(ScError::ValueError(
                    "thread pass phase is not chronological".to_string(),
                ));
            }
        }
        chains.push(Value::Array(
            chain
                .into_iter()
                .map(|p| {
                    Value::Array(vec![
                        Value::from(p[0]),
                        Value::from(p[1]),
                        Value::from(p[2]),
                    ])
                })
                .collect(),
        ));
    }

    let mut out = JsonMap::new();
    out.insert(
        "passes".to_string(),
        Value::Array(passes.into_iter().map(Value::Object).collect()),
    );
    out.insert("chains".to_string(), Value::Array(chains));
    out.insert("termination".to_string(), Value::Object(ends));
    out.insert(
        "depths_mm".to_string(),
        Value::Array(depths.into_iter().map(Value::from).collect()),
    );
    out.insert("spring_passes".to_string(), Value::from(0_i64));
    out.insert(
        "termination_scope".to_string(),
        Value::String("full_modeled_extent".to_string()),
    );
    out.insert("root_radius_mm".to_string(), Value::from(root));
    out.insert("crest_radius_mm".to_string(), Value::from(crest));
    Ok(out)
}

// py: lathe_cam/thread_strategies.py::plan_blank_preparation @ 1746480306c8
pub fn plan_blank_preparation(
    _parameters: &JsonMap<String, Value>,
    incoming_stock: &StockRef,
    preparation_check: &JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let check_sha = preparation_check
        .get("stock_sha256")
        .and_then(Value::as_str);
    let check_ok = preparation_check
        .get("ok")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    if !incoming_stock.committed
        || check_sha != incoming_stock.identity_sha256.as_deref()
        || !check_ok
    {
        let mut out = JsonMap::new();
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "reason".to_string(),
            Value::String("actual_thread_blank_unverified".to_string()),
        );
        return out;
    }
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(true));
    out.insert(
        "stock_id".to_string(),
        Value::String(incoming_stock.stock_id.clone()),
    );
    out.insert(
        "stock_sha256".to_string(),
        incoming_stock
            .identity_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    out.insert(
        "requirements".to_string(),
        Value::Array(
            ["root", "flanks", "crests", "entry", "exit"]
                .iter()
                .map(|s| Value::String((*s).to_string()))
                .collect(),
        ),
    );
    out.insert("complete".to_string(), Value::Bool(false));
    out
}
