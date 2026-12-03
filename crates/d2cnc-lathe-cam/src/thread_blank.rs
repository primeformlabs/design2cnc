//! Local finite-nose turning from the independently replayed preparation stock.
//!
//! The target is used only as a protected solid. Removal comes from inventory nose
//! paths, with the existing declared bodies and retained setup checked in OCC.
//! Ported 1:1 from `lathe_cam/thread_blank.py`.

use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_ceil, IndexSet, JsonMap, ScError, ScResult, Value};

use crate::contact_evidence::{affected_faces, scene, SceneMotion};
use crate::intermediate::_volume;
use crate::preparation_replay::{body_sweep, cutter};
use crate::teaching_replay::{boundaries, hull};
use crate::thread_sweep::{_boolean, _cut, common_volume, revolved_regions};

fn val_f64(v: &Value) -> ScResult<f64> {
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

fn req_f64(m: &JsonMap<String, Value>, k: &str) -> ScResult<f64> {
    val_f64(m.get(k).ok_or_else(|| ScError::KeyError(k.to_string()))?)
}

fn req_pair(m: &JsonMap<String, Value>, k: &str) -> ScResult<(f64, f64)> {
    let arr = m
        .get(k)
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError(k.to_string()))?;
    if arr.len() != 2 {
        return Err(ScError::ValueError(format!(
            "expected 2-element pair for {k}"
        )));
    }
    Ok((val_f64(&arr[0])?, val_f64(&arr[1])?))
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
        out.push((val_f64(&p[0])?, val_f64(&p[1])?));
    }
    Ok(out)
}

// py: lathe_cam/thread_blank.py::fixture_solids @ 7d667d2fe238
pub fn fixture_solids(
    contract: &JsonMap<String, Value>,
    sid: usize,
) -> ScResult<Vec<TopoDS_Shape>> {
    let setups = contract
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
    let s = setups
        .get(sid)
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::IndexError(format!("setup index {sid}")))?;
    let g = s
        .get("grip")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("grip".to_string()))?;
    let c = req_f64(contract, "clearance_mm")?;
    let (a, b) = req_pair(g, "z_mm")?;
    let inner_r = req_f64(g, "inner_radius_mm")?;
    let outer_r = req_f64(g, "outer_radius_mm")?;
    let mut polygons: Vec<Vec<(f64, f64)>> = vec![vec![
        (a - c, (0.001_f64).max(inner_r - c)),
        (b + c, (0.001_f64).max(inner_r - c)),
        (b + c, outer_r + c),
        (a - c, outer_r + c),
    ]];
    if let Some(fix_polys) = s.get("fixture_polygons_zr_mm").and_then(Value::as_array) {
        for p_val in fix_polys {
            let p = parse_poly_pairs(p_val)?;
            let mut expanded = Vec::with_capacity(p.len() * 4);
            for (z, r) in p {
                for dz in [-c, c] {
                    for dr in [-c, c] {
                        expanded.push((z + dz, (0.001_f64).max(r + dr)));
                    }
                }
            }
            polygons.push(hull(&expanded));
        }
    }
    let mut solids = Vec::with_capacity(polygons.len());
    for p in polygons {
        solids.push(revolved_regions(&[vec![p]])?);
    }
    Ok(solids)
}

// py: lathe_cam/thread_blank.py::contact_region @ 9883e64e2b16
pub fn contact_region(grip: &JsonMap<String, Value>) -> ScResult<TopoDS_Shape> {
    // Material supporting a declared external jaw or internal mandrel.
    // Internal contact depth is a declared geometric support band, not a force,
    // friction, expansion or stiffness approval. Fixture occupancy is independent.
    let (a, b) = req_pair(grip, "z_mm")?;
    let mode = grip
        .get("mode")
        .and_then(Value::as_str)
        .unwrap_or("external");
    let (lo, hi) = if mode == "internal" {
        let depth_val = grip.get("contact_depth_mm");
        let depth = match depth_val {
            Some(v) if !v.is_boolean() => v.as_f64().or_else(|| v.as_i64().map(|i| i as f64)),
            _ => None,
        };
        let Some(d) = depth.filter(|d| d.is_finite() && *d > 0.0) else {
            return Err(ScError::ValueError(
                "Internal gripping requires a positive declared contact support depth".to_string(),
            ));
        };
        let contact_r = req_f64(grip, "contact_radius_mm")?;
        let outer_r = req_f64(grip, "outer_radius_mm")?;
        if (outer_r - contact_r).abs() > 1e-7 {
            return Err(ScError::ValueError(
                "Internal fixture surface must coincide with declared bore contact".to_string(),
            ));
        }
        (contact_r, contact_r + d)
    } else if mode == "external" {
        (
            req_f64(grip, "inner_radius_mm")?,
            req_f64(grip, "contact_radius_mm")?,
        )
    } else {
        return Err(ScError::ValueError("Unknown gripping mode".to_string()));
    };
    if !(0.0 <= lo && lo < hi) || !(a < b) {
        return Err(ScError::ValueError(
            "Invalid retained contact region".to_string(),
        ));
    }
    revolved_regions(&[vec![vec![(a, lo), (b, lo), (b, hi), (a, hi)]]])
}

// py: lathe_cam/thread_blank.py::prepare @ d218b457a420
#[allow(clippy::too_many_arguments)]
pub fn prepare(
    stock: &TopoDS_Shape,
    original: &TopoDS_Shape,
    v: &JsonMap<String, Value>,
    contract: &JsonMap<String, Value>,
    radial_step_mm: Option<f64>,
    mut progress: Option<&mut dyn FnMut(&str)>,
    access_tool: Option<&JsonMap<String, Value>>,
    diagnostics: bool,
) -> ScResult<(JsonMap<String, Value>, TopoDS_Shape)> {
    // Try the existing retained setups; never silently relocate a grip.
    let side = v
        .get("side")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("side".to_string()))?;
    let sign: f64 = if side == "external" { 1.0 } else { -1.0 };
    let role = if sign == 1.0 { "od" } else { "bore" };
    let role_key = contract
        .get("roles")
        .and_then(Value::as_object)
        .and_then(|r| r.get(role))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError(role.to_string()))?;
    let tool = contract
        .get("tools")
        .and_then(Value::as_object)
        .and_then(|t| t.get(role_key))
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError(role_key.to_string()))?;
    let n = req_f64(tool, "radius_mm")?;
    // Adjacent finite-nose sweeps overlap. Use the already selected tool size,
    // rather than an arbitrary tiny increment for every stock diameter.
    let radial_step = match radial_step_mm {
        None => n,
        Some(step) => step.min(1.9 * n),
    };
    let mut crest = req_f64(
        v,
        if sign == 1.0 {
            "major_diameter_mm"
        } else {
            "minor_diameter_mm"
        },
    )? / 2.0;
    let allowance = match access_tool.and_then(|t| t.get("blank_allowance_mm")) {
        None => 0.0,
        Some(val) => {
            if val.is_boolean() {
                return Err(ScError::ValueError(
                    "Local blank allowance must be finite and nonnegative".to_string(),
                ));
            }
            let Some(f) = val
                .as_f64()
                .or_else(|| val.as_i64().map(|i| i as f64))
                .or_else(|| val.as_u64().map(|u| u as f64))
            else {
                return Err(ScError::ValueError(
                    "Local blank allowance must be finite and nonnegative".to_string(),
                ));
            };
            if !f.is_finite() || f < 0.0 {
                return Err(ScError::ValueError(
                    "Local blank allowance must be finite and nonnegative".to_string(),
                ));
            }
            f
        }
    };
    let nominal_crest = crest;
    crest += sign * allowance;
    let target = contract
        .get("target")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("target".to_string()))?;
    let initial_radius = req_f64(
        target,
        if sign == 1.0 {
            "outer_radius_mm"
        } else {
            "bore_radius_mm"
        },
    )?;

    let mut result = JsonMap::new();
    result.insert("ok".to_string(), Value::Bool(false));
    result.insert(
        "operation".to_string(),
        Value::String(
            if sign == 1.0 {
                "local_od_profile"
            } else {
                "local_boring"
            }
            .to_string(),
        ),
    );
    result.insert(
        "assembly_id".to_string(),
        tool.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    result.insert("target_radius_mm".to_string(), Value::from(crest));
    result.insert(
        "envelope_basis".to_string(),
        contract
            .get("basis")
            .cloned()
            .unwrap_or_else(|| Value::String("explicit_test_contract".to_string())),
    );
    result.insert(
        "incoming_radius_mm".to_string(),
        Value::from(initial_radius),
    );
    result.insert("attempts".to_string(), Value::Array(Vec::new()));
    result.insert("history".to_string(), Value::Array(Vec::new()));
    result.insert(
        "nominal_crest_radius_mm".to_string(),
        Value::from(nominal_crest),
    );
    result.insert("radial_allowance_mm".to_string(), Value::from(allowance));

    if radial_step <= 0.0 || !radial_step.is_finite() {
        return Err(ScError::ValueError(
            "Invalid local preparation radial step".to_string(),
        ));
    }
    if sign * (initial_radius - crest) < -1e-5 {
        result.insert(
            "issues".to_string(),
            Value::Array(vec![Value::String(
                "Incoming stock is smaller than the required thread blank".to_string(),
            )]),
        );
        return Ok((result, stock.clone()));
    }
    let (mut lo, mut hi) = req_pair(v, "axial_extent_mm")?;
    result.insert(
        "thread_extent_mm".to_string(),
        Value::Array(vec![Value::from(lo), Value::from(hi)]),
    );
    if let Some(atool) = access_tool {
        let entry_strategy = atool
            .get("entry_strategy")
            .and_then(Value::as_str)
            .unwrap_or("outside");
        if !matches!(
            entry_strategy,
            "interior_ramp" | "high_end_interior_pullout"
        ) {
            let prof = parse_poly_pairs(
                atool
                    .get("profile_zr_mm")
                    .ok_or_else(|| ScError::KeyError("profile_zr_mm".to_string()))?,
            )?;
            let hold = parse_poly_pairs(
                atool
                    .get("holder_zr_mm")
                    .ok_or_else(|| ScError::KeyError("holder_zr_mm".to_string()))?,
            )?;
            let half = prof.iter().map(|&(z, _r)| z.abs()).fold(0.0_f64, f64::max);
            let travel = req_f64(v, "lead_mm")?.abs().max(half + 1.0);
            let mut min_off = f64::INFINITY;
            let mut max_off = f64::NEG_INFINITY;
            for &(z, _r) in prof.iter().chain(hold.iter()) {
                min_off = min_off.min(z);
                max_off = max_off.max(z);
            }
            lo -= travel + (0.0_f64).max(-min_off);
            hi += travel + (0.0_f64).max(max_off);
        }
        // Interior ramps stay within the modeled interval. Holder, approach,
        // nose-corner and grip checks still apply to every actual move below.
    }
    result.insert(
        "profile_extent_mm".to_string(),
        Value::Array(vec![Value::from(lo), Value::from(hi)]),
    );
    let count = py_ceil((initial_radius - crest).abs() / radial_step)?.max(1) as usize;
    if count > 200 {
        return Err(ScError::ValueError(
            "Local preparation pass budget exceeded".to_string(),
        ));
    }

    let setups = contract
        .get("setups")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("setups".to_string()))?;
    let clearance = req_f64(contract, "clearance_mm")?;
    let max_radius = req_f64(contract, "max_radius_mm")?;
    let min_grip = contract
        .get("minimum_grip_mm")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let tool_bodies: Vec<Vec<(f64, f64)>> = tool
        .get("bodies")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("bodies".to_string()))?
        .iter()
        .map(parse_poly_pairs)
        .collect::<ScResult<Vec<_>>>()?;

    let mut attempts: Vec<JsonMap<String, Value>> = Vec::new();
    for sid in (0..setups.len()).rev() {
        let s = setups[sid]
            .as_object()
            .ok_or_else(|| ScError::TypeError("setup must be dict".to_string()))?;
        let direction = req_f64(s, "sign")?;
        let fixtures = fixture_solids(contract, sid)?;
        let mut current = stock.clone();
        let mut history: Vec<Value> = Vec::new();
        let mut attempt = JsonMap::new();
        attempt.insert("setup".to_string(), Value::from(sid as i64));
        attempt.insert("issues".to_string(), Value::Array(Vec::new()));
        let mut level_opt: Option<usize> = None;
        let mut index_opt: Option<usize> = None;
        let mut move_endpoints: Option<([f64; 2], [f64; 2])> = None;

        let attempt_res: ScResult<()> = (|| {
            let g = s
                .get("grip")
                .and_then(Value::as_object)
                .ok_or_else(|| ScError::KeyError("grip".to_string()))?;
            let (ga, gb) = req_pair(g, "z_mm")?;
            if gb - ga < min_grip - 1e-7 {
                return Err(ScError::ValueError(
                    "Retained grip span is below the preserved minimum".to_string(),
                ));
            }
            let protected = contact_region(g)?;
            let lost = _volume(&_cut(&protected, &current)?)?;
            if lost > 1e-4 {
                return Err(ScError::ValueError(format!(
                    "Regrip lacks retained contact material: {lost:.6} mm3"
                )));
            }
            let (acc_lo, acc_hi) = req_pair(s, "access_z_mm")?;
            // Nose remains within the measured local interval at the stop end.
            // Adjacent shoulders are protected by the actual STEP solid.
            let entry = if direction == 1.0 {
                hi + n + clearance
            } else {
                lo - n - clearance
            };
            let stop = if direction == 1.0 { lo + n } else { hi - n };
            let clear = initial_radius + sign * (n + clearance);
            for level in 1..=count {
                level_opt = Some(level);
                if let Some(cb) = progress.as_mut() {
                    cb(&format!(
                        "{side} local preparation: setup {}, radial pass {level}/{count}",
                        sid + 1
                    ));
                }
                let radius = initial_radius
                    + (crest - initial_radius) * (level as f64) / (count as f64)
                    + sign * n;
                let points: [[f64; 2]; 5] = [
                    [entry, clear],
                    [entry, radius],
                    [stop, radius],
                    [stop, clear],
                    [entry, clear],
                ];
                for (index, pair) in points.windows(2).enumerate() {
                    index_opt = Some(index);
                    let a = pair[0];
                    let b = pair[1];
                    move_endpoints = Some((a, b));
                    if ![a, b].iter().all(|p| {
                        acc_lo <= p[0] && p[0] <= acc_hi && 0.0 <= p[1] && p[1] <= max_radius
                    }) {
                        return Err(ScError::ValueError(
                            "Local profile exceeds declared access / machine travel".to_string(),
                        ));
                    }
                    let cut_shape = cutter(tool, (a[0], a[1]), (b[0], b[1]), direction)?;
                    let removal = revolved_regions(&boundaries(&cut_shape)?)?;
                    let contact = common_volume(&removal, &current)?;
                    let cutting = index == 1 || index == 2; // Controlled feed retract clears the finite nose corner.
                    if !cutting && contact > 1e-6 {
                        return Err(ScError::ValueError(format!(
                            "Local preparation rapid intersects stock: {contact:.6} mm3"
                        )));
                    }
                    for (obstacle_index, obstacle) in fixtures.iter().enumerate() {
                        let hit = common_volume(&removal, obstacle)?;
                        if hit > 1e-6 {
                            let mut failure = JsonMap::new();
                            failure.insert(
                                "check".to_string(),
                                Value::String("local_cutter_fixture_interference".to_string()),
                            );
                            failure.insert(
                                "fixture_index".to_string(),
                                Value::from(obstacle_index as i64),
                            );
                            failure.insert("intersection_mm3".to_string(), Value::from(hit));
                            failure.insert("limit_mm3".to_string(), Value::from(1e-6));
                            failure.insert("clearance_mm".to_string(), Value::from(clearance));
                            failure.insert(
                                "mode".to_string(),
                                Value::String(if cutting { "feed" } else { "rapid" }.to_string()),
                            );
                            failure.insert(
                                "tool_id".to_string(),
                                tool.get("assembly_id").cloned().unwrap_or(Value::Null),
                            );
                            failure.insert(
                                "tool_basis".to_string(),
                                Value::String(
                                    "inventory nose radius; declared teaching noncutting envelope"
                                        .to_string(),
                                ),
                            );
                            failure.insert(
                                "workholding_basis".to_string(),
                                contract.get("basis").cloned().unwrap_or_else(|| {
                                    Value::String("declared geometry".to_string())
                                }),
                            );
                            failure
                                .insert("original_surfaces".to_string(), Value::Array(Vec::new()));
                            failure.insert(
                                "surface_scope".to_string(),
                                Value::String(
                                    "Generated fixture envelope surfaces, not original STEP faces"
                                        .to_string(),
                                ),
                            );
                            if diagnostics {
                                let fs = affected_faces(obstacle, &removal)?;
                                failure.insert(
                                    "fixture_surfaces".to_string(),
                                    Value::Array(fs.into_iter().map(Value::Object).collect()),
                                );
                                let mut raw = contract.clone();
                                raw.insert("clearance_mm".to_string(), Value::from(0.0));
                                let raw_obstacles = fixture_solids(&raw, sid)?;
                                let raw_obstacle = &raw_obstacles[obstacle_index];
                                failure.insert(
                                    "unexpanded_fixture_intersection_mm3".to_string(),
                                    Value::from(common_volume(&removal, raw_obstacle)?),
                                );
                                let inter_shape = _boolean("common", &removal, obstacle)?;
                                let sc = scene(
                                    &[
                                        ("Original STEP", original, "lightgray", 0.15),
                                        (
                                            "Retained stock before failed move",
                                            &current,
                                            "steelblue",
                                            0.12,
                                        ),
                                        ("Assumed grip / fixture", raw_obstacle, "slategray", 0.15),
                                        ("Required clearance envelope", obstacle, "purple", 0.15),
                                        ("Failing nose sweep", &removal, "orange", 0.4),
                                        ("Clearance interference", &inter_shape, "red", 1.0),
                                    ],
                                    Some(SceneMotion::Meridional(&[a, b])),
                                )?;
                                failure.insert("scene".to_string(), Value::Object(sc));
                            }
                            attempt.insert("failed_check".to_string(), Value::Object(failure));
                            return Err(ScError::ValueError(format!(
                                "Local preparation cutter intersects retained grip clearance: {hit:.6} mm3"
                            )));
                        }
                    }
                    let missing = if cutting {
                        common_volume(original, &removal)?
                    } else {
                        0.0
                    };
                    if missing > 1e-6 {
                        return Err(ScError::ValueError(format!(
                            "Local preparation gouges original STEP: {missing:.6} mm3"
                        )));
                    }
                    let after = if cutting {
                        _cut(&current, &removal)?
                    } else {
                        current.clone()
                    };
                    for poly in &tool_bodies {
                        let bs = body_sweep(poly, (a[0], a[1]), (b[0], b[1]), direction)?;
                        let body = revolved_regions(&boundaries(&bs)?)?;
                        for obstacle in std::iter::once(&after).chain(fixtures.iter()) {
                            let hit = common_volume(&body, obstacle)?;
                            if hit > 1e-6 {
                                return Err(ScError::ValueError(format!(
                                    "Local preparation holder collision: {hit:.6} mm3"
                                )));
                            }
                        }
                    }
                    let vol_after = _volume(&after)?;
                    let vol_cur = _volume(&current)?;
                    let mut h = JsonMap::new();
                    h.insert(
                        "start".to_string(),
                        Value::Array(vec![Value::from(a[0]), Value::from(a[1])]),
                    );
                    h.insert(
                        "end".to_string(),
                        Value::Array(vec![Value::from(b[0]), Value::from(b[1])]),
                    );
                    h.insert(
                        "mode".to_string(),
                        Value::String(if cutting { "feed" } else { "rapid" }.to_string()),
                    );
                    h.insert("stock_volume_mm3".to_string(), Value::from(vol_after));
                    h.insert("removed_mm3".to_string(), Value::from(vol_cur - vol_after));
                    history.push(Value::Object(h));
                    current = after;
                }
            }
            Ok(())
        })();

        match attempt_res {
            Ok(()) => {
                attempts.push(attempt);
                result.insert(
                    "attempts".to_string(),
                    Value::Array(attempts.into_iter().map(Value::Object).collect()),
                );
                result.insert("ok".to_string(), Value::Bool(true));
                result.insert("setup".to_string(), Value::from(sid as i64));
                result.insert("history".to_string(), Value::Array(history));
                result.insert("issues".to_string(), Value::Array(Vec::new()));
                result.insert(
                    "final_volume_mm3".to_string(),
                    Value::from(_volume(&current)?),
                );
                result.insert("nose_error_bound_mm".to_string(), Value::from(0.001));
                return Ok((result, current));
            }
            Err(exc) => {
                let msg = exc.message().to_string();
                if let Some(arr) = attempt.get_mut("issues").and_then(Value::as_array_mut) {
                    arr.push(Value::String(msg.clone()));
                }
                attempt.insert(
                    "completed_moves".to_string(),
                    Value::from(history.len() as i64),
                );
                let mut fc = attempt
                    .get("failed_check")
                    .and_then(Value::as_object)
                    .cloned()
                    .unwrap_or_default();
                fc.insert("message".to_string(), Value::String(msg));
                fc.insert(
                    "radial_pass".to_string(),
                    level_opt
                        .map(|v| Value::from(v as i64))
                        .unwrap_or(Value::Null),
                );
                fc.insert(
                    "move_in_pass".to_string(),
                    index_opt
                        .map(|v| Value::from(v as i64))
                        .unwrap_or(Value::Null),
                );
                fc.insert(
                    "motion_endpoints".to_string(),
                    match move_endpoints {
                        Some((a, b)) => Value::Array(vec![
                            Value::Array(vec![Value::from(a[0]), Value::from(a[1])]),
                            Value::Array(vec![Value::from(b[0]), Value::from(b[1])]),
                        ]),
                        None => Value::Null,
                    },
                );
                attempt.insert("failed_check".to_string(), Value::Object(fc));
                attempts.push(attempt);
            }
        }
    }

    let mut dedup: IndexSet<String> = IndexSet::new();
    for att in &attempts {
        if let Some(iss) = att.get("issues").and_then(Value::as_array) {
            for item in iss {
                if let Some(s) = item.as_str() {
                    dedup.insert(s.to_string());
                }
            }
        }
    }
    result.insert(
        "attempts".to_string(),
        Value::Array(attempts.into_iter().map(Value::Object).collect()),
    );
    result.insert(
        "issues".to_string(),
        Value::Array(dedup.into_iter().map(Value::String).collect()),
    );
    Ok((result, stock.clone()))
}
