//! Independent finished-part vs target comparison for lathe machining verification.
//!
//! Does NOT import or call compensation routines — cutting boundaries must already be
//! resolved by the caller. Numerical budgets here are verification discretization
//! limits, not drawing tolerances.

use sc_py::{py_round, py_sorted_by_key, BTreeSet, IndexMap, JsonMap, PyFloat, ScResult, Value};

use crate::teaching_replay::{face, state};

/// Verification budgets (not drawing tolerances)
pub const MACHINING_COMPARE_BUDGETS: &[(&str, f64)] = &[
    ("diameter_abs_mm", 0.05),
    ("length_abs_mm", 0.10),
    ("chamfer_radius_abs_mm", 0.15),
    ("radial_sample_abs_mm", 0.15),
    ("z_sample_step_mm", 0.5),
];

fn nextafter(x: f64, y: f64) -> f64 {
    if x.is_nan() || y.is_nan() {
        return f64::NAN;
    }
    if x == y {
        return y;
    }
    if x == 0.0 {
        return if y > 0.0 {
            f64::from_bits(1)
        } else {
            f64::from_bits((1_u64 << 63) | 1)
        };
    }
    let bits = x.to_bits();
    let next_bits = if (y > x) == (x > 0.0) {
        bits + 1
    } else {
        bits - 1
    };
    f64::from_bits(next_bits)
}

fn as_f(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn budgets_to_json(budgets: &IndexMap<String, f64>) -> Value {
    let mut m = JsonMap::new();
    for (k, &v) in budgets {
        m.insert(k.clone(), Value::from(v));
    }
    Value::Object(m)
}

// py: lathe_cam/machining_compare.py::machining_compare_budgets @ cee726e50281
pub fn machining_compare_budgets() -> IndexMap<String, f64> {
    let mut m = IndexMap::new();
    for &(k, v) in MACHINING_COMPARE_BUDGETS {
        m.insert(k.to_string(), v);
    }
    m
}

// py: lathe_cam/machining_compare.py::compare_finished_stock_to_target @ 93acc306b43a
#[allow(clippy::too_many_arguments)]
pub fn compare_finished_stock_to_target(
    finished_component_stock: &JsonMap<String, Value>,
    target_od_polyline: &[JsonMap<String, Value>],
    target_z_min_mm: f64,
    target_z_max_mm: f64,
    target_max_od_mm: f64,
    target_min_od_mm: Option<f64>,
    target_id_polyline: Option<&[JsonMap<String, Value>]>,
) -> JsonMap<String, Value> {
    let budgets = machining_compare_budgets();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut samples: Vec<JsonMap<String, Value>> = Vec::new();

    if finished_component_stock
        .get("verification_status")
        .and_then(Value::as_str)
        == Some("unresolved")
    {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("stock_material_unresolved"));
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from("Upstream stock removal is unresolved."),
        );
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::from("unresolved"));
        out.insert("ok".to_string(), Value::from(false));
        out.insert("budgets".to_string(), budgets_to_json(&budgets));
        out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
        return out;
    }

    let ivs_arr = finished_component_stock
        .get("intervals")
        .and_then(Value::as_array);
    if finished_component_stock.is_empty() || ivs_arr.is_none_or(|a| a.is_empty()) {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::from("finished_component_undefined"),
        );
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from("Finished component could not be isolated after part-off."),
        );
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::from("unresolved"));
        out.insert("ok".to_string(), Value::from(false));
        out.insert(
            "reason".to_string(),
            Value::from("finished_component_stock_missing"),
        );
        out.insert("budgets".to_string(), budgets_to_json(&budgets));
        out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
        return out;
    }

    if target_od_polyline.len() < 2 {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("target_profile_missing"));
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from("Target OD polyline unavailable for machining compare."),
        );
        let mut out = JsonMap::new();
        out.insert("status".to_string(), Value::from("unresolved"));
        out.insert("ok".to_string(), Value::from(false));
        out.insert("reason".to_string(), Value::from("target_polyline_missing"));
        out.insert("budgets".to_string(), budgets_to_json(&budgets));
        out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
        return out;
    }

    let z_lo = target_z_min_mm;
    let z_hi = target_z_max_mm;
    // Split at EVERY stock and target knot. On each open interval the stock is
    // constant and target boundaries linear: their extrema occur at the ends.
    // One-sided samples preserve vertical shoulders without matching a nearby Z.
    let mut breaks: BTreeSet<PyFloat> = BTreeSet::new();
    breaks.insert(PyFloat(z_lo));
    breaks.insert(PyFloat(z_hi));
    for point in target_od_polyline
        .iter()
        .chain(target_id_polyline.unwrap_or(&[]).iter())
    {
        if let Some(z) = as_f(point.get("z_mm")) {
            breaks.insert(PyFloat(z));
        }
    }
    let ivs = ivs_arr.unwrap();
    for iv_val in ivs {
        if let Some(iv) = iv_val.as_object() {
            if let Some(z0) = as_f(iv.get("z0_mm")) {
                breaks.insert(PyFloat(z0));
            }
            if let Some(z1) = as_f(iv.get("z1_mm")) {
                breaks.insert(PyFloat(z1));
            }
        }
    }
    let ordered: Vec<f64> = breaks
        .into_iter()
        .map(|p| p.0)
        .filter(|&z| z_lo <= z && z <= z_hi)
        .collect();

    let mut missing_max: f64 = 0.0;
    let mut excess_max: f64 = 0.0;
    for win in ordered.windows(2) {
        let (a, b) = (win[0], win[1]);
        // OCC/STEP knots differing below 10 nm are the same numerical station.
        if b - a <= 1e-8 {
            continue;
        }
        let mid = (a + b) / 2.0;
        let iv = ivs.iter().filter_map(Value::as_object).find(|iv| {
            as_f(iv.get("z0_mm")).unwrap_or(0.0) < mid && mid < as_f(iv.get("z1_mm")).unwrap_or(0.0)
        });
        for z in [nextafter(a, b), nextafter(b, a)] {
            let target_r = _radius_at_z(target_od_polyline, z);
            let mut target_id = Some(0.0);
            if let Some(id_poly) = target_id_polyline.filter(|p| !p.is_empty()) {
                let id_lo = id_poly
                    .iter()
                    .filter_map(|p| as_f(p.get("z_mm")))
                    .fold(f64::INFINITY, f64::min);
                let id_hi = id_poly
                    .iter()
                    .filter_map(|p| as_f(p.get("z_mm")))
                    .fold(f64::NEG_INFINITY, f64::max);
                if id_lo <= z && z <= id_hi {
                    target_id = _radius_at_z(id_poly, z);
                }
            }
            let (Some(tr), Some(ti)) = (target_r, target_id) else {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::from("target_material_unresolved"),
                );
                iss.insert("severity".to_string(), Value::from("error"));
                iss.insert(
                    "explanation".to_string(),
                    Value::from("Invalid target material interval."),
                );
                let mut out = JsonMap::new();
                out.insert("status".to_string(), Value::from("unresolved"));
                out.insert("ok".to_string(), Value::from(false));
                out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                out.insert("budgets".to_string(), budgets_to_json(&budgets));
                return out;
            };
            if ti > tr {
                let mut iss = JsonMap::new();
                iss.insert(
                    "code".to_string(),
                    Value::from("target_material_unresolved"),
                );
                iss.insert("severity".to_string(), Value::from("error"));
                iss.insert(
                    "explanation".to_string(),
                    Value::from("Invalid target material interval."),
                );
                let mut out = JsonMap::new();
                out.insert("status".to_string(), Value::from("unresolved"));
                out.insert("ok".to_string(), Value::from(false));
                out.insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
                out.insert("budgets".to_string(), budgets_to_json(&budgets));
                return out;
            }
            let Some(iv_obj) = iv else {
                missing_max = missing_max.max(tr - ti);
                continue;
            };
            let sr = as_f(iv_obj.get("od_radius_mm")).unwrap_or(0.0);
            let si = as_f(iv_obj.get("id_radius_mm")).unwrap_or(0.0);
            if si >= sr {
                missing_max = missing_max.max(tr - ti);
            } else {
                missing_max = missing_max.max(tr - sr).max(si - ti);
                excess_max = excess_max.max(sr - tr).max(ti - si);
            }
            let mut samp = JsonMap::new();
            samp.insert("z_mm".to_string(), Value::from(z));
            samp.insert("target_od_r".to_string(), Value::from(tr));
            samp.insert("stock_od_r".to_string(), Value::from(sr));
            samp.insert("target_id_r".to_string(), Value::from(ti));
            samp.insert("stock_id_r".to_string(), Value::from(si));
            samples.push(samp);
        }
    }

    // Critical dimensions
    let stock_len = _stock_length(finished_component_stock);
    let length_err = stock_len.map(|sl| (sl - (z_hi - z_lo)).abs());
    let max_stock_dia = _max_stock_od(finished_component_stock);
    let dia_err = max_stock_dia.map(|md| (md - target_max_od_mm).abs());

    if let Some(le) = length_err {
        if le > budgets["length_abs_mm"] {
            let mut iss = JsonMap::new();
            iss.insert(
                "code".to_string(),
                Value::from("finished_length_out_of_budget"),
            );
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "explanation".to_string(),
                Value::from(format!(
                    "Finished length error {le:.3} mm exceeds budget {:.3} mm.",
                    budgets["length_abs_mm"]
                )),
            );
            iss.insert(
                "measured_error_mm".to_string(),
                Value::from(py_round(le, 4)),
            );
            iss.insert(
                "budget_mm".to_string(),
                Value::from(budgets["length_abs_mm"]),
            );
            issues.push(iss);
        }
    }
    if let Some(de) = dia_err {
        if de > budgets["diameter_abs_mm"] {
            let msd = max_stock_dia.unwrap();
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("finished_od_out_of_budget"));
            iss.insert("severity".to_string(), Value::from("error"));
            iss.insert(
                "explanation".to_string(),
                Value::from(format!(
                    "Max OD error {de:.3} mm exceeds budget {:.3} mm (stock \u{00d8}{msd:.3} vs target \u{00d8}{target_max_od_mm:.3}).",
                    budgets["diameter_abs_mm"]
                )),
            );
            iss.insert(
                "measured_error_mm".to_string(),
                Value::from(py_round(de, 4)),
            );
            iss.insert(
                "budget_mm".to_string(),
                Value::from(budgets["diameter_abs_mm"]),
            );
            issues.push(iss);
        }
    }
    if missing_max > budgets["radial_sample_abs_mm"] {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::from("missing_material_vs_target"),
        );
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from(format!(
                "Missing radial material up to {missing_max:.3} mm vs target."
            )),
        );
        iss.insert(
            "measured_error_mm".to_string(),
            Value::from(py_round(missing_max, 4)),
        );
        iss.insert(
            "budget_mm".to_string(),
            Value::from(budgets["radial_sample_abs_mm"]),
        );
        issues.push(iss);
    }
    if excess_max > budgets["radial_sample_abs_mm"] {
        let mut iss = JsonMap::new();
        iss.insert("code".to_string(), Value::from("excess_material_vs_target"));
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from(format!(
                "Excess radial material up to {excess_max:.3} mm vs target."
            )),
        );
        iss.insert(
            "measured_error_mm".to_string(),
            Value::from(py_round(excess_max, 4)),
        );
        iss.insert(
            "budget_mm".to_string(),
            Value::from(budgets["radial_sample_abs_mm"]),
        );
        issues.push(iss);
    }

    // Chamfer / end diameters — sample inset from ends to avoid kerf boundary ambiguity
    if let (Some(min_od), Some(_)) = (target_min_od_mm, max_stock_dia) {
        let inset = 1.0_f64.min(0.1 * (z_hi - z_lo).abs());
        let end_r = _stock_od_at(finished_component_stock, z_lo + inset);
        let end_r2 = _stock_od_at(finished_component_stock, z_hi - inset);
        for (label, sr_opt) in [("rear", end_r), ("front", end_r2)] {
            let Some(sr) = sr_opt else {
                continue;
            };
            if min_od + 0.2 < target_max_od_mm {
                let sample_z = if label == "rear" {
                    z_lo + inset
                } else {
                    z_hi - inset
                };
                let Some(target_end) = _radius_at_z(target_od_polyline, sample_z) else {
                    continue;
                };
                let r_err = (sr - target_end).abs();
                if r_err > budgets["chamfer_radius_abs_mm"] {
                    let mut iss = JsonMap::new();
                    iss.insert("code".to_string(), Value::from("chamfer_end_out_of_budget"));
                    iss.insert("severity".to_string(), Value::from("error"));
                    iss.insert(
                        "explanation".to_string(),
                        Value::from(format!(
                            "{label} end radius error {r_err:.3} mm exceeds chamfer budget {:.3} mm.",
                            budgets["chamfer_radius_abs_mm"]
                        )),
                    );
                    iss.insert(
                        "measured_error_mm".to_string(),
                        Value::from(py_round(r_err, 4)),
                    );
                    iss.insert(
                        "budget_mm".to_string(),
                        Value::from(budgets["chamfer_radius_abs_mm"]),
                    );
                    issues.push(iss);
                }
            }
        }
    }

    let mut chamfers: Vec<JsonMap<String, Value>> = Vec::new();
    for pair in target_od_polyline.windows(2) {
        let (p, q) = (&pair[0], &pair[1]);
        let za = as_f(p.get("z_mm")).unwrap_or(0.0);
        let zb = as_f(q.get("z_mm")).unwrap_or(0.0);
        let ra = as_f(p.get("radius_mm").or_else(|| p.get("r_mm"))).unwrap_or(0.0);
        let rb = as_f(q.get("radius_mm").or_else(|| q.get("r_mm"))).unwrap_or(0.0);
        if (za - zb).abs() < 1e-8 || (ra - rb).abs() < 1e-8 {
            continue;
        }
        let lo_z = za.min(zb);
        let hi_z = za.max(zb);
        let err = samples
            .iter()
            .filter(|s| {
                let sz = as_f(s.get("z_mm")).unwrap_or(0.0);
                lo_z <= sz && sz <= hi_z
            })
            .map(|s| {
                (as_f(s.get("target_od_r")).unwrap_or(0.0)
                    - as_f(s.get("stock_od_r")).unwrap_or(0.0))
                .abs()
            })
            .reduce(f64::max)
            .unwrap_or(f64::INFINITY);
        let mut ch = JsonMap::new();
        ch.insert("z0_mm".to_string(), Value::from(za));
        ch.insert("z1_mm".to_string(), Value::from(zb));
        ch.insert("axial_length_mm".to_string(), Value::from((zb - za).abs()));
        ch.insert("radial_depth_mm".to_string(), Value::from((rb - ra).abs()));
        ch.insert(
            "target_angle_deg".to_string(),
            Value::from((rb - ra).abs().atan2((zb - za).abs()).to_degrees()),
        );
        ch.insert("max_radial_error_mm".to_string(), Value::from(err));
        ch.insert(
            "ok".to_string(),
            Value::from(err <= budgets["chamfer_radius_abs_mm"]),
        );
        chamfers.push(ch);
    }
    if chamfers
        .iter()
        .any(|c| c.get("ok") == Some(&Value::Bool(false)))
    {
        let mut iss = JsonMap::new();
        iss.insert(
            "code".to_string(),
            Value::from("chamfer_profile_out_of_budget"),
        );
        iss.insert("severity".to_string(), Value::from("error"));
        iss.insert(
            "explanation".to_string(),
            Value::from("A sloped target segment exceeds the full-segment radial budget."),
        );
        issues.push(iss);
    }

    let ok = issues.is_empty();
    let mut measured = JsonMap::new();
    measured.insert(
        "missing_radial_max_mm".to_string(),
        Value::from(py_round(missing_max, 4)),
    );
    measured.insert(
        "excess_radial_max_mm".to_string(),
        Value::from(py_round(excess_max, 4)),
    );
    measured.insert(
        "length_error_mm".to_string(),
        length_err
            .map(|e| Value::from(py_round(e, 4)))
            .unwrap_or(Value::Null),
    );
    measured.insert(
        "max_od_error_mm".to_string(),
        dia_err
            .map(|e| Value::from(py_round(e, 4)))
            .unwrap_or(Value::Null),
    );
    measured.insert(
        "finished_length_mm".to_string(),
        stock_len.map(Value::from).unwrap_or(Value::Null),
    );
    measured.insert(
        "finished_max_od_mm".to_string(),
        max_stock_dia.map(Value::from).unwrap_or(Value::Null),
    );

    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::from(if ok { "passed" } else { "failed" }),
    );
    out.insert("ok".to_string(), Value::from(ok));
    out.insert("budgets".to_string(), budgets_to_json(&budgets));
    out.insert("measured".to_string(), Value::Object(measured));
    out.insert(
        "sample_count".to_string(),
        Value::from(samples.len() as i64),
    );
    out.insert(
        "chamfer_checks".to_string(),
        Value::Array(chamfers.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "scope".to_string(),
        Value::from("rz_finished_component_vs_target_polyline"),
    );
    out.insert(
        "note".to_string(),
        Value::from("Budgets are verification discretization limits, not drawing tolerances."),
    );
    out
}

fn parse_loop_pts(loop_val: &Value) -> Vec<(f64, f64)> {
    loop_val
        .as_array()
        .map(|arr| {
            arr.iter()
                .filter_map(|p| {
                    let pa = p.as_array()?;
                    Some((as_f(pa.first())?, as_f(pa.get(1))?))
                })
                .collect()
        })
        .unwrap_or_default()
}

// py: lathe_cam/machining_compare.py::isolate_finished_component @ 3c7fc3138482
pub fn isolate_finished_component(
    stock: &JsonMap<String, Value>,
    finished_z_min_mm: f64,
    finished_z_max_mm: f64,
) -> ScResult<JsonMap<String, Value>> {
    if let Some(regions_val) = stock.get("rz_regions").filter(|v| !v.is_null()) {
        let station = (finished_z_min_mm + finished_z_max_mm) / 2.0;
        let empty_vec: Vec<Value> = Vec::new();
        let regions = regions_val.as_array().unwrap_or(&empty_vec);
        let parsed_regions: Vec<Vec<Vec<(f64, f64)>>> = regions
            .iter()
            .map(|r| {
                r.as_array()
                    .map(|loops| loops.iter().map(parse_loop_pts).collect())
                    .unwrap_or_default()
            })
            .collect();
        let mut candidates: Vec<&Vec<Vec<(f64, f64)>>> = parsed_regions
            .iter()
            .filter(|loops| {
                if loops.len() != 1 || loops[0].is_empty() {
                    return false;
                }
                let z_min = loops[0]
                    .iter()
                    .map(|&(z, _)| z)
                    .fold(f64::INFINITY, f64::min);
                let z_max = loops[0]
                    .iter()
                    .map(|&(z, _)| z)
                    .fold(f64::NEG_INFINITY, f64::max);
                z_min < station && station < z_max
            })
            .collect();
        // Prefer the axis-connected core when detached OD chips coexist. A tube
        // has no axis contact: accept it only when the station has one component.
        let cores: Vec<&Vec<Vec<(f64, f64)>>> = candidates
            .iter()
            .copied()
            .filter(|loops| {
                loops[0]
                    .iter()
                    .map(|&(_, r)| r)
                    .fold(f64::INFINITY, f64::min)
                    < 1e-7
            })
            .collect();
        if !cores.is_empty() {
            candidates = cores;
        }
        if candidates.len() == 1 {
            let sid = stock
                .get("stock_id")
                .and_then(Value::as_str)
                .unwrap_or("stock");
            let known =
                stock.get("verification_status").and_then(Value::as_str) != Some("unresolved");
            let sh = face(&candidates[0][0])?;
            let mut component = state(&sh, &format!("{sid}_finished_component"), known)?;
            let cand_min_z = candidates[0][0]
                .iter()
                .map(|&(z, _)| z)
                .fold(f64::INFINITY, f64::min);
            let separated = parsed_regions.iter().any(|p| {
                !p.is_empty()
                    && !p[0].is_empty()
                    && p[0]
                        .iter()
                        .map(|&(z, _)| z)
                        .fold(f64::NEG_INFINITY, f64::max)
                        < cand_min_z - 1e-7
            });
            let mut iso = JsonMap::new();
            iso.insert("status".to_string(), Value::from("selected"));
            iso.insert(
                "method".to_string(),
                Value::from("connected_rz_face_containing_axis_and_interior_station"),
            );
            iso.insert(
                "component_count".to_string(),
                Value::from(regions.len() as i64),
            );
            iso.insert("candidate_count".to_string(), Value::from(1_i64));
            iso.insert("separated".to_string(), Value::from(separated));
            component.insert("isolation".to_string(), Value::Object(iso));
            return Ok(component);
        }
        let mut out = JsonMap::new();
        out.insert("intervals".to_string(), Value::Array(Vec::new()));
        out.insert("verification_status".to_string(), Value::from("unresolved"));
        return Ok(out);
    }

    let ivs: Vec<JsonMap<String, Value>> = stock
        .get("intervals")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let ordered = py_sorted_by_key(ivs, |i| PyFloat(as_f(i.get("z0_mm")).unwrap_or(0.0)), false);
    let mut components: Vec<Vec<JsonMap<String, Value>>> = Vec::new();
    for iv in ordered {
        let od = as_f(iv.get("od_radius_mm")).unwrap_or(0.0);
        let id = as_f(iv.get("id_radius_mm")).unwrap_or(0.0);
        if od <= id {
            continue;
        }
        let attach = if let Some(last_comp) = components.last() {
            let last_iv = last_comp.last().unwrap();
            let last_z1 = as_f(last_iv.get("z1_mm")).unwrap_or(0.0);
            let last_od = as_f(last_iv.get("od_radius_mm")).unwrap_or(0.0);
            let last_id = as_f(last_iv.get("id_radius_mm")).unwrap_or(0.0);
            let cur_z0 = as_f(iv.get("z0_mm")).unwrap_or(0.0);
            (last_z1 - cur_z0).abs() <= 1e-9 && last_od.min(od) > last_id.max(id)
        } else {
            false
        };
        if attach {
            components.last_mut().unwrap().push(iv);
        } else {
            components.push(vec![iv]);
        }
    }
    let candidates: Vec<&Vec<JsonMap<String, Value>>> = components
        .iter()
        .filter(|c| {
            c.iter().any(|iv| {
                as_f(iv.get("z1_mm")).unwrap_or(0.0) > finished_z_min_mm
                    && as_f(iv.get("z0_mm")).unwrap_or(0.0) < finished_z_max_mm
            })
        })
        .collect();
    let sid = stock
        .get("stock_id")
        .and_then(Value::as_str)
        .unwrap_or("stock");
    let ver_status = stock
        .get("verification_status")
        .cloned()
        .unwrap_or_else(|| Value::from("known"));
    let selected_ivs: Vec<Value> = if candidates.len() == 1 {
        candidates[0].iter().cloned().map(Value::Object).collect()
    } else {
        Vec::new()
    };
    let mut iso = JsonMap::new();
    iso.insert(
        "status".to_string(),
        Value::from(if candidates.len() == 1 {
            "selected"
        } else {
            "unresolved"
        }),
    );
    iso.insert(
        "component_count".to_string(),
        Value::from(components.len() as i64),
    );
    iso.insert(
        "candidate_count".to_string(),
        Value::from(candidates.len() as i64),
    );
    iso.insert(
        "method".to_string(),
        Value::from("connected_material_intervals_no_target_clipping"),
    );
    let mut out = JsonMap::new();
    out.insert(
        "stock_id".to_string(),
        Value::from(format!("{sid}_finished_component")),
    );
    out.insert("kind".to_string(), Value::from("revolved_intervals"));
    out.insert("intervals".to_string(), Value::Array(selected_ivs));
    out.insert("verification_status".to_string(), ver_status);
    out.insert("isolation".to_string(), Value::Object(iso));
    Ok(out)
}

// py: lathe_cam/machining_compare.py::_radius_at_z @ c0b168930f60
pub fn _radius_at_z(poly: &[JsonMap<String, Value>], z_mm: f64) -> Option<f64> {
    if poly.is_empty() {
        return None;
    }
    let raw: Vec<(f64, f64)> = poly
        .iter()
        .map(|p| {
            let z = as_f(p.get("z_mm").or_else(|| p.get("z"))).unwrap_or(0.0);
            let r = if p.contains_key("r_mm") {
                as_f(p.get("r_mm")).unwrap_or(0.0)
            } else {
                as_f(p.get("radius_mm")).unwrap_or(0.0)
            };
            (z, r)
        })
        .collect();
    let pts = py_sorted_by_key(raw, |&(z, _)| PyFloat(z), false);
    if z_mm <= pts[0].0 {
        return Some(pts[0].1);
    }
    if z_mm >= pts[pts.len() - 1].0 {
        return Some(pts[pts.len() - 1].1);
    }
    for i in 0..(pts.len() - 1) {
        let (az, ar) = pts[i];
        let (bz, br) = pts[i + 1];
        if (az <= z_mm && z_mm <= bz) || (bz <= z_mm && z_mm <= az) {
            let dz = bz - az;
            if dz.abs() < 1e-12 {
                // Vertical shoulder: OD finished surface is the smaller radius.
                return Some(ar.min(br));
            }
            let t = (z_mm - az) / dz;
            return Some(ar + t * (br - ar));
        }
    }
    None
}

// py: lathe_cam/machining_compare.py::_stock_od_at @ 497785cb07da
pub fn _stock_od_at(stock: &JsonMap<String, Value>, z_mm: f64) -> Option<f64> {
    let ivs = stock.get("intervals").and_then(Value::as_array)?;
    for iv_val in ivs {
        let Some(iv) = iv_val.as_object() else {
            continue;
        };
        let z0 = as_f(iv.get("z0_mm")).unwrap_or(0.0);
        let z1 = as_f(iv.get("z1_mm")).unwrap_or(0.0);
        if z0.min(z1) - 1e-9 <= z_mm && z_mm <= z0.max(z1) + 1e-9 {
            return as_f(iv.get("od_radius_mm"));
        }
    }
    None
}

// py: lathe_cam/machining_compare.py::_stock_id_at @ 217b42dc2444
pub fn _stock_id_at(stock: &JsonMap<String, Value>, z_mm: f64) -> Option<f64> {
    let ivs = stock.get("intervals").and_then(Value::as_array)?;
    for iv_val in ivs {
        let Some(iv) = iv_val.as_object() else {
            continue;
        };
        let z0 = as_f(iv.get("z0_mm")).unwrap_or(0.0);
        let z1 = as_f(iv.get("z1_mm")).unwrap_or(0.0);
        if z0.min(z1) - 1e-9 <= z_mm && z_mm <= z0.max(z1) + 1e-9 {
            return Some(as_f(iv.get("id_radius_mm")).unwrap_or(0.0));
        }
    }
    None
}

// py: lathe_cam/machining_compare.py::_stock_length @ 37e9b2b76bde
pub fn _stock_length(stock: &JsonMap<String, Value>) -> Option<f64> {
    let ivs = stock
        .get("intervals")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())?;
    let z0 = ivs
        .iter()
        .filter_map(|v| v.as_object().and_then(|m| as_f(m.get("z0_mm"))))
        .fold(f64::INFINITY, f64::min);
    let z1 = ivs
        .iter()
        .filter_map(|v| v.as_object().and_then(|m| as_f(m.get("z1_mm"))))
        .fold(f64::NEG_INFINITY, f64::max);
    Some((z1 - z0).abs())
}

// py: lathe_cam/machining_compare.py::_max_stock_od @ 04585a0e6c63
pub fn _max_stock_od(stock: &JsonMap<String, Value>) -> Option<f64> {
    let ivs = stock
        .get("intervals")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())?;
    // Ignore hairline remnant bands from open shoulder ends / kerf edges.
    let mut dias: Vec<f64> = Vec::new();
    for iv_val in ivs {
        let Some(iv) = iv_val.as_object() else {
            continue;
        };
        let z0 = as_f(iv.get("z0_mm")).unwrap_or(0.0);
        let z1 = as_f(iv.get("z1_mm")).unwrap_or(0.0);
        if (z1 - z0).abs() < 0.1 {
            continue;
        }
        let od = as_f(iv.get("od_radius_mm")).unwrap_or(0.0);
        if od <= 1e-9 {
            continue;
        }
        dias.push(od * 2.0);
    }
    dias.into_iter().reduce(f64::max)
}
