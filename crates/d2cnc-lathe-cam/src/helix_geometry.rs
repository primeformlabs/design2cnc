//! Screw-geometry evidence, independent of tool dimensions and thread standards.
//! Ported 1:1 from `lathe_cam/helix_geometry.py`.

use std::f64::consts::PI;

use sc_np::{norm, np_cross, np_dot, np_max, np_median, np_min, np_polyfit, np_ptp, np_unwrap};
use sc_py::{
    py_min_by_key, py_mod_f64, py_sort_by_key, JsonMap, PyFloat, ScError, ScResult, Value,
};

// py: lathe_cam/helix_geometry.py::fit_screw_geometry @ 05241b2273a9
pub fn fit_screw_geometry(
    fragments: &[Vec<Vec<f64>>],
    origin: &[f64],
    axis: &[f64],
    radial: &[f64],
    starts: Option<i64>,
    fit_tolerance_mm: f64,
) -> ScResult<Value> {
    if axis.len() != 3
        || radial.len() != 3
        || origin.len() != 3
        || !axis.iter().all(|v| v.is_finite())
        || !radial.iter().all(|v| v.is_finite())
        || !origin.iter().all(|v| v.is_finite())
    {
        return Err(ScError::ValueError(
            "finite screw frame required".to_string(),
        ));
    }
    let a_norm = norm(axis);
    let u_norm = norm(radial);
    let a = [axis[0] / a_norm, axis[1] / a_norm, axis[2] / a_norm];
    let u = [radial[0] / u_norm, radial[1] / u_norm, radial[2] / u_norm];
    let o = [origin[0], origin[1], origin[2]];
    if !a.iter().all(|v| v.is_finite())
        || !u.iter().all(|v| v.is_finite())
        || np_dot(&a, &u).abs() > 1e-9
    {
        return Err(ScError::ValueError(
            "orthonormal screw frame required".to_string(),
        ));
    }
    let v = np_cross(a, u);
    let mut fits: Vec<JsonMap<String, Value>> = Vec::new();
    let mut fit_leads: Vec<f64> = Vec::new();
    let mut fit_tapers: Vec<f64> = Vec::new();
    let mut fit_axial_res: Vec<f64> = Vec::new();
    let mut fit_radial_res: Vec<f64> = Vec::new();

    for points in fragments {
        if points.len() < 3
            || points
                .iter()
                .any(|row| row.len() != 3 || !row.iter().all(|val| val.is_finite()))
        {
            return Err(ScError::ValueError(
                "at least three finite points per helix fragment required".to_string(),
            ));
        }
        let n = points.len();
        let mut z = Vec::with_capacity(n);
        let mut x = Vec::with_capacity(n);
        let mut y = Vec::with_capacity(n);
        let mut raw_theta = Vec::with_capacity(n);
        let mut r = Vec::with_capacity(n);
        for row in points {
            let p = [row[0] - o[0], row[1] - o[1], row[2] - o[2]];
            let zi = np_dot(&p, &a);
            let xi = np_dot(&p, &u);
            let yi = np_dot(&p, &v);
            z.push(zi);
            x.push(xi);
            y.push(yi);
            raw_theta.push(yi.atan2(xi));
            r.push(sc_np::np_hypot_scalar(xi, yi));
        }
        let theta = np_unwrap(&raw_theta);
        if np_ptp(&theta) < 1e-3 || np_min(&r) <= 0.0 {
            return Err(ScError::ValueError(
                "insufficient angular evidence".to_string(),
            ));
        }
        let poly_tz = np_polyfit(&theta, &z, 1).map_err(ScError::ValueError)?;
        let (slope, intercept) = (poly_tz[0], poly_tz[1]);
        let poly_zr = np_polyfit(&z, &r, 1).map_err(ScError::ValueError)?;
        let (taper, r0) = (poly_zr[0], poly_zr[1]);

        let axial_diffs: Vec<f64> = z
            .iter()
            .zip(theta.iter())
            .map(|(&zi, &ti)| (zi - (slope * ti + intercept)).abs())
            .collect();
        let radial_diffs: Vec<f64> = r
            .iter()
            .zip(z.iter())
            .map(|(&ri, &zi)| (ri - (taper * zi + r0)).abs())
            .collect();
        let signed_lead_mm = slope * 2.0 * PI;
        let axial_residual_mm = np_max(&axial_diffs);
        let radial_residual_mm = np_max(&radial_diffs);
        let z_min = np_min(&z);
        let z_max = np_max(&z);

        fit_leads.push(signed_lead_mm);
        fit_tapers.push(taper);
        fit_axial_res.push(axial_residual_mm);
        fit_radial_res.push(radial_residual_mm);

        let mut fit = JsonMap::new();
        fit.insert("signed_lead_mm".to_string(), Value::from(signed_lead_mm));
        fit.insert("phase_z_mm".to_string(), Value::from(intercept));
        fit.insert("radius_intercept_mm".to_string(), Value::from(r0));
        fit.insert("taper_dr_dz".to_string(), Value::from(taper));
        fit.insert(
            "axial_residual_mm".to_string(),
            Value::from(axial_residual_mm),
        );
        fit.insert(
            "radial_residual_mm".to_string(),
            Value::from(radial_residual_mm),
        );
        fit.insert(
            "z_range".to_string(),
            Value::Array(vec![Value::from(z_min), Value::from(z_max)]),
        );
        fits.push(fit);
    }

    if fits.is_empty() {
        return Err(ScError::ValueError("helix fragments required".to_string()));
    }
    let lead = np_median(&fit_leads);
    let mut errors: Vec<Value> = Vec::new();
    let bad_lead = lead.abs() < 1e-6
        || (0..fits.len()).any(|i| {
            (fit_leads[i] - lead).abs() > fit_tolerance_mm
                || fit_axial_res[i].max(fit_radial_res[i]) > fit_tolerance_mm
        });
    if bad_lead {
        errors.push(Value::String(
            "variable_lead_or_non_screw_geometry".to_string(),
        ));
    }
    if let Some(s) = starts {
        if s < 1 {
            return Err(ScError::ValueError(
                "independently established positive integer starts required".to_string(),
            ));
        }
    } else {
        errors.push(Value::String("starts_unresolved".to_string()));
    }
    let taper = np_median(&fit_tapers);
    if fit_tapers.iter().any(|&t| (t - taper).abs() > 1e-5) {
        errors.push(Value::String("inconsistent_taper".to_string()));
    }

    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String(if errors.is_empty() {
            "recognized".to_string()
        } else {
            "unresolved".to_string()
        }),
    );
    out.insert("issues".to_string(), Value::Array(errors));
    out.insert(
        "form".to_string(),
        Value::String(if taper.abs() < 1e-7 {
            "cylindrical".to_string()
        } else {
            "tapered".to_string()
        }),
    );
    out.insert("signed_lead_mm".to_string(), Value::from(lead));
    out.insert("lead_mm".to_string(), Value::from(lead.abs()));
    out.insert(
        "pitch_mm".to_string(),
        match starts {
            Some(s) if s != 0 => Value::from(lead.abs() / (s as f64)),
            _ => Value::Null,
        },
    );
    out.insert(
        "starts".to_string(),
        starts.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "handedness".to_string(),
        Value::String(if lead > 0.0 {
            "right".to_string()
        } else {
            "left".to_string()
        }),
    );
    out.insert("taper_dr_dz".to_string(), Value::from(taper));
    out.insert(
        "fragments".to_string(),
        Value::Array(fits.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "evidence_scope".to_string(),
        Value::String("sampled_edge_fits".to_string()),
    );
    out.insert("continuous_error_bound_mm".to_string(), Value::Null);
    out.insert("manufacturing_standard".to_string(), Value::Null);
    Ok(Value::Object(out))
}

// py: lathe_cam/helix_geometry.py::resolve_phase @ 7e19d63cb704
pub fn resolve_phase<F>(
    mut sample_radius: F,
    z_mm: f64,
    signed_lead_mm: f64,
    starts: i64,
    side: &str,
    sampling_steps: usize,
    axial_tolerance_mm: f64,
) -> ScResult<Value>
where
    F: FnMut(f64) -> Option<f64>,
{
    if (side != "internal" && side != "external")
        || starts < 1
        || (sampling_steps as i64) < 8 * starts
        || signed_lead_mm == 0.0
    {
        return Err(ScError::ValueError(
            "invalid phase evidence contract".to_string(),
        ));
    }
    let sign = if side == "external" { 1.0 } else { -1.0 };
    let period = 2.0 * PI;
    let mut value = |t: f64| -> ScResult<f64> {
        let wrapped = py_mod_f64(t, period)?;
        let r = sample_radius(wrapped);
        match r {
            Some(rv) if rv.is_finite() => Ok(sign * rv),
            _ => Err(ScError::ValueError(
                "thread section unavailable".to_string(),
            )),
        }
    };
    let h = period / (sampling_steps as f64);
    let mut values = Vec::with_capacity(sampling_steps);
    for i in 0..sampling_steps {
        values.push(value((i as f64) * h)?);
    }
    // Flat crests can contain tiny extrema from imported surface evaluation.
    // Locate connected root basins before refining: extrema of a crest are not
    // additional thread starts.
    let low = np_min(&values);
    let high = np_max(&values);
    if high - low <= 1e-10 {
        return Err(ScError::ValueError(
            "thread phase has no resolved radial variation".to_string(),
        ));
    }
    let threshold = (low + high) / 2.0;
    let inside: Vec<bool> = values.iter().map(|&v| v < threshold).collect();
    let mut edges = Vec::new();
    for i in 0..sampling_steps {
        let prev = if i == 0 { sampling_steps - 1 } else { i - 1 };
        if inside[i] && !inside[prev] {
            edges.push(i);
        }
    }
    let mut minima = Vec::new();
    for edge in edges {
        let mut basin = Vec::new();
        let mut index = edge;
        while inside[index % sampling_steps] && basin.len() < sampling_steps {
            basin.push(index % sampling_steps);
            index += 1;
        }
        if let Some(best) = py_min_by_key(basin.into_iter(), |&i| PyFloat(values[i])) {
            minima.push(best);
        }
    }
    if minima.len() != (starts as usize) {
        return Err(ScError::ValueError(
            "phase extrema disagree with independent start count".to_string(),
        ));
    }
    let mut centres = Vec::with_capacity(minima.len());
    let mut uncertainty = 0.0_f64;
    for i in minima {
        let mut lo = ((i as isize - 1) as f64) * h;
        let mut hi = ((i + 1) as f64) * h;
        // Interval contraction, no cutter dimensions or target modification.
        for _ in 0..100 {
            if signed_lead_mm.abs() * (hi - lo) / period <= axial_tolerance_mm {
                break;
            }
            let c = hi - (hi - lo) * 0.6180339887498949;
            let d = lo + (hi - lo) * 0.6180339887498949;
            if value(c)? < value(d)? {
                hi = d;
            } else {
                lo = c;
            }
        }
        centres.push(py_mod_f64((lo + hi) / 2.0, period)?);
        let u = signed_lead_mm.abs() * (hi - lo) / period;
        if u > uncertainty {
            uncertainty = u;
        }
    }
    py_sort_by_key(&mut centres, |&c| PyFloat(c), false);
    let starts_u = starts as usize;
    let mut gaps = Vec::with_capacity(starts_u);
    for i in 0..starts_u {
        let diff = centres[(i + 1) % starts_u] - centres[i];
        gaps.push(py_mod_f64(diff, period)?);
    }
    if starts > 1
        && gaps
            .iter()
            .any(|&g| (g - period / (starts as f64)).abs() > 2.0 * h)
    {
        return Err(ScError::ValueError(
            "thread starts are not uniformly phased".to_string(),
        ));
    }

    let mut out = JsonMap::new();
    out.insert(
        "phase_z_mm".to_string(),
        Value::from(z_mm - signed_lead_mm * centres[0] / period),
    );
    out.insert("phase_uncertainty_mm".to_string(), Value::from(uncertainty));
    out.insert(
        "phase_method".to_string(),
        Value::String("adaptive_section_extremum".to_string()),
    );
    out.insert(
        "phase_sampling_steps".to_string(),
        Value::from(sampling_steps as i64),
    );
    out.insert("root_flat_required".to_string(), Value::Bool(false));
    Ok(Value::Object(out))
}

// py: lathe_cam/helix_geometry.py::classify_termination @ e5a8685ceb9b
pub fn classify_termination(
    modeled_extent: &[f64],
    usable_extent: Option<Value>,
    entry_relief: Option<Value>,
    exit_relief: Option<Value>,
) -> ScResult<Value> {
    if modeled_extent.len() != 2
        || !modeled_extent.iter().all(|v| v.is_finite())
        || modeled_extent[0] >= modeled_extent[1]
    {
        return Err(ScError::ValueError(
            "invalid modeled thread extent".to_string(),
        ));
    }
    let unknown_status = || {
        let mut m = JsonMap::new();
        m.insert("status".to_string(), Value::String("unknown".to_string()));
        Value::Object(m)
    };
    let is_truthy = |v: &Value| match v {
        Value::Null => false,
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0),
        Value::String(s) => !s.is_empty(),
        Value::Array(a) => !a.is_empty(),
        Value::Object(o) => !o.is_empty(),
    };
    let entry = entry_relief
        .filter(|v| is_truthy(v))
        .unwrap_or_else(unknown_status);
    let exit = exit_relief
        .filter(|v| is_truthy(v))
        .unwrap_or_else(unknown_status);
    let full_form_length_known = usable_extent.as_ref().is_some_and(|v| !v.is_null());

    let mut out = JsonMap::new();
    out.insert(
        "modeled_extent_mm".to_string(),
        Value::Array(modeled_extent.iter().copied().map(Value::from).collect()),
    );
    out.insert(
        "usable_extent_mm".to_string(),
        usable_extent.unwrap_or(Value::Null),
    );
    out.insert("entry".to_string(), entry);
    out.insert("exit".to_string(), exit);
    out.insert(
        "requirements".to_string(),
        Value::Array(vec![
            Value::String("thread_root".to_string()),
            Value::String("thread_flanks".to_string()),
            Value::String("thread_crests".to_string()),
            Value::String("thread_entry".to_string()),
            Value::String("thread_exit".to_string()),
        ]),
    );
    out.insert(
        "full_form_length_known".to_string(),
        Value::Bool(full_form_length_known),
    );
    out.insert("complete".to_string(), Value::Bool(false));
    Ok(Value::Object(out))
}
