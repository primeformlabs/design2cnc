//! Execution time from independent motion; synchronization uses axial lead.
//!
//! Spindle acceleration, index waits, and servo acceleration remain unmeasured.
//! Engine wiring can consume this utility without substituting mm/min for mm/rev.
//! Linear CSS motion integrates the commanded RPM, including the G50 clamp.
//! Arc timing retains the initial commanded RPM.
//! Ported 1:1 from `lathe_cam/nc_timing.py`.

use std::f64::consts::PI;

use sc_py::{
    py_isclose, py_mod_f64, py_sort_by_key, py_sum_f64, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::cam_resources::{finite_f64, finite_opt, MotionEvent, MotionStream};

// py: lathe_cam/nc_timing.py::_arc_length @ 4cbeec792ef0
pub fn _arc_length(event: &MotionEvent) -> ScResult<f64> {
    let center = &event.arc_center_offset_mm;
    let (Some(start_pt), Some(end_pt)) = (event.start.as_ref(), event.end.as_ref()) else {
        return Err(ScError::ValueError(
            "arc timing requires a ZR center in one registered frame".to_string(),
        ));
    };
    let center_zr = center.len() == 2 && center.contains_key("Z") && center.contains_key("R");
    let start_zr = start_pt.linear_mm.len() == 2
        && start_pt.linear_mm.contains_key("Z")
        && start_pt.linear_mm.contains_key("R");
    let end_zr = end_pt.linear_mm.len() == 2
        && end_pt.linear_mm.contains_key("Z")
        && end_pt.linear_mm.contains_key("R");
    if event.plane.as_deref() != Some("ZR")
        || !center_zr
        || start_pt.frame_id != end_pt.frame_id
        || !start_zr
        || !end_zr
    {
        return Err(ScError::ValueError(
            "arc timing requires a ZR center in one registered frame".to_string(),
        ));
    }
    let all_finite = center.values().all(|&v| finite_opt(v))
        && start_pt.linear_mm.values().all(|&v| finite_opt(v))
        && end_pt.linear_mm.values().all(|&v| finite_opt(v));
    if !all_finite {
        return Err(ScError::ValueError(
            "arc timing geometry unresolved".to_string(),
        ));
    }
    let cz = center["Z"].unwrap();
    let cr = center["R"].unwrap();
    let sz = start_pt.linear_mm["Z"].unwrap();
    let sr = start_pt.linear_mm["R"].unwrap();
    let ez = end_pt.linear_mm["Z"].unwrap();
    let er = end_pt.linear_mm["R"].unwrap();

    let start = (-cz, -cr);
    let end = (ez - sz - cz, er - sr - cr);
    let radius = sc_py::py_hypot(start.0, start.1);
    if radius <= 0.0 || (radius - sc_py::py_hypot(end.0, end.1)).abs() > 1e-5 {
        return Err(ScError::ValueError(
            "arc timing radius mismatch".to_string(),
        ));
    }
    let a = start.1.atan2(start.0);
    let b = end.1.atan2(end.0);
    let raw_sweep = if event.kind == "arc_cw" { a - b } else { b - a };
    let mut sweep = py_mod_f64(raw_sweep, 2.0 * PI)?;
    if start_pt.linear_mm == end_pt.linear_mm {
        sweep = 2.0 * PI;
    }
    if sweep <= 0.0 {
        return Err(ScError::ValueError(
            "arc timing sweep unresolved".to_string(),
        ));
    }
    Ok(radius * sweep)
}

// py: lathe_cam/nc_timing.py::_linear_css_time @ dc0f69f84623
pub fn _linear_css_time(event: &MotionEvent, length: f64) -> ScResult<f64> {
    let vc_param = event.parameters.get("vc_m_min");
    let clamp_param = event.parameters.get("max_rpm");
    let feed_opt = event.feed.value;
    let vc_opt = vc_param.and_then(|p| p.value.as_f64());
    let clamp_opt = clamp_param.and_then(|p| p.value.as_f64());
    if ![feed_opt, vc_opt, clamp_opt]
        .iter()
        .all(|&v| v.is_some_and(|x| finite_f64(x) && x > 0.0))
    {
        return Err(ScError::ValueError(
            "CSS timing feed/speed/clamp unresolved".to_string(),
        ));
    }
    let (Some(start_pt), Some(end_pt)) = (event.start.as_ref(), event.end.as_ref()) else {
        return Err(ScError::ValueError(
            "CSS timing requires registered RZ geometry".to_string(),
        ));
    };
    let start_rz = start_pt.linear_mm.len() == 2
        && start_pt.linear_mm.contains_key("R")
        && start_pt.linear_mm.contains_key("Z");
    let end_rz = end_pt.linear_mm.len() == 2
        && end_pt.linear_mm.contains_key("R")
        && end_pt.linear_mm.contains_key("Z");
    if start_pt.frame_id != end_pt.frame_id
        || !start_rz
        || !end_rz
        || !start_pt.linear_mm.values().all(|&v| finite_opt(v))
        || !end_pt.linear_mm.values().all(|&v| finite_opt(v))
    {
        return Err(ScError::ValueError(
            "CSS timing requires registered RZ geometry".to_string(),
        ));
    }
    let feed = feed_opt.unwrap();
    let vc = vc_opt.unwrap();
    let clamp = clamp_opt.unwrap();
    let scale = 2.0 * PI / (1000.0 * vc);
    let r0 = start_pt.linear_mm["R"].unwrap();
    let dr = end_pt.linear_mm["R"].unwrap() - r0;
    let end_rpm = event.parameters.get("spindle_rpm_end");
    let end_rpm_val = end_rpm.and_then(|p| p.value.as_f64());
    // A radial work offset can make programmed X differ from spindle radius.
    // Do not integrate that radius unless it agrees with interpreted CSS RPM.
    for (r, rpm_opt) in [(r0, event.spindle_rpm), (r0 + dr, end_rpm_val)] {
        let expected = 1.0 / (1.0 / clamp).max(scale * r.abs());
        match rpm_opt {
            Some(rpm) if finite_f64(rpm) && rpm > 0.0 && py_isclose(rpm, expected, 1e-9, 0.0)? => {}
            _ => {
                return Err(ScError::ValueError(
                    "CSS timing spindle radius/RPM registration unresolved".to_string(),
                ));
            }
        }
    }
    // 1/RPM = max(1/clamp, scale*abs(R)). Split at both clamp crossings.
    let boundary = 1.0 / (clamp * scale);
    let mut fractions = vec![0.0_f64, 1.0_f64];
    if dr != 0.0 {
        for r in [-boundary, boundary] {
            let t = (r - r0) / dr;
            if t > 0.0 && t < 1.0 {
                fractions.push(t);
            }
        }
    }
    py_sort_by_key(&mut fractions, |&t| PyFloat(t), false);
    let reciprocal = |t: f64| (1.0 / clamp).max(scale * (r0 + dr * t).abs());
    let integral = py_sum_f64(
        fractions
            .windows(2)
            .map(|w| (w[1] - w[0]) * (reciprocal(w[0]) + reciprocal(w[1])) / 2.0),
        0.0,
    );
    Ok(60.0 * length * integral / feed)
}

// py: lathe_cam/nc_timing.py::execution_time @ 35da043a68a2
pub fn execution_time(
    stream: &MotionStream,
    rapid_mm_min: f64,
) -> ScResult<JsonMap<String, Value>> {
    if stream.current_identity()? != stream.content_sha256 {
        return Err(ScError::ValueError("motion identity stale".to_string()));
    }
    if !finite_f64(rapid_mm_min) || rapid_mm_min <= 0.0 {
        return Err(ScError::ValueError(
            "positive rapid rate required".to_string(),
        ));
    }
    let mut cutting = 0.0_f64;
    let mut rapid = 0.0_f64;
    let mut dwell = 0.0_f64;
    for e in &stream.events {
        if e.kind == "dwell" {
            let secs = e
                .parameters
                .get("seconds")
                .and_then(|p| p.value.as_f64())
                .ok_or_else(|| ScError::KeyError("seconds".to_string()))?;
            dwell += secs;
        }
        let (Some(start_pt), Some(end_pt)) = (e.start.as_ref(), e.end.as_ref()) else {
            continue;
        };
        let mut length = if matches!(e.kind.as_str(), "arc_cw" | "arc_ccw") {
            _arc_length(e)?
        } else {
            let mut sum_sq = 0.0_f64;
            for (k, sv) in &start_pt.linear_mm {
                let s = sv.ok_or_else(|| ScError::TypeError("None coordinate".to_string()))?;
                let ev = end_pt
                    .linear_mm
                    .get(k)
                    .copied()
                    .flatten()
                    .ok_or_else(|| ScError::KeyError(k.clone()))?;
                let d = ev - s;
                sum_sq += d * d;
            }
            sum_sq.sqrt()
        };
        if e.kind == "rapid" {
            rapid += 60.0 * length / rapid_mm_min;
            continue;
        }
        let rate: Option<f64> = if let Some(sync) = e.synchronization.as_ref() {
            let lead = sync.lead_mm;
            if !finite_opt(lead)
                || lead.unwrap() <= 0.0
                || e.feed.mode != "synchronized_lead"
                || e.feed.unit.as_deref() != Some("mm/rev")
                || e.feed.value != lead
            {
                return Err(ScError::ValueError(
                    "synchronized lead unresolved".to_string(),
                ));
            }
            let ez = end_pt
                .linear_mm
                .get("Z")
                .copied()
                .flatten()
                .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
            let sz = start_pt
                .linear_mm
                .get("Z")
                .copied()
                .flatten()
                .ok_or_else(|| ScError::KeyError("Z".to_string()))?;
            length = (ez - sz).abs();
            if finite_opt(e.spindle_rpm) {
                Some(lead.unwrap() * e.spindle_rpm.unwrap())
            } else {
                None
            }
        } else if e.feed.mode == "per_revolution" {
            if e.kind == "linear"
                && e.parameters
                    .get("spindle_mode")
                    .and_then(|p| p.value.as_str())
                    == Some("css")
            {
                cutting += _linear_css_time(e, length)?;
                continue;
            }
            if finite_opt(e.feed.value) && finite_opt(e.spindle_rpm) {
                Some(e.feed.value.unwrap() * e.spindle_rpm.unwrap())
            } else {
                None
            }
        } else if e.feed.mode == "per_minute" {
            e.feed.value
        } else {
            return Err(ScError::ValueError(
                "motion time feed mode unresolved".to_string(),
            ));
        };
        if !finite_opt(rate) || rate.unwrap() <= 0.0 {
            return Err(ScError::ValueError(
                "motion time feed/spindle unresolved".to_string(),
            ));
        }
        cutting += 60.0 * length / rate.unwrap();
    }

    let mut out = JsonMap::new();
    out.insert("cutting_s".to_string(), Value::from(cutting));
    out.insert("rapid_s".to_string(), Value::from(rapid));
    out.insert("dwell_s".to_string(), Value::from(dwell));
    out.insert("total_s".to_string(), Value::from(cutting + rapid + dwell));
    out.insert(
        "basis".to_string(),
        Value::String(
            "commanded rpm/feed; linear CSS integrated; arcs use initial rpm; acceleration and index waits excluded"
                .to_string(),
        ),
    );
    Ok(out)
}
