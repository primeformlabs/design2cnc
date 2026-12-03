//! Bridge independently interpreted G32 execution into native screw replay.
//!
//! The first function needs only NC and the initial machine/tool/setup contract.
//! Target properties are used later to validate and label passes, never to derive
//! their lead, endpoints, feed, spindle direction or phase increment.
//! Ported 1:1 from `lathe_cam/nc_thread.py`.

use sc_py::{py_round0, IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{MotionEvent, MotionStream};
use crate::nc_interpreter::{execute_program, parse_program, NCInitialState};

pub struct InterpretedThreadPasses {
    pub passes: Vec<JsonMap<String, Value>>,
    pub execution: MotionStream,
    pub scope: String,
}

// py: lathe_cam/nc_thread.py::interpret_thread_passes @ 79f99af82c2c
pub fn interpret_thread_passes(
    text: &str,
    initial: &NCInitialState,
) -> ScResult<InterpretedThreadPasses> {
    let parsed = parse_program(text, None)?;
    let executed = execute_program(&parsed, initial)?;
    let motions: Vec<&MotionEvent> = executed
        .events
        .iter()
        .filter(|e| {
            matches!(
                e.kind.as_str(),
                "rapid" | "linear" | "synchronized" | "arc_cw" | "arc_ccw"
            )
        })
        .collect();
    let mut passes: Vec<JsonMap<String, Value>> = Vec::new();
    if motions.is_empty() || motions.len() % 5 != 0 {
        return Err(ScError::ValueError(
            "Incomplete synchronized pass".to_string(),
        ));
    }
    for chunk in motions.chunks_exact(5) {
        let (entry, approach, cut, pullout, ret) =
            (chunk[0], chunk[1], chunk[2], chunk[3], chunk[4]);
        if entry.kind != "rapid"
            || !matches!(approach.kind.as_str(), "rapid" | "synchronized")
            || cut.kind != "synchronized"
            || pullout.kind != "synchronized"
            || ret.kind != "rapid"
        {
            return Err(ScError::ValueError(
                "Unsupported synchronized pass motion".to_string(),
            ));
        }
        let signed = cut
            .synchronization
            .as_ref()
            .and_then(|s| s.signed_lead_mm)
            .ok_or_else(|| ScError::ValueError("missing signed lead".to_string()))?;
        for (label, mv) in [
            ("entry feed", approach),
            ("cut feed", cut),
            ("pullout feed", pullout),
        ] {
            if let Some(sync) = &mv.synchronization {
                if let Some(s_lead) = sync.signed_lead_mm {
                    if (s_lead - signed).abs() > 1e-7 {
                        return Err(ScError::ValueError(format!(
                            "NC {label} changes synchronized lead within a pass"
                        )));
                    }
                }
            }
        }
        let ret_end = ret
            .end
            .as_ref()
            .ok_or_else(|| ScError::ValueError("missing return endpoint".to_string()))?;
        let entry_end = entry
            .end
            .as_ref()
            .ok_or_else(|| ScError::ValueError("missing entry endpoint".to_string()))?;
        let ret_z = ret_end.linear_mm["Z"].unwrap();
        let ret_r = ret_end.linear_mm["R"].unwrap();
        let entry_z = entry_end.linear_mm["Z"].unwrap();
        let entry_r = entry_end.linear_mm["R"].unwrap();
        if (ret_z - entry_z).abs() > 1e-7 || (ret_r - entry_r).abs() > 1e-7 {
            return Err(ScError::ValueError(
                "NC return does not reach pass clearance / entry".to_string(),
            ));
        }
        let reference = if approach.synchronization.is_some() {
            approach.start.as_ref()
        } else {
            cut.start.as_ref()
        }
        .ok_or_else(|| ScError::ValueError("missing synchronization reference".to_string()))?;
        let phase = reference
            .spindle_phase_deg
            .ok_or_else(|| ScError::ValueError("missing spindle phase".to_string()))?;
        let ref_z = reference.linear_mm["Z"].unwrap();
        let mut points: Vec<[f64; 3]> = Vec::with_capacity(4);
        for pt in [
            entry.end.as_ref().unwrap(),
            approach.end.as_ref().unwrap(),
            cut.end.as_ref().unwrap(),
            pullout.end.as_ref().unwrap(),
        ] {
            let pz = pt.linear_mm["Z"].unwrap();
            let pr = pt.linear_mm["R"].unwrap();
            points.push([pz, pr, phase + 360.0 * (pz - ref_z) / signed]);
        }
        // Q on a continuation is a real phase jump and must not be concealed by
        // reconstructing that endpoint from the first synchronized block.
        for (mv, pt) in [(cut, points[2]), (pullout, points[3])] {
            let mv_phase = mv
                .end
                .as_ref()
                .and_then(|e| e.spindle_phase_deg)
                .ok_or_else(|| ScError::ValueError("missing continuation phase".to_string()))?;
            if ((mv_phase - pt[2] + 180.0).rem_euclid(360.0) - 180.0).abs() > 1e-7 {
                return Err(ScError::ValueError(
                    "NC continuation changes spindle phase".to_string(),
                ));
            }
        }
        let mut pass = JsonMap::new();
        pass.insert(
            "points".to_string(),
            Value::Array(
                points
                    .iter()
                    .map(|p| {
                        Value::Array(vec![
                            Value::from(p[0]),
                            Value::from(p[1]),
                            Value::from(p[2]),
                        ])
                    })
                    .collect(),
            ),
        );
        pass.insert(
            "return_point".to_string(),
            Value::Array(vec![
                Value::from(points[0][0]),
                Value::from(points[0][1]),
                Value::from(points[0][2]),
            ]),
        );
        pass.insert(
            "entry_mode".to_string(),
            Value::String(
                if approach.synchronization.is_some() {
                    "synchronized"
                } else {
                    "rapid"
                }
                .to_string(),
            ),
        );
        pass.insert("lead_mm".to_string(), Value::from(signed.abs()));
        pass.insert("signed_lead_mm".to_string(), Value::from(signed));
        passes.push(pass);
    }
    Ok(InterpretedThreadPasses {
        passes,
        execution: executed,
        scope: "NC-only endpoints, signed lead and unwrapped spindle-phase increments".to_string(),
    })
}

// py: lathe_cam/nc_thread.py::bind_thread_requirements @ 7feeaece2b75
pub fn bind_thread_requirements(
    interpreted: &InterpretedThreadPasses,
    parameters: &JsonMap<String, Value>,
    tool: &JsonMap<String, Value>,
) -> ScResult<JsonMap<String, Value>> {
    // Validate original thread requirements after interpretation has completed.
    let mut passes = interpreted.passes.clone();
    let mut counts: IndexMap<i64, i64> = IndexMap::new();
    let param_signed = parameters
        .get("signed_lead_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("signed_lead_mm".to_string()))?;
    let param_lead = parameters
        .get("lead_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("lead_mm".to_string()))?;
    let param_phase_z = parameters
        .get("phase_z_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("phase_z_mm".to_string()))?;
    let param_pitch = parameters
        .get("pitch_mm")
        .and_then(Value::as_f64)
        .ok_or_else(|| ScError::KeyError("pitch_mm".to_string()))?;
    let param_starts = parameters
        .get("starts")
        .and_then(Value::as_i64)
        .ok_or_else(|| ScError::KeyError("starts".to_string()))?;

    for p in &mut passes {
        let signed = p["signed_lead_mm"].as_f64().unwrap();
        let lead = p["lead_mm"].as_f64().unwrap();
        if (signed - param_signed).abs() > 1e-7 || (lead - param_lead).abs() > 1e-7 {
            return Err(ScError::ValueError(
                "NC lead/hand differs from geometry requirement".to_string(),
            ));
        }
        let ref_idx = if p.get("entry_mode").and_then(Value::as_str) == Some("synchronized") {
            0
        } else {
            1
        };
        let ref_pt = p["points"].as_array().unwrap()[ref_idx].as_array().unwrap();
        let ref_z = ref_pt[0].as_f64().unwrap();
        let ref_deg = ref_pt[2].as_f64().unwrap();
        let phase = ref_z - signed * ref_deg / 360.0;
        let start = py_round0((phase - param_phase_z) / param_pitch)?.rem_euclid(param_starts);
        let expected = 360.0 * (ref_z - param_phase_z - (start as f64) * param_pitch) / signed;
        if ((ref_deg - expected + 180.0).rem_euclid(360.0) - 180.0).abs() > 1e-5 {
            return Err(ScError::ValueError(
                "NC spindle phase differs from geometry".to_string(),
            ));
        }
        // Whole revolutions are equivalent azimuths. This only chooses the
        // native verifier's canonical integer turn, never changes the motion.
        let turns = 360.0 * (py_round0((expected - ref_deg) / 360.0)? as f64);
        if let Some(pts) = p.get_mut("points").and_then(Value::as_array_mut) {
            for pt in pts {
                if let Some(arr) = pt.as_array_mut() {
                    let cur = arr[2].as_f64().unwrap();
                    arr[2] = Value::from(cur + turns);
                }
            }
        }
        if let Some(ret_pt) = p.get_mut("return_point").and_then(Value::as_array_mut) {
            let cur = ret_pt[2].as_f64().unwrap();
            ret_pt[2] = Value::from(cur + turns);
        }
        let pass_idx = counts.get(&start).copied().unwrap_or(0);
        p.insert("start_index".to_string(), Value::from(start));
        p.insert("pass_index".to_string(), Value::from(pass_idx));
        counts.insert(start, pass_idx + 1);
    }

    let mut out = JsonMap::new();
    out.insert(
        "schema_version".to_string(),
        Value::String("synchronized-thread-ir/v1".to_string()),
    );
    out.insert("parameters".to_string(), Value::Object(parameters.clone()));
    out.insert("tool".to_string(), Value::Object(tool.clone()));
    out.insert(
        "passes".to_string(),
        Value::Array(passes.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "nc_reconstruction_basis".to_string(),
        Value::String("NC-only execution followed by requirement validation".to_string()),
    );
    Ok(out)
}
