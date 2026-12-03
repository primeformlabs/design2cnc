//! The chuck and the jaws of a turning setup as (Z, R) half-sections (step-classifier#318).

use std::collections::BTreeMap;

use d2cnc_clipper::CT_INTERSECTION;
use sc_py::{IndexMap, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::{MotionStream, ToolContract};
use crate::fast_check::{self as fc, FastCheckError};

pub const PROFILE_PATH: &str = "machine.envelope.chuck_jaw_profile";
pub const UNCONFIRMED: &[Option<&str>] = &[None, Some("assumed"), Some("unverified")];
// The axial gap that every tool part keeps in front of the jaw face (the default parting scrap).
pub const JAW_CLEARANCE_MM: f64 = 2.0;

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_f64(v: Option<&Value>, key: &str) -> ScResult<f64> {
    opt_f64(v).ok_or_else(|| ScError::KeyError(key.to_string()))
}

fn is_unconfirmed(state: Option<&Value>) -> bool {
    match state {
        None | Some(Value::Null) => true,
        Some(Value::String(s)) => matches!(s.as_str(), "assumed" | "unverified"),
        _ => false,
    }
}

// py: lathe_cam/chuck_jaws.py::_positive @ 11e9ae381ca1
pub fn _positive(value: Option<&Value>) -> bool {
    opt_f64(value).is_some_and(|v| v.is_finite() && v > 0.0)
}

// py: lathe_cam/chuck_jaws.py::_chuck_fragment @ da43bede26ff
pub fn _chuck_fragment(request: &JsonMap<String, Value>) -> (JsonMap<String, Value>, &'static str) {
    let machine = request.get("machine").and_then(Value::as_object);
    let (raw, path) = if let Some(m) = machine.filter(|m| !m.is_empty()) {
        (m.get("chuck").and_then(Value::as_object), "machine.chuck")
    } else {
        let options = request.get("options").and_then(Value::as_object);
        (
            options
                .and_then(|o| o.get("chuck"))
                .and_then(Value::as_object),
            "options.chuck",
        )
    };
    (raw.cloned().unwrap_or_default(), path)
}

// py: lathe_cam/chuck_jaws.py::sizes @ 9ace00cb088f
pub fn sizes(
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    workholding: &JsonMap<String, Value>,
) -> ScResult<(IndexMap<String, f64>, Vec<String>)> {
    let (raw, _path) = _chuck_fragment(request);
    let envelope = machine.get("envelope").and_then(Value::as_object);
    let profile = envelope
        .and_then(|e| e.get("chuck_jaw_profile"))
        .and_then(Value::as_object);
    let profile_states = profile
        .and_then(|p| p.get("field_verification"))
        .and_then(Value::as_object);
    let mut assumed: Vec<String> = Vec::new();
    let mut out_raw: IndexMap<&'static str, Option<&Value>> = IndexMap::new();

    let mut diameter = raw.get("diameter_mm");
    if !_positive(diameter) {
        diameter = envelope.and_then(|e| e.get("chuck_size_mm"));
        let state = envelope
            .and_then(|e| e.get("field_verification"))
            .and_then(Value::as_object)
            .and_then(|fv| fv.get("chuck_size_mm"));
        if is_unconfirmed(state) {
            assumed.push("machine.envelope.chuck_size_mm".to_string());
        }
    }
    out_raw.insert("chuck_diameter_mm", diameter);

    let soft = workholding.get("jaws").and_then(Value::as_str) == Some("soft");
    let blank = raw.get("soft_jaw_blank").and_then(Value::as_object);
    for (key, blank_key) in [
        ("jaw_height_mm", "height_mm"),
        ("jaw_length_mm", "length_mm"),
    ] {
        let mut value = if soft {
            blank.and_then(|b| b.get(blank_key))
        } else {
            None
        };
        if !_positive(value) {
            value = profile.and_then(|p| p.get(key));
            if is_unconfirmed(profile_states.and_then(|ps| ps.get(key))) {
                assumed.push(format!("{PROFILE_PATH}.{key}"));
            }
        }
        out_raw.insert(key, value);
    }

    out_raw.insert(
        "chuck_body_length_mm",
        profile.and_then(|p| p.get("chuck_body_length_mm")),
    );
    if is_unconfirmed(profile_states.and_then(|ps| ps.get("chuck_body_length_mm"))) {
        assumed.push(format!("{PROFILE_PATH}.chuck_body_length_mm"));
    }

    let missing: Vec<&str> = out_raw
        .iter()
        .filter(|(_, &v)| !_positive(v))
        .map(|(&k, _)| k)
        .collect();
    if !missing.is_empty() {
        return Err(ScError::ValueError(format!(
            "chuck or jaw size unknown: {}",
            missing.join(", ")
        )));
    }
    let out: IndexMap<String, f64> = out_raw
        .into_iter()
        .map(|(k, v)| (k.to_string(), opt_f64(v).unwrap()))
        .collect();
    Ok((out, assumed))
}

// py: lathe_cam/chuck_jaws.py::sections @ cf1645b63440
pub fn sections(
    workholding: &JsonMap<String, Value>,
    stock_spec: &JsonMap<String, Value>,
    size: &IndexMap<String, f64>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let grip = val_f64(workholding.get("grip_length_mm"), "grip_length_mm")?;
    let gap = opt_f64(workholding.get("part_in_jaw_bore_mm"))
        .filter(|&v| v != 0.0)
        .or_else(|| opt_f64(workholding.get("thread_in_jaw_bore_mm")).filter(|&v| v != 0.0))
        .unwrap_or(0.0);
    let jaws = workholding.get("soft_jaws").and_then(Value::as_object);
    let dia = jaws
        .and_then(|j| opt_f64(j.get("bore_diameter_mm")).filter(|&v| v != 0.0))
        .unwrap_or(val_f64(
            workholding.get("grip_diameter_mm"),
            "grip_diameter_mm",
        )?);
    let radius = dia / 2.0;
    let z_min = val_f64(stock_spec.get("z_min_mm"), "z_min_mm")?;
    let face = z_min + gap + grip;
    let pocket = face - grip - gap;
    let jaw_height = *size
        .get("jaw_height_mm")
        .ok_or_else(|| ScError::KeyError("jaw_height_mm".to_string()))?;
    let jaw_length = *size
        .get("jaw_length_mm")
        .ok_or_else(|| ScError::KeyError("jaw_length_mm".to_string()))?;
    let chuck_dia = *size
        .get("chuck_diameter_mm")
        .ok_or_else(|| ScError::KeyError("chuck_diameter_mm".to_string()))?;
    let body_len = *size
        .get("chuck_body_length_mm")
        .ok_or_else(|| ScError::KeyError("chuck_body_length_mm".to_string()))?;

    let chuck = face - jaw_height.max(grip + gap);
    let outer = radius + jaw_length;
    let step_val = jaws
        .and_then(|j| j.get("step"))
        .and_then(Value::as_object)
        .and_then(|s| s.get("diameter_mm"));
    let jaw_pts: Vec<(f64, f64)> = if jaws.and_then(|j| j.get("form")).and_then(Value::as_str)
        == Some("stepped")
        && _positive(step_val)
        && opt_f64(step_val).unwrap() / 2.0 < radius
        && pocket > chuck
    {
        let sr = opt_f64(step_val).unwrap() / 2.0;
        vec![
            (chuck, sr),
            (pocket, sr),
            (pocket, radius),
            (face, radius),
            (face, outer),
            (chuck, outer),
        ]
    } else {
        vec![
            (chuck, radius),
            (face, radius),
            (face, outer),
            (chuck, outer),
        ]
    };

    let rc = chuck_dia / 2.0;
    let body_pts = vec![
        (chuck - body_len, 0.0),
        (chuck, 0.0),
        (chuck, rc),
        (chuck - body_len, rc),
    ];

    let to_val = |pts: Vec<(f64, f64)>| -> Value {
        Value::Array(
            pts.into_iter()
                .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        )
    };

    let mut jaw_row = JsonMap::new();
    jaw_row.insert("object".to_string(), Value::String("jaws".to_string()));
    jaw_row.insert("section_zr_mm".to_string(), to_val(jaw_pts));
    jaw_row.insert("jaw_face_z_mm".to_string(), Value::from(face));

    let mut chuck_row = JsonMap::new();
    chuck_row.insert("object".to_string(), Value::String("chuck".to_string()));
    chuck_row.insert("section_zr_mm".to_string(), to_val(body_pts));
    chuck_row.insert("chuck_face_z_mm".to_string(), Value::from(chuck));

    Ok(vec![jaw_row, chuck_row])
}

// py: lathe_cam/chuck_jaws.py::setup_fixtures @ e722d5faaf52
pub fn setup_fixtures(
    request: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    workholding: &JsonMap<String, Value>,
    stock_spec: &JsonMap<String, Value>,
) -> (
    Option<Vec<JsonMap<String, Value>>>,
    Result<Vec<String>, String>,
    Option<f64>,
) {
    let attempt = (|| -> ScResult<(Vec<JsonMap<String, Value>>, Vec<String>, f64)> {
        let (size, assumed) = sizes(request, machine, workholding)?;
        let found = sections(workholding, stock_spec, &size)?;
        let face_z = val_f64(found[0].get("jaw_face_z_mm"), "jaw_face_z_mm")?;
        Ok((found, assumed, face_z))
    })();
    match attempt {
        Ok((found, assumed, face_z)) => (Some(found), Ok(assumed), Some(face_z)),
        Err(exc) => (None, Err(exc.message().to_string()), None),
    }
}

// py: lathe_cam/chuck_jaws.py::clearance_need @ dc498e8205c7
pub fn clearance_need(
    streams: &[MotionStream],
    tools: &IndexMap<String, ToolContract>,
    jaw_face_z: f64,
    grip_radius: f64,
    clearance: f64,
) -> Result<f64, FastCheckError> {
    let limit = jaw_face_z + clearance;
    let mut shapes: BTreeMap<String, (Vec<(f64, f64)>, Vec<(f64, f64)>)> = BTreeMap::new();
    let mut lowest: Option<f64> = None;

    for stream in streams {
        for event in &stream.events {
            if event.start.is_none()
                || event.end.is_none()
                || !matches!(
                    event.kind.as_str(),
                    "rapid" | "linear" | "arc_cw" | "arc_ccw"
                )
            {
                continue;
            }
            let tid = event
                .tool_id
                .as_deref()
                .ok_or_else(|| ScError::KeyError("tool_id".to_string()))?;
            if !shapes.contains_key(tid) {
                let tool = tools
                    .get(tid)
                    .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
                shapes.insert(tid.to_string(), fc::tool_shapes(tool)?);
            }
            let (cutter_poly, holder_poly) = &shapes[tid];
            for (a, b) in fc::_event_paths(event)? {
                for polygon in [cutter_poly, holder_poly] {
                    let region = fc::sweep(polygon, a, b);
                    let Some(b_box) = fc::_box(&region) else {
                        continue;
                    };
                    if (b_box.0 as f64) / fc::SCALE >= limit
                        || (b_box.3 as f64) / fc::SCALE <= grip_radius
                    {
                        continue;
                    }
                    let band = vec![fc::_int(&[
                        ((b_box.0 as f64) / fc::SCALE - 1.0, grip_radius),
                        (limit, grip_radius),
                        (limit, (b_box.3 as f64) / fc::SCALE + 1.0),
                        (
                            (b_box.0 as f64) / fc::SCALE - 1.0,
                            (b_box.3 as f64) / fc::SCALE + 1.0,
                        ),
                    ])];
                    let inside = fc::_clip(&region, &band, CT_INTERSECTION);
                    if !inside.is_empty() {
                        if let Some(ibox) = fc::_box(&inside) {
                            let z = (ibox.0 as f64) / fc::SCALE;
                            lowest = Some(match lowest {
                                None => z,
                                Some(prev) => prev.min(z),
                            });
                        }
                    }
                }
            }
        }
    }
    Ok(match lowest {
        None => 0.0,
        Some(low) => 0.0_f64.max(limit - low),
    })
}
