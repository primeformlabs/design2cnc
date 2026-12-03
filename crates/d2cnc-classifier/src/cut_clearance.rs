use sc_py::{JsonMap, ScError, ScResult, Value};

pub const DEFAULT_HOLE_CLEARANCE_THICKNESSES: f64 = 2.0;

// py: classifier/cut_clearance.py::bend_setback_mm @ 17aadd699945
pub fn bend_setback_mm(radius_mm: f64, angle_deg: f64) -> f64 {
    radius_mm * (angle_deg.abs().to_radians() / 2.0).tan()
}

// py: classifier/cut_clearance.py::cut_clearance_from_corner_mm @ 1df60cc2e55a
pub fn cut_clearance_from_corner_mm(
    radius_mm: f64,
    angle_deg: f64,
    thickness_mm: f64,
    thicknesses: f64,
) -> f64 {
    let radius = radius_mm;
    let setback = bend_setback_mm(radius, angle_deg);
    let base = if radius >= setback { radius } else { setback };
    base + thicknesses * thickness_mm
}

// py: classifier/cut_clearance.py::cut_clearance_from_tangent_mm @ 2c0c66c66ece
pub fn cut_clearance_from_tangent_mm(
    radius_mm: f64,
    angle_deg: f64,
    thickness_mm: f64,
    thicknesses: f64,
) -> f64 {
    let radius = radius_mm;
    let delta = radius - bend_setback_mm(radius, angle_deg);
    let base = if delta >= 0.0 { delta } else { 0.0 };
    base + thicknesses * thickness_mm
}

// py: classifier/cut_clearance.py::hole_clearance_thicknesses @ 9e1578b05ef3
pub fn hole_clearance_thicknesses(
    policy: Option<&JsonMap<String, Value>>,
) -> ScResult<(f64, bool)> {
    let value = policy.and_then(|p| p.get("hole_clearance_thicknesses"));
    let Some(val) = value else {
        return Ok((DEFAULT_HOLE_CLEARANCE_THICKNESSES, true));
    };
    if val.is_null() {
        return Ok((DEFAULT_HOLE_CLEARANCE_THICKNESSES, true));
    }
    let parsed = match val {
        Value::Number(n) => n.as_f64(),
        _ => None,
    };
    match parsed {
        Some(v) if v.is_finite() && v >= 0.0 => Ok((v, false)),
        _ => Err(ScError::ValueError(
            "feasibility_policy.hole_clearance_thicknesses must be a number of 0 or more"
                .to_string(),
        )),
    }
}
