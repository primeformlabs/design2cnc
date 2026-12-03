//! Bounded signed-radius cutter sweeps, shared by both stock backends.
//! Ported 1:1 from `lathe_cam/turning_axis.py`.

use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{ScError, ScResult, Value};

use crate::axial_holes::{qualified_centre_polygon, sweep_centre_polygon};
use crate::cam_resources::{finite, ToolContract};
use crate::milling_sweep::boolean;
use crate::teaching_replay::{face, hull};
use crate::tooling::known;

pub const MAX_PARTING_OVERTRAVEL_MM: f64 = 0.2;

// py: lathe_cam/turning_axis.py::qualify_axis_sweep @ ae04a9fd8cba
pub fn qualify_axis_sweep(
    polygon: &[(f64, f64)],
    start: (f64, f64),
    end: (f64, f64),
    tool: &ToolContract,
) -> ScResult<()> {
    let min_end_r = start.1.min(end.1);
    let mut min_poly_r = f64::INFINITY;
    for &p in polygon {
        for q in [start, end] {
            min_poly_r = min_poly_r.min(p.1 + q.1);
        }
    }
    if min_end_r >= 0.0 && min_poly_r >= 0.0 {
        return Ok(());
    }
    if matches!(
        tool.role.as_deref(),
        Some("bore" | "groove_internal" | "drill" | "center_drill" | "pilot_drill" | "ream")
    ) {
        return Ok(());
    }
    let allowance = if tool.role.as_deref() == Some("partoff") {
        MAX_PARTING_OVERTRAVEL_MM
    } else if matches!(
        tool.role.as_deref(),
        Some("face" | "od_rough" | "od_finish" | "od_profile")
    ) {
        let radius = tool.cutting.parameters.get("nose_radius_mm");
        if !known(radius)
            || !radius.is_some_and(|r| finite(&r.value))
            || radius
                .and_then(|r| r.value.as_f64())
                .is_none_or(|v| v <= 0.0)
        {
            return Err(ScError::ValueError(
                "axis-crossing facing requires a known insert nose radius".to_string(),
            ));
        }
        radius.unwrap().value.as_f64().unwrap()
    } else {
        return Err(ScError::ValueError(
            "axis-crossing turning cutter is not qualified".to_string(),
        ));
    };
    if min_end_r < -allowance - 1e-9 {
        return Err(ScError::ValueError(
            "turning axis overtravel exceeds the tool allowance".to_string(),
        ));
    }
    if (start.0 - end.0).abs() > 1e-9 {
        return Err(ScError::ValueError(
            "axis-crossing external cutter requires constant-Z radial motion".to_string(),
        ));
    }
    Ok(())
}

// py: lathe_cam/turning_axis.py::signed_sweep_section @ 84540dfc54e3
pub fn signed_sweep_section(
    polygon: &[(f64, f64)],
    start: (f64, f64),
    end: (f64, f64),
    tool: Option<&ToolContract>,
) -> ScResult<TopoDS_Shape> {
    // Clip at R0, reflect the negative half, then unite the meridian faces.
    if let Some(t) = tool {
        qualify_axis_sweep(polygon, start, end, t)?;
        if qualified_centre_polygon(t, polygon) {
            return sweep_centre_polygon(polygon, start, end, t);
        }
    }
    let mut shifted: Vec<(f64, f64)> = Vec::with_capacity(polygon.len() * 2);
    for &p in polygon {
        for q in [start, end] {
            shifted.push((p.0 + q.0, p.1 + q.1));
        }
    }
    let points = hull(&shifted);
    let mut halves: Vec<TopoDS_Shape> = Vec::new();
    let n = points.len();
    for sign in [1.0_f64, -1.0_f64] {
        let mut half: Vec<(f64, f64)> = Vec::new();
        for i in 0..n {
            let a = points[i];
            let b = points[(i + 1) % n];
            if sign * a.1 >= 0.0 {
                half.push((a.0, sign * a.1));
            }
            if a.1 * b.1 < 0.0 {
                let fraction = -a.1 / (b.1 - a.1);
                half.push((a.0 + fraction * (b.0 - a.0), 0.0));
            }
        }
        let max_r = half.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        if half.len() >= 3 && max_r > 1e-10 {
            halves.push(face(&half)?);
        }
    }
    if halves.is_empty() {
        return Err(ScError::ValueError(
            "signed turning section has no finite occupancy".to_string(),
        ));
    }
    if halves.len() == 1 {
        return Ok(halves.into_iter().next().unwrap());
    }
    let fused = boolean("fuse", &halves[0], &halves[1])?;
    let mut united = ShapeUpgrade_UnifySameDomain::new(&fused, true, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    united
        .Build()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    united
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))
}
