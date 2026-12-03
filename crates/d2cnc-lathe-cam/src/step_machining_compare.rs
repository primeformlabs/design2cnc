//! Revolve the executed connected material, then compare directly with loaded STEP.

use d2cnc_classifier::models::StepGeometry;
use sc_occ::gp::gp_Pnt;
use sc_occ::BRepBuilderAPI::{BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon};
use sc_occ::BRepGProp::brepgprop;
use sc_occ::GProp::GProp_GProps;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::geometry_service::{
    _perpendicular, _zr_to_point, compare_solids, revolve_material_region,
};
use crate::machining_compare::isolate_finished_component;
use crate::models::TurningProfile;

fn val_f64(v: &Value) -> ScResult<f64> {
    if v.is_boolean() {
        return Err(ScError::TypeError("expected number, got bool".to_string()));
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
        .ok_or_else(|| ScError::TypeError(format!("expected number, got {v}")))
}

// py: lathe_cam/step_machining_compare.py::compare_executed_part @ 4e7d40661682
pub fn compare_executed_part(
    ir: &JsonMap<String, Value>,
    profile: &TurningProfile,
    geometry: Option<&StepGeometry>,
) -> JsonMap<String, Value> {
    match _compare_executed_part(ir, profile, geometry) {
        Ok(res) => res,
        Err(exc) => {
            let mut out = JsonMap::new();
            out.insert(
                "status".to_string(),
                Value::String("unresolved".to_string()),
            );
            out.insert("ok".to_string(), Value::Bool(false));
            out.insert(
                "reason".to_string(),
                Value::String("step_comparison_unresolved".to_string()),
            );
            out.insert(
                "detail".to_string(),
                Value::String(exc.message().to_string()),
            );
            out
        }
    }
}

// py: lathe_cam/step_machining_compare.py::_compare_executed_part @ ad1313336d76
pub fn _compare_executed_part(
    ir: &JsonMap<String, Value>,
    profile: &TurningProfile,
    geometry: Option<&StepGeometry>,
) -> ScResult<JsonMap<String, Value>> {
    let replay = ir.get("stock_replay").and_then(Value::as_object);
    let replay_ok = replay
        .and_then(|r| r.get("ok"))
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let (Some(replay), Some(geometry)) = (replay.filter(|_| replay_ok), geometry) else {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "reason".to_string(),
            Value::String("executed_stock_or_step_unavailable".to_string()),
        );
        return Ok(out);
    };

    let final_stock_id = replay
        .get("final_stock_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("final_stock_id".to_string()))?;
    let stock_states = ir
        .get("stock_states")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("stock_states".to_string()))?;
    let stock = stock_states
        .get(final_stock_id)
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError(final_stock_id.to_string()))?;

    let part = isolate_finished_component(stock, profile.z_min_mm, profile.z_max_mm)?;
    let regions = part
        .get("rz_regions")
        .and_then(Value::as_array)
        .map(Vec::as_slice)
        .unwrap_or(&[]);
    let first_region = regions.first().and_then(Value::as_array);
    if regions.len() != 1 || first_region.map(|r| r.len()) != Some(1) {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert(
            "reason".to_string(),
            Value::String("unsupported_finished_component_topology".to_string()),
        );
        return Ok(out);
    }

    let separation = part
        .get("isolation")
        .and_then(Value::as_object)
        .and_then(|iso| iso.get("separated"))
        .and_then(Value::as_bool)
        .unwrap_or(false);

    let loop_pts = first_region
        .and_then(|r| r.first())
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::TypeError("expected polygon points".to_string()))?;

    let mut wire = BRepBuilderAPI_MakePolygon::new();
    let normal = _perpendicular(profile.axis_direction)
        .ok_or_else(|| ScError::ValueError("invalid axis direction".to_string()))?;
    for pt in loop_pts {
        let pair = pt
            .as_array()
            .ok_or_else(|| ScError::TypeError("expected [z, r] pair".to_string()))?;
        if pair.len() != 2 {
            return Err(ScError::ValueError("expected [z, r] pair".to_string()));
        }
        let z = val_f64(&pair[0])?;
        let r = val_f64(&pair[1])?;
        let (x, y, zp) = _zr_to_point(z, r, profile.axis_origin, profile.axis_direction, normal);
        wire.Add(&gp_Pnt::new(x, y, zp))
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    }
    wire.Close()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let wire_shape = wire
        .Wire()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut mk_face = BRepBuilderAPI_MakeFace::from_wire(&wire_shape, false)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let section = mk_face
        .Face()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    let revolved = revolve_material_region(
        &JsonMap::new(),
        Some(&section),
        profile.axis_origin,
        profile.axis_direction,
    );
    if revolved.status != "ok" {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("reason".to_string(), Value::String(revolved.reason));
        return Ok(out);
    }

    let mut solid = revolved
        .solid
        .as_deref()
        .cloned()
        .ok_or_else(|| ScError::KeyError("solid".to_string()))?;
    let mut props = GProp_GProps::new();
    brepgprop::VolumeProperties(&solid, &mut props)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    if props.Mass() < 0.0 {
        solid = solid.Reversed();
    }

    let result = compare_solids(geometry.shape_ref(), Some(&solid), geometry.volume);
    if result.status == "unresolved" {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert("ok".to_string(), Value::Bool(false));
        out.insert("reason".to_string(), Value::String(result.reason));
        return Ok(out);
    }

    let d = &result.diagnostics;
    // Separate machining policy from strict profile extraction equivalence.
    // Volume alone never certifies: the independent dimensional/radial checks
    // must also pass, and full STEP/profile coverage remains a required gate.
    let orig_vol = val_f64(
        d.get("original_volume_mm3")
            .ok_or_else(|| ScError::KeyError("original_volume_mm3".to_string()))?,
    )?;
    let budget = 0.001_f64.max(orig_vol * 0.0005);
    let missing = val_f64(
        d.get("missing")
            .and_then(Value::as_object)
            .and_then(|m| m.get("volume_mm3"))
            .ok_or_else(|| ScError::KeyError("missing.volume_mm3".to_string()))?,
    )?;
    let excess = val_f64(
        d.get("excess")
            .and_then(Value::as_object)
            .and_then(|m| m.get("volume_mm3"))
            .ok_or_else(|| ScError::KeyError("excess.volume_mm3".to_string()))?,
    )?;
    let ok = missing <= budget && excess <= budget && separation;

    let mut out = JsonMap::new();
    out.insert(
        "status".to_string(),
        Value::String(if ok { "passed" } else { "failed" }.to_string()),
    );
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert("actual_separation".to_string(), Value::Bool(separation));
    out.insert("missing_volume_mm3".to_string(), Value::from(missing));
    out.insert("excess_volume_mm3".to_string(), Value::from(excess));
    out.insert("volume_budget_mm3".to_string(), Value::from(budget));
    out.insert(
        "basis".to_string(),
        Value::String("declared_teaching_assumptions".to_string()),
    );
    out.insert("machine_setup_confirmed".to_string(), Value::Bool(false));
    out.insert(
        "scope".to_string(),
        Value::String("executed_connected_material_revolve_vs_original_step".to_string()),
    );
    out.insert(
        "input_sha256".to_string(),
        geometry
            .source_sha256
            .clone()
            .map(Value::String)
            .unwrap_or(Value::Null),
    );
    let retained_count = stock
        .get("rz_regions")
        .and_then(Value::as_array)
        .map(|a| a.len())
        .unwrap_or(0);
    out.insert(
        "retained_material_component_count".to_string(),
        Value::from(retained_count as i64),
    );
    Ok(out)
}
