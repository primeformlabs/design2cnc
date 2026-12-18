//! Conservation proof for closed solids with coincident contact shells.
//!
//! The default stock check remains the first gate. OCC can report an unoriented
//! zero-thickness contact shell when subtracting nested, coaxial hole stocks.
//! An independent intersection volume must also establish complete containment.
//! Neither construction warnings nor unbounded measurements count as evidence.
//! Ported 1:1 from `lathe_cam/material_conservation.py`.

use sc_occ::BRepBuilderAPI::BRepBuilderAPI_Copy;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_sum_f64, JsonMap, ScError, ScResult, Value};

use crate::meridian_replay::{conservation, SOLID_BALANCE_RELATIVE};
use crate::stock_backend::verify_material_conservation as strict_check;
use crate::volume_check::{
    boolean_op, measure_volume, ACCEPTANCE_MM3, CONSTRUCTION_HARMLESS_ALERTS,
};

// py: lathe_cam/material_conservation.py::verify_material_conservation @ 432ba4aeca2c
pub fn verify_material_conservation(
    before: &TopoDS_Shape,
    after: &TopoDS_Shape,
    copied: bool,
) -> ScResult<JsonMap<String, Value>> {
    // Two stocks of revolution on one axis: the same balance on the sections (step-classifier#52).
    if let Some(fast) = conservation(Some(before), Some(after)) {
        return Ok(fast);
    }
    let result = _verify_solids(before, after)?;
    if result.get("ok").and_then(Value::as_bool).unwrap_or(false)
        || copied
        || result.get("reason").and_then(Value::as_str) != Some("conservation_boolean_unresolved")
    {
        return Ok(result);
    }
    // The stock after a stage shares faces and edges with the stock before it (the replay cuts non-destructively).
    // The Boolean of the two can then fail on that shared topology (unused edges and faces, an invalid common: the
    // part-off of a hex nut, d2o#151 S2, 23 parts), while independent copies of the same geometry give a clean,
    // exact balance. The copies change no coordinate.
    let before_copy = BRepBuilderAPI_Copy::new(before, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let after_copy = BRepBuilderAPI_Copy::new(after, true, false)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?
        .Shape()
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut out = verify_material_conservation(&before_copy, &after_copy, true)?;
    out.insert("independent_copies".to_string(), Value::Bool(true));
    Ok(out)
}

// py: lathe_cam/material_conservation.py::_verify_solids @ 78e9fb42c75a
pub fn _verify_solids(
    before: &TopoDS_Shape,
    after: &TopoDS_Shape,
) -> ScResult<JsonMap<String, Value>> {
    let result = strict_check(before, after)?;
    if result.get("ok").and_then(Value::as_bool).unwrap_or(false)
        || result.get("reason").and_then(Value::as_str) != Some("conservation_boolean_unresolved")
    {
        return Ok(result);
    }
    let contact = "BOPAlgo_AlertUnableToOrientTheShape";
    let expected_reason = format!("boolean_warnings:{contact}");
    let mut quantities: Vec<JsonMap<String, Value>> =
        vec![measure_volume(Some(before))?, measure_volume(Some(after))?];
    let mut diagnostics: Vec<JsonMap<String, Value>> = Vec::new();
    for (kind, left, right) in [
        ("cut", before, after),
        ("cut", after, before),
        ("common", before, after),
    ] {
        let check = boolean_op(kind, left, &[right], true, true, None)?;
        if check.shape.is_none()
            || check.volume.is_none()
            || check.reasons.iter().any(|r| r != &expected_reason)
            || check.alerts.iter().any(|a| a != contact)
        {
            return Ok(result);
        }
        // boolean_op skips adaptive integration for large face counts. The
        // conservation proof always needs the bounded per-solid measurement.
        quantities.push(measure_volume(check.shape.as_ref())?);
        let mut diag = JsonMap::new();
        diag.insert("kind".to_string(), Value::String(kind.to_string()));
        diag.insert(
            "alerts".to_string(),
            Value::Array(check.alerts.into_iter().map(Value::String).collect()),
        );
        diag.insert(
            "self_intersection".to_string(),
            Value::Object(check.self_intersection),
        );
        diagnostics.push(diag);
    }
    let bad = quantities.iter().any(|q| {
        q.get("uncertainty_mm3").is_none_or(Value::is_null)
            || q.get("negative_solid_count")
                .and_then(Value::as_i64)
                .unwrap_or(0)
                != 0
            || q.get("solid_count").is_none_or(Value::is_null)
    });
    if bad {
        return Ok(result);
    }
    let initial = &quantities[0];
    let final_q = &quantities[1];
    let removed = &quantities[2];
    let added = &quantities[3];
    let common = &quantities[4];
    let init_signed = initial["signed_mm3"].as_f64().unwrap();
    let final_signed = final_q["signed_mm3"].as_f64().unwrap();
    let removed_signed = removed["signed_mm3"].as_f64().unwrap();
    let common_signed = common["signed_mm3"].as_f64().unwrap();
    let balance = init_signed - final_signed - removed_signed;
    let balance_error = py_sum_f64(
        [initial, final_q, removed]
            .iter()
            .map(|q| q["uncertainty_mm3"].as_f64().unwrap()),
        0.0,
    );
    let containment = (final_signed - common_signed).abs();
    let containment_error =
        final_q["uncertainty_mm3"].as_f64().unwrap() + common["uncertainty_mm3"].as_f64().unwrap();
    // The difference must contain no solids, not merely have a rounded mass. The 3D balance and
    // containment limits match the 3-solid adaptive quadrature refinement target (`REFINE_EPS` = 1e-7),
    // so conservative OCCT integration bounds (~1e-10..2e-7 * V) never falsely fail exact cuts while
    // loose slugs remain many orders of magnitude larger.
    let limit = ACCEPTANCE_MM3.max(SOLID_BALANCE_RELATIVE * init_signed.abs());
    let added_abs = added["abs_mm3"].as_f64().unwrap();
    let added_unc = added["uncertainty_mm3"].as_f64().unwrap();
    let ok = added["solid_count"].as_i64().unwrap_or(-1) == 0
        && added_abs + added_unc <= ACCEPTANCE_MM3
        && balance.abs() + balance_error <= limit
        && containment + containment_error <= limit;
    let mut out = JsonMap::new();
    out.insert("ok".to_string(), Value::Bool(ok));
    out.insert(
        "status".to_string(),
        Value::String(if ok { "passed" } else { "unresolved" }.to_string()),
    );
    out.insert("balance_mm3".to_string(), Value::from(balance));
    out.insert("uncertainty_mm3".to_string(), Value::from(balance_error));
    out.insert("added_mm3".to_string(), Value::from(added_abs));
    out.insert("limit_mm3".to_string(), Value::from(limit));
    out.insert(
        "containment_residual_mm3".to_string(),
        Value::from(containment),
    );
    out.insert(
        "containment_uncertainty_mm3".to_string(),
        Value::from(containment_error),
    );
    out.insert(
        "scope".to_string(),
        Value::String("closed_solid_balance_and_independent_intersection".to_string()),
    );
    out.insert(
        "boolean_checks".to_string(),
        Value::Array(diagnostics.into_iter().map(Value::Object).collect()),
    );
    Ok(out)
}

// py: lathe_cam/material_conservation.py::conserving_cut @ 2dec7edbb674
pub fn conserving_cut(before: &TopoDS_Shape, cutter: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    // Construct a cut; a contact warning requires a separate bounded proof.
    let check = boolean_op(
        "cut",
        before,
        &[cutter],
        true,
        false,
        Some(CONSTRUCTION_HARMLESS_ALERTS),
    )?;
    if check.status == "resolved" {
        if let Some(shape) = check.shape {
            return Ok(shape);
        }
    }
    if let Some(shape) = check.shape {
        if check.reasons.len() == 1
            && check.reasons[0] == "boolean_warnings:BOPAlgo_AlertUnableToOrientTheShape"
            && verify_material_conservation(before, &shape, false)?
                .get("ok")
                .and_then(Value::as_bool)
                .unwrap_or(false)
        {
            return Ok(shape);
        }
    }
    Err(ScError::ValueError(format!(
        "internal stock cut unresolved: {:?}",
        check.reasons
    )))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Fuse;
    use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
    use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};

    #[test]
    fn stepped_shaft_3d_and_revolved_material_conservation_passes() {
        // Build a 30 mm dia x 150 mm raw bar (~106,028 mm^3) and a turned 2-step shaft inside it,
        // directly exercising the 3D `strict_check` path (`VolumeProperties_eps` + `measure_volume`)
        // that previously failed with `material_conservation_unresolved`.
        let dir = gp_Dir::new(0.0, 0.0, 1.0).expect("dir");
        let ax_base = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 0.0), &dir).expect("ax_base");
        let raw_bar = BRepPrimAPI_MakeCylinder::new(&ax_base, 15.0, 150.0)
            .expect("raw bar")
            .Shape()
            .expect("raw bar shape");

        let step1 = BRepPrimAPI_MakeCylinder::new(&ax_base, 14.0, 90.0)
            .expect("step1")
            .Shape()
            .expect("step1 shape");
        let ax_step2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, 90.0), &dir).expect("ax_step2");
        let step2 = BRepPrimAPI_MakeCylinder::new(&ax_step2, 10.0, 60.0)
            .expect("step2")
            .Shape()
            .expect("step2 shape");
        let mut fuse = BRepAlgoAPI_Fuse::new(&step1, &step2).expect("fuse");
        fuse.Build().expect("fuse build");
        let turned_shaft = fuse.Shape().expect("turned shaft");

        let strict = strict_check(&raw_bar, &turned_shaft).expect("strict_check");
        assert_eq!(
            strict.get("ok").and_then(Value::as_bool),
            Some(true),
            "3D strict_check must pass on a turned stepped shaft: {strict:?}"
        );
        assert_eq!(
            strict.get("status").and_then(Value::as_str),
            Some("passed")
        );

        // Also verify meridian-registered revolved rz_brep sections pass via exact Pappus balance.
        let orig_sec = crate::teaching_replay::rectangle(0.0, 150.0, 0.0, 15.0).expect("orig rect");
        let cand_sec = crate::teaching_replay::rectangle(0.0, 150.0, 0.0, 10.0).expect("cand rect");
        let orig_rev = crate::material_regions::revolve_section(
            &orig_sec,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
        )
        .expect("revolve orig");
        let cand_rev = crate::material_regions::revolve_section(
            &cand_sec,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
        )
        .expect("revolve cand");
        crate::meridian_replay::register(
            &orig_rev,
            &orig_sec,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            "stock",
        )
        .expect("register orig");
        crate::meridian_replay::register(
            &cand_rev,
            &cand_sec,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            "stock",
        )
        .expect("register cand");
        let rev_res = verify_material_conservation(&orig_rev, &cand_rev, false).expect("revolved check");
        assert_eq!(
            rev_res.get("method").and_then(Value::as_str),
            Some("meridian_section"),
            "meridian_replay::conservation must decide revolved stocks directly in 2D without 3D fallback: {rev_res:?}"
        );
        assert_eq!(
            rev_res.get("ok").and_then(Value::as_bool),
            Some(true),
            "revolved rz_brep conservation must pass (via meridian or 3D strict_check): {rev_res:?}"
        );
        assert_eq!(
            rev_res.get("status").and_then(Value::as_str),
            Some("passed")
        );
    }
}
