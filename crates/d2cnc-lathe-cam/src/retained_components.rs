//! Retain a separated physical component using an explicit stock-space point.

use sc_occ::gp::gp_Pnt;
use sc_occ::BRepClass3d::BRepClass3d_SolidClassifier;
use sc_occ::TopAbs::TopAbs_IN;
use sc_occ::TopoDS::{TopoDS_Shape, TopoDS_Solid};
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::cam_resources::finite;
use crate::volume_check::unique_solids;

pub struct SeparationResult {
    pub data: JsonMap<String, Value>,
    pub shape: Option<TopoDS_Shape>,
    pub all_components_shape: Option<TopoDS_Shape>,
    pub discarded_shapes: Vec<TopoDS_Solid>,
}

// py: lathe_cam/retained_components.py::select_component @ d15f89025a32
pub fn select_component(
    shape: &TopoDS_Shape,
    point: &[Value],
) -> ScResult<(TopoDS_Solid, Vec<TopoDS_Solid>)> {
    if point.len() != 3 || !point.iter().all(finite) {
        return Err(ScError::ValueError(
            "finite retained-component point required".to_string(),
        ));
    }
    let parts = unique_solids(shape)?;
    if parts.len() < 2 {
        return Err(ScError::ValueError(
            "parting has not separated physical components".to_string(),
        ));
    }
    let pnt = gp_Pnt::new(
        point[0].as_f64().unwrap(),
        point[1].as_f64().unwrap(),
        point[2].as_f64().unwrap(),
    );
    let mut selected: Vec<usize> = Vec::new();
    for (i, p) in parts.iter().enumerate() {
        let clf = BRepClass3d_SolidClassifier::new_with_point(p, &pnt, 1e-7)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if clf.State() == TopAbs_IN {
            selected.push(i);
        }
    }
    if selected.len() != 1 {
        return Err(ScError::ValueError(
            "retained-component point is ambiguous or outside stock".to_string(),
        ));
    }
    let keep_idx = selected[0];
    let mut kept: Option<TopoDS_Solid> = None;
    let mut scrap: Vec<TopoDS_Solid> = Vec::with_capacity(parts.len() - 1);
    for (i, p) in parts.into_iter().enumerate() {
        if i == keep_idx {
            kept = Some(p);
        } else {
            scrap.push(p);
        }
    }
    let kept = kept.unwrap();
    let _ = crate::meridian_replay::register_retained_component(
        shape,
        &kept,
        (
            point[0].as_f64().unwrap(),
            point[1].as_f64().unwrap(),
            point[2].as_f64().unwrap(),
        ),
    );
    Ok((kept, scrap))
}

// py: lathe_cam/retained_components.py::with_separation @ 8a1366b244e4
pub fn with_separation<F>(
    mut backend: F,
    retained_point: Vec<Value>,
) -> impl FnMut() -> SeparationResult
where
    F: FnMut() -> SeparationResult,
{
    move || {
        let mut result = backend();
        let ok = result
            .data
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if !ok {
            return result;
        }
        let Some(ref orig_shape) = result.shape else {
            result.data.insert("ok".to_string(), Value::from(false));
            result
                .data
                .insert("status".to_string(), Value::from("unresolved"));
            let mut iss = JsonMap::new();
            iss.insert("code".to_string(), Value::from("separation_unverified"));
            iss.insert("detail".to_string(), Value::from("missing shape"));
            result
                .data
                .insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
            return result;
        };
        match select_component(orig_shape, &retained_point) {
            Ok((kept, scrap)) => {
                let discard_count = scrap.len() as i64;
                let mut sep = JsonMap::new();
                sep.insert("ok".to_string(), Value::from(true));
                sep.insert(
                    "retained_point_mm".to_string(),
                    Value::Array(retained_point.clone()),
                );
                sep.insert(
                    "discarded_component_count".to_string(),
                    Value::from(discard_count),
                );
                result.all_components_shape = result.shape.take();
                result.shape = Some(kept);
                result.discarded_shapes = scrap;
                result
                    .data
                    .insert("separation".to_string(), Value::Object(sep));
            }
            Err(exc) => {
                let detail = match exc {
                    ScError::ValueError(m) | ScError::RuntimeError(m) => m,
                    other => other.to_string(),
                };
                result.data.insert("ok".to_string(), Value::from(false));
                result
                    .data
                    .insert("status".to_string(), Value::from("unresolved"));
                let mut iss = JsonMap::new();
                iss.insert("code".to_string(), Value::from("separation_unverified"));
                iss.insert("detail".to_string(), Value::from(detail));
                result
                    .data
                    .insert("issues".to_string(), Value::Array(vec![Value::Object(iss)]));
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material_regions::revolve_section;
    use crate::teaching_replay::rectangle;

    #[test]
    fn select_component_handles_boolean_part_off_multi_region_split() {
        // Cut a single revolved bar (z=-245..0, r=15.5) with a 3 mm parting kerf (z=-221..-218)
        // via 3D boolean cut, producing two disjoint regions from one body. Verify select_component
        // isolates the retained part cleanly and its volume excludes the parted-off bar stub.
        let bar_sec = rectangle(-245.0, 0.0, 0.0, 15.5).expect("bar rect");
        let kerf_sec = rectangle(-221.0, -218.0, 0.0, 18.0).expect("kerf rect");
        let bar = revolve_section(&bar_sec, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))
            .expect("revolve bar");
        let kerf = revolve_section(&kerf_sec, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))
            .expect("revolve kerf");
        let cut = sc_occ::BRepAlgoAPI::BRepAlgoAPI_Cut::new(&bar, &kerf).expect("part-off cut");
        let parted = cut.Shape().expect("parted shape");

        let pt = vec![Value::from(0.0), Value::from(7.5), Value::from(-217.0)];
        let (kept, scrap) =
            select_component(&parted, &pt).expect("select_component must isolate retained solid");
        assert_eq!(scrap.len(), 1, "expected 1 discarded chuck stub");

        let (kept_vol, _) = crate::milling_sweep::volume(&kept).expect("kept volume");
        let expected_kept = std::f64::consts::PI * 15.5_f64.powi(2) * 218.0;
        assert!(
            (kept_vol - expected_kept).abs() / expected_kept < 1e-4,
            "kept solid volume {kept_vol:.2} must match parted shaft {expected_kept:.2} (not include stub)"
        );
    }
}
