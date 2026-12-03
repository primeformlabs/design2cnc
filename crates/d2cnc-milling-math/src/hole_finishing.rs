//! Bind active hole finishing answers (`ream`, `fine_bore`) to source classifier holes
//! (`milling_hole_finishing_plan.py`).

use std::collections::HashSet;

use serde_json::{json, Map, Value};

use crate::util::{fin_num, fmt_g, val_str};

pub const SMALL_CNC_HOLE_REVIEW_MM: f64 = 0.5;

fn req_number(value: Option<&Value>, name: &str, positive: bool) -> Result<f64, String> {
    let err = || format!("Hole finishing requires a finite recorded {name}.");
    let v = value.ok_or_else(err)?;
    if matches!(v, Value::Bool(_)) {
        return Err(err());
    }
    let f = match v {
        Value::Number(n) => n.as_f64().ok_or_else(err)?,
        _ => return Err(err()),
    };
    if !f.is_finite() || (positive && f <= 0.0) {
        return Err(err());
    }
    Ok(f)
}

fn req_vector(value: Option<&Value>, name: &str) -> Result<[f64; 3], String> {
    let err = || format!("Hole finishing requires a recorded three-dimensional {name}.");
    let arr = value.and_then(Value::as_array).ok_or_else(err)?;
    if arr.len() != 3 {
        return Err(err());
    }
    Ok([
        req_number(Some(&arr[0]), name, false)?,
        req_number(Some(&arr[1]), name, false)?,
        req_number(Some(&arr[2]), name, false)?,
    ])
}

pub fn hole_key(hole: &Value, index_1based: usize) -> String {
    if let Some(id) = hole.get("id").filter(|v| !v.is_null()) {
        let s = val_str(Some(id));
        if !s.is_empty() {
            return s;
        }
    }
    if let Some(fid) = hole.get("face_id").filter(|v| !v.is_null()) {
        let s = val_str(Some(fid));
        if !s.is_empty() {
            return s;
        }
    }
    format!("hole-{index_1based}")
}

/// Filter source holes matching `machining_plan._all_holes`.
pub fn all_holes(geometry: &Value) -> Vec<Value> {
    geometry
        .get("holes")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter(|h| {
                    h.is_object()
                        && fin_num(h.get("diameter")).map_or(false, |d| d >= SMALL_CNC_HOLE_REVIEW_MM)
                        && h.get("center").and_then(Value::as_object).is_some()
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default()
}

/// Pre-parsed cardinal-axis hole entry for O(log N) spatial lookup during batch finishing binding.
struct IndexedHole<'a> {
    t0: f64,
    t1: f64,
    diameter: f64,
    orig_idx: usize,
    hole: &'a Value,
}

/// Spatial coordinate index partitioning cardinal-axis holes by axis (`0 = X, 1 = Y, 2 = Z`),
/// sorted by the first transverse coordinate so batch feature binding runs in O(log N) per feature
/// instead of O(N × M) JSON scans.
struct HoleSpatialIndex<'a> {
    by_axis: [Vec<IndexedHole<'a>>; 3],
}

impl<'a> HoleSpatialIndex<'a> {
    fn build(holes: &'a [Value]) -> Self {
        let mut by_axis: [Vec<IndexedHole<'a>>; 3] = [Vec::new(), Vec::new(), Vec::new()];
        for (idx, hole) in holes.iter().enumerate() {
            if !hole.is_object() {
                continue;
            }
            let center_obj = hole.get("center");
            let axis_obj = hole.get("axis");
            let parsed = (|| -> Result<([f64; 3], [f64; 3], f64), String> {
                let c = [
                    req_number(center_obj.and_then(|o| o.get("x")), "source hole position", false)?,
                    req_number(center_obj.and_then(|o| o.get("y")), "source hole position", false)?,
                    req_number(center_obj.and_then(|o| o.get("z")), "source hole position", false)?,
                ];
                let d = [
                    req_number(axis_obj.and_then(|o| o.get("x")), "source hole axis", false)?,
                    req_number(axis_obj.and_then(|o| o.get("y")), "source hole axis", false)?,
                    req_number(axis_obj.and_then(|o| o.get("z")), "source hole axis", false)?,
                ];
                let diam = req_number(hole.get("diameter"), "source diameter", false)?;
                Ok((c, d, diam))
            })();
            if let Ok((center, direction, diam)) = parsed {
                for axial in 0..3 {
                    let transverse: [usize; 2] = match axial {
                        0 => [1, 2],
                        1 => [0, 2],
                        _ => [0, 1],
                    };
                    if (direction[axial].abs() - 1.0).abs() <= 1e-8
                        && direction[transverse[0]].abs() <= 1e-8
                        && direction[transverse[1]].abs() <= 1e-8
                    {
                        by_axis[axial].push(IndexedHole {
                            t0: center[transverse[0]],
                            t1: center[transverse[1]],
                            diameter: diam,
                            orig_idx: idx,
                            hole,
                        });
                        break;
                    }
                }
            }
        }
        for bucket in &mut by_axis {
            bucket.sort_by(|a, b| {
                a.t0.total_cmp(&b.t0)
                    .then_with(|| a.orig_idx.cmp(&b.orig_idx))
            });
        }
        Self { by_axis }
    }

    fn query_candidates(
        &self,
        axial: usize,
        t0: f64,
        t1: f64,
        diameter: f64,
    ) -> Vec<(usize, &'a Value)> {
        let bucket = &self.by_axis[axial];
        let lo = t0 - 1e-5 - 1e-12;
        let hi = t0 + 1e-5 + 1e-12;
        let start = bucket.partition_point(|h| h.t0 < lo);
        let mut out = Vec::new();
        for item in &bucket[start..] {
            if item.t0 > hi {
                break;
            }
            if (item.t0 - t0).abs() <= 1e-5
                && (item.t1 - t1).abs() <= 1e-5
                && (item.diameter - diameter).abs() <= 1e-5
            {
                out.push((item.orig_idx, item.hole));
            }
        }
        out.sort_by_key(|&(idx, _)| idx);
        out
    }
}

/// Bind one feature tolerance entry to a single source hole (`milling_hole_finishing_plan._geometry`).
pub fn bind_hole_geometry(
    feature: &Value,
    holes: &[Value],
    dims: &Value,
) -> Result<(Value, String), String> {
    bind_hole_geometry_inner(feature, holes, None, dims)
}

fn bind_hole_geometry_inner<'a>(
    feature: &Value,
    holes: &'a [Value],
    spatial_index: Option<&HoleSpatialIndex<'a>>,
    dims: &Value,
) -> Result<(Value, String), String> {
    let nominal = feature
        .get("nominal")
        .filter(|v| v.is_object())
        .cloned()
        .unwrap_or_else(|| Value::Object(Map::new()));
    let signature = feature
        .get("signature")
        .filter(|v| v.is_object())
        .cloned()
        .unwrap_or_else(|| Value::Object(Map::new()));

    let diameter = req_number(nominal.get("diameter_mm"), "diameter", true)?;
    let point = req_vector(
        signature
            .get("centroid")
            .or_else(|| signature.get("axis_point")),
        "hole position",
    )?;
    let axis = req_vector(signature.get("axis_direction"), "hole axis")?;
    let axial = (0..3).find(|&i| (axis[i].abs() - 1.0).abs() < 1e-8);
    let Some(axial) = axial else {
        return Err("The finishing hole requires a cardinal axis. An inclined hole needs another setup and cutter model.".to_string());
    };
    if (0..3).any(|i| i != axial && axis[i].abs() > 1e-8) {
        return Err("The finishing hole requires a cardinal axis. An inclined hole needs another setup and cutter model.".to_string());
    }
    let transverse: [usize; 2] = match axial {
        0 => [1, 2],
        1 => [0, 2],
        _ => [0, 1],
    };
    let axes_lower = ["x", "y", "z"];
    let axes_upper = ["X", "Y", "Z"];

    let mut candidates: Vec<(usize, &Value)> = if let Some(index) = spatial_index {
        index.query_candidates(axial, point[transverse[0]], point[transverse[1]], diameter)
    } else {
        let mut found = Vec::new();
        for (idx, hole) in holes.iter().enumerate() {
            if !hole.is_object() {
                continue;
            }
            let center_obj = hole.get("center");
            let axis_obj = hole.get("axis");
            let parsed = (|| -> Result<([f64; 3], [f64; 3], f64), String> {
                let c = [
                    req_number(center_obj.and_then(|o| o.get("x")), "source hole position", false)?,
                    req_number(center_obj.and_then(|o| o.get("y")), "source hole position", false)?,
                    req_number(center_obj.and_then(|o| o.get("z")), "source hole position", false)?,
                ];
                let d = [
                    req_number(axis_obj.and_then(|o| o.get("x")), "source hole axis", false)?,
                    req_number(axis_obj.and_then(|o| o.get("y")), "source hole axis", false)?,
                    req_number(axis_obj.and_then(|o| o.get("z")), "source hole axis", false)?,
                ];
                let diam = req_number(hole.get("diameter"), "source diameter", false)?;
                Ok((c, d, diam))
            })();
            if let Ok((center, direction, diam)) = parsed {
                if (diam - diameter).abs() <= 1e-5
                    && (direction[axial].abs() - 1.0).abs() <= 1e-8
                    && transverse
                        .iter()
                        .all(|&i| direction[i].abs() <= 1e-8 && (center[i] - point[i]).abs() <= 1e-5)
                {
                    found.push((idx, hole));
                }
            }
        }
        found
    };

    let feat_id = val_str(feature.get("id"));
    let identified: Vec<(usize, &Value)> = candidates
        .iter()
        .copied()
        .filter(|&(_, h)| {
            let hid = val_str(h.get("id").filter(|v| !v.is_null()).or_else(|| h.get("face_id")));
            hid == feat_id
        })
        .collect();
    if identified.len() == 1 {
        candidates = identified;
    } else {
        let faces: HashSet<String> = feature
            .get("face_ids")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().map(|v| val_str(Some(v))).collect())
            .unwrap_or_default();
        let bound: Vec<(usize, &Value)> = candidates
            .iter()
            .copied()
            .filter(|&(_, h)| faces.contains(&val_str(h.get("face_id"))))
            .collect();
        if bound.len() == 1 {
            candidates = bound;
        }
    }

    if candidates.len() != 1 {
        return Err("The finishing feature does not bind to one source hole by identity, diameter, position, and axis.".to_string());
    }
    let (hole_idx, hole) = candidates[0];
    let kind = val_str(feature.get("kind"));
    let through = if kind == "hole_through" {
        true
    } else if kind == "hole_blind" {
        false
    } else {
        hole.get("through")
            .and_then(Value::as_bool)
            .ok_or_else(|| {
                "The finishing hole has no explicit through or blind geometry.".to_string()
            })?
    };

    let dir_char = if axis[axial] > 0.0 { ">" } else { "<" };
    let mut face = format!("{dir_char}{}", axes_upper[axial]);
    let depth = if through {
        0.0
    } else {
        req_number(nominal.get("depth_mm"), "blind depth", true)?
    };
    let mut entry: Option<f64> = None;
    if !through {
        let sig_face = signature
            .get("face_selector")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| {
                hole.get("face_selector")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
            });
        let valid = sig_face.map_or(false, |f| {
            matches!(f, ">X" | "<X" | ">Y" | "<Y" | ">Z" | "<Z")
                && f.ends_with(axes_upper[axial])
        });
        if !valid {
            return Err("Blind hole finishing requires a recorded access face. The cylinder axis does not prove its entry side.".to_string());
        }
        face = sig_face.unwrap().to_string();
        let entry_point = req_vector(signature.get("entry_point"), "blind hole entry point")?;
        if transverse
            .iter()
            .any(|&i| (entry_point[i] - point[i]).abs() > 1e-5)
        {
            return Err(
                "The recorded blind hole entry point does not lie on its axis.".to_string(),
            );
        }
        let center_key = format!("{}_center", axes_lower[axial]);
        let c_val = fin_num(dims.get(&center_key))
            .ok_or_else(|| "The finishing feature has invalid geometry or capability data.".to_string())?;
        let sign = if face.starts_with('>') { 1.0 } else { -1.0 };
        entry = Some((entry_point[axial] - c_val) * sign);
    }

    let c0 = fin_num(dims.get(&format!("{}_center", axes_lower[transverse[0]])))
        .ok_or_else(|| "The finishing feature has invalid geometry or capability data.".to_string())?;
    let c1 = fin_num(dims.get(&format!("{}_center", axes_lower[transverse[1]])))
        .ok_or_else(|| "The finishing feature has invalid geometry or capability data.".to_string())?;

    let mut params = Map::new();
    params.insert("diameter".to_string(), json!(diameter));
    params.insert("depth".to_string(), json!(depth));
    params.insert("through".to_string(), json!(through));
    params.insert("face_selector".to_string(), json!(face));
    params.insert("cx".to_string(), json!(point[transverse[0]] - c0));
    params.insert("cy".to_string(), json!(point[transverse[1]] - c1));
    if let Some(e) = entry {
        params.insert("entry_plane_mm".to_string(), json!(e));
    }
    Ok((Value::Object(params), hole_key(hole, hole_idx + 1)))
}

/// Apply bound hole-finishing answers (`ream`/`fine_bore`) to serialized `MachiningPlanOperation` dicts.
///
/// Expects `active_entries` as `[(question_id, entry, feature, expected_signature_key, after_coating)]`
/// (already sorted by `question_id`), `operations` as serialized operation dicts, `holes` from `_all_holes`,
/// and `dims` dict. Returns the updated list of serialized operation dicts.
pub fn apply_hole_finishing(
    operations: &[Value],
    holes: &[Value],
    dims: &Value,
    active_entries: &[Value],
) -> Vec<Value> {
    let mut finish: Vec<Value> = Vec::new();
    let mut replaced: HashSet<String> = HashSet::new();
    let spatial_index = (holes.len() >= 16 && active_entries.len() > 1)
        .then(|| HoleSpatialIndex::build(holes));

    for (idx_0, item) in active_entries.iter().enumerate() {
        let index = idx_0 + 1;
        let question_id = val_str(item.get("question_id"));
        let entry = item.get("entry").unwrap_or(&Value::Null);
        let feature = item.get("feature").unwrap_or(&Value::Null);
        let expected_sig = item.get("expected_signature_key").and_then(Value::as_str);
        let after_coating = item
            .get("after_coating")
            .and_then(Value::as_bool)
            .unwrap_or(false);

        let Some(capability) = entry.get("capability").and_then(Value::as_object) else {
            continue;
        };
        let method = capability.get("method").and_then(Value::as_str).unwrap_or("");
        let proc = capability
            .get("extra_process")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| capability.get("process").and_then(Value::as_str))
            .unwrap_or("");
        if entry.get("aspect").and_then(Value::as_str) != Some("diameter")
            || !matches!(method, "ream" | "fine_bore")
            || proc != "cnc_milling"
        {
            continue;
        }
        let feature_id = val_str(entry.get("feature_id"));
        let mut params = Map::new();
        let mut source_id: Option<String> = None;
        let mut reason: Option<String> = None;

        let check = (|| -> Result<(), String> {
            let status = capability.get("status").and_then(Value::as_str).unwrap_or("");
            if !matches!(status, "supported" | "extra_operation") {
                return Err(
                    "The hole finishing capability does not permit a supported local operation."
                        .to_string(),
                );
            }
            let (bound_params, sid) =
                bind_hole_geometry_inner(feature, holes, spatial_index.as_ref(), dims)?;
            if let Some(obj) = bound_params.as_object() {
                params = obj.clone();
            }
            source_id = Some(sid);
            if entry.get("signature_key").and_then(Value::as_str) != expected_sig {
                return Err("The finishing answer no longer binds to the current hole geometry. Confirm the feature requirement again.".to_string());
            }
            if after_coating {
                return Err("This hole must finish after coating. Assign its operation to a later Milling occurrence before generating its result.".to_string());
            }
            if method == "fine_bore" {
                return Err("Fine boring requires a qualified boring head and cutter model. Circular Milling does not prove this required fit.".to_string());
            }
            Ok(())
        })();
        if let Err(e) = check {
            reason = Some(e);
        }

        if let Some(ref sid) = source_id {
            replaced.insert(sid.clone());
        }

        let requirement = json!({
            "question_id": question_id,
            "feature_id": feature_id,
            "method": method,
            "spec": entry.get("spec").cloned().unwrap_or(Value::Null),
            "required": capability.get("required").cloned().unwrap_or(Value::Null),
            "tolerance_verified": false,
        });
        params.insert("tolerance_requirement".to_string(), requirement);

        let fit = entry
            .get("spec")
            .and_then(|s| s.get("fit"))
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| {
                capability
                    .get("required")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
            })
            .unwrap_or("the requested tolerance");
        let target = match fin_num(params.get("diameter")).filter(|&d| d > 0.0) {
            Some(d) => format!("D{} mm hole", fmt_g(d)),
            None => feature_id.clone(),
        };
        let mut feature_ids = vec![feature_id.clone()];
        if let Some(ref sid) = source_id {
            if !feature_ids.contains(sid) {
                feature_ids.push(sid.clone());
            }
        }
        let op_type = if method == "ream" {
            "ream_hole"
        } else {
            "fine_bore"
        };
        let prefix = if method == "ream" { "Ream" } else { "Fine-bore" };
        finish.push(json!({
            "id": format!("op29_hole_finish_{index:04}"),
            "sequence": 29,
            "operation_type": op_type,
            "label": format!("{prefix} {target} to {fit}"),
            "description": format!("Finish the recorded hole to {fit}. The tool, finishing allowance, inspection method, and requested tolerance require qualification."),
            "params": Value::Object(params),
            "feature_ids": feature_ids,
            "status": if reason.is_some() { "unavailable" } else { "ready" },
            "confidence": "exact",
            "preview_mode": "approximate",
            "geometry_source": "bound_feature_tolerance",
            "coverage_note": reason,
            "validation_status": "not_verified",
        }));
    }

    let mut retained: Vec<Value> = Vec::new();
    for original in operations {
        let mut op = original.clone();
        let op_type = op
            .get("operation_type")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if matches!(op_type.as_str(), "drill" | "side_drill" | "mill_cross_hole") {
            let orig_len = op
                .get("params")
                .and_then(|p| p.get("holes"))
                .and_then(Value::as_array)
                .map(|a| a.len());
            if let Some(orig_count) = orig_len {
                let filtered: Vec<Value> = op["params"]["holes"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .filter(|h| !replaced.contains(&val_str(h.get("id"))))
                    .cloned()
                    .collect();
                if filtered.is_empty() {
                    continue;
                }
                let new_count = filtered.len();
                if let Some(p_obj) = op.get_mut("params").and_then(Value::as_object_mut) {
                    p_obj.insert("holes".to_string(), Value::Array(filtered));
                }
                if let Some(fids) = op.get("feature_ids").and_then(Value::as_array).cloned() {
                    let kept_fids: Vec<Value> = fids
                        .into_iter()
                        .filter(|k| !replaced.contains(&val_str(Some(k))))
                        .collect();
                    if let Some(obj) = op.as_object_mut() {
                        obj.insert("feature_ids".to_string(), Value::Array(kept_fids));
                    }
                }
                if new_count != orig_count {
                    if let Some(obj) = op.as_object_mut() {
                        obj.insert(
                            "label".to_string(),
                            json!(format!(
                                "Drill {new_count} remaining source hole{}",
                                if new_count != 1 { "s" } else { "" }
                            )),
                        );
                        obj.insert(
                            "description".to_string(),
                            json!("Drill the remaining source holes. Toleranced holes use their separate finishing operations."),
                        );
                    }
                }
            }
        }
        if op_type.starts_with("side_bore") {
            let intersects = op
                .get("feature_ids")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().any(|k| replaced.contains(&val_str(Some(k)))))
                .unwrap_or(false);
            if intersects {
                continue;
            }
        }
        retained.push(op);
    }

    retained.extend(finish);
    retained
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spatial_hole_index_matches_linear_binding_on_dense_grid() {
        let mut holes = Vec::with_capacity(2500);
        for iy in 0..50 {
            for ix in 0..50 {
                let id = format!("H-{ix}-{iy}");
                let diam = if (ix + iy) % 2 == 0 { 8.0 } else { 10.0 };
                holes.push(json!({
                    "id": id,
                    "face_id": format!("F{}", iy * 50 + ix + 1),
                    "diameter": diam,
                    "through": true,
                    "center": {"x": (ix as f64) * 4.0, "y": (iy as f64) * 4.0, "z": 10.0},
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                }));
            }
        }
        let dims = json!({"x_center": 100.0, "y_center": 100.0, "z_center": 10.0});
        let index = HoleSpatialIndex::build(&holes);

        for iy in (0..50).step_by(5) {
            for ix in (0..50).step_by(5) {
                let diam = if (ix + iy) % 2 == 0 { 8.0 } else { 10.0 };
                let feat = json!({
                    "id": format!("H-{ix}-{iy}"),
                    "kind": "hole_through",
                    "nominal": {"diameter_mm": diam},
                    "signature": {
                        "centroid": [(ix as f64) * 4.0, (iy as f64) * 4.0, 10.0],
                        "axis_direction": [0.0, 0.0, 1.0],
                    },
                });
                let lin = bind_hole_geometry(&feat, &holes, &dims).unwrap();
                let idx = bind_hole_geometry_inner(&feat, &holes, Some(&index), &dims).unwrap();
                assert_eq!(lin, idx);
            }
        }
    }
}
