//! drill_point_bottom_v1 (PT-008117): a blind drilled hole whose flat bottom no tool makes keeps the drill point.
//!
//! Most CAD draws a blind drilled hole with a flat bottom. When no centre-cutting flat tool of the hole diameter reaches
//! the bottom and no boring bar enters the hole (`flat_bottom_tool_diameter_unavailable`), a twist drill of the hole
//! diameter drills the full diameter to the drawn bottom and its point stays below it. This is one part change to
//! accept, the lathe form of the D2O milling rule `drill_point` (`milling_partial.drill_point_groups`). The change
//! applies only when the point stays inside the material and the wall from the point to every other surface of the part
//! is not less than the wall at the drawn bottom (the rule of the deeper tap drill, `tapping.hole_walls`).

use d2cnc_classifier::models::StepGeometry;
use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScResult, Value};

use crate::axial_holes::{_drill_reaches, _mounting_limit, _run_features, _select_run_tools};
use crate::cam_resources::finite;
use crate::procurable_tools::tool_rows;
use crate::tailstock::_revolved;
use crate::tapping::hole_walls;
use crate::tool_availability::{purchase_cost, tier_rank};
use crate::uploaded_turning::{_candidates, _quantity as q};

pub const DRILL_POINT_KIND: &str = "drill_point_bottom";
pub const STOP: &str = "flat_bottom_tool_diameter_unavailable";

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn pts_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

fn openings_eq_one(feature: &JsonMap<String, Value>) -> bool {
    feature
        .get("openings")
        .and_then(Value::as_array)
        .is_some_and(|arr| arr.len() == 1 && arr[0].as_i64() == Some(1))
}

// py: lathe_cam/drill_point_bottom.py::drill_point_bottoms @ 0b8f77d3118f
pub fn drill_point_bottoms(
    features: &[JsonMap<String, Value>],
    geometry: &StepGeometry,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &str,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    // One `drill_point_bottom` change for each blind bore run that stops with `STOP` and that a drill of the
    // bore diameter makes with its point below the drawn bottom.
    let bores: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && f.get("topology").and_then(Value::as_str) == Some("blind")
                && openings_eq_one(f)
        })
        .collect();
    let native = bores.iter().any(|f| f.contains_key("segments"));
    let mut changes: Vec<JsonMap<String, Value>> = Vec::new();
    for bore in bores {
        let group: Vec<JsonMap<String, Value>> = if native {
            _run_features(features, bore)
        } else {
            features.to_vec()
        };
        let mat_val = Value::String(material.to_string());
        let (_tools, issues, _hole) = _select_run_tools(
            &group, config, machine, &mat_val, 0.0, "standard", None, None, None, None,
        )?;
        if issues.is_empty() || issues[0].get("code").and_then(Value::as_str) != Some(STOP) {
            continue;
        }
        if let Some(change) = _drill_point(geometry, &group, bore, config, machine, material)? {
            changes.push(change);
        }
    }
    Ok(changes)
}

// py: lathe_cam/drill_point_bottom.py::point_length @ 145931d930b6
pub fn point_length(diameter: f64, point_angle: f64) -> f64 {
    diameter / 2.0 / (point_angle / 2.0).to_radians().tan()
}

// py: lathe_cam/drill_point_bottom.py::_bottom_drill @ 3da8cc9faffe
pub fn _bottom_drill(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &str,
    diameter: f64,
    depth: f64,
) -> ScResult<Option<JsonMap<String, Value>>> {
    // The drill of the hole diameter with a point (0 < angle < 180) that reaches `depth` below the entry
    // clearance: owned first, then the lowest purchase cost (as the hole tools rank drills).
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let mat_val = Value::String(material.to_string());
    let mut pool: Vec<JsonMap<String, Value>> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        for tool in _candidates(config, machine, role, &mat_val)? {
            let d_val = q(&tool, "drill_dia_mm");
            let a_val = q(&tool, "point_angle_deg");
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let (Some(dv), Some(av)) = (d_val.as_ref(), a_val.as_ref()) else {
                continue;
            };
            if !finite(dv) || !finite(av) {
                continue;
            }
            let (Some(d), Some(a)) = (val_f64(Some(dv)), val_f64(Some(av))) else {
                continue;
            };
            let through_only = row.get("through_only").is_some_and(|v| match v {
                Value::Bool(b) => *b,
                Value::Null => false,
                Value::Number(n) => n.as_f64().unwrap_or(0.0) != 0.0,
                Value::String(s) => !s.is_empty(),
                Value::Array(a) => !a.is_empty(),
                Value::Object(m) => !m.is_empty(),
            });
            if (d - diameter).abs() > 1e-7
                || !(0.0 < a && a < 180.0)
                || through_only
                || _mounting_limit(&tool, row, machine).is_some()
            {
                continue;
            }
            if _drill_reaches(
                &tool,
                row,
                depth + 2.0 + point_length(d, a),
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            ) {
                pool.push(tool);
            }
        }
    }
    if pool.is_empty() {
        return Ok(None);
    }
    let sorted = py_sorted_by_key(
        pool,
        |t| {
            let has_proc = t.get("procurement").is_some_and(|v| match v {
                Value::Null => false,
                Value::Bool(b) => *b,
                Value::Object(m) => !m.is_empty(),
                Value::Array(a) => !a.is_empty(),
                Value::String(s) => !s.is_empty(),
                Value::Number(n) => n.as_f64().unwrap_or(0.0) != 0.0,
            });
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                has_proc,
                t.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    );
    Ok(sorted.into_iter().next())
}

// py: lathe_cam/drill_point_bottom.py::_drill_point @ 12298264e31c
pub fn _drill_point(
    geometry: &StepGeometry,
    group: &[JsonMap<String, Value>],
    bore: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &str,
) -> ScResult<Option<JsonMap<String, Value>>> {
    // The change row, or None: no straight flat bore, no drill of its diameter, or the point thins the wall.
    let bores: Vec<&JsonMap<String, Value>> = group
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .collect();
    if bores.is_empty() {
        return Ok(None);
    }
    let Some(diameter) = val_f64(bores[0].get("diameter_min_mm")) else {
        return Ok(None);
    };
    if bores.iter().any(|f| {
        val_f64(f.get("diameter_min_mm")).is_none_or(|d| (d - diameter).abs() > 1e-7)
            || val_f64(f.get("diameter_max_mm")).is_none_or(|d| (d - diameter).abs() > 1e-7)
    }) {
        // A stepped or tapered hole: not a drilled hole.
        return Ok(None);
    }
    let lo = bores
        .iter()
        .filter_map(|f| val_f64(f.get("z0_mm")))
        .fold(f64::INFINITY, f64::min);
    let hi = bores
        .iter()
        .filter_map(|f| val_f64(f.get("z1_mm")))
        .fold(f64::NEG_INFINITY, f64::max);
    let radius = diameter / 2.0;
    let floor = group.iter().find(|f| {
        if f.get("side").and_then(Value::as_str) != Some("radial_wall") {
            return false;
        }
        let pts = pts_zr(f);
        if pts.is_empty() {
            return false;
        }
        pts.iter().all(|p| (p.0 - lo).abs() < 1e-7)
            && pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) < 1e-7
            && (pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max) - radius).abs() < 1e-7
    });
    let Some(floor) = floor else {
        return Ok(None);
    };
    let Some(drill) = _bottom_drill(config, machine, material, diameter, hi - lo)? else {
        return Ok(None);
    };
    let angle = py_round(
        val_f64(q(&drill, "point_angle_deg").as_ref()).unwrap_or(118.0),
        2,
    );
    let apex = lo - point_length(diameter, angle);
    let drawn = _revolved(&[
        (lo, 0.0),
        (lo, radius),
        (lo + 1e-3, radius),
        (lo + 1e-3, 0.0),
    ])?;
    let point = _revolved(&[(apex, 0.0), (lo, radius), (lo, 0.0)])?;
    let cavity = _revolved(&[(lo, 0.0), (lo, radius), (hi, radius), (hi, 0.0)])?;
    let (drawn_wall, made_wall) = hole_walls(geometry, &cavity, &drawn, &point)?;
    // No break-through and no contact with another feature (a zero wall), and no thinner wall than drawn.
    if made_wall <= 1e-6 || made_wall < drawn_wall - 1e-6 {
        return Ok(None);
    }
    let mut out = JsonMap::new();
    out.insert(
        "kind".to_string(),
        Value::String(DRILL_POINT_KIND.to_string()),
    );
    out.insert(
        "feature_id".to_string(),
        bore.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "floor_feature_id".to_string(),
        floor.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "drill".to_string(),
        drill.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "drill_diameter_mm".to_string(),
        Value::from(py_round(diameter, 6)),
    );
    out.insert("point_angle_deg".to_string(), Value::from(angle));
    out.insert(
        "full_diameter_depth_mm".to_string(),
        Value::from(py_round(hi - lo, 6)),
    );
    out.insert(
        "point_length_mm".to_string(),
        Value::from(py_round(lo - apex, 6)),
    );
    out.insert(
        "made_apex_depth_mm".to_string(),
        Value::from(py_round(hi - apex, 6)),
    );
    out.insert(
        "modelled_bottom".to_string(),
        Value::String("flat".to_string()),
    );
    out.insert(
        "made_bottom".to_string(),
        Value::String("drill_point".to_string()),
    );
    out.insert(
        "modelled_wall_mm".to_string(),
        Value::from(py_round(drawn_wall, 6)),
    );
    out.insert(
        "made_wall_mm".to_string(),
        Value::from(py_round(made_wall, 6)),
    );
    out.insert("z_from_mm".to_string(), Value::from(py_round(apex, 6)));
    out.insert("z_to_mm".to_string(), Value::from(py_round(lo, 6)));
    out.insert("floor_z_mm".to_string(), Value::from(py_round(lo, 6)));
    out.insert("apex_z_mm".to_string(), Value::from(py_round(apex, 6)));
    out.insert("face_ids".to_string(), Value::Array(Vec::new()));
    out.insert("edge_ids".to_string(), Value::Array(Vec::new()));
    Ok(Some(out))
}
