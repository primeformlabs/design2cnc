//! Part 02 of `lathe_cam/axial_holes.py` (16 functions).

use std::collections::BTreeSet;

use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use super::part_01::{
    _access_radius, _bar_floor, _bar_reaches, _drill_reaches, _mounting_limit, _point_size_change,
    _run_features, _select_blind_size_tool, _select_centre_tool, _select_through_size_tools,
    _size_drill_entry_blocker, _spot_tools, _straight_through_bore, _through_size_drill,
    _unreachable_step,
    axial_profile_blockers, find_blind_bore_central_boss, flat_bottom_covers_walls,
    flat_bottom_features, internal_walls, overhang_ratio, select_central_boss_flat_tool,
    select_centre_flat_tool, select_entry_pilot_tool, select_flat_bottom_tool, spot_depth_mm,
    spot_usable_mm, step_flat_tools, BlindBoreCentralBoss,
};
use super::part_03::{
    _flat_walls, _through_size_operations, flat_bottom_operations, flat_covered_ids,
    pilot_fits_envelope,
};
use super::{
    candidates_hook, cutting_polygon_hook, dist2, feature_id_str, fmt_g, groove_owned_hook,
    openings_vec, opt_f64, parse_poly_pairs, points_zr, q_f64, q_val, req_f64, source_edges_vec,
    unique_ids, val_is_truthy, HoleOperationsError, HolePlanningError, BORING_ALLOWANCE_MM,
    BREAK_THROUGH_MM, HOLE_ENTRY_CLEARANCE_MM, SPOT_ENTRY_CLEARANCE_MM, TAPER_REAM_MAX_FEED,
    TAPER_REAM_STOCK_MM, TAPER_STEP_MM, TOLERANCE_GRADES,
};
use crate::cam_resources::{finite, MotionStream, ToolContract};
use crate::corner_deviations::corner_specs_for_tool;
use crate::cutting_data::load_cutting_data;
use crate::face_recess::face_pocket_fit;
use crate::iso_tooling::{decode_holder, nominal_tool_geometry};
use crate::material_regions::SectionModel;
use crate::procurable_tools::tool_rows;
use crate::second_setup::SOCKET_PLANNING_FACE_MM;
use crate::tailstock::EXTRA_PREFIX;
use crate::taper_features::taper_socket;
use crate::tool_availability::{job_cost, purchase_cost, tier_rank};
use crate::tooling::known;
use crate::turning_features::recognize_bores;
use crate::turning_strategies::{_stream, cutting_polygon};

pub type HoleSelectionResult = (
    IndexMap<String, JsonMap<String, Value>>,
    Vec<JsonMap<String, Value>>,
    Option<JsonMap<String, Value>>,
);

// py: lathe_cam/axial_holes.py::_behind_entry_features @ e41803a65883
pub fn _behind_entry_features(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
) -> Vec<(JsonMap<String, Value>, f64, f64, f64)> {
    let owned = groove_owned_hook(features);
    let mut out = Vec::new();
    for f in features {
        let points = points_zr(f);
        let side = f.get("side").and_then(Value::as_str);
        let kind = f.get("kind").and_then(Value::as_str);
        if !matches!(side, Some("id" | "radial_wall"))
            || matches!(kind, Some("bore" | "centre_hole" | "groove"))
            || owned.contains(&feature_id_str(f))
            || points.len() < 2
        {
            continue;
        }
        let mut best = points[0];
        for &p in &points[1..] {
            if (p.1, p.0) > (best.1, best.0) {
                best = p;
            }
        }
        let (z, r) = best;
        let access = _access_radius(bores, z);
        let back = _access_radius_back(bores, z);
        if let Some(acc) = access {
            if r > acc + 1e-6 && back.is_none_or(|b| r <= b + 1e-6) {
                out.push((f.clone(), z, r, acc));
            }
        }
    }
    out
}

// py: lathe_cam/axial_holes.py::_access_radius_back @ c1517fe116f8
pub fn _access_radius_back(bores: &[JsonMap<String, Value>], depth_z: f64) -> Option<f64> {
    let mirrored: Vec<JsonMap<String, Value>> = bores
        .iter()
        .map(|b| {
            let mut copy = b.clone();
            let pts: Vec<Value> = points_zr(b)
                .into_iter()
                .map(|(z, r)| Value::Array(vec![Value::from(-z), Value::from(r)]))
                .collect();
            copy.insert("points_zr".to_string(), Value::Array(pts));
            copy
        })
        .collect();
    _access_radius(&mirrored, -depth_z)
}

// py: lathe_cam/axial_holes.py::_second_setup_blocker @ 8635bcaa8ef8
pub fn _second_setup_blocker(
    feature_ids: &[String],
    values: Option<JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let mut seen = BTreeSet::new();
    let mut unique: Vec<Value> = Vec::new();
    for id in feature_ids {
        if seen.insert(id.clone()) {
            unique.push(Value::String(id.clone()));
        }
    }
    let mut out = JsonMap::new();
    out.insert(
        "code".to_string(),
        Value::String("second_setup_required".to_string()),
    );
    out.insert(
        "values".to_string(),
        Value::Object(values.unwrap_or_default()),
    );
    out.insert(
        "message".to_string(),
        Value::String(
            "The feature opens at the back end and needs a second setup after parting.".to_string(),
        ),
    );
    out.insert("feature_ids".to_string(), Value::Array(unique));
    out
}

// py: lathe_cam/axial_holes.py::select_hole_tools @ 560184d20e98
#[allow(clippy::too_many_arguments)]
pub fn select_hole_tools(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    pilot: f64,
    tolerance_grade: &str,
    hole_preferences: Option<&JsonMap<String, Value>>,
    general_tolerance: Option<&str>,
    stock_front_z: Option<f64>,
) -> ScResult<HoleSelectionResult> {
    let mut recess: BTreeSet<String> = BTreeSet::new();
    for f in features {
        if f.get("kind").and_then(Value::as_str) == Some("face_groove") {
            for e in source_edges_vec(f) {
                recess.insert(e);
            }
        }
    }
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "centre_hole")
            ) && !(f.get("topology").and_then(Value::as_str) == Some("blind")
                && source_edges_vec(f).iter().any(|e| recess.contains(e)))
        })
        .cloned()
        .collect();
    if bores.is_empty() {
        return Ok((IndexMap::new(), axial_profile_blockers(features), None));
    }
    let native = bores.iter().any(|f| {
        f.contains_key("segments") || f.get("kind").and_then(Value::as_str) == Some("centre_hole")
    });
    let groups: Vec<(JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> = if native {
        bores
            .iter()
            .map(|b| (b.clone(), _run_features(features, b)))
            .collect()
    } else {
        vec![(bores[0].clone(), features.to_vec())]
    };
    let mut selected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let mut plans: Vec<JsonMap<String, Value>> = Vec::new();
    let single = groups.len() == 1;

    for (bore, group) in &groups {
        let ids_str: Vec<String> = unique_ids(group)
            .into_iter()
            .filter_map(|v| v.as_str().map(String::from))
            .collect();
        if openings_vec(bore) == [-1] {
            issues.push(_second_setup_blocker(&ids_str, None));
            continue;
        }
        let (tools, blockers, hole) =
            if bore.get("kind").and_then(Value::as_str) == Some("centre_hole") {
                _select_centre_tool(group, bore, config, machine, material)?
            } else {
                let prec_set: BTreeSet<String> = hole_preferences
                    .and_then(|hp| hp.get("precision_bores"))
                    .and_then(Value::as_array)
                    .map(|arr| {
                        arr.iter()
                            .filter_map(Value::as_str)
                            .map(String::from)
                            .collect()
                    })
                    .unwrap_or_default();
                let precise = ids_str.iter().any(|id| prec_set.contains(id));
                let grade = if precise && tolerance_grade == "standard" {
                    "precision"
                } else {
                    tolerance_grade
                };
                let owned_reamers: Option<BTreeSet<String>> = if precise {
                    Some(
                        hole_preferences
                            .and_then(|hp| hp.get("owned_tool_ids"))
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter_map(Value::as_str)
                                    .map(String::from)
                                    .collect()
                            })
                            .unwrap_or_default(),
                    )
                } else {
                    None
                };
                let size_limits = hole_preferences
                    .and_then(|hp| hp.get("size_limits"))
                    .and_then(Value::as_object);
                _select_run_tools_with_context(
                    group,
                    Some(features),
                    config,
                    machine,
                    material,
                    pilot,
                    grade,
                    owned_reamers.as_ref(),
                    size_limits,
                    general_tolerance,
                    stock_front_z,
                )?
            };
        issues.extend(blockers);
        if let Some(h) = hole {
            let mut plan_entry = JsonMap::new();
            plan_entry.insert(
                "features".to_string(),
                Value::Array(group.iter().cloned().map(Value::Object).collect()),
            );
            let mut tools_obj = JsonMap::new();
            for (k, v) in &tools {
                tools_obj.insert(k.clone(), Value::Object(v.clone()));
            }
            plan_entry.insert("tools".to_string(), Value::Object(tools_obj));
            plan_entry.insert("hole".to_string(), Value::Object(h));
            plans.push(plan_entry);
        }
        let prefix = if single {
            String::new()
        } else {
            format!("{}/", feature_id_str(bore))
        };
        for (k, t) in tools {
            selected.insert(format!("{prefix}{k}"), t);
        }
    }
    if single {
        let h = plans
            .first()
            .and_then(|p| p.get("hole"))
            .and_then(Value::as_object)
            .cloned();
        return Ok((selected, issues, h));
    }
    let out_hole = if plans.is_empty() {
        None
    } else {
        let mut m = JsonMap::new();
        m.insert(
            "runs".to_string(),
            Value::Array(plans.into_iter().map(Value::Object).collect()),
        );
        Some(m)
    };
    Ok((selected, issues, out_hole))
}

// py: lathe_cam/axial_holes.py::_select_run_tools @ 035a3cf91c27
#[allow(clippy::too_many_arguments)]
pub fn _select_run_tools(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    pilot: f64,
    tolerance_grade: &str,
    owned_reamers: Option<&BTreeSet<String>>,
    size_limits: Option<&JsonMap<String, Value>>,
    general_tolerance: Option<&str>,
    stock_front_z: Option<f64>,
) -> ScResult<HoleSelectionResult> {
    _select_run_tools_with_context(
        features,
        None,
        config,
        machine,
        material,
        pilot,
        tolerance_grade,
        owned_reamers,
        size_limits,
        general_tolerance,
        stock_front_z,
    )
}

#[allow(clippy::too_many_arguments)]
fn _select_run_tools_with_context(
    features: &[JsonMap<String, Value>],
    all_features: Option<&[JsonMap<String, Value>]>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    mut pilot: f64,
    tolerance_grade: &str,
    owned_reamers: Option<&BTreeSet<String>>,
    size_limits: Option<&JsonMap<String, Value>>,
    general_tolerance: Option<&str>,
    stock_front_z: Option<f64>,
) -> ScResult<HoleSelectionResult> {
    let issues = axial_profile_blockers(features);
    if !issues.is_empty() {
        return Ok((IndexMap::new(), issues, None));
    }
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .cloned()
        .collect();
    if bores.is_empty() {
        return Ok((IndexMap::new(), Vec::new(), None));
    }
    if !TOLERANCE_GRADES.contains(&tolerance_grade) {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("invalid_request".to_string()),
        );
        b.insert(
            "message".to_string(),
            Value::String(
                "The tolerance_grade must be standard, precision, or high_precision.".to_string(),
            ),
        );
        b.insert(
            "feature_ids".to_string(),
            Value::Array(
                bores
                    .iter()
                    .map(|f| Value::String(feature_id_str(f)))
                    .collect(),
            ),
        );
        return Ok((IndexMap::new(), vec![b], None));
    }
    if let Some(owned) = owned_reamers {
        if let Some((sel, blk, Some(mut hole))) = _select_through_size_tools(
            features,
            &bores,
            config,
            machine,
            material,
            tolerance_grade,
            pilot,
        )? {
            if blk.is_empty()
                && sel
                    .get("ream")
                    .and_then(|r| r.get("assembly_id"))
                    .and_then(Value::as_str)
                    .is_some_and(|aid| owned.contains(aid))
            {
                let diameter = req_f64(&bores[0], "diameter_min_mm")?;
                let allow = opt_f64(hole.get("reaming_allowance_mm")).unwrap_or(0.0);
                hole.insert(
                    "notes".to_string(),
                    Value::Array(vec![Value::String(format!(
                        "D2O owns the {} mm H7 reamer. The pilot drill leaves {} mm diametral allowance; the reamer sizes the H7 bore.",
                        fmt_g(diameter),
                        fmt_g(allow),
                    ))]),
                );
                return Ok((sel, Vec::new(), Some(hole)));
            }
        }
    }

    let size_fallback = |p_val: f64| -> ScResult<Option<HoleSelectionResult>> {
        if let Some(res) = _select_through_size_tools(
            features,
            &bores,
            config,
            machine,
            material,
            tolerance_grade,
            p_val,
        )? {
            return Ok(Some(res));
        }
        _select_blind_size_tool(
            features,
            &bores,
            config,
            machine,
            material,
            tolerance_grade,
            p_val,
        )
    };

    let cylinders: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| {
            let dmax = opt_f64(f.get("diameter_max_mm")).unwrap_or(0.0);
            let dmin = opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
            (dmax - dmin).abs() < 1e-7
        })
        .collect();
    if cylinders.is_empty() {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        b.insert(
            "message".to_string(),
            Value::String("The bore needs a cylindrical drill entry.".to_string()),
        );
        b.insert(
            "feature_ids".to_string(),
            Value::Array(
                bores
                    .iter()
                    .map(|f| Value::String(feature_id_str(f)))
                    .collect(),
            ),
        );
        return Ok((IndexMap::new(), vec![b], None));
    }

    let diameter = cylinders
        .iter()
        .filter_map(|f| opt_f64(f.get("diameter_min_mm")))
        .fold(f64::INFINITY, f64::min);
    let lo = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .fold(f64::INFINITY, f64::min);
    let hi = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .fold(f64::NEG_INFINITY, f64::max);
    // Collect per-step cylindrical spans from both `bores` and ID profile `cylinder` features
    // so stepped bores represented either as multiple bore rows or as one compound bore + ID
    // cylinder profiles resolve the narrowest step's own axial depth accurately.
    let mut step_cyls: Vec<(f64, f64, f64)> = Vec::new();
    for f in features {
        if f.get("side").and_then(Value::as_str) == Some("id")
            && f.get("kind").and_then(Value::as_str) == Some("cylinder")
        {
            let pts = points_zr(f);
            if pts.len() >= 2 {
                let z0 = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let z1 = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                let rmin = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                let rmax = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
                if z1 > z0 + 1e-7 && (rmax - rmin).abs() < 1e-5 {
                    step_cyls.push((z0, z1, 2.0 * rmin));
                }
            }
        }
    }
    if step_cyls.is_empty() {
        for f in &cylinders {
            if let (Some(z0), Some(z1), Some(d)) = (
                opt_f64(f.get("z0_mm")),
                opt_f64(f.get("z1_mm")),
                opt_f64(f.get("diameter_min_mm")),
            ) {
                if z1 > z0 + 1e-7 {
                    step_cyls.push((z0, z1, d));
                }
            }
        }
    }
    let narrow_lo = step_cyls
        .iter()
        .filter(|&&(_, _, d)| d <= diameter + 1e-5)
        .map(|&(z0, _, _)| z0)
        .fold(f64::INFINITY, f64::min);
    let narrow_hi = step_cyls
        .iter()
        .filter(|&&(_, _, d)| d <= diameter + 1e-5)
        .map(|&(_, z1, _)| z1)
        .fold(f64::NEG_INFINITY, f64::max);
    let narrow_step_depth = if narrow_lo.is_finite() && narrow_hi.is_finite() && narrow_hi > narrow_lo {
        narrow_hi - narrow_lo
    } else {
        hi - lo
    };
    let is_stepped_bore = step_cyls.iter().any(|&(_, _, d)| d > diameter + 1e-5);
    let ids = unique_ids(&bores);

    let flat_bottom = bores
        .iter()
        .any(|f| f.get("topology").and_then(Value::as_str) == Some("blind"))
        && !bores
            .iter()
            .any(|f| opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0) < 1e-7);
    let central_boss: Option<BlindBoreCentralBoss> = if flat_bottom && flat_bottom_features(features).is_empty() {
        find_blind_bore_central_boss(features, &bores)
    } else {
        None
    };
    let mut flat_tool: Option<JsonMap<String, Value>> = None;
    let mut centre_flat_pending = false;
    let mut flat_issues: Vec<JsonMap<String, Value>> = Vec::new();
    if flat_bottom && central_boss.is_none() {
        let (ft, f_iss) =
            select_flat_bottom_tool(features, config, machine, material, None, None, false)?;
        flat_tool = ft;
        flat_issues = f_iss;
        if !flat_issues.is_empty()
            && flat_issues[0].get("code").and_then(Value::as_str)
                == Some("flat_bottom_tool_diameter_unavailable")
            && pilot <= 0.0
        {
            centre_flat_pending = true;
        } else if !flat_issues.is_empty() {
            return Ok((IndexMap::new(), flat_issues, None));
        }
        if flat_bottom_features(features).is_empty() {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("hole_profile_incomplete".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String("The blind bore has no complete flat-bottom wall.".to_string()),
            );
            b.insert("feature_ids".to_string(), Value::Array(ids));
            return Ok((IndexMap::new(), vec![b], None));
        }
    }

    if bores.iter().any(|f| !openings_vec(f).contains(&1)) {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        b.insert(
            "message".to_string(),
            Value::String("The bore needs a tool approach from the facing end.".to_string()),
        );
        b.insert("feature_ids".to_string(), Value::Array(ids));
        return Ok((IndexMap::new(), vec![b], None));
    }

    let through = bores
        .iter()
        .all(|f| f.get("topology").and_then(Value::as_str) == Some("through"));
    let behind = if through {
        _behind_entry_features(features, &bores)
    } else {
        Vec::new()
    };
    if !behind.is_empty() {
        let mut best = &behind[0];
        for item in &behind[1..] {
            if item.2 - item.3 > best.2 - best.3 {
                best = item;
            }
        }
        let mut vals = JsonMap::new();
        vals.insert("diameter_mm".to_string(), Value::from(2.0 * best.2));
        vals.insert(
            "entry_bore_diameter_mm".to_string(),
            Value::from(2.0 * best.3),
        );
        vals.insert("z_mm".to_string(), Value::from(best.1));
        let behind_ids: Vec<String> = behind.iter().map(|b| feature_id_str(&b.0)).collect();
        return Ok((
            IndexMap::new(),
            vec![_second_setup_blocker(&behind_ids, Some(vals))],
            None,
        ));
    }

    let min_cyl_z0 = cylinders
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .fold(f64::INFINITY, f64::min);
    let drilling_end = |point: f64| -> f64 {
        if through {
            lo - BREAK_THROUGH_MM
        } else {
            (lo + point).max(min_cyl_z0)
        }
    };

    let mut selected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    if let Some(ref ft) = flat_tool {
        selected.insert("flat_bottom_finish".to_string(), ft.clone());
    }
    let mut angle: Option<f64> = None;
    let mut full_end: Option<f64> = None;
    let rows_list = tool_rows(machine)?;
    let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for r in rows_list {
        if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
            rows.insert(aid.to_string(), r);
        }
    }
    let bars = candidates_hook(config, machine, "bore", material)?;

    let has_extra = features
        .iter()
        .any(|f| feature_id_str(f).starts_with(EXTRA_PREFIX));
    let zone_walls: Vec<f64> = features
        .iter()
        .filter(|f| {
            matches!(
                f.get("side").and_then(Value::as_str),
                Some("id" | "radial_wall")
            ) && f.get("kind").and_then(Value::as_str) != Some("bore")
                && !feature_id_str(f).starts_with(EXTRA_PREFIX)
        })
        .flat_map(|f| points_zr(f).into_iter().map(|p| p.0))
        .collect();
    let work_lo = if !zone_walls.is_empty() && has_extra {
        zone_walls.into_iter().fold(f64::INFINITY, f64::min)
    } else {
        lo
    };
    let work_diameter = if work_lo != lo {
        features
            .iter()
            .filter(|f| {
                f.get("side").and_then(Value::as_str) == Some("id")
                    && f.get("kind").and_then(Value::as_str) != Some("bore")
                    && !feature_id_str(f).starts_with(EXTRA_PREFIX)
            })
            .flat_map(|f| points_zr(f).into_iter().map(|p| 2.0 * p.1))
            .reduce(f64::min)
            .unwrap_or(diameter)
    } else {
        diameter
    };

    let bars_for = |radius: f64, floor: Option<f64>| -> Vec<JsonMap<String, Value>> {
        let mut out = Vec::new();
        for t in &bars {
            let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let (Some(min_b), Some(_reach), Some(shank)) = (
                q_f64(t, "min_bore_mm"),
                q_f64(t, "reach_mm"),
                q_f64(t, "shank_diameter_mm"),
            ) else {
                continue;
            };
            if min_b > 2.0 * radius + 1e-8 || shank >= 2.0 * radius {
                continue;
            }
            let target_floor = floor.unwrap_or(work_lo);
            if !_bar_reaches(t, row, hi + 2.0 - target_floor) {
                continue;
            }
            let nom = nominal_tool_geometry(row);
            let Some(poly) = parse_poly_pairs(nom.get("cutting_polygon_zr_mm")) else {
                continue;
            };
            if poly.is_empty() {
                continue;
            }
            let max_r = poly.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let centre = radius - max_r - 0.1;
            let max_abs = poly
                .iter()
                .map(|p| (centre + p.1).abs())
                .fold(0.0_f64, f64::max);
            if max_abs < radius {
                out.push(t.clone());
            }
        }
        out
    };

    let mut centre_flat_used = false;
    if let Some(ref boss) = central_boss {
        // 1. Select a face-grooving tool that reaches the annular floor from `boss.z_open`
        //    without colliding with either the outer bore wall or the raised central boss.
        //    Keep `bore_depth = |z_open - z_floor|` for lathe blade-reach clearance so a short
        //    holder shank never collides with the upper bore wall, while measuring the annular
        //    recess depth itself from the boss top (`boss_height = |z_boss - z_floor|`).
        let context_feats = all_features.unwrap_or(features);
        let bore_depth = (boss.z_open - boss.z_floor).abs();
        let boss_height = (boss.z_boss - boss.z_floor).abs();
        let mut pocket = JsonMap::new();
        pocket.insert("r_in_mm".to_string(), Value::from(boss.r_boss_base));
        pocket.insert("r_out_mm".to_string(), Value::from(boss.r_floor_outer));
        pocket.insert("depth_mm".to_string(), Value::from(bore_depth));
        pocket.insert("z0_mm".to_string(), Value::from(boss.z_floor));
        pocket.insert("z1_mm".to_string(), Value::from(boss.z_open));

        let mut fg_fits: Vec<JsonMap<String, Value>> = Vec::new();
        let mut fg_attempts: Vec<JsonMap<String, Value>> = Vec::new();
        let mut fg_assumed: BTreeSet<String> = BTreeSet::new();
        for tool in candidates_hook(config, machine, "groove_face", material)? {
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let empty_r = JsonMap::new();
            let row = tool
                .get("procurement")
                .and_then(Value::as_object)
                .or_else(|| rows.get(&aid))
                .unwrap_or(&empty_r);
            let (mut reason, numbers) = face_pocket_fit(context_feats, &pocket, row);
            // If the central boss has a sloped/chamfered wall (`r_boss_top < r_boss_base`),
            // verify the face-grooving blade outer edge clears the outer bore wall while
            // its inner corner traces the entire boss wall down to `z_floor`.
            if reason.is_none() && boss.r_boss_top < boss.r_boss_base - 1e-7 {
                if let Some(gw) = q_f64(&tool, "groove_width_mm")
                    .or_else(|| opt_f64(row.get("groove_width_mm")))
                {
                    let clears_outer = boss.boss_wall_zr.iter().all(|&(zp, rp)| {
                        let acc = _access_radius(&bores, zp).unwrap_or(boss.r_floor_outer);
                        rp + gw <= acc + 1e-6
                    });
                    if !clears_outer {
                        reason = Some("blade_wider_than_boss_clearance");
                    }
                }
            }
            let mut att = JsonMap::new();
            att.insert("assembly_id".to_string(), Value::String(aid.clone()));
            att.insert(
                "reason".to_string(),
                reason
                    .map(|r| Value::String(r.to_string()))
                    .unwrap_or(Value::Null),
            );
            att.insert("values".to_string(), Value::Object(numbers.clone()));
            fg_attempts.push(att);
            if reason.is_none() {
                fg_fits.push(tool);
            }
            if numbers.keys().any(|n| n.starts_with("assumed_")) {
                fg_assumed.insert(aid);
            }
        }
        if fg_fits.is_empty() {
            let mut vals = JsonMap::new();
            vals.insert(
                "inner_diameter_mm".to_string(),
                Value::from(2.0 * boss.r_boss_base),
            );
            vals.insert(
                "outer_diameter_mm".to_string(),
                Value::from(2.0 * boss.r_floor_outer),
            );
            vals.insert("depth_mm".to_string(), Value::from(boss_height));
            vals.insert("bore_depth_mm".to_string(), Value::from(bore_depth));
            vals.insert("boss_top_z_mm".to_string(), Value::from(boss.z_boss));
            vals.insert("floor_z_mm".to_string(), Value::from(boss.z_floor));
            let (hz0, hz1) = if boss.z_floor <= boss.z_boss {
                (boss.z_floor, boss.z_boss)
            } else {
                (boss.z_boss, boss.z_floor)
            };
            let mut handoff = JsonMap::new();
            handoff.insert(
                "kind".to_string(),
                Value::String("bore_boss_recess".to_string()),
            );
            handoff.insert("z0_mm".to_string(), Value::from(hz0));
            handoff.insert("z1_mm".to_string(), Value::from(hz1));
            handoff.insert(
                "large_diameter_mm".to_string(),
                Value::from(2.0 * boss.r_floor_outer),
            );
            handoff.insert(
                "small_diameter_mm".to_string(),
                Value::from(2.0 * boss.r_boss_base),
            );
            handoff.insert("depth_mm".to_string(), Value::from(py_round(boss_height, 6)));
            handoff.insert(
                "bore_depth_mm".to_string(),
                Value::from(py_round(bore_depth, 6)),
            );
            handoff.insert(
                "end".to_string(),
                Value::String(if boss.back { "back" } else { "front" }.to_string()),
            );
            handoff.insert(
                "feature_ids".to_string(),
                Value::Array(
                    boss.all_feature_ids()
                        .into_iter()
                        .map(Value::String)
                        .collect(),
                ),
            );
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert(
                "detail".to_string(),
                Value::String("face_groove_tool_unavailable".to_string()),
            );
            b.insert(
                "tool_role".to_string(),
                Value::String("groove_face".to_string()),
            );
            b.insert("handoff".to_string(), Value::Object(handoff));
            b.insert(
                "feature_ids".to_string(),
                Value::Array(
                    boss.all_feature_ids()
                        .into_iter()
                        .map(Value::String)
                        .collect(),
                ),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "The annular bore recess from \u{00d8}{} to \u{00d8}{} mm ({} mm deep from the boss top, {} mm from the bore opening) needs a face grooving tool that fits it.",
                    fmt_g(2.0 * boss.r_boss_base),
                    fmt_g(2.0 * boss.r_floor_outer),
                    fmt_g(boss_height),
                    fmt_g(bore_depth),
                )),
            );
            b.insert("values".to_string(), Value::Object(vals));
            b.insert(
                "tool_attempts".to_string(),
                Value::Array(fg_attempts.into_iter().map(Value::Object).collect()),
            );
            return Ok((IndexMap::new(), vec![b], None));
        }
        let chosen_fg = fg_fits
            .into_iter()
            .min_by_key(|tool| {
                let aid = tool
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string();
                let gw = q_f64(tool, "groove_width_mm").unwrap_or(0.0);
                (
                    tier_rank(Some(tool)),
                    fg_assumed.contains(&aid),
                    PyFloat(purchase_cost(Some(tool))),
                    PyFloat(-gw),
                    aid,
                )
            })
            .unwrap();
        selected.insert("bore_face_groove".to_string(), chosen_fg);

        // 2. Select a 180-degree centre-cutting flat-bottom drill stopping strictly at
        //    `boss.z_boss` (NEVER deeper than `boss.z_boss`, so the central stop boss is never gouged).
        let boss_access = _access_radius(&bores, boss.z_boss).unwrap_or(boss.r_floor_outer);
        let upper_needs_bar = features.iter().any(|f| {
            if f.get("side").and_then(Value::as_str) != Some("id")
                || matches!(
                    f.get("kind").and_then(Value::as_str),
                    Some("bore" | "groove")
                )
            {
                return false;
            }
            let pts = points_zr(f);
            let above_boss = pts.iter().any(|p| p.0 > boss.z_boss + 1e-6);
            if !above_boss {
                return false;
            }
            f.get("kind").and_then(Value::as_str) != Some("cylinder")
                || val_is_truthy(f.get("diameter_tolerance_mm"))
                || pts.iter().any(|p| (p.1 - boss_access).abs() > 1e-6)
        });
        let cf = select_central_boss_flat_tool(
            &bores,
            boss,
            config,
            machine,
            material,
            stock_front_z,
            upper_needs_bar,
            |r| bars_for(r, Some(boss.z_boss)),
        )?;
        let Some((cf_tool, needs_bar)) = cf else {
            let mut vals = JsonMap::new();
            vals.insert(
                "boss_diameter_mm".to_string(),
                Value::from(2.0 * boss.r_boss_top),
            );
            vals.insert(
                "bore_diameter_mm".to_string(),
                Value::from(2.0 * boss_access),
            );
            vals.insert(
                "required_reach_mm".to_string(),
                Value::from(hi + 2.0 - boss.z_boss),
            );
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("flat_bottom_tool_diameter_unavailable".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "The central stop boss (\u{00d8}{} mm at {} mm depth) needs a centre-cutting flat-bottom tool that stops at the boss top without gouging it.",
                    fmt_g(2.0 * boss.r_boss_top),
                    fmt_g(hi - boss.z_boss),
                )),
            );
            b.insert("feature_ids".to_string(), Value::Array(ids));
            b.insert("values".to_string(), Value::Object(vals));
            return Ok((IndexMap::new(), vec![b], None));
        };
        let d = q_f64(&cf_tool, "drill_dia_mm").unwrap_or(0.0);
        selected.insert("drill".to_string(), cf_tool);
        pilot = d / 2.0;
        angle = Some(180.0);
        full_end = Some(boss.z_boss);
        centre_flat_used = true;

        if !needs_bar {
            let mut h = JsonMap::new();
            h.insert("pilot_radius_mm".to_string(), Value::from(pilot));
            h.insert("entry_z_mm".to_string(), Value::from(hi + 2.0));
            h.insert("full_end_z_mm".to_string(), Value::from(boss.z_boss));
            h.insert("point_angle_deg".to_string(), Value::from(180.0));
            h.insert("through".to_string(), Value::Bool(false));
            h.insert("depth_mm".to_string(), Value::from(hi - boss.z_boss));
            h.insert("centre_flat".to_string(), Value::Bool(true));
            h.insert(
                "bore_feature_id".to_string(),
                Value::String(feature_id_str(cylinders[0])),
            );
            h.insert(
                "central_boss".to_string(),
                Value::Object(_central_boss_meta(boss)),
            );
            h.insert(
                "notes".to_string(),
                Value::Array(vec![Value::String(format!(
                    "Flat-bottom drill ({} mm) stops at the central stop boss top (Z{} mm); face-grooving cuts the annular floor down to Z{} mm without gouging the boss.",
                    fmt_g(d),
                    fmt_g(boss.z_boss),
                    fmt_g(boss.z_floor),
                ))]),
            );
            return Ok((selected, Vec::new(), Some(h)));
        }
    } else if centre_flat_pending {
        let cf =
            select_centre_flat_tool(features, config, machine, material, |r| bars_for(r, None))?;
        let Some(cf_tool) = cf else {
            return Ok((IndexMap::new(), flat_issues, None));
        };
        let d = q_f64(&cf_tool, "drill_dia_mm").unwrap_or(0.0);
        selected.insert("drill".to_string(), cf_tool);
        pilot = d / 2.0;
        angle = Some(180.0);
        full_end = Some(lo);
        centre_flat_used = true;
    }

    if pilot <= 0.0 {
        let mut drills: Vec<JsonMap<String, Value>> = Vec::new();
        for role in ["drill", "pilot_drill"] {
            for t in candidates_hook(config, machine, role, material)? {
                let app = t
                    .get("procurement")
                    .and_then(Value::as_object)
                    .and_then(|p| p.get("application"))
                    .and_then(Value::as_str);
                if app != Some("through_bore_sizing") {
                    drills.push(t);
                }
            }
        }
        drills.extend(candidates_hook(config, machine, "pilot_drill", material)?);
        let mut fit: Vec<JsonMap<String, Value>> = Vec::new();
        let mut unqualified: Vec<(JsonMap<String, Value>, bool, bool)> = Vec::new();
        for tool in drills {
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let d = q_f64(&tool, "drill_dia_mm");
            let a = q_f64(&tool, "point_angle_deg");
            let through_only = val_is_truthy(row.get("through_only"));
            let flat_through = through_only && through && a == Some(180.0);
            if through_only && !through {
                continue;
            }
            let (Some(d), Some(a)) = (d, a) else {
                continue;
            };
            if d <= 0.0
                || !((0.0 < a && a < 180.0) || flat_through)
                || d > diameter - 2.0 * BORING_ALLOWANCE_MM + 1e-8
            {
                continue;
            }
            let missing_shank = row.get("actual_shank_mm").is_none_or(Value::is_null)
                && q_val(&tool, "actual_shank_mm").is_none()
                && q_val(&tool, "shank_diameter_mm").is_none();
            let missing_depth = row.contains_key("max_depth_mm") && row["max_depth_mm"].is_null();
            if missing_shank || missing_depth {
                unqualified.push((tool.clone(), missing_shank, missing_depth));
            }
            if _mounting_limit(&tool, row, machine).is_some() {
                continue;
            }
            let point = d / 2.0 / (a / 2.0).to_radians().tan();
            let end = drilling_end(point);
            let entry = match stock_front_z.filter(|z| z.is_finite()) {
                Some(sfz) => (hi + 2.0).max(sfz),
                None => hi + 2.0,
            };
            if _drill_reaches(
                &tool,
                row,
                entry - end + point,
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            ) && pilot_fits_envelope(&bores, d / 2.0, end, a)
            {
                fit.push(tool);
            }
        }
        let stocked_u: Vec<JsonMap<String, Value>> = fit
            .iter()
            .filter(|t| {
                t.get("assembly_id").and_then(Value::as_str) == Some("drill_udrill_20")
                    && diameter >= 22.0
                    && hi - lo <= 40.0
            })
            .cloned()
            .collect();
        if fit.is_empty() {
            let fallback = size_fallback(pilot)?;
            if let Some(fb) = &fallback {
                if fb.1.is_empty() {
                    return Ok(fallback.unwrap());
                }
            }
            let bar_fits_narrow = bars.iter().any(|t| {
                q_f64(t, "min_bore_mm").is_some_and(|m| m <= diameter + 1e-8)
                    && q_f64(t, "shank_diameter_mm").is_some_and(|s| s < diameter - 1e-8)
            });
            // For a stepped through-bore whose narrowest step is too small for any boring bar
            // (e.g. a Ø2-Ø5 mm bottom through-step under a wide counterbore), do not bail out
            // demanding a `diameter - 1.0 mm` pilot drill before trying drill-to-size + entry
            // counter-pilot + boring bar on the wider upper bore.
            if through && is_stepped_bore && flat_tool.is_none() && !bar_fits_narrow {
                if let Some(sz) = _through_size_drill(
                    features,
                    &bores,
                    config,
                    machine,
                    material,
                    lo,
                    hi,
                    tolerance_grade,
                    size_limits,
                    general_tolerance,
                    false,
                )? {
                    let sr = opt_f64(sz.get("section_radius_mm")).unwrap_or(0.0);
                    if let Some(ef) = _bar_floor(features, &[], sr, &[]) {
                        if ef > lo + 1e-7 && ef < hi - 1e-7 {
                            if let Some((ep_tool, _ep_end, _ep_r, _ep_ang, _ep_bars)) =
                                select_entry_pilot_tool(
                                    &bores,
                                    config,
                                    machine,
                                    material,
                                    sr,
                                    ef,
                                    hi,
                                    stock_front_z,
                                    |r| bars_for(r, Some(ef)),
                                )?
                            {
                                let _ = ep_tool;
                                // Seed `drill` with the exact-size through drill so the stepped
                                // bore path below (lines 943+) selects `sized` + `entry_pilot` +
                                // boring bar cleanly without demanding a smaller pilot drill.
                                if let Some(st) = sz.get("tool").and_then(Value::as_object) {
                                    fit.push(st.clone());
                                }
                            }
                        }
                    }
                }
            }
        }
        if fit.is_empty() {
            let fallback = size_fallback(pilot)?;
            if !unqualified.is_empty() {
                let mut best = &unqualified[0];
                let key_fn = |item: &(JsonMap<String, Value>, bool, bool)| {
                    (
                        tier_rank(Some(&item.0)),
                        PyFloat(-q_f64(&item.0, "drill_dia_mm").unwrap_or(0.0)),
                    )
                };
                for item in &unqualified[1..] {
                    if key_fn(item) < key_fn(best) {
                        best = item;
                    }
                }
                let (ref tool, shank, depth) = *best;
                let d = q_f64(tool, "drill_dia_mm").unwrap_or(0.0);
                let pa = q_f64(tool, "point_angle_deg").unwrap_or(118.0);
                let point = d / 2.0 / (pa / 2.0).to_radians().tan();
                let mut vals = JsonMap::new();
                vals.insert("bore_diameter_mm".to_string(), Value::from(diameter));
                vals.insert("hole_depth_mm".to_string(), Value::from(hi - lo));
                vals.insert("drill_diameter_mm".to_string(), Value::from(d));
                vals.insert(
                    "required_reach_mm".to_string(),
                    Value::from(hi + 2.0 - drilling_end(point) + point),
                );
                vals.insert(
                    "shank_unverified".to_string(),
                    Value::from(i64::from(shank)),
                );
                vals.insert(
                    "depth_unverified".to_string(),
                    Value::from(i64::from(depth)),
                );
                let aid = tool
                    .get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let msg = format!(
                    "The {} mm bore can use pilot drilling and boring, but pilot {aid} ({} mm) lacks {}{}{} evidence. Qualify the pilot tool before planning motion.",
                    fmt_g(diameter),
                    fmt_g(d),
                    if shank { "shank diameter" } else { "" },
                    if shank && depth { " and " } else { "" },
                    if depth { "catalogue usable depth" } else { "" },
                );
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "detail".to_string(),
                    Value::String("pilot_drill_data_unavailable".to_string()),
                );
                b.insert("tool_role".to_string(), Value::String("drill".to_string()));
                b.insert("feature_ids".to_string(), Value::Array(ids));
                b.insert("values".to_string(), Value::Object(vals));
                b.insert("message".to_string(), Value::String(msg));
                return Ok((IndexMap::new(), vec![b], None));
            }
            if let Some(fb) = fallback {
                return Ok(fb);
            }
            let bar_fits_narrow = bars.iter().any(|t| {
                q_f64(t, "min_bore_mm").is_some_and(|m| m <= diameter + 1e-8)
                    && q_f64(t, "shank_diameter_mm").is_some_and(|s| s < diameter - 1e-8)
            });
            let max_drill_dia = if !bar_fits_narrow {
                diameter
            } else {
                (diameter - 2.0 * BORING_ALLOWANCE_MM).max(0.0)
            };
            let use_step_depth = is_stepped_bore
                && narrow_step_depth > 1e-6
                && narrow_step_depth < (hi - lo) - 1e-6;
            let reported_depth = if use_step_depth {
                narrow_step_depth
            } else {
                hi - lo
            };
            let mut vals = JsonMap::new();
            vals.insert("bore_diameter_mm".to_string(), Value::from(diameter));
            vals.insert(
                "max_drill_diameter_mm".to_string(),
                Value::from(max_drill_dia),
            );
            vals.insert("hole_depth_mm".to_string(), Value::from(reported_depth));
            if use_step_depth {
                vals.insert("step_depth_mm".to_string(), Value::from(narrow_step_depth));
                vals.insert("total_bore_depth_mm".to_string(), Value::from(hi - lo));
            }
            let message = if use_step_depth && !bar_fits_narrow {
                format!(
                    "Needs a {} mm turret drill for the {} mm deep bore step (overall stepped bore depth {} mm). No drill meets the diameter, depth, shank, socket, and sleeve limits.",
                    fmt_g(max_drill_dia),
                    fmt_g(reported_depth),
                    fmt_g(hi - lo),
                )
            } else if use_step_depth {
                format!(
                    "Needs a turret drill at most {} mm in diameter for the {} mm deep bore step (overall stepped bore depth {} mm). No drill meets the diameter, depth, shank, socket, and sleeve limits.",
                    fmt_g(max_drill_dia),
                    fmt_g(reported_depth),
                    fmt_g(hi - lo),
                )
            } else {
                format!(
                    "Needs a turret drill at most {} mm in diameter with at least {} mm usable depth. No drill meets the diameter, depth, shank, socket, and sleeve limits.",
                    fmt_g(max_drill_dia),
                    fmt_g(reported_depth),
                )
            };
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert("message".to_string(), Value::String(message));
            b.insert("feature_ids".to_string(), Value::Array(ids));
            b.insert(
                "detail".to_string(),
                Value::String("drill_unavailable".to_string()),
            );
            b.insert("tool_role".to_string(), Value::String("drill".to_string()));
            b.insert("values".to_string(), Value::Object(vals));
            return Ok((IndexMap::new(), vec![b], None));
        }

        let plan_tier = |t: &JsonMap<String, Value>| -> Option<i64> {
            let d = q_f64(t, "drill_dia_mm")?;
            let bar_list = bars_for(d / 2.0, None);
            let min_bar = bar_list.iter().map(|b| tier_rank(Some(b))).min()?;
            Some(tier_rank(Some(t)).max(min_bar))
        };
        let with_bar: Vec<JsonMap<String, Value>> = fit
            .iter()
            .filter(|t| plan_tier(t).is_some())
            .cloned()
            .collect();
        let flat_covers = flat_tool.as_ref().is_some_and(|ft| {
            q_f64(ft, "drill_dia_mm").is_some_and(|d| flat_bottom_covers_walls(features, d))
        });
        if !with_bar.is_empty() && !flat_covers {
            fit = with_bar;
        }
        let mat_val = material.clone();
        let drill = if let Some(su) = stocked_u.first() {
            su.clone()
        } else {
            let sorted_fit = py_sorted_by_key(
                fit,
                |t| {
                    let pt = plan_tier(t)
                        .filter(|&v| v != 0)
                        .unwrap_or_else(|| tier_rank(Some(t)));
                    let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
                    let row = rows.get(aid);
                    let d = q_f64(t, "drill_dia_mm").unwrap_or(0.0);
                    let jc = job_cost(
                        Some(t),
                        row,
                        Some(machine),
                        &mat_val,
                        "drill",
                        hi + 2.0 - lo,
                        d,
                    );
                    (
                        pt,
                        tier_rank(Some(t)),
                        PyFloat(-d),
                        q_f64(t, "point_angle_deg") != Some(140.0),
                        PyFloat(q_f64(t, "max_depth_mm").unwrap_or(0.0)),
                        (PyFloat(jc.0), PyFloat(jc.1)),
                    )
                },
                false,
            );
            sorted_fit[0].clone()
        };
        selected.insert("drill".to_string(), drill.clone());
        let d_sel = q_f64(&drill, "drill_dia_mm").unwrap_or(0.0);
        let a_sel = q_f64(&drill, "point_angle_deg").unwrap_or(118.0);
        pilot = d_sel / 2.0;
        angle = Some(a_sel);
        let point = pilot / (a_sel / 2.0).to_radians().tan();
        full_end = Some(drilling_end(point));
        if drill.get("assembly_id").and_then(Value::as_str) != Some("drill_udrill_20") {
            let spots = _spot_tools(config, machine, material, pilot)?;
            if spots.is_empty() {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(
                        "Needs a turret-mounted 90 degree spot drill with sufficient cone reach, a 10 mm shank, and a 12 to 10 mm sleeve."
                            .to_string(),
                    ),
                );
                b.insert("feature_ids".to_string(), Value::Array(ids));
                return Ok((IndexMap::new(), vec![b], None));
            }
            selected.insert("center_drill".to_string(), spots[0].clone());
        }
    }

    if let Some(ref ft) = flat_tool {
        if q_f64(ft, "drill_dia_mm").is_some_and(|d| flat_bottom_covers_walls(features, d)) {
            let mut h = JsonMap::new();
            h.insert("pilot_radius_mm".to_string(), Value::from(pilot));
            h.insert("entry_z_mm".to_string(), Value::from(hi + 2.0));
            h.insert(
                "full_end_z_mm".to_string(),
                full_end.map(Value::from).unwrap_or(Value::Null),
            );
            h.insert(
                "point_angle_deg".to_string(),
                angle.map(Value::from).unwrap_or(Value::Null),
            );
            h.insert("through".to_string(), Value::Bool(through));
            h.insert("depth_mm".to_string(), Value::from(hi - lo));
            h.insert(
                "bore_feature_id".to_string(),
                Value::String(feature_id_str(cylinders[0])),
            );
            return Ok((selected, Vec::new(), Some(h)));
        }
    }

    let mut fit_bars = bars_for(pilot, central_boss.as_ref().map(|b| b.z_boss));
    let mut flat_steps: Vec<(
        JsonMap<String, Value>,
        f64,
        f64,
        JsonMap<String, Value>,
        Option<(JsonMap<String, Value>, f64)>,
    )> = Vec::new();
    let mut entry_pilot: Option<(JsonMap<String, Value>, f64, f64, f64)> = None;
    let mut entry_floor: Option<f64> = None;
    let mut sized: Option<JsonMap<String, Value>> = None;
    let mut need_bar = true;

    if fit_bars.is_empty() && flat_tool.is_none() && through {
        sized = _through_size_drill(
            features,
            &bores,
            config,
            machine,
            material,
            lo,
            hi,
            tolerance_grade,
            size_limits,
            general_tolerance,
            false,
        )?;
    }
    if fit_bars.is_empty() && (flat_tool.is_some() || sized.is_some()) {
        let bottom = if let Some(ref ft) = flat_tool {
            q_f64(ft, "drill_dia_mm").unwrap_or(0.0) / 2.0
        } else {
            sized
                .as_ref()
                .and_then(|s| opt_f64(s.get("section_radius_mm")))
                .unwrap_or(0.0)
        };
        let (fs, _step_issues) = step_flat_tools(features, config, machine, material, bottom)?;
        flat_steps = fs;
        let floor = if !flat_steps.is_empty() {
            _bar_floor(features, &flat_steps, bottom, &[])
        } else {
            None
        };
        need_bar = flat_steps.is_empty() || floor.is_some();
        let has_fit = if !flat_steps.is_empty() {
            if need_bar {
                fit_bars = bars_for(flat_steps.last().unwrap().2, floor);
                !fit_bars.is_empty()
            } else {
                true
            }
        } else {
            false
        };
        if !has_fit {
            flat_steps.clear();
            let mut entry_ok = false;
            if flat_tool.is_none() && through {
                if let Some(ref sz) = sized {
                    let sr = opt_f64(sz.get("section_radius_mm")).unwrap_or(0.0);
                    if let Some(ef) = _bar_floor(features, &[], sr, &[]) {
                        if ef > lo + 1e-7 && ef < hi - 1e-7 {
                            if let Some((ep_tool, ep_end, ep_r, ep_ang, ep_bars)) =
                                select_entry_pilot_tool(
                                    &bores,
                                    config,
                                    machine,
                                    material,
                                    sr,
                                    ef,
                                    hi,
                                    stock_front_z,
                                    |r| bars_for(r, Some(ef)),
                                )?
                            {
                                fit_bars = ep_bars;
                                entry_pilot = Some((ep_tool, ep_end, ep_r, ep_ang));
                                entry_floor = Some(ef);
                                need_bar = true;
                                entry_ok = true;
                            }
                        }
                    }
                }
            }
            if !entry_ok {
                sized = None;
            }
        }
        for (i, step) in flat_steps.iter().enumerate() {
            selected.insert(format!("flat_step_{i}"), step.0.clone());
            if let Some((ref pre_tool, _)) = step.4 {
                selected.insert(format!("flat_predrill_{i}"), pre_tool.clone());
            }
        }
        if let Some((ref ep_tool, _, _, _)) = entry_pilot {
            selected.insert("entry_pilot".to_string(), ep_tool.clone());
        }
        if let Some(ref sz) = sized {
            if !flat_steps.is_empty() || entry_pilot.is_some() {
                if let Some(st) = sz.get("tool").and_then(Value::as_object) {
                    selected.insert("drill".to_string(), st.clone());
                }
                pilot = opt_f64(sz.get("radius_mm")).unwrap_or(pilot);
                angle = opt_f64(sz.get("angle"));
                full_end = Some(lo - BREAK_THROUGH_MM);
                let spots = _spot_tools(config, machine, material, pilot)?;
                if spots.is_empty() {
                    let mut b = JsonMap::new();
                    b.insert(
                        "code".to_string(),
                        Value::String("tool_missing_for_feature".to_string()),
                    );
                    b.insert(
                        "message".to_string(),
                        Value::String(
                            "The drilled bore needs a turret-mounted spot drill.".to_string(),
                        ),
                    );
                    b.insert("feature_ids".to_string(), Value::Array(ids));
                    return Ok((IndexMap::new(), vec![b], None));
                }
                selected.insert("center_drill".to_string(), spots[0].clone());
            }
        }
        if !need_bar && has_fit {
            let mut h = JsonMap::new();
            h.insert("pilot_radius_mm".to_string(), Value::from(pilot));
            h.insert("entry_z_mm".to_string(), Value::from(hi + 2.0));
            h.insert(
                "full_end_z_mm".to_string(),
                full_end.map(Value::from).unwrap_or(Value::Null),
            );
            h.insert(
                "point_angle_deg".to_string(),
                angle.map(Value::from).unwrap_or(Value::Null),
            );
            h.insert("through".to_string(), Value::Bool(through));
            h.insert("depth_mm".to_string(), Value::from(hi - lo));
            h.insert(
                "bore_feature_id".to_string(),
                Value::String(feature_id_str(cylinders[0])),
            );
            h.insert("notes".to_string(), Value::Array(Vec::new()));
            let out_h = _with_flat_steps(h, features, &flat_steps, sized.as_ref());
            return Ok((selected, Vec::new(), Some(out_h)));
        }
    }

    if fit_bars.is_empty() && flat_tool.is_none() {
        if let Some(socket) = _taper_socket_plan(
            features,
            &bores,
            config,
            machine,
            material,
            pilot,
            hi,
            &ids,
            if through { Some(lo) } else { None },
            tolerance_grade,
            size_limits,
            general_tolerance,
        )? {
            return Ok(socket);
        }
    }

    if fit_bars.is_empty() {
        if let Some(fb) = size_fallback(pilot)? {
            return Ok(fb);
        }
        let drilled = if work_lo == lo {
            _size_drill_entry_blocker(
                features,
                &bores,
                config,
                machine,
                material,
                &ids,
                &bars,
                hi,
                lo,
                through,
                diameter,
                stock_front_z,
            )?
        } else {
            None
        };
        if let Some(d_blk) = drilled {
            return Ok((IndexMap::new(), vec![d_blk], None));
        }
        let mut values = JsonMap::new();
        values.insert("bore_diameter_mm".to_string(), Value::from(work_diameter));
        values.insert("pilot_diameter_mm".to_string(), Value::from(2.0 * pilot));
        values.insert("required_reach_mm".to_string(), Value::from(hi - work_lo));
        let sizes: Vec<f64> = bars
            .iter()
            .filter_map(|t| q_f64(t, "min_bore_mm"))
            .collect();
        if let Some(min_s) = sizes.iter().copied().reduce(f64::min) {
            values.insert("smallest_bar_bore_mm".to_string(), Value::from(min_s));
        }
        if let Some(step) = _unreachable_step(features, &bores, &bars, &rows, hi) {
            for (k, v) in &step {
                values.insert(k.clone(), v.clone());
            }
            values.shift_remove("pilot_diameter_mm");
            let mut reach_parts: Vec<String> = Vec::new();
            if let Some(lbr) = opt_f64(step.get("longest_bar_reach_mm")) {
                reach_parts.push(format!(
                    "the longest boring bar for that bore reaches {} mm",
                    fmt_g(lbr)
                ));
            } else {
                reach_parts.push("no boring bar enters that bore".to_string());
            }
            if let Some(fdr) = opt_f64(step.get("flat_drill_reach_mm")) {
                let sd = opt_f64(step.get("step_diameter_mm")).unwrap_or(0.0);
                reach_parts.push(format!(
                    "the {} mm flat-bottom drill reaches {} mm",
                    fmt_g(sd),
                    fmt_g(fdr)
                ));
            }
            let joined = reach_parts.join("; ");
            let mut chars = joined.chars();
            let cap = match chars.next() {
                None => String::new(),
                Some(c) => c.to_uppercase().collect::<String>() + chars.as_str(),
            };
            let msg = format!(
                "The bore step at {} mm depth ({} to {} mm) needs a tool that enters the {} mm bore and reaches {} mm. {cap}.",
                fmt_g(opt_f64(step.get("step_depth_mm")).unwrap_or(0.0)),
                fmt_g(opt_f64(step.get("step_inner_diameter_mm")).unwrap_or(0.0)),
                fmt_g(opt_f64(step.get("step_diameter_mm")).unwrap_or(0.0)),
                fmt_g(opt_f64(step.get("entry_bore_diameter_mm")).unwrap_or(0.0)),
                fmt_g(opt_f64(step.get("required_reach_mm")).unwrap_or(0.0)),
            );
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("no_compatible_bore_tool".to_string()),
            );
            b.insert("tool_role".to_string(), Value::String("boring".to_string()));
            b.insert("feature_ids".to_string(), Value::Array(ids));
            b.insert("values".to_string(), Value::Object(values));
            b.insert("message".to_string(), Value::String(msg));
            return Ok((IndexMap::new(), vec![b], None));
        }
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("no_compatible_bore_tool".to_string()),
        );
        let msg = if bars.is_empty() {
            format!(
                "The {} mm bore needs a boring bar that enters the {} mm pilot hole and reaches {} mm. No compatible boring bar is available in the tool crib for this material.",
                fmt_g(work_diameter),
                fmt_g(2.0 * pilot),
                fmt_g(hi - work_lo),
            )
        } else {
            format!(
                "The {} mm bore needs a boring bar that enters the {} mm pilot hole and reaches {} mm. A steel bar must have an overhang of 4D or less.",
                fmt_g(work_diameter),
                fmt_g(2.0 * pilot),
                fmt_g(hi - work_lo),
            )
        };
        b.insert("message".to_string(), Value::String(msg));
        b.insert("feature_ids".to_string(), Value::Array(ids));
        b.insert("tool_role".to_string(), Value::String("boring".to_string()));
        b.insert("values".to_string(), Value::Object(values));
        return Ok((IndexMap::new(), vec![b], None));
    }

    let stocked: Vec<JsonMap<String, Value>> = fit_bars
        .iter()
        .filter(|t| !val_is_truthy(t.get("procurement")))
        .cloned()
        .collect();
    let all_fit_bars = fit_bars.clone();
    let pool = if !stocked.is_empty() {
        stocked.clone()
    } else {
        fit_bars
    };
    let bar_lo = entry_floor.unwrap_or(work_lo);
    let stiffness = |t: &JsonMap<String, Value>| -> i64 {
        let shank = q_f64(t, "shank_diameter_mm").unwrap_or(1.0);
        let ratio = (hi - bar_lo) / shank;
        if !val_is_truthy(t.get("procurement")) {
            0
        } else if ratio <= 4.0 {
            0
        } else if ratio <= 6.0 {
            1
        } else {
            2
        }
    };
    let bar_sort_key = |t: &JsonMap<String, Value>| {
        let aid = t
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let shank_mat = rows
            .get(&aid)
            .and_then(|r| r.get("shank_material"))
            .and_then(Value::as_str);
        (
            tier_rank(Some(t)),
            aid.starts_with("bore_cat_"),
            stiffness(t),
            PyFloat(purchase_cost(Some(t))),
            shank_mat != Some("carbide"),
            PyFloat(-q_f64(t, "shank_diameter_mm").unwrap_or(0.0)),
            PyFloat(q_f64(t, "nose_radius_mm").unwrap_or(0.0)),
            aid,
        )
    };
    let sorted_bars = py_sorted_by_key(pool, &bar_sort_key, false);
    let mut chosen_bar = sorted_bars[0].clone();
    let make_bar_note = |bar: &JsonMap<String, Value>| -> String {
        if !val_is_truthy(bar.get("procurement")) {
            return "The stocked boring bar fits the pilot bore and reaches the complete bore."
                .to_string();
        }
        let aid = bar
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let row = rows.get(aid).cloned().unwrap_or_default();
        let shank_mat = row
            .get("shank_material")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or("steel");
        let kind_label = if shank_mat.contains("damped") || shank_mat.contains("antivibration") {
            "damped"
        } else {
            shank_mat
        };
        format!(
            "The procurable {kind_label} boring bar fits the pilot bore and reaches the complete bore within the {}D limit.",
            fmt_g(overhang_ratio(&row))
        )
    };
    let mut bar_note = make_bar_note(&chosen_bar);
    selected.insert("bore".to_string(), chosen_bar.clone());

    let mut dummy_hole = JsonMap::new();
    dummy_hole.insert("notes".to_string(), Value::Array(Vec::new()));
    let dummy_hole = _with_flat_steps(dummy_hole, features, &flat_steps, sized.as_ref());
    let dummy_hole = _with_entry_pilot(
        dummy_hole,
        features,
        entry_pilot.as_ref(),
        entry_floor,
        hi,
        sized.as_ref(),
    );
    let fcov = flat_covered_ids(features, &selected, &dummy_hole);
    let mut step_ids = internal_walls(features);
    for id in groove_owned_hook(features) {
        step_ids.remove(&id);
    }
    for f in flat_bottom_features(features) {
        step_ids.remove(&feature_id_str(&f));
    }
    if let Some(ref boss) = central_boss {
        for id in boss.all_feature_ids() {
            step_ids.remove(&id);
        }
    }
    for step in &flat_steps {
        step_ids.remove(&feature_id_str(&step.3));
    }
    for id in fcov {
        step_ids.remove(&id);
    }
    let mut walls: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| step_ids.contains(&feature_id_str(f)))
        .collect();
    let mut bar_faced: Vec<JsonMap<String, Value>> = Vec::new();
    if !walls.is_empty() {
        for &f in &walls {
            let pts = points_zr(f);
            if pts.is_empty() {
                continue;
            }
            let z = pts[0].0;
            let inner = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let outer = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let degenerate_step = (outer - inner).abs() <= 1e-4;
            if f.get("side").and_then(Value::as_str) == Some("radial_wall")
                && pts.iter().all(|p| (p.0 - z).abs() < 1e-5)
                && (degenerate_step || _access_radius(&bores, z).unwrap_or(0.0) >= outer - 1e-4)
            {
                let mut w = JsonMap::new();
                w.insert(
                    "wall_feature_id".to_string(),
                    Value::String(feature_id_str(f)),
                );
                w.insert("z_mm".to_string(), Value::from(z));
                w.insert("radius_mm".to_string(), Value::from(outer));
                bar_faced.push(w);
            }
        }
        let bf_ids: BTreeSet<String> = bar_faced
            .iter()
            .filter_map(|w| {
                w.get("wall_feature_id")
                    .and_then(Value::as_str)
                    .map(String::from)
            })
            .collect();
        walls.retain(|f| !bf_ids.contains(&feature_id_str(f)));
    }
    if centre_flat_used {
        for f in flat_bottom_features(features) {
            let pts = points_zr(&f);
            if !pts.is_empty() {
                let mut w = JsonMap::new();
                w.insert(
                    "wall_feature_id".to_string(),
                    Value::String(feature_id_str(&f)),
                );
                w.insert("z_mm".to_string(), Value::from(pts[0].0));
                w.insert(
                    "radius_mm".to_string(),
                    Value::from(pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max)),
                );
                bar_faced.push(w);
            }
        }
    }

    // If the default (typically R0.4) boring bar cannot fit a shallow bore step corner
    // (e.g. a 0.2225 mm radial step where an R0.4 nose exceeds the step height) OR an ID concave
    // bore fillet (e.g. R0.2 bore fillet on PT-012506), upgrade to the highest-priority compatible
    // smaller-nose boring bar (e.g. R0.2 CCMT060202 / CCGT060202) from the active tool pool that
    // geometrically reaches every step corner and fillet cleanly.
    let min_id_concave_arc_r = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("profile_kind").and_then(Value::as_str) == Some("arc")
                && opt_f64(f.get("sweep_rad")).is_some_and(|s| s < 0.0)
        })
        .filter_map(|f| opt_f64(f.get("radius_mm")).filter(|&r| r > 0.0))
        .reduce(f64::min);
    let step_corner_list = {
        let mut corner_hole = dummy_hole.clone();
        if !bar_faced.is_empty() {
            corner_hole.insert(
                "bar_faced_walls".to_string(),
                Value::Array(bar_faced.iter().cloned().map(Value::Object).collect()),
            );
        }
        step_corners(features, &corner_hole)
    };
    if !step_corner_list.is_empty() || min_id_concave_arc_r.is_some() {
        let bar_nose = |bar: &JsonMap<String, Value>| -> f64 {
            if let Some(aid) = bar.get("assembly_id").and_then(Value::as_str) {
                if let Some(row) = rows.get(aid) {
                    if let Some(nr) = opt_f64(nominal_tool_geometry(row).get("nose_radius_mm")) {
                        return nr;
                    }
                }
            }
            q_f64(bar, "nose_radius_mm").unwrap_or(0.0)
        };
        let bar_fits_corners = |bar: &JsonMap<String, Value>| -> bool {
            if step_corner_list.is_empty() {
                return true;
            }
            let Some(aid) = bar.get("assembly_id").and_then(Value::as_str) else {
                return false;
            };
            let Some(row) = rows.get(aid) else {
                return false;
            };
            let nominal = nominal_tool_geometry(row);
            let poly = parse_poly_pairs(nominal.get("cutting_polygon_zr_mm")).unwrap_or_default();
            let nose_r = opt_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
            let excess = opt_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
            corner_specs_for_tool(&step_corner_list, &poly, nose_r, f64::INFINITY, aid, excess)
                .is_ok()
        };
        let bar_fits_arc = |bar: &JsonMap<String, Value>| -> bool {
            match min_id_concave_arc_r {
                Some(min_r) => {
                    let nr = bar_nose(bar);
                    nr > 0.0 && nr <= min_r + 1e-9
                }
                None => true,
            }
        };
        let needs_corner_upgrade = !bar_fits_corners(&chosen_bar);
        let needs_arc_upgrade = !bar_fits_arc(&chosen_bar);
        if needs_corner_upgrade || needs_arc_upgrade {
            let all_sorted = py_sorted_by_key(all_fit_bars, &bar_sort_key, false);
            let best_both = all_sorted
                .iter()
                .find(|b| bar_fits_corners(b) && bar_fits_arc(b))
                .cloned();
            let fallback_corners = if best_both.is_none() && needs_corner_upgrade {
                all_sorted.iter().find(|b| bar_fits_corners(b)).cloned()
            } else {
                None
            };
            if let Some(alt) = best_both.or(fallback_corners) {
                chosen_bar = alt;
                bar_note = make_bar_note(&chosen_bar);
                selected.insert("bore".to_string(), chosen_bar.clone());
            }
        }
    }

    if !walls.is_empty() {
        let mut entries: IndexMap<String, Option<f64>> = IndexMap::new();
        for &f in &walls {
            let z = points_zr(f)[0].0;
            entries.insert(feature_id_str(f), _access_radius(&bores, z));
        }
        if entries.values().any(Option::is_none) {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("hole_profile_incomplete".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(
                    "The bore step has no section boundary to the facing end. The engine cannot establish internal groove bar access."
                        .to_string(),
                ),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(entries.keys().cloned().map(Value::String).collect()),
            );
            return Ok((IndexMap::new(), vec![b], None));
        }
        let wall_fits = |t: &JsonMap<String, Value>, f: &JsonMap<String, Value>| -> bool {
            let (Some(shank), Some(reach), Some(max_gd), Some(min_b), Some(_gw)) = (
                q_f64(t, "shank_diameter_mm"),
                q_f64(t, "reach_mm"),
                q_f64(t, "max_groove_depth_mm"),
                q_f64(t, "min_bore_mm"),
                q_f64(t, "groove_width_mm"),
            ) else {
                return false;
            };
            let holder_code = format!("S{:02}K-SCLCR-06", shank as i64);
            let offset = t
                .get("procurement")
                .and_then(Value::as_object)
                .and_then(|p| opt_f64(p.get("f_mm")))
                .filter(|&v| v != 0.0)
                .unwrap_or_else(|| {
                    opt_f64(decode_holder(Some(&holder_code)).get("f_mm")).unwrap_or(0.0)
                });
            let pts = points_zr(f);
            let z0 = pts[0].0;
            let min_r = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let ent = entries[&feature_id_str(f)].unwrap();
            reach >= hi - z0
                && min_b <= 2.0 * ent
                && max_gd >= max_r - min_r
                && min_r - offset - shank / 2.0 >= -ent + 0.1
                && max_r - offset + shank / 2.0 <= ent - 0.1
        };
        let grooves = candidates_hook(config, machine, "groove_internal", material)?;
        let steps: Vec<JsonMap<String, Value>> = grooves
            .iter()
            .filter(|t| walls.iter().all(|f| wall_fits(t, f)))
            .cloned()
            .collect();
        if steps.is_empty() {
            let failed_walls: Vec<&JsonMap<String, Value>> = {
                let sub: Vec<&JsonMap<String, Value>> = walls
                    .iter()
                    .copied()
                    .filter(|f| !grooves.iter().any(|t| wall_fits(t, f)))
                    .collect();
                if sub.is_empty() {
                    walls.clone()
                } else {
                    sub
                }
            };
            let mut min_wall = failed_walls[0];
            let mut min_ent = entries[&feature_id_str(min_wall)].unwrap();
            for &w in &failed_walls[1..] {
                let ent = entries[&feature_id_str(w)].unwrap();
                if ent < min_ent {
                    min_wall = w;
                    min_ent = ent;
                }
            }
            let pts = points_zr(min_wall);
            let min_r = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let max_r = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let mut vals = JsonMap::new();
            vals.insert(
                "entry_bore_diameter_mm".to_string(),
                Value::from(2.0 * min_ent),
            );
            vals.insert("step_diameter_mm".to_string(), Value::from(2.0 * max_r));
            vals.insert(
                "step_inner_diameter_mm".to_string(),
                Value::from(2.0 * min_r),
            );
            vals.insert("step_z_mm".to_string(), Value::from(pts[0].0));
            let g_sizes: Vec<f64> = grooves
                .iter()
                .filter_map(|t| q_f64(t, "min_bore_mm"))
                .collect();
            if let Some(ms) = g_sizes.iter().copied().reduce(f64::min) {
                vals.insert("smallest_groove_bar_bore_mm".to_string(), Value::from(ms));
            }
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "Needs an internal groove bar to face the {} mm bore step behind the {} mm entry bore.",
                    fmt_g(2.0 * max_r),
                    fmt_g(2.0 * min_ent),
                )),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(
                    failed_walls
                        .iter()
                        .map(|f| Value::String(feature_id_str(f)))
                        .collect(),
                ),
            );
            b.insert(
                "detail".to_string(),
                Value::String("bore_step_tool_unavailable".to_string()),
            );
            b.insert(
                "tool_role".to_string(),
                Value::String("groove_internal".to_string()),
            );
            b.insert("values".to_string(), Value::Object(vals));
            return Ok((IndexMap::new(), vec![b], None));
        }
        let sorted_steps = py_sorted_by_key(
            steps,
            |t| {
                (
                    tier_rank(Some(t)),
                    PyFloat(purchase_cost(Some(t))),
                    val_is_truthy(t.get("procurement")),
                    PyFloat(q_f64(t, "shank_diameter_mm").unwrap_or(0.0)),
                    PyFloat(q_f64(t, "groove_width_mm").unwrap_or(0.0)),
                )
            },
            false,
        );
        selected.insert("bore_step".to_string(), sorted_steps[0].clone());
    }

    let mut point_finish_end: Option<f64> = None;
    let mut point_size_changes: Vec<JsonMap<String, Value>> = Vec::new();
    if !through && !flat_bottom {
        let cones: Vec<&JsonMap<String, Value>> = bores
            .iter()
            .filter(|f| opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0) < 1e-7)
            .collect();
        if cones.len() != 1 {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(
                    "The blind bore needs one accessible drill-point cone. Multiple axis cones need separate qualified bottom-finishing tools."
                        .to_string(),
                ),
            );
            b.insert("feature_ids".to_string(), Value::Array(ids));
            return Ok((IndexMap::new(), vec![b], None));
        }
        let cone = cones[0];
        let cone_z0 = req_f64(cone, "z0_mm")?;
        let cone_z1 = req_f64(cone, "z1_mm")?;
        let cone_dmax = req_f64(cone, "diameter_max_mm")?;
        let dz = (cone_z1 - cone_z0).abs();
        let source_angle = (2.0 * (cone_dmax / 2.0 / dz).atan()).to_degrees();
        let access = _access_radius(&bores, cone_z1);
        let narrow = access.is_none_or(|acc| 2.0 * acc < cone_dmax - 1e-7);
        let narrow_blocker = if narrow {
            let size_s = match access {
                None => "unknown".to_string(),
                Some(acc) => format!("{} mm", fmt_g(2.0 * acc)),
            };
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(format!(
                    "The blind bottom needs a {} mm drill, but the access bore is {size_s}. It needs a qualified bottom-finishing tool that fits this access bore.",
                    fmt_g(cone_dmax),
                )),
            );
            b.insert("feature_ids".to_string(), Value::Array(ids.clone()));
            if access.is_none() {
                return Ok((IndexMap::new(), vec![b], None));
            }
            Some(b)
        } else {
            None
        };

        let pointed: Vec<JsonMap<String, Value>> =
            candidates_hook(config, machine, "drill", material)?
                .into_iter()
                .filter(|t| {
                    let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
                    let Some(row) = rows.get(aid) else {
                        return false;
                    };
                    val_is_truthy(t.get("procurement"))
                        && q_f64(t, "drill_dia_mm").is_some_and(|d| d >= cone_dmax - 1e-6)
                        && q_f64(t, "point_angle_deg")
                            .is_some_and(|a| (a - source_angle).abs() < 1e-5)
                        && q_f64(t, "max_depth_mm").is_some()
                        && _mounting_limit(t, row, machine).is_none()
                        && _drill_reaches(
                            t,
                            row,
                            hi - lo + 2.0,
                            &["reach_mm", "max_depth_mm", "flute_length_mm"],
                        )
                })
                .collect();

        let point_end = |t: &JsonMap<String, Value>| -> f64 {
            let d = q_f64(t, "drill_dia_mm").unwrap_or(0.0);
            cone_z1 + (d - cone_dmax) / 2.0 / (source_angle / 2.0).to_radians().tan()
        };
        let mat_val = material.clone();
        let final_rank = |t: &JsonMap<String, Value>| {
            let aid = t
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let d = q_f64(t, "drill_dia_mm").unwrap_or(0.0);
            let jc = job_cost(
                Some(t),
                rows.get(&aid),
                Some(machine),
                &mat_val,
                "drill",
                hi + 2.0 - lo,
                d,
            );
            (
                tier_rank(Some(t)),
                PyFloat((d - cone_dmax).abs()),
                (PyFloat(jc.0), PyFloat(jc.1)),
                aid,
            )
        };
        let mut final_list: Vec<JsonMap<String, Value>> = if narrow {
            Vec::new()
        } else {
            py_sorted_by_key(
                pointed
                    .iter()
                    .filter(|t| {
                        let d = q_f64(t, "drill_dia_mm").unwrap_or(0.0);
                        pilot_fits_envelope(&bores, d / 2.0, point_end(t), source_angle)
                    })
                    .cloned(),
                final_rank,
                false,
            )
        };
        if final_list.is_empty() {
            let sized_pt = _point_size_change(
                features,
                &bores,
                &pointed,
                &point_end,
                source_angle,
                cone,
                &final_rank,
                tolerance_grade,
                size_limits,
                general_tolerance,
            );
            if sized_pt.is_none() {
                if let Some(nb) = narrow_blocker {
                    return Ok((IndexMap::new(), vec![nb], None));
                }
                let acc_v = access.unwrap_or(0.0);
                let mut vals = JsonMap::new();
                vals.insert("cone_diameter_mm".to_string(), Value::from(cone_dmax));
                vals.insert(
                    "point_angle_deg".to_string(),
                    Value::from(py_round(source_angle, 6)),
                );
                vals.insert("access_diameter_mm".to_string(), Value::from(2.0 * acc_v));
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "detail".to_string(),
                    Value::String("point_drill_unavailable".to_string()),
                );
                b.insert("tool_role".to_string(), Value::String("drill".to_string()));
                b.insert("values".to_string(), Value::Object(vals));
                b.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "The blind bottom needs a {} to {} mm drill with a {} degree point. No standard drill has this size, and no drill size change is inside the bore tolerance.",
                        fmt_g(cone_dmax),
                        fmt_g(2.0 * acc_v),
                        fmt_g(source_angle),
                    )),
                );
                b.insert("feature_ids".to_string(), Value::Array(ids));
                return Ok((IndexMap::new(), vec![b], None));
            }
            let (pt_tool, pt_changes) = sized_pt.unwrap();
            final_list = vec![pt_tool];
            point_size_changes = pt_changes;
        }
        point_finish_end = Some(point_end(&final_list[0]));
        selected.insert("point_finish".to_string(), final_list[0].clone());
    }

    let mut notes: Vec<Value> = vec![Value::String(bar_note)];
    let mut hole = JsonMap::new();
    hole.insert("pilot_radius_mm".to_string(), Value::from(pilot));
    hole.insert("entry_z_mm".to_string(), Value::from(hi + 2.0));
    hole.insert(
        "full_end_z_mm".to_string(),
        full_end.map(Value::from).unwrap_or(Value::Null),
    );
    hole.insert(
        "point_angle_deg".to_string(),
        angle.map(Value::from).unwrap_or(Value::Null),
    );
    hole.insert("through".to_string(), Value::Bool(through));
    hole.insert("depth_mm".to_string(), Value::from(hi - lo));
    hole.insert(
        "bore_feature_id".to_string(),
        Value::String(feature_id_str(cylinders[0])),
    );
    if let Some(pfe) = point_finish_end {
        hole.insert("point_finish_end_z_mm".to_string(), Value::from(pfe));
    }
    if !point_size_changes.is_empty() {
        hole.insert(
            "size_changes".to_string(),
            Value::Array(point_size_changes.into_iter().map(Value::Object).collect()),
        );
        notes.push(Value::String(
            "No standard drill fits between the blind-bottom cone and the bore above it: the standard drill of the cone point makes the bore at its own size, inside the bore tolerance."
                .to_string(),
        ));
    }
    if !bar_faced.is_empty() {
        hole.insert(
            "bar_faced_walls".to_string(),
            Value::Array(bar_faced.into_iter().map(Value::Object).collect()),
        );
    }
    if centre_flat_used {
        hole.insert("centre_flat".to_string(), Value::Bool(true));
        if let Some(ref boss) = central_boss {
            hole.insert(
                "central_boss".to_string(),
                Value::Object(_central_boss_meta(boss)),
            );
            notes.push(Value::String(format!(
                "Flat-bottom drill ({} mm) stops at the central stop boss top (Z{} mm); boring bar finishes the upper bore above the boss and face-grooving cuts the annular floor down to Z{} mm.",
                fmt_g(2.0 * pilot),
                fmt_g(boss.z_boss),
                fmt_g(boss.z_floor),
            )));
        } else {
            let floor_dia = 2.0 * _access_radius(&bores, lo).unwrap_or(0.0);
            notes.push(Value::String(format!(
                "No flat-bottom tool has the {} mm floor diameter: the {} mm flat drill makes the centre of the floor, the boring bar faces the rest.",
                fmt_g(floor_dia),
                fmt_g(2.0 * pilot),
            )));
        }
    }
    hole.insert("notes".to_string(), Value::Array(notes));
    let hole = _with_flat_steps(hole, features, &flat_steps, sized.as_ref());
    let hole = _with_entry_pilot(
        hole,
        features,
        entry_pilot.as_ref(),
        entry_floor,
        hi,
        sized.as_ref(),
    );
    Ok((selected, Vec::new(), Some(hole)))
}

// py: lathe_cam/axial_holes.py::taper_reamer_polygon @ 3246fba6e7b3
pub fn taper_reamer_polygon(row: &JsonMap<String, Value>) -> ScResult<Vec<(f64, f64)>> {
    let small = req_f64(row, "small_diameter_mm")?;
    let large = req_f64(row, "large_diameter_mm")?;
    let flute = req_f64(row, "flute_length_mm")?;
    Ok(vec![
        (0.0, 0.0),
        (0.0, small / 2.0),
        (flute, large / 2.0),
        (flute, 0.0),
    ])
}

// py: lathe_cam/axial_holes.py::reamer_tip_z @ 66cf572cb708
pub fn reamer_tip_z(
    row: &JsonMap<String, Value>,
    face_z: f64,
    face_diameter: f64,
) -> ScResult<f64> {
    let small = req_f64(row, "small_diameter_mm")?;
    let large = req_f64(row, "large_diameter_mm")?;
    let flute = req_f64(row, "flute_length_mm")?;
    let k = (large - small) / flute;
    Ok(face_z - (face_diameter - small) / k)
}

// py: lathe_cam/axial_holes.py::_taper_socket_plan @ 23649a392e03
#[allow(clippy::too_many_arguments)]
pub fn _taper_socket_plan(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    mut pilot: f64,
    hi: f64,
    _ids: &[Value],
    lo: Option<f64>,
    tolerance_grade: &str,
    size_limits: Option<&JsonMap<String, Value>>,
    general_tolerance: Option<&str>,
) -> ScResult<Option<HoleSelectionResult>> {
    let work: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            matches!(
                f.get("side").and_then(Value::as_str),
                Some("id" | "radial_wall")
            ) && !matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "groove")
            ) && !feature_id_str(f).starts_with(EXTRA_PREFIX)
        })
        .cloned()
        .collect();
    let mut tapers: Vec<(JsonMap<String, Value>, JsonMap<String, Value>)> = work
        .iter()
        .filter_map(|f| {
            let spec = taper_socket(f)?;
            if spec.get("kind").and_then(Value::as_str) == Some("morse_taper") {
                Some((f.clone(), spec))
            } else {
                None
            }
        })
        .collect();
    let taper_feats: Vec<JsonMap<String, Value>> = tapers.iter().map(|(f, _)| f.clone()).collect();
    if let Some(joined) = _joined_cones(&taper_feats) {
        if let Some(spec) = taper_socket(&joined) {
            tapers = vec![(joined, spec)];
        } else {
            return Ok(None);
        }
    }
    if tapers.len() != 1 || (pilot <= 0.0 && lo.is_none()) {
        return Ok(None);
    }
    let (taper, spec) = tapers.into_iter().next().unwrap();
    let members: BTreeSet<String> = taper
        .get("joined_feature_ids")
        .and_then(Value::as_array)
        .map(|arr| {
            arr.iter()
                .filter_map(Value::as_str)
                .map(String::from)
                .collect()
        })
        .unwrap_or_else(|| {
            let mut s = BTreeSet::new();
            s.insert(feature_id_str(&taper));
            s
        });
    let t_pts = points_zr(&taper);
    if t_pts.len() < 2 {
        return Ok(None);
    }
    let ((z_large, r_large), (z_small, r_small)) = if t_pts[0].1 > t_pts[1].1 {
        (t_pts[0], t_pts[1])
    } else {
        (t_pts[1], t_pts[0])
    };
    let rows_list = tool_rows(machine)?;
    let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for r in rows_list {
        if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
            rows.insert(aid.to_string(), r);
        }
    }
    let mut sized: Option<JsonMap<String, Value>> = None;
    let mut hole_radius = pilot;
    if let Some(lo_z) = lo {
        let under: Vec<&JsonMap<String, Value>> = work
            .iter()
            .filter(|f| {
                if f.get("side").and_then(Value::as_str) != Some("id")
                    || f.get("kind").and_then(Value::as_str) != Some("cylinder")
                {
                    return false;
                }
                let pts = points_zr(f);
                if pts.is_empty() {
                    return false;
                }
                let min_z = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
                let max_z = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
                (min_z - lo_z).abs() < 1e-6
                    && (max_z - z_small).abs() < 1e-6
                    && pts
                        .iter()
                        .all(|p| (p.1 - pts[0].1).abs() < 1e-7 && p.1 <= r_small + 1e-7)
            })
            .collect();
        if under.len() == 1 {
            let u_r = points_zr(under[0])[0].1;
            if !(pilot > 0.0 && (u_r - pilot).abs() < 1e-6) {
                sized = _through_size_drill(
                    features,
                    bores,
                    config,
                    machine,
                    material,
                    lo_z,
                    hi,
                    tolerance_grade,
                    size_limits,
                    general_tolerance,
                    true,
                )?;
                let Some(ref sz) = sized else {
                    return Ok(None);
                };
                hole_radius = u_r;
                pilot = opt_f64(sz.get("radius_mm")).unwrap_or(pilot);
            }
        }
    }
    if pilot <= 0.0 {
        return Ok(None);
    }

    let made = |f: &JsonMap<String, Value>| -> bool {
        let pts = points_zr(f);
        if pts.is_empty() {
            return false;
        }
        let side = f.get("side").and_then(Value::as_str);
        (side == Some("radial_wall")
            && pts.iter().all(|p| (p.0 - z_small).abs() < 1e-6)
            && pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) >= hole_radius - 1e-6)
            || (side == Some("id") && pts.iter().all(|p| (p.1 - hole_radius).abs() < 1e-6))
    };
    if (z_large - hi).abs() > 1e-6
        || work
            .iter()
            .any(|f| !members.contains(&feature_id_str(f)) && !made(f))
    {
        return Ok(None);
    }

    let mut reamers: Vec<JsonMap<String, Value>> = Vec::new();
    for tool in candidates_hook(config, machine, "ream", material)? {
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if row.get("tool_kind").and_then(Value::as_str) != Some("morse_taper_reamer")
            || row.get("morse_number") != spec.get("morse_number")
            || _mounting_limit(&tool, row, machine).is_some()
        {
            continue;
        }
        let tip = reamer_tip_z(row, hi, 2.0 * r_large)?;
        let small_dia = opt_f64(row.get("small_diameter_mm")).unwrap_or(0.0);
        if (tip - z_small).abs() > 1e-3 || small_dia / 2.0 < pilot - 1e-7 {
            continue;
        }
        if !_drill_reaches(
            &tool,
            row,
            hi + 2.0 - tip,
            &["reach_mm", "max_depth_mm", "flute_length_mm"],
        ) {
            continue;
        }
        reamers.push(tool);
    }
    if reamers.is_empty() {
        return Ok(None);
    }
    let sorted_reamers = py_sorted_by_key(
        reamers,
        |t| {
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                t.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    );
    let reamer = sorted_reamers[0].clone();
    let reamer_row = &rows[reamer
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("")];
    let tip = reamer_tip_z(reamer_row, hi, 2.0 * r_large)?.max(z_small);
    let slope = (r_large - r_small) / (z_large - z_small);
    let target = |z: f64| -> f64 {
        if z >= z_small {
            r_small + (z - z_small) * slope
        } else {
            pilot
        }
    };

    let mut selected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    selected.insert("taper_ream".to_string(), reamer);
    let mut steps: Vec<JsonMap<String, Value>> = Vec::new();
    let mut drills: Vec<JsonMap<String, Value>> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        for t in candidates_hook(config, machine, role, material)? {
            let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
            if rows
                .get(aid)
                .is_some_and(|r| !val_is_truthy(r.get("tool_kind")))
            {
                drills.push(t);
            }
        }
    }
    let mat_val = material.clone();
    let mut size = ((2.0 * pilot / TAPER_STEP_MM + 1e-9).floor() + 1.0) * TAPER_STEP_MM;
    while size <= 2.0 * r_large - TAPER_REAM_STOCK_MM + 1e-9 {
        let end = z_large - (2.0 * r_large - size - TAPER_REAM_STOCK_MM) / (2.0 * slope);
        let mut fit: Vec<JsonMap<String, Value>> = Vec::new();
        for tool in &drills {
            let (Some(d), Some(angle)) =
                (q_f64(tool, "drill_dia_mm"), q_f64(tool, "point_angle_deg"))
            else {
                continue;
            };
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            if (d - size).abs() > 1e-7
                || !(0.0 < angle && angle < 180.0)
                || _mounting_limit(tool, row, machine).is_some()
            {
                continue;
            }
            let cone = (angle / 2.0).to_radians().tan();
            let point = d / 2.0 / cone;
            let under = (0..=20).all(|i| {
                let z = end - point + (i as f64) * point / 20.0;
                let r_drill = ((z - (end - point)) * cone).clamp(0.0, d / 2.0);
                r_drill <= (target(z) - TAPER_REAM_STOCK_MM / 2.0).max(pilot) + 1e-7
            });
            if under
                && _drill_reaches(
                    tool,
                    row,
                    hi + 2.0 - end + point,
                    &["reach_mm", "max_depth_mm", "flute_length_mm"],
                )
            {
                fit.push(tool.clone());
            }
        }
        if !fit.is_empty() {
            let best = py_sorted_by_key(
                fit,
                |t| {
                    let aid = t
                        .get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string();
                    let jc = job_cost(
                        Some(t),
                        rows.get(&aid),
                        Some(machine),
                        &mat_val,
                        "drill",
                        hi + 2.0 - end,
                        size,
                    );
                    (tier_rank(Some(t)), (PyFloat(jc.0), PyFloat(jc.1)), aid)
                },
                false,
            );
            let tool = best[0].clone();
            let key = format!("taper_drill_{}", steps.len());
            let pa = q_f64(&tool, "point_angle_deg").unwrap_or(118.0);
            selected.insert(key.clone(), tool);
            let mut st = JsonMap::new();
            st.insert("key".to_string(), Value::String(key));
            st.insert("end_z_mm".to_string(), Value::from(end));
            st.insert("point_angle_deg".to_string(), Value::from(pa));
            st.insert("diameter_mm".to_string(), Value::from(size));
            steps.push(st);
        }
        size = py_round(size + TAPER_STEP_MM, 6);
    }

    let mut covered: Vec<Value> = members.iter().cloned().map(Value::String).collect();
    for f in &work {
        let fid = feature_id_str(f);
        if !members.contains(&fid) && f.get("side").and_then(Value::as_str) == Some("radial_wall") {
            covered.push(Value::String(fid));
        }
    }
    let desig = spec
        .get("designation")
        .and_then(Value::as_str)
        .unwrap_or("");
    let mut ts_obj = JsonMap::new();
    ts_obj.insert(
        "feature_id".to_string(),
        Value::String(feature_id_str(&taper)),
    );
    ts_obj.insert("covered_feature_ids".to_string(), Value::Array(covered));
    ts_obj.insert("tip_end_z_mm".to_string(), Value::from(tip));
    ts_obj.insert(
        "designation".to_string(),
        spec.get("designation").cloned().unwrap_or(Value::Null),
    );
    ts_obj.insert(
        "large_diameter_mm".to_string(),
        Value::from(py_round(2.0 * r_large, 6)),
    );

    let mut hole = JsonMap::new();
    hole.insert("pilot_radius_mm".to_string(), Value::from(pilot));
    hole.insert("entry_z_mm".to_string(), Value::from(hi + 2.0));
    hole.insert(
        "bore_feature_id".to_string(),
        Value::String(feature_id_str(&bores[0])),
    );
    hole.insert("through".to_string(), Value::Bool(true));
    hole.insert("depth_mm".to_string(), Value::from(hi - z_small));
    hole.insert(
        "taper_drills".to_string(),
        Value::Array(steps.into_iter().map(Value::Object).collect()),
    );
    hole.insert("taper_socket".to_string(), Value::Object(ts_obj));
    hole.insert(
        "notes".to_string(),
        Value::Array(vec![Value::String(format!(
            "Step drills under the {desig} taper line leave {} mm on the diameter; the DIN 1895 taper reamer finishes the socket at reaming speed and feed.",
            fmt_g(TAPER_REAM_STOCK_MM),
        ))]),
    );

    if let Some(sz) = sized {
        let spots = _spot_tools(config, machine, material, pilot)?;
        if spots.is_empty() {
            return Ok(None);
        }
        let mut ordered_sel: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        ordered_sel.insert("center_drill".to_string(), spots[0].clone());
        if let Some(st) = sz.get("tool").and_then(Value::as_object) {
            ordered_sel.insert("drill".to_string(), st.clone());
        }
        for (k, v) in selected {
            ordered_sel.insert(k, v);
        }
        selected = ordered_sel;
        let lo_z = lo.unwrap();
        hole.insert("depth_mm".to_string(), Value::from(hi - lo_z));
        hole.insert(
            "full_end_z_mm".to_string(),
            Value::from(lo_z - BREAK_THROUGH_MM),
        );
        hole.insert(
            "point_angle_deg".to_string(),
            sz.get("angle").cloned().unwrap_or(Value::Null),
        );
        if let Some(chg) = sz.get("change").filter(|v| !v.is_null()) {
            hole.insert("size_changes".to_string(), Value::Array(vec![chg.clone()]));
        }
    }
    Ok(Some((selected, Vec::new(), Some(hole))))
}

// py: lathe_cam/axial_holes.py::socket_back_zone @ acc65b4cc6cb
pub fn socket_back_zone(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    tolerance_grade: &str,
    general_tolerance: Option<&str>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            let mut ops = openings_vec(f);
            ops.sort();
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && f.get("topology").and_then(Value::as_str) == Some("through")
                && ops == [-1, 1]
        })
        .cloned()
        .collect();
    let walls: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && !matches!(
                    f.get("kind").and_then(Value::as_str),
                    Some("bore" | "groove")
                )
        })
        .cloned()
        .collect();
    let cones: Vec<JsonMap<String, Value>> = walls
        .iter()
        .filter(|f| {
            taper_socket(f)
                .and_then(|s| s.get("kind").and_then(Value::as_str).map(String::from))
                .as_deref()
                == Some("morse_taper")
        })
        .cloned()
        .collect();
    let taper = if cones.len() > 1 {
        _joined_cones(&cones)
    } else if cones.len() == 1 {
        Some(cones[0].clone())
    } else {
        None
    };
    let Some(taper) = taper else {
        return Ok(None);
    };
    if bores.len() != 1 || taper_socket(&taper).is_none() {
        return Ok(None);
    }
    let points: Vec<(f64, f64)> = features.iter().flat_map(points_zr).collect();
    if points.is_empty() {
        return Ok(None);
    }
    let front = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let back = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let mut t_pts = points_zr(&taper);
    if t_pts.len() < 2 {
        return Ok(None);
    }
    t_pts.sort_by(|a, b| a.1.total_cmp(&b.1));
    let (z_small, r_small) = t_pts[0];
    let (z_large, _r_large) = t_pts[1];
    if (z_large - front).abs() > 1e-6 {
        return Ok(None);
    }
    let under: Vec<&JsonMap<String, Value>> = walls
        .iter()
        .filter(|f| {
            if f.get("kind").and_then(Value::as_str) != Some("cylinder") {
                return false;
            }
            let pts = points_zr(f);
            if pts.len() != 2 {
                return false;
            }
            (pts[0].1 - pts[1].1).abs() < 1e-7
                && pts[0].1 <= r_small + 1e-7
                && (pts[0].0.min(pts[1].0) - back).abs() < 1e-6
                && (pts[0].0.max(pts[1].0) - z_small).abs() < 1e-6
        })
        .collect();
    if under.len() != 1 {
        return Ok(None);
    }
    let radius = points_zr(under[0])[0].1;
    if _through_size_drill(
        features,
        &bores,
        config,
        machine,
        material,
        back,
        front,
        tolerance_grade,
        None,
        general_tolerance,
        true,
    )?
    .is_some()
    {
        return Ok(None);
    }
    let rows_list = tool_rows(machine)?;
    let mut rows: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    for r in rows_list {
        if let Some(aid) = r.get("assembly_id").and_then(Value::as_str) {
            rows.insert(aid.to_string(), r);
        }
    }
    let end = back - BREAK_THROUGH_MM;
    let mut sizes: Vec<f64> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        for tool in candidates_hook(config, machine, role, material)? {
            let (Some(d), Some(angle)) = (
                q_f64(&tool, "drill_dia_mm"),
                q_f64(&tool, "point_angle_deg"),
            ) else {
                continue;
            };
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            if 0.0 < angle
                && angle < 180.0
                && !val_is_truthy(row.get("tool_kind"))
                && d <= 2.0 * (radius - SOCKET_PLANNING_FACE_MM) + 1e-7
                && _mounting_limit(&tool, row, machine).is_none()
                && _drill_reaches(
                    &tool,
                    row,
                    front + 2.0 - end + d / 2.0 / (angle / 2.0).to_radians().tan(),
                    &["reach_mm", "max_depth_mm", "flute_length_mm"],
                )
            {
                sizes.push(d);
            }
        }
    }
    let Some(max_size) = sizes.into_iter().reduce(f64::max) else {
        return Ok(None);
    };
    let mut outline_set: BTreeSet<(PyFloat, PyFloat)> = BTreeSet::new();
    for (z, r) in points_zr(&bores[0]) {
        outline_set.insert((PyFloat(py_round(z, 9)), PyFloat(py_round(r, 9))));
    }
    let outline: Vec<(f64, f64)> = py_sorted_by_key(
        outline_set.into_iter().map(|(z, r)| (z.0, r.0)),
        |p| (PyFloat(-p.0), PyFloat(-p.1)),
        false,
    );
    let Some(index) = outline
        .iter()
        .position(|&(z, r)| (z - z_small).abs() < 1e-6 && (r - radius).abs() < 1e-6)
    else {
        return Ok(None);
    };
    if index == outline.len() - 1 {
        return Ok(None);
    }
    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String("through".to_string()));
    out.insert(
        "outline".to_string(),
        Value::Array(
            outline
                .iter()
                .map(|&(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        ),
    );
    out.insert("index".to_string(), Value::from(index as i64));
    out.insert("throat_mm".to_string(), Value::from(max_size / 2.0));
    out.insert(
        "z_mm".to_string(),
        Value::Array(vec![
            Value::from(outline.last().unwrap().0),
            Value::from(outline[index].0),
        ]),
    );
    out.insert(
        "feature_id".to_string(),
        Value::String(feature_id_str(&bores[0])),
    );
    out.insert(
        "reason".to_string(),
        Value::String("socket_under_bore".to_string()),
    );
    Ok(Some(out))
}

/// Half-overlap past midpoint per side for a two-sided split straight through-bore (#2320).
/// Setup 1 drills `depth/2 + 2.0 mm` full diameter; Setup 2 flips and drills `depth/2 + 2.0 mm`
/// full diameter, giving a 4.0 mm full-diameter overlap across the midpoint so both cones clear
/// cleanly with zero residual and zero single-side reach violation.
const SPLIT_THROUGH_BORE_HALF_OVERLAP_MM: f64 = 2.0;

/// Detect a straight standard-tolerance through-bore (`openings: [-1, 1]`) that exceeds
/// single-side boring-bar and drill reach, when an exact-diameter drill can reach each half
/// plus overlap from opposite ends across Setup 1 and Setup 2 (#2320).
///
/// Strictly refuses precision / high-precision (H7 reamed) through-bores and any bore that
/// can already be machined in a single setup.
pub fn deep_through_bore_back_zone(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    tolerance_grade: &str,
) -> ScResult<Option<JsonMap<String, Value>>> {
    if tolerance_grade != "standard" {
        return Ok(None);
    }
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            let mut ops = openings_vec(f);
            ops.sort();
            f.get("kind").and_then(Value::as_str) == Some("bore") && ops == [-1, 1]
        })
        .cloned()
        .collect();
    if bores.is_empty() || !_straight_through_bore(features, &bores) {
        return Ok(None);
    }
    let diameter = req_f64(&bores[0], "diameter_min_mm")?;
    let lo = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .reduce(f64::min)
        .unwrap_or(0.0);
    let hi = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .reduce(f64::max)
        .unwrap_or(0.0);
    let depth = hi - lo;
    if diameter <= 0.0 || depth <= 2.0 * SPLIT_THROUGH_BORE_HALF_OVERLAP_MM + 4.0 {
        return Ok(None);
    }
    let radius = diameter / 2.0;

    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();

    // If any compatible boring bar can reach the full depth in a single setup, do not split.
    for bar in candidates_hook(config, machine, "bore", material)? {
        let Some(min_b) = q_f64(&bar, "min_bore_mm") else {
            continue;
        };
        if min_b > diameter + 1e-7 {
            continue;
        }
        let aid = bar
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if _mounting_limit(&bar, row, machine).is_some() {
            continue;
        }
        let reach = q_f64(&bar, "reach_mm")
            .or_else(|| q_f64(&bar, "max_depth_mm"))
            .unwrap_or(0.0);
        let max_d = q_f64(&bar, "max_depth_mm").unwrap_or(reach);
        if reach.min(max_d) >= depth + 1e-6 {
            return Ok(None);
        }
    }

    let mut drills: Vec<JsonMap<String, Value>> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        drills.extend(candidates_hook(config, machine, role, material)?);
    }

    // If any exact-diameter drill already reaches full single-side depth + breakthrough, do not split.
    let single_entry = hi + HOLE_ENTRY_CLEARANCE_MM;
    let single_end = lo - BREAK_THROUGH_MM;
    let mut split_candidates: Vec<(JsonMap<String, Value>, f64, f64)> = Vec::new();
    let mid = (hi + lo) / 2.0;
    let z_cyl_1 = py_round(mid - SPLIT_THROUGH_BORE_HALF_OVERLAP_MM, 6);
    let z_cyl_2 = py_round(mid + SPLIT_THROUGH_BORE_HALF_OVERLAP_MM, 6);

    for tool in &drills {
        let (Some(d), Some(angle)) = (
            q_f64(tool, "drill_dia_mm"),
            q_f64(tool, "point_angle_deg"),
        ) else {
            continue;
        };
        if (d - diameter).abs() >= 1e-7 || !(0.0 < angle && angle < 180.0) {
            continue;
        }
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if val_is_truthy(row.get("tool_kind")) || _mounting_limit(tool, row, machine).is_some() {
            continue;
        }
        let point_len = radius / (angle / 2.0).to_radians().tan();
        let single_reach = single_entry - single_end + point_len;
        if _drill_reaches(
            tool,
            row,
            single_reach,
            &["reach_mm", "max_depth_mm", "flute_length_mm"],
        ) && pilot_fits_envelope(&bores, radius, single_end, angle)
        {
            return Ok(None);
        }
        let z_tip_1 = py_round(z_cyl_1 - point_len, 6);
        let z_tip_2 = py_round(z_cyl_2 + point_len, 6);
        // Ensure both split drill cones remain strictly inside the part span.
        if z_tip_1 <= lo + 1.0 || z_tip_2 >= hi - 1.0 {
            continue;
        }
        let half_reach = hi + HOLE_ENTRY_CLEARANCE_MM - z_tip_1;
        if _drill_reaches(
            tool,
            row,
            half_reach,
            &["reach_mm", "max_depth_mm", "flute_length_mm"],
        ) {
            split_candidates.push((tool.clone(), angle, point_len));
        }
    }

    if split_candidates.is_empty() {
        return Ok(None);
    }
    if _spot_tools(config, machine, material, radius)?.is_empty() {
        return Ok(None);
    }

    let (_, angle, point_len) = py_sorted_by_key(
        split_candidates,
        |item| {
            let t = &item.0;
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                val_is_truthy(t.get("procurement")),
                PyFloat(q_f64(t, "max_depth_mm").unwrap_or(f64::INFINITY)),
                t.get("assembly_id")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
            )
        },
        false,
    )
    .into_iter()
    .next()
    .unwrap();

    let z_tip_1 = py_round(z_cyl_1 - point_len, 6);
    let z_tip_2 = py_round(z_cyl_2 + point_len, 6);
    let outline = vec![(hi, radius), (z_cyl_1, radius), (lo, radius)];

    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String("through".to_string()));
    out.insert(
        "outline".to_string(),
        Value::Array(
            outline
                .iter()
                .map(|&(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        ),
    );
    out.insert("index".to_string(), Value::from(1i64));
    out.insert("throat_mm".to_string(), Value::from(0.0));
    out.insert("z_mm".to_string(), Value::Array(vec![Value::from(lo), Value::from(z_cyl_1)]));
    out.insert(
        "feature_id".to_string(),
        Value::String(feature_id_str(&bores[0])),
    );
    out.insert(
        "reason".to_string(),
        Value::String("split_through_bore".to_string()),
    );
    out.insert("split_lo_z_mm".to_string(), Value::from(lo));
    out.insert("split_hi_z_mm".to_string(), Value::from(hi));
    out.insert("split_radius_mm".to_string(), Value::from(radius));
    out.insert("split_setup1_cyl_z_mm".to_string(), Value::from(z_cyl_1));
    out.insert("split_setup1_tip_z_mm".to_string(), Value::from(z_tip_1));
    out.insert("split_setup2_cyl_z_mm".to_string(), Value::from(z_cyl_2));
    out.insert("split_setup2_tip_z_mm".to_string(), Value::from(z_tip_2));
    out.insert("split_point_angle_deg".to_string(), Value::from(angle));
    Ok(Some(out))
}

// py: lathe_cam/axial_holes.py::_joined_cones @ 682cbb5f3b6d
pub fn _joined_cones(cones: &[JsonMap<String, Value>]) -> Option<JsonMap<String, Value>> {
    if cones.len() < 2 {
        return None;
    }
    let ordered: Vec<&JsonMap<String, Value>> = py_sorted_by_key(
        cones.iter(),
        |f| {
            PyFloat(
                points_zr(f)
                    .into_iter()
                    .map(|p| p.0)
                    .fold(f64::INFINITY, f64::min),
            )
        },
        false,
    );
    let ends: Vec<Vec<(f64, f64)>> = ordered
        .iter()
        .map(|f| py_sorted_by_key(points_zr(f), |p| (PyFloat(p.0), PyFloat(p.1)), false))
        .collect();
    let (z0, r0) = *ends.first()?.first()?;
    let (z1, r1) = *ends.last()?.last()?;
    let slope = (r1 - r0) / (z1 - z0);
    for w in ends.windows(2) {
        let b = *w[0].last()?;
        let c = *w[1].first()?;
        if (b.0 - c.0).abs() > 1e-6 || (b.1 - c.1).abs() > 1e-6 {
            return None;
        }
    }
    for pts in &ends {
        for &(z, r) in pts {
            if (r - (r0 + (z - z0) * slope)).abs() > 1e-5 {
                return None;
            }
        }
    }
    let mut out = ordered[0].clone();
    out.insert(
        "points_zr".to_string(),
        Value::Array(vec![
            Value::Array(vec![Value::from(z0), Value::from(r0)]),
            Value::Array(vec![Value::from(z1), Value::from(r1)]),
        ]),
    );
    out.insert(
        "joined_feature_ids".to_string(),
        Value::Array(
            ordered
                .iter()
                .map(|f| Value::String(feature_id_str(f)))
                .collect(),
        ),
    );
    Some(out)
}

// py: lathe_cam/axial_holes.py::taper_socket_operations @ a50ab2a6b980
pub fn taper_socket_operations(
    _features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    initial_z: f64,
    cutting: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut ops: Vec<JsonMap<String, Value>> = Vec::new();
    let empty_arr = Vec::new();
    let taper_drills = hole
        .get("taper_drills")
        .and_then(Value::as_array)
        .unwrap_or(&empty_arr);
    for step_val in taper_drills {
        let step = step_val
            .as_object()
            .ok_or_else(|| ScError::TypeError("taper drill step must be object".into()))?;
        let key = step
            .get("key")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("key".to_string()))?;
        let tool = selection
            .get(key)
            .ok_or_else(|| ScError::KeyError(key.to_string()))?;
        let mut c = cutting.clone();
        c.insert(
            "peck_mm".to_string(),
            q_val(tool, "max_depth_mm").unwrap_or(Value::Null),
        );
        let dia = opt_f64(step.get("diameter_mm")).unwrap_or(0.0);
        let mut op = JsonMap::new();
        op.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op.insert(
            "feature_id".to_string(),
            hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "strategy".to_string(),
            Value::String("pilot_drilling".to_string()),
        );
        op.insert(
            "operation_kind".to_string(),
            Value::String("drill".to_string()),
        );
        op.insert(
            "tool_id".to_string(),
            tool.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        op.insert("tool_code".to_string(), Value::from(103));
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
        );
        op.insert(
            "entry_z_mm".to_string(),
            hole.get("entry_z_mm").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "full_diameter_end_z_mm".to_string(),
            step.get("end_z_mm").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "point_angle_deg".to_string(),
            step.get("point_angle_deg").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "notes".to_string(),
            Value::Array(vec![Value::String(format!(
                "Step drill {} mm under the taper line.",
                fmt_g(dia)
            ))]),
        );
        op.insert("cutting".to_string(), Value::Object(c));
        ops.push(op);
    }

    let socket = hole
        .get("taper_socket")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("taper_socket".to_string()))?;
    let reamer = selection
        .get("taper_ream")
        .ok_or_else(|| ScError::KeyError("taper_ream".to_string()))?;
    let mut rc = cutting.clone();
    let feed = req_f64(cutting, "feed")?;
    rc.insert(
        "feed".to_string(),
        Value::from(feed.min(TAPER_REAM_MAX_FEED)),
    );
    let mut op = JsonMap::new();
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert(
        "feature_id".to_string(),
        socket.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "strategy".to_string(),
        Value::String("pilot_drilling".to_string()),
    );
    op.insert(
        "operation_kind".to_string(),
        Value::String("ream".to_string()),
    );
    op.insert("taper_ream".to_string(), Value::Bool(true));
    op.insert(
        "tool_id".to_string(),
        reamer.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert("tool_code".to_string(), Value::from(104));
    op.insert(
        "covered_feature_ids".to_string(),
        socket
            .get("covered_feature_ids")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
    );
    op.insert(
        "entry_z_mm".to_string(),
        hole.get("entry_z_mm").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "tip_end_z_mm".to_string(),
        socket.get("tip_end_z_mm").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "notes".to_string(),
        hole.get("notes")
            .cloned()
            .unwrap_or_else(|| Value::Array(Vec::new())),
    );
    op.insert("cutting".to_string(), Value::Object(rc));
    ops.push(op);
    Ok(ops)
}

// py: lathe_cam/axial_holes.py::plan_taper_reaming @ 4b2538577d60
#[allow(clippy::too_many_arguments)]
pub fn plan_taper_reaming(
    model: &SectionModel,
    feature: &JsonMap<String, Value>,
    task: &JsonMap<String, Value>,
    tool: &ToolContract,
    operation: &str,
    setup_id: &str,
    frame_id: &str,
    feed: f64,
    rpm: f64,
    initial: (f64, f64),
) -> ScResult<MotionStream> {
    let entry_opt = opt_f64(task.get("entry_z_mm"));
    let tip_opt = opt_f64(task.get("tip_end_z_mm"));
    let polygon = cutting_polygon(tool)?;
    let (Some(entry), Some(tip)) = (entry_opt, tip_opt) else {
        return Err(ScError::ValueError(
            "taper reaming requires a reamer cone and a tip below the entry".to_string(),
        ));
    };
    if tip >= entry || polygon.len() != 4 {
        return Err(ScError::ValueError(
            "taper reaming requires a reamer cone and a tip below the entry".to_string(),
        ));
    }
    let native = tool.source.restore()?;
    let row = native
        .as_object()
        .and_then(|m| m.get("iso_assembly").and_then(Value::as_object).or(Some(m)))
        .cloned()
        .unwrap_or_default();
    if row.get("tool_kind").and_then(Value::as_str) != Some("morse_taper_reamer")
        || polygon != taper_reamer_polygon(&row)?
    {
        return Err(ScError::ValueError(
            "taper reaming requires an unchanged DIN 1895 reamer".to_string(),
        ));
    }
    let feat_edges: BTreeSet<String> = source_edges_vec(feature).into_iter().collect();
    let feat_id = feature_id_str(feature);
    let mut edges: Vec<Vec<(f64, f64)>> = recognize_bores(model)
        .into_iter()
        .filter(|b| {
            source_edges_vec(b).iter().any(|e| feat_edges.contains(e))
                || feature_id_str(b) == feat_id
        })
        .map(|b| points_zr(&b))
        .collect();
    edges.push(points_zr(feature));

    let small_d = req_f64(&row, "small_diameter_mm")?;
    let large_d = req_f64(&row, "large_diameter_mm")?;
    let flute_len = req_f64(&row, "flute_length_mm")?;
    let top = entry.min(tip + flute_len);
    for i in 0..=40 {
        let z = tip + (top - tip) * (i as f64) / 40.0;
        let cutter = small_d / 2.0 + (z - tip) * (large_d - small_d) / 2.0 / flute_len;
        let mut source: Vec<f64> = Vec::new();
        for edge in &edges {
            for pair in edge.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                if a.0.min(b.0) - 1e-8 <= z && z <= a.0.max(b.0) + 1e-8 && (a.0 - b.0).abs() > 1e-10
                {
                    source.push(a.1 + (b.1 - a.1) * (z - a.0) / (b.0 - a.0));
                }
            }
        }
        if let Some(max_src) = source.into_iter().reduce(f64::max) {
            if cutter > max_src + 1e-3 {
                return Err(ScError::ValueError(
                    "taper reamer exceeds the source socket".to_string(),
                ));
            }
        }
    }
    for name in ["reach_mm", "max_depth_mm"] {
        let limit = tool.limits.get(name);
        if !known(limit)
            || !finite(&limit.unwrap().value)
            || limit.unwrap().value.as_f64().unwrap() < entry - tip - 1e-7
        {
            return Err(ScError::ValueError(
                "taper reamer usable length is insufficient".to_string(),
            ));
        }
    }
    _stream(
        &[
            ("rapid".to_string(), (entry, 0.0), None),
            ("linear".to_string(), (tip, 0.0), None),
            ("linear".to_string(), (entry, 0.0), None),
            ("rapid".to_string(), initial, None),
        ],
        operation,
        tool,
        setup_id,
        frame_id,
        feed,
        rpm,
        initial,
    )
}

// py: lathe_cam/axial_holes.py::_with_flat_steps @ c91b0bf6b56a
pub fn _with_flat_steps(
    mut hole: JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    flat_steps: &[(
        JsonMap<String, Value>,
        f64,
        f64,
        JsonMap<String, Value>,
        Option<(JsonMap<String, Value>, f64)>,
    )],
    sized: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    if !flat_steps.is_empty() {
        let steps_arr: Vec<Value> = flat_steps
            .iter()
            .enumerate()
            .map(|(i, (_tool, z, outer, wall, pre))| {
                let mut m = JsonMap::new();
                m.insert("key".to_string(), Value::String(format!("flat_step_{i}")));
                m.insert("z_mm".to_string(), Value::from(*z));
                m.insert("radius_mm".to_string(), Value::from(*outer));
                m.insert(
                    "wall_feature_id".to_string(),
                    Value::String(feature_id_str(wall)),
                );
                if let Some((_, pre_end)) = pre {
                    m.insert(
                        "predrill_key".to_string(),
                        Value::String(format!("flat_predrill_{i}")),
                    );
                    m.insert("predrill_end_z_mm".to_string(), Value::from(*pre_end));
                }
                Value::Object(m)
            })
            .collect();
        hole.insert("flat_steps".to_string(), Value::Array(steps_arr));
        if let Some(notes) = hole.get_mut("notes").and_then(Value::as_array_mut) {
            notes.push(Value::String(
                "Flat-bottom drills finish the bore steps; the boring bar finishes the bore above them."
                    .to_string(),
            ));
        }
    }
    if let Some(sz) = sized {
        if !flat_steps.is_empty() {
            let sr = opt_f64(sz.get("section_radius_mm")).unwrap_or(0.0);
            let covered = _flat_walls(features, sr, f64::NEG_INFINITY);
            hole.insert(
                "drill_covered_ids".to_string(),
                Value::Array(covered.into_iter().map(Value::String).collect()),
            );
            hole.insert(
                "size_strategy_section".to_string(),
                Value::String("drill_to_size".to_string()),
            );
            if let Some(chg) = sz.get("change").filter(|v| val_is_truthy(Some(v))) {
                hole.insert("size_changes".to_string(), Value::Array(vec![chg.clone()]));
            }
        }
    }
    hole
}

fn _with_entry_pilot(
    mut hole: JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    entry_pilot: Option<&(JsonMap<String, Value>, f64, f64, f64)>,
    entry_floor: Option<f64>,
    hi: f64,
    sized: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let Some((_, ep_end, ep_r, ep_ang)) = entry_pilot else {
        return hole;
    };
    let floor = entry_floor.unwrap_or(*ep_end);
    let mut ep = JsonMap::new();
    ep.insert("key".to_string(), Value::String("entry_pilot".to_string()));
    ep.insert("z_mm".to_string(), Value::from(floor));
    ep.insert("end_z_mm".to_string(), Value::from(*ep_end));
    ep.insert("radius_mm".to_string(), Value::from(*ep_r));
    ep.insert("point_angle_deg".to_string(), Value::from(*ep_ang));
    hole.insert("entry_pilot".to_string(), Value::Object(ep));
    if let Some(sz) = sized {
        let sr = opt_f64(sz.get("section_radius_mm")).unwrap_or(0.0);
        let covered = _flat_walls(features, sr, f64::NEG_INFINITY);
        hole.insert(
            "drill_covered_ids".to_string(),
            Value::Array(covered.into_iter().map(Value::String).collect()),
        );
        hole.insert(
            "size_strategy_section".to_string(),
            Value::String("drill_to_size".to_string()),
        );
        if let Some(chg) = sz.get("change").filter(|v| val_is_truthy(Some(v))) {
            hole.insert("size_changes".to_string(), Value::Array(vec![chg.clone()]));
        }
        if let Some(notes) = hole.get_mut("notes").and_then(Value::as_array_mut) {
            notes.push(Value::String(format!(
                "The {} mm drill finishes the through bore; the {} mm counter-pilot opens the entry bore to {} mm depth for the boring bar.",
                fmt_g(2.0 * opt_f64(sz.get("radius_mm")).unwrap_or(sr)),
                fmt_g(2.0 * *ep_r),
                fmt_g(hi - floor),
            )));
        }
    }
    hole
}

fn _entry_pilot_operations(
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    initial_z: f64,
    cutting: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let Some(ep) = hole.get("entry_pilot").and_then(Value::as_object) else {
        return Ok(Vec::new());
    };
    let key = ep
        .get("key")
        .and_then(Value::as_str)
        .unwrap_or("entry_pilot");
    let tool = selection
        .get(key)
        .ok_or_else(|| ScError::KeyError(key.to_string()))?;
    let entry_z = req_f64(hole, "entry_z_mm")?;
    let end_z = req_f64(ep, "end_z_mm")?;
    let angle = opt_f64(ep.get("point_angle_deg")).unwrap_or(180.0);
    let mut c = cutting.clone();
    c.insert(
        "peck_mm".to_string(),
        q_val(tool, "max_depth_mm").unwrap_or(Value::Null),
    );
    let is_flat = (angle - 180.0).abs() < 1e-6;
    if is_flat {
        c.insert("bottom_feed_factor".to_string(), Value::from(0.5));
        c.insert(
            "bottom_feed_distance_mm".to_string(),
            Value::from(1.0_f64.min((entry_z - end_z) * 0.5)),
        );
    }
    let mut op = JsonMap::new();
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert(
        "feature_id".to_string(),
        hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "strategy".to_string(),
        Value::String("pilot_drilling".to_string()),
    );
    op.insert(
        "operation_kind".to_string(),
        Value::String("drill".to_string()),
    );
    if is_flat {
        op.insert("flat_bottom_finish".to_string(), Value::Bool(true));
    }
    op.insert(
        "tool_id".to_string(),
        tool.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "tool_code".to_string(),
        Value::from(if is_flat { 107 } else { 103 }),
    );
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
    );
    op.insert("entry_z_mm".to_string(), Value::from(entry_z));
    op.insert("full_diameter_end_z_mm".to_string(), Value::from(end_z));
    op.insert("point_angle_deg".to_string(), Value::from(angle));
    op.insert(
        "notes".to_string(),
        Value::Array(vec![Value::String(
            "Counter-pilot the wider entry bore to clear access for the boring bar.".to_string(),
        )]),
    );
    op.insert("cutting".to_string(), Value::Object(c));
    Ok(vec![op])
}

fn _central_boss_meta(boss: &BlindBoreCentralBoss) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("z_floor_mm".to_string(), Value::from(boss.z_floor));
    m.insert("z_boss_mm".to_string(), Value::from(boss.z_boss));
    m.insert("z_open_mm".to_string(), Value::from(boss.z_open));
    m.insert("r_boss_top_mm".to_string(), Value::from(boss.r_boss_top));
    m.insert("r_boss_base_mm".to_string(), Value::from(boss.r_boss_base));
    m.insert(
        "r_floor_outer_mm".to_string(),
        Value::from(boss.r_floor_outer),
    );
    m.insert(
        "annular_floor_feature_id".to_string(),
        Value::String(feature_id_str(&boss.annular_floor)),
    );
    if let Some(ref top) = boss.boss_top {
        m.insert(
            "boss_top_feature_id".to_string(),
            Value::String(feature_id_str(top)),
        );
    }
    m.insert(
        "boss_wall_feature_ids".to_string(),
        Value::Array(
            boss.boss_walls
                .iter()
                .map(|w| Value::String(feature_id_str(w)))
                .collect(),
        ),
    );
    m.insert(
        "boss_wall_zr_mm".to_string(),
        Value::Array(
            boss.boss_wall_zr
                .iter()
                .map(|&(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                .collect(),
        ),
    );
    m
}

fn _central_boss_face_groove_op(
    features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    stock: &JsonMap<String, Value>,
    initial_z: f64,
    cutting: &JsonMap<String, Value>,
    bar_stop_margin: f64,
) -> ScResult<Option<JsonMap<String, Value>>> {
    let Some(cb) = hole.get("central_boss").and_then(Value::as_object) else {
        return Ok(None);
    };
    let Some(fg_tool) = selection.get("bore_face_groove") else {
        return Ok(None);
    };
    let fid = cb
        .get("annular_floor_feature_id")
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("annular_floor_feature_id".to_string()))?;
    let z_floor = req_f64(cb, "z_floor_mm")?;
    let z_boss = req_f64(cb, "z_boss_mm")?;
    let z_open = req_f64(cb, "z_open_mm")?;
    let r_boss_top = req_f64(cb, "r_boss_top_mm")?;
    let r_in = req_f64(cb, "r_boss_base_mm")?;
    let r_out = req_f64(cb, "r_floor_outer_mm")?;

    let stock_r = opt_f64(stock.get("radius_mm"))
        .or_else(|| opt_f64(stock.get("outer_radius_mm")))
        .unwrap_or(r_out);
    let clearance = stock_r + 5.0;

    let mut covered: Vec<Value> = vec![Value::String(fid.to_string())];
    if let Some(arr) = cb.get("boss_wall_feature_ids").and_then(Value::as_array) {
        for v in arr {
            if let Some(s) = v.as_str() {
                covered.push(Value::String(s.to_string()));
            }
        }
    }
    if !selection.contains_key("bore") {
        for f in features {
            if f.get("side").and_then(Value::as_str) == Some("id") {
                let id = feature_id_str(f);
                if id.starts_with("profile:") {
                    covered.push(Value::String(id));
                }
            }
        }
    }

    let plunge_start_z = (z_boss + bar_stop_margin.max(0.0) + 0.5).min(z_open);
    let mut pocket = JsonMap::new();
    pocket.insert("z0_mm".to_string(), Value::from(z_floor));
    pocket.insert("z1_mm".to_string(), Value::from(z_open));
    pocket.insert("r_in_mm".to_string(), Value::from(r_in));
    pocket.insert("r_out_mm".to_string(), Value::from(r_out));
    pocket.insert("width_mm".to_string(), Value::from(r_out - r_in));
    pocket.insert("depth_mm".to_string(), Value::from(z_open - z_floor));
    pocket.insert("plunge_start_z_mm".to_string(), Value::from(plunge_start_z));

    let mut groove_cut = cutting.clone();
    let rs = opt_f64(groove_cut.get("radial_step_mm")).unwrap_or(1.0);
    groove_cut.insert("radial_step_mm".to_string(), Value::from(rs.min(1.0)));

    let mut op = JsonMap::new();
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert("feature_id".to_string(), Value::String(fid.to_string()));
    op.insert(
        "strategy".to_string(),
        Value::String("face_groove".to_string()),
    );
    op.insert(
        "operation_kind".to_string(),
        Value::String("groove_od".to_string()),
    );
    op.insert(
        "cutting_role".to_string(),
        Value::String("groove".to_string()),
    );
    op.insert(
        "tool_id".to_string(),
        fg_tool.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert("tool_code".to_string(), Value::from(102));
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![Value::from(initial_z), Value::from(clearance)]),
    );
    op.insert("clearance_radius_mm".to_string(), Value::from(clearance));
    op.insert("covered_feature_ids".to_string(), Value::Array(covered));
    op.insert("face_groove_pocket".to_string(), Value::Object(pocket));
    if r_boss_top < r_in - 1e-7 {
        if let Some(bw) = cb.get("boss_wall_zr_mm") {
            op.insert("boss_wall_zr_mm".to_string(), bw.clone());
        }
    }
    op.insert("cutting".to_string(), Value::Object(groove_cut));
    op.insert(
        "notes".to_string(),
        Value::Array(vec![Value::String(format!(
            "Face-grooving cuts the annular bore floor (\u{00d8}{} to \u{00d8}{} mm) down to Z{} mm around the raised central stop boss.",
            fmt_g(2.0 * r_in),
            fmt_g(2.0 * r_out),
            fmt_g(z_floor),
        ))]),
    );
    Ok(Some(op))
}

// py: lathe_cam/axial_holes.py::_drill_operations @ 8f06ca96438a
pub fn _drill_operations(
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: &JsonMap<String, Value>,
    initial_z: f64,
    cutting: &JsonMap<String, Value>,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    let drill = selection
        .get("drill")
        .ok_or_else(|| ScError::KeyError("drill".to_string()))?;
    let entry_z = req_f64(hole, "entry_z_mm")?;
    let pilot_r = req_f64(hole, "pilot_radius_mm")?;

    if let Some(spot) = selection.get("center_drill") {
        let spot_d = q_f64(spot, "drill_dia_mm").unwrap_or(0.0);
        let empty = JsonMap::new();
        let proc = spot
            .get("procurement")
            .and_then(Value::as_object)
            .unwrap_or(&empty);
        let mut spot_depth = spot_depth_mm(pilot_r, spot_d, spot_usable_mm(spot, proc));
        let face = entry_z - HOLE_ENTRY_CLEARANCE_MM;
        // Clamp 90-degree spot-drill depth inside shallow blind bores so the 90-degree cone
        // never extends past a shallower 135/140/180-degree bore bottom.
        if let (Some(full_end), Some(pt_angle)) = (
            opt_f64(hole.get("full_end_z_mm")),
            opt_f64(hole.get("point_angle_deg")),
        ) {
            let drill_point = if pt_angle >= 180.0 {
                0.0
            } else {
                pilot_r / (pt_angle / 2.0).to_radians().tan()
            };
            let drill_tip = full_end - drill_point;
            let max_depth = (face - drill_tip - 0.05).max(0.0);
            if max_depth > 0.0 && spot_depth > max_depth {
                spot_depth = max_depth;
            }
        }
        let mut c = cutting.clone();
        c.insert("peck_mm".to_string(), Value::from(10.0));
        let mut op = JsonMap::new();
        op.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op.insert(
            "feature_id".to_string(),
            hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "strategy".to_string(),
            Value::String("pilot_drilling".to_string()),
        );
        op.insert(
            "operation_kind".to_string(),
            Value::String("center_drill".to_string()),
        );
        op.insert(
            "tool_id".to_string(),
            spot.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        op.insert("tool_code".to_string(), Value::from(106));
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
        );
        op.insert(
            "entry_z_mm".to_string(),
            Value::from(face + SPOT_ENTRY_CLEARANCE_MM),
        );
        op.insert(
            "full_diameter_end_z_mm".to_string(),
            Value::from(face - spot_depth + spot_d / 2.0),
        );
        op.insert("depth_mm".to_string(), Value::from(py_round(spot_depth, 6)));
        op.insert("drill_direction".to_string(), Value::from(-1));
        op.insert("point_angle_deg".to_string(), Value::from(90.0));
        op.insert("cutting".to_string(), Value::Object(c));
        operations.push(op);
    }

    let diameter = 2.0 * pilot_r;
    let mut dc = cutting.clone();
    dc.insert(
        "peck_mm".to_string(),
        q_val(drill, "max_depth_mm").unwrap_or(Value::Null),
    );
    let mut notes = hole
        .get("notes")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    if req_f64(hole, "depth_mm")? > 3.0 * diameter {
        notes.push(Value::String(
            "Deep drilling uses decreasing pecks and full entry retracts. Through-tool coolant is not available; external coolant is required."
                .to_string(),
        ));
    }
    if val_is_truthy(hole.get("centre_flat")) {
        dc.insert("bottom_feed_factor".to_string(), Value::from(0.5));
        dc.insert("bottom_feed_distance_mm".to_string(), Value::from(1.0));
    }
    let mut op = JsonMap::new();
    op.insert("setup_id".to_string(), Value::String("turning".to_string()));
    op.insert(
        "feature_id".to_string(),
        hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "strategy".to_string(),
        Value::String("pilot_drilling".to_string()),
    );
    op.insert(
        "operation_kind".to_string(),
        Value::String("drill".to_string()),
    );
    op.insert(
        "tool_id".to_string(),
        drill.get("assembly_id").cloned().unwrap_or(Value::Null),
    );
    op.insert("tool_code".to_string(), Value::from(103));
    op.insert(
        "initial_position_zr".to_string(),
        Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
    );
    op.insert("entry_z_mm".to_string(), Value::from(entry_z));
    op.insert(
        "full_diameter_end_z_mm".to_string(),
        hole.get("full_end_z_mm").cloned().unwrap_or(Value::Null),
    );
    op.insert(
        "point_angle_deg".to_string(),
        hole.get("point_angle_deg").cloned().unwrap_or(Value::Null),
    );
    if val_is_truthy(hole.get("centre_flat")) {
        op.insert("flat_bottom_finish".to_string(), Value::Bool(true));
    }
    if let Some(boss_top_id) = hole
        .get("central_boss")
        .and_then(Value::as_object)
        .and_then(|cb| cb.get("boss_top_feature_id"))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
    {
        op.insert(
            "covered_feature_ids".to_string(),
            Value::Array(vec![Value::String(boss_top_id.to_string())]),
        );
    }
    op.insert("cutting".to_string(), Value::Object(dc));
    op.insert("notes".to_string(), Value::Array(notes));
    if let Some(pz) = hole
        .get("point_zone_zr")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    {
        op.insert("point_zone_zr".to_string(), Value::Array(pz.clone()));
    }
    operations.push(op);
    Ok(operations)
}

// py: lathe_cam/axial_holes.py::hole_operations @ 221ffcc3c3b7
pub fn hole_operations(
    features: &[JsonMap<String, Value>],
    selection: &IndexMap<String, JsonMap<String, Value>>,
    hole: Option<&JsonMap<String, Value>>,
    stock: &JsonMap<String, Value>,
    cutting: &JsonMap<String, Value>,
) -> Result<Vec<JsonMap<String, Value>>, HoleOperationsError> {
    let Some(hole) = hole else {
        return Ok(Vec::new());
    };
    if let Some(runs) = hole.get("runs").and_then(Value::as_array) {
        let mut out = Vec::new();
        for run_val in runs {
            let run = run_val
                .as_object()
                .ok_or_else(|| ScError::TypeError("run must be object".into()))?;
            let r_feats: Vec<JsonMap<String, Value>> = run
                .get("features")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                .unwrap_or_default();
            let mut r_tools: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
            if let Some(tmap) = run.get("tools").and_then(Value::as_object) {
                for (k, v) in tmap {
                    if let Some(obj) = v.as_object() {
                        r_tools.insert(k.clone(), obj.clone());
                    }
                }
            }
            let r_hole = run.get("hole").and_then(Value::as_object);
            out.extend(hole_operations(&r_feats, &r_tools, r_hole, stock, cutting)?);
        }
        return Ok(out);
    }

    let stock_z_max = req_f64(stock, "z_max_mm")?;
    let mut hole_owned = hole.clone();
    if let Some(ez) = opt_f64(hole_owned.get("entry_z_mm")) {
        if stock_z_max > ez {
            hole_owned.insert("entry_z_mm".to_string(), Value::from(stock_z_max));
        }
    }
    let hole = &hole_owned;

    if val_is_truthy(hole.get("taper_socket")) {
        let mut ops = if selection.contains_key("drill") {
            _drill_operations(selection, hole, stock_z_max + 12.0, cutting)?
        } else {
            Vec::new()
        };
        ops.extend(taper_socket_operations(
            features,
            selection,
            hole,
            stock_z_max + 12.0,
            cutting,
        )?);
        return Ok(ops);
    }
    if val_is_truthy(hole.get("centre_hole")) {
        let cd = selection
            .get("center_drill")
            .ok_or_else(|| ScError::KeyError("center_drill".to_string()))?;
        let mut op = JsonMap::new();
        op.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op.insert(
            "feature_id".to_string(),
            hole.get("bore_feature_id").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "covered_feature_ids".to_string(),
            Value::Array(
                features
                    .iter()
                    .map(|f| Value::String(feature_id_str(f)))
                    .collect(),
            ),
        );
        op.insert(
            "strategy".to_string(),
            Value::String("pilot_drilling".to_string()),
        );
        op.insert(
            "operation_kind".to_string(),
            Value::String("center_drill".to_string()),
        );
        op.insert("centre_hole".to_string(), Value::Bool(true));
        op.insert(
            "tool_id".to_string(),
            cd.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        op.insert("tool_code".to_string(), Value::from(106));
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(vec![Value::from(stock_z_max + 12.0), Value::from(0.0)]),
        );
        op.insert(
            "entry_z_mm".to_string(),
            hole.get("entry_z_mm").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "tip_end_z_mm".to_string(),
            hole.get("tip_end_z_mm").cloned().unwrap_or(Value::Null),
        );
        op.insert("cutting".to_string(), Value::Object(cutting.clone()));
        return Ok(vec![op]);
    }

    let bores_init: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .collect();
    let features_buf: Vec<JsonMap<String, Value>>;
    let features: &[JsonMap<String, Value>] =
        if bores_init.len() == 1 && val_is_truthy(bores_init[0].get("segments")) {
            features_buf = _run_features(features, bores_init[0]);
            &features_buf
        } else {
            features
        };
    let issues = axial_profile_blockers(features);
    if !issues.is_empty() {
        return Err(HolePlanningError::__init__(issues).into());
    }
    let cylinders: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && (opt_f64(f.get("diameter_max_mm")).unwrap_or(0.0)
                    - opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0))
                .abs()
                    < 1e-7
        })
        .collect();
    if cylinders.is_empty()
        || (!selection.contains_key("bore")
            && !selection.contains_key("flat_bottom_finish")
            && !selection.contains_key("bore_face_groove")
            && !val_is_truthy(hole.get("size_strategy"))
            && !val_is_truthy(hole.get("flat_steps")))
    {
        let mut b = JsonMap::new();
        b.insert(
            "code".to_string(),
            Value::String("hole_profile_incomplete".to_string()),
        );
        b.insert(
            "message".to_string(),
            Value::String(
                "The hole plan needs a cylindrical pilot feature and a selected boring bar."
                    .to_string(),
            ),
        );
        b.insert(
            "feature_ids".to_string(),
            Value::Array(
                features
                    .iter()
                    .filter(|f| f.get("side").and_then(Value::as_str) == Some("id"))
                    .map(|f| Value::String(feature_id_str(f)))
                    .collect(),
            ),
        );
        return Err(HolePlanningError::__init__(vec![b]).into());
    }

    let mut operations: Vec<JsonMap<String, Value>> = Vec::new();
    let initial_z = stock_z_max + 12.0;
    if selection.contains_key("drill") {
        operations.extend(_drill_operations(selection, hole, initial_z, cutting)?);
    }
    if val_is_truthy(hole.get("size_strategy")) {
        operations.extend(_through_size_operations(
            features, selection, hole, initial_z, cutting,
        )?);
        return Ok(operations);
    }
    operations.extend(_entry_pilot_operations(
        selection, hole, initial_z, cutting,
    )?);
    operations.extend(flat_bottom_operations(
        features, selection, hole, initial_z, cutting,
    )?);
    let Some(bar) = selection.get("bore") else {
        if let Some(fg_op) = _central_boss_face_groove_op(features, selection, hole, stock, initial_z, cutting, 0.0)? {
            operations.push(fg_op);
        }
        return Ok(operations);
    };

    let mut row = if let Some(proc) = bar
        .get("procurement")
        .filter(|v| val_is_truthy(Some(v)))
        .and_then(Value::as_object)
    {
        proc.clone()
    } else {
        let mut m = bar.clone();
        m.insert(
            "orientation".to_string(),
            q_val(bar, "hand").unwrap_or(Value::Null),
        );
        m
    };
    let _ = &mut row;
    let nom = nominal_tool_geometry(&row);
    let mut cutting_eff = cutting.clone();
    let polygon = if let Some(p) = parse_poly_pairs(nom.get("cutting_polygon_zr_mm")) {
        p
    } else {
        let p = cutting_polygon_hook(bar, "bore")?;
        let r_max = p.iter().map(|pt| pt.1).fold(f64::NEG_INFINITY, f64::max);
        let r_min = p.iter().map(|pt| pt.1).fold(f64::INFINITY, f64::min);
        let r_step = req_f64(&cutting_eff, "radial_step_mm")?;
        cutting_eff.insert(
            "radial_step_mm".to_string(),
            Value::from(r_step.min(0.95 * (r_max - r_min))),
        );
        p
    };

    let mut pilot = req_f64(hole, "pilot_radius_mm")?;
    if let Some(ep_r) = hole
        .get("entry_pilot")
        .and_then(Value::as_object)
        .and_then(|ep| opt_f64(ep.get("radius_mm")))
    {
        pilot = pilot.max(ep_r);
    }
    if let Some(fsteps) = hole
        .get("flat_steps")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    {
        if let Some(last_r) = fsteps
            .last()
            .and_then(Value::as_object)
            .and_then(|s| opt_f64(s.get("radius_mm")))
        {
            pilot = last_r;
        }
    }
    let flat_done = flat_covered_ids(features, selection, hole);
    let poly_max_r = polygon
        .iter()
        .map(|p| p.1)
        .fold(f64::NEG_INFINITY, f64::max);
    let poly_min_z = polygon.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let clearance = pilot - poly_max_r - 0.1;

    let mut owned: BTreeSet<String> = BTreeSet::new();
    for f in features {
        if f.get("kind").and_then(Value::as_str) == Some("groove")
            && f.get("side").and_then(Value::as_str) == Some("id")
        {
            for e in source_edges_vec(f) {
                owned.insert(e);
            }
        }
    }
    let mut walls = internal_walls(features);
    for id in groove_owned_hook(features) {
        walls.remove(&id);
    }
    let mut profiles: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            let fid = feature_id_str(f);
            fid.starts_with("profile:")
                && (f.get("side").and_then(Value::as_str) == Some("id") || walls.contains(&fid))
                && (!source_edges_vec(f).iter().any(|e| owned.contains(e))
                    || f.get("kind").and_then(Value::as_str) == Some("cylinder"))
        })
        .collect();
    if profiles.is_empty() {
        profiles = features
            .iter()
            .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
            .collect();
    }
    let profiles = py_sorted_by_key(
        profiles,
        |f| {
            PyFloat(
                -points_zr(f)
                    .into_iter()
                    .map(|p| p.0)
                    .fold(f64::NEG_INFINITY, f64::max),
            )
        },
        false,
    );

    let mut skip_ids: BTreeSet<String> = flat_bottom_features(features)
        .into_iter()
        .map(|f| feature_id_str(&f))
        .collect();
    skip_ids.extend(flat_done);
    if let Some(cb) = hole.get("central_boss").and_then(Value::as_object) {
        if let Some(id) = cb.get("annular_floor_feature_id").and_then(Value::as_str) {
            skip_ids.insert(id.to_string());
        }
        if let Some(id) = cb.get("boss_top_feature_id").and_then(Value::as_str) {
            skip_ids.insert(id.to_string());
        }
        if let Some(arr) = cb.get("boss_wall_feature_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_str() {
                    skip_ids.insert(id.to_string());
                }
            }
        }
    }
    if let Some(bfw) = hole.get("bar_faced_walls").and_then(Value::as_array) {
        for w in bfw {
            if let Some(wid) = w
                .as_object()
                .and_then(|m| m.get("wall_feature_id"))
                .and_then(Value::as_str)
            {
                skip_ids.insert(wid.to_string());
            }
        }
    }

    let cdata = load_cutting_data()?;
    let finish_allow_cfg = req_f64(&cdata, "finish_allowance_mm")?;

    for feature in profiles {
        let fid = feature_id_str(feature);
        if skip_ids.contains(&fid) {
            continue;
        }
        let f_pts = points_zr(feature);
        let f_min_r = f_pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        if f_min_r < 1e-7
            && feature.get("side").and_then(Value::as_str) == Some("id")
            && selection.contains_key("point_finish")
        {
            continue;
        }
        if feature.get("side").and_then(Value::as_str) == Some("radial_wall") {
            let Some(step) = selection.get("bore_step") else {
                let mut b = JsonMap::new();
                b.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                b.insert(
                    "message".to_string(),
                    Value::String(
                        "The bore step needs a selected internal groove bar before motion planning."
                            .to_string(),
                    ),
                );
                b.insert(
                    "feature_ids".to_string(),
                    Value::Array(vec![Value::String(fid)]),
                );
                return Err(HolePlanningError::__init__(vec![b]).into());
            };
            let max_r = f_pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
            let mut op = JsonMap::new();
            op.insert("setup_id".to_string(), Value::String("turning".to_string()));
            op.insert("feature_id".to_string(), Value::String(fid));
            op.insert("strategy".to_string(), Value::String("profile".to_string()));
            op.insert(
                "operation_kind".to_string(),
                Value::String("id_finish".to_string()),
            );
            op.insert(
                "tool_id".to_string(),
                step.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            op.insert("tool_code".to_string(), Value::from(108));
            op.insert("entry_diameter_mm".to_string(), Value::from(2.0 * max_r));
            op.insert(
                "initial_position_zr".to_string(),
                Value::Array(vec![Value::from(initial_z), Value::from(pilot - 0.1)]),
            );
            op.insert("clearance_radius_mm".to_string(), Value::from(pilot - 0.1));
            op.insert("start_axial_mm".to_string(), Value::from(f_pts[0].0 + 0.5));
            op.insert("cutting".to_string(), Value::Object(cutting_eff.clone()));
            operations.push(op);
            continue;
        }

        let mut target = f_min_r;
        let mut clearing_radius: Option<f64> = None;
        let f_edges: BTreeSet<String> = source_edges_vec(feature).into_iter().collect();
        if f_edges.iter().any(|e| owned.contains(e)) {
            let min_entry = features
                .iter()
                .filter(|f| {
                    f.get("kind").and_then(Value::as_str) == Some("groove")
                        && f.get("side").and_then(Value::as_str) == Some("id")
                        && source_edges_vec(f).iter().any(|e| f_edges.contains(e))
                })
                .filter_map(|f| opt_f64(f.get("entry_diameter_mm")))
                .map(|d| d / 2.0)
                .fold(f64::INFINITY, f64::min);
            target = min_entry;
            clearing_radius = Some(target);
        }
        let mut leave = finish_allow_cfg.min((target - pilot).max(0.0) / 2.0);
        if feature.get("profile_kind").and_then(Value::as_str) == Some("arc")
            && opt_f64(feature.get("sweep_rad")).is_some_and(|s| s < 0.0)
        {
            let arc_r = opt_f64(feature.get("radius_mm")).unwrap_or(0.0);
            let bar_nose = q_f64(bar, "nose_radius_mm").unwrap_or(0.0);
            if bar_nose > 0.0 {
                let margin = arc_r - bar_nose;
                if margin <= finish_allow_cfg + 1e-9 {
                    leave = 0.0;
                } else if leave >= margin {
                    leave = (margin / 2.0).min(leave);
                }
            }
        }
        let f_min_z = f_pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
        let f_max_z = f_pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
        let touches_wall = features.iter().any(|f| {
            walls.contains(&feature_id_str(f))
                && points_zr(f)
                    .first()
                    .is_some_and(|p| (f_min_z - p.0).abs() < 1e-7)
        });
        let mut axial_end_cl = if selection.contains_key("point_finish")
            || selection.contains_key("flat_bottom_finish")
            || touches_wall
        {
            (-poly_min_z).max(0.0) + 0.1
        } else {
            0.0
        };
        if let Some(boss_z) = hole
            .get("central_boss")
            .and_then(Value::as_object)
            .and_then(|cb| opt_f64(cb.get("z_boss_mm")))
        {
            // Keep the boring bar insert strictly above the raised central stop boss;
            // the face-grooving pass finishes the lower annulus and boss wall down to `z_floor`.
            let safe_stop_z = boss_z + (-poly_min_z).max(0.0) + 0.05;
            if f_max_z <= safe_stop_z + 1e-4 {
                continue;
            }
            if f_min_z < safe_stop_z {
                axial_end_cl = axial_end_cl.max(safe_stop_z - f_min_z);
            }
        }
        let is_arc = feature.get("profile_kind").and_then(Value::as_str) == Some("arc");
        let is_cyl = feature.get("kind").and_then(Value::as_str) == Some("cylinder")
            || (feature.get("kind").and_then(Value::as_str) == Some("bore")
                && (opt_f64(feature.get("diameter_max_mm")).unwrap_or(0.0)
                    - opt_f64(feature.get("diameter_min_mm")).unwrap_or(0.0))
                .abs()
                    < 1e-7);

        for (start, allowance, kind) in [
            (pilot, leave, "id_rough"),
            (pilot.max(target - leave), 0.0, "id_finish"),
        ] {
            if kind == "id_rough" && leave == 0.0 {
                continue;
            }
            let mut chain: Vec<String> = Vec::new();
            if !is_cyl && !is_arc {
                if let Some(fsteps) = hole.get("flat_steps").and_then(Value::as_array) {
                    for s_val in fsteps {
                        if let Some(s) = s_val.as_object() {
                            let sz = opt_f64(s.get("z_mm")).unwrap_or(f64::NAN);
                            let sr = opt_f64(s.get("radius_mm")).unwrap_or(f64::NAN);
                            if (sz - f_pts[0].0).abs() <= 1e-7 && (sr - f_pts[0].1).abs() <= 1e-7 {
                                if let Some(wid) = s.get("wall_feature_id").and_then(Value::as_str)
                                {
                                    chain.push(wid.to_string());
                                }
                            }
                        }
                    }
                }
            }
            let mut floor_start: Option<f64> = None;
            let mut arc_bar_walls: Vec<(String, f64, Option<f64>)> = Vec::new();
            if let Some(bfw) = hole.get("bar_faced_walls").and_then(Value::as_array) {
                for w_val in bfw {
                    let Some(w) = w_val.as_object() else {
                        continue;
                    };
                    let wz = opt_f64(w.get("z_mm")).unwrap_or(f64::NAN);
                    let wr = opt_f64(w.get("radius_mm")).unwrap_or(f64::NAN);
                    if (wz - f_pts[0].0).abs() > 1e-7 || (wr - f_pts[0].1).abs() > 1e-7 {
                        continue;
                    }
                    let wid = w
                        .get("wall_feature_id")
                        .and_then(Value::as_str)
                        .unwrap_or("");
                    let inner = features
                        .iter()
                        .find(|f| feature_id_str(f) == wid)
                        .map(|f| {
                            points_zr(f)
                                .into_iter()
                                .map(|p| p.1)
                                .fold(f64::INFINITY, f64::min)
                        })
                        .unwrap_or(0.0);
                    if kind == "id_finish" || inner <= pilot + 1e-7 {
                        let wall_fs = if (inner - pilot).abs() > 1e-7 {
                            Some((pilot - 0.1).max(0.0))
                        } else {
                            None
                        };
                        if is_arc {
                            // Never chain a radial wall onto an exact arc feature (d2o#2332):
                            // emit the bar-faced step wall as its own prior profile op instead.
                            arc_bar_walls.push((wid.to_string(), wz, wall_fs));
                        } else {
                            chain.push(wid.to_string());
                            if wall_fs.is_some() {
                                floor_start = wall_fs;
                            }
                        }
                    }
                }
            }
            for (wid, wz, wall_fs) in arc_bar_walls {
                let mut wc = cutting_eff.clone();
                wc.insert("finish_allowance_mm".to_string(), Value::from(0.0));
                wc.insert(
                    "axial_finish_allowance_mm".to_string(),
                    Value::from(allowance),
                );
                let mut wop = JsonMap::new();
                wop.insert("setup_id".to_string(), Value::String("turning".to_string()));
                wop.insert("feature_id".to_string(), Value::String(wid));
                wop.insert("strategy".to_string(), Value::String("profile".to_string()));
                wop.insert(
                    "operation_kind".to_string(),
                    Value::String(kind.to_string()),
                );
                wop.insert(
                    "tool_id".to_string(),
                    bar.get("assembly_id").cloned().unwrap_or(Value::Null),
                );
                wop.insert("tool_code".to_string(), Value::from(104));
                wop.insert("entry_diameter_mm".to_string(), Value::from(2.0 * pilot));
                wop.insert(
                    "initial_position_zr".to_string(),
                    Value::Array(vec![Value::from(initial_z), Value::from(clearance)]),
                );
                wop.insert("clearance_radius_mm".to_string(), Value::from(clearance));
                wop.insert(
                    "start_axial_mm".to_string(),
                    Value::from(f_max_z.max(wz + 0.5)),
                );
                if let Some(fs) = wall_fs {
                    wop.insert("wall_start_radius_mm".to_string(), Value::from(fs));
                }
                wop.insert("cutting".to_string(), Value::Object(wc));
                wop.insert(
                    "notes".to_string(),
                    hole.get("notes")
                        .cloned()
                        .unwrap_or_else(|| Value::Array(Vec::new())),
                );
                operations.push(wop);
            }
            let mut c = cutting_eff.clone();
            c.insert("finish_allowance_mm".to_string(), Value::from(allowance));
            let mut op = JsonMap::new();
            op.insert("setup_id".to_string(), Value::String("turning".to_string()));
            op.insert("feature_id".to_string(), Value::String(fid.clone()));
            op.insert(
                "strategy".to_string(),
                Value::String(
                    if is_cyl && chain.is_empty() {
                        "boring"
                    } else {
                        "profile"
                    }
                    .to_string(),
                ),
            );
            op.insert(
                "operation_kind".to_string(),
                Value::String(kind.to_string()),
            );
            op.insert(
                "tool_id".to_string(),
                bar.get("assembly_id").cloned().unwrap_or(Value::Null),
            );
            op.insert("tool_code".to_string(), Value::from(104));
            op.insert("reverse_traversal".to_string(), Value::Bool(true));
            op.insert(
                "bore_radius_mm".to_string(),
                clearing_radius.map(Value::from).unwrap_or(Value::Null),
            );
            op.insert(
                "axial_end_clearance_mm".to_string(),
                Value::from(axial_end_cl),
            );
            op.insert("entry_diameter_mm".to_string(), Value::from(2.0 * pilot));
            op.insert("start_radius_mm".to_string(), Value::from(start));
            op.insert(
                "initial_position_zr".to_string(),
                Value::Array(vec![Value::from(initial_z), Value::from(clearance)]),
            );
            op.insert("clearance_radius_mm".to_string(), Value::from(clearance));
            op.insert("cutting".to_string(), Value::Object(c));
            op.insert(
                "notes".to_string(),
                hole.get("notes")
                    .cloned()
                    .unwrap_or_else(|| Value::Array(Vec::new())),
            );
            if feature.get("profile_kind").and_then(Value::as_str) != Some("arc")
                && clearing_radius.is_none()
            {
                let [before_nbr, after_nbr] =
                    _id_concave_neighbours(feature, features, !chain.is_empty() || axial_end_cl > 0.0);
                if before_nbr.is_some() || after_nbr.is_some() {
                    op.insert(
                        "concave_neighbours_zr".to_string(),
                        Value::Array(vec![
                            before_nbr
                                .map(|p| Value::Array(vec![Value::from(p[0]), Value::from(p[1])]))
                                .unwrap_or(Value::Null),
                            after_nbr
                                .map(|p| Value::Array(vec![Value::from(p[0]), Value::from(p[1])]))
                                .unwrap_or(Value::Null),
                        ]),
                    );
                }
            }
            if !chain.is_empty() {
                let chain_vals: Vec<Value> = chain.into_iter().map(Value::String).collect();
                op.insert(
                    "id_chain_feature_ids".to_string(),
                    Value::Array(chain_vals.clone()),
                );
                if let Some(fs) = floor_start {
                    op.insert("id_chain_start_radius_mm".to_string(), Value::from(fs));
                }
                op.insert("covered_feature_ids".to_string(), Value::Array(chain_vals));
            }
            operations.push(op);
        }
    }

    if let Some(fg_op) = _central_boss_face_groove_op(
        features,
        selection,
        hole,
        stock,
        initial_z,
        cutting,
        (-poly_min_z).max(0.0) + 0.05,
    )? {
        operations.push(fg_op);
    }

    if let Some(final_tool) = selection.get("point_finish") {
        let cones: Vec<&JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                f.get("kind").and_then(Value::as_str) == Some("bore")
                    && opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0) < 1e-7
            })
            .collect();
        if cones.len() != 1 {
            let mut b = JsonMap::new();
            b.insert(
                "code".to_string(),
                Value::String("hole_profile_incomplete".to_string()),
            );
            b.insert(
                "message".to_string(),
                Value::String(
                    "The point-finishing drill has no unique blind-bottom cone in the hole profile."
                        .to_string(),
                ),
            );
            b.insert(
                "feature_ids".to_string(),
                Value::Array(
                    cones
                        .iter()
                        .map(|f| Value::String(feature_id_str(f)))
                        .collect(),
                ),
            );
            return Err(HolePlanningError::__init__(vec![b]).into());
        }
        let cone = cones[0];
        let cone_edges: BTreeSet<String> = source_edges_vec(cone).into_iter().collect();
        let covered: Vec<Value> = features
            .iter()
            .filter(|f| source_edges_vec(f).iter().any(|e| cone_edges.contains(e)))
            .map(|f| Value::String(feature_id_str(f)))
            .collect();
        let mut pc = cutting_eff.clone();
        pc.insert(
            "peck_mm".to_string(),
            q_val(final_tool, "max_depth_mm").unwrap_or(Value::Null),
        );
        let mut op = JsonMap::new();
        op.insert("setup_id".to_string(), Value::String("turning".to_string()));
        op.insert(
            "feature_id".to_string(),
            Value::String(feature_id_str(cone)),
        );
        op.insert(
            "strategy".to_string(),
            Value::String("pilot_drilling".to_string()),
        );
        op.insert(
            "operation_kind".to_string(),
            Value::String("id_finish".to_string()),
        );
        op.insert("covered_feature_ids".to_string(), Value::Array(covered));
        op.insert(
            "tool_id".to_string(),
            final_tool
                .get("assembly_id")
                .cloned()
                .unwrap_or(Value::Null),
        );
        op.insert("tool_code".to_string(), Value::from(107));
        op.insert(
            "initial_position_zr".to_string(),
            Value::Array(vec![Value::from(initial_z), Value::from(0.0)]),
        );
        op.insert(
            "entry_z_mm".to_string(),
            hole.get("entry_z_mm").cloned().unwrap_or(Value::Null),
        );
        op.insert(
            "full_diameter_end_z_mm".to_string(),
            hole.get("point_finish_end_z_mm")
                .cloned()
                .unwrap_or_else(|| cone.get("z1_mm").cloned().unwrap_or(Value::Null)),
        );
        op.insert(
            "point_angle_deg".to_string(),
            q_val(final_tool, "point_angle_deg").unwrap_or(Value::Null),
        );
        op.insert("cutting".to_string(), Value::Object(pc));
        operations.push(op);
    }
    Ok(operations)
}

/// Find adjacent internal (`side == "id"`) concave neighbours of `feature` (e.g. a bore-to-cone
/// or cone-to-bore junction where material turns into the bore air, `right_turn` in directed
/// `(Z, R)` order) so `plan_profile` intersects the two insert offset lines instead of letting the
/// nose radius overshoot and clip the adjacent cone or cylinder (#2321).
fn _id_concave_neighbours(
    feature: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    skip_before: bool,
) -> [Option<[f64; 2]>; 2] {
    let points = points_zr(feature);
    if points.len() < 2 {
        return [None, None];
    }
    let right_turn = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> bool {
        (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0) < -1e-9
    };
    let tangent_point =
        |other: &JsonMap<String, Value>, corner: (f64, f64), inner: (f64, f64)| -> Option<(f64, f64)> {
            if other.get("curvature").and_then(Value::as_str) != Some("convex") {
                return None;
            }
            let centre = other
                .get("center_zr_mm")
                .and_then(Value::as_array)
                .and_then(|a| Some((opt_f64(a.first())?, opt_f64(a.get(1))?)))?;
            let rz = corner.0 - centre.0;
            let rr = corner.1 - centre.1;
            let length = sc_py::py_hypot(rz, rr);
            if length < 1e-9 {
                return None;
            }
            let mut t = (-rr / length, rz / length);
            if t.0 * (inner.0 - corner.0) + t.1 * (inner.1 - corner.1) < 0.0 {
                t = (-t.0, -t.1);
            }
            Some((corner.0 + t.0, corner.1 + t.1))
        };

    let my_id = feature_id_str(feature);
    let mut before: Option<[f64; 2]> = None;
    let mut after: Option<[f64; 2]> = None;
    for other in features {
        let oid = feature_id_str(other);
        if oid == my_id || !oid.starts_with("profile:") {
            continue;
        }
        if other.get("side").and_then(Value::as_str) != Some("id")
            || other.get("kind").and_then(Value::as_str) == Some("groove")
        {
            continue;
        }
        let q = points_zr(other);
        if q.len() < 2 {
            continue;
        }
        let is_arc = other.get("profile_kind").and_then(Value::as_str) == Some("arc");
        if !skip_before && dist2(q[q.len() - 1], points[0]) < 1e-7 {
            let far = if is_arc {
                tangent_point(other, q[q.len() - 1], q[q.len() - 2])
            } else {
                Some(q[q.len() - 2])
            };
            if let Some(fp) = far {
                if right_turn(fp, points[0], points[1]) {
                    before = Some([fp.0, fp.1]);
                }
            }
        }
        if dist2(q[0], points[points.len() - 1]) < 1e-7 {
            let far = if is_arc {
                tangent_point(other, q[0], q[1])
            } else {
                Some(q[1])
            };
            if let Some(fp) = far {
                if right_turn(points[points.len() - 2], points[points.len() - 1], fp) {
                    after = Some([fp.0, fp.1]);
                }
            }
        }
    }
    [before, after]
}

// py: lathe_cam/axial_holes.py::step_corners @ ed147e3277ff
pub fn step_corners(
    features: &[JsonMap<String, Value>],
    hole: &JsonMap<String, Value>,
) -> Vec<(JsonMap<String, Value>, JsonMap<String, Value>, (f64, f64))> {
    let mut out = Vec::new();
    let runs: Vec<(Vec<JsonMap<String, Value>>, JsonMap<String, Value>)> =
        if let Some(arr) = hole.get("runs").and_then(Value::as_array) {
            arr.iter()
                .filter_map(Value::as_object)
                .map(|r| {
                    let feats = r
                        .get("features")
                        .and_then(Value::as_array)
                        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
                        .unwrap_or_default();
                    let h = r
                        .get("hole")
                        .and_then(Value::as_object)
                        .cloned()
                        .unwrap_or_default();
                    (feats, h)
                })
                .collect()
        } else {
            vec![(features.to_vec(), hole.clone())]
        };
    for (run_feats, run_hole) in runs {
        let mut steps: Vec<(JsonMap<String, Value>, bool)> = Vec::new();
        if let Some(arr) = run_hole.get("flat_steps").and_then(Value::as_array) {
            for s in arr {
                if let Some(m) = s.as_object() {
                    steps.push((m.clone(), false));
                }
            }
        }
        if let Some(arr) = run_hole.get("bar_faced_walls").and_then(Value::as_array) {
            for s in arr {
                if let Some(m) = s.as_object() {
                    steps.push((m.clone(), true));
                }
            }
        }
        for (step, faced) in steps {
            let wid = step
                .get("wall_feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(wall) = run_feats.iter().find(|f| feature_id_str(f) == wid) else {
                continue;
            };
            let wall_pts = points_zr(wall);
            let wall_r_min = wall_pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let wall_r_max = wall_pts
                .iter()
                .map(|p| p.1)
                .fold(f64::NEG_INFINITY, f64::max);
            // Ignore sub-0.1 um degenerate bore walls (cross-hole intersection FP noise):
            // they are not real step shoulders and carry no internal step corner.
            if wall_pts.len() < 2 || (wall_r_max - wall_r_min).abs() <= 1e-4 {
                continue;
            }
            let (Some(sz), Some(sr)) = (opt_f64(step.get("z_mm")), opt_f64(step.get("radius_mm")))
            else {
                continue;
            };
            let point = (sz, sr);
            for f in &run_feats {
                let pts = points_zr(f);
                if f.get("side").and_then(Value::as_str) == Some("id")
                    && f.get("kind").and_then(Value::as_str) != Some("groove")
                    && f.get("profile_kind").and_then(Value::as_str) != Some("arc")
                    && pts.len() >= 2
                    && dist2(pts[0], point) <= 1e-7
                    && (faced || (pts[1].1 - pts[0].1).abs() > 1e-7)
                {
                    out.push((wall.clone(), f.clone(), pts[0]));
                }
            }
        }
        // Also collect internal concave bore-to-cone / cone-to-bore junctions (`right_turn`
        // between two adjacent `side == "id"` line profiles, #2321) so `step_corner_specs`
        // accounts for the boring bar's unavoidable nose-radius fillet in the concave corner.
        let mut id_groove_edges: BTreeSet<String> = BTreeSet::new();
        for f in &run_feats {
            if f.get("kind").and_then(Value::as_str) == Some("groove")
                && f.get("side").and_then(Value::as_str) == Some("id")
            {
                id_groove_edges.extend(source_edges_vec(f));
            }
        }
        let id_lines: Vec<&JsonMap<String, Value>> = run_feats
            .iter()
            .filter(|f| {
                let fid = feature_id_str(f);
                let pts = points_zr(f);
                fid.starts_with("profile:")
                    && f.get("side").and_then(Value::as_str) == Some("id")
                    && f.get("kind").and_then(Value::as_str) != Some("groove")
                    && f.get("profile_kind").and_then(Value::as_str) != Some("arc")
                    && pts.len() >= 2
                    && pts.iter().all(|p| p.1 > 1e-7)
                    && !source_edges_vec(f)
                        .iter()
                        .any(|e| id_groove_edges.contains(e))
            })
            .collect();
        for &incoming in &id_lines {
            let in_pts = points_zr(incoming);
            let a = in_pts[in_pts.len() - 2];
            let p = in_pts[in_pts.len() - 1];
            for &outgoing in &id_lines {
                if feature_id_str(incoming) == feature_id_str(outgoing) {
                    continue;
                }
                let out_pts = points_zr(outgoing);
                if dist2(p, out_pts[0]) > 1e-7 {
                    continue;
                }
                let b = out_pts[1];
                let cross = (p.0 - a.0) * (b.1 - p.1) - (p.1 - a.1) * (b.0 - p.0);
                if cross < -1e-9 {
                    let already = out.iter().any(|(i0, o0, pt)| {
                        feature_id_str(i0) == feature_id_str(incoming)
                            && feature_id_str(o0) == feature_id_str(outgoing)
                            && dist2(*pt, p) <= 1e-7
                    });
                    if !already {
                        out.push((incoming.clone(), outgoing.clone(), p));
                    }
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::{load_machine, GENERIC_LATHE_ID};
    use crate::uploaded_turning::development_configuration;
    use serde_json::json;

    fn map_from(v: Value) -> JsonMap<String, Value> {
        v.as_object().unwrap().clone()
    }

    fn stepped_through_bore_features(
        lo: f64,
        step_z: f64,
        hi: f64,
        small_dia: f64,
        large_dia: f64,
    ) -> Vec<JsonMap<String, Value>> {
        let r_small = small_dia / 2.0;
        let r_large = large_dia / 2.0;
        vec![
            map_from(json!({
                "feature_id": "bore:0",
                "kind": "bore",
                "side": "id",
                "topology": "through",
                "openings": [-1, 1],
                "z0_mm": lo,
                "z1_mm": hi,
                "diameter_min_mm": small_dia,
                "diameter_max_mm": small_dia,
                "points_zr": [
                    [lo, r_small],
                    [step_z, r_small],
                    [step_z, r_large],
                    [hi, r_large]
                ],
                "source_edges": ["e_small", "e_step", "e_large"]
            })),
            map_from(json!({
                "feature_id": "profile:id_small",
                "kind": "cylinder",
                "side": "id",
                "z0_mm": lo,
                "z1_mm": step_z,
                "diameter_min_mm": small_dia,
                "diameter_max_mm": small_dia,
                "points_zr": [[lo, r_small], [step_z, r_small]],
                "source_edges": ["e_small"]
            })),
            map_from(json!({
                "feature_id": "profile:step_wall",
                "kind": "face",
                "side": "radial_wall",
                "points_zr": [[step_z, r_small], [step_z, r_large]],
                "source_edges": ["e_step"]
            })),
            map_from(json!({
                "feature_id": "profile:id_entry",
                "kind": "cylinder",
                "side": "id",
                "z0_mm": step_z,
                "z1_mm": hi,
                "diameter_min_mm": large_dia,
                "diameter_max_mm": large_dia,
                "points_zr": [[step_z, r_large], [hi, r_large]],
                "source_edges": ["e_large"]
            })),
        ]
    }

    fn straight_through_bore_features(
        lo: f64,
        hi: f64,
        diameter: f64,
    ) -> Vec<JsonMap<String, Value>> {
        let r = diameter / 2.0;
        vec![
            map_from(json!({
                "feature_id": "bore:0",
                "kind": "bore",
                "side": "id",
                "topology": "through",
                "openings": [-1, 1],
                "z0_mm": lo,
                "z1_mm": hi,
                "diameter_min_mm": diameter,
                "diameter_max_mm": diameter,
                "points_zr": [[lo, r], [hi, r]],
                "source_edges": ["e_bore"]
            })),
            map_from(json!({
                "feature_id": "profile:id_bore",
                "kind": "cylinder",
                "side": "id",
                "z0_mm": lo,
                "z1_mm": hi,
                "diameter_min_mm": diameter,
                "diameter_max_mm": diameter,
                "points_zr": [[lo, r], [hi, r]],
                "source_edges": ["e_bore"]
            })),
        ]
    }

    #[test]
    fn pt009095_ss316l_wide_entry_bore_over_small_through_hole_plans_with_real_crib() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "316L", "iso_group": "M"});

        // PT-009095 (leak_cap_parked): Ø22.4 mm front entry bore × 16.8 mm deep
        // stepping down to a Ø5.3 mm through-hole (total length 30 mm).
        let features = stepped_through_bore_features(0.0, 13.2, 30.0, 5.3, 22.4);
        let (selected, blockers, hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();

        assert!(
            blockers.is_empty(),
            "PT-009095 should plan cleanly without blockers, got: {blockers:?}"
        );
        let hole = hole.expect("PT-009095 should produce a hole plan");
        assert!(selected.contains_key("drill"), "should select Ø5.3 through drill");
        assert!(
            selected.contains_key("entry_pilot"),
            "should select real-crib counter-pilot for the Ø22.4 entry bore"
        );
        let bar = selected
            .get("bore")
            .expect("should select a real-crib boring bar");
        let min_bore = q_f64(bar, "min_bore_mm").unwrap_or(0.0);
        assert!(
            min_bore >= 11.0,
            "must stick to real tool crib (>=11 mm min bore), got {min_bore}"
        );
        let ep_dia = 2.0
            * opt_f64(
                hole.get("entry_pilot")
                    .and_then(Value::as_object)
                    .and_then(|ep| ep.get("radius_mm")),
            )
            .unwrap_or(0.0);
        assert!(
            ep_dia >= min_bore - 1e-7 && ep_dia <= 22.4 - 2.0 * BORING_ALLOWANCE_MM + 1e-7,
            "entry counter-pilot Ø{ep_dia} must fit bar min_bore Ø{min_bore} and leave boring allowance in Ø22.4"
        );

        // Verify hole_operations emits: spot -> Ø5.3 through drill -> counter-pilot -> boring passes
        let stock = map_from(json!({"z_max_mm": 30.5}));
        let cutting = map_from(json!({
            "feed": 0.12,
            "rpm": 1200.0,
            "radial_step_mm": 1.0,
            "finish_allowance_mm": 0.25
        }));
        let ops = hole_operations(&features, &selected, Some(&hole), &stock, &cutting).unwrap();
        let kinds: Vec<&str> = ops
            .iter()
            .filter_map(|op| op.get("operation_kind").and_then(Value::as_str))
            .collect();
        assert!(
            kinds.contains(&"drill") && kinds.contains(&"id_finish"),
            "expected drill + id_finish operations, got {kinds:?}"
        );
        assert!(
            ops.iter().any(|op| val_is_truthy(op.get("flat_bottom_finish"))),
            "expected flat-bottom counter-pilot operation for the entry bore"
        );
        // The boring bar must NOT attempt to bore the Ø5.3 through-hole cylinder
        assert!(
            !ops.iter().any(|op| {
                op.get("feature_id").and_then(Value::as_str) == Some("profile:id_small")
            }),
            "boring bar must skip the drill-to-size Ø5.3 through-hole"
        );
        // The boring bar must bore the Ø22.4 entry cylinder using the counter-pilot entry diameter
        let bore_op = ops
            .iter()
            .find(|op| op.get("feature_id").and_then(Value::as_str) == Some("profile:id_entry"))
            .expect("boring bar must machine profile:id_entry");
        let entry_d = opt_f64(bore_op.get("entry_diameter_mm")).unwrap_or(0.0);
        assert!(
            (entry_d - ep_dia).abs() < 1e-6,
            "boring bar entry_diameter_mm ({entry_d}) must equal counter-pilot diameter ({ep_dia})"
        );
    }

    #[test]
    fn pt008842_brass_cw614n_45p4mm_bore_step_finds_real_crib_boring_bar() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "CW614N", "iso_group": "N"});

        // PT-008842 (clamp_ring): Brass CW614N, Ø45.4 mm bore step at 2.2 mm depth
        // stepping down to Ø41.8 mm through-bore.
        let features = stepped_through_bore_features(0.0, 17.8, 20.0, 41.8, 45.4);
        let (selected, blockers, hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();

        assert!(
            blockers.is_empty(),
            "PT-008842 Ø45.4 mm brass bore step should plan cleanly, got: {blockers:?}"
        );
        assert!(hole.is_some());
        let bar = selected
            .get("bore")
            .expect("should select a real-crib boring bar for CW614N");
        assert!(q_f64(bar, "min_bore_mm").unwrap_or(0.0) >= 11.0);
    }

    #[test]
    fn pt009307_ptfe_100mm_through_bore_selects_real_crib_boring_bar() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "PTFE (Teflon)", "iso_group": "O"});

        // PT-009307 (seal_w20): PTFE (Teflon), Ø100 mm through bore, 7.5 mm deep.
        let features = straight_through_bore_features(0.0, 7.5, 100.0);
        let (selected, blockers, hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();

        assert!(
            blockers.is_empty(),
            "PT-009307 Ø100 mm PTFE through bore should select a real-crib boring bar, got: {blockers:?}"
        );
        let hole = hole.expect("PT-009307 should produce a hole plan");
        assert!(
            selected.contains_key("bore"),
            "should select a boring bar instead of drilling/reaming Ø100 mm"
        );
        assert!(
            hole.get("size_strategy").is_none(),
            "must NOT fall back to drill_to_size / drill_and_ream on a Ø100 mm bore"
        );
    }

    #[test]
    fn oversized_100mm_through_bore_without_boring_bars_reports_boring_blocker_not_drill() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let mut config = development_configuration(Some(&machine)).unwrap();
        // Strip all boring bars from config to simulate a crib with no compatible boring bar.
        let rows_list = tool_rows(&machine).unwrap();
        let bore_ids: BTreeSet<String> = rows_list
            .iter()
            .filter(|r| r.get("role").and_then(Value::as_str) == Some("bore"))
            .filter_map(|r| r.get("assembly_id").and_then(Value::as_str).map(String::from))
            .collect();
        if let Some(tools) = config.get_mut("tools").and_then(Value::as_object_mut) {
            for id in &bore_ids {
                tools.shift_remove(id);
            }
        }
        let material = json!({"grade": "PTFE", "iso_group": "O"});
        let features = straight_through_bore_features(0.0, 7.5, 100.0);
        let (_selected, blockers, hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();

        assert!(hole.is_none());
        assert_eq!(blockers.len(), 1);
        assert_eq!(
            blockers[0].get("code").and_then(Value::as_str),
            Some("no_compatible_bore_tool"),
            "oversized Ø100 mm bore must report no_compatible_bore_tool, never a Ø100 mm drill/reamer error: {:?}",
            blockers[0]
        );
    }

    #[test]
    fn pt009142_small_8p3mm_step_remains_honestly_blocked_by_real_crib_limits() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "420", "iso_group": "M"});

        // PT-009142 (spigot_mandrel) / PT-009177 (drain_post): Ø8.3 mm bore step at 16 mm
        // depth over Ø6.8 mm through-hole. No real-crib boring bar enters Ø8.3 mm (<11 mm).
        let features = stepped_through_bore_features(0.0, 14.0, 30.0, 6.8, 8.3);
        let (_selected, blockers, hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();

        assert!(
            hole.is_none() && !blockers.is_empty(),
            "Ø8.3 mm step must remain honestly blocked when no real-crib bar enters it"
        );
        assert_eq!(
            blockers[0].get("code").and_then(Value::as_str),
            Some("no_compatible_bore_tool"),
            "expected honest no_compatible_bore_tool blocker, got: {:?}",
            blockers[0]
        );
    }

    #[test]
    fn pt009506_shallow_0p2225mm_bore_step_upgrades_to_r02_catalogue_bar_and_computes_316l_cutting_data() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "316L", "iso_group": "M", "hardness_hb": 217.0});

        // PT-009506 (thread_guard, 316L): Ø10.0 through -> Ø21.455 at z=-35.2 -> shallow 0.2225 mm
        // radial step at z=-1.3 to Ø21.9 entry bore. An R0.4 bar exceeds the 0.2225 mm step; the
        // planner must upgrade to a real catalogue R0.2 boring bar (e.g. CCMT060202).
        let r0 = 5.0;
        let r1 = 21.455 / 2.0;
        let r2 = 21.9 / 2.0;
        let features = vec![
            map_from(json!({
                "feature_id": "bore:section:0:2",
                "kind": "bore",
                "side": "id",
                "topology": "through",
                "openings": [-1, 1],
                "z0_mm": -52.4,
                "z1_mm": 0.0,
                "diameter_min_mm": 10.0,
                "diameter_max_mm": 10.0,
                "points_zr": [
                    [-52.4, r0],
                    [-35.2, r0],
                    [-35.2, r1],
                    [-1.3, r1],
                    [-1.3, r2],
                    [0.0, r2]
                ],
                "source_edges": ["e2", "e3", "e4", "e5", "e6"]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:2",
                "kind": "cylinder",
                "side": "id",
                "z0_mm": -52.4,
                "z1_mm": -35.2,
                "diameter_min_mm": 10.0,
                "diameter_max_mm": 10.0,
                "points_zr": [[-52.4, r0], [-35.2, r0]],
                "source_edges": ["e2"]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:3",
                "kind": "face",
                "side": "radial_wall",
                "points_zr": [[-35.2, r0], [-35.2, r1]],
                "source_edges": ["e3"]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:4",
                "kind": "cylinder",
                "side": "id",
                "z0_mm": -35.2,
                "z1_mm": -1.3,
                "diameter_min_mm": 21.455,
                "diameter_max_mm": 21.455,
                "points_zr": [[-35.2, r1], [-1.3, r1]],
                "source_edges": ["e4"]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:5",
                "kind": "face",
                "side": "radial_wall",
                "points_zr": [[-1.3, r1], [-1.3, r2]],
                "source_edges": ["e5"]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:6",
                "kind": "cylinder",
                "side": "id",
                "z0_mm": -1.3,
                "z1_mm": 0.0,
                "diameter_min_mm": 21.9,
                "diameter_max_mm": 21.9,
                "points_zr": [[-1.3, r2], [0.0, r2]],
                "source_edges": ["e6"]
            })),
        ];

        let (selected, blockers, hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();
        assert!(blockers.is_empty(), "expected zero blockers, got: {blockers:?}");
        let hole = hole.expect("should produce a hole plan");
        let bar = selected.get("bore").expect("should select a boring bar");
        let nose_r = q_f64(bar, "nose_radius_mm").unwrap_or(0.0);
        assert!(
            (nose_r - 0.2).abs() <= 1e-6,
            "shallow 0.2225 mm step must upgrade to an R0.2 catalogue boring bar, got nose_r={nose_r} aid={:?}",
            bar.get("assembly_id")
        );

        let (specs, corner_blockers) = crate::axial_holes::part_03::step_corner_specs(
            &features,
            &selected,
            &hole,
            &machine,
            0.4,
            false,
        )
        .unwrap();
        assert!(
            corner_blockers.is_empty(),
            "R0.2 boring bar must satisfy step_corner_specs cleanly, got: {corner_blockers:?}"
        );
        assert_eq!(specs.len(), 2, "expected corner specs for both real bore steps");

        // Verify both id_rough and id_finish cutting parameters resolve cleanly in 316L (ISO M).
        let aid = bar.get("assembly_id").and_then(Value::as_str).unwrap();
        let row = tool_rows(&machine)
            .unwrap()
            .into_iter()
            .find(|r| r.get("assembly_id").and_then(Value::as_str) == Some(aid))
            .expect("selected R0.2 bar row must exist in tool_rows");
        let rough_cd = crate::cutting_data::parameters(
            &material,
            "id_rough",
            &row,
            21.455,
            3500.0,
            3.2,
            None,
            None,
            None,
        )
        .expect("id_rough cutting_data::parameters must succeed for R0.2 bar in 316L");
        assert!(
            rough_cd["feed"].as_f64().unwrap() <= 0.10 + 1e-9,
            "R0.2 roughing feed must obey 0.5*nose_r cap: {rough_cd:?}"
        );
        let fin_cd = crate::cutting_data::parameters(
            &material,
            "id_finish",
            &row,
            21.455,
            3500.0,
            3.2,
            None,
            None,
            None,
        )
        .expect("id_finish cutting_data::parameters must succeed for R0.2 bar in 316L");
        assert!(fin_cd["feed"].as_f64().unwrap() > 0.05);

        // Negative guard: a 0.15 mm radial step (< 0.2 mm smallest R0.2 insert) must stay blocked.
        let r2_tiny = r1 + 0.15;
        let mut tiny_features = features.clone();
        tiny_features[4].insert("points_zr".to_string(), json!([[-1.3, r1], [-1.3, r2_tiny]]));
        tiny_features[5].insert("points_zr".to_string(), json!([[-1.3, r2_tiny], [0.0, r2_tiny]]));
        tiny_features[5].insert("diameter_min_mm".to_string(), json!(2.0 * r2_tiny));
        tiny_features[5].insert("diameter_max_mm".to_string(), json!(2.0 * r2_tiny));
        let (tiny_sel, _, tiny_hole) = select_hole_tools(
            &tiny_features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();
        let (_tiny_specs, tiny_blockers) = crate::axial_holes::part_03::step_corner_specs(
            &tiny_features,
            &tiny_sel,
            tiny_hole.as_ref().unwrap(),
            &machine,
            0.4,
            false,
        )
        .unwrap();
        assert!(
            !tiny_blockers.is_empty(),
            "0.15 mm radial step (< R0.2) must still block honestly with bore_corner_unreachable"
        );
    }

    #[test]
    fn pt009010_degenerate_submicron_bore_step_wall_emits_no_step_corner() {
        let features = vec![
            map_from(json!({
                "feature_id": "profile:section:0:8",
                "kind": "cylinder",
                "side": "id",
                "points_zr": [[-35.0, 6.0], [-25.0, 6.0]]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:9",
                "kind": "face",
                "side": "radial_wall",
                "points_zr": [[-25.0, 6.0], [-25.0, 6.0 + 1e-8]]
            })),
            map_from(json!({
                "feature_id": "profile:section:0:10",
                "kind": "cylinder",
                "side": "id",
                "points_zr": [[-25.0, 6.0 + 1e-8], [-10.0, 6.0 + 1e-8]]
            })),
        ];
        let hole = map_from(json!({
            "bar_faced_walls": [
                {
                    "wall_feature_id": "profile:section:0:9",
                    "z_mm": -25.0,
                    "radius_mm": 6.0 + 1e-8
                }
            ]
        }));
        let corners = step_corners(&features, &hole);
        assert!(
            corners.is_empty(),
            "sub-0.1 um degenerate bore wall must emit zero step corners, got: {corners:?}"
        );
    }

    #[test]
    fn pt010931_stepped_bore_never_requests_1mm_drill_for_full_44p2mm_length() {
        crate::init_runtime_hooks();
        let machine = load_machine(GENERIC_LATHE_ID).unwrap();
        let config = development_configuration(Some(&machine)).unwrap();
        let material = json!({"grade": "316L", "iso_group": "M"});

        // 1. PT-010931-like stepped through-bore: 44.2 mm overall with a 2.0 mm deep Ø2.0 mm
        //    bottom step under a 42.2 mm deep Ø22.755 mm entry bore. Must NEVER fail with
        //    drill_unavailable demanding Ø1.0 mm x 44.2 mm.
        let features = stepped_through_bore_features(-44.2, -42.2, 0.0, 2.0, 22.755);
        let (_selected, blockers, _hole) = select_hole_tools(
            &features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();
        assert!(
            !blockers.iter().any(|b| {
                b.get("detail").and_then(Value::as_str) == Some("drill_unavailable")
                    && b.get("values")
                        .and_then(|v| v.get("hole_depth_mm"))
                        .and_then(Value::as_f64)
                        .is_some_and(|d| d > 40.0)
            }),
            "PT-010931 stepped bore must never demand a 44.2 mm drill for a 2.0 mm step, got: {blockers:?}"
        );

        // 2. When no turret drill fits an unboreable narrow step (Ø0.8 mm x 2.0 mm under a
        //    42.2 mm deep Ø22.755 mm entry bore), drill_unavailable must report the step's
        //    actual drill-to-size diameter (0.8 mm) and step depth (2.0 mm), NOT full 44.2 mm.
        let tiny_features = stepped_through_bore_features(-44.2, -42.2, 0.0, 0.8, 22.755);
        let (_sel2, blk2, _h2) = select_hole_tools(
            &tiny_features,
            &config,
            &machine,
            &material,
            0.0,
            "standard",
            None,
            None,
            None,
        )
        .unwrap();
        let blk = blk2
            .iter()
            .find(|b| b.get("detail").and_then(Value::as_str) == Some("drill_unavailable"))
            .unwrap_or_else(|| panic!("expected drill_unavailable blocker, got: {blk2:?}"));
        let vals = blk["values"].as_object().unwrap();
        let max_d = vals["max_drill_diameter_mm"].as_f64().unwrap();
        let depth = vals["hole_depth_mm"].as_f64().unwrap();
        let total = vals["total_bore_depth_mm"].as_f64().unwrap();
        assert!(
            (max_d - 0.8).abs() < 1e-6,
            "unboreable Ø0.8 step must request Ø0.8 drill-to-size, NOT d - 1.0; got {max_d}"
        );
        assert!(
            (depth - 2.0).abs() < 1e-6,
            "stepped bore must report 2.0 mm narrow-step depth, NOT full 44.2 mm length; got {depth}"
        );
        assert!(
            (total - 44.2).abs() < 1e-6,
            "total_bore_depth_mm should preserve 44.2 mm overall bore depth; got {total}"
        );
    }
}
