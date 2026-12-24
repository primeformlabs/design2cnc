//! Qualify measured modeled threads for the existing nominal production cycles.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};

use d2cnc_classifier::boundary_extent::boundary_interval;
use d2cnc_classifier::geometry_loader::load_step_geometry_from_bytes;
use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_occ::gp::{gp_Ax2, gp_Dir, gp_Pnt};
use sc_occ::BRepAlgoAPI::BRepAlgoAPI_Common;
use sc_occ::BRepCheck::BRepCheck_Analyzer;
use sc_occ::BRepClass3d::BRepClass3d_SolidClassifier;
use sc_occ::BRepGProp::brepgprop;
use sc_occ::BRepPrimAPI::BRepPrimAPI_MakeCylinder;
use sc_occ::GProp::GProp_GProps;
use sc_occ::IFSelect::IFSelect_RetDone;
use sc_occ::STEPControl::{STEPControl_AsIs, STEPControl_Writer};
use sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain;
use sc_occ::TopAbs::{TopAbs_FACE, TopAbs_SOLID, TopAbs_State};
use sc_occ::TopExp::{topexp, TopExp_Explorer};
use sc_occ::TopTools::TopTools_IndexedMapOfShape;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{py_format, py_round, py_round0, JsonMap, PyFormatValue, ScError, ScResult, Value};

use crate::geometry_service::compare_solids;
use crate::milling_sweep::boolean;
use crate::modeled_features::{axial_reliefs, thread_termination_faces};
use crate::thread_extraction::{
    _Sections, _clean, _groups, extract_thread_configuration_for_spindle,
};
use crate::thread_geometry::detect_modeled_threads;
use crate::thread_spec::{
    metric_sizes, parse_thread_spec, worm_spec, ThreadSpec, TRAPEZOIDAL_PITCH_MM,
};
use crate::worm::{measure_worm, WormError};

pub const VERSION: &str = "modeled-thread-qualification/v1";
pub const DIAMETER_TOL_MM: f64 = 0.05;
pub const ANGLE_TOL_DEG: f64 = 1.0;
// A modeled metric flank this far from 60 degrees can become the standard profile (a part change).
pub const PROFILE_CHANGE_TOL_DEG: f64 = 10.0;
pub const PROFILE_KIND: &str = "thread_profile";
pub const PROFILE_CAPABILITY: &str = "thread_profile_standard_v1";
// worm_profile_standard_v1 (step-classifier#198, #217): a modeled ZA worm is cut as the standard DIN 3975 worm
// of its module and tip diameter; a measured profile that differs is one part change to accept.
pub const WORM_KIND: &str = "worm_profile";
pub const WORM_CAPABILITY: &str = "worm_profile_standard_v1";
pub const WORM_SIZE_TOL_MM: f64 = 0.05;

fn opt_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_f64(v: Option<&Value>) -> ScResult<f64> {
    opt_f64(v).ok_or_else(|| ScError::TypeError("expected float".to_string()))
}

fn fmt_g(v: f64) -> String {
    py_format("g", PyFormatValue::Float(v)).unwrap_or_else(|_| format!("{v}"))
}

fn prop_val<'a>(region: &'a JsonMap<String, Value>, key: &str) -> Option<&'a Value> {
    region
        .get("properties")
        .and_then(Value::as_object)
        .and_then(|p| p.get(key))
        .and_then(Value::as_object)
        .and_then(|m| m.get("value"))
}

fn prop_status<'a>(region: &'a JsonMap<String, Value>, key: &str) -> Option<&'a str> {
    region
        .get("properties")
        .and_then(Value::as_object)
        .and_then(|p| p.get(key))
        .and_then(Value::as_object)
        .and_then(|m| m.get("status"))
        .and_then(Value::as_str)
}

fn linspace_inclusive(start: f64, end: f64, num: usize) -> Vec<f64> {
    if num == 0 {
        return Vec::new();
    }
    if num == 1 {
        return vec![start];
    }
    let denom = (num - 1) as f64;
    (0..num)
        .map(|i| {
            if i == num - 1 {
                end
            } else {
                start + (end - start) * (i as f64) / denom
            }
        })
        .collect()
}

// py: lathe_cam/modeled_threads.py::_finite @ 5bd039c24edb
pub fn _finite(v: Option<&Value>) -> bool {
    opt_f64(v).is_some_and(|x| x.is_finite())
}

// py: lathe_cam/modeled_threads.py::_limits @ 113cf999e883
pub fn _limits(region: &JsonMap<String, Value>) -> Option<(f64, f64)> {
    let axis = prop_val(region, "axis").and_then(Value::as_object)?;
    let span = prop_val(region, "axial_extent_mm").and_then(Value::as_array)?;
    if axis.is_empty() || span.is_empty() {
        return None;
    }
    let orig_z = opt_f64(axis.get("origin").and_then(Value::as_array)?.get(2))?;
    let dir_z = opt_f64(axis.get("direction").and_then(Value::as_array)?.get(2))?;
    let mut vals: Vec<f64> = Vec::with_capacity(span.len());
    for z in span {
        vals.push(orig_z + dir_z * opt_f64(Some(z))?);
    }
    let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Some((py_round(lo, 6), py_round(hi, 6)))
}

// py: lathe_cam/modeled_threads.py::_crest_matches @ 1b76a539513d
pub fn _crest_matches(
    values: &JsonMap<String, Value>,
    side: &str,
    form: &str,
) -> ScResult<Vec<ThreadSpec>> {
    let major_measured = val_f64(values.get("major_diameter_mm"))?;
    let minor_measured = val_f64(values.get("minor_diameter_mm"))?;
    let pitch_measured = val_f64(values.get("pitch_mm"))?;
    let crest = if side == "od" {
        major_measured
    } else {
        minor_measured
    };
    let table: Vec<(f64, Vec<f64>)> = if form == "metric" {
        metric_sizes()
    } else {
        TRAPEZOIDAL_PITCH_MM
            .iter()
            .map(|&(d, ps)| (d, ps.to_vec()))
            .collect()
    };
    let prefix = if form == "metric" { "M" } else { "Tr" };
    let mut out = Vec::new();
    for (diameter, pitches) in table {
        for pitch in pitches {
            if (diameter - major_measured).abs() > 0.2
                || (pitch - pitch_measured).abs() > (0.002_f64).max(pitch * 0.001)
            {
                continue;
            }
            let desig = format!("{prefix}{}x{}", fmt_g(diameter), fmt_g(pitch));
            let spec = parse_thread_spec(&desig, Some(side), None)?;
            let crest_ok = if side == "od" {
                (spec.major_mm - crest).abs() <= DIAMETER_TOL_MM
            } else if form == "metric" {
                // Accept ISO 6H internal minor bores from basic D1 up to standard tap-drill (D - P).
                (diameter - major_measured).abs() <= DIAMETER_TOL_MM
                    && crest >= spec.internal_minor_mm - DIAMETER_TOL_MM
                    && crest <= diameter - pitch + DIAMETER_TOL_MM
            } else {
                (spec.internal_minor_mm - crest).abs() <= DIAMETER_TOL_MM
            };
            if crest_ok {
                out.push(spec);
            }
        }
    }
    Ok(out)
}

// py: lathe_cam/modeled_threads.py::qualify @ d05959e644bd
pub fn qualify(
    geometry: &StepGeometry,
    edges: &[JsonMap<String, Value>],
    standard_profiles: bool,
    standard_worms: bool,
) -> ScResult<JsonMap<String, Value>> {
    let mut evidence = extract_thread_configuration_for_spindle(geometry, Some(edges), None)?;
    evidence.insert(
        "scope".to_string(),
        Value::String(
            "Measured configuration only. Each region has a separate machining qualification."
                .to_string(),
        ),
    );
    let groups = _groups(edges);
    let mut caps: BTreeMap<Vec<i64>, Vec<i64>> = BTreeMap::new();
    let mut extra_bsplines: BTreeMap<Vec<i64>, Vec<i64>> = BTreeMap::new();
    let mut all_term_faces: BTreeSet<i64> = BTreeSet::new();
    for group in &groups {
        let mut fids: BTreeSet<i64> = BTreeSet::new();
        for e in group {
            if let Some(arr) = e.get("face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(fid) = v.as_i64() {
                        fids.insert(fid);
                    }
                }
            }
        }
        let key: Vec<i64> = fids.into_iter().collect();
        let extra = d2cnc_classifier::threaded_turning::modeled_thread_group_bspline_faces(
            geometry, group,
        );
        let term = thread_termination_faces(geometry, group);
        for &t in &term {
            all_term_faces.insert(t);
        }
        extra_bsplines.insert(key.clone(), extra);
        caps.insert(key, term);
    }

    let mut qualified_list: Vec<Value> = Vec::new();
    let mut limits_list: Vec<Value> = Vec::new();
    let mut part_changes_list: Vec<Value> = Vec::new();

    let mut regions_vec: Vec<JsonMap<String, Value>> = evidence
        .get("regions")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_object().cloned())
        .collect();

    for region in &mut regions_vec {
        let reg_id = region
            .get("region_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let fid = format!("modeled:{reg_id}");
        region.insert("feature_id".to_string(), Value::String(fid.clone()));
        let reg_fids: Vec<i64> = region
            .get("face_ids")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_i64)
            .collect();
        let term_ids = caps.get(&reg_fids).cloned().unwrap_or_default();
        let assoc_bsplines = extra_bsplines.get(&reg_fids).cloned().unwrap_or_default();
        region.insert(
            "thread_termination_face_ids".to_string(),
            Value::Array(term_ids.iter().map(|&i| Value::from(i)).collect()),
        );
        let fragments: Vec<i64> = region
            .get("interruption")
            .and_then(Value::as_object)
            .and_then(|intr| intr.get("fragment_face_ids"))
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(Value::as_i64)
            .collect();
        let mut src_set: BTreeSet<i64> = BTreeSet::new();
        src_set.extend(reg_fids.iter().copied());
        src_set.extend(assoc_bsplines.iter().copied());
        src_set.extend(term_ids.iter().copied());
        src_set.extend(fragments.iter().copied());
        let src_face_ids: Vec<i64> = src_set.into_iter().collect();
        region.insert(
            "source_face_ids".to_string(),
            Value::Array(src_face_ids.iter().map(|&i| Value::from(i)).collect()),
        );

        let mut values = JsonMap::new();
        for k in [
            "major_diameter_mm",
            "minor_diameter_mm",
            "pitch_mm",
            "lead_mm",
            "flank_angle_deg",
        ] {
            if _finite(prop_val(region, k)) {
                values.insert(k.to_string(), prop_val(region, k).unwrap().clone());
            }
        }

        let push_limit = |region: &mut JsonMap<String, Value>,
                          limits_list: &mut Vec<Value>,
                          values: &JsonMap<String, Value>,
                          reason: &str,
                          message: String| {
            let mut q = JsonMap::new();
            q.insert(
                "status".to_string(),
                Value::String("unsupported".to_string()),
            );
            q.insert("reason".to_string(), Value::String(reason.to_string()));
            region.insert("qualification".to_string(), Value::Object(q));
            let mut row = JsonMap::new();
            row.insert("feature_id".to_string(), Value::String(fid.clone()));
            row.insert("reason".to_string(), Value::String(reason.to_string()));
            row.insert("message".to_string(), Value::String(message));
            row.insert("values".to_string(), Value::Object(values.clone()));
            limits_list.push(Value::Object(row));
        };

        let axis = prop_val(region, "axis").and_then(Value::as_object);
        let dir_z = axis
            .and_then(|a| a.get("direction"))
            .and_then(Value::as_array)
            .and_then(|a| opt_f64(a.get(2)))
            .unwrap_or(0.0);
        let orig_x = axis
            .and_then(|a| a.get("origin"))
            .and_then(Value::as_array)
            .and_then(|a| opt_f64(a.first()))
            .unwrap_or(f64::INFINITY);
        let orig_y = axis
            .and_then(|a| a.get("origin"))
            .and_then(Value::as_array)
            .and_then(|a| opt_f64(a.get(1)))
            .unwrap_or(f64::INFINITY);
        if dir_z.abs() < 1.0 - 1e-7 || sc_py::py_hypot(orig_x, orig_y) > 1e-5 {
            push_limit(
                region,
                &mut limits_list,
                &values,
                "modeled_thread_off_axis",
                "The modeled thread is not on the spindle axis. It needs a secondary thread operation."
                    .to_string(),
            );
            continue;
        }

        let required = [
            "side",
            "major_diameter_mm",
            "minor_diameter_mm",
            "pitch_mm",
            "starts",
            "handedness",
            "flank_angle_deg",
            "axial_extent_mm",
        ];
        let missing: Vec<&str> = required
            .iter()
            .copied()
            .filter(|&k| {
                matches!(prop_val(region, k), None | Some(Value::Null))
                    || prop_status(region, k) != Some("measured")
            })
            .collect();
        if !missing.is_empty() {
            let worm = _worm(geometry, region)?;
            if let Some(w) = worm {
                _qualify_worm(
                    region,
                    w,
                    &mut qualified_list,
                    &mut limits_list,
                    &mut part_changes_list,
                    &mut values,
                    standard_worms,
                )?;
            } else {
                push_limit(
                    region,
                    &mut limits_list,
                    &values,
                    "modeled_thread_measurement_unresolved",
                    format!(
                        "The modeled thread measurements are unresolved: {}.",
                        missing.join(", ")
                    ),
                );
            }
            continue;
        }

        let axial_profile = region
            .get("properties")
            .and_then(Value::as_object)
            .and_then(|p| p.get("flank_angle_deg"))
            .and_then(Value::as_object)
            .and_then(|f| f.get("evidence"))
            .and_then(Value::as_object)
            .and_then(|ev| ev.get("axial_profile"))
            .and_then(Value::as_object)
            .cloned();
        if axial_profile.is_some() {
            let worm = _worm(geometry, region)?;
            if let Some(w) = worm {
                _qualify_worm(
                    region,
                    w,
                    &mut qualified_list,
                    &mut limits_list,
                    &mut part_changes_list,
                    &mut values,
                    standard_worms,
                )?;
                continue;
            }
        }

        let starts_val = prop_val(region, "starts").cloned();
        if starts_val.as_ref().and_then(Value::as_i64) != Some(1) {
            if let Some(sv) = starts_val {
                values.insert("starts_count".to_string(), sv);
            }
            push_limit(
                region,
                &mut limits_list,
                &values,
                "modeled_thread_starts_unsupported",
                "The production thread cycle supports one start. This modeled thread has a different start count."
                    .to_string(),
            );
            continue;
        }

        let raw_side = prop_val(region, "side").and_then(Value::as_str);
        let raw_hand = prop_val(region, "handedness").and_then(Value::as_str);
        let (Some(raw_side), Some(hand)) = (
            raw_side.filter(|&s| s == "external" || s == "internal"),
            raw_hand.filter(|&h| h == "left" || h == "right"),
        ) else {
            push_limit(
                region,
                &mut limits_list,
                &values,
                "modeled_thread_side_or_hand_unresolved",
                "The modeled thread side or hand is unresolved.".to_string(),
            );
            continue;
        };
        let hand = hand.to_string();
        let side = if raw_side == "external" { "od" } else { "id" };
        let angle = val_f64(prop_val(region, "flank_angle_deg"))?;
        let mut profile_change = (angle - 60.0).abs().min((angle - 30.0).abs()) > ANGLE_TOL_DEG;
        let candidates: Vec<ThreadSpec>;

        if profile_change {
            let form = if (angle.abs() - 60.0).abs() <= PROFILE_CHANGE_TOL_DEG {
                Some("metric")
            } else if (angle.abs() - 30.0).abs() <= PROFILE_CHANGE_TOL_DEG {
                Some("trapezoidal")
            } else {
                None
            };
            candidates = match (standard_profiles, form) {
                (true, Some(f)) => _crest_matches(&values, side, f)?,
                _ => Vec::new(),
            };
            if candidates.len() != 1 {
                let msg = if angle < 0.0 {
                    format!(
                        "The modeled thread flanks are undercut (included angle {angle:.3} degrees): the groove is wider at the root than at the crest. A lathe cannot cut it as modeled."
                    )
                } else {
                    format!(
                        "The modeled thread flank angle is {angle:.3} degrees. Supported basic profiles require 60 or 30 degrees."
                    )
                };
                push_limit(
                    region,
                    &mut limits_list,
                    &values,
                    "modeled_thread_flank_angle_mismatch",
                    msg,
                );
                continue;
            }
            if form == Some("trapezoidal") && side == "id" {
                push_limit(
                    region,
                    &mut limits_list,
                    &values,
                    "modeled_thread_internal_tr_unsupported",
                    "The production cycle does not support an internal trapezoidal thread."
                        .to_string(),
                );
                continue;
            }
        } else {
            let form = if (angle - 60.0).abs() <= ANGLE_TOL_DEG {
                "metric"
            } else {
                "trapezoidal"
            };
            if form == "trapezoidal" && side == "id" {
                push_limit(
                    region,
                    &mut limits_list,
                    &values,
                    "modeled_thread_internal_tr_unsupported",
                    "The production cycle does not support an internal trapezoidal thread."
                        .to_string(),
                );
                continue;
            }
            let major_m = val_f64(prop_val(region, "major_diameter_mm"))?;
            let minor_m = val_f64(prop_val(region, "minor_diameter_mm"))?;
            let pitch_m = val_f64(prop_val(region, "pitch_mm"))?;
            let table: Vec<(f64, Vec<f64>)> = if form == "metric" {
                metric_sizes()
            } else {
                TRAPEZOIDAL_PITCH_MM
                    .iter()
                    .map(|&(d, ps)| (d, ps.to_vec()))
                    .collect()
            };
            let prefix = if form == "metric" { "M" } else { "Tr" };
            let mut found = Vec::new();
            for (diameter, pitches) in table {
                for pitch in pitches {
                    if (diameter - major_m).abs() > 0.2
                        || (pitch - pitch_m).abs() > (0.002_f64).max(pitch * 0.001)
                    {
                        continue;
                    }
                    let desig = format!("{prefix}{}x{}", fmt_g(diameter), fmt_g(pitch));
                    let spec = parse_thread_spec(&desig, Some(side), None)?;
                    if (diameter - major_m).abs() <= DIAMETER_TOL_MM
                        && (spec.minor_mm() - minor_m).abs() <= DIAMETER_TOL_MM
                    {
                        found.push(spec);
                    }
                }
            }
            if found.len() != 1 && form == "metric" && standard_profiles {
                found = _crest_matches(&values, side, "metric")?;
                profile_change = found.len() == 1;
            }
            candidates = found;
            if candidates.len() != 1 {
                push_limit(
                    region,
                    &mut limits_list,
                    &values,
                    "modeled_thread_basic_profile_mismatch",
                    "The measured diameters and pitch do not identify one supported basic thread profile. No thread standard is assigned."
                        .to_string(),
                );
                continue;
            }
        }

        let spec = &candidates[0];
        let Some(bounds) = _limits(region) else {
            push_limit(
                region,
                &mut limits_list,
                &values,
                "modeled_thread_extent_unresolved",
                "The modeled thread has no supported axial extent.".to_string(),
            );
            continue;
        };
        if bounds.1 - bounds.0 <= spec.pitch_mm {
            push_limit(
                region,
                &mut limits_list,
                &values,
                "modeled_thread_extent_unresolved",
                "The modeled thread has no supported axial extent.".to_string(),
            );
            continue;
        }

        let group = groups
            .iter()
            .find(|g| {
                let mut fset: BTreeSet<i64> = BTreeSet::new();
                for e in *g {
                    if let Some(arr) = e.get("face_ids").and_then(Value::as_array) {
                        for v in arr {
                            if let Some(id) = v.as_i64() {
                                fset.insert(id);
                            }
                        }
                    }
                }
                let sorted: Vec<i64> = fset.into_iter().collect();
                sorted == reg_fids
            })
            .ok_or_else(|| ScError::StopIteration("matching group not found".to_string()))?;

        let (residual, flank_error, interior) = if let Some(ref ax) = axial_profile {
            let smr = val_f64(ax.get("screw_motion_residual_mm"))?;
            let gws = val_f64(ax.get("groove_width_spread_mm"))?;
            let half_angles = ax
                .get("half_angles_deg")
                .and_then(Value::as_array)
                .ok_or_else(|| ScError::KeyError("half_angles_deg".to_string()))?;
            let mut fe = 0.0_f64;
            for h in half_angles {
                fe = fe.max((val_f64(Some(h))? - angle / 2.0).abs());
            }
            let interior_val = ax
                .get("interior_mm")
                .cloned()
                .ok_or_else(|| ScError::KeyError("interior_mm".to_string()))?;
            (smr.max(gws), fe, interior_val)
        } else {
            let target_angle = if profile_change {
                angle
            } else {
                spec.profile_angle_deg
            };
            match _check_constant_profile(geometry, group, region, target_angle) {
                Ok((r, fe, inter)) => (
                    r,
                    fe,
                    Value::Array(vec![Value::from(inter[0]), Value::from(inter[1])]),
                ),
                Err(exc) => {
                    push_limit(
                        region,
                        &mut limits_list,
                        &values,
                        "modeled_thread_profile_varies",
                        exc.message().to_string(),
                    );
                    continue;
                }
            }
        };

        if flank_error > ANGLE_TOL_DEG {
            values.insert("flank_deviation_deg".to_string(), Value::from(flank_error));
            push_limit(
                region,
                &mut limits_list,
                &values,
                "modeled_thread_asymmetric_flanks",
                "The individual thread flanks do not match the symmetric basic profile."
                    .to_string(),
            );
            continue;
        }

        let lead_val = prop_val(region, "lead_mm").cloned().unwrap_or(Value::Null);
        let mut qual = JsonMap::new();
        qual.insert(
            "status".to_string(),
            Value::String(
                if profile_change {
                    "standard_profile_change"
                } else {
                    "geometry_match"
                }
                .to_string(),
            ),
        );
        qual.insert(
            "designation".to_string(),
            Value::String(spec.designation.clone()),
        );
        qual.insert("form".to_string(), Value::String(spec.form.clone()));
        qual.insert("side".to_string(), Value::String(side.to_string()));
        qual.insert("hand".to_string(), Value::String(hand.clone()));
        qual.insert(
            "axial_range_mm".to_string(),
            Value::Array(vec![Value::from(bounds.0), Value::from(bounds.1)]),
        );
        qual.insert("tolerance_class".to_string(), Value::Null);
        qual.insert(
            "axial_profile_residual_mm".to_string(),
            Value::from(residual),
        );
        qual.insert(
            "individual_flank_deviation_deg".to_string(),
            Value::from(flank_error),
        );
        qual.insert("profile_end_exclusion_mm".to_string(), lead_val);
        qual.insert("profile_interior_mm".to_string(), interior);
        qual.insert(
            "scope".to_string(),
            Value::String(
                "Measured basic profile. The production cycle retains nominal revolved replay; helical form remains unchecked."
                    .to_string(),
            ),
        );

        let mut qualified = JsonMap::new();
        qualified.insert("feature_id".to_string(), Value::String(fid.clone()));
        qualified.insert("spec".to_string(), Value::Object(spec.to_dict()));
        qualified.insert("side".to_string(), Value::String(side.to_string()));
        qualified.insert("hand".to_string(), Value::String(hand));
        qualified.insert("z_from_mm".to_string(), Value::from(bounds.1));
        qualified.insert("z_to_mm".to_string(), Value::from(bounds.0));
        qualified.insert(
            "source_face_ids".to_string(),
            Value::Array(src_face_ids.iter().map(|&i| Value::from(i)).collect()),
        );

        if let Some(intr_fids) = region
            .get("interruption")
            .and_then(Value::as_object)
            .and_then(|intr| intr.get("interruption_face_ids"))
            .and_then(Value::as_array)
        {
            qualified.insert(
                "interruption_face_ids".to_string(),
                Value::Array(intr_fids.clone()),
            );
            qual.insert(
                "interruption_face_ids".to_string(),
                Value::Array(intr_fids.clone()),
            );
        }

        if profile_change {
            qual.insert(
                "part_change".to_string(),
                Value::String(PROFILE_KIND.to_string()),
            );
            let form_label = if spec.form == "metric" {
                "Standard ISO metric"
            } else {
                "Standard ISO 2904 trapezoidal"
            };
            qual.insert(
                "scope".to_string(),
                Value::String(format!(
                    "{form_label} profile in place of the measured flank angle or depth: a part change to accept. The production cycle retains nominal revolved replay; helical form remains unchecked."
                )),
            );
            qualified.insert(
                "part_change".to_string(),
                Value::String(PROFILE_KIND.to_string()),
            );
            qualified.insert(
                "measured_major_mm".to_string(),
                values
                    .get("major_diameter_mm")
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            qualified.insert(
                "measured_minor_mm".to_string(),
                values
                    .get("minor_diameter_mm")
                    .cloned()
                    .unwrap_or(Value::Null),
            );
            region.insert("qualification".to_string(), Value::Object(qual));
            part_changes_list.push(Value::Object(profile_change_row(
                region, spec, side, bounds,
            )?));
        } else {
            region.insert("qualification".to_string(), Value::Object(qual));
        }
        qualified_list.push(Value::Object(qualified));
    }

    evidence.insert(
        "regions".to_string(),
        Value::Array(regions_vec.into_iter().map(Value::Object).collect()),
    );
    let mut report = JsonMap::new();
    report.insert("version".to_string(), Value::String(VERSION.to_string()));
    report.insert("threads".to_string(), Value::Object(evidence));
    report.insert(
        "thread_termination_face_ids".to_string(),
        Value::Array(all_term_faces.into_iter().map(Value::from).collect()),
    );
    report.insert(
        "reliefs".to_string(),
        Value::Array(
            axial_reliefs(geometry, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0))
                .into_iter()
                .map(Value::Object)
                .collect(),
        ),
    );
    report.insert("part_change_approved".to_string(), Value::Bool(false));
    report.insert("qualified".to_string(), Value::Array(qualified_list));
    report.insert("limits".to_string(), Value::Array(limits_list));
    report.insert("part_changes".to_string(), Value::Array(part_changes_list));
    Ok(report)
}

// py: lathe_cam/modeled_threads.py::_worm @ cac100004c91
pub fn _worm(
    geometry: &StepGeometry,
    region: &mut JsonMap<String, Value>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    match measure_worm(geometry, region) {
        Ok(w) => Ok(Some(w)),
        Err(WormError::NotAWorm(exc)) => {
            let mut check = JsonMap::new();
            check.insert("reason".to_string(), Value::String(exc.reason));
            check.insert("message".to_string(), Value::String(exc.message));
            region.insert("worm_check".to_string(), Value::Object(check));
            Ok(None)
        }
        Err(WormError::Sc(e)) => Err(e),
    }
}

// py: lathe_cam/modeled_threads.py::_qualify_worm @ e13cd97258c7
#[allow(clippy::too_many_arguments)]
pub fn _qualify_worm(
    region: &mut JsonMap<String, Value>,
    worm: JsonMap<String, Value>,
    qualified_list: &mut Vec<Value>,
    limits_list: &mut Vec<Value>,
    part_changes_list: &mut Vec<Value>,
    values: &mut JsonMap<String, Value>,
    standard_worms: bool,
) -> ScResult<()> {
    region.insert("worm".to_string(), Value::Object(worm.clone()));
    for k in [
        "module_mm",
        "lead_mm",
        "starts",
        "tip_diameter_mm",
        "root_diameter_mm",
        "pitch_diameter_mm",
        "axial_flank_angle_deg",
        "length_mm",
    ] {
        if let Some(v) = worm.get(k) {
            values.insert(k.to_string(), v.clone());
        }
    }

    let fid = region
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let starts = worm.get("starts").and_then(Value::as_i64).unwrap_or(0);
    if starts != 1 {
        values.insert("starts_count".to_string(), Value::from(starts));
        let mut q = JsonMap::new();
        q.insert(
            "status".to_string(),
            Value::String("unsupported".to_string()),
        );
        q.insert(
            "reason".to_string(),
            Value::String("modeled_thread_starts_unsupported".to_string()),
        );
        region.insert("qualification".to_string(), Value::Object(q));
        let mut row = JsonMap::new();
        row.insert("feature_id".to_string(), Value::String(fid));
        row.insert(
            "reason".to_string(),
            Value::String("modeled_thread_starts_unsupported".to_string()),
        );
        row.insert(
            "message".to_string(),
            Value::String(
                "The production thread cycle supports one start. This worm has a different start count."
                    .to_string(),
            ),
        );
        row.insert("values".to_string(), Value::Object(values.clone()));
        limits_list.push(Value::Object(row));
        return Ok(());
    }

    let module_mm = val_f64(worm.get("module_mm"))?;
    let tip_dia = val_f64(worm.get("tip_diameter_mm"))?;
    let root_dia = val_f64(worm.get("root_diameter_mm"))?;
    let axial_flank = val_f64(worm.get("axial_flank_angle_deg"))?;
    let tooth_thick = opt_f64(worm.get("axial_tooth_thickness_mm"));
    let spec = worm_spec(module_mm, tip_dia, "od")?;
    let thickness = PI * module_mm / 2.0;

    let mut differences: BTreeSet<&str> = BTreeSet::new();
    if (axial_flank - spec.profile_angle_deg / 2.0).abs() > ANGLE_TOL_DEG {
        differences.insert("axial_flank_angle_deg");
    }
    if (root_dia - spec.external_minor_mm).abs() > WORM_SIZE_TOL_MM {
        differences.insert("root_diameter_mm");
    }
    if tooth_thick.is_none_or(|t| (t - thickness).abs() > WORM_SIZE_TOL_MM) {
        differences.insert("axial_tooth_thickness_mm");
    }

    if !differences.is_empty() && !standard_worms {
        let diff_str = differences.into_iter().collect::<Vec<_>>().join(", ");
        let mut q = JsonMap::new();
        q.insert(
            "status".to_string(),
            Value::String("unsupported".to_string()),
        );
        q.insert(
            "reason".to_string(),
            Value::String("worm_profile_not_standard".to_string()),
        );
        region.insert("qualification".to_string(), Value::Object(q));
        let mut row = JsonMap::new();
        row.insert("feature_id".to_string(), Value::String(fid));
        row.insert(
            "reason".to_string(),
            Value::String("worm_profile_not_standard".to_string()),
        );
        row.insert(
            "message".to_string(),
            Value::String(format!(
                "The modeled worm differs from the standard ZA worm {}: {diff_str}.",
                spec.designation
            )),
        );
        row.insert("values".to_string(), Value::Object(values.clone()));
        limits_list.push(Value::Object(row));
        return Ok(());
    }

    let z_from = val_f64(worm.get("z_from_mm"))?;
    let z_to = val_f64(worm.get("z_to_mm"))?;
    let hand = worm
        .get("hand")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let has_diff = !differences.is_empty();
    let src_fids = region
        .get("source_face_ids")
        .cloned()
        .unwrap_or_else(|| Value::Array(Vec::new()));

    let mut qual = JsonMap::new();
    qual.insert(
        "status".to_string(),
        Value::String(
            if has_diff {
                "standard_profile_change"
            } else {
                "geometry_match"
            }
            .to_string(),
        ),
    );
    qual.insert(
        "designation".to_string(),
        Value::String(spec.designation.clone()),
    );
    qual.insert("form".to_string(), Value::String(spec.form.clone()));
    qual.insert("side".to_string(), Value::String("od".to_string()));
    qual.insert("hand".to_string(), Value::String(hand.clone()));
    qual.insert(
        "axial_range_mm".to_string(),
        Value::Array(vec![Value::from(z_from), Value::from(z_to)]),
    );
    qual.insert("tolerance_class".to_string(), Value::Null);
    qual.insert(
        "scope".to_string(),
        Value::String(format!(
            "Standard ZA worm (DIN 3975) of the measured module and tip diameter{} The production cycle retains nominal revolved replay; helical form remains unchecked.",
            if has_diff {
                " in place of the measured profile: a part change to accept."
            } else {
                "."
            }
        )),
    );

    let mut qualified = JsonMap::new();
    qualified.insert("feature_id".to_string(), Value::String(fid.clone()));
    qualified.insert("spec".to_string(), Value::Object(spec.to_dict()));
    qualified.insert("side".to_string(), Value::String("od".to_string()));
    qualified.insert("hand".to_string(), Value::String(hand.clone()));
    qualified.insert("z_from_mm".to_string(), Value::from(z_to));
    qualified.insert("z_to_mm".to_string(), Value::from(z_from));
    qualified.insert("source_face_ids".to_string(), src_fids.clone());
    qualified.insert("measured_major_mm".to_string(), Value::from(tip_dia));
    qualified.insert("measured_minor_mm".to_string(), Value::from(root_dia));
    qualified.insert("worm".to_string(), Value::Object(worm.clone()));

    if has_diff {
        qual.insert(
            "part_change".to_string(),
            Value::String(WORM_KIND.to_string()),
        );
        qualified.insert(
            "part_change".to_string(),
            Value::String(WORM_KIND.to_string()),
        );
        let mut pc = JsonMap::new();
        pc.insert("kind".to_string(), Value::String(WORM_KIND.to_string()));
        pc.insert("feature_id".to_string(), Value::String(fid.clone()));
        pc.insert(
            "source_feature_ids".to_string(),
            Value::Array(vec![Value::String(fid)]),
        );
        pc.insert(
            "designation".to_string(),
            Value::String(spec.designation.clone()),
        );
        pc.insert("form".to_string(), Value::String("worm".to_string()));
        pc.insert("side".to_string(), Value::String("od".to_string()));
        pc.insert("hand".to_string(), Value::String(hand));
        pc.insert("module_mm".to_string(), Value::from(module_mm));
        pc.insert(
            "lead_mm".to_string(),
            Value::from(py_round(spec.pitch_mm, 6)),
        );
        pc.insert("starts".to_string(), Value::from(1_i64));
        pc.insert(
            "measured_axial_flank_angle_deg".to_string(),
            Value::from(axial_flank),
        );
        pc.insert(
            "standard_axial_flank_angle_deg".to_string(),
            Value::from(spec.profile_angle_deg / 2.0),
        );
        pc.insert("measured_tip_diameter_mm".to_string(), Value::from(tip_dia));
        pc.insert(
            "standard_tip_diameter_mm".to_string(),
            Value::from(spec.major_mm),
        );
        pc.insert(
            "measured_root_diameter_mm".to_string(),
            Value::from(root_dia),
        );
        pc.insert(
            "standard_root_diameter_mm".to_string(),
            Value::from(py_round(spec.external_minor_mm, 6)),
        );
        pc.insert(
            "measured_axial_tooth_thickness_mm".to_string(),
            worm.get("axial_tooth_thickness_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        pc.insert(
            "standard_axial_tooth_thickness_mm".to_string(),
            Value::from(py_round(thickness, 6)),
        );
        pc.insert(
            "pitch_diameter_mm".to_string(),
            Value::from(spec.pitch_diameter_mm),
        );
        pc.insert("z_from_mm".to_string(), Value::from(z_from));
        pc.insert("z_to_mm".to_string(), Value::from(z_to));
        pc.insert("face_ids".to_string(), src_fids);
        pc.insert("edge_ids".to_string(), Value::Array(Vec::new()));
        part_changes_list.push(Value::Object(pc));
    }

    region.insert("qualification".to_string(), Value::Object(qual));
    qualified_list.push(Value::Object(qualified));
    Ok(())
}

// py: lathe_cam/modeled_threads.py::profile_change_row @ 036162aa8500
pub fn profile_change_row(
    region: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    side: &str,
    bounds: (f64, f64),
) -> ScResult<JsonMap<String, Value>> {
    let fid = region
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let flank_angle = val_f64(prop_val(region, "flank_angle_deg"))?;
    let major_d = val_f64(prop_val(region, "major_diameter_mm"))?;
    let minor_d = val_f64(prop_val(region, "minor_diameter_mm"))?;
    let hand = prop_val(region, "handedness")
        .cloned()
        .unwrap_or(Value::Null);
    let src_fids = region
        .get("source_face_ids")
        .cloned()
        .unwrap_or_else(|| Value::Array(Vec::new()));

    let mut out = JsonMap::new();
    out.insert("kind".to_string(), Value::String(PROFILE_KIND.to_string()));
    out.insert("feature_id".to_string(), Value::String(fid.clone()));
    out.insert(
        "source_feature_ids".to_string(),
        Value::Array(vec![Value::String(fid)]),
    );
    out.insert(
        "designation".to_string(),
        Value::String(spec.designation.clone()),
    );
    out.insert("form".to_string(), Value::String(spec.form.clone()));
    out.insert("side".to_string(), Value::String(side.to_string()));
    out.insert("hand".to_string(), hand);
    out.insert("pitch_mm".to_string(), Value::from(spec.pitch_mm));
    out.insert(
        "measured_flank_angle_deg".to_string(),
        Value::from(py_round(flank_angle, 6)),
    );
    out.insert(
        "standard_flank_angle_deg".to_string(),
        Value::from(spec.profile_angle_deg),
    );
    out.insert(
        "measured_flank_undercut".to_string(),
        Value::Bool(flank_angle < 0.0),
    );
    out.insert(
        "measured_major_diameter_mm".to_string(),
        Value::from(py_round(major_d, 6)),
    );
    out.insert(
        "standard_major_diameter_mm".to_string(),
        Value::from(spec.major_mm),
    );
    out.insert(
        "measured_minor_diameter_mm".to_string(),
        Value::from(py_round(minor_d, 6)),
    );
    out.insert(
        "standard_minor_diameter_mm".to_string(),
        Value::from(py_round(spec.minor_mm(), 6)),
    );
    out.insert("z_from_mm".to_string(), Value::from(bounds.0));
    out.insert("z_to_mm".to_string(), Value::from(bounds.1));
    out.insert("face_ids".to_string(), src_fids);
    out.insert("edge_ids".to_string(), Value::Array(Vec::new()));
    Ok(out)
}

// py: lathe_cam/modeled_threads.py::_check_constant_profile @ 0529ca4eb4bf
pub fn _check_constant_profile(
    geometry: &StepGeometry,
    group: &[JsonMap<String, Value>],
    region: &JsonMap<String, Value>,
    profile_angle_deg: f64,
) -> ScResult<(f64, f64, [f64; 2])> {
    let mut sampler = _Sections::__init__(geometry, group)?;
    let ext = prop_val(region, "axial_extent_mm")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("axial_extent_mm".to_string()))?;
    let lo = val_f64(ext.first())?;
    let hi = val_f64(ext.get(1))?;
    let mut centre = (lo + hi) / 2.0;

    let mut lead_sum = 0.0_f64;
    for e in group {
        lead_sum += val_f64(e.get("signed_lead_mm"))?;
    }
    let signed_lead = lead_sum / (group.len() as f64);

    let mut residual = 0.0_f64;
    let mut flank_errors: Vec<f64> = Vec::new();
    let inner = val_f64(prop_val(region, "minor_diameter_mm"))? / 2.0;
    let outer = val_f64(prop_val(region, "major_diameter_mm"))? / 2.0;
    let mut start = lo + sampler.lead;
    let mut end = hi - sampler.lead;

    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let axis = prop_val(region, "axis")
        .and_then(Value::as_object)
        .ok_or_else(|| ScError::KeyError("axis".to_string()))?;
    let orig_arr = axis
        .get("origin")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("origin".to_string()))?;
    let dir_arr = axis
        .get("direction")
        .and_then(Value::as_array)
        .ok_or_else(|| ScError::KeyError("direction".to_string()))?;
    let axis_dir = (
        val_f64(dir_arr.first())?,
        val_f64(dir_arr.get(1))?,
        val_f64(dir_arr.get(2))?,
    );
    let base = val_f64(orig_arr.first())? * axis_dir.0
        + val_f64(orig_arr.get(1))? * axis_dir.1
        + val_f64(orig_arr.get(2))? * axis_dir.2;

    if let Some(caps) = region
        .get("thread_termination_face_ids")
        .and_then(Value::as_array)
    {
        for cap_val in caps {
            let cap = cap_val
                .as_i64()
                .ok_or_else(|| ScError::TypeError("cap face id must be int".to_string()))?;
            let face = faces
                .get(&cap)
                .copied()
                .ok_or_else(|| ScError::KeyError(cap.to_string()))?;
            let Some(raw_span) = boundary_interval(geometry, axis_dir, Some(face)) else {
                return Err(ScError::ValueError(
                    "The thread termination face has no measured axial extent.".to_string(),
                ));
            };
            let span = (raw_span.0 - base, raw_span.1 - base);
            if (span.0 + span.1) / 2.0 > centre {
                end = end.min(span.0 - sampler.lead);
            } else {
                start = start.max(span.1 + sampler.lead);
            }
        }
    }

    if end - start < sampler.lead / 2.0 {
        return Err(ScError::ValueError(
            "The thread has less than half a lead of complete interior between its termination faces."
                .to_string(),
        ));
    }
    centre = (start + end) / 2.0;
    let mut stations = linspace_inclusive(start, end, 13);

    if let Some(excl_arr) = region
        .get("interruption")
        .and_then(Value::as_object)
        .and_then(|intr| intr.get("interruption_ranges_mm"))
        .and_then(Value::as_array)
    {
        if !excl_arr.is_empty() {
            let mut excluded: Vec<[f64; 2]> = Vec::with_capacity(excl_arr.len());
            for item in excl_arr {
                let pair = item
                    .as_array()
                    .ok_or_else(|| ScError::TypeError("expected range pair".to_string()))?;
                excluded.push([val_f64(pair.first())?, val_f64(pair.get(1))?]);
            }
            let parts = _clean(start, end, &excluded);
            if parts.is_empty() || parts[0][1] - parts[0][0] < sampler.lead / 2.0 {
                return Err(ScError::ValueError(
                    "The interrupted thread has less than half a lead of complete interior."
                        .to_string(),
                ));
            }
            centre = (parts[0][0] + parts[0][1]) / 2.0;
            stations.clear();
            for [a, b] in parts {
                let count = py_round0(13.0 * (b - a) / (end - start))?.max(2) as usize;
                stations.extend(linspace_inclusive(a, b, count));
            }
        }
    }

    for &z in &stations {
        for idx in 0..32 {
            let theta = 0.137 + 2.0 * PI * (idx as f64) / 32.0;
            let hit = sampler.at(z, theta)?;
            let ref_hit = sampler.at(centre, theta - 2.0 * PI * (z - centre) / signed_lead)?;
            let (Some(hit), Some(ref_hit)) = (hit, ref_hit) else {
                return Err(ScError::ValueError(
                    "The thread profile has an ambiguous intersection within its measured interior."
                        .to_string(),
                ));
            };
            residual = residual.max((hit.0 - ref_hit.0).abs());
            if inner + 0.15 * (outer - inner) < hit.0 && hit.0 < outer - 0.15 * (outer - inner) {
                flank_errors.push(
                    (hit.1.abs().atan().to_degrees() - (90.0 - profile_angle_deg / 2.0)).abs(),
                );
            }
        }
    }
    if residual > 0.02 {
        return Err(ScError::ValueError(format!(
            "The interior thread profile changes along its axis. The radial difference is {residual:.4} mm."
        )));
    }
    if flank_errors.is_empty() {
        return Err(ScError::ValueError(
            "The interior thread flanks have no independent section measurements.".to_string(),
        ));
    }
    let max_fe = flank_errors
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    Ok((residual, max_fe, [py_round(start, 6), py_round(end, 6)]))
}

// py: lathe_cam/modeled_threads.py::preparation_geometry @ ba9f1d3bad57
pub fn preparation_geometry(
    geometry: &StepGeometry,
    qualified: &[JsonMap<String, Value>],
) -> ScResult<StepGeometry> {
    if qualified.is_empty() {
        return Err(ScError::ValueError(
            "No modeled thread qualifies for a pre-thread target.".to_string(),
        ));
    }
    let geom_shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut shape = _solid(geom_shape)?;
    let mut bands: Option<TopoDS_Shape> = None;

    let z_dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let cylinder = |radius: f64, lo: f64, hi: f64| -> ScResult<TopoDS_Shape> {
        let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, lo), &z_dir)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut mk = BRepPrimAPI_MakeCylinder::new(&ax2, radius, hi - lo)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        mk.Shape().map_err(|e| ScError::RuntimeError(e.to_string()))
    };

    for q in qualified {
        let designation = q
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
        let side = q
            .get("side")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("side".to_string()))?;
        let spec = parse_thread_spec(designation, Some(side), None)?;
        let lo = val_f64(q.get("z_to_mm"))?;
        let hi = val_f64(q.get("z_from_mm"))?;
        let meas_minor = opt_f64(q.get("measured_minor_mm")).unwrap_or(f64::INFINITY);
        let meas_major = opt_f64(q.get("measured_major_mm")).unwrap_or(0.0);
        let inner = spec.minor_mm().min(spec.major_mm).min(meas_minor) / 2.0 - 0.06;
        let outer = spec.major_mm.max(meas_major) / 2.0 + 0.06;

        let band = boolean(
            "cut",
            &cylinder(outer, lo, hi)?,
            &cylinder(inner.max(0.001), lo, hi)?,
        )?;
        bands = match bands {
            None => Some(band.clone()),
            Some(prev) => Some(boolean("fuse", &prev, &band)?),
        };
        _check_band_faces(geometry, &band, q, &spec, lo, hi)?;
        shape = boolean("cut", &shape, &band)?;
        let fill = if side == "od" {
            boolean(
                "cut",
                &cylinder(spec.major_mm / 2.0, lo, hi)?,
                &cylinder((inner - 0.02).max(0.001), lo, hi)?,
            )?
        } else {
            boolean(
                "cut",
                &cylinder(outer + 0.02, lo, hi)?,
                &cylinder(spec.internal_minor_mm / 2.0, lo, hi)?,
            )?
        };
        shape = boolean("fuse", &shape, &fill)?;
    }

    for q in qualified {
        for plug in _interruption_plugs(geometry, q)? {
            shape = boolean("fuse", &shape, &plug)?;
            bands = match bands {
                None => Some(plug),
                Some(prev) => Some(boolean("fuse", &prev, &plug)?),
            };
        }
    }

    let bands_shape = bands.unwrap();
    let orig_solid = _solid(geom_shape)?;
    let orig_outside = boolean("cut", &orig_solid, &bands_shape)?;
    let prep_outside = boolean("cut", &shape, &bands_shape)?;
    let outside = compare_solids(Some(&orig_outside), Some(&prep_outside), None);
    let valid = BRepCheck_Analyzer::new(&shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?
        .IsValid();
    if outside.status != "ok" || !valid {
        return Err(ScError::ValueError(
            "The pre-thread target changes material outside the measured thread bands.".to_string(),
        ));
    }

    let mut unify = ShapeUpgrade_UnifySameDomain::new(&shape, true, true, false)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    unify
        .Build()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    shape = unify
        .Shape()
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    let target = {
        let mut writer = STEPControl_Writer::new();
        writer
            .Transfer(&shape, STEPControl_AsIs)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let bytes = writer
            .write_to_bytes("preparation.step")
            .map_err(|_| ScError::ValueError("The pre-thread target export failed.".to_string()))?;
        load_step_geometry_from_bytes(&bytes, "preparation.step", None)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?
    };

    if target.body_count != 1 {
        return Err(ScError::ValueError(
            "The pre-thread target is not one solid.".to_string(),
        ));
    }
    if !detect_modeled_threads(&target, false)?.is_empty() {
        return Err(ScError::ValueError(
            "The pre-thread target retains unresolved helical faces.".to_string(),
        ));
    }
    Ok(target)
}

// py: lathe_cam/modeled_threads.py::_solid @ 74891e5ff624
pub fn _solid(shape: &TopoDS_Shape) -> ScResult<TopoDS_Shape> {
    let mut explorer = TopExp_Explorer::new(shape, TopAbs_SOLID)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut solids: Vec<TopoDS_Shape> = Vec::new();
    while explorer.More() {
        solids.push(
            explorer
                .Current()
                .map_err(|e| ScError::RuntimeError(e.to_string()))?,
        );
        explorer.Next();
    }
    if solids.len() == 1 {
        Ok(solids.remove(0))
    } else {
        Ok(shape.clone())
    }
}

// py: lathe_cam/modeled_threads.py::_interruption_plugs @ a92ed1f49efc
pub fn _interruption_plugs(
    geometry: &StepGeometry,
    q: &JsonMap<String, Value>,
) -> ScResult<Vec<TopoDS_Shape>> {
    let intr_fids: Vec<i64> = q
        .get("interruption_face_ids")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .collect();
    let side = q.get("side").and_then(Value::as_str).unwrap_or("");
    if intr_fids.is_empty() || side != "od" {
        return Ok(Vec::new());
    }
    let geom_shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let designation = q
        .get("spec")
        .and_then(Value::as_object)
        .and_then(|s| s.get("designation"))
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
    let spec = parse_thread_spec(designation, Some(side), None)?;
    let lo = val_f64(q.get("z_to_mm"))?;
    let hi = val_f64(q.get("z_from_mm"))?;
    let meas_major = opt_f64(q.get("measured_major_mm")).unwrap_or(0.0);
    let outer = spec.major_mm.max(meas_major) / 2.0 + 0.06;

    let faces: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let z_dir = gp_Dir::new(0.0, 0.0, 1.0).map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let cylinder = |radius: f64, z0: f64, z1: f64| -> ScResult<TopoDS_Shape> {
        let ax2 = gp_Ax2::new(&gp_Pnt::new(0.0, 0.0, z0), &z_dir)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut mk = BRepPrimAPI_MakeCylinder::new(&ax2, radius, z1 - z0)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        mk.Shape().map_err(|e| ScError::RuntimeError(e.to_string()))
    };
    let mut classifier = BRepClass3d_SolidClassifier::new(geom_shape)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;
    let mut inside = |pt: (f64, f64, f64)| -> ScResult<bool> {
        classifier
            .Perform(&gp_Pnt::new(pt.0, pt.1, pt.2), 1e-7)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        Ok(classifier.State() == TopAbs_State::TopAbs_IN)
    };

    let mut plugs: Vec<TopoDS_Shape> = Vec::new();
    for fid in intr_fids {
        let Some(&face) = faces.get(&fid) else {
            return Err(ScError::KeyError(fid.to_string()));
        };
        let (Some(a), Some(o), Some(radius)) = (
            face.axis_direction,
            face.axis_origin,
            face.radius.filter(|&r| r != 0.0),
        ) else {
            continue;
        };
        if face.surface_type != "cylinder" || a.2.abs() > 1e-7 {
            continue;
        }
        let perp = (-a.1, a.0, 0.0);
        let mut found: Vec<f64> = Vec::new();
        for z in [o.2 - radius - 0.25, o.2 + radius + 0.25] {
            if lo < z && z < hi {
                for i in 0..=400 {
                    let r = (i as f64) * outer / 400.0;
                    if inside((perp.0 * r, perp.1 * r, z))? {
                        found.push(r);
                        break;
                    }
                }
            }
        }
        if found.is_empty() {
            continue;
        }
        let bore = found.into_iter().fold(f64::INFINITY, f64::min);
        let length = 4.0 * outer + 10.0;
        let along = o.0 * a.0 + o.1 * a.1;
        let start = (
            o.0 - a.0 * (along + length / 2.0),
            o.1 - a.1 * (along + length / 2.0),
            o.2 - a.2 * (along + length / 2.0),
        );
        let hole_dir =
            gp_Dir::new(a.0, a.1, a.2).map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let hole_ax2 = gp_Ax2::new(&gp_Pnt::new(start.0, start.1, start.2), &hole_dir)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut hole_mk = BRepPrimAPI_MakeCylinder::new(&hole_ax2, radius, length)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let hole = hole_mk
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut zone = cylinder(spec.major_mm / 2.0, lo, hi)?;
        if bore > 1e-6 {
            zone = boolean("cut", &zone, &cylinder(bore, lo, hi)?)?;
        }
        plugs.push(boolean("common", &hole, &zone)?);
    }
    Ok(plugs)
}

// py: lathe_cam/modeled_threads.py::_check_band_faces @ ff9b4dd6bc13
pub fn _check_band_faces(
    geometry: &StepGeometry,
    band: &TopoDS_Shape,
    q: &JsonMap<String, Value>,
    spec: &ThreadSpec,
    lo: f64,
    hi: f64,
) -> ScResult<()> {
    let geom_shape = geometry
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("geometry.shape is None".to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(geom_shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::RuntimeError(e.to_string()))?;

    let mut owned: BTreeSet<i64> = BTreeSet::new();
    for key in ["source_face_ids", "interruption_face_ids"] {
        if let Some(arr) = q.get(key).and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = v.as_i64() {
                    owned.insert(fid);
                }
            }
        }
    }

    let mut diameters = vec![spec.major_mm, spec.minor_mm()];
    for k in ["measured_major_mm", "measured_minor_mm"] {
        if let Some(d) = opt_f64(q.get(k)) {
            diameters.push(d);
        }
    }
    let is_id = q.get("side").and_then(Value::as_str) == Some("id");

    for f in &geometry.face_features {
        if owned.contains(&f.index) {
            continue;
        }
        if f.surface_type == "cylinder"
            && f.concave == Some(is_id)
            && f.axis_direction.is_some()
            && f.axis_origin.is_some()
            && f.radius.is_some()
        {
            let dir = f.axis_direction.unwrap();
            let orig = f.axis_origin.unwrap();
            let rad = f.radius.unwrap();
            let min_diff = diameters
                .iter()
                .map(|&d| (2.0 * rad - d).abs())
                .fold(f64::INFINITY, f64::min);
            if dir.2.abs() > 1.0 - 1e-7
                && sc_py::py_hypot(orig.0, orig.1) < 1e-5
                && min_diff < DIAMETER_TOL_MM
            {
                continue;
            }
        }
        if f.surface_type == "plane" {
            if let Some(normal) = f.normal {
                if normal.2.abs() > 1.0 - 1e-7
                    && (f.center.2 - lo).abs().min((f.center.2 - hi).abs()) < 1e-5
                {
                    continue;
                }
            }
        }
        let face_shape = faces
            .FindKey((f.index + 1) as i32)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let common = BRepAlgoAPI_Common::new(&face_shape, band)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if !common.IsDone() {
            return Err(ScError::ValueError(
                "The thread band face ownership check failed.".to_string(),
            ));
        }
        let common_shape = common
            .Shape()
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        let mut props = GProp_GProps::new();
        brepgprop::SurfaceProperties(&common_shape, &mut props)
            .map_err(|e| ScError::RuntimeError(e.to_string()))?;
        if props.Mass() > 1e-5 {
            return Err(ScError::ValueError(format!(
                "The measured thread band contains an unrelated face: {}. An interrupted thread needs a separate strategy.",
                f.index
            )));
        }
    }
    Ok(())
}

// py: lathe_cam/modeled_threads.py::merge_requests @ f0510cb800ae
pub fn merge_requests(
    request: &JsonMap<String, Value>,
    qualified: &[JsonMap<String, Value>],
) -> ScResult<JsonMap<String, Value>> {
    let mut result = request.clone();
    let mut declared: Vec<Value> = match result.get("threads") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(arr)) => arr.clone(),
        Some(_) => {
            return Err(ScError::ValueError(
                "The threads value must be a list.".to_string(),
            ));
        }
    };

    for q in qualified {
        let q_side = q
            .get("side")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("side".to_string()))?;
        let q_hand = q
            .get("hand")
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("hand".to_string()))?;
        let q_desig = q
            .get("spec")
            .and_then(Value::as_object)
            .and_then(|s| s.get("designation"))
            .and_then(Value::as_str)
            .ok_or_else(|| ScError::KeyError("spec.designation".to_string()))?;
        let q_from = val_f64(q.get("z_from_mm"))?;
        let q_to = val_f64(q.get("z_to_mm"))?;
        let side_alias = if q_side == "od" {
            "external"
        } else {
            "internal"
        };

        let mut overlap: Vec<&JsonMap<String, Value>> = Vec::new();
        for item_val in &declared {
            let Some(item) = item_val.as_object() else {
                continue;
            };
            if item.get("confirmed").and_then(Value::as_bool) != Some(true) {
                continue;
            }
            let (Some(mut a), Some(mut b)) = (
                opt_f64(item.get("z_from_mm")).filter(|x| x.is_finite()),
                opt_f64(item.get("z_to_mm")).filter(|x| x.is_finite()),
            ) else {
                continue;
            };
            if a.min(b) >= 0.0 {
                a = -a;
                b = -b;
            }
            let item_side = item.get("side").and_then(Value::as_str);
            if (item_side == Some(q_side) || item_side == Some(side_alias))
                && a.max(b).min(q_from) > a.min(b).max(q_to) + 1e-5
            {
                overlap.push(item);
            }
        }

        if !overlap.is_empty() {
            if overlap.len() != 1 {
                return Err(ScError::ValueError(
                    "Multiple declared threads overlap the modeled thread.".to_string(),
                ));
            }
            let item = overlap[0];
            let desig = item
                .get("designation")
                .and_then(Value::as_str)
                .unwrap_or("");
            let spec = parse_thread_spec(desig, Some(q_side), None)?;
            let mut a = val_f64(item.get("z_from_mm"))?;
            let mut b = val_f64(item.get("z_to_mm"))?;
            if a.min(b) >= 0.0 {
                a = -a;
                b = -b;
            }
            let base_desig = spec.designation.split('-').next().unwrap_or("");
            let item_hand = item.get("hand").and_then(Value::as_str).unwrap_or("right");
            if base_desig != q_desig
                || item_hand != q_hand
                || (a.max(b) - q_from).abs() > 1e-4
                || (a.min(b) - q_to).abs() > 1e-4
            {
                return Err(ScError::ValueError(
                    "The declared thread conflicts with the measured modeled thread.".to_string(),
                ));
            }
        } else {
            let mut row = JsonMap::new();
            row.insert(
                "designation".to_string(),
                Value::String(q_desig.to_string()),
            );
            row.insert("side".to_string(), Value::String(q_side.to_string()));
            row.insert("hand".to_string(), Value::String(q_hand.to_string()));
            row.insert("z_from_mm".to_string(), Value::from(q_from));
            row.insert("z_to_mm".to_string(), Value::from(q_to));
            row.insert("confirmed".to_string(), Value::Bool(true));
            row.insert(
                "source".to_string(),
                Value::String("measured_modeled_geometry".to_string()),
            );
            declared.push(Value::Object(row));
        }
    }
    result.insert("threads".to_string(), Value::Array(declared));
    Ok(result)
}

// py: lathe_cam/modeled_threads.py::feature_row @ 244d5c292072
pub fn feature_row(region: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let raw_side = prop_val(region, "side").and_then(Value::as_str);
    let side = match raw_side {
        Some("external") => Some("od"),
        Some("internal") => Some("id"),
        _ => None,
    };
    let dir_z = prop_val(region, "axis")
        .and_then(Value::as_object)
        .and_then(|a| a.get("direction"))
        .and_then(Value::as_array)
        .and_then(|a| opt_f64(a.get(2)))
        .unwrap_or(0.0);
    let aligned = dir_z.abs() > 1.0 - 1e-7;
    let bounds = if aligned { _limits(region) } else { None };

    if let Some(worm) = region.get("worm").and_then(Value::as_object) {
        let mut out = JsonMap::new();
        out.insert(
            "feature_id".to_string(),
            region.get("feature_id").cloned().unwrap_or(Value::Null),
        );
        out.insert("kind".to_string(), Value::String("worm".to_string()));
        out.insert("side".to_string(), Value::String("od".to_string()));
        out.insert(
            "diameter_mm".to_string(),
            worm.get("tip_diameter_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "major_diameter_mm".to_string(),
            worm.get("tip_diameter_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "minor_diameter_mm".to_string(),
            worm.get("root_diameter_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "pitch_mm".to_string(),
            worm.get("axial_pitch_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "lead_mm".to_string(),
            worm.get("lead_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "starts".to_string(),
            worm.get("starts").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "hand".to_string(),
            worm.get("hand").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "flank_angle_deg".to_string(),
            worm.get("included_angle_deg")
                .cloned()
                .unwrap_or(Value::Null),
        );
        out.insert(
            "z_from_mm".to_string(),
            worm.get("z_to_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "z_to_mm".to_string(),
            worm.get("z_from_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "length_mm".to_string(),
            worm.get("length_mm").cloned().unwrap_or(Value::Null),
        );
        out.insert("worm".to_string(), Value::Object(worm.clone()));
        out.insert(
            "source_face_ids".to_string(),
            region
                .get("source_face_ids")
                .cloned()
                .unwrap_or(Value::Null),
        );
        out.insert(
            "thread_termination_face_ids".to_string(),
            region
                .get("thread_termination_face_ids")
                .cloned()
                .unwrap_or(Value::Null),
        );
        out.insert(
            "measurements".to_string(),
            region.get("properties").cloned().unwrap_or(Value::Null),
        );
        out.insert(
            "qualification".to_string(),
            region.get("qualification").cloned().unwrap_or(Value::Null),
        );
        out.insert("covered_by".to_string(), Value::Array(Vec::new()));
        return out;
    }

    let mut out = JsonMap::new();
    out.insert(
        "feature_id".to_string(),
        region.get("feature_id").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "kind".to_string(),
        Value::String(match side {
            Some(s) => format!("thread_{s}"),
            None => "modeled_helix".to_string(),
        }),
    );
    out.insert(
        "side".to_string(),
        side.map(|s| Value::String(s.to_string()))
            .unwrap_or(Value::Null),
    );
    let major = prop_val(region, "major_diameter_mm")
        .cloned()
        .unwrap_or(Value::Null);
    out.insert("diameter_mm".to_string(), major.clone());
    out.insert("major_diameter_mm".to_string(), major);
    out.insert(
        "minor_diameter_mm".to_string(),
        prop_val(region, "minor_diameter_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "pitch_mm".to_string(),
        prop_val(region, "pitch_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "lead_mm".to_string(),
        prop_val(region, "lead_mm").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "starts".to_string(),
        prop_val(region, "starts").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "hand".to_string(),
        prop_val(region, "handedness")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "flank_angle_deg".to_string(),
        prop_val(region, "flank_angle_deg")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "z_from_mm".to_string(),
        bounds.map(|b| Value::from(b.1)).unwrap_or(Value::Null),
    );
    out.insert(
        "z_to_mm".to_string(),
        bounds.map(|b| Value::from(b.0)).unwrap_or(Value::Null),
    );
    out.insert(
        "length_mm".to_string(),
        bounds
            .map(|b| Value::from(b.1 - b.0))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "source_face_ids".to_string(),
        region
            .get("source_face_ids")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "thread_termination_face_ids".to_string(),
        region
            .get("thread_termination_face_ids")
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "measurements".to_string(),
        region.get("properties").cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "qualification".to_string(),
        region.get("qualification").cloned().unwrap_or(Value::Null),
    );
    out.insert("covered_by".to_string(), Value::Array(Vec::new()));
    out
}
