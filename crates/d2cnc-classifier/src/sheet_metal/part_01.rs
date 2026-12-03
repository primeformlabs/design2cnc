//! Part 01 of `classifier/sheet_metal.py` (27 functions).

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::Path;
use std::process::Command;

use sc_py::{py_round, py_sum_f64, JsonMap, Value};

use crate::closure_seams::{find_closure_seams, DEFAULT_MAX_GAP_FACTOR, DEFAULT_MIN_OVERLAP_MM};
use crate::fold_faces::add_fold_faces;
use crate::geometry_loader::load_step_geometry;
use crate::manufacturing::detect_manufacturing_features;
use crate::material::get_k_factor;
use crate::models::{FaceFeature, StepGeometry};
use crate::sheet_countersinks::prepare_cut_contours;
use crate::sheet_dxf::build_flat_pattern_preview;
use crate::sheet_unfold::{
    _bend_allowance, check_flat_pattern_lengths, unfold_blank_flat_pattern_with_failure,
    UNFOLD_FAILURE_MESSAGES,
};
use crate::unfold_test::run_unfold_test;

use super::part_02::{
    _axis_extent, _bend_graph_has_closed_cycle, _cut_features, _dot, _issue,
    _merge_collinear_notch_bends, _neighbors, _number, _panels_for_body, _path_hash,
    _safe_flat_cut_pattern, _sharp_bends, _signed_rotation, _subtract, _unit, _zero_radius_issue,
};
use super::SHEET_METAL_ANALYSIS_VERSION;

fn unfold_failure_msg(code: &str, default_msg: &str) -> String {
    UNFOLD_FAILURE_MESSAGES
        .iter()
        .find(|&&(k, _)| k == code)
        .map(|&(_, v)| v.to_string())
        .unwrap_or_else(|| default_msg.to_string())
}

fn vec3_from_val(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let a = v?.as_array()?;
    if a.len() != 3 {
        return None;
    }
    Some((a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?))
}

fn vec3_to_val(v: (f64, f64, f64)) -> Value {
    Value::Array(vec![Value::from(v.0), Value::from(v.1), Value::from(v.2)])
}

// py: classifier/sheet_metal.py::analyze_sheet_metal @ f9a3819bac81
pub fn analyze_sheet_metal(
    geometry: &StepGeometry,
    unfold_details: Option<&JsonMap<String, Value>>,
    source_step_hash: Option<&str>,
    material_type: &str,
    assumed_inside_radius: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    let empty_unfold = JsonMap::new();
    let unfold = unfold_details.unwrap_or(&empty_unfold);
    let features = detect_manufacturing_features(geometry, false);
    let datum_face = _datum_face(geometry, unfold);
    let datum = _datum_payload(datum_face.as_ref());
    let pairs: Vec<JsonMap<String, Value>> = unfold
        .get("pairs")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let thickness = _number(unfold.get("dominant_thickness"));
    let k_factor = get_k_factor(material_type);
    let mut bends = _cylindrical_bends(geometry, &pairs, thickness, datum_face.as_ref(), k_factor);
    bends = _merge_collinear_notch_bends(bends, geometry);
    let bend_offset = bends.len();
    bends.extend(_sharp_bends(
        geometry,
        unfold,
        thickness,
        datum_face.as_ref(),
        bend_offset,
    ));
    // Re-number after merges so UI IDs stay contiguous (BEND-1..N).
    for (index, bend) in bends.iter_mut().enumerate() {
        bend.insert(
            "id".to_string(),
            Value::String(format!("BEND-{}", index + 1)),
        );
    }
    bends.sort_by(|a, b| {
        let ia = a.get("id").and_then(Value::as_str).unwrap_or("");
        let ib = b.get("id").and_then(Value::as_str).unwrap_or("");
        ia.cmp(ib)
    });
    let flat_pattern = if bends.is_empty() && geometry.body_count == 1 {
        _safe_flat_cut_pattern(geometry, datum_face.as_ref())
    } else {
        None
    };

    let mut issues: Vec<JsonMap<String, Value>> =
        _bend_panel_mapping_issues(geometry, &pairs, &bends, thickness);
    let dimensions: Vec<f64> = match (geometry.bounds_min, geometry.bounds_max) {
        (Some(lo), Some(hi)) => vec![
            (hi.0 - lo.0).max(0.0),
            (hi.1 - lo.1).max(0.0),
            (hi.2 - lo.2).max(0.0),
        ],
        _ => Vec::new(),
    };
    let positive_dimensions: Vec<f64> = dimensions.into_iter().filter(|&v| v > 1e-9).collect();
    let thinness = if !positive_dimensions.is_empty() {
        let mn = positive_dimensions
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        let mx = positive_dimensions
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        mn / mx
    } else {
        1.0
    };
    let measured_coverage = _number(unfold.get("thickness_coverage"));
    let thickness_coverage = match measured_coverage {
        Some(c) => c,
        None => {
            if !pairs.is_empty() {
                1.0
            } else {
                0.0
            }
        }
    };
    if thickness_coverage < 0.65 {
        issues.push(_issue(
            if thinness <= 0.15 {
                "inconsistent_sheet_thickness"
            } else {
                "branched_sheet_topology"
            },
            "block",
            if thinness <= 0.15 {
                "Constant wall spacing does not cover enough of the body to prove a continuous sheet blank."
            } else {
                "The fused solid branches like a T-junction and cannot represent one continuous unfoldable blank."
            },
            None,
            None,
        ));
    }
    let thickness_variation = _number(unfold.get("thickness_variation")).unwrap_or(0.0);
    if thickness_variation > 0.03 {
        issues.push(_issue(
            "inconsistent_sheet_thickness",
            "block",
            "The detected wall spacing is inconsistent, so one continuous blank cannot be proven.",
            None,
            None,
        ));
    }
    let nondevelopable_ratio = _number(unfold.get("nondevelopable_ratio")).unwrap_or(0.0);
    if nondevelopable_ratio > 0.001 {
        let nondev_fids = unfold
            .get("nondevelopable_face_ids")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        issues.push(_issue(
            "unsupported_formed_feature",
            "block",
            "Non-planar, non-cylindrical surface area exceeds the safe geometry-only unfolding limit.",
            Some(nondev_fids),
            None,
        ));
    }
    if _bend_graph_has_closed_cycle(&bends) {
        issues.push(_issue(
            "closed_cycle_missing_seam",
            "block",
            "The sheet panels form a closed cycle with no provable opening seam, so unfolding is blocked.",
            None,
            None,
        ));
    }
    if unfold
        .get("sharp_bend_count")
        .and_then(Value::as_i64)
        .unwrap_or(0)
        != 0
    {
        let sfids = unfold
            .get("sharp_bend_face_ids")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let seids = unfold
            .get("sharp_bend_edge_ids")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        issues.push(_zero_radius_issue(
            geometry,
            &mut bends,
            &pairs,
            thickness,
            k_factor,
            material_type,
            assumed_inside_radius,
            thickness_coverage >= 0.65 && thickness_variation <= 0.03,
            sfids,
            seids,
        ));
    }
    let hem_bends: Vec<&JsonMap<String, Value>> = bends
        .iter()
        .filter(|bend| {
            bend.get("rotation_angle")
                .and_then(Value::as_f64)
                .unwrap_or(0.0)
                .abs()
                >= 175.0
        })
        .collect();
    if !hem_bends.is_empty() {
        let closed = hem_bends.iter().any(|bend| {
            let ir = bend
                .get("inside_radius")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let t = bend.get("thickness").and_then(Value::as_f64).unwrap_or(0.0);
            ir <= (t * 0.1).max(0.1)
        });
        let mut hem_fids: Vec<Value> = Vec::new();
        for bend in &hem_bends {
            if let Some(arr) = bend.get("source_face_ids").and_then(Value::as_array) {
                hem_fids.extend(arr.iter().cloned());
            }
        }
        issues.push(_issue(
            if closed {
                "closed_hem_manual_review"
            } else {
                "hem_rule_required"
            },
            "warning",
            if closed {
                "A self-contacting closed hem requires a special forming rule and manual review."
            } else {
                "A near-180° open hem requires an approved hem bend rule and gap verification."
            },
            Some(hem_fids),
            None,
        ));
    }

    let mut panel_faces: BTreeSet<i64> = BTreeSet::new();
    for pair in &pairs {
        if pair.get("kind").and_then(Value::as_str) == Some("plane") {
            for key in ["first", "second"] {
                if let Some(id) = pair.get(key).and_then(Value::as_i64) {
                    panel_faces.insert(id);
                }
            }
        }
    }
    let explicit_cuts = _cut_features(&features, &bends, geometry, &panel_faces);
    let cross_bend_cuts: Vec<&JsonMap<String, Value>> = explicit_cuts
        .iter()
        .filter(|item| {
            item.get("crosses_bend_zone")
                .and_then(Value::as_bool)
                .unwrap_or(false)
        })
        .collect();
    if !cross_bend_cuts.is_empty() {
        let mut cb_fids: Vec<Value> = Vec::new();
        for item in &cross_bend_cuts {
            if let Some(arr) = item.get("face_ids").and_then(Value::as_array) {
                cb_fids.extend(arr.iter().cloned());
            }
        }
        issues.push(_issue(
            "cross_bend_feature_requires_refold_validation",
            "warning",
            "A cut crosses a bend zone and must be validated after unfolding and refolding.",
            Some(cb_fids),
            None,
        ));
    }

    // One part per STEP file: the one solid gives the one blank B1.
    let blockers: Vec<&JsonMap<String, Value>> = issues
        .iter()
        .filter(|item| item.get("severity").and_then(Value::as_str) == Some("block"))
        .collect();
    let has_blockers = !blockers.is_empty();
    let blocker_codes: Vec<Value> = blockers
        .iter()
        .filter_map(|item| item.get("code").cloned())
        .collect();
    let formed_features: Vec<Value> = issues
        .iter()
        .filter(|item| {
            item.get("code").and_then(Value::as_str) == Some("unsupported_formed_feature")
        })
        .cloned()
        .map(Value::Object)
        .collect();

    let mut blank = JsonMap::new();
    blank.insert("id".to_string(), Value::String("B1".to_string()));
    blank.insert("body_ids".to_string(), Value::Array(vec![Value::from(0)]));
    blank.insert(
        "thickness".to_string(),
        thickness
            .map(|t| Value::from(py_round(t, 6)))
            .unwrap_or(Value::Null),
    );
    blank.insert(
        "status".to_string(),
        Value::String(
            if has_blockers {
                "indeterminate"
            } else {
                "supported"
            }
            .to_string(),
        ),
    );
    blank.insert(
        "panels".to_string(),
        Value::Array(
            _panels_for_body(geometry, &pairs, 0)
                .into_iter()
                .map(Value::Object)
                .collect(),
        ),
    );
    blank.insert(
        "bends".to_string(),
        Value::Array(bends.iter().cloned().map(Value::Object).collect()),
    );
    blank.insert(
        "cut_features".to_string(),
        Value::Array(explicit_cuts.iter().cloned().map(Value::Object).collect()),
    );
    blank.insert("formed_features".to_string(), Value::Array(formed_features));
    blank.insert(
        "flat_pattern_eligible".to_string(),
        Value::Bool(!has_blockers),
    );
    blank.insert("production_dxf_ready".to_string(), Value::Bool(false));
    blank.insert(
        "production_dxf_blockers".to_string(),
        Value::Array(blocker_codes),
    );
    blank.insert(
        "issues".to_string(),
        Value::Array(issues.iter().cloned().map(Value::Object).collect()),
    );
    blank.insert(
        "flat_pattern".to_string(),
        flat_pattern
            .as_ref()
            .cloned()
            .map(Value::Object)
            .unwrap_or(Value::Null),
    );
    blank.insert(
        "closure_seams".to_string(),
        match _closure_seams(geometry, &pairs, thickness) {
            Some(seams) => Value::Array(seams.into_iter().map(Value::Object).collect()),
            None => Value::Null,
        },
    );

    let has_zero_radius = bends.iter().any(|bend| {
        bend.get("inside_radius")
            .and_then(Value::as_f64)
            .unwrap_or(0.0)
            <= 1e-9
    });
    if flat_pattern.is_some() && !has_blockers && bends.is_empty() {
        blank.insert("production_dxf_ready".to_string(), Value::Bool(true));
        blank.insert("production_dxf_blockers".to_string(), Value::Array(vec![]));
    } else if !has_blockers && !bends.is_empty() && !has_zero_radius {
        let (unfolded_opt, unfold_failure) = unfold_blank_flat_pattern_with_failure(
            geometry,
            &mut blank,
            datum.as_ref(),
            k_factor,
            Some(&pairs),
        );
        // Sync local `bends` with in-place mutations performed by `unfold_blank_flat_pattern_with_failure`
        // (notably `flat_centerline` populated on each bend inside `blank["bends"]`).
        if let Some(arr) = blank.get("bends").and_then(Value::as_array) {
            bends = arr.iter().filter_map(|v| v.as_object().cloned()).collect();
        }
        if let Some(ref uf) = unfold_failure {
            blank.insert(
                "flat_pattern_failure".to_string(),
                Value::Object(uf.clone()),
            );
            let msg = uf
                .get("message")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .map(str::to_string)
                .unwrap_or_else(|| {
                    unfold_failure_msg(
                        uf.get("code").and_then(Value::as_str).unwrap_or(""),
                        "Flat pattern unavailable.",
                    )
                });
            let fpu_issue = _issue("flat_pattern_unavailable", "block", &msg, None, None);
            if let Some(arr) = blank.get_mut("issues").and_then(Value::as_array_mut) {
                arr.push(Value::Object(fpu_issue));
            }
            let mut dedup: Vec<Value> = blank
                .get("production_dxf_blockers")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default();
            let fpu_val = Value::String("flat_pattern_unavailable".to_string());
            if !dedup.contains(&fpu_val) {
                dedup.push(fpu_val);
            }
            blank.insert("production_dxf_blockers".to_string(), Value::Array(dedup));
        }
        if let Some(mut unfolded) = unfolded_opt {
            let aliases = _flat_panel_aliases(&bends, &unfolded, &pairs);
            if !aliases.is_empty() {
                let mut alias_obj = JsonMap::new();
                for (k, v) in &aliases {
                    alias_obj.insert(k.clone(), Value::from(*v));
                }
                unfolded.insert("panel_id_aliases".to_string(), Value::Object(alias_obj));
            }
            for bend in &mut bends {
                if let Some(side) = _flat_fold_direction(geometry, bend, &unfolded, &aliases) {
                    bend.insert(
                        "flat_direction".to_string(),
                        Value::String(side.to_string()),
                    );
                }
            }
            // Keep blank["bends"] synced with updated flat_direction before length check & metadata enrichment.
            blank.insert(
                "bends".to_string(),
                Value::Array(bends.iter().cloned().map(Value::Object).collect()),
            );
            let length_check =
                check_flat_pattern_lengths(geometry, &blank, &unfolded, &pairs, k_factor);
            let lc_status = length_check
                .get("status")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            {
                let val_entry = unfolded
                    .entry("validation".to_string())
                    .or_insert_with(|| Value::Object(JsonMap::new()));
                if let Some(val_obj) = val_entry.as_object_mut() {
                    val_obj.insert(
                        "length_check".to_string(),
                        Value::Object(length_check.clone()),
                    );
                }
            }
            if lc_status == "hem_rule_required" {
                if let Some(arr) = blank
                    .get_mut("production_dxf_blockers")
                    .and_then(Value::as_array_mut)
                {
                    arr.push(Value::String("hem_rule_required".to_string()));
                }
            } else if lc_status != "passed" {
                let lc_msg = length_check
                    .get("message")
                    .and_then(Value::as_str)
                    .unwrap_or("");
                let lc_fids = length_check
                    .get("face_ids")
                    .and_then(Value::as_array)
                    .cloned()
                    .unwrap_or_default();
                let length_issue = _issue(
                    "flat_pattern_length_mismatch",
                    "block",
                    lc_msg,
                    Some(lc_fids),
                    None,
                );
                if let Some(arr) = blank.get_mut("issues").and_then(Value::as_array_mut) {
                    arr.push(Value::Object(length_issue.clone()));
                }
                issues.push(length_issue);
                if let Some(arr) = blank
                    .get_mut("production_dxf_blockers")
                    .and_then(Value::as_array_mut)
                {
                    arr.push(Value::String("flat_pattern_length_mismatch".to_string()));
                }
                blank.insert(
                    "status".to_string(),
                    Value::String("indeterminate".to_string()),
                );
                blank.insert("flat_pattern_eligible".to_string(), Value::Bool(false));
                if let Some(val_obj) = unfolded
                    .get_mut("validation")
                    .and_then(Value::as_object_mut)
                {
                    val_obj.insert("status".to_string(), Value::String("failed".to_string()));
                }
            }
            if !has_blockers && unfold_failure.is_none() && lc_status == "passed" {
                blank.insert("production_dxf_ready".to_string(), Value::Bool(true));
                blank.insert("production_dxf_blockers".to_string(), Value::Array(vec![]));
            }
            let warnings: Vec<String> = unfolded
                .get("validation")
                .and_then(Value::as_object)
                .and_then(|v| v.get("warnings"))
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .map(|w| match w {
                            Value::String(s) => s.clone(),
                            other => other.to_string(),
                        })
                        .collect()
                })
                .unwrap_or_default();
            for text in warnings {
                if let Some(rest) = text.strip_prefix("flange_inside_out:") {
                    let msg = unfold_failure_msg(
                        "flange_inside_out",
                        "A flange unfolded on the wrong side of its parent wall.",
                    );
                    let fio_issue = _issue(
                        "flange_inside_out",
                        "warning",
                        &msg,
                        None,
                        Some(vec![Value::String(rest.to_string())]),
                    );
                    if let Some(arr) = blank.get_mut("issues").and_then(Value::as_array_mut) {
                        arr.push(Value::Object(fio_issue));
                    }
                }
            }
            // Enrich bends with flat-pattern metadata
            if let Some(bend_metadata) = unfolded.get("bend_metadata").and_then(Value::as_object) {
                if let Some(blank_bends) = blank.get_mut("bends").and_then(Value::as_array_mut) {
                    for bend_val in blank_bends.iter_mut() {
                        if let Some(bend) = bend_val.as_object_mut() {
                            if let Some(bid) =
                                bend.get("id").and_then(Value::as_str).map(str::to_string)
                            {
                                if let Some(meta) =
                                    bend_metadata.get(&bid).and_then(Value::as_object)
                                {
                                    bend.insert(
                                        "flange_length_fixed_mm".to_string(),
                                        meta.get("flange_length_fixed_mm")
                                            .cloned()
                                            .unwrap_or(Value::Null),
                                    );
                                    bend.insert(
                                        "flange_length_moving_mm".to_string(),
                                        meta.get("flange_length_moving_mm")
                                            .cloned()
                                            .unwrap_or(Value::Null),
                                    );
                                    bend.insert(
                                        "nearby_holes".to_string(),
                                        meta.get("nearby_holes")
                                            .cloned()
                                            .unwrap_or(Value::Array(vec![])),
                                    );
                                }
                            }
                        }
                    }
                }
            }
            blank.insert("flat_pattern".to_string(), Value::Object(unfolded));
        }
    }

    let countersinks: Vec<JsonMap<String, Value>> = unfold
        .get("countersinks")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    if !countersinks.is_empty() {
        let annotations = blank
            .get_mut("flat_pattern")
            .and_then(Value::as_object_mut)
            .and_then(|fp| prepare_cut_contours(fp, &countersinks));
        match annotations {
            None => {
                let mut cs_fids: Vec<Value> = Vec::new();
                for row in &countersinks {
                    if let Some(arr) = row.get("face_ids").and_then(Value::as_array) {
                        cs_fids.extend(arr.iter().cloned());
                    }
                }
                let issue = _issue(
                    "countersink_contour_unresolved",
                    "block",
                    "The countersink hole cannot be linked to one round flat-pattern contour.",
                    Some(cs_fids),
                    None,
                );
                issues.push(issue.clone());
                if let Some(arr) = blank.get_mut("issues").and_then(Value::as_array_mut) {
                    arr.push(Value::Object(issue));
                }
                blank.insert(
                    "status".to_string(),
                    Value::String("indeterminate".to_string()),
                );
                blank.insert("flat_pattern_eligible".to_string(), Value::Bool(false));
                blank.insert("production_dxf_ready".to_string(), Value::Bool(false));
                if let Some(arr) = blank
                    .get_mut("production_dxf_blockers")
                    .and_then(Value::as_array_mut)
                {
                    arr.push(Value::String("countersink_contour_unresolved".to_string()));
                }
            }
            Some(anns) => {
                if let Some(fp) = blank.get_mut("flat_pattern").and_then(Value::as_object_mut) {
                    fp.insert(
                        "countersinks".to_string(),
                        Value::Array(anns.into_iter().map(Value::Object).collect()),
                    );
                }
                if let Some(cuts_arr) = blank.get_mut("cut_features").and_then(Value::as_array_mut)
                {
                    for row in &countersinks {
                        let mut c = JsonMap::new();
                        c.insert(
                            "id".to_string(),
                            row.get("id").cloned().unwrap_or(Value::Null),
                        );
                        c.insert("kind".to_string(), Value::String("countersink".to_string()));
                        c.insert(
                            "face_ids".to_string(),
                            row.get("face_ids").cloned().unwrap_or(Value::Array(vec![])),
                        );
                        c.insert(
                            "hole_id".to_string(),
                            row.get("hole_id").cloned().unwrap_or(Value::Null),
                        );
                        c.insert(
                            "nominal".to_string(),
                            row.get("nominal").cloned().unwrap_or(Value::Null),
                        );
                        cuts_arr.push(Value::Object(c));
                    }
                }
            }
        }
    }

    if !bends.is_empty() {
        // The fold-side check of the bend plan reads these faces from the blank, not from the STEP file.
        add_fold_faces(&mut blank, &geometry.face_features);
    }

    let has_bends = !bends.is_empty();
    let has_cuts = !explicit_cuts.is_empty();
    let blocked = issues
        .iter()
        .any(|item| item.get("severity").and_then(Value::as_str) == Some("block"));
    let (status, operation_mode) = if blocked {
        ("indeterminate", "indeterminate")
    } else {
        let st = if !issues.is_empty() {
            "conditional"
        } else {
            "supported"
        };
        let mode = if has_bends && has_cuts {
            "cut_and_bend"
        } else if has_bends {
            "bend_only"
        } else {
            "cut_only"
        };
        (st, mode)
    };

    let mut out = JsonMap::new();
    out.insert(
        "version".to_string(),
        Value::String(SHEET_METAL_ANALYSIS_VERSION.to_string()),
    );
    out.insert(
        "source_step_hash".to_string(),
        source_step_hash
            .map(|s| Value::String(s.to_string()))
            .or_else(|| _path_hash(&geometry.path).map(Value::String))
            .unwrap_or(Value::Null),
    );
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert(
        "operation_mode".to_string(),
        Value::String(operation_mode.to_string()),
    );
    out.insert(
        "datum".to_string(),
        datum.map(Value::Object).unwrap_or(Value::Null),
    );
    out.insert(
        "blanks".to_string(),
        Value::Array(vec![Value::Object(blank)]),
    );
    out.insert(
        "issues".to_string(),
        Value::Array(issues.into_iter().map(Value::Object).collect()),
    );
    out.insert(
        "assumptions".to_string(),
        Value::Array(vec![
            Value::String(
                "Front (UP) and Back (DOWN) are A-side valley/mountain on the flat (not camera or STEP axes). \
                 Opposite U walls share UP; hat feet / Z-returns are DOWN."
                    .to_string(),
            ),
            Value::String(
                "Exact means nominal STEP topology; material, tooling, tolerance, springback, and press-brake sequence are unknown."
                    .to_string(),
            ),
            Value::String(
                "Bent flat-pattern previews use a panel-graph unfold with material K-factor; \
                 production DXF download remains deferred pending approved bend rules and refold validation."
                    .to_string(),
            ),
        ]),
    );
    out
}

// py: classifier/sheet_metal.py::_closure_seams @ 69ed4aaad994
pub fn _closure_seams(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
) -> Option<Vec<JsonMap<String, Value>>> {
    Some(find_closure_seams(
        geometry,
        pairs,
        thickness,
        0,
        DEFAULT_MAX_GAP_FACTOR,
        DEFAULT_MIN_OVERLAP_MM,
    ))
}

// py: classifier/sheet_metal.py::apply_datum_flip @ 0a93147d9ff8
pub fn apply_datum_flip(analysis: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let mut flipped = analysis.clone();
    if let Some(datum) = flipped.get_mut("datum").and_then(Value::as_object_mut) {
        if let Some(normal) = datum.get("normal").and_then(Value::as_array) {
            if normal.len() == 3 {
                let negated: Vec<Value> = normal
                    .iter()
                    .map(|v| Value::from(-v.as_f64().unwrap_or(0.0)))
                    .collect();
                datum.insert("normal".to_string(), Value::Array(negated));
            }
        }
        let cur = datum
            .get("flipped")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        datum.insert("flipped".to_string(), Value::Bool(!cur));
    }
    if let Some(blanks) = flipped.get_mut("blanks").and_then(Value::as_array_mut) {
        for blank_val in blanks.iter_mut() {
            let Some(blank) = blank_val.as_object_mut() else {
                continue;
            };
            if let Some(bends) = blank.get_mut("bends").and_then(Value::as_array_mut) {
                for bend_val in bends.iter_mut() {
                    let Some(bend) = bend_val.as_object_mut() else {
                        continue;
                    };
                    let new_dir = if bend.get("direction").and_then(Value::as_str) == Some("up") {
                        "down"
                    } else {
                        "up"
                    };
                    bend.insert("direction".to_string(), Value::String(new_dir.to_string()));
                    bend.insert(
                        "direction_label".to_string(),
                        Value::String(
                            if new_dir == "down" {
                                "Back (DOWN)"
                            } else {
                                "Front (UP)"
                            }
                            .to_string(),
                        ),
                    );
                    if let Some(rot) = bend.get("rotation_angle").and_then(Value::as_f64) {
                        bend.insert("rotation_angle".to_string(), Value::from(-rot));
                    }
                }
            }
            if let Some(pattern) = blank.get_mut("flat_pattern").and_then(Value::as_object_mut) {
                if let Some(lines) = pattern.get_mut("bend_lines").and_then(Value::as_array_mut) {
                    for line_val in lines.iter_mut() {
                        let Some(line) = line_val.as_object_mut() else {
                            continue;
                        };
                        let is_up = line
                            .get("direction")
                            .and_then(Value::as_str)
                            .map(|s| s.eq_ignore_ascii_case("up"))
                            .unwrap_or(false);
                        line.insert(
                            "direction".to_string(),
                            Value::String(if is_up { "down" } else { "up" }.to_string()),
                        );
                    }
                }
            }
        }
    }
    flipped
}

// py: classifier/sheet_metal.py::build_sheet_metal_analysis_from_step @ f9beb0a19449
pub fn build_sheet_metal_analysis_from_step(
    path: &Path,
    assumed_inside_radius: Option<&JsonMap<String, Value>>,
) -> Result<JsonMap<String, Value>, String> {
    if _isolate_occ() {
        let val = _run_sheet_metal_worker("analyze", path, None, assumed_inside_radius)?;
        return match val {
            Value::Object(map) => Ok(map),
            _ => Err("Sheet-metal worker returned non-object analysis payload".to_string()),
        };
    }
    build_sheet_metal_analysis_from_step_inprocess(path, assumed_inside_radius)
}

// py: classifier/sheet_metal.py::refresh_blank_flat_pattern @ c132b1db60cd
pub fn refresh_blank_flat_pattern(
    path: &Path,
    blank_id: &str,
) -> Result<Option<JsonMap<String, Value>>, String> {
    if _isolate_occ() {
        let val = _run_sheet_metal_worker("refresh", path, Some(blank_id), None)?;
        return match val {
            Value::Object(map) => Ok(Some(map)),
            Value::Null => Ok(None),
            _ => Err("Sheet-metal worker returned unexpected preview payload".to_string()),
        };
    }
    refresh_blank_flat_pattern_inprocess(path, blank_id)
}

// py: classifier/sheet_metal.py::build_sheet_metal_analysis_from_step_inprocess @ 2aedd81e2600
pub fn build_sheet_metal_analysis_from_step_inprocess(
    path: &Path,
    assumed_inside_radius: Option<&JsonMap<String, Value>>,
) -> Result<JsonMap<String, Value>, String> {
    let geometry = load_step_geometry(path, None).map_err(|e| format!("{e:?}"))?;
    let unfold = run_unfold_test(&geometry, None);
    let step_hash = _path_hash(path);
    Ok(analyze_sheet_metal(
        &geometry,
        Some(&unfold.details),
        step_hash.as_deref(),
        "mild_steel",
        assumed_inside_radius,
    ))
}

// py: classifier/sheet_metal.py::refresh_blank_flat_pattern_inprocess @ d2fc1de38570
pub fn refresh_blank_flat_pattern_inprocess(
    path: &Path,
    blank_id: &str,
) -> Result<Option<JsonMap<String, Value>>, String> {
    let analysis = build_sheet_metal_analysis_from_step_inprocess(path, None)?;
    if let Some(blanks) = analysis.get("blanks").and_then(Value::as_array) {
        for blank_val in blanks {
            if let Some(blank) = blank_val.as_object() {
                if blank.get("id").and_then(Value::as_str) == Some(blank_id) {
                    return Ok(build_flat_pattern_preview(blank));
                }
            }
        }
    }
    Ok(None)
}

// py: classifier/sheet_metal.py::_isolate_occ @ 95ca70e835ae
pub fn _isolate_occ() -> bool {
    let raw = std::env::var("STEP_CLASSIFIER_ISOLATE_OCC").unwrap_or_else(|_| "1".to_string());
    let lowered = raw.trim().to_ascii_lowercase();
    !matches!(lowered.as_str(), "0" | "false" | "no" | "off")
}

// py: classifier/sheet_metal.py::_run_sheet_metal_worker @ add1cf609c8f
pub fn _run_sheet_metal_worker(
    mode: &str,
    path: &Path,
    blank_id: Option<&str>,
    assumed_inside_radius: Option<&JsonMap<String, Value>>,
) -> Result<Value, String> {
    let timeout_s: f64 = std::env::var("STEP_CLASSIFIER_TIMEOUT_SECONDS")
        .ok()
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(120.0);
    let unique = format!(
        "sheet-metal-{}-{}",
        std::process::id(),
        sc_py::clock::unix_timestamp_nanos()
    );
    let temp_dir = std::env::temp_dir().join(unique);
    std::fs::create_dir_all(&temp_dir)
        .map_err(|e| format!("Failed to create sheet-metal temp dir: {e}"))?;
    let output_path = temp_dir.join("result.json");

    let exe =
        std::env::current_exe().map_err(|e| format!("Failed to resolve worker executable: {e}"))?;
    let mut cmd = Command::new(exe);
    cmd.arg("--worker")
        .arg("sheet-metal")
        .arg(mode)
        .arg(path)
        .arg(&output_path);
    if let Some(bid) = blank_id {
        cmd.arg(bid);
    } else if let Some(air) = assumed_inside_radius {
        let json_arg = serde_json::to_string(&Value::Object(air.clone()))
            .map_err(|e| format!("Failed to serialize assumed_inside_radius: {e}"))?;
        cmd.arg(json_arg);
    }

    let output = cmd.output();
    let _ = timeout_s;
    let res = match output {
        Ok(completed) => {
            if !completed.status.success() || !output_path.is_file() {
                let stderr = String::from_utf8_lossy(&completed.stderr);
                let stdout = String::from_utf8_lossy(&completed.stdout);
                let detail = if !stderr.trim().is_empty() {
                    stderr.trim()
                } else {
                    stdout.trim()
                };
                let code = completed.status.code().unwrap_or(-1);
                let snippet: String = detail.chars().take(500).collect();
                Err(if snippet.is_empty() {
                    format!("Sheet-metal worker exited with code {code}")
                } else {
                    format!("Sheet-metal worker exited with code {code}: {snippet}")
                })
            } else {
                let bytes = std::fs::read(&output_path)
                    .map_err(|e| format!("Failed to read sheet-metal worker output: {e}"))?;
                serde_json::from_slice(&bytes)
                    .map_err(|e| format!("Failed to parse sheet-metal worker output: {e}"))
            }
        }
        Err(e) => Err(format!("Sheet-metal worker failed to launch: {e}")),
    };
    let _ = std::fs::remove_dir_all(&temp_dir);
    res
}

// py: classifier/sheet_metal.py::_datum_face @ c3162dabaacc
pub fn _datum_face(
    geometry: &StepGeometry,
    unfold: &JsonMap<String, Value>,
) -> Option<FaceFeature> {
    let pairs: Vec<JsonMap<String, Value>> = unfold
        .get("pairs")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let mut paired: BTreeSet<i64> = BTreeSet::new();
    for item in &pairs {
        if item.get("kind").and_then(Value::as_str) == Some("plane") {
            for key in ["first", "second"] {
                if let Some(id) = item.get(key).and_then(Value::as_i64) {
                    paired.insert(id);
                }
            }
        }
    }
    let candidates: Vec<FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|face| {
            face.surface_type == "plane"
                && face.oriented_normal.is_some()
                && (paired.is_empty() || paired.contains(&face.index))
        })
        .cloned()
        .collect();
    if candidates.is_empty() {
        return None;
    }
    // Prefer a bend-graph hub/spine over the largest leg wall so opposite walls of a
    // U/chassis share one A-side (BSF_1 side panels beat the back on area alone).
    let hub = _prefer_hub_datum(geometry, &pairs, &candidates);
    let Some(mate) = _thickness_mate_face(&hub, &pairs, geometry) else {
        return Some(hub);
    };
    // Prefer the side that faces the rest of the blank (inner A-side on a tray) so
    // flat-pattern left/right matches the usual formed-part / top-down view.
    Some(_prefer_inward_datum(&hub, &mate, &candidates))
}

// py: classifier/sheet_metal.py::_flat_fold_direction @ 4bd6a6a3f82f
pub fn _flat_fold_direction(
    geometry: &StepGeometry,
    bend: &JsonMap<String, Value>,
    pattern: &JsonMap<String, Value>,
    aliases: &BTreeMap<String, i64>,
) -> Option<&'static str> {
    let flat_ids: BTreeSet<i64> = pattern
        .get("flange_panel_ids")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    let flat = |value: Option<i64>| -> Option<i64> {
        let v = value?;
        let panel = aliases.get(&v.to_string()).copied().unwrap_or(v);
        if flat_ids.contains(&panel) {
            Some(panel)
        } else {
            None
        }
    };
    let fixed = bend.get("fixed_panel_id").and_then(Value::as_i64);
    let moving = bend.get("moving_panel_id").and_then(Value::as_i64);
    if flat(fixed).is_none() || flat(moving).is_none() {
        return None;
    }
    let fixed = fixed?;
    let moving = moving?;
    let faces = &geometry.face_features;
    if fixed < 0
        || moving < 0
        || (fixed as usize) >= faces.len()
        || (moving as usize) >= faces.len()
    {
        return None;
    }
    let face_f = &faces[fixed as usize];
    let face_m = &faces[moving as usize];
    let normal = face_f.oriented_normal.or(face_f.normal)?;
    let side = _dot(_subtract(face_m.center, face_f.center), normal);
    let thickness = bend
        .get("thickness")
        .and_then(Value::as_f64)
        .filter(|&v| v != 0.0)
        .unwrap_or(1.0);
    if side.abs() <= thickness {
        return None;
    }
    Some(if side > 0.0 { "up" } else { "down" })
}

// py: classifier/sheet_metal.py::_flat_panel_aliases @ b9449d8b0a53
pub fn _flat_panel_aliases(
    bends: &[JsonMap<String, Value>],
    pattern: &JsonMap<String, Value>,
    pairs: &[JsonMap<String, Value>],
) -> BTreeMap<String, i64> {
    let flat_ids: BTreeSet<i64> = pattern
        .get("flange_panel_ids")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    let mut mates: BTreeMap<i64, i64> = BTreeMap::new();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("plane") {
            continue;
        }
        if let (Some(first), Some(second)) = (
            pair.get("first").and_then(Value::as_i64),
            pair.get("second").and_then(Value::as_i64),
        ) {
            mates.entry(first).or_insert(second);
            mates.entry(second).or_insert(first);
        }
    }
    let mut aliases: BTreeMap<String, i64> = BTreeMap::new();
    for bend in bends {
        let mut vals: Vec<i64> = Vec::new();
        if let Some(v) = bend.get("fixed_panel_id").and_then(Value::as_i64) {
            vals.push(v);
        }
        if let Some(v) = bend.get("moving_panel_id").and_then(Value::as_i64) {
            vals.push(v);
        }
        if let Some(arr) = bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
        {
            for item in arr {
                if let Some(v) = item.as_i64() {
                    vals.push(v);
                }
            }
        }
        for panel in vals {
            if let Some(&mate) = mates.get(&panel) {
                if !flat_ids.contains(&panel) && flat_ids.contains(&mate) {
                    aliases.insert(panel.to_string(), mate);
                }
            }
        }
    }
    aliases
}

// py: classifier/sheet_metal.py::_thickness_mate_face @ 4c0a034f3115
pub fn _thickness_mate_face(
    face: &FaceFeature,
    pairs: &[JsonMap<String, Value>],
    geometry: &StepGeometry,
) -> Option<FaceFeature> {
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("plane") {
            continue;
        }
        let (Some(first_id), Some(second_id)) = (
            pair.get("first").and_then(Value::as_i64),
            pair.get("second").and_then(Value::as_i64),
        ) else {
            continue;
        };
        if face.index == first_id && (second_id as usize) < geometry.face_features.len() {
            return Some(geometry.face_features[second_id as usize].clone());
        }
        if face.index == second_id && (first_id as usize) < geometry.face_features.len() {
            return Some(geometry.face_features[first_id as usize].clone());
        }
    }
    None
}

// py: classifier/sheet_metal.py::_prefer_inward_datum @ d52aa5840a37
pub fn _prefer_inward_datum(
    first: &FaceFeature,
    second: &FaceFeature,
    panels: &[FaceFeature],
) -> FaceFeature {
    let first_score = _toward_blank_score(first, panels);
    let second_score = _toward_blank_score(second, panels);
    if (first_score - second_score).abs() > 1e-6 {
        return if first_score > second_score {
            first.clone()
        } else {
            second.clone()
        };
    }
    if first.area > second.area || (first.area == second.area && first.index <= second.index) {
        first.clone()
    } else {
        second.clone()
    }
}

// py: classifier/sheet_metal.py::_toward_blank_score @ 8b1f00434915
pub fn _toward_blank_score(face: &FaceFeature, panels: &[FaceFeature]) -> f64 {
    let Some(normal) = face.oriented_normal.or(face.normal) else {
        return 0.0;
    };
    py_sum_f64(
        panels.iter().filter_map(|other| {
            if other.index != face.index {
                Some(_dot(normal, _subtract(other.center, face.center)))
            } else {
                None
            }
        }),
        0.0,
    )
}

// py: classifier/sheet_metal.py::_prefer_hub_datum @ 154ae266c1cd
pub fn _prefer_hub_datum(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    candidates: &[FaceFeature],
) -> FaceFeature {
    let adjacency = _neighbors(geometry);
    let mut degree: BTreeMap<i64, usize> = BTreeMap::new();
    for (first_id, second_id) in _cylinder_panel_links(geometry, pairs, Some(&adjacency)) {
        *degree.entry(first_id).or_insert(0) += 1;
        *degree.entry(second_id).or_insert(0) += 1;
    }
    candidates
        .iter()
        .max_by(|a, b| {
            let da = degree.get(&a.index).copied().unwrap_or(0);
            let db = degree.get(&b.index).copied().unwrap_or(0);
            da.cmp(&db)
                .then_with(|| a.area.total_cmp(&b.area))
                .then_with(|| {
                    _toward_blank_score(a, candidates)
                        .total_cmp(&_toward_blank_score(b, candidates))
                })
                .then_with(|| (-a.index).cmp(&(-b.index)))
        })
        .unwrap()
        .clone()
}

// py: classifier/sheet_metal.py::_cylinder_panel_links @ 0f25a560583e
pub fn _cylinder_panel_links(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    adjacency: Option<&BTreeMap<i64, BTreeSet<i64>>>,
) -> Vec<(i64, i64)> {
    let owned_adj;
    let adj = match adjacency {
        Some(a) => a,
        None => {
            owned_adj = _neighbors(geometry);
            &owned_adj
        }
    };
    let mut links: Vec<(i64, i64)> = Vec::new();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("cylinder") {
            continue;
        }
        let panels = _adjacent_planar_panels(geometry, pair, adj, Some(pairs));
        if panels.len() >= 2 {
            links.push((panels[0], panels[1]));
        }
    }
    links
}

// py: classifier/sheet_metal.py::_adjacent_planar_panels @ 9baa2b0306c9
pub fn _adjacent_planar_panels(
    geometry: &StepGeometry,
    pair: &JsonMap<String, Value>,
    adjacency: &BTreeMap<i64, BTreeSet<i64>>,
    pairs: Option<&[JsonMap<String, Value>]>,
) -> Vec<i64> {
    let i1 = pair.get("first").and_then(Value::as_i64).unwrap_or(0) as usize;
    let i2 = pair.get("second").and_then(Value::as_i64).unwrap_or(0) as usize;
    let first = &geometry.face_features[i1];
    let second = &geometry.face_features[i2];
    let inner = if first.radius.unwrap_or(0.0) <= second.radius.unwrap_or(0.0) {
        first
    } else {
        second
    };
    let axis = inner.axis_direction.or(second.axis_direction);
    let pairs_slice = pairs.unwrap_or(&[]);
    let skins = _proven_skin_ids(geometry, pairs_slice, _number(pair.get("thickness")));

    let candidates = |bend_faces: &[i64]| -> Vec<i64> {
        let mut adj_ids: BTreeSet<i64> = BTreeSet::new();
        for bf in bend_faces {
            if let Some(nbrs) = adjacency.get(bf) {
                adj_ids.extend(nbrs.iter().copied());
            }
        }
        _rank_bend_panel_faces(
            &geometry.face_features,
            &adj_ids,
            axis,
            &skins,
            inner.body_id,
        )
    };

    let panels = candidates(&[inner.index]);
    if panels.iter().filter(|fid| skins.contains(fid)).count() >= 2 {
        return panels;
    }
    // The other cylinder skin can supply a missing panel. Collapse skin mates
    // so two sides of one wall cannot occupy both panel slots.
    let combined = candidates(&[inner.index, first.index, second.index]);
    let mut mates: BTreeMap<i64, i64> = BTreeMap::new();
    for skin_pair in pairs_slice {
        if skin_pair.get("kind").and_then(Value::as_str) == Some("plane") {
            if let (Some(a), Some(b)) = (
                skin_pair.get("first").and_then(Value::as_i64),
                skin_pair.get("second").and_then(Value::as_i64),
            ) {
                if skins.contains(&a) && skins.contains(&b) {
                    mates.insert(a, b);
                    mates.insert(b, a);
                }
            }
        }
    }
    let mut selected: Vec<i64> = if let Some(&first_panel) = panels.first() {
        if skins.contains(&first_panel) {
            vec![first_panel]
        } else {
            Vec::new()
        }
    } else {
        Vec::new()
    };
    for face_id in combined {
        let mate_taken = mates
            .get(&face_id)
            .map(|m| selected.contains(m))
            .unwrap_or(false);
        if !selected.contains(&face_id) && !mate_taken {
            selected.push(face_id);
        }
    }
    selected
}

// py: classifier/sheet_metal.py::_rank_bend_panel_faces @ e51b726266d8
pub fn _rank_bend_panel_faces(
    faces: &[FaceFeature],
    adjacent_ids: &BTreeSet<i64>,
    axis: Option<(f64, f64, f64)>,
    skin_ids: &BTreeSet<i64>,
    body_id: i64,
) -> Vec<i64> {
    let Some(raw_axis) = axis else {
        return Vec::new();
    };
    if !raw_axis.0.is_finite()
        || !raw_axis.1.is_finite()
        || !raw_axis.2.is_finite()
        || _dot(raw_axis, raw_axis) <= 1e-12
    {
        return Vec::new();
    }
    let axis_u = _unit(raw_axis);
    let by_id: BTreeMap<i64, &FaceFeature> = faces.iter().map(|f| (f.index, f)).collect();
    let mut candidates: Vec<i64> = Vec::new();
    for &face_id in adjacent_ids {
        let Some(&face) = by_id.get(&face_id) else {
            continue;
        };
        if face.surface_type != "plane" || face.body_id != body_id {
            continue;
        }
        let Some(normal) = face.normal.or(face.oriented_normal) else {
            continue;
        };
        if !normal.0.is_finite()
            || !normal.1.is_finite()
            || !normal.2.is_finite()
            || _dot(normal, normal) <= 1e-12
        {
            continue;
        }
        if _dot(_unit(normal), axis_u).abs() >= 0.99 {
            continue;
        }
        candidates.push(face_id);
    }
    candidates.sort_by(|&a, &b| {
        let a_not_skin = !skin_ids.contains(&a);
        let b_not_skin = !skin_ids.contains(&b);
        a_not_skin
            .cmp(&b_not_skin)
            .then_with(|| (-by_id[&a].area).total_cmp(&(-by_id[&b].area)))
            .then_with(|| a.cmp(&b))
    });
    candidates
}

// py: classifier/sheet_metal.py::_proven_skin_ids @ 764404f79fa9
pub fn _proven_skin_ids(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
) -> BTreeSet<i64> {
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();
    let mut result: BTreeSet<i64> = BTreeSet::new();
    let Some(thickness) = thickness else {
        return result;
    };
    if thickness <= 0.0 {
        return result;
    }
    for pair in pairs {
        let Some(spacing) = _number(pair.get("thickness")) else {
            continue;
        };
        if pair.get("kind").and_then(Value::as_str) != Some("plane") {
            continue;
        }
        if (spacing - thickness).abs() > 0.01_f64.max(thickness * 0.03) {
            continue;
        }
        let (Some(i1), Some(i2)) = (
            pair.get("first").and_then(Value::as_i64),
            pair.get("second").and_then(Value::as_i64),
        ) else {
            continue;
        };
        let (Some(&a), Some(&b)) = (by_id.get(&i1), by_id.get(&i2)) else {
            continue;
        };
        if a.index == b.index || a.body_id != b.body_id {
            continue;
        }
        if a.surface_type != "plane" || b.surface_type != "plane" {
            continue;
        }
        let (Some(first_normal), Some(second_normal)) = (
            a.normal.or(a.oriented_normal),
            b.normal.or(b.oriented_normal),
        ) else {
            continue;
        };
        let all_finite = [
            first_normal.0,
            first_normal.1,
            first_normal.2,
            second_normal.0,
            second_normal.1,
            second_normal.2,
            a.center.0,
            a.center.1,
            a.center.2,
            b.center.0,
            b.center.1,
            b.center.2,
            a.area,
            b.area,
        ]
        .iter()
        .all(|v| v.is_finite());
        if !all_finite || a.area.min(b.area) <= 0.0 {
            continue;
        }
        if _dot(first_normal, first_normal).min(_dot(second_normal, second_normal)) <= 1e-12 {
            continue;
        }
        let normal = _unit(first_normal);
        if _dot(normal, _unit(second_normal)).abs() < 0.99 {
            continue;
        }
        let measured_spacing = _dot(_subtract(a.center, b.center), normal).abs();
        if (measured_spacing - thickness).abs() > 0.01_f64.max(thickness * 0.03) {
            continue;
        }
        result.insert(a.index);
        result.insert(b.index);
    }
    result
}

// py: classifier/sheet_metal.py::_bend_panel_mapping_issues @ aece067d4920
pub fn _bend_panel_mapping_issues(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    bends: &[JsonMap<String, Value>],
    thickness: Option<f64>,
) -> Vec<JsonMap<String, Value>> {
    let skins = _proven_skin_ids(geometry, pairs, thickness);
    // Opposite skins identify the same physical panel.
    let mut representatives: BTreeMap<i64, i64> = skins.iter().map(|&fid| (fid, fid)).collect();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) == Some("plane") {
            if let (Some(a), Some(b)) = (
                pair.get("first").and_then(Value::as_i64),
                pair.get("second").and_then(Value::as_i64),
            ) {
                if skins.contains(&a) && skins.contains(&b) {
                    let rep = a.min(b);
                    representatives.insert(a, rep);
                    representatives.insert(b, rep);
                }
            }
        }
    }

    let mut grouped: BTreeMap<(i64, i64, i64), Vec<&JsonMap<String, Value>>> = BTreeMap::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    let adjacency = _neighbors(geometry);
    let by_id: BTreeMap<i64, &FaceFeature> = geometry
        .face_features
        .iter()
        .map(|f| (f.index, f))
        .collect();

    for bend in bends {
        let fixed = bend.get("fixed_panel_id").and_then(Value::as_i64);
        let moving = bend.get("moving_panel_id").and_then(Value::as_i64);
        let movers: Vec<Option<i64>> = match bend
            .get("segment_moving_panel_ids")
            .and_then(Value::as_array)
            .filter(|a| !a.is_empty())
        {
            Some(arr) => arr.iter().map(Value::as_i64).collect(),
            None => vec![moving],
        };
        let mut panel_ids: Vec<Option<i64>> = Vec::with_capacity(2 + movers.len());
        panel_ids.push(fixed);
        panel_ids.push(moving);
        panel_ids.extend(movers.iter().copied());

        let mut invalid: Vec<Option<i64>> = panel_ids
            .iter()
            .copied()
            .filter(|fid| fid.map(|id| !skins.contains(&id)).unwrap_or(true))
            .collect();
        let allowed = _rank_bend_panel_faces(
            &geometry.face_features,
            &skins,
            vec3_from_val(bend.get("axis_direction")),
            &skins,
            bend.get("body_id").and_then(Value::as_i64).unwrap_or(0),
        );
        for &fid in &panel_ids {
            if !fid.map(|id| allowed.contains(&id)).unwrap_or(false) {
                invalid.push(fid);
            }
        }
        let sources: Vec<i64> = bend
            .get("source_face_ids")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        let mut adjacent_skins: BTreeSet<i64> = BTreeSet::new();
        for source_id in sources {
            let is_plane = by_id
                .get(&source_id)
                .map(|f| f.surface_type == "plane")
                .unwrap_or(false);
            if is_plane {
                if let Some(&rep) = representatives.get(&source_id) {
                    adjacent_skins.insert(rep);
                }
            } else if let Some(nbrs) = adjacency.get(&source_id) {
                for &fid in nbrs {
                    if let Some(&rep) = representatives.get(&fid) {
                        adjacent_skins.insert(rep);
                    }
                }
            }
        }
        for &fid in &panel_ids {
            let rep_ok = fid
                .and_then(|id| representatives.get(&id))
                .map(|rep| adjacent_skins.contains(rep))
                .unwrap_or(false);
            if !rep_ok {
                invalid.push(fid);
            }
        }
        let same_panel = fixed
            .and_then(|f| representatives.get(&f))
            .map(|&f_rep| {
                movers.iter().any(|m_opt| {
                    m_opt
                        .and_then(|m| representatives.get(&m))
                        .map(|&m_rep| f_rep == m_rep)
                        .unwrap_or(false)
                })
            })
            .unwrap_or(false);

        if !invalid.is_empty() || fixed == moving || same_panel {
            let faces: BTreeSet<i64> = panel_ids.iter().filter_map(|&v| v).collect();
            let panel_ids_str = format!(
                "[{}]",
                panel_ids
                    .iter()
                    .map(|v| match v {
                        Some(id) => id.to_string(),
                        None => "None".to_string(),
                    })
                    .collect::<Vec<_>>()
                    .join(", ")
            );
            let bid = bend.get("id").and_then(Value::as_str).unwrap_or("");
            issues.push(_issue(
                "bend_panel_mapping_ambiguous",
                "block",
                &format!("{bid} maps to faces {panel_ids_str}. The skin panel pair is not proven."),
                Some(faces.into_iter().map(Value::from).collect()),
                None,
            ));
        }

        let unique_movers: BTreeSet<i64> = movers.iter().filter_map(|&v| v).collect();
        let body_id = bend.get("body_id").and_then(Value::as_i64).unwrap_or(0);
        let bend_id_str = bend.get("id").and_then(Value::as_str).unwrap_or("");
        for mover in unique_movers {
            let (Some(&f_rep), Some(&m_rep)) = (
                fixed.and_then(|f| representatives.get(&f)),
                representatives.get(&mover),
            ) else {
                continue;
            };
            let (lo, hi) = if f_rep <= m_rep {
                (f_rep, m_rep)
            } else {
                (m_rep, f_rep)
            };
            let entry = grouped.entry((body_id, lo, hi)).or_default();
            if !entry
                .iter()
                .any(|item| item.get("id").and_then(Value::as_str) == Some(bend_id_str))
            {
                entry.push(bend);
            }
        }
    }

    for ((_, first, second), linked) in grouped {
        if linked.len() < 2 {
            continue;
        }
        let names = linked
            .iter()
            .filter_map(|bend| bend.get("id").and_then(Value::as_str))
            .collect::<Vec<_>>()
            .join(", ");
        let mut faces: BTreeSet<i64> = BTreeSet::new();
        for bend in &linked {
            if let Some(id) = bend.get("fixed_panel_id").and_then(Value::as_i64) {
                faces.insert(id);
            }
            if let Some(id) = bend.get("moving_panel_id").and_then(Value::as_i64) {
                faces.insert(id);
            }
            if let Some(arr) = bend
                .get("segment_moving_panel_ids")
                .and_then(Value::as_array)
            {
                for v in arr {
                    if let Some(id) = v.as_i64() {
                        faces.insert(id);
                    }
                }
            }
        }
        let faces_vec: Vec<i64> = faces.into_iter().collect();
        let faces_str = format!(
            "[{}]",
            faces_vec
                .iter()
                .map(i64::to_string)
                .collect::<Vec<_>>()
                .join(", ")
        );
        issues.push(_issue(
            "bend_panel_mapping_ambiguous",
            "block",
            &format!(
                "{names} map to the same skin panel pair {{{first}, {second}}}. Faces: {faces_str}."
            ),
            Some(faces_vec.into_iter().map(Value::from).collect()),
            None,
        ));
    }
    issues
}

// py: classifier/sheet_metal.py::_panel_distance_from_datum @ 8389dc12b559
pub fn _panel_distance_from_datum(
    links: &[(i64, i64)],
    datum_id: Option<i64>,
) -> BTreeMap<i64, usize> {
    let Some(datum_id) = datum_id else {
        return BTreeMap::new();
    };
    let mut graph: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first_id, second_id) in links {
        graph.entry(first_id).or_default().insert(second_id);
        graph.entry(second_id).or_default().insert(first_id);
    }
    let mut distances: BTreeMap<i64, usize> = BTreeMap::new();
    distances.insert(datum_id, 0);
    let mut queue: VecDeque<i64> = VecDeque::new();
    queue.push_back(datum_id);
    while let Some(current) = queue.pop_front() {
        let cur_dist = distances[&current];
        if let Some(nbrs) = graph.get(&current) {
            for &neighbor in nbrs {
                if distances.contains_key(&neighbor) {
                    continue;
                }
                distances.insert(neighbor, cur_dist + 1);
                queue.push_back(neighbor);
            }
        }
    }
    distances
}

// py: classifier/sheet_metal.py::_root_relative_panels @ 38fddea9097d
pub fn _root_relative_panels(
    first_id: i64,
    second_id: i64,
    distances: &BTreeMap<i64, usize>,
    geometry: &StepGeometry,
) -> (i64, i64) {
    let first_dist = distances.get(&first_id).copied();
    let second_dist = distances.get(&second_id).copied();
    if let (Some(fd), Some(sd)) = (first_dist, second_dist) {
        if fd != sd {
            return if fd < sd {
                (first_id, second_id)
            } else {
                (second_id, first_id)
            };
        }
    }
    let first_area = geometry.face_features[first_id as usize].area;
    let second_area = geometry.face_features[second_id as usize].area;
    if first_area != second_area {
        return if first_area > second_area {
            (first_id, second_id)
        } else {
            (second_id, first_id)
        };
    }
    if first_id <= second_id {
        (first_id, second_id)
    } else {
        (second_id, first_id)
    }
}

// py: classifier/sheet_metal.py::_datum_payload @ 83ade19c293c
pub fn _datum_payload(face: Option<&FaceFeature>) -> Option<JsonMap<String, Value>> {
    let face = face?;
    let normal = face
        .oriented_normal
        .or(face.normal)
        .unwrap_or((0.0, 0.0, 1.0));
    let mut out = JsonMap::new();
    out.insert("face_id".to_string(), Value::from(face.index));
    out.insert("origin".to_string(), vec3_to_val(face.center));
    out.insert("normal".to_string(), vec3_to_val(normal));
    out.insert(
        "front_label".to_string(),
        Value::String("Front (UP)".to_string()),
    );
    out.insert(
        "back_label".to_string(),
        Value::String("Back (DOWN)".to_string()),
    );
    out.insert("flippable".to_string(), Value::Bool(true));
    out.insert("flipped".to_string(), Value::Bool(false));
    out.insert(
        "selection_basis".to_string(),
        Value::String("hub_inward_planar_panel".to_string()),
    );
    Some(out)
}

// py: classifier/sheet_metal.py::_a_side_panel_ids @ 269b48cc505a
pub fn _a_side_panel_ids(
    panel_ids: &[i64],
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    datum_face: Option<&FaceFeature>,
) -> Vec<i64> {
    let mut seen: Vec<i64> = Vec::new();
    for &panel_id in panel_ids {
        if let Some(a_side_id) =
            super::part_02::_a_side_face_id(Some(panel_id), geometry, Some(pairs), datum_face)
        {
            if !seen.contains(&a_side_id) {
                seen.push(a_side_id);
            }
        }
    }
    seen
}

// py: classifier/sheet_metal.py::_a_side_cylinder_links @ d808c3e57de7
pub fn _a_side_cylinder_links(
    links: Vec<(i64, i64)>,
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    datum_face: Option<&FaceFeature>,
) -> Vec<(i64, i64)> {
    let Some(df) = datum_face else {
        return links;
    };
    let distances = _panel_distance_from_datum(&links, Some(df.index));
    let mut remapped: Vec<(i64, i64)> = Vec::with_capacity(links.len());
    for (first_id, second_id) in links {
        if distances.contains_key(&first_id) || distances.contains_key(&second_id) {
            remapped.push((first_id, second_id));
            continue;
        }
        let panels = _a_side_panel_ids(&[first_id, second_id], geometry, pairs, Some(df));
        if panels.len() >= 2 {
            remapped.push((panels[0], panels[1]));
        } else {
            remapped.push((first_id, second_id));
        }
    }
    remapped
}

// py: classifier/sheet_metal.py::_cylindrical_bends @ f3cbf1182d7e
pub fn _cylindrical_bends(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
    datum_face: Option<&FaceFeature>,
    k_factor: f64,
) -> Vec<JsonMap<String, Value>> {
    let mut result: Vec<JsonMap<String, Value>> = Vec::new();
    let adjacency = _neighbors(geometry);
    let raw_links = _cylinder_panel_links(geometry, pairs, Some(&adjacency));
    let links = _a_side_cylinder_links(raw_links, geometry, pairs, datum_face);
    let distances = _panel_distance_from_datum(&links, datum_face.map(|df| df.index));

    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("cylinder") {
            continue;
        }
        let i1 = pair.get("first").and_then(Value::as_i64).unwrap_or(0) as usize;
        let i2 = pair.get("second").and_then(Value::as_i64).unwrap_or(0) as usize;
        let first = &geometry.face_features[i1];
        let second = &geometry.face_features[i2];
        let (inner, outer) = if first.radius.unwrap_or(0.0) <= second.radius.unwrap_or(0.0) {
            (first, second)
        } else {
            (second, first)
        };
        let measured_thickness = _number(pair.get("thickness")).or(thickness);
        let mut adjacent_panels = _adjacent_planar_panels(geometry, pair, &adjacency, Some(pairs));
        if datum_face.is_some()
            && adjacent_panels.len() >= 2
            && !distances.contains_key(&adjacent_panels[0])
            && !distances.contains_key(&adjacent_panels[1])
        {
            let mapped = _a_side_panel_ids(&adjacent_panels, geometry, pairs, datum_face);
            if mapped.len() >= 2 {
                adjacent_panels = mapped;
            }
        }
        let (fixed, moving) = if adjacent_panels.len() >= 2 {
            let (f, m) =
                _root_relative_panels(adjacent_panels[0], adjacent_panels[1], &distances, geometry);
            (Some(f), Some(m))
        } else {
            (
                adjacent_panels.first().copied(),
                adjacent_panels.get(1).copied(),
            )
        };
        let axis = inner
            .axis_direction
            .or(outer.axis_direction)
            .unwrap_or((1.0, 0.0, 0.0));
        let face_set: BTreeSet<i64> = [first.index, second.index].into_iter().collect();
        let (start, end, length) = _axis_extent(geometry, &face_set, axis);
        let angular_span = first
            .angular_span
            .unwrap_or(0.0)
            .max(second.angular_span.unwrap_or(0.0));
        let fixed_face = fixed.and_then(|id| geometry.face_features.get(id as usize));
        let moving_face = moving.and_then(|id| geometry.face_features.get(id as usize));
        let (rotation, direction) = _signed_rotation(
            geometry,
            fixed,
            moving,
            axis,
            datum_face,
            if angular_span > 1e-9 {
                Some(angular_span.to_degrees())
            } else {
                None
            },
            Some(moving_face.map(|f| f.area).unwrap_or(0.0)),
            Some(fixed_face.map(|f| f.area).unwrap_or(0.0)),
            Some(pairs),
            Some(&distances),
        );
        let radius = inner.radius.unwrap_or(0.0);
        let mut ba_input = JsonMap::new();
        ba_input.insert("rotation_angle".to_string(), Value::from(rotation));
        ba_input.insert("inside_radius".to_string(), Value::from(radius));
        ba_input.insert(
            "thickness".to_string(),
            measured_thickness.map(Value::from).unwrap_or(Value::Null),
        );
        let zone = _bend_allowance(&ba_input, k_factor);

        let mut pos = JsonMap::new();
        pos.insert("start".to_string(), vec3_to_val(start));
        pos.insert("end".to_string(), vec3_to_val(end));
        pos.insert(
            "midpoint".to_string(),
            Value::Array(vec![
                Value::from(py_round((start.0 + end.0) / 2.0, 9)),
                Value::from(py_round((start.1 + end.1) / 2.0, 9)),
                Value::from(py_round((start.2 + end.2) / 2.0, 9)),
            ]),
        );

        let proven = fixed.is_some() && moving.is_some();
        let mut row = JsonMap::new();
        row.insert(
            "id".to_string(),
            Value::String(format!("BEND-{}", result.len() + 1)),
        );
        row.insert("body_id".to_string(), Value::from(inner.body_id));
        row.insert(
            "source_face_ids".to_string(),
            Value::Array(vec![Value::from(first.index), Value::from(second.index)]),
        );
        row.insert("position".to_string(), Value::Object(pos));
        row.insert("axis_direction".to_string(), vec3_to_val(axis));
        row.insert("flat_centerline".to_string(), Value::Null);
        row.insert(
            "fixed_panel_id".to_string(),
            fixed.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert(
            "moving_panel_id".to_string(),
            moving.map(Value::from).unwrap_or(Value::Null),
        );
        row.insert(
            "rotation_angle".to_string(),
            Value::from(py_round(rotation, 6)),
        );
        row.insert(
            "inside_angle".to_string(),
            Value::from(py_round((180.0 - rotation.abs()).max(0.0), 6)),
        );
        row.insert(
            "inside_radius".to_string(),
            Value::from(py_round(radius, 6)),
        );
        row.insert(
            "outside_radius".to_string(),
            Value::from(py_round(radius + measured_thickness.unwrap_or(0.0), 6)),
        );
        row.insert(
            "thickness".to_string(),
            measured_thickness
                .map(|t| Value::from(py_round(t, 6)))
                .unwrap_or(Value::Null),
        );
        row.insert("length".to_string(), Value::from(py_round(length, 6)));
        row.insert(
            "bend_zone_width".to_string(),
            Value::from(py_round(zone, 6)),
        );
        row.insert(
            "direction".to_string(),
            Value::String(direction.to_string()),
        );
        row.insert(
            "direction_label".to_string(),
            Value::String(
                if direction == "up" {
                    "Front (UP)"
                } else {
                    "Back (DOWN)"
                }
                .to_string(),
            ),
        );
        row.insert(
            "confidence".to_string(),
            Value::String(if proven { "high" } else { "review" }.to_string()),
        );
        row.insert(
            "review_reasons".to_string(),
            if proven {
                Value::Array(vec![])
            } else {
                Value::Array(vec![Value::String(
                    "adjacent_panel_pair_not_proven".to_string(),
                )])
            },
        );
        // A near-concentric bend accepted within the shop tolerance (#70).
        if let Some(st) = pair.get("skin_tolerance") {
            if !st.is_null() {
                row.insert("skin_tolerance".to_string(), st.clone());
            }
        }
        result.push(row);
    }
    result
}
