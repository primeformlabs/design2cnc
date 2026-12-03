//! Authoritative turning profile extraction and dual-run coverage verification.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

use d2cnc_classifier::models::{FaceFeature, StepGeometry};
use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, Value};

use crate::geometry_service::{
    acceptance_budgets, budget_value, section_material_region, section_region_to_turning_polylines,
    verify_cam_profile_against_solid, GeometryServiceResult, CAM_PROFILE_REPRESENTATION_ID,
};
use crate::models::{
    ExcludedGeometry, ProfilePoint, ProfileSchemaVersion, ProfileSegment, SegmentKind, Side,
    TurningProfile,
};
use crate::thread_geometry::detect_modeled_threads;

// Candidate filters (loose) — not final acceptance
pub const COAXIAL_DOT_MIN: f64 = 0.999;
pub const AXIS_DISTANCE_TOL_MM: f64 = 0.25;

// Final geometric acceptance tolerances (stricter than candidate filters)
pub const ACCEPT_RADIUS_TOL_MM: f64 = 0.15;
pub const ACCEPT_AXIS_DOT_MIN: f64 = 0.9995; // ~1.8°
pub const ACCEPT_PLANE_DOT_MIN: f64 = 0.995;
pub const SOLID_COMPARE_VERTEX_FAIL_RATIO: f64 = 0.02;
pub const SOLID_COMPARE_MIN_FAIL_COUNT: usize = 3;
pub const SOLID_COMPARE_AREA_FAIL_RATIO: f64 = 0.03;

pub const Z_MERGE_TOL_MM: f64 = 0.15;
pub const RADIUS_MERGE_TOL_MM: f64 = 0.05;
pub const GROOVE_MAX_WIDTH_MM: f64 = 6.0;
pub const GROOVE_MIN_DEPTH_MM: f64 = 0.4;
pub const FILLET_MAX_LENGTH_MM: f64 = 8.0;
pub const CHAMFER_SLOPE_MIN: f64 = 0.15; // |dr|/dz
pub const MIN_FEATURE_LENGTH_MM: f64 = 0.05;
pub const SMALL_FACE_AREA_MM2: f64 = 1.0;

fn acceptance_budgets_json() -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    for (k, v) in acceptance_budgets() {
        out.insert(k, Value::from(v));
    }
    out
}

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn val_i64(v: Option<&Value>) -> Option<i64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_i64()
        .or_else(|| v.as_u64().and_then(|u| i64::try_from(u).ok()))
}

fn parse_vec3(v: Option<&Value>) -> Option<(f64, f64, f64)> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some((
        val_f64(arr.first())?,
        val_f64(arr.get(1))?,
        val_f64(arr.get(2))?,
    ))
}

fn issue_map(
    code: &str,
    severity: Option<&str>,
    message: impl Into<String>,
) -> JsonMap<String, Value> {
    let mut m = JsonMap::new();
    m.insert("code".to_string(), Value::String(code.to_string()));
    if let Some(sev) = severity {
        m.insert("severity".to_string(), Value::String(sev.to_string()));
    }
    m.insert("message".to_string(), Value::String(message.into()));
    m
}

// py: lathe_cam/profile.py::extract_turning_profile @ eb12eb90d5e7
pub fn extract_turning_profile(
    geometry: &StepGeometry,
    spin_test: Option<&JsonMap<String, Value>>,
    mut progress: Option<&mut dyn FnMut(&str)>,
) -> TurningProfile {
    if geometry.body_count != 1 {
        let mut p = TurningProfile {
            coverage_status: "unresolved".to_string(),
            issues: vec![issue_map(
                "unsupported_body_count",
                Some("error"),
                format!(
                    "Expected one solid for lathe CAM; found {}. Select an individual component before planning.",
                    geometry.body_count
                ),
            )],
            ..TurningProfile::default()
        };
        let _ = &mut p;
        return p;
    }
    if let Some(cb) = progress.as_mut() {
        cb("Inspecting modeled helical threads");
    }
    let threads = detect_modeled_threads(geometry, false).unwrap_or_default();
    if !threads.is_empty() {
        let (origin, direction) =
            _resolve_axis(geometry, spin_test).unwrap_or(((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)));
        let (rotational, rejects) = _coaxial_rotational_faces(geometry, origin, direction);
        let included_ids: BTreeSet<i64> = rotational.iter().map(|f| f.index).collect();
        let ledger =
            _classify_excluded_faces(geometry, origin, direction, &included_ids, &rejects, &[]);
        let sides_set: BTreeSet<String> = threads
            .iter()
            .filter_map(|t| t.get("side").and_then(Value::as_str).map(str::to_string))
            .collect();
        let sides = sides_set.into_iter().collect::<Vec<_>>().join(", ");

        let mut face_ids_set: BTreeSet<i64> = BTreeSet::new();
        for t in &threads {
            if let Some(arr) = t.get("face_ids").and_then(Value::as_array) {
                for v in arr {
                    if let Some(fid) = val_i64(Some(v)) {
                        face_ids_set.insert(fid);
                    }
                }
            }
        }
        let mut issue = issue_map(
            "unsupported_modeled_thread",
            Some("error"),
            format!(
                "Modeled helical threads detected ({sides}). The revolved profile cannot represent these surfaces. Preparation, synchronized thread removal, finished-STEP comparison and teaching NC are evaluated by the thread pipeline; see its current operation results."
            ),
        );
        issue.insert(
            "face_ids".to_string(),
            Value::Array(face_ids_set.into_iter().map(Value::from).collect()),
        );

        let turning_surface_candidates: Vec<JsonMap<String, Value>> = rotational
            .iter()
            .map(|f| {
                let mut m = JsonMap::new();
                m.insert("face_id".to_string(), Value::from(f.index));
                m.insert(
                    "surface_type".to_string(),
                    Value::String(f.surface_type.clone()),
                );
                m.insert(
                    "radius_mm".to_string(),
                    f.radius.map(Value::from).unwrap_or(Value::Null),
                );
                m.insert(
                    "status".to_string(),
                    Value::String("candidate_only".to_string()),
                );
                m
            })
            .collect();

        let mut solid_compare = JsonMap::new();
        solid_compare.insert("status".to_string(), Value::String("not_run".to_string()));
        solid_compare.insert(
            "reason".to_string(),
            Value::String("unsupported_modeled_thread".to_string()),
        );
        solid_compare.insert("certifies_complete".to_string(), Value::Bool(false));

        return TurningProfile {
            axis_origin: origin,
            axis_direction: direction,
            coverage_status: "incomplete".to_string(),
            coverage_method: "unsupported_helical_brep".to_string(),
            extraction_method: "thread_geometry_rejected_before_revolve".to_string(),
            complete_part_geometry_verified: false,
            thread_geometry: threads,
            turning_surface_candidates,
            excluded_geometry: ledger.get("excluded").cloned().unwrap_or_default(),
            unresolved_geometry: ledger.get("unresolved").cloned().unwrap_or_default(),
            issues: vec![issue],
            solid_compare,
            ..TurningProfile::default()
        };
    }

    if let Some(cb) = progress.as_mut() {
        cb("Extracting coaxial face intervals");
    }
    let face_profile = extract_turning_profile_face_intervals(geometry, spin_test);
    let mut fi_map = JsonMap::new();
    fi_map.insert(
        "od_count".to_string(),
        Value::from(face_profile.od_polyline.len() as i64),
    );
    fi_map.insert(
        "id_count".to_string(),
        Value::from(face_profile.id_polyline.len() as i64),
    );
    fi_map.insert("max_od_mm".to_string(), Value::from(face_profile.max_od_mm));
    fi_map.insert(
        "length_mm".to_string(),
        Value::from(face_profile.overall_length_mm),
    );
    fi_map.insert(
        "coverage_status_legacy_screen".to_string(),
        face_profile
            .solid_compare
            .get("status")
            .cloned()
            .unwrap_or(Value::Null),
    );
    let mut dual = JsonMap::new();
    dual.insert("face_intervals".to_string(), Value::Object(fi_map));

    let mut profile = face_profile.clone();
    profile.extraction_method = "face_intervals".to_string();
    profile.verified_profile_representation_id = CAM_PROFILE_REPRESENTATION_ID.to_string();
    profile.acceptance_budgets = acceptance_budgets_json();

    if geometry.shape_ref().is_some() && !profile.od_polyline.is_empty() {
        if let Some(cb) = progress.as_mut() {
            cb("Sectioning the STEP solid");
        }
        let section_res =
            section_material_region(geometry, profile.axis_origin, profile.axis_direction);
        let mut sec_dual = JsonMap::new();
        sec_dual.insert(
            "status".to_string(),
            Value::String(section_res.status.clone()),
        );
        sec_dual.insert(
            "reason".to_string(),
            Value::String(section_res.reason.clone()),
        );
        sec_dual.insert(
            "diagnostics".to_string(),
            Value::Object(section_res.diagnostics.clone()),
        );
        dual.insert("section".to_string(), Value::Object(sec_dual));

        if section_res.status == "ok" {
            let conv = section_region_to_turning_polylines(&section_res.payload);
            let mut conv_dual = JsonMap::new();
            conv_dual.insert("status".to_string(), Value::String(conv.status.clone()));
            conv_dual.insert("reason".to_string(), Value::String(conv.reason.clone()));
            conv_dual.insert(
                "diagnostics".to_string(),
                Value::Object(conv.diagnostics.clone()),
            );
            dual.insert("section_conversion".to_string(), Value::Object(conv_dual));

            if conv.status == "unsupported_profile_representation" {
                profile.issues.push(issue_map(
                    "unsupported_profile_representation",
                    Some("error"),
                    conv.reason.clone(),
                ));
                profile
                    .quality_flags
                    .push("unsupported_profile_representation".to_string());
            } else if conv.status == "ok" {
                let sec_od: Vec<ProfilePoint> = conv
                    .payload
                    .get("od_polyline")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|p| {
                        let m = p.as_object()?;
                        Some(ProfilePoint {
                            z_mm: val_f64(m.get("z_mm"))?,
                            radius_mm: val_f64(m.get("r_mm"))?,
                            side: Side::OD.as_str().to_string(),
                        })
                    })
                    .collect();
                let sec_id: Vec<ProfilePoint> = conv
                    .payload
                    .get("id_polyline")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|p| {
                        let m = p.as_object()?;
                        Some(ProfilePoint {
                            z_mm: val_f64(m.get("z_mm"))?,
                            radius_mm: val_f64(m.get("r_mm"))?,
                            side: Side::ID.as_str().to_string(),
                        })
                    })
                    .collect();
                let geom_diff = _material_polyline_diff(&face_profile.od_polyline, &sec_od);
                dual.insert(
                    "material_geometry_diff".to_string(),
                    Value::Object(geom_diff.clone()),
                );
                let invents_bore = !sec_id.is_empty() && !face_profile.has_bore;
                let drops_bore = face_profile.has_bore && sec_id.is_empty();
                let max_rad_diff = val_f64(geom_diff.get("max_radius_abs_mm")).unwrap_or(999.0);
                // Prefer section only when OD material geometry agrees and bore topology matches.
                let prefer_section = max_rad_diff <= budget_value("section_to_profile_tol_mm")
                    && !invents_bore
                    && !drops_bore;
                if prefer_section {
                    profile = _profile_from_section_polylines(
                        &face_profile,
                        sec_od,
                        sec_id,
                        &section_res.payload,
                    );
                    profile.extraction_method = "section_material_region".to_string();
                    dual.insert(
                        "authoritative".to_string(),
                        Value::String("section_material_region".to_string()),
                    );
                } else {
                    dual.insert(
                        "authoritative".to_string(),
                        Value::String("face_intervals_section_disagrees".to_string()),
                    );
                    let mut blocked = JsonMap::new();
                    blocked.insert("invents_bore".to_string(), Value::Bool(invents_bore));
                    blocked.insert("drops_bore".to_string(), Value::Bool(drops_bore));
                    blocked.insert(
                        "geom_diff_mm".to_string(),
                        geom_diff
                            .get("max_radius_abs_mm")
                            .cloned()
                            .unwrap_or(Value::Null),
                    );
                    dual.insert("prefer_section_blocked".to_string(), Value::Object(blocked));
                    profile
                        .quality_flags
                        .push("section_face_material_diff".to_string());
                }
            }
        }

        // Coverage: verify the CAM-consumed polylines (not vertex screening).
        let od_dicts: Vec<JsonMap<String, Value>> = profile
            .od_polyline
            .iter()
            .map(|p| {
                let mut m = JsonMap::new();
                m.insert("z_mm".to_string(), Value::from(p.z_mm));
                m.insert("r_mm".to_string(), Value::from(p.radius_mm));
                m
            })
            .collect();
        let id_dicts: Vec<JsonMap<String, Value>> = profile
            .id_polyline
            .iter()
            .map(|p| {
                let mut m = JsonMap::new();
                m.insert("z_mm".to_string(), Value::from(p.z_mm));
                m.insert("r_mm".to_string(), Value::from(p.radius_mm));
                m
            })
            .collect();

        if let Some(cb) = progress.as_mut() {
            cb("Comparing revolved profile against the STEP solid");
        }
        let brep_compare = verify_cam_profile_against_solid(
            geometry,
            profile.axis_origin,
            profile.axis_direction,
            &od_dicts,
            if id_dicts.is_empty() {
                None
            } else {
                Some(&id_dicts)
            },
        );
        let mut diag_small = JsonMap::new();
        for (k, v) in &brep_compare.diagnostics {
            if k != "missing" && k != "excess" {
                diag_small.insert(k.clone(), v.clone());
            }
        }
        let mut cam_cmp = JsonMap::new();
        cam_cmp.insert(
            "status".to_string(),
            Value::String(brep_compare.status.clone()),
        );
        cam_cmp.insert(
            "reason".to_string(),
            Value::String(brep_compare.reason.clone()),
        );
        cam_cmp.insert("diagnostics".to_string(), Value::Object(diag_small));
        cam_cmp.insert(
            "missing".to_string(),
            brep_compare
                .diagnostics
                .get("missing")
                .cloned()
                .unwrap_or(Value::Null),
        );
        cam_cmp.insert(
            "excess".to_string(),
            brep_compare
                .diagnostics
                .get("excess")
                .cloned()
                .unwrap_or(Value::Null),
        );
        dual.insert("cam_revolve_compare".to_string(), Value::Object(cam_cmp));
        profile = _apply_brep_coverage(profile, &brep_compare, &face_profile.solid_compare);
    } else {
        // No B-rep: vertex screening may run inside face_intervals but cannot certify.
        profile = _apply_vertex_only_coverage(profile);
    }

    profile
        .solid_compare
        .insert("dual_run".to_string(), Value::Object(dual));
    profile.solid_compare.insert(
        "coverage_method".to_string(),
        Value::String(profile.coverage_method.clone()),
    );
    profile.solid_compare.insert(
        "complete_part_geometry_verified".to_string(),
        Value::Bool(profile.complete_part_geometry_verified),
    );
    profile
}

// py: lathe_cam/profile.py::extract_turning_profile_face_intervals @ 6e6d5813e95a
pub fn extract_turning_profile_face_intervals(
    geometry: &StepGeometry,
    spin_test: Option<&JsonMap<String, Value>>,
) -> TurningProfile {
    let Some((origin, direction)) = _resolve_axis(geometry, spin_test) else {
        let mut sc = JsonMap::new();
        sc.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        sc.insert(
            "reason".to_string(),
            Value::String("no_spin_axis".to_string()),
        );
        return TurningProfile {
            confidence: 0.0,
            quality_flags: vec!["no_spin_axis".to_string()],
            issues: vec![issue_map(
                "no_spin_axis",
                None,
                "No rotational axis available for profile extraction.",
            )],
            coverage_status: "unresolved".to_string(),
            coverage_method: "vertex_screening".to_string(),
            complete_part_geometry_verified: false,
            extraction_method: "face_intervals".to_string(),
            solid_compare: sc,
            acceptance_budgets: acceptance_budgets_json(),
            ..TurningProfile::default()
        };
    };

    let (rotational, candidate_rejects) = _coaxial_rotational_faces(geometry, origin, direction);
    if rotational.is_empty() {
        let ledger = _classify_excluded_faces(
            geometry,
            origin,
            direction,
            &BTreeSet::new(),
            &candidate_rejects,
            &[],
        );
        let mut sc = JsonMap::new();
        sc.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        sc.insert(
            "reason".to_string(),
            Value::String("no_coaxial_faces".to_string()),
        );
        return TurningProfile {
            axis_origin: origin,
            axis_direction: direction,
            confidence: 0.0,
            quality_flags: vec!["no_coaxial_cylinders".to_string()],
            issues: vec![issue_map(
                "no_coaxial_cylinders",
                None,
                "No coaxial cylinder/cone faces found on the spin axis.",
            )],
            excluded_geometry: ledger.get("excluded").cloned().unwrap_or_default(),
            unresolved_geometry: ledger.get("unresolved").cloned().unwrap_or_default(),
            coverage_status: "unresolved".to_string(),
            coverage_method: "vertex_screening".to_string(),
            complete_part_geometry_verified: false,
            extraction_method: "face_intervals".to_string(),
            solid_compare: sc,
            acceptance_budgets: acceptance_budgets_json(),
            ..TurningProfile::default()
        };
    }

    let mut intervals: Vec<JsonMap<String, Value>> = rotational
        .iter()
        .filter_map(|face| _face_interval(face, origin, direction, Some(geometry)))
        .collect();
    if intervals.is_empty() {
        let mut sc = JsonMap::new();
        sc.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        sc.insert(
            "reason".to_string(),
            Value::String("interval_estimation_failed".to_string()),
        );
        return TurningProfile {
            axis_origin: origin,
            axis_direction: direction,
            confidence: 0.2,
            quality_flags: vec!["interval_estimation_failed".to_string()],
            issues: vec![issue_map(
                "interval_estimation_failed",
                None,
                "Could not estimate axial spans for coaxial faces.",
            )],
            coverage_status: "unresolved".to_string(),
            coverage_method: "vertex_screening".to_string(),
            complete_part_geometry_verified: false,
            extraction_method: "face_intervals".to_string(),
            solid_compare: sc,
            acceptance_budgets: acceptance_budgets_json(),
            ..TurningProfile::default()
        };
    }

    // Axial planar end faces (supported facing geometry)
    let (plane_intervals, plane_face_ids) =
        _axial_plane_intervals(geometry, origin, direction, &intervals);
    intervals.extend(plane_intervals);
    intervals = _merge_duplicate_intervals(&intervals);

    let od_intervals: Vec<JsonMap<String, Value>> = intervals
        .iter()
        .filter(|item| item.get("side").and_then(Value::as_str) == Some(Side::OD.as_str()))
        .cloned()
        .collect();
    let id_intervals: Vec<JsonMap<String, Value>> = intervals
        .iter()
        .filter(|item| item.get("side").and_then(Value::as_str) == Some(Side::ID.as_str()))
        .cloned()
        .collect();

    let od_polyline = _intervals_to_polyline(&od_intervals, Side::OD.as_str());
    let id_polyline = _intervals_to_polyline(&id_intervals, Side::ID.as_str());
    let mut segments = _classify_segments(&od_intervals, Side::OD.as_str());
    segments.extend(_classify_segments(&id_intervals, Side::ID.as_str()));
    segments = _mark_grooves_and_undercuts(segments);

    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for item in &intervals {
        if let Some(z0) = val_f64(item.get("z0")) {
            z_min = z_min.min(z0);
            z_max = z_max.max(z0);
        }
        if let Some(z1) = val_f64(item.get("z1")) {
            z_min = z_min.min(z1);
            z_max = z_max.max(z1);
        }
    }
    let mut od_radii: Vec<f64> = Vec::new();
    for item in &od_intervals {
        if let Some(r) = val_f64(item.get("radius")) {
            od_radii.push(r);
        }
        if let Some(r) = val_f64(item.get("radius_end")) {
            od_radii.push(r);
        }
    }
    if od_radii.is_empty() {
        od_radii.push(0.0);
    }
    let mut id_radii: Vec<f64> = Vec::new();
    for item in &id_intervals {
        if let Some(r) = val_f64(item.get("radius")) {
            id_radii.push(r);
        }
        if let Some(r) = val_f64(item.get("radius_end")) {
            id_radii.push(r);
        }
    }

    let mut included_ids: BTreeSet<i64> = BTreeSet::new();
    for item in &intervals {
        if let Some(arr) = item.get("face_ids").and_then(Value::as_array) {
            if !arr.is_empty() {
                for v in arr {
                    if let Some(fid) = val_i64(Some(v)) {
                        included_ids.insert(fid);
                    }
                }
                continue;
            }
        }
        if let Some(fid) = val_i64(item.get("face_id")) {
            included_ids.insert(fid);
        }
    }
    included_ids.extend(plane_face_ids);

    let ledger = _classify_excluded_faces(
        geometry,
        origin,
        direction,
        &included_ids,
        &candidate_rejects,
        &intervals,
    );
    let excluded_list = ledger.get("excluded").cloned().unwrap_or_default();
    let topology_list = ledger.get("topology").cloned().unwrap_or_default();
    let unresolved_list = ledger.get("unresolved").cloned().unwrap_or_default();

    let solid_compare = _compare_turning_solid(
        geometry,
        origin,
        direction,
        &od_polyline,
        &id_polyline,
        z_min,
        z_max,
        &included_ids,
        &excluded_list,
    );

    let mut quality_flags: Vec<String> = Vec::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    if od_polyline.is_empty() {
        issues.push(issue_map(
            "no_turning_od_profile",
            Some("error"),
            "Coaxial internal surfaces were found, but no turned outer profile. An axial bore alone cannot define a verifiable revolved stock/part.",
        ));
    }
    let mut confidence = 0.92_f64;

    if segments
        .iter()
        .any(|seg| seg.kind == SegmentKind::FILLET.as_str())
    {
        quality_flags.push("has_fillet".to_string());
    }
    if segments
        .iter()
        .any(|seg| seg.kind == SegmentKind::UNDERCUT.as_str())
    {
        quality_flags.push("has_undercut".to_string());
        confidence = confidence.min(0.75);
    }
    if segments
        .iter()
        .any(|seg| seg.kind == SegmentKind::UNKNOWN.as_str())
    {
        quality_flags.push("unknown_segments".to_string());
        confidence = confidence.min(0.55);
        issues.push(issue_map(
            "unknown_profile_segment",
            None,
            "Some profile segments could not be classified; treat result as conditional.",
        ));
    }
    if geometry
        .face_features
        .iter()
        .any(|face| face.surface_type == "bspline")
    {
        quality_flags.push("bspline_faces_present".to_string());
        confidence = confidence.min(0.6);
    }

    let non_axi = spin_test
        .and_then(|st| st.get("non_axisymmetric_features"))
        .and_then(Value::as_array)
        .is_some_and(|a| !a.is_empty());
    let mfg_excluded: Vec<&ExcludedGeometry> = excluded_list
        .iter()
        .filter(|row| row.category == "manufacturing")
        .collect();
    if non_axi || !mfg_excluded.is_empty() {
        quality_flags.push("non_axisymmetric_features".to_string());
        confidence = confidence.min(0.65);
        issues.push(issue_map(
            "off_axis_or_non_revolved_geometry",
            Some("error"),
            format!(
                "{} manufacturing-excluded face(s) remain unmanufactured by conventional turning; complete-part validation is blocked.",
                mfg_excluded.len()
            ),
        ));
    }

    // Vertex screening is diagnostic only — never grants complete_within_scope.
    let screen = solid_compare;
    let mut coverage_status = "unresolved".to_string();
    let coverage_method = "vertex_screening".to_string();
    let complete_verified = false;
    issues.push(issue_map(
        "coverage_vertex_screening_only",
        Some("error"),
        "Coverage method is vertex_screening; complete_part_geometry_verified=false. Reconstructed-solid comparison is required for complete_within_scope.",
    ));
    let screen_status = screen.get("status").and_then(Value::as_str).unwrap_or("");
    if screen_status == "unresolved" || !unresolved_list.is_empty() {
        let msg = screen
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or(
                "Whole-solid geometric comparison is inconclusive; complete-part validation blocked.",
            );
        issues.push(issue_map("solid_compare_unresolved", Some("error"), msg));
    } else if screen_status == "fail" || !mfg_excluded.is_empty() {
        if screen_status == "fail" {
            let miss = val_i64(screen.get("missing_count")).unwrap_or(0);
            let exc = val_i64(screen.get("excess_count")).unwrap_or(0);
            issues.push(issue_map(
                "solid_compare_failed",
                Some("error"),
                format!(
                    "Turning representation differs from the solid beyond acceptance bounds (missing={miss}, excess={exc})."
                ),
            ));
        }
        if !mfg_excluded.is_empty() {
            coverage_status = "incomplete".to_string();
        }
    }

    if !topology_list.is_empty() {
        quality_flags.push("topology_split_faces".to_string());
    }

    let mut combined_excluded = excluded_list;
    combined_excluded.extend(topology_list);

    let mut final_sc = screen;
    final_sc.insert(
        "method".to_string(),
        Value::String("vertex_screening".to_string()),
    );
    final_sc.insert("certifies_complete".to_string(), Value::Bool(false));

    let max_od = od_radii.iter().copied().fold(f64::NEG_INFINITY, f64::max) * 2.0;
    let min_od = od_radii.iter().copied().fold(f64::INFINITY, f64::min) * 2.0;
    let max_id = if id_radii.is_empty() {
        0.0
    } else {
        id_radii.iter().copied().fold(f64::NEG_INFINITY, f64::max) * 2.0
    };

    TurningProfile {
        schema_version: ProfileSchemaVersion::V1.as_str().to_string(),
        axis_origin: origin,
        axis_direction: direction,
        z_min_mm: z_min,
        z_max_mm: z_max,
        overall_length_mm: z_max - z_min,
        max_od_mm: max_od,
        min_od_mm: min_od,
        max_id_mm: max_id,
        has_bore: !id_radii.is_empty(),
        od_polyline,
        id_polyline,
        segments,
        confidence,
        quality_flags,
        issues,
        excluded_geometry: combined_excluded,
        unresolved_geometry: unresolved_list,
        solid_compare: final_sc,
        coverage_status,
        coverage_method,
        complete_part_geometry_verified: complete_verified,
        verified_profile_representation_id: CAM_PROFILE_REPRESENTATION_ID.to_string(),
        extraction_method: "face_intervals".to_string(),
        acceptance_budgets: acceptance_budgets_json(),
        ..TurningProfile::default()
    }
}

// py: lathe_cam/profile.py::_apply_vertex_only_coverage @ 35ccb42a4011
pub fn _apply_vertex_only_coverage(mut profile: TurningProfile) -> TurningProfile {
    profile.coverage_method = "vertex_screening".to_string();
    profile.complete_part_geometry_verified = false;
    profile.coverage_status = "unresolved".to_string();
    profile.verified_profile_representation_id = CAM_PROFILE_REPRESENTATION_ID.to_string();
    profile.acceptance_budgets = acceptance_budgets_json();
    let has_code = profile
        .issues
        .iter()
        .any(|i| i.get("code").and_then(Value::as_str) == Some("coverage_vertex_screening_only"));
    if !has_code {
        profile.issues.push(issue_map(
            "coverage_vertex_screening_only",
            Some("error"),
            "coverage_method=vertex_screening; complete_part_geometry_verified=false; no B-rep available for reconstructed-solid comparison.",
        ));
    }
    profile
}

// py: lathe_cam/profile.py::_apply_brep_coverage @ a2ff4ebd05ca
pub fn _apply_brep_coverage(
    mut profile: TurningProfile,
    brep_compare: &GeometryServiceResult,
    vertex_screen: &JsonMap<String, Value>,
) -> TurningProfile {
    profile.verified_profile_representation_id = CAM_PROFILE_REPRESENTATION_ID.to_string();
    profile.acceptance_budgets = acceptance_budgets_json();

    let mut vs = vertex_screen.clone();
    vs.insert("certifies_complete".to_string(), Value::Bool(false));
    let mut cam_rb = JsonMap::new();
    cam_rb.insert(
        "status".to_string(),
        Value::String(brep_compare.status.clone()),
    );
    cam_rb.insert(
        "reason".to_string(),
        Value::String(brep_compare.reason.clone()),
    );
    cam_rb.insert(
        "diagnostics".to_string(),
        Value::Object(brep_compare.diagnostics.clone()),
    );
    cam_rb.insert(
        "representation_id".to_string(),
        Value::String(CAM_PROFILE_REPRESENTATION_ID.to_string()),
    );
    let mut sc = JsonMap::new();
    sc.insert("vertex_screening".to_string(), Value::Object(vs));
    sc.insert("cam_revolve_boolean".to_string(), Value::Object(cam_rb));
    profile.solid_compare = sc;

    let has_mfg_excluded = profile
        .excluded_geometry
        .iter()
        .any(|row| row.category == "manufacturing");

    if brep_compare.status == "ok" {
        profile.coverage_method = "section_revolve_boolean".to_string();
        profile.complete_part_geometry_verified = true;
        profile.coverage_status = if has_mfg_excluded {
            "incomplete".to_string()
        } else {
            "complete_within_scope".to_string()
        };
        if has_mfg_excluded {
            profile.complete_part_geometry_verified = false;
            profile.issues.push(issue_map(
                "coverage_incomplete_manufacturing_exclusions",
                Some("error"),
                "B-rep compare agreed but manufacturing-excluded faces remain.",
            ));
        } else {
            profile.issues.retain(|i| {
                !matches!(
                    i.get("code").and_then(Value::as_str),
                    Some("coverage_vertex_screening_only" | "solid_compare_unresolved")
                )
            });
            profile.confidence = profile.confidence.max(0.85);
        }
        return profile;
    }

    if brep_compare.status == "incomplete" {
        profile.coverage_method = "section_revolve_boolean".to_string();
        profile.complete_part_geometry_verified = false;
        profile.coverage_status = "incomplete".to_string();
        profile.issues.retain(|i| {
            i.get("code").and_then(Value::as_str) != Some("coverage_vertex_screening_only")
        });
        let msg = if brep_compare.reason.is_empty() {
            "Reconstructed solid residuals exceed acceptance budgets."
        } else {
            &brep_compare.reason
        };
        profile
            .issues
            .push(issue_map("solid_compare_failed", Some("error"), msg));
        return profile;
    }

    // unresolved / other — extraction may still be usable for teaching paths
    profile.coverage_method = "section_revolve_boolean".to_string();
    profile.complete_part_geometry_verified = false;
    profile.coverage_status = "unresolved".to_string();
    profile.issues.retain(|i| {
        i.get("code").and_then(Value::as_str) != Some("coverage_vertex_screening_only")
    });
    let msg = if brep_compare.reason.is_empty() {
        "Reconstructed-solid comparison inconclusive; complete-part validation blocked."
    } else {
        &brep_compare.reason
    };
    profile
        .issues
        .push(issue_map("solid_compare_unresolved", Some("error"), msg));
    profile
}

// py: lathe_cam/profile.py::_profile_from_section_polylines @ e50f5cd924ff
pub fn _profile_from_section_polylines(
    base: &TurningProfile,
    od: Vec<ProfilePoint>,
    id_poly: Vec<ProfilePoint>,
    _section_payload: &JsonMap<String, Value>,
) -> TurningProfile {
    let od_r: Vec<f64> = if od.is_empty() {
        vec![0.0]
    } else {
        od.iter().map(|p| p.radius_mm).collect()
    };
    let id_r: Vec<f64> = id_poly.iter().map(|p| p.radius_mm).collect();
    let z_vals: Vec<f64> = od
        .iter()
        .map(|p| p.z_mm)
        .chain(id_poly.iter().map(|p| p.z_mm))
        .collect();
    let z_min = if z_vals.is_empty() {
        base.z_min_mm
    } else {
        z_vals.iter().copied().fold(f64::INFINITY, f64::min)
    };
    let z_max = if z_vals.is_empty() {
        base.z_max_mm
    } else {
        z_vals.iter().copied().fold(f64::NEG_INFINITY, f64::max)
    };
    let mut flags = base.quality_flags.clone();
    flags.push("section_polylines".to_string());

    TurningProfile {
        schema_version: base.schema_version.clone(),
        axis_origin: base.axis_origin,
        axis_direction: base.axis_direction,
        z_min_mm: z_min,
        z_max_mm: z_max,
        overall_length_mm: z_max - z_min,
        max_od_mm: od_r.iter().copied().fold(f64::NEG_INFINITY, f64::max) * 2.0,
        min_od_mm: od_r.iter().copied().fold(f64::INFINITY, f64::min) * 2.0,
        max_id_mm: if id_r.is_empty() {
            0.0
        } else {
            id_r.iter().copied().fold(f64::NEG_INFINITY, f64::max) * 2.0
        },
        has_bore: !id_r.is_empty(),
        od_polyline: od,
        id_polyline: id_poly,
        segments: base.segments.clone(),
        confidence: base.confidence,
        quality_flags: flags,
        issues: base.issues.clone(),
        excluded_geometry: base.excluded_geometry.clone(),
        unresolved_geometry: base.unresolved_geometry.clone(),
        solid_compare: base.solid_compare.clone(),
        coverage_status: base.coverage_status.clone(),
        coverage_method: base.coverage_method.clone(),
        complete_part_geometry_verified: base.complete_part_geometry_verified,
        verified_profile_representation_id: CAM_PROFILE_REPRESENTATION_ID.to_string(),
        extraction_method: "section_material_region".to_string(),
        acceptance_budgets: acceptance_budgets_json(),
        ..TurningProfile::default()
    }
}

// py: lathe_cam/profile.py::_material_polyline_diff @ dd00ed7fb47c
pub fn _material_polyline_diff(a: &[ProfilePoint], b: &[ProfilePoint]) -> JsonMap<String, Value> {
    if a.is_empty() || b.is_empty() {
        let mut out = JsonMap::new();
        out.insert("max_radius_abs_mm".to_string(), Value::from(999.0));
        out.insert(
            "reason".to_string(),
            Value::String("empty_polyline".to_string()),
        );
        return out;
    }
    let a_min = a.iter().map(|p| p.z_mm).fold(f64::INFINITY, f64::min);
    let b_min = b.iter().map(|p| p.z_mm).fold(f64::INFINITY, f64::min);
    let a_max = a.iter().map(|p| p.z_mm).fold(f64::NEG_INFINITY, f64::max);
    let b_max = b.iter().map(|p| p.z_mm).fold(f64::NEG_INFINITY, f64::max);
    let z_min = a_min.max(b_min);
    let z_max = a_max.min(b_max);
    if z_max <= z_min {
        let mut out = JsonMap::new();
        out.insert("max_radius_abs_mm".to_string(), Value::from(999.0));
        out.insert(
            "reason".to_string(),
            Value::String("no_overlap".to_string()),
        );
        return out;
    }
    let samples = 41usize;
    let mut err = 0.0_f64;
    for i in 0..samples {
        let z_mm = z_min + (z_max - z_min) * (i as f64 / (samples - 1) as f64);
        let ra = _polyline_radius_at(a, z_mm);
        let rb = _polyline_radius_at(b, z_mm);
        if let (Some(va), Some(vb)) = (ra, rb) {
            err = err.max((va - vb).abs());
        }
    }
    let mut out = JsonMap::new();
    out.insert("max_radius_abs_mm".to_string(), Value::from(err));
    out.insert(
        "z_overlap_mm".to_string(),
        Value::Array(vec![Value::from(z_min), Value::from(z_max)]),
    );
    out.insert("sample_count".to_string(), Value::from(samples as i64));
    out
}

// py: lathe_cam/profile.py::_resolve_axis @ 22f156b6e1df
pub fn _resolve_axis(
    geometry: &StepGeometry,
    spin_test: Option<&JsonMap<String, Value>>,
) -> Option<((f64, f64, f64), (f64, f64, f64))> {
    let best = spin_test
        .and_then(|st| st.get("shaft_routing_evidence"))
        .and_then(Value::as_object)
        .and_then(|ev| ev.get("axis"))
        .and_then(Value::as_object)
        .or_else(|| {
            spin_test
                .and_then(|st| st.get("best_axis"))
                .and_then(Value::as_object)
        });
    if let Some(best) = best {
        if let (Some(orig), Some(dir)) = (
            parse_vec3(best.get("origin")),
            parse_vec3(best.get("direction")),
        ) {
            return Some((orig, dir));
        }
    }
    let cylinders: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|face| {
            (face.surface_type == "cylinder" || face.surface_type == "cone")
                && face.axis_direction.is_some()
                && face.axis_origin.is_some()
        })
        .collect();
    if cylinders.is_empty() {
        if let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) {
            let center = (
                (bmin.0 + bmax.0) / 2.0,
                (bmin.1 + bmax.1) / 2.0,
                (bmin.2 + bmax.2) / 2.0,
            );
            let extents = [bmax.0 - bmin.0, bmax.1 - bmin.1, bmax.2 - bmin.2];
            let mut axis_i = 0usize;
            for i in 1..3 {
                if extents[i] > extents[axis_i] {
                    axis_i = i;
                }
            }
            let direction = (
                if axis_i == 0 { 1.0 } else { 0.0 },
                if axis_i == 1 { 1.0 } else { 0.0 },
                if axis_i == 2 { 1.0 } else { 0.0 },
            );
            return Some((center, direction));
        }
        return None;
    }
    let mut best_face = cylinders[0];
    for &face in &cylinders[1..] {
        if face.area > best_face.area {
            best_face = face;
        }
    }
    Some((best_face.axis_origin?, best_face.axis_direction?))
}

// py: lathe_cam/profile.py::_coaxial_rotational_faces @ ec3c96728e48
pub fn _coaxial_rotational_faces(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> (Vec<FaceFeature>, Vec<ExcludedGeometry>) {
    let mut selected: Vec<FaceFeature> = Vec::new();
    let mut rejects: Vec<ExcludedGeometry> = Vec::new();
    for face in &geometry.face_features {
        if !matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            continue;
        }
        let (Some(axis_dir), Some(axis_orig), Some(_radius)) =
            (face.axis_direction, face.axis_origin, face.radius)
        else {
            rejects.push(ExcludedGeometry {
                face_id: face.index,
                surface_type: face.surface_type.clone(),
                category: "unresolved".to_string(),
                reason: "missing_axis_or_radius".to_string(),
                area_mm2: face.area,
            });
            continue;
        };
        let dot = _dot(axis_dir, direction).abs();
        if dot < COAXIAL_DOT_MIN {
            rejects.push(ExcludedGeometry {
                face_id: face.index,
                surface_type: face.surface_type.clone(),
                category: "manufacturing".to_string(),
                reason: format!("candidate_cosine_fail cos={dot:.6}"),
                area_mm2: face.area,
            });
            continue;
        }
        let dist = _line_distance(axis_orig, origin, direction);
        if dist > AXIS_DISTANCE_TOL_MM {
            rejects.push(ExcludedGeometry {
                face_id: face.index,
                surface_type: face.surface_type.clone(),
                category: "manufacturing".to_string(),
                reason: format!("candidate_axis_distance_fail dist={dist:.3}mm"),
                area_mm2: face.area,
            });
            continue;
        }
        selected.push(face.clone());
    }
    (selected, rejects)
}

// py: lathe_cam/profile.py::_axial_plane_intervals @ 8004c6d0a674
pub fn _axial_plane_intervals(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    existing: &[JsonMap<String, Value>],
) -> (Vec<JsonMap<String, Value>>, BTreeSet<i64>) {
    if !existing
        .iter()
        .any(|item| item.get("side").and_then(Value::as_str) == Some(Side::OD.as_str()))
    {
        return (Vec::new(), BTreeSet::new());
    }
    let z_min = existing
        .iter()
        .filter_map(|item| val_f64(item.get("z0")))
        .fold(f64::INFINITY, f64::min);
    let z_max = existing
        .iter()
        .filter_map(|item| val_f64(item.get("z1")))
        .fold(f64::NEG_INFINITY, f64::max);
    let od_r = existing
        .iter()
        .filter(|item| item.get("side").and_then(Value::as_str) == Some(Side::OD.as_str()))
        .filter_map(|item| {
            let r0 = val_f64(item.get("radius"))?;
            let r1 = val_f64(item.get("radius_end"))?;
            Some(r0.max(r1))
        })
        .fold(f64::NEG_INFINITY, f64::max);

    let mut plane_intervals: Vec<JsonMap<String, Value>> = Vec::new();
    let mut face_ids: BTreeSet<i64> = BTreeSet::new();
    for face in &geometry.face_features {
        if face.surface_type != "plane" {
            continue;
        }
        let Some(normal) = face.normal else {
            continue;
        };
        let align = _dot(normal, direction).abs();
        if align < ACCEPT_PLANE_DOT_MIN {
            continue;
        }
        let z_mid = _dot(_sub(face.center, origin), direction);
        let near_end = (z_mid - z_min).abs() <= 2.0 * Z_MERGE_TOL_MM
            || (z_mid - z_max).abs() <= 2.0 * Z_MERGE_TOL_MM;
        if !near_end {
            continue;
        }
        let z = if (z_mid - z_min).abs() <= (z_mid - z_max).abs() {
            z_min
        } else {
            z_max
        };
        let mut row = JsonMap::new();
        row.insert("face_id".to_string(), Value::from(face.index));
        row.insert(
            "face_ids".to_string(),
            Value::Array(vec![Value::from(face.index)]),
        );
        row.insert(
            "side".to_string(),
            Value::String(Side::OD.as_str().to_string()),
        );
        row.insert("z0".to_string(), Value::from(z));
        row.insert("z1".to_string(), Value::from(z));
        row.insert("radius".to_string(), Value::from(od_r));
        row.insert("radius_end".to_string(), Value::from(od_r));
        row.insert(
            "kind_hint".to_string(),
            Value::String(SegmentKind::FACE.as_str().to_string()),
        );
        row.insert("area".to_string(), Value::from(face.area));
        row.insert(
            "surface_type".to_string(),
            Value::String("plane".to_string()),
        );
        plane_intervals.push(row);
        face_ids.insert(face.index);
    }
    (plane_intervals, face_ids)
}

// py: lathe_cam/profile.py::_classify_excluded_faces @ ca61091974f7
pub fn _classify_excluded_faces(
    geometry: &StepGeometry,
    _origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    included_ids: &BTreeSet<i64>,
    candidate_rejects: &[ExcludedGeometry],
    _intervals: &[JsonMap<String, Value>],
) -> IndexMap<String, Vec<ExcludedGeometry>> {
    let mut excluded: Vec<ExcludedGeometry> = Vec::new();
    let mut topology: Vec<ExcludedGeometry> = Vec::new();
    let mut unresolved: Vec<ExcludedGeometry> = Vec::new();
    let mut seen: BTreeSet<i64> = included_ids.clone();

    for row in candidate_rejects {
        if !seen.insert(row.face_id) {
            continue;
        }
        if row.category == "unresolved" {
            unresolved.push(row.clone());
        } else {
            excluded.push(row.clone());
        }
    }

    for face in &geometry.face_features {
        if !seen.insert(face.index) {
            continue;
        }
        if face.surface_type == "plane" {
            if let Some(normal) = face.normal {
                let align = _dot(normal, direction).abs();
                if align >= ACCEPT_PLANE_DOT_MIN {
                    topology.push(ExcludedGeometry {
                        face_id: face.index,
                        surface_type: "plane".to_string(),
                        category: "topology".to_string(),
                        reason: "axial_plane_not_end_face".to_string(),
                        area_mm2: face.area,
                    });
                } else if align <= (1.0 - ACCEPT_PLANE_DOT_MIN) {
                    if face.area >= SMALL_FACE_AREA_MM2 {
                        excluded.push(ExcludedGeometry {
                            face_id: face.index,
                            surface_type: "plane".to_string(),
                            category: "manufacturing".to_string(),
                            reason: "off_axis_flat_or_keyway_plane".to_string(),
                            area_mm2: face.area,
                        });
                    } else {
                        topology.push(ExcludedGeometry {
                            face_id: face.index,
                            surface_type: "plane".to_string(),
                            category: "topology".to_string(),
                            reason: "small_side_plane".to_string(),
                            area_mm2: face.area,
                        });
                    }
                } else {
                    unresolved.push(ExcludedGeometry {
                        face_id: face.index,
                        surface_type: "plane".to_string(),
                        category: "unresolved".to_string(),
                        reason: format!("oblique_plane cos={align:.4}"),
                        area_mm2: face.area,
                    });
                }
                continue;
            }
        }
        if matches!(face.surface_type.as_str(), "bspline" | "other" | "sphere") {
            if face.area >= SMALL_FACE_AREA_MM2 {
                excluded.push(ExcludedGeometry {
                    face_id: face.index,
                    surface_type: face.surface_type.clone(),
                    category: "manufacturing".to_string(),
                    reason: "unsupported_surface_for_turning".to_string(),
                    area_mm2: face.area,
                });
            } else {
                topology.push(ExcludedGeometry {
                    face_id: face.index,
                    surface_type: face.surface_type.clone(),
                    category: "topology".to_string(),
                    reason: "small_unsupported_patch".to_string(),
                    area_mm2: face.area,
                });
            }
            continue;
        }
        if matches!(face.surface_type.as_str(), "cylinder" | "cone" | "torus") {
            excluded.push(ExcludedGeometry {
                face_id: face.index,
                surface_type: face.surface_type.clone(),
                category: "manufacturing".to_string(),
                reason: "rotational_face_not_in_turning_set".to_string(),
                area_mm2: face.area,
            });
            continue;
        }
        unresolved.push(ExcludedGeometry {
            face_id: face.index,
            surface_type: face.surface_type.clone(),
            category: "unresolved".to_string(),
            reason: "unclassified_surface".to_string(),
            area_mm2: face.area,
        });
    }

    let mut out = IndexMap::new();
    out.insert("excluded".to_string(), excluded);
    out.insert("topology".to_string(), topology);
    out.insert("unresolved".to_string(), unresolved);
    out
}

// py: lathe_cam/profile.py::_polyline_radius_at @ ac71c065c36a
pub fn _polyline_radius_at(polyline: &[ProfilePoint], z_mm: f64) -> Option<f64> {
    if polyline.is_empty() {
        return None;
    }
    let pts = py_sorted_by_key(polyline.iter().cloned(), |p| PyFloat(p.z_mm), false);
    if z_mm <= pts[0].z_mm {
        return Some(pts[0].radius_mm);
    }
    if z_mm >= pts[pts.len() - 1].z_mm {
        return Some(pts[pts.len() - 1].radius_mm);
    }
    for w in pts.windows(2) {
        let (a, b) = (&w[0], &w[1]);
        if (a.z_mm <= z_mm && z_mm <= b.z_mm) || (b.z_mm <= z_mm && z_mm <= a.z_mm) {
            let span = b.z_mm - a.z_mm;
            if span.abs() < 1e-12 {
                return Some(a.radius_mm.max(b.radius_mm));
            }
            let t = (z_mm - a.z_mm) / span;
            return Some(a.radius_mm + t * (b.radius_mm - a.radius_mm));
        }
    }
    Some(pts[pts.len() - 1].radius_mm)
}

// py: lathe_cam/profile.py::_compare_turning_solid @ 7fab5de4c335
#[allow(clippy::too_many_arguments)]
pub fn _compare_turning_solid(
    geometry: &StepGeometry,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    od_polyline: &[ProfilePoint],
    id_polyline: &[ProfilePoint],
    z_min: f64,
    z_max: f64,
    included_ids: &BTreeSet<i64>,
    excluded: &[ExcludedGeometry],
) -> JsonMap<String, Value> {
    if geometry.vertex_points.is_empty() {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("no_vertex_samples_for_solid_compare".to_string()),
        );
        out.insert(
            "tolerance_radius_mm".to_string(),
            Value::from(ACCEPT_RADIUS_TOL_MM),
        );
        return out;
    }

    let mut samples: Vec<(f64, f64)> = Vec::new();
    for &point in geometry.vertex_points.values() {
        let z_mm = _dot(_sub(point, origin), direction);
        if z_mm < z_min - ACCEPT_RADIUS_TOL_MM || z_mm > z_max + ACCEPT_RADIUS_TOL_MM {
            continue;
        }
        let r_mm = _line_distance(point, origin, direction);
        samples.push((z_mm, r_mm));
    }

    if samples.len() < 4 {
        let mut out = JsonMap::new();
        out.insert(
            "status".to_string(),
            Value::String("unresolved".to_string()),
        );
        out.insert(
            "reason".to_string(),
            Value::String("insufficient_vertex_samples".to_string()),
        );
        out.insert(
            "sample_count".to_string(),
            Value::from(samples.len() as i64),
        );
        out.insert(
            "tolerance_radius_mm".to_string(),
            Value::from(ACCEPT_RADIUS_TOL_MM),
        );
        return out;
    }

    let mut missing = 0usize;
    let excess = 0usize;
    for &(z_mm, r_mm) in &samples {
        let Some(r_od) = _polyline_radius_at(od_polyline, z_mm) else {
            continue;
        };
        let r_id = if id_polyline.is_empty() {
            Some(0.0)
        } else {
            _polyline_radius_at(id_polyline, z_mm)
        };
        // Missing from turning solid: vertex clearly outside OD envelope
        if r_mm > r_od + ACCEPT_RADIUS_TOL_MM {
            missing += 1;
            continue;
        }
        // Excess turning claim: vertex deep inside claimed solid without bore explanation
        if !id_polyline.is_empty() && r_id.is_some_and(|ri| r_mm + ACCEPT_RADIUS_TOL_MM < ri) {
            continue;
        }
        if r_mm + ACCEPT_RADIUS_TOL_MM < 0.5 * r_od && id_polyline.is_empty() {
            // Hollow interior without modelled bore — inconclusive rather than auto-fail
        }
    }

    let mfg_area: f64 = excluded
        .iter()
        .filter(|row| row.category == "manufacturing")
        .map(|row| row.area_mm2)
        .fold(0.0_f64, |acc, x| acc + x);
    let sum_area: f64 = geometry
        .face_features
        .iter()
        .map(|f| f.area)
        .fold(0.0_f64, |acc, x| acc + x);
    let total_area = if sum_area == 0.0 { 1.0 } else { sum_area };
    let mfg_area_ratio = mfg_area / total_area;
    let fail_ratio = missing as f64 / samples.len().max(1) as f64;

    let mut out = JsonMap::new();
    let (status, reason) = if mfg_area_ratio >= SOLID_COMPARE_AREA_FAIL_RATIO
        || (missing >= SOLID_COMPARE_MIN_FAIL_COUNT
            && fail_ratio >= SOLID_COMPARE_VERTEX_FAIL_RATIO)
    {
        ("fail", "turning_solid_deviates_from_original")
    } else if excluded.iter().any(|row| row.category == "manufacturing") {
        ("fail", "manufacturing_geometry_excluded")
    } else {
        ("pass", "within_acceptance_bounds")
    };
    out.insert("status".to_string(), Value::String(status.to_string()));
    out.insert("reason".to_string(), Value::String(reason.to_string()));
    out.insert(
        "tolerance_radius_mm".to_string(),
        Value::from(ACCEPT_RADIUS_TOL_MM),
    );
    out.insert(
        "accept_axis_dot_min".to_string(),
        Value::from(ACCEPT_AXIS_DOT_MIN),
    );
    out.insert(
        "vertex_fail_ratio_limit".to_string(),
        Value::from(SOLID_COMPARE_VERTEX_FAIL_RATIO),
    );
    out.insert(
        "area_fail_ratio_limit".to_string(),
        Value::from(SOLID_COMPARE_AREA_FAIL_RATIO),
    );
    out.insert(
        "sample_count".to_string(),
        Value::from(samples.len() as i64),
    );
    out.insert("missing_count".to_string(), Value::from(missing as i64));
    out.insert("excess_count".to_string(), Value::from(excess as i64));
    out.insert(
        "manufacturing_excluded_area_ratio".to_string(),
        Value::from(py_round(mfg_area_ratio, 4)),
    );
    out.insert(
        "included_face_count".to_string(),
        Value::from(included_ids.len() as i64),
    );
    out
}

// py: lathe_cam/profile.py::_face_interval @ d545131c764f
pub fn _face_interval(
    face: &FaceFeature,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    geometry: Option<&StepGeometry>,
) -> Option<JsonMap<String, Value>> {
    let mut radius = face.radius?;
    let side = if face.orientation == 1 && face.surface_type == "cylinder" {
        Side::ID.as_str()
    } else {
        Side::OD.as_str()
    };
    let mut kind = SegmentKind::CYLINDER.as_str();
    let mut radius_end = radius;

    let vertex_span = geometry.and_then(|g| _vertex_zr_span(face, origin, direction, g));
    let (mut z0, mut z1) = if let Some((vz0, vz1, vr0, vr1)) = vertex_span {
        radius = vr0;
        radius_end = vr1;
        (vz0, vz1)
    } else {
        let half = _axial_half_span(face);
        let mid = _dot(_sub(face.center, origin), direction);
        if face.surface_type == "cone" {
            radius_end = radius;
        } else if face.surface_type == "torus" {
            if let Some(span) = face.angular_span.filter(|&s| s > 0.0) {
                radius = span;
                radius_end = radius;
            }
        }
        (mid - half, mid + half)
    };

    if (z1 - z0).abs() < MIN_FEATURE_LENGTH_MM {
        let mid = 0.5 * (z0 + z1);
        z0 = mid - MIN_FEATURE_LENGTH_MM;
        z1 = mid + MIN_FEATURE_LENGTH_MM;
    }

    if face.surface_type == "cone" {
        let length = (z1 - z0).abs();
        let slope = (radius_end - radius).abs() / length.max(1e-9);
        kind = if slope >= CHAMFER_SLOPE_MIN {
            SegmentKind::CHAMFER.as_str()
        } else {
            SegmentKind::CONE.as_str()
        };
    } else if face.surface_type == "torus" {
        kind = SegmentKind::FILLET.as_str();
        if vertex_span.is_none() {
            if let Some(span) = face.angular_span.filter(|&s| s > 0.0) {
                radius = span;
                radius_end = radius;
            }
        }
    }

    if z0 > z1 {
        std::mem::swap(&mut z0, &mut z1);
        std::mem::swap(&mut radius, &mut radius_end);
    }

    let mut out = JsonMap::new();
    out.insert("face_id".to_string(), Value::from(face.index));
    out.insert("side".to_string(), Value::String(side.to_string()));
    out.insert("z0".to_string(), Value::from(z0));
    out.insert("z1".to_string(), Value::from(z1));
    out.insert("radius".to_string(), Value::from(radius));
    out.insert("radius_end".to_string(), Value::from(radius_end));
    out.insert("kind_hint".to_string(), Value::String(kind.to_string()));
    out.insert("area".to_string(), Value::from(face.area));
    out.insert(
        "surface_type".to_string(),
        Value::String(face.surface_type.clone()),
    );
    Some(out)
}

// py: lathe_cam/profile.py::_vertex_zr_span @ 3a6263331549
pub fn _vertex_zr_span(
    face: &FaceFeature,
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
    geometry: &StepGeometry,
) -> Option<(f64, f64, f64, f64)> {
    let edge_by_id: BTreeMap<i64, &_> = geometry
        .edge_features
        .iter()
        .map(|edge| (edge.index, edge))
        .collect();
    let mut samples: Vec<(f64, f64)> = Vec::new();
    if let Some(edge_ids) = geometry.face_edges.get(&face.index) {
        for edge_id in edge_ids {
            let Some(edge) = edge_by_id.get(edge_id) else {
                continue;
            };
            for vertex_id in &edge.vertex_ids {
                let Some(&point) = geometry.vertex_points.get(vertex_id) else {
                    continue;
                };
                let z_mm = _dot(_sub(point, origin), direction);
                let radius_mm = _line_distance(point, origin, direction);
                samples.push((z_mm, radius_mm));
            }
        }
    }
    if samples.len() < 2 {
        return None;
    }

    let z_min = samples
        .iter()
        .map(|&(z, _)| z)
        .fold(f64::INFINITY, f64::min);
    let z_max = samples
        .iter()
        .map(|&(z, _)| z)
        .fold(f64::NEG_INFINITY, f64::max);
    if (z_max - z_min).abs() < MIN_FEATURE_LENGTH_MM * 0.5 {
        return None;
    }

    let end_radius = |target_z: f64| -> f64 {
        let mut near: Vec<f64> = samples
            .iter()
            .filter(|&&(z, _)| (z - target_z).abs() <= Z_MERGE_TOL_MM)
            .map(|&(_, r)| r)
            .collect();
        if near.is_empty() {
            let fallback_tol = 0.5_f64.max(0.05 * (z_max - z_min).abs());
            near = samples
                .iter()
                .filter(|&&(z, _)| (z - target_z).abs() <= fallback_tol)
                .map(|&(_, r)| r)
                .collect();
        }
        if near.is_empty() {
            0.0
        } else {
            near.iter().sum::<f64>() / near.len() as f64
        }
    };

    Some((z_min, z_max, end_radius(z_min), end_radius(z_max)))
}

// py: lathe_cam/profile.py::_axial_half_span @ cd73cfb153ea
pub fn _axial_half_span(face: &FaceFeature) -> f64 {
    if face.surface_type == "cylinder" {
        if let Some(radius) = face.radius.filter(|&r| r > 1e-12) {
            if let Some(span) = face.angular_span.filter(|&s| s > 1e-9) {
                let height = face.area / (radius * span);
                return (height / 2.0).max(MIN_FEATURE_LENGTH_MM);
            }
            let height = face.area / (2.0 * PI * radius);
            return (height / 2.0).max(MIN_FEATURE_LENGTH_MM);
        }
    }
    if face.surface_type == "torus" {
        if let Some(radius) = face.radius.filter(|&r| r != 0.0) {
            return radius.max(MIN_FEATURE_LENGTH_MM);
        }
    }
    1.0
}

// py: lathe_cam/profile.py::_merge_duplicate_intervals @ e413b567634b
pub fn _merge_duplicate_intervals(
    intervals: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let ordered = py_sorted_by_key(
        intervals.iter().cloned(),
        |row| {
            (
                row.get("side")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_string(),
                PyFloat(val_f64(row.get("z0")).unwrap_or(0.0)),
                PyFloat(val_f64(row.get("radius")).unwrap_or(0.0)),
                PyFloat(-val_f64(row.get("area")).unwrap_or(0.0)),
            )
        },
        false,
    );

    let mut merged: Vec<JsonMap<String, Value>> = Vec::new();
    for item in ordered {
        let side = item.get("side").and_then(Value::as_str).unwrap_or("");
        let z0 = val_f64(item.get("z0")).unwrap_or(0.0);
        let z1 = val_f64(item.get("z1")).unwrap_or(0.0);
        let r0 = val_f64(item.get("radius")).unwrap_or(0.0);
        let r1 = val_f64(item.get("radius_end")).unwrap_or(0.0);

        let twin_idx = merged.iter().position(|existing| {
            existing.get("side").and_then(Value::as_str).unwrap_or("") == side
                && (val_f64(existing.get("z0")).unwrap_or(0.0) - z0).abs() <= Z_MERGE_TOL_MM
                && (val_f64(existing.get("z1")).unwrap_or(0.0) - z1).abs() <= Z_MERGE_TOL_MM
                && (val_f64(existing.get("radius")).unwrap_or(0.0) - r0).abs()
                    <= RADIUS_MERGE_TOL_MM
                && (val_f64(existing.get("radius_end")).unwrap_or(0.0) - r1).abs()
                    <= RADIUS_MERGE_TOL_MM
        });

        let Some(idx) = twin_idx else {
            let mut row = item.clone();
            let fids: Vec<Value> = match item.get("face_ids").and_then(Value::as_array) {
                Some(arr) if !arr.is_empty() => arr.clone(),
                _ => item.get("face_id").cloned().into_iter().collect(),
            };
            row.insert("face_ids".to_string(), Value::Array(fids));
            merged.push(row);
            continue;
        };

        let twin = &mut merged[idx];
        let mut combined_ids: Vec<i64> = Vec::new();
        let mut seen_ids: BTreeSet<i64> = BTreeSet::new();
        if let Some(arr) = twin.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(fid) = val_i64(Some(v)) {
                    if seen_ids.insert(fid) {
                        combined_ids.push(fid);
                    }
                }
            }
        } else if let Some(fid) = val_i64(twin.get("face_id")) {
            if seen_ids.insert(fid) {
                combined_ids.push(fid);
            }
        }
        if let Some(fid) = val_i64(item.get("face_id")) {
            if seen_ids.insert(fid) {
                combined_ids.push(fid);
            }
        }
        twin.insert(
            "face_ids".to_string(),
            Value::Array(combined_ids.into_iter().map(Value::from).collect()),
        );
        let new_area =
            val_f64(twin.get("area")).unwrap_or(0.0) + val_f64(item.get("area")).unwrap_or(0.0);
        twin.insert("area".to_string(), Value::from(new_area));
    }
    merged
}

// py: lathe_cam/profile.py::_intervals_to_polyline @ 88efec8df0cf
pub fn _intervals_to_polyline(
    intervals: &[JsonMap<String, Value>],
    side: &str,
) -> Vec<ProfilePoint> {
    if intervals.is_empty() {
        return Vec::new();
    }
    let ordered = py_sorted_by_key(
        intervals.iter().cloned(),
        |item| {
            (
                PyFloat(val_f64(item.get("z0")).unwrap_or(0.0)),
                PyFloat(val_f64(item.get("radius")).unwrap_or(0.0)),
            )
        },
        false,
    );
    let mut points: Vec<ProfilePoint> = Vec::new();

    let push = |points: &mut Vec<ProfilePoint>, z_mm: f64, radius_mm: f64| {
        if let Some(last) = points.last() {
            if (last.z_mm - z_mm).abs() <= Z_MERGE_TOL_MM
                && (last.radius_mm - radius_mm).abs() <= RADIUS_MERGE_TOL_MM
            {
                return;
            }
        }
        points.push(ProfilePoint {
            z_mm,
            radius_mm,
            side: side.to_string(),
        });
    };

    for item in &ordered {
        let z0 = val_f64(item.get("z0")).unwrap_or(0.0);
        let z1 = val_f64(item.get("z1")).unwrap_or(0.0);
        if item.get("kind_hint").and_then(Value::as_str) == Some(SegmentKind::FACE.as_str())
            && (z1 - z0).abs() < MIN_FEATURE_LENGTH_MM
        {
            continue;
        }
        let r0 = val_f64(item.get("radius")).unwrap_or(0.0);
        let r1 = val_f64(item.get("radius_end")).unwrap_or(0.0);
        if let Some(last) = points.last().cloned() {
            if (last.z_mm - z0).abs() <= Z_MERGE_TOL_MM {
                if (last.radius_mm - r0).abs() > RADIUS_MERGE_TOL_MM {
                    push(&mut points, z0, r0);
                }
            } else if (last.radius_mm - r0).abs() > RADIUS_MERGE_TOL_MM {
                push(&mut points, z0, last.radius_mm);
                push(&mut points, z0, r0);
            } else {
                push(&mut points, z0, r0);
            }
        } else {
            push(&mut points, z0, r0);
        }
        push(&mut points, z1, r1);
    }
    points
}

// py: lathe_cam/profile.py::_classify_segments @ 4b73e5810fd3
pub fn _classify_segments(intervals: &[JsonMap<String, Value>], side: &str) -> Vec<ProfileSegment> {
    let ordered = py_sorted_by_key(
        intervals.iter().cloned(),
        |row| {
            (
                PyFloat(val_f64(row.get("z0")).unwrap_or(0.0)),
                PyFloat(-val_f64(row.get("radius")).unwrap_or(0.0)),
            )
        },
        false,
    );
    let mut segments: Vec<ProfileSegment> = Vec::new();
    for item in ordered {
        let mut kind = item
            .get("kind_hint")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        if kind == SegmentKind::FACE.as_str() {
            continue;
        }
        let z0 = val_f64(item.get("z0")).unwrap_or(0.0);
        let z1 = val_f64(item.get("z1")).unwrap_or(0.0);
        let r0 = val_f64(item.get("radius")).unwrap_or(0.0);
        let r1 = val_f64(item.get("radius_end")).unwrap_or(0.0);
        let length = (z1 - z0).abs();
        let mut notes: Vec<String> = Vec::new();
        if kind == SegmentKind::FILLET.as_str() && length > FILLET_MAX_LENGTH_MM {
            kind = SegmentKind::UNKNOWN.as_str().to_string();
            notes.push("torus_span_exceeds_fillet_heuristic".to_string());
        }
        let face_ids: Vec<i64> = match item.get("face_ids").and_then(Value::as_array) {
            Some(arr) if !arr.is_empty() => arr.iter().filter_map(|v| val_i64(Some(v))).collect(),
            _ => val_i64(item.get("face_id")).into_iter().collect(),
        };
        segments.push(ProfileSegment {
            kind,
            side: side.to_string(),
            z0_mm: z0,
            z1_mm: z1,
            r0_mm: r0,
            r1_mm: r1,
            face_ids,
            notes,
        });
    }
    segments
}

// py: lathe_cam/profile.py::_mark_grooves_and_undercuts @ c4256e54f636
pub fn _mark_grooves_and_undercuts(mut segments: Vec<ProfileSegment>) -> Vec<ProfileSegment> {
    let od_indices: Vec<usize> = segments
        .iter()
        .enumerate()
        .filter(|(_, seg)| {
            seg.side == Side::OD.as_str() && seg.kind == SegmentKind::CYLINDER.as_str()
        })
        .map(|(idx, _)| idx)
        .collect();
    let od_sorted = py_sorted_by_key(od_indices, |&idx| PyFloat(segments[idx].z0_mm), false);

    for (pos, &idx) in od_sorted.iter().enumerate() {
        let width = segments[idx].length_mm();
        let mut neighbors_min: Vec<f64> = Vec::new();
        if pos > 0 {
            neighbors_min.push(segments[od_sorted[pos - 1]].min_radius_mm());
        }
        if pos + 1 < od_sorted.len() {
            neighbors_min.push(segments[od_sorted[pos + 1]].min_radius_mm());
        }
        if neighbors_min.is_empty() {
            continue;
        }
        let neighbor_r = neighbors_min.iter().copied().fold(f64::INFINITY, f64::min);
        let seg_max_r = segments[idx].max_radius_mm();
        let depth = neighbor_r - seg_max_r;
        if depth >= GROOVE_MIN_DEPTH_MM && width <= GROOVE_MAX_WIDTH_MM {
            segments[idx].kind = SegmentKind::GROOVE.as_str().to_string();
            segments[idx].notes.push(format!("groove_depth_{depth:.3}"));
        } else if depth >= GROOVE_MIN_DEPTH_MM && width > GROOVE_MAX_WIDTH_MM {
            let left_ok = pos > 0 && segments[od_sorted[pos - 1]].min_radius_mm() > seg_max_r;
            let right_ok = pos + 1 < od_sorted.len()
                && segments[od_sorted[pos + 1]].min_radius_mm() > seg_max_r;
            if left_ok && right_ok {
                segments[idx].kind = SegmentKind::UNDERCUT.as_str().to_string();
                segments[idx]
                    .notes
                    .push("non_monotonic_od_radius".to_string());
            }
        }
    }
    segments
}

// py: lathe_cam/profile.py::_dot @ 5671ae02c5b7
pub fn _dot(a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1 + a.2 * b.2
}

// py: lathe_cam/profile.py::_sub @ a46f13ab7705
pub fn _sub(a: (f64, f64, f64), b: (f64, f64, f64)) -> (f64, f64, f64) {
    (a.0 - b.0, a.1 - b.1, a.2 - b.2)
}

// py: lathe_cam/profile.py::_line_distance @ 421f1242bc90
pub fn _line_distance(
    point: (f64, f64, f64),
    origin: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> f64 {
    let delta = _sub(point, origin);
    let cross = (
        delta.1 * direction.2 - delta.2 * direction.1,
        delta.2 * direction.0 - delta.0 * direction.2,
        delta.0 * direction.1 - delta.1 * direction.0,
    );
    (cross.0 * cross.0 + cross.1 * cross.1 + cross.2 * cross.2).sqrt()
}
