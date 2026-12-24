//! `MachiningGeometryPlanBuilder.build` of `machining_plan.py` (its nested functions are closures or local fns).

use std::collections::HashMap;
use std::cell::RefCell;
use std::rc::Rc;

use super::*;
use crate::machining_feature_recognition::MachiningFeatureRecognizer;
use crate::milling_corners::RestRadii;
use crate::milling_hole_methods::{OwnedCutters, Reach};
use crate::milling_setup_plan::_Requirement;
use crate::shared::prelude::*;

/// `d.get(key, default)` as a str: `str()` of the value when the key is there (also None), else `default`.
fn str_get(d: &Value, key: &str, default: &str) -> String {
    match as_dict(d).and_then(|m| m.get(key)) {
        Some(v) => py_str(v),
        None => default.to_string(),
    }
}

/// `plan[key]` as a list to change in place (KeyError when it is missing).
fn list_mut<'a>(plan: &'a mut Value, key: &str) -> ScResult<&'a mut Vec<Value>> {
    plan.get_mut(key)
        .and_then(Value::as_array_mut)
        .ok_or_else(|| ScError::key_error(py_repr(&json!(key))))
}

/// An optional text as a JSON value (None for None).
fn opt_text(text: &Option<String>) -> Value {
    text.as_ref().map(|t| json!(t)).unwrap_or(Value::Null)
}

/// `{**a, **b}`.
fn union(a: &Value, b: &Value) -> Value {
    let mut map = as_dict(a).cloned().unwrap_or_default();
    if let Some(other) = as_dict(b) {
        for (k, v) in other {
            map.insert(k.clone(), v.clone());
        }
    }
    Value::Object(map)
}

/// `str((operation.feature_ids or [""])[0]).rsplit("-F", 1)[-1]` as an index (`whole_top_index`).
fn whole_top_index(operation: &MachiningPlanOperation) -> Option<i64> {
    let first = operation.feature_ids.first().cloned().unwrap_or_default();
    let number = match first.rfind("-F") {
        Some(at) => first[at + 2..].to_string(),
        None => first,
    };
    if !number.is_empty() && number.chars().all(|c| c.is_ascii_digit()) {
        number.parse::<i64>().ok().map(|n| n - 1)
    } else {
        None
    }
}

/// The two ends of a hole range from a setup plane: `sorted(abs(float(end) - plane) for end in span)`.
fn near_far(span: &[Value], plane: f64) -> ScResult<(f64, f64)> {
    let mut ends = vec![];
    for end in span {
        ends.push((py_float(end)? - plane).abs());
    }
    let ends = py_sorted_by_key(ends, |v| PyFloat(*v), false);
    Ok((ends[0], ends[1]))
}

/// `span` of a hole when it is a list of two values (`not span or len(span) != 2` is false).
fn span_of(feature: Option<&Value>) -> Option<&[Value]> {
    let span = feature.map(|f| get(f, "axial_range_mm")).unwrap_or(&NONE);
    match span {
        Value::Array(a) if a.len() == 2 => Some(a.as_slice()),
        _ => None,
    }
}

/// The plane of a setup face on the part box (`dims[f"{axis}_max"]` for a `>` face).
/// For indexed faces (`@Z+120`, etc.), reads the exact outer approach plane coordinate from
/// `approach_planes` when available, else falls back to half the projected part extent.
fn face_plane_with(dims: &Value, face: &str, approach_planes: Option<&Value>) -> (String, f64) {
    if let Some((_, _, dir)) = crate::milling_setup_frame::parse_indexed_face(face) {
        if let Some(coord) = approach_planes.and_then(|p| _number(get(p, face))) {
            return ("indexed".to_string(), coord);
        }
        let cx = dk(dims, "x_center");
        let cy = dk(dims, "y_center");
        let cz = dk(dims, "z_center");
        let center_proj = cx * dir[0] + cy * dir[1] + cz * dir[2];
        let half_ext = 0.5
            * (dir[0].abs() * dk(dims, "length")
                + dir[1].abs() * dk(dims, "width")
                + dir[2].abs() * dk(dims, "height"));
        return ("indexed".to_string(), center_proj + half_ext);
    }
    let axis = face[1..2].to_lowercase();
    let plane = if face.starts_with('>') { dk(dims, &format!("{axis}_max")) } else { dk(dims, &format!("{axis}_min")) };
    (axis, plane)
}

fn face_plane(dims: &Value, face: &str) -> (String, f64) {
    face_plane_with(dims, face, None)
}

/// `{"x": "length", "y": "width"}.get(axis)`.
fn side_extent(axis: &str) -> Option<&'static str> {
    match axis {
        "x" => Some("length"),
        "y" => Some("width"),
        _ => None,
    }
}

// py-fn: MachiningGeometryPlanBuilder.build._hole_floor_faces
fn _hole_floor_faces(faces: &[Value], hole: &Value) -> ScResult<Vec<String>> {
    let mut found: Vec<String> = crate::hole_floors::hole_floor_faces(faces, hole);
    let axis = crate::hole_floors::_axis_letter(get(hole, "axis"));
    let diameter = _number(get(hole, "diameter"));
    let centre = if is_dict(get(hole, "center")) { Some(get(hole, "center")) } else { None };
    let wall_source: Vec<Value> = if truthy(get(hole, "source_face_ids")) {
        as_list(get(hole, "source_face_ids")).to_vec()
    } else {
        vec![get(hole, "face_id").clone()]
    };
    let walls: IndexSet<String> = wall_source.iter().filter(|id| truthy(id)).map(py_str).collect();
    let boxes: Vec<&Value> = faces
        .iter()
        .filter(|face| is_dict(face) && walls.contains(&py_str(get(face, "id"))) && is_dict(get(face, "bbox")))
        .map(|face| get(face, "bbox"))
        .collect();
    let (axis, diameter, centre) = match (axis, diameter, centre) {
        (Some(a), Some(d), Some(c)) if d != 0.0 && !boxes.is_empty() => (a, d, c),
        _ => return Ok(found),
    };
    let mut ends: Vec<f64> = vec![];
    for b in &boxes {
        for value in [_number(get(b, &format!("{axis}_min"))), _number(get(b, &format!("{axis}_max")))] {
            if let Some(v) = value {
                ends.push(v);
            }
        }
    }
    let across: Vec<&str> = ["x", "y", "z"].into_iter().filter(|key| *key != axis).collect();
    let radius = diameter / 2.0;
    let mut seen: IndexSet<String> = found.iter().cloned().collect();
    for end in ends {
        let mut pieces: Vec<(String, Value)> = vec![];
        for face in faces {
            let fid = if is_dict(face) { py_str(get(face, "id")) } else { String::new() };
            if !is_dict(face)
                || get_str(face, "type") != Some("plane")
                || get_str(face, "axis") != Some(axis.as_str())
                || walls.contains(&fid)
                || seen.contains(&fid)
            {
                continue;
            }
            let coordinate = _number(get(face, "coordinate"));
            let b = or_v(get(face, "bbox"), json!({}));
            match coordinate {
                Some(c) if (c - end).abs() <= FLOOR_TOLERANCE_MM => {}
                _ => continue,
            }
            let mut inside = true;
            for key in &across {
                let low = _number(get(&b, &format!("{key}_min")));
                let high = _number(get(&b, &format!("{key}_max")));
                let middle = _number(get(centre, key));
                match (low, high, middle) {
                    (Some(l), Some(h), Some(m))
                        if !(l < m - radius - FLOOR_TOLERANCE_MM || h > m + radius + FLOOR_TOLERANCE_MM) => {}
                    _ => {
                        inside = false;
                        break;
                    }
                }
            }
            if inside {
                pieces.push((fid, b));
            }
        }
        if pieces.len() >= 2 {
            let mut fits = true;
            for key in &across {
                let mut lows = vec![];
                let mut highs = vec![];
                for (_, b) in &pieces {
                    lows.push(fitem(b, &format!("{key}_min"))?);
                    highs.push(fitem(b, &format!("{key}_max"))?);
                }
                let u_low = lows.iter().skip(1).fold(lows[0], |a, b| py_min2(a, *b));
                let u_high = highs.iter().skip(1).fold(highs[0], |a, b| py_max2(a, *b));
                let middle = fitem(centre, key)?;
                if ((u_high - u_low) - diameter).abs() > FLOOR_TOLERANCE_MM
                    || ((u_low + u_high) / 2.0 - middle).abs() > FLOOR_TOLERANCE_MM
                {
                    fits = false;
                    break;
                }
            }
            if fits {
                for (fid, _) in &pieces {
                    found.push(fid.clone());
                    seen.insert(fid.clone());
                }
            }
        }
    }
    Ok(found)
}

// py-fn: MachiningGeometryPlanBuilder.build._hole_floor_kind
fn _hole_floor_kind(faces: &[Value], ids: &[String], diameter: f64) -> ScResult<String> {
    if ids.len() <= 1 {
        return Ok(crate::hole_floors::floor_kind(faces, ids, diameter));
    }
    let disc = 3.141592653589793 * diameter * diameter / 4.0;
    let mut by_level: IndexMap<i64, f64> = IndexMap::new();
    for face in faces {
        if !is_dict(face) || !ids.contains(&py_str(get(face, "id"))) {
            continue;
        }
        let (coord, area) = (_number(get(face, "coordinate")), _number(get(face, "area")));
        let (coord, area) = match (coord, area) {
            (Some(c), Some(a)) => (c, a),
            _ => continue,
        };
        let bucket = py_round0(coord / FLOOR_TOLERANCE_MM)?;
        *by_level.entry(bucket).or_insert(0.0) += area;
    }
    if by_level.is_empty() {
        return Ok(crate::hole_floors::floor_kind(faces, ids, diameter));
    }
    Ok(if by_level.values().any(|total| *total < disc * 0.9) { "counterbore".into() } else { "flat_bottom".into() })
}

impl MachiningGeometryPlanBuilder {
    // py: backend/app/services/machining_plan.py::MachiningGeometryPlanBuilder.build @ d990082e111c
    /// `milling_cutters`: owned and qualified catalogue cutters (`milling_catalogue.planning_milling_cutters`). With
    /// them each hole gets its method from the tools (#670 step 2); without them the old rule.
    /// Port notes: `body` is the dict of the Body row (`id`, `geometry_data`, `bounding_box`, `material`,
    /// `process_type`); `storage_root` is `settings.D2O_FILE_STORAGE_ROOT`.
    pub fn build(&self, body: &Value, node_id: Option<&str>, milling_cutters: Option<&OwnedCutters>,
                 storage_root: &str) -> ScResult<MachiningGeometryPlan> {
        let raw_geometry = or_v(get(body, "geometry_data"), json!({}));
        // A part turned in its file is planned in its machining frame (#683).
        let mut geometry = crate::machining_source_analysis::machining_geometry_for_node(&raw_geometry, node_id, Some(true))?;
        let corner_cfg = crate::hooks::selected_configuration(body, node_id);
        let node_key = node_id.unwrap_or("__body__");
        // The pockets, slots and outer profile with inside corners or fillets get rest passes (#748, #880).
        let corner_radii = crate::milling_corners::rest_corner_radii(&raw_geometry, node_key, &corner_cfg)?;
        let corner_iso = crate::milling_corners::material_iso(&corner_cfg);
        let mut rest_items: IndexMap<String, f64> = IndexMap::new();
        for pocket in crate::milling_corners::rest_pockets(&raw_geometry, node_key)? {
            let radius = corner_radii.get(&pocket).copied().unwrap_or(f64::INFINITY);
            rest_items.insert(pocket, radius);
        }
        let rest_pocket_ids = RestRadii { items: rest_items, iso: corner_iso };
        let outline_rest = crate::milling_corners::rest_outline(&raw_geometry, node_key)?;
        let bbox = or_v(or(get(&geometry, "bounding_box"), get(body, "bounding_box")), json!({}));
        let dims = _bbox_dims(&bbox);
        // The saved config as the part page and the process review read it (process_review, PT-002221).
        let cfg = crate::hooks::selected_configuration(body, node_id);
        let body_id = py_str(get(body, "id"));

        let dims = match dims {
            Some(d) if truthy(&d) => d,
            _ => {
                return Ok(MachiningGeometryPlan::new(
                    "unavailable",
                    "Body bounding box is not available yet.",
                    body_id,
                    opt_str(node_id),
                    json!({}),
                    json!({}),
                    vec![],
                ))
            }
        };

        let mut machining_features = get(&geometry, "machining_features").clone();
        let mut extracted_surfaces: Vec<Value> = vec![];
        let process_text = if truthy(get(&cfg, "process")) { py_str(get(&cfg, "process")) } else { py_str(get(body, "process_type")) };
        let stored_surfaces = if is_dict(&machining_features) { truthy(get(&machining_features, "milling_surfaces")) } else { false };
        if process_text == "cnc_milling"
            && crate::milling_surface_extraction::surface_candidates_present(&geometry)
            && !truthy(get(&geometry, "milling_surfaces"))
            && !stored_surfaces
        {
            let surfaces = crate::milling_surface_extraction::registered_surface_features(&geometry, storage_root, node_id);
            if !surfaces.is_empty() {
                extracted_surfaces = surfaces.clone();
                set(&mut geometry, "milling_surfaces", Value::Array(surfaces.clone()));
                let external = surfaces.iter().filter(|feature| get_str(feature, "surface_role") == Some("external")).count();
                set(&mut geometry, "external_conical_face_count", json!(external));
                if is_dict(&machining_features) {
                    machining_features = merged(&machining_features, vec![("milling_surfaces", Value::Array(surfaces.clone()))]);
                }
                if external > 0 && !truthy(get(&cfg, "countersink_count")) && !truthy(get(&cfg, "countersink_list")) {
                    // Text fallback can persist count-only guesses before native surface extraction.
                    let keep = |item: &Value| {
                        (!is_dict(item) || get_str(item, "source") != Some("configured_count"))
                            && !crate::milling_surface_extraction::external_cone_record(item, &surfaces)
                    };
                    let kept: Vec<Value> = items_if_list(get(&geometry, "countersinks")).iter().filter(|i| keep(i)).cloned().collect();
                    set(&mut geometry, "countersinks", Value::Array(kept));
                    if is_dict(&machining_features) {
                        let kept: Vec<Value> =
                            as_list(get(&machining_features, "countersinks")).iter().filter(|i| keep(i)).cloned().collect();
                        set(&mut machining_features, "countersinks", Value::Array(kept));
                    }
                }
            }
        }
        if !is_dict(&machining_features) {
            machining_features = MachiningFeatureRecognizer.recognize_from_geometry(&geometry, Some(&cfg));
        } else {
            let regenerated = MachiningFeatureRecognizer.recognize_from_geometry(&union(&geometry, &machining_features), Some(&cfg));
            let coverage = union(&or_v(get(&regenerated, "coverage"), json!({})), &or_v(get(&machining_features, "coverage"), json!({})));
            machining_features = merged(&union(&regenerated, &machining_features), vec![("coverage", coverage)]);
            if !extracted_surfaces.is_empty() {
                for key in ["milling_surfaces", "countersinks", "feature_ledger", "coverage"] {
                    let value = item(&regenerated, key)?.clone();
                    set(&mut machining_features, key, value);
                }
            }
        }
        // A stored part analysis keeps the old parser thread guesses (T-geo-N, #468): neither a thread nor a ledger row (#1428).
        let threads_value = Value::Array(crate::part_holes::model_threads(get(&machining_features, "threads")));
        let ledger_value = Value::Array(crate::part_holes::model_ledger(get(&machining_features, "feature_ledger")));
        machining_features = merged(&machining_features, vec![("threads", threads_value), ("feature_ledger", ledger_value)]);
        set(&mut geometry, "machining_features", machining_features.clone());
        for feature_key in [
            "countersinks", "counterbores", "pockets", "slots", "profiles", "raised_profiles", "planar_steps",
            "planar_levels", "cylindrical_grooves",
        ] {
            if truthy(get(&machining_features, feature_key)) {
                let value = get(&machining_features, feature_key).clone();
                set(&mut geometry, feature_key, value);
            }
        }
        let mut geometry = geometry;
        let mf = &machining_features;

        let mut stock = _stock_dimensions(body, &geometry, &cfg, &dims);
        set(&mut stock, "material", json!(_material_key(body, &cfg)));
        if truthy(get(&geometry, "machining_frame")) {
            // The rotation (file axes -> the frame of the plan): the viewer turns the plan back onto the part (#683).
            set(&mut stock, "machining_frame", get(&geometry, "machining_frame").clone());
        }
        // Only the cutters whose assembly is for this material: the ones the milling program can select.
        let milling_cutters: Option<OwnedCutters> =
            cutters_for_material_aliased(milling_cutters, get_str(&stock, "material"));
        let milling_cutters = milling_cutters.as_ref();
        let finished_envelope = json!({
            "length": get(&dims, "length"),
            "width": get(&dims, "width"),
            "height": get(&dims, "height"),
            "center_mm": {"x": get(&dims, "x_center"), "y": get(&dims, "y_center"), "z": get(&dims, "z_center")},
            "source": "finished_bbox",
        });

        // D2O does not unfold or plan bent parts (#196): the Step Classifier gives the bends.
        let classifier_bends = item(&crate::hooks::part_bends(&geometry, Some(node_key)), "count")?.clone();
        let process_hint = sc_py::py_lower(&py_str(or(or(get(&cfg, "process"), get(body, "process_type")), &json!(""))));
        if truthy(&classifier_bends) || ["sheet_metal", "bending", "laser_cutting"].contains(&process_hint.as_str()) {
            let mut plan = MachiningGeometryPlan::new(
                "unavailable",
                "Sheet-metal parts have no machining preview: the Step Classifier gives their flat pattern and bend sequence.",
                body_id,
                opt_str(node_id),
                stock,
                finished_envelope,
                vec![],
            );
            plan.limitations = vec![json!("Sheet-metal geometry was not routed through the generic CNC pocket/profile replay fallback.")];
            plan.coverage = json!({
                "source": "step_classifier",
                "classifier_bend_count": classifier_bends,
                "fallback_blocked": "generic_cnc_replay",
            });
            return Ok(plan);
        }

        let mut operations: Vec<MachiningPlanOperation> = vec![];
        let mut limitations: Vec<Value> = vec![];

        let trusted = match as_dict(&geometry).and_then(|m| m.get("geometry_trusted")) {
            Some(v) => truthy(v),
            None => true,
        };
        if !trusted {
            limitations.push(json!("STEP parsing is not fully trusted; machining preview operations are best-effort until we reprocess the model."));
        }

        if sc_py::py_lower(&py_str(or(get(&cfg, "process"), &json!("")))) == "cnc_turning" {
            return _turning_geometry_plan(body, node_id, &geometry, &cfg, &dims, mf, &stock, &finished_envelope, &limitations);
        }

        let part_faces: Vec<Value> = as_list(or(get(mf, "faces"), get(&geometry, "faces"))).to_vec();
        let faces_value = Value::Array(part_faces.clone());
        let mut cylindrical_grooves: Vec<Value> =
            items_if_list(get(mf, "cylindrical_grooves")).iter().filter(|groove| is_dict(groove)).cloned().collect();
        // A nearly-full (>= 270° combined across single or split lobes) internal cylinder
        // interrupted by a cross-hole and capped by coaxial blind drill-point cone face(s)
        // (105°–150°, either intact apex minor_d <= 0.5 or trimmed at its theoretical apex by an
        // intersecting transverse internal cross-hole) is a drilled blind hole, not a milled
        // groove + countersink (d2o#2303 PT-009979 F15+F16; d2o#2338 PT-013600 F7+F10/F8+F11).
        let mut promoted_blind_holes: Vec<Value> = vec![];
        let mut drill_point_cone_ids: IndexSet<String> = IndexSet::new();
        let mut remaining_grooves: Vec<Value> = vec![];
        for groove in std::mem::take(&mut cylindrical_grooves) {
            let mut promoted = false;
            let mut src_ids: Vec<String> = {
                let s = get(&groove, "source_face_ids");
                if truthy(s) {
                    as_list(s).iter().filter(|v| truthy(v)).map(py_str).collect()
                } else if truthy(get(&groove, "source_face_id")) {
                    vec![py_str(get(&groove, "source_face_id"))]
                } else {
                    vec![]
                }
            };
            src_ids.sort_by_key(|id| id.trim_start_matches('F').parse::<u64>().unwrap_or(u64::MAX));
            src_ids.dedup();
            if !src_ids.is_empty() {
                let cyl_faces: Vec<&Value> = src_ids
                    .iter()
                    .filter_map(|fid| part_faces.iter().find(|f| is_dict(f) && py_str(get(f, "id")) == *fid))
                    .collect();
                if cyl_faces.len() == src_ids.len() {
                    let first_cyl = cyl_faces[0];
                    let cyl_axis = crate::face_check::_cardinal(get(first_cyl, "axis"));
                    let first_analytic = get(first_cyl, "analytic_geometry");
                    let cyl_d = _number(get(first_analytic, "radius_mm"))
                        .map(|r| r * 2.0)
                        .or_else(|| _number(get(&groove, "diameter")));
                    let cyl_center = get(first_cyl, "center");
                    let mut total_span_deg = 0.0;
                    let mut all_valid = cyl_axis.is_some() && cyl_d.is_some();
                    let mut c_lo = f64::INFINITY;
                    let mut c_hi = f64::NEG_INFINITY;
                    if let (Some(axis_name), Some(d_ref)) = (cyl_axis, cyl_d) {
                        for cf in &cyl_faces {
                            let is_int = get_str(cf, "material_side") == Some("internal")
                                || truthy(get(cf, "is_internal_cylinder"));
                            let same_axis = crate::face_check::_cardinal(get(cf, "axis")) == Some(axis_name);
                            let ca = get(cf, "analytic_geometry");
                            let d_this = _number(get(ca, "radius_mm"))
                                .map(|r| r * 2.0)
                                .or_else(|| _number(get(cf, "diameter")))
                                .unwrap_or(d_ref);
                            let cr = as_list(get(ca, "axial_range_mm"));
                            let cf_center = get(cf, "center");
                            let coaxial = ["x", "y", "z"]
                                .iter()
                                .filter(|k| **k != axis_name)
                                .all(|k| {
                                    (_number(get(cf_center, k)).unwrap_or(0.0)
                                        - _number(get(cyl_center, k)).unwrap_or(0.0))
                                    .abs()
                                        <= 0.15
                                });
                            if !is_int || !same_axis || (d_this - d_ref).abs() > 0.15 || !coaxial || cr.len() != 2 {
                                all_valid = false;
                                break;
                            }
                            let r0 = py_float(&cr[0])?;
                            let r1 = py_float(&cr[1])?;
                            c_lo = py_min2(c_lo, py_min2(r0, r1));
                            c_hi = py_max2(c_hi, py_max2(r0, r1));
                            let face_span = _number(get(cf, "angular_span_deg"))
                                .or_else(|| if cyl_faces.len() == 1 { _number(get(&groove, "angular_span_deg")) } else { None })
                                .unwrap_or(0.0);
                            total_span_deg += face_span;
                        }
                    }
                    if all_valid && total_span_deg >= 270.0 && c_lo.is_finite() && c_hi.is_finite() {
                        let axis_name = cyl_axis.unwrap();
                        let axis_idx = ["x", "y", "z"].iter().position(|k| *k == axis_name).unwrap_or(2);
                        let cyl_d = cyl_d.unwrap();
                        let mut matched_cone_ids: Vec<String> = Vec::new();
                        for cone in &part_faces {
                            if !is_dict(cone) || get_str(cone, "type") != Some("cone") {
                                continue;
                            }
                            if get_str(cone, "material_side") == Some("external") {
                                continue;
                            }
                            if crate::face_check::_cardinal(get(cone, "axis")) != Some(axis_name) {
                                continue;
                            }
                            let ca = get(cone, "analytic_geometry");
                            let inc = match _number(get(ca, "included_angle_deg")) {
                                Some(a) if (105.0..=150.0).contains(&a) => a,
                                _ => continue,
                            };
                            let minor_d = _number(get(ca, "minor_diameter_mm"))
                                .or_else(|| _number(get(ca, "minor_radius_mm")).map(|r| r * 2.0))
                                .unwrap_or(f64::INFINITY);
                            let major_d = _number(get(ca, "major_diameter_mm"))
                                .or_else(|| _number(get(ca, "major_radius_mm")).map(|r| r * 2.0))
                                .unwrap_or(0.0);
                            if (major_d - cyl_d).abs() > 0.35 || minor_d >= cyl_d - 0.1 {
                                continue;
                            }
                            let c_center = get(cone, "center");
                            let coaxial = ["x", "y", "z"]
                                .iter()
                                .filter(|k| **k != axis_name)
                                .all(|k| {
                                    (_number(get(c_center, k)).unwrap_or(0.0)
                                        - _number(get(cyl_center, k)).unwrap_or(0.0))
                                    .abs()
                                        <= 0.15
                                });
                            if !coaxial {
                                continue;
                            }
                            let cb = get(cone, "bbox");
                            let (Some(k_lo), Some(k_hi)) = (
                                _number(get(cb, &format!("{axis_name}_min"))),
                                _number(get(cb, &format!("{axis_name}_max"))),
                            ) else {
                                continue;
                            };
                            let at_lo = (k_hi - c_lo).abs() <= 0.5;
                            let at_hi = (k_lo - c_hi).abs() <= 0.5;
                            if !at_lo && !at_hi {
                                continue;
                            }
                            let intact_point = minor_d <= 0.5;
                            let cross_hole_trimmed_point = if !intact_point {
                                let open_dir = as_list(get(ca, "open_direction"));
                                let open_sign = open_dir.get(axis_idx).and_then(_number);
                                let opens_into_cyl = match (at_lo, at_hi, open_sign) {
                                    (true, _, Some(s)) if s > 0.5 => true,
                                    (_, true, Some(s)) if s < -0.5 => true,
                                    _ => false,
                                };
                                if !opens_into_cyl {
                                    false
                                } else {
                                    let half_rad = (inc * 0.5).to_radians();
                                    let tip_depth = (major_d * 0.5) / half_rad.tan();
                                    let apex_coord = if at_lo { c_lo - tip_depth } else { c_hi + tip_depth };
                                    let mut apex = [
                                        _number(get(cyl_center, "x")).unwrap_or(0.0),
                                        _number(get(cyl_center, "y")).unwrap_or(0.0),
                                        _number(get(cyl_center, "z")).unwrap_or(0.0),
                                    ];
                                    apex[axis_idx] = apex_coord;
                                    // Verify an intersecting transverse internal cylindrical hole
                                    // removes the theoretical drill-point apex (never promote a
                                    // coaxial truncated conical valve seat).
                                    part_faces.iter().any(|other| {
                                        if !is_dict(other)
                                            || get_str(other, "type") != Some("cylinder")
                                            || get_str(other, "material_side") != Some("internal")
                                        {
                                            return false;
                                        }
                                        let Some(other_axis) = crate::face_check::_cardinal(get(other, "axis")) else {
                                            return false;
                                        };
                                        if other_axis == axis_name {
                                            return false;
                                        }
                                        let ob = get(other, "bbox");
                                        let (Some(ox0), Some(ox1), Some(oy0), Some(oy1), Some(oz0), Some(oz1)) = (
                                            _number(get(ob, "x_min")),
                                            _number(get(ob, "x_max")),
                                            _number(get(ob, "y_min")),
                                            _number(get(ob, "y_max")),
                                            _number(get(ob, "z_min")),
                                            _number(get(ob, "z_max")),
                                        ) else {
                                            return false;
                                        };
                                        apex[0] >= ox0 - 0.5
                                            && apex[0] <= ox1 + 0.5
                                            && apex[1] >= oy0 - 0.5
                                            && apex[1] <= oy1 + 0.5
                                            && apex[2] >= oz0 - 0.5
                                            && apex[2] <= oz1 + 0.5
                                    })
                                }
                            } else {
                                false
                            };
                            if intact_point || cross_hole_trimmed_point {
                                let cone_fid = py_str(get(cone, "id"));
                                if !cone_fid.is_empty() {
                                    matched_cone_ids.push(cone_fid);
                                }
                            }
                        }
                        if !matched_cone_ids.is_empty() {
                            for cone_fid in matched_cone_ids {
                                drill_point_cone_ids.insert(cone_fid);
                            }
                            let primary_fid = &src_ids[0];
                            let depth = py_max2((c_hi - c_lo).abs(), _number(get(&groove, "depth")).unwrap_or(0.0));
                            promoted_blind_holes.push(json!({
                                "id": primary_fid,
                                "face_id": primary_fid,
                                "source_face_ids": src_ids,
                                "diameter": num_f(py_round(cyl_d, 4)),
                                "depth": num_f(py_round(depth, 4)),
                                "axis": get(first_cyl, "axis"),
                                "center": cyl_center,
                                "through": false,
                                "blind": true,
                                "angular_span_deg": num_f(py_round(total_span_deg, 3)),
                                "promoted_from_groove": true,
                            }));
                            promoted = true;
                        }
                    }
                }
            }
            if !promoted {
                remaining_grooves.push(groove);
            }
        }
        let mut cylindrical_grooves = remaining_grooves;
        let mut groove_face_ids: IndexSet<String> = IndexSet::new();
        for groove in &cylindrical_grooves {
            for value in [get(groove, "source_face_id"), get(groove, "id")] {
                if truthy(value) {
                    groove_face_ids.insert(py_str(value));
                }
            }
        }
        let mut all_holes = _all_holes(&geometry);
        for promoted in promoted_blind_holes {
            let pid = py_str(get(&promoted, "face_id"));
            if !all_holes.iter().any(|h| py_str(or(get(h, "face_id"), get(h, "id"))) == pid) {
                all_holes.push(promoted);
            }
        }
        // Absorb residual partial-cylinder lobes left past a cross-hole intersection (e.g. L-vent
        // drills meeting at 90°, d2o#2327) even when `geometry_data.holes` came from a prior parse.
        crate::sheet_feature_classification::absorb_coaxial_cross_hole_stubs(&mut all_holes, &part_faces);
        // An internal cylinder that encloses a coaxial solid external island cylinder (e.g. an open-top
        // annular O-ring groove like PT-010079 F13 around island F24 with annular floor F22) is a milled
        // groove/level, never a drillable hole: drop it from `all_holes` ONLY when `level_rough` will
        // actually own a reachable planar annular floor at one of its ends (so counterbores/recesses
        // without a planar annular level floor like PT-010367 F7 remain planned as holes, d2o#2307).
        let island_planes: Vec<&Value> = crate::milling_setup_plan::_planes(&part_faces);
        all_holes.retain(|hole| {
            let Some(h_axis) = crate::face_check::_cardinal(get(hole, "axis")) else {
                return true;
            };
            let Some(h_diam) = _number(get(hole, "diameter")).filter(|d| *d > 2.0) else {
                return true;
            };
            let h_rad = h_diam / 2.0;
            let h_center = get(hole, "center");
            let h_fids: Vec<String> = {
                let s = get(hole, "source_face_ids");
                if truthy(s) {
                    as_list(s).iter().filter(|v| truthy(v)).map(py_str).collect()
                } else if truthy(get(hole, "face_id")) {
                    vec![py_str(get(hole, "face_id"))]
                } else {
                    vec![]
                }
            };
            let mut h_span: Option<(f64, f64)> = None;
            for fid in &h_fids {
                if let Some(pf) = part_faces.iter().find(|f| is_dict(f) && py_str(get(f, "id")) == *fid) {
                    let ar = as_list(get(get(pf, "analytic_geometry"), "axial_range_mm"));
                    if ar.len() == 2 {
                        if let (Some(a), Some(b)) = (_number(&ar[0]), _number(&ar[1])) {
                            let (lo, hi) = (py_min2(a, b), py_max2(a, b));
                            h_span = Some(match h_span {
                                Some((p0, p1)) => (py_min2(p0, lo), py_max2(p1, hi)),
                                None => (lo, hi),
                            });
                        }
                    }
                }
            }
            let Some((h_lo, h_hi)) = h_span else {
                return true;
            };
            let coaxial_island_r: Option<f64> = part_faces.iter().find_map(|face| {
                if !is_dict(face)
                    || get_str(face, "type") != Some("cylinder")
                    || get_str(face, "material_side") != Some("external")
                {
                    return None;
                }
                if crate::face_check::_cardinal(get(face, "axis")) != Some(h_axis) {
                    return None;
                }
                let fa = get(face, "analytic_geometry");
                let island_r = _number(get(fa, "radius_mm"))
                    .or_else(|| _number(get(face, "diameter")).map(|d| d / 2.0))?;
                if island_r <= 0.5 || island_r >= h_rad - 0.5 {
                    return None;
                }
                let origin = get(fa, "axis_origin_mm");
                let coaxial = ["x", "y", "z"]
                    .iter()
                    .enumerate()
                    .filter(|(_, k)| **k != h_axis)
                    .all(|(idx, k)| {
                        let c_val = match origin {
                            Value::Array(items) if items.len() == 3 => _number(&items[idx]),
                            _ => _number(get(get(face, "center"), k)),
                        };
                        match (c_val, _number(get(h_center, k))) {
                            (Some(a), Some(b)) => (a - b).abs() <= 0.15,
                            _ => false,
                        }
                    });
                if !coaxial {
                    return None;
                }
                let ar = as_list(get(fa, "axial_range_mm"));
                let (i_lo, i_hi) = if ar.len() == 2 {
                    match (_number(&ar[0]), _number(&ar[1])) {
                        (Some(a), Some(b)) => (py_min2(a, b), py_max2(a, b)),
                        _ => return None,
                    }
                } else {
                    let fb = get(face, "bbox");
                    match (
                        _number(get(fb, &format!("{h_axis}_min"))),
                        _number(get(fb, &format!("{h_axis}_max"))),
                    ) {
                        (Some(a), Some(b)) => (py_min2(a, b), py_max2(a, b)),
                        _ => return None,
                    }
                };
                if py_min2(h_hi, i_hi) - py_max2(h_lo, i_lo) >= 0.5 {
                    Some(island_r)
                } else {
                    None
                }
            });
            let Some(island_r) = coaxial_island_r else {
                return true;
            };
            // Verify that a reachable non-outer-bbox planar annular floor actually sits at an end
            // of the hole so `level_rough` will machine it and credit the outer groove wall.
            let upper = h_axis.to_uppercase();
            let pos_side = format!("+{upper}");
            let neg_side = format!("-{upper}");
            let dim_min = dk(&dims, &format!("{h_axis}_min"));
            let dim_max = dk(&dims, &format!("{h_axis}_max"));
            let has_reachable_annular_floor = part_faces.iter().any(|plane| {
                if !is_dict(plane)
                    || get_str(plane, "type") != Some("plane")
                    || get_str(plane, "axis") != Some(h_axis)
                    || !crate::face_check::_square(plane)
                {
                    return false;
                }
                if _number(get(plane, "area")).unwrap_or(0.0) < 0.5 {
                    return false;
                }
                let Some(coord) = _number(get(plane, "coordinate")) else {
                    return false;
                };
                if py_min2((coord - dim_max).abs(), (coord - dim_min).abs()) <= 0.05 {
                    return false;
                }
                let side = str_or(plane, "outward_side", "");
                let at_end = ((coord - h_lo).abs() <= 0.15 && side == pos_side)
                    || ((coord - h_hi).abs() <= 0.15 && side == neg_side);
                if !at_end {
                    return false;
                }
                let pb = get(plane, "bbox");
                let spans_annulus = ["x", "y", "z"]
                    .iter()
                    .filter(|k| **k != h_axis)
                    .all(|k| {
                        let (Some(p0), Some(p1), Some(hc)) = (
                            _number(get(pb, &format!("{k}_min"))),
                            _number(get(pb, &format!("{k}_max"))),
                            _number(get(h_center, k)),
                        ) else {
                            return false;
                        };
                        p0 <= hc - island_r + 0.25
                            && p1 >= hc + island_r - 0.25
                            && (p1 - p0) >= 2.0 * island_r - 0.5
                    });
                if !spans_annulus {
                    return false;
                }
                crate::milling_setup_plan::floor_reach(plane, &island_planes)
                    .map(|r| r != "none")
                    .unwrap_or(false)
            });
            !has_reachable_annular_floor
        });
        // Stale/cached `through_countersink` hole records whose conical face has a non-standard angle
        // or diameter with no matching chamfer mill (e.g. a 73.7° revolved cavity frustum like
        // PT-013367 F13, d2o#2327) must NOT stay as fake holes/countersinks — drop them here so
        // their cone faces flow cleanly into 3D ball-nose surface finishing instead of emitting an
        // orphan unavailable `op25_countersinks` op.
        if let Some(cutters) = milling_cutters {
            let mut dropped_csk_faces: IndexSet<String> = IndexSet::new();
            let mut retained_holes: Vec<Value> = Vec::with_capacity(all_holes.len());
            for hole in all_holes {
                if get_str(&hole, "source") != Some("through_countersink") {
                    retained_holes.push(hole);
                    continue;
                }
                let mut fids: Vec<String> = as_list(get(&hole, "source_face_ids"))
                    .iter()
                    .filter(|v| truthy(v))
                    .map(py_str)
                    .collect();
                if fids.is_empty() {
                    if let Some(fid) = get_str(&hole, "face_id").filter(|s| !s.is_empty()) {
                        fids.push(fid.to_string());
                    }
                }
                let matched_cone = fids.iter().find_map(|fid| {
                    part_faces
                        .iter()
                        .find(|pf| is_dict(pf) && py_str(get(pf, "id")) == *fid && get_str(pf, "type") == Some("cone"))
                });
                let unchamferable = if let Some(pf) = matched_cone {
                    let ag = get(pf, "analytic_geometry");
                    let minor_d = _number(get(ag, "minor_diameter_mm"))
                        .or_else(|| _number(get(&hole, "diameter")))
                        .unwrap_or(0.0);
                    let major_d = _number(get(ag, "major_diameter_mm")).unwrap_or(minor_d);
                    let angle_deg = _number(get(ag, "included_angle_deg"))
                        .or_else(|| _number(get(pf, "angle")))
                        .unwrap_or(90.0);
                    if minor_d > 0.0 && major_d > minor_d {
                        let probe = json!([{
                            "diameter": num_f(minor_d),
                            "countersink_diameter": num_f(major_d),
                            "countersink_angle": num_f(angle_deg),
                        }]);
                        crate::milling_catalogue::countersink_cutter(&probe, Some(&cutters.items), None)?.is_none()
                    } else {
                        false
                    }
                } else {
                    false
                };
                if unchamferable {
                    for fid in fids {
                        dropped_csk_faces.insert(fid);
                    }
                } else {
                    retained_holes.push(hole);
                }
            }
            all_holes = retained_holes;
            if !dropped_csk_faces.is_empty() {
                let kept: Vec<Value> = items_if_list(get(&geometry, "countersinks"))
                    .iter()
                    .filter(|csk| {
                        let fids = crate::face_check::countersink_face_names(csk);
                        let linked_dropped = get_str(csk, "linked_hole_id")
                            .is_some_and(|hid| dropped_csk_faces.contains(hid));
                        !linked_dropped && (fids.is_empty() || !fids.iter().any(|f| dropped_csk_faces.contains(f)))
                    })
                    .cloned()
                    .collect();
                set(&mut geometry, "countersinks", Value::Array(kept));
            }
        }
        let candidate_holes: Vec<Value> = all_holes
            .iter()
            .filter(|hole| {
                let empty = json!("");
                let key = or(or(get(hole, "face_id"), get(hole, "id")), &empty);
                !groove_face_ids.contains(&py_str(key))
            })
            .cloned()
            .collect();
        // A machined mould plate starts from its purchased blank (#834, mould_blank_stock.py).
        let blank = crate::hooks::purchased_blank(&cfg);
        let blank_lines = crate::hooks::supplier_lines(blank.as_ref());
        let candidate_count = candidate_holes.len();
        let holes: Vec<Value> = candidate_holes
            .into_iter()
            .filter(|hole| !(!blank_lines.is_empty() && crate::hooks::is_supplier_hole(hole, &blank_lines)))
            .collect();
        let blank_sized = blank.is_some() && crate::hooks::blank_at_size(&stock, &dims);
        if blank.is_some() {
            set(&mut stock, "stock_body", json!("purchased_blank"));
            let origin = json!({"x": get(&dims, "x_center"), "y": get(&dims, "y_center"), "z": get(&dims, "z_center")});
            set(&mut stock, "supplier_holes", Value::Array(crate::hooks::stock_holes(blank.as_ref(), &origin)));
        }
        let in_blank_count = candidate_count - holes.len();
        let holes = holes;
        let hole_refs: Vec<&Value> = holes.iter().collect();
        let keyed_holes: Vec<(String, Value)> =
            holes.iter().enumerate().map(|(index, hole)| (_hole_key(hole, index + 1), hole.clone())).collect();
        let key_of: HashMap<usize, String> =
            holes.iter().zip(keyed_holes.iter()).map(|(hole, (key, _))| (hole_id(hole), key.clone())).collect();
        let key_str = |hole: &Value| key_of.get(&hole_id(hole)).cloned().unwrap_or_default();
        // The flat floor of a blind hole or a counterbore belongs to its hole (d2o#1350, services/hole_floors.py).
        let feature_intents = crate::feature_intents::parse_feature_intents(&cfg);
        let as_supplied_env = crate::feature_intents::as_supplied_envelope(&feature_intents, &part_faces, &dims);
        if as_supplied_env.both_skins() {
            // Both top & bottom skin faces are left as-supplied: keep exact nominal plate thickness (zero Z cleanup).
            set(&mut stock, "height", num_f(dk(&dims, "height")));
        }
        if as_supplied_env.x_walls {
            set(&mut stock, "length", num_f(dk(&dims, "length")));
        }
        if as_supplied_env.y_walls {
            set(&mut stock, "width", num_f(dk(&dims, "width")));
        }
        // A half-open groove that no end mill reaches axially is dropped ONLY when it is also not
        // reachable straight down from its open cardinal face with a ball-nose end mill (d2o#2321).
        let mut kept_grooves: Vec<Value> = vec![];
        for groove in std::mem::take(&mut cylindrical_grooves) {
            let open = crate::milling_setup_plan::groove_open_side(&groove)?.map_or(false, |s| !s.is_empty());
            let open_approach = crate::milling_setup_plan::groove_open_approach(&groove, &part_faces, &dims)?;
            if open_approach.is_some()
                || !(open && crate::milling_setup_plan::groove_directions(&groove, &part_faces)?.is_none())
            {
                kept_grooves.push(groove);
            }
        }
        let cylindrical_grooves = kept_grooves;

        let mut floors: IndexMap<String, Vec<String>> = IndexMap::new();
        for (key, hole) in &keyed_holes {
            let found = _hole_floor_faces(&part_faces, hole)?;
            if !found.is_empty() {
                floors.insert(key.clone(), found);
            }
        }
        let floor_ids: IndexSet<String> = floors.values().flatten().cloned().collect();
        let mut threads: Vec<Value>;
        if is_list(get(&cfg, "thread_list")) {
            // A saved empty list removes the threads of an older part analysis.
            threads = crate::part_holes::model_threads(get(&cfg, "thread_list"));
            let rotation = get(&geometry, "machining_frame");
            if truthy(rotation) {
                for thread in threads.iter_mut() {
                    for field in ["center", "axis"] {
                        let point = or_v(get(thread, field), json!({}));
                        if ["x", "y", "z"].iter().all(|axis| _number(get(&point, axis)).is_some()) {
                            let mut rotated = JsonMap::new();
                            for (name, row) in ["x", "y", "z"].iter().zip(as_list(rotation)) {
                                let mut terms = vec![];
                                for (weight, axis) in as_list(row).iter().zip(["x", "y", "z"]) {
                                    terms.push(py_float(weight)? * fitem(&point, axis)?);
                                }
                                rotated.insert(name.to_string(), num_f(py_sum_f64(terms, 0.0)));
                            }
                            set(thread, field, Value::Object(rotated));
                        }
                    }
                }
            }
        } else {
            threads = crate::part_holes::model_threads(get(mf, "threads"));
            if threads.is_empty() {
                threads = _thread_list(&cfg, &geometry);
            }
        }
        if truthy(get(&geometry, TURNED_AXIS_KEY)) {
            if let Some(turned) = _revolution_in_frame(get(&geometry, TURNED_AXIS_KEY), get(&geometry, "machining_frame")) {
                let axis = py_str(get(&turned, "axis"));
                threads.retain(|thread| !crate::turned_features::on_axis(thread, &axis, get(&turned, "centre")));
            }
        }
        let mut intent_tapped_hole_keys: IndexSet<String> = IndexSet::new();
        let mut intent_tap_drills: IndexMap<String, f64> = IndexMap::new();
        if !feature_intents.tapped_hole_intents.is_empty() {
            let mut overridden_keys: IndexSet<String> = IndexSet::new();
            let mut added_threads: Vec<Value> = Vec::new();
            for (key, hole) in &keyed_holes {
                if let Some(intent) = feature_intents.match_tapped_hole(hole) {
                    intent_tapped_hole_keys.insert(key.clone());
                    intent_tap_drills.insert(key.clone(), intent.tap_drill_mm);
                    overridden_keys.insert(key.clone());
                    added_threads.push(intent.to_thread_value(key, _number(get(hole, "depth"))));
                }
            }
            if !overridden_keys.is_empty() {
                let existing_pairs = _thread_holes_with_faces(&threads, &hole_refs, &part_faces);
                let mut kept_threads: Vec<Value> = Vec::new();
                for (thread, linked) in existing_pairs {
                    let matched_overridden = linked
                        .and_then(|h| key_of.get(&hole_id(h)))
                        .map_or(false, |k| overridden_keys.contains(k));
                    if !matched_overridden {
                        kept_threads.push(thread.clone());
                    }
                }
                kept_threads.extend(added_threads);
                threads = kept_threads;
            }
        }
        let threads = threads;
        let mut thread_keys = _thread_hole_keys_with_faces(&threads, &hole_refs, &part_faces);
        thread_keys.extend(intent_tapped_hole_keys.iter().cloned());
        let mut tap_drills = _tap_drill_diameters_with_faces(&threads, &hole_refs, &part_faces);
        for (key, drill) in intent_tap_drills {
            tap_drills.insert(key, drill);
        }
        let explicit_countersinks: Vec<Value> = merge_through_countersinks(
            crate::part_holes::part_countersinks(&cfg, &[get(&cfg, "countersink_list"), get(&geometry, "countersinks")]),
            &geometry,
            &hole_refs,
        )
        .into_iter()
        .filter(|csk| {
            if drill_point_cone_ids.is_empty() {
                return true;
            }
            let fids = crate::face_check::countersink_face_names(csk);
            let is_drill_point = !fids.is_empty() && fids.iter().all(|f| drill_point_cone_ids.contains(f));
            !is_drill_point
        })
        .collect();
        let mut countersinks_by_hole: IndexMap<String, Vec<Value>> = IndexMap::new();
        for countersink in &explicit_countersinks {
            let linked = if is_dict(countersink) { _find_hole_for_countersink(countersink, &hole_refs) } else { None };
            if let Some(linked) = linked {
                countersinks_by_hole.entry(key_of_hole(&key_of, linked)?).or_default().push(countersink.clone());
            }
        }
        let countersinks_value =
            Value::Object(countersinks_by_hole.iter().map(|(k, v)| (k.clone(), Value::Array(v.clone()))).collect());

        // Operations with their own setup face, built before the setup plan: the plan must reach them.
        let slot_operations = operations_of(crate::milling_slot_plan::milling_slot_operations(
            or(get(mf, "milling_slots"), get(&geometry, "milling_slots")),
            &dims,
        )?)?;
        let contour_operations = operations_of(crate::milling_contour_plan::milling_contour_operations(
            or(get(mf, "milling_contours"), get(&geometry, "milling_contours")),
            &dims,
        )?)?;
        // The outer edge breaks (d2o#1604): a step for each side and size; their corner blends are no milling surface.
        let edge_part = json!({
            "faces": faces_value,
            "bounding_box": {"z_min": get(&dims, "z_min"), "z_max": get(&dims, "z_max")},
            "countersinks": explicit_countersinks,
        });
        let through_block = if truthy(get(&geometry, "machining_frame")) {
            None
        } else {
            crate::milling_edge_breaks::through_profile_block(Some(&raw_geometry), node_id)
        };
        let mut edge_groups = crate::milling_edge_breaks::edge_breaks(&edge_part, through_block.as_ref())?;
        let mut edge_operations = operations_of(crate::milling_edge_breaks::edge_break_operations(
            &edge_groups,
            milling_cutters.map(|cutters| cutters.items.as_slice()),
            Some(&stock),
        )?)?;
        let surface_source = crate::milling_edge_breaks::without_edge_blends(
            or(get(mf, "milling_surfaces"), get(&geometry, "milling_surfaces")),
            &edge_groups,
            non_null(get(&geometry, "derived_features")),
        );
        let mut surface_operations =
            operations_of(crate::milling_surface_plan::milling_surface_operations(&surface_source, &dims)?)?;
        // Vertical-flange outer corner rounds with no corner-rounding mill: plan 2D flat-end-mill side-corner
        // contours before 3D ball-end-mill fallback and before setup planning so existing side setups are reused.
        let mut side_corner_plans: Vec<crate::milling_edge_breaks::SideCornerPlan> = vec![];
        let mut side_corner_face_ids: IndexSet<String> = IndexSet::new();
        if let Some(cutters) = milling_cutters {
            let (plans, replaced_ids) = crate::milling_edge_breaks::plan_side_corner_contours(
                &edge_operations,
                &part_faces,
                &dims,
                &stock,
                &cutters.items,
            )?;
            if !replaced_ids.is_empty() {
                let mut kept_groups = Vec::with_capacity(edge_groups.len());
                let mut kept_ops = Vec::with_capacity(edge_operations.len());
                for (group, op) in edge_groups.into_iter().zip(edge_operations.into_iter()) {
                    if !replaced_ids.contains(&op.id) {
                        kept_groups.push(group);
                        kept_ops.push(op);
                    }
                }
                edge_groups = kept_groups;
                edge_operations = kept_ops;
                for plan in &plans {
                    side_corner_face_ids.extend(plan.face_ids.iter().cloned());
                }
                side_corner_plans = plans;
            }
        }
        let legacy_brep_order = get_str(mf, "source") == Some("pythonocc_topology")
            && get_str(or(get(mf, "brep_extractor"), &json!({})), "version") == Some("brep-planar-feature-extractor-v4");
        let profiles: Vec<Value> = as_list(or(get(mf, "profiles"), get(&geometry, "profiles"))).to_vec();
        let mut outer_profile = _outer_profile_payload(&profiles, legacy_brep_order, Some((dk(&dims, "length"), dk(&dims, "width"))))?
            .filter(|p| truthy(p));
        if outer_profile.is_none() && !profiles.is_empty() && !part_faces.is_empty() {
            // Cached analyses extracted before protruding non-Z exterior faces were folded into
            // `profile-silhouette` (e.g. horizontal side boss F17 on PT-010277): rebuild the
            // augmented Z-silhouette on the fly so `finish_envelope` cuts the true stepped profile.
            if let Ok(Some(aug)) = crate::brep_feature_extractor::BrepFeatureExtractor::_silhouette_profile_with_faces(
                &profiles,
                &part_faces,
                &bbox,
            ) {
                outer_profile = _outer_profile_payload(
                    &[aug],
                    legacy_brep_order,
                    Some((dk(&dims, "length"), dk(&dims, "width"))),
                )?
                .filter(|p| truthy(p));
            }
        }
        // Modeled 3D helical screw-thread faces (flanks, crests, roots, termination caps) from
        // `step_sorter.classification`: cut by tapping / thread milling, never 3D ball-milled.
        let mut modeled_thread_faces: Vec<String> = {
            let mut set: IndexSet<String> = IndexSet::new();
            let ss = crate::step_sorter_parts::step_sorter_for_node(
                &raw_geometry,
                node_id.unwrap_or(""),
                None,
            )
            .unwrap_or(&NONE);
            let cls = get(ss, "classification");
            let push_fids = |arr: &[Value], out: &mut IndexSet<String>| {
                for v in arr {
                    if let Some(i) = v.as_i64().filter(|&i| i >= 0) {
                        out.insert(format!("F{}", i + 1));
                    } else if let Some(s) = v.as_str().filter(|s| s.starts_with('F')) {
                        out.insert(s.to_string());
                    }
                }
            };
            push_fids(as_list(get(get(cls, "hole_features"), "modeled_thread_face_ids")), &mut set);
            for feat in as_list(get(get(cls, "feature_register"), "features")) {
                let kind = get_str(feat, "kind").unwrap_or("");
                if kind.starts_with("thread_") || kind.starts_with("modeled_helix_") {
                    let fids = if truthy(get(feat, "all_face_ids")) {
                        as_list(get(feat, "all_face_ids"))
                    } else {
                        as_list(get(feat, "face_ids"))
                    };
                    push_fids(fids, &mut set);
                }
            }
            let mut v: Vec<String> = set.into_iter().collect();
            v.sort();
            v
        };
        // The faces that only a ball end mill makes (d2o#1440, milling_surface_finish).
        let mut surface_plans: IndexMap<String, Value> = IndexMap::new();
        let mut surface_facts: IndexMap<String, crate::milling_surface_finish::FaceFacts> = IndexMap::new();
        let mut turned_faces: Vec<String> = vec![];
        let mut extruded_profile_faces: IndexMap<String, Value> = IndexMap::new();
        if let Some(cutters) = milling_cutters {
            // A countersink or a hole entry is a cone on a hole axis: the candidates leave those (PT-002686).
            let mut excluded: std::collections::HashSet<String> = std::collections::HashSet::new();
            excluded.extend(modeled_thread_faces.iter().cloned());
            for hole in &all_holes {
                let ids: Vec<Value> = if truthy(get(hole, "source_face_ids")) {
                    as_list(get(hole, "source_face_ids")).to_vec()
                } else {
                    vec![get(hole, "face_id").clone()]
                };
                for face_id in ids {
                    if truthy(&face_id) {
                        excluded.insert(py_str(&face_id));
                    }
                }
            }
            // An edge break with no mill that we have or can buy (d2o#2123): its faces go to the ball end mill.
            let mut fallback: IndexMap<String, IndexSet<String>> = IndexMap::new();
            for operation in &edge_operations {
                if operation.status != "ready" {
                    let mut faces: IndexSet<String> = as_list(item(&operation.params, "face_ids")?).iter().map(py_str).collect();
                    faces.extend(as_list(item(&operation.params, "blend_face_ids")?).iter().map(py_str));
                    fallback.insert(operation.id.clone(), faces);
                }
            }
            excluded.extend(groove_face_ids.iter().cloned());
            excluded.extend(floor_ids.iter().cloned());
            let kept_groups: Vec<Value> = edge_groups
                .iter()
                .zip(edge_operations.iter())
                .filter(|(_, operation)| !fallback.contains_key(&operation.id))
                .map(|(group, _)| group.clone())
                .collect();
            excluded.extend(crate::milling_edge_breaks::edge_break_faces(&kept_groups));
            excluded.extend(side_corner_face_ids.iter().cloned());
            // Conical frustums on a hole axis whose angle/diameter has no matching chamfer mill
            // fall back to 3D ball-nose surface finishing when a ball end mill can reach them
            // cleanly (d2o#2327); drill-point cones are never diverted.
            let mut csk_fallback: IndexSet<String> = IndexSet::new();
            let csk_part_probe = json!({"faces": faces_value, "holes": all_holes});
            for pf in &part_faces {
                if !is_dict(pf)
                    || get_str(pf, "type") != Some("cone")
                    || get_str(pf, "material_side") == Some("external")
                {
                    continue;
                }
                let fid = py_str(get(pf, "id"));
                if fid.is_empty() || excluded.contains(&fid) {
                    continue;
                }
                let (matched_hole, role) = crate::face_check::_hole_cone(pf, &csk_part_probe, &json!({}))?;
                if role != Some("entry") {
                    continue;
                }
                let Some(hole) = matched_hole else { continue };
                let hole_d = _number(get(hole, "diameter")).unwrap_or(0.0);
                let ca = get(pf, "analytic_geometry");
                let major_d = _number(get(ca, "major_diameter_mm")).unwrap_or_else(|| {
                    let b = get(pf, "bbox");
                    let axis = crate::face_check::_cardinal(get(pf, "axis"));
                    ["x", "y", "z"]
                        .iter()
                        .filter(|k| Some(**k) != axis)
                        .map(|k| {
                            _number(get(b, &format!("{k}_max"))).unwrap_or(0.0)
                                - _number(get(b, &format!("{k}_min"))).unwrap_or(0.0)
                        })
                        .fold(0.0_f64, py_max2)
                });
                let angle_deg = _number(get(ca, "included_angle_deg"))
                    .or_else(|| _number(get(pf, "angle")))
                    .unwrap_or(90.0);
                let probe = json!([{
                    "diameter": num_f(hole_d),
                    "countersink_diameter": num_f(major_d),
                    "countersink_angle": num_f(angle_deg),
                }]);
                if crate::milling_catalogue::countersink_cutter(&probe, Some(&cutters.items), None)?.is_none() {
                    csk_fallback.insert(fid);
                }
            }
            let plan_part = json!({"faces": faces_value, "holes": all_holes, "bounding_box": bbox});
            let loader = || crate::milling_surface_extraction::registered_part_shape(&geometry, storage_root, node_id);
            let kept_shape_indexes: std::collections::HashSet<usize> = surface_operations
                .iter()
                .filter(|operation| operation.status == "ready")
                .filter_map(whole_top_index)
                .map(|index| index as usize)
                .collect();
            // Milling after turning (d2o#1707, #2218): the faces of revolution about the turning axis are turned.
            let revolution = _revolution_in_frame(get(&raw_geometry, TURNED_AXIS_KEY), get(&geometry, "machining_frame"));
            let mut forced_set: std::collections::HashSet<String> = fallback.values().flatten().cloned().collect();
            forced_set.extend(csk_fallback.iter().cloned());
            let forced: Option<std::collections::HashSet<String>> =
                if forced_set.is_empty() { None } else { Some(forced_set) };
            let (plans, facts, shape_index) = crate::milling_surface_finish::plan_faces(
                &plan_part,
                &loader,
                Some(&cutters.items),
                cutters.context(),
                non_null(get(&geometry, "machining_frame")),
                get(&stock, "material"),
                &excluded,
                &kept_shape_indexes,
                revolution.as_ref(),
                forced.as_ref(),
            )?;
            surface_plans = plans;
            surface_facts = facts;
            for (operation_id, face_ids) in &fallback {
                let all_planned = !face_ids.is_empty()
                    && face_ids.iter().all(|face_id| {
                        surface_plans.get(face_id).map_or(false, |plan| !truthy(get(plan, "limit")))
                    });
                if all_planned {
                    edge_operations.retain(|operation| &operation.id != operation_id);
                } else {
                    for face_id in face_ids {
                        surface_plans.shift_remove(face_id);
                    }
                }
            }
            for face_id in &csk_fallback {
                if surface_plans.get(face_id).map_or(true, |plan| truthy(get(plan, "limit"))) {
                    surface_plans.shift_remove(face_id);
                }
            }
            turned_faces = surface_facts.iter().filter(|(_, item)| item.turned).map(|(k, _)| k.clone()).collect();
            turned_faces.sort();
            // Strictly vertical 2D extruded/ruled spline walls on the outer silhouette (e.g. cycloid/gear/cam
            // discs) are side-milled by `finish_envelope` with a flat end mill instead of 3D ball-milled.
            if !blank_sized && !as_supplied_env.outer_walls {
                if let Some(outer) = outer_profile.as_ref() {
                    let outer_geom = get(outer, "profile");
                    let (cx, cy) = (dk(&dims, "x_center"), dk(&dims, "y_center"));
                    let mut fact_ids: Vec<String> = surface_facts.keys().cloned().collect();
                    fact_ids.sort();
                    for face_id in fact_ids {
                        let Some(info) = surface_facts[&face_id].extruded_wall.as_ref() else {
                            continue;
                        };
                        if info.axis != "z" {
                            continue;
                        }
                        if is_outer_profile_extruded_wall(info, outer_geom, cx, cy)? {
                            let combined_r = outer_profile_min_concave_radius(outer_geom, info.concave_radius_mm);
                            surface_plans.shift_remove(&face_id);
                            extruded_profile_faces.insert(
                                face_id,
                                json!({
                                    "axis": "z",
                                    "concave_radius_mm": opt_f(combined_r),
                                    "surface_kind": info.surface_kind,
                                }),
                            );
                        }
                    }
                }
            }
            let mut replaced: IndexSet<i64> = IndexSet::new();
            let plan_keys: Vec<String> = surface_plans.keys().cloned().collect();
            let wall_to_floor_fillet_keys: Vec<String> = surface_facts
                .iter()
                .filter(|(_, item)| item.wall_to_floor_fillet)
                .map(|(k, _)| k.clone())
                .collect();
            for face_id in plan_keys
                .iter()
                .chain(turned_faces.iter())
                .chain(extruded_profile_faces.keys())
                .chain(wall_to_floor_fillet_keys.iter())
            {
                if let Some(index) = shape_index.get(face_id) {
                    replaced.insert(*index as i64);
                }
            }
            surface_operations.retain(|operation| {
                operation.status == "ready" || whole_top_index(operation).map_or(true, |index| !replaced.contains(&index))
            });
        }
        let has_surface_plans = !surface_plans.is_empty();
        // Any cone face already claimed by a ready 3D surface finish plan (e.g. a collet taper or angled
        // conical boss like PT-009515 F6 or PT-010099 F5/F6) is not a countersink: drop it from
        // `countersinks_value` before setup planning so it does not falsely block hole reach (d2o#2303).
        let surface_planned_face_ids: IndexSet<String> = surface_plans
            .iter()
            .filter(|(_, plan)| !truthy(get(plan, "limit")))
            .map(|(fid, _)| fid.clone())
            .collect();
        let countersinks_value = if surface_planned_face_ids.is_empty() {
            countersinks_value
        } else {
            let mut filtered: JsonMap<String, Value> = JsonMap::new();
            for (k, list) in &countersinks_by_hole {
                let kept: Vec<Value> = list
                    .iter()
                    .filter(|csk| {
                        let fids = crate::face_check::countersink_face_names(csk);
                        fids.is_empty() || !fids.iter().all(|f| surface_planned_face_ids.contains(f))
                    })
                    .cloned()
                    .collect();
                if !kept.is_empty() {
                    filtered.insert(k.clone(), Value::Array(kept));
                }
            }
            Value::Object(filtered)
        };
        // The openings through the part that the stored record does not list (d2o#2283, PT-007777).
        let (late_pockets, late_slots) = crate::brep_pockets::missing_openings(
            &or_v(get(mf, "pockets"), json!([])),
            &or_v(get(mf, "slots"), json!([])),
            &or_v(or(get(mf, "faces"), get(&geometry, "faces")), json!([])),
            &or_v(or(get(mf, "sheet_topology"), get(&geometry, "sheet_topology")), json!({})),
        );
        let mut pocket_features: Vec<Value> = as_list(get(mf, "pockets")).to_vec();
        pocket_features.extend(late_pockets);
        let mut slot_features: Vec<Value> = as_list(get(mf, "slots")).to_vec();
        slot_features.extend(late_slots);
        let mut structured_pockets = _structured_planar_features(&pocket_features, &dims)?;
        let mut structured_slots = _structured_planar_features(&slot_features, &dims)?;
        // Each verified floor keeps its access face and its coordinate in the part frame.
        let mut planes_by_id: IndexMap<String, Value> = IndexMap::new();
        for face in &part_faces {
            if is_dict(face) && get_str(face, "type") == Some("plane") {
                planes_by_id.insert(py_str(get(face, "id")), face.clone());
            }
        }
        let plane_list: Vec<&Value> = planes_by_id.values().collect();
        let mut undercut_pockets: Vec<Value> = vec![];
        for planned in [&mut structured_pockets, &mut structured_slots] {
            for index in (0..planned.len()).rev() {
                let (feature, payload) = planned[index].clone();
                if truthy(get(&feature, "through")) {
                    continue; // an opening through the part (#1493): no floor, open on both sides
                }
                let floor = match planes_by_id.get(&py_str(get(&feature, "source_region_id"))) {
                    Some(f) if truthy(f) => f,
                    _ => continue,
                };
                if !str_in(get(floor, "outward_side"), &["+X", "-X", "+Y", "-Y", "+Z", "-Z"])
                    || _number(get(floor, "coordinate")).is_none()
                {
                    continue;
                }
                let reach = crate::milling_setup_plan::floor_reach(floor, &plane_list)?;
                if reach == "partial" {
                    limitations.push(json!(format!(
                        "Material covers part of the {} x {} mm pocket floor (an undercut). The preview cuts the full outline. We review this pocket.",
                        fmt_g(fitem(&payload, "length")?),
                        fmt_g(fitem(&payload, "width")?)
                    )));
                }
                if reach == "none" {
                    // An undercut floor: no 3-axis setup cuts it, so the plan has no pocket for it.
                    undercut_pockets.push(feature);
                    planned.remove(index);
                } else if get_str(floor, "outward_side") == Some("-Z") {
                    let depth = fitem(floor, "coordinate")? - dk(&dims, "z_min");
                    planned[index] = (feature, _bottom_pocket_payload(&payload, depth));
                }
            }
        }
        if !undercut_pockets.is_empty() {
            limitations.push(json!(format!(
                "{} pocket floor(s) are undercuts that a 3-axis setup cannot reach. We review them.",
                undercut_pockets.len()
            )));
        }

        // The setup plan (#670, docs/MILLING_SETUP_PLAN.md).
        let mut extra: Vec<Value> = vec![];
        // Grip stock (#878, docs/MILLING_SETUP_PLAN.md "Grip stock").
        let mut grip: Option<(f64, f64)> = None; // (top_mm, bottom_mm)
        let any_ready_surface = surface_operations.iter().any(|operation| operation.status == "ready");
        let skip_z_grip = as_supplied_env.top_skin || as_supplied_env.bottom_skin;
        if !blank_sized && !any_ready_surface && !skip_z_grip {
            if get_str(&stock, "source") == Some("finished_bbox_allowance") {
                let allowance = py_float(or(get(&stock, "allowance_per_side_mm"), &json!(CNC_STOCK_ALLOWANCE_MM)))?;
                let bottom = crate::milling_datums::grip_bottom_stock(dk(&dims, "height"), allowance);
                if let Some(bottom) = bottom {
                    set(&mut stock, "height", rnd(dk(&dims, "height") + allowance + bottom, 4));
                    grip = Some((allowance, bottom));
                }
            } else {
                let excess = py_max2(fitem(&stock, "height")? - dk(&dims, "height"), 0.0);
                let top = py_min2(CNC_STOCK_ALLOWANCE_MM, excess);
                let band = _grip_band(&stock, milling_cutters)?;
                if crate::milling_datums::grip_outline_depths(dk(&dims, "height"), excess - top, Some(top), Some(band), None).is_some() {
                    grip = Some((top, py_round(excess - top, 4)));
                }
            }
            if let Some((_, bottom)) = grip {
                set(&mut stock, "grip_stock_mm", num_f(bottom));
            }
        }
        let process_name = py_str(or(or(get(&cfg, "process"), get(body, "process_type")), &json!("")));
        if !blank_sized && get_str(&stock, "source") == Some("finished_bbox_allowance") && process_name == "cnc_milling" {
            // The block that D2O buys (d2o#2047): the price rounds the thinnest side up to a stock size.
            let names = ["length", "width", "height"];
            let mut sides: Vec<f64> = vec![];
            for key in names {
                sides.push(fitem(&stock, key)?);
            }
            let bought = crate::cnc_stock::planned_block_thickness(&cfg, &bbox, &sides)?;
            if let Some(bought) = bought {
                let thinnest = py_min_by_key(0..3usize, |index| (PyFloat(sides[*index]), names[*index] != "height")).unwrap();
                let locked_as_supplied = (names[thinnest] == "height" && as_supplied_env.both_skins())
                    || (names[thinnest] == "length" && as_supplied_env.x_walls)
                    || (names[thinnest] == "width" && as_supplied_env.y_walls);
                if !locked_as_supplied {
                    set(&mut stock, "rounded_from_mm", rnd(sides[thinnest], 4));
                    set(&mut stock, names[thinnest], rnd(bought, 4));
                    set(&mut stock, "rounding", json!("bought_block_thickness"));
                    if names[thinnest] == "height" {
                        if let Some((top, _)) = grip {
                            // The extra stock stays under the part with the grip stock; the flip setup faces it off.
                            let bottom = py_round(fitem(&stock, "height")? - dk(&dims, "height") - top, 4);
                            grip = Some((top, bottom));
                            set(&mut stock, "grip_stock_mm", num_f(bottom));
                        }
                    }
                }
            }
        }
        let stock_excess = fitem(&stock, "height")? - dk(&dims, "height");
        if grip.is_some() || (stock_excess > 1e-6 && any_ready_surface) {
            // A surface plan keeps the centred stock, and the grip stock needs the flip setup: both Z faces are faced.
            if !as_supplied_env.top_skin {
                extra.push(json!({"id": "stock_top", "kind": "stock_face", "label": "Face the stock top", "directions": [">Z"]}));
            }
            if !as_supplied_env.bottom_skin {
                extra.push(json!({"id": "stock_bottom", "kind": "stock_face", "label": "Face the stock bottom", "directions": ["<Z"]}));
            }
        } else if stock_excess > 1e-6 && !as_supplied_env.both_skins() {
            if as_supplied_env.top_skin {
                extra.push(json!({"id": "stock_bottom", "kind": "stock_face", "label": "Face the stock bottom", "directions": ["<Z"]}));
            } else if as_supplied_env.bottom_skin {
                extra.push(json!({"id": "stock_top", "kind": "stock_face", "label": "Face the stock top", "directions": [">Z"]}));
            } else {
                extra.push(json!({"id": "stock_thickness", "kind": "stock_thickness",
                    "label": format!("Remove {} mm of stock thickness", fmt_g(stock_excess)), "directions": [">Z", "<Z"]}));
            }
        }
        if !blank_sized && !as_supplied_env.outer_walls {
            extra.push(json!({"id": "outside_profile", "kind": "outside_profile", "label": "Cut the outside profile", "directions": [">Z", "<Z"]}));
        }
        for (feature, payload) in structured_pockets.iter().chain(structured_slots.iter()) {
            let face = py_str(item(payload, "face_selector")?);
            let is_through = truthy(get(feature, "through"));
            let directions = if is_through { vec![face.clone(), _opposite_face(&face)?] } else { vec![face.clone()] };
            let mut req = json!({
                "id": format!("structured:{}", py_str(or(get(feature, "id"), get(feature, "source_region_id")))),
                "kind": "pocket",
                "label": format!("{} x {} mm pocket or slot", fmt_g(fitem(payload, "length")?), fmt_g(fitem(payload, "width")?)),
                "directions": directions,
            });
            if is_through {
                if truthy(get(feature, "through_range_mm")) {
                    req["axial_range_mm"] = get(feature, "through_range_mm").clone();
                } else {
                    // Fallback to feature bbox along the pocket axis so setup_plan compares real reach
                    // from both opposite sides (e.g. PT-008767 `<X` 15 mm vs `>X` 140 mm).
                    let axis = face[1..2].to_lowercase();
                    let fbox = get(feature, "bbox");
                    if let (Some(lo), Some(hi)) = (
                        _number(get(fbox, &format!("{axis}_min"))),
                        _number(get(fbox, &format!("{axis}_max"))),
                    ) {
                        req["axial_range_mm"] = json!([rnd(py_min2(lo, hi), 4), rnd(py_max2(lo, hi), 4)]);
                    }
                }
            }
            extra.push(req);
        }
        let best_ball_for_groove = |diameter: f64, required_depth: f64, cutters: &OwnedCutters| -> Option<Value> {
            let mut candidates: Vec<&Value> = cutters
                .items
                .iter()
                .filter(|c| {
                    let cat = get_str(c, "category");
                    let is_ball = cat == Some("ball_end_mill")
                        || (cat == Some("end_mill")
                            && get_str(c, "end_type")
                                .map_or(false, |e| e.eq_ignore_ascii_case("ball")));
                    if !is_ball {
                        return false;
                    }
                    let Some(d) = _number(get(c, "diameter_mm")).filter(|d| *d > 0.0) else {
                        return false;
                    };
                    if d > diameter + 1e-6 {
                        return false;
                    }
                    let reach = or_num(_number(get(c, "reach_mm")), _number(get(c, "flute_mm")));
                    reach.map_or(true, |r| r + crate::milling_end_mill_rule::TOLERANCE_MM >= required_depth)
                })
                .collect();
            if candidates.is_empty() {
                return None;
            }
            candidates.sort_by(|a, b| {
                let a_cat = crate::milling_catalogue::is_catalogue(a);
                let b_cat = crate::milling_catalogue::is_catalogue(b);
                let a_d = _number(get(a, "diameter_mm")).unwrap_or(0.0);
                let b_d = _number(get(b, "diameter_mm")).unwrap_or(0.0);
                let a_r = or_num(_number(get(a, "reach_mm")), _number(get(a, "flute_mm"))).unwrap_or(f64::INFINITY);
                let b_r = or_num(_number(get(b, "reach_mm")), _number(get(b, "flute_mm"))).unwrap_or(f64::INFINITY);
                a_cat
                    .cmp(&b_cat)
                    .then_with(|| PyFloat(-a_d).cmp(&PyFloat(-b_d)))
                    .then_with(|| PyFloat(a_r).cmp(&PyFloat(b_r)))
            });
            Some(crate::milling_hole_methods::_tool(candidates[0]))
        };
        let mut groove_open_approaches: Vec<Option<(String, f64)>> = Vec::with_capacity(cylindrical_grooves.len());
        for (groove_index, groove) in cylindrical_grooves.iter().enumerate() {
            let open_approach = crate::milling_setup_plan::groove_open_approach(groove, &part_faces, &dims)?;
            let diameter = or_num(_number(get(groove, "diameter")), Some(0.0)).unwrap();
            let groove_length = _number(get(groove, "length")).unwrap_or(0.0);
            let axial_dirs = if let Some(side) = _side_face_coords(groove, &dims) {
                match crate::milling_setup_plan::groove_directions(groove, &part_faces)? {
                    Some(d) if !d.is_empty() => Some(d),
                    _ => Some(vec![side.0.clone(), _opposite_face(&side.0)?]),
                }
            } else {
                None
            };
            let use_open_ball = match (&open_approach, milling_cutters) {
                (Some((_, open_depth)), Some(cutters)) if diameter > 0.0 => {
                    if best_ball_for_groove(diameter, *open_depth, cutters).is_some() {
                        true
                    } else if axial_dirs.is_none() {
                        true
                    } else {
                        // Fall back to open-face ball milling when no axial tool reaches the groove length.
                        let axial_len = if groove_length > 0.0 { Some(groove_length) } else { None };
                        let found = crate::milling_hole_methods::hole_method(
                            diameter,
                            axial_len,
                            cutters,
                            Reach::Num(axial_len),
                            true,
                        )?;
                        get_str(&found, "method") == Some(MISSING)
                    }
                }
                (Some((_, open_depth)), None) => {
                    axial_dirs.is_none() || (groove_length > 0.0 && *open_depth < groove_length - 1e-6)
                }
                _ => false,
            };
            let directions = if use_open_ball {
                let (open_face, _) = open_approach.as_ref().unwrap();
                groove_open_approaches.push(open_approach.clone());
                vec![open_face.clone()]
            } else if let Some(dirs) = axial_dirs {
                groove_open_approaches.push(None);
                dirs
            } else {
                groove_open_approaches.push(None);
                continue;
            };
            let id_value = or(get(groove, "id"), get(groove, "source_face_id"));
            let id = if truthy(id_value) { py_str(id_value) } else { format!("semi-cylindrical-groove-{}", groove_index + 1) };
            extra.push(json!({"id": id, "kind": "groove", "label": "Semi-cylindrical groove", "directions": directions}));
        }
        for operation in slot_operations.iter().chain(&contour_operations).chain(&surface_operations).chain(&edge_operations) {
            let face = get(&operation.params, "face_selector");
            if operation.status == "ready" && face.as_str().map_or(false, is_face) {
                extra.push(json!({"id": format!("operation:{}", operation.id), "kind": operation.operation_type,
                    "label": operation.label, "directions": [face]}));
            }
        }
        if has_surface_plans {
            extra.extend(crate::milling_surface_finish::requirements(&surface_plans));
        }
        for plan in &side_corner_plans {
            extra.push(plan.setup_requirement());
        }
        for flat in items_if_list(get(&geometry, "turned_side_flats")) {
            // Milling after turning (turned_features.side_flats, #1356): a flat is cut from its own normal.
            if is_dict(flat) && get(flat, "face").as_str().map_or(false, is_face) {
                extra.push(json!({"id": format!("flat:{}", py_str(get(flat, "id"))), "kind": "flat", "label": "Mill the flat",
                    "directions": [get(flat, "face")]}));
            }
        }
        let hole_by_key: IndexMap<String, &Value> =
            holes.iter().zip(keyed_holes.iter()).map(|(hole, (key, _))| (key.clone(), hole)).collect();
        let part_planes: Vec<&Value> = crate::milling_setup_plan::_planes(&part_faces);
        let part_planes_ref: &[&Value] = &part_planes;
        // The same planes as a list of dicts, for the calls that take the plane list itself.
        let part_planes_owned: Vec<Value> = part_planes.iter().map(|plane| (*plane).clone()).collect();
        let dims_ref: &Value = &dims;
        // The first error of a reach function (`LocalReach`): the Python call that used the reach raises it.
        let reach_error_cell: RefCell<Option<ScError>> = RefCell::new(None);
        let reach_error = &reach_error_cell;
        let reach_failed = || -> ScResult<()> {
            match reach_error.borrow_mut().take() {
                Some(error) => Err(error),
                None => Ok(()),
            }
        };
        let stock_length = _number(get(&stock, "length")).unwrap_or(f64::NAN);
        let stock_width = _number(get(&stock, "width")).unwrap_or(f64::NAN);
        let stock_round = get_str(&stock, "stock_form") == Some("round_bar");
        // `max((float(stock[extent]) - dims[extent]) / 2, 0.0) if extent else 0.0`.
        let extent_allowance = |axis: &str| -> f64 {
            match side_extent(axis) {
                Some("length") => py_max2((stock_length - dk(dims_ref, "length")) / 2.0, 0.0),
                Some(_) => py_max2((stock_width - dk(dims_ref, "width")) / 2.0, 0.0),
                None => 0.0,
            }
        };

        // py-fn: build.local_reach
        // The reach of a hole for each cutter (Rajesh, 2026-10-26), as SubCAD `feature_depth.LocalReach`. None without
        // the hole range. Python default: `allowance=None` (the whole allowance).
        let local_reach = |hole: &Value, face: &str, span: Option<&[Value]>, diameter: f64, allowance: Option<f64>, approach_planes: Option<&Value>|
            -> ScResult<Option<OwnedReach>> {
            let span = match span {
                Some(s) if is_face(face) && s.len() == 2 => s,
                _ => return Ok(None),
            };
            if crate::milling_setup_frame::is_indexed_face(face) {
                let (_, plane) = face_plane_with(dims_ref, face, approach_planes);
                let (near, far) = near_far(span, plane)?;
                let allow = allowance.unwrap_or_else(|| py_max2(extent_allowance("x"), extent_allowance("y")));
                let reach_mm = if near <= 0.5 { far + allow } else { far };
                return Ok(Some(OwnedReach::Num(Some(reach_mm))));
            }
            let (axis, plane) = face_plane(dims_ref, face);
            let allowance = allowance.unwrap_or_else(|| extent_allowance(&axis));
            let (near, far) = near_far(span, plane)?;
            let center = if is_dict(get(hole, "center")) { get(hole, "center").clone() } else { json!({}) };
            let face = face.to_string();
            let (planes, part_dims) = (part_planes_ref, dims_ref);
            // py-fn: build.local_reach.reach
            let reach = move |cutter: &Value| -> Option<f64> {
                let top = crate::milling_setup_plan::local_top_depth(
                    planes,
                    &face,
                    part_dims,
                    &center,
                    crate::milling_hole_methods::local_reach_region(cutter, diameter),
                    None,
                );
                let top = match top {
                    Ok(top) => top,
                    Err(error) => {
                        reach_error.borrow_mut().get_or_insert(error);
                        return None;
                    }
                };
                let top = match top {
                    None => near,
                    Some(t) => py_min2(t, near),
                };
                Some(if top <= 0.01 { far + allowance } else { far - top })
            };
            Ok(Some(OwnedReach::Func(Rc::new(reach))))
        };

        // py-fn: build.half_method
        // Two-sided machining of a through hole from both ends when no single-sided tool reaches full depth
        // (d2o#1417 circular interpolation, extended in d2o#2320 to also support two-sided drilling with clean
        // overlap + drill-point clearance, e.g. PT-013105 Ø5.0 x 105.4 mm through bore).
        let half_method = |diameter: f64, length: Option<f64>, reach: Option<&OwnedReach>| -> ScResult<Option<Value>> {
            let (length, cutters) = match (length, milling_cutters) {
                (Some(l), Some(c)) if l != 0.0 => (l, c),
                _ => return Ok(None),
            };
            let half = length / 2.0 + TWO_SIDED_OVERLAP_MM;
            let full_reach = reach_of(reach);
            // 1. Try exact-diameter two-sided drilling first (`mill_first = false`): each end drills
            //    cylindrical depth `half = length/2 + overlap`, and `_reach_status` + `milling_math_program`
            //    account for the drill tip cone once so full cylindrical diameters overlap cleanly at center
            //    without double-counting the tip cone or exceeding flute `max_depth`.
            let half_drill = py_min2(half, length);
            let shorter_drill = length - half_drill;
            let half_reach_drill = move |cutter: &Value| -> Option<f64> {
                let full = full_reach.of(cutter);
                full.map(|full| py_max2(full - shorter_drill, half_drill))
            };
            let found_drill = crate::milling_hole_methods::hole_method(
                diameter,
                Some(half_drill),
                cutters,
                Reach::Func(&half_reach_drill),
                false,
            )?;
            reach_failed()?;
            if get_str(&found_drill, "method") == Some(DRILL) {
                return Ok(Some(merged(&found_drill, vec![("half_mm", rnd(half_drill, 4))])));
            }
            // 2. Fallback: two-sided circular interpolation with an end mill (`mill_first = true`).
            let shorter = length - half;
            // py-fn: build.half_method.half_reach
            let half_reach = move |cutter: &Value| -> Option<f64> {
                let full = full_reach.of(cutter);
                full.map(|full| py_max2(full - shorter, half))
            };
            let found = crate::milling_hole_methods::hole_method(diameter, Some(half), cutters, Reach::Func(&half_reach), true)?;
            reach_failed()?;
            Ok(if get_str(&found, "method") == Some(INTERPOLATION) {
                Some(merged(&found, vec![("half_mm", rnd(half, 4))]))
            } else {
                None
            })
        };

        // Asymmetric two-sided fallback when symmetric 50/50 split fails because one side sits
        // next to a step/boss (higher holder overhead) while the opposite face has clear reach.
        // Computes per-side capacities `near_cap + far_cap >= length + overlap` and validates
        // each side's cut depth through `hole_method`.
        let asymmetric_two_sided_method = |diameter: f64,
                                           near_len: Option<f64>,
                                           near_reach_opt: Option<&OwnedReach>,
                                           far_len: Option<f64>,
                                           far_reach_opt: Option<&OwnedReach>|
         -> ScResult<Option<(Value, Value)>> {
            let (near_len, far_len, cutters) = match (near_len, far_len, milling_cutters) {
                (Some(nl), Some(fl), Some(c)) if nl > 0.5 && fl > 0.5 => (nl, fl, c),
                _ => return Ok(None),
            };
            let length = py_max2(near_len, far_len);
            let total_needed = length + TWO_SIDED_OVERLAP_MM;
            let nr_full = reach_of(near_reach_opt);
            let fr_full = reach_of(far_reach_opt);

            // Find the maximum feasible cut depth achievable from each face across owned/available tools,
            // preferring owned tools first so catalogue tools never distort an owned-tool balanced split.
            let max_cap_for_side = |items: &[&Value], side_len: f64, side_reach: Reach| -> f64 {
                let mut best = 0.0_f64;
                for cutter in items {
                    let Some(cat) = crate::milling_hole_methods::canonical_category(cutter) else {
                        continue;
                    };
                    let Some(cd) = _number(get(cutter, "diameter_mm")) else {
                        continue;
                    };
                    let dia_ok = if cat == "drill_bit" {
                        (cd - diameter).abs() <= crate::milling_hole_methods::DRILL_MATCH_MM
                    } else if cat == "end_mill" {
                        let tight_max = py_max2(
                            py_min2(
                                diameter * crate::milling_hole_methods::INTERPOLATION_TIGHT_MAX_TOOL_RATIO,
                                diameter - crate::milling_hole_methods::INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM,
                            ),
                            diameter - crate::milling_hole_methods::INTERPOLATION_NON_CRIB_CLEARANCE_MM,
                        );
                        cd > 0.0
                            && (cd <= diameter * crate::milling_hole_methods::INTERPOLATION_MAX_TOOL_RATIO + 1e-9
                                || cd <= tight_max + 1e-9)
                    } else {
                        false
                    };
                    if !dia_ok {
                        continue;
                    }
                    let Some(eff_cut) = crate::milling_hole_methods::cutter_effective_hole_cut_mm(cutter) else {
                        continue;
                    };
                    let reach_lim = _number(get(cutter, "reach_mm")).unwrap_or(eff_cut);
                    let tip_deduct = if cat == "drill_bit" {
                        crate::milling_hole_methods::floor_cone_mm(cd, Some(cutter))
                    } else {
                        0.0
                    };
                    let full = side_reach.of(cutter).unwrap_or(side_len);
                    let overhead = py_max2(full - side_len, 0.0);
                    let cap = py_min2(eff_cut - tip_deduct, reach_lim - overhead - tip_deduct);
                    if cap > best {
                        best = cap;
                    }
                }
                best
            };

            let owned_refs: Vec<&Value> = cutters
                .items
                .iter()
                .filter(|c| !crate::milling_catalogue::is_catalogue(c))
                .collect();
            let all_refs: Vec<&Value> = cutters.items.iter().collect();
            let (mut near_cap, mut far_cap) = if !owned_refs.is_empty() {
                (
                    max_cap_for_side(&owned_refs, near_len, nr_full),
                    max_cap_for_side(&owned_refs, far_len, fr_full),
                )
            } else {
                (0.0, 0.0)
            };
            if near_cap < 1.0 || far_cap < 1.0 || near_cap + far_cap < total_needed - 1e-6 {
                near_cap = max_cap_for_side(&all_refs, near_len, nr_full);
                far_cap = max_cap_for_side(&all_refs, far_len, fr_full);
            }
            reach_failed()?;
            if near_cap < 1.0 || far_cap < 1.0 || near_cap + far_cap < total_needed - 1e-6 {
                return Ok(None);
            }
            let min_near = py_max2(1.0, total_needed - far_cap);
            let max_near = py_min2(near_cap, length - 0.5);
            if min_near > max_near + 1e-6 {
                return Ok(None);
            }
            let near_cut = (total_needed * 0.5).clamp(min_near, max_near);
            let far_cut = (total_needed - near_cut).clamp(1.0, py_min2(far_cap, length));
            if near_cut + far_cut < total_needed - 1e-6 {
                return Ok(None);
            }

            let eval_side = |cut_d: f64, side_len: f64, side_reach: Reach| -> ScResult<Option<Value>> {
                let drill_d = py_min2(cut_d, side_len);
                let shorter_drill = py_max2(side_len - drill_d, 0.0);
                let drill_reach_fn = move |c: &Value| -> Option<f64> {
                    side_reach.of(c).map(|full| py_max2(full - shorter_drill, drill_d))
                };
                let found_drill = crate::milling_hole_methods::hole_method(
                    diameter,
                    Some(drill_d),
                    cutters,
                    Reach::Func(&drill_reach_fn),
                    false,
                )?;
                reach_failed()?;
                if get_str(&found_drill, "method") == Some(DRILL) {
                    return Ok(Some(merged(&found_drill, vec![("half_mm", rnd(drill_d, 4))])));
                }
                let shorter_mill = py_max2(side_len - cut_d, 0.0);
                let mill_reach_fn = move |c: &Value| -> Option<f64> {
                    side_reach.of(c).map(|full| py_max2(full - shorter_mill, cut_d))
                };
                let found_mill = crate::milling_hole_methods::hole_method(
                    diameter,
                    Some(cut_d),
                    cutters,
                    Reach::Func(&mill_reach_fn),
                    true,
                )?;
                reach_failed()?;
                if get_str(&found_mill, "method") == Some(INTERPOLATION) {
                    return Ok(Some(merged(&found_mill, vec![("half_mm", rnd(cut_d, 4))])));
                }
                Ok(None)
            };

            let near_res = eval_side(near_cut, near_len, nr_full)?;
            let far_res = eval_side(far_cut, far_len, fr_full)?;
            match (near_res, far_res) {
                (Some(n), Some(f)) => Ok(Some((n, f))),
                _ => Ok(None),
            }
        };

        let end_mills_for_reach: Vec<&Value> = milling_cutters
            .map(|c| {
                c.items
                    .iter()
                    .filter(|item| {
                        crate::milling_hole_methods::canonical_category(item) == Some("end_mill")
                            && _number(get(item, "diameter_mm")).map_or(false, |d| d > 0.0)
                    })
                    .collect()
            })
            .unwrap_or_default();
        let mut through_by_req_id: IndexMap<String, &Value> = IndexMap::new();
        for (feature, _) in structured_pockets.iter().chain(structured_slots.iter()) {
            if truthy(get(feature, "through")) {
                let req_id = format!("structured:{}", py_str(or(get(feature, "id"), get(feature, "source_region_id"))));
                through_by_req_id.insert(req_id, feature);
            }
        }

        let toleranced = crate::milling_setup_plan::toleranced_hole_keys(&geometry, &cfg, node_id, &keyed_holes)?;
        // The owned drills a little under the size of a hole that its general tolerance still accepts. A tapped hole
        // keeps its tap drill, and a hole with a tolerance of their own keeps its exact size.
        let general_class = {
            let node = node_id.filter(|id| !id.is_empty()).unwrap_or("__body__");
            let block = crate::feature_tolerances::block_for_node(&geometry, node).unwrap_or(Value::Null);
            crate::feature_tolerances::general_class(&block, &cfg)
        };
        let near_drills = |key: &str, diameter: f64| -> Vec<(f64, OwnedCutters)> {
            match milling_cutters {
                Some(cutters)
                    if !tap_drills.contains_key(key)
                        && !thread_keys.contains(key)
                        && !intent_tapped_hole_keys.contains(key)
                        && !toleranced.contains(key) =>
                {
                    crate::milling_hole_methods::drills_within_tolerance(diameter, &general_class, cutters)
                }
                _ => Vec::new(),
            }
        };

        // py-fn: build.setup_reaches
        // A drill or end mill that D2O has or can buy reaches the hole from this face, or reaches half of it (d2o#1417),
        // or reaches a through pocket/slot from this face with local reach checked against adjacent walls.
        let setup_reaches = |requirement: &_Requirement, face: &str| -> ScResult<bool> {
            if requirement.kind == "pocket" {
                if end_mills_for_reach.is_empty() {
                    return Ok(true);
                }
                let Some(&feature) = through_by_req_id.get(&requirement.id) else {
                    return Ok(true);
                };
                if !is_face(face) {
                    return Ok(true);
                }
                let flipped = _through_feature(feature, face)?;
                let Some(cand) = _structured_planar_feature_payload(&flipped, dims_ref)?.filter(|c| truthy(c)) else {
                    return Ok(true);
                };
                let depth = or_num(or_num(_number(get(&cand, "max_depth")), _number(get(&cand, "depth"))), Some(0.0)).unwrap();
                let limit = _number(get(&cand, "max_tool_diameter"));
                let sizes: Vec<f64> = [_number(get(&cand, "length")), _number(get(&cand, "width"))]
                    .into_iter()
                    .flatten()
                    .filter(|v| *v > 0.0)
                    .collect();
                let narrow = if sizes.is_empty() {
                    None
                } else {
                    Some(sizes.iter().skip(1).fold(sizes[0], |best, v| py_min2(best, *v)))
                };
                let local = crate::machining_math_review::pocket_reach(
                    &cand,
                    Some(part_planes_ref),
                    Some(dims_ref),
                    Some(&part_faces),
                );
                for mill in &end_mills_for_reach {
                    let local_depth = match &local {
                        Some(reach_fn) => Some(reach_fn(mill)?),
                        None => None,
                    };
                    if crate::milling_end_mill_rule::pocket_fits(mill, narrow, depth, limit, false, local_depth) {
                        return Ok(true);
                    }
                }
                return Ok(false);
            }
            let hole = hole_by_key.get(&requirement.id).copied();
            let mut diameter = hole.and_then(|h| _number(get(h, "diameter")));
            if let Some(drill) = tap_drills.get(&requirement.id) {
                diameter = Some(*drill);
            }
            let (hole, diameter, cutters) = match (hole, diameter, milling_cutters) {
                (Some(h), Some(d), Some(c)) if requirement.kind == "hole" && d != 0.0 => (h, d, c),
                _ => return Ok(true),
            };
            let span = match &requirement.axial_range {
                Value::Array(a) => Some(a.as_slice()),
                _ => None,
            };
            let length = crate::milling_hole_methods::hole_length(hole, span)?;
            let req_planes = if requirement.approach_planes.is_empty() {
                None
            } else {
                let m: JsonMap<String, Value> = requirement.approach_planes.iter().map(|(k, v)| (k.clone(), num_f(*v))).collect();
                Some(Value::Object(m))
            };
            let reach = local_reach(hole, face, span, diameter, None, req_planes.as_ref())?;
            let found = crate::milling_hole_methods::hole_method(diameter, length, cutters, reach_of(reach.as_ref()), false)?;
            reach_failed()?;
            if get_str(&found, "method") != Some(MISSING) {
                return Ok(true);
            }
            if half_method(diameter, length, reach.as_ref())?.is_some() {
                return Ok(true);
            }
            if let Ok(other) = _opposite_face(face) {
                let far_reach = local_reach(hole, &other, span, diameter, None, req_planes.as_ref())?;
                if asymmetric_two_sided_method(diameter, length, reach.as_ref(), length, far_reach.as_ref())?.is_some() {
                    return Ok(true);
                }
            }
            for (size, drills) in near_drills(&requirement.id, diameter) {
                let reach = local_reach(hole, face, span, size, None, req_planes.as_ref())?;
                let found = crate::milling_hole_methods::hole_method(size, length, &drills, reach_of(reach.as_ref()), false)?;
                reach_failed()?;
                if get_str(&found, "method") == Some(DRILL) {
                    return Ok(true);
                }
            }
            Ok(false)
        };

        let mut setup_plan = crate::milling_setup_plan::milling_setup_plan(
            &keyed_holes,
            &faces_value,
            &dims,
            Some(&countersinks_value),
            Some(&thread_keys),
            Some(&toleranced),
            Some(&extra),
            if milling_cutters.is_some() { Some(&setup_reaches as &dyn Fn(&_Requirement, &str) -> ScResult<bool>) } else { None },
            if grip.is_some() { Some(">Z") } else { None },
        )?;
        let assignments = item(&setup_plan, "assignments")?.clone();
        let mut finish_steps: Vec<MachiningPlanOperation> = if has_surface_plans {
            operations_of(crate::milling_surface_finish::finish_operations(&surface_plans, &surface_facts, &assignments, None)?)?
        } else {
            vec![]
        };
        // The rough of each concave 3D surface deeper than one band (d2o#2123): pockets by levels before its finish.
        if has_surface_plans {
            let mut rough = operations_of(crate::milling_surface_finish::rough_operations(
                &surface_plans,
                &surface_facts,
                &assignments,
                &dims,
                milling_cutters.map(|cutters| cutters.items.as_slice()),
            )?)?;
            rough.extend(finish_steps);
            finish_steps = rough;
        }
        let mut plan_features: IndexMap<String, Value> = IndexMap::new();
        for feature in as_list(item(&setup_plan, "features")?) {
            plan_features.insert(py_str(item(feature, "id")?), feature.clone());
        }
        for planned in [&mut structured_pockets, &mut structured_slots] {
            for index in 0..planned.len() {
                let (feature, payload) = planned[index].clone();
                let id = format!("structured:{}", py_str(or(get(&feature, "id"), get(&feature, "source_region_id"))));
                let face = get(&assignments, &id);
                let face_text = face.as_str().unwrap_or("");
                if truthy(get(&feature, "through")) && is_face(face_text) && !py_eq(face, item(&payload, "face_selector")?) {
                    let rebuilt = _structured_planar_feature_payload(&_through_feature(&feature, face_text)?, &dims)?;
                    if let Some(rebuilt) = rebuilt.filter(|r| truthy(r)) {
                        planned[index] = (feature, rebuilt);
                    }
                }
            }
        }
        // Two-sided through pocket (docs/MILLING_SETUP_PLAN.md): each side cuts half of it (with the overlap) (#878).
        let mut second_sides: IndexMap<(usize, usize), Value> = IndexMap::new();
        for (group, planned) in [&mut structured_pockets, &mut structured_slots].into_iter().enumerate() {
            for index in 0..planned.len() {
                let (feature, payload) = planned[index].clone();
                if let Some((first, second)) = _two_sided_pocket(&feature, &payload, &dims, milling_cutters)? {
                    planned[index] = (feature, first);
                    second_sides.insert((group, index), second);
                }
            }
        }
        let thickness = get(&assignments, "stock_thickness");
        let faced = if as_supplied_env.top_skin && !as_supplied_env.bottom_skin {
            "<Z".to_string()
        } else if as_supplied_env.bottom_skin && !as_supplied_env.top_skin {
            ">Z".to_string()
        } else if str_in(thickness, &[">Z", "<Z"]) {
            thickness.as_str().unwrap().to_string()
        } else {
            "both".to_string()
        };

        let grip_top = grip.map(|g| num_f(g.0));
        let datums = match crate::milling_datums::milling_stock_datums(&stock, &dims, Some(&faced), grip_top.as_ref()) {
            Ok(d) => d,
            Err(error) if error.py_type() == "ValueError" => {
                let message = match &error {
                    ScError::ValueError(m) => m.clone(),
                    other => other.to_string(),
                };
                let mut plan = MachiningGeometryPlan::new(
                    "unavailable",
                    message.clone(),
                    body_id,
                    opt_str(node_id),
                    stock,
                    finished_envelope,
                    vec![],
                );
                plan.limitations = vec![json!(message)];
                return Ok(plan);
            }
            Err(error) => return Err(error),
        };
        set(&mut stock, "datums", datums.clone());
        // SubCAD coordinates are relative to the part centre; the preview places the stock around it.
        let origin = json!({"x": get(&dims, "x_center"), "y": get(&dims, "y_center"), "z": get(&dims, "z_center")});

        // py-fn: build.placed
        let placed = |item: &Value, face: &str| -> ScResult<(f64, f64)> {
            let center = if is_dict(get(item, "center")) { get(item, "center").clone() } else { json!({}) };
            let mut point = JsonMap::new();
            for key in ["x", "y", "z"] {
                let value = _number(get(&center, key)).unwrap_or_else(|| dk(&dims, &format!("{key}_center")));
                point.insert(key.to_string(), num_f(value));
            }
            crate::milling_setup_plan::face_coordinates(&Value::Object(point), face, &origin)
        };

        // py-fn: build.hole_face
        let hole_face = |hole: &Value| -> Option<String> {
            let face = get(&assignments, &key_str(hole));
            face.as_str().filter(|f| is_face(f)).map(str::to_string)
        };

        // py-fn: build.hole_through
        let hole_through = |hole: &Value| -> bool {
            plan_features.get(&key_str(hole)).map_or(false, |feature| truthy(get(feature, "through")))
        };
        let hole_far_end_open = |hole: &Value| -> bool {
            plan_features
                .get(&key_str(hole))
                .map_or(false, |feature| truthy(get(feature, "through")) || truthy(get(feature, "far_end_open")))
        };
        let hole_far_clearance = |hole: &Value| -> Option<f64> {
            plan_features.get(&key_str(hole)).and_then(|feature| _number(get(feature, "far_clearance_mm")))
        };

        // py-fn: build.face_depth
        // The depth of a blind hole from its setup face (TP-0127: the far step of a stepped hole starts inside).
        let face_depth = |hole: &Value, face: &str| -> ScResult<Option<f64>> {
            let depth = _number(get(hole, "depth"));
            let feat = plan_features.get(&key_str(hole));
            let span = span_of(feat);
            let (depth_value, span) = match (depth, span) {
                (Some(d), Some(s)) if !hole_through(hole) && is_face(face) => (d, s),
                _ => return Ok(depth),
            };
            let (_, plane) = face_plane_with(&dims, face, feat.map(|f| get(f, "approach_planes")));
            let (near, far) = near_far(span, plane)?;
            // Also take `far` when it exceeds the area-averaged cylinder depth (#2243).
            Ok(Some(if near > 0.01 || far > depth_value { far } else { depth_value }))
        };

        // py-fn: build.hole_far
        // The far end of the hole from the setup face (a side face keeps the stock allowance).
        let hole_far = |hole: &Value, face: &str| -> ScResult<Option<f64>> {
            let feat = plan_features.get(&key_str(hole));
            let span = match span_of(feat) {
                Some(s) if is_face(face) => s,
                _ => return face_depth(hole, face),
            };
            let (axis, plane) = face_plane_with(&dims, face, feat.map(|f| get(f, "approach_planes")));
            let allowance = if axis == "indexed" { 0.0 } else { extent_allowance(&axis) };
            let mut far = f64::NAN;
            for end in span {
                let distance = (py_float(end)? - plane).abs();
                far = if far.is_nan() { distance } else { py_max2(far, distance) };
            }
            Ok(Some(far + allowance))
        };

        // py-fn: build.entry_gap
        // How far below the setup face the hole starts (0: on the face); None without the hole range.
        let entry_gap = |key: &str, face: &str| -> Option<f64> {
            let feat = plan_features.get(key);
            let span = span_of(feat)?;
            if !is_face(face) {
                return None;
            }
            let (_, plane) = face_plane_with(&dims, face, feat.map(|f| get(f, "approach_planes")));
            let mut gap = f64::NAN;
            for end in span {
                let distance = (py_float(end).ok()? - plane).abs();
                gap = if gap.is_nan() { distance } else { py_min2(gap, distance) };
            }
            Some(gap)
        };

        // The outside profile is cut from the Z faces (op50_final_envelope). The same test as the two-sided profile below.
        let cutter_items: &[Value] = milling_cutters.map(|c| c.items.as_slice()).unwrap_or(&[]);
        let profile_mills: Vec<&Value> = cutter_items
            .iter()
            .filter(|cutter| {
                get_str(cutter, "category") == Some("end_mill")
                    && num_truthy(_number(or(get(cutter, "flute_mm"), get(cutter, "reach_mm"))))
            })
            .collect();
        let mut profile_deepest = 0.0f64;
        for (index, cutter) in profile_mills.iter().enumerate() {
            let flute = or_num(or_num(_number(get(cutter, "flute_mm")), _number(get(cutter, "reach_mm"))), Some(0.0)).unwrap();
            let reach = or_num(or_num(_number(get(cutter, "reach_mm")), _number(get(cutter, "flute_mm"))), Some(0.0)).unwrap();
            let value = py_min2(flute, reach);
            profile_deepest = if index == 0 { value } else { py_max2(profile_deepest, value) };
        }
        let outside = get(&assignments, "outside_profile");
        let profile_face = if str_in(outside, &[">Z", "<Z"]) { outside.as_str().unwrap().to_string() } else { ">Z".to_string() };
        let profile_faces: Vec<String> = if grip.is_some() || profile_deepest < dk(&dims, "height") - 1e-6 {
            vec![">Z".into(), "<Z".into()]
        } else {
            vec![profile_face.clone()]
        };
        let setup_order: Vec<String> = as_list(get(&setup_plan, "order")).iter().map(py_str).collect();

        // py-fn: build.side_allowance
        // The stock allowance on a side face when the setup of that face starts (d2o#2128).
        let side_allowance = |face: &str| -> f64 {
            let allowance = if crate::milling_setup_frame::is_indexed_face(face) {
                py_max2(extent_allowance("x"), extent_allowance("y"))
            } else {
                let axis = if is_face(face) { face[1..2].to_lowercase() } else { String::new() };
                extent_allowance(&axis)
            };
            if allowance <= 0.0 || blank_sized || stock_round || !setup_order.iter().any(|f| f == face) {
                return allowance;
            }
            let rank = setup_order.iter().position(|f| f == face).unwrap();
            let all_before = profile_faces
                .iter()
                .all(|item| setup_order.iter().position(|f| f == item).map_or(false, |at| at < rank));
            if all_before {
                0.0
            } else {
                allowance
            }
        };

        // Unfaced opposite-side stock allowance that a single-sided full-through hole must
        // break through (so `hole_method` accounts for the real cut depth and splits two-sided
        // instead of burying a short-flute end mill or exceeding drill max_depth).
        let exit_allowance = |face: &str| -> f64 {
            if blank_sized || stock_round {
                return 0.0;
            }
            let opp = match face {
                ">Z" => "<Z",
                "<Z" => ">Z",
                ">X" => "<X",
                "<X" => ">X",
                ">Y" => "<Y",
                "<Y" => ">Y",
                _ => return 0.0,
            };
            let opp_done_before = match (
                setup_order.iter().position(|f| f == face),
                setup_order.iter().position(|f| f == opp),
            ) {
                (Some(r), Some(orank)) => orank < r,
                _ => false,
            };
            if opp_done_before {
                return 0.0;
            }
            match face {
                ">Z" => fitem(&datums, "bottom_cleanup_depth_mm").unwrap_or(0.0).max(0.0),
                "<Z" => fitem(&datums, "top_cleanup_depth_mm").unwrap_or(0.0).max(0.0),
                _ => side_allowance(opp),
            }
        };

        // py-fn: build.hole_cut
        // The hole material that the flutes cut, and the reach (a function of the cutter, else the far end from the
        // setup face). Python defaults: `diameter=0.0`, `flutes=False`.
        let hole_cut = |hole: &Value, face: &str, diameter: f64, flutes: bool| -> ScResult<(Option<f64>, Option<OwnedReach>)> {
            let feat = plan_features.get(&key_str(hole));
            let span = match span_of(feat) {
                Some(s) if is_face(face) => s,
                _ => {
                    let depth = face_depth(hole, face)?;
                    return Ok((depth, depth.map(|depth| OwnedReach::Num(Some(depth)))));
                }
            };
            let approach_planes = feat.map(|f| get(f, "approach_planes"));
            let (_, plane) = face_plane_with(&dims, face, approach_planes);
            let datum_face_alw = match face {
                ">Z" => fitem(&datums, "top_cleanup_depth_mm").unwrap_or(0.0).max(0.0),
                "<Z" => fitem(&datums, "bottom_cleanup_depth_mm").unwrap_or(0.0).max(0.0),
                _ => 0.0,
            };
            let allowance = py_max2(side_allowance(face), datum_face_alw);
            let (near, far) = near_far(span, plane)?;
            let length = far - near + if flutes && near <= 0.01 { allowance } else { 0.0 };
            let size = if diameter != 0.0 { diameter } else { or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() };
            let reach = local_reach(hole, face, Some(span), size, Some(allowance), approach_planes)?;
            Ok((Some(length), Some(reach.unwrap_or(OwnedReach::Num(Some(far + allowance))))))
        };

        let mut top_holes: Vec<&Value> = hole_refs.iter().copied().filter(|hole| hole_face(hole).as_deref() == Some(">Z")).collect();
        top_holes = py_sorted_by_key(
            top_holes,
            |item| {
                (
                    py_str(or(or(get(item, "face_id"), get(item, "id")), &json!(""))),
                    PyFloat(or_num(_number(get(item, "diameter")), Some(0.0)).unwrap()),
                )
            },
            false,
        );
        let side_faces = [">X", "<X", ">Y", "<Y"];
        let is_side_face = |f: &str| side_faces.contains(&f) || crate::milling_setup_frame::is_indexed_face(f);
        // The method of each hole from the cutters D2O owns (#670 step 2, docs/MILLING_SETUP_PLAN.md).
        let mut hole_methods: IndexMap<String, Value> = IndexMap::new();
        // The size of each hole that a drill a little under it makes.
        let mut near_sizes: IndexMap<String, f64> = IndexMap::new();
        if let Some(cutters) = milling_cutters {
            // A flat floor takes an end mill, owned or from the catalogue, before a drill (d2o#1350).
            let floor_mills = OwnedCutters {
                items: cutters.items.iter().filter(|cutter| get_str(cutter, "category") == Some("end_mill")).cloned().collect(),
                not_assembled: cutters.not_assembled.clone(),
                context: cutters.context.clone(),
            };
            for (hole, (key, _)) in holes.iter().zip(keyed_holes.iter()) {
                let face = hole_face(hole);
                let mut diameter = _number(get(hole, "diameter"));
                if let Some(drill) = tap_drills.get(key) {
                    diameter = Some(*drill);
                }
                let (face, diameter) = match (face, diameter) {
                    (Some(f), Some(d)) if !f.is_empty() && d != 0.0 => (f, d),
                    _ => continue,
                };
                let length = hole_cut(hole, &face, diameter, false)?.0;
                // The flutes cut the hole and the stock allowance still above it (d2o#2128).
                let (flute_cut, reach) = hole_cut(hole, &face, diameter, true)?;
                // Single-sided through-holes reaching the opposite stock face must also cut
                // through any unfaced exit-side stock allowance (e.g. `bottom_cleanup_depth_mm`).
                // Keep `length` and `reach` unshifted for two-sided splits (which stop at half depth).
                let exit_alw = if hole_through(hole) {
                    let face_extent = match face.as_str() {
                        ">Z" | "<Z" => dk(&dims, "height"),
                        ">X" | "<X" => dk(&dims, "length"),
                        _ => dk(&dims, "width"),
                    };
                    let feat = plan_features.get(&key_str(hole));
                    let reaches_far_stock = span_of(feat)
                        .and_then(|s| {
                            let ap = feat.map(|f| get(f, "approach_planes"));
                            let (_, plane) = face_plane_with(&dims, &face, ap);
                            near_far(s, plane).ok().map(|(_, far)| far >= face_extent - 0.5)
                        })
                        .unwrap_or(true);
                    if reaches_far_stock {
                        exit_allowance(&face)
                    } else {
                        0.0
                    }
                } else {
                    0.0
                };
                let single_flute_cut = if exit_alw > 1e-6 {
                    flute_cut.map(|l| l + exit_alw)
                } else {
                    flute_cut
                };
                let single_reach_override: Option<OwnedReach> = if exit_alw > 1e-6 {
                    match &reach {
                        Some(OwnedReach::Num(v)) => Some(OwnedReach::Num(v.map(|x| x + exit_alw))),
                        Some(OwnedReach::Func(f)) => {
                            let f_clone = Rc::clone(f);
                            Some(OwnedReach::Func(Rc::new(move |c: &Value| {
                                f_clone(c).map(|x| x + exit_alw)
                            })))
                        }
                        None => None,
                    }
                } else {
                    None
                };
                let single_reach_ref = single_reach_override.as_ref().or(reach.as_ref());
                // A drill of the hole size or circular milling, by the lower total cost (B6, `cheaper_hole_method`).
                // Customer-marked tapped holes use the standard tap-drill diameter with a drill cone bottom.
                let found = if intent_tapped_hole_keys.contains(key) {
                    crate::milling_hole_methods::tap_drill_hole_method(
                        diameter,
                        single_flute_cut,
                        cutters,
                        reach_of(single_reach_ref),
                        hole_through(hole),
                        get_str(&stock, "material"),
                    )?
                } else {
                    crate::milling_hole_methods::cheaper_hole_method(
                        diameter,
                        single_flute_cut,
                        cutters,
                        reach_of(single_reach_ref),
                        floors.contains_key(key),
                        Some(&floor_mills),
                        hole_through(hole),
                        get_str(&stock, "material"),
                    )?
                };
                reach_failed()?;
                let head = json!({"hole_id": key, "face": face, "diameter_mm": num_f(diameter)});
                let method = union(&head, &found);
                let missing = get_str(&method, "method") == Some(MISSING);
                hole_methods.insert(key.clone(), method);
                if missing && hole_through(hole) {
                    // The Ø5.2 cotter hole across a Ø20 pin (PT-002288), a Z hole too (ST-07 PT-003082) (d2o#1417).
                    let other = _opposite_face(&face)?;
                    let near = half_method(diameter, length, reach.as_ref())?;
                    let (far_length, far_reach) = hole_cut(hole, &other, diameter, false)?;
                    let far = half_method(diameter, far_length, far_reach.as_ref())?;
                    let split_pair = match (near, far) {
                        (Some(n), Some(f)) => Some((n, f)),
                        _ => asymmetric_two_sided_method(
                            diameter,
                            length,
                            reach.as_ref(),
                            far_length.or(length),
                            far_reach.as_ref(),
                        )?,
                    };
                    if let Some((near, far)) = split_pair {
                        let mut two = JsonMap::new();
                        two.insert("face".into(), json!(other));
                        two.insert("method".into(), get(&far, "method").clone());
                        two.insert("tool".into(), get(&far, "tool").clone());
                        two.insert("half_mm".into(), item(&far, "half_mm")?.clone());
                        if truthy(get(&far, "cut")) {
                            two.insert("cut".into(), item(&far, "cut")?.clone());
                        }
                        let method = merged(&union(&head, &near), vec![("two_sided", Value::Object(two))]);
                        hole_methods.insert(key.clone(), method);
                    }
                }
                if hole_methods.get(key).map_or(true, |m| get_str(m, "method") != Some(MISSING)) {
                    continue;
                }
                // No tool makes the exact size (neither exact twist drill nor helical-boring end mill):
                // try an owned undersize drill when the ISO 2768 general tolerance accepts that hole.
                for (size, drills) in near_drills(key, diameter) {
                    let (cut, reach) = hole_cut(hole, &face, size, true)?;
                    let beyond = move |c: &Value| reach_of(reach.as_ref()).of(c).map(|far| far + exit_alw);
                    let found = crate::milling_hole_methods::cheaper_hole_method(
                        size,
                        cut.map(|l| l + exit_alw),
                        &drills,
                        Reach::Func(&beyond),
                        floors.contains_key(key),
                        Some(&floor_mills),
                        hole_through(hole),
                        get_str(&stock, "material"),
                    )?;
                    reach_failed()?;
                    if get_str(&found, "method") == Some(DRILL) {
                        let head = json!({"hole_id": key, "face": face, "diameter_mm": num_f(size),
                            "hole_diameter_mm": num_f(diameter),
                            "size_tolerance_mm": crate::feature_tolerances::iso_2768_linear_mm(Some(diameter), &general_class)});
                        hole_methods.insert(key.clone(), union(&head, &found));
                        near_sizes.insert(key.clone(), size);
                        break;
                    }
                }
            }
        }
        let hole_methods = hole_methods;

        // py-fn: build.interpolated
        let interpolated = |hole: &Value| -> bool {
            hole_methods.get(&key_str(hole)).map_or(false, |method| get_str(method, "method") == Some(INTERPOLATION))
        };

        let side_bores: Vec<&Value> = if milling_cutters.is_none() {
            // Without the cutter list, the old rule: a large side hole is a circular-milled bore.
            let bore_threshold =
                py_max2(8.0, py_min2(py_min2(dk(&dims, "length"), dk(&dims, "width")), dk(&dims, "height")) * 0.35);
            hole_refs
                .iter()
                .copied()
                .filter(|hole| {
                    hole_face(hole).map_or(false, |f| is_side_face(&f))
                        && or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap() >= bore_threshold
                })
                .collect()
        } else {
            hole_refs
                .iter()
                .copied()
                .filter(|hole| hole_face(hole).map_or(false, |f| is_side_face(&f)) && interpolated(hole))
                .collect()
        };
        let side_bore_ids: IndexSet<usize> = side_bores.iter().map(|hole| hole_id(hole)).collect();

        let stock_confidence = str_get(&stock, "confidence", "inferred");
        let stock_source = str_or(&stock, "source", "stock_allowance");
        if fitem(&datums, "top_cleanup_depth_mm")? > 1e-6 {
            let mut op = MachiningPlanOperation::new(
                "op10_datum_face",
                10,
                "face_mill",
                "Face and square first datums",
                "Face the stock to the planned part datum before feature machining.",
                json!({"depth": item(&datums, "top_cleanup_depth_mm")?, "face_selector": ">Z",
                    "target_plane_mm": item(&datums, "part_top_mm")?}),
            );
            op.confidence = stock_confidence.clone();
            op.preview_mode = "approximate".into();
            op.geometry_source = stock_source.clone();
            op.can_affect_final_shape = true;
            operations.push(op);
        }
        if fitem(&datums, "bottom_cleanup_depth_mm")? > 1e-6 {
            let mut op = MachiningPlanOperation::new(
                "op12_bottom_face",
                12,
                "face_mill",
                "Face the bottom datum",
                "Face the bottom of the stock to the planned part datum.",
                json!({"depth": item(&datums, "bottom_cleanup_depth_mm")?, "face_selector": "<Z",
                    "target_plane_mm": item(&datums, "part_top_mm")?}),
            );
            op.confidence = stock_confidence.clone();
            op.preview_mode = "approximate".into();
            op.geometry_source = stock_source.clone();
            op.can_affect_final_shape = true;
            operations.push(op);
        }

        let raised_profiles: Vec<Value> = as_list(get(mf, "raised_profiles")).to_vec();
        let housing_plan = _housing_profile_plan(&side_bores, &top_holes, &threads, &dims, &stock, Some(&raised_profiles))?;
        if let Some(housing_plan) = housing_plan.as_ref().filter(|h| truthy(h)) {
            let confidence = py_str(item(housing_plan, "confidence")?);
            let exact = confidence == "exact";
            let mut op = MachiningPlanOperation::new(
                "op15_prismatic_housing_profile",
                15,
                "profile_pocket",
                "Rough and finish raised housing profile",
                "Machine accessible stock around the raised housing/body form while leaving the base surfaces.",
                housing_plan.clone(),
            );
            op.confidence = confidence;
            op.feature_ids = if truthy(get(housing_plan, "source_feature_id")) {
                vec![py_str(item(housing_plan, "source_feature_id")?)]
            } else {
                vec![]
            };
            op.coverage_note = json!("Raised profile dimensions come from structured geometry. Tool reach, fixture clearance, and the target tolerance require verification.");
            op.preview_mode = if exact { "exact".into() } else { "approximate".into() };
            op.geometry_source = if exact { "raised_profile_feature".into() } else { "side_bore_hole_pattern_inference".into() };
            operations.push(op);
        }

        for (group, kind, prefix, sequence) in [(0usize, "pocket", "op16_structured_pocket", 17i64), (1, "slot", "op17_structured_slot", 19)] {
            let count = if group == 0 { structured_pockets.len() } else { structured_slots.len() };
            for position in 0..count {
                let (feature, mut payload) =
                    if group == 0 { structured_pockets[position].clone() } else { structured_slots[position].clone() };
                let index = position + 1;
                let base_id = format!("{prefix}_{index:02}");
                let has_profile = truthy(get(&payload, "profile"));
                let through = if truthy(get(&feature, "through")) { "through " } else { "" };
                let face = py_str(item(&payload, "face_selector")?);
                let description = if group == 0 {
                    format!("Machine a detected planar pocket floor from the {face} setup.")
                } else {
                    format!("Machine a detected enclosed slot floor from the {face} setup.")
                };
                let id_value = or(get(&feature, "id"), get(&feature, "source_region_id"));
                let mut op = MachiningPlanOperation::new(
                    base_id.clone(),
                    sequence,
                    if has_profile { "profile_pocket_exact" } else { "pocket" },
                    format!("Mill {} x {} mm {through}{kind}", fmt_g(fitem(&payload, "length")?), fmt_g(fitem(&payload, "width")?)),
                    description,
                    payload.clone(),
                );
                op.confidence = str_or(&feature, "confidence", "inferred");
                op.feature_ids = vec![if truthy(id_value) { py_str(id_value) } else { format!("{kind}-{index}") }];
                op.coverage_note = get(&feature, "coverage_note").clone();
                op.preview_mode =
                    if has_profile && get_str(&feature, "confidence") == Some("exact") { "exact".into() } else { "approximate".into() };
                op.geometry_source = if has_profile { "brep_profile_loop".into() } else { "planar_floor_bbox".into() };
                operations.push(op);
                let pushed = operations.len() - 1;
                let rest = _rest_operations(&base_id, sequence, &feature, &mut payload, milling_cutters, &rest_pocket_ids,
                    Some(&part_planes_owned), Some(&dims), Some(&faces_value))?;
                // `params=payload`: the same dict as the plan list, so the rest passes' change shows in both.
                operations[pushed].params = payload.clone();
                if group == 0 {
                    structured_pockets[position].1 = payload.clone();
                } else {
                    structured_slots[position].1 = payload.clone();
                }
                operations.extend(rest);
                let second = _second_side(&mut operations, &base_id, &feature, second_sides.get_mut(&(group, position)),
                    milling_cutters, &rest_pocket_ids, Some(&part_planes_owned), Some(&dims), Some(&faces_value))?;
                operations.extend(second);
            }
        }

        let extent_of = |face: &str| -> f64 {
            if let Some((rot_axis, _, _)) = crate::milling_setup_frame::parse_indexed_face(face) {
                let (l, w, h) = (dk(&dims, "length"), dk(&dims, "width"), dk(&dims, "height"));
                if rot_axis == 'Z' && (l - w).abs() <= 1.0 {
                    return l.max(w);
                }
                return crate::milling_setup_frame::indexed_projected_dims(face, l, w, h)
                    .map(|(_, _, ext)| ext)
                    .unwrap_or(l.max(w));
            }
            match face {
                ">Z" | "<Z" => dk(&dims, "height"),
                ">X" | "<X" => dk(&dims, "length"),
                _ => dk(&dims, "width"),
            }
        };

        // py-fn: build.drill_payload
        let drill_payload = |hole: &Value, face: &str| -> ScResult<Option<Value>> {
            let key = key_of_hole(&key_of, hole)?;
            let mut diameter = or_num(_number(get(hole, "diameter")), Some(0.0)).unwrap();
            if let Some(drill) = tap_drills.get(&key).or_else(|| near_sizes.get(&key)) {
                diameter = *drill;
            }
            if diameter <= 0.0 {
                return Ok(None);
            }
            let (cx, cy) = placed(hole, face)?;
            if !is_face(face) {
                return Err(ScError::key_error(py_repr(&json!(face))));
            }
            let extent = extent_of(face);
            let depth = or_num(face_depth(hole, face)?, Some(extent)).unwrap();
            let through = hole_through(hole);
            let mut payload = json!({"id": key, "diameter": num_f(diameter), "depth": num_f(py_min2(py_max2(depth, 0.1), extent + 2.0)),
                "cx": num_f(cx), "cy": num_f(cy), "through": through, "face_selector": face});
            if let Some(found) = floors.get(&key) {
                // A drill leaves a cone: the flat floor is made only by an end mill on a circular path.
                let size = or_num(_number(get(hole, "diameter")), Some(diameter)).unwrap();
                set(&mut payload, "floor_face_ids", json!(found));
                set(&mut payload, "floor", json!(_hole_floor_kind(&part_faces, found, size)?));
            }
            let far = if through && plan_features.get(&key).map_or(false, |f| truthy(get(f, "axial_range_mm"))) {
                hole_far(hole, face)?
            } else {
                None
            };
            if let Some(far) = far {
                if far < extent - 0.5 {
                    // A through hole that ends inside the part (a stepped part) goes to its own far end.
                    let cut = or_num(hole_cut(hole, face, 0.0, false)?.0, Some(far)).unwrap();
                    set(&mut payload, "depth", rnd(far, 4));
                    set(&mut payload, "depth_from_face", json!(true));
                    set(&mut payload, "cut_mm", rnd(cut, 4));
                } else if far > depth + 0.05 {
                    // A through hole whose far end spans across the part (e.g. a cross-hole split
                    // by an axial bore where raw cylinder area-averaged depth is shorter than extent,
                    // PT-009010 F5) drills through to its full far end.
                    set(&mut payload, "depth", num_f(py_min2(far, extent + 2.0)));
                }
            }
            if let Some(method) = hole_methods.get(&key).filter(|m| truthy(m)) {
                set(&mut payload, "method", item(method, "method")?.clone());
                set(&mut payload, "tool", get(method, "tool").clone());
                set(&mut payload, "reach", get(method, "reach").clone());
                if near_sizes.contains_key(&key) {
                    // The drawn size and its general tolerance: the drill is a little under the hole.
                    set(&mut payload, "hole_diameter", get(method, "hole_diameter_mm").clone());
                    set(&mut payload, "size_tolerance_mm", get(method, "size_tolerance_mm").clone());
                }
                if truthy(get(method, "cut")) {
                    // The flute and reach numbers of the plan's check, which the release generator checks (d2o#2060).
                    set(&mut payload, "cut", get(method, "cut").clone());
                }
                if truthy(get(method, "floor_tool")) {
                    set(&mut payload, "floor_tool", get(method, "floor_tool").clone());
                    set(&mut payload, "floor_mm", item(method, "floor_mm")?.clone());
                }
                if truthy(get(method, "drill_point")) {
                    set(&mut payload, "drill_point", json!(true));
                }
                if intent_tapped_hole_keys.contains(&key) {
                    set(&mut payload, "tapped_hole", json!(true));
                }
                if get_str(method, "method") == Some(MISSING) {
                    set(&mut payload, "tool_status", json!("missing"));
                    set(&mut payload, "needed_tool", item(method, "needed_tool")?.clone());
                    if truthy(get(method, "reason")) {
                        set(&mut payload, "reason", get(method, "reason").clone());
                    }
                }
            }
            Ok(Some(payload))
        };

        // A through drill cuts the whole axis line from its face: a coaxial hole of the same diameter on that line
        // (the far part of a stepped column, or a split cross-hole like PT-009010 F2+F5) is cut by it ONLY when the
        // winning drill actually reaches the coaxial sibling's far end, and the winning drill records all absorbed
        // sibling face IDs in `source_face_ids` / `op.feature_ids` so `face_check` credits every segment (d2o#2307).
        let line_key = |face: &str, payload: &Value| -> ScResult<String> {
            Ok(format!(
                "{face}|{:?}|{:?}|{:?}",
                py_round(fitem(payload, "cx")?, 3) + 0.0,
                py_round(fitem(payload, "cy")?, 3) + 0.0,
                py_round(fitem(payload, "diameter")?, 3) + 0.0
            ))
        };
        let is_two_sided_through = |hole: &Value| -> bool {
            hole_through(hole)
                && hole_methods
                    .get(&key_str(hole))
                    .map_or(false, |m| truthy(get(m, "two_sided")))
        };
        // Winner per coaxial line: (depth, id, two_sided, axial_length).
        // Prefer two-sided full-bore plans and longer actual axial cut lengths over shorter coaxial
        // split segments so a 50 mm segment cannot absorb a 105.4 mm two-sided bore alphabetically (d2o#2320).
        let mut through_lines: HashMap<String, (f64, String, bool, f64)> = HashMap::new();
        for hole in &hole_refs {
            if let Some(face) = hole_face(hole) {
                if !hole_through(hole) {
                    continue;
                }
                if let Some(payload) = drill_payload(hole, &face)?.filter(|p| truthy(p)) {
                    let line = line_key(&face, &payload)?;
                    let two_sided = is_two_sided_through(hole);
                    let axial_len = or_num(
                        hole_cut(hole, &face, 0.0, false)?.0,
                        _number(get(hole, "depth")),
                    )
                    .unwrap_or(0.0);
                    let candidate = (fitem(&payload, "depth")?, py_str(item(&payload, "id")?), two_sided, axial_len);
                    let current = through_lines
                        .get(&line)
                        .cloned()
                        .unwrap_or((-1.0, String::new(), false, -1.0));
                    let bigger = (candidate.2, PyFloat(candidate.3), PyFloat(candidate.0), &candidate.1)
                        > (current.2, PyFloat(current.3), PyFloat(current.0), &current.1);
                    through_lines.insert(line, if bigger { candidate } else { current });
                }
            }
        }
        let hole_source_face_ids = |hole: &Value| -> Vec<String> {
            let mut src: Vec<String> = Vec::new();
            for s in as_list(get(hole, "source_face_ids")) {
                let sid = py_str(s);
                if !sid.is_empty() && !src.contains(&sid) {
                    src.push(sid);
                }
            }
            let fid = py_str(get(hole, "face_id"));
            if !fid.is_empty() && !src.contains(&fid) {
                src.push(fid);
            }
            src
        };
        let mut through_absorbed: HashMap<String, Vec<String>> = HashMap::new();
        for hole in &hole_refs {
            if let Some(face) = hole_face(hole) {
                if let Some(payload) = drill_payload(hole, &face)?.filter(|p| truthy(p)) {
                    let line = line_key(&face, &payload)?;
                    let id = py_str(item(&payload, "id")?);
                    let depth = fitem(&payload, "depth")?;
                    if let Some(owner) = through_lines.get(&line) {
                        if owner.1 != id && owner.0 + 0.5 >= depth {
                            let list = through_absorbed.entry(owner.1.clone()).or_default();
                            if !list.contains(&id) {
                                list.push(id);
                            }
                            for sfid in hole_source_face_ids(hole) {
                                if !list.contains(&sfid) {
                                    list.push(sfid);
                                }
                            }
                        }
                    }
                }
            }
        }

        let attach_hole_source_faces = |hole: &Value, id: &str, payload: &mut Value| {
            let mut src: Vec<String> = as_list(get(payload, "source_face_ids"))
                .iter()
                .filter(|v| truthy(v))
                .map(py_str)
                .collect();
            for sfid in hole_source_face_ids(hole) {
                if !src.contains(&sfid) {
                    src.push(sfid);
                }
            }
            if let Some(absorbed) = through_absorbed.get(id) {
                if !src.contains(&id.to_string()) {
                    src.push(id.to_string());
                }
                for other in absorbed {
                    if !src.contains(other) {
                        src.push(other.clone());
                    }
                }
            }
            if !src.is_empty() {
                set(payload, "source_face_ids", json!(src));
            }
        };

        // py-fn: build.drill_groups
        let drill_groups = |group_holes: &[&Value]| -> ScResult<Vec<(String, f64, Vec<Value>)>> {
            let mut groups: IndexMap<String, (String, f64, Vec<Value>)> = IndexMap::new();
            for hole in group_holes {
                let face = hole_face(hole);
                let payload = match &face {
                    Some(f) => drill_payload(hole, f)?,
                    None => None,
                };
                let mut payload = match payload.filter(|p| truthy(p)) {
                    Some(p) => p,
                    None => continue,
                };
                let face = face.unwrap();
                let line = line_key(&face, &payload)?;
                let id = py_str(item(&payload, "id")?);
                let depth = fitem(&payload, "depth")?;
                if let Some(owner) = through_lines.get(&line) {
                    if owner.1 != id && owner.0 + 0.5 >= depth {
                        continue;
                    }
                }
                attach_hole_source_faces(hole, &id, &mut payload);
                let key = format!(
                    "{face}|{:?}|{:?}|{}",
                    py_round(fitem(&payload, "diameter")?, 3) + 0.0,
                    py_round(fitem(&payload, "depth")?, 3) + 0.0,
                    truthy(get(&payload, "through"))
                );
                let diameter = fitem(&payload, "diameter")?;
                groups.entry(key).or_insert_with(|| (face.clone(), diameter, vec![])).2.push(payload);
            }
            Ok(groups.into_values().collect())
        };

        let mut non_thread_top_holes: Vec<&Value> = vec![];
        let mut thread_top_holes: Vec<&Value> = vec![];
        for hole in &top_holes {
            if is_two_sided_through(hole) {
                continue;
            }
            let threaded = thread_keys.contains(&key_of_hole(&key_of, hole)?);
            if !threaded && !interpolated(hole) {
                non_thread_top_holes.push(*hole);
            }
            if threaded && !interpolated(hole) {
                thread_top_holes.push(*hole);
            }
        }

        let drill_feature_ids = |drill_features: &[Value]| -> Vec<String> {
            let mut fids: Vec<String> = Vec::new();
            for feature in drill_features {
                let id = py_str(get(feature, "id"));
                if !id.is_empty() && !fids.contains(&id) {
                    fids.push(id);
                }
                for s in as_list(get(feature, "source_face_ids")) {
                    let sid = py_str(s);
                    if !sid.is_empty() && !fids.contains(&sid) {
                        fids.push(sid);
                    }
                }
            }
            fids
        };

        // One sequence number for each operation kind: the stable sort keeps the features of a kind in their order (#563).
        let mut top_drill_group_count: usize = 0;
        for (group_index, (face, diameter, drill_features)) in drill_groups(&non_thread_top_holes)?.into_iter().enumerate() {
            top_drill_group_count = group_index + 1;
            let count = drill_features.len();
            let mut op = MachiningPlanOperation::new(
                format!("op20_drill_top_clearance_group_{:02}", top_drill_group_count),
                21,
                "drill",
                format!("Drill {count} x D{} mm top-access hole{}", fmt_g(diameter), plural(count)),
                "Preview of material removed for grouped top-access clearance or mounting holes.",
                json!({"holes": drill_features, "spot_drill": false, "face_selector": face}),
            );
            op.confidence = "exact".into();
            op.feature_ids = drill_feature_ids(&drill_features);
            op.preview_mode = "exact".into();
            op.geometry_source = "hole_axis_center_diameter".into();
            operations.push(op);
        }

        // py-fn: build.two_sided_groups
        // A through hole that no cutter reaches from one face (d2o#1417, d2o#2320): each opposite face
        // drills or circular-mills half of it with clean overlap.
        let two_sided_groups = |group_holes: &[&Value]| -> ScResult<Vec<(String, f64, Vec<Value>)>> {
            let mut groups: IndexMap<String, (String, f64, Vec<Value>)> = IndexMap::new();
            for hole in group_holes {
                let key = key_of_hole(&key_of, hole)?;
                let method = hole_methods.get(&key).ok_or_else(|| ScError::key_error(py_repr(&json!(key))))?;
                let near_face = hole_face(hole).unwrap_or_default();
                if let Some(near_payload) = drill_payload(hole, &near_face)?.filter(|p| truthy(p)) {
                    let line = line_key(&near_face, &near_payload)?;
                    let id = py_str(item(&near_payload, "id")?);
                    let depth = fitem(&near_payload, "depth")?;
                    if let Some(owner) = through_lines.get(&line) {
                        if owner.1 != id && owner.0 + 0.5 >= depth {
                            continue;
                        }
                    }
                }
                let near_method = get_str(method, "method").unwrap_or(INTERPOLATION).to_string();
                let two = item(method, "two_sided")?;
                let far_method = get_str(two, "method").unwrap_or(&near_method).to_string();
                let sides = [
                    (near_face, near_method, get(method, "tool").clone(), fitem(method, "half_mm")?, get(method, "cut").clone()),
                    (py_str(item(two, "face")?), far_method, get(two, "tool").clone(), fitem(two, "half_mm")?, get(two, "cut").clone()),
                ];
                for (face, side_method, tool, half, cut) in sides {
                    let mut payload = match drill_payload(hole, &face)?.filter(|p| truthy(p)) {
                        Some(p) => p,
                        None => continue,
                    };
                    let id = py_str(item(&payload, "id")?);
                    attach_hole_source_faces(hole, &id, &mut payload);
                    let start = or_num(hole_far(hole, &face)?, Some(fitem(&payload, "depth")?)).unwrap()
                        - or_num(hole_cut(hole, &face, 0.0, false)?.0, Some(0.0)).unwrap();
                    set(&mut payload, "face_selector", json!(face));
                    set(&mut payload, "method", json!(side_method));
                    set(&mut payload, "tool", tool.clone());
                    set(&mut payload, "two_sided", json!(true));
                    set(&mut payload, "depth_from_face", json!(true));
                    set(&mut payload, "depth", rnd(py_max2(start, 0.0) + half, 4));
                    set(&mut payload, "cut_mm", rnd(half, 4));
                    if let Value::Object(map) = &mut payload {
                        map.shift_remove("cut");
                    }
                    if truthy(&cut) {
                        set(&mut payload, "cut", cut.clone());
                    }
                    let group = format!(
                        "{face}|{side_method}|{:?}|{}|{}",
                        py_round(fitem(&payload, "diameter")?, 3) + 0.0,
                        py_repr(get(&payload, "depth")),
                        py_repr(get(&or_v(&tool, json!({})), "id"))
                    );
                    let diameter = fitem(&payload, "diameter")?;
                    groups.entry(group).or_insert_with(|| (face.clone(), diameter, vec![])).2.push(payload);
                }
            }
            Ok(groups.into_values().collect())
        };

        // Two-sided drilled Z through holes (d2o#2320, e.g. PT-013105 Ø5.0 x 105.4 mm through bore):
        // emit half-depth drill operations from >Z and <Z setups with clean midpoint overlap.
        let z_drill_halves: Vec<&Value> = hole_refs
            .iter()
            .copied()
            .filter(|hole| str_in(&json!(hole_face(hole)), &[">Z", "<Z"]) && !interpolated(hole) && is_two_sided_through(hole))
            .collect();
        let mut bottom_drill_group_count: usize = 0;
        for (face, diameter, drill_features) in two_sided_groups(&z_drill_halves)? {
            let count = drill_features.len();
            let (op_id, seq, label, desc) = if face == ">Z" {
                top_drill_group_count += 1;
                (
                    format!("op20_drill_top_clearance_group_{:02}", top_drill_group_count),
                    21,
                    format!("Drill {count} x D{} mm top-access hole{} (half, from this face)", fmt_g(diameter), plural(count)),
                    "Two-sided through-hole drilling from the top setup with clean midpoint overlap.",
                )
            } else {
                bottom_drill_group_count += 1;
                (
                    format!("op22_drill_bottom_group_{:02}", bottom_drill_group_count),
                    22,
                    format!("Drill {count} x D{} mm hole{} from the bottom (half, from this face)", fmt_g(diameter), plural(count)),
                    "Two-sided through-hole drilling from the bottom setup with clean midpoint overlap.",
                )
            };
            let mut op = MachiningPlanOperation::new(
                op_id,
                seq,
                "drill",
                label,
                desc,
                json!({"holes": drill_features, "spot_drill": false, "face_selector": face}),
            );
            op.confidence = "exact".into();
            op.feature_ids = drill_feature_ids(&drill_features);
            op.preview_mode = "exact".into();
            op.geometry_source = "hole_axis_center_diameter".into();
            operations.push(op);
        }

        // Holes without an owned drill of their size: circular interpolation with an owned end mill.
        let z_bores: Vec<&Value> = hole_refs
            .iter()
            .copied()
            .filter(|hole| str_in(&json!(hole_face(hole)), &[">Z", "<Z"]) && interpolated(hole))
            .collect();
        let z_halves: Vec<&Value> = z_bores
            .iter()
            .copied()
            .filter(|hole| is_two_sided_through(hole))
            .collect();
        let single: Vec<&Value> =
            z_bores.iter().copied().filter(|hole| !z_halves.iter().any(|other| std::ptr::eq(*hole, *other))).collect();
        let mut bore_groups = drill_groups(&single)?;
        bore_groups.extend(two_sided_groups(&z_halves)?);
        for (group_index, (face, diameter, bore_features)) in bore_groups.into_iter().enumerate() {
            let count = bore_features.len();
            let tool = or_v(get(&bore_features[0], "tool"), json!({}));
            let tool_diameter = fmt_g(_number(get(&tool, "diameter_mm")).unwrap_or(0.0));
            let half_text = if bore_features.iter().all(|feature| truthy(get(feature, "two_sided"))) { " (half, from this face)" } else { "" };
            let label = if bore_features.iter().all(|feature| get_str(feature, "floor") == Some("counterbore")) {
                format!("Mill {count} x D{} mm counterbore{} with the Ø{tool_diameter} mm end mill", fmt_g(diameter), plural(count))
            } else {
                let flat = if bore_features.iter().all(|feature| truthy(get(feature, "floor"))) { "flat-bottom " } else { "" };
                format!("Circular-mill {count} x D{} mm {flat}hole{}{half_text} with the Ø{tool_diameter} mm end mill", fmt_g(diameter), plural(count))
            };
            let mut op = MachiningPlanOperation::new(
                format!("op23_interpolate_{}_group_{:02}", if face == ">Z" { "top" } else { "bottom" }, group_index + 1),
                23,
                "bore",
                label,
                "We own no drill of this size: an owned end mill mills the hole on a circular path.",
                json!({"holes": bore_features, "face_selector": face, "method": INTERPOLATION, "tool": tool}),
            );
            op.confidence = "exact".into();
            op.feature_ids = drill_feature_ids(&bore_features);
            op.preview_mode = "approximate".into();
            op.geometry_source = "hole_axis_center_diameter".into();
            operations.push(op);
        }

        let bottom_holes: Vec<&Value> = hole_refs
            .iter()
            .copied()
            .filter(|hole| {
                hole_face(hole).as_deref() == Some("<Z") && !interpolated(hole) && !is_two_sided_through(hole)
            })
            .collect();
        for (face, diameter, drill_features) in drill_groups(&bottom_holes)? {
            bottom_drill_group_count += 1;
            let count = drill_features.len();
            let mut op = MachiningPlanOperation::new(
                format!("op22_drill_bottom_group_{:02}", bottom_drill_group_count),
                22,
                "drill",
                format!("Drill {count} x D{} mm hole{} from the bottom", fmt_g(diameter), plural(count)),
                "Preview of material removed for holes that open only at the bottom, or that the bottom setup drills.",
                json!({"holes": drill_features, "spot_drill": false, "face_selector": face}),
            );
            op.confidence = "exact".into();
            op.feature_ids = drill_feature_ids(&drill_features);
            op.preview_mode = "exact".into();
            op.geometry_source = "hole_axis_center_diameter".into();
            operations.push(op);
        }

        let (mut countersinks, countersink_note) = _countersink_features(
            &cfg, &geometry, &dims, &hole_refs, &top_holes, &thread_keys, &hole_face, &placed, &key_of,
        )?;
        // The entry chamfers of the planned holes, on every setup face (d2o#1363).
        let entry_items = _entry_cone_items(&part_faces, &hole_refs, &mut countersinks, &dims, &hole_face, &placed, &key_of)?;
        countersinks.extend(entry_items);
        // Exclude cones already machined by ready 3D surface finish steps or promoted blind drill points (d2o#2303).
        let mut non_countersink_cones: IndexSet<String> = surface_planned_face_ids.clone();
        non_countersink_cones.extend(drill_point_cone_ids.iter().cloned());
        for op in &finish_steps {
            if op.status == "ready" {
                for face in items_if_list(get(&op.params, "faces")) {
                    if let Some(fid) = get_str(face, "id").filter(|s| !s.is_empty()) {
                        non_countersink_cones.insert(fid.to_string());
                    }
                }
            }
        }
        if !non_countersink_cones.is_empty() {
            countersinks.retain(|item| {
                let fids = crate::face_check::countersink_face_names(item);
                fids.is_empty() || !fids.iter().all(|f| non_countersink_cones.contains(f))
            });
        }
        // Record the local entry plane of each countersink from its linked hole's axial span so recessed countersinks
        // on stepped surfaces cut at the true local face rather than the top of the part bounding box.
        for item in &mut countersinks {
            if truthy(get(item, "entry_plane_mm")) {
                continue;
            }
            let Some(face) = get_str(item, "face_selector").filter(|f| is_face(f)) else { continue };
            let hole_key = py_str(get(item, "hole_id"));
            let Some(span) = span_of(plan_features.get(&hole_key)) else { continue };
            let axis = face[1..2].to_lowercase();
            let sign = if face.starts_with('>') { 1.0 } else { -1.0 };
            let centre = dk(&dims, &format!("{axis}_center"));
            let mut best = f64::NAN;
            for end in span {
                let value = sign * (py_float(end)? - centre);
                best = if best.is_nan() { value } else { py_max2(best, value) };
            }
            if best.is_finite() {
                let end_plane = if sign > 0.0 { dk(&dims, &format!("{axis}_max")) } else { dk(&dims, &format!("{axis}_min")) };
                let face_end = sign * (end_plane - centre);
                let entry_value = if 0.0 < best - face_end && best - face_end <= 0.05 { face_end } else { best };
                set(item, "entry_plane_mm", num_f(py_round(entry_value, 4)));
            }
        }
        // py-fn: build.chamfer_reaches (with its inner `ok`, uncurried: `chamfer_reaches(items, face)(cutter)`)
        // A chamfer mill reaches the countersinks of a face when its reach covers the depth from the highest part face
        // inside the circle of its holder above each countersink down to the bottom of the countersink.
        let chamfer_reaches = |items: &[Value], face: &str, cutter: &Value| -> ScResult<bool> {
            let reach = match _number(get(cutter, "reach_mm")) {
                Some(r) if is_face(face) => r,
                _ => return Ok(true),
            };
            let region = crate::milling_hole_methods::local_reach_region(&merged(cutter, vec![("category", json!("chamfer_mill"))]), 0.0);
            let axis_key = face[1..2].to_lowercase();
            let sign_f = if face.starts_with('>') { 1.0 } else { -1.0 };
            let (first, second) = crate::milling_setup_plan::_transverse(&axis_key)?;
            let axis_top = if sign_f > 0.0 {
                dk(dims_ref, &format!("{axis_key}_max"))
            } else {
                dk(dims_ref, &format!("{axis_key}_min"))
            };
            let axis_center = dk(dims_ref, &format!("{axis_key}_center"));
            for item in items {
                // A countersink item gives its centre on the face as cx, cy (origin-relative transverse coords).
                // local_top_depth compares against part_planes in dims coordinates, so restore the dims origin.
                let (cx, cy) = match (_number(get(item, "cx")), _number(get(item, "cy"))) {
                    (Some(x), Some(y)) => (x, y),
                    _ => continue,
                };
                let mut center = JsonMap::new();
                center.insert(first.to_string(), num_f(cx + dk(dims_ref, &format!("{first}_center"))));
                center.insert(second.to_string(), num_f(cy + dk(dims_ref, &format!("{second}_center"))));
                let center = Value::Object(center);
                let own_ids: IndexSet<String> = crate::face_check::countersink_face_names(item).into_iter().collect();
                let other_faces: Vec<Value> = if own_ids.is_empty() {
                    part_faces.clone()
                } else {
                    part_faces
                        .iter()
                        .filter(|pf| !own_ids.contains(&py_str(get(pf, "id"))))
                        .cloned()
                        .collect()
                };
                let entry_depth = _number(get(item, "entry_plane_mm"))
                    .map(|ep| py_max2((axis_top - (axis_center + sign_f * ep)) * sign_f, 0.0));
                let own_plane = crate::milling_setup_plan::local_top_depth(part_planes_ref, face, dims_ref, &center, 0.01, None)?;
                let own = match (own_plane, entry_depth) {
                    (Some(o), Some(e)) => Some(py_min2(o, e)),
                    (Some(o), None) => Some(o),
                    (None, Some(e)) => Some(e),
                    (None, None) => None,
                };
                let top = crate::milling_setup_plan::local_top_depth(part_planes_ref, face, dims_ref, &center, region, Some(&other_faces))?;
                let (own, top) = match (own, top) {
                    (Some(o), Some(t)) => (o, t),
                    _ => continue,
                };
                // The body of the cutter goes down to the countersink: no part face above it may lie inside its radius.
                let body_radius = or_num(_number(get(cutter, "diameter_mm")), Some(0.0)).unwrap() / 2.0 + 0.5;
                let wall = crate::milling_setup_plan::local_top_depth(part_planes_ref, face, dims_ref, &center, body_radius, Some(&other_faces))?;
                if let Some(wall) = wall {
                    if wall < own - 1e-6 {
                        return Ok(false);
                    }
                }
                let cone = or_num(_number(get(item, "depth")), Some(0.0)).unwrap();
                if own + cone - top > reach + 1e-6 {
                    return Ok(false);
                }
            }
            Ok(true)
        };

        // One step for each setup face and canonical chamfer mill angle: one chamfer mill cuts one
        // standard angle (countersink_cutter), so small near-standard chamfers (e.g. 88.12° and 88.86°
        // within 0.05 mm radial/axial deviation of 90°) share one 90° chamfer mill batch.
        let countersink_angle = |item: &Value| crate::milling_catalogue::canonical_countersink_angle(item);
        let mut countersink_faces: Vec<(String, f64)> = vec![];
        for countersink in &countersinks {
            let pair = (py_str(item(countersink, "face_selector")?), countersink_angle(countersink));
            if !countersink_faces.iter().any(|known| known.0 == pair.0 && known.1 == pair.1) {
                countersink_faces.push(pair);
            }
        }
        let pick_countersink_tool = |items: &[Value], face: &str| -> ScResult<Option<Value>> {
            let choice = match milling_cutters {
                Some(cutters) => {
                    let mut kept = vec![];
                    for cutter in &cutters.items {
                        if get_str(cutter, "category") != Some("chamfer_mill") || chamfer_reaches(items, face, cutter)? {
                            kept.push(cutter.clone());
                        }
                    }
                    Some(plain_cutters(kept))
                }
                None => None,
            };
            _countersink_tool(items, choice.as_ref(), &stock)
        };
        let mut op_counter = 0usize;
        for (face, angle) in &countersink_faces {
            let group_items: Vec<Value> = countersinks
                .iter()
                .filter(|item| get(item, "face_selector").as_str() == Some(face.as_str()) && countersink_angle(item) == *angle)
                .cloned()
                .collect();
            let group_tool = pick_countersink_tool(&group_items, face)?;
            // If no single chamfer mill covers all countersinks on this face/angle (e.g. mixed small and
            // large pilot diameters or recessed vs surface holes), split into per-item tool batches.
            let batches: Vec<(Vec<Value>, Option<Value>)> = if group_tool.is_some() || group_items.len() <= 1 {
                vec![(group_items, group_tool)]
            } else {
                let mut grouped: Vec<(Vec<Value>, Option<Value>)> = vec![];
                for item in group_items {
                    let tool = pick_countersink_tool(std::slice::from_ref(&item), face)?;
                    let tool_id = tool.as_ref().map(|t| py_str(or(get(t, "catalog_id"), get(t, "id"))));
                    if let Some(slot) = grouped.iter_mut().find(|(_, t)| {
                        t.as_ref().map(|v| py_str(or(get(v, "catalog_id"), get(v, "id")))) == tool_id
                    }) {
                        slot.0.push(item);
                    } else {
                        grouped.push((vec![item], tool));
                    }
                }
                grouped
            };
            for (items, tool) in batches {
                if items.is_empty() {
                    continue;
                }
                let exact = items.iter().all(|item| get_str(item, "confidence") == Some("exact"));
                let mut params = json!({"countersinks": items, "face_selector": face});
                if let Some(tool) = tool {
                    set(&mut params, "tool", tool);
                }
                let mut op = MachiningPlanOperation::new(
                    if op_counter == 0 { "op25_countersinks".to_string() } else { format!("op25_countersinks_{:02}", op_counter + 1) },
                    // Top countersinks follow both clearance drilling (21) and tap drilling (27), before threading (30).
                    if face == ">Z" { 28 } else { 42 },
                    "countersink",
                    format!("Countersink/chamfer {} {}feature{}", items.len(), if face == ">Z" { "top-access " } else { "" }, plural(items.len())),
                    "Preview of countersink/chamfer material removal for the linked holes.",
                    params,
                );
                op_counter += 1;
                op.confidence = if exact { "exact".into() } else { "inferred".into() };
                op.feature_ids = items.iter().map(|item| py_str(get(item, "id"))).collect();
                op.coverage_note = opt_text(&countersink_note);
                op.preview_mode = if exact { "exact".into() } else { "approximate".into() };
                op.geometry_source = if exact { "linked_conical_surface".into() } else { "configured_count_inference".into() };
                operations.push(op);
            }
        }
        // Drop any unavailable conical-surface review ops whose B-rep face is already made by a planned countersink.
        let mut csk_covered_indices: std::collections::HashSet<i64> = std::collections::HashSet::new();
        for csk in &countersinks {
            for fid in crate::face_check::countersink_face_names(csk) {
                if let Some(n) = fid.trim_start_matches('F').parse::<i64>().ok().filter(|n| *n > 0) {
                    csk_covered_indices.insert(n - 1);
                }
            }
        }
        if !csk_covered_indices.is_empty() {
            surface_operations.retain(|operation| {
                operation.status == "ready"
                    || whole_top_index(operation).map_or(true, |index| !csk_covered_indices.contains(&index))
            });
        }
        if let Some(note) = countersink_note.as_ref().filter(|n| !n.is_empty()) {
            limitations.push(json!(note));
        }

        for (group_index, (face, diameter, drill_features)) in drill_groups(&thread_top_holes)?.into_iter().enumerate() {
            let count = drill_features.len();
            let mut op = MachiningPlanOperation::new(
                format!("op26_drill_top_tap_group_{:02}", group_index + 1),
                27,
                "drill",
                format!("Drill {count} x D{} mm tap-drill hole{}", fmt_g(diameter), plural(count)),
                "Preview of material removed for top-side tap-drill holes before threading.",
                json!({"holes": drill_features, "spot_drill": false, "face_selector": face}),
            );
            op.confidence = "exact".into();
            op.feature_ids = drill_feature_ids(&drill_features);
            op.preview_mode = "exact".into();
            op.geometry_source = "tap_drill_hole_axis_center_diameter".into();
            operations.push(op);
        }

        let mut threads_by_face: IndexMap<String, Vec<Value>> = IndexMap::new();
        for (position, (thread, hole)) in _thread_holes_with_faces(&threads, &hole_refs, &part_faces).into_iter().enumerate() {
            let index = position + 1;
            if !internal_thread(thread) {
                continue;
            }
            let hole = hole.filter(|h| truthy(h));
            let face = hole.and_then(|h| hole_face(h));
            let id_value = or(get(thread, "id"), get(thread, "thread_id"));
            let feature_id = if truthy(id_value) { py_str(id_value) } else { format!("thread-{index}") };
            let size = py_str(or(or(get(thread, "thread_size"), get(thread, "size")), &json!("")));
            let upper = sc_py::py_upper(&size).replace('×', "X");
            let stripped = upper.strip_prefix('M').unwrap_or(&upper);
            let nominal = _number(&json!(stripped.split('X').next().unwrap_or("")));
            let starts = match as_dict(thread).and_then(|m| m.get("starts")) {
                Some(v) => v.clone(),
                None => json!(1),
            };
            let mut item_value = json!({
                "id": feature_id,
                "hole_id": Value::Null,
                "diameter": opt_f(or_num(nominal, _number(get(thread, "diameter")))),
                "thread_pitch": opt_f(_number(get(thread, "pitch"))),
                "depth": opt_f(_number(get(thread, "depth"))),
                "hand": or_v(or(get(thread, "hand"), get(thread, "handedness")), json!("right")),
                "starts": starts,
                "confirmed": get(thread, "confirmed"),
                "thread_class": get(thread, "thread_class"),
                "size": size,
            });
            if let (Some(face), Some(hole)) = (face.as_ref(), hole) {
                let key = key_of_hole(&key_of, hole)?;
                let span = span_of(plan_features.get(&key));
                let mut entry: Option<f64> = None;
                let mut hole_depth = _number(get(hole, "depth"));
                if let Some(span) = span {
                    let axis = face[1..2].to_lowercase();
                    let sign = if face.starts_with('>') { 1.0 } else { -1.0 };
                    let centre = dk(&dims, &format!("{axis}_center"));
                    let mut best = f64::NAN;
                    for end in span {
                        let value = sign * (py_float(end)? - centre);
                        best = if best.is_nan() { value } else { py_max2(best, value) };
                    }
                    let mut entry_value = best;
                    // Clamp sub-0.05 mm B-rep UV-bound overshoot past the finished setup face (PT-006694, #2243).
                    let end_plane = if sign > 0.0 { dk(&dims, &format!("{axis}_max")) } else { dk(&dims, &format!("{axis}_min")) };
                    let face_end = sign * (end_plane - centre);
                    if 0.0 < entry_value - face_end && entry_value - face_end <= 0.05 {
                        entry_value = face_end;
                    }
                    entry = Some(entry_value);
                    // Never let reported total hole depth (e.g. including a drill-point cone) exceed the cylindrical span.
                    let span_len = (py_float(&span[1])? - py_float(&span[0])?).abs();
                    if let Some(depth) = hole_depth {
                        if span_len > 1e-3 && depth > span_len + 1e-3 {
                            hole_depth = Some(py_round(span_len, 4));
                        }
                    }
                }
                let (cx, cy) = placed(hole, face)?;
                set(&mut item_value, "cx", num_f(cx));
                set(&mut item_value, "cy", num_f(cy));
                set(&mut item_value, "hole_id", json!(key));
                set(&mut item_value, "drill_mm", opt_f(tap_drills.get(&key).copied()));
                let is_through = hole_through(hole);
                let is_through_wall = !is_through && hole_far_end_open(hole);
                set(&mut item_value, "through", json!(is_through));
                if is_through_wall {
                    set(&mut item_value, "through_wall", json!(true));
                    set(&mut item_value, "far_end_open", json!(true));
                    if let Some(clearance) = hole_far_clearance(hole) {
                        set(&mut item_value, "far_clearance_mm", num_f(clearance));
                    }
                }
                set(&mut item_value, "hole_depth", opt_f(hole_depth));
                set(&mut item_value, "entry_plane_mm", opt_f(entry));
                // A blind thread as deep as its hole is as deep as the tap goes (d2o#2061, milling_tapping.made_thread).
            }
            threads_by_face.entry(face.clone().unwrap_or_else(|| "unknown".into())).or_default().push(item_value);
        }
        for (face, face_threads) in &threads_by_face {
            // One tap for each step (d2o#2056): the threads of a face by size, pitch and hole kind.
            let mut groups: IndexMap<String, Vec<Value>> = IndexMap::new();
            for feature in face_threads {
                let key = format!(
                    "{}|{}|{}",
                    sc_py::py_upper(&py_str(or(get(feature, "size"), &json!("")))),
                    py_repr(get(feature, "thread_pitch")),
                    crate::milling_tapping::thread_is_open_exit(feature)
                );
                groups.entry(key).or_default().push(feature.clone());
            }
            let base = if face == ">Z" {
                "op30_threading".to_string()
            } else {
                format!("op30_threading_{}", face.replace('>', "pos").replace('<', "neg"))
            };
            for (group_index, features) in groups.values().enumerate() {
                let (tool, tool_reason) = match milling_cutters {
                    Some(cutters) => _tap_tool(features, Some(cutters), &stock)?,
                    None => (None, None),
                };
                // The assumed thread depth is what the tap of the step reaches (B6, d2o#2122 open 2).
                let features: Vec<Value> =
                    features.iter().map(|feature| crate::milling_tapping::made_thread(feature, tool.as_ref())).collect::<ScResult<_>>()?;
                let mut params = json!({"threads": features, "face_selector": face});
                if let Some(tool) = tool.as_ref().filter(|t| truthy(t)) {
                    set(&mut params, "tool", tool.clone());
                }
                if tool.as_ref().map_or(true, |t| t.is_null()) {
                    if let Some(reason) = tool_reason.as_ref().filter(|r| !r.is_empty()) {
                        set(&mut params, "tool_reason", json!(reason));
                    }
                }
                let mut op = MachiningPlanOperation::new(
                    if group_index == 0 { base.clone() } else { format!("{base}_{:02}", group_index + 1) },
                    80,
                    "threading",
                    format!("Tap {} internal thread(s) on {face}", features.len()),
                    "Tap the configured internal threads after machining their pilot holes.",
                    params,
                );
                op.confidence = if truthy(get(&cfg, "thread_list")) || !feature_intents.tapped_hole_intents.is_empty() {
                    "exact".into()
                } else {
                    "inferred".into()
                };
                op.feature_ids = features.iter().map(|feature| py_str(get(feature, "id"))).collect();
                op.preview_mode = "symbolic".into();
                op.geometry_source = "thread_requirement_linked_hole".into();
                op.can_affect_final_shape = false;
                if face == "unknown" {
                    let note = "One or more threads could not be linked to a specific hole setup face; defaulted to >Z.";
                    op.coverage_note = json!(note);
                    if !limitations.iter().any(|l| l.as_str() == Some(note)) {
                        limitations.push(json!(note));
                    }
                }
                operations.push(op);
            }
        }

        for (position, groove) in cylindrical_grooves.iter().enumerate() {
            let groove_index = position + 1;
            let id_value = or(get(groove, "id"), get(groove, "source_face_id"));
            let feature_id = if truthy(id_value) { py_str(id_value) } else { format!("semi-cylindrical-groove-{groove_index}") };
            let selector = get(&assignments, &feature_id);
            let diameter = or_num(_number(get(groove, "diameter")), Some(0.0)).unwrap();
            let selector = match selector.as_str() {
                Some(s) if is_face(s) && diameter > 0.0 => s.to_string(),
                _ => continue,
            };
            let (cx, cy) = placed(groove, &selector)?;
            let length = _number(get(groove, "length"));
            if let Some((ref open_face, open_depth)) = groove_open_approaches.get(position).and_then(|o| o.as_ref()) {
                if *open_face == selector {
                    // Open semi-cylindrical groove approached straight down from its unobstructed open
                    // cardinal face with a ball-nose end mill (d2o#2321, e.g. PT-013120 R1.2 vent grooves).
                    let depth_with_allow = open_depth + side_allowance(&selector);
                    let mut groove_tool = JsonMap::new();
                    if let Some(cutters) = milling_cutters {
                        if let Some(ball) = best_ball_for_groove(diameter, depth_with_allow, cutters) {
                            groove_tool.insert("method".into(), json!("ball_end_mill"));
                            groove_tool.insert("tool".into(), ball);
                        } else {
                            groove_tool.insert("method".into(), json!(MISSING));
                            groove_tool.insert(
                                "reason".into(),
                                json!(format!(
                                    "No Ø{} mm or smaller ball end mill that we have or can buy reaches the {} mm deep semi-cylindrical groove from {}.",
                                    fmt_g(diameter),
                                    fmt_g(py_round(depth_with_allow, 2)),
                                    selector
                                )),
                            );
                        }
                    } else {
                        groove_tool.insert("method".into(), json!("ball_end_mill"));
                    }
                    let groove_len = length.filter(|l| *l > 0.0).unwrap_or(diameter);
                    let mut params = JsonMap::new();
                    params.insert("diameter".into(), num_f(diameter));
                    params.insert("depth".into(), num_f(py_round(py_max2(depth_with_allow, 0.1), 4)));
                    params.insert("groove_length".into(), num_f(py_round(groove_len, 4)));
                    params.insert("length".into(), num_f(py_round(groove_len, 4)));
                    params.insert("cx".into(), num_f(cx));
                    params.insert("cy".into(), num_f(cy));
                    params.insert("through".into(), json!(false));
                    params.insert("depth_from_face".into(), json!(true));
                    params.insert("approach".into(), json!("open_face_ball_mill"));
                    params.insert("face_selector".into(), json!(selector));
                    params.insert("angular_span_deg".into(), opt_f(_number(get(groove, "angular_span_deg"))));
                    params.insert(
                        "source_face_ids".into(),
                        or_v(get(groove, "source_face_ids"), json!([get(groove, "source_face_id")])),
                    );
                    for (k, v) in groove_tool {
                        params.insert(k, v);
                    }
                    let mut op = MachiningPlanOperation::new(
                        format!("op32_semi_cylindrical_groove_{groove_index:02}"),
                        33,
                        "semi_cylindrical_groove",
                        format!("Ball-mill R{} mm semi-cylindrical groove", fmt_g(py_round(diameter / 2.0, 3))),
                        format!("Ball-nose milling of an open semi-cylindrical groove straight down from {selector} setup."),
                        Value::Object(params),
                    );
                    op.confidence = str_or(groove, "confidence", "inferred");
                    op.feature_ids = vec![feature_id];
                    op.preview_mode = "approximate".into();
                    op.geometry_source = "grouped_cylindrical_brep_faces".into();
                    operations.push(op);
                    continue;
                }
            }
            let depth = if num_truthy(length) {
                length.unwrap()
            } else {
                let (l, w, h) = (fitem(&stock, "length")?, fitem(&stock, "width")?, fitem(&stock, "height")?);
                py_max2(py_max2(l, w), h)
            };
            // The groove goes to its far end from the setup face (its centre and length along the axis) (d2o#2161).
            let axis = selector[1..2].to_lowercase();
            let bbox_value = if is_dict(get(groove, "bbox")) { get(groove, "bbox").clone() } else { json!({}) };
            let (low, high) = (_number(get(&bbox_value, &format!("{axis}_min"))), _number(get(&bbox_value, &format!("{axis}_max"))));
            let middle = match (low, high) {
                (Some(l), Some(h)) if h > l => Some((l + h) / 2.0),
                _ => {
                    if is_dict(get(groove, "center")) {
                        _number(get(or(get(groove, "center"), &json!({})), &axis))
                    } else {
                        None
                    }
                }
            };
            let mut groove_depth: Option<f64> = None;
            if let Some(middle) = middle {
                if num_truthy(length) {
                    let (_, plane) = face_plane(&dims, &selector);
                    // The allowance still on the face when its setup starts (`side_allowance`, d2o#2128).
                    let allowance = side_allowance(&selector);
                    let value = (plane - middle).abs() + fitem(groove, "length")? / 2.0;
                    let size = match axis.as_str() {
                        "x" => dk(&dims, "length"),
                        "y" => dk(&dims, "width"),
                        _ => dk(&dims, "height"),
                    };
                    // Only a groove that ends inside the part; one through the part keeps the through cut.
                    groove_depth = if value < size - 0.5 { Some(value + allowance) } else { None };
                }
            }
            // The groove is part of a circle round an axis along the setup axis (milling_hole_methods, mill_first, #1401).
            let groove_span: Option<Vec<Value>> = match middle {
                Some(middle) if num_truthy(length) => {
                    let half_length = fitem(groove, "length")? / 2.0;
                    Some(vec![num_f(middle - half_length), num_f(middle + half_length)])
                }
                _ => None,
            };
            let groove_method = match milling_cutters {
                Some(cutters) => {
                    let local = local_reach(groove, &selector, groove_span.as_deref(), diameter, Some(side_allowance(&selector)), None)?;
                    let reach = local.unwrap_or(OwnedReach::Num(Some(if num_truthy(groove_depth) { groove_depth.unwrap() } else { depth })));
                    let size = if num_truthy(length) { length.unwrap() } else { depth };
                    let found = crate::milling_hole_methods::hole_method(diameter, Some(size), cutters, reach.as_reach(), true)?;
                    reach_failed()?;
                    found
                }
                None => json!({}),
            };
            // The tool of either method; a groove with no tool keeps the reason of the tool search.
            let mut groove_tool = JsonMap::new();
            if str_in(get(&groove_method, "method"), &[INTERPOLATION, DRILL]) && truthy(get(&groove_method, "tool")) {
                groove_tool.insert("method".into(), item(&groove_method, "method")?.clone());
                groove_tool.insert("tool".into(), get(&groove_method, "tool").clone());
                if truthy(get(&groove_method, "cut")) {
                    groove_tool.insert("cut".into(), item(&groove_method, "cut")?.clone());
                }
            } else if truthy(get(&groove_method, "reason")) {
                groove_tool.insert("reason".into(), item(&groove_method, "reason")?.clone());
            }
            let mut params = JsonMap::new();
            params.insert("diameter".into(), num_f(diameter));
            params.insert(
                "depth".into(),
                num_f(py_max2(if num_truthy(groove_depth) { groove_depth.unwrap() } else { depth }, 0.1)),
            );
            params.insert("cx".into(), num_f(cx));
            params.insert("cy".into(), num_f(cy));
            params.insert("through".into(), json!(true));
            if num_truthy(groove_depth) {
                params.insert("depth_from_face".into(), json!(true));
            }
            params.insert("face_selector".into(), json!(selector));
            params.insert("angular_span_deg".into(), opt_f(_number(get(groove, "angular_span_deg"))));
            params.insert(
                "source_face_ids".into(),
                or_v(get(groove, "source_face_ids"), json!([get(groove, "source_face_id")])),
            );
            for (k, v) in groove_tool {
                params.insert(k, v);
            }
            let mut op = MachiningPlanOperation::new(
                format!("op32_semi_cylindrical_groove_{groove_index:02}"),
                33,
                "semi_cylindrical_groove",
                format!("Mill D{} mm semi-cylindrical groove", fmt_g(diameter)),
                format!("Preview of an open cylindrical groove/channel on {selector} setup."),
                Value::Object(params),
            );
            op.confidence = str_or(groove, "confidence", "inferred");
            op.feature_ids = vec![feature_id];
            op.coverage_note = json!("Preview is approximate until SubCAD exposes a true open cylindrical groove operation.");
            op.preview_mode = "approximate".into();
            op.geometry_source = "grouped_cylindrical_brep_faces".into();
            operations.push(op);
        }

        for (position, bore) in side_bores.iter().enumerate() {
            let bore_index = position + 1;
            let selector = hole_face(bore);
            let diameter = or_num(_number(get(bore, "diameter")), Some(0.0)).unwrap();
            let selector = match selector {
                Some(s) if !s.is_empty() && diameter > 0.0 => s,
                _ => continue,
            };
            let (cx, cy) = placed(bore, &selector)?;
            // A recorded through value stays as given; else the open ends of the setup plan decide.
            let through: Value = match as_dict(bore).and_then(|m| m.get("through")) {
                Some(v) => v.clone(),
                None => json!(hole_through(bore)),
            };
            let first_depth = if !truthy(&through) { face_depth(bore, &selector)? } else { None };
            let mut depth = or_num(or_num(first_depth, _number(get(bore, "depth"))), Some(0.0)).unwrap();
            let feature_id = key_of_hole(&key_of, bore)?;
            // The owned end mill of the method (#670 step 2); none with the old rule.
            let method_of = hole_methods.get(&feature_id).cloned().unwrap_or_else(|| json!({}));
            let mut bore_tool = JsonMap::new();
            for key in ["method", "tool", "cut"] {
                let value = get(&method_of, key);
                if truthy(value) {
                    bore_tool.insert(key.into(), value.clone());
                }
            }
            if let Some(found) = floors.get(&feature_id) {
                let size = or_num(_number(get(bore, "diameter")), Some(diameter)).unwrap();
                bore_tool.insert("floor_face_ids".into(), json!(found));
                bore_tool.insert("floor".into(), json!(_hole_floor_kind(&part_faces, found, size)?));
            }
            let rough_diameter = side_bore_rough_diameter(diameter);
            // A through side bore that ends inside the part goes to its own far end, as a drilled hole does (#1350).
            let far = if truthy(&through) && plan_features.get(&feature_id).map_or(false, |f| truthy(get(f, "axial_range_mm"))) {
                hole_far(bore, &selector)?
            } else {
                None
            };
            if let Some(far) = far {
                if far < extent_of(&selector) - 0.5 {
                    let cut = or_num(hole_cut(bore, &selector, 0.0, false)?.0, Some(far)).unwrap();
                    bore_tool.insert("depth_from_face".into(), json!(true));
                    bore_tool.insert("cut_mm".into(), rnd(cut, 4));
                    depth = py_round(far, 4);
                }
            }
            let mut sides: Vec<(String, JsonMap<String, Value>, f64, f64, f64, &str)> =
                vec![(selector.clone(), bore_tool.clone(), depth, cx, cy, "")];
            let two_sided = get(&method_of, "two_sided");
            if truthy(two_sided) && truthy(&through) {
                // Each end cuts half the hole and the overlap, to the middle of the hole (d2o#1417).
                sides = vec![];
                let ends = [
                    (selector.clone(), bore_tool.get("tool").cloned().unwrap_or(Value::Null), fitem(&method_of, "half_mm")?,
                     bore_tool.get("cut").cloned().unwrap_or(Value::Null)),
                    (py_str(item(two_sided, "face")?), get(two_sided, "tool").clone(), fitem(two_sided, "half_mm")?,
                     get(two_sided, "cut").clone()),
                ];
                for (face_index, (face, tool, half, cut)) in ends.into_iter().enumerate() {
                    let length = or_num(hole_cut(bore, &face, 0.0, false)?.0, Some(0.0)).unwrap();
                    let end = or_num(hole_far(bore, &face)?, Some(depth)).unwrap();
                    let mut method = JsonMap::new();
                    method.insert("method".into(), json!(INTERPOLATION));
                    method.insert("tool".into(), tool);
                    method.insert("two_sided".into(), json!(true));
                    method.insert("depth_from_face".into(), json!(true));
                    method.insert("cut_mm".into(), rnd(half, 4));
                    if truthy(&cut) {
                        method.insert("cut".into(), cut);
                    }
                    let (fx, fy) = placed(bore, &face)?;
                    sides.push((face, method, py_round(end - length + half, 4), fx, fy, if face_index == 0 { "" } else { "b" }));
                }
            }
            for (selector, bore_tool, depth, cx, cy, suffix) in sides {
                let half_text = if bore_tool.get("two_sided").map_or(false, truthy) { " (half, from this end)" } else { "" };
                let tool_dia = bore_tool
                    .get("tool")
                    .and_then(|t| _number(get(t, "diameter_mm")))
                    .filter(|&d| d > 0.0);
                // Only emit a separate roughing bore when the selected end mill fits inside `rough_diameter`
                // with at least the minimum helical interpolation diametral clearance (d2o#2326).
                // Otherwise skip `op35_side_bore_rough_*` and circular-mill the final bore directly in a
                // single pass via `op36_side_bore_finish_*` without `rough_diameter`.
                let emit_rough = match tool_dia {
                    Some(td) => {
                        td <= rough_diameter
                            - crate::milling_hole_methods::INTERPOLATION_MIN_DIAMETRAL_CLEARANCE_MM
                            + 1e-9
                    }
                    None => true,
                };
                if emit_rough {
                    let mut rough_params = JsonMap::new();
                    rough_params.insert("diameter".into(), num_f(rough_diameter));
                    rough_params.insert("released_diameter".into(), num_f(diameter));
                    rough_params.insert("depth".into(), num_f(depth));
                    rough_params.insert("cx".into(), num_f(cx));
                    rough_params.insert("cy".into(), num_f(cy));
                    rough_params.insert("through".into(), through.clone());
                    rough_params.insert("face_selector".into(), json!(selector));
                    for (k, v) in &bore_tool {
                        rough_params.insert(k.clone(), v.clone());
                    }
                    let mut op = MachiningPlanOperation::new(
                        format!("op35_side_bore_rough_{bore_index:02}{suffix}"),
                        36,
                        "side_bore_rough",
                        format!("Circular-mill D{} mm side bore{half_text}", fmt_g(rough_diameter)),
                        format!("Circular-mill the side bore on {selector} setup while leaving stock for the final diameter."),
                        Value::Object(rough_params),
                    );
                    op.confidence = "exact".into();
                    op.feature_ids = vec![feature_id.clone()];
                    op.preview_mode = "approximate".into();
                    op.geometry_source = "side_bore_axis_center_diameter".into();
                    operations.push(op);
                }
                let mut finish_params = JsonMap::new();
                finish_params.insert("diameter".into(), num_f(diameter));
                if emit_rough {
                    // The rough bore before it (d2o#2145): the finish cuts only the wall between them.
                    finish_params.insert("rough_diameter".into(), num_f(rough_diameter));
                }
                finish_params.insert("depth".into(), num_f(depth));
                finish_params.insert("cx".into(), num_f(cx));
                finish_params.insert("cy".into(), num_f(cy));
                finish_params.insert("through".into(), through.clone());
                finish_params.insert("face_selector".into(), json!(selector));
                for (k, v) in &bore_tool {
                    finish_params.insert(k.clone(), v.clone());
                }
                let mut op = MachiningPlanOperation::new(
                    format!("op36_side_bore_finish_{bore_index:02}{suffix}"),
                    36,
                    "side_bore_finish",
                    format!("Circular-mill D{} mm final side bore{half_text}", fmt_g(diameter)),
                    "Circular-mill the final bore diameter. The required size, roundness, and inspection basis need verification.",
                    Value::Object(finish_params),
                );
                op.confidence = "exact".into();
                op.feature_ids = vec![feature_id.clone()];
                op.preview_mode = "approximate".into();
                op.geometry_source = "side_bore_axis_center_diameter".into();
                operations.push(op);
            }
        }

        let side_holes: Vec<&Value> = hole_refs
            .iter()
            .copied()
            .filter(|hole| {
                hole_face(hole).map_or(false, |f| is_side_face(&f)) && !side_bore_ids.contains(&hole_id(hole))
            })
            .collect();
        let side_drill_halves: Vec<&Value> = side_holes
            .iter()
            .copied()
            .filter(|hole| is_two_sided_through(hole))
            .collect();
        let single_side_holes: Vec<&Value> = side_holes
            .iter()
            .copied()
            .filter(|hole| !side_drill_halves.iter().any(|other| std::ptr::eq(*hole, *other)))
            .collect();
        let mut side_groups = drill_groups(&single_side_holes)?;
        side_groups.extend(two_sided_groups(&side_drill_halves)?);
        for (group_index, (face, diameter, drill_features)) in side_groups.into_iter().enumerate() {
            let count = drill_features.len();
            let half_text = if drill_features.iter().all(|feature| truthy(get(feature, "two_sided"))) {
                " (half, from this end)"
            } else {
                ""
            };
            let mut op = MachiningPlanOperation::new(
                format!("op40_side_group_{:02}", group_index + 1),
                41,
                "side_drill",
                format!("Machine {count} x D{} mm side-access feature{}{half_text}", fmt_g(diameter), plural(count)),
                format!("Preview of side-access material removal on {face} setup."),
                json!({"holes": drill_features, "spot_drill": false, "face_selector": face}),
            );
            op.confidence = "exact".into();
            op.feature_ids = drill_feature_ids(&drill_features);
            op.preview_mode = "exact".into();
            op.geometry_source = "side_hole_axis_center_diameter".into();
            operations.push(op);
        }

        if let Some(cutters) = milling_cutters {
            // A spot drill before each drilled hole that starts on the setup face (B6, route C).
            let spots = _spot_drill_operations(&operations, cutters, &chamfer_reaches, &entry_gap)?;
            operations.extend(spots);
        }

        for unreachable in as_list(item(&setup_plan, "unreachable")?) {
            // The face check decides what D2O makes (#1361); a face that no setup reaches is never a review.
            limitations.push(json!(format!("{}: {}", py_str(item(unreachable, "label")?), py_str(item(unreachable, "reason")?))));
        }
        let method_rows: Vec<Value> = hole_methods.values().cloned().collect();
        let missing_tools = crate::milling_hole_methods::missing_tool_summary(&method_rows)?;
        for row in &missing_tools {
            let count = as_list(item(row, "hole_ids")?).len();
            let mut reach = if truthy(get(row, "reach_mm")) { format!(" with {} mm reach", fmt_g(fitem(row, "reach_mm")?)) } else { String::new() };
            if truthy(get(row, "flute_mm")) {
                reach += &format!(" and {} mm of flute", fmt_g(fitem(row, "flute_mm")?));
            }
            limitations.push(json!(format!(
                "Missing tool: a Ø{} mm drill{reach} for {count} hole{}. {}",
                fmt_g(fitem(row, "diameter_mm")?),
                plural(count),
                py_str(item(row, "reason")?)
            )));
        }
        let mut finish_confidence = "inferred".to_string();
        let mut finish_note: Value = Value::Null;
        let has_structured_profiles = ["profiles", "pockets", "slots", "milling_slots", "raised_profiles", "cylindrical_grooves"]
            .iter()
            .any(|key| truthy(get(&geometry, key)));
        let has_exact_outer_profile = outer_profile.as_ref().map_or(false, |p| get_str(p, "confidence") == Some("exact"));
        if let Some(outer) = outer_profile.as_ref() {
            finish_confidence = py_str(item(outer, "confidence")?);
            finish_note = get(outer, "coverage_note").clone();
        } else if has_structured_profiles {
            finish_confidence = "inferred".into();
            finish_note = json!("Final cleanup is bounded by the finished bbox because no exact outer profile is available; final preview remains partial.");
            limitations.push(finish_note.clone());
        } else {
            finish_note = json!("Exact pocket, slot, and non-rectangular outer-profile replay is still approximate until we persist those features as structured machining geometry.");
            limitations.push(finish_note.clone());
        }

        let profile = match outer_profile.as_ref() {
            Some(outer) => item(outer, "profile")?.clone(),
            None => json!({"type": "rect", "length": get(&dims, "length"), "width": get(&dims, "width")}),
        };
        let finish_text = format!(
            "{}Fixture access and holding during the outside profile need verification.",
            if truthy(&finish_note) { format!("{} ", py_str(&finish_note)) } else { String::new() }
        );
        let profile_approach = if profile_face == "<Z" { [0.0, 0.0, -1.0] } else { [0.0, 0.0, 1.0] };
        let mut profile_wall_face_ids =
            crate::feature_manufacturability::outer_perimeter_wall_face_ids(&part_faces, profile_approach);
        for face_id in extruded_profile_faces.keys() {
            if let Some(num) = face_id.strip_prefix('F').and_then(|s| s.parse::<i64>().ok()).filter(|&n| n > 0) {
                let zero_based = num - 1;
                if !profile_wall_face_ids.contains(&zero_based) {
                    profile_wall_face_ids.push(zero_based);
                }
            }
        }
        profile_wall_face_ids.sort_unstable();
        let mut envelope_params = json!({
            "profile": profile,
            // Bottom facing is op12_bottom_face in the bottom setup (docs/MILLING_SETUP_PLAN.md).
            "bottom_cleanup_depth": 0.0,
            "face_selector": profile_face,
            "has_exact_outer_profile": has_exact_outer_profile,
            "can_complete_final_shape": has_exact_outer_profile,
        });
        if !profile_wall_face_ids.is_empty() {
            set(&mut envelope_params, "profile_wall_face_ids", json!(profile_wall_face_ids));
        }
        let mut envelope_op = MachiningPlanOperation::new(
            "op50_final_envelope",
            50,
            "finish_envelope",
            "Cut the outside profile",
            "Bring the stock to the finished outside profile. The bottom face has its own facing operation when the plan faces it.",
            envelope_params,
        );
        envelope_op.confidence = finish_confidence;
        envelope_op.feature_ids = match outer_profile.as_ref() {
            Some(outer) if truthy(get(outer, "feature_id")) => vec![py_str(get(outer, "feature_id"))],
            _ => vec![],
        };
        envelope_op.coverage_note = json!(finish_text);
        envelope_op.preview_mode = if has_exact_outer_profile { "exact".into() } else { "approximate".into() };
        envelope_op.geometry_source = if has_exact_outer_profile {
            "exact_outer_profile".into()
        } else if outer_profile.is_some() {
            "sampled_outer_profile".into()
        } else {
            "finished_bbox_fallback".into()
        };
        envelope_op.can_affect_final_shape = outer_profile.is_some();
        operations.push(envelope_op);
        if blank_sized || as_supplied_env.outer_walls {
            operations.pop(); // The purchased blank or as-supplied outer walls already have the finished outside size: no outside profile.
        }
        // Rest machining of the outside profile (#880): the largest cutter cuts it, smaller cutters cut what it left.
        let mut largest_mill = f64::NAN;
        for cutter in cutter_items.iter().filter(|cutter| get_str(cutter, "category") == Some("end_mill")) {
            let diameter = fitem(cutter, "diameter_mm")?;
            largest_mill = if largest_mill.is_nan() { diameter } else { py_max2(largest_mill, diameter) };
        }
        if largest_mill.is_nan() {
            largest_mill = 0.0;
        }
        // The rest cutters reach the depth that each side cuts (a two-sided profile: half the height, #1493).
        let outline_matches = match (milling_cutters, outline_rest.as_ref().filter(|r| truthy(r)), outer_profile.as_ref()) {
            (Some(_), Some(rest), Some(outer)) if !blank_sized && !as_supplied_env.outer_walls => py_str(get(outer, "feature_id")) == py_str(item(rest, "id")?),
            _ => false,
        };
        let rest_feature = |rest: &Value| -> ScResult<Value> {
            let depth = py_float(or(get(rest, "depth"), get(&dims, "height")))?;
            Ok(merged(rest, vec![(
                "depth",
                num_f(crate::milling_corners::outline_cut_depth(depth, milling_cutters.map(|cutters| cutters.items.as_slice()))),
            )]))
        };
        let profile_type = sc_py::py_lower(&match as_dict(&profile).and_then(|m| m.get("type")) {
            Some(v) => py_str(v),
            None => String::new(),
        });
        let mut ladder: Vec<f64> = vec![];
        if outline_matches && !["rect", "rectangle"].contains(&profile_type.as_str()) {
            let rest = outline_rest.as_ref().unwrap();
            let cutters = milling_cutters.unwrap();
            let rest_id = py_str(item(rest, "id")?);
            let corner = corner_radii.get(&rest_id).copied().unwrap_or(f64::INFINITY);
            let region = if largest_mill != 0.0 {
                crate::milling_corners::profile_region(&profile, Some(largest_mill), None)?
            } else {
                None
            };
            ladder = crate::milling_corners::rest_ladder(
                &rest_feature(rest)?,
                &cutters.items,
                corner,
                region.as_ref(),
                rest_pocket_ids.iso.as_deref(),
                None,
                crate::milling_corners::Reach::No,
            )?;
        }
        if !ladder.is_empty() {
            // As a pocket (`_rest_operations`): the first cutter of the ladder cuts the profile (PT-002311, #1493).
            let last = operations.len() - 1;
            set(&mut operations[last].params, "max_tool_diameter", num_f(ladder[0]));
        } else if outline_matches {
            // No flat end mill fits for the inside corners: the cutter of the corner change cuts the profile.
            let rest = outline_rest.as_ref().unwrap();
            if let Some(cutter) =
                crate::milling_corners::step_cutter(&rest_feature(rest)?, &milling_cutters.unwrap().items, true, crate::milling_corners::Reach::No)?
                    .filter(|c| truthy(c))
            {
                let last = operations.len() - 1;
                let diameter = fitem(&cutter, "diameter_mm")?;
                set(&mut operations[last].params, "max_tool_diameter", num_f(diameter));
            }
        }
        if ladder.len() > 1 {
            let envelope = operations[operations.len() - 1].clone();
            for (index, pair) in ladder.windows(2).enumerate() {
                let (previous, diameter) = (pair[0], pair[1]);
                let mut op = MachiningPlanOperation::new(
                    format!("op50_final_envelope_rest_{:02}", index + 1),
                    50,
                    "finish_envelope",
                    format!("Clean the outside corners with the {} mm end mill", fmt_g(diameter)),
                    format!(
                        "Rest machining: cut the material that the {} mm end mill left in the inside corners of the outside profile.",
                        fmt_g(previous)
                    ),
                    merged(&envelope.params, vec![("max_tool_diameter", num_f(diameter)), ("rest_from_diameter", num_f(previous))]),
                );
                op.confidence = envelope.confidence.clone();
                op.feature_ids = envelope.feature_ids.clone();
                op.coverage_note = envelope.coverage_note.clone();
                op.preview_mode = envelope.preview_mode.clone();
                op.geometry_source = envelope.geometry_source.clone();
                op.can_affect_final_shape = envelope.can_affect_final_shape;
                operations.push(op);
            }
        }

        // Cap `max_tool_diameter` on `finish_envelope` operations to `2 * R_min` for any concave
        // vertical extruded spline wall so flat end mills never gouge or leave uncut valleys.
        let extruded_max_tool_diameter: Option<f64> = extruded_profile_faces
            .values()
            .filter_map(|info| _number(get(info, "concave_radius_mm")))
            .filter(|&r| r > 0.0)
            .map(|r| py_round(2.0 * r, 4))
            .reduce(py_min2);
        if let Some(cap) = extruded_max_tool_diameter {
            for operation in operations.iter_mut() {
                if operation.operation_type != "finish_envelope" {
                    continue;
                }
                let capped = match _number(get(&operation.params, "max_tool_diameter")) {
                    Some(existing) => py_min2(existing, cap),
                    None => cap,
                };
                set(&mut operation.params, "max_tool_diameter", num_f(capped));
            }
        }

        // Two-sided outside profile (docs/MILLING_SETUP_PLAN.md "Two-sided outside profile").
        let mills: Vec<&Value> = cutter_items
            .iter()
            .filter(|cutter| {
                get_str(cutter, "category") == Some("end_mill") && num_truthy(crate::milling_hole_methods::cutter_flute(cutter))
            })
            .collect();
        let half = dk(&dims, "height") / 2.0 + PROFILE_OVERLAP_MM;
        let envelopes: Vec<usize> = (0..operations.len())
            .filter(|index| {
                operations[*index].operation_type == "finish_envelope"
                    && str_in(get(&operations[*index].params, "face_selector"), &[">Z", "<Z"])
            })
            .collect();
        if !envelopes.is_empty() && !mills.is_empty() {
            for index in envelopes {
                let cap = _number(get(&operations[index].params, "max_tool_diameter"));
                let Some(deepest) = envelope_deepest_reach(&mills, cap) else {
                    continue;
                };
                if !(deepest < dk(&dims, "height") - 1e-6 && deepest >= half - 1e-6) {
                    continue;
                }
                // A deep cut in at most 8 passes of 5 mm or more, not of the 1 mm default (the review replays each pass).
                {
                    let envelope = &mut operations[index];
                    set(&mut envelope.params, "depth", rnd(half, 4));
                    set(&mut envelope.params, "two_sided", json!(true));
                    set(&mut envelope.params, "stepdown", rnd(py_max2(TWO_SIDED_STEPDOWN_MM, half / 8.0), 3));
                    envelope.label = format!("{} (first half)", envelope.label);
                }
                let envelope = operations[index].clone();
                let opposite_face = _opposite_face(&py_str(item(&envelope.params, "face_selector")?))?;
                let mut op = MachiningPlanOperation::new(
                    format!("{}_second_side", envelope.id),
                    envelope.sequence,
                    "finish_envelope",
                    envelope.label.replace("(first half)", "(second half)"),
                    "Cut the other half of the outside profile from the opposite face: no end mill reaches the full part height.",
                    merged(&envelope.params, vec![("face_selector", json!(opposite_face))]),
                );
                op.confidence = envelope.confidence.clone();
                op.feature_ids = envelope.feature_ids.clone();
                op.coverage_note = envelope.coverage_note.clone();
                op.preview_mode = envelope.preview_mode.clone();
                op.geometry_source = envelope.geometry_source.clone();
                op.can_affect_final_shape = envelope.can_affect_final_shape;
                operations.push(op);
            }
        }

        // Grip stock: the first cut of the outline leaves the grip to the vise jaws; the flip setup faces the grip stock
        // off (op12_bottom_face) and cuts the rest of the outline with the overlap (d2o#2057).
        let mut split: Option<(f64, f64)> = None;
        if grip.is_some() {
            let band = _grip_band(&stock, milling_cutters)?;
            let grip_cap = operations
                .iter()
                .find(|op| {
                    op.operation_type == "finish_envelope"
                        && get_str(&op.params, "face_selector") == Some(">Z")
                        && !truthy(get(&op.params, "two_sided"))
                })
                .and_then(|op| _number(get(&op.params, "max_tool_diameter")));
            let mut reaches: Vec<Option<f64>> = envelope_deepest_reach(&mills, grip_cap)
                .map(|d| vec![Some(d)])
                .unwrap_or_default();
            reaches.push(None);
            for reach in reaches {
                split = crate::milling_datums::grip_outline_depths(
                    dk(&dims, "height"),
                    fitem(&datums, "bottom_cleanup_depth_mm")?,
                    Some(fitem(&datums, "top_cleanup_depth_mm")?),
                    Some(band),
                    reach,
                );
                if split.is_some() {
                    break;
                }
            }
        }
        if let Some((first, second)) = split {
            let grip_envelopes: Vec<usize> = (0..operations.len())
                .filter(|index| {
                    let operation = &operations[*index];
                    operation.operation_type == "finish_envelope"
                        && get_str(&operation.params, "face_selector") == Some(">Z")
                        && !truthy(get(&operation.params, "two_sided"))
                })
                .collect();
            for index in grip_envelopes {
                {
                    let envelope = &mut operations[index];
                    set(&mut envelope.params, "depth", num_f(first));
                    set(&mut envelope.params, "two_sided", json!(true));
                    set(&mut envelope.params, "grip_stock", json!(true));
                    envelope.label = format!("{} (above the grip stock)", envelope.label);
                }
                if second > 1e-6 {
                    let envelope = operations[index].clone();
                    let mut op = MachiningPlanOperation::new(
                        format!("{}_grip_side", envelope.id),
                        envelope.sequence,
                        "finish_envelope",
                        envelope.label.replace("(above the grip stock)", "(the rest, from the flip side)"),
                        "Cut the rest of the outside profile from the opposite face, after the grip stock is faced off: the vise held the grip stock while the first cut was made.",
                        merged(&envelope.params, vec![("depth", num_f(second)), ("face_selector", json!("<Z"))]),
                    );
                    op.confidence = envelope.confidence.clone();
                    op.feature_ids = envelope.feature_ids.clone();
                    op.coverage_note = envelope.coverage_note.clone();
                    op.preview_mode = envelope.preview_mode.clone();
                    op.geometry_source = envelope.geometry_source.clone();
                    op.can_affect_final_shape = envelope.can_affect_final_shape;
                    operations.push(op);
                }
            }
        }

        // Tall rectangular prismatic block fallback: when the outer silhouette is a plain
        // axis-aligned rectangle and NO owned end mill has enough flute length to contour the
        // required `finish_envelope` depth from Z (e.g. a 90 mm tall L-bracket with 45 mm flute
        // end mills), square the 4 planar outer walls with side `face_mill` setups (>X/<X/>Y/<Y)
        // just like real 4-setup/6-setup VMC shop practice.
        let is_plain_rect_envelope = |prof: &Value| -> bool {
            let ptype = get_str(prof, "type").unwrap_or("").to_ascii_lowercase();
            if ptype == "rect" || ptype == "rectangle" {
                let cr = _number(get(prof, "corner_radius")).or_else(|| _number(get(prof, "corner_rad"))).unwrap_or(0.0);
                return cr <= 1e-3;
            }
            if ptype == "polygon" {
                let pts = as_list(get(prof, "points"));
                let mut uniq: Vec<(f64, f64)> = Vec::new();
                for pt in pts {
                    let arr = as_list(pt);
                    if arr.len() < 2 {
                        return false;
                    }
                    let (Some(x), Some(y)) = (_number(&arr[0]).or_else(|| arr[0].as_f64()), _number(&arr[1]).or_else(|| arr[1].as_f64())) else {
                        return false;
                    };
                    if !uniq.iter().any(|&(ux, uy)| (ux - x).hypot(uy - y) <= 0.05) {
                        uniq.push((x, y));
                    }
                }
                if uniq.len() == 4 {
                    let mut xs: Vec<f64> = uniq.iter().map(|p| p.0).collect();
                    let mut ys: Vec<f64> = uniq.iter().map(|p| p.1).collect();
                    xs.sort_by(|a, b| a.total_cmp(b));
                    ys.sort_by(|a, b| a.total_cmp(b));
                    let x_ok = (xs[0] - xs[1]).abs() <= 0.1 && (xs[2] - xs[3]).abs() <= 0.1;
                    let y_ok = (ys[0] - ys[1]).abs() <= 0.1 && (ys[2] - ys[3]).abs() <= 0.1;
                    let w_ok = ((xs[3] - xs[0]) - dk(&dims, "length")).abs() <= 0.25
                        && ((ys[3] - ys[0]) - dk(&dims, "width")).abs() <= 0.25;
                    let swapped_ok = ((xs[3] - xs[0]) - dk(&dims, "width")).abs() <= 0.25
                        && ((ys[3] - ys[0]) - dk(&dims, "length")).abs() <= 0.25;
                    return x_ok && y_ok && (w_ok || swapped_ok);
                }
            }
            false
        };
        if !mills.is_empty() {
            let mut unreachable_indices: Vec<(usize, f64)> = Vec::new();
            for (idx, op) in operations.iter().enumerate() {
                if op.operation_type != "finish_envelope" {
                    continue;
                }
                let cap = _number(get(&op.params, "max_tool_diameter"));
                let Some(deepest) = envelope_deepest_reach(&mills, cap) else {
                    continue;
                };
                let req_depth = _number(get(&op.params, "depth")).unwrap_or_else(|| dk(&dims, "height"));
                if req_depth > deepest + crate::milling_end_mill_rule::TOLERANCE_MM {
                    unreachable_indices.push((idx, deepest));
                }
            }
            if !unreachable_indices.is_empty() {
                let primary_envelope_unreachable = unreachable_indices.iter().any(|&(idx, _)| {
                    let op = &operations[idx];
                    !op.id.contains("_rest")
                });
                let plain_rect = is_plain_rect_envelope(&profile);
                let mut max_clamped_primary_depth = 0.0_f64;
                if plain_rect && primary_envelope_unreachable {
                    operations.retain(|op| op.operation_type != "finish_envelope");
                } else {
                    // Tall non-rectangular part (e.g. L-bracket with R10 base corners): clamp each
                    // Z-axis `finish_envelope` pass to the deepest owned end mill's safe flute reach
                    // and ensure both >Z and <Z ends are profiled, then square the planar outer walls
                    // from the side setups (>X/<X/>Y/<Y) only if two-sided coverage still leaves a
                    // middle band uncut.
                    let had_pos_z = operations.iter().any(|op| {
                        op.operation_type == "finish_envelope"
                            && get_str(&op.params, "face_selector").unwrap_or(">Z") == ">Z"
                    });
                    let had_neg_z = operations.iter().any(|op| {
                        op.operation_type == "finish_envelope"
                            && get_str(&op.params, "face_selector") == Some("<Z")
                    });
                    let top_alw = fitem(&datums, "top_cleanup_depth_mm").unwrap_or(0.0).max(0.0);
                    let part_height = dk(&dims, "height");
                    let mut template_for_opposite: Option<(MachiningPlanOperation, f64)> = None;
                    for &(idx, deepest) in &unreachable_indices {
                        // Leave top facing allowance + 2.0 mm holder clearance above the stock top
                        // so total immersion stays strictly within the owned tool's reach (CNC-M05).
                        // When side setups will square the full height (`deepest * 2 < height`),
                        // also keep the clamped perimeter pass shallow enough that the flipped `<Z`
                        // setup retains solid vise-jaw grip (`CNC-SIM06`).
                        let mut safe_depth = py_max2(1.0, py_round(deepest - top_alw - 2.0, 3));
                        if safe_depth * 2.0 < part_height - 0.5 {
                            let jaw_safe_cap = py_max2(16.0, py_min2(18.0, py_round(part_height * 0.12, 3)));
                            safe_depth = py_min2(safe_depth, jaw_safe_cap);
                        }
                        let env = &mut operations[idx];
                        set(&mut env.params, "depth", num_f(safe_depth));
                        set(&mut env.params, "two_sided", json!(true));
                        if !env.id.contains("_rest") {
                            max_clamped_primary_depth = py_max2(max_clamped_primary_depth, safe_depth);
                        }
                        if template_for_opposite.is_none() && !env.id.contains("_rest") {
                            template_for_opposite = Some((env.clone(), safe_depth));
                        }
                    }
                    // When `>Z` was clamped on a tall part and `<Z` already existed with a shallow
                    // grip-stock remainder, extend `<Z` up to the same jaw-safe depth so base-flange
                    // outer corner radii (e.g. 15 mm L-bracket base with R10 corners) finish cleanly.
                    if let Some((_, safe_depth)) = &template_for_opposite {
                        if had_pos_z && had_neg_z && *safe_depth * 2.0 < part_height - 0.5 {
                            for op in operations.iter_mut() {
                                if op.operation_type == "finish_envelope"
                                    && !op.id.contains("_rest")
                                    && get_str(&op.params, "face_selector") == Some("<Z")
                                {
                                    let cur = _number(get(&op.params, "depth")).unwrap_or(0.0);
                                    if cur < *safe_depth - 0.5 {
                                        set(&mut op.params, "depth", num_f(*safe_depth));
                                    }
                                }
                            }
                        }
                    }
                    if let Some((tmpl, safe_depth)) = template_for_opposite {
                        if had_pos_z && !had_neg_z {
                            let mut opp = MachiningPlanOperation::new(
                                format!("{}_opposite_end", tmpl.id),
                                tmpl.sequence,
                                "finish_envelope",
                                format!("{} (opposite end)", tmpl.label),
                                "Profile the opposite end of the tall outer contour within owned end-mill flute reach.",
                                merged(&tmpl.params, vec![("depth", num_f(safe_depth)), ("face_selector", json!("<Z"))]),
                            );
                            opp.confidence = tmpl.confidence.clone();
                            opp.feature_ids = tmpl.feature_ids.clone();
                            opp.coverage_note = tmpl.coverage_note.clone();
                            opp.preview_mode = tmpl.preview_mode.clone();
                            opp.geometry_source = tmpl.geometry_source.clone();
                            opp.can_affect_final_shape = tmpl.can_affect_final_shape;
                            operations.push(opp);
                        } else if had_neg_z && !had_pos_z {
                            let mut opp = MachiningPlanOperation::new(
                                format!("{}_opposite_end", tmpl.id),
                                tmpl.sequence,
                                "finish_envelope",
                                format!("{} (opposite end)", tmpl.label),
                                "Profile the opposite end of the tall outer contour within owned end-mill flute reach.",
                                merged(&tmpl.params, vec![("depth", num_f(safe_depth)), ("face_selector", json!(">Z"))]),
                            );
                            opp.confidence = tmpl.confidence.clone();
                            opp.feature_ids = tmpl.feature_ids.clone();
                            opp.coverage_note = tmpl.coverage_note.clone();
                            opp.preview_mode = tmpl.preview_mode.clone();
                            opp.geometry_source = tmpl.geometry_source.clone();
                            opp.can_affect_final_shape = tmpl.can_affect_final_shape;
                            operations.push(opp);
                        }
                    }
                }
                let needs_side_face_square = primary_envelope_unreachable
                    && (plain_rect || max_clamped_primary_depth * 2.0 < dk(&dims, "height") - 0.5);
                if needs_side_face_square {
                    for (seq, id, face, axis_key, label) in [
                        (11, "op51_face_pos_x", ">X", "x", "Face +X outer side wall"),
                        (11, "op52_face_neg_x", "<X", "x", "Face -X outer side wall"),
                        (11, "op53_face_pos_y", ">Y", "y", "Face +Y outer side wall"),
                        (11, "op54_face_neg_y", "<Y", "y", "Face -Y outer side wall"),
                    ] {
                        let already_faced = operations.iter().any(|op| {
                            op.operation_type == "face_mill"
                                && get_str(&op.params, "face_selector") == Some(face)
                        });
                        let alw = extent_allowance(axis_key);
                        if !already_faced && alw > 1e-6 {
                            let mut op = MachiningPlanOperation::new(
                                id,
                                seq,
                                "face_mill",
                                label,
                                "Square the tall outer wall by face milling from its side setup instead of exceeding end-mill flute reach from Z.",
                                json!({
                                    "depth": num_f(alw),
                                    "face_selector": face,
                                    "side_square": true
                                }),
                            );
                            op.confidence = stock_confidence.clone();
                            op.preview_mode = "approximate".into();
                            op.geometry_source = stock_source.clone();
                            op.can_affect_final_shape = true;
                            operations.push(op);
                        }
                    }
                }
            }
        }

        let mut operations = operations_of(crate::milling_hole_finishing_plan::apply_hole_finishing(
            &operation_dicts(&operations),
            &geometry,
            &cfg,
            &dims,
            node_id,
        )?)?;
        for operation in operations.iter_mut() {
            if !["ream_hole", "fine_bore"].contains(&operation.operation_type.as_str()) || operation.status != "ready" {
                continue;
            }
            let source = operation.feature_ids.iter().find_map(|key| hole_by_key.get(key).copied());
            let face = get(&operation.params, "face_selector").clone();
            let (source, mut face) = match (source, face.as_str()) {
                (Some(s), Some(f)) if is_face(f) => (s, f.to_string()),
                _ => continue,
            };
            if truthy(get(&operation.params, "through")) {
                if let Some(drilled) = hole_face(source) {
                    // A through hole is finished from the setup that drills it.
                    face = drilled;
                }
            }
            set(&mut operation.params, "face_selector", json!(face));
            let (cx, cy) = placed(source, &face)?;
            set(&mut operation.params, "cx", num_f(cx));
            set(&mut operation.params, "cy", num_f(cy));
        }

        for group in [&slot_operations, &contour_operations, &edge_operations] {
            operations.extend(group.iter().cloned());
            limitations.extend(group.iter().filter(|op| truthy(&op.coverage_note)).map(|op| op.coverage_note.clone()));
        }
        if !side_corner_plans.is_empty() {
            let mut side_corner_raw: Vec<Value> = Vec::with_capacity(side_corner_plans.len());
            for (index, plan) in side_corner_plans.iter().enumerate() {
                let assigned = get(&assignments, &plan.req_id)
                    .as_str()
                    .filter(|f| is_face(f))
                    .unwrap_or_else(|| plan.default_selector());
                side_corner_raw.push(crate::milling_edge_breaks::build_side_corner_contour_op(
                    plan,
                    index + 1,
                    assigned,
                    &dims,
                    &stock,
                )?);
            }
            operations.extend(operations_of(side_corner_raw)?);
        }
        if !finish_steps.is_empty() {
            // Where each ball end mill step cuts on its setup face (d2o#2123).
            let mut faces_by_id: IndexMap<String, Value> = IndexMap::new();
            let region_faces: &[Value] =
                if truthy(get(&geometry, "faces")) { items_if_list(get(&geometry, "faces")) } else { &part_faces };
            for face in region_faces {
                if is_dict(face) && truthy(get(face, "id")) {
                    faces_by_id.insert(py_str(get(face, "id")), face.clone());
                }
            }
            let region_dims = float_dims(&dims);
            for operation in finish_steps.iter_mut() {
                if operation.status == "ready" && operation.operation_type == "surface_finish" {
                    let regions = crate::milling_face_gaps::surface_regions(&operation.params, &faces_by_id, &stock, &region_dims)?;
                    set(&mut operation.params, "regions", Value::Array(regions));
                }
            }
        }
        operations.extend(finish_steps.iter().cloned());
        let mut notes: Vec<Value> = vec![];
        for operation in &finish_steps {
            if truthy(&operation.coverage_note) && !notes.iter().any(|note| note == &operation.coverage_note) {
                notes.push(operation.coverage_note.clone());
            }
        }
        limitations.extend(notes);
        if !surface_operations.is_empty() {
            let mut surface_start = operations.len();
            let surface_count = surface_operations.len();
            operations.extend(surface_operations.iter().cloned());
            let mut apexes: Vec<f64> = vec![];
            for operation in &surface_operations {
                if operation.status == "ready"
                    && ["dome_mill", "loft_mill"].contains(&operation.operation_type.as_str())
                    && get_str(&operation.params, "face_selector") == Some(">Z")
                {
                    apexes.push(fitem(&operation.params, "apex_z_mm")?);
                }
            }
            if !apexes.is_empty() {
                let datum_index = operations.iter().position(|operation| operation.id == "op10_datum_face");
                let highest = apexes.iter().skip(1).fold(apexes[0], |a, b| py_max2(a, *b));
                let depth = fitem(&stock, "height")? / 2.0 - highest;
                if depth > 0.0 {
                    let index = match datum_index {
                        Some(index) => index,
                        None => {
                            operations.push(MachiningPlanOperation::new(
                                "op10_datum_face",
                                10,
                                "face_mill",
                                "Face the surface datum",
                                "Prepare the material top for the surface machining plan.",
                                json!({}),
                            ));
                            operations.len() - 1
                        }
                    };
                    let params = &mut operations[index].params;
                    set(params, "depth", num_f(depth));
                    set(params, "face_selector", json!(">Z"));
                    set(params, "target_plane_mm", num_f(highest));
                    set(params, "prepares_surface_datum", json!(true));
                } else if depth.abs() <= 1e-6 {
                    if let Some(index) = datum_index {
                        operations.remove(index);
                        if index < surface_start {
                            surface_start -= 1;
                        }
                    }
                } else {
                    for operation in &mut operations[surface_start..surface_start + surface_count] {
                        operation.status = "unavailable".into();
                        operation.coverage_note = json!("The surface top lies outside the planned raw stock. Correct the stock and datum plan.");
                    }
                }
            }
            let mut datum_steps: Vec<MachiningPlanOperation> = vec![];
            for operation in &mut operations[surface_start..surface_start + surface_count] {
                let selector = get(&operation.params, "face_selector").clone();
                if operation.status != "ready" || operation.operation_type != "loft_mill" || selector.as_str() == Some(">Z") {
                    continue;
                }
                let selector_text = selector.as_str().unwrap_or("");
                let (_, _, axis, _) = crate::milling_setup_frame::face_axes(selector_text)?;
                let extent = fitem(&stock, match axis.as_str() {
                    "x" => "length",
                    "y" => "width",
                    _ => "height",
                })?;
                let plane = item(&operation.params, "apex_plane_mm")?.clone();
                let depth = extent / 2.0 - py_float(&plane)?;
                if depth < -1e-6 {
                    operation.status = "unavailable".into();
                    operation.coverage_note = json!("The loft face lies outside the planned stock. Correct the selected setup and datum.");
                } else if depth > 1e-6 {
                    datum_steps.push(MachiningPlanOperation::new(
                        format!("{}_datum", operation.id),
                        18,
                        "face_mill",
                        "Prepare the loft face datum",
                        "Prepare the incoming face for the selected loft setup.",
                        json!({"depth": num_f(depth), "face_selector": selector, "target_plane_mm": plane, "prepares_surface_datum": true}),
                    ));
                }
            }
            // The datum steps follow the loop in Python order (each is appended at the end of the list).
            let surface_end = surface_start + surface_count;
            operations.extend(datum_steps);
            let single = surface_count == 1
                && operations[surface_start].status == "ready"
                && ["dome_mill", "loft_mill"].contains(&operations[surface_start].operation_type.as_str());
            if single {
                if let Some(blank_op) = operations.iter_mut().find(|operation| operation.id == "op50_final_envelope") {
                    if str_in(get(item(&blank_op.params, "profile")?, "type"), &["rect", "rectangle"]) {
                        // Prepare simple stock before cutter finishing creates many curved faces.
                        blank_op.sequence = 15;
                        blank_op.label = "Prepare the outside envelope".into();
                        blank_op.description = "Prepare the blank before the surface cutter passes.".into();
                        set(&mut blank_op.params, "prepares_surface_blank", json!(true));
                    }
                }
            }
            let surface_notes: Vec<Value> = operations[surface_start..surface_end]
                .iter()
                .filter(|operation| truthy(&operation.coverage_note))
                .map(|operation| operation.coverage_note.clone())
                .collect();
            limitations.extend(surface_notes);
        }

        // Level roughing (docs/MILLING_SETUP_PLAN.md "Level roughing").
        let mut pocket_columns: Vec<(String, char, Value)> = vec![];
        for (feature, payload) in structured_pockets.iter().chain(structured_slots.iter()) {
            let selector = str_or(payload, "face_selector", "");
            let side = if is_face(&selector) {
                selector.replace('>', "+").replace('<', "-")
            } else {
                str_or(feature, "side", "")
            };
            let column_box = or_v(get(feature, "bbox"), json!({}));
            let sign = side.chars().next();
            let rest: String = side.chars().skip(1).collect();
            if let Some(sign) = sign.filter(|s| *s == '+' || *s == '-') {
                let axis = rest.to_lowercase();
                if ["x", "y", "z"].contains(&axis.as_str()) && is_dict(&column_box) {
                    pocket_columns.push((axis, sign, column_box));
                }
            }
        }

        // py-fn: build.inside_pocket_column
        let inside_pocket_column = |plane: &Value| -> bool {
            let plane_axis = get_str(plane, "axis").unwrap_or("");
            let plane_side = str_or(plane, "outward_side", "");
            let plane_sign = plane_side.chars().next();
            let plane_box = or_v(get(plane, "bbox"), json!({}));
            let keys: Vec<String> =
                ["x", "y", "z"].iter().flat_map(|name| ["min", "max"].iter().map(move |end| format!("{name}_{end}"))).collect();
            for (axis, sign, column) in &pocket_columns {
                // Only suppress planes facing the same setup axis & direction as the pocket itself;
                // a >Z pocket must never suppress <Z or ±X/±Y steps inside its XY footprint.
                if plane_axis != axis.as_str() || plane_sign != Some(*sign) {
                    continue;
                }
                let values: HashMap<&str, Option<f64>> = keys.iter().map(|key| (key.as_str(), _number(get(&plane_box, key)))).collect();
                let limits: HashMap<&str, Option<f64>> = keys.iter().map(|key| (key.as_str(), _number(get(column, key)))).collect();
                if values.values().any(|v| v.is_none()) || limits.values().any(|v| v.is_none()) {
                    continue;
                }
                let v = |key: String| values[key.as_str()].unwrap();
                let l = |key: String| limits[key.as_str()].unwrap();
                let floor = if *sign == '+' { l(format!("{axis}_max")) } else { l(format!("{axis}_min")) };
                let across = ["x", "y", "z"].iter().filter(|name| **name != axis.as_str()).all(|name| {
                    v(format!("{name}_min")) >= l(format!("{name}_min")) - 0.05 && v(format!("{name}_max")) <= l(format!("{name}_max")) + 0.05
                });
                let above = if *sign == '+' { v(format!("{axis}_min")) >= floor - 0.05 } else { v(format!("{axis}_max")) <= floor + 0.05 };
                if across && above {
                    return true;
                }
            }
            false
        };

        let mut planes_by_face: IndexMap<String, Vec<Value>> = IndexMap::new();
        for plane in &part_faces {
            if !is_dict(plane)
                || get_str(plane, "type") != Some("plane")
                || !str_in(get(plane, "axis"), &["x", "y", "z"])
                || !crate::face_check::_square(plane)
            {
                continue;
            }
            let coordinate = _number(get(plane, "coordinate"));
            let side = str_or(plane, "outward_side", "");
            let axis = py_str(item(plane, "axis")?);
            let upper = axis.to_uppercase();
            let coordinate = match coordinate {
                Some(c) if (side == format!("+{upper}") || side == format!("-{upper}"))
                    && or_num(_number(get(plane, "area")), Some(0.0)).unwrap() >= 0.5 => c,
                _ => continue,
            };
            if floor_ids.contains(&py_str(get(plane, "id")))
                || feature_intents.as_supplied_face_names.contains(&py_str(get(plane, "id")))
                || inside_pocket_column(plane)
            {
                continue;
            }
            if py_min2((coordinate - dk(&dims, &format!("{axis}_max"))).abs(), (coordinate - dk(&dims, &format!("{axis}_min"))).abs()) <= 0.05 {
                continue;
            }
            // A level that the part covers on the side it faces is no level of that setup (PT-008546).
            if crate::milling_setup_plan::floor_reach(plane, &part_planes)? == "none" {
                continue;
            }
            let face = format!("{}{upper}", if side.starts_with('+') { ">" } else { "<" });
            planes_by_face.entry(face).or_default().push(plane.clone());
        }
        // Only the levels that an end mill that D2O has or can buy reaches (total reach for depth,
        // and flute/wall_reach for each step's incremental band wall height).
        let mut level_reach = 0.0f64;
        let mut level_wall_reach = 0.0f64;
        let mut first_mill = true;
        for cutter in cutter_items.iter().filter(|cutter| {
            matches!(
                get_str(cutter, "category"),
                Some("end_mill" | "roughing_end_mill" | "indexable_end_mill" | "corner_radius_end_mill")
            )
        }) {
            let reach = or_num(or_num(_number(get(cutter, "reach_mm")), crate::milling_hole_methods::cutter_flute(cutter)), Some(0.0)).unwrap();
            let wall = crate::milling_end_mill_rule::wall_reach(cutter);
            if first_mill {
                level_reach = reach;
                level_wall_reach = wall;
                first_mill = false;
            } else {
                level_reach = py_max2(level_reach, reach);
                level_wall_reach = py_max2(level_wall_reach, wall);
            }
        }

        // py-fn: build.level_operation
        // The level roughing of one setup face (none when the face has no level in reach). Python default: `exclude=None`.
        let level_operation = |face: &str, exclude: Option<&IndexSet<String>>| -> ScResult<Option<MachiningPlanOperation>> {
            let (axis, top) = face_plane(&dims, face);
            let mut candidates: Vec<(f64, &Value)> = vec![];
            for plane in planes_by_face.get(face).map(|v| v.as_slice()).unwrap_or(&[]) {
                if exclude.map_or(true, |ex| ex.is_empty() || !ex.contains(&py_str(get(plane, "id")))) {
                    candidates.push(((top - fitem(plane, "coordinate")?).abs(), plane));
                }
            }
            // Check stepped floors shallowest-first: total depth must fit `level_reach`, and each
            // vertical band jump between consecutive floors must fit `level_wall_reach` (so stepped
            // jaws/bosses with multiple moderate steps are cleared while a single sheer deep wall
            // exceeding flute length remains gated, PT-008367).
            candidates.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            let mut levels: Vec<&Value> = vec![];
            let mut prev_depth = 0.0f64;
            for (plane_depth, plane) in candidates {
                let reach_ok = level_reach <= 0.0 || plane_depth <= level_reach + 1e-6;
                let band_ok = level_wall_reach <= 0.0 || (plane_depth - prev_depth) <= level_wall_reach + 1e-6;
                if reach_ok && band_ok {
                    levels.push(plane);
                    prev_depth = plane_depth;
                }
            }
            if levels.is_empty() {
                return Ok(None);
            }
            let mut depth = f64::NAN;
            for plane in &levels {
                let value = (top - fitem(plane, "coordinate")?).abs();
                depth = if depth.is_nan() { value } else { py_max2(depth, value) };
            }
            let mut corners: Vec<(f64, f64)> = vec![];
            let mut records: Vec<Value> = vec![];
            for plane in &levels {
                let plane_box = or_v(get(plane, "bbox"), json!({}));
                let mut points: Vec<JsonMap<String, Value>> = vec![];
                for name in ["min", "max"] {
                    let values: Vec<Option<f64>> =
                        ["x", "y", "z"].iter().map(|key| _number(get(&plane_box, &format!("{key}_{name}")))).collect();
                    if values.iter().all(|v| v.is_some()) {
                        let mut point = JsonMap::new();
                        for (key, value) in ["x", "y", "z"].iter().zip(values) {
                            point.insert(key.to_string(), num_f(value.unwrap()));
                        }
                        points.push(point);
                    }
                }
                let mut point_corners: Vec<Value> = vec![];
                for point in &points {
                    let (u, v) = crate::milling_setup_plan::face_coordinates(&Value::Object(point.clone()), face, &origin)?;
                    corners.push((u, v));
                    point_corners.push(json!([num_f(u), num_f(v)]));
                }
                // Each level with its depth, its box in face coordinates and its CAD box centre (d2o#1334).
                let center = if points.is_empty() {
                    Value::Null
                } else {
                    let (first, last) = (&points[0], &points[points.len() - 1]);
                    let mut centre = JsonMap::new();
                    for key in ["x", "y", "z"] {
                        centre.insert(key.into(), num_f((first[key].as_f64().unwrap() + last[key].as_f64().unwrap()) / 2.0));
                    }
                    Value::Object(centre)
                };
                records.push(json!({
                    "id": if get(plane, "id").is_null() { Value::Null } else { json!(py_str(get(plane, "id"))) },
                    "axis": axis,
                    "depth": rnd((top - fitem(plane, "coordinate")?).abs(), 4),
                    "corners": point_corners,
                    "center": center,
                }));
            }
            let mut keep: Vec<Value> = vec![];
            let kept_payloads = structured_pockets
                .iter()
                .chain(structured_slots.iter())
                .map(|(_, payload)| payload)
                .chain(second_sides.values());
            for payload in kept_payloads {
                if get(payload, "face_selector").as_str() != Some(face) {
                    continue;
                }
                keep.push(if truthy(get(payload, "profile")) {
                    get(payload, "profile").clone()
                } else {
                    json!({"type": "rect", "length": item(payload, "length")?, "width": item(payload, "width")?,
                        "cx": item(payload, "cx")?, "cy": item(payload, "cy")?})
                });
            }
            let mut params = json!({"face_selector": face, "depth": rnd(depth, 4), "level_count": levels.len(), "keep": keep,
                "levels": records});
            if !corners.is_empty() {
                let us: Vec<f64> = corners.iter().map(|c| c.0).collect();
                let vs: Vec<f64> = corners.iter().map(|c| c.1).collect();
                let low = |values: &[f64]| values.iter().skip(1).fold(values[0], |a, b| py_min2(a, *b));
                let high = |values: &[f64]| values.iter().skip(1).fold(values[0], |a, b| py_max2(a, *b));
                set(&mut params, "cx", num_f((low(&us) + high(&us)) / 2.0));
                set(&mut params, "cy", num_f((low(&vs) + high(&vs)) / 2.0));
                set(&mut params, "length", num_f(py_max2(high(&us) - low(&us), 0.1)));
                set(&mut params, "width", num_f(py_max2(high(&vs) - low(&vs), 0.1)));
            }
            let face_index = FACES
                .iter()
                .position(|f| *f == face)
                .ok_or_else(|| ScError::value_error(format!("{} is not in list", py_repr(&json!(face)))))?;
            let mut op = MachiningPlanOperation::new(
                format!("op14_level_rough_{}", face_index + 1),
                14,
                "level_rough",
                "Rough the waste above the part levels",
                "Remove the stock above each planar level of the part before its features: each hole and groove then starts at its own level.",
                params,
            );
            op.confidence = "exact".into();
            op.feature_ids = levels.iter().filter(|plane| !get(plane, "id").is_null()).map(|plane| py_str(get(plane, "id"))).collect();
            op.preview_mode = "exact".into();
            op.geometry_source = "part_solid_layers".into();
            op.can_affect_final_shape = true;
            Ok(Some(op))
        };

        let plan_order: Vec<String> = as_list(item(&setup_plan, "order")?).iter().map(py_str).collect();
        for face in &plan_order {
            if let Some(level) = level_operation(face, None)? {
                operations.push(level);
            }
        }

        // The faces that no step of the plan makes (d2o#1934, milling_face_gaps). A part milled after turning keeps its
        // own rules.
        if let Some(cutters) = milling_cutters {
            if !truthy(get(&raw_geometry, TURNED_AXIS_KEY))
                && !truthy(get(&raw_geometry, AFTER_TURNING_KEY))
                && get_str(&stock, "stock_form") != Some("round_bar")
            {
                // The part record as the face check of the review reads it (machining_geometry_for_node).
                let gap_part = merged(&geometry, vec![
                    ("faces", if truthy(get(&geometry, "faces")) { get(&geometry, "faces").clone() } else { faces_value.clone() }),
                    ("bounding_box", bbox.clone()),
                ]);
                let laser_block = crate::hooks::part_through_profile(&raw_geometry, node_key, Some(&cfg));
                let laser_blank = laser_block.as_ref().and_then(|block| crate::hooks::laser_stock(block, &bbox));
                let (mut gap_ops, laser_cut, gap_stock, gap_setups): (Vec<MachiningPlanOperation>, Option<IndexSet<String>>, Value, Vec<String>) =
                    match (laser_block.as_ref(), laser_blank.as_ref()) {
                        (Some(block), Some(blank_stock)) => {
                            // Hybrid laser-then-milling parts: evaluate the face gaps against the surviving operations
                            // (d2o#2250).
                            let (kept_ops, cut) =
                                crate::hooks::filter_residual_operations(&operations, block, &gap_part, blank_stock)?;
                            let gap_stock = merged(&stock, vec![
                                ("length", item(blank_stock, "length")?.clone()),
                                ("width", item(blank_stock, "width")?.clone()),
                                ("height", item(blank_stock, "height")?.clone()),
                                ("source", json!("laser_blank")),
                                ("stock_form", json!("sheet")),
                                ("datums", json!({"stock_center_offset_mm": 0.0})),
                            ]);
                            let kept_faces: Vec<Value> = kept_ops.iter().map(|op| get(&op.params, "face_selector").clone()).collect();
                            let setups: Vec<String> = plan_order
                                .iter()
                                .filter(|face| kept_faces.iter().any(|kept| kept.as_str() == Some(face.as_str())))
                                .cloned()
                                .collect();
                            (kept_ops, Some(cut), gap_stock, setups)
                        }
                        _ => (operations.clone(), None, stock.clone(), plan_order.clone()),
                    };
                let mut covered_gap_faces: Vec<String> =
                    laser_cut.as_ref().map(|faces| faces.iter().cloned().collect()).unwrap_or_default();
                covered_gap_faces.extend(feature_intents.as_supplied_face_names.iter().cloned());
                let laser_faces: Option<Vec<String>> = if covered_gap_faces.is_empty() {
                    None
                } else {
                    Some(covered_gap_faces)
                };
                let extruded_gap_value: Option<Value> = if extruded_profile_faces.is_empty() {
                    None
                } else {
                    Some(Value::Object(
                        extruded_profile_faces.iter().map(|(k, v)| (k.clone(), v.clone())).collect(),
                    ))
                };
                let gap_faces = |gap_ops: &[MachiningPlanOperation]| -> ScResult<Vec<String>> {
                    let found = crate::milling_face_gaps::gap_faces(
                        &gap_part,
                        &operation_dicts(gap_ops),
                        &gap_stock,
                        Some(cutters),
                        laser_faces.as_deref(),
                        extruded_gap_value.as_ref(),
                    )?;
                    Ok(found
                        .iter()
                        .map(py_str)
                        .filter(|fid| !feature_intents.as_supplied_face_names.contains(fid))
                        .collect())
                };
                let mut gaps = gap_faces(&gap_ops)?;
                // Floors of a side with no setup: the level roughing of that side on a setup of its own (rule 0).
                let mut added: Vec<String> = vec![];
                for face in crate::milling_face_gaps::missing_setups(&gap_part, &gaps, &gap_setups)? {
                    if let Some(level) = level_operation(&face, laser_cut.as_ref())? {
                        operations.push(level.clone());
                        gap_ops.push(level);
                        added.push(face);
                    }
                }
                // Also ensure any horizontal side step (±X/±Y) that is overhung along BOTH +Z and -Z
                // (e.g. a side tenon channel or jaw waist groove whose stock cannot be removed from Z)
                // gets a side level-roughing op even if an adjacent wall was already claimed by another step.
                for side_face in [">X", "<X", ">Y", "<Y"] {
                    if gap_setups.iter().any(|s| s == side_face) || added.iter().any(|s| s == side_face) {
                        continue;
                    }
                    let has_z_overhung_step = planes_by_face
                        .get(side_face)
                        .map(|planes| {
                            planes.iter().any(|plane| {
                                let pbox = get(plane, "bbox");
                                let (Some(z_lo), Some(z_hi)) = (_number(get(pbox, "z_min")), _number(get(pbox, "z_max"))) else {
                                    return false;
                                };
                                let z_open_top = crate::face_check::_wall_open(plane, "z", 1, z_hi, &part_planes).unwrap_or(true);
                                let z_open_bot = crate::face_check::_wall_open(plane, "z", -1, z_lo, &part_planes).unwrap_or(true);
                                !z_open_top && !z_open_bot
                            })
                        })
                        .unwrap_or(false);
                    if has_z_overhung_step {
                        if let Some(level) = level_operation(side_face, laser_cut.as_ref())? {
                            operations.push(level.clone());
                            gap_ops.push(level);
                            added.push(side_face.to_string());
                        }
                    }
                }
                if !added.is_empty() {
                    gaps = gap_faces(&gap_ops)?;
                }
                let loader = || Ok(crate::milling_surface_extraction::registered_part_shape(&geometry, storage_root, node_id));
                let mut setups = gap_setups.clone();
                setups.extend(added.iter().cloned());
                let gap_steps = operations_of(crate::milling_face_gaps::gap_operations(
                    &gap_part,
                    &gaps,
                    &gap_stock,
                    &float_dims(&dims),
                    Some(&cutters.items),
                    cutters.context(),
                    &loader,
                    non_null(get(&geometry, "machining_frame")),
                    get(&gap_stock, "material"),
                    Some(&setups),
                )?)?;
                let mut notes: Vec<Value> = vec![];
                for operation in &gap_steps {
                    if truthy(&operation.coverage_note) && !notes.iter().any(|note| note == &operation.coverage_note) {
                        notes.push(operation.coverage_note.clone());
                    }
                }
                gap_ops.extend(gap_steps.iter().cloned());
                operations.extend(gap_steps);
                limitations.extend(notes);

                // Bull-nose (`corner_radius_end_mill`) floor-to-wall fillets & corner blends on any remaining unmade faces.
                let unmade: Vec<String> = crate::milling_face_gaps::unmade_faces(
                    &gap_part,
                    &operation_dicts(&gap_ops),
                    &gap_stock,
                    Some(cutters),
                    laser_faces.as_deref(),
                    extruded_gap_value.as_ref(),
                )?
                .into_iter()
                .filter(|fid| !feature_intents.as_supplied_face_names.contains(fid))
                .collect();
                if !unmade.is_empty() {
                    let mut prefer_setups: IndexSet<String> = setups.iter().cloned().collect();
                    for op in &operations {
                        if let Some(sel) = get(&op.params, "face_selector").as_str().filter(|f| is_face(f)) {
                            prefer_setups.insert(sel.to_string());
                        }
                    }
                    let bull_steps = operations_of(crate::milling_face_gaps::bull_nose_fillet_steps(
                        &gap_part,
                        &unmade,
                        &gap_stock,
                        &float_dims(&dims),
                        Some(&cutters.items),
                        get(&gap_stock, "material"),
                        &prefer_setups,
                    )?)?;
                    if !bull_steps.is_empty() {
                        let claimed: IndexSet<String> = bull_steps
                            .iter()
                            .flat_map(|op| op.feature_ids.iter().cloned())
                            .collect();
                        let mut dropped_notes: Vec<Value> = vec![];
                        operations.retain_mut(|op| {
                            if op.operation_type == "surface_finish" && op.status != "ready" {
                                let before = op.feature_ids.len();
                                op.feature_ids.retain(|fid| !claimed.contains(fid));
                                if op.feature_ids.len() != before {
                                    if let Some(arr) = op.params.get_mut("faces").and_then(Value::as_array_mut) {
                                        arr.retain(|item| !claimed.contains(&py_str(get(item, "id"))));
                                    }
                                    if op.feature_ids.is_empty() {
                                        if truthy(&op.coverage_note) {
                                            dropped_notes.push(op.coverage_note.clone());
                                        }
                                        return false;
                                    }
                                }
                            }
                            true
                        });
                        if !dropped_notes.is_empty() {
                            limitations.retain(|note| !dropped_notes.iter().any(|d| d == note));
                        }
                        for operation in &bull_steps {
                            if truthy(&operation.coverage_note)
                                && !limitations.iter().any(|note| note == &operation.coverage_note)
                            {
                                limitations.push(operation.coverage_note.clone());
                            }
                        }
                        operations.extend(bull_steps);
                    }
                }
            }
        }

        // Every operation belongs to one setup of the plan. An operation on a face the plan did not select adds that
        // setup at the end.
        let mut ranks: IndexMap<String, i64> = IndexMap::new();
        for (index, face) in as_list(item(&setup_plan, "order")?).iter().enumerate() {
            ranks.insert(py_str(face), index as i64 + 1);
        }
        for operation in operations.iter_mut() {
            let mut face = get(&operation.params, "face_selector").as_str().filter(|f| is_face(f)).map(str::to_string);
            if face.is_none() {
                set(&mut operation.params, "face_selector", json!(">Z"));
                face = Some(">Z".into());
            }
            let face = face.unwrap();
            if !ranks.contains_key(&face) && operation.status != "ready" {
                set(&mut operation.params, "setup_rank", Value::Null);
                operation.sequence = 900 + operation.sequence;
                continue;
            }
            if !ranks.contains_key(&face) {
                let rank = ranks.len() as i64 + 1;
                ranks.insert(face.clone(), rank);
                list_mut(&mut setup_plan, "order")?.push(json!(face));
                let holding = crate::milling_setup_plan::added_setup_holding(&setup_plan, &face);
                let setup = merged(
                    &union(&json!({"face": face, "rank": rank, "feature_ids": operation.feature_ids}), &holding),
                    vec![("holding_note", json!(format!("Added for the operation: {}.", operation.label)))],
                );
                list_mut(&mut setup_plan, "setups")?.push(setup);
                let mut flip = false;
                for item_face in ranks.keys() {
                    if ranks.contains_key(&_opposite_face(item_face)?) {
                        flip = true;
                        break;
                    }
                }
                set(&mut setup_plan, "flip_required", json!(flip));
            }
            set(&mut operation.params, "setup_rank", json!(ranks[&face]));
            // The operations of one setup stay together, in their old order inside the setup.
            operation.sequence = ranks[&face] * 100 + operation.sequence;
        }
        // An edge break on a face whose setup comes before the outside profile (a part milled whole): the part goes back
        // on that face after the profile, in a setup of its own (d2o#1604).
        let profile_ranks: Vec<Value> = operations
            .iter()
            .filter(|operation| operation.operation_type == "finish_envelope" && operation.status == "ready")
            .map(|operation| get(&operation.params, "setup_rank").clone())
            .collect();
        let int_ranks: Vec<i64> = profile_ranks.iter().filter_map(|rank| if rank.is_i64() { rank.as_i64() } else { None }).collect();
        let last_profile = int_ranks.iter().copied().max();
        let mut back_on: IndexMap<String, i64> = IndexMap::new();
        for operation in operations.iter_mut() {
            let rank = get(&operation.params, "setup_rank").as_i64().filter(|_| get(&operation.params, "setup_rank").is_i64());
            let (rank, last) = match (rank, last_profile) {
                (Some(r), Some(l)) if operation.operation_type == "edge_break" => (r, l),
                _ => continue,
            };
            if profile_ranks.iter().any(|p| p.as_i64() == Some(rank)) || rank > last {
                continue;
            }
            let face = py_str(item(&operation.params, "face_selector")?);
            if !back_on.contains_key(&face) {
                let rank_value = as_list(item(&setup_plan, "setups")?).len() as i64 + 1;
                back_on.insert(face.clone(), rank_value);
                list_mut(&mut setup_plan, "order")?.push(json!(face));
                let holding = crate::milling_setup_plan::added_setup_holding(&setup_plan, &face);
                let setup = merged(
                    &union(&json!({"face": face, "rank": rank_value, "feature_ids": []}), &holding),
                    vec![("holding_note", json!("The part goes back on this face after the outside profile, for the edge break."))],
                );
                list_mut(&mut setup_plan, "setups")?.push(setup);
            }
            let target = back_on[&face];
            let setup = list_mut(&mut setup_plan, "setups")?
                .iter_mut()
                .find(|item| py_eq(get(item, "rank"), &json!(target)))
                .ok_or_else(|| ScError::StopIteration(String::new()))?;
            let mut feature_ids = as_list(item(setup, "feature_ids")?).to_vec();
            feature_ids.extend(operation.feature_ids.iter().map(|id| json!(id)));
            set(setup, "feature_ids", Value::Array(feature_ids));
            set(&mut operation.params, "setup_rank", json!(target));
            operation.sequence = target * 100 + operation.sequence.rem_euclid(100);
        }
        let operation_count = operations.len();
        let mut sorted_operations = operations;
        sorted_operations.sort_by_key(|operation| operation.sequence);
        // The owned cutters that each setup uses first: the setup task tool_load_minutes (#670 step 2).
        let mut seen_tools: IndexSet<String> = IndexSet::new();
        let mut new_tools: IndexMap<i64, Vec<Value>> = IndexMap::new();
        for operation in &sorted_operations {
            let rank_value = get(&operation.params, "setup_rank");
            let rank = match rank_value.as_i64() {
                Some(r) if operation.status == "ready" && rank_value.is_i64() => r,
                _ => continue,
            };
            let mut tools: Vec<&Value> = vec![get(&operation.params, "tool")];
            for hole in items_if_list(get(&operation.params, "holes")) {
                if is_dict(hole) {
                    tools.push(get(hole, "tool"));
                }
            }
            for tool in tools {
                if is_dict(tool) && truthy(get(tool, "id")) && !seen_tools.contains(&py_repr(get(tool, "id"))) {
                    seen_tools.insert(py_repr(get(tool, "id")));
                    new_tools.entry(rank).or_default().push(get(tool, "id").clone());
                }
            }
        }
        for setup in list_mut(&mut setup_plan, "setups")?.iter_mut() {
            let rank = get(setup, "rank").as_i64();
            let ids = rank.and_then(|r| new_tools.get(&r).cloned()).unwrap_or_default();
            set(setup, "new_tool_ids", Value::Array(ids));
        }
        // The cutting reach and the workpiece of each setup, for the machine travel check (#1152, #1180).
        // `plan_cutters` reads the operations as dicts (`MachiningPlanOperation.to_dict`).
        let operation_dicts: Vec<Value> = sorted_operations.iter().map(|operation| operation.to_dict()).collect();
        let planned_cutters = crate::milling_catalogue::plan_cutters(
            &operation_dicts, milling_cutters.map(|cutters| cutters.items.as_slice()), Some(&stock), None)?;
        let mut largest_end_mill: Option<f64> = None;
        for cutter in &planned_cutters {
            if get_str(cutter, "category") == Some("end_mill") && truthy(get(cutter, "diameter_mm")) {
                let diameter = fitem(cutter, "diameter_mm")?;
                largest_end_mill = Some(match largest_end_mill {
                    None => diameter,
                    Some(current) => py_max2(current, diameter),
                });
            }
        }
        crate::machine_reach::milling_setup_reaches(list_mut(&mut setup_plan, "setups")?, &sorted_operations, &stock, blank_sized, largest_end_mill);
        // The stock weight holds a workpiece that stands free on the table (the tipping check, milling_placement).
        let density = _family_density(&cfg, Some(body));
        if num_truthy(density) {
            for setup in list_mut(&mut setup_plan, "setups")?.iter_mut() {
                set(setup, "density_g_cm3", num_f(density.unwrap()));
            }
        }
        // The stiffness of the part: the stick-out deflection in the vise (d2o#2120, milling_holding_force).
        let modulus = crate::milling_holding_force::youngs_modulus(get(&cfg, "material_family"));
        if num_truthy(modulus) {
            for setup in list_mut(&mut setup_plan, "setups")?.iter_mut() {
                set(setup, "youngs_modulus_mpa", num_f(modulus.unwrap()));
            }
        }
        let (annotated_ledger, feature_preview_coverage, unplanned_features) =
            _annotate_feature_ledger(as_list(get(mf, "feature_ledger")), &sorted_operations);
        // Python also writes the annotated ledger into `machining_features` and `geometry`; nothing reads them after this.
        if !unplanned_features.is_empty() {
            limitations.push(json!(format!(
                "{} detected feature(s) are not yet mapped one-to-one to SubCAD preview operations.",
                unplanned_features.len()
            )));
        }

        let final_replay_can_match_step = has_exact_outer_profile
            && py_int_of(or(get(&feature_preview_coverage, "unreliable_shape_feature_count"), &json!(0)))? == 0;
        if !final_replay_can_match_step {
            for operation in sorted_operations.iter_mut() {
                if operation.id != "op50_final_envelope" {
                    continue;
                }
                set(&mut operation.params, "can_complete_final_shape", json!(false));
                operation.preview_mode = "approximate".into();
                operation.can_affect_final_shape = false;
                if operation.confidence == "exact" {
                    operation.confidence = "inferred".into();
                }
                operation.coverage_note = or_v(
                    &operation.coverage_note,
                    json!("Final envelope cleanup is shown as an approximation because shape-critical features are not fully mapped."),
                );
            }
        }
        let exact_count = sorted_operations.iter().filter(|operation| operation.confidence == "exact").count();
        let inferred_count = sorted_operations.iter().filter(|operation| operation.confidence == "inferred").count();
        let hole_method_source = match milling_cutters {
            Some(cutters)
                if cutters.has_context() || cutters.items.iter().any(|cutter| get_str(cutter, "source") == Some("catalogue")) =>
            {
                "owned_then_catalogue"
            }
            Some(_) => "owned_cutters",
            None => "legacy_rule",
        };
        let setup_count = as_list(item(&setup_plan, "order")?).len();
        let mut coverage = JsonMap::new();
        coverage.insert("exact_operation_count".into(), json!(exact_count));
        coverage.insert("inferred_operation_count".into(), json!(inferred_count));
        coverage.insert("operation_count".into(), json!(operation_count));
        coverage.insert("has_structured_profiles".into(), json!(has_structured_profiles));
        coverage.insert("has_exact_outer_profile".into(), json!(has_exact_outer_profile));
        coverage.insert("final_replay_can_match_step".into(), json!(final_replay_can_match_step));
        coverage.insert("can_complete_final_shape".into(), json!(final_replay_can_match_step));
        coverage.insert("feature_recognition".into(), or_v(get(mf, "coverage"), json!({})));
        coverage.insert("feature_preview".into(), feature_preview_coverage);
        coverage.insert("feature_ledger".into(), Value::Array(annotated_ledger));
        coverage.insert("setup_plan".into(), setup_plan);
        coverage.insert("setup_count".into(), json!(setup_count));
        coverage.insert("hole_method_source".into(), json!(hole_method_source));
        coverage.insert("hole_methods".into(), Value::Array(hole_methods.values().cloned().collect()));
        // The faces of revolution of a part turned first: the lathe makes them (d2o#1707, face_check).
        if !turned_faces.is_empty() {
            coverage.insert("turned_faces".into(), json!(turned_faces));
        }
        // CAD-modeled 3D helical screw-thread faces: cut by tapping / thread milling, not 3D ball-milling.
        if !modeled_thread_faces.is_empty() {
            modeled_thread_faces.sort();
            modeled_thread_faces.dedup();
            coverage.insert("modeled_thread_faces".into(), json!(modeled_thread_faces));
        }
        // Strictly vertical 2D extruded/ruled spline walls on the outer silhouette: side-milled by finish_envelope.
        if !extruded_profile_faces.is_empty() {
            coverage.insert(
                "extruded_profile_faces".into(),
                Value::Object(extruded_profile_faces.iter().map(|(k, v)| (k.clone(), v.clone())).collect()),
            );
        }
        // Customer-marked "Leave as-supplied" faces: left unmachined on raw stock.
        if feature_intents.has_as_supplied() {
            coverage.insert("as_supplied_faces".into(), json!(feature_intents.sorted_as_supplied_names()));
        }
        // The real kind of each 3D surface (d2o#2123): the part record names a sphere or a torus "freeform".
        let mut surface_kinds = JsonMap::new();
        let mut keys: Vec<&String> = surface_facts.keys().collect();
        keys.sort();
        for face_id in keys {
            let fact = &surface_facts[face_id];
            if truthy(get(or(&fact.surface, &json!({})), "kind")) {
                surface_kinds.insert(face_id.clone(), fact.surface.clone());
            }
        }
        if !surface_kinds.is_empty() {
            coverage.insert("surface_kinds".into(), Value::Object(surface_kinds));
        }
        coverage.insert("missing_tools".into(), Value::Array(missing_tools));
        // The tools to buy: the step tools of the plan, and an end mill only when no owned one fits its step.
        let operation_dicts: Vec<Value> = sorted_operations.iter().map(|operation| operation.to_dict()).collect();
        let procure = crate::milling_catalogue::plan_cutters(
            &operation_dicts, milling_cutters.map(|cutters| cutters.items.as_slice()), Some(&stock), Some(WHEN_NEEDED))?;
        coverage.insert("tools_to_procure".into(), Value::Array(crate::milling_catalogue::selected_purchases(&procure)));
        if blank.is_some() {
            coverage.insert("supplier_holes_in_blank".into(), json!(in_blank_count));
            coverage.insert("blank_at_size".into(), json!(blank_sized));
        }
        coverage.insert("source".into(), json!("detected_step_geometry_and_node_config"));
        let mut base_plan = MachiningGeometryPlan::new(
            "ready",
            "Machining geometry plan generated from detected STEP features and configured manufacturing requirements.",
            body_id,
            opt_str(node_id),
            stock,
            finished_envelope,
            sorted_operations,
        );
        base_plan.limitations = limitations;
        base_plan.coverage = Value::Object(coverage);
        Ok(base_plan)
    }
}
