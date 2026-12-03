//! Conservative modeled-helix recognition; measurements never authorize threading.
//! Ported 1:1 from `lathe_cam/thread_geometry.py`.

use std::collections::BTreeSet;
use std::f64::consts::PI;

use d2cnc_classifier::models::{AxisCandidate, StepGeometry};
use d2cnc_classifier::spin_test::_axis_candidates;
use sc_np::{
    norm, np_cross, np_dot, np_linspace, np_max, np_mean, np_min, np_polyfit, np_ptp, np_unwrap,
};
use sc_occ::gp::{gp_Pnt, gp_Vec};
use sc_occ::BRepAdaptor::{BRepAdaptor_Curve, BRepAdaptor_Surface};
use sc_occ::BRepTools::breptools;
use sc_occ::GeomAbs::{GeomAbs_BSplineCurve, GeomAbs_BezierCurve};
use sc_occ::TopAbs::{TopAbs_EDGE, TopAbs_FACE, TopAbs_REVERSED};
use sc_occ::TopExp::topexp;
use sc_occ::TopTools::{TopTools_IndexedDataMapOfShapeListOfShape, TopTools_IndexedMapOfShape};
use sc_occ::TopoDS::topods;
use sc_py::{JsonMap, ScError, ScResult, Value};

use crate::helix_geometry::fit_screw_geometry;
use crate::thread_extraction::{extract_thread_configuration, link_interrupted_threads};

fn orthonormal_uv(d: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let mut min_idx = 0usize;
    let mut min_abs = d[0].abs();
    for i in 1..3 {
        if d[i].abs() < min_abs {
            min_abs = d[i].abs();
            min_idx = i;
        }
    }
    let mut e = [0.0; 3];
    e[min_idx] = 1.0;
    let u_raw = np_cross(d, e);
    let u_norm = norm(&u_raw);
    let u = [u_raw[0] / u_norm, u_raw[1] / u_norm, u_raw[2] / u_norm];
    let v = np_cross(d, u);
    (u, v)
}

// py: lathe_cam/thread_geometry.py::detect_modeled_threads @ b014c1cc8357
pub fn detect_modeled_threads(
    geometry: &StepGeometry,
    include_fragments: bool,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if geometry
        .runtime_cache
        .lock()
        .is_ok_and(|g| g.contains_key("section_target"))
    {
        // A 2D target has lines and arcs only: planes, cylinders, cones, tori and spheres, no helix.
        return Ok(Vec::new());
    }
    let Some(shape) = geometry.shape_ref() else {
        return Ok(Vec::new());
    };
    if !geometry
        .face_features
        .iter()
        .any(|f| matches!(f.surface_type.as_str(), "bspline" | "other"))
    {
        return Ok(Vec::new());
    }

    let mut edges = TopTools_IndexedDataMapOfShapeListOfShape::new();
    topexp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, &mut edges)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let mut faces = TopTools_IndexedMapOfShape::new();
    topexp::MapShapes(shape, TopAbs_FACE, &mut faces)
        .map_err(|e| ScError::custom("OccError", e.to_string()))?;
    let candidates: Vec<AxisCandidate> = _axis_candidates(geometry)
        .into_iter()
        .filter(|c| c.score > 0.0)
        .collect();
    let (min_turns, min_axial) = if include_fragments {
        (0.05, 0.01)
    } else {
        (0.75, 0.2)
    };
    let possible_axes = _pole_filter(&candidates, min_turns, min_axial);
    let mut evidence: Vec<JsonMap<String, Value>> = Vec::new();

    for i in 1..=edges.Size() {
        let edge_idx = (i - 1) as usize;
        if geometry.edge_features[edge_idx].face_ids.is_empty() {
            // A loose curve (a helix sketch of the CAD model, d2o#1309) bounds no face: it is no material.
            continue;
        }
        let edge_shape = edges
            .FindKey(i)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let edge =
            topods::Edge(&edge_shape).map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let curve = BRepAdaptor_Curve::new(&edge)
            .map_err(|e| ScError::custom("OccError", e.to_string()))?;
        let ctype = curve.GetType();
        if ctype != GeomAbs_BSplineCurve && ctype != GeomAbs_BezierCurve {
            continue;
        }
        let b0 = curve.FirstParameter();
        let b1 = curve.LastParameter();
        if !b0.is_finite() || !b1.is_finite() {
            continue;
        }
        let possible = possible_axes(&curve);
        if possible.is_empty() {
            continue;
        }
        let ts = np_linspace(b0, b1, 300, true);
        let mut points: Vec<[f64; 3]> = Vec::with_capacity(300);
        for t in ts {
            let p = curve
                .Value(t)
                .map_err(|e| ScError::custom("OccError", e.to_string()))?;
            points.push([p.X(), p.Y(), p.Z()]);
        }

        for candidate in possible {
            let (Some(orig), Some(dir)) = (candidate.origin, candidate.direction) else {
                continue;
            };
            let o = [orig.0, orig.1, orig.2];
            let d = [dir.0, dir.1, dir.2];
            let (u, v) = orthonormal_uv(d);
            let mut z = Vec::with_capacity(points.len());
            let mut radii = Vec::with_capacity(points.len());
            let mut raw_angles = Vec::with_capacity(points.len());
            for pt in &points {
                let rel = [pt[0] - o[0], pt[1] - o[1], pt[2] - o[2]];
                let zi = np_dot(&rel, &d);
                let xi = np_dot(&rel, &u);
                let yi = np_dot(&rel, &v);
                z.push(zi);
                // Python: radii = np.sqrt(x*x + y*y) (not hypot).
                radii.push((xi * xi + yi * yi).sqrt());
                raw_angles.push(yi.atan2(xi));
            }
            let angles = np_unwrap(&raw_angles);
            let turns = (*angles.last().unwrap() - angles[0]) / (2.0 * PI);
            if turns.abs() < min_turns || np_ptp(&z) < min_axial {
                continue;
            }
            let mut taper = 0.0_f64;
            if include_fragments {
                let pts_vec: Vec<Vec<f64>> = points.iter().map(|p| p.to_vec()).collect();
                let screw = fit_screw_geometry(&[pts_vec], &o, &d, &u, None, 0.03)?;
                let has_other_issue = screw
                    .get("issues")
                    .and_then(Value::as_array)
                    .is_some_and(|arr| arr.iter().any(|r| r.as_str() != Some("starts_unresolved")));
                if has_other_issue {
                    continue;
                }
                taper = screw
                    .get("taper_dr_dz")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
            } else if np_ptp(&radii) > 0.03 {
                continue;
            }
            let fit = np_polyfit(&angles, &z, 1).map_err(ScError::ValueError)?;
            let residual = z
                .iter()
                .zip(angles.iter())
                .map(|(&zi, &ai)| (zi - (fit[0] * ai + fit[1])).abs())
                .fold(0.0_f64, f64::max);
            let pitch = (fit[0] * 2.0 * PI).abs();
            if residual > 0.03 || !(0.1..=10.0).contains(&pitch) {
                continue;
            }
            let face_ids = geometry.edge_features[edge_idx].face_ids.clone();
            let mut signs: Vec<&'static str> = Vec::new();
            let mut crest_root: Vec<&'static str> = Vec::new();
            for &fid in &face_ids {
                let feature = &geometry.face_features[fid as usize];
                let coaxial = feature.surface_type == "cylinder"
                    && feature.axis_direction.is_some()
                    && feature.axis_origin.is_some()
                    && {
                        let fd = feature.axis_direction.unwrap();
                        let fo = feature.axis_origin.unwrap();
                        let fd_arr = [fd.0, fd.1, fd.2];
                        let sub = [fo.0 - o[0], fo.1 - o[1], fo.2 - o[2]];
                        (np_dot(&fd_arr, &d).abs() - 1.0).abs() < 1e-7
                            && norm(&np_cross(sub, d)) < 1e-5
                    };
                if feature.surface_type != "bspline" && !coaxial {
                    continue;
                }
                if let Ok(face_shape) = faces.FindKey((fid + 1) as i32) {
                    if let Ok(face) = topods::Face(&face_shape) {
                        if let Ok((a, b, c, e)) = breptools::UVBounds(&face) {
                            let mut point = gp_Pnt::new(0.0, 0.0, 0.0);
                            let mut du = gp_Vec::new(0.0, 0.0, 0.0);
                            let mut dv = gp_Vec::new(0.0, 0.0, 0.0);
                            if let Ok(surf) = BRepAdaptor_Surface::new(&face) {
                                if surf
                                    .D1((a + b) / 2.0, (c + e) / 2.0, &mut point, &mut du, &mut dv)
                                    .is_ok()
                                {
                                    let normal = du.Crossed(&dv);
                                    let flip = if face.Orientation() == TopAbs_REVERSED {
                                        -1.0
                                    } else {
                                        1.0
                                    };
                                    let n =
                                        [flip * normal.X(), flip * normal.Y(), flip * normal.Z()];
                                    let mut radial =
                                        [point.X() - o[0], point.Y() - o[1], point.Z() - o[2]];
                                    let along = np_dot(&radial, &d);
                                    for k in 0..3 {
                                        radial[k] -= along * d[k];
                                    }
                                    let denom = (norm(&n) * norm(&radial)).max(1e-12);
                                    let cosine = np_dot(&n, &radial) / denom;
                                    if cosine.abs() > 0.1 {
                                        let s = if cosine > 0.0 { "external" } else { "internal" };
                                        signs.push(s);
                                        if cosine.abs() > 0.9 {
                                            crest_root.push(s);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            // step-classifier#290: a crest or root face (normal along the radius) gives the material side. An
            // undercut flank faces the axis on an external thread, so a flank decides only without such a face.
            let chosen_signs = if !crest_root.is_empty() {
                crest_root
            } else {
                signs
            };
            let unique_signs: BTreeSet<&str> = chosen_signs.iter().copied().collect();
            let side = if !chosen_signs.is_empty() && unique_signs.len() == 1 {
                chosen_signs[0]
            } else {
                "unresolved"
            };
            let signed = fit[0] * 2.0 * PI;
            let z_min = np_min(&z);
            let z_max = np_max(&z);
            let mut row = JsonMap::new();
            row.insert("edge_id".to_string(), Value::from((i - 1) as i64));
            row.insert(
                "face_ids".to_string(),
                Value::Array(face_ids.into_iter().map(Value::from).collect()),
            );
            row.insert("side".to_string(), Value::String(side.to_string()));
            row.insert(
                "axis_origin".to_string(),
                Value::Array(o.iter().copied().map(Value::from).collect()),
            );
            row.insert(
                "axis_direction".to_string(),
                Value::Array(d.iter().copied().map(Value::from).collect()),
            );
            row.insert("radius_mm".to_string(), Value::from(np_mean(&radii)));
            row.insert("turns".to_string(), Value::from(turns));
            row.insert("measured_lead_mm".to_string(), Value::from(pitch));
            row.insert("signed_lead_mm".to_string(), Value::from(signed));
            row.insert("lead_mm".to_string(), Value::from(pitch));
            row.insert(
                "handedness".to_string(),
                Value::String(if signed > 0.0 { "right" } else { "left" }.to_string()),
            );
            // Pitch needs an independent start count. The edge fit does not establish it.
            row.insert("starts".to_string(), Value::Null);
            row.insert("pitch_mm".to_string(), Value::Null);
            row.insert("phase_z_mm".to_string(), Value::from(fit[1]));
            row.insert(
                "phase_method".to_string(),
                Value::String("sampled_edge_intercept".to_string()),
            );
            row.insert(
                "axial_extent_mm".to_string(),
                Value::Array(vec![Value::from(z_min), Value::from(z_max)]),
            );
            // Compatibility only: consumers must use lead until starts are measured.
            row.insert("measured_pitch_mm".to_string(), Value::from(pitch));
            row.insert(
                "measured_pitch_semantics".to_string(),
                Value::String("deprecated_alias_for_lead_not_pitch".to_string()),
            );
            row.insert("z_min_mm".to_string(), Value::from(z_min));
            row.insert("z_max_mm".to_string(), Value::from(z_max));
            row.insert("fit_residual_mm".to_string(), Value::from(residual));
            row.insert(
                "status".to_string(),
                Value::String("unsupported".to_string()),
            );
            row.insert(
                "note".to_string(),
                Value::String(
                    "Modeled helical boundary; not an approved thread specification.".to_string(),
                ),
            );
            if include_fragments {
                row.insert("taper_dr_dz".to_string(), Value::from(taper));
                row.insert("fragmentary".to_string(), Value::Bool(turns.abs() < 0.75));
                row.insert("continuous_error_bound_mm".to_string(), Value::Null);
                row.insert("starts".to_string(), Value::Null);
                row.insert(
                    "form".to_string(),
                    Value::String(
                        if taper.abs() > 1e-7 {
                            "tapered"
                        } else {
                            "cylindrical"
                        }
                        .to_string(),
                    ),
                );
            }
            evidence.push(row);
            break;
        }
    }
    if !include_fragments {
        link_interrupted_threads(geometry, &mut evidence)?;
    }
    Ok(evidence)
}

// py: lathe_cam/thread_geometry.py::_pole_filter @ e279a8553c77
pub fn _pole_filter(
    candidates: &[AxisCandidate],
    min_turns: f64,
    min_axial: f64,
) -> impl Fn(&BRepAdaptor_Curve) -> Vec<AxisCandidate> {
    // A function that gives the axis candidates on which a B-spline or Bezier edge can pass the helix limits.
    let cands_owned = candidates.to_vec();
    let mut frames: Vec<(AxisCandidate, [f64; 3], [f64; 3], [f64; 3], [f64; 3])> = Vec::new();
    for candidate in candidates {
        let (Some(orig), Some(dir)) = (candidate.origin, candidate.direction) else {
            continue;
        };
        let o = [orig.0, orig.1, orig.2];
        let d = [dir.0, dir.1, dir.2];
        let (u, v) = orthonormal_uv(d);
        frames.push((candidate.clone(), o, d, u, v));
    }

    move |curve: &BRepAdaptor_Curve| -> Vec<AxisCandidate> {
        let poles_res: Result<Vec<[f64; 3]>, ()> = (|| {
            let mut out = Vec::new();
            if curve.GetType() == GeomAbs_BSplineCurve {
                let spline = curve.BSpline().map_err(|_| ())?;
                for k in 1..=spline.NbPoles() {
                    let p = spline.Pole(k).map_err(|_| ())?;
                    out.push([p.X(), p.Y(), p.Z()]);
                }
            } else {
                let bez = curve.Bezier().map_err(|_| ())?;
                for k in 1..=bez.NbPoles() {
                    let p = bez.Pole(k).map_err(|_| ())?;
                    out.push([p.X(), p.Y(), p.Z()]);
                }
            }
            Ok(out)
        })();
        let Ok(poles) = poles_res else {
            return cands_owned.clone();
        };
        if poles.is_empty() {
            return cands_owned.clone();
        }
        let mut possible = Vec::new();
        for (candidate, origin, d, u, v) in &frames {
            let mut zs = Vec::with_capacity(poles.len());
            let mut xs = Vec::with_capacity(poles.len());
            let mut ys = Vec::with_capacity(poles.len());
            for p in &poles {
                let rel = [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
                zs.push(np_dot(&rel, d));
                xs.push(np_dot(&rel, u));
                ys.push(np_dot(&rel, v));
            }
            if np_ptp(&zs) < min_axial - 1e-9 {
                continue;
            }
            if xs
                .iter()
                .zip(ys.iter())
                .all(|(&x, &y)| sc_np::np_hypot_scalar(x, y) > 1e-9)
            {
                let mut angles: Vec<f64> = xs
                    .iter()
                    .zip(ys.iter())
                    .map(|(&x, &y)| y.atan2(x))
                    .collect();
                angles.sort_by(|a, b| a.total_cmp(b));
                let mut max_gap = (angles[0] + 2.0 * PI) - *angles.last().unwrap();
                for pair in angles.windows(2) {
                    max_gap = max_gap.max(pair[1] - pair[0]);
                }
                let span = 2.0 * PI - max_gap;
                // In a wedge narrower than half a turn, two samples are never half a turn apart. The unwrapped
                // angle then stays inside the wedge.
                if span < PI && span / (2.0 * PI) < min_turns - 1e-9 {
                    continue;
                }
            }
            possible.push(candidate.clone());
        }
        possible
    }
}

// py: lathe_cam/thread_geometry.py::thread_recognition_contract @ 780eda2da496
pub fn thread_recognition_contract(
    screw: &JsonMap<String, Value>,
    bound: Option<&JsonMap<String, Value>>,
) -> JsonMap<String, Value> {
    // Publish measured thread fields and leave unmeasured ones unresolved.
    //
    // A contact bound that is not accepted does not become a pitch, a start count,
    // or a certified major/minor pair.
    let lead_val = screw.get("signed_lead_mm");
    let lead = lead_val.filter(|v| !v.is_boolean()).and_then(Value::as_f64);
    let starts = match screw.get("starts") {
        Some(Value::Number(n)) if n.is_i64() => n.as_i64(),
        _ => None,
    };
    let starts_known = starts.is_some_and(|s| s >= 1) && lead.is_some_and(|l| l != 0.0);
    let empty_map = JsonMap::new();
    let elements = bound
        .and_then(|b| b.get("elements"))
        .and_then(Value::as_object)
        .unwrap_or(&empty_map);
    let names = [
        "root",
        "flank_positive",
        "flank_negative",
        "crest",
        "entry",
        "exit",
    ];

    let radius = |name: &str| -> Option<f64> {
        let item = elements.get(name)?.as_object()?;
        if item.get("status").and_then(Value::as_str) != Some("accepted") {
            return None;
        }
        let val = item.get("radius_mm")?;
        if val.is_boolean() {
            return None;
        }
        val.as_f64()
    };

    let (root, crest) = (radius("root"), radius("crest"));
    let (major_d, minor_d) = match (root, crest) {
        (Some(r), Some(c)) if c > r => (Some(2.0 * c), Some(2.0 * r)),
        _ => (None, None),
    };

    let side = match screw.get("side").and_then(Value::as_str) {
        Some("external") => "external",
        Some("internal") => "internal",
        _ => "unresolved",
    };

    let mut elem_status = JsonMap::new();
    for name in names {
        let st = elements
            .get(name)
            .and_then(Value::as_object)
            .and_then(|m| m.get("status"))
            .cloned()
            .unwrap_or(Value::Null);
        elem_status.insert(name.to_string(), st);
    }

    let mut out = JsonMap::new();
    out.insert("side".to_string(), Value::String(side.to_string()));
    out.insert(
        "signed_lead_mm".to_string(),
        lead_val.cloned().unwrap_or(Value::Null),
    );
    out.insert(
        "lead_mm".to_string(),
        match lead {
            Some(l) if l != 0.0 => Value::from(l.abs()),
            _ => Value::Null,
        },
    );
    out.insert(
        "handedness".to_string(),
        match lead {
            Some(l) if l > 0.0 => Value::String("right".to_string()),
            Some(l) if l < 0.0 => Value::String("left".to_string()),
            _ => Value::Null,
        },
    );
    out.insert(
        "starts".to_string(),
        if starts_known {
            Value::from(starts.unwrap())
        } else {
            Value::Null
        },
    );
    out.insert(
        "starts_status".to_string(),
        Value::String(
            if starts_known {
                "measured"
            } else {
                "unresolved"
            }
            .to_string(),
        ),
    );
    out.insert(
        "starts_evidence".to_string(),
        if starts_known {
            screw.get("starts_evidence").cloned().unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    out.insert(
        "pitch_mm".to_string(),
        if starts_known {
            Value::from(lead.unwrap().abs() / (starts.unwrap() as f64))
        } else {
            Value::Null
        },
    );
    out.insert(
        "pitch_uncertainty_mm".to_string(),
        if starts_known {
            screw
                .get("pitch_uncertainty_mm")
                .cloned()
                .unwrap_or(Value::Null)
        } else {
            Value::Null
        },
    );
    out.insert(
        "major_diameter_mm".to_string(),
        major_d.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "minor_diameter_mm".to_string(),
        minor_d.map(Value::from).unwrap_or(Value::Null),
    );
    out.insert(
        "axial_extent_mm".to_string(),
        Value::Array(vec![
            screw.get("z_min_mm").cloned().unwrap_or(Value::Null),
            screw.get("z_max_mm").cloned().unwrap_or(Value::Null),
        ]),
    );
    let phase_z = screw.get("phase_z_mm").cloned().unwrap_or(Value::Null);
    out.insert(
        "phase_status".to_string(),
        Value::String(
            if !phase_z.is_null() {
                "sampled_edge_intercept"
            } else {
                "unresolved"
            }
            .to_string(),
        ),
    );
    out.insert("phase_z_mm".to_string(), phase_z);
    out.insert("element_status".to_string(), Value::Object(elem_status));
    out.insert(
        "contact_status".to_string(),
        bound
            .and_then(|b| b.get("status"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "continuous_error_bound_mm".to_string(),
        bound
            .and_then(|b| b.get("continuous_error_bound_mm"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    out.insert(
        "possible_volume_mm3".to_string(),
        bound
            .and_then(|b| b.get("possible_volume_mm3"))
            .cloned()
            .unwrap_or(Value::Null),
    );
    let meas_unc = match bound {
        None => screw.get("fit_residual_mm").cloned().unwrap_or(Value::Null),
        Some(b) => b
            .get("measurement_uncertainty_mm")
            .cloned()
            .unwrap_or_else(|| screw.get("fit_residual_mm").cloned().unwrap_or(Value::Null)),
    };
    out.insert("measurement_uncertainty_mm".to_string(), meas_unc);
    out
}

// py: lathe_cam/thread_geometry.py::_finite_number @ 96fc81190af5
pub fn _finite_number(value: Option<&Value>) -> bool {
    let Some(val) = value else {
        return false;
    };
    if val.is_boolean() {
        return false;
    }
    val.as_f64().is_some_and(f64::is_finite)
}

// py: lathe_cam/thread_geometry.py::_clear_start_evidence @ f166050ab836
pub fn _clear_start_evidence(screw: &mut JsonMap<String, Value>, reason: &str) {
    screw.insert("starts".to_string(), Value::Null);
    screw.insert("pitch_mm".to_string(), Value::Null);
    screw.insert(
        "starts_status".to_string(),
        Value::String("unresolved".to_string()),
    );
    screw.insert("starts_evidence".to_string(), Value::Null);
    screw.insert("pitch_uncertainty_mm".to_string(), Value::Null);
    screw.insert(
        "starts_unresolved_reason".to_string(),
        Value::String(reason.to_string()),
    );
}

// py: lathe_cam/thread_geometry.py::_matching_region @ cae5e0650af8
pub fn _matching_region<'a>(
    screw: &JsonMap<String, Value>,
    regions: &'a [JsonMap<String, Value>],
) -> Option<&'a JsonMap<String, Value>> {
    let faces: BTreeSet<i64> = screw
        .get("face_ids")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
        .unwrap_or_default();
    let lead_val = screw.get("measured_lead_mm");
    let mut found: Option<&'a JsonMap<String, Value>> = None;
    for region in regions {
        let reg_faces: BTreeSet<i64> = region
            .get("face_ids")
            .and_then(Value::as_array)
            .map(|arr| arr.iter().filter_map(Value::as_i64).collect())
            .unwrap_or_default();
        if faces.is_disjoint(&reg_faces) {
            continue;
        }
        let val = region
            .get("properties")
            .and_then(Value::as_object)
            .and_then(|p| p.get("lead_mm"))
            .and_then(Value::as_object)
            .and_then(|l| l.get("value"));
        if !_finite_number(lead_val) || !_finite_number(val) {
            continue;
        }
        let l = lead_val.unwrap().as_f64().unwrap();
        let v = val.unwrap().as_f64().unwrap();
        if (v - l.abs()).abs() > (0.005_f64).max(l.abs() * 0.002) {
            continue;
        }
        if found.is_some() {
            return None;
        }
        found = Some(region);
    }
    found
}

// py: lathe_cam/thread_geometry.py::apply_measured_configuration @ fef75831197f
pub fn apply_measured_configuration(
    geometry: &StepGeometry,
    screws: &mut Vec<JsonMap<String, Value>>,
) {
    // Copy start count and pitch uncertainty from section evidence.
    //
    // Sampled major and minor diameters stay off this record. The common contract
    // publishes those only from an accepted root and crest.
    if screws.is_empty() {
        return;
    }
    let report = match extract_thread_configuration(geometry, Some(screws), None) {
        Ok(r) => r,
        Err(exc) => {
            let msg = match &exc {
                ScError::RuntimeError(m) | ScError::ValueError(m) | ScError::TypeError(m) => {
                    m.clone()
                }
                ScError::Custom { kind, message } if kind == "OccError" => message.clone(),
                other => other.to_string(),
            };
            for screw in screws.iter_mut() {
                _clear_start_evidence(screw, &msg);
            }
            return;
        }
    };
    let regions: Vec<JsonMap<String, Value>> = report
        .get("regions")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let empty_map = JsonMap::new();

    for screw in screws.iter_mut() {
        let Some(region) = _matching_region(screw, &regions) else {
            _clear_start_evidence(
                screw,
                "thread region evidence does not match this helical edge",
            );
            continue;
        };
        let props = region
            .get("properties")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let angle = props
            .get("flank_angle_deg")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let spread = angle
            .get("evidence")
            .and_then(Value::as_object)
            .and_then(|e| e.get("flank_angle_spread_deg"))
            .and_then(Value::as_array);
        if angle.get("status").and_then(Value::as_str) == Some("measured")
            && matches!(
                angle.get("confidence").and_then(Value::as_str),
                Some("medium" | "high")
            )
            && _finite_number(angle.get("value"))
            && spread.is_some_and(|sp| {
                !sp.is_empty()
                    && sp
                        .iter()
                        .all(|item| _finite_number(Some(item)) && item.as_f64().unwrap() >= 0.0)
            })
        {
            let ang_val = angle["value"].as_f64().unwrap();
            let max_spread = spread
                .unwrap()
                .iter()
                .filter_map(Value::as_f64)
                .fold(0.0_f64, f64::max);
            screw.insert("flank_angle_deg".to_string(), Value::from(ang_val));
            screw.insert(
                "flank_angle_uncertainty_deg".to_string(),
                Value::from(max_spread),
            );
        }

        let starts = props
            .get("starts")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let pitch = props
            .get("pitch_mm")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let evidence = starts
            .get("evidence")
            .and_then(Value::as_object)
            .unwrap_or(&empty_map);
        let counts = evidence.get("angular_counts").and_then(Value::as_array);
        let axial = evidence.get("axial_repeat_residual_mm");
        let fit = screw.get("fit_residual_mm");
        let count = match starts.get("value") {
            Some(Value::Number(n)) if n.is_i64() => n.as_i64(),
            _ => None,
        };
        let lead = screw.get("signed_lead_mm");
        let reason = pitch
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| {
                starts
                    .get("reason")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty())
            })
            .unwrap_or("start count was not established")
            .to_string();

        let valid_counts = match (counts, count) {
            (Some(arr), Some(c)) if !arr.is_empty() => {
                arr.iter().all(|item| item.as_i64() == Some(c))
            }
            _ => false,
        };
        if starts.get("status").and_then(Value::as_str) != Some("measured")
            || pitch.get("status").and_then(Value::as_str) != Some("measured")
            || count.is_none_or(|c| c < 1)
            || !valid_counts
            || !_finite_number(axial)
            || axial.unwrap().as_f64().unwrap() < 0.0
            || !_finite_number(fit)
            || fit.unwrap().as_f64().unwrap() < 0.0
            || !_finite_number(pitch.get("value"))
            || !_finite_number(lead)
            || lead.unwrap().as_f64().unwrap() == 0.0
        {
            _clear_start_evidence(screw, &reason);
            continue;
        }
        let count_val = count.unwrap();
        let lead_val = lead.unwrap().as_f64().unwrap();
        let axial_val = axial.unwrap().as_f64().unwrap();
        let fit_val = fit.unwrap().as_f64().unwrap();
        let pitch_val = pitch["value"].as_f64().unwrap();
        let derived = lead_val.abs() / (count_val as f64);
        let uncertainty = fit_val.max(axial_val);
        if (pitch_val - derived).abs() > (0.005_f64).max(uncertainty) {
            _clear_start_evidence(
                screw,
                "pitch does not follow the measured lead and start count",
            );
            continue;
        }
        screw.insert("starts".to_string(), Value::from(count_val));
        screw.insert(
            "starts_status".to_string(),
            Value::String("measured".to_string()),
        );
        screw.insert("pitch_mm".to_string(), Value::Null);
        screw.insert("pitch_uncertainty_mm".to_string(), Value::from(uncertainty));
        let mut se = JsonMap::new();
        se.insert(
            "angular_counts".to_string(),
            Value::Array(counts.unwrap().clone()),
        );
        se.insert(
            "angular_residuals_mm".to_string(),
            evidence
                .get("angular_residuals_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        se.insert(
            "axial_repeat_residual_mm".to_string(),
            Value::from(axial_val),
        );
        se.insert(
            "screw_motion_residual_mm".to_string(),
            evidence
                .get("screw_motion_residual_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        screw.insert("starts_evidence".to_string(), Value::Object(se));
        screw.shift_remove("starts_unresolved_reason");
    }
}
