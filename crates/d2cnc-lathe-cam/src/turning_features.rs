//! Feature recognition over ordered material boundaries (not catalogue choices).

use std::collections::{BTreeMap, BTreeSet};

use sc_py::{py_round, JsonMap, ScError, ScResult, Value};

use crate::cam_resources::finite_opt;
use crate::geometry_service::ACCEPTANCE_BUDGETS;
use crate::material_regions::{classify_material_regions, SectionModel};
use crate::profile::CHAMFER_SLOPE_MIN;

// The largest radial distance between a centre hole seat and a 60 degree cone.
pub const CENTRE_SEAT_TOL_MM: f64 = ACCEPTANCE_BUDGETS[1].1;

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    v.as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))
}

fn edge_str<'a>(edge: &'a JsonMap<String, Value>, key: &str) -> &'a str {
    edge.get(key).and_then(Value::as_str).unwrap_or("")
}

fn edge_loop_id(edge: &JsonMap<String, Value>) -> i64 {
    edge.get("loop_id")
        .and_then(|v| {
            v.as_i64()
                .or_else(|| v.as_u64().map(|u| u as i64))
                .or_else(|| v.as_str().and_then(|s| s.parse::<i64>().ok()))
        })
        .unwrap_or(0)
}

fn edge_points(edge: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    edge.get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let a = p.as_array()?;
            Some((val_f64(a.first())?, val_f64(a.get(1))?))
        })
        .collect()
}

fn points_value(pts: &[(f64, f64)]) -> Value {
    Value::Array(
        pts.iter()
            .map(|&(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
            .collect(),
    )
}

// py: lathe_cam/turning_features.py::recognize_bores @ c15d4380ded9
pub fn recognize_bores(model: &SectionModel) -> Vec<JsonMap<String, Value>> {
    let edges = classify_material_regions(model);
    if edges.is_empty() {
        return Vec::new();
    }
    let zlo = edges
        .iter()
        .filter_map(|e| val_f64(e.get("z_min_mm")))
        .fold(f64::INFINITY, f64::min);
    let zhi = edges
        .iter()
        .filter_map(|e| val_f64(e.get("z_max_mm")))
        .fold(f64::NEG_INFINITY, f64::max);

    let loop_ids: BTreeSet<i64> = edges.iter().map(edge_loop_id).collect();
    let mut rows = Vec::new();

    for loop_id in loop_ids {
        let lp: Vec<&JsonMap<String, Value>> = edges
            .iter()
            .filter(|e| edge_loop_id(e) == loop_id)
            .collect();
        let n = lp.len();
        if n == 0 {
            continue;
        }

        // A radial step joins ID edges. End faces and axis segments break a run.
        let belongs = |i: usize| -> bool {
            let edge = lp[i];
            let side = edge_str(edge, "side");
            if side == "id" {
                return true;
            }
            if side != "radial_wall" {
                return false;
            }
            let prev = lp[(i + n - 1) % n];
            let nxt = lp[(i + 1) % n];
            if edge_str(prev, "side") != "id" || edge_str(nxt, "side") != "id" {
                return false;
            }
            let ep = edge_points(edge);
            let pp = edge_points(prev);
            let np = edge_points(nxt);
            match (pp.last(), ep.first(), ep.last(), np.first()) {
                (Some(&a), Some(&b), Some(&c), Some(&d)) => _near(a, b, 1e-6) && _near(c, d, 1e-6),
                _ => false,
            }
        };

        let start = (0..n).find(|&i| !belongs(i));
        let mut runs: Vec<Vec<&JsonMap<String, Value>>> = Vec::new();
        let mut run: Vec<&JsonMap<String, Value>> = Vec::new();
        for offset in 0..n {
            let i = (start.map_or(0, |s| s + 1) + offset) % n;
            let edge = lp[i];
            let b = belongs(i);
            let disconnected = run.last().is_some_and(|prev| {
                let pp = edge_points(prev);
                let ep = edge_points(edge);
                match (pp.last(), ep.first()) {
                    (Some(&a), Some(&c)) => !_near(a, c, 1e-6),
                    _ => true,
                }
            });
            if !b || disconnected {
                if !run.is_empty() {
                    runs.push(std::mem::take(&mut run));
                }
            }
            if b {
                run.push(edge);
            }
        }
        if !run.is_empty() {
            runs.push(run);
        }

        for run in runs {
            let inner: Vec<JsonMap<String, Value>> = run
                .iter()
                .filter(|e| edge_str(e, "side") == "id")
                .map(|e| (*e).clone())
                .collect();
            if inner.is_empty() {
                continue;
            }
            let first = &inner[0];
            let mut points: Vec<(f64, f64)> = Vec::new();
            for e in &run {
                let ep = edge_points(e);
                if ep.len() > 1 {
                    points.extend_from_slice(&ep[..ep.len() - 1]);
                }
            }
            if let Some(last_pt) = run.last().and_then(|e| edge_points(e).last().copied()) {
                points.push(last_pt);
            }
            if points.is_empty() {
                continue;
            }
            let lo = points.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
            let hi = points.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
            let clearance = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
            let max_r = points.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);

            let first_pt = points[0];
            let last_pt = *points.last().unwrap();
            let mut openings: Vec<i64> = Vec::new();
            for (sign, end, plane) in [(-1_i64, first_pt, zlo), (1_i64, last_pt, zhi)] {
                if end.1 > 1e-7
                    && ((end.0 - plane).abs() < 1e-6
                        || _clear_passage(&edges, sign, end.0, clearance))
                {
                    openings.push(sign);
                }
            }
            if openings.is_empty()
                && [(-1_i64, first_pt), (1_i64, last_pt)]
                    .iter()
                    .any(|&(sign, end)| _face_annulus(&edges, sign, end.0, end.1))
            {
                // The inside wall of a ring on a face (the L1-302 flange, step-classifier#139): no bore.
                // An annulus inside the wall is open to that end, so a face tool cuts it as a face recess.
                continue;
            }

            let mut access = JsonMap::new();
            for &sign in &openings {
                let end = if sign == 1 { last_pt } else { first_pt };
                let mut acc_row = JsonMap::new();
                acc_row.insert("entry_diameter_mm".to_string(), Value::from(2.0 * end.1));
                acc_row.insert("required_depth_mm".to_string(), Value::from(hi - lo));
                access.insert(sign.to_string(), Value::Object(acc_row));
            }

            let topology = if openings.len() == 2 {
                "through"
            } else if !openings.is_empty() {
                "blind"
            } else {
                "enclosed"
            };
            let profile_kind = if inner.len() == 1 {
                edge_str(first, "kind").to_string()
            } else {
                "compound".to_string()
            };

            let mut row = JsonMap::new();
            row.insert(
                "feature_id".to_string(),
                Value::String(format!("bore:{}", edge_str(first, "edge_id"))),
            );
            row.insert("kind".to_string(), Value::String("bore".to_string()));
            row.insert(
                "capability".to_string(),
                Value::String("turning_bore".to_string()),
            );
            row.insert("side".to_string(), Value::String("id".to_string()));
            row.insert("topology".to_string(), Value::String(topology.to_string()));
            row.insert("profile_kind".to_string(), Value::String(profile_kind));
            row.insert("points_zr".to_string(), points_value(&points));
            row.insert(
                "openings".to_string(),
                Value::Array(openings.iter().map(|&s| Value::from(s)).collect()),
            );
            row.insert("access".to_string(), Value::Object(access));
            row.insert("z0_mm".to_string(), Value::from(lo));
            row.insert("z1_mm".to_string(), Value::from(hi));
            row.insert("diameter_min_mm".to_string(), Value::from(2.0 * clearance));
            row.insert("diameter_max_mm".to_string(), Value::from(2.0 * max_r));
            row.insert(
                "source_edges".to_string(),
                Value::Array(
                    run.iter()
                        .map(|e| Value::String(edge_str(e, "edge_id").to_string()))
                        .collect(),
                ),
            );
            row.insert(
                "segments".to_string(),
                Value::Array(inner.iter().cloned().map(Value::Object).collect()),
            );
            row.insert(
                "recognition".to_string(),
                Value::String(
                    if !openings.is_empty() {
                        "recognized"
                    } else {
                        "unresolved"
                    }
                    .to_string(),
                ),
            );

            if inner.len() == 1 && edge_str(first, "kind") == "arc" {
                row.insert(
                    "radius_mm".to_string(),
                    first.get("radius_mm").cloned().unwrap_or(Value::Null),
                );
                row.insert(
                    "center_zr_mm".to_string(),
                    first.get("center_zr_mm").cloned().unwrap_or(Value::Null),
                );
                row.insert(
                    "sweep_rad".to_string(),
                    first.get("sweep_rad").cloned().unwrap_or(Value::Null),
                );
                let sweep = val_f64(first.get("sweep_rad")).unwrap_or(0.0);
                row.insert(
                    "curvature".to_string(),
                    Value::String(if sweep < 0.0 { "concave" } else { "convex" }.to_string()),
                );
            }

            if let Some(centre) = _centre_hole(&inner, &openings) {
                row.insert("kind".to_string(), Value::String("centre_hole".to_string()));
                row.insert(
                    "capability".to_string(),
                    Value::String("centre_drilling".to_string()),
                );
                for (k, v) in centre {
                    row.insert(k, v);
                }
            }
            rows.push(row);
        }
    }
    rows
}

// py: lathe_cam/turning_features.py::_clear_passage @ 5d56a89fb716
pub fn _clear_passage(
    edges: &[JsonMap<String, Value>],
    sign: i64,
    z_end: f64,
    radius: f64,
) -> bool {
    // True when no material lies inside `radius` beyond `z_end` in direction `sign`.
    let sign_f = sign as f64;
    !edges.iter().any(|edge| {
        edge_points(edge)
            .into_iter()
            .any(|point| point.1 < radius - 1e-6 && sign_f * (point.0 - z_end) > 1e-6)
    })
}

// py: lathe_cam/turning_features.py::_face_annulus @ c9961fa2ca05
pub fn _face_annulus(edges: &[JsonMap<String, Value>], sign: i64, z_end: f64, radius: f64) -> bool {
    // True when an annulus just inside `radius` is free of material from `z_end` to the end `sign`.
    let sign_f = sign as f64;
    let mut inner = 0.0_f64;
    for edge in edges {
        let pts = edge_points(edge);
        let has_beyond = pts.iter().any(|p| sign_f * (p.0 - z_end) > 1e-6);
        if !has_beyond || pts.is_empty() {
            continue;
        }
        let lo = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
        let hi = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        if lo < radius - 1e-6 && hi >= radius - 1e-6 {
            return false;
        }
        if hi < radius - 1e-6 {
            inner = inner.max(hi);
        }
    }
    inner < radius - 1e-3
}

// py: lathe_cam/turning_features.py::_centre_hole @ 7e432fbf4c4c
pub fn _centre_hole(
    edges: &[JsonMap<String, Value>],
    openings: &[i64],
) -> Option<JsonMap<String, Value>> {
    // Recognize a 60 degree seat with a short pilot, or an axis cone.
    if openings.len() != 1 {
        return None;
    }
    let sign = openings[0];
    let sign_f = sign as f64;
    let mut ordered: Vec<&JsonMap<String, Value>> = if sign == 1 {
        edges.iter().collect()
    } else {
        edges.iter().rev().collect()
    };
    let ends = |edge: &JsonMap<String, Value>| -> Vec<(f64, f64)> {
        let mut pts = edge_points(edge);
        if sign != 1 {
            pts.reverse();
        }
        pts
    };

    let last_edge = *ordered.last()?;
    if edge_str(last_edge, "kind") != "line" || edge_points(last_edge).len() != 2 {
        return None;
    }
    let mut chamfer: Option<((f64, f64), (f64, f64))> = None;
    if ordered.len() > 1
        && edge_str(ordered[ordered.len() - 2], "kind") == "line"
        && edge_points(ordered[ordered.len() - 2]).len() == 2
    {
        // Form B (step-classifier#189): a 120 degree protecting chamfer outside the 60 degree seat.
        let pr = ends(ordered[ordered.len() - 1]);
        let (p, r) = (pr[0], pr[1]);
        let dz = sign_f * (r.0 - p.0);
        let dr = r.1 - p.1;
        if dz > 0.0
            && dr > 0.0
            && (dr - dz * (60.0_f64).to_radians().tan()).abs() <= CENTRE_SEAT_TOL_MM
        {
            chamfer = Some((p, r));
            ordered.pop();
        }
    }
    let ab = ends(ordered[ordered.len() - 1]);
    let (a, b) = (ab[0], ab[1]);
    let dz = sign_f * (b.0 - a.0);
    let dr = b.1 - a.1;
    // A 60 degree centre fits a seat that is a 60 degree cone within the section tolerance:
    // a CAD seat of 59.85 degrees is 0.005 mm from it (L1-602-12, step-classifier#104).
    let seat_dev = (dr - dz * (30.0_f64).to_radians().tan()).abs();
    if dz <= 0.0 || dr <= 0.0 || seat_dev > CENTRE_SEAT_TOL_MM {
        return None;
    }
    if let Some((cp, _)) = chamfer {
        if !_near(b, cp, 1e-6) {
            return None;
        }
    }
    let seat_angle_deg = py_round((2.0 * dr.atan2(dz)).to_degrees(), 6);
    if ordered.len() == 1 && a.1 < 1e-7 {
        if chamfer.is_some() {
            return None;
        }
        let mut out = JsonMap::new();
        out.insert("centre_form".to_string(), Value::String("cone".to_string()));
        out.insert("pilot_diameter_mm".to_string(), Value::from(0.0));
        out.insert("seat_angle_deg".to_string(), Value::from(seat_angle_deg));
        return Some(out);
    }

    let mut pilot: Vec<&JsonMap<String, Value>> = ordered[..ordered.len() - 1].to_vec();
    let mut form = "A";
    let mut junction = a;
    if let Some(&last_pilot) = pilot.last() {
        if edge_str(last_pilot, "kind") == "arc" {
            let relief = pilot.pop().unwrap();
            let samples = ends(relief);
            let center_none = matches!(relief.get("center_zr_mm"), None | Some(Value::Null));
            let sweep_ok = finite_opt(val_f64(relief.get("sweep_rad")));
            let monotone_bad = samples
                .windows(2)
                .any(|w| sign_f * (w[1].0 - w[0].0) < -1e-7 || w[1].1 < w[0].1 - 1e-7);
            if center_none
                || !sweep_ok
                || samples.last().is_none_or(|&s| !_near(s, a, 1e-6))
                || monotone_bad
            {
                return None;
            }
            junction = samples[0];
            form = "R";
        }
    }
    if !(pilot.len() == 1 || pilot.len() == 2)
        || junction.1 <= 0.0
        || pilot
            .iter()
            .any(|e| edge_str(e, "kind") != "line" || edge_points(e).len() != 2)
    {
        return None;
    }
    let cd = ends(pilot[pilot.len() - 1]);
    let (c, d) = (cd[0], cd[1]);
    if (c.1 - d.1).abs() > 1e-7
        || !_near(d, junction, 1e-6)
        || (d.0 - c.0).abs() > 2.5 * (2.0 * c.1)
    {
        return None;
    }
    if pilot.len() == 2 {
        let tr = ends(pilot[0]);
        let (tip, rim) = (tr[0], tr[1]);
        if tip.1 > 1e-7 || !_near(rim, c, 1e-6) {
            return None;
        }
    }
    if chamfer.is_some() {
        if form != "A" {
            return None;
        }
        let mut out = JsonMap::new();
        out.insert("centre_form".to_string(), Value::String("B".to_string()));
        out.insert("pilot_diameter_mm".to_string(), Value::from(2.0 * c.1));
        out.insert("seat_angle_deg".to_string(), Value::from(seat_angle_deg));
        out.insert("pilot_end_z_mm".to_string(), Value::from(c.0));
        out.insert("seat_start_z_mm".to_string(), Value::from(a.0));
        out.insert("seat_end_z_mm".to_string(), Value::from(b.0));
        out.insert(
            "countersink_diameter_mm".to_string(),
            Value::from(2.0 * b.1),
        );
        out.insert(
            "seat_deviation_mm".to_string(),
            Value::from(py_round(seat_dev, 6)),
        );
        return Some(out);
    }
    let mut out = JsonMap::new();
    out.insert("centre_form".to_string(), Value::String(form.to_string()));
    out.insert("pilot_diameter_mm".to_string(), Value::from(2.0 * c.1));
    out.insert("seat_angle_deg".to_string(), Value::from(seat_angle_deg));
    out.insert("pilot_end_z_mm".to_string(), Value::from(c.0));
    out.insert("seat_start_z_mm".to_string(), Value::from(a.0));
    out.insert(
        "seat_deviation_mm".to_string(),
        Value::from(py_round(seat_dev, 6)),
    );
    Some(out)
}

// py: lathe_cam/turning_features.py::_near @ f47476ce8f96
pub fn _near(a: (f64, f64), b: (f64, f64), tol: f64) -> bool {
    (a.0 - b.0).abs() <= tol && (a.1 - b.1).abs() <= tol
}

// py: lathe_cam/turning_features.py::drill_cylinder @ 8976cb6a9197
pub fn drill_cylinder(feature: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    // Expose a constant cylinder for existing drill strategies, retaining its run ID.
    let segments: Vec<&JsonMap<String, Value>> = feature
        .get("segments")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_object)
        .collect();
    if segments.is_empty() {
        return feature.clone();
    }
    let cylinders: Vec<&JsonMap<String, Value>> = segments
        .iter()
        .copied()
        .filter(|e| {
            if edge_str(e, "kind") != "line" {
                return false;
            }
            let pts = edge_points(e);
            match (pts.first(), pts.last()) {
                (Some(a), Some(b)) => (a.1 - b.1).abs() < 1e-7,
                _ => false,
            }
        })
        .collect();
    if cylinders.is_empty() {
        return feature.clone();
    }
    let first_pts = edge_points(cylinders[0]);
    let Some(&(_, radius)) = first_pts.first() else {
        return feature.clone();
    };
    if cylinders
        .iter()
        .any(|e| edge_points(e).iter().any(|p| (p.1 - radius).abs() > 1e-7))
    {
        return feature.clone();
    }
    let lo = cylinders
        .iter()
        .filter_map(|e| val_f64(e.get("z_min_mm")))
        .fold(f64::INFINITY, f64::min);
    let hi = cylinders
        .iter()
        .filter_map(|e| val_f64(e.get("z_max_mm")))
        .fold(f64::NEG_INFINITY, f64::max);

    let mut out = JsonMap::new();
    for (k, v) in feature {
        if k != "segments" {
            out.insert(k.clone(), v.clone());
        }
    }
    out.insert("z0_mm".to_string(), Value::from(lo));
    out.insert("z1_mm".to_string(), Value::from(hi));
    out.insert("diameter_min_mm".to_string(), Value::from(2.0 * radius));
    out.insert("diameter_max_mm".to_string(), Value::from(2.0 * radius));
    out.insert(
        "points_zr".to_string(),
        points_value(&[(lo, radius), (hi, radius)]),
    );
    out.insert(
        "source_edges".to_string(),
        Value::Array(
            cylinders
                .iter()
                .map(|e| Value::String(edge_str(e, "edge_id").to_string()))
                .collect(),
        ),
    );
    out
}

// py: lathe_cam/turning_features.py::require_drillable_hole @ 2e8cc45a02c1
pub fn require_drillable_hole(
    model: &SectionModel,
    feature: &JsonMap<String, Value>,
    approach: i64,
    angle_deg: Option<f64>,
) -> ScResult<()> {
    let has_segments = feature
        .get("segments")
        .and_then(Value::as_array)
        .is_some_and(|a| !a.is_empty());
    let run_source: Option<BTreeSet<String>> = if has_segments {
        Some(
            feature
                .get("source_edges")
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect(),
        )
    } else {
        None
    };

    let feature = drill_cylinder(feature);
    if edge_str(&feature, "kind") != "bore" || edge_str(&feature, "recognition") != "recognized" {
        return Err(ScError::ValueError(
            "drilling requires a recognized open bore".to_string(),
        ));
    }
    let openings: Vec<i64> = feature
        .get("openings")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_i64)
        .collect();
    if !(approach == -1 || approach == 1) || !openings.contains(&approach) {
        return Err(ScError::ValueError(
            "drilling requires a source bore open from the declared approach".to_string(),
        ));
    }
    let topology = edge_str(&feature, "topology");
    if topology != "through" && topology != "blind" {
        return Err(ScError::ValueError(
            "enclosed bore is not drill-accessible".to_string(),
        ));
    }
    let d_max = val_f64(feature.get("diameter_max_mm"))
        .ok_or_else(|| ScError::KeyError("diameter_max_mm".to_string()))?;
    let d_min = val_f64(feature.get("diameter_min_mm"))
        .ok_or_else(|| ScError::KeyError("diameter_min_mm".to_string()))?;
    if (d_max - d_min).abs() > 1e-8 {
        return Err(ScError::ValueError(
            "drill requires a single constant source diameter".to_string(),
        ));
    }
    let Some(angle) = angle_deg.filter(|&a| a.is_finite() && a > 0.0 && a < 180.0) else {
        return Err(ScError::ValueError("drill point angle unknown".to_string()));
    };

    let edges: Vec<JsonMap<String, Value>> = classify_material_regions(model)
        .into_iter()
        .filter(|edge| {
            edge_str(edge, "side") == "id"
                && run_source
                    .as_ref()
                    .is_none_or(|rs| rs.contains(edge_str(edge, "edge_id")))
        })
        .collect();
    let source: BTreeSet<String> = feature
        .get("source_edges")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .map(str::to_string)
        .collect();
    let others: Vec<&JsonMap<String, Value>> = edges
        .iter()
        .filter(|edge| !source.contains(edge_str(edge, "edge_id")))
        .collect();
    if topology == "through" {
        if !others.is_empty() {
            return Err(ScError::ValueError(
                "source hole is not a single drilled diameter".to_string(),
            ));
        }
        return Ok(());
    }

    let radius = d_min / 2.0;
    let point = radius / (angle / 2.0).to_radians().tan();
    let closed = if approach == 1 {
        val_f64(feature.get("z0_mm")).ok_or_else(|| ScError::KeyError("z0_mm".to_string()))?
    } else {
        val_f64(feature.get("z1_mm")).ok_or_else(|| ScError::KeyError("z1_mm".to_string()))?
    };
    let apex = closed - (approach as f64) * point;
    let ends = ((closed, radius), (apex, 0.0));

    let is_point = |edge: &JsonMap<String, Value>| -> bool {
        if edge_str(edge, "kind") != "line" {
            return false;
        }
        let pts = edge_points(edge);
        if pts.len() != 2 {
            return false;
        }
        let (a, b) = (pts[0], pts[1]);
        (_near(a, ends.0, 1e-6) && _near(b, ends.1, 1e-6))
            || (_near(b, ends.0, 1e-6) && _near(a, ends.1, 1e-6))
    };

    if others.len() != 1 || !is_point(others[0]) {
        return Err(ScError::ValueError(
            "blind bottom does not match the declared drill point".to_string(),
        ));
    }
    Ok(())
}

/// Match a concave 90° groove root fillet arc connecting a flat groove floor endpoint to an
/// adjacent `radial_wall`. Returns `(fillet_radius_mm, wall_endpoint)` when matched.
fn _groove_root_arc(
    arc_edge: &JsonMap<String, Value>,
    side: &str,
    r_floor: f64,
    floor_end: (f64, f64),
    other_floor_end: (f64, f64),
    is_prev: bool,
) -> Option<(f64, (f64, f64))> {
    if edge_str(arc_edge, "kind") != "arc" || edge_str(arc_edge, "side") != side {
        return None;
    }
    let sweep = val_f64(arc_edge.get("sweep_rad"))?;
    if sweep >= -1e-6 || (sweep.abs() - std::f64::consts::FRAC_PI_2).abs() > 0.05 {
        return None;
    }
    let r_fillet = val_f64(arc_edge.get("radius_mm"))?;
    if r_fillet <= 1e-6 {
        return None;
    }
    let center = arc_edge
        .get("center_zr_mm")
        .and_then(Value::as_array)
        .and_then(|a| Some((val_f64(a.first())?, val_f64(a.get(1))?)))?;
    let pts = edge_points(arc_edge);
    if pts.len() < 2 {
        return None;
    }
    let (wall_end, fl_pt) = if is_prev {
        (pts[0], *pts.last().unwrap())
    } else {
        (*pts.last().unwrap(), pts[0])
    };
    if !_near(fl_pt, floor_end, 1e-4) {
        return None;
    }
    let sign = if side == "od" { 1.0 } else { -1.0 };
    let expected_r = r_floor + sign * r_fillet;
    // Center lies directly above/below the floor tangent point, and wall_end extends outward
    // along Z away from the other end of the groove floor.
    if (center.0 - floor_end.0).abs() > 1e-3
        || (center.1 - expected_r).abs() > 1e-3
        || (wall_end.1 - expected_r).abs() > 1e-3
        || ((wall_end.0 - floor_end.0).abs() - r_fillet).abs() > 1e-3
    {
        return None;
    }
    let floor_dir = floor_end.0 - other_floor_end.0;
    if floor_dir.abs() > 1e-7 && (wall_end.0 - floor_end.0) * floor_dir <= 0.0 {
        return None;
    }
    Some((r_fillet, wall_end))
}

// py: lathe_cam/turning_features.py::recognize_recesses @ e91a848073ca
pub fn recognize_recesses(model: &SectionModel) -> Vec<JsonMap<String, Value>> {
    // Local radial pockets, including ID grooves and filleted-root grooves; neighbouring lips define depth.
    let mut rows = Vec::new();
    let edges = classify_material_regions(model);
    let loop_ids: BTreeSet<i64> = edges.iter().map(edge_loop_id).collect();
    for loop_id in loop_ids {
        let lp: Vec<&JsonMap<String, Value>> = edges
            .iter()
            .filter(|e| edge_loop_id(e) == loop_id)
            .collect();
        let n = lp.len();
        if n < 3 {
            continue;
        }
        for (i, edge) in lp.iter().enumerate() {
            let side = edge_str(edge, "side");
            if (side != "id" && side != "od") || edge_str(edge, "kind") != "line" {
                continue;
            }
            let pts = edge_points(edge);
            if pts.len() < 2 {
                continue;
            }
            let (a, b) = (pts[0], *pts.last().unwrap());
            if (a.1 - b.1).abs() > 1e-7 {
                continue;
            }
            let prev1 = lp[(i + n - 1) % n];
            let nxt1 = lp[(i + 1) % n];

            let (prev_wall, prev_arc, prev_fillet_r, prev_z, prev_steps) =
                if edge_str(prev1, "side") == "radial_wall" {
                    (prev1, None, 0.0, a.0, 1_usize)
                } else if let Some((rf, wall_end)) =
                    _groove_root_arc(prev1, side, a.1, a, b, true)
                {
                    let prev2 = lp[(i + n - 2) % n];
                    let p2p = edge_points(prev2);
                    if edge_str(prev2, "side") != "radial_wall"
                        || p2p.last().is_none_or(|&end| !_near(end, wall_end, 1e-4))
                    {
                        continue;
                    }
                    (prev2, Some(prev1), rf, wall_end.0, 2_usize)
                } else {
                    continue;
                };

            let (nxt_wall, nxt_arc, nxt_fillet_r, nxt_z, nxt_steps) =
                if edge_str(nxt1, "side") == "radial_wall" {
                    (nxt1, None, 0.0, b.0, 1_usize)
                } else if let Some((rf, wall_end)) =
                    _groove_root_arc(nxt1, side, b.1, b, a, false)
                {
                    let nxt2 = lp[(i + 2) % n];
                    let n2p = edge_points(nxt2);
                    if edge_str(nxt2, "side") != "radial_wall"
                        || n2p.first().is_none_or(|&start| !_near(start, wall_end, 1e-4))
                    {
                        continue;
                    }
                    (nxt2, Some(nxt1), rf, wall_end.0, 2_usize)
                } else {
                    continue;
                };

            if 1 + prev_steps + nxt_steps > n {
                continue;
            }

            let pp = edge_points(prev_wall);
            let np = edge_points(nxt_wall);
            let (Some(&p0), Some(&n1)) = (pp.first(), np.last()) else {
                continue;
            };
            let lip_min = p0.1.min(n1.1);
            let lip_max = p0.1.max(n1.1);
            let depth = if side == "od" {
                lip_min - a.1
            } else {
                a.1 - lip_max
            };
            if depth <= 1e-7 {
                continue;
            }
            // Verify both walls actually extend away from the groove floor beyond any root fillet.
            if side == "od" {
                if p0.1 <= a.1 + prev_fillet_r - 1e-6 || n1.1 <= b.1 + nxt_fillet_r - 1e-6 {
                    continue;
                }
            } else if p0.1 >= a.1 - prev_fillet_r + 1e-6 || n1.1 >= b.1 - nxt_fillet_r + 1e-6 {
                continue;
            }

            let z0 = prev_z.min(nxt_z);
            let z1 = prev_z.max(nxt_z);
            let (fillet_z0, fillet_z1) = if prev_z <= nxt_z {
                (prev_fillet_r, nxt_fillet_r)
            } else {
                (nxt_fillet_r, prev_fillet_r)
            };

            let mut src_edges = vec![Value::String(edge_str(prev_wall, "edge_id").to_string())];
            if let Some(pa) = prev_arc {
                src_edges.push(Value::String(edge_str(pa, "edge_id").to_string()));
            }
            src_edges.push(Value::String(edge_str(edge, "edge_id").to_string()));
            if let Some(na) = nxt_arc {
                src_edges.push(Value::String(edge_str(na, "edge_id").to_string()));
            }
            src_edges.push(Value::String(edge_str(nxt_wall, "edge_id").to_string()));

            let mut row = JsonMap::new();
            row.insert(
                "feature_id".to_string(),
                Value::String(format!("recess:{}", edge_str(edge, "edge_id"))),
            );
            row.insert("kind".to_string(), Value::String("groove".to_string()));
            row.insert("side".to_string(), Value::String(side.to_string()));
            row.insert(
                "capability".to_string(),
                Value::String(format!("groove_{side}")),
            );
            row.insert("width_mm".to_string(), Value::from((z1 - z0).abs()));
            row.insert("depth_mm".to_string(), Value::from(depth));
            row.insert("z0_mm".to_string(), Value::from(z0));
            row.insert("z1_mm".to_string(), Value::from(z1));
            row.insert("radius_mm".to_string(), Value::from(a.1));
            row.insert("entry_diameter_mm".to_string(), Value::from(2.0 * lip_min));
            if fillet_z0 > 0.0 {
                row.insert("root_fillet_z0_mm".to_string(), Value::from(fillet_z0));
            }
            if fillet_z1 > 0.0 {
                row.insert("root_fillet_z1_mm".to_string(), Value::from(fillet_z1));
            }
            row.insert("source_edges".to_string(), Value::Array(src_edges));
            row.insert(
                "recognition".to_string(),
                Value::String("recognized".to_string()),
            );
            rows.push(row);
        }
    }
    rows.extend(recognize_face_recesses(&edges));
    rows
}

// py: lathe_cam/turning_features.py::_axial_up @ 0d5103a1a3ec
pub fn _axial_up(edge: &JsonMap<String, Value>, z: f64, r: f64) -> Option<f64> {
    // The height of an axial line that starts at (z, r) and runs to +Z, else None.
    if edge_str(edge, "kind") != "line" {
        return None;
    }
    let pts = edge_points(edge);
    if pts.len() < 2 {
        return None;
    }
    let (a, b) = (pts[0], *pts.last().unwrap());
    if (a.1 - b.1).abs() > 1e-7 || (a.1 - r).abs() > 1e-7 {
        return None;
    }
    let low = a.0.min(b.0);
    let high = a.0.max(b.0);
    if (low - z).abs() < 1e-7 && high > low + 1e-7 {
        Some(high - low)
    } else {
        None
    }
}

/// Height of an inner OD boss wall starting at `(z, r)` and rising monotonically toward `+Z`
/// with non-increasing radius (vertical cylinder or sloped chamfer/taper).
fn _boss_wall_up(edge: &JsonMap<String, Value>, z: f64, r: f64) -> Option<f64> {
    if edge_str(edge, "kind") != "line" {
        return None;
    }
    let pts = edge_points(edge);
    if pts.len() < 2 {
        return None;
    }
    let (a, b) = (pts[0], *pts.last().unwrap());
    let (low, high) = if a.0 <= b.0 { (a, b) } else { (b, a) };
    if (low.0 - z).abs() < 1e-7
        && (low.1 - r).abs() < 1e-7
        && high.0 > low.0 + 1e-7
        && high.1 <= low.1 + 1e-7
    {
        Some(high.0 - low.0)
    } else {
        None
    }
}

// py: lathe_cam/turning_features.py::recognize_face_recesses @ 931df7e6bcd8
pub fn recognize_face_recesses(edges: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    // Annular pockets in a face that open to +Z (step-classifier#175, L1-302 under the lip ring).
    let mut rows = Vec::new();
    let loop_ids: BTreeSet<i64> = edges.iter().map(edge_loop_id).collect();
    for loop_id in loop_ids {
        let lp: Vec<&JsonMap<String, Value>> = edges
            .iter()
            .filter(|e| edge_loop_id(e) == loop_id)
            .collect();
        let n = lp.len();
        for (i, edge) in lp.iter().enumerate() {
            if edge_str(edge, "side") != "radial_wall" || edge_str(edge, "kind") != "line" {
                continue;
            }
            let pts = edge_points(edge);
            if pts.len() < 2 {
                continue;
            }
            let (a, b) = (pts[0], *pts.last().unwrap());
            if (a.0 - b.0).abs() > 1e-7 {
                continue;
            }
            let z = a.0;
            let r_in = a.1.min(b.1);
            let r_out = a.1.max(b.1);
            let mut walls: BTreeMap<&str, (&JsonMap<String, Value>, f64, bool)> = BTreeMap::new();
            for other in [lp[(i + n - 1) % n], lp[(i + 1) % n]] {
                if edge_str(other, "side") == "od" {
                    if let Some(h) = _axial_up(other, z, r_in) {
                        walls.insert("od", (other, h, false));
                    } else if let Some(h) = _boss_wall_up(other, z, r_in) {
                        walls.insert("od", (other, h, true));
                    }
                } else if edge_str(other, "side") == "id" {
                    if let Some(h) = _axial_up(other, z, r_out) {
                        walls.insert("id", (other, h, false));
                    }
                }
            }
            if walls.len() != 2 || !walls.contains_key("od") || !walls.contains_key("id") {
                continue;
            }
            let (od_edge, od_h, od_sloped) = walls["od"];
            let (id_edge, id_h, _) = walls["id"];
            // Keep recessed central stop bosses inside deeper blind bores (`od_h < id_h`)
            // in the blind-bore pipeline so the centerline flat drill stops at the boss top
            // and the face-grooving reach check accounts for the full bore depth.
            let od_top_z = z + od_h;
            let id_top_z = z + id_h;
            let closes_to_axis_below_bore = od_h < id_h - 1e-6
                && lp.iter().any(|e| {
                    edge_str(e, "side") == "radial_wall" && {
                        let ep = edge_points(e);
                        ep.len() >= 2
                            && ep.iter().all(|p| (p.0 - od_top_z).abs() <= 1e-5)
                            && ep.iter().map(|p| p.1).fold(f64::INFINITY, f64::min) < 1e-6
                    }
                });
            let enclosed_in_deeper_bore = lp.iter().any(|e| {
                edge_str(e, "side") == "id"
                    && edge_points(e)
                        .iter()
                        .any(|p| p.0 > od_top_z.max(id_top_z) + 1e-5)
            });
            if closes_to_axis_below_bore
                || (od_sloped && od_h < id_h - 1e-6)
                || enclosed_in_deeper_bore
            {
                continue;
            }
            let depth = od_h.min(id_h);

            let mut row = JsonMap::new();
            row.insert(
                "feature_id".to_string(),
                Value::String(format!("face_recess:{}", edge_str(edge, "edge_id"))),
            );
            row.insert("kind".to_string(), Value::String("face_groove".to_string()));
            row.insert("side".to_string(), Value::String("face".to_string()));
            row.insert(
                "capability".to_string(),
                Value::String("groove_face".to_string()),
            );
            row.insert("width_mm".to_string(), Value::from(r_out - r_in));
            row.insert("depth_mm".to_string(), Value::from(depth));
            row.insert("z0_mm".to_string(), Value::from(z));
            row.insert("z1_mm".to_string(), Value::from(z + depth));
            row.insert("r_in_mm".to_string(), Value::from(r_in));
            row.insert("r_out_mm".to_string(), Value::from(r_out));
            row.insert(
                "source_edges".to_string(),
                Value::Array(vec![
                    Value::String(edge_str(od_edge, "edge_id").to_string()),
                    Value::String(edge_str(edge, "edge_id").to_string()),
                    Value::String(edge_str(id_edge, "edge_id").to_string()),
                ]),
            );
            row.insert(
                "recognition".to_string(),
                Value::String("recognized".to_string()),
            );
            rows.push(row);
        }
    }
    rows
}

// py: lathe_cam/turning_features.py::_profile_kind @ 227db5325314
pub fn _profile_kind(edge: &JsonMap<String, Value>) -> &'static str {
    // Label a meridian edge. Chamfers reuse the existing slope rule; shallower lines are tapers.
    let kind = edge_str(edge, "kind");
    if kind == "arc" {
        return "fillet";
    }
    if edge_str(edge, "side") == "radial_wall" {
        return "shoulder";
    }
    let pts = edge_points(edge);
    if pts.len() < 2 {
        return "taper";
    }
    let (start, end) = (pts[0], *pts.last().unwrap());
    let dz = end.0 - start.0;
    let dr = end.1 - start.1;
    // Recognize constant-radius cylinders robustly despite sub-micron STEP cone/cylinder
    // intersection drift (e.g. 6-digit cone half-angle truncation producing ~1e-7..1e-6 mm dr).
    if dr.abs() < 1e-4 && (dz.abs() <= 1e-12 || (dr / dz).abs() < 1e-5) {
        return "cylinder";
    }
    if kind != "line" || dz.abs() <= 1e-12 {
        return "taper";
    }
    if (dr / dz).abs() >= CHAMFER_SLOPE_MIN {
        "chamfer"
    } else {
        "taper"
    }
}

// py: lathe_cam/turning_features.py::recognize_profile_features @ 1c679c5d0980
pub fn recognize_profile_features(model: &SectionModel) -> Vec<JsonMap<String, Value>> {
    // OD and ID meridian edges. The spindle axis is not a machined profile.
    let mut rows = Vec::new();
    for edge in classify_material_regions(model) {
        if edge_str(&edge, "side") == "axis" {
            continue;
        }
        let kind = edge_str(&edge, "kind");
        let center_present = !matches!(edge.get("center_zr_mm"), None | Some(Value::Null));
        let sweep_opt = val_f64(edge.get("sweep_rad"));
        let qualified = kind == "line"
            || (kind == "arc"
                && center_present
                && finite_opt(sweep_opt)
                && sweep_opt
                    .is_some_and(|s| s.abs() > 0.0 && s.abs() < 2.0 * std::f64::consts::PI - 1e-8));
        let reason: Option<&str> = if qualified {
            None
        } else if kind == "arc" {
            Some("sampled fillet is not a qualified directed profile")
        } else {
            Some("section curve is not a qualified directed profile")
        };

        let curvature = if sweep_opt.unwrap_or(0.0) < 0.0 {
            Value::String("concave".to_string())
        } else if kind == "arc" {
            Value::String("convex".to_string())
        } else {
            Value::Null
        };

        let mut row = JsonMap::new();
        row.insert(
            "feature_id".to_string(),
            Value::String(format!("profile:{}", edge_str(&edge, "edge_id"))),
        );
        row.insert(
            "kind".to_string(),
            Value::String(_profile_kind(&edge).to_string()),
        );
        row.insert(
            "capability".to_string(),
            Value::String("turning_profile".to_string()),
        );
        row.insert(
            "side".to_string(),
            Value::String(edge_str(&edge, "side").to_string()),
        );
        row.insert(
            "points_zr".to_string(),
            edge.get("points_zr")
                .cloned()
                .unwrap_or(Value::Array(Vec::new())),
        );
        row.insert(
            "radius_mm".to_string(),
            edge.get("radius_mm").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "approximation_bound_mm".to_string(),
            edge.get("approximation_bound_mm")
                .cloned()
                .unwrap_or(Value::Null),
        );
        row.insert(
            "source_edges".to_string(),
            Value::Array(vec![Value::String(edge_str(&edge, "edge_id").to_string())]),
        );
        row.insert(
            "recognition".to_string(),
            Value::String(
                if qualified {
                    "recognized"
                } else {
                    "unresolved"
                }
                .to_string(),
            ),
        );
        row.insert("profile_kind".to_string(), Value::String(kind.to_string()));
        row.insert(
            "center_zr_mm".to_string(),
            edge.get("center_zr_mm").cloned().unwrap_or(Value::Null),
        );
        row.insert(
            "sweep_rad".to_string(),
            edge.get("sweep_rad").cloned().unwrap_or(Value::Null),
        );
        row.insert("curvature".to_string(), curvature);
        row.insert(
            "unsupported_reason".to_string(),
            reason
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        rows.push(row);
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profile_kind_classifies_submicron_cone_intersection_drift_as_cylinder() {
        // Exact vertex drift observed on F_taper_2grooves_simple_bore.step (section:0:11):
        // dr = 1.225e-7 mm across dz = 14.5 mm due to 6-digit STEP cone angle truncation.
        let mut edge = JsonMap::new();
        edge.insert("kind".to_string(), Value::String("line".to_string()));
        edge.insert("side".to_string(), Value::String("od".to_string()));
        edge.insert(
            "points_zr".to_string(),
            serde_json::json!([[-1.5000001225480661, 10.999999877451895], [-16.0, 11.0]]),
        );
        assert_eq!(_profile_kind(&edge), "cylinder");

        // Real shallow taper (1:50 slope -> dr = 0.5mm over 25mm) must still be "taper".
        let mut taper = JsonMap::new();
        taper.insert("kind".to_string(), Value::String("line".to_string()));
        taper.insert("side".to_string(), Value::String("od".to_string()));
        taper.insert(
            "points_zr".to_string(),
            serde_json::json!([[-10.0, 10.0], [-35.0, 10.5]]),
        );
        assert_eq!(_profile_kind(&taper), "taper");
    }
}
