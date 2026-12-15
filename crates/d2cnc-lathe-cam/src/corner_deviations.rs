//! Source-bound insert-radius allowances at individual concave profile corners.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::PI;
use std::sync::OnceLock;

use d2cnc_classifier::models::StepGeometry;
use sc_occ::TopoDS::TopoDS_Shape;
use sc_py::{
    py_round, py_sorted_by_key, py_sum_f64, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value,
};

use crate::cam_resources::{finite, identity, ToolContract};
use crate::geometry_service::GeometryServiceResult;
use crate::iso_tooling::nominal_tool_geometry;
use crate::material_regions::revolve_section;
use crate::milling_sweep::boolean;
use crate::production_threads::compare_thread_zones;
use crate::teaching_replay::face;
use crate::turning_strategies::cutting_polygon;

pub type CornerJoin = (JsonMap<String, Value>, JsonMap<String, Value>, (f64, f64));
pub type ConcaveJoinsFn = fn(&[JsonMap<String, Value>], &str) -> Vec<CornerJoin>;
pub type SharpExternalCornersFn = fn(&[JsonMap<String, Value>]) -> Vec<CornerJoin>;
pub type GrooveOwnedFeaturesFn =
    fn(&[JsonMap<String, Value>], &JsonMap<String, Value>) -> Vec<JsonMap<String, Value>>;

#[derive(Clone, Copy)]
pub struct UploadedTurningCornerHooks {
    pub concave_joins: ConcaveJoinsFn,
    pub sharp_external_corners: SharpExternalCornersFn,
    pub groove_owned_features: GrooveOwnedFeaturesFn,
}

static UPLOADED_TURNING_CORNER_HOOKS: OnceLock<UploadedTurningCornerHooks> = OnceLock::new();

pub fn register_uploaded_turning_corner_hooks(hooks: UploadedTurningCornerHooks) {
    let _ = UPLOADED_TURNING_CORNER_HOOKS.set(hooks);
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

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

fn pts_zr(obj: &JsonMap<String, Value>, key: &str) -> Vec<(f64, f64)> {
    obj.get(key)
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|v| {
            let arr = v.as_array()?;
            Some((val_f64(arr.first())?, val_f64(arr.get(1))?))
        })
        .collect()
}

fn pt2_from_val(v: Option<&Value>) -> Option<(f64, f64)> {
    let arr = v?.as_array()?;
    Some((val_f64(arr.first())?, val_f64(arr.get(1))?))
}

fn req_str<'a>(obj: &'a JsonMap<String, Value>, key: &str) -> ScResult<&'a str> {
    obj.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| ScError::KeyError(key.to_string()))
}

// py: lathe_cam/corner_deviations.py::corner_options @ 410b9bf80851
pub fn corner_options(options: &JsonMap<String, Value>) -> ScResult<(f64, bool)> {
    let allowance_val = options
        .get("internal_corner_radius_max_mm")
        .cloned()
        .unwrap_or_else(|| Value::from(0.4));
    let strict_val = options
        .get("sharp_internal_corners_required")
        .cloned()
        .unwrap_or(Value::Bool(false));
    if allowance_val.is_boolean() || !finite(&allowance_val) {
        return Err(ScError::ValueError(
            "internal_corner_radius_max_mm must be finite and nonnegative".to_string(),
        ));
    }
    let allowance = val_f64(Some(&allowance_val)).ok_or_else(|| {
        ScError::ValueError(
            "internal_corner_radius_max_mm must be finite and nonnegative".to_string(),
        )
    })?;
    if allowance < 0.0 {
        return Err(ScError::ValueError(
            "internal_corner_radius_max_mm must be finite and nonnegative".to_string(),
        ));
    }
    let Some(strict) = strict_val.as_bool() else {
        return Err(ScError::ValueError(
            "sharp_internal_corners_required must be a Boolean".to_string(),
        ));
    };
    Ok((allowance, strict))
}

// py: lathe_cam/corner_deviations.py::corner_specs_for_tool @ 894c653f0429
pub fn corner_specs_for_tool(
    corners: &[CornerJoin],
    polygon: &[(f64, f64)],
    radius: f64,
    allowance: f64,
    tool_id: &str,
    excess: f64,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    if radius > allowance {
        return Err(ScError::ValueError(
            "insert nose radius exceeds the internal corner allowance".to_string(),
        ));
    }
    let mut specs: Vec<JsonMap<String, Value>> = Vec::with_capacity(corners.len());
    for (incoming, outgoing, point) in corners {
        let in_pts = pts_zr(incoming, "points_zr");
        let out_pts = pts_zr(outgoing, "points_zr");
        let a = in_pts
            .windows(2)
            .find(|w| dist2(w[1], *point) < 1e-7)
            .map(|w| w[0])
            .ok_or_else(|| ScError::ValueError("incoming corner segment not found".to_string()))?;
        let b = out_pts
            .windows(2)
            .find(|w| dist2(w[0], *point) < 1e-7)
            .map(|w| w[1])
            .ok_or_else(|| ScError::ValueError("outgoing corner segment not found".to_string()))?;
        let directions = [
            _arc_tangent(incoming, *point, (point.0 - a.0, point.1 - a.1)),
            _arc_tangent(outgoing, *point, (b.0 - point.0, b.1 - point.1)),
        ];
        let normals: [(f64, f64); 2] = [
            {
                let h = sc_py::py_hypot(directions[0].0, directions[0].1);
                (directions[0].1 / h, -directions[0].0 / h)
            },
            {
                let h = sc_py::py_hypot(directions[1].0, directions[1].1);
                (directions[1].1 / h, -directions[1].0 / h)
            },
        ];
        let supports: [f64; 2] = [
            -polygon
                .iter()
                .map(|q| normals[0].0 * q.0 + normals[0].1 * q.1)
                .fold(f64::INFINITY, f64::min),
            -polygon
                .iter()
                .map(|q| normals[1].0 * q.0 + normals[1].1 * q.1)
                .fold(f64::INFINITY, f64::min),
        ];
        if supports
            .iter()
            .any(|&h| h > radius + 2.0 * excess + 1e-8 || h < radius - 2.0 * excess - 1e-8)
        {
            return Err(ScError::ValueError(
                "standard insert body cannot reach the corner with its nose".to_string(),
            ));
        }
        let n = normals[0];
        let m = normals[1];
        let det = n.0 * m.1 - n.1 * m.0;
        if det.abs() < 1e-9 {
            // Two collinear segments continuing in the same direction (~180 deg straight join)
            // form no internal corner and require no corner-radius allowance.
            if n.0 * m.0 + n.1 * m.1 > 0.0 {
                continue;
            }
            return Err(ScError::ValueError(
                "internal corner angle is unresolved".to_string(),
            ));
        }
        let c = n.0 * point.0 + n.1 * point.1 + supports[0];
        let d = m.0 * point.0 + m.1 * point.1 + supports[1];
        let centre = ((c * m.1 - d * n.1) / det, (n.0 * d - m.0 * c) / det);

        let c_nom = n.0 * point.0 + n.1 * point.1 + radius;
        let d_nom = m.0 * point.0 + m.1 * point.1 + radius;
        let centre_nom = (
            (c_nom * m.1 - d_nom * n.1) / det,
            (n.0 * d_nom - m.0 * c_nom) / det,
        );
        let nom_feet = [
            (centre_nom.0 - radius * n.0, centre_nom.1 - radius * n.1),
            (centre_nom.0 - radius * m.0, centre_nom.1 - radius * m.1),
        ];

        let mut feet: Vec<(f64, f64)> = Vec::with_capacity(2);
        for (normal, h) in normals.iter().zip(supports.iter()) {
            let raw_contacts: Vec<(f64, f64)> = polygon
                .iter()
                .copied()
                .filter(|q| (normal.0 * q.0 + normal.1 * q.1 + h).abs() < 1e-10)
                .collect();
            // A supporting line can touch a whole straight insert edge. Its midpoint is not
            // the nose contact: use the nearest contact to the active nose centre (0, 0).
            // Keep equal-distance endpoints together for the circumscribed nose segments.
            let nearest = raw_contacts
                .iter()
                .map(|q| sc_py::py_hypot(q.0, q.1))
                .fold(f64::INFINITY, f64::min);
            let contacts: Vec<(f64, f64)> = raw_contacts
                .into_iter()
                .filter(|q| sc_py::py_hypot(q.0, q.1) <= nearest + 1e-10)
                .collect();
            let len = contacts.len() as f64;
            let contact = (
                py_sum_f64(contacts.iter().map(|q| q.0), 0.0) / len,
                py_sum_f64(contacts.iter().map(|q| q.1), 0.0) / len,
            );
            feet.push((centre.0 + contact.0, centre.1 + contact.1));
        }
        // The nominal nose arc is discretized as a circumscribed polygon (radius / cos(delta/2)),
        // so its discrete support contact can drift slightly along a wall beyond the true
        // nominal-circle tangent point. Reject only when the analytical nominal tangent itself
        // exceeds the segment length or when the discrete contact lies outside circumscribed-polygon
        // discretization slack; otherwise clamp discretization overshoot onto [point, edge] so
        // region_polygon_zr stays bounded by the adjacent segment.
        let discretization_slack =
            (8.0 * radius * excess.max(0.0)).sqrt() + 4.0 * excess.max(0.0) / det.abs() + 1e-6;
        for (idx, edge) in [a, b].into_iter().enumerate() {
            let seg_len = dist2(edge, *point);
            let foot = feet[idx];
            let foot_dist = dist2(foot, *point);
            if foot_dist > seg_len + 1e-8 {
                let nom_foot = nom_feet[idx];
                let nom_dist = dist2(nom_foot, *point);
                if nom_dist > seg_len + 1e-6 || dist2(foot, nom_foot) > discretization_slack {
                    return Err(ScError::ValueError(
                        "insert nose radius does not fit the adjacent profile segment".to_string(),
                    ));
                }
                if foot_dist > 0.0 {
                    let scale = seg_len / foot_dist;
                    feet[idx] = (
                        point.0 + (foot.0 - point.0) * scale,
                        point.1 + (foot.1 - point.1) * scale,
                    );
                }
            }
        }
        let in_fid = req_str(incoming, "feature_id")?;
        let out_fid = req_str(outgoing, "feature_id")?;
        let mut spec = JsonMap::new();
        spec.insert("feature_id".to_string(), Value::String(out_fid.to_string()));
        spec.insert(
            "kind".to_string(),
            Value::String("internal_corner_radius".to_string()),
        );
        spec.insert("radius_mm".to_string(), Value::from(radius));
        spec.insert("allowance_mm".to_string(), Value::from(allowance));
        spec.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
        spec.insert(
            "source_feature_ids".to_string(),
            serde_json::json!([in_fid, out_fid]),
        );
        spec.insert(
            "points_zr".to_string(),
            serde_json::json!([[a.0, a.1], [point.0, point.1], [b.0, b.1]]),
        );
        spec.insert(
            "centre_zr".to_string(),
            serde_json::json!([centre.0, centre.1]),
        );
        spec.insert(
            "region_polygon_zr".to_string(),
            serde_json::json!([
                [point.0, point.1],
                [feet[0].0, feet[0].1],
                [centre.0, centre.1],
                [feet[1].0, feet[1].1]
            ]),
        );
        specs.push(spec);
    }
    Ok(specs)
}

// py: lathe_cam/corner_deviations.py::_arc_tangent @ 6930d3d61e58
pub fn _arc_tangent(
    feature: &JsonMap<String, Value>,
    point: (f64, f64),
    chord: (f64, f64),
) -> (f64, f64) {
    let centre = pt2_from_val(feature.get("center_zr_mm"));
    if feature.get("profile_kind").and_then(Value::as_str) != Some("arc")
        || feature.get("curvature").and_then(Value::as_str) != Some("convex")
        || centre.is_none()
    {
        return chord;
    }
    let c = centre.unwrap();
    let rz = point.0 - c.0;
    let rr = point.1 - c.1;
    if sc_py::py_hypot(rz, rr) < 1e-9 {
        return chord;
    }
    let t = (-rr, rz);
    if t.0 * chord.0 + t.1 * chord.1 > 0.0 {
        t
    } else {
        (-t.0, -t.1)
    }
}

// py: lathe_cam/corner_deviations.py::blade_polygon @ 627fc4f3fa44
pub fn blade_polygon(width: f64, height: f64, radius: f64, sign: f64) -> Vec<(f64, f64)> {
    let arc = |centre: (f64, f64), start: f64, end: f64| -> Vec<(f64, f64)> {
        let steps = ((end - start).abs() / (2.0_f64).to_radians())
            .ceil()
            .max(1.0) as usize;
        let delta = (end - start) / (steps as f64);
        let reach = radius / (delta / 2.0).cos();
        (0..steps)
            .map(|j| {
                let ang = start + ((j as f64) + 0.5) * delta;
                (centre.0 + reach * ang.cos(), centre.1 + reach * ang.sin())
            })
            .collect()
    };
    let (left, right) = blade_nose_centres(width, radius, sign);
    let mut pts = Vec::new();
    pts.push((0.0, sign * height));
    pts.push((0.0, sign * radius));
    pts.extend(arc(left, PI, PI + sign * PI / 2.0));
    pts.push((radius, 0.0));
    pts.push((width - radius, 0.0));
    pts.extend(arc(right, -sign * PI / 2.0, 0.0));
    pts.push((width, sign * radius));
    pts.push((width, sign * height));
    pts
}

// py: lathe_cam/corner_deviations.py::blade_nose_centres @ d5777434c55f
pub fn blade_nose_centres(width: f64, radius: f64, sign: f64) -> ((f64, f64), (f64, f64)) {
    ((radius, sign * radius), (width - radius, sign * radius))
}

// py: lathe_cam/corner_deviations.py::groove_corner_specs @ ac95f57cb3d8
#[allow(clippy::too_many_arguments)]
pub fn groove_corner_specs(
    groove: &JsonMap<String, Value>,
    owned: &[JsonMap<String, Value>],
    width: f64,
    radius: f64,
    sign: f64,
    allowance: f64,
    tool_id: &str,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    let hooks = UPLOADED_TURNING_CORNER_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("uploaded_turning corner hooks not registered".to_string())
    })?;
    let polygon = blade_polygon(width, radius.max(0.4), radius, sign);
    let excess = radius * (1.0 / (1.0_f64).to_radians().cos() - 1.0);
    let z0 = val_f64(groove.get("z0_mm")).ok_or_else(|| ScError::KeyError("z0_mm".to_string()))?;
    let z1 = val_f64(groove.get("z1_mm")).ok_or_else(|| ScError::KeyError("z1_mm".to_string()))?;
    let middle = (z0 + z1) / 2.0;
    let side = groove.get("side").and_then(Value::as_str).unwrap_or("od");
    let groove_fid = req_str(groove, "feature_id")?;
    let (left_c, right_c) = blade_nose_centres(width, radius, sign);
    let mut specs: Vec<JsonMap<String, Value>> = Vec::new();
    for corner in (hooks.concave_joins)(owned, side) {
        let origin = if corner.2 .0 < middle {
            left_c
        } else {
            right_c
        };
        let shifted: Vec<(f64, f64)> = polygon
            .iter()
            .map(|&(qz, qr)| (qz - origin.0, qr - origin.1))
            .collect();
        for mut spec in
            corner_specs_for_tool(&[corner], &shifted, radius, allowance, tool_id, excess)?
        {
            spec.insert(
                "tool_origin_zr".to_string(),
                serde_json::json!([origin.0, origin.1]),
            );
            spec.insert(
                "groove_feature_id".to_string(),
                Value::String(groove_fid.to_string()),
            );
            specs.push(spec);
        }
    }
    let sorted = py_sorted_by_key(
        specs,
        |s| {
            let p = pts_zr(s, "points_zr");
            let pt = p.get(1).copied().unwrap_or((0.0, 0.0));
            (PyFloat(pt.0), PyFloat(pt.1))
        },
        false,
    );
    Ok(sorted)
}

// py: lathe_cam/corner_deviations.py::_tool_body @ 7887e36dc71f
pub fn _tool_body(spec: &JsonMap<String, Value>, polygon: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let centre = pt2_from_val(spec.get("centre_zr")).unwrap_or((0.0, 0.0));
    let origin = pt2_from_val(spec.get("tool_origin_zr")).unwrap_or((0.0, 0.0));
    polygon
        .iter()
        .map(|&(pz, pr)| (pz + centre.0 - origin.0, pr + centre.1 - origin.1))
        .collect()
}

// py: lathe_cam/corner_deviations.py::outline_clears @ cff155886d65
pub fn outline_clears(
    spec: &JsonMap<String, Value>,
    polygon: &[(f64, f64)],
    radius: f64,
    features: &[JsonMap<String, Value>],
    side: &str,
) -> bool {
    let body = _tool_body(spec, polygon);
    if body.is_empty() {
        return true;
    }
    let centre = pt2_from_val(spec.get("centre_zr")).unwrap_or((0.0, 0.0));
    let keep = radius + 0.01;
    let n = body.len();
    let edges: Vec<((f64, f64), (f64, f64))> =
        (0..n).map(|i| (body[i], body[(i + 1) % n])).collect();
    for f in features {
        let f_side = f.get("side").and_then(Value::as_str).unwrap_or("");
        if f_side != side && f_side != "radial_wall" {
            continue;
        }
        let points = pts_zr(f, "points_zr");
        for w in points.windows(2) {
            let (c, d) = (w[0], w[1]);
            for &(a, b) in &edges {
                if let Some(hit) = _segment_hit(a, b, c, d) {
                    if dist2(hit, centre) > keep {
                        return false;
                    }
                }
            }
            for q in [c, d] {
                if dist2(q, centre) > keep && _inside(q, &body) {
                    return false;
                }
            }
        }
    }
    true
}

// py: lathe_cam/corner_deviations.py::_segment_hit @ ad097c39415a
pub fn _segment_hit(
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
    d: (f64, f64),
) -> Option<(f64, f64)> {
    let r = (b.0 - a.0, b.1 - a.1);
    let s = (d.0 - c.0, d.1 - c.1);
    let den = r.0 * s.1 - r.1 * s.0;
    if den.abs() < 1e-15 {
        return None;
    }
    let t = ((c.0 - a.0) * s.1 - (c.1 - a.1) * s.0) / den;
    let u = ((c.0 - a.0) * r.1 - (c.1 - a.1) * r.0) / den;
    if (-1e-12..=1.0 + 1e-12).contains(&t) && (-1e-12..=1.0 + 1e-12).contains(&u) {
        Some((a.0 + t * r.0, a.1 + t * r.1))
    } else {
        None
    }
}

// py: lathe_cam/corner_deviations.py::_inside @ 5e06b322590c
pub fn _inside(point: (f64, f64), polygon: &[(f64, f64)]) -> bool {
    let mut hit = false;
    let (x, y) = point;
    let n = polygon.len();
    for i in 0..n {
        let start = polygon[i];
        let end = polygon[(i + 1) % n];
        if (start.1 > y) != (end.1 > y)
            && x < (end.0 - start.0) * (y - start.1) / (end.1 - start.1) + start.0
        {
            hit = !hit;
        }
    }
    hit
}

// py: lathe_cam/corner_deviations.py::public_deviations @ fb36f0028313
pub fn public_deviations(specs: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    // The two features and the place of the corner (d2o#674): D2O shows the customer each
    // sharp corner that gets the insert radius, and highlights it.
    specs
        .iter()
        .map(|s| {
            let mut row = JsonMap::new();
            for k in ["feature_id", "kind", "radius_mm", "allowance_mm"] {
                row.insert(k.to_string(), s.get(k).cloned().unwrap_or(Value::Null));
            }
            row.insert(
                "source_feature_ids".to_string(),
                s.get("source_feature_ids")
                    .cloned()
                    .unwrap_or(Value::Array(Vec::new())),
            );
            let pts = pts_zr(s, "points_zr");
            let corner_pt = pts.get(1).copied().unwrap_or((0.0, 0.0));
            row.insert("corner_z_mm".to_string(), Value::from(corner_pt.0));
            row.insert(
                "corner_diameter_mm".to_string(),
                Value::from(2.0 * corner_pt.1),
            );
            row
        })
        .collect()
}

type SpecPairKey = (Vec<String>, (PyFloat, PyFloat));

fn spec_key(spec: &JsonMap<String, Value>) -> SpecPairKey {
    let fids: Vec<String> = spec
        .get("source_feature_ids")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();
    let pts = pts_zr(spec, "points_zr");
    let p = pts.get(1).copied().unwrap_or((0.0, 0.0));
    (fids, (PyFloat(p.0), PyFloat(p.1)))
}

fn corner_key(corner: &CornerJoin) -> SpecPairKey {
    let a_id = corner
        .0
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let b_id = corner
        .1
        .get("feature_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    (
        vec![a_id, b_id],
        (PyFloat(corner.2 .0), PyFloat(corner.2 .1)),
    )
}

// py: lathe_cam/corner_deviations.py::validate_corner_specs @ 9824c1fbb559
pub fn validate_corner_specs(
    features: &[JsonMap<String, Value>],
    specs_in: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    options: &JsonMap<String, Value>,
) -> ScResult<()> {
    let (allowance, strict) = corner_options(options)?;
    if specs_in.is_empty() {
        return Ok(());
    }
    if strict {
        return Err(ScError::ValueError(
            "sharp internal corners cannot have radius deviations".to_string(),
        ));
    }
    let mut specs: Vec<JsonMap<String, Value>> = specs_in.to_vec();
    let concave_fillets: Vec<JsonMap<String, Value>> = specs
        .iter()
        .filter(|s| {
            s.get("concave_fillet_feature_id")
                .and_then(Value::as_str)
                .is_some_and(|f| !f.is_empty())
        })
        .cloned()
        .collect();
    if !concave_fillets.is_empty() {
        _validate_concave_fillet_corner_specs(features, &concave_fillets, tools, allowance)?;
        specs.retain(|s| {
            !s.get("concave_fillet_feature_id")
                .and_then(Value::as_str)
                .is_some_and(|f| !f.is_empty())
        });
        if specs.is_empty() {
            return Ok(());
        }
    }
    let grooves: Vec<JsonMap<String, Value>> = specs
        .iter()
        .filter(|s| {
            s.get("groove_feature_id")
                .and_then(Value::as_str)
                .is_some_and(|g| !g.is_empty())
        })
        .cloned()
        .collect();
    if !grooves.is_empty() {
        _validate_groove_corner_specs(features, &grooves, tools, allowance)?;
        specs.retain(|s| {
            !s.get("groove_feature_id")
                .and_then(Value::as_str)
                .is_some_and(|g| !g.is_empty())
        });
        if specs.is_empty() {
            return Ok(());
        }
    }
    let bore: Vec<JsonMap<String, Value>> = specs
        .iter()
        .filter(|s| {
            s.get("tool_id")
                .and_then(Value::as_str)
                .and_then(|tid| tools.get(tid))
                .and_then(|t| t.role.as_deref())
                == Some("bore")
        })
        .cloned()
        .collect();
    if !bore.is_empty() {
        _validate_bore_corner_specs(features, &bore, tools, allowance)?;
        specs.retain(|s| {
            s.get("tool_id")
                .and_then(Value::as_str)
                .and_then(|tid| tools.get(tid))
                .and_then(|t| t.role.as_deref())
                != Some("bore")
        });
        if specs.is_empty() {
            return Ok(());
        }
    }

    let hooks = UPLOADED_TURNING_CORNER_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("uploaded_turning corner hooks not registered".to_string())
    })?;
    let corners = (hooks.sharp_external_corners)(features);
    let pairs: Vec<SpecPairKey> = specs.iter().map(spec_key).collect();
    let pair_set: BTreeSet<&SpecPairKey> = pairs.iter().collect();
    let corner_set: BTreeSet<SpecPairKey> = corners.iter().map(corner_key).collect();
    if pair_set.len() != pairs.len()
        || pair_set.len() != corner_set.len()
        || !pairs.iter().all(|p| corner_set.contains(p))
    {
        return Err(ScError::ValueError(
            "corner allowance must cover each recovered corner exactly once".to_string(),
        ));
    }

    let mut tool_ids: Vec<String> = Vec::new();
    for s in &specs {
        let tid = req_str(s, "tool_id")?.to_string();
        if !tool_ids.contains(&tid) {
            tool_ids.push(tid);
        }
    }
    let mut expected: Vec<JsonMap<String, Value>> = Vec::new();
    for tool_id in tool_ids {
        let tool = tools
            .get(&tool_id)
            .ok_or_else(|| ScError::KeyError(tool_id.clone()))?;
        let native = tool.source.restore()?;
        let native_obj = native
            .as_object()
            .ok_or_else(|| ScError::TypeError("tool source must be object".to_string()))?;
        let row = native_obj
            .get("iso_assembly")
            .and_then(Value::as_object)
            .unwrap_or(native_obj);
        let nominal = nominal_tool_geometry(row);
        let poly_opt: Option<Vec<(f64, f64)>> = nominal
            .get("cutting_polygon_zr_mm")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| {
                        let a = p.as_array()?;
                        Some((val_f64(a.first())?, val_f64(a.get(1))?))
                    })
                    .collect()
            });
        let nose = tool.cutting.parameters.get("nose_radius_mm");
        let nom_nose = nominal.get("nose_radius_mm");
        let nom_ref = nominal.get("reference_point");
        // Python evaluates cutting_polygon(tool) in the `or` chain; its ValueError raises.
        // Accept `od_rough` and `od_profile` alongside `od_finish` because physical tool
        // deduplication merges identical unmounted OD rough/finish ISO inserts onto the rough
        // record (preserving larger maximum DOC) while keeping the exact same nominal ISO polygon.
        if !matches!(
            tool.role.as_deref(),
            Some("od_finish" | "od_profile" | "od_rough")
        )
            || row.get("role").and_then(Value::as_str) != tool.role.as_deref()
            || row.get("assembly_id").and_then(Value::as_str) != tool.assembly_id.as_deref()
            || match poly_opt.as_ref() {
                None => true,
                Some(poly) => &cutting_polygon(tool)? != poly,
            }
            || nose.is_none_or(|n| Some(&n.value) != nom_nose)
            || Some(&tool.reference_point.value) != nom_ref
        {
            return Err(ScError::ValueError(
                "corner allowance requires an unchanged standard ISO finishing insert".to_string(),
            ));
        }
        let polygon = poly_opt.unwrap();
        let nose_radius = val_f64(nom_nose).unwrap_or(0.0);
        let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
        let source_pairs: BTreeSet<SpecPairKey> = specs
            .iter()
            .filter(|s| s.get("tool_id").and_then(Value::as_str) == Some(tool_id.as_str()))
            .map(spec_key)
            .collect();
        let scoped_corners: Vec<CornerJoin> = corners
            .iter()
            .filter(|c| source_pairs.contains(&corner_key(c)))
            .cloned()
            .collect();
        expected.extend(corner_specs_for_tool(
            &scoped_corners,
            &polygon,
            nose_radius,
            allowance,
            &tool_id,
            excess,
        )?);
    }
    let mut rebuilt: BTreeMap<SpecPairKey, JsonMap<String, Value>> = BTreeMap::new();
    for s in expected {
        rebuilt.insert(spec_key(&s), s);
    }
    let ordered_expected: Vec<Value> = pairs
        .iter()
        .map(|p| {
            rebuilt
                .get(p)
                .cloned()
                .map(Value::Object)
                .ok_or_else(|| ScError::KeyError("missing rebuilt corner spec".to_string()))
        })
        .collect::<ScResult<Vec<_>>>()?;
    let given_val = Value::Array(specs.into_iter().map(Value::Object).collect());
    if identity(&given_val) != identity(&Value::Array(ordered_expected)) {
        return Err(ScError::ValueError(
            "corner allowance does not match the recovered source profile and tool".to_string(),
        ));
    }
    Ok(())
}

// py: lathe_cam/corner_deviations.py::_validate_groove_corner_specs @ d813548f12ff
pub fn _validate_groove_corner_specs(
    features: &[JsonMap<String, Value>],
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    allowance: f64,
) -> ScResult<()> {
    let hooks = UPLOADED_TURNING_CORNER_HOOKS.get().ok_or_else(|| {
        ScError::RuntimeError("uploaded_turning corner hooks not registered".to_string())
    })?;
    let mut by_id: HashMap<&str, &JsonMap<String, Value>> = HashMap::new();
    for f in features {
        if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
            by_id.insert(fid, f);
        }
    }
    let groove_of =
        |spec: &JsonMap<String, Value>| -> (Option<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
            let gfid = spec
                .get("groove_feature_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            if let Some(&found) = by_id.get(gfid) {
                if found.get("kind").and_then(Value::as_str) == Some("groove") {
                    return (
                        Some(found.clone()),
                        (hooks.groove_owned_features)(features, found),
                    );
                }
            }
            let floor = spec
                .get("source_feature_ids")
                .and_then(Value::as_array)
                .and_then(|arr| {
                    arr.iter().filter_map(Value::as_str).find_map(|id| {
                        by_id
                            .get(id)
                            .copied()
                            .filter(|f| f.get("kind").and_then(Value::as_str) == Some("cylinder"))
                    })
                });
            let Some(fl) = floor else {
                return (None, Vec::new());
            };
            let fl_pts = pts_zr(fl, "points_zr");
            if fl_pts.is_empty() {
                return (None, Vec::new());
            }
            let ends: BTreeSet<PyFloat> = fl_pts.iter().map(|p| PyFloat(py_round(p.0, 9))).collect();
            let walls: Vec<JsonMap<String, Value>> = features
                .iter()
                .filter(|f| {
                    if f.get("side").and_then(Value::as_str) != Some("radial_wall") {
                        return false;
                    }
                    let w_pts = pts_zr(f, "points_zr");
                    if w_pts.is_empty() {
                        return false;
                    }
                    let touches = w_pts
                        .iter()
                        .any(|&p| fl_pts.iter().any(|&q| dist2(p, q) < 1e-7));
                    let all_in_ends = w_pts
                        .iter()
                        .all(|p| ends.contains(&PyFloat(py_round(p.0, 9))));
                    touches && all_in_ends
                })
                .cloned()
                .collect();
            let zs: Vec<f64> = ends.iter().map(|pf| pf.0).collect();
            let mut g = JsonMap::new();
            g.insert("feature_id".to_string(), Value::String(gfid.to_string()));
            g.insert("kind".to_string(), Value::String("groove".to_string()));
            g.insert(
                "side".to_string(),
                fl.get("side").cloned().unwrap_or(Value::Null),
            );
            g.insert("z0_mm".to_string(), Value::from(zs[0]));
            g.insert("z1_mm".to_string(), Value::from(*zs.last().unwrap()));
            let mut owned = Vec::with_capacity(1 + walls.len());
            owned.push(fl.clone());
            owned.extend(walls);
            (Some(g), owned)
        };

    let mut keys: Vec<(String, String)> = Vec::new();
    for s in specs {
        let k = (
            req_str(s, "tool_id")?.to_string(),
            req_str(s, "groove_feature_id")?.to_string(),
        );
        if !keys.contains(&k) {
            keys.push(k);
        }
    }
    for (tid, gfid) in keys {
        let given: Vec<JsonMap<String, Value>> = specs
            .iter()
            .filter(|s| {
                s.get("tool_id").and_then(Value::as_str) == Some(tid.as_str())
                    && s.get("groove_feature_id").and_then(Value::as_str) == Some(gfid.as_str())
            })
            .cloned()
            .collect();
        let tool = tools
            .get(&tid)
            .ok_or_else(|| ScError::KeyError(tid.clone()))?;
        let (groove_opt, owned) = groove_of(&given[0]);
        let width_opt = tool
            .cutting
            .parameters
            .get("groove_width_mm")
            .and_then(|d| val_f64(Some(&d.value)));
        let nose_opt = tool
            .cutting
            .parameters
            .get("nose_radius_mm")
            .and_then(|d| val_f64(Some(&d.value)))
            .filter(|&v| v != 0.0);
        let sign = if tool.role.as_deref() == Some("groove_internal") {
            -1.0
        } else {
            1.0
        };
        let (Some(mut groove), Some(width), Some(nose)) = (groove_opt, width_opt, nose_opt) else {
            return Err(ScError::ValueError(
                "groove corner allowance requires the recovered groove and the blade with its nose radius"
                    .to_string(),
            ));
        };
        if !matches!(
            tool.role.as_deref(),
            Some("groove_external" | "groove_internal")
        ) || cutting_polygon(tool)? != blade_polygon(width, nose.max(0.4), nose, sign)
        {
            return Err(ScError::ValueError(
                "groove corner allowance requires the recovered groove and the blade with its nose radius"
                    .to_string(),
            ));
        }
        groove.insert("feature_id".to_string(), Value::String(gfid));
        let expected = groove_corner_specs(&groove, &owned, width, nose, sign, allowance, &tid)?;
        let given_val = Value::Array(given.into_iter().map(Value::Object).collect());
        let exp_val = Value::Array(expected.into_iter().map(Value::Object).collect());
        if identity(&given_val) != identity(&exp_val) {
            return Err(ScError::ValueError(
                "groove corner allowance does not match the recovered groove and the blade"
                    .to_string(),
            ));
        }
    }
    Ok(())
}

// py: lathe_cam/corner_deviations.py::_validate_bore_corner_specs @ 9904f9fe2e5b
pub fn _validate_bore_corner_specs(
    features: &[JsonMap<String, Value>],
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    allowance: f64,
) -> ScResult<()> {
    let mut by_id: HashMap<&str, &JsonMap<String, Value>> = HashMap::new();
    for f in features {
        if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
            by_id.insert(fid, f);
        }
    }
    for spec in specs {
        let src_ids = spec
            .get("source_feature_ids")
            .and_then(Value::as_array)
            .ok_or_else(|| ScError::KeyError("source_feature_ids".to_string()))?;
        let wall = src_ids
            .first()
            .and_then(Value::as_str)
            .and_then(|id| by_id.get(id).copied());
        let leaving = src_ids
            .get(1)
            .and_then(Value::as_str)
            .and_then(|id| by_id.get(id).copied());
        let spec_pts = pts_zr(spec, "points_zr");
        let point = *spec_pts
            .get(1)
            .ok_or_else(|| ScError::ValueError("spec missing corner point".to_string()))?;
        let (Some(wall_f), Some(leaving_f)) = (wall, leaving) else {
            return Err(ScError::ValueError(
                "bore corner allowance needs a recovered step wall and the bore wall that leaves it"
                    .to_string(),
            ));
        };
        let wall_pts = pts_zr(wall_f, "points_zr");
        let leaving_pts = pts_zr(leaving_f, "points_zr");
        let wall_side = wall_f.get("side").and_then(Value::as_str);
        let leaving_side = leaving_f.get("side").and_then(Value::as_str);
        let valid_radial_step = wall_side == Some("radial_wall")
            && leaving_side == Some("id")
            && !wall_pts.is_empty()
            && !leaving_pts.is_empty()
            && wall_pts.iter().all(|p| (p.0 - point.0).abs() <= 1e-7)
            && (wall_pts
                .iter()
                .map(|p| p.1)
                .fold(f64::NEG_INFINITY, f64::max)
                - point.1)
                .abs()
                <= 1e-7
            && dist2(leaving_pts[0], point) <= 1e-7;
        let valid_id_concave = wall_side == Some("id")
            && leaving_side == Some("id")
            && wall_pts.len() >= 2
            && leaving_pts.len() >= 2
            && dist2(wall_pts[wall_pts.len() - 1], point) <= 1e-7
            && dist2(leaving_pts[0], point) <= 1e-7
            && {
                let a = wall_pts[wall_pts.len() - 2];
                let b = leaving_pts[1];
                (point.0 - a.0) * (b.1 - point.1) - (point.1 - a.1) * (b.0 - point.0) < -1e-9
            };
        if !valid_radial_step && !valid_id_concave {
            return Err(ScError::ValueError(
                "bore corner allowance needs a recovered step wall and the bore wall that leaves it"
                    .to_string(),
            ));
        }
        let tid = req_str(spec, "tool_id")?;
        let tool = tools
            .get(tid)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        let native = tool.source.restore()?;
        let native_obj = native
            .as_object()
            .ok_or_else(|| ScError::TypeError("tool source must be object".to_string()))?;
        let row = native_obj
            .get("iso_assembly")
            .and_then(Value::as_object)
            .unwrap_or(native_obj);
        let nominal = nominal_tool_geometry(row);
        let poly_opt: Option<Vec<(f64, f64)>> = nominal
            .get("cutting_polygon_zr_mm")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| {
                        let a = p.as_array()?;
                        Some((val_f64(a.first())?, val_f64(a.get(1))?))
                    })
                    .collect()
            });
        if match poly_opt.as_ref() {
            None => true,
            Some(poly) => &cutting_polygon(tool)? != poly,
        } {
            return Err(ScError::ValueError(
                "bore corner allowance requires an unchanged standard ISO boring insert"
                    .to_string(),
            ));
        }
        let polygon = poly_opt.unwrap();
        let nose_radius = val_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
        let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
        let expected = corner_specs_for_tool(
            &[(wall_f.clone(), leaving_f.clone(), point)],
            &polygon,
            nose_radius,
            allowance,
            tid,
            excess,
        )?;
        let given_val = Value::Array(vec![Value::Object(spec.clone())]);
        let exp_val = Value::Array(expected.into_iter().map(Value::Object).collect());
        if identity(&given_val) != identity(&exp_val) {
            return Err(ScError::ValueError(
                "bore corner allowance does not match the recovered source profile and tool"
                    .to_string(),
            ));
        }
    }
    Ok(())
}

// Source-bound corner-radius allowance for an existing concave fillet arc whose radius is smaller
// than the available standard insert nose radius (e.g., R0.2 ID/OD fillet cut with an R0.4 insert).
#[allow(clippy::too_many_arguments)]
pub fn concave_fillet_corner_spec(
    arc: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    polygon: &[(f64, f64)],
    radius: f64,
    allowance: f64,
    tool_id: &str,
    excess: f64,
) -> ScResult<JsonMap<String, Value>> {
    if radius > allowance + 1e-9 {
        return Err(ScError::ValueError(
            "insert nose radius exceeds the internal corner allowance".to_string(),
        ));
    }
    if arc.get("profile_kind").and_then(Value::as_str) != Some("arc") {
        return Err(ScError::ValueError(
            "concave fillet corner spec requires an arc feature".to_string(),
        ));
    }
    let arc_r = val_f64(arc.get("radius_mm"))
        .filter(|&r| r > 0.0)
        .ok_or_else(|| ScError::ValueError("invalid concave fillet arc radius".to_string()))?;
    let sweep = val_f64(arc.get("sweep_rad"))
        .filter(|&s| s < 0.0)
        .ok_or_else(|| ScError::ValueError("concave fillet corner spec requires negative sweep".to_string()))?;
    if radius <= arc_r + 1e-9 {
        return Err(ScError::ValueError(
            "insert nose radius already fits the concave fillet".to_string(),
        ));
    }
    let c = pt2_from_val(arc.get("center_zr_mm"))
        .ok_or_else(|| ScError::KeyError("center_zr_mm".to_string()))?;
    let arc_pts = pts_zr(arc, "points_zr");
    if arc_pts.len() < 2 {
        return Err(ScError::ValueError(
            "concave fillet arc missing endpoints".to_string(),
        ));
    }
    let p0 = arc_pts[0];
    let p1 = *arc_pts.last().unwrap();
    let _ = sweep;
    let normals: [(f64, f64); 2] = [
        ((c.0 - p0.0) / arc_r, (c.1 - p0.1) / arc_r),
        ((c.0 - p1.0) / arc_r, (c.1 - p1.1) / arc_r),
    ];
    let n = normals[0];
    let m = normals[1];
    let det = n.0 * m.1 - n.1 * m.0;
    let dot = n.0 * m.0 + n.1 * m.1;
    if det.abs() < 1e-9 || 1.0 + dot <= 1e-6 {
        return Err(ScError::ValueError(
            "concave fillet corner angle is unresolved".to_string(),
        ));
    }
    let supports: [f64; 2] = [
        -polygon
            .iter()
            .map(|q| n.0 * q.0 + n.1 * q.1)
            .fold(f64::INFINITY, f64::min),
        -polygon
            .iter()
            .map(|q| m.0 * q.0 + m.1 * q.1)
            .fold(f64::INFINITY, f64::min),
    ];
    if supports
        .iter()
        .any(|&h| h > radius + 2.0 * excess + 1e-8 || h < radius - 2.0 * excess - 1e-8)
    {
        return Err(ScError::ValueError(
            "standard insert body cannot reach the corner with its nose".to_string(),
        ));
    }
    let c0 = n.0 * p0.0 + n.1 * p0.1;
    let c1 = m.0 * p1.0 + m.1 * p1.1;
    let point = ((c0 * m.1 - c1 * n.1) / det, (n.0 * c1 - m.0 * c0) / det);

    let cs0 = n.0 * point.0 + n.1 * point.1 + supports[0];
    let cs1 = m.0 * point.0 + m.1 * point.1 + supports[1];
    let centre = ((cs0 * m.1 - cs1 * n.1) / det, (n.0 * cs1 - m.0 * cs0) / det);

    let c_nom = n.0 * point.0 + n.1 * point.1 + radius;
    let d_nom = m.0 * point.0 + m.1 * point.1 + radius;
    let centre_nom = (
        (c_nom * m.1 - d_nom * n.1) / det,
        (n.0 * d_nom - m.0 * c_nom) / det,
    );
    let nom_feet = [
        (centre_nom.0 - radius * n.0, centre_nom.1 - radius * n.1),
        (centre_nom.0 - radius * m.0, centre_nom.1 - radius * m.1),
    ];

    let mut feet: Vec<(f64, f64)> = Vec::with_capacity(2);
    for (normal, h) in normals.iter().zip(supports.iter()) {
        let raw_contacts: Vec<(f64, f64)> = polygon
            .iter()
            .copied()
            .filter(|q| (normal.0 * q.0 + normal.1 * q.1 + h).abs() < 1e-10)
            .collect();
        let nearest = raw_contacts
            .iter()
            .map(|q| sc_py::py_hypot(q.0, q.1))
            .fold(f64::INFINITY, f64::min);
        let contacts: Vec<(f64, f64)> = raw_contacts
            .into_iter()
            .filter(|q| sc_py::py_hypot(q.0, q.1) <= nearest + 1e-10)
            .collect();
        let len = contacts.len() as f64;
        let contact = (
            py_sum_f64(contacts.iter().map(|q| q.0), 0.0) / len,
            py_sum_f64(contacts.iter().map(|q| q.1), 0.0) / len,
        );
        feet.push((centre.0 + contact.0, centre.1 + contact.1));
    }

    let arc_fid = req_str(arc, "feature_id")?;
    let arc_side = arc.get("side").and_then(Value::as_str).unwrap_or("od");
    let find_adj = |endpoint: (f64, f64)| -> Option<(&JsonMap<String, Value>, f64)> {
        for f in features {
            let fid = f.get("feature_id").and_then(Value::as_str).unwrap_or("");
            if fid == arc_fid
                || f.get("kind").and_then(Value::as_str) == Some("groove")
                || f.get("recognition").and_then(Value::as_str) == Some("unsupported")
            {
                continue;
            }
            let fside = f.get("side").and_then(Value::as_str).unwrap_or("");
            if fside != arc_side && fside != "radial_wall" {
                continue;
            }
            let fpts = pts_zr(f, "points_zr");
            if fpts.len() < 2 {
                continue;
            }
            for w in fpts.windows(2) {
                if dist2(w[0], endpoint) < 1e-5 {
                    return Some((f, dist2(w[0], w[1])));
                }
                if dist2(w[1], endpoint) < 1e-5 {
                    return Some((f, dist2(w[0], w[1])));
                }
            }
        }
        None
    };

    let adj0 = find_adj(p0);
    let adj1 = find_adj(p1);
    let discretization_slack =
        (8.0 * radius * excess.max(0.0)).sqrt() + 4.0 * excess.max(0.0) / det.abs() + 1e-6;
    for (idx, (endpoint, adj)) in [(p0, adj0), (p1, adj1)].into_iter().enumerate() {
        if let Some((_, adj_len)) = adj {
            let avail_len = dist2(point, endpoint) + adj_len;
            let foot = feet[idx];
            let foot_dist = dist2(foot, point);
            if foot_dist > avail_len + 1e-8 {
                let nom_foot = nom_feet[idx];
                let nom_dist = dist2(nom_foot, point);
                if nom_dist > avail_len + 1e-6 || dist2(foot, nom_foot) > discretization_slack {
                    return Err(ScError::ValueError(
                        "insert nose radius does not fit the adjacent profile segment".to_string(),
                    ));
                }
                if foot_dist > 0.0 {
                    let scale = avail_len / foot_dist;
                    feet[idx] = (
                        point.0 + (foot.0 - point.0) * scale,
                        point.1 + (foot.1 - point.1) * scale,
                    );
                }
            }
        }
    }

    let mut src_ids: Vec<String> = Vec::new();
    if let Some((f, _)) = adj0 {
        if let Some(id) = f.get("feature_id").and_then(Value::as_str) {
            src_ids.push(id.to_string());
        }
    }
    if !src_ids.iter().any(|s| s == arc_fid) {
        src_ids.push(arc_fid.to_string());
    }
    if let Some((f, _)) = adj1 {
        if let Some(id) = f.get("feature_id").and_then(Value::as_str) {
            if !src_ids.iter().any(|s| s == id) {
                src_ids.push(id.to_string());
            }
        }
    }

    let mut spec = JsonMap::new();
    spec.insert("feature_id".to_string(), Value::String(arc_fid.to_string()));
    spec.insert(
        "kind".to_string(),
        Value::String("internal_corner_radius".to_string()),
    );
    spec.insert("radius_mm".to_string(), Value::from(radius));
    spec.insert("allowance_mm".to_string(), Value::from(allowance));
    spec.insert("tool_id".to_string(), Value::String(tool_id.to_string()));
    spec.insert(
        "concave_fillet_feature_id".to_string(),
        Value::String(arc_fid.to_string()),
    );
    spec.insert(
        "source_feature_ids".to_string(),
        Value::Array(src_ids.into_iter().map(Value::String).collect()),
    );
    spec.insert(
        "points_zr".to_string(),
        serde_json::json!([[p0.0, p0.1], [point.0, point.1], [p1.0, p1.1]]),
    );
    spec.insert(
        "centre_zr".to_string(),
        serde_json::json!([centre.0, centre.1]),
    );
    spec.insert(
        "region_polygon_zr".to_string(),
        serde_json::json!([
            [point.0, point.1],
            [feet[0].0, feet[0].1],
            [centre.0, centre.1],
            [feet[1].0, feet[1].1]
        ]),
    );
    Ok(spec)
}

pub fn _validate_concave_fillet_corner_specs(
    features: &[JsonMap<String, Value>],
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    allowance: f64,
) -> ScResult<()> {
    let mut by_id: HashMap<&str, &JsonMap<String, Value>> = HashMap::new();
    for f in features {
        if let Some(fid) = f.get("feature_id").and_then(Value::as_str) {
            by_id.insert(fid, f);
        }
    }
    for spec in specs {
        let cfid = req_str(spec, "concave_fillet_feature_id")?;
        let Some(&arc) = by_id.get(cfid) else {
            return Err(ScError::ValueError(
                "concave fillet corner allowance requires a recovered concave arc feature"
                    .to_string(),
            ));
        };
        let tid = req_str(spec, "tool_id")?;
        let tool = tools
            .get(tid)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        let native = tool.source.restore()?;
        let native_obj = native
            .as_object()
            .ok_or_else(|| ScError::TypeError("tool source must be object".to_string()))?;
        let row = native_obj
            .get("iso_assembly")
            .and_then(Value::as_object)
            .unwrap_or(native_obj);
        let nominal = nominal_tool_geometry(row);
        let poly_opt: Option<Vec<(f64, f64)>> = nominal
            .get("cutting_polygon_zr_mm")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|p| {
                        let a = p.as_array()?;
                        Some((val_f64(a.first())?, val_f64(a.get(1))?))
                    })
                    .collect()
            });
        let arc_side = arc.get("side").and_then(Value::as_str).unwrap_or("");
        let role_ok = match arc_side {
            "id" => tool.role.as_deref() == Some("bore"),
            "od" => matches!(
                tool.role.as_deref(),
                Some("od_finish" | "od_profile" | "od_rough")
            ),
            _ => false,
        };
        if !role_ok
            || match poly_opt.as_ref() {
                None => true,
                Some(poly) => &cutting_polygon(tool)? != poly,
            }
        {
            return Err(ScError::ValueError(
                "concave fillet corner allowance requires an unchanged standard ISO insert"
                    .to_string(),
            ));
        }
        let polygon = poly_opt.unwrap();
        let nose_radius = val_f64(nominal.get("nose_radius_mm")).unwrap_or(0.0);
        let excess = val_f64(nominal.get("polygon_excess_mm")).unwrap_or(0.0);
        let expected =
            concave_fillet_corner_spec(arc, features, &polygon, nose_radius, allowance, tid, excess)?;
        let given_val = Value::Array(vec![Value::Object(spec.clone())]);
        let exp_val = Value::Array(vec![Value::Object(expected)]);
        if identity(&given_val) != identity(&exp_val) {
            return Err(ScError::ValueError(
                "concave fillet corner allowance does not match the recovered source profile and tool"
                    .to_string(),
            ));
        }
    }
    Ok(())
}

// py: lathe_cam/corner_deviations.py::corner_region @ 95abb6a07cda
pub fn corner_region(
    target_shape: &TopoDS_Shape,
    spec: &JsonMap<String, Value>,
    tool: &ToolContract,
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<TopoDS_Shape> {
    let body = face(&_tool_body(spec, &cutting_polygon(tool)?))?;
    let region_pts = pts_zr(spec, "region_polygon_zr");
    let residual = boolean("cut", &face(&region_pts)?, &body)?;
    // The allowance covers retained excess only. It cannot conceal a source gouge.
    let revolved = revolve_section(&residual, origin, axis, radial)?;
    boolean("cut", &revolved, target_shape)
}

// py: lathe_cam/corner_deviations.py::compare_corner_deviations @ 93f8aee3075f
#[allow(clippy::too_many_arguments)]
pub fn compare_corner_deviations(
    target: &StepGeometry,
    stock: &TopoDS_Shape,
    specs: &[JsonMap<String, Value>],
    tools: &IndexMap<String, ToolContract>,
    threads: &[JsonMap<String, Value>],
    origin: (f64, f64, f64),
    axis: (f64, f64, f64),
    radial: (f64, f64, f64),
) -> ScResult<GeometryServiceResult> {
    let target_3d = crate::section_target::geometry_3d(target)?;
    let target_shape = target_3d
        .shape_ref()
        .ok_or_else(|| ScError::ValueError("target geometry has no shape".to_string()))?;
    let mut adjusted = stock.clone();
    for spec in specs {
        let tid = req_str(spec, "tool_id")?;
        let tool = tools
            .get(tid)
            .ok_or_else(|| ScError::KeyError(tid.to_string()))?;
        let reg = corner_region(target_shape, spec, tool, origin, axis, radial)?;
        adjusted = boolean("cut", &adjusted, &reg)?;
    }
    let mut comparison = compare_thread_zones(target_shape, target.volume, &adjusted, threads)?;
    if !specs.is_empty() {
        let pub_devs: Vec<Value> = public_deviations(specs)
            .into_iter()
            .map(Value::Object)
            .collect();
        let specs_val = Value::Array(specs.iter().cloned().map(Value::Object).collect());
        comparison.diagnostics.insert(
            "internal_corner_deviations".to_string(),
            Value::Array(pub_devs),
        );
        comparison.diagnostics.insert(
            "internal_corner_regions_sha256".to_string(),
            Value::String(identity(&specs_val)),
        );
        comparison.diagnostics.insert(
            "corner_scope".to_string(),
            Value::String("source_bound_retained_excess_only".to_string()),
        );
    }
    Ok(comparison)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::resource_adapters::adapt_tool;
    use serde_json::json;

    fn make_vbgt_tool(assembly_id: &str, role: &str) -> ToolContract {
        let mut row: JsonMap<String, Value> = serde_json::from_value(json!({
            "assembly_id": assembly_id,
            "role": role,
            "holder_sku": "SVUBR-2525M-16",
            "insert_code": "VBGT160404-AR",
            "insert_grade": "Korloy H01 uncoated polished",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4,
            "kind": "nose"
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        row.insert("reference_point".to_string(), json!("nose_centre"));
        adapt_tool(&row, "test", "iso_nominal", None, None)
    }

    fn make_od_corner_features() -> Vec<JsonMap<String, Value>> {
        let cyl: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:4",
            "recognition": "recognized",
            "kind": "cylinder",
            "side": "od",
            "face_ids": [5],
            "points_zr": [[0.0, 47.0], [-10.0, 47.0]]
        }))
        .unwrap();
        let wall: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:5",
            "recognition": "recognized",
            "kind": "plane",
            "side": "radial_wall",
            "face_ids": [6],
            "points_zr": [[-10.0, 47.0], [-10.0, 86.95]]
        }))
        .unwrap();
        vec![cyl, wall]
    }

    #[test]
    fn corner_allowance_accepts_deduplicated_standard_iso_od_rough_insert() {
        crate::init_runtime_hooks();
        let tool = make_vbgt_tool("od_profile_vbgt_polished_svubr", "od_rough");
        let features = make_od_corner_features();
        let corners = (UPLOADED_TURNING_CORNER_HOOKS.get().unwrap().sharp_external_corners)(&features);
        assert_eq!(corners.len(), 1);
        let native = tool.source.restore().unwrap();
        let nom = nominal_tool_geometry(native.as_object().unwrap());
        let poly: Vec<(f64, f64)> = nom["cutting_polygon_zr_mm"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| (p[0].as_f64().unwrap(), p[1].as_f64().unwrap()))
            .collect();
        let specs = corner_specs_for_tool(
            &corners,
            &poly,
            0.4,
            0.5,
            &tool.tool_id,
            nom["polygon_excess_mm"].as_f64().unwrap(),
        )
        .unwrap();
        let mut tools = IndexMap::new();
        tools.insert(tool.tool_id.clone(), tool);
        let options: JsonMap<String, Value> =
            serde_json::from_value(json!({"internal_corner_radius_max_mm": 0.5})).unwrap();
        let validated = validate_corner_specs(&features, &specs, &tools, &options);
        assert!(
            validated.is_ok(),
            "deduplicated standard ISO od_rough insert should pass corner allowance validation: {:?}",
            validated.err()
        );
    }

    #[test]
    fn corner_allowance_still_rejects_non_od_tool_role() {
        crate::init_runtime_hooks();
        let mut tool = make_vbgt_tool("od_profile_vbgt_polished_svubr", "od_rough");
        tool.role = Some("face".to_string());
        let features = make_od_corner_features();
        let corners = (UPLOADED_TURNING_CORNER_HOOKS.get().unwrap().sharp_external_corners)(&features);
        let native = tool.source.restore().unwrap();
        let nom = nominal_tool_geometry(native.as_object().unwrap());
        let poly: Vec<(f64, f64)> = nom["cutting_polygon_zr_mm"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| (p[0].as_f64().unwrap(), p[1].as_f64().unwrap()))
            .collect();
        let specs = corner_specs_for_tool(
            &corners,
            &poly,
            0.4,
            0.5,
            &tool.tool_id,
            nom["polygon_excess_mm"].as_f64().unwrap(),
        )
        .unwrap();
        let mut tools = IndexMap::new();
        tools.insert(tool.tool_id.clone(), tool);
        let options: JsonMap<String, Value> =
            serde_json::from_value(json!({"internal_corner_radius_max_mm": 0.5})).unwrap();
        let err = validate_corner_specs(&features, &specs, &tools, &options).unwrap_err();
        assert!(
            err.to_string()
                .contains("unchanged standard ISO finishing insert"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn corner_specs_skips_collinear_straight_join_but_rejects_hairpin_reversal() {
        let row: JsonMap<String, Value> = serde_json::from_value(json!({
            "assembly_id": "bore_ccmt06_d12",
            "role": "bore",
            "holder_sku": "S12M-SCLCR-06",
            "insert_code": "CCMT060204",
            "orientation": "right_hand",
            "nose_radius_mm": 0.4
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        let poly: Vec<(f64, f64)> = nom["cutting_polygon_zr_mm"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| (p[0].as_f64().unwrap(), p[1].as_f64().unwrap()))
            .collect();
        let excess = nom["polygon_excess_mm"].as_f64().unwrap();

        // Collinear straight join (angle ~180 deg, n . m > 0): PT-009010 Ø12 -> Ø12 split bore.
        let seg_a: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:8",
            "kind": "cylinder",
            "side": "id",
            "points_zr": [[-35.0, 6.0], [-25.0, 6.0]]
        }))
        .unwrap();
        let seg_b: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:10",
            "kind": "cylinder",
            "side": "id",
            "points_zr": [[-25.0, 6.0], [-10.0, 6.0]]
        }))
        .unwrap();
        let specs = corner_specs_for_tool(
            &[(seg_a.clone(), seg_b, (-25.0, 6.0))],
            &poly,
            0.4,
            0.4,
            "bore_ccmt06_d12",
            excess,
        )
        .expect("collinear 180-deg ID join must be skipped cleanly");
        assert!(specs.is_empty());

        // Hairpin reversal (0 deg fold-back, n . m < 0) must still fail closed with unresolved angle.
        let circle_poly: Vec<(f64, f64)> = (0..72)
            .map(|i| {
                let a = (i as f64) * 2.0 * PI / 72.0;
                (0.4 * a.cos(), 0.4 * a.sin())
            })
            .collect();
        let seg_rev: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:rev",
            "kind": "cylinder",
            "side": "id",
            "points_zr": [[-25.0, 6.0], [-35.0, 6.0]]
        }))
        .unwrap();
        let err = corner_specs_for_tool(
            &[(seg_a, seg_rev, (-25.0, 6.0))],
            &circle_poly,
            0.4,
            0.4,
            "bore_ccmt06_d12",
            1e-3,
        )
        .unwrap_err();
        assert!(
            err.message().contains("internal corner angle is unresolved"),
            "hairpin fold-back must remain unresolved, got: {}",
            err.message()
        );
    }

    #[test]
    fn pt010784_exact_0p20mm_step_with_r02_vbmt_passes_specs_validation_and_corner_region() {
        crate::init_runtime_hooks();
        let mut row: JsonMap<String, Value> = serde_json::from_value(json!({
            "assembly_id": "od_cat_svubr2525m16_vbmt160402_m",
            "role": "od_finish",
            "holder_sku": "SVUBR-2525M-16",
            "insert_code": "VBMT160402",
            "insert_grade": "ISO M",
            "orientation": "right_hand",
            "nose_radius_mm": 0.2,
            "kind": "nose"
        }))
        .unwrap();
        let nom = nominal_tool_geometry(&row);
        row.insert(
            "cutting_polygon".to_string(),
            nom.get("cutting_polygon_zr_mm").cloned().unwrap(),
        );
        row.insert("reference_point".to_string(), json!("nose_centre"));
        let tool = adapt_tool(&row, "test", "iso_nominal", None, None);

        // PT-010784 exact 0.20 mm OD step: Ø11.0 (R5.5) cylinder to Ø11.4 (R5.7) at Z = -12.0 mm.
        let cyl: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:5",
            "recognition": "recognized",
            "kind": "cylinder",
            "side": "od",
            "face_ids": [5],
            "points_zr": [[0.0, 5.5], [-12.0, 5.5]]
        }))
        .unwrap();
        let wall: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:6",
            "recognition": "recognized",
            "kind": "plane",
            "side": "radial_wall",
            "face_ids": [6],
            "points_zr": [[-12.0, 5.5], [-12.0, 5.7]]
        }))
        .unwrap();
        let features = vec![cyl, wall];
        let corners = (UPLOADED_TURNING_CORNER_HOOKS.get().unwrap().sharp_external_corners)(&features);
        assert_eq!(corners.len(), 1);

        let poly: Vec<(f64, f64)> = nom["cutting_polygon_zr_mm"]
            .as_array()
            .unwrap()
            .iter()
            .map(|p| (p[0].as_f64().unwrap(), p[1].as_f64().unwrap()))
            .collect();
        let excess = nom["polygon_excess_mm"].as_f64().unwrap();

        let specs = corner_specs_for_tool(&corners, &poly, 0.2, 0.4, &tool.tool_id, excess)
            .expect("exact 0.20 mm step must pass R0.2 VBMT without circumscribed-polygon overshoot");
        assert_eq!(specs.len(), 1);

        // Clamped foot[1] must stay bounded on the 0.20 mm wall at (-12.0, 5.7).
        let region = pts_zr(&specs[0], "region_polygon_zr");
        assert_eq!(region.len(), 4);
        assert!(
            dist2(region[3], (-12.0, 5.7)) <= 1e-9,
            "clamped wall foot must land on (-12.0, 5.7), got {:?}",
            region[3]
        );
        assert!(
            dist2(region[3], region[0]) <= 0.2 + 1e-9,
            "wall foot distance must not exceed 0.20 mm segment length"
        );

        let mut tools = IndexMap::new();
        tools.insert(tool.tool_id.clone(), tool.clone());
        let options: JsonMap<String, Value> =
            serde_json::from_value(json!({"internal_corner_radius_max_mm": 0.4})).unwrap();
        validate_corner_specs(&features, &specs, &tools, &options)
            .expect("validate_corner_specs must accept the clamped PT-010784 corner spec");

        // Verify corner_region succeeds cleanly against the actual revolved Ø11.0 -> Ø11.4 solid.
        let profile_pts = vec![
            (0.0, 0.0),
            (0.0, 5.5),
            (-12.0, 5.5),
            (-12.0, 5.7),
            (-20.0, 5.7),
            (-20.0, 0.0),
        ];
        let target_sec = face(&profile_pts).expect("target profile face");
        let target_shape = revolve_section(
            &target_sec,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.0, 1.0, 0.0),
        )
        .expect("revolve target shaft");
        let reg = corner_region(
            &target_shape,
            &specs[0],
            &tool,
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.0, 1.0, 0.0),
        )
        .expect("corner_region must succeed cleanly on PT-010784 0.20 mm step");
        assert!(
            !reg.IsNull(),
            "corner_region must return a valid non-null corner residual solid"
        );

        // Negative guard: a truly shorter 0.15 mm step (< R0.2) must still fail closed.
        let short_wall: JsonMap<String, Value> = serde_json::from_value(json!({
            "feature_id": "profile:section:0:6",
            "recognition": "recognized",
            "kind": "plane",
            "side": "radial_wall",
            "face_ids": [6],
            "points_zr": [[-12.0, 5.5], [-12.0, 5.65]]
        }))
        .unwrap();
        let short_features = vec![features[0].clone(), short_wall];
        let short_corners =
            (UPLOADED_TURNING_CORNER_HOOKS.get().unwrap().sharp_external_corners)(&short_features);
        let err = corner_specs_for_tool(&short_corners, &poly, 0.2, 0.4, &tool.tool_id, excess)
            .unwrap_err();
        assert!(
            err.message()
                .contains("insert nose radius does not fit the adjacent profile segment"),
            "0.15 mm step must still fail segment-fit check, got: {}",
            err.message()
        );
    }
}
