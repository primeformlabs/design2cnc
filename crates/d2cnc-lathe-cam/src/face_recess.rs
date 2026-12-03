//! Front-face recess walls that point to the spindle axis (d2o#674, docs/lathe-face-recess-reach.md).

use std::f64::consts::PI;

use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, Value};

use crate::cam_resources::finite_f64;
use crate::iso_tooling::decode_holder;
use crate::material_classes::materials_match;
use crate::tool_availability::tier_rank;

// Free space between the bar body and the part (engine choice, not a machine limit).
pub const BODY_CLEARANCE_MM: f64 = 0.2;
// The insert tip stands this far in front of the bar end face when no tool record states it.
pub const DEFAULT_INSERT_PROTRUSION_MM: f64 = 2.0;
// A face grooving holder without its shank place in the tool data.
pub const ASSUMED_SHANK_GAP_MM: f64 = 2.0;
pub const ASSUMED_SHANK_WIDTH_MM: f64 = 25.0;
pub const _SAMPLE_MM: f64 = 0.05;
pub const ROLE_ORDER: [&str; 2] = ["groove_face", "bore"];

fn val_f64(v: Option<&Value>) -> Option<f64> {
    let v = v?;
    if v.is_boolean() {
        return None;
    }
    let n = v
        .as_f64()
        .or_else(|| v.as_i64().map(|i| i as f64))
        .or_else(|| v.as_u64().map(|u| u as f64))?;
    if finite_f64(n) {
        Some(n)
    } else {
        None
    }
}

fn pts_zr(feature: &JsonMap<String, Value>) -> Vec<(f64, f64)> {
    feature
        .get("points_zr")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let arr = p.as_array()?;
            Some((val_f64(arr.first())?, val_f64(arr.get(1))?))
        })
        .collect()
}

fn dist2(a: (f64, f64), b: (f64, f64)) -> f64 {
    sc_py::py_hypot(a.0 - b.0, a.1 - b.1)
}

// py: lathe_cam/face_recess.py::_segments @ 5b9e36668097
pub fn _segments(features: &[JsonMap<String, Value>]) -> Vec<((f64, f64), (f64, f64))> {
    let mut pieces = Vec::new();
    for feature in features {
        let kind = feature
            .get("profile_kind")
            .and_then(Value::as_str)
            .unwrap_or("");
        if kind != "line" && kind != "arc" {
            continue;
        }
        let points = pts_zr(feature);
        for w in points.windows(2) {
            pieces.push((w[0], w[1]));
        }
    }
    pieces
}

// py: lathe_cam/face_recess.py::front_height @ 02c94abfccbe
pub fn front_height(pieces: &[((f64, f64), (f64, f64))], r: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for &((za, ra), (zb, rb)) in pieces {
        let lo = ra.min(rb);
        let hi = ra.max(rb);
        if r < lo - 1e-9 || r > hi + 1e-9 {
            continue;
        }
        let z = if (rb - ra).abs() < 1e-9 {
            za.max(zb)
        } else {
            za + (zb - za) * (r - ra) / (rb - ra)
        };
        best = Some(match best {
            None => z,
            Some(cur) => cur.max(z),
        });
    }
    best
}

// py: lathe_cam/face_recess.py::highest_in_band @ 63f20ecf582b
pub fn highest_in_band(
    pieces: &[((f64, f64), (f64, f64))],
    lo: f64,
    hi: f64,
) -> (Option<f64>, Option<f64>) {
    let steps = ((hi - lo) / _SAMPLE_MM) as i64;
    let mut radii: Vec<f64> = Vec::new();
    if steps >= 0 {
        for i in 0..=steps {
            radii.push(lo + (i as f64) * _SAMPLE_MM);
        }
    }
    radii.push(hi);
    for &(a, b) in pieces {
        if lo <= a.1 && a.1 <= hi {
            radii.push(a.1);
        }
        if lo <= b.1 && b.1 <= hi {
            radii.push(b.1);
        }
    }
    let mut best: (Option<f64>, Option<f64>) = (None, None);
    for r in radii {
        if let Some(z) = front_height(pieces, r) {
            if best.0.is_none_or(|bz| z > bz) {
                best = (Some(z), Some(r));
            }
        }
    }
    best
}

// py: lathe_cam/face_recess.py::axis_facing_walls @ 6f88ef9687a7
pub fn axis_facing_walls(
    corners: &[(JsonMap<String, Value>, JsonMap<String, Value>, (f64, f64))],
) -> Vec<(JsonMap<String, Value>, JsonMap<String, Value>, (f64, f64))> {
    let mut walls = Vec::new();
    for (floor, wall, point) in corners {
        let pts = pts_zr(wall);
        if pts.len() >= 2 && pts[1].0 > point.0 + 1e-7 {
            walls.push((floor.clone(), wall.clone(), *point));
        }
    }
    walls
}

// py: lathe_cam/face_recess.py::_arc_top @ bc1883b31295
pub fn _arc_top(feature: &JsonMap<String, Value>) -> Option<(f64, f64)> {
    if feature.get("profile_kind").and_then(Value::as_str) != Some("arc") {
        return None;
    }
    let centre_arr = feature.get("center_zr_mm")?.as_array()?;
    if centre_arr.len() < 2 {
        return None;
    }
    let centre = (val_f64(centre_arr.first())?, val_f64(centre_arr.get(1))?);
    let sweep = val_f64(feature.get("sweep_rad"))?;
    let pts = pts_zr(feature);
    let first = *pts.first()?;
    let radius = dist2(first, centre);
    let start = (first.1 - centre.1).atan2(first.0 - centre.0);
    // The top is the direction +Z, angle 0 in (Z, R).
    let turn = if sweep > 0.0 {
        (-start).rem_euclid(2.0 * PI)
    } else {
        start.rem_euclid(2.0 * PI)
    };
    if turn <= sweep.abs() + 1e-12 {
        Some((centre.0 + radius, centre.1))
    } else {
        None
    }
}

// py: lathe_cam/face_recess.py::_top @ f1643ca65f36
pub fn _top(feature: &JsonMap<String, Value>) -> (f64, f64) {
    let exact = _arc_top(feature);
    let pts = pts_zr(feature);
    let mut sampled = pts[0];
    for &p in &pts[1..] {
        if p.0 > sampled.0 {
            sampled = p;
        }
    }
    if let Some(ex) = exact {
        if ex.0 >= sampled.0 {
            return ex;
        }
    }
    sampled
}

// py: lathe_cam/face_recess.py::recess @ 5a0f9329721a
pub fn recess(
    features: &[JsonMap<String, Value>],
    floor: &JsonMap<String, Value>,
    wall: &JsonMap<String, Value>,
    point: (f64, f64),
) -> JsonMap<String, Value> {
    let floor_pts = pts_zr(floor);
    let start = floor_pts[0];
    let inner = features.iter().find(|f| {
        let k = f.get("profile_kind").and_then(Value::as_str).unwrap_or("");
        if k != "line" && k != "arc" {
            return false;
        }
        let pts = pts_zr(f);
        pts.last().is_some_and(|&last| dist2(last, start) < 1e-7)
    });
    let mut rising = vec![point];
    let wall_pts = pts_zr(wall);
    for &p in wall_pts.iter().skip(1) {
        if p.0 < rising.last().unwrap().0 - 1e-9 {
            break;
        }
        rising.push(p);
    }
    if let Some(crest) = _arc_top(wall) {
        if crest.0 > rising.last().unwrap().0 {
            rising.push(crest);
        }
    }
    let inner_top = inner.map_or(start.0, |f| _top(f).0);
    let wall_top = *rising.last().unwrap();
    let top = wall_top.0.min(inner_top);

    let mut path: Vec<Value> = Vec::with_capacity(rising.len() + 1);
    path.push(serde_json::json!([start.0, start.1]));
    for p in &rising {
        path.push(serde_json::json!([p.0, p.1]));
    }
    let mut out = JsonMap::new();
    out.insert("floor_z_mm".to_string(), serde_json::json!(point.0));
    out.insert(
        "r_in_mm".to_string(),
        serde_json::json!(start.1.min(point.1)),
    );
    out.insert("r_out_mm".to_string(), serde_json::json!(point.1));
    out.insert(
        "wall_top_zr_mm".to_string(),
        serde_json::json!([wall_top.0, wall_top.1]),
    );
    out.insert("depth_mm".to_string(), serde_json::json!(top - point.0));
    out.insert(
        "width_mm".to_string(),
        serde_json::json!((point.1 - start.1).abs()),
    );
    out.insert("path_zr_mm".to_string(), Value::Array(path));
    out.insert(
        "feature_ids".to_string(),
        Value::Array(vec![
            floor.get("feature_id").cloned().unwrap_or(Value::Null),
            wall.get("feature_id").cloned().unwrap_or(Value::Null),
        ]),
    );
    out
}

// py: lathe_cam/face_recess.py::face_groove_fit @ 5f5310a97b70
pub fn face_groove_fit(
    rec: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
    allowance: f64,
) -> (Option<&'static str>, JsonMap<String, Value>) {
    let width = val_f64(row.get("groove_width_mm"));
    let depth = val_f64(row.get("max_groove_depth_mm"));
    let dmin = val_f64(row.get("first_cut_diameter_min_mm"));
    let dmax = val_f64(row.get("first_cut_diameter_max_mm"));
    let nose = val_f64(row.get("nose_radius_mm")).unwrap_or(0.0);
    let rec_w = val_f64(rec.get("width_mm")).unwrap_or(0.0);
    let rec_d = val_f64(rec.get("depth_mm")).unwrap_or(0.0);
    let rec_rout = val_f64(rec.get("r_out_mm")).unwrap_or(0.0);

    let mut values = JsonMap::new();
    values.insert(
        "groove_width_mm".to_string(),
        row.get("groove_width_mm").cloned().unwrap_or(Value::Null),
    );
    values.insert(
        "max_groove_depth_mm".to_string(),
        row.get("max_groove_depth_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    values.insert(
        "first_cut_diameter_min_mm".to_string(),
        row.get("first_cut_diameter_min_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    values.insert(
        "first_cut_diameter_max_mm".to_string(),
        row.get("first_cut_diameter_max_mm")
            .cloned()
            .unwrap_or(Value::Null),
    );
    values.insert("nose_radius_mm".to_string(), serde_json::json!(nose));
    values.insert(
        "recess_width_mm".to_string(),
        serde_json::json!(py_round(rec_w, 3)),
    );
    values.insert(
        "recess_depth_mm".to_string(),
        serde_json::json!(py_round(rec_d, 3)),
    );
    values.insert(
        "first_cut_diameter_mm".to_string(),
        serde_json::json!(py_round(2.0 * rec_rout, 3)),
    );
    values.insert(
        "allowance_radius_mm".to_string(),
        serde_json::json!(allowance),
    );

    let (Some(w), Some(d), Some(dlo), Some(dhi)) = (width, depth, dmin, dmax) else {
        return (Some("tool_numbers_missing"), values);
    };
    if w > rec_w + 1e-9 {
        return (Some("blade_wider_than_recess"), values);
    }
    if d < rec_d - 1e-9 {
        return (Some("recess_deeper_than_blade"), values);
    }
    let first_cut_d = 2.0 * rec_rout;
    if !(dlo - 1e-9 <= first_cut_d && first_cut_d <= dhi + 1e-9) {
        return (Some("diameter_outside_blade_range"), values);
    }
    if nose > allowance + 1e-9 {
        return (Some("blade_corner_radius_too_large"), values);
    }
    (None, values)
}

// py: lathe_cam/face_recess.py::bar_numbers @ fa6ba606473c
pub fn bar_numbers(row: &JsonMap<String, Value>) -> JsonMap<String, Value> {
    let shank_val = match row.get("bar_od_mm") {
        Some(v) if !v.is_null() && val_f64(Some(v)).is_none_or(|x| x != 0.0) => v.clone(),
        _ => row.get("shank_mm").cloned().unwrap_or(Value::Null),
    };
    let shank = val_f64(Some(&shank_val));
    let mut f = val_f64(row.get("f_mm"));
    let mut f_source: Option<String> = if f.is_some() {
        Some(
            row.get("f_source")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("tool_record")
                .to_string(),
        )
    } else {
        None
    };
    if f.is_none() {
        if let Some(sku) = row
            .get("holder_sku")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
        {
            let decoded = decode_holder(Some(sku));
            f = val_f64(decoded.get("f_mm"));
            f_source = if f.is_some() {
                Some("iso_6261_table".to_string())
            } else {
                None
            };
        }
    }
    if f.is_none() {
        if let Some(sh) = shank {
            let synthetic = format!("S{:02}K-SCLCR-06", sh as i64);
            let decoded = decode_holder(Some(&synthetic));
            f = val_f64(decoded.get("f_mm"));
            f_source = if f.is_some() {
                Some("iso_6261_table_by_shank".to_string())
            } else {
                None
            };
        }
    }
    let mut protrusion = val_f64(row.get("insert_protrusion_mm"));
    let mut protrusion_source = row
        .get("insert_protrusion_source")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or("tool_record")
        .to_string();
    if protrusion.is_none() {
        protrusion = Some(DEFAULT_INSERT_PROTRUSION_MM);
        protrusion_source = "assumed_default".to_string();
    }
    let mut out = JsonMap::new();
    out.insert("shank_diameter_mm".to_string(), shank_val);
    out.insert(
        "f_mm".to_string(),
        f.map(|v| serde_json::json!(v)).unwrap_or(Value::Null),
    );
    out.insert(
        "f_source".to_string(),
        f_source.map(Value::String).unwrap_or(Value::Null),
    );
    out.insert(
        "insert_protrusion_mm".to_string(),
        protrusion
            .map(|v| serde_json::json!(v))
            .unwrap_or(Value::Null),
    );
    out.insert(
        "insert_protrusion_source".to_string(),
        Value::String(protrusion_source),
    );
    out.insert(
        "nose_radius_mm".to_string(),
        row.get("nose_radius_mm").cloned().unwrap_or(Value::Null),
    );
    out
}

// py: lathe_cam/face_recess.py::bar_fit @ 9beae4c0382b
pub fn bar_fit(
    rec: &JsonMap<String, Value>,
    pieces: &[((f64, f64), (f64, f64))],
    row: &JsonMap<String, Value>,
    allowance: f64,
    clearance: f64,
) -> (Option<&'static str>, JsonMap<String, Value>) {
    let numbers = bar_numbers(row);
    let shank = val_f64(numbers.get("shank_diameter_mm"));
    let f = val_f64(numbers.get("f_mm"));
    let protrusion =
        val_f64(numbers.get("insert_protrusion_mm")).unwrap_or(DEFAULT_INSERT_PROTRUSION_MM);
    let nose = val_f64(numbers.get("nose_radius_mm")).unwrap_or(0.0);

    let mut values = numbers;
    values.insert(
        "allowance_radius_mm".to_string(),
        serde_json::json!(allowance),
    );
    values.insert(
        "body_clearance_mm".to_string(),
        serde_json::json!(clearance),
    );

    let (Some(sh), Some(fv)) = (shank.filter(|&v| v > 0.0), f.filter(|&v| v > 0.0)) else {
        return (Some("tool_numbers_missing"), values);
    };
    if nose > allowance + 1e-9 {
        return (Some("insert_nose_radius_too_large"), values);
    }
    let mut needed = 0.0_f64;
    let mut worst: Option<JsonMap<String, Value>> = None;
    if let Some(path) = rec.get("path_zr_mm").and_then(Value::as_array) {
        for p_val in path {
            let Some(arr) = p_val.as_array() else {
                continue;
            };
            let (Some(z), Some(r)) = (val_f64(arr.first()), val_f64(arr.get(1))) else {
                continue;
            };
            let axis = r - fv;
            let lo = (axis - sh / 2.0).max(0.0);
            let hi = axis + sh / 2.0;
            let (Some(top), Some(at)) = highest_in_band(pieces, lo, hi) else {
                continue;
            };
            let need = top - z + clearance;
            if need > needed {
                needed = need;
                let mut w = JsonMap::new();
                w.insert(
                    "tip_zr_mm".to_string(),
                    serde_json::json!([py_round(z, 4), py_round(r, 4)]),
                );
                w.insert(
                    "body_r_mm".to_string(),
                    serde_json::json!([py_round(lo, 3), py_round(hi, 3)]),
                );
                w.insert("part_z_mm".to_string(), serde_json::json!(py_round(top, 4)));
                w.insert("part_r_mm".to_string(), serde_json::json!(py_round(at, 4)));
                worst = Some(w);
            }
        }
    }
    values.insert(
        "required_insert_protrusion_mm".to_string(),
        serde_json::json!(py_round(needed, 3)),
    );
    values.insert(
        "worst_position".to_string(),
        worst.map(Value::Object).unwrap_or(Value::Null),
    );
    if needed > protrusion + 1e-9 {
        return (Some("bar_body_hits_part"), values);
    }
    (None, values)
}

// py: lathe_cam/face_recess.py::_ownership_rank @ 09254af51eb6
pub fn _ownership_rank(row: &JsonMap<String, Value>) -> i64 {
    let tier = tier_rank(Some(row));
    if tier != 0 {
        return tier;
    }
    if row.get("stocked").and_then(Value::as_bool) == Some(false)
        || row.get("source").and_then(Value::as_str) == Some("standard catalogue")
    {
        3
    } else {
        1
    }
}

// py: lathe_cam/face_recess.py::choose_recess_tool @ 6598ee5df702
pub fn choose_recess_tool(
    rec: &JsonMap<String, Value>,
    features: &[JsonMap<String, Value>],
    rows: &[JsonMap<String, Value>],
    material: &Value,
    allowance: f64,
) -> (Option<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let pieces = _segments(features);
    let eligible: Vec<&JsonMap<String, Value>> = rows
        .iter()
        .filter(|r| {
            r.get("role")
                .and_then(Value::as_str)
                .is_some_and(|role| ROLE_ORDER.contains(&role))
        })
        .collect();
    let candidates = py_sorted_by_key(
        eligible,
        |r| {
            let role = r.get("role").and_then(Value::as_str).unwrap_or("");
            let role_idx = ROLE_ORDER
                .iter()
                .position(|&x| x == role)
                .unwrap_or(ROLE_ORDER.len());
            (_ownership_rank(r), role_idx)
        },
        false,
    );
    let mut attempts: Vec<JsonMap<String, Value>> = Vec::new();
    for row in candidates {
        let aid = row.get("assembly_id").cloned().unwrap_or(Value::Null);
        let role_str = row.get("role").and_then(Value::as_str).unwrap_or("");
        let owned = _ownership_rank(row) == 1;
        let mut entry = JsonMap::new();
        entry.insert("assembly_id".to_string(), aid);
        entry.insert("role".to_string(), Value::String(role_str.to_string()));
        entry.insert("owned".to_string(), Value::Bool(owned));
        if !materials_match(row, material) {
            entry.insert("fits".to_string(), Value::Bool(false));
            entry.insert(
                "reason".to_string(),
                Value::String("material_not_supported".to_string()),
            );
            entry.insert("values".to_string(), Value::Object(JsonMap::new()));
            attempts.push(entry);
            continue;
        }
        let (reason, values) = if role_str == "groove_face" {
            face_groove_fit(rec, row, allowance)
        } else {
            bar_fit(rec, &pieces, row, allowance, BODY_CLEARANCE_MM)
        };
        entry.insert("fits".to_string(), Value::Bool(reason.is_none()));
        entry.insert(
            "reason".to_string(),
            reason
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        entry.insert("values".to_string(), Value::Object(values));
        attempts.push(entry);
        if reason.is_none() {
            let chosen = attempts.last().cloned();
            return (chosen, attempts);
        }
    }
    (None, attempts)
}

// py: lathe_cam/face_recess.py::_od_radius @ 136abbd26e12
pub fn _od_radius(features: &[JsonMap<String, Value>], lo: f64, hi: f64) -> f64 {
    let mut best = 0.0_f64;
    for feature in features {
        let side = feature.get("side").and_then(Value::as_str).unwrap_or("");
        if side != "od" && side != "radial_wall" {
            continue;
        }
        let pts = pts_zr(feature);
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let z0 = a.0.min(b.0);
            let z1 = a.0.max(b.0);
            if z1 <= lo + 1e-7 || z0 > hi + 1e-7 {
                continue;
            }
            let va = if lo < a.0 && a.0 <= hi + 1e-7 {
                a.1
            } else {
                0.0
            };
            let vb = if lo < b.0 && b.0 <= hi + 1e-7 {
                b.1
            } else {
                0.0
            };
            let vc = if z0 <= lo + 1e-7 && z1 > lo {
                a.1.min(b.1)
            } else {
                0.0
            };
            best = best.max(va).max(vb).max(vc);
        }
    }
    best
}

// py: lathe_cam/face_recess.py::_ring_span @ 0e37879c3ad4
pub fn _ring_span(
    features: &[JsonMap<String, Value>],
    groove: &JsonMap<String, Value>,
    diameter: f64,
) -> Option<(f64, f64)> {
    let gz0 = val_f64(groove.get("z0_mm"))?;
    let gz1 = val_f64(groove.get("z1_mm"))?;
    let lo = gz0.min(gz1);
    let hi = gz0.max(gz1);
    let mut span: Option<(f64, f64)> = None;
    for feature in features {
        if feature.get("side").and_then(Value::as_str) != Some("id") {
            continue;
        }
        let pts = pts_zr(feature);
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let z0 = lo.max(a.0.min(b.0));
            let z1 = hi.min(a.0.max(b.0));
            if z1 - z0 > 1e-6 && (2.0 * a.1.min(b.1) - diameter).abs() < 1e-6 {
                span = Some(match span {
                    None => (z0, z1),
                    Some((s0, s1)) => (s0.min(z0), s1.max(z1)),
                });
            }
        }
    }
    span
}

// py: lathe_cam/face_recess.py::shank_place @ 8f2320e3d206
pub fn shank_place(
    row: &JsonMap<String, Value>,
    depth: Option<f64>,
) -> (f64, f64, IndexMap<String, f64>) {
    let mut assumed: IndexMap<String, f64> = IndexMap::new();
    let shank = match val_f64(row.get("tip_to_shank_mm")) {
        Some(v) => v,
        None => {
            let eff_depth = depth
                .filter(|&d| finite_f64(d))
                .or_else(|| val_f64(row.get("max_groove_depth_mm")));
            let v = eff_depth.unwrap_or(3.0) + ASSUMED_SHANK_GAP_MM;
            assumed.insert("tip_to_shank_mm".to_string(), v);
            v
        }
    };
    let width = match val_f64(row.get("shank_width_mm")) {
        Some(v) => v,
        None => {
            let v = ASSUMED_SHANK_WIDTH_MM;
            assumed.insert("shank_width_mm".to_string(), v);
            v
        }
    };
    (shank, width, assumed)
}

// py: lathe_cam/face_recess.py::overhang_access @ 15198936486d
pub fn overhang_access(
    features: &[JsonMap<String, Value>],
    groove: &JsonMap<String, Value>,
    overhang: (f64, f64),
    rows: &[JsonMap<String, Value>],
    material: &Value,
) -> Option<(
    JsonMap<String, Value>,
    Vec<JsonMap<String, Value>>,
    Option<(JsonMap<String, Value>, f64)>,
)> {
    let gz0 = val_f64(groove.get("z0_mm"))?;
    let gz1 = val_f64(groove.get("z1_mm"))?;
    let lo = gz0.min(gz1);
    let span = _ring_span(features, groove, overhang.0)?;
    if (span.0 - lo).abs() > 1e-6 {
        return None;
    }
    let floor = val_f64(groove.get("radius_mm"))?;
    let ring = overhang.0 / 2.0;
    let top = span.1;
    let mut values = JsonMap::new();
    values.insert("pocket_floor_z_mm".to_string(), serde_json::json!(lo));
    values.insert(
        "pocket_depth_mm".to_string(),
        serde_json::json!(py_round(top - lo, 4)),
    );
    values.insert(
        "pocket_inner_diameter_mm".to_string(),
        serde_json::json!(2.0 * floor),
    );
    values.insert(
        "pocket_outer_diameter_mm".to_string(),
        serde_json::json!(2.0 * ring),
    );

    let mut attempts: Vec<JsonMap<String, Value>> = Vec::new();
    let mut best: Option<(JsonMap<String, Value>, f64)> = None;
    let mut best_assumed = false;

    for row in rows {
        if row.get("role").and_then(Value::as_str) != Some("groove_face") {
            continue;
        }
        let aid = row.get("assembly_id").cloned().unwrap_or(Value::Null);
        let holder_sku = row.get("holder_sku").cloned().unwrap_or(Value::Null);
        let (shank, width, assumed) = shank_place(row, None);
        if !materials_match(row, material) {
            let mut att = JsonMap::new();
            att.insert("assembly_id".to_string(), aid);
            att.insert("holder_sku".to_string(), holder_sku);
            att.insert(
                "reason".to_string(),
                Value::String("material_not_supported".to_string()),
            );
            attempts.push(att);
            continue;
        }
        let inner = floor.max(_od_radius(features, top, lo + shank + width));
        let mut rec = JsonMap::new();
        rec.insert("width_mm".to_string(), serde_json::json!(ring - inner));
        rec.insert("depth_mm".to_string(), serde_json::json!(top - lo));
        rec.insert("r_out_mm".to_string(), serde_json::json!(ring));
        let (mut reason, mut numbers) = face_groove_fit(&rec, row, 0.0);
        if reason == Some("blade_corner_radius_too_large") {
            reason = None;
        }
        for (k, v) in &assumed {
            numbers.insert(format!("assumed_{k}"), serde_json::json!(v));
        }
        let mut att = JsonMap::new();
        att.insert("assembly_id".to_string(), aid);
        att.insert("holder_sku".to_string(), holder_sku);
        att.insert(
            "reason".to_string(),
            reason
                .map(|s| Value::String(s.to_string()))
                .unwrap_or(Value::Null),
        );
        att.insert(
            "reach_inner_diameter_mm".to_string(),
            serde_json::json!(py_round(2.0 * inner, 4)),
        );
        att.insert("values".to_string(), Value::Object(numbers));
        attempts.push(att);
        // A tool with its shank place in the tool data comes before one with an assumed place (#320).
        let is_assumed = !assumed.is_empty();
        if reason.is_none()
            && best
                .as_ref()
                .is_none_or(|(_, bi)| (is_assumed, inner) < (best_assumed, *bi))
        {
            best = Some((row.clone(), inner));
            best_assumed = is_assumed;
        }
    }
    if let Some((ref best_row, best_inner)) = best {
        values.insert(
            "face_tool".to_string(),
            best_row.get("assembly_id").cloned().unwrap_or(Value::Null),
        );
        values.insert(
            "face_tool_holder".to_string(),
            best_row.get("holder_sku").cloned().unwrap_or(Value::Null),
        );
        values.insert(
            "reach_inner_diameter_mm".to_string(),
            serde_json::json!(py_round(2.0 * best_inner, 4)),
        );
    }
    Some((values, attempts, best))
}

// py: lathe_cam/face_recess.py::face_pocket_fit @ 422bee4212bd
pub fn face_pocket_fit(
    features: &[JsonMap<String, Value>],
    pocket: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
) -> (Option<&'static str>, JsonMap<String, Value>) {
    let r_in = val_f64(pocket.get("r_in_mm")).unwrap_or(0.0);
    let r_out = val_f64(pocket.get("r_out_mm")).unwrap_or(0.0);
    let depth = val_f64(pocket.get("depth_mm")).unwrap_or(0.0);
    let z0 = val_f64(pocket.get("z0_mm")).unwrap_or(0.0);
    let z1 = val_f64(pocket.get("z1_mm")).unwrap_or(0.0);

    let mut rec = JsonMap::new();
    rec.insert("width_mm".to_string(), serde_json::json!(r_out - r_in));
    rec.insert("depth_mm".to_string(), serde_json::json!(depth));
    rec.insert("r_out_mm".to_string(), serde_json::json!(r_out));
    let (mut reason, mut values) = face_groove_fit(&rec, row, 0.0);
    if reason == Some("blade_corner_radius_too_large") {
        reason = None;
    }
    let (shank, width, assumed) = shank_place(row, None);
    for (k, v) in assumed {
        values.insert(format!("assumed_{k}"), serde_json::json!(v));
    }
    if reason.is_none() {
        let above = _od_radius(features, z1.max(z0 + shank), z0 + shank + width);
        values.insert(
            "part_radius_above_mm".to_string(),
            serde_json::json!(py_round(above, 4)),
        );
        if above > r_in + 1e-6 {
            reason = Some("tool_body_meets_part");
        }
    }
    (reason, values)
}
