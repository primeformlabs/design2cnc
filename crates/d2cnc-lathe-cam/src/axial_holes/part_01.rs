// Part 01 of lathe_cam/axial_holes.py (33 functions)

use std::collections::BTreeSet;

use sc_py::{py_round, py_sorted_by_key, IndexMap, JsonMap, PyFloat, ScError, ScResult, Value};

use crate::cam_resources::finite;
use crate::drill_cycles::morse_fit;
use crate::groove_fit::standards;
use crate::holding::holding_purchase;
use crate::procurable_tools::tool_rows;
use crate::tool_availability::{job_cost, purchase_cost, tier_rank};
use crate::turning_features::CENTRE_SEAT_TOL_MM;

use super::part_02::HoleSelectionResult;
use super::part_03::{_flat_walls, pilot_fits_envelope};
use super::{
    _point_end, candidates_hook, dist2, feature_id_str, fmt_g, openings_vec, opt_f64,
    parse_poly_pairs, point_matches, points_zr, q_f64, q_val, req_f64, source_edges_vec,
    unique_ids, val_is_truthy, HolePlanningError, BORING_ALLOWANCE_MM, BREAK_THROUGH_MM,
    CENTRE_PILOT_MATCH_MM, FLAT_FINISH_STOCK_MM, MIN_SPOT_DEPTH_MM, POINT_LENGTH_MATCH_MM,
    REAMING_ALLOWANCE_MM, SPOT_ENTRY_CLEARANCE_MM,
};

pub type StepFlatToolEntry = (
    JsonMap<String, Value>,
    f64,
    f64,
    JsonMap<String, Value>,
    Option<(JsonMap<String, Value>, f64)>,
);

fn parse_sleeve_spec(text: &str) -> Option<(f64, f64)> {
    let rest = text.strip_suffix(" mm straight reduction sleeve")?;
    let (a, b) = rest.split_once(" to ")?;
    let is_num = |s: &str| {
        if s.is_empty() {
            return false;
        }
        let mut parts = s.split('.');
        let int_part = parts.next().unwrap_or("");
        let frac_part = parts.next();
        if parts.next().is_some() {
            return false;
        }
        !int_part.is_empty()
            && int_part.chars().all(|c| c.is_ascii_digit())
            && frac_part.is_none_or(|f| !f.is_empty() && f.chars().all(|c| c.is_ascii_digit()))
    };
    if !is_num(a) || !is_num(b) {
        return None;
    }
    Some((a.parse::<f64>().ok()?, b.parse::<f64>().ok()?))
}

impl HolePlanningError {
    // py: lathe_cam/axial_holes.py::HolePlanningError.__init__ @ 90a753b6186d
    pub fn __init__(blockers: Vec<JsonMap<String, Value>>) -> Self {
        let message = blockers
            .first()
            .and_then(|b| b.get("message"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        Self { blockers, message }
    }
}

// py: lathe_cam/axial_holes.py::axial_profile_blockers @ 8df335b0a727
pub fn axial_profile_blockers(features: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    // Require recovered hole boundaries before selecting or planning tools.
    let bores: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "centre_hole")
            )
        })
        .collect();
    let inner: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("side").and_then(Value::as_str) == Some("id"))
        .collect();
    if !inner.is_empty() && bores.is_empty() {
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("hole_profile_incomplete".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(
                "The internal profile has no recognized axial bore. The engine cannot establish drill or bar access."
                    .to_string(),
            ),
        );
        blocker.insert(
            "feature_ids".to_string(),
            Value::Array(
                inner
                    .iter()
                    .map(|f| Value::String(feature_id_str(f)))
                    .collect(),
            ),
        );
        return vec![blocker];
    }
    if bores.is_empty() {
        return Vec::new();
    }
    let blind: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .copied()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && f.get("topology").and_then(Value::as_str) == Some("blind")
                && openings_vec(f).contains(&1)
        })
        .collect();
    if !blind.is_empty() {
        let lo = blind
            .iter()
            .filter_map(|f| opt_f64(f.get("z0_mm")))
            .reduce(f64::min);
        let corners: Vec<&JsonMap<String, Value>> = features
            .iter()
            .filter(|f| {
                f.get("kind").and_then(Value::as_str) == Some("fillet")
                    && f.get("side").and_then(Value::as_str) == Some("id")
                    && opt_f64(f.get("radius_mm")).is_some_and(|r| r > 0.0)
                    && lo.is_some_and(|lo_z| {
                        let rad = opt_f64(f.get("radius_mm")).unwrap();
                        f.get("points_zr")
                            .and_then(Value::as_array)
                            .is_some_and(|pts| {
                                pts.iter().any(|p| {
                                    p.as_array().is_some_and(|pair| {
                                        pair.len() == 2
                                            && opt_f64(pair.first())
                                                .is_some_and(|z| (z - lo_z).abs() <= rad + 1e-7)
                                    })
                                })
                            })
                    })
            })
            .collect();
        if !corners.is_empty() {
            // The values name the limit (#320): the corner radius, the bore and the flat-bottom tool corner (sharp).
            let radius = corners
                .iter()
                .filter_map(|f| opt_f64(f.get("radius_mm")))
                .reduce(f64::max)
                .unwrap_or(0.0);
            let mut radii: Vec<f64> = Vec::new();
            for f in &corners {
                if let Some(pts) = f.get("points_zr").and_then(Value::as_array) {
                    for p in pts {
                        if let Some(pair) = p.as_array() {
                            if pair.len() == 2 {
                                if let Some(r) = opt_f64(pair.get(1)) {
                                    radii.push(r);
                                }
                            }
                        }
                    }
                }
            }
            let mut values = JsonMap::new();
            values.insert("corner_radius_mm".to_string(), Value::from(radius));
            values.insert("flat_bottom_tool_corner_mm".to_string(), Value::from(0.0));
            let mut message = format!(
                "The blind-bottom corner radius R{} exceeds the flat-bottom tool corner. The corner needs a qualified finishing tool.",
                fmt_g(radius)
            );
            let min_rad = radii.iter().copied().reduce(f64::min);
            if let Some(min_r) = min_rad {
                if min_r < 1e-3 {
                    // The corner starts on the axis: a spherical bottom of diameter 2R. A boring bar body meets the
                    // opposite wall before its tip reaches the centre; a ball-nose tool must enter the bore above it.
                    let ids: BTreeSet<String> = corners.iter().map(|f| feature_id_str(f)).collect();
                    let lo_z = lo.unwrap();
                    let mut entry: Option<f64> = None;
                    for f in &inner {
                        if ids.contains(&feature_id_str(f)) {
                            continue;
                        }
                        if let Some(pts) = f.get("points_zr").and_then(Value::as_array) {
                            for p in pts {
                                if let Some(pair) = p.as_array() {
                                    if pair.len() == 2 {
                                        if let (Some(z), Some(r)) =
                                            (opt_f64(pair.first()), opt_f64(pair.get(1)))
                                        {
                                            if z > lo_z + radius && r > 1e-3 {
                                                entry = Some(match entry {
                                                    Some(cur) => cur.min(r),
                                                    None => r,
                                                });
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    values.insert("bore_diameter_mm".to_string(), Value::from(2.0 * radius));
                    values.insert(
                        "ball_tool_diameter_mm".to_string(),
                        Value::from(2.0 * radius),
                    );
                    message = format!(
                        "The bottom of the blind bore is a sphere of {} mm diameter (R{}). A boring bar cannot reach its centre, and it needs a ball-nose tool of {} mm on the spindle axis",
                        fmt_g(2.0 * radius),
                        fmt_g(radius),
                        fmt_g(2.0 * radius)
                    );
                    if let Some(e) = entry {
                        if 2.0 * e < 2.0 * radius - 1e-6 {
                            values.insert("entry_diameter_mm".to_string(), Value::from(2.0 * e));
                            message.push_str(&format!(
                                ", which cannot pass the {} mm entry bore.",
                                fmt_g(2.0 * e)
                            ));
                        } else {
                            message.push_str(", which the engine does not plan.");
                        }
                    } else {
                        message.push_str(", which the engine does not plan.");
                    }
                }
            }
            let mut blocker = JsonMap::new();
            blocker.insert(
                "code".to_string(),
                Value::String("flat_bottom_tool_corner_unsupported".to_string()),
            );
            blocker.insert("message".to_string(), Value::String(message));
            blocker.insert("values".to_string(), Value::Object(values));
            blocker.insert(
                "feature_ids".to_string(),
                Value::Array(
                    corners
                        .iter()
                        .map(|f| Value::String(feature_id_str(f)))
                        .collect(),
                ),
            );
            return vec![blocker];
        }
    }
    let boundaries: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            let kind = f.get("kind").and_then(Value::as_str);
            let side = f.get("side").and_then(Value::as_str);
            matches!(kind, Some("bore" | "centre_hole"))
                || (kind != Some("groove") && matches!(side, Some("id" | "radial_wall")))
        })
        .collect();
    let mut incomplete: Vec<Value> = Vec::new();
    for feature in boundaries {
        let points = feature
            .get("points_zr")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        let mut valid = points.len() >= 2
            && points.iter().all(|p| {
                p.as_array()
                    .is_some_and(|pair| pair.len() == 2 && pair.iter().all(finite))
            });
        if matches!(
            feature.get("kind").and_then(Value::as_str),
            Some("bore" | "centre_hole")
        ) {
            let vals = [
                feature.get("z0_mm"),
                feature.get("z1_mm"),
                feature.get("diameter_min_mm"),
                feature.get("diameter_max_mm"),
            ];
            if valid && vals.iter().all(|v| v.is_some_and(finite)) {
                let v0 = opt_f64(vals[0]).unwrap();
                let v1 = opt_f64(vals[1]).unwrap();
                let v2 = opt_f64(vals[2]).unwrap();
                let v3 = opt_f64(vals[3]).unwrap();
                valid = v0 < v1 && 0.0 <= v2 && v2 <= v3 && v3 > 0.0;
            } else {
                valid = false;
            }
        }
        if !valid {
            incomplete.push(Value::String(feature_id_str(feature)));
        }
    }
    if incomplete.is_empty() {
        Vec::new()
    } else {
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("hole_profile_incomplete".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(
                "The axial hole has an incomplete section boundary. The engine needs its Z and radius points before tool selection."
                    .to_string(),
            ),
        );
        blocker.insert("feature_ids".to_string(), Value::Array(incomplete));
        vec![blocker]
    }
}

// py: lathe_cam/axial_holes.py::_access_radius @ a49d7a8aacbc
pub fn _access_radius(bores: &[JsonMap<String, Value>], depth_z: f64) -> Option<f64> {
    // Minimum radius along the source route above a cutting depth.
    // Ignore a deeper edge that only touches the depth plane. Include chamfers
    // and tapers, and interpolate an edge that crosses that plane.
    let mut radii: Vec<f64> = Vec::new();
    for bore in bores {
        let pts = points_zr(bore);
        for pair in pts.windows(2) {
            let (low, high) = if pair[0].0 <= pair[1].0 {
                (pair[0], pair[1])
            } else {
                (pair[1], pair[0])
            };
            if high.0 <= depth_z + 1e-7 {
                continue;
            }
            if high.0 - low.0 < 1e-10 {
                radii.push(low.1);
                radii.push(high.1);
                continue;
            }
            let z = depth_z.max(low.0);
            let radius = low.1 + (high.1 - low.1) * (z - low.0) / (high.0 - low.0);
            radii.push(radius);
            radii.push(high.1);
        }
    }
    radii.into_iter().reduce(f64::min)
}

// py: lathe_cam/axial_holes.py::internal_walls @ f5ea6666be7e
pub fn internal_walls(features: &[JsonMap<String, Value>]) -> BTreeSet<String> {
    // A bore wall connects the endpoints of adjacent ID boundaries.
    // An OD shoulder cannot become internal because another bore is wider.
    // Bore recognition rows also supply endpoints for standalone callers.
    let mut endpoints: Vec<(f64, f64)> = Vec::new();
    for feature in features {
        let points = points_zr(feature);
        if feature.get("side").and_then(Value::as_str) == Some("id")
            && feature.get("kind").and_then(Value::as_str) != Some("groove")
            && points.len() >= 2
        {
            endpoints.push(points[0]);
            endpoints.push(*points.last().unwrap());
        }
    }
    let adjacent_id = |point: (f64, f64)| -> bool {
        endpoints
            .iter()
            .any(|end| (point.0 - end.0).abs() <= 1e-7 && (point.1 - end.1).abs() <= 1e-7)
    };
    let mut out: BTreeSet<String> = BTreeSet::new();
    for bore in features {
        if bore.get("kind").and_then(Value::as_str) == Some("centre_hole") {
            for f in _run_features(features, bore) {
                if f.get("side").and_then(Value::as_str) == Some("radial_wall") {
                    out.insert(feature_id_str(&f));
                }
            }
        }
    }
    for f in flat_bottom_features(features) {
        out.insert(feature_id_str(&f));
    }
    for id in central_boss_feature_ids(features) {
        out.insert(id);
    }
    for f in features {
        if f.get("side").and_then(Value::as_str) == Some("radial_wall") {
            let pts = points_zr(f);
            if pts.len() >= 2 && adjacent_id(pts[0]) && adjacent_id(*pts.last().unwrap()) {
                out.insert(feature_id_str(f));
            }
        }
    }
    out
}

// py: lathe_cam/axial_holes.py::flat_bottom_features @ fe5c4f6558b3
pub fn flat_bottom_features(features: &[JsonMap<String, Value>]) -> Vec<JsonMap<String, Value>> {
    // Find an axis-to-ID bottom wall at the deepest blind-bore plane.
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && f.get("topology").and_then(Value::as_str) == Some("blind")
        })
        .cloned()
        .collect();
    if bores.iter().any(|f| val_is_truthy(f.get("segments"))) {
        let mut by_id: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
        for bore in &bores {
            for wall in flat_bottom_features(&_run_features(features, bore)) {
                by_id.insert(feature_id_str(&wall), wall);
            }
        }
        return by_id.into_values().collect();
    }
    if bores.is_empty()
        || bores
            .iter()
            .any(|f| opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0) < 1e-7)
    {
        return Vec::new();
    }
    let back = bores.iter().all(|f| openings_vec(f) == vec![-1]);
    let lo = if back {
        bores
            .iter()
            .filter_map(|f| opt_f64(f.get("z1_mm")))
            .reduce(f64::max)
            .unwrap_or(0.0)
    } else {
        bores
            .iter()
            .filter_map(|f| opt_f64(f.get("z0_mm")))
            .reduce(f64::min)
            .unwrap_or(0.0)
    };
    let radius = if back {
        bores
            .iter()
            .flat_map(|f| points_zr(f).into_iter().map(|p| p.1))
            .reduce(f64::min)
    } else {
        _access_radius(&bores, lo)
    };
    let Some(rad) = radius else {
        return Vec::new();
    };
    features
        .iter()
        .filter(|f| {
            if f.get("side").and_then(Value::as_str) != Some("radial_wall") {
                return false;
            }
            let pts = points_zr(f);
            if pts.len() < 2 {
                return false;
            }
            if !pts.iter().all(|p| (p.0 - lo).abs() <= 1e-7) {
                return false;
            }
            let min_r = pts
                .iter()
                .map(|p| p.1)
                .reduce(f64::min)
                .unwrap_or(f64::INFINITY);
            let max_r = pts.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
            min_r < 1e-7 && (max_r - rad).abs() <= 1e-7
        })
        .cloned()
        .collect()
}

/// Geometry and recovered profile features of an integral raised central stop boss
/// closing the bottom of a blind bore (`PT-012493`, `8812`).
#[derive(Debug, Clone)]
pub struct BlindBoreCentralBoss {
    pub back: bool,
    pub z_floor: f64,
    pub z_boss: f64,
    pub z_open: f64,
    pub r_boss_top: f64,
    pub r_boss_base: f64,
    pub r_floor_outer: f64,
    pub boss_top: Option<JsonMap<String, Value>>,
    pub boss_walls: Vec<JsonMap<String, Value>>,
    pub annular_floor: JsonMap<String, Value>,
    /// Ordered meridian polyline from `(z_boss, r_boss_top)` down to `(z_floor, r_boss_base)`.
    pub boss_wall_zr: Vec<(f64, f64)>,
}

impl BlindBoreCentralBoss {
    pub fn all_feature_ids(&self) -> Vec<String> {
        let mut ids = Vec::with_capacity(self.boss_walls.len() + 2);
        ids.push(feature_id_str(&self.annular_floor));
        for w in &self.boss_walls {
            ids.push(feature_id_str(w));
        }
        if let Some(ref top) = self.boss_top {
            ids.push(feature_id_str(top));
        }
        ids
    }
}

/// Detect a closed blind-bore bottom formed by an annular floor plus a raised central stop boss
/// whose top face closes on the spindle axis (`R = 0`).
///
/// Preserves strict safety: returns `None` if the annular floor does not join the bore bottom,
/// if any boss wall undercuts inward, if the boss does not close on `R = 0`, or if the boss
/// protrudes to/beyond the bore opening (handled instead as a front-face recess).
pub fn find_blind_bore_central_boss(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
) -> Option<BlindBoreCentralBoss> {
    let blind: Vec<JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && f.get("topology").and_then(Value::as_str) == Some("blind")
        })
        .cloned()
        .collect();
    if blind.is_empty()
        || blind
            .iter()
            .any(|f| opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0) < 1e-7)
    {
        return None;
    }
    let back = blind.iter().all(|f| openings_vec(f) == vec![-1]);
    let front = blind.iter().all(|f| openings_vec(f) == vec![1]);
    if !front && !back {
        return None;
    }
    let dir = if back { -1.0 } else { 1.0 };
    let z_floor = if back {
        blind
            .iter()
            .filter_map(|f| opt_f64(f.get("z1_mm")))
            .reduce(f64::max)?
    } else {
        blind
            .iter()
            .filter_map(|f| opt_f64(f.get("z0_mm")))
            .reduce(f64::min)?
    };
    let z_open = if back {
        blind
            .iter()
            .filter_map(|f| opt_f64(f.get("z0_mm")))
            .reduce(f64::min)?
    } else {
        blind
            .iter()
            .filter_map(|f| opt_f64(f.get("z1_mm")))
            .reduce(f64::max)?
    };
    let r_floor_outer = if back {
        blind
            .iter()
            .flat_map(points_zr)
            .filter(|p| (p.0 - z_floor).abs() <= 1e-5)
            .map(|p| p.1)
            .reduce(f64::min)?
    } else {
        _access_radius(&blind, z_floor)?
    };
    if r_floor_outer <= 1e-6 {
        return None;
    }

    // 1. Annular floor at `z_floor`: horizontal radial_wall from `r_boss_base > 0` to `r_floor_outer`.
    let annular_floor = features
        .iter()
        .find(|f| {
            if f.get("side").and_then(Value::as_str) != Some("radial_wall")
                || matches!(
                    f.get("kind").and_then(Value::as_str),
                    Some("bore" | "centre_hole" | "groove" | "face_groove")
                )
            {
                return false;
            }
            let pts = points_zr(f);
            if pts.len() < 2 || !pts.iter().all(|p| (p.0 - z_floor).abs() <= 1e-5) {
                return false;
            }
            let min_r = pts.iter().map(|p| p.1).reduce(f64::min).unwrap_or(0.0);
            let max_r = pts.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
            min_r > 1e-6
                && max_r > min_r + 1e-6
                && (max_r - r_floor_outer).abs() <= 1e-5
        })?
        .clone();

    let floor_pts = points_zr(&annular_floor);
    let r_boss_base = floor_pts.iter().map(|p| p.1).reduce(f64::min)?;

    // 2. Walk contiguous `side == "od"` boss walls rising from `(z_floor, r_boss_base)` toward `z_open`.
    let mut cur = (z_floor, r_boss_base);
    let mut used: BTreeSet<String> = BTreeSet::new();
    used.insert(feature_id_str(&annular_floor));
    let mut boss_walls: Vec<JsonMap<String, Value>> = Vec::new();
    let mut rising_zr: Vec<(f64, f64)> = vec![cur];

    loop {
        let mut next_match: Option<(JsonMap<String, Value>, Vec<(f64, f64)>)> = None;
        for f in features {
            let fid = feature_id_str(f);
            if used.contains(&fid) {
                continue;
            }
            if f.get("side").and_then(Value::as_str) != Some("od")
                || matches!(
                    f.get("kind").and_then(Value::as_str),
                    Some("bore" | "centre_hole" | "groove" | "face_groove")
                )
            {
                continue;
            }
            let mut pts = points_zr(f);
            if pts.len() < 2 {
                continue;
            }
            if dist2(pts[0], cur) <= 1e-5 {
                // Already oriented starting at `cur`.
            } else if dist2(*pts.last().unwrap(), cur) <= 1e-5 {
                pts.reverse();
            } else {
                continue;
            }
            // Monotonic toward bore opening (non-reversing in Z) and non-increasing in R (no undercut).
            let valid_mono = pts.windows(2).all(|w| {
                dir * (w[1].0 - w[0].0) >= -1e-6 && w[1].1 <= w[0].1 + 1e-6
            });
            let end = *pts.last().unwrap();
            let advances = dir * (end.0 - cur.0) > 1e-7 || (cur.1 - end.1) > 1e-7;
            if valid_mono && advances {
                next_match = Some((f.clone(), pts));
                break;
            }
        }
        let Some((edge_feat, pts)) = next_match else {
            break;
        };
        used.insert(feature_id_str(&edge_feat));
        for &p in pts.iter().skip(1) {
            if rising_zr.last().is_none_or(|&last| dist2(last, p) > 1e-7) {
                rising_zr.push(p);
            }
        }
        cur = *pts.last().unwrap();
        boss_walls.push(edge_feat);
    }

    let (z_boss, r_boss_top) = cur;
    if boss_walls.is_empty()
        || dir * (z_boss - z_floor) <= 1e-5
        || dir * (z_open - z_boss) <= 1e-5
    {
        return None;
    }

    // 3. Central boss top face at `z_boss` closing cleanly onto the spindle axis (`R = 0`).
    let boss_top = if r_boss_top <= 1e-6 {
        None
    } else {
        let top_feat = features
            .iter()
            .find(|f| {
                let fid = feature_id_str(f);
                if used.contains(&fid)
                    || f.get("side").and_then(Value::as_str) != Some("radial_wall")
                {
                    return false;
                }
                let pts = points_zr(f);
                if pts.len() < 2 || !pts.iter().all(|p| (p.0 - z_boss).abs() <= 1e-5) {
                    return false;
                }
                let min_r = pts.iter().map(|p| p.1).reduce(f64::min).unwrap_or(1.0);
                let max_r = pts.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
                min_r < 1e-6 && (max_r - r_boss_top).abs() <= 1e-5
            })?
            .clone();
        Some(top_feat)
    };

    rising_zr.reverse();
    Some(BlindBoreCentralBoss {
        back,
        z_floor,
        z_boss,
        z_open,
        r_boss_top,
        r_boss_base,
        r_floor_outer,
        boss_top,
        boss_walls,
        annular_floor,
        boss_wall_zr: rising_zr,
    })
}

/// Collect feature IDs of all blind-bore central stop bosses (`annular_floor`, `boss_walls`, `boss_top`).
pub fn central_boss_feature_ids(features: &[JsonMap<String, Value>]) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("bore")
                && f.get("topology").and_then(Value::as_str) == Some("blind")
        })
        .cloned()
        .collect();
    if bores.is_empty() {
        return out;
    }
    if bores.iter().any(|f| val_is_truthy(f.get("segments"))) {
        for bore in &bores {
            if let Some(boss) = find_blind_bore_central_boss(features, std::slice::from_ref(bore)) {
                out.extend(boss.all_feature_ids());
            }
        }
    } else if let Some(boss) = find_blind_bore_central_boss(features, &bores) {
        out.extend(boss.all_feature_ids());
    }
    out
}

/// Select a 180-degree centre-cutting flat-bottom drill stopping at `boss.z_boss` (NEVER deeper!).
///
/// Prefers an owned/lowest-tier drill whose diameter covers the entire central boss top face
/// (`d >= 2 * boss.r_boss_top`) and leaves boring allowance for the upper bore (or matches the
/// straight upper bore directly when no boring bar is needed).
#[allow(clippy::too_many_arguments)]
pub fn select_central_boss_flat_tool(
    bores: &[JsonMap<String, Value>],
    boss: &BlindBoreCentralBoss,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    stock_front_z: Option<f64>,
    require_bar: bool,
    bars_for: impl Fn(f64) -> Vec<JsonMap<String, Value>>,
) -> ScResult<Option<(JsonMap<String, Value>, bool)>> {
    let boss_access = _access_radius(bores, boss.z_boss).unwrap_or(boss.r_floor_outer);
    let hi = boss.z_open;
    let entry = match stock_front_z.filter(|z| z.is_finite()) {
        Some(sfz) => (hi + 2.0).max(sfz),
        None => hi + 2.0,
    };
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();

    // (tier, needs_bar, -dia, tool)
    let mut pool: Vec<(i64, bool, f64, JsonMap<String, Value>)> = Vec::new();
    for tool in candidates_hook(config, machine, "drill", material)? {
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if !val_is_truthy(row.get("centre_cutting"))
            || opt_f64(row.get("point_angle_deg")) != Some(180.0)
            || q_f64(&tool, "point_angle_deg") != Some(180.0)
            || opt_f64(row.get("end_face_dish_mm")) != Some(0.0)
        {
            continue;
        }
        if _mounting_limit(&tool, row, machine).is_some() {
            continue;
        }
        let Some(d_val) = q_f64(&tool, "drill_dia_mm") else {
            continue;
        };
        // Must cover the entire central boss top face without gouging the outer bore wall.
        if d_val < 2.0 * boss.r_boss_top - 1e-7 {
            continue;
        }
        let exact_full = !require_bar && (d_val - 2.0 * boss_access).abs() <= 1e-7;
        let fits_pilot = d_val <= 2.0 * (boss_access - BORING_ALLOWANCE_MM) + 1e-7;
        if !exact_full && !fits_pilot {
            continue;
        }
        if !row.contains_key("max_depth_mm")
            || !row.contains_key("flute_length_mm")
            || !_drill_reaches(
                &tool,
                row,
                entry - boss.z_boss,
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            )
        {
            continue;
        }
        let holder_val = q_val(&tool, "holder_clearance_envelope");
        let holder = parse_poly_pairs(holder_val.as_ref());
        let Some(holder_pts) = holder.filter(|h| !h.is_empty()) else {
            continue;
        };
        if holder_pts.iter().any(|&(z, r)| {
            boss.z_boss + z < hi - 1e-7
                && (boss.z_boss + z < boss.z_boss - 1e-7
                    || r.abs() >= _access_radius(bores, boss.z_boss + z).unwrap_or(0.0) - 1e-7)
        }) {
            continue;
        }
        if !pilot_fits_envelope(bores, d_val / 2.0, boss.z_boss, 180.0) {
            continue;
        }
        if exact_full {
            pool.push((tier_rank(Some(&tool)), false, -d_val, tool));
        } else {
            let bars = bars_for(d_val / 2.0);
            if !bars.is_empty() {
                let min_bar_tier = bars.iter().map(|b| tier_rank(Some(b))).min().unwrap_or(0);
                pool.push((tier_rank(Some(&tool)).max(min_bar_tier), true, -d_val, tool));
            }
        }
    }
    if pool.is_empty() {
        return Ok(None);
    }
    let mat_val = material.clone();
    let sorted = py_sorted_by_key(
        pool,
        |item| {
            let aid = item
                .3
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let (c0, c1) = job_cost(
                Some(&item.3),
                rows.get(&aid),
                Some(machine),
                &mat_val,
                "drill",
                entry - boss.z_boss,
                -item.2,
            );
            (item.0, item.1, PyFloat(item.2), (PyFloat(c0), PyFloat(c1)), aid)
        },
        false,
    );
    Ok(sorted.into_iter().next().map(|item| (item.3, item.1)))
}

// py: lathe_cam/axial_holes.py::select_flat_bottom_tool @ 75dcfb9d3685
pub fn select_flat_bottom_tool(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    bottom_z: Option<f64>,
    radius: Option<f64>,
    finish: bool,
) -> ScResult<(Option<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>)> {
    // Select a complete bottom cutter; a smaller cutter leaves an axis annulus.
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .cloned()
        .collect();
    let mut lo = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .reduce(f64::min)
        .ok_or_else(|| ScError::ValueError("no bores".to_string()))?;
    let hi = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .reduce(f64::max)
        .ok_or_else(|| ScError::ValueError("no bores".to_string()))?;
    if let Some(bz) = bottom_z {
        lo = bz;
    }
    let radius = radius.or_else(|| _access_radius(&bores, lo));
    let ids = unique_ids(&bores);
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let mut pool: Vec<JsonMap<String, Value>> = Vec::new();
    let mut failure = "flat_bottom_tool_diameter_unavailable";
    let source_corner = features
        .iter()
        .filter(|f| {
            f.get("kind").and_then(Value::as_str) == Some("fillet")
                && f.get("side").and_then(Value::as_str) == Some("id")
        })
        .filter_map(|f| opt_f64(f.get("radius_mm")))
        .reduce(f64::max)
        .unwrap_or(0.0);
    for tool in candidates_hook(config, machine, "drill", material)? {
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if !val_is_truthy(row.get("centre_cutting"))
            || opt_f64(row.get("point_angle_deg")) != Some(180.0)
            || q_f64(&tool, "point_angle_deg") != Some(180.0)
            || opt_f64(row.get("end_face_dish_mm")) != Some(0.0)
        {
            continue;
        }
        if _mounting_limit(&tool, row, machine).is_some() {
            continue;
        }
        let d = q_f64(&tool, "drill_dia_mm");
        let Some(d_val) = d else {
            continue;
        };
        let Some(rad) = radius else {
            continue;
        };
        if d_val > 2.0 * rad + 1e-7 || (d_val - 2.0 * rad).abs() > 1e-7 {
            continue;
        }
        let corner = opt_f64(row.get("corner_radius_mm"));
        if corner.is_none_or(|c| source_corner > c + 1e-7 || c > 1e-7) {
            failure = "flat_bottom_tool_corner_unsupported";
            continue;
        }
        if finish {
            let reach = opt_f64(row.get("finish_reach_mm"));
            let tool_reach = q_f64(&tool, "reach_mm");
            if reach.is_none_or(|r| r < hi + 2.0 - lo - 1e-8)
                || row.get("drill_socket_compatible").and_then(Value::as_bool) == Some(false)
                || tool_reach.is_none_or(|r| r < hi + 2.0 - lo - 1e-8)
            {
                failure = "flat_bottom_tool_reach_insufficient";
                continue;
            }
        } else if !row.contains_key("max_depth_mm")
            || !row.contains_key("flute_length_mm")
            || !_drill_reaches(
                &tool,
                row,
                hi + 2.0 - lo,
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            )
        {
            failure = "flat_bottom_tool_reach_insufficient";
            continue;
        }
        let holder_val = q_val(&tool, "holder_clearance_envelope");
        let holder = parse_poly_pairs(holder_val.as_ref());
        let Some(holder_pts) = holder.filter(|h| !h.is_empty()) else {
            failure = "flat_bottom_tool_holder_clearance";
            continue;
        };
        // Every holder point inside the axial hole must fit both bore walls.
        if holder_pts.iter().any(|&(z, r)| {
            lo + z < hi - 1e-7
                && (lo + z < lo - 1e-7
                    || r.abs() >= _access_radius(&bores, lo + z).unwrap_or(0.0) - 1e-7)
        }) {
            failure = "flat_bottom_tool_holder_clearance";
            continue;
        }
        pool.push(tool);
    }
    if pool.is_empty() {
        let mut blocker = JsonMap::new();
        blocker.insert("code".to_string(), Value::String(failure.to_string()));
        blocker.insert(
            "message".to_string(),
            Value::String(format!(
                "The flat bottom needs a centre-cutting {} mm tool with {} mm reach and holder clearance.",
                fmt_g(2.0 * radius.unwrap_or(0.0)),
                fmt_g(hi + 2.0 - lo)
            )),
        );
        blocker.insert("feature_ids".to_string(), Value::Array(ids));
        return Ok((None, vec![blocker]));
    }
    let rad = radius.unwrap();
    let mat_val = material.clone();
    let sorted = py_sorted_by_key(
        pool,
        |t| {
            let aid = t
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let row = rows.get(&aid);
            let (c0, c1) = job_cost(
                Some(t),
                row,
                Some(machine),
                &mat_val,
                "drill",
                hi + 2.0 - lo,
                2.0 * rad,
            );
            let is_not_flat = row.and_then(|r| r.get("tool_kind")).and_then(Value::as_str)
                != Some("flat_bottom_drill");
            (
                tier_rank(Some(t)),
                (PyFloat(c0), PyFloat(c1)),
                val_is_truthy(t.get("procurement")),
                is_not_flat,
                aid,
            )
        },
        false,
    );
    Ok((sorted.into_iter().next(), Vec::new()))
}

// py: lathe_cam/axial_holes.py::select_centre_flat_tool @ d8f1ddcd5c9f
pub fn select_centre_flat_tool(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    bars_for: impl Fn(f64) -> Vec<JsonMap<String, Value>>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    // A flat bottom wider than every flat-bottom tool (L1-302 setup 2, step-classifier#175): a smaller centre-cutting
    // flat drill drills the centre flat to the floor and is the pilot; the boring bar enters it, bores the wall and
    // faces the rest of the floor. Owned first, then the largest drill that a bar enters, then the lowest job cost.
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .cloned()
        .collect();
    let lo = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .reduce(f64::min)
        .ok_or_else(|| ScError::ValueError("no bores".to_string()))?;
    let hi = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .reduce(f64::max)
        .ok_or_else(|| ScError::ValueError("no bores".to_string()))?;
    let radius = _access_radius(&bores, lo);
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let mut pool: Vec<(i64, f64, JsonMap<String, Value>)> = Vec::new();
    for tool in candidates_hook(config, machine, "drill", material)? {
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if !val_is_truthy(row.get("centre_cutting"))
            || opt_f64(row.get("point_angle_deg")) != Some(180.0)
            || q_f64(&tool, "point_angle_deg") != Some(180.0)
            || opt_f64(row.get("end_face_dish_mm")) != Some(0.0)
        {
            continue;
        }
        let d = q_f64(&tool, "drill_dia_mm");
        if _mounting_limit(&tool, row, machine).is_some() {
            continue;
        }
        let (Some(d_val), Some(rad)) = (d, radius) else {
            continue;
        };
        if d_val > 2.0 * (rad - BORING_ALLOWANCE_MM) + 1e-7 {
            continue;
        }
        if !row.contains_key("max_depth_mm")
            || !row.contains_key("flute_length_mm")
            || !_drill_reaches(
                &tool,
                row,
                hi + 2.0 - lo,
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            )
        {
            continue;
        }
        let holder_val = q_val(&tool, "holder_clearance_envelope");
        let holder = parse_poly_pairs(holder_val.as_ref());
        let Some(holder_pts) = holder.filter(|h| !h.is_empty()) else {
            continue;
        };
        if holder_pts
            .iter()
            .any(|&(z, r)| lo + z < hi - 1e-7 && r.abs() >= rad - 1e-7)
        {
            continue;
        }
        let bars = bars_for(d_val / 2.0);
        if !bars.is_empty() {
            let min_bar_tier = bars.iter().map(|b| tier_rank(Some(b))).min().unwrap_or(0);
            pool.push((tier_rank(Some(&tool)).max(min_bar_tier), -d_val, tool));
        }
    }
    if pool.is_empty() {
        return Ok(None);
    }
    let mat_val = material.clone();
    let sorted = py_sorted_by_key(
        pool,
        |item| {
            let aid = item
                .2
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let (c0, c1) = job_cost(
                Some(&item.2),
                rows.get(&aid),
                Some(machine),
                &mat_val,
                "drill",
                hi + 2.0 - lo,
                -2.0 * item.1,
            );
            (item.0, PyFloat(item.1), (PyFloat(c0), PyFloat(c1)), aid)
        },
        false,
    );
    Ok(sorted.into_iter().next().map(|item| item.2))
}

/// Counter-pilot drill for a wider front entry bore above a smaller drill-to-size through-hole
/// (e.g. PT-009095: Ø22.4 mm × 16.8 mm entry bore over a Ø5.3 mm through-hole).
///
/// Picks a real-crib 180-degree centre-cutting flat drill / end mill that opens `[floor, hi]`
/// to at least a real-crib boring bar's `min_bore_mm` while leaving radial boring allowance
/// (`BORING_ALLOWANCE_MM`) on the entry wall, and returns `(tool, end_z, radius, angle, bars)`.
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn select_entry_pilot_tool(
    bores: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    bottom_radius: f64,
    floor: f64,
    hi: f64,
    stock_front_z: Option<f64>,
    bars_for: impl Fn(f64) -> Vec<JsonMap<String, Value>>,
) -> ScResult<Option<(JsonMap<String, Value>, f64, f64, f64, Vec<JsonMap<String, Value>>)>> {
    let Some(access) = _access_radius(bores, floor) else {
        return Ok(None);
    };
    if access <= bottom_radius + BORING_ALLOWANCE_MM + 1e-7 {
        return Ok(None);
    }
    let entry = match stock_front_z.filter(|z| z.is_finite()) {
        Some(sfz) => (hi + 2.0).max(sfz),
        None => hi + 2.0,
    };
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let mut pool: Vec<(i64, f64, JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> = Vec::new();
    for tool in candidates_hook(config, machine, "drill", material)? {
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if !val_is_truthy(row.get("centre_cutting"))
            || opt_f64(row.get("point_angle_deg")) != Some(180.0)
            || q_f64(&tool, "point_angle_deg") != Some(180.0)
            || opt_f64(row.get("end_face_dish_mm")) != Some(0.0)
        {
            continue;
        }
        if _mounting_limit(&tool, row, machine).is_some() {
            continue;
        }
        let Some(d_val) = q_f64(&tool, "drill_dia_mm") else {
            continue;
        };
        if d_val <= 2.0 * bottom_radius + 1e-7
            || d_val > 2.0 * (access - BORING_ALLOWANCE_MM) + 1e-7
        {
            continue;
        }
        if !row.contains_key("max_depth_mm")
            || !row.contains_key("flute_length_mm")
            || !_drill_reaches(
                &tool,
                row,
                entry - floor,
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            )
        {
            continue;
        }
        let holder_val = q_val(&tool, "holder_clearance_envelope");
        let holder = parse_poly_pairs(holder_val.as_ref());
        let Some(holder_pts) = holder.filter(|h| !h.is_empty()) else {
            continue;
        };
        if holder_pts.iter().any(|&(z, r)| {
            floor + z < hi - 1e-7
                && (floor + z < floor - 1e-7
                    || r.abs() >= _access_radius(bores, floor + z).unwrap_or(0.0) - 1e-7)
        }) {
            continue;
        }
        if !pilot_fits_envelope(bores, d_val / 2.0, floor, 180.0) {
            continue;
        }
        let bars = bars_for(d_val / 2.0);
        if !bars.is_empty() {
            let min_bar_tier = bars.iter().map(|b| tier_rank(Some(b))).min().unwrap_or(0);
            pool.push((tier_rank(Some(&tool)).max(min_bar_tier), -d_val, tool, bars));
        }
    }
    if pool.is_empty() {
        return Ok(None);
    }
    let mat_val = material.clone();
    let sorted = py_sorted_by_key(
        pool,
        |item| {
            let aid = item
                .2
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let (c0, c1) = job_cost(
                Some(&item.2),
                rows.get(&aid),
                Some(machine),
                &mat_val,
                "drill",
                entry - floor,
                -item.1,
            );
            (item.0, PyFloat(item.1), (PyFloat(c0), PyFloat(c1)), aid)
        },
        false,
    );
    Ok(sorted.into_iter().next().map(|item| {
        let r = -item.1 / 2.0;
        (item.2, floor, r, 180.0, item.3)
    }))
}

// py: lathe_cam/axial_holes.py::flat_bottom_covers_walls @ 4a56c10f6009
pub fn flat_bottom_covers_walls(features: &[JsonMap<String, Value>], diameter: f64) -> bool {
    // A full-size cutter already finishes straight walls of the same diameter.
    let inner: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("side").and_then(Value::as_str) == Some("id"))
        .collect();
    !inner.is_empty()
        && inner.iter().all(|f| {
            matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "cylinder")
            ) && !val_is_truthy(f.get("diameter_tolerance_mm"))
                && points_zr(f)
                    .iter()
                    .all(|p| (2.0 * p.1 - diameter).abs() < 1e-7)
        })
}

// py: lathe_cam/axial_holes.py::step_walls @ a80a79288048
pub fn step_walls(
    features: &[JsonMap<String, Value>],
    bottom_radius: f64,
) -> Vec<(JsonMap<String, Value>, f64, f64, f64)> {
    // Internal step faces of a blind bore that face the entry: (feature, z, inner radius, outer radius).
    let bores: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .collect();
    let top = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .reduce(f64::max);
    let low = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z0_mm")))
        .reduce(f64::min);
    let mut out: Vec<(JsonMap<String, Value>, f64, f64, f64)> = Vec::new();
    for f in features {
        let points = points_zr(f);
        let (Some(top_z), Some(low_z)) = (top, low) else {
            continue;
        };
        if f.get("side").and_then(Value::as_str) != Some("radial_wall")
            || points.len() < 2
            || points.iter().any(|p| (p.0 - points[0].0).abs() > 1e-7)
            || points[0].0 >= top_z - 1e-7
            || points[0].0 <= low_z + 1e-7
        {
            continue;
        }
        let inner = points.iter().map(|p| p.1).reduce(f64::min).unwrap_or(0.0);
        let outer = points.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
        if inner > 1e-7 && inner >= bottom_radius - 1e-7 {
            out.push((f.clone(), points[0].0, inner, outer));
        }
    }
    py_sorted_by_key(out, |w| PyFloat(w.1), false)
}

// py: lathe_cam/axial_holes.py::step_flat_tools @ bfb796457ee4
pub fn step_flat_tools(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    bottom_radius: f64,
) -> ScResult<(Vec<StepFlatToolEntry>, Vec<JsonMap<String, Value>>)> {
    // Flat-bottom drills for the step faces above a flat bottom or a drilled bore, deepest step first.
    let mut covered: Vec<StepFlatToolEntry> = Vec::new();
    let mut issues: Vec<JsonMap<String, Value>> = Vec::new();
    for (wall, z, inner, outer) in step_walls(features, bottom_radius) {
        let prev_outer = covered.last().map(|c| c.2).unwrap_or(bottom_radius);
        if (inner - prev_outer).abs() > 1e-7 {
            break;
        }
        let (mut tool, problems) = select_flat_bottom_tool(
            features,
            config,
            machine,
            material,
            Some(z),
            Some(outer),
            false,
        )?;
        let mut predrill: Option<(JsonMap<String, Value>, f64)> = None;
        if tool.is_none() {
            let (fin_tool, _finish) = select_flat_bottom_tool(
                features,
                config,
                machine,
                material,
                Some(z),
                Some(outer),
                true,
            )?;
            tool = fin_tool;
            if tool.is_some() {
                predrill = _step_predrill(features, config, machine, material, z, inner, outer)?;
            }
            if predrill.is_none() {
                tool = None;
            }
        }
        let Some(selected_tool) = tool else {
            for mut p in problems {
                let mut vals = JsonMap::new();
                vals.insert("step_diameter_mm".to_string(), Value::from(2.0 * outer));
                vals.insert("step_z_mm".to_string(), Value::from(z));
                p.insert("values".to_string(), Value::Object(vals));
                issues.push(p);
            }
            break;
        };
        covered.push((selected_tool, z, outer, wall, predrill));
    }
    Ok((covered, issues))
}

// py: lathe_cam/axial_holes.py::_step_predrill @ 907bc25ae025
pub fn _step_predrill(
    features: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    z: f64,
    inner: f64,
    outer: f64,
) -> ScResult<Option<(JsonMap<String, Value>, f64)>> {
    // The twist drill FLAT_FINISH_STOCK_MM under the step radius that drills to the step: (tool, full end Z).
    let bores: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .cloned()
        .collect();
    let hi = bores
        .iter()
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .reduce(f64::max)
        .ok_or_else(|| ScError::ValueError("no bores".to_string()))?;
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let size = 2.0 * (outer - FLAT_FINISH_STOCK_MM);
    let mut fit: Vec<(JsonMap<String, Value>, f64)> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        for tool in candidates_hook(config, machine, role, material)? {
            let d = q_f64(&tool, "drill_dia_mm");
            let angle = q_f64(&tool, "point_angle_deg");
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let (Some(d_val), Some(angle_val)) = (d, angle) else {
                continue;
            };
            if (d_val - size).abs() > 1e-7
                || !(0.0 < angle_val && angle_val < 180.0)
                || val_is_truthy(row.get("tool_kind"))
                || _mounting_limit(&tool, row, machine).is_some()
            {
                continue;
            }
            let slope = (angle_val / 2.0).to_radians().tan();
            let end = z + (d_val / 2.0 - inner) / slope + 1e-6;
            let point = d_val / 2.0 / slope;
            if _drill_reaches(
                &tool,
                row,
                hi + 2.0 - end + point,
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            ) && pilot_fits_envelope(&bores, d_val / 2.0, end, angle_val)
            {
                fit.push((tool, end));
            }
        }
    }
    if fit.is_empty() {
        return Ok(None);
    }
    let mat_val = material.clone();
    let sorted = py_sorted_by_key(
        fit,
        |item| {
            let aid = item
                .0
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let (c0, c1) = job_cost(
                Some(&item.0),
                rows.get(&aid),
                Some(machine),
                &mat_val,
                "drill",
                hi + 2.0 - item.1,
                size,
            );
            (tier_rank(Some(&item.0)), (PyFloat(c0), PyFloat(c1)), aid)
        },
        false,
    );
    Ok(sorted.into_iter().next())
}

// py: lathe_cam/axial_holes.py::_bar_floor @ a9eb1499cbe5
pub fn _bar_floor(
    features: &[JsonMap<String, Value>],
    flat_steps: &[StepFlatToolEntry],
    bottom_radius: f64,
    covered_ids: &[String],
) -> Option<f64> {
    // The deepest Z of the bore walls that the drills do not finish: the bar reaches to there (None: no bar).
    let mut done: BTreeSet<String> = covered_ids.iter().cloned().collect();
    for f in flat_bottom_features(features) {
        done.insert(feature_id_str(&f));
    }
    for id in central_boss_feature_ids(features) {
        done.insert(id);
    }
    for id in _flat_walls(features, bottom_radius, f64::NEG_INFINITY) {
        done.insert(id);
    }
    for (_tool, z, outer, wall, _pre) in flat_steps {
        done.insert(feature_id_str(wall));
        for id in _flat_walls(features, *outer, *z) {
            done.insert(id);
        }
    }
    let hi = features
        .iter()
        .filter(|f| f.get("kind").and_then(Value::as_str) == Some("bore"))
        .filter_map(|f| opt_f64(f.get("z1_mm")))
        .reduce(f64::max)
        .unwrap_or(0.0);
    let mut left: Vec<f64> = Vec::new();
    for f in features {
        let side = f.get("side").and_then(Value::as_str);
        let kind = f.get("kind").and_then(Value::as_str);
        if matches!(side, Some("id" | "radial_wall"))
            && !matches!(kind, Some("bore" | "groove"))
            && !done.contains(&feature_id_str(f))
        {
            for p in points_zr(f) {
                if p.0 < hi - 1e-7 {
                    left.push(p.0);
                }
            }
        }
    }
    left.into_iter().reduce(f64::min)
}

// py: lathe_cam/axial_holes.py::_through_size_drill @ da90ed03bf4d
#[allow(clippy::too_many_arguments)]
pub fn _through_size_drill(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    lo: f64,
    hi: f64,
    tolerance_grade: &str,
    size_limits: Option<&JsonMap<String, Value>>,
    general_tolerance: Option<&str>,
    oversize: bool,
) -> ScResult<Option<JsonMap<String, Value>>> {
    // The twist drill that drills the deepest section of a stepped through bore to size, the whole length.
    let deep: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            if f.get("side").and_then(Value::as_str) != Some("id")
                || f.get("kind").and_then(Value::as_str) != Some("cylinder")
            {
                return false;
            }
            let pts = points_zr(f);
            pts.iter()
                .map(|p| p.0)
                .reduce(f64::min)
                .is_some_and(|min_z| (min_z - lo).abs() < 1e-7)
        })
        .collect();
    if deep.len() != 1 {
        return Ok(None);
    }
    let section = deep[0];
    let sec_pts = points_zr(section);
    let Some(first_pt) = sec_pts.first() else {
        return Ok(None);
    };
    let radius = first_pt.1;
    if sec_pts.iter().any(|p| (p.1 - radius).abs() > 1e-7) {
        return Ok(None);
    }
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let end = lo - BREAK_THROUGH_MM;
    let mut drills: Vec<JsonMap<String, Value>> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        for tool in candidates_hook(config, machine, role, material)? {
            let d = q_f64(&tool, "drill_dia_mm");
            let angle = q_f64(&tool, "point_angle_deg");
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let (Some(d_val), Some(angle_val)) = (d, angle) else {
                continue;
            };
            if !(0.0 < angle_val && angle_val < 180.0)
                || val_is_truthy(row.get("tool_kind"))
                || _mounting_limit(&tool, row, machine).is_some()
                || !_drill_reaches(
                    &tool,
                    row,
                    hi + 2.0 - end + d_val / 2.0 / (angle_val / 2.0).to_radians().tan(),
                    &["reach_mm", "max_depth_mm", "flute_length_mm"],
                )
            {
                continue;
            }
            drills.push(tool);
        }
    }
    let mat_val = material.clone();
    let rank = |t: &JsonMap<String, Value>| -> (i64, (PyFloat, PyFloat), String) {
        let aid = t
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let (c0, c1) = job_cost(
            Some(t),
            rows.get(&aid),
            Some(machine),
            &mat_val,
            "drill",
            hi + 2.0 - end,
            q_f64(t, "drill_dia_mm").unwrap_or(0.0),
        );
        (tier_rank(Some(t)), (PyFloat(c0), PyFloat(c1)), aid)
    };
    let exact: Vec<JsonMap<String, Value>> = drills
        .iter()
        .filter(|t| {
            q_f64(t, "drill_dia_mm").is_some_and(|d| (d - 2.0 * radius).abs() < 1e-7)
                && q_f64(t, "point_angle_deg")
                    .is_some_and(|a| pilot_fits_envelope(bores, radius, end, a))
        })
        .cloned()
        .collect();
    if !exact.is_empty() {
        let tool = py_sorted_by_key(exact, &rank, false)
            .into_iter()
            .next()
            .unwrap();
        let angle = q_f64(&tool, "point_angle_deg").unwrap_or(118.0);
        let mut res = JsonMap::new();
        res.insert("tool".to_string(), Value::Object(tool));
        res.insert("radius_mm".to_string(), Value::from(radius));
        res.insert("section_radius_mm".to_string(), Value::from(radius));
        res.insert("angle".to_string(), Value::from(angle));
        res.insert("change".to_string(), Value::Null);
        return Ok(Some(res));
    }
    let mut limits: Option<[f64; 2]> = None;
    let mut source = "";
    let mut ids: Vec<String> = vec![feature_id_str(section)];
    for b in bores {
        ids.push(feature_id_str(b));
    }
    for fid in &ids {
        if let Some(sl) = size_limits {
            if let Some(arr) = sl.get(fid).and_then(Value::as_array) {
                if arr.len() == 2 {
                    if let (Some(l0), Some(l1)) = (opt_f64(arr.first()), opt_f64(arr.get(1))) {
                        limits = Some([l0, l1]);
                        source = "feature_tolerance";
                        break;
                    }
                }
            }
        }
    }
    if limits.is_none() {
        if tolerance_grade != "standard" {
            return Ok(None);
        }
        limits = general_limits(2.0 * radius, general_tolerance);
        source = "general_tolerance";
    }
    let Some(lim) = limits else {
        return Ok(None);
    };
    let sized: Vec<JsonMap<String, Value>> = drills
        .into_iter()
        .filter(|t| {
            q_f64(t, "drill_dia_mm").is_some_and(|d| {
                2.0 * radius + lim[0] - 1e-9 <= d
                    && d <= 2.0 * radius + lim[1] + 1e-9
                    && (d < 2.0 * radius || oversize)
            })
        })
        .collect();
    if sized.is_empty() {
        return Ok(None);
    }
    let tool = py_sorted_by_key(
        sized,
        |t| {
            let d = q_f64(t, "drill_dia_mm").unwrap_or(0.0);
            let r = rank(t);
            (PyFloat((d - 2.0 * radius).abs()), r.0, r.1, r.2)
        },
        false,
    )
    .into_iter()
    .next()
    .unwrap();
    let d = q_f64(&tool, "drill_dia_mm").unwrap();
    let angle = q_f64(&tool, "point_angle_deg").unwrap_or(118.0);
    let top = sec_pts.iter().map(|p| p.0).reduce(f64::max).unwrap_or(lo);
    let mut change = JsonMap::new();
    change.insert(
        "feature_id".to_string(),
        Value::String(feature_id_str(section)),
    );
    change.insert(
        "nominal_diameter_mm".to_string(),
        Value::from(py_round(2.0 * radius, 6)),
    );
    change.insert("made_diameter_mm".to_string(), Value::from(d));
    change.insert("z_from_mm".to_string(), Value::from(py_round(lo, 6)));
    change.insert("z_to_mm".to_string(), Value::from(py_round(top, 6)));
    change.insert(
        "tolerance_mm".to_string(),
        Value::Array(vec![
            Value::from(py_round(lim[0], 6)),
            Value::from(py_round(lim[1], 6)),
        ]),
    );
    change.insert(
        "tolerance_source".to_string(),
        Value::String(source.to_string()),
    );
    let mut res = JsonMap::new();
    res.insert("tool".to_string(), Value::Object(tool));
    res.insert("radius_mm".to_string(), Value::from(d / 2.0));
    res.insert("section_radius_mm".to_string(), Value::from(radius));
    res.insert("angle".to_string(), Value::from(angle));
    res.insert("change".to_string(), Value::Object(change));
    Ok(Some(res))
}

// py: lathe_cam/axial_holes.py::general_limits @ b3aa0fa4dc7c
pub fn general_limits(diameter: f64, grade: Option<&str>) -> Option<[f64; 2]> {
    // The general tolerance of a diameter (the linear table of the groove width standards): [lower, upper].
    let grade = grade.filter(|g| !g.is_empty()).unwrap_or("m");
    let idx = "fmcv".find(grade)?;
    let linear = standards().get("linear")?.as_array()?;
    for row in linear {
        let arr = row.as_array()?;
        if arr.len() < 2 + idx + 1 {
            continue;
        }
        let lower = opt_f64(arr.first())?;
        let upper = opt_f64(arr.get(1))?;
        if diameter >= lower - 1e-9 && diameter <= upper + 1e-9 {
            let val = opt_f64(arr.get(2 + idx))?;
            return Some([-val, val]);
        }
    }
    None
}

// py: lathe_cam/axial_holes.py::_unreachable_step @ 72b4363b970e
pub fn _unreachable_step(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    bars: &[JsonMap<String, Value>],
    rows: &IndexMap<String, JsonMap<String, Value>>,
    hi: f64,
) -> Option<JsonMap<String, Value>> {
    // The deepest internal step face that no boring bar and no flat-bottom drill of its diameter reaches.
    for (_wall, z, inner, outer) in step_walls(features, 0.0) {
        let Some(access) = _access_radius(bores, z) else {
            continue;
        };
        if access < outer - 1e-7 {
            continue;
        }
        let need = hi + 2.0 - z;
        let mut reaches: Vec<f64> = Vec::new();
        for t in bars {
            let shank = q_f64(t, "shank_diameter_mm");
            let reach = q_f64(t, "reach_mm");
            let bore = q_f64(t, "min_bore_mm");
            let (Some(sh), Some(rc), Some(br)) = (shank, reach, bore) else {
                continue;
            };
            if br > 2.0 * access + 1e-8 || sh >= 2.0 * access {
                continue;
            }
            let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
            if let Some(row) = rows.get(aid) {
                reaches.push(rc.min(overhang_ratio(row) * sh));
            }
        }
        let flats: Vec<f64> = rows
            .values()
            .filter_map(|r| {
                if r.get("tool_kind").and_then(Value::as_str) != Some("flat_bottom_drill") {
                    return None;
                }
                let dia = opt_f64(r.get("drill_dia_mm"))?;
                if (dia - 2.0 * outer).abs() >= 1e-6 {
                    return None;
                }
                opt_f64(r.get("max_depth_mm"))
            })
            .collect();
        let best = reaches.iter().chain(flats.iter()).copied().reduce(f64::max);
        if best.is_some_and(|b| b >= need - 1e-7) {
            continue;
        }
        let mut values = JsonMap::new();
        values.insert(
            "step_depth_mm".to_string(),
            Value::from(py_round(hi - z, 6)),
        );
        values.insert(
            "step_diameter_mm".to_string(),
            Value::from(py_round(2.0 * outer, 6)),
        );
        values.insert(
            "step_inner_diameter_mm".to_string(),
            Value::from(py_round(2.0 * inner, 6)),
        );
        values.insert(
            "entry_bore_diameter_mm".to_string(),
            Value::from(py_round(2.0 * access, 6)),
        );
        values.insert(
            "required_reach_mm".to_string(),
            Value::from(py_round(need, 6)),
        );
        if let Some(max_r) = reaches.iter().copied().reduce(f64::max) {
            values.insert(
                "longest_bar_reach_mm".to_string(),
                Value::from(py_round(max_r, 6)),
            );
        }
        if let Some(max_f) = flats.iter().copied().reduce(f64::max) {
            values.insert(
                "flat_drill_reach_mm".to_string(),
                Value::from(py_round(max_f, 6)),
            );
        }
        return Some(values);
    }
    None
}

// py: lathe_cam/axial_holes.py::_straight_through_bore @ fd78f3b2245e
pub fn _straight_through_bore(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
) -> bool {
    // Limit axial size finishing to one constant, accessible through diameter.
    let Some(first) = bores.first() else {
        return false;
    };
    let Some(diameter) = opt_f64(first.get("diameter_min_mm")) else {
        return false;
    };
    bores.iter().all(|f| {
        f.get("topology").and_then(Value::as_str) == Some("through")
            && openings_vec(f).contains(&1)
            && opt_f64(f.get("diameter_min_mm")).is_some_and(|d| (d - diameter).abs() < 1e-7)
            && opt_f64(f.get("diameter_max_mm")).is_some_and(|d| (d - diameter).abs() < 1e-7)
    }) && internal_walls(features).is_empty()
        && features
            .iter()
            .filter(|f| f.get("side").and_then(Value::as_str) == Some("id"))
            .all(|f| {
                matches!(
                    f.get("kind").and_then(Value::as_str),
                    Some("bore" | "cylinder")
                )
            })
}

// py: lathe_cam/axial_holes.py::overhang_ratio @ 5f023d5c04e4
pub fn overhang_ratio(row: &JsonMap<String, Value>) -> f64 {
    // The largest bar overhang in shank diameters: the catalogue value, else damped 10D, carbide 6D, steel 4D (#320).
    if let Some(ratio) = opt_f64(row.get("max_overhang_ratio")) {
        if ratio > 0.0 {
            return ratio;
        }
    }
    let material = row
        .get("shank_material")
        .and_then(|v| match v {
            Value::Null => None,
            Value::String(s) => Some(s.clone()),
            other => Some(other.to_string()),
        })
        .unwrap_or_default();
    if material.contains("antivibration") || material.contains("damped") {
        return 10.0;
    }
    if material == "carbide" {
        6.0
    } else {
        4.0
    }
}

// py: lathe_cam/axial_holes.py::_bar_reaches @ a9d9f6b4bddc
pub fn _bar_reaches(
    tool: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
    depth: f64,
) -> bool {
    // Intersect installation reach, catalogue reach, and shank overhang.
    if matches!(
        row.get("role").and_then(Value::as_str),
        Some("drill" | "pilot_drill")
    ) {
        return _drill_reaches(
            tool,
            row,
            depth,
            &["reach_mm", "max_depth_mm", "flute_length_mm"],
        );
    }
    let shank = q_f64(tool, "shank_diameter_mm");
    shank.is_some_and(|sh| sh > 0.0 && overhang_ratio(row) * sh >= depth)
        && _drill_reaches(tool, row, depth, &["reach_mm", "max_depth_mm"])
}

// py: lathe_cam/axial_holes.py::_drill_reaches @ f88bfa4f946b
pub fn _drill_reaches(
    tool: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
    depth: f64,
    catalogue_limits: &[&str],
) -> bool {
    // Intersect installation reach with the catalogue's usable drill depth.
    let mut limits: Vec<Option<f64>> = vec![q_f64(tool, "reach_mm"), q_f64(tool, "max_depth_mm")];
    for &k in catalogue_limits {
        if let Some(v) = row.get(k) {
            limits.push(opt_f64(Some(v)));
        }
    }
    row.get("drill_socket_compatible").and_then(Value::as_bool) != Some(false)
        && depth.is_finite()
        && depth > 0.0
        && limits
            .into_iter()
            .all(|opt| opt.is_some_and(|v| v > 0.0 && depth <= v + 1e-8))
}

// py: lathe_cam/axial_holes.py::spot_usable_mm @ 123f521a2245
pub fn spot_usable_mm(tool: &JsonMap<String, Value>, row: &JsonMap<String, Value>) -> f64 {
    let mut values: Vec<f64> = Vec::new();
    for opt in [q_f64(tool, "reach_mm"), q_f64(tool, "max_depth_mm")] {
        if let Some(v) = opt {
            if v > 0.0 {
                values.push(v);
            }
        }
    }
    for k in ["reach_mm", "max_depth_mm", "flute_length_mm"] {
        if let Some(v) = opt_f64(row.get(k)) {
            if v > 0.0 {
                values.push(v);
            }
        }
    }
    values.into_iter().reduce(f64::min).unwrap_or(0.0)
}

// py: lathe_cam/axial_holes.py::spot_depth_mm @ 048ed7a2d787
pub fn spot_depth_mm(pilot_radius: f64, spot_diameter: f64, usable: f64) -> f64 {
    2.0_f64
        .min(pilot_radius)
        .min(spot_diameter / 2.0)
        .min(usable - SPOT_ENTRY_CLEARANCE_MM)
}

// py: lathe_cam/axial_holes.py::_spot_tools @ 77d7df9a1c80
pub fn _spot_tools(
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    pilot: f64,
) -> ScResult<Vec<JsonMap<String, Value>>> {
    // Check spot-drill reach against its own cone, not the complete bore.
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let mut out = Vec::new();
    for t in candidates_hook(config, machine, "center_drill", material)? {
        let Some(dia) = q_f64(&t, "drill_dia_mm") else {
            continue;
        };
        if dia <= 0.0 || q_f64(&t, "point_angle_deg") != Some(90.0) {
            continue;
        }
        if dia / 2.0 < 2.0_f64.min(pilot) - 1e-9 {
            continue;
        }
        let aid = t.get("assembly_id").and_then(Value::as_str).unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if _mounting_limit(&t, row, machine).is_some() {
            continue;
        }
        let need = SPOT_ENTRY_CLEARANCE_MM
            + MIN_SPOT_DEPTH_MM.min(spot_depth_mm(pilot, dia, f64::INFINITY));
        if _drill_reaches(
            &t,
            row,
            need,
            &["reach_mm", "max_depth_mm", "flute_length_mm"],
        ) {
            out.push(t);
        }
    }
    Ok(out)
}

// py: lathe_cam/axial_holes.py::_size_drill_entry_blocker @ 695bd2c39a3e
#[allow(clippy::too_many_arguments)]
pub fn _size_drill_entry_blocker(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    ids: &[Value],
    bars: &[JsonMap<String, Value>],
    hi: f64,
    lo: f64,
    through: bool,
    diameter: f64,
    stock_front_z: Option<f64>,
) -> ScResult<Option<JsonMap<String, Value>>> {
    // The blocker of a through bore that a drill of its smallest diameter makes except at a wider entry
    // (step-classifier#103).
    if !through {
        return Ok(None);
    }
    let radius = diameter / 2.0;
    let entry_rows: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("kind").and_then(Value::as_str) != Some("bore")
                && points_zr(f).iter().any(|p| p.1 > radius + 1e-7)
        })
        .collect();
    if entry_rows.is_empty() {
        return Ok(None);
    }
    let floor = entry_rows
        .iter()
        .flat_map(|f| points_zr(f).into_iter().map(|p| p.0))
        .reduce(f64::min)
        .unwrap_or(hi);
    let entry_ids: BTreeSet<String> = entry_rows.iter().map(|f| feature_id_str(f)).collect();
    let walls: Vec<&JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            f.get("side").and_then(Value::as_str) == Some("id")
                && f.get("kind").and_then(Value::as_str) != Some("bore")
                && !entry_ids.contains(&feature_id_str(f))
        })
        .collect();
    if walls.iter().any(|f| {
        let pts = points_zr(f);
        !pts.is_empty()
            && pts
                .iter()
                .map(|p| p.0)
                .reduce(f64::min)
                .is_some_and(|m| m > floor - 1e-7)
    }) {
        // A narrow section above the entry floor: not one drilled hole behind one entry.
        return Ok(None);
    }
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let entry = match stock_front_z {
        Some(sf) if sf.is_finite() => (hi + 2.0).max(sf),
        _ => hi + 2.0,
    };
    let end = lo - BREAK_THROUGH_MM;
    let mut drills: Vec<JsonMap<String, Value>> = Vec::new();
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
            if (d - diameter).abs() < 1e-7
                && 0.0 < angle
                && angle < 180.0
                && _mounting_limit(&tool, row, machine).is_none()
                && _drill_reaches(
                    &tool,
                    row,
                    entry - end + d / 2.0 / (angle / 2.0).to_radians().tan(),
                    &["reach_mm", "max_depth_mm", "flute_length_mm"],
                )
                && pilot_fits_envelope(bores, d / 2.0, end, angle)
            {
                drills.push(tool);
            }
        }
    }
    if drills.is_empty() {
        return Ok(None);
    }
    let drill = py_sorted_by_key(
        drills,
        |t| {
            (
                tier_rank(Some(t)),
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
    let drill_aid = drill
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let to_buy = val_is_truthy(drill.get("procurement"))
        || rows
            .get(&drill_aid)
            .and_then(|r| r.get("stocked"))
            .and_then(Value::as_bool)
            == Some(false);
    let top = entry_rows
        .iter()
        .flat_map(|f| points_zr(f).into_iter().map(|p| 2.0 * p.1))
        .reduce(f64::max)
        .unwrap_or(diameter);
    let kinds: BTreeSet<&str> = entry_rows
        .iter()
        .filter_map(|f| f.get("kind").and_then(Value::as_str))
        .collect();
    let all_cone_kinds =
        !kinds.is_empty() && kinds.iter().all(|k| matches!(*k, "taper_bore" | "chamfer"));
    let name = if all_cone_kinds {
        "entry cone"
    } else {
        "entry bore"
    };
    let mut values = JsonMap::new();
    values.insert("bore_diameter_mm".to_string(), Value::from(top));
    values.insert("pilot_diameter_mm".to_string(), Value::from(diameter));
    values.insert(
        "required_reach_mm".to_string(),
        Value::from(py_round(hi - floor, 6)),
    );
    values.insert("drill_diameter_mm".to_string(), Value::from(diameter));
    values.insert(
        "drill_reach_mm".to_string(),
        Value::from(py_round(entry - end, 6)),
    );
    let sizes: Vec<f64> = bars
        .iter()
        .filter_map(|t| q_f64(t, "min_bore_mm"))
        .collect();
    let min_size = sizes.iter().copied().reduce(f64::min);
    if let Some(ms) = min_size {
        values.insert("smallest_bar_bore_mm".to_string(), Value::from(ms));
    }
    // The tools that were tried (d2o#674): the drill that makes the hole, and the bar of the smallest bore.
    let mut drill_attempt_vals = JsonMap::new();
    drill_attempt_vals.insert("diameter_mm".to_string(), Value::from(diameter));
    drill_attempt_vals.insert(
        "reach_mm".to_string(),
        Value::from(py_round(entry - end, 6)),
    );
    let mut drill_attempt = JsonMap::new();
    drill_attempt.insert("assembly_id".to_string(), Value::String(drill_aid.clone()));
    drill_attempt.insert("role".to_string(), Value::String("drill".to_string()));
    drill_attempt.insert("owned".to_string(), Value::from(!to_buy));
    drill_attempt.insert("fits".to_string(), Value::from(true));
    drill_attempt.insert(
        "reason".to_string(),
        Value::String("drills_the_hole".to_string()),
    );
    drill_attempt.insert("values".to_string(), Value::Object(drill_attempt_vals));
    let mut attempts: Vec<Value> = vec![Value::Object(drill_attempt)];
    if let Some(ms) = min_size {
        let smallest: Vec<&JsonMap<String, Value>> = bars
            .iter()
            .filter(|t| q_f64(t, "min_bore_mm").is_some_and(|v| v == ms))
            .collect();
        let sorted_small = py_sorted_by_key(
            smallest,
            |t| {
                (
                    tier_rank(Some(t)),
                    t.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string(),
                )
            },
            false,
        );
        if let Some(t) = sorted_small.first() {
            let mut bv = JsonMap::new();
            bv.insert(
                "min_bore_mm".to_string(),
                Value::from(q_f64(t, "min_bore_mm").unwrap_or(ms)),
            );
            let mut ba = JsonMap::new();
            ba.insert(
                "assembly_id".to_string(),
                Value::String(
                    t.get("assembly_id")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_string(),
                ),
            );
            ba.insert("role".to_string(), Value::String("bore".to_string()));
            ba.insert(
                "owned".to_string(),
                Value::from(!val_is_truthy(t.get("procurement"))),
            );
            ba.insert("fits".to_string(), Value::from(false));
            ba.insert(
                "reason".to_string(),
                Value::String("min_bore_above_hole".to_string()),
            );
            ba.insert("values".to_string(), Value::Object(bv));
            attempts.push(Value::Object(ba));
        }
    }
    let source = if to_buy {
        "a catalogue drill to buy"
    } else {
        "owned"
    };
    let cone = all_cone_kinds && hi - floor > 1e-6;
    let mut handoff = JsonMap::new();
    handoff.insert(
        "kind".to_string(),
        Value::String(if cone { "entry_cone" } else { "entry_bore" }.to_string()),
    );
    handoff.insert("z0_mm".to_string(), Value::from(py_round(floor, 6)));
    handoff.insert("z1_mm".to_string(), Value::from(py_round(hi, 6)));
    handoff.insert(
        "large_diameter_mm".to_string(),
        Value::from(py_round(top, 6)),
    );
    handoff.insert(
        "small_diameter_mm".to_string(),
        Value::from(py_round(diameter, 6)),
    );
    handoff.insert("depth_mm".to_string(), Value::from(py_round(hi - floor, 6)));
    handoff.insert("end".to_string(), Value::String("front".to_string()));
    handoff.insert(
        "feature_ids".to_string(),
        Value::Array(
            entry_rows
                .iter()
                .map(|f| Value::String(feature_id_str(f)))
                .collect(),
        ),
    );
    if cone {
        let ang = py_round(
            2.0 * ((top - diameter) / 2.0).atan2(hi - floor).to_degrees(),
            6,
        );
        handoff.insert("cone_included_angle_deg".to_string(), Value::from(ang));
        values.insert("cone_included_angle_deg".to_string(), Value::from(ang));
    }
    let mut all_fids = ids.to_vec();
    for f in &entry_rows {
        all_fids.push(Value::String(feature_id_str(f)));
    }
    let suffix = match min_size {
        Some(ms) => format!("; the smallest bar bore is {} mm.", fmt_g(ms)),
        None => "; no boring bar is available.".to_string(),
    };
    let message = format!(
        "The {} mm drill {} ({}) drills the {} mm hole through {} mm. The {} ({} to {} mm, {} mm deep) needs a boring bar that enters the {} mm hole and reaches {} mm{}",
        fmt_g(diameter),
        drill_aid,
        source,
        fmt_g(diameter),
        fmt_g(hi - lo),
        name,
        fmt_g(top),
        fmt_g(diameter),
        fmt_g(hi - floor),
        fmt_g(diameter),
        fmt_g(hi - floor),
        suffix
    );
    let mut blocker = JsonMap::new();
    blocker.insert(
        "code".to_string(),
        Value::String("no_compatible_bore_tool".to_string()),
    );
    blocker.insert("tool_role".to_string(), Value::String("boring".to_string()));
    blocker.insert(
        "detail".to_string(),
        Value::String("entry_bore_tool_unavailable".to_string()),
    );
    blocker.insert("handoff".to_string(), Value::Object(handoff));
    blocker.insert("feature_ids".to_string(), Value::Array(all_fids));
    blocker.insert("values".to_string(), Value::Object(values));
    blocker.insert("tool_attempts".to_string(), Value::Array(attempts));
    blocker.insert("message".to_string(), Value::String(message));
    Ok(Some(blocker))
}

// py: lathe_cam/axial_holes.py::_select_through_size_tools @ 819e39fe668a
pub fn _select_through_size_tools(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    tolerance_grade: &str,
    pilot: f64,
) -> ScResult<Option<HoleSelectionResult>> {
    // Select drilling or annular reaming only after boring access fails.
    if !_straight_through_bore(features, bores) {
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
    let ids = unique_ids(bores);
    let entry = hi + 2.0;
    let end = lo - BREAK_THROUGH_MM;
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();

    let drill_fits = |tool: &JsonMap<String, Value>, size: f64| -> bool {
        let (Some(d), Some(angle)) = (q_f64(tool, "drill_dia_mm"), q_f64(tool, "point_angle_deg"))
        else {
            return false;
        };
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            return false;
        };
        (d - size).abs() < 1e-7
            && 0.0 < angle
            && angle < 180.0
            && _mounting_limit(tool, row, machine).is_none()
            && _drill_reaches(
                tool,
                row,
                entry - end + d / 2.0 / (angle / 2.0).to_radians().tan(),
                &["reach_mm", "max_depth_mm", "flute_length_mm"],
            )
            && pilot_fits_envelope(bores, d / 2.0, end, angle)
    };

    let mat_val = material.clone();
    let rank =
        |tool: &JsonMap<String, Value>| -> (i64, (PyFloat, PyFloat), bool, bool, PyFloat, String) {
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string();
            let (c0, c1) = job_cost(
                Some(tool),
                rows.get(&aid),
                Some(machine),
                &mat_val,
                "drill",
                entry - end,
                q_f64(tool, "drill_dia_mm").unwrap_or(0.0),
            );
            (
                tier_rank(Some(tool)),
                (PyFloat(c0), PyFloat(c1)),
                val_is_truthy(tool.get("procurement")),
                q_f64(tool, "point_angle_deg") != Some(140.0),
                PyFloat(q_f64(tool, "max_depth_mm").unwrap_or(f64::INFINITY)),
                aid,
            )
        };

    let mut drills: Vec<JsonMap<String, Value>> = Vec::new();
    for role in ["drill", "pilot_drill"] {
        drills.extend(candidates_hook(config, machine, role, material)?);
    }
    let exact: Vec<JsonMap<String, Value>> = drills
        .iter()
        .filter(|t| drill_fits(t, diameter) && 2.0 * pilot <= diameter + 1e-8)
        .cloned()
        .collect();
    let mut selected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    let allowance: Option<f64>;
    let drill: JsonMap<String, Value>;
    let note: String;
    let strategy: &str;
    if tolerance_grade == "standard" && !exact.is_empty() {
        drill = py_sorted_by_key(exact, &rank, false)
            .into_iter()
            .next()
            .unwrap();
        allowance = None;
        note = format!(
            "No compatible boring bar reaches the {} mm through bore. The {} mm drill finishes the standard tolerance diameter under ISO 2768-m.",
            fmt_g(hi - lo),
            fmt_g(diameter)
        );
        strategy = "drill_to_size";
    } else {
        let mut reamers: Vec<(JsonMap<String, Value>, JsonMap<String, Value>, f64)> = Vec::new();
        for tool in candidates_hook(config, machine, "ream", material)? {
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            let size = q_f64(&tool, "drill_dia_mm");
            let a = opt_f64(row.get("reaming_allowance_mm")).unwrap_or(REAMING_ALLOWANCE_MM);
            let lead = opt_f64(row.get("lead_length_mm"));
            let (Some(sz), Some(ld)) = (size, lead) else {
                continue;
            };
            if ld < 0.0
                || !(3.0 <= sz && sz <= 25.0)
                || (sz - diameter).abs() > 1e-7
                || row.get("tolerance_class").and_then(Value::as_str) != Some("H7")
                || _mounting_limit(&tool, row, machine).is_some()
                || !(0.0 < a && a < diameter)
                || !_drill_reaches(&tool, row, entry - end + ld, &["reach_mm", "max_depth_mm"])
            {
                continue;
            }
            let pilots: Vec<JsonMap<String, Value>> = drills
                .iter()
                .filter(|t| drill_fits(t, diameter - a))
                .cloned()
                .collect();
            if !pilots.is_empty() && 2.0 * pilot <= diameter - a + 1e-8 {
                let best_pilot = py_sorted_by_key(pilots, &rank, false)
                    .into_iter()
                    .next()
                    .unwrap();
                reamers.push((tool, best_pilot, a));
            }
        }
        if reamers.is_empty() {
            let max_drill_dia = drills
                .iter()
                .filter_map(|t| q_f64(t, "drill_dia_mm"))
                .reduce(f64::max)
                .unwrap_or(0.0);
            let exact_rows: Vec<&JsonMap<String, Value>> = drills
                .iter()
                .filter_map(|t| {
                    let d = q_f64(t, "drill_dia_mm")?;
                    if (d - diameter).abs() >= 1e-7 {
                        return None;
                    }
                    let aid = t.get("assembly_id").and_then(Value::as_str)?;
                    let r = rows.get(aid)?;
                    opt_f64(r.get("max_depth_mm"))?;
                    Some(r)
                })
                .collect();
            let mounts: Vec<&JsonMap<String, Value>> = drills
                .iter()
                .filter_map(|t| {
                    if q_f64(t, "drill_dia_mm") != Some(diameter) {
                        return None;
                    }
                    let aid = t.get("assembly_id").and_then(Value::as_str)?;
                    let r = rows.get(aid)?;
                    if r.get("drill_socket_compatible").and_then(Value::as_bool) != Some(false) {
                        return None;
                    }
                    let md = q_f64(t, "max_depth_mm")?;
                    if md >= entry - end {
                        Some(r)
                    } else {
                        None
                    }
                })
                .collect();
            // Do not emit a bogus drill/reamer missing-tool blocker on oversized bores (e.g.
            // Ø100 mm) that exceed every crib drill and reamer diameter; let the caller emit
            // an honest `no_compatible_bore_tool` blocker instead.
            if exact_rows.is_empty()
                && mounts.is_empty()
                && diameter > max_drill_dia.max(25.0) + 1e-7
            {
                return Ok(None);
            }
            let mut detail = String::new();
            if let Some(row) = sc_py::py_max_by_key(exact_rows.iter().copied(), |r| {
                PyFloat(opt_f64(r.get("max_depth_mm")).unwrap_or(0.0))
            }) {
                let max_d = opt_f64(row.get("max_depth_mm")).unwrap_or(0.0);
                let tail = if val_is_truthy(row.get("morse_taper")) {
                    format!(
                        "Its {} shank goes in the {} socket with the {} reducing sleeve.",
                        row.get("morse_taper").and_then(Value::as_str).unwrap_or(""),
                        row.get("socket").and_then(Value::as_str).unwrap_or(""),
                        row.get("morse_sleeve")
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                            .unwrap_or("no")
                    )
                } else if row.get("shank_mm").is_some_and(|v| !v.is_null())
                    && val_is_truthy(row.get("socket"))
                {
                    format!(
                        "Its {} mm socket is {}. Its reduction sleeve is {}.",
                        fmt_g(opt_f64(row.get("shank_mm")).unwrap_or(0.0)),
                        row.get("socket").and_then(Value::as_str).unwrap_or(""),
                        row.get("reduction_sleeve")
                            .and_then(Value::as_str)
                            .filter(|s| !s.is_empty())
                            .unwrap_or("not required")
                    )
                } else {
                    String::new()
                };
                detail = format!(
                    " The catalogue {} mm drill has {} mm usable depth. {}",
                    fmt_g(diameter),
                    fmt_g(max_d),
                    tail
                );
            }
            let mounting_note = if let Some(m0) = mounts.first() {
                format!(
                    " The {} drill needs socket {} and {}.",
                    m0.get("assembly_id").and_then(Value::as_str).unwrap_or(""),
                    m0.get("socket").and_then(Value::as_str).unwrap_or(""),
                    m0.get("reduction_sleeve")
                        .and_then(Value::as_str)
                        .filter(|s| !s.is_empty())
                        .unwrap_or("a matching shank")
                )
            } else {
                String::new()
            };
            let mut vals = JsonMap::new();
            vals.insert("bore_diameter_mm".to_string(), Value::from(diameter));
            vals.insert("hole_depth_mm".to_string(), Value::from(hi - lo));
            let mut blocker = JsonMap::new();
            blocker.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            blocker.insert(
                "detail".to_string(),
                Value::String("through_bore_tool_unavailable".to_string()),
            );
            blocker.insert("tool_role".to_string(), Value::String("drill".to_string()));
            blocker.insert("values".to_string(), Value::Object(vals));
            blocker.insert(
                "message".to_string(),
                Value::String(format!(
                    "The {} mm through bore needs {} mm reach plus entry and breakthrough clearance. No compatible tool meets the diameter, tolerance, and usable depth limits. The drill and reamer must also meet the shank, socket, and reduction sleeve limits.{}{}",
                    fmt_g(diameter),
                    fmt_g(hi - lo),
                    detail,
                    mounting_note
                )),
            );
            blocker.insert("feature_ids".to_string(), Value::Array(ids));
            return Ok(Some((IndexMap::new(), vec![blocker], None)));
        }
        let (reamer, chosen_drill, chosen_allowance) = py_sorted_by_key(
            reamers,
            |item| {
                (
                    tier_rank(Some(&item.0)),
                    PyFloat(purchase_cost(Some(&item.0))),
                    val_is_truthy(item.0.get("procurement")),
                    PyFloat(q_f64(&item.0, "max_depth_mm").unwrap_or(f64::INFINITY)),
                    item.0
                        .get("assembly_id")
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
        selected.insert("ream".to_string(), reamer);
        drill = chosen_drill;
        allowance = Some(chosen_allowance);
        let reason = if tolerance_grade != "standard" {
            format!("The {tolerance_grade} tolerance grade needs H7 reaming.")
        } else {
            "No exact size drill meets the usable depth limit.".to_string()
        };
        note = format!(
            "No compatible boring bar reaches the {} mm through bore. {} The pilot drill leaves {} mm diametral allowance for the {} mm H7 reamer.",
            fmt_g(hi - lo),
            reason,
            fmt_g(chosen_allowance),
            fmt_g(diameter)
        );
        strategy = "drill_and_ream";
    }
    let drill_aid = drill
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let drill_dia = q_f64(&drill, "drill_dia_mm").unwrap_or(diameter);
    let drill_angle = q_f64(&drill, "point_angle_deg").unwrap_or(118.0);
    selected.insert("drill".to_string(), drill);
    if drill_aid != "drill_udrill_20" {
        let spots = _spot_tools(config, machine, material, drill_dia / 2.0)?;
        if spots.is_empty() {
            let mut blocker = JsonMap::new();
            blocker.insert(
                "code".to_string(),
                Value::String("tool_missing_for_feature".to_string()),
            );
            blocker.insert(
                "message".to_string(),
                Value::String(
                    "The through bore needs a turret spot drill with sufficient reach for its cone."
                        .to_string(),
                ),
            );
            blocker.insert("feature_ids".to_string(), Value::Array(ids));
            return Ok(Some((IndexMap::new(), vec![blocker], None)));
        }
        let spot = py_sorted_by_key(
            spots,
            |t| {
                (
                    tier_rank(Some(t)),
                    PyFloat(purchase_cost(Some(t))),
                    val_is_truthy(t.get("procurement")),
                )
            },
            false,
        )
        .into_iter()
        .next()
        .unwrap();
        selected.insert("center_drill".to_string(), spot);
    }
    let mut plan = JsonMap::new();
    plan.insert("pilot_radius_mm".to_string(), Value::from(drill_dia / 2.0));
    plan.insert("entry_z_mm".to_string(), Value::from(entry));
    plan.insert("full_end_z_mm".to_string(), Value::from(end));
    plan.insert("point_angle_deg".to_string(), Value::from(drill_angle));
    plan.insert("through".to_string(), Value::from(true));
    plan.insert("depth_mm".to_string(), Value::from(hi - lo));
    plan.insert(
        "bore_feature_id".to_string(),
        Value::String(feature_id_str(&bores[0])),
    );
    plan.insert(
        "size_strategy".to_string(),
        Value::String(strategy.to_string()),
    );
    plan.insert(
        "tolerance_grade".to_string(),
        Value::String(tolerance_grade.to_string()),
    );
    plan.insert(
        "reaming_allowance_mm".to_string(),
        allowance.map(Value::from).unwrap_or(Value::Null),
    );
    plan.insert("notes".to_string(), Value::Array(vec![Value::String(note)]));
    Ok(Some((selected, Vec::new(), Some(plan))))
}

// py: lathe_cam/axial_holes.py::_run_features @ a25f29f7621f
pub fn _run_features(
    features: &[JsonMap<String, Value>],
    bore: &JsonMap<String, Value>,
) -> Vec<JsonMap<String, Value>> {
    // Retain one run's profiles and bottom wall, with its analytic ID segments.
    let source: BTreeSet<String> = source_edges_vec(bore).into_iter().collect();
    let points = points_zr(bore);
    let openings = openings_vec(bore);
    let mut group: Vec<JsonMap<String, Value>> = features
        .iter()
        .filter(|f| {
            !matches!(
                f.get("kind").and_then(Value::as_str),
                Some("bore" | "centre_hole")
            ) && source_edges_vec(f).iter().any(|e| source.contains(e))
        })
        .cloned()
        .collect();
    if let (Some(&first_pt), Some(&last_pt)) = (points.first(), points.last()) {
        for f in features {
            let wall = points_zr(f);
            if f.get("side").and_then(Value::as_str) == Some("radial_wall")
                && wall.len() >= 2
                && wall.iter().map(|p| p.1).reduce(f64::min).unwrap_or(1.0) < 1e-7
            {
                let max_wall_r = wall.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
                let matches_closed_end =
                    [(-1_i64, first_pt), (1_i64, last_pt)]
                        .iter()
                        .any(|(sign, end)| {
                            !openings.contains(sign)
                                && (wall[0].0 - end.0).abs() < 1e-7
                                && (max_wall_r - end.1).abs() < 1e-7
                        });
                if matches_closed_end && !group.contains(f) {
                    group.push(f.clone());
                }
            }
        }
        if let Some(boss) = find_blind_bore_central_boss(features, std::slice::from_ref(bore)) {
            if !group.contains(&boss.annular_floor) {
                group.push(boss.annular_floor);
            }
            for w in boss.boss_walls {
                if !group.contains(&w) {
                    group.push(w);
                }
            }
            if let Some(top) = boss.boss_top {
                if !group.contains(&top) {
                    group.push(top);
                }
            }
        }
    }
    if bore.get("kind").and_then(Value::as_str) == Some("centre_hole")
        || !val_is_truthy(bore.get("segments"))
    {
        group.push(bore.clone());
        return group;
    }
    let mut base = JsonMap::new();
    for (k, v) in bore {
        if k != "segments" {
            base.insert(k.clone(), v.clone());
        }
    }
    if let Some(segs) = bore.get("segments").and_then(Value::as_array) {
        for seg_val in segs {
            let Some(e) = seg_val.as_object() else {
                continue;
            };
            let mut item = base.clone();
            let seg_pts = points_zr(e);
            if let Some(pts_v) = e.get("points_zr") {
                item.insert("points_zr".to_string(), pts_v.clone());
            }
            if let Some(kind_v) = e.get("kind") {
                item.insert("profile_kind".to_string(), kind_v.clone());
            }
            if let Some(z0) = e.get("z_min_mm") {
                item.insert("z0_mm".to_string(), z0.clone());
            }
            if let Some(z1) = e.get("z_max_mm") {
                item.insert("z1_mm".to_string(), z1.clone());
            }
            if let Some(eid) = e.get("edge_id") {
                item.insert("source_edges".to_string(), Value::Array(vec![eid.clone()]));
            }
            let min_r = seg_pts.iter().map(|p| p.1).reduce(f64::min).unwrap_or(0.0);
            let max_r = seg_pts.iter().map(|p| p.1).reduce(f64::max).unwrap_or(0.0);
            item.insert("diameter_min_mm".to_string(), Value::from(2.0 * min_r));
            item.insert("diameter_max_mm".to_string(), Value::from(2.0 * max_r));
            group.push(item);
        }
    }
    group
}

// py: lathe_cam/axial_holes.py::_mounting_limit @ b6651596a988
pub fn _mounting_limit(
    tool: &JsonMap<String, Value>,
    row: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
) -> Option<&'static str> {
    // Require the actual shank, a compatible socket, and any reduction sleeve.
    let raw_shanks: Vec<Option<&Value>> = vec![row.get("actual_shank_mm")];
    let q_actual = q_val(tool, "actual_shank_mm");
    let q_shank = q_val(tool, "shank_diameter_mm");
    let mut shanks: Vec<Value> = Vec::new();
    for s in raw_shanks {
        if let Some(v) = s {
            if !v.is_null() {
                shanks.push(v.clone());
            }
        }
    }
    if let Some(v) = q_actual {
        if !v.is_null() {
            shanks.push(v);
        }
    }
    if let Some(v) = q_shank {
        if !v.is_null() {
            shanks.push(v);
        }
    }
    let actual = if !shanks.is_empty() && shanks.iter().all(finite) {
        shanks.iter().filter_map(Value::as_f64).reduce(f64::max)
    } else {
        None
    };
    let sock_key = row.get("socket").and_then(Value::as_str);
    let mut socket: Option<JsonMap<String, Value>> = sock_key.and_then(|k| {
        machine
            .get("sockets")
            .and_then(Value::as_object)
            .and_then(|s| s.get(k))
            .and_then(Value::as_object)
            .cloned()
    });
    if socket.is_none() {
        // A socket that D2O lacks but can buy (a sleeve of the tool catalogue, step-classifier#174).
        let purchase = holding_purchase(row, Some(machine));
        let Some(sock) = purchase
            .as_object()
            .and_then(|p| p.get("socket"))
            .and_then(Value::as_object)
            .cloned()
        else {
            return Some("socket");
        };
        socket = Some(sock);
    }
    let socket_map = socket.as_ref().unwrap();
    if val_is_truthy(row.get("morse_taper")) {
        return morse_fit(row, Some(socket_map));
    }
    if let Some(span) = row.get("drill_chuck_range_mm").filter(|v| !v.is_null()) {
        if socket_map.get("bore_mm").is_none_or(Value::is_null) {
            let Some(arr) = span.as_array() else {
                return Some("drill chuck range");
            };
            if arr.len() != 2 || !arr.iter().all(finite) {
                return Some("drill chuck range");
            }
            let (Some(lo), Some(hi), Some(act)) =
                (opt_f64(arr.first()), opt_f64(arr.get(1)), actual)
            else {
                return Some("drill chuck range");
            };
            if !(lo - 1e-7 <= act && act <= hi + 1e-7) {
                return Some("drill chuck range");
            }
            return None;
        }
    }
    let bore = opt_f64(socket_map.get("bore_mm"));
    let (Some(act), Some(br)) = (actual, bore) else {
        return Some("shank");
    };
    if act <= 0.0 || act > br + 1e-7 {
        return Some("shank");
    }
    if act < br - 1e-7 {
        let sleeve_str = row
            .get("reduction_sleeve")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some((s1, s2)) = parse_sleeve_spec(sleeve_str) else {
            return Some("reduction sleeve");
        };
        if (s1 - br).abs() > 1e-7 || (s2 - act).abs() > 1e-7 {
            return Some("reduction sleeve");
        }
    }
    None
}

// py: lathe_cam/axial_holes.py::centre_drill_polygon @ 92660a6ad21c
pub fn centre_drill_polygon(
    row: &sc_py::JsonMap<String, sc_py::Value>,
) -> sc_py::ScResult<Vec<(f64, f64)>> {
    // Finite DIN 333 form A pilot and 60 degree countersink; form B adds the 120 degree
    // protecting chamfer from the seat diameter to the body (step-classifier#189).
    let get_f64 = |k: &str| -> sc_py::ScResult<f64> {
        row.get(k)
            .and_then(sc_py::Value::as_f64)
            .ok_or_else(|| sc_py::ScError::KeyError(k.to_string()))
    };
    let radius = get_f64("drill_dia_mm")? / 2.0;
    let body = get_f64("actual_shank_mm")? / 2.0;
    let point_angle_deg = get_f64("point_angle_deg")?;
    let point = radius / (point_angle_deg / 2.0).to_radians().tan();
    let seat = get_f64("pilot_length_mm")?;
    let countersink_angle_deg = get_f64("countersink_angle_deg")?;
    let rim = row
        .get("countersink_diameter_mm")
        .filter(|v| !v.is_null())
        .and_then(sc_py::Value::as_f64);
    let chamfer_angle = row
        .get("chamfer_angle_deg")
        .and_then(sc_py::Value::as_f64)
        .filter(|&a| a != 0.0);
    if let (Some(rim), Some(chamfer_angle_deg)) = (rim, chamfer_angle) {
        let knee = seat + (rim / 2.0 - radius) / (countersink_angle_deg / 2.0).to_radians().tan();
        let end = knee + (body - rim / 2.0) / (chamfer_angle_deg / 2.0).to_radians().tan();
        return Ok(vec![
            (0.0, 0.0),
            (point, radius),
            (seat, radius),
            (knee, rim / 2.0),
            (end, body),
            (end, 0.0),
        ]);
    }
    let end = seat + (body - radius) / (countersink_angle_deg / 2.0).to_radians().tan();
    Ok(vec![
        (0.0, 0.0),
        (point, radius),
        (seat, radius),
        (end, body),
        (end, 0.0),
    ])
}

// py: lathe_cam/axial_holes.py::qualified_centre_polygon @ ec6cb79cde4a
pub fn qualified_centre_polygon(
    tool: &crate::cam_resources::ToolContract,
    points: &[(f64, f64)],
) -> bool {
    // Qualify only the complete catalogue pilot and countersink polygon.
    if tool.role.as_deref() != Some("center_drill") {
        return false;
    }
    let row = match tool.source.restore() {
        Ok(src) => src
            .as_object()
            .and_then(|m| m.get("iso_assembly"))
            .and_then(sc_py::Value::as_object)
            .cloned()
            .unwrap_or_default(),
        Err(_) => return false,
    };
    let keys = [
        "drill_dia_mm",
        "actual_shank_mm",
        "point_angle_deg",
        "pilot_length_mm",
        "countersink_angle_deg",
    ];
    if row.get("tool_kind").and_then(sc_py::Value::as_str) != Some("centre_drill")
        || keys
            .iter()
            .any(|k| !row.get(*k).is_some_and(crate::cam_resources::finite))
    {
        return false;
    }
    let drill_dia_mm = row["drill_dia_mm"].as_f64().unwrap();
    let actual_shank_mm = row["actual_shank_mm"].as_f64().unwrap();
    let point_angle_deg = row["point_angle_deg"].as_f64().unwrap();
    let pilot_length_mm = row["pilot_length_mm"].as_f64().unwrap();
    let countersink_angle_deg = row["countersink_angle_deg"].as_f64().unwrap();
    if !(0.0 < drill_dia_mm && drill_dia_mm < actual_shank_mm)
        || !(0.0 < point_angle_deg && point_angle_deg < 180.0)
        || countersink_angle_deg != 60.0
        || pilot_length_mm <= drill_dia_mm / 2.0 / (point_angle_deg / 2.0).to_radians().tan()
    {
        return false;
    }
    let Ok(expected) = centre_drill_polygon(&row) else {
        return false;
    };
    points.len() == expected.len()
        && points
            .iter()
            .zip(expected.iter())
            .all(|(a, b)| dist2(*a, *b) < 1e-8)
}

// py: lathe_cam/axial_holes.py::sweep_centre_polygon @ 47a189c16638
pub fn sweep_centre_polygon(
    polygon: &[(f64, f64)],
    start: (f64, f64),
    end: (f64, f64),
    tool: &crate::cam_resources::ToolContract,
) -> sc_py::ScResult<sc_occ::TopoDS::TopoDS_Shape> {
    // Sweep each convex pilot or countersink section, then unite all sections.
    if !qualified_centre_polygon(tool, polygon) {
        return Err(sc_py::ScError::ValueError(
            "centre drill polygon does not match the catalogue dimensions".to_string(),
        ));
    }
    let mut sections: Vec<sc_occ::TopoDS::TopoDS_Shape> = Vec::new();
    let n = polygon.len();
    for i in 0..n.saturating_sub(2) {
        let a = polygon[i];
        let b = polygon[i + 1];
        let mut piece: Vec<(f64, f64)> = Vec::new();
        for p in [(a.0, 0.0), a, b, (b.0, 0.0)] {
            if !piece.iter().any(|&q| q.0 == p.0 && q.1 == p.1) {
                piece.push(p);
            }
        }
        sections.push(crate::turning_axis::signed_sweep_section(
            &piece, start, end, None,
        )?);
    }
    let mut iter = sections.into_iter();
    let mut merged = iter
        .next()
        .ok_or_else(|| sc_py::ScError::ValueError("empty centre drill sections".to_string()))?;
    for section in iter {
        merged = crate::milling_sweep::boolean("fuse", &merged, &section)?;
    }
    let mut united =
        sc_occ::ShapeUpgrade::ShapeUpgrade_UnifySameDomain::new(&merged, true, true, false)
            .map_err(|e| sc_py::ScError::custom("OccError", e.to_string()))?;
    united
        .Build()
        .map_err(|e| sc_py::ScError::custom("OccError", e.to_string()))?;
    united
        .Shape()
        .map_err(|e| sc_py::ScError::custom("OccError", e.to_string()))
}

// py: lathe_cam/axial_holes.py::centre_seat_deviation_mm @ d628b07e4b1b
pub fn centre_seat_deviation_mm(bore: &JsonMap<String, Value>) -> Option<f64> {
    // Largest radial distance between the modelled seat and a 60 degree cone (None: no seat line).
    if let Some(v) = bore.get("seat_deviation_mm") {
        return opt_f64(Some(v));
    }
    let ang = opt_f64(bore.get("seat_angle_deg")).unwrap_or(60.0);
    if (ang - 60.0).abs() <= 1e-5 {
        Some(0.0)
    } else {
        None
    }
}

// py: lathe_cam/axial_holes.py::_select_centre_tool @ 2e85d9ac4024
pub fn _select_centre_tool(
    features: &[JsonMap<String, Value>],
    bore: &JsonMap<String, Value>,
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
) -> ScResult<HoleSelectionResult> {
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let ids = unique_ids(features);
    let issues = axial_profile_blockers(features);
    if !issues.is_empty() {
        return Ok((IndexMap::new(), issues, None));
    }
    let mut fit: Vec<JsonMap<String, Value>> = Vec::new();
    let mut limit: Option<String> = Some("pilot diameter".to_string());
    let mut sizes: Vec<f64> = Vec::new();
    let mut short: Vec<JsonMap<String, Value>> = Vec::new();
    let mut other_form = false;
    let bore_z0 = req_f64(bore, "z0_mm")?;
    let bore_z1 = req_f64(bore, "z1_mm")?;
    let bore_dmax = req_f64(bore, "diameter_max_mm")?;
    let bore_pilot = opt_f64(bore.get("pilot_diameter_mm")).unwrap_or(0.0);
    let bore_form = bore.get("centre_form").and_then(Value::as_str);
    let bore_csink = opt_f64(bore.get("countersink_diameter_mm")).unwrap_or(0.0);
    for tool in candidates_hook(config, machine, "center_drill", material)? {
        let aid = tool
            .get("assembly_id")
            .and_then(Value::as_str)
            .unwrap_or("");
        let Some(row) = rows.get(aid) else {
            continue;
        };
        if row.get("tool_kind").and_then(Value::as_str) != Some("centre_drill")
            || opt_f64(row.get("countersink_angle_deg")) != Some(60.0)
        {
            continue;
        }
        let standard = row.get("standard").and_then(Value::as_str).unwrap_or("");
        if bore_form == Some("R") && !standard.contains("form R") {
            limit = Some("centre form R".to_string());
            continue;
        }
        let Some(size) = q_f64(&tool, "drill_dia_mm") else {
            continue;
        };
        if (size - bore_pilot).abs() > CENTRE_PILOT_MATCH_MM + 1e-9 {
            continue;
        }
        // A form B hole has the 120 degree protecting chamfer; a form A drill leaves it uncut, and a form B drill
        // cuts one into a form A hole (step-classifier#189). The seat must end at the drill's chamfer diameter.
        let is_b = standard.contains("form B");
        if (bore_form == Some("B")) != is_b {
            other_form = true;
            continue;
        }
        if is_b
            && (opt_f64(row.get("countersink_diameter_mm")).unwrap_or(0.0) - bore_csink).abs()
                > CENTRE_SEAT_TOL_MM + CENTRE_PILOT_MATCH_MM
        {
            other_form = true;
            continue;
        }
        sizes.push(size);
        limit = _mounting_limit(&tool, row, machine).map(String::from);
        if limit.is_some() {
            continue;
        }
        limit = Some("usable depth".to_string());
        if !_drill_reaches(
            &tool,
            row,
            bore_z1 - bore_z0,
            &["reach_mm", "max_depth_mm", "flute_length_mm"],
        ) {
            short.push(row.clone());
            continue;
        }
        if bore_dmax > opt_f64(row.get("actual_shank_mm")).unwrap_or(0.0) + 1e-7 {
            limit = Some("countersink diameter".to_string());
            continue;
        }
        fit.push(tool);
    }
    if fit.is_empty() && sizes.is_empty() && other_form {
        limit = Some(format!(
            "centre form {}",
            if bore_form == Some("B") { "B" } else { "A" }
        ));
    }
    let seat_angle = opt_f64(bore.get("seat_angle_deg")).unwrap_or(60.0);
    let mut values = JsonMap::new();
    values.insert("pilot_diameter_mm".to_string(), Value::from(bore_pilot));
    values.insert("hole_depth_mm".to_string(), Value::from(bore_z1 - bore_z0));
    values.insert(
        "countersink_diameter_mm".to_string(),
        Value::from(bore_dmax),
    );
    values.insert("seat_angle_deg".to_string(), Value::from(seat_angle));
    let seat_off = centre_seat_deviation_mm(bore);
    if seat_off.is_none_or(|off| off > CENTRE_SEAT_TOL_MM)
        || (sizes.is_empty() && fit.is_empty() && limit.as_deref() == Some("pilot diameter"))
    {
        values.insert(
            "pilot_match_tolerance_mm".to_string(),
            Value::from(CENTRE_PILOT_MATCH_MM),
        );
        values.insert(
            "seat_match_tolerance_mm".to_string(),
            Value::from(CENTRE_SEAT_TOL_MM),
        );
        values.insert(
            "seat_deviation_mm".to_string(),
            seat_off.map(Value::from).unwrap_or(Value::Null),
        );
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        blocker.insert(
            "detail".to_string(),
            Value::String("centre_hole_not_standard".to_string()),
        );
        blocker.insert(
            "tool_role".to_string(),
            Value::String("center_drill".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(format!(
                "The centre hole has a {} mm pilot and a {} degree seat. A DIN 333 centre drill cuts a standard pilot (within {} mm) and a 60 degree seat (within {} mm).",
                fmt_g(bore_pilot),
                fmt_g(seat_angle),
                fmt_g(CENTRE_PILOT_MATCH_MM),
                fmt_g(CENTRE_SEAT_TOL_MM)
            )),
        );
        blocker.insert("feature_ids".to_string(), Value::Array(ids));
        blocker.insert("values".to_string(), Value::Object(values));
        return Ok((IndexMap::new(), vec![blocker], None));
    }
    let pilot_depth = opt_f64(bore.get("seat_start_z_mm")).map(|s| s - bore_z0);
    if fit.is_empty() && limit.as_deref() == Some("usable depth") && !short.is_empty() {
        if let Some(pdepth) = pilot_depth {
            let max_pilot_len = |r: &JsonMap<String, Value>| -> f64 {
                if let Some(arr) = r.get("pilot_length_range_mm").and_then(Value::as_array) {
                    if let Some(m) = arr.iter().filter_map(|v| opt_f64(Some(v))).reduce(f64::max) {
                        return m;
                    }
                }
                opt_f64(r.get("pilot_length_mm")).unwrap_or(0.0)
            };
            let row = sc_py::py_max_by_key(short.iter(), |r| PyFloat(max_pilot_len(r))).unwrap();
            let cut = max_pilot_len(row);
            if pdepth > cut + 1e-7 {
                let desig_val = row.get("designation").cloned().unwrap_or(Value::Null);
                let desig_str = row
                    .get("designation")
                    .and_then(Value::as_str)
                    .unwrap_or("None");
                values.insert("designation".to_string(), desig_val);
                values.insert(
                    "pilot_depth_mm".to_string(),
                    Value::from(py_round(pdepth, 6)),
                );
                values.insert("drill_pilot_length_mm".to_string(), Value::from(cut));
                values.insert(
                    "usable_depth_mm".to_string(),
                    row.get("max_depth_mm").cloned().unwrap_or(Value::Null),
                );
                let mut blocker = JsonMap::new();
                blocker.insert(
                    "code".to_string(),
                    Value::String("tool_missing_for_feature".to_string()),
                );
                blocker.insert(
                    "detail".to_string(),
                    Value::String("centre_hole_pilot_too_deep".to_string()),
                );
                blocker.insert(
                    "tool_role".to_string(),
                    Value::String("center_drill".to_string()),
                );
                blocker.insert(
                    "message".to_string(),
                    Value::String(format!(
                        "The centre hole is a DIN 333 {} hole, but its pilot is {:.2} mm deep. The {} centre drill cuts a pilot of {} mm at most. With options.standard_centre_holes the engine makes the standard {} hole as a part change.",
                        desig_str,
                        pdepth,
                        desig_str,
                        fmt_g(cut),
                        desig_str
                    )),
                );
                blocker.insert("feature_ids".to_string(), Value::Array(ids));
                blocker.insert("values".to_string(), Value::Object(values));
                return Ok((IndexMap::new(), vec![blocker], None));
            }
        }
    }
    if fit.is_empty() {
        let lim_str = limit.as_deref().unwrap_or("shank");
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        blocker.insert(
            "detail".to_string(),
            Value::String("centre_drill_unavailable".to_string()),
        );
        blocker.insert(
            "tool_role".to_string(),
            Value::String("center_drill".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(format!(
                "The centre hole needs a DIN 333 centre drill with a {} mm pilot. No catalogue centre drill meets the {} limit.",
                fmt_g(bore_pilot),
                lim_str
            )),
        );
        blocker.insert("feature_ids".to_string(), Value::Array(ids));
        blocker.insert("values".to_string(), Value::Object(values));
        return Ok((IndexMap::new(), vec![blocker], None));
    }
    let tool = py_sorted_by_key(
        fit,
        |t| {
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                val_is_truthy(t.get("procurement")),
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
    let aid = tool
        .get("assembly_id")
        .and_then(Value::as_str)
        .unwrap_or("");
    let row = rows
        .get(aid)
        .ok_or_else(|| ScError::KeyError(aid.to_string()))?;
    let seat_start = req_f64(bore, "seat_start_z_mm")?;
    let pilot_len = req_f64(row, "pilot_length_mm")?;
    let tip = bore_z0.max(seat_start - pilot_len);
    let mut selected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    selected.insert("center_drill".to_string(), tool);
    let mut plan = JsonMap::new();
    plan.insert("centre_hole".to_string(), Value::from(true));
    plan.insert(
        "bore_feature_id".to_string(),
        Value::String(feature_id_str(bore)),
    );
    plan.insert("entry_z_mm".to_string(), Value::from(bore_z1 + 2.0));
    plan.insert("tip_end_z_mm".to_string(), Value::from(tip));
    Ok((selected, Vec::new(), Some(plan)))
}

// py: lathe_cam/axial_holes.py::_point_size_change @ 9c9bdae3dfd1
#[allow(clippy::too_many_arguments)]
pub fn _point_size_change<K: Ord>(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    pointed: &[JsonMap<String, Value>],
    point_end: &impl Fn(&JsonMap<String, Value>) -> f64,
    angle: f64,
    cone: &JsonMap<String, Value>,
    rank: &impl Fn(&JsonMap<String, Value>) -> K,
    grade: &str,
    size_limits: Option<&JsonMap<String, Value>>,
    general_tolerance: Option<&str>,
) -> Option<(JsonMap<String, Value>, Vec<JsonMap<String, Value>>)> {
    // (drill, size changes) when no drill of the cone point fits between the cone and the bore above it (#221).
    let cone_z1 = opt_f64(cone.get("z1_mm"))?;
    let sorted = py_sorted_by_key(
        pointed.to_vec(),
        |t| (PyFloat(q_f64(t, "drill_dia_mm").unwrap_or(0.0)), rank(t)),
        false,
    );
    for tool in sorted {
        let Some(d) = q_f64(&tool, "drill_dia_mm") else {
            continue;
        };
        let narrow: Vec<&JsonMap<String, Value>> = features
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
                let unique_r: BTreeSet<i64> = pts
                    .iter()
                    .map(|p| (py_round(p.1, 7) * 1e7).round() as i64)
                    .collect();
                let min_z = pts.iter().map(|p| p.0).reduce(f64::min).unwrap_or(0.0);
                unique_r.len() == 1 && pts[0].1 < d / 2.0 - 1e-7 && min_z >= cone_z1 - 1e-7
            })
            .collect();
        let mut changes: Vec<JsonMap<String, Value>> = Vec::new();
        let mut broke = false;
        for f in narrow {
            let pts = points_zr(f);
            let radius = pts[0].1;
            let fid = feature_id_str(f);
            let (limits, source) = if let Some(arr) = size_limits
                .and_then(|sl| sl.get(&fid))
                .and_then(Value::as_array)
                .filter(|a| a.len() == 2)
            {
                if let (Some(l0), Some(l1)) = (opt_f64(arr.first()), opt_f64(arr.get(1))) {
                    (Some([l0, l1]), "feature_tolerance")
                } else {
                    (None, "")
                }
            } else if grade == "standard" {
                (
                    general_limits(2.0 * radius, general_tolerance),
                    "general_tolerance",
                )
            } else {
                (None, "")
            };
            let Some(lim) = limits else {
                broke = true;
                break;
            };
            if d - 2.0 * radius > lim[1] + 1e-9 {
                broke = true;
                break;
            }
            let min_z = pts.iter().map(|p| p.0).reduce(f64::min).unwrap_or(0.0);
            let max_z = pts.iter().map(|p| p.0).reduce(f64::max).unwrap_or(0.0);
            let mut ch = JsonMap::new();
            ch.insert("feature_id".to_string(), Value::String(fid));
            ch.insert(
                "nominal_diameter_mm".to_string(),
                Value::from(py_round(2.0 * radius, 6)),
            );
            ch.insert("made_diameter_mm".to_string(), Value::from(d));
            ch.insert("z_from_mm".to_string(), Value::from(py_round(min_z, 6)));
            ch.insert("z_to_mm".to_string(), Value::from(py_round(max_z, 6)));
            ch.insert(
                "tolerance_mm".to_string(),
                Value::Array(vec![
                    Value::from(py_round(lim[0], 6)),
                    Value::from(py_round(lim[1], 6)),
                ]),
            );
            ch.insert(
                "tolerance_source".to_string(),
                Value::String(source.to_string()),
            );
            changes.push(ch);
        }
        if broke || changes.is_empty() {
            continue;
        }
        let spans: Vec<(f64, f64, f64)> = changes
            .iter()
            .map(|c| {
                (
                    opt_f64(c.get("z_from_mm")).unwrap_or(0.0),
                    opt_f64(c.get("z_to_mm")).unwrap_or(0.0),
                    opt_f64(c.get("nominal_diameter_mm")).unwrap_or(0.0) / 2.0,
                )
            })
            .collect();
        let widened = |p: (f64, f64)| -> (f64, f64) {
            if spans
                .iter()
                .any(|&(lo, hi, r)| lo - 1e-7 <= p.0 && p.0 <= hi + 1e-7 && (p.1 - r).abs() < 1e-6)
            {
                (p.0, d / 2.0)
            } else {
                p
            }
        };
        let opened: Vec<JsonMap<String, Value>> = bores
            .iter()
            .map(|b| {
                let mut nb = b.clone();
                let wpts: Vec<Value> = points_zr(b)
                    .into_iter()
                    .map(widened)
                    .map(|(z, r)| Value::Array(vec![Value::from(z), Value::from(r)]))
                    .collect();
                nb.insert("points_zr".to_string(), Value::Array(wpts));
                nb
            })
            .collect();
        if pilot_fits_envelope(&opened, d / 2.0, point_end(&tool), angle) {
            return Some((tool, changes));
        }
    }
    None
}

// py: lathe_cam/axial_holes.py::_select_blind_size_tool @ 85ec4168e709
pub fn _select_blind_size_tool(
    features: &[JsonMap<String, Value>],
    bores: &[JsonMap<String, Value>],
    config: &JsonMap<String, Value>,
    machine: &JsonMap<String, Value>,
    material: &Value,
    grade: &str,
    pilot: f64,
) -> ScResult<Option<HoleSelectionResult>> {
    // An exact drill can finish a constant blind hole with its matching point.
    let cylinders: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| {
            let dmin = opt_f64(f.get("diameter_min_mm")).unwrap_or(0.0);
            let dmax = opt_f64(f.get("diameter_max_mm")).unwrap_or(0.0);
            (dmax - dmin).abs() < 1e-7
        })
        .collect();
    let cones: Vec<&JsonMap<String, Value>> = bores
        .iter()
        .filter(|f| opt_f64(f.get("diameter_min_mm")).unwrap_or(1.0) < 1e-7)
        .collect();
    if grade != "standard"
        || cones.len() != 1
        || cylinders.is_empty()
        || bores
            .iter()
            .any(|f| f.get("topology").and_then(Value::as_str) != Some("blind"))
        || !internal_walls(features).is_empty()
    {
        return Ok(None);
    }
    let diameter = req_f64(cylinders[0], "diameter_min_mm")?;
    if cylinders.iter().any(|f| {
        opt_f64(f.get("diameter_min_mm")).is_none_or(|d| (d - diameter).abs() > 1e-7)
            || opt_f64(f.get("diameter_max_mm")).is_none_or(|d| (d - diameter).abs() > 1e-7)
    }) {
        return Ok(None);
    }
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
    let cone = cones[0];
    let cone_z0 = req_f64(cone, "z0_mm")?;
    let cone_z1 = req_f64(cone, "z1_mm")?;
    let angle = (2.0 * (diameter / 2.0).atan2(cone_z1 - cone_z0)).to_degrees();
    let rows_list = tool_rows(machine)?;
    let rows: IndexMap<String, JsonMap<String, Value>> = rows_list
        .into_iter()
        .filter_map(|r| {
            let aid = r.get("assembly_id")?.as_str()?.to_string();
            Some((aid, r))
        })
        .collect();
    let mut fit: Vec<JsonMap<String, Value>> = Vec::new();
    let mut limit = "diameter or point angle";
    for role in ["drill", "pilot_drill"] {
        for tool in candidates_hook(config, machine, role, material)? {
            let (Some(d), Some(a)) = (
                q_f64(&tool, "drill_dia_mm"),
                q_f64(&tool, "point_angle_deg"),
            ) else {
                continue;
            };
            if (d - diameter).abs() > 1e-7 || !point_matches(diameter, angle, a) {
                continue;
            }
            let aid = tool
                .get("assembly_id")
                .and_then(Value::as_str)
                .unwrap_or("");
            let Some(row) = rows.get(aid) else {
                continue;
            };
            if let Some(lim) = _mounting_limit(&tool, row, machine) {
                limit = lim;
                continue;
            }
            limit = "usable depth";
            if 2.0 * pilot <= diameter + 1e-7
                && _drill_reaches(
                    &tool,
                    row,
                    hi + 2.0 - lo,
                    &["reach_mm", "max_depth_mm", "flute_length_mm"],
                )
                && pilot_fits_envelope(bores, d / 2.0, _point_end(cone, diameter, angle, a), a)
            {
                fit.push(tool);
            }
        }
    }
    let ids = unique_ids(bores);
    if fit.is_empty() {
        let mut vals = JsonMap::new();
        vals.insert("bore_diameter_mm".to_string(), Value::from(diameter));
        vals.insert("hole_depth_mm".to_string(), Value::from(hi - lo));
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        blocker.insert(
            "detail".to_string(),
            Value::String("drill_unavailable".to_string()),
        );
        blocker.insert("tool_role".to_string(), Value::String("drill".to_string()));
        blocker.insert("values".to_string(), Value::Object(vals));
        blocker.insert(
            "message".to_string(),
            Value::String(format!(
                "The {} mm blind bore needs a matching drill with {} mm usable depth. The catalogue drill fails the {} limit.",
                fmt_g(diameter),
                fmt_g(hi + 2.0 - lo),
                limit
            )),
        );
        blocker.insert("feature_ids".to_string(), Value::Array(ids));
        return Ok(Some((IndexMap::new(), vec![blocker], None)));
    }
    let drill = py_sorted_by_key(
        fit,
        |t| {
            (
                tier_rank(Some(t)),
                PyFloat(purchase_cost(Some(t))),
                val_is_truthy(t.get("procurement")),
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
    let spots = _spot_tools(config, machine, material, diameter / 2.0)?;
    if spots.is_empty() {
        let mut blocker = JsonMap::new();
        blocker.insert(
            "code".to_string(),
            Value::String("tool_missing_for_feature".to_string()),
        );
        blocker.insert(
            "message".to_string(),
            Value::String(
                "The blind bore needs a compatible spot drill and reduction sleeve.".to_string(),
            ),
        );
        blocker.insert("feature_ids".to_string(), Value::Array(ids));
        return Ok(Some((IndexMap::new(), vec![blocker], None)));
    }
    let a = q_f64(&drill, "point_angle_deg").unwrap_or(angle);
    let mut notes = vec![Value::String(
        "The matching drill finishes the constant blind bore and its source point.".to_string(),
    )];
    let end = _point_end(cone, diameter, angle, a);
    let mut point_zone_zr: Option<Value> = None;
    if (a - angle).abs() > 1e-5 {
        notes.push(Value::String(format!(
            "The drawn point is {angle:.2} degrees; the {} degree drill point makes it within {} mm and stays inside it.",
            fmt_g(a),
            fmt_g(POINT_LENGTH_MATCH_MM)
        )));
        // The band between the drawn cone and the drill cone: the verification does not compare it (fast_check).
        let tip = end - diameter / 2.0 / (a / 2.0).to_radians().tan();
        point_zone_zr = Some(Value::Array(vec![
            Value::Array(vec![Value::from(py_round(cone_z0, 6)), Value::from(0.0)]),
            Value::Array(vec![
                Value::from(py_round(cone_z1, 6)),
                Value::from(py_round(diameter / 2.0, 6)),
            ]),
            Value::Array(vec![
                Value::from(py_round(end, 6)),
                Value::from(py_round(diameter / 2.0, 6)),
            ]),
            Value::Array(vec![Value::from(py_round(tip, 6)), Value::from(0.0)]),
        ]));
    }
    let mut selected: IndexMap<String, JsonMap<String, Value>> = IndexMap::new();
    selected.insert("drill".to_string(), drill);
    selected.insert(
        "center_drill".to_string(),
        spots.into_iter().next().unwrap(),
    );
    let mut plan = JsonMap::new();
    plan.insert("pilot_radius_mm".to_string(), Value::from(diameter / 2.0));
    plan.insert("entry_z_mm".to_string(), Value::from(hi + 2.0));
    plan.insert("full_end_z_mm".to_string(), Value::from(end));
    plan.insert("point_angle_deg".to_string(), Value::from(a));
    plan.insert("through".to_string(), Value::from(false));
    plan.insert("depth_mm".to_string(), Value::from(hi - lo));
    plan.insert(
        "bore_feature_id".to_string(),
        Value::String(feature_id_str(&bores[0])),
    );
    plan.insert(
        "size_strategy".to_string(),
        Value::String("drill_to_size".to_string()),
    );
    plan.insert("notes".to_string(), Value::Array(notes));
    if let Some(pz) = point_zone_zr {
        plan.insert("point_zone_zr".to_string(), pz);
    }
    Ok(Some((selected, Vec::new(), Some(plan))))
}
