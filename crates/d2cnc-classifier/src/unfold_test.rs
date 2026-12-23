//! Connected developable thickness-shell unfold test and flat-profile proof.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use indexmap::IndexMap;
use sc_py::{py_round, py_sum_f64, JsonMap, PyFloat, Value};

use crate::boundary_extent::boundary_interval;
use crate::debug_log::DebugLog;
use crate::models::{FaceFeature, StepGeometry, TestResult};
use crate::profile_geometry::{dot as pg_dot, transverse_frame, unit as pg_unit};
use crate::rolled_shell::{cone_thickness_pairs, rolled_shell_evidence, rolled_unfold_result};
use crate::sheet_countersinks::sheet_countersinks;
use crate::sheet_tolerances::BEND_SKIN_TOLERANCE_MM;

pub const FLAT_CUT_COVERAGE_THRESHOLD: f64 = 0.70;
pub const FLAT_CUT_REFOLD_THRESHOLD: f64 = 0.97;
pub const FLAT_CUT_NONDEVELOPABLE_MAX: f64 = 0.05;

fn f64_key(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

fn dir_hash_key(d: (f64, f64, f64)) -> (u64, u64, u64) {
    (f64_key(d.0), f64_key(d.1), f64_key(d.2))
}

fn is_truthy(v: Option<&Value>) -> bool {
    match v {
        None | Some(Value::Null) => false,
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0) != 0.0,
        Some(Value::String(s)) => !s.is_empty(),
        Some(Value::Array(a)) => !a.is_empty(),
        Some(Value::Object(m)) => !m.is_empty(),
    }
}

// py: classifier/unfold_test.py::flat_cut_only_metrics @ 637d862035c4
pub fn flat_cut_only_metrics(details: &JsonMap<String, Value>) -> bool {
    let bend_count = details
        .get("bend_pair_count")
        .and_then(Value::as_i64)
        .unwrap_or(0)
        + details
            .get("sharp_bend_count")
            .and_then(Value::as_i64)
            .unwrap_or(0);
    let dominant_none = details
        .get("dominant_thickness")
        .map(|v| v.is_null())
        .unwrap_or(true);
    if bend_count != 0 || dominant_none || is_truthy(details.get("rolled_shell")) {
        return false;
    }
    if details.get("flat_profile_verified") == Some(&Value::Bool(false)) {
        return false;
    }
    if let Some(pairs) = details.get("pairs").and_then(Value::as_array) {
        if pairs
            .iter()
            .any(|p| p.get("kind").and_then(Value::as_str) != Some("plane"))
        {
            return false;
        }
    }
    let coverage = details
        .get("thickness_coverage")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let connected = details
        .get("connected_coverage")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let refold = details
        .get("refold_match")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    let nondevelopable = details
        .get("nondevelopable_ratio")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    coverage >= FLAT_CUT_COVERAGE_THRESHOLD
        && connected >= FLAT_CUT_COVERAGE_THRESHOLD
        && refold >= FLAT_CUT_REFOLD_THRESHOLD
        && nondevelopable <= FLAT_CUT_NONDEVELOPABLE_MAX
}

// py: classifier/unfold_test.py::run_unfold_test @ 098ea544a88a
pub fn run_unfold_test(geometry: &StepGeometry, debug: Option<&mut DebugLog>) -> TestResult {
    if let Some(rolled) = rolled_shell_evidence(geometry, false) {
        let result = rolled_unfold_result(&rolled);
        return _finish(result.passed, result.confidence, result.details, debug);
    }
    let diagonal = _diagonal(geometry);
    let absolute_tolerance = (diagonal * 1e-5).max(1e-8);
    let raw_pairs = _thickness_pairs(&geometry.face_features, absolute_tolerance);
    let mut pairs = _overlapping_skin_pairs(geometry, &raw_pairs, absolute_tolerance);
    pairs.extend(cone_thickness_pairs(geometry, absolute_tolerance));
    let mut cluster = _dominant_thickness_cluster(&pairs);

    // On a narrow ring the cylindrical rim pair can outweigh the planar skins.
    // Prefer the planar separation only when every boundary proves that extrusion.
    // Note: `_flat_profile_edge_faces` (`_plate_walls`) requires EVERY planar face parallel to
    // the plate normal to sit at the extreme bounds `span.0` or `span.1`. Any normal group with
    // interior planar faces (e.g. hundreds of cutout side walls across a perforated panel) can
    // never satisfy `_flat_profile_edge_faces`, so skip such groups before O(G^2) pairing.
    let mut planar_pairs: Vec<JsonMap<String, Value>> = Vec::new();
    let planes: Vec<FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|face| face.surface_type == "plane" && face.normal.is_some())
        .cloned()
        .collect();
    for group in _grouped_faces(&planes, |face| _direction_key(face.normal.unwrap())) {
        if group.len() < 2 {
            continue;
        }
        if let Some(rep_n) = group[0].normal {
            let mut w_min = f64::INFINITY;
            let mut w_max = f64::NEG_INFINITY;
            for f in &group {
                let w = _dot(f.center, rep_n);
                if w < w_min {
                    w_min = w;
                }
                if w > w_max {
                    w_max = w;
                }
            }
            let span_tol = ((w_max - w_min) * 1e-4).max(1e-3);
            let all_at_extremes = group.iter().all(|f| {
                let w = _dot(f.center, rep_n);
                (w - w_min).abs() <= span_tol || (w_max - w).abs() <= span_tol
            });
            if !all_at_extremes {
                continue;
            }
        }
        _collect_planar_thickness_pairs(&group, absolute_tolerance, false, &mut planar_pairs);
    }
    let planar_cluster = _dominant_thickness_cluster(&planar_pairs);
    if !planar_cluster.is_empty() {
        let pt_vals: Vec<f64> = planar_cluster
            .iter()
            .map(|p| p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0))
            .collect();
        let pt_wts: Vec<f64> = planar_cluster
            .iter()
            .map(|p| p.get("weight").and_then(Value::as_f64).unwrap_or(0.0))
            .collect();
        let planar_thickness = _weighted_mean(&pt_vals, &pt_wts);
        if _flat_profile_edge_faces(geometry, &planar_cluster, Some(planar_thickness)).is_some() {
            cluster = planar_cluster;
        }
    }

    let total_area = geometry.surface_area.unwrap_or(0.0).max(1e-12);
    if cluster.is_empty() {
        let details = _details(
            0.0,
            None,
            0,
            0.0,
            false,
            "no_consistent_thickness_pairs",
            Vec::new(),
            JsonMap::new(),
        );
        return _finish(false, 0.0, details, debug);
    }

    // Near-concentric bend skins (simplified catalog models) are bends within the shop tolerance (#70).
    let init_vals: Vec<f64> = cluster
        .iter()
        .map(|p| p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0))
        .collect();
    let init_wts: Vec<f64> = cluster
        .iter()
        .map(|p| p.get("weight").and_then(Value::as_f64).unwrap_or(0.0))
        .collect();
    let sheet_thickness = _weighted_mean(&init_vals, &init_wts);
    let (toleranced, outside_tolerance) = _toleranced_bend_pairs(
        geometry,
        &cluster,
        Some(sheet_thickness),
        *BEND_SKIN_TOLERANCE_MM,
    );
    let mut combined = cluster;
    combined.extend(toleranced);
    cluster = _normalize_cylindrical_pairs(&combined, &geometry.face_features);

    let mut paired_faces: BTreeSet<i64> = BTreeSet::new();
    for pair in &cluster {
        for k in ["first", "second"] {
            if let Some(idx) = pair.get(k).and_then(Value::as_i64) {
                paired_faces.insert(idx);
            }
        }
    }
    let paired_area = py_sum_f64(
        paired_faces
            .iter()
            .filter_map(|&idx| geometry.face_features.get(idx as usize).map(|f| f.area)),
        0.0,
    );
    let thicknesses: Vec<f64> = cluster
        .iter()
        .map(|p| p.get("thickness").and_then(Value::as_f64).unwrap_or(0.0))
        .collect();
    let weights: Vec<f64> = cluster
        .iter()
        .map(|p| p.get("weight").and_then(Value::as_f64).unwrap_or(0.0))
        .collect();
    let thickness = _weighted_mean(&thicknesses, &weights);
    let raw_coverage = (paired_area / total_area).min(1.0);

    // Cut rims / hole walls never enter thickness pairs, but they are expected on a
    // constant-thickness blank. Once skins prove the sheet, credit those ribbons so
    // high-perimeter frames are not diluted below the coverage bars.
    let flat_edges = _flat_profile_edge_faces(geometry, &cluster, Some(thickness));
    let mut edge_faces: BTreeSet<i64> = BTreeSet::new();
    if let Some(ref fe) = flat_edges {
        edge_faces = fe.clone();
    } else if raw_coverage >= 0.50 {
        edge_faces = _thickness_edge_faces(geometry, &paired_faces, Some(thickness));
    }
    let edge_area = py_sum_f64(
        edge_faces
            .iter()
            .filter_map(|&idx| geometry.face_features.get(idx as usize).map(|f| f.area)),
        0.0,
    );
    let coverage = (paired_area / (total_area - edge_area).max(1e-12)).min(1.0);
    let variation = _relative_deviation(&thicknesses, thickness);
    let bend_pairs: Vec<JsonMap<String, Value>> = cluster
        .iter()
        .filter(|p| p.get("kind").and_then(Value::as_str) == Some("cylinder"))
        .cloned()
        .collect();
    let sharp_bends = _sharp_bends(geometry, &cluster);
    let connected_area = if flat_edges.is_some() {
        (total_area - edge_area).max(1e-12)
    } else {
        total_area
    };
    let connected_coverage = _connected_coverage(geometry, &paired_faces, connected_area);

    let mut paired_cones: BTreeSet<i64> = BTreeSet::new();
    for p in &cluster {
        if p.get("kind").and_then(Value::as_str) == Some("cone") {
            for k in ["first", "second"] {
                if let Some(idx) = p.get(k).and_then(Value::as_i64) {
                    paired_cones.insert(idx);
                }
            }
        }
    }
    let countersinks = if geometry
        .face_features
        .iter()
        .any(|face| face.surface_type == "cone")
    {
        sheet_countersinks(geometry, &cluster, Some(thickness))
    } else {
        Vec::new()
    };
    let mut countersink_faces: BTreeSet<i64> = BTreeSet::new();
    for item in &countersinks {
        if let Some(arr) = item.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_i64() {
                    countersink_faces.insert(id);
                }
            }
        }
    }
    // A free-form wall of a proven flat profile is a straight cut wall (#328): it is developable.
    let empty_set: BTreeSet<i64> = BTreeSet::new();
    let profile_walls = flat_edges.as_ref().unwrap_or(&empty_set);
    let nondevelopable_faces: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|face| {
            !matches!(face.surface_type.as_str(), "plane" | "cylinder")
                && !paired_cones.contains(&face.index)
                && !countersink_faces.contains(&face.index)
                && !profile_walls.contains(&face.index)
        })
        .collect();
    let nondevelopable_area = py_sum_f64(nondevelopable_faces.iter().map(|face| face.area), 0.0);
    let nondevelopable_ratio = (nondevelopable_area / total_area).min(1.0);
    let bend_graph_ok = if !bend_pairs.is_empty() {
        _bend_graph_supported(geometry, &bend_pairs, &paired_faces)
    } else {
        !sharp_bends.is_empty()
    };

    // The round-trip score is based only on measured shell consistency. No fixed
    // success value is assigned: thickness variation and unsupported surface area
    // directly reduce the refold agreement.
    let refold_match = (1.0 - variation * 4.0 - nondevelopable_ratio).max(0.0);
    let bend_count = bend_pairs.len() + sharp_bends.len();
    let unfolded = bend_count > 0 && bend_graph_ok && nondevelopable_ratio <= 0.05;
    let passed = coverage >= FLAT_CUT_COVERAGE_THRESHOLD
        && connected_coverage >= FLAT_CUT_COVERAGE_THRESHOLD
        && unfolded
        && refold_match >= FLAT_CUT_REFOLD_THRESHOLD;
    let confidence = (0.45 * coverage + 0.35 * connected_coverage + 0.20 * refold_match).min(0.99);

    let mut provisional = JsonMap::new();
    provisional.insert("dominant_thickness".to_string(), Value::from(thickness));
    provisional.insert("thickness_coverage".to_string(), Value::from(coverage));
    provisional.insert(
        "connected_coverage".to_string(),
        Value::from(connected_coverage),
    );
    provisional.insert("refold_match".to_string(), Value::from(refold_match));
    provisional.insert(
        "nondevelopable_ratio".to_string(),
        Value::from(nondevelopable_ratio),
    );
    provisional.insert(
        "bend_pair_count".to_string(),
        Value::from(bend_count as i64),
    );
    provisional.insert(
        "sharp_bend_count".to_string(),
        Value::from(sharp_bends.len() as i64),
    );
    if bend_count == 0 && !geometry.face_features.is_empty() {
        provisional.insert(
            "flat_profile_verified".to_string(),
            Value::Bool(flat_edges.is_some()),
        );
    }
    let flat_cut_only_supported = flat_cut_only_metrics(&provisional);
    let reason = if passed {
        "developable_shell_verified"
    } else if flat_cut_only_supported {
        "flat_cut_only_blank"
    } else if bend_count == 0 {
        "flat_stock_is_process_ambiguous"
    } else {
        "shell_or_bend_graph_rejected"
    };

    let mut sharp_bend_face_ids: BTreeSet<i64> = BTreeSet::new();
    let mut sharp_bend_edge_ids: BTreeSet<i64> = BTreeSet::new();
    for bend in &sharp_bends {
        if let Some(arr) = bend.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_i64() {
                    sharp_bend_face_ids.insert(id);
                }
            }
        }
        if let Some(arr) = bend.get("edge_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_i64() {
                    sharp_bend_edge_ids.insert(id);
                }
            }
        }
    }

    let mut extra = JsonMap::new();
    extra.insert(
        "connected_coverage".to_string(),
        Value::from(connected_coverage),
    );
    extra.insert("thickness_variation".to_string(), Value::from(variation));
    extra.insert(
        "nondevelopable_ratio".to_string(),
        Value::from(nondevelopable_ratio),
    );
    extra.insert(
        "nondevelopable_face_ids".to_string(),
        Value::Array(
            nondevelopable_faces
                .iter()
                .map(|face| Value::from(face.index))
                .collect(),
        ),
    );
    extra.insert(
        "sharp_bend_count".to_string(),
        Value::from(sharp_bends.len() as i64),
    );
    extra.insert(
        "sharp_bend_face_ids".to_string(),
        Value::Array(sharp_bend_face_ids.into_iter().map(Value::from).collect()),
    );
    extra.insert(
        "sharp_bend_edge_ids".to_string(),
        Value::Array(sharp_bend_edge_ids.into_iter().map(Value::from).collect()),
    );
    extra.insert(
        "raw_thickness_coverage".to_string(),
        Value::from(raw_coverage),
    );
    extra.insert(
        "thickness_edge_face_ids".to_string(),
        Value::Array(edge_faces.into_iter().map(Value::from).collect()),
    );
    extra.insert(
        "countersinks".to_string(),
        Value::Array(countersinks.into_iter().map(Value::Object).collect()),
    );
    extra.insert(
        "flat_cut_only_supported".to_string(),
        Value::Bool(flat_cut_only_supported),
    );
    if bend_count == 0 {
        extra.insert(
            "flat_profile_verified".to_string(),
            Value::Bool(flat_edges.is_some()),
        );
    }
    if let Some(bt) = _bend_tolerance_report(&cluster, &outside_tolerance) {
        extra.insert("bend_tolerance".to_string(), Value::Object(bt));
    }

    let details = _details(
        coverage,
        Some(thickness),
        bend_count as i64,
        refold_match,
        unfolded,
        reason,
        cluster,
        extra,
    );
    _finish(
        passed,
        if passed {
            confidence
        } else {
            coverage.max(connected_coverage)
        },
        details,
        debug,
    )
}

// py: classifier/unfold_test.py::_direction_key @ 4731518bddf6
pub fn _direction_key(direction: (f64, f64, f64)) -> (f64, f64, f64) {
    let mut values = [direction.0, direction.1, direction.2];
    for value in values {
        if value.abs() > 1e-12 {
            if value < 0.0 {
                values = [-values[0], -values[1], -values[2]];
            }
            break;
        }
    }
    (
        py_round(values[0], 6),
        py_round(values[1], 6),
        py_round(values[2], 6),
    )
}

// py: classifier/unfold_test.py::_grouped_faces @ deb8017bf867
pub fn _grouped_faces<F>(faces: &[FaceFeature], key_fn: F) -> Vec<Vec<FaceFeature>>
where
    F: Fn(&FaceFeature) -> (f64, f64, f64),
{
    let mut buckets: IndexMap<(u64, u64, u64), Vec<FaceFeature>> = IndexMap::new();
    for face in faces {
        let key = dir_hash_key(key_fn(face));
        buckets.entry(key).or_default().push(face.clone());
    }
    buckets.into_values().collect()
}

/// Sweep-line acceleration for parallel planar face pairs within one normal group.
///
/// Any valid pair passing `_plane_thickness_pair` satisfies `area_ratio >= 0.55` and
/// `lateral <= max(a1, a2).sqrt() * 0.75`. Since `a2 <= a1 / 0.55`, sorting by one transverse
/// coordinate `u` lets us break as soon as `u2 - u1 > (a1 / 0.55).sqrt() * 0.75` with zero
/// false negatives, turning O(G^2) into near-O(G log G) on densely perforated panels.
fn _collect_planar_thickness_pairs(
    group: &[FaceFeature],
    tolerance: f64,
    require_thin_face: bool,
    out: &mut Vec<JsonMap<String, Value>>,
) {
    if group.len() < 2 {
        return;
    }
    // Small groups stay direct to avoid sort overhead.
    if group.len() <= 32 {
        for (position, first) in group.iter().enumerate() {
            for second in &group[position + 1..] {
                if let Some(pair) =
                    _plane_thickness_pair(first, second, tolerance, require_thin_face)
                {
                    out.push(pair);
                }
            }
        }
        return;
    }
    let Some(rep_n) = group[0].normal else {
        return;
    };
    let (u_dir, v_dir) = transverse_frame(rep_n);
    // Choose whichever transverse axis has the wider spatial spread so thin-sheet cutout walls
    // (where one transverse axis is the 1.5 mm Z thickness!) sweep along the wide panel span.
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    let mut coords: Vec<(f64, f64, f64, usize)> = Vec::with_capacity(group.len());
    for (idx, f) in group.iter().enumerate() {
        let u = _dot(f.center, u_dir);
        let v = _dot(f.center, v_dir);
        let w = _dot(f.center, rep_n);
        if u < u_min {
            u_min = u;
        }
        if u > u_max {
            u_max = u;
        }
        if v < v_min {
            v_min = v;
        }
        if v > v_max {
            v_max = v;
        }
        coords.push((u, v, w, idx));
    }
    let use_u = (u_max - u_min) >= (v_max - v_min);
    if use_u {
        coords.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.3.cmp(&b.3)));
    } else {
        coords.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.3.cmp(&b.3)));
    }

    let mut matched_indices: Vec<(usize, usize)> = Vec::new();
    for i in 0..coords.len() {
        let (u1, v1, w1, idx1) = coords[i];
        let p1 = if use_u { u1 } else { v1 };
        let q1 = if use_u { v1 } else { u1 };
        let f1 = &group[idx1];
        // Exact mathematical upper bound on |u2 - u1| and |v2 - v1| for any pair with f1:
        // area_ratio = min(a1, a2) / max(a1, a2) >= 0.55 => max(a1, a2) <= a1 / 0.55.
        let max_char = (f1.area.max(0.0) / 0.55).sqrt();
        let max_lat = max_char * 0.75 + 1e-6;
        let max_w = if require_thin_face {
            max_char * 0.25 + 1e-6
        } else {
            f64::INFINITY
        };
        for &(u2, v2, w2, idx2) in &coords[i + 1..] {
            let p2 = if use_u { u2 } else { v2 };
            if p2 - p1 > max_lat {
                break;
            }
            let q2 = if use_u { v2 } else { u2 };
            if (q2 - q1).abs() > max_lat {
                continue;
            }
            if (w2 - w1).abs() > max_w {
                continue;
            }
            let (lo_idx, hi_idx) = if idx1 < idx2 { (idx1, idx2) } else { (idx2, idx1) };
            let f_lo = &group[lo_idx];
            let f_hi = &group[hi_idx];
            if _plane_thickness_pair(f_lo, f_hi, tolerance, require_thin_face).is_some() {
                matched_indices.push((lo_idx, hi_idx));
            }
        }
    }
    // Preserve exact original nested-loop pair ordering.
    matched_indices.sort_unstable();
    for (lo_idx, hi_idx) in matched_indices {
        if let Some(pair) =
            _plane_thickness_pair(&group[lo_idx], &group[hi_idx], tolerance, require_thin_face)
        {
            out.push(pair);
        }
    }
}

/// Sweep-line acceleration for coaxial cylindrical face pairs within one axis-direction group.
///
/// Any valid pair passing `_cylinder_thickness_pair` must have `_line_distance(o1, o2, d1) <= 10*tol`,
/// so sorting by the wider transverse axis of `axis_origin` breaks immediately on non-coaxial cylinders.
fn _collect_cylinder_thickness_pairs(
    group: &[FaceFeature],
    tolerance: f64,
    out: &mut Vec<JsonMap<String, Value>>,
) {
    if group.len() < 2 {
        return;
    }
    if group.len() <= 32 {
        for (position, first) in group.iter().enumerate() {
            for second in &group[position + 1..] {
                if let Some(pair) = _cylinder_thickness_pair(first, second, tolerance) {
                    out.push(pair);
                }
            }
        }
        return;
    }
    let Some(rep_d) = group[0].axis_direction else {
        return;
    };
    let (u_dir, v_dir) = transverse_frame(rep_d);
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    let mut items: Vec<(f64, f64, usize)> = Vec::with_capacity(group.len());
    for (idx, f) in group.iter().enumerate() {
        let Some(o) = f.axis_origin else {
            continue;
        };
        let u = _dot(o, u_dir);
        let v = _dot(o, v_dir);
        if u < u_min {
            u_min = u;
        }
        if u > u_max {
            u_max = u;
        }
        if v < v_min {
            v_min = v;
        }
        if v > v_max {
            v_max = v;
        }
        items.push((u, v, idx));
    }
    let use_u = (u_max - u_min) >= (v_max - v_min);
    if use_u {
        items.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.2.cmp(&b.2)));
    } else {
        items.sort_by(|a, b| a.1.total_cmp(&b.1).then_with(|| a.2.cmp(&b.2)));
    }
    let line_tol = tolerance * 10.0 + 1e-9;
    let mut matched: Vec<(usize, usize)> = Vec::new();
    for i in 0..items.len() {
        let (u1, v1, idx1) = items[i];
        let p1 = if use_u { u1 } else { v1 };
        let q1 = if use_u { v1 } else { u1 };
        for &(u2, v2, idx2) in &items[i + 1..] {
            let p2 = if use_u { u2 } else { v2 };
            if p2 - p1 > line_tol {
                break;
            }
            let q2 = if use_u { v2 } else { u2 };
            if (q2 - q1).abs() > line_tol {
                continue;
            }
            let (lo, hi) = if idx1 < idx2 { (idx1, idx2) } else { (idx2, idx1) };
            if _cylinder_thickness_pair(&group[lo], &group[hi], tolerance).is_some() {
                matched.push((lo, hi));
            }
        }
    }
    matched.sort_unstable();
    for (lo, hi) in matched {
        if let Some(pair) = _cylinder_thickness_pair(&group[lo], &group[hi], tolerance) {
            out.push(pair);
        }
    }
}

// py: classifier/unfold_test.py::_thickness_pairs @ 5ada5674694e
pub fn _thickness_pairs(faces: &[FaceFeature], tolerance: f64) -> Vec<JsonMap<String, Value>> {
    let mut pairs: Vec<JsonMap<String, Value>> = Vec::new();
    let planes: Vec<FaceFeature> = faces
        .iter()
        .filter(|face| face.surface_type == "plane" && face.normal.is_some())
        .cloned()
        .collect();
    let cylinders: Vec<FaceFeature> = faces
        .iter()
        .filter(|face| {
            face.surface_type == "cylinder"
                && face.axis_origin.is_some()
                && face.axis_direction.is_some()
                && face.radius.is_some()
        })
        .cloned()
        .collect();
    for group in _grouped_faces(&planes, |face| _direction_key(face.normal.unwrap())) {
        _collect_planar_thickness_pairs(&group, tolerance, true, &mut pairs);
    }
    for group in _grouped_faces(&cylinders, |face| {
        _direction_key(face.axis_direction.unwrap())
    }) {
        _collect_cylinder_thickness_pairs(&group, tolerance, &mut pairs);
    }
    pairs
}

// py: classifier/unfold_test.py::_plane_thickness_pair @ 87f1ba0188ed
pub fn _plane_thickness_pair(
    first: &FaceFeature,
    second: &FaceFeature,
    tolerance: f64,
    require_thin_face: bool,
) -> Option<JsonMap<String, Value>> {
    let area_ratio = first.area.min(second.area) / first.area.max(second.area).max(1e-12);
    if area_ratio < 0.55 {
        return None;
    }
    let n1 = first.normal?;
    let n2 = second.normal?;
    let alignment = _dot(n1, n2).abs();
    if alignment < 1.0 - 1e-6 {
        return None;
    }
    let delta = _subtract(second.center, first.center);
    let distance = _dot(delta, n1).abs();
    let lateral = (_dot(delta, delta) - distance * distance).max(0.0).sqrt();
    let characteristic = first.area.max(second.area).sqrt();
    // Reject cavity / opening spans: true wall thickness is much
    // smaller than the face extent. Opposite walls across a tray
    // opening are parallel and high-area, but they are not skins.
    if distance <= tolerance
        || lateral > characteristic * 0.75
        || (require_thin_face && distance > characteristic * 0.25)
    {
        return None;
    }
    Some(_pair(first, second, distance, "plane"))
}

// py: classifier/unfold_test.py::_cylinder_thickness_pair @ 367991df5e95
pub fn _cylinder_thickness_pair(
    first: &FaceFeature,
    second: &FaceFeature,
    tolerance: f64,
) -> Option<JsonMap<String, Value>> {
    let area_ratio = first.area.min(second.area) / first.area.max(second.area).max(1e-12);
    // Concentric bend skins have areas proportional to radius. A
    // normal Ri≈t bend can therefore have an inner/outer area ratio
    // near 0.5 while still being an exact thickness pair.
    if area_ratio < 0.01 {
        return None;
    }
    let d1 = first.axis_direction?;
    let d2 = second.axis_direction?;
    let o1 = first.axis_origin?;
    let o2 = second.axis_origin?;
    let r1 = first.radius?;
    let r2 = second.radius?;
    if _dot(d1, d2).abs() < 1.0 - 1e-6 {
        return None;
    }
    if _line_distance(o1, o2, d1) > tolerance * 10.0 {
        return None;
    }
    let distance = (r1 - r2).abs();
    if distance <= tolerance {
        return None;
    }
    // Inner/outer skins of one bend share an axial span. Coaxial
    // fillets at opposite ends of a U-frame share an infinite axis
    // line but must not form a thickness pair across open air.
    if !_cylinder_intervals_overlap(first, second, distance) {
        return None;
    }
    Some(_pair(first, second, distance, "cylinder"))
}

// py: classifier/unfold_test.py::_overlapping_skin_pairs @ ba6c10f28c9d
pub fn _overlapping_skin_pairs(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    tolerance: f64,
) -> Vec<JsonMap<String, Value>> {
    let boundary_points = |face: &FaceFeature| -> Vec<(f64, f64, f64)> {
        let mut points: Vec<(f64, f64, f64)> = Vec::new();
        if let Some(edge_ids) = geometry.face_edges.get(&face.index) {
            for &edge_id in edge_ids {
                if (edge_id as usize) >= geometry.edge_features.len() {
                    continue;
                }
                let edge = &geometry.edge_features[edge_id as usize];
                for &vertex in &edge.vertex_ids {
                    if let Some(&pt) = geometry.vertex_points.get(&vertex) {
                        points.push(pt);
                    }
                }
                if edge.curve_type == "circle" {
                    if let (Some(radius), Some(co), Some(cx), Some(cy), Some((low, high))) = (
                        edge.radius.filter(|&r| r != 0.0),
                        edge.curve_origin,
                        edge.curve_x_direction,
                        edge.curve_y_direction,
                        edge.parameter_range,
                    ) {
                        // A full circle has one vertex: sample the arc so a ring keeps its real extent.
                        for step in 0..17 {
                            let angle = low + (high - low) * (step as f64) / 16.0;
                            let ca = angle.cos();
                            let sa = angle.sin();
                            points.push((
                                co.0 + radius * (ca * cx.0 + sa * cy.0),
                                co.1 + radius * (ca * cx.1 + sa * cy.1),
                                co.2 + radius * (ca * cx.2 + sa * cy.2),
                            ));
                        }
                        continue;
                    }
                }
                points.push(edge.center);
            }
        }
        points
    };

    let mut boundary_cache: std::collections::HashMap<i64, Vec<(f64, f64, f64)>> =
        std::collections::HashMap::new();
    let mut extent = |face: &FaceFeature,
                      frame: ((f64, f64, f64), (f64, f64, f64))|
     -> Option<[(f64, f64); 2]> {
        let points = boundary_cache
            .entry(face.index)
            .or_insert_with(|| boundary_points(face));
        if points.is_empty() {
            return None;
        }
        let s0 = (
            points
                .iter()
                .map(|&p| _dot(p, frame.0))
                .fold(f64::INFINITY, f64::min),
            points
                .iter()
                .map(|&p| _dot(p, frame.0))
                .fold(f64::NEG_INFINITY, f64::max),
        );
        let s1 = (
            points
                .iter()
                .map(|&p| _dot(p, frame.1))
                .fold(f64::INFINITY, f64::min),
            points
                .iter()
                .map(|&p| _dot(p, frame.1))
                .fold(f64::NEG_INFINITY, f64::max),
        );
        // Too little boundary data to prove a side-by-side layout: keep the pair.
        if s0.1 - s0.0 > tolerance && s1.1 - s1.0 > tolerance {
            Some([s0, s1])
        } else {
            None
        }
    };

    let mut kept: Vec<JsonMap<String, Value>> = Vec::new();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("plane") {
            kept.push(pair.clone());
            continue;
        }
        let i1 = pair.get("first").and_then(Value::as_i64).unwrap_or(0) as usize;
        let i2 = pair.get("second").and_then(Value::as_i64).unwrap_or(0) as usize;
        let first = &geometry.face_features[i1];
        let second = &geometry.face_features[i2];
        let Some(normal) = first.normal else {
            kept.push(pair.clone());
            continue;
        };
        let frame = transverse_frame(normal);
        let spans0 = extent(first, frame);
        let spans1 = extent(second, frame);
        let overlaps = match (spans0, spans1) {
            (Some(a), Some(b)) => {
                (a[0].1.min(b[0].1) - a[0].0.max(b[0].0) > tolerance)
                    && (a[1].1.min(b[1].1) - a[1].0.max(b[1].0) > tolerance)
            }
            _ => true,
        };
        if overlaps {
            kept.push(pair.clone());
        }
    }
    kept
}

// py: classifier/unfold_test.py::_toleranced_bend_pairs @ d1c3a04d7f5d
pub fn _toleranced_bend_pairs(
    geometry: &StepGeometry,
    cluster: &[JsonMap<String, Value>],
    thickness: Option<f64>,
    tolerance_mm: f64,
) -> (Vec<JsonMap<String, Value>>, Vec<JsonMap<String, Value>>) {
    let Some(thickness) = thickness else {
        return (Vec::new(), Vec::new());
    };
    if thickness <= 0.0 {
        return (Vec::new(), Vec::new());
    }
    let mut used: BTreeSet<i64> = BTreeSet::new();
    let mut panels: BTreeSet<i64> = BTreeSet::new();
    for pair in cluster {
        let kind = pair.get("kind").and_then(Value::as_str);
        for k in ["first", "second"] {
            if let Some(idx) = pair.get(k).and_then(Value::as_i64) {
                if kind == Some("cylinder") {
                    used.insert(idx);
                } else if kind == Some("plane") {
                    panels.insert(idx);
                }
            }
        }
    }
    let mut neighbors: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        neighbors.entry(first).or_default().insert(second);
        neighbors.entry(second).or_default().insert(first);
    }

    let across_panel = |face: &FaceFeature| -> bool {
        // A bend axis lies in the plane of the panel it joins. A cylinder whose axis is the normal of
        // a panel next to it is a cut wall across the thickness: a round end or a hole of a flat
        // plate, not a bend skin (d2o#1508: R10/R25 walls 15 mm apart on a 15 mm plate).
        let Some(axis_dir) = face.axis_direction else {
            return false;
        };
        let Some(nbrs) = neighbors.get(&face.index) else {
            return false;
        };
        nbrs.iter().filter(|id| panels.contains(id)).any(|&index| {
            geometry
                .face_features
                .get(index as usize)
                .and_then(|f| f.normal)
                .map(|n| _dot(axis_dir, n).abs() >= 1.0 - 1e-6)
                .unwrap_or(false)
        })
    };

    let cylinders: Vec<&FaceFeature> = geometry
        .face_features
        .iter()
        .filter(|face| {
            face.surface_type == "cylinder"
                && !used.contains(&face.index)
                && face.axis_origin.is_some()
                && face.axis_direction.is_some()
                && face.radius.unwrap_or(0.0) != 0.0
                && face.angular_span.unwrap_or(0.0) != 0.0
                && neighbors
                    .get(&face.index)
                    .map(|s| s.iter().any(|id| panels.contains(id)))
                    .unwrap_or(false)
                && !across_panel(face)
        })
        .collect();

    struct OptionRow<'a> {
        score: f64,
        first: &'a FaceFeature,
        second: &'a FaceFeature,
        offset: f64,
        wall: (f64, f64),
        deviation: f64,
    }
    let mut options: Vec<OptionRow<'_>> = Vec::new();
    for (position, &first) in cylinders.iter().enumerate() {
        for &second in &cylinders[position + 1..] {
            let d1 = first.axis_direction.unwrap();
            let d2 = second.axis_direction.unwrap();
            if _dot(d1, d2).abs() < 1.0 - 1e-6 {
                continue;
            }
            let offset =
                _line_distance(first.axis_origin.unwrap(), second.axis_origin.unwrap(), d1);
            let gap = (first.radius.unwrap() - second.radius.unwrap()).abs();
            if offset > thickness || (gap - thickness).abs() > 0.5 * thickness {
                continue;
            }
            if !_cylinder_intervals_overlap(first, second, thickness) {
                continue;
            }
            let Some(wall) = _bend_wall_range(first, second) else {
                continue;
            };
            let deviation = (wall.0 - thickness).abs().max((wall.1 - thickness).abs());
            options.push(OptionRow {
                score: offset.max(deviation),
                first,
                second,
                offset,
                wall,
                deviation,
            });
        }
    }

    options.sort_by(|a, b| {
        a.score
            .total_cmp(&b.score)
            .then_with(|| a.first.index.cmp(&b.first.index))
            .then_with(|| a.second.index.cmp(&b.second.index))
    });

    let mut accepted: Vec<JsonMap<String, Value>> = Vec::new();
    let mut outside: Vec<JsonMap<String, Value>> = Vec::new();
    let mut taken: BTreeSet<i64> = BTreeSet::new();
    for row in options {
        if taken.contains(&row.first.index) || taken.contains(&row.second.index) {
            continue;
        }
        taken.insert(row.first.index);
        taken.insert(row.second.index);
        let mut fids = [row.first.index, row.second.index];
        fids.sort();
        let mut measured = JsonMap::new();
        measured.insert(
            "face_ids".to_string(),
            Value::Array(vec![Value::from(fids[0]), Value::from(fids[1])]),
        );
        measured.insert(
            "sheet_thickness_mm".to_string(),
            Value::from(py_round(thickness, 6)),
        );
        measured.insert(
            "axis_offset_mm".to_string(),
            Value::from(py_round(row.offset, 6)),
        );
        measured.insert(
            "wall_min_mm".to_string(),
            Value::from(py_round(row.wall.0, 6)),
        );
        measured.insert(
            "wall_max_mm".to_string(),
            Value::from(py_round(row.wall.1, 6)),
        );
        measured.insert(
            "deviation_mm".to_string(),
            Value::from(py_round(row.deviation, 6)),
        );
        measured.insert("tolerance_mm".to_string(), Value::from(tolerance_mm));
        if row.offset <= tolerance_mm + 1e-9 && row.deviation <= tolerance_mm + 1e-9 {
            let mut pair = _pair(row.first, row.second, thickness, "cylinder");
            pair.insert("skin_tolerance".to_string(), Value::Object(measured));
            accepted.push(pair);
        } else {
            let mut out_row = JsonMap::new();
            out_row.insert(
                "code".to_string(),
                Value::String("bend_skins_outside_tolerance".to_string()),
            );
            for (k, v) in measured {
                out_row.insert(k, v);
            }
            outside.push(out_row);
        }
    }
    (accepted, outside)
}

// py: classifier/unfold_test.py::_bend_wall_range @ 4e83aecbeaed
pub fn _bend_wall_range(first: &FaceFeature, second: &FaceFeature) -> Option<(f64, f64)> {
    let (inner, outer) = if first.radius.unwrap_or(0.0) <= second.radius.unwrap_or(0.0) {
        (first, second)
    } else {
        (second, first)
    };
    let raw_axis = outer.axis_direction?;
    let length = _dot(raw_axis, raw_axis).sqrt();
    if length <= 1e-12 {
        return None;
    }
    let axis = (
        raw_axis.0 / length,
        raw_axis.1 / length,
        raw_axis.2 / length,
    );

    let across = |point: (f64, f64, f64)| -> (f64, f64, f64) {
        let along = _dot(point, axis);
        (
            point.0 - along * axis.0,
            point.1 - along * axis.1,
            point.2 - along * axis.2,
        )
    };

    let outer_center = across(outer.axis_origin?);
    let inner_center = across(inner.axis_origin?);
    // The centroid of a cylinder patch lies on the bisector of its arc.
    let middle = _subtract(across(outer.center), outer_center);
    let size = _dot(middle, middle).sqrt();
    let span = outer
        .angular_span
        .unwrap_or(0.0)
        .min(2.0 * std::f64::consts::PI);
    if size <= 1e-9 || span <= 0.0 {
        return None;
    }
    let u = (middle.0 / size, middle.1 / size, middle.2 / size);
    let w = (
        axis.1 * u.2 - axis.2 * u.1,
        axis.2 * u.0 - axis.0 * u.2,
        axis.0 * u.1 - axis.1 * u.0,
    );
    let outer_r = outer.radius?;
    let inner_r = inner.radius?;
    let mut min_w = f64::INFINITY;
    let mut max_w = f64::NEG_INFINITY;
    for step in 0..33 {
        let angle = -span / 2.0 + span * (step as f64) / 32.0;
        let ca = angle.cos();
        let sa = angle.sin();
        let point = (
            outer_center.0 + outer_r * (ca * u.0 + sa * w.0),
            outer_center.1 + outer_r * (ca * u.1 + sa * w.1),
            outer_center.2 + outer_r * (ca * u.2 + sa * w.2),
        );
        let delta = _subtract(point, inner_center);
        let wall = _dot(delta, delta).sqrt() - inner_r;
        min_w = min_w.min(wall);
        max_w = max_w.max(wall);
    }
    Some((min_w, max_w))
}

// py: classifier/unfold_test.py::_bend_tolerance_report @ 8dbdc82130be
pub fn _bend_tolerance_report(
    cluster: &[JsonMap<String, Value>],
    outside: &[JsonMap<String, Value>],
) -> Option<JsonMap<String, Value>> {
    let within: Vec<Value> = cluster
        .iter()
        .filter_map(|pair| {
            let st = pair.get("skin_tolerance")?;
            if is_truthy(Some(st)) {
                Some(st.clone())
            } else {
                None
            }
        })
        .collect();
    if within.is_empty() && outside.is_empty() {
        return None;
    }
    let mut out = JsonMap::new();
    out.insert(
        "tolerance_mm".to_string(),
        Value::from(*BEND_SKIN_TOLERANCE_MM),
    );
    out.insert("within_tolerance".to_string(), Value::Array(within));
    out.insert(
        "outside_tolerance".to_string(),
        Value::Array(outside.iter().cloned().map(Value::Object).collect()),
    );
    Some(out)
}

// py: classifier/unfold_test.py::_pair @ e32aa01e48f1
pub fn _pair(
    first: &FaceFeature,
    second: &FaceFeature,
    thickness: f64,
    kind: &str,
) -> JsonMap<String, Value> {
    let mut out = JsonMap::new();
    out.insert("first".to_string(), Value::from(first.index));
    out.insert("second".to_string(), Value::from(second.index));
    out.insert("kind".to_string(), Value::String(kind.to_string()));
    out.insert("thickness".to_string(), Value::from(thickness));
    out.insert(
        "weight".to_string(),
        Value::from(first.area.min(second.area)),
    );
    out
}

// py: classifier/unfold_test.py::_cylinder_axial_interval @ 96f4d262ddcb
pub fn _cylinder_axial_interval(face: &FaceFeature) -> Option<(f64, f64)> {
    let axis_dir = face.axis_direction?;
    let radius = face.radius?;
    if radius <= 1e-12 {
        return None;
    }
    let span = face.angular_span?;
    if span <= 1e-12 {
        return None;
    }
    let height = face.area / (radius * span);
    if height <= 1e-12 {
        return None;
    }
    let midpoint = _dot(face.center, axis_dir);
    let half = height * 0.5;
    Some((midpoint - half, midpoint + half))
}

// py: classifier/unfold_test.py::_cylinder_intervals_overlap @ 3182534872bb
pub fn _cylinder_intervals_overlap(
    first: &FaceFeature,
    second: &FaceFeature,
    thickness: f64,
) -> bool {
    let first_span = _cylinder_axial_interval(first);
    let second_span = _cylinder_axial_interval(second);
    let (Some(fs), Some(ss)) = (first_span, second_span) else {
        return true;
    };
    let low = fs.0.max(ss.0);
    let high = fs.1.min(ss.1);
    let overlap = high - low;
    let shorter = (fs.1 - fs.0).min(ss.1 - ss.0);
    // Require substantial shared length; allow a thickness-scale numeric slop.
    overlap >= (shorter * 0.5).max(thickness * 0.5).max(1e-6)
}

// py: classifier/unfold_test.py::_pair_axial_interval @ 2467c0198740
pub fn _pair_axial_interval(
    pair: &JsonMap<String, Value>,
    faces: &[FaceFeature],
) -> Option<(f64, f64)> {
    let mut spans: Vec<(f64, f64)> = Vec::new();
    for key in ["first", "second"] {
        if let Some(index) = pair.get(key).and_then(Value::as_i64) {
            if let Some(face) = faces.get(index as usize) {
                if let Some(span) = _cylinder_axial_interval(face) {
                    spans.push(span);
                }
            }
        }
    }
    if spans.is_empty() {
        return None;
    }
    let lo = spans.iter().map(|s| s.0).fold(f64::INFINITY, f64::min);
    let hi = spans.iter().map(|s| s.1).fold(f64::NEG_INFINITY, f64::max);
    Some((lo, hi))
}

// py: classifier/unfold_test.py::_axial_intervals_compatible @ 63aaeadfc159
pub fn _axial_intervals_compatible(
    first: Option<(f64, f64)>,
    second: Option<(f64, f64)>,
    thickness: f64,
) -> bool {
    let (Some(f), Some(s)) = (first, second) else {
        return true;
    };
    let gap = (f.0.max(s.0) - f.1.min(s.1)).max(0.0);
    if gap <= 1e-6 {
        return true;
    }
    gap <= (thickness * 3.0).max(2.0)
}

// py: classifier/unfold_test.py::_dominant_thickness_cluster @ 35c2351c0693
pub fn _dominant_thickness_cluster(
    pairs: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    if pairs.is_empty() {
        return Vec::new();
    }
    let mut ordered: Vec<JsonMap<String, Value>> = pairs.to_vec();
    ordered.sort_by(|a, b| {
        let ta = a.get("thickness").and_then(Value::as_f64).unwrap_or(0.0);
        let tb = b.get("thickness").and_then(Value::as_f64).unwrap_or(0.0);
        let fa = a.get("first").and_then(Value::as_i64).unwrap_or(0);
        let fb = b.get("first").and_then(Value::as_i64).unwrap_or(0);
        let sa = a.get("second").and_then(Value::as_i64).unwrap_or(0);
        let sb = b.get("second").and_then(Value::as_i64).unwrap_or(0);
        ta.total_cmp(&tb)
            .then_with(|| fa.cmp(&fb))
            .then_with(|| sa.cmp(&sb))
    });

    // Running (weighted_thickness_sum, weight_sum) per cluster avoids O(M^2) resumming
    // on dense perforated sheets with tens of thousands of planar thickness pairs.
    struct ThicknessCluster {
        items: Vec<JsonMap<String, Value>>,
        weight_sum: f64,
        weighted_t_sum: f64,
    }
    impl ThicknessCluster {
        #[inline]
        fn mean(&self) -> f64 {
            self.weighted_t_sum / self.weight_sum.max(1e-12)
        }
        #[inline]
        fn push(&mut self, pair: JsonMap<String, Value>, t: f64, w: f64) {
            self.items.push(pair);
            self.weight_sum += w;
            self.weighted_t_sum += t * w;
        }
    }

    let mut clusters: Vec<ThicknessCluster> = Vec::new();
    let mut first_active = 0usize;
    for pair in ordered {
        let pt = pair.get("thickness").and_then(Value::as_f64).unwrap_or(0.0);
        let pw = pair.get("weight").and_then(Value::as_f64).unwrap_or(0.0);
        let tol = pt.max(1e-12) * 0.03;
        // Because `ordered` is sorted ascending by thickness, cluster means are non-decreasing
        // and any cluster whose mean is strictly below `pt - tol` can never match `pt` or any
        // subsequent larger thickness.
        while first_active < clusters.len() && pt - clusters[first_active].mean() > tol + 1e-12 {
            first_active += 1;
        }
        let mut matched_idx = None;
        for (offset, cluster) in clusters[first_active..].iter().enumerate() {
            if (pt - cluster.mean()).abs() <= tol {
                matched_idx = Some(first_active + offset);
                break;
            }
        }
        if let Some(idx) = matched_idx {
            clusters[idx].push(pair, pt, pw);
        } else {
            clusters.push(ThicknessCluster {
                items: vec![pair],
                weight_sum: pw,
                weighted_t_sum: pt * pw,
            });
        }
    }

    clusters.sort_by(|a, b| {
        b.weight_sum
            .total_cmp(&a.weight_sum)
            .then_with(|| (-b.mean()).total_cmp(&(-a.mean())))
    });
    let best_weight = clusters[0].weight_sum;
    let best_thickness = clusters[0].mean();
    // Cavity-scale pairs can out-weigh true sheet skins after near-thickness
    // merging (~200/201.6/203). Prefer a much thinner cluster that still covers
    // most of the same paired area.
    for candidate in &clusters[1..] {
        let candidate_weight = candidate.weight_sum;
        let candidate_thickness = candidate.mean();
        if candidate_thickness <= best_thickness * 0.1 && candidate_weight >= best_weight * 0.7 {
            return candidate.items.clone();
        }
    }
    clusters.into_iter().next().map(|c| c.items).unwrap_or_default()
}

// py: classifier/unfold_test.py::_normalize_cylindrical_pairs @ 1ec516d2f007
pub fn _normalize_cylindrical_pairs(
    pairs: &[JsonMap<String, Value>],
    faces: &[FaceFeature],
) -> Vec<JsonMap<String, Value>> {
    let mut planar: Vec<JsonMap<String, Value>> = Vec::new();
    let mut grouped: BTreeMap<[PyFloat; 8], Vec<JsonMap<String, Value>>> = BTreeMap::new();
    for pair in pairs {
        if pair.get("kind").and_then(Value::as_str) != Some("cylinder") {
            planar.push(pair.clone());
            continue;
        }
        let i1 = pair.get("first").and_then(Value::as_i64).unwrap_or(0) as usize;
        let i2 = pair.get("second").and_then(Value::as_i64).unwrap_or(0) as usize;
        let first = &faces[i1];
        let second = &faces[i2];
        let mut radii = [first.radius.unwrap_or(0.0), second.radius.unwrap_or(0.0)];
        radii.sort_by(|a, b| a.total_cmp(b));
        let direction = first.axis_direction.unwrap_or((0.0, 0.0, 1.0));
        let origin = first.axis_origin.unwrap_or((0.0, 0.0, 0.0));
        let axial = _dot(origin, direction);
        let perpendicular = (
            origin.0 - axial * direction.0,
            origin.1 - axial * direction.1,
            origin.2 - axial * direction.2,
        );
        let key = [
            PyFloat(py_round(radii[0], 6)),
            PyFloat(py_round(radii[1], 6)),
            PyFloat(py_round(direction.0, 6)),
            PyFloat(py_round(direction.1, 6)),
            PyFloat(py_round(direction.2, 6)),
            PyFloat(py_round(perpendicular.0, 5)),
            PyFloat(py_round(perpendicular.1, 5)),
            PyFloat(py_round(perpendicular.2, 5)),
        ];
        grouped.entry(key).or_default().push(pair.clone());
    }

    let pair_rank = |pair: &JsonMap<String, Value>| -> (f64, i64, i64) {
        (
            pair.get("weight").and_then(Value::as_f64).unwrap_or(0.0),
            -pair.get("first").and_then(Value::as_i64).unwrap_or(0),
            -pair.get("second").and_then(Value::as_i64).unwrap_or(0),
        )
    };

    let mut collapsed: Vec<JsonMap<String, Value>> = Vec::new();
    for (_key, mut remaining) in grouped {
        remaining.sort_by(|a, b| {
            let ra = pair_rank(a);
            let rb = pair_rank(b);
            rb.0.total_cmp(&ra.0)
                .then_with(|| rb.1.cmp(&ra.1))
                .then_with(|| rb.2.cmp(&ra.2))
        });
        while !remaining.is_empty() {
            let seed = remaining.remove(0);
            let mut seed_span = _pair_axial_interval(&seed, faces);
            let thickness = seed.get("thickness").and_then(Value::as_f64).unwrap_or(0.0);
            let mut kept = vec![seed];
            let mut next_remaining: Vec<JsonMap<String, Value>> = Vec::new();
            for candidate in remaining {
                let candidate_span = _pair_axial_interval(&candidate, faces);
                if _axial_intervals_compatible(seed_span, candidate_span, thickness) {
                    kept.push(candidate);
                    if let Some(cs) = candidate_span {
                        seed_span = match seed_span {
                            None => Some(cs),
                            Some(ss) => Some((ss.0.min(cs.0), ss.1.max(cs.1))),
                        };
                    }
                } else {
                    next_remaining.push(candidate);
                }
            }
            remaining = next_remaining;
            let best = kept
                .into_iter()
                .max_by(|a, b| {
                    let ra = pair_rank(a);
                    let rb = pair_rank(b);
                    ra.0.total_cmp(&rb.0)
                        .then_with(|| ra.1.cmp(&rb.1))
                        .then_with(|| ra.2.cmp(&rb.2))
                })
                .unwrap();
            collapsed.push(best);
        }
    }
    planar.extend(collapsed);
    planar
}

// py: classifier/unfold_test.py::_flat_profile_edge_faces @ 8b6a789d3f78
pub fn _flat_profile_edge_faces(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
) -> Option<BTreeSet<i64>> {
    let walls = _plate_walls(geometry, pairs, thickness, false)?;
    Some(walls.0)
}

// py: classifier/unfold_test.py::machined_plate_faces @ 4a14a64efb6c
pub fn machined_plate_faces(
    geometry: &StepGeometry,
    details: &JsonMap<String, Value>,
) -> Option<Vec<i64>> {
    if is_truthy(details.get("rolled_shell"))
        || details.get("flat_profile_verified") != Some(&Value::Bool(false))
    {
        return None;
    }
    if details
        .get("bend_pair_count")
        .and_then(Value::as_i64)
        .unwrap_or(0)
        != 0
        || details
            .get("sharp_bend_count")
            .and_then(Value::as_i64)
            .unwrap_or(0)
            != 0
    {
        return None;
    }
    let pairs: Vec<JsonMap<String, Value>> = details
        .get("pairs")
        .and_then(Value::as_array)
        .map(|arr| arr.iter().filter_map(|v| v.as_object().cloned()).collect())
        .unwrap_or_default();
    let walls = _plate_walls(
        geometry,
        &pairs,
        details.get("dominant_thickness").and_then(Value::as_f64),
        true,
    )?;
    if walls.1.is_empty() {
        None
    } else {
        Some(walls.1.into_iter().collect())
    }
}

// py: classifier/unfold_test.py::_plate_walls @ 0f2f214ba96d
pub fn _plate_walls(
    geometry: &StepGeometry,
    pairs: &[JsonMap<String, Value>],
    thickness: Option<f64>,
    machined: bool,
) -> Option<(BTreeSet<i64>, BTreeSet<i64>)> {
    let thickness = thickness?;
    if pairs.is_empty()
        || thickness <= 0.0
        || pairs
            .iter()
            .any(|pair| pair.get("kind").and_then(Value::as_str) != Some("plane"))
    {
        return None;
    }
    let mut paired: BTreeSet<i64> = BTreeSet::new();
    for pair in pairs {
        for key in ["first", "second"] {
            if let Some(idx) = pair.get(key).and_then(Value::as_i64) {
                paired.insert(idx);
            }
        }
    }
    let countersinks = if !machined
        && geometry
            .face_features
            .iter()
            .any(|face| face.surface_type == "cone")
    {
        sheet_countersinks(geometry, pairs, Some(thickness))
    } else {
        Vec::new()
    };
    let mut countersink_faces: BTreeSet<i64> = BTreeSet::new();
    for item in &countersinks {
        if let Some(arr) = item.get("face_ids").and_then(Value::as_array) {
            for v in arr {
                if let Some(id) = v.as_i64() {
                    countersink_faces.insert(id);
                }
            }
        }
    }

    let first_idx = pairs[0].get("first").and_then(Value::as_i64)? as usize;
    let axis = pg_unit(geometry.face_features.get(first_idx)?.normal?)?;
    let span = boundary_interval(geometry, axis, None)?;
    let tolerance = (thickness * 1e-6).max(1e-4);
    if ((span.1 - span.0) - thickness).abs() > tolerance {
        return None;
    }

    let mut rims: BTreeSet<i64> = BTreeSet::new();
    let mut wall_spans: BTreeMap<i64, (f64, f64)> = BTreeMap::new();
    let mut skins: BTreeSet<i64> = BTreeSet::new();
    let mut machined_faces: BTreeSet<i64> = BTreeSet::new();

    for face in &geometry.face_features {
        if face.surface_type == "plane" && face.normal.is_some() {
            let normal = pg_unit(face.normal.unwrap())?;
            let alignment = pg_dot(normal, axis).abs();
            if alignment >= 1.0 - 1e-6 {
                let level = pg_dot(face.center, axis);
                let end_dist = (level - span.0).abs().min((level - span.1).abs());
                if !paired.contains(&face.index) || end_dist > tolerance {
                    return None;
                }
                skins.insert(face.index);
                continue;
            }
            if alignment > 1e-6 {
                if !machined {
                    return None;
                }
                machined_faces.insert(face.index);
            }
        } else if face.surface_type == "cylinder" && face.axis_direction.is_some() {
            let direction = pg_unit(face.axis_direction.unwrap())?;
            if pg_dot(direction, axis).abs() < 1.0 - 1e-6 {
                if !machined {
                    return None;
                }
                machined_faces.insert(face.index);
            }
        } else if face.surface_type == "cone"
            && (machined || countersink_faces.contains(&face.index))
        {
            if machined {
                machined_faces.insert(face.index);
            }
        } else if let Some(ext_dir) = face.extrusion_direction {
            let u = pg_unit(ext_dir).unwrap_or((0.0, 0.0, 0.0));
            if pg_dot(u, axis).abs() >= 1.0 - 1e-6 {
                // A free-form outline (a B-spline or extrusion wall) cut straight through the plate (#328).
            } else {
                return None;
            }
        } else {
            return None;
        }
        let wall = boundary_interval(geometry, axis, Some(face))?;
        if wall.0 < span.0 - tolerance || wall.1 > span.1 + tolerance {
            return None;
        }
        wall_spans.insert(face.index, wall);
        rims.insert(face.index);
    }

    if machined {
        // The skins and the full part thickness prove the plate; a partial wall is a machined edge.
        return if skins == paired && !rims.is_empty() {
            Some((rims, machined_faces))
        } else {
            None
        };
    }

    // STEP can split one cut wall across the thickness. Join only adjacent
    // patches on the same plane or cylinder; a different radius retains a step.
    let cs_face_sets: Vec<BTreeSet<i64>> = countersinks
        .iter()
        .map(|row| {
            let mut s: BTreeSet<i64> = BTreeSet::new();
            for key in ["face_ids", "hole_face_ids"] {
                if let Some(arr) = row.get(key).and_then(Value::as_array) {
                    for v in arr {
                        if let Some(id) = v.as_i64() {
                            s.insert(id);
                        }
                    }
                }
            }
            s
        })
        .collect();

    let mut neighbours: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        let same_countersink = cs_face_sets
            .iter()
            .any(|s| s.contains(&first) && s.contains(&second));
        if rims.contains(&first)
            && rims.contains(&second)
            && (same_countersink
                || _same_flat_wall(
                    &geometry.face_features[first as usize],
                    &geometry.face_features[second as usize],
                    tolerance,
                ))
        {
            neighbours.entry(first).or_default().insert(second);
            neighbours.entry(second).or_default().insert(first);
        }
    }

    let mut remaining = rims.clone();
    while let Some(seed) = remaining.pop_first() {
        let mut pending = vec![seed];
        let mut group: BTreeSet<i64> = BTreeSet::new();
        group.insert(seed);
        while let Some(curr) = pending.pop() {
            if let Some(nbrs) = neighbours.get(&curr) {
                let to_visit: Vec<i64> = nbrs
                    .iter()
                    .copied()
                    .filter(|n| remaining.contains(n))
                    .collect();
                for neighbour in to_visit {
                    remaining.remove(&neighbour);
                    group.insert(neighbour);
                    pending.push(neighbour);
                }
            }
        }
        let mut intervals: Vec<(f64, f64)> = group.iter().map(|idx| wall_spans[idx]).collect();
        intervals.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
        let (low, mut high) = intervals[0];
        for &(start, end) in &intervals[1..] {
            if start > high + tolerance {
                return None;
            }
            high = high.max(end);
        }
        if (low - span.0).abs() > tolerance || (high - span.1).abs() > tolerance {
            return None;
        }
    }

    if skins == paired && !rims.is_empty() {
        Some((rims, machined_faces))
    } else {
        None
    }
}

// py: classifier/unfold_test.py::_same_flat_wall @ e23543355ab6
pub fn _same_flat_wall(first: &FaceFeature, second: &FaceFeature, tolerance: f64) -> bool {
    if first.surface_type != second.surface_type {
        return false;
    }
    if first.surface_type == "plane" {
        let (Some(a), Some(b)) = (
            first.normal.and_then(pg_unit),
            second.normal.and_then(pg_unit),
        ) else {
            return false;
        };
        return pg_dot(a, b).abs() >= 1.0 - 1e-6
            && pg_dot(_subtract(first.center, second.center), a).abs() <= tolerance;
    }
    if first.surface_type == "cylinder" {
        let (Some(a), Some(b), Some(o1), Some(o2), Some(r1), Some(r2)) = (
            first.axis_direction.and_then(pg_unit),
            second.axis_direction.and_then(pg_unit),
            first.axis_origin,
            second.axis_origin,
            first.radius,
            second.radius,
        ) else {
            return false;
        };
        return pg_dot(a, b).abs() >= 1.0 - 1e-6
            && (r1 - r2).abs() <= tolerance
            && _line_distance(o1, o2, a) <= tolerance;
    }
    false
}

// py: classifier/unfold_test.py::_thickness_edge_faces @ f168fccc3a3d
pub fn _thickness_edge_faces(
    geometry: &StepGeometry,
    paired_faces: &BTreeSet<i64>,
    thickness: Option<f64>,
) -> BTreeSet<i64> {
    let Some(thickness) = thickness else {
        return BTreeSet::new();
    };
    if paired_faces.is_empty() || thickness <= 0.0 {
        return BTreeSet::new();
    }
    let tolerance = (thickness * 0.15).max(1e-9);
    let mut neighbors: BTreeSet<i64> = BTreeSet::new();
    for &(first, second) in &geometry.face_adjacency {
        if paired_faces.contains(&first) && !paired_faces.contains(&second) {
            neighbors.insert(second);
        } else if paired_faces.contains(&second) && !paired_faces.contains(&first) {
            neighbors.insert(first);
        }
    }
    let mut credited: BTreeSet<i64> = BTreeSet::new();
    for face_index in neighbors {
        let face = &geometry.face_features[face_index as usize];
        let edge_lengths: Vec<f64> = geometry
            .face_edges
            .get(&face_index)
            .map(|eids| {
                eids.iter()
                    .filter_map(|&eid| {
                        crate::profile_geometry::edge_by_index(geometry, eid).map(|e| e.length)
                    })
                    .collect()
            })
            .unwrap_or_default();
        let has_thickness_edge = edge_lengths
            .iter()
            .any(|&length| (length - thickness).abs() <= tolerance);
        if face.surface_type == "plane" {
            if has_thickness_edge {
                credited.insert(face_index);
                continue;
            }
            if let Some(longest) = edge_lengths.iter().copied().reduce(f64::max) {
                if longest > 1e-12 && (face.area / longest - thickness).abs() <= tolerance {
                    credited.insert(face_index);
                }
            }
        } else if face.surface_type == "cylinder" {
            if has_thickness_edge {
                credited.insert(face_index);
                continue;
            }
            let radius = face.radius.unwrap_or(0.0);
            if radius <= 1e-12 {
                continue;
            }
            let height = match face.angular_span {
                Some(span) if span > 1e-12 => face.area / (radius * span),
                _ => face.area / (2.0 * std::f64::consts::PI * radius),
            };
            if (height - thickness).abs() <= tolerance {
                credited.insert(face_index);
            }
        }
    }
    credited
}

// py: classifier/unfold_test.py::_connected_coverage @ b7ea9f802e9e
pub fn _connected_coverage(
    geometry: &StepGeometry,
    selected: &BTreeSet<i64>,
    total_area: f64,
) -> f64 {
    if selected.is_empty() {
        return 0.0;
    }
    let mut graph: BTreeMap<i64, BTreeSet<i64>> = BTreeMap::new();
    for &(first, second) in &geometry.face_adjacency {
        // Permit narrow connector faces between the paired skins.
        if selected.contains(&first) || selected.contains(&second) {
            graph.entry(first).or_default().insert(second);
            graph.entry(second).or_default().insert(first);
        }
    }
    let mut seen: BTreeSet<i64> = BTreeSet::new();
    let mut best_area = 0.0_f64;
    for &start in selected {
        if seen.contains(&start) {
            continue;
        }
        let mut queue: VecDeque<i64> = VecDeque::new();
        queue.push_back(start);
        let mut component: BTreeSet<i64> = BTreeSet::new();
        while let Some(current) = queue.pop_front() {
            if !component.insert(current) {
                continue;
            }
            if let Some(nbrs) = graph.get(&current) {
                for &neighbor in nbrs {
                    if selected.contains(&neighbor) || selected.contains(&current) {
                        queue.push_back(neighbor);
                    }
                }
            }
        }
        let mut comp_selected: Vec<i64> = Vec::new();
        for &idx in &component {
            if selected.contains(&idx) {
                seen.insert(idx);
                comp_selected.push(idx);
            }
        }
        let area = py_sum_f64(
            comp_selected
                .iter()
                .map(|&idx| geometry.face_features[idx as usize].area),
            0.0,
        );
        best_area = best_area.max(area);
    }
    (best_area / total_area).min(1.0)
}

// py: classifier/unfold_test.py::_bend_graph_supported @ 9b9b2ca6844e
pub fn _bend_graph_supported(
    geometry: &StepGeometry,
    bends: &[JsonMap<String, Value>],
    selected: &BTreeSet<i64>,
) -> bool {
    if bends.is_empty() {
        return false;
    }
    let adjacency: BTreeSet<(i64, i64)> = geometry
        .face_adjacency
        .iter()
        .map(|&(a, b)| if a <= b { (a, b) } else { (b, a) })
        .collect();
    for bend in bends {
        let f1 = bend.get("first").and_then(Value::as_i64).unwrap_or(-1);
        let f2 = bend.get("second").and_then(Value::as_i64).unwrap_or(-1);
        let bend_faces = [f1, f2];
        let mut adjacent_panels: BTreeSet<i64> = BTreeSet::new();
        for &bend_face in &bend_faces {
            for &panel in selected {
                if panel == f1 || panel == f2 {
                    continue;
                }
                let key = if bend_face <= panel {
                    (bend_face, panel)
                } else {
                    (panel, bend_face)
                };
                if adjacency.contains(&key)
                    && geometry.face_features[panel as usize].surface_type == "plane"
                {
                    adjacent_panels.insert(panel);
                }
            }
        }
        if adjacent_panels.len() < 2 {
            return false;
        }
    }
    true
}

// py: classifier/unfold_test.py::_sharp_bends @ 74c1118b60a1
pub fn _sharp_bends(
    geometry: &StepGeometry,
    cluster: &[JsonMap<String, Value>],
) -> Vec<JsonMap<String, Value>> {
    let plane_pairs: Vec<&JsonMap<String, Value>> = cluster
        .iter()
        .filter(|pair| pair.get("kind").and_then(Value::as_str) == Some("plane"))
        .collect();
    let adjacency: BTreeSet<(i64, i64)> = geometry
        .face_adjacency
        .iter()
        .map(|&(a, b)| if a <= b { (a, b) } else { (b, a) })
        .collect();
    let mut bends: BTreeMap<(usize, usize), JsonMap<String, Value>> = BTreeMap::new();
    for (position, first) in plane_pairs.iter().enumerate() {
        let f1 = first.get("first").and_then(Value::as_i64).unwrap_or(0);
        let f2 = first.get("second").and_then(Value::as_i64).unwrap_or(0);
        let first_face = &geometry.face_features[f1 as usize];
        for (offset, second) in plane_pairs[position + 1..].iter().enumerate() {
            let s1 = second.get("first").and_then(Value::as_i64).unwrap_or(0);
            let s2 = second.get("second").and_then(Value::as_i64).unwrap_or(0);
            let second_face = &geometry.face_features[s1 as usize];
            let (Some(n1), Some(n2)) = (first_face.normal, second_face.normal) else {
                continue;
            };
            if _dot(n1, n2).abs() > 0.995 {
                continue;
            }
            // A true zero-radius bend is a direct concave panel junction. If
            // both panels only share a cylindrical neighbour, that cylinder is
            // the modeled finite-radius bend and must not also be reported as
            // a sharp bend.
            let touches = [f1, f2].iter().any(|&a| {
                [s1, s2].iter().any(|&b| {
                    let key = if a <= b { (a, b) } else { (b, a) };
                    adjacency.contains(&key)
                })
            });
            if touches {
                let second_idx = plane_pairs
                    .iter()
                    .position(|p| *p == *second)
                    .unwrap_or(position + 1 + offset);
                let key = (position, second_idx);
                let face_ids: BTreeSet<i64> = [f1, f2, s1, s2].into_iter().collect();
                let edge_ids: Vec<i64> = geometry
                    .edge_features
                    .iter()
                    .filter(|edge| {
                        edge.face_ids.len() == 2
                            && edge.face_ids.iter().any(|&id| id == f1 || id == f2)
                            && edge.face_ids.iter().any(|&id| id == s1 || id == s2)
                    })
                    .map(|edge| edge.index)
                    .collect();
                let mut row = JsonMap::new();
                row.insert(
                    "face_ids".to_string(),
                    Value::Array(face_ids.into_iter().map(Value::from).collect()),
                );
                row.insert(
                    "edge_ids".to_string(),
                    Value::Array(edge_ids.into_iter().map(Value::from).collect()),
                );
                bends.insert(key, row);
            }
        }
    }
    bends.into_values().collect()
}

// py: classifier/unfold_test.py::_details @ 46463a3c4f91
pub fn _details(
    coverage: f64,
    thickness: Option<f64>,
    bends: i64,
    refold: f64,
    unfolded: bool,
    reason: &str,
    pairs: Vec<JsonMap<String, Value>>,
    extra: JsonMap<String, Value>,
) -> JsonMap<String, Value> {
    let mut payload = JsonMap::new();
    payload.insert(
        "thickness_coverage".to_string(),
        Value::from(py_round(coverage, 6)),
    );
    let conn = extra
        .get("connected_coverage")
        .and_then(Value::as_f64)
        .unwrap_or(coverage);
    payload.insert(
        "connected_coverage".to_string(),
        Value::from(py_round(conn, 6)),
    );
    payload.insert(
        "dominant_thickness".to_string(),
        match thickness {
            Some(t) => Value::from(py_round(t, 9)),
            None => Value::Null,
        },
    );
    let tv = extra
        .get("thickness_variation")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    payload.insert(
        "thickness_variation".to_string(),
        Value::from(py_round(tv, 6)),
    );
    payload.insert("bend_pair_count".to_string(), Value::from(bends));
    payload.insert(
        "sharp_bend_count".to_string(),
        Value::from(
            extra
                .get("sharp_bend_count")
                .and_then(Value::as_i64)
                .unwrap_or(0),
        ),
    );
    payload.insert(
        "sharp_bend_face_ids".to_string(),
        extra
            .get("sharp_bend_face_ids")
            .cloned()
            .unwrap_or(Value::Array(vec![])),
    );
    payload.insert(
        "sharp_bend_edge_ids".to_string(),
        extra
            .get("sharp_bend_edge_ids")
            .cloned()
            .unwrap_or(Value::Array(vec![])),
    );
    payload.insert("refold_match".to_string(), Value::from(py_round(refold, 6)));
    payload.insert("unfold_succeeded".to_string(), Value::Bool(unfolded));
    let nondev = extra
        .get("nondevelopable_ratio")
        .and_then(Value::as_f64)
        .unwrap_or(0.0);
    payload.insert(
        "nondevelopable_ratio".to_string(),
        Value::from(py_round(nondev, 6)),
    );
    payload.insert("reason".to_string(), Value::String(reason.to_string()));
    payload.insert(
        "pairs".to_string(),
        Value::Array(pairs.into_iter().map(Value::Object).collect()),
    );
    payload.insert(
        "method".to_string(),
        Value::String("connected_developable_thickness_shell".to_string()),
    );
    if let Some(raw_cov) = extra.get("raw_thickness_coverage").and_then(Value::as_f64) {
        payload.insert(
            "raw_thickness_coverage".to_string(),
            Value::from(py_round(raw_cov, 6)),
        );
    }
    if let Some(edge_fids) = extra.get("thickness_edge_face_ids") {
        payload.insert("thickness_edge_face_ids".to_string(), edge_fids.clone());
    }
    if is_truthy(extra.get("countersinks")) {
        payload.insert(
            "countersinks".to_string(),
            extra.get("countersinks").cloned().unwrap(),
        );
    }
    if is_truthy(extra.get("nondevelopable_face_ids")) {
        payload.insert(
            "nondevelopable_face_ids".to_string(),
            extra.get("nondevelopable_face_ids").cloned().unwrap(),
        );
    }
    if let Some(fcos) = extra
        .get("flat_cut_only_supported")
        .and_then(Value::as_bool)
    {
        payload.insert("flat_cut_only_supported".to_string(), Value::Bool(fcos));
    }
    if let Some(fpv) = extra.get("flat_profile_verified").and_then(Value::as_bool) {
        payload.insert("flat_profile_verified".to_string(), Value::Bool(fpv));
    }
    if is_truthy(extra.get("bend_tolerance")) {
        payload.insert(
            "bend_tolerance".to_string(),
            extra.get("bend_tolerance").cloned().unwrap(),
        );
    }
    payload
}

// py: classifier/unfold_test.py::_finish @ f62c0cb4507e
pub fn _finish(
    passed: bool,
    confidence: f64,
    details: JsonMap<String, Value>,
    debug: Option<&mut DebugLog>,
) -> TestResult {
    let clamped = confidence.max(0.0).min(0.99);
    let result = TestResult {
        passed,
        confidence: py_round(clamped, 6),
        details,
    };
    if let Some(dbg) = debug {
        let mut extra = JsonMap::new();
        extra.insert("passed".to_string(), Value::Bool(passed));
        for (k, v) in &result.details {
            extra.insert(k.clone(), v.clone());
        }
        dbg.add(
            "unfold_test",
            "Evaluated connected developable thickness shell",
            Some(extra),
        );
    }
    result
}

// py: classifier/unfold_test.py::_weighted_mean @ fc2a77f2f9b8
pub fn _weighted_mean(values: &[f64], weights: &[f64]) -> f64 {
    let total = py_sum_f64(weights.iter().copied(), 0.0);
    let num = py_sum_f64(
        values
            .iter()
            .zip(weights.iter())
            .map(|(&value, &weight)| value * weight),
        0.0,
    );
    num / total.max(1e-12)
}

// py: classifier/unfold_test.py::_relative_deviation @ 4fdf6c856d70
pub fn _relative_deviation(values: &[f64], mean: f64) -> f64 {
    let max_dev = values
        .iter()
        .map(|&value| (value - mean).abs())
        .fold(0.0_f64, f64::max);
    max_dev / mean.abs().max(1e-12)
}

// py: classifier/unfold_test.py::_dot @ 20b1eaabafaf
pub fn _dot(first: (f64, f64, f64), second: (f64, f64, f64)) -> f64 {
    // The same products in the same order through sum(): the same float as the general form.
    (first.0 * second.0 + first.1 * second.1) + first.2 * second.2
}

// py: classifier/unfold_test.py::_subtract @ fbba3bdfd4fe
pub fn _subtract(first: (f64, f64, f64), second: (f64, f64, f64)) -> (f64, f64, f64) {
    (first.0 - second.0, first.1 - second.1, first.2 - second.2)
}

// py: classifier/unfold_test.py::_line_distance @ 9313cae9fb51
pub fn _line_distance(
    first: (f64, f64, f64),
    second: (f64, f64, f64),
    direction: (f64, f64, f64),
) -> f64 {
    let delta = _subtract(first, second);
    let cross = (
        delta.1 * direction.2 - delta.2 * direction.1,
        delta.2 * direction.0 - delta.0 * direction.2,
        delta.0 * direction.1 - delta.1 * direction.0,
    );
    _dot(cross, cross).sqrt()
}

// py: classifier/unfold_test.py::_diagonal @ 7d6f6b66b69d
pub fn _diagonal(geometry: &StepGeometry) -> f64 {
    let (Some(bmin), Some(bmax)) = (geometry.bounds_min, geometry.bounds_max) else {
        return 1.0;
    };
    let dx = bmax.0 - bmin.0;
    let dy = bmax.1 - bmin.1;
    let dz = bmax.2 - bmin.2;
    (dx * dx + dy * dy + dz * dz).sqrt()
}
