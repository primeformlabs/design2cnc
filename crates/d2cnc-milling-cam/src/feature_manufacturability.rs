//! Feature-level manufacturability coloring payload for the 3D Part Configurator.
//!
//! Classifies milled part features and B-rep faces into three actionable states:
//! - `cannot_make` (coral red): unmakeable steps/faces, reach/tool limits, and whole-setup workholding blockers
//! - `with_change` (warm amber): open part-change groups (inside corner radii, slot adjustments, drill points)
//! - `makeable` (emerald green): covered milled/drilled/tapped features from passing steps
//!
//! Strict face precedence: `cannot_make` > `with_change` > `makeable` > `neutral`.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::hooks::milling_feature_geometry;

pub const SCHEMA: &str = "feature-manufacturability/v1";
pub const REQUIRES_4TH_AXIS_KIND: &str = "requires_4th_axis_rotary_indexing";
const MANUAL_INDEX_ANGULAR_ERROR_DEG: f64 = 1.0;
const DEFAULT_INDEXED_POSITIONAL_TOLERANCE_MM: f64 = 0.50;

const SLOT_CHANGE_KINDS: [&str; 3] = ["milling_slot_uncut", "milling_slot_depth", "milling_gap_uncut"];

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ManufacturabilityStatus {
    Neutral = 0,
    Makeable = 1,
    WithChange = 2,
    CannotMake = 3,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeatureManufacturabilitySummary {
    pub makeable_count: usize,
    pub with_change_count: usize,
    pub cannot_make_count: usize,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FaceManufacturabilityState {
    pub face_id: i64,
    pub status: ManufacturabilityStatus,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub feature_id: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum SpatialHeatZone {
    /// Localized gradient radiating outward from B-rep corner/fillet edge polylines.
    EdgeProximity {
        edge_ids: Vec<i64>,
        inner_radius_mm: f64,
        outer_radius_mm: f64,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        face_ids: Vec<i64>,
    },
    /// Localized gradient radiating outward from explicit 3D segments (e.g. fillet axes).
    SegmentProximity {
        segments: Vec<([f64; 3], [f64; 3])>,
        inner_radius_mm: f64,
        outer_radius_mm: f64,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        face_ids: Vec<i64>,
    },
    /// Depth-reach heat map along a setup's inward cutting axis (`-approach_dir`).
    /// Vertices shallower than `reachable_depth_mm` stay makeable green and transition
    /// smoothly into amber/crimson across `transition_mm`.
    DepthBand {
        origin: [f64; 3],
        axis: [f64; 3],
        reachable_depth_mm: f64,
        transition_mm: f64,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        face_ids: Vec<i64>,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ManufacturabilityFeature {
    pub id: String,
    pub status: ManufacturabilityStatus,
    pub label: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setup_number: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setup_face: Option<String>,
    pub reason: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggestion: Option<String>,
    pub face_ids: Vec<i64>,
    pub edge_ids: Vec<i64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub change_group_key: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub change_group_signature: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub centroid: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub approach_dir: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub kind: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub count: Option<usize>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub spatial_zones: Vec<SpatialHeatZone>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureManufacturability {
    pub schema: String,
    pub summary: FeatureManufacturabilitySummary,
    pub face_states: Vec<FaceManufacturabilityState>,
    pub features: Vec<ManufacturabilityFeature>,
}

pub struct FeatureManufacturabilityInput<'a> {
    pub preview: &'a Value,
    pub part_geometry: &'a Value,
    pub change_groups: &'a [Value],
    pub accepted_changes: &'a Value,
    pub sharp_corners: bool,
    pub edm_slots: bool,
    pub placement_evidence: Option<&'a Value>,
    pub cannot_make_message: Option<&'a str>,
}

#[derive(Debug, Clone)]
struct FaceMeta {
    center: Option<[f64; 3]>,
    normal: Option<[f64; 3]>,
    axis: Option<[f64; 3]>,
    area: f64,
    bbox: Option<([f64; 3], [f64; 3])>,
    surface_type: Option<String>,
    material_side: Option<String>,
    radius_mm: Option<f64>,
}

#[derive(Debug, Clone)]
struct SetupInfo {
    number: usize,
    face: String,
    approach_dir: [f64; 3],
}

fn parse_face_id(name: &str) -> Option<i64> {
    let digits = name.strip_prefix('F')?;
    if digits.is_empty() || !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let number = digits.parse::<i64>().ok()?;
    (number > 0).then_some(number - 1)
}

fn approach_dir_for_face(face: &str) -> Option<[f64; 3]> {
    match face {
        ">Z" => Some([0.0, 0.0, 1.0]),
        "<Z" => Some([0.0, 0.0, -1.0]),
        ">X" => Some([1.0, 0.0, 0.0]),
        "<X" => Some([-1.0, 0.0, 0.0]),
        ">Y" => Some([0.0, 1.0, 0.0]),
        "<Y" => Some([0.0, -1.0, 0.0]),
        other => crate::milling_setup_frame::parse_indexed_face(other).map(|(_, _, dir)| dir),
    }
}

fn face_selector_for_normal(normal: [f64; 3]) -> Option<&'static str> {
    let ax = normal[0].abs();
    let ay = normal[1].abs();
    let az = normal[2].abs();
    if az >= ax && az >= ay && az >= 0.5 {
        Some(if normal[2] >= 0.0 { ">Z" } else { "<Z" })
    } else if ax >= ay && ax >= az && ax >= 0.5 {
        Some(if normal[0] >= 0.0 { ">X" } else { "<X" })
    } else if ay >= 0.5 {
        Some(if normal[1] >= 0.0 { ">Y" } else { "<Y" })
    } else {
        None
    }
}

fn parse_vec3(value: &Value) -> Option<[f64; 3]> {
    match value {
        Value::Object(map) => {
            let x = map.get("x").and_then(Value::as_f64)?;
            let y = map.get("y").and_then(Value::as_f64)?;
            let z = map.get("z").and_then(Value::as_f64)?;
            if x.is_finite() && y.is_finite() && z.is_finite() {
                Some([x, y, z])
            } else {
                None
            }
        }
        Value::Array(arr) if arr.len() == 3 => {
            let x = arr[0].as_f64()?;
            let y = arr[1].as_f64()?;
            let z = arr[2].as_f64()?;
            if x.is_finite() && y.is_finite() && z.is_finite() {
                Some([x, y, z])
            } else {
                None
            }
        }
        _ => None,
    }
}

fn normalize_vec3(v: [f64; 3]) -> Option<[f64; 3]> {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len > 1e-9 && len.is_finite() {
        Some([v[0] / len, v[1] / len, v[2] / len])
    } else {
        None
    }
}

fn parse_bbox(bbox: &Value) -> Option<([f64; 3], [f64; 3])> {
    let x0 = bbox.get("x_min")?.as_f64()?;
    let x1 = bbox.get("x_max")?.as_f64()?;
    let y0 = bbox.get("y_min")?.as_f64()?;
    let y1 = bbox.get("y_max")?.as_f64()?;
    let z0 = bbox.get("z_min")?.as_f64()?;
    let z1 = bbox.get("z_max")?.as_f64()?;
    let lo = [x0.min(x1), y0.min(y1), z0.min(z1)];
    let hi = [x0.max(x1), y0.max(y1), z0.max(z1)];
    if lo.iter().chain(hi.iter()).all(|v| v.is_finite()) {
        Some((lo, hi))
    } else {
        None
    }
}

fn bbox_center(bbox: &Value) -> Option<[f64; 3]> {
    let (lo, hi) = parse_bbox(bbox)?;
    Some([(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5])
}

fn collect_face_meta_from_slice(faces: &[Value]) -> BTreeMap<i64, FaceMeta> {
    let mut map = BTreeMap::new();
    for (idx, face) in faces.iter().enumerate() {
        let face_id = face
            .get("id")
            .and_then(Value::as_str)
            .and_then(parse_face_id)
            .unwrap_or(idx as i64);
        let bbox = parse_bbox(&face["bbox"]);
        let center = parse_vec3(&face["center"]).or_else(|| bbox_center(&face["bbox"]));
        let axis = parse_vec3(&face["axis"]).and_then(normalize_vec3);
        let normal = parse_vec3(&face["outward_normal"])
            .or_else(|| parse_vec3(&face["normal"]))
            .or(axis)
            .and_then(normalize_vec3);
        let area = face
            .get("area")
            .and_then(Value::as_f64)
            .filter(|a| a.is_finite() && *a > 0.0)
            .unwrap_or(1.0);
        let surface_type = face
            .get("type")
            .or_else(|| face.get("surface_type"))
            .and_then(Value::as_str)
            .map(|s| s.to_ascii_lowercase());
        let material_side = face
            .get("material_side")
            .and_then(Value::as_str)
            .map(|s| s.to_ascii_lowercase());
        let radius_mm = face
            .get("analytic_geometry")
            .and_then(|ag| ag.get("radius_mm"))
            .and_then(Value::as_f64)
            .or_else(|| face.get("radius").and_then(Value::as_f64))
            .or_else(|| face.get("diameter").and_then(Value::as_f64).map(|d| d * 0.5))
            .filter(|r| r.is_finite() && *r > 0.0);
        map.insert(
            face_id,
            FaceMeta {
                center,
                normal,
                axis,
                area,
                bbox,
                surface_type,
                material_side,
                radius_mm,
            },
        );
    }
    map
}

fn collect_face_meta(part_geometry: &Value) -> BTreeMap<i64, FaceMeta> {
    let Some(faces) = part_geometry.get("faces").and_then(Value::as_array) else {
        return BTreeMap::new();
    };
    collect_face_meta_from_slice(faces)
}

/// Derive 0-based outer-perimeter wall mesh face IDs from raw `part_faces` along `approach_dir`.
/// Used so `finish_envelope` ("Cut the outside profile") blockers with empty `feature_ids`
/// highlight the actual outer perimeter rim (planar side walls or circular external cylinder rim) in 3D.
pub fn outer_perimeter_wall_face_ids(part_faces: &[Value], approach_dir: [f64; 3]) -> Vec<i64> {
    let face_meta = collect_face_meta_from_slice(part_faces);
    outer_profile_side_faces(&face_meta, approach_dir, None)
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn parse_tool_diameter_mm(text: &str) -> Option<f64> {
    // Parse "Ø4.8 mm" or "Ø6 mm" from customer reach refusal text.
    let idx = text.find('Ø')?;
    let rest = &text[idx + 'Ø'.len_utf8()..];
    let num_str: String = rest
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    num_str.parse::<f64>().ok().filter(|d| d.is_finite() && *d > 0.2 && *d < 120.0)
}

fn is_reach_depth_reason(reason: &str) -> bool {
    let lower = reason.to_ascii_lowercase();
    lower.contains("deep wall")
        || lower.contains("below the material")
        || lower.contains("reaches the floor")
        || lower.contains("reaches them")
        || lower.contains("reaches it")
        || lower.contains("exceeds tool reach")
        || lower.contains("full depth")
        || (lower.contains("reach") && lower.contains("mm"))
}

fn projection_range_for_faces(
    face_meta: &BTreeMap<i64, FaceMeta>,
    face_ids: &[i64],
    dir: [f64; 3],
) -> Option<(f64, f64, [f64; 3])> {
    let mut min_p = f64::INFINITY;
    let mut max_p = f64::NEG_INFINITY;
    for face_id in face_ids {
        let Some(meta) = face_meta.get(face_id) else { continue };
        if let Some((lo, hi)) = meta.bbox {
            for &x in &[lo[0], hi[0]] {
                for &y in &[lo[1], hi[1]] {
                    for &z in &[lo[2], hi[2]] {
                        let p = dot3([x, y, z], dir);
                        min_p = min_p.min(p);
                        max_p = max_p.max(p);
                    }
                }
            }
        } else if let Some(c) = meta.center {
            let p = dot3(c, dir);
            min_p = min_p.min(p);
            max_p = max_p.max(p);
        }
    }
    if !min_p.is_finite() || !max_p.is_finite() {
        return None;
    }
    let centroid = centroid_for_faces(face_meta, face_ids)?;
    let delta = max_p - dot3(centroid, dir);
    let origin = [
        round2(centroid[0] + dir[0] * delta),
        round2(centroid[1] + dir[1] * delta),
        round2(centroid[2] + dir[2] * delta),
    ];
    Some((min_p, max_p, origin))
}

fn depth_band_for_faces(
    face_meta: &BTreeMap<i64, FaceMeta>,
    face_ids: &[i64],
    approach_dir: [f64; 3],
    reachable_depth_mm: f64,
    transition_mm: f64,
) -> Option<SpatialHeatZone> {
    let (min_p, max_p, origin) = projection_range_for_faces(face_meta, face_ids, approach_dir)?;
    let span = max_p - min_p;
    if span < 8.0 {
        return None;
    }
    let clamped_reach = reachable_depth_mm.clamp(2.0, span - 2.0);
    let clamped_trans = transition_mm.clamp(2.5, (span * 0.22).max(2.5));
    Some(SpatialHeatZone::DepthBand {
        origin,
        axis: [-approach_dir[0], -approach_dir[1], -approach_dir[2]],
        reachable_depth_mm: round2(clamped_reach),
        transition_mm: round2(clamped_trans),
        face_ids: Vec::new(),
    })
}

fn adjacent_pocket_wall_faces(
    face_meta: &BTreeMap<i64, FaceMeta>,
    floor_faces: &[i64],
    approach_dir: [f64; 3],
) -> Vec<i64> {
    // When a blocked pocket operation only references its flat floor face, gather the
    // pocket's vertical side walls & corner fillets that rise above that floor along `approach_dir`.
    if floor_faces.is_empty() {
        return Vec::new();
    }
    let mut f_lo = [f64::INFINITY; 3];
    let mut f_hi = [f64::NEG_INFINITY; 3];
    let mut any_bbox = false;
    for fid in floor_faces {
        if let Some(meta) = face_meta.get(fid) {
            if let Some((lo, hi)) = meta.bbox {
                any_bbox = true;
                for k in 0..3 {
                    f_lo[k] = f_lo[k].min(lo[k]);
                    f_hi[k] = f_hi[k].max(hi[k]);
                }
            }
        }
    }
    if !any_bbox {
        return Vec::new();
    }
    let floor_proj = floor_faces
        .iter()
        .filter_map(|id| face_meta.get(id)?.center.map(|c| dot3(c, approach_dir)))
        .fold(f64::INFINITY, f64::min);
    if !floor_proj.is_finite() {
        return Vec::new();
    }
    let tol = 1.5;
    let mut walls = Vec::new();
    for (&id, meta) in face_meta {
        if floor_faces.contains(&id) {
            continue;
        }
        let Some((lo, hi)) = meta.bbox else { continue };
        // Must be vertical relative to approach_dir (normal perpendicular to approach_dir)
        let is_vertical = meta.normal.is_some_and(|n| dot3(n, approach_dir).abs() <= 0.25)
            || meta.surface_type.as_deref().is_some_and(|t| t.contains("cylinder"));
        if !is_vertical {
            continue;
        }
        // Check lateral overlap with floor bbox (axes perpendicular to approach_dir)
        let mut lateral_overlap = true;
        for k in 0..3 {
            if approach_dir[k].abs() < 0.5 {
                if hi[k] < f_lo[k] - tol || lo[k] > f_hi[k] + tol {
                    lateral_overlap = false;
                    break;
                }
            }
        }
        if !lateral_overlap {
            continue;
        }
        // Must touch the floor elevation at its bottom and extend upward along approach_dir
        let mut min_w = f64::INFINITY;
        let mut max_w = f64::NEG_INFINITY;
        for &x in &[lo[0], hi[0]] {
            for &y in &[lo[1], hi[1]] {
                for &z in &[lo[2], hi[2]] {
                    let p = dot3([x, y, z], approach_dir);
                    min_w = min_w.min(p);
                    max_w = max_w.max(p);
                }
            }
        }
        if (min_w - floor_proj).abs() <= 2.5 && (max_w - floor_proj) >= 6.0 {
            walls.push(id);
        }
    }
    walls.sort_unstable();
    walls.dedup();
    walls
}

fn corner_segments_from_faces(
    face_meta: &BTreeMap<i64, FaceMeta>,
    face_ids: &[i64],
    approach_dir: [f64; 3],
) -> Vec<([f64; 3], [f64; 3])> {
    // Extract vertical axis segments for cylindrical/curved corner faces so corner heat maps
    // stay tightly localized to curved corners even when B-rep edge_ids are absent.
    let mut segs = Vec::new();
    for fid in face_ids {
        let Some(meta) = face_meta.get(fid) else { continue };
        let is_curved = meta
            .surface_type
            .as_deref()
            .is_some_and(|t| t.contains("cylind") || t.contains("torus") || t.contains("bspline"));
        if !is_curved {
            continue;
        }
        let Some((lo, hi)) = meta.bbox else { continue };
        let cx = (lo[0] + hi[0]) * 0.5;
        let cy = (lo[1] + hi[1]) * 0.5;
        let cz = (lo[2] + hi[2]) * 0.5;
        let mut min_p = f64::INFINITY;
        let mut max_p = f64::NEG_INFINITY;
        for &x in &[lo[0], hi[0]] {
            for &y in &[lo[1], hi[1]] {
                for &z in &[lo[2], hi[2]] {
                    let p = dot3([x, y, z], approach_dir);
                    min_p = min_p.min(p);
                    max_p = max_p.max(p);
                }
            }
        }
        if max_p - min_p >= 1.5 {
            let base = dot3([cx, cy, cz], approach_dir);
            let p0 = [
                round2(cx + approach_dir[0] * (min_p - base)),
                round2(cy + approach_dir[1] * (min_p - base)),
                round2(cz + approach_dir[2] * (min_p - base)),
            ];
            let p1 = [
                round2(cx + approach_dir[0] * (max_p - base)),
                round2(cy + approach_dir[1] * (max_p - base)),
                round2(cz + approach_dir[2] * (max_p - base)),
            ];
            segs.push((p0, p1));
        }
    }
    segs
}

fn infer_setup_for_change_group(
    face_meta: &BTreeMap<i64, FaceMeta>,
    face_ids: &[i64],
    setups: &[SetupInfo],
    op_setup_by_face: &HashMap<i64, (Option<usize>, Option<String>, Option<[f64; 3]>)>,
) -> (Option<usize>, Option<String>, Option<[f64; 3]>) {
    // 1. Prefer the machining setup of any milling operation that overlaps these faces.
    let mut votes: BTreeMap<usize, (usize, Option<String>, Option<[f64; 3]>)> = BTreeMap::new();
    for fid in face_ids {
        if let Some((Some(num), sf, dir)) = op_setup_by_face.get(fid) {
            let entry = votes.entry(*num).or_insert((0, sf.clone(), *dir));
            entry.0 += 1;
        }
    }
    if let Some((&best_num, (_, sf, dir))) = votes.iter().max_by_key(|(_, (cnt, _, _))| *cnt) {
        return (Some(best_num), sf.clone(), *dir);
    }

    // 2. If the faces are predominantly vertical pocket/slot walls (normals perpendicular to a setup axis),
    //    align with the setup whose approach axis is perpendicular to those walls (opening into the pocket!).
    let mut best_perp: Option<(&SetupInfo, usize)> = None;
    for setup in setups {
        let perp_count = face_ids
            .iter()
            .filter(|fid| {
                face_meta
                    .get(fid)
                    .and_then(|m| m.normal)
                    .is_some_and(|n| dot3(n, setup.approach_dir).abs() <= 0.25)
            })
            .count();
        if perp_count >= 2 && perp_count * 2 >= face_ids.len() {
            if best_perp.is_none_or(|(prev, prev_cnt)| {
                perp_count > prev_cnt || (perp_count == prev_cnt && setup.number < prev.number)
            }) {
                best_perp = Some((setup, perp_count));
            }
        }
    }
    if let Some((setup, _)) = best_perp {
        return (Some(setup.number), Some(setup.face.clone()), Some(setup.approach_dir));
    }

    // 3. Fallback to normal-based inference.
    infer_approach_from_faces(face_meta, face_ids, setups)
}

fn centroid_for_faces(face_meta: &BTreeMap<i64, FaceMeta>, face_ids: &[i64]) -> Option<[f64; 3]> {
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut sz = 0.0;
    let mut weight = 0.0;
    for face_id in face_ids {
        if let Some(meta) = face_meta.get(face_id) {
            if let Some(c) = meta.center {
                let w = meta.area.max(1e-3);
                sx += c[0] * w;
                sy += c[1] * w;
                sz += c[2] * w;
                weight += w;
            }
        }
    }
    if weight > 0.0 {
        Some([
            (sx / weight * 100.0).round() / 100.0,
            (sy / weight * 100.0).round() / 100.0,
            (sz / weight * 100.0).round() / 100.0,
        ])
    } else {
        None
    }
}

fn infer_approach_from_faces(
    face_meta: &BTreeMap<i64, FaceMeta>,
    face_ids: &[i64],
    setups: &[SetupInfo],
) -> (Option<usize>, Option<String>, Option<[f64; 3]>) {
    let mut sx = 0.0;
    let mut sy = 0.0;
    let mut sz = 0.0;
    for face_id in face_ids {
        if let Some(meta) = face_meta.get(face_id) {
            if let Some(n) = meta.normal {
                let w = meta.area.max(1e-3);
                sx += n[0] * w;
                sy += n[1] * w;
                sz += n[2] * w;
            }
        }
    }
    if let Some(unit) = normalize_vec3([sx, sy, sz]) {
        if let Some(selector) = face_selector_for_normal(unit) {
            if let Some(setup) = setups.iter().find(|s| s.face == selector) {
                return (Some(setup.number), Some(setup.face.clone()), Some(setup.approach_dir));
            }
            return (None, Some(selector.to_string()), Some(unit));
        }
        return (None, None, Some(unit));
    }
    (None, None, None)
}

fn outer_profile_side_faces(
    face_meta: &BTreeMap<i64, FaceMeta>,
    approach_dir: [f64; 3],
    explicit_wall_ids: Option<&BTreeSet<i64>>,
) -> Vec<i64> {
    // Outer profile steps cut the vertical perimeter side walls perpendicular to the setup approach axis
    // (planar perimeter faces, external cylindrical/conical outer rims, and explicitly verified freeform
    // vertical extruded profile walls supplied via `profile_wall_face_ids`), NEVER internal hole walls
    // or the flat top/bottom datum face whose normal is aligned with approach_dir.
    let mut side_candidates: Vec<(i64, f64)> = Vec::new();
    let mut bbox_min = [f64::INFINITY; 3];
    let mut bbox_max = [f64::NEG_INFINITY; 3];
    for meta in face_meta.values() {
        if let Some((lo, hi)) = meta.bbox {
            for k in 0..3 {
                bbox_min[k] = bbox_min[k].min(lo[k]);
                bbox_max[k] = bbox_max[k].max(hi[k]);
            }
        } else if let Some(c) = meta.center {
            for k in 0..3 {
                bbox_min[k] = bbox_min[k].min(c[k]);
                bbox_max[k] = bbox_max[k].max(c[k]);
            }
        }
    }
    if !bbox_min.iter().all(|v| v.is_finite()) || !bbox_max.iter().all(|v| v.is_finite()) {
        return Vec::new();
    }
    let span = [
        (bbox_max[0] - bbox_min[0]).max(1.0),
        (bbox_max[1] - bbox_min[1]).max(1.0),
        (bbox_max[2] - bbox_min[2]).max(1.0),
    ];
    for (&id, meta) in face_meta {
        if meta.material_side.as_deref() == Some("internal") {
            continue;
        }
        if explicit_wall_ids.is_some_and(|ids| ids.contains(&id))
            && meta.surface_type.as_deref() == Some("freeform")
        {
            side_candidates.push((id, meta.area));
            continue;
        }
        let is_cylindrical = meta
            .surface_type
            .as_deref()
            .is_some_and(|t| t.contains("cylind") || t.contains("cone"));
        if is_cylindrical {
            let axis = meta.axis.or(meta.normal);
            let Some(axis) = axis else { continue };
            // A vertical outer perimeter cylinder/cone has its axis parallel to approach_dir
            // and its bbox reaches the part's outer lateral perimeter.
            if dot3(axis, approach_dir).abs() < 0.85 {
                continue;
            }
            let touches_outer = if let Some((lo, hi)) = meta.bbox {
                (0..3).any(|k| {
                    if approach_dir[k].abs() >= 0.5 {
                        return false;
                    }
                    let tol = span[k] * 0.08 + 1.0;
                    (lo[k] - bbox_min[k]).abs() <= tol || (hi[k] - bbox_max[k]).abs() <= tol
                })
            } else {
                false
            };
            if touches_outer {
                side_candidates.push((id, meta.area));
            }
            continue;
        }
        let Some(n) = meta.normal else { continue };
        let dot = dot3(n, approach_dir).abs();
        if dot > 0.25 {
            continue;
        }
        if meta.material_side.as_deref() == Some("internal") {
            continue;
        }
        // Prefer outward-facing perimeter walls flush with the outer bounding box along their own
        // normal. Keep the tolerance tight (<= 4 mm) so internal slot/pocket side walls recessed
        // 10-15 mm inside the perimeter (e.g. F45/F51 on PT-008767) are never swept into the
        // outer profile.
        let mut is_outer = false;
        for k in 0..3 {
            if approach_dir[k].abs() >= 0.5 {
                continue;
            }
            if n[k].abs() > 0.7 {
                let edge = if n[k] > 0.0 { bbox_max[k] } else { bbox_min[k] };
                let tol = (span[k] * 0.04).clamp(1.0, 4.0);
                let hit_center = meta.center.is_some_and(|c| (c[k] - edge).abs() <= tol);
                let hit_bbox = meta.bbox.is_some_and(|(lo, hi)| {
                    let face_edge = if n[k] > 0.0 { hi[k] } else { lo[k] };
                    (face_edge - edge).abs() <= tol
                });
                if hit_center || hit_bbox {
                    is_outer = true;
                    break;
                }
            } else if n[k].abs() > 0.15 {
                let tol = (span[k] * 0.05).clamp(1.0, 5.0);
                let hit_bbox = meta.bbox.is_some_and(|(lo, hi)| {
                    if n[k] > 0.0 {
                        (hi[k] - bbox_max[k]).abs() <= tol
                    } else {
                        (lo[k] - bbox_min[k]).abs() <= tol
                    }
                });
                if hit_bbox {
                    is_outer = true;
                    break;
                }
            }
        }
        if is_outer {
            side_candidates.push((id, meta.area));
        }
    }
    let mut out: Vec<i64> = side_candidates.into_iter().map(|(id, _)| id).collect();
    out.sort_unstable();
    out.dedup();
    out
}

fn edge_break_blend_faces(face_meta: &BTreeMap<i64, FaceMeta>, approach_dir: [f64; 3]) -> Vec<i64> {
    // Edge breaks (rounds/chamfers) are slanted/blended faces (normal neither parallel nor perpendicular to approach_dir)
    // near the setup's top side — NEVER the flat top datum face itself.
    let mut out: Vec<i64> = face_meta
        .iter()
        .filter_map(|(&id, meta)| {
            let n = meta.normal?;
            let dot = n[0] * approach_dir[0] + n[1] * approach_dir[1] + n[2] * approach_dir[2];
            (dot > 0.2 && dot < 0.92).then_some(id)
        })
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

fn filter_out_datum_faces(face_meta: &BTreeMap<i64, FaceMeta>, face_ids: &[i64]) -> Vec<i64> {
    // Prevent slot/corner change groups from accidentally painting large flat outer box/datum faces
    // along ANY cardinal axis when internal slot/pocket wall faces are already present in the group.
    if face_ids.len() <= 2 || face_meta.is_empty() {
        return face_ids.to_vec();
    }
    let mut max_area = 0.0_f64;
    for meta in face_meta.values() {
        max_area = max_area.max(meta.area);
    }
    let filtered: Vec<i64> = face_ids
        .iter()
        .copied()
        .filter(|id| {
            let Some(meta) = face_meta.get(id) else { return true };
            let Some(n) = meta.normal else { return true };
            let is_cardinal_flat = n[0].abs() > 0.92 || n[1].abs() > 0.92 || n[2].abs() > 0.92;
            let is_huge_outer = max_area > 0.0 && meta.area >= max_area * 0.40;
            !(is_cardinal_flat && is_huge_outer)
        })
        .collect();
    if filtered.is_empty() {
        face_ids.to_vec()
    } else {
        filtered
    }
}

fn faces_on_setup_side(face_meta: &BTreeMap<i64, FaceMeta>, approach_dir: [f64; 3]) -> Vec<i64> {
    let mut faces: Vec<i64> = face_meta
        .iter()
        .filter_map(|(id, meta)| {
            let n = meta.normal?;
            let dot = n[0] * approach_dir[0] + n[1] * approach_dir[1] + n[2] * approach_dir[2];
            (dot >= 0.65).then_some(*id)
        })
        .collect();
    if faces.is_empty() && !face_meta.is_empty() {
        // Fallback: faces in the outer half along approach_dir
        let projections: Vec<(i64, f64)> = face_meta
            .iter()
            .filter_map(|(id, meta)| {
                let c = meta.center?;
                Some((*id, c[0] * approach_dir[0] + c[1] * approach_dir[1] + c[2] * approach_dir[2]))
            })
            .collect();
        if let (Some(&(_, min_p)), Some(&(_, max_p))) = (
            projections.iter().min_by(|a, b| a.1.total_cmp(&b.1)),
            projections.iter().max_by(|a, b| a.1.total_cmp(&b.1)),
        ) {
            let threshold = min_p + (max_p - min_p) * 0.55;
            faces = projections
                .into_iter()
                .filter_map(|(id, p)| (p >= threshold).then_some(id))
                .collect();
        }
    }
    faces.sort_unstable();
    faces.dedup();
    faces
}

fn collect_setups(preview: &Value, milling_ops: &[&Value]) -> Vec<SetupInfo> {
    let mut setups = Vec::new();
    if let Some(planned) = preview
        .get("coverage")
        .and_then(|c| c.get("setup_plan"))
        .and_then(|s| s.get("setups"))
        .and_then(Value::as_array)
    {
        let mut ranked: Vec<(usize, String)> = planned
            .iter()
            .enumerate()
            .filter_map(|(idx, s)| {
                let face = s.get("face").and_then(Value::as_str)?;
                approach_dir_for_face(face)?;
                let rank = s.get("rank").and_then(Value::as_u64).map(|r| r as usize).unwrap_or(idx + 1);
                Some((rank, face.to_string()))
            })
            .collect();
        ranked.sort_by_key(|(rank, _)| *rank);
        for (idx, (rank, face)) in ranked.into_iter().enumerate() {
            if let Some(dir) = approach_dir_for_face(&face) {
                setups.push(SetupInfo {
                    number: if rank > 0 { rank } else { idx + 1 },
                    face,
                    approach_dir: dir,
                });
            }
        }
    }
    if setups.is_empty() {
        let mut seen = Vec::new();
        for op in milling_ops {
            if let Some(face) = operation_face(op) {
                if !seen.contains(&face) {
                    seen.push(face);
                }
            }
        }
        for (idx, face) in seen.into_iter().enumerate() {
            if let Some(dir) = approach_dir_for_face(&face) {
                setups.push(SetupInfo {
                    number: idx + 1,
                    face,
                    approach_dir: dir,
                });
            }
        }
    }
    setups
}

fn operation_face(op: &Value) -> Option<String> {
    let face = op
        .get("cutting_setups")
        .and_then(Value::as_array)
        .and_then(|arr| arr.first())
        .and_then(|s| s.get("access_face"))
        .and_then(Value::as_str)
        .or_else(|| op.get("planned_face").and_then(Value::as_str))?;
    approach_dir_for_face(face).map(|_| face.to_string())
}

fn operation_base_name(label: &str) -> String {
    // Strip trailing pass suffix like ": roughing pass 3" and tool clauses like "with the Ø50 mm face mill".
    let no_pass = if let Some(idx) = label.rfind(':') {
        let tail = label[idx + 1..].trim().to_ascii_lowercase();
        if tail.ends_with(|c: char| c.is_ascii_digit())
            && (tail.contains("pass ") || tail.starts_with("pass "))
        {
            label[..idx].trim()
        } else {
            label.trim()
        }
    } else {
        label.trim()
    };
    let lower = no_pass.to_ascii_lowercase();
    for marker in [" with the ", " with a ", " with an ", " using the ", " using a ", " using an "] {
        if let Some(idx) = lower.find(marker) {
            let trimmed = no_pass[..idx].trim();
            if !trimmed.is_empty() {
                return trimmed.to_string();
            }
        }
    }
    no_pass.to_string()
}

fn customer_step_reason(op: &Value) -> String {
    let mut reasons: Vec<String> = op
        .get("reasons")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .collect();
    if let Some(note) = op.get("coverage_note").and_then(Value::as_str).map(str::trim) {
        if !note.is_empty() {
            reasons.push(note.to_string());
        }
    }
    let chosen = reasons
        .iter()
        .find(|r| {
            let l = r.to_ascii_lowercase();
            !l.starts_with("the material mesh is not available")
                && !l.starts_with("the preceding process or operation")
        })
        .or_else(|| reasons.first())
        .cloned()
        .unwrap_or_else(|| "This feature exceeds standard CNC milling capability.".to_string());
    let cleaned = if let Some(idx) = chosen.find("preview could not be generated:") {
        chosen[idx + "preview could not be generated:".len()..].trim()
    } else {
        chosen.as_str()
    };
    cleaned.split(';').next().unwrap_or(cleaned).trim().to_string()
}

fn format_mm(val: f64) -> String {
    if (val - val.round()).abs() < 1e-6 {
        format!("{}", val.round() as i64)
    } else {
        let s = format!("{val:.2}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

fn change_group_label_and_reason(group: &Value) -> (String, String, Option<String>) {
    let kind = group.get("kind").and_then(Value::as_str).unwrap_or("");
    let count = group.get("count").and_then(Value::as_u64).unwrap_or(1) as usize;
    let made = group.get("made_radius_mm").and_then(Value::as_f64).unwrap_or(0.0);
    let step = group.get("step_radius_mm").and_then(Value::as_f64);
    let raw_label = group.get("label").and_then(Value::as_str).unwrap_or("");
    let raw_reason = group.get("reason").and_then(Value::as_str).unwrap_or("");

    match kind {
        "milling_corner_radius" => {
            let noun = if count == 1 { "inside corner" } else { "inside corners" };
            let r = format_mm(made);
            let label = format!("{count} {noun} (R0 → R{r} mm)");
            let reason = format!(
                "Rotating end mills cannot cut sharp 0 mm inside corners and will machine an R{r} mm fillet instead. Accepting confirms R{r} mm rounded corners on the finished part."
            );
            (label, reason, Some(format!("Accept R{r} mm rounded corners to continue with automatic pricing.")))
        }
        "milling_fillet_radius" => {
            let noun = if count == 1 { "inside corner" } else { "inside corners" };
            let from = step.map(format_mm).unwrap_or_else(|| "0".into());
            let r = format_mm(made);
            let label = format!("{count} {noun} (R{from} → R{r} mm)");
            let reason = format!(
                "Inside corner radius will increase from R{from} mm to R{r} mm to match the cutter that reaches this depth. Accepting confirms R{r} mm corners on the finished part."
            );
            (label, reason, Some(format!("Accept R{r} mm corners to continue with automatic pricing.")))
        }
        "milling_slot_uncut" => {
            let width_val = step.unwrap_or(0.0);
            let width = step.map(format_mm).unwrap_or_else(|| "?".into());
            let is_truly_narrow = width_val > 0.0 && width_val <= 6.0;
            let label = if !raw_label.is_empty() {
                raw_label.to_string()
            } else if is_truly_narrow {
                let noun = if count == 1 { "narrow slot" } else { "narrow slots" };
                format!("{count} {noun} ({width} mm wide) left uncut")
            } else {
                let noun = if count == 1 { "pocket / slot" } else { "pockets / slots" };
                format!("{count} {noun} ({width} mm wide) left uncut")
            };
            let reason = if !raw_reason.is_empty() {
                raw_reason.to_string()
            } else if is_truly_narrow {
                format!("No standard end mill fits a {width} mm wide slot at this depth. Accepting leaves the uncut material in place on the finished part.")
            } else {
                format!("No standard end mill reaches the full depth of this {width} mm region. Accepting leaves the unreachable material uncut on the finished part.")
            };
            (label, reason, Some("Accept leaving this material uncut, revise the CAD geometry, or request manual review.".into()))
        }
        "milling_slot_depth" => {
            let noun = if count == 1 { "deep slot" } else { "deep slots" };
            let drawn = step.map(format_mm).unwrap_or_else(|| "?".into());
            let cut = format_mm(made);
            let label = format!("{count} {noun} cut to {cut} mm (drawn {drawn} mm)");
            let reason = format!(
                "Available cutters for this width reach {cut} mm depth instead of the drawn {drawn} mm. Accepting confirms the shallower {cut} mm cut on the finished part."
            );
            (label, reason, Some(format!("Accept {cut} mm cut depth or widen the slot for a longer cutter.")))
        }
        "milling_gap_uncut" => {
            let noun = if count == 1 { "narrow gap" } else { "narrow gaps" };
            let label = format!("{count} {noun} left uncut");
            let reason = "Our smallest end mill cannot fit into this narrow gap. Accepting leaves the material uncut on the finished part.".into();
            (label, reason, Some("Accept leaving the gap uncut or widen it in CAD.".into()))
        }
        "drill_point" => {
            let label = if !raw_label.is_empty() {
                raw_label.to_string()
            } else {
                format!("{count} hole floor{} (conical drill point)", if count == 1 { "" } else { "s" })
            };
            let reason = if !raw_reason.is_empty() {
                raw_reason.to_string()
            } else {
                "Drilling leaves a 118° conical point at the bottom instead of a flat floor. Accepting confirms the conical drill-point floor.".into()
            };
            (label, reason, Some("Accept the conical drill-point hole floor.".into()))
        }
        "indexed_angle" => {
            let label = if !raw_label.is_empty() {
                raw_label.to_string()
            } else if count == 1 {
                "1 angled setup: manual angular indexing (±1°)".into()
            } else {
                format!("{count} angled setups: manual angular indexing (±1°)")
            };
            let reason = if !raw_reason.is_empty() {
                raw_reason.to_string()
            } else {
                "Machined via manual indexed setups without a CNC 4th axis. Angular position tolerance is ±1°.".into()
            };
            (
                label,
                reason,
                Some("Accept ±1° manual angular indexing tolerance to proceed with automatic pricing.".into()),
            )
        }
        "requires_4th_axis_rotary_indexing" => {
            let label = if !raw_label.is_empty() {
                raw_label.to_string()
            } else if count == 1 {
                "1 angled setup: requires 4th-axis rotary indexing".into()
            } else {
                format!("{count} angled setups: requires 4th-axis rotary indexing")
            };
            let reason = if !raw_reason.is_empty() {
                raw_reason.to_string()
            } else {
                "Manual angular indexing (±1°) exceeds the required positional tolerance and needs a 4th-axis rotary table (not available in our shop).".into()
            };
            (
                label,
                reason,
                Some("This part requires a 4th-axis rotary table (not available in our shop). Request manual engineering review or align holes to cardinal axes.".into()),
            )
        }
        "milling_not_made" => {
            let label = if !raw_label.is_empty() {
                if count > 1 {
                    format!("{count} × {raw_label}")
                } else {
                    raw_label.to_string()
                }
            } else {
                "Unmachined feature".into()
            };
            let reason = if !raw_reason.is_empty() {
                raw_reason.to_string()
            } else {
                "This feature cannot be cut automatically; material stays in place.".into()
            };
            (label, reason, Some("Accept remaining material or request a manual review.".into()))
        }
        _ => {
            let label = if !raw_label.is_empty() {
                raw_label.to_string()
            } else {
                format!("{count} feature adjustment{}", if count == 1 { "" } else { "s" })
            };
            let reason = if !raw_reason.is_empty() {
                raw_reason.to_string()
            } else {
                "This feature requires a small machining adjustment.".into()
            };
            (label, reason, Some("Accept change to proceed with automatic pricing.".into()))
        }
    }
}

fn is_change_accepted(accepted_changes: &Value, key: &str, signature: &str) -> bool {
    if key.is_empty() || signature.is_empty() {
        return false;
    }
    accepted_changes
        .get(key)
        .and_then(Value::as_str)
        .is_some_and(|saved| saved == signature)
}

fn extract_i64_vec(value: &Value) -> Vec<i64> {
    let mut set = BTreeSet::new();
    for item in value.as_array().into_iter().flatten() {
        if let Some(id) = item.as_i64() {
            if id >= 0 {
                set.insert(id);
            }
        } else if let Some(s) = item.as_str() {
            if let Some(id) = parse_face_id(s) {
                set.insert(id);
            }
        }
    }
    set.into_iter().collect()
}

fn parse_setup_number_from_text(text: &str) -> Option<usize> {
    let lower = text.to_ascii_lowercase();
    let idx = lower.find("setup ")?;
    let rest = &text[idx + 6..];
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<usize>().ok().filter(|n| *n > 0)
}

fn parse_depth_mm_from_reason(reason: &str) -> Option<f64> {
    let lower = reason.to_ascii_lowercase();
    for needle in [" mm deep", " mm reach"] {
        if let Some(pos) = lower.find(needle) {
            let prefix = &reason[..pos];
            let token: String = prefix
                .chars()
                .rev()
                .take_while(|c| c.is_ascii_digit() || *c == '.')
                .collect::<String>()
                .chars()
                .rev()
                .collect();
            if let Ok(val) = token.parse::<f64>() {
                if val.is_finite() && val > 0.0 {
                    return Some(val);
                }
            }
        }
    }
    None
}

fn parse_fillet_radius_mm(face_meta: &BTreeMap<i64, FaceMeta>, face_ids: &[i64], reason: &str) -> Option<f64> {
    let mut min_r: Option<f64> = None;
    for id in face_ids {
        if let Some(meta) = face_meta.get(id) {
            if meta.surface_type.as_deref() == Some("cylinder")
                && meta.material_side.as_deref() == Some("internal")
            {
                if let Some(r) = meta.radius_mm {
                    min_r = Some(min_r.map_or(r, |cur| cur.min(r)));
                }
            }
        }
    }
    if min_r.is_some() {
        return min_r;
    }
    // Fallback: parse "R2 mm" or "R2.5 mm" from reason text.
    let bytes = reason.as_bytes();
    for i in 0..bytes.len() {
        if bytes[i] == b'R' && (i == 0 || !bytes[i - 1].is_ascii_alphabetic()) {
            let rest = &reason[i + 1..];
            let num_str: String = rest
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.')
                .collect();
            if !num_str.is_empty() && rest[num_str.len()..].starts_with(" mm") {
                if let Ok(val) = num_str.parse::<f64>() {
                    if val.is_finite() && val > 0.0 {
                        return Some(val);
                    }
                }
            }
        }
    }
    None
}

fn is_cardinal_plane(meta: &FaceMeta) -> bool {
    meta.surface_type.as_deref() == Some("plane")
        && meta
            .normal
            .is_some_and(|n| n[0].abs().max(n[1].abs()).max(n[2].abs()) >= 0.985)
}

fn is_small_corner_blend(meta: &FaceMeta) -> bool {
    meta.surface_type.as_deref() == Some("freeform") && meta.area < 100.0
}

fn is_internal_fillet_cyl(meta: &FaceMeta) -> bool {
    meta.surface_type.as_deref() == Some("cylinder")
        && meta.material_side.as_deref() == Some("internal")
}

fn recommended_fillet_radius_mm(current_r: f64, depth_mm: Option<f64>) -> f64 {
    let target_depth = depth_mm.unwrap_or(30.0);
    // Standard end mills reliably reach ~4x diameter (4 * 2R = 8R) with standard/long-neck tooling.
    let standard_radii = [3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0];
    for &r in &standard_radii {
        if r > current_r + 0.5 && (r * 8.0) >= target_depth {
            return r;
        }
    }
    10.0_f64.max((current_r * 2.0).ceil())
}

fn actionable_redesign_suggestion(
    face_meta: &BTreeMap<i64, FaceMeta>,
    face_ids: &[i64],
    reason: &str,
    op_type: &str,
) -> String {
    let lower = reason.to_ascii_lowercase();
    let depth = parse_depth_mm_from_reason(reason);
    let has_internal_fillet = !face_ids.is_empty()
        && face_ids
            .iter()
            .any(|id| face_meta.get(id).is_some_and(is_internal_fillet_cyl));
    let all_small_blends = !face_ids.is_empty()
        && face_ids
            .iter()
            .all(|id| face_meta.get(id).is_some_and(is_small_corner_blend));

    if has_internal_fillet || lower.contains("inside fillet") || lower.contains("concave radi") {
        if let Some(cur_r) = parse_fillet_radius_mm(face_meta, face_ids, reason) {
            let rec_r = recommended_fillet_radius_mm(cur_r, depth);
            if let Some(d) = depth {
                if d > 65.0 {
                    return format!(
                        "Increase internal fillet radius from R{} mm to at least R{} mm (or reduce pocket depth from {} mm so a standard end mill reaches), or request Sinker EDM.",
                        format_mm(cur_r),
                        format_mm(rec_r),
                        format_mm(d),
                    );
                }
                return format!(
                    "Increase internal fillet radius from R{} mm to at least R{} mm so a standard end mill can reach {} mm depth, or request Sinker EDM.",
                    format_mm(cur_r),
                    format_mm(rec_r),
                    format_mm(d),
                );
            }
            return format!(
                "Increase internal fillet radius from R{} mm to at least R{} mm so a standard end mill fits, or request Sinker EDM.",
                format_mm(cur_r),
                format_mm(rec_r),
            );
        }
        return "Increase internal fillet radii so a standard long-reach end mill fits, or request Sinker EDM.".into();
    }

    if all_small_blends {
        if let Some(d) = depth {
            return format!(
                "Increase corner blend radii to at least R5 mm (or simplify the 3-way junction) so a standard cutter can reach {} mm depth, or request Sinker EDM.",
                format_mm(d),
            );
        }
        return "Increase corner blend radii to at least R5 mm (or simplify the 3-way junction), or request Sinker EDM.".into();
    }

    if is_reach_depth_reason(reason) || op_type.contains("pocket") || op_type.contains("slot") {
        if let Some(d) = depth {
            return format!(
                "Reduce feature depth below {} mm or widen internal corner radii so a longer-reach cutter fits, or request a manual review.",
                format_mm(d),
            );
        }
        return "Reduce feature depth or widen internal corner radii so a standard cutter can reach, or request a manual review.".into();
    }

    "Adjust feature geometry for 3-axis tool access or request a manual engineering review.".into()
}

fn blocked_surface_label(face_meta: &BTreeMap<i64, FaceMeta>, face_ids: &[i64], reason: &str) -> String {
    let lower_reason = reason.to_ascii_lowercase();
    let count = face_ids.len();

    let all_internal_fillets = !face_ids.is_empty()
        && face_ids
            .iter()
            .all(|id| face_meta.get(id).is_some_and(is_internal_fillet_cyl));
    if all_internal_fillets || lower_reason.contains("inside fillet") {
        let radius_suffix = parse_fillet_radius_mm(face_meta, face_ids, reason)
            .map(|r| format!(" (R{} mm)", format_mm(r)))
            .unwrap_or_default();
        let prefix = if is_reach_depth_reason(reason) {
            if count == 1 { "Deep internal fillet" } else { "Deep internal fillets" }
        } else if count == 1 {
            "Tight internal fillet"
        } else {
            "Tight internal fillets"
        };
        return format!("{prefix}{radius_suffix}");
    }

    let all_small_blends = !face_ids.is_empty()
        && face_ids
            .iter()
            .all(|id| face_meta.get(id).is_some_and(is_small_corner_blend));
    if all_small_blends {
        return if count == 1 {
            "Tight corner blend".into()
        } else {
            "Tight corner blends".into()
        };
    }

    let all_fillets_and_blends = !face_ids.is_empty()
        && face_ids
            .iter()
            .any(|id| face_meta.get(id).is_some_and(is_internal_fillet_cyl))
        && face_ids.iter().all(|id| {
            face_meta
                .get(id)
                .is_some_and(|m| is_internal_fillet_cyl(m) || is_small_corner_blend(m))
        });
    if all_fillets_and_blends {
        let radius_suffix = parse_fillet_radius_mm(face_meta, face_ids, reason)
            .map(|r| format!(" (R{} mm)", format_mm(r)))
            .unwrap_or_default();
        return format!("Deep internal fillets & corner blends{radius_suffix}");
    }

    let all_planar = !face_ids.is_empty()
        && face_ids
            .iter()
            .all(|id| face_meta.get(id).and_then(|m| m.surface_type.as_deref()) == Some("plane"));

    if all_planar {
        let all_cardinal = face_ids
            .iter()
            .all(|id| face_meta.get(id).is_some_and(is_cardinal_plane));
        if all_cardinal {
            if is_reach_depth_reason(reason) {
                return if count == 1 {
                    "Deep flat wall".into()
                } else {
                    format!("{count} deep flat walls")
                };
            }
            return if count == 1 {
                "Unreachable flat wall".into()
            } else {
                format!("{count} unreachable flat walls")
            };
        }
        if is_reach_depth_reason(reason) {
            return if count == 1 {
                "Deep angled face".into()
            } else {
                format!("{count} deep angled faces")
            };
        }
        return if count == 1 {
            "Unreachable angled face".into()
        } else {
            format!("{count} unreachable angled faces")
        };
    }

    if lower_reason.contains("concave radi") {
        let radius_suffix = parse_fillet_radius_mm(face_meta, face_ids, reason)
            .map(|r| format!(" (R{} mm)", format_mm(r)))
            .unwrap_or_default();
        return format!("Tight inside surface radius{radius_suffix}");
    }
    if is_reach_depth_reason(reason) {
        return if count == 1 {
            "Deep contoured surface".into()
        } else {
            "Deep contoured surfaces".into()
        };
    }
    if count == 1 {
        "Unreachable contoured surface".into()
    } else {
        "Unreachable contoured surfaces".into()
    }
}

/// Ensure no two `CannotMake` cards ever share an identical title by appending a concise
/// depth or setup qualifier when collisions occur.
fn disambiguate_cannot_make_labels(features: &mut [ManufacturabilityFeature]) {
    let mut counts: HashMap<String, usize> = HashMap::new();
    for f in features.iter() {
        *counts.entry(f.label.clone()).or_insert(0) += 1;
    }
    let mut used: HashSet<String> = HashSet::new();
    for f in features.iter_mut() {
        if counts.get(&f.label).copied().unwrap_or(0) > 1 {
            let candidate = if let Some(d) = parse_depth_mm_from_reason(&f.reason) {
                format!("{} ({} mm deep)", f.label, format_mm(d))
            } else if let Some(sn) = f.setup_number {
                format!("{} (Setup {sn})", f.label)
            } else {
                f.label.clone()
            };
            if used.insert(candidate.clone()) {
                f.label = candidate;
            } else if let Some(sn) = f.setup_number {
                let with_setup = format!("{candidate} · Setup {sn}");
                f.label = with_setup.clone();
                used.insert(with_setup);
            }
        } else {
            used.insert(f.label.clone());
        }
    }
}

/// Consolidate repetitive infrastructure/identical `Makeable` operations so customers see clean,
/// intelligible features (e.g. one "Rough stock levels" card instead of N per-level roughing rows,
/// and "4 × Mill 15 x 9 mm through pocket" instead of 4 identical cards on the same setup).
fn consolidate_makeable_features(
    raw: Vec<ManufacturabilityFeature>,
    face_meta: &BTreeMap<i64, FaceMeta>,
) -> Vec<ManufacturabilityFeature> {
    let mut out: Vec<ManufacturabilityFeature> = Vec::with_capacity(raw.len());
    let mut group_idx: HashMap<String, usize> = HashMap::new();
    let mut base_labels: Vec<String> = Vec::with_capacity(raw.len());

    for feat in raw {
        let lower = feat.label.to_ascii_lowercase();
        let is_level_rough = lower.starts_with("rough the waste above the part level")
            || lower == "rough stock levels";
        let merge_key = if is_level_rough {
            Some("__level_rough__".to_string())
        } else if feat.kind.as_deref() == Some("operation") {
            Some(format!("op|{}|{}", feat.setup_number.unwrap_or(0), lower))
        } else {
            None
        };

        if let Some(key) = merge_key {
            if let Some(&idx) = group_idx.get(&key) {
                let existing = &mut out[idx];
                let mut merged: BTreeSet<i64> = existing.face_ids.iter().copied().collect();
                merged.extend(feat.face_ids.iter().copied());
                existing.face_ids = merged.into_iter().collect();
                let new_count = existing.count.unwrap_or(1) + feat.count.unwrap_or(1);
                existing.count = Some(new_count);
                existing.centroid = centroid_for_faces(face_meta, &existing.face_ids);
                if key == "__level_rough__" {
                    existing.label = "Rough stock levels".into();
                } else {
                    existing.label = format!("{new_count} × {}", base_labels[idx]);
                }
                continue;
            }
            let idx = out.len();
            group_idx.insert(key, idx);
            base_labels.push(feat.label.clone());
            out.push(feat);
        } else {
            base_labels.push(feat.label.clone());
            out.push(feat);
        }
    }
    out
}

/// Count distinct coaxial angled holes among cylindrical faces in `faces`.
/// Two cylindrical faces belong to the same stepped/counterbored hole when their axes are parallel
/// (`|dot| >= 0.999`) and their centers lie on the same 3D axis line within 1.0 mm.
fn count_distinct_coaxial_holes(face_meta: &BTreeMap<i64, FaceMeta>, faces: &[i64]) -> usize {
    let mut axes: Vec<([f64; 3], [f64; 3])> = Vec::new();
    for fid in faces {
        let Some(meta) = face_meta.get(fid) else { continue };
        if meta.surface_type.as_deref() != Some("cylinder") {
            continue;
        }
        let (Some(axis), Some(center)) = (meta.axis, meta.center) else { continue };
        let same_hole = axes.iter().any(|(a, c)| {
            let dot = (axis[0] * a[0] + axis[1] * a[1] + axis[2] * a[2]).abs();
            if dot < 0.999 {
                return false;
            }
            let rel = [center[0] - c[0], center[1] - c[1], center[2] - c[2]];
            let along = rel[0] * a[0] + rel[1] * a[1] + rel[2] * a[2];
            let perp_sq = (rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2] - along * along).max(0.0);
            perp_sq.sqrt() <= 1.0
        });
        if !same_hole {
            axes.push((axis, center));
        }
    }
    axes.len()
}

/// Parse an ISO precision fit token (`H6`, `H7`, `H8`, `G7`, `JS7`, `K7`, `M7`, `P7`, `h6`, `g6`, etc.)
/// and return `(fit_label, approximate_positional_tolerance_mm)`.
fn detect_precision_fit_token(text: &str) -> Option<(String, f64)> {
    for raw in text.split(|c: char| !c.is_ascii_alphanumeric()) {
        if raw.len() < 2 || raw.len() > 3 {
            continue;
        }
        let bytes = raw.as_bytes();
        let last = *bytes.last()?;
        if !last.is_ascii_digit() {
            continue;
        }
        let grade = last - b'0';
        if !(5..=8).contains(&grade) {
            continue;
        }
        let prefix = &raw[..raw.len() - 1];
        let valid_prefix = matches!(
            prefix,
            "H" | "G" | "F" | "J" | "JS" | "K" | "M" | "N" | "P" | "h" | "g" | "f" | "j" | "js" | "k" | "m" | "n" | "p"
        );
        if valid_prefix {
            let tol = match grade {
                5 => 0.01,
                6 => 0.015,
                7 => 0.02,
                _ => 0.03,
            };
            return Some((raw.to_string(), tol));
        }
    }
    None
}

fn general_tolerance_class_mm(class: &str) -> Option<f64> {
    match class.trim().to_ascii_lowercase().as_str() {
        "f" | "fine" | "precision" | "tight" | "iso2768-f" | "iso_2768_f" => Some(0.10),
        "m" | "medium" | "standard" | "iso2768-m" | "iso_2768_m" => Some(0.30),
        "c" | "coarse" | "iso2768-c" | "iso_2768_c" => Some(0.80),
        "v" | "very_coarse" | "iso2768-v" | "iso_2768_v" => Some(1.50),
        _ => None,
    }
}

fn radial_dist_perp_to_axis(pt: [f64; 3], center: [f64; 3], rot_axis: char) -> f64 {
    let dx = pt[0] - center[0];
    let dy = pt[1] - center[1];
    let dz = pt[2] - center[2];
    match rot_axis {
        'X' => (dy * dy + dz * dz).sqrt(),
        'Y' => (dx * dx + dz * dz).sqrt(),
        _ => (dx * dx + dy * dy).sqrt(),
    }
}

fn part_center_and_max_radius(
    preview: &Value,
    face_meta: &BTreeMap<i64, FaceMeta>,
    indexed_faces: &[i64],
    rot_axis: char,
) -> Option<f64> {
    // 1. Compute part center from all faces in `face_meta`, else bounding_box / finished_envelope.
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut has_bounds = false;
    for meta in face_meta.values() {
        if let Some((flo, fhi)) = meta.bbox {
            has_bounds = true;
            for k in 0..3 {
                lo[k] = lo[k].min(flo[k]);
                hi[k] = hi[k].max(fhi[k]);
            }
        } else if let Some(c) = meta.center {
            has_bounds = true;
            for k in 0..3 {
                lo[k] = lo[k].min(c[k]);
                hi[k] = hi[k].max(c[k]);
            }
        }
    }
    let env = preview
        .get("finished_envelope")
        .filter(|v| v.is_object())
        .or_else(|| preview.get("geometry_plan").and_then(|g| g.get("finished_envelope")).filter(|v| v.is_object()))
        .or_else(|| preview.get("bounding_box").filter(|v| v.is_object()));

    let center = if has_bounds {
        [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5]
    } else if let Some(e) = env {
        let cx = e.get("center_mm").and_then(|c| c.get("x")).and_then(Value::as_f64).unwrap_or(0.0);
        let cy = e.get("center_mm").and_then(|c| c.get("y")).and_then(Value::as_f64).unwrap_or(0.0);
        let cz = e.get("center_mm").and_then(|c| c.get("z")).and_then(Value::as_f64).unwrap_or(0.0);
        [cx, cy, cz]
    } else {
        [0.0, 0.0, 0.0]
    };

    let mut max_r: Option<f64> = None;
    for fid in indexed_faces {
        if let Some(meta) = face_meta.get(fid) {
            if let Some((flo, fhi)) = meta.bbox {
                for &x in &[flo[0], fhi[0]] {
                    for &y in &[flo[1], fhi[1]] {
                        for &z in &[flo[2], fhi[2]] {
                            let r = radial_dist_perp_to_axis([x, y, z], center, rot_axis);
                            max_r = Some(max_r.map_or(r, |cur| cur.max(r)));
                        }
                    }
                }
            } else if let Some(c) = meta.center {
                let r = radial_dist_perp_to_axis(c, center, rot_axis);
                max_r = Some(max_r.map_or(r, |cur| cur.max(r)));
            }
        }
    }
    if max_r.is_some_and(|r| r > 0.0) {
        return max_r;
    }
    if has_bounds {
        let sx = (hi[0] - lo[0]).max(0.0);
        let sy = (hi[1] - lo[1]).max(0.0);
        let sz = (hi[2] - lo[2]).max(0.0);
        let diam = match rot_axis {
            'X' => sy.max(sz),
            'Y' => sx.max(sz),
            _ => sx.max(sy),
        };
        if diam > 0.0 {
            return Some(diam * 0.5);
        }
    }
    if let Some(e) = env {
        if let Some((elo, ehi)) = parse_bbox(e) {
            let sx = (ehi[0] - elo[0]).max(0.0);
            let sy = (ehi[1] - elo[1]).max(0.0);
            let sz = (ehi[2] - elo[2]).max(0.0);
            let diam = match rot_axis {
                'X' => sy.max(sz),
                'Y' => sx.max(sz),
                _ => sx.max(sy),
            };
            if diam > 0.0 {
                return Some(diam * 0.5);
            }
        }
        let l = e.get("length").or_else(|| e.get("width_mm")).and_then(Value::as_f64).unwrap_or(0.0);
        let w = e.get("width").or_else(|| e.get("height_mm")).and_then(Value::as_f64).unwrap_or(0.0);
        let h = e.get("height").or_else(|| e.get("depth_mm")).and_then(Value::as_f64).unwrap_or(0.0);
        let diam = match rot_axis {
            'X' => w.max(h),
            'Y' => l.max(h),
            _ => l.max(w),
        };
        if diam > 0.0 {
            return Some(diam * 0.5);
        }
    }
    None
}

/// Evaluate whether manual ±1° angular indexing on this part exceeds positional tolerance or affects
/// precision/H7 holes, returning a hard `CannotMake` card (`requires_4th_axis_rotary_indexing`) when
/// a 4th-axis rotary table (not available in our shop) is required.
fn indexed_angle_precision_blocker(
    preview: &Value,
    face_meta: &BTreeMap<i64, FaceMeta>,
    change_groups: &[Value],
    setups: &[SetupInfo],
) -> Option<ManufacturabilityFeature> {
    // 1. Check explicit `requires_4th_axis_rotary_indexing` review/blocker item in verdict or change_groups.
    let matches_4th_axis = |g: &Value| {
        g.get("kind").and_then(Value::as_str) == Some(REQUIRES_4TH_AXIS_KIND)
            || g.get("code").and_then(Value::as_str) == Some(REQUIRES_4TH_AXIS_KIND)
            || g.get("operation_type").and_then(Value::as_str) == Some(REQUIRES_4TH_AXIS_KIND)
            || g.get("requires_4th_axis").and_then(Value::as_bool) == Some(true)
    };
    let explicit_group = change_groups
        .iter()
        .find(|g| matches_4th_axis(g))
        .or_else(|| {
            preview
                .get("verdict")
                .and_then(|v| v.get("manual_review_reasons"))
                .and_then(Value::as_array)
                .and_then(|arr| arr.iter().find(|g| matches_4th_axis(g)))
        })
        .or_else(|| {
            preview
                .get("verdict")
                .and_then(|v| v.get("missing"))
                .and_then(Value::as_array)
                .and_then(|arr| arr.iter().find(|g| matches_4th_axis(g)))
        });

    if let Some(group) = explicit_group {
        let face_ids = extract_i64_vec(&group["face_ids"]);
        let count = group.get("count").and_then(Value::as_u64).unwrap_or(1) as usize;
        let label = group
            .get("label")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| {
                if count == 1 {
                    "1 angled setup: requires 4th-axis rotary indexing".into()
                } else {
                    format!("{count} angled setups: requires 4th-axis rotary indexing")
                }
            });
        let reason = group
            .get("reason")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| {
                "Manual angular indexing (±1°) exceeds the required positional tolerance and requires a 4th-axis rotary table (not available in our shop).".into()
            });
        let centroid = centroid_for_faces(face_meta, &face_ids);
        return Some(ManufacturabilityFeature {
            id: "requires-4th-axis-rotary-indexing".into(),
            status: ManufacturabilityStatus::CannotMake,
            label,
            setup_number: None,
            setup_face: None,
            reason,
            suggestion: Some(
                "This part requires a 4th-axis rotary table (not available in our shop). Request manual engineering review or align holes to cardinal axes.".into(),
            ),
            face_ids,
            edge_ids: Vec::new(),
            change_group_key: None,
            change_group_signature: None,
            centroid,
            approach_dir: None,
            kind: Some(REQUIRES_4TH_AXIS_KIND.into()),
            count: Some(count),
            spatial_zones: Vec::new(),
        });
    }

    // 2. Inspect indexed setups in setup_plan + indexed_angle change_groups.
    let mut indexed_setups: Vec<(&SetupInfo, char, f64)> = Vec::new();
    for s in setups {
        if let Some((rot_axis, deg, _)) = crate::milling_setup_frame::parse_indexed_face(&s.face) {
            indexed_setups.push((s, rot_axis, deg));
        }
    }
    let amber_group = change_groups
        .iter()
        .find(|g| g.get("kind").and_then(Value::as_str) == Some("indexed_angle"));
    if indexed_setups.is_empty() && amber_group.is_none() {
        return None;
    }

    let mut face_set: BTreeSet<i64> = BTreeSet::new();
    if let Some(g) = amber_group {
        face_set.extend(extract_i64_vec(&g["face_ids"]));
    }
    let setup_plan = preview
        .get("coverage")
        .and_then(|c| c.get("setup_plan"))
        .or_else(|| preview.get("geometry_plan").and_then(|g| g.get("coverage")).and_then(|c| c.get("setup_plan")));
    let mut indexed_selectors: BTreeSet<String> = indexed_setups.iter().map(|(s, _, _)| s.face.clone()).collect();
    let mut indexed_ranks: BTreeSet<i64> = indexed_setups.iter().map(|(s, _, _)| s.number as i64).collect();
    if let Some(arr) = setup_plan.and_then(|sp| sp.get("setups")).and_then(Value::as_array) {
        for s in arr {
            let face = s.get("face").and_then(Value::as_str).unwrap_or("");
            if s.get("indexed").and_then(Value::as_bool) == Some(true)
                || crate::milling_setup_frame::is_indexed_face(face)
            {
                if !face.is_empty() {
                    indexed_selectors.insert(face.to_string());
                }
                if let Some(rank) = s.get("rank").and_then(Value::as_i64) {
                    indexed_ranks.insert(rank);
                }
                face_set.extend(extract_i64_vec(&s["feature_ids"]));
            }
        }
    }

    let mut precision_fit: Option<String> = None;
    let mut required_tol: Option<f64> = None;
    let record_tol_val = |required_tol: &mut Option<f64>, tol: f64| {
        if tol.is_finite() && tol > 0.0 {
            *required_tol = Some(required_tol.map_or(tol, |cur| cur.min(tol)));
        }
    };
    let inspect_tol_obj = |obj: &Value, precision_fit: &mut Option<String>, required_tol: &mut Option<f64>| {
        for key in ["positional_tolerance_mm", "position_tolerance_mm", "tolerance_mm", "required_tolerance_mm"] {
            if let Some(v) = obj.get(key).and_then(Value::as_f64) {
                record_tol_val(required_tol, v);
            }
        }
        for key in ["fit", "tolerance", "tolerance_class", "label", "notes"] {
            if let Some(s) = obj.get(key).and_then(Value::as_str) {
                if let Some((fit_name, tol)) = detect_precision_fit_token(s) {
                    if precision_fit.is_none() {
                        *precision_fit = Some(fit_name);
                    }
                    record_tol_val(required_tol, tol);
                }
            }
        }
        if let Some(spec) = obj.get("spec").and_then(Value::as_object) {
            if let Some(fit) = spec.get("fit").and_then(Value::as_str) {
                if let Some((fit_name, tol)) = detect_precision_fit_token(fit) {
                    if precision_fit.is_none() {
                        *precision_fit = Some(fit_name);
                    }
                    record_tol_val(required_tol, tol);
                }
            }
            if let Some(val) = spec.get("value").and_then(Value::as_f64) {
                record_tol_val(required_tol, val.abs());
            }
            if let Some(upper) = spec.get("upper").and_then(Value::as_f64) {
                let lower = spec.get("lower").and_then(Value::as_f64).map(f64::abs).unwrap_or(upper.abs());
                record_tol_val(required_tol, upper.abs().min(lower));
            }
        }
    };

    if let Some(g) = amber_group {
        inspect_tol_obj(g, &mut precision_fit, &mut required_tol);
    }
    inspect_tol_obj(preview, &mut precision_fit, &mut required_tol);
    if let Some(cfg) = preview.get("config") {
        inspect_tol_obj(cfg, &mut precision_fit, &mut required_tol);
        if let Some(class) = cfg
            .get("feature_tolerance_general")
            .and_then(|v| v.get("class"))
            .and_then(Value::as_str)
            .or_else(|| cfg.get("tolerance_grade").and_then(Value::as_str))
        {
            if let Some(tol) = general_tolerance_class_mm(class) {
                record_tol_val(&mut required_tol, tol);
            }
        }
        if let Some(ft_map) = cfg.get("feature_tolerances").and_then(Value::as_object) {
            for entry in ft_map.values() {
                if entry.get("stale").and_then(Value::as_bool) == Some(true) {
                    continue;
                }
                inspect_tol_obj(entry, &mut precision_fit, &mut required_tol);
            }
        }
    }
    if let Some(ft_map) = preview.get("feature_tolerances").and_then(Value::as_object) {
        for entry in ft_map.values() {
            if entry.get("stale").and_then(Value::as_bool) == Some(true) {
                continue;
            }
            inspect_tol_obj(entry, &mut precision_fit, &mut required_tol);
        }
    }
    for op in preview.get("operations").and_then(Value::as_array).into_iter().flatten() {
        let params = op.get("params").unwrap_or(&Value::Null);
        let sel = params.get("face_selector").and_then(Value::as_str).unwrap_or("");
        let rank = params.get("setup_rank").and_then(Value::as_i64);
        if !indexed_selectors.contains(sel) && !rank.is_some_and(|r| indexed_ranks.contains(&r)) {
            continue;
        }
        face_set.extend(extract_i64_vec(&op["feature_ids"]));
        inspect_tol_obj(op, &mut precision_fit, &mut required_tol);
        inspect_tol_obj(params, &mut precision_fit, &mut required_tol);
        for hole in params.get("holes").and_then(Value::as_array).into_iter().flatten() {
            inspect_tol_obj(hole, &mut precision_fit, &mut required_tol);
            for key in ["id", "face_id"] {
                if let Some(s) = hole.get(key).and_then(Value::as_str).and_then(parse_face_id) {
                    face_set.insert(s);
                } else if let Some(n) = hole.get(key).and_then(Value::as_i64).filter(|&v| v >= 0) {
                    face_set.insert(n);
                }
            }
        }
    }

    let face_ids: Vec<i64> = face_set.into_iter().collect();
    let rot_axis = indexed_setups.first().map(|(_, a, _)| *a).unwrap_or('Z');
    let max_radius_mm = amber_group
        .and_then(|g| g.get("radius_mm").and_then(Value::as_f64))
        .filter(|r| r.is_finite() && *r > 0.0)
        .or_else(|| part_center_and_max_radius(preview, face_meta, &face_ids, rot_axis));
    let arc_error_mm = max_radius_mm.map(|r| r * MANUAL_INDEX_ANGULAR_ERROR_DEG.to_radians().sin());
    let effective_tol = required_tol.unwrap_or(DEFAULT_INDEXED_POSITIONAL_TOLERANCE_MM);

    let exceeds_tol = arc_error_mm.is_some_and(|err| err > effective_tol + 1e-6);
    if precision_fit.is_none() && !exceeds_tol {
        return None;
    }

    let count = indexed_selectors
        .len()
        .max(indexed_ranks.len())
        .max(amber_group.and_then(|g| g.get("count").and_then(Value::as_u64)).unwrap_or(1) as usize);
    let label = if count == 1 {
        "1 angled setup: requires 4th-axis rotary indexing".to_string()
    } else {
        format!("{count} angled setups: requires 4th-axis rotary indexing")
    };
    let tol_desc = match &precision_fit {
        Some(fit) => format!("±{} mm ({fit})", format_mm(effective_tol)),
        None => format!("±{} mm positional", format_mm(effective_tol)),
    };
    let reason = match (max_radius_mm, arc_error_mm) {
        (Some(r), Some(err)) => format!(
            "Manual angular indexing (±1°) at R{} mm produces ±{:.2} mm positional error, which exceeds the required {tol_desc} tolerance. This part requires a 4th-axis rotary table (not available in our shop) and needs manual engineering review.",
            format_mm(r),
            err
        ),
        _ => format!(
            "Manual angular indexing (±1°) cannot hold the required {tol_desc} tolerance. This part requires a 4th-axis rotary table (not available in our shop) and needs manual engineering review."
        ),
    };
    let centroid = centroid_for_faces(face_meta, &face_ids);
    Some(ManufacturabilityFeature {
        id: "requires-4th-axis-rotary-indexing".into(),
        status: ManufacturabilityStatus::CannotMake,
        label,
        setup_number: None,
        setup_face: None,
        reason,
        suggestion: Some(
            "This part requires a 4th-axis rotary table (not available in our shop). Request manual engineering review or align holes to cardinal axes.".into(),
        ),
        face_ids,
        edge_ids: Vec::new(),
        change_group_key: None,
        change_group_signature: None,
        centroid,
        approach_dir: None,
        kind: Some(REQUIRES_4TH_AXIS_KIND.into()),
        count: Some(count),
        spatial_zones: Vec::new(),
    })
}

/// Build the additive `feature_manufacturability` payload for a milled part.
pub fn build_feature_manufacturability(input: &FeatureManufacturabilityInput<'_>) -> FeatureManufacturability {
    let face_meta = collect_face_meta(input.part_geometry);

    // Build fallback feature_id -> face_ids lookup (for pocket/slot operations without direct face_ids)
    let mut feature_faces: HashMap<String, Vec<i64>> = HashMap::new();
    if let Some(map) = input.preview.get("milling_feature_faces").and_then(Value::as_object) {
        for (k, v) in map {
            let ids = extract_i64_vec(v);
            if !ids.is_empty() {
                feature_faces.insert(k.clone(), ids);
            }
        }
    }
    if feature_faces.is_empty() {
        for (k, v) in milling_feature_geometry(input.preview, input.part_geometry) {
            feature_faces.insert(k, v);
        }
    }

    // Collect CNC milling operations from process_review instances
    let mut milling_ops: Vec<&Value> = Vec::new();
    if let Some(instances) = input
        .preview
        .get("process_review")
        .and_then(|r| r.get("instances"))
        .and_then(Value::as_array)
    {
        for instance in instances {
            if instance.get("process").and_then(Value::as_str) != Some("cnc_milling") {
                continue;
            }
            if let Some(ops) = instance.get("operations").and_then(Value::as_array) {
                for op in ops {
                    if op.get("operation_type").and_then(Value::as_str) == Some("final_step_geometry") {
                        continue;
                    }
                    milling_ops.push(op);
                }
            }
        }
    }
    milling_ops.sort_by_key(|op| op.get("sequence").and_then(Value::as_i64).unwrap_or(0));

    let setups = collect_setups(input.preview, &milling_ops);
    let setup_by_face: HashMap<&str, &SetupInfo> =
        setups.iter().map(|s| (s.face.as_str(), s)).collect();
    let setup_by_num: HashMap<usize, &SetupInfo> =
        setups.iter().map(|s| (s.number, s)).collect();

    // Group multi-pass operations by parent_operation_id || id
    let mut grouped_order: Vec<String> = Vec::new();
    let mut grouped_passes: HashMap<String, Vec<&Value>> = HashMap::new();
    for op in &milling_ops {
        let key = op
            .get("parent_operation_id")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| op.get("id").and_then(Value::as_str))
            .unwrap_or("op")
            .to_string();
        if !grouped_passes.contains_key(&key) {
            grouped_order.push(key.clone());
        }
        grouped_passes.entry(key).or_default().push(*op);
    }

    // Track faces per setup face so whole-setup workholding blockers know which faces belong to Setup N,
    // and track each face's machining setup so pocket/slot change groups aim the camera into the pocket.
    let mut faces_by_setup_num: HashMap<usize, BTreeSet<i64>> = HashMap::new();
    let mut op_setup_by_face: HashMap<i64, (Option<usize>, Option<String>, Option<[f64; 3]>)> = HashMap::new();

    // Identify `milling_not_made` change groups (to match blocked operations with partial-make options)
    let not_made_groups: Vec<&Value> = input
        .change_groups
        .iter()
        .filter(|g| g.get("kind").and_then(Value::as_str) == Some("milling_not_made"))
        .collect();
    let mut used_not_made_keys: BTreeSet<String> = BTreeSet::new();

    let mut cannot_make_features: Vec<ManufacturabilityFeature> = Vec::new();
    let mut with_change_features: Vec<ManufacturabilityFeature> = Vec::new();
    let mut makeable_features: Vec<ManufacturabilityFeature> = Vec::new();

    // Dedupe map for identical blocked operations
    let mut blocked_dedupe: HashMap<String, usize> = HashMap::new();
    let mut blocked_op_to_card: HashMap<String, usize> = HashMap::new();
    let mut handled_op_ids: HashSet<String> = HashSet::new();
    let mut covered_red_faces: BTreeSet<i64> = BTreeSet::new();
    let mut covered_green_faces: BTreeSet<i64> = BTreeSet::new();

    for op_key in &grouped_order {
        let passes = &grouped_passes[op_key];
        let first = passes[0];
        let mut op_ids: Vec<String> = Vec::new();
        for pass in passes {
            for field in ["id", "parent_operation_id"] {
                if let Some(id) = pass.get(field).and_then(Value::as_str).filter(|s| !s.is_empty()) {
                    if !op_ids.iter().any(|existing| existing == id) {
                        op_ids.push(id.to_string());
                    }
                }
            }
        }
        let mut face_set = BTreeSet::new();
        for pass in passes {
            let direct = extract_i64_vec(&pass["face_ids"]);
            if !direct.is_empty() {
                face_set.extend(direct);
            } else if let Some(fids) = pass.get("feature_ids").and_then(Value::as_array) {
                for fid in fids.iter().filter_map(Value::as_str) {
                    if let Some(mapped) = feature_faces.get(fid).filter(|v| !v.is_empty()) {
                        face_set.extend(mapped.iter().copied());
                    } else if let Some(id) = parse_face_id(fid).or_else(|| {
                        crate::face_check::_face_number(&Value::String(fid.to_string()))
                            .as_deref()
                            .and_then(parse_face_id)
                    }) {
                        face_set.insert(id);
                    }
                }
            }
            if face_set.is_empty() {
                if let Some(csks) = pass
                    .get("params")
                    .and_then(|p| p.get("countersinks"))
                    .and_then(Value::as_array)
                {
                    for item in csks {
                        for fname in crate::face_check::countersink_face_names(item) {
                            if let Some(id) = parse_face_id(&fname) {
                                face_set.insert(id);
                            }
                        }
                    }
                }
            }
        }
        let raw_face_ids: Vec<i64> = face_set.into_iter().collect();
        let mut face_ids: Vec<i64> = raw_face_ids.clone();
        let setup_face = operation_face(first);
        let setup_info = setup_face.as_deref().and_then(|f| setup_by_face.get(f).copied());
        let setup_number = setup_info.map(|s| s.number);
        let approach_dir = setup_info
            .map(|s| s.approach_dir)
            .or_else(|| setup_face.as_deref().and_then(approach_dir_for_face));

        let raw_label = first.get("label").and_then(Value::as_str).unwrap_or("Milling feature");
        let label = operation_base_name(raw_label);
        let op_type = first.get("operation_type").and_then(Value::as_str).unwrap_or("milling");

        // Correct reference-face mis-mapping:
        // - `finish_envelope` ("Cut the outside profile") references the top datum face (e.g. `profile-F3`)
        //   or has empty `feature_ids`, but actually mills the outer perimeter side walls perpendicular to `approach_dir`.
        // - `edge_break` ("Round/chamfer outer edges") references the flat top face, but actually cuts the edge blends.
        if op_type == "finish_envelope" || label.to_ascii_lowercase().starts_with("cut the outside profile") {
            let dir = approach_dir
                .or_else(|| setups.first().map(|s| s.approach_dir))
                .unwrap_or([0.0, 0.0, 1.0]);
            let mut explicit_wall_ids: BTreeSet<i64> = BTreeSet::new();
            for pass in passes {
                if let Some(arr) = pass
                    .get("params")
                    .and_then(|p| p.get("profile_wall_face_ids"))
                    .and_then(Value::as_array)
                {
                    for item in arr {
                        if let Some(id) = item.as_i64().filter(|&n| n >= 0) {
                            explicit_wall_ids.insert(id);
                        } else if let Some(s) = item.as_str() {
                            if let Some(id) = parse_face_id(s) {
                                explicit_wall_ids.insert(id);
                            }
                        }
                    }
                }
            }
            if let Some(plan) = input
                .preview
                .get("machining_plan")
                .or_else(|| input.preview.get("plan"))
            {
                if let Some(extruded_map) = plan
                    .get("coverage")
                    .and_then(|c| c.get("extruded_profile_faces"))
                    .and_then(Value::as_object)
                {
                    for fid in extruded_map.keys() {
                        if let Some(id) = parse_face_id(fid) {
                            explicit_wall_ids.insert(id);
                        }
                    }
                }
                if let Some(plan_ops) = plan.get("operations").and_then(Value::as_array) {
                    for plan_op in plan_ops {
                        if plan_op.get("operation_type").and_then(Value::as_str) != Some("finish_envelope") {
                            continue;
                        }
                        if let Some(arr) = plan_op
                            .get("params")
                            .and_then(|p| p.get("profile_wall_face_ids"))
                            .and_then(Value::as_array)
                        {
                            for item in arr {
                                if let Some(id) = item.as_i64().filter(|&n| n >= 0) {
                                    explicit_wall_ids.insert(id);
                                } else if let Some(s) = item.as_str() {
                                    if let Some(id) = parse_face_id(s) {
                                        explicit_wall_ids.insert(id);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            let only_flat_datum = !face_ids.is_empty()
                && face_ids.iter().all(|id| {
                    face_meta.get(id).is_some_and(|m| {
                        m.surface_type.as_deref() == Some("plane")
                            && m.normal
                                .is_some_and(|n| (n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2]).abs() >= 0.85)
                    })
                });
            if only_flat_datum || face_ids.is_empty() {
                let explicit = (!explicit_wall_ids.is_empty()).then_some(&explicit_wall_ids);
                let perimeter = outer_profile_side_faces(&face_meta, dir, explicit);
                if !perimeter.is_empty() {
                    face_ids = perimeter;
                } else if only_flat_datum {
                    face_ids.clear();
                }
            }
        } else if let Some(dir) = approach_dir {
            let only_flat_datum = !face_ids.is_empty()
                && face_ids.iter().all(|id| {
                    face_meta.get(id).is_some_and(|m| {
                        m.surface_type.as_deref() == Some("plane")
                            && m.normal
                                .is_some_and(|n| (n[0] * dir[0] + n[1] * dir[1] + n[2] * dir[2]).abs() >= 0.85)
                    })
                });
            if op_type == "edge_break" || label.to_ascii_lowercase().starts_with("round the ") || label.to_ascii_lowercase().starts_with("chamfer the ") {
                let mut max_area = 0.0_f64;
                for meta in face_meta.values() {
                    max_area = max_area.max(meta.area);
                }
                let is_large_flat = !face_ids.is_empty()
                    && face_ids.iter().all(|id| {
                        face_meta.get(id).is_some_and(|m| {
                            let flat = m.surface_type.as_deref() == Some("plane")
                                && m.normal.is_some_and(|n| {
                                    n[0].abs() > 0.92 || n[1].abs() > 0.92 || n[2].abs() > 0.92
                                });
                            flat && max_area > 0.0 && m.area >= max_area * 0.35
                        })
                    });
                if only_flat_datum || is_large_flat {
                    let blends = edge_break_blend_faces(&face_meta, dir);
                    if !blends.is_empty() {
                        face_ids = blends;
                    }
                }
            }
        }

        if let Some(num) = setup_number {
            faces_by_setup_num.entry(num).or_default().extend(face_ids.iter().copied());
        }
        for &fid in &face_ids {
            op_setup_by_face
                .entry(fid)
                .or_insert((setup_number, setup_face.clone(), approach_dir));
        }

        let ready_count = passes
            .iter()
            .filter(|p| p.get("status").and_then(Value::as_str) == Some("ready"))
            .count();

        if ready_count == passes.len() {
            covered_green_faces.extend(face_ids.iter().copied());
            let centroid = centroid_for_faces(&face_meta, &face_ids);
            makeable_features.push(ManufacturabilityFeature {
                id: format!("op-{op_key}"),
                status: ManufacturabilityStatus::Makeable,
                label,
                setup_number,
                setup_face,
                reason: "Machined automatically with standard CNC tooling.".into(),
                suggestion: None,
                face_ids,
                edge_ids: Vec::new(),
                change_group_key: None,
                change_group_signature: None,
                centroid,
                approach_dir,
                kind: Some("operation".into()),
                count: Some(1),
                spatial_zones: Vec::new(),
            });
        } else {
            let blocked_pass = passes
                .iter()
                .find(|p| p.get("status").and_then(Value::as_str) != Some("ready"))
                .copied()
                .unwrap_or(first);
            let reason = customer_step_reason(blocked_pass);

            // For deep-reach blocked pockets whose operation only lists a flat floor face,
            // include the adjacent vertical pocket walls so the depth-reach heat map flows
            // continuously from green (reachable top) -> amber -> crimson (deep unreachable floor).
            let mut spatial_zones: Vec<SpatialHeatZone> = Vec::new();
            let lower_label = label.to_ascii_lowercase();
            let is_pocket_op = op_type.contains("pocket") || lower_label.contains("pocket");
            let is_depth_reach = is_reach_depth_reason(&reason);
            if is_depth_reach {
                if let Some(dir) = approach_dir {
                    if is_pocket_op {
                        let only_floor = !face_ids.is_empty()
                            && face_ids.iter().all(|id| {
                                face_meta
                                    .get(id)
                                    .and_then(|m| m.normal)
                                    .is_some_and(|n| dot3(n, dir).abs() >= 0.85)
                            });
                        if only_floor {
                            let walls = adjacent_pocket_wall_faces(&face_meta, &face_ids, dir);
                            if !walls.is_empty() {
                                let mut combined: BTreeSet<i64> = face_ids.iter().copied().collect();
                                combined.extend(walls);
                                face_ids = combined.into_iter().collect();
                                for &fid in &face_ids {
                                    op_setup_by_face
                                        .entry(fid)
                                        .or_insert((setup_number, setup_face.clone(), approach_dir));
                                }
                            }
                        }
                    }
                    if let Some((min_p, max_p, _)) = projection_range_for_faces(&face_meta, &face_ids, dir) {
                        let span = max_p - min_p;
                        if span >= 10.0 {
                            let est_reach = match parse_tool_diameter_mm(&reason) {
                                Some(diam) => (diam * 3.5).clamp(span * 0.22, span * 0.50),
                                None => (span * 0.40).clamp(6.0, 22.0),
                            };
                            if let Some(zone) = depth_band_for_faces(
                                &face_meta,
                                &face_ids,
                                dir,
                                est_reach,
                                (span * 0.16).clamp(3.0, 9.0),
                            ) {
                                spatial_zones.push(zone);
                            }
                        }
                    }
                }
            }

            // Check if a milling_not_made change group corresponds to this blocked operation
            let matched_change = not_made_groups
                .iter()
                .copied()
                .find(|g| {
                    let k = g.get("key").and_then(Value::as_str).unwrap_or("");
                    !used_not_made_keys.contains(k)
                        && g.get("label").and_then(Value::as_str).is_some_and(|gl| gl == raw_label || gl == label)
                })
                .or_else(|| {
                    not_made_groups.iter().copied().find(|g| {
                        let k = g.get("key").and_then(Value::as_str).unwrap_or("");
                        if used_not_made_keys.contains(k) {
                            return false;
                        }
                        let g_faces = extract_i64_vec(&g["face_ids"]);
                        g_faces.iter().any(|f| face_ids.contains(f))
                    })
                });

            if let Some(change) = matched_change {
                let key = change.get("key").and_then(Value::as_str).unwrap_or("").to_string();
                let sig = change.get("signature").and_then(Value::as_str).unwrap_or("").to_string();
                used_not_made_keys.insert(key.clone());
                if is_change_accepted(input.accepted_changes, &key, &sig) {
                    // Accepted as not needed / material stays: no longer a blocker
                    handled_op_ids.extend(op_ids.iter().cloned());
                    continue;
                }
                let material_stays = change.get("material_stays").and_then(Value::as_bool).unwrap_or(false);
                if material_stays {
                    handled_op_ids.extend(op_ids.iter().cloned());
                    let mut merged_faces: BTreeSet<i64> = face_ids.iter().copied().collect();
                    merged_faces.extend(extract_i64_vec(&change["face_ids"]));
                    let merged_vec: Vec<i64> = merged_faces.into_iter().collect();
                    let centroid = centroid_for_faces(&face_meta, &merged_vec);
                    with_change_features.push(ManufacturabilityFeature {
                        id: format!("change-{key}"),
                        status: ManufacturabilityStatus::WithChange,
                        label,
                        setup_number,
                        setup_face,
                        reason,
                        suggestion: Some("Accept remaining material to proceed with automatic pricing.".into()),
                        face_ids: merged_vec,
                        edge_ids: extract_i64_vec(&change["edge_ids"]),
                        change_group_key: Some(key),
                        change_group_signature: Some(sig),
                        centroid,
                        approach_dir,
                        kind: Some("material_stays".into()),
                        count: Some(change.get("count").and_then(Value::as_u64).unwrap_or(1) as usize),
                        spatial_zones,
                    });
                    continue;
                }
            }

            let label = if op_type == "surface_finish" || label.eq_ignore_ascii_case("finish the 3d surfaces") {
                blocked_surface_label(&face_meta, &face_ids, &reason)
            } else {
                label
            };
            let normalized_reason_key = if op_type == "surface_finish" {
                reason
                    .replace("these faces", "this face")
                    .replace("The faces are", "The face is")
                    .replace("reaches them", "reaches it")
            } else {
                reason.clone()
            };
            let dedupe_key = format!("{op_type}|{label}|{normalized_reason_key}|{}", setup_number.unwrap_or(0));
            if let Some(&existing_idx) = blocked_dedupe.get(&dedupe_key) {
                let existing = &mut cannot_make_features[existing_idx];
                let mut merged: BTreeSet<i64> = existing.face_ids.iter().copied().collect();
                merged.extend(face_ids.iter().copied());
                existing.face_ids = merged.into_iter().collect();
                existing.count = Some(existing.count.unwrap_or(1) + 1);
                existing.centroid = centroid_for_faces(&face_meta, &existing.face_ids);
                existing.spatial_zones.extend(spatial_zones);
                covered_red_faces.extend(raw_face_ids.iter().copied());
                covered_red_faces.extend(face_ids.iter().copied());
                for op_id in &op_ids {
                    blocked_op_to_card.insert(op_id.clone(), existing_idx);
                }
            } else {
                let centroid = centroid_for_faces(&face_meta, &face_ids);
                covered_red_faces.extend(raw_face_ids.iter().copied());
                covered_red_faces.extend(face_ids.iter().copied());
                let idx = cannot_make_features.len();
                blocked_dedupe.insert(dedupe_key, idx);
                for op_id in &op_ids {
                    blocked_op_to_card.insert(op_id.clone(), idx);
                }
                let suggestion = actionable_redesign_suggestion(&face_meta, &face_ids, &reason, op_type);
                cannot_make_features.push(ManufacturabilityFeature {
                    id: format!("blocked-{op_key}"),
                    status: ManufacturabilityStatus::CannotMake,
                    label,
                    setup_number,
                    setup_face,
                    reason,
                    suggestion: Some(suggestion),
                    face_ids,
                    edge_ids: Vec::new(),
                    change_group_key: matched_change
                        .and_then(|g| g.get("key").and_then(Value::as_str))
                        .map(str::to_string),
                    change_group_signature: matched_change
                        .and_then(|g| g.get("signature").and_then(Value::as_str))
                        .map(str::to_string),
                    centroid,
                    approach_dir,
                    kind: Some("operation".into()),
                    count: Some(1),
                    spatial_zones,
                });
            }
        }
    }

    // Whole-setup workholding / reach blockers (tinting the blocked setup's faces coral red)
    let mut blocked_setup_nums: BTreeSet<usize> = BTreeSet::new();
    if let Some(evidence) = input.placement_evidence {
        if let Some(placements) = evidence.get("placements").and_then(Value::as_array) {
            for placement in placements {
                let status = placement.get("status").and_then(Value::as_str).unwrap_or("");
                let customer_reason = placement
                    .get("customer_reason")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty());
                let raw_reason = placement
                    .get("reason")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty());
                if status != "no_placement" && customer_reason.is_none() {
                    continue;
                }
                let rank = placement
                    .get("rank")
                    .and_then(Value::as_u64)
                    .map(|r| r as usize)
                    .or_else(|| {
                        placement
                            .get("face")
                            .and_then(Value::as_str)
                            .and_then(|f| setup_by_face.get(f))
                            .map(|s| s.number)
                    })
                    .unwrap_or(1);
                if !blocked_setup_nums.insert(rank) {
                    continue;
                }
                let face_sel = placement
                    .get("face")
                    .and_then(Value::as_str)
                    .map(str::to_string)
                    .or_else(|| setup_by_num.get(&rank).map(|s| s.face.clone()));
                let dir = face_sel
                    .as_deref()
                    .and_then(approach_dir_for_face)
                    .or_else(|| setup_by_num.get(&rank).map(|s| s.approach_dir));
                let mut target_faces: Vec<i64> = faces_by_setup_num
                    .get(&rank)
                    .map(|s| s.iter().copied().collect())
                    .unwrap_or_default();
                if target_faces.is_empty() {
                    if let Some(d) = dir {
                        target_faces = faces_on_setup_side(&face_meta, d);
                    }
                }
                let reason = customer_reason
                    .or(raw_reason)
                    .unwrap_or("Cannot hold this setup securely with standard vises or clamps.")
                    .to_string();
                let centroid = centroid_for_faces(&face_meta, &target_faces);
                covered_red_faces.extend(target_faces.iter().copied());
                cannot_make_features.push(ManufacturabilityFeature {
                    id: format!("workholding-setup-{rank}"),
                    status: ManufacturabilityStatus::CannotMake,
                    label: format!("Setup {rank} workholding"),
                    setup_number: Some(rank),
                    setup_face: face_sel,
                    reason,
                    suggestion: Some("Request manual review for custom fixture or soft-jaw workholding.".into()),
                    face_ids: target_faces,
                    edge_ids: Vec::new(),
                    change_group_key: None,
                    change_group_signature: None,
                    centroid,
                    approach_dir: dir,
                    kind: Some("workholding".into()),
                    count: Some(1),
                    spatial_zones: Vec::new(),
                });
            }
        }
        // Also check `customer_problems` / `problems` when placements array was omitted on failure
        if blocked_setup_nums.is_empty() {
            let problems = evidence
                .get("customer_problems")
                .and_then(Value::as_array)
                .filter(|a| !a.is_empty())
                .or_else(|| evidence.get("problems").and_then(Value::as_array));
            if let Some(problems) = problems {
                for (idx, item) in problems.iter().enumerate() {
                    let Some(text) = item.as_str().map(str::trim).filter(|s| !s.is_empty()) else {
                        continue;
                    };
                    let setup_num = parse_setup_number_from_text(text).unwrap_or(1);
                    if !blocked_setup_nums.insert(setup_num) {
                        continue;
                    }
                    let setup_info = setup_by_num.get(&setup_num).copied();
                    let dir = setup_info.map(|s| s.approach_dir);
                    let mut target_faces: Vec<i64> = faces_by_setup_num
                        .get(&setup_num)
                        .map(|s| s.iter().copied().collect())
                        .unwrap_or_default();
                    if target_faces.is_empty() {
                        if let Some(d) = dir {
                            target_faces = faces_on_setup_side(&face_meta, d);
                        }
                    }
                    let centroid = centroid_for_faces(&face_meta, &target_faces);
                    covered_red_faces.extend(target_faces.iter().copied());
                    cannot_make_features.push(ManufacturabilityFeature {
                        id: format!("workholding-setup-{setup_num}-{idx}"),
                        status: ManufacturabilityStatus::CannotMake,
                        label: format!("Setup {setup_num} workholding"),
                        setup_number: Some(setup_num),
                        setup_face: setup_info.map(|s| s.face.clone()),
                        reason: text.to_string(),
                        suggestion: Some("Request manual review for custom workholding or machine selection.".into()),
                        face_ids: target_faces,
                        edge_ids: Vec::new(),
                        change_group_key: None,
                        change_group_signature: None,
                        centroid,
                        approach_dir: dir,
                        kind: Some("workholding".into()),
                        count: Some(1),
                        spatial_zones: Vec::new(),
                    });
                }
            }
        }
    }

    // Fallback: if pricing reported a cannot-make message mentioning Setup N / workholding / reach
    if blocked_setup_nums.is_empty() {
        if let Some(msg) = input.cannot_make_message.map(str::trim).filter(|s| !s.is_empty()) {
            let lower = msg.to_ascii_lowercase();
            let is_fourth_axis_only = lower.contains("4th-axis rotary")
                && !lower.contains("vise")
                && !lower.contains("clamp")
                && !lower.contains("travel");
            let mentions_holding_or_setup = !is_fourth_axis_only
                && (lower.contains("setup ")
                    || lower.contains("vise")
                    || lower.contains("clamp")
                    || lower.contains("hold")
                    || lower.contains("travel"));
            if !is_fourth_axis_only && (mentions_holding_or_setup || cannot_make_features.is_empty()) {
                let setup_num = parse_setup_number_from_text(msg);
                let setup_info = setup_num.and_then(|n| setup_by_num.get(&n).copied()).or_else(|| setups.first());
                let resolved_num = setup_num.or_else(|| setup_info.map(|s| s.number));
                let dir = setup_info.map(|s| s.approach_dir);
                let mut target_faces: Vec<i64> = resolved_num
                    .and_then(|n| faces_by_setup_num.get(&n))
                    .map(|s| s.iter().copied().collect())
                    .unwrap_or_default();
                if target_faces.is_empty() {
                    if let Some(d) = dir {
                        target_faces = faces_on_setup_side(&face_meta, d);
                    }
                }
                let centroid = centroid_for_faces(&face_meta, &target_faces);
                covered_red_faces.extend(target_faces.iter().copied());
                let label = match resolved_num {
                    Some(n) if mentions_holding_or_setup => format!("Setup {n} workholding"),
                    _ => "Machining capability limit".into(),
                };
                cannot_make_features.push(ManufacturabilityFeature {
                    id: format!("blocker-{}", resolved_num.unwrap_or(0)),
                    status: ManufacturabilityStatus::CannotMake,
                    label,
                    setup_number: resolved_num,
                    setup_face: setup_info.map(|s| s.face.clone()),
                    reason: msg.to_string(),
                    suggestion: Some("Request manual review to confirm manufacturing approach and pricing.".into()),
                    face_ids: target_faces,
                    edge_ids: Vec::new(),
                    change_group_key: None,
                    change_group_signature: None,
                    centroid,
                    approach_dir: dir,
                    kind: Some("workholding".into()),
                    count: Some(1),
                    spatial_zones: Vec::new(),
                });
            }
        }
    }

    // Face-check rows: unmade faces (red), as-supplied faces (green/satisfied), & covered faces (green)
    let mut unmade_by_reason: BTreeMap<String, Vec<i64>> = BTreeMap::new();
    let mut extra_made_faces: Vec<i64> = Vec::new();
    let mut as_supplied_faces: BTreeSet<i64> = BTreeSet::new();
    let mut sinker_edm_faces: BTreeSet<i64> = BTreeSet::new();
    let mut all_known_faces: BTreeSet<i64> = face_meta.keys().copied().collect();

    for edm_map in [
        input
            .preview
            .get("geometry_plan")
            .and_then(|gp| gp.get("coverage"))
            .and_then(|cov| cov.get("edm_face_methods"))
            .and_then(Value::as_object),
        input
            .preview
            .get("coverage")
            .and_then(|cov| cov.get("edm_face_methods"))
            .and_then(Value::as_object),
    ]
    .into_iter()
    .flatten()
    {
        for (face_key, method_val) in edm_map {
            if method_val.as_str() == Some("sinker_edm") {
                if let Some(face_id) = parse_face_id(face_key)
                    .or_else(|| face_key.parse::<i64>().ok().filter(|id| *id >= 0))
                {
                    sinker_edm_faces.insert(face_id);
                    all_known_faces.insert(face_id);
                }
            }
        }
    }

    if let Some(arr) = input
        .preview
        .get("geometry_plan")
        .and_then(|gp| gp.get("coverage"))
        .and_then(|cov| cov.get("as_supplied_faces"))
        .and_then(Value::as_array)
    {
        for item in arr {
            if let Some(face_id) = item
                .as_str()
                .and_then(parse_face_id)
                .or_else(|| item.as_i64().filter(|id| *id >= 0))
            {
                as_supplied_faces.insert(face_id);
                all_known_faces.insert(face_id);
            }
        }
    }

    if let Some(rows) = input
        .preview
        .get("preview_verification")
        .and_then(|v| v.get("face_check"))
        .and_then(|fc| fc.get("rows"))
        .and_then(Value::as_array)
    {
        for row in rows {
            let Some(face_id) = row.get("id").and_then(Value::as_str).and_then(parse_face_id) else {
                continue;
            };
            all_known_faces.insert(face_id);
            let by = row.get("by").and_then(Value::as_str).unwrap_or("");
            let status = row.get("status").and_then(Value::as_str).unwrap_or("");
            if by == "as_supplied" || as_supplied_faces.contains(&face_id) {
                as_supplied_faces.insert(face_id);
                continue;
            }
            if by == "sinker_edm" || sinker_edm_faces.contains(&face_id) {
                sinker_edm_faces.insert(face_id);
                continue;
            }
            if status == "made" {
                if !covered_green_faces.contains(&face_id) {
                    extra_made_faces.push(face_id);
                }
            } else {
                let row_op_id = row
                    .get("operation_id")
                    .and_then(Value::as_str)
                    .filter(|s| !s.is_empty());
                if let Some(op_id) = row_op_id {
                    if let Some(&card_idx) = blocked_op_to_card.get(op_id) {
                        if let Some(card) = cannot_make_features.get_mut(card_idx) {
                            if !card.face_ids.contains(&face_id) {
                                card.face_ids.push(face_id);
                                card.face_ids.sort_unstable();
                                card.face_ids.dedup();
                                card.centroid = centroid_for_faces(&face_meta, &card.face_ids);
                            }
                        }
                        covered_red_faces.insert(face_id);
                        continue;
                    }
                    if handled_op_ids.contains(op_id) {
                        continue;
                    }
                }
                if !covered_red_faces.contains(&face_id) {
                    let reason = row
                        .get("reason")
                        .and_then(Value::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .unwrap_or("No standard milling step reaches this face.")
                        .to_string();
                    unmade_by_reason.entry(reason).or_default().push(face_id);
                }
            }
        }
    }

    // Faces marked as-supplied are never red/blocking.
    // Keep genuinely face-less blockers intact; only drop a card when it had faces and all were removed.
    if !as_supplied_faces.is_empty() {
        cannot_make_features.retain_mut(|feature| {
            let had_faces = !feature.face_ids.is_empty();
            feature.face_ids.retain(|fid| !as_supplied_faces.contains(fid));
            !had_faces || !feature.face_ids.is_empty()
        });
        let as_supplied_list: Vec<i64> = as_supplied_faces.iter().copied().collect();
        let centroid = centroid_for_faces(&face_meta, &as_supplied_list);
        makeable_features.push(ManufacturabilityFeature {
            id: "as-supplied-faces".into(),
            status: ManufacturabilityStatus::Makeable,
            label: "As-supplied raw surfaces".into(),
            setup_number: None,
            setup_face: None,
            reason: "Marked leave as-supplied — left unmachined on raw stock.".into(),
            suggestion: None,
            count: Some(as_supplied_list.len()),
            face_ids: as_supplied_list,
            edge_ids: Vec::new(),
            change_group_key: None,
            change_group_signature: None,
            centroid,
            approach_dir: None,
            kind: Some("as_supplied".into()),
            spatial_zones: Vec::new(),
        });
    }

    // Faces handed off to Sinker EDM are never red/blocking on milling.
    // Keep genuinely face-less blockers intact; only drop a card when it had faces and all were removed.
    if !sinker_edm_faces.is_empty() {
        cannot_make_features.retain_mut(|feature| {
            let had_faces = !feature.face_ids.is_empty();
            feature.face_ids.retain(|fid| !sinker_edm_faces.contains(fid));
            !had_faces || !feature.face_ids.is_empty()
        });
        let sinker_list: Vec<i64> = sinker_edm_faces.iter().copied().collect();
        let centroid = centroid_for_faces(&face_meta, &sinker_list);
        makeable_features.push(ManufacturabilityFeature {
            id: "sinker-edm-faces".into(),
            status: ManufacturabilityStatus::Makeable,
            label: "Sinker EDM cavities & undercuts".into(),
            setup_number: None,
            setup_face: None,
            reason: "Handed off to Sinker EDM for deep narrow cavities, tight fillets, or blind undercuts.".into(),
            suggestion: None,
            count: Some(sinker_list.len()),
            face_ids: sinker_list,
            edge_ids: Vec::new(),
            change_group_key: None,
            change_group_signature: None,
            centroid,
            approach_dir: None,
            kind: Some("sinker_edm".into()),
            spatial_zones: Vec::new(),
        });
    }

    // Hard 4th-axis rotary indexing blocker (d2o#2306): refuse ±1° manual angular indexing
    // whenever R*sin(1°) exceeds positional tolerance or indexed holes require precision/H7.
    let fourth_axis_blocker = indexed_angle_precision_blocker(
        input.preview,
        &face_meta,
        input.change_groups,
        &setups,
    );
    let has_fourth_axis_blocker = fourth_axis_blocker.is_some();
    if let Some(blocker) = fourth_axis_blocker {
        covered_red_faces.extend(blocker.face_ids.iter().copied());
        cannot_make_features.push(blocker);
    }

    for (idx, (reason, mut faces)) in unmade_by_reason.into_iter().enumerate() {
        faces.sort_unstable();
        faces.dedup();
        let (setup_number, setup_face, approach_dir) = infer_approach_from_faces(&face_meta, &faces, &setups);
        let centroid = centroid_for_faces(&face_meta, &faces);
        let is_angled_hole_reason = reason
            .to_ascii_lowercase()
            .contains("hole axis is not parallel to a machine axis");
        let (label, count, suggestion) = if is_angled_hole_reason {
            let hole_count = count_distinct_coaxial_holes(&face_meta, &faces);
            if hole_count == 1 {
                (
                    "Angled hole".to_string(),
                    1,
                    "Align this hole with a standard axis, or request a 4th-axis / manual review.".to_string(),
                )
            } else if hole_count > 1 {
                (
                    format!("{hole_count} angled holes"),
                    hole_count,
                    "Align these holes with a standard axis, or request a 4th-axis / manual review.".to_string(),
                )
            } else if faces.len() == 1 {
                (
                    "Angled hole".to_string(),
                    1,
                    "Align this hole with a standard axis, or request a 4th-axis / manual review.".to_string(),
                )
            } else {
                (
                    format!("{} angled hole faces", faces.len()),
                    faces.len(),
                    "Align these holes with a standard axis, or request a 4th-axis / manual review.".to_string(),
                )
            }
        } else {
            let lbl = blocked_surface_label(&face_meta, &faces, &reason);
            let sug = actionable_redesign_suggestion(&face_meta, &faces, &reason, "face_check");
            (lbl, faces.len(), sug)
        };
        cannot_make_features.push(ManufacturabilityFeature {
            id: format!("face-check-{idx}"),
            status: ManufacturabilityStatus::CannotMake,
            label,
            setup_number,
            setup_face,
            reason,
            suggestion: Some(suggestion),
            count: Some(count),
            face_ids: faces,
            edge_ids: Vec::new(),
            change_group_key: None,
            change_group_signature: None,
            centroid,
            approach_dir,
            kind: Some("face_check".into()),
            spatial_zones: Vec::new(),
        });
    }

    if !extra_made_faces.is_empty() {
        extra_made_faces.sort_unstable();
        extra_made_faces.dedup();
        let centroid = centroid_for_faces(&face_meta, &extra_made_faces);
        makeable_features.push(ManufacturabilityFeature {
            id: "face-check-made".into(),
            status: ManufacturabilityStatus::Makeable,
            label: "Machined & stock surfaces".into(),
            setup_number: setups.first().map(|s| s.number),
            setup_face: setups.first().map(|s| s.face.clone()),
            reason: "Covered by verified machining steps and stock surfaces.".into(),
            suggestion: None,
            count: Some(extra_made_faces.len()),
            face_ids: extra_made_faces,
            edge_ids: Vec::new(),
            change_group_key: None,
            change_group_signature: None,
            centroid,
            approach_dir: setups.first().map(|s| s.approach_dir),
            kind: Some("face_check".into()),
            spatial_zones: Vec::new(),
        });
    }

    // Amber (`with_change`) features from open part-change groups
    for group in input.change_groups {
        let kind = group.get("kind").and_then(Value::as_str).unwrap_or("");
        let key = group.get("key").and_then(Value::as_str).unwrap_or("");
        let sig = group.get("signature").and_then(Value::as_str).unwrap_or("");
        if key.is_empty() || used_not_made_keys.contains(key) {
            continue;
        }
        if has_fourth_axis_blocker
            && matches!(kind, "indexed_angle" | "requires_4th_axis_rotary_indexing")
        {
            // Never emit amber ±1° manual indexing when 4th-axis rotary indexing is required.
            continue;
        }
        // Respect EDM choices (matching millingChangeGroups in webapp/lib/milling-card.ts)
        if input.sharp_corners && kind == "milling_corner_radius" {
            continue;
        }
        if input.edm_slots && SLOT_CHANGE_KINDS.contains(&kind) {
            continue;
        }
        if is_change_accepted(input.accepted_changes, key, sig) {
            continue;
        }
        let raw_face_ids = extract_i64_vec(&group["face_ids"]);
        let mut face_ids = if matches!(
            kind,
            "milling_slot_uncut"
                | "milling_slot_depth"
                | "milling_gap_uncut"
                | "milling_corner_radius"
                | "milling_fillet_radius"
        ) {
            filter_out_datum_faces(&face_meta, &raw_face_ids)
        } else {
            raw_face_ids
        };
        if !as_supplied_faces.is_empty() && !face_ids.is_empty() {
            face_ids.retain(|fid| !as_supplied_faces.contains(fid));
            if face_ids.is_empty() {
                continue;
            }
        }
        let edge_ids = extract_i64_vec(&group["edge_ids"]);
        let (label, reason, suggestion) = change_group_label_and_reason(group);
        let (setup_number, setup_face, approach_dir) = infer_setup_for_change_group(
            &face_meta,
            &face_ids,
            &setups,
            &op_setup_by_face,
        );
        let centroid = centroid_for_faces(&face_meta, &face_ids);
        let count = group.get("count").and_then(Value::as_u64).map(|c| c as usize);
        let is_hard_not_made = kind == "milling_not_made"
            && !group.get("material_stays").and_then(Value::as_bool).unwrap_or(false);

        // Emit sub-face spatial heat zones for localized corners and depth-limited pockets/slots.
        let mut spatial_zones: Vec<SpatialHeatZone> = Vec::new();
        let made_val = group.get("made_radius_mm").and_then(Value::as_f64).unwrap_or(0.0);
        let step_val = group.get("step_radius_mm").and_then(Value::as_f64).unwrap_or(0.0);
        match kind {
            "milling_corner_radius" | "milling_fillet_radius" => {
                let r = made_val.max(2.0);
                let inner_r = round2((r * 0.95).clamp(1.2, 8.0));
                let outer_r = round2((r * 2.6).clamp(3.8, 18.0));
                if !edge_ids.is_empty() {
                    spatial_zones.push(SpatialHeatZone::EdgeProximity {
                        edge_ids: edge_ids.clone(),
                        inner_radius_mm: inner_r,
                        outer_radius_mm: outer_r,
                        face_ids: Vec::new(),
                    });
                } else if let Some(dir) = approach_dir {
                    let segs = corner_segments_from_faces(&face_meta, &face_ids, dir);
                    if !segs.is_empty() {
                        spatial_zones.push(SpatialHeatZone::SegmentProximity {
                            segments: segs,
                            inner_radius_mm: inner_r,
                            outer_radius_mm: outer_r,
                            face_ids: Vec::new(),
                        });
                    }
                }
            }
            "milling_slot_depth" => {
                if let Some(dir) = approach_dir {
                    let reach = if made_val > 1.0 { made_val } else { 10.0 };
                    if let Some(zone) = depth_band_for_faces(
                        &face_meta,
                        &face_ids,
                        dir,
                        reach,
                        (reach * 0.25).clamp(2.5, 7.0),
                    ) {
                        spatial_zones.push(zone);
                    }
                }
            }
            "milling_slot_uncut" | "milling_gap_uncut" => {
                if let Some(dir) = approach_dir {
                    if let Some((min_p, max_p, _)) = projection_range_for_faces(&face_meta, &face_ids, dir) {
                        let span = max_p - min_p;
                        if span >= 10.0 {
                            let reach = if step_val > 0.0 && step_val <= 8.0 {
                                (step_val * 1.8).min(span * 0.42)
                            } else {
                                (span * 0.40).clamp(6.0, 20.0)
                            };
                            if let Some(zone) = depth_band_for_faces(
                                &face_meta,
                                &face_ids,
                                dir,
                                reach,
                                (span * 0.16).clamp(3.0, 8.0),
                            ) {
                                spatial_zones.push(zone);
                            }
                        } else {
                            let segs = corner_segments_from_faces(&face_meta, &face_ids, dir);
                            if !segs.is_empty() {
                                let r = (step_val * 0.5).clamp(2.0, 7.0);
                                spatial_zones.push(SpatialHeatZone::SegmentProximity {
                                    segments: segs,
                                    inner_radius_mm: round2(r * 0.85),
                                    outer_radius_mm: round2(r * 2.2),
                                    face_ids: Vec::new(),
                                });
                            }
                        }
                    }
                }
            }
            _ => {}
        }

        let entry = ManufacturabilityFeature {
            id: format!("change-{key}"),
            status: if is_hard_not_made {
                ManufacturabilityStatus::CannotMake
            } else {
                ManufacturabilityStatus::WithChange
            },
            label,
            setup_number,
            setup_face,
            reason,
            suggestion,
            face_ids,
            edge_ids,
            change_group_key: Some(key.to_string()),
            change_group_signature: if sig.is_empty() { None } else { Some(sig.to_string()) },
            centroid,
            approach_dir,
            kind: Some(kind.to_string()),
            count,
            spatial_zones,
        };
        if is_hard_not_made {
            cannot_make_features.push(entry);
        } else {
            with_change_features.push(entry);
        }
    }

    // Hard volume-balance invariant (PT-008673): never show 100% Makeable when meaningful
    // positive uncut stock remains unexplained with every step accounted for by a volume rule.
    // Credit verified Sinker EDM handed-off cavity volume (when conductive + active SEDM-01)
    // without weakening the 1% / 500 mm³ threshold for non-EDM milling stock (d2o#2306).
    if cannot_make_features.is_empty() {
        let balance = input
            .preview
            .get("volume_balance")
            .filter(|v| v.is_object())
            .or_else(|| input.preview.get("step_document").filter(|v| v.is_object()));
        if let Some(balance) = balance {
            let no_rule_empty = balance
                .get("no_volume_rule")
                .and_then(Value::as_array)
                .map_or(true, Vec::is_empty);
            let raw_u_mm3 = balance.get("unexplained_mm3").and_then(Value::as_f64).unwrap_or(0.0);
            let raw_u_share = balance.get("unexplained_share").and_then(Value::as_f64).unwrap_or(0.0);
            let already_credited_mm3 = balance
                .get("sinker_edm_mm3")
                .and_then(Value::as_f64)
                .filter(|v| v.is_finite() && *v > 0.0)
                .unwrap_or(0.0);
            let total_sinker_mm3 = {
                let cov = input
                    .preview
                    .get("coverage")
                    .filter(|v| v.is_object())
                    .or_else(|| {
                        input
                            .preview
                            .get("geometry_plan")
                            .and_then(|gp| gp.get("coverage"))
                            .filter(|v| v.is_object())
                    });
                let has_sinker_face = cov
                    .and_then(|c| c.get("edm_face_methods"))
                    .and_then(Value::as_object)
                    .is_some_and(|m| m.values().any(|v| v.as_str() == Some("sinker_edm")));
                if has_sinker_face {
                    let explicit = cov
                        .and_then(|c| c.get("sinker_edm_burn_volume_mm3"))
                        .and_then(Value::as_f64)
                        .filter(|v| v.is_finite() && *v > 0.0);
                    explicit.unwrap_or_else(|| {
                        cov.and_then(|c| c.get("sinker_edm_handoff_features"))
                            .and_then(Value::as_array)
                            .map(|arr| {
                                arr.iter()
                                    .filter(|f| f.get("method").and_then(Value::as_str) == Some("sinker_edm"))
                                    .filter_map(|f| f.get("burn_volume_mm3").and_then(Value::as_f64))
                                    .filter(|v| v.is_finite() && *v > 0.0)
                                    .sum()
                            })
                            .unwrap_or(0.0)
                    })
                } else {
                    0.0
                }
            };
            let credited_sinker_mm3 = (total_sinker_mm3 - already_credited_mm3).max(0.0);
            let u_mm3 = (raw_u_mm3 - credited_sinker_mm3).max(0.0);
            let u_share = if credited_sinker_mm3 > 0.0 && raw_u_mm3 > 0.0 {
                let stock_mm3 = balance.get("stock_mm3").and_then(Value::as_f64).unwrap_or(0.0);
                let part_mm3 = balance.get("part_mm3").and_then(Value::as_f64).unwrap_or(0.0);
                let removable = stock_mm3 - part_mm3;
                if removable > 0.0 {
                    u_mm3 / removable
                } else {
                    raw_u_share * (u_mm3 / raw_u_mm3)
                }
            } else {
                raw_u_share
            };
            if no_rule_empty
                && u_mm3 > crate::milling_step_document::UNEXPLAINED_MM3_LIMIT
                && u_share > crate::milling_step_document::UNEXPLAINED_SHARE_LIMIT
            {
                let mut face_ids: Vec<i64> = balance
                    .get("sloped_faces")
                    .and_then(Value::as_array)
                    .into_iter()
                    .flatten()
                    .filter_map(|v| v.as_str().and_then(parse_face_id).or_else(|| v.as_i64()))
                    .collect();
                face_ids.sort_unstable();
                face_ids.dedup();
                let (setup_number, setup_face, approach_dir) =
                    infer_approach_from_faces(&face_meta, &face_ids, &setups);
                let centroid = centroid_for_faces(&face_meta, &face_ids);
                let vol_str = if u_mm3 >= 1000.0 {
                    format!("{:.1} cm³", u_mm3 / 1000.0)
                } else {
                    format!("{u_mm3:.0} mm³")
                };
                cannot_make_features.push(ManufacturabilityFeature {
                    id: "volume-balance-unexplained".into(),
                    status: ManufacturabilityStatus::CannotMake,
                    label: "Unmachined stock remaining".into(),
                    setup_number,
                    setup_face,
                    reason: format!(
                        "About {:.1}% ({vol_str}) of stock material is not removed by any planned milling step.",
                        u_share * 100.0,
                    ),
                    suggestion: Some(
                        "Modify angled/unreached geometry for 3-axis access or request a manual review.".into(),
                    ),
                    face_ids,
                    edge_ids: Vec::new(),
                    change_group_key: None,
                    change_group_signature: None,
                    centroid,
                    approach_dir,
                    kind: Some("volume_balance".into()),
                    count: Some(1),
                    spatial_zones: Vec::new(),
                });
            }
        }
    }

    // Differentiate any colliding CannotMake titles and consolidate repetitive Makeable cards.
    disambiguate_cannot_make_labels(&mut cannot_make_features);
    let makeable_features = consolidate_makeable_features(makeable_features, &face_meta);

    // Order features: cannot_make -> with_change -> makeable
    let mut features = Vec::with_capacity(
        cannot_make_features.len() + with_change_features.len() + makeable_features.len(),
    );
    let cannot_make_count = cannot_make_features.len();
    let with_change_count = with_change_features.len();
    let makeable_count = makeable_features.len();

    features.extend(cannot_make_features);
    features.extend(with_change_features);
    features.extend(makeable_features);

    // Apply strict precedence per face: cannot_make > with_change > makeable > neutral
    let mut face_map: BTreeMap<i64, (ManufacturabilityStatus, Option<String>)> = BTreeMap::new();
    for face_id in all_known_faces {
        face_map.insert(face_id, (ManufacturabilityStatus::Neutral, None));
    }
    for feature in &features {
        for &face_id in &feature.face_ids {
            let entry = face_map
                .entry(face_id)
                .or_insert((ManufacturabilityStatus::Neutral, None));
            if feature.status > entry.0 {
                *entry = (feature.status, Some(feature.id.clone()));
            }
        }
    }

    let face_states = face_map
        .into_iter()
        .map(|(face_id, (status, feature_id))| FaceManufacturabilityState {
            face_id,
            status,
            feature_id,
        })
        .collect();

    FeatureManufacturability {
        schema: SCHEMA.to_string(),
        summary: FeatureManufacturabilitySummary {
            makeable_count,
            with_change_count,
            cannot_make_count,
        },
        face_states,
        features,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn sample_geometry() -> Value {
        json!({
            "faces": [
                {"id": "F1", "area": 100.0, "center": {"x": 10.0, "y": 20.0, "z": 30.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}},
                {"id": "F2", "area": 50.0, "center": {"x": 15.0, "y": 25.0, "z": 10.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}},
                {"id": "F3", "area": 40.0, "center": {"x": 30.0, "y": 40.0, "z": 0.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}},
                {"id": "F4", "area": 60.0, "center": {"x": 50.0, "y": 50.0, "z": 0.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0}},
                {"id": "F5", "area": 20.0, "center": {"x": 5.0, "y": 5.0, "z": 15.0}, "outward_normal": {"x": 1.0, "y": 0.0, "z": 0.0}}
            ]
        })
    }

    #[test]
    fn precedence_cannot_make_over_with_change_over_makeable() {
        let preview = json!({
            "coverage": {
                "setup_plan": {
                    "setups": [
                        {"rank": 1, "face": ">Z"},
                        {"rank": 2, "face": "<Z"}
                    ]
                }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [
                        {
                            "id": "op1",
                            "sequence": 1,
                            "label": "Face top with the Ø50 mm face mill",
                            "operation_type": "face_milling",
                            "status": "ready",
                            "planned_face": ">Z",
                            "face_ids": [0, 1, 2]
                        },
                        {
                            "id": "op2",
                            "sequence": 2,
                            "label": "Deep narrow slot",
                            "operation_type": "slot",
                            "status": "unavailable",
                            "planned_face": "<Z",
                            "face_ids": [2],
                            "reasons": ["Exceeds tool reach (max 15 mm for Ø3 cutter)"]
                        }
                    ]
                }]
            }
        });

        // Face 1 is in makeable op1 AND in an open corner change -> must be WithChange.
        // Face 2 is in makeable op1, open corner change, AND blocked op2 -> must be CannotMake.
        // Face 0 is only in makeable op1 -> must be Makeable.
        // Face 4 is untouched -> Neutral.
        let change_groups = vec![json!({
            "key": "corner-r2",
            "signature": "sig-1",
            "kind": "milling_corner_radius",
            "count": 2,
            "made_radius_mm": 2.0,
            "face_ids": [1, 2],
            "edge_ids": [10, 11]
        })];

        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &sample_geometry(),
            change_groups: &change_groups,
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });

        assert_eq!(result.schema, SCHEMA);
        assert_eq!(result.summary.cannot_make_count, 1);
        assert_eq!(result.summary.with_change_count, 1);
        assert_eq!(result.summary.makeable_count, 1);

        let by_face: HashMap<i64, ManufacturabilityStatus> = result
            .face_states
            .iter()
            .map(|f| (f.face_id, f.status))
            .collect();
        assert_eq!(by_face[&0], ManufacturabilityStatus::Makeable);
        assert_eq!(by_face[&1], ManufacturabilityStatus::WithChange);
        assert_eq!(by_face[&2], ManufacturabilityStatus::CannotMake);
        assert_eq!(by_face[&4], ManufacturabilityStatus::Neutral);

        // Ordering: cannot_make first, then with_change, then makeable
        assert_eq!(result.features[0].status, ManufacturabilityStatus::CannotMake);
        assert_eq!(result.features[0].setup_number, Some(2));
        assert_eq!(result.features[0].approach_dir, Some([0.0, 0.0, -1.0]));
        assert_eq!(result.features[0].centroid, Some([30.0, 40.0, 0.0]));

        assert_eq!(result.features[1].status, ManufacturabilityStatus::WithChange);
        assert_eq!(result.features[1].label, "2 inside corners (R0 → R2 mm)");
        assert_eq!(result.features[1].change_group_key.as_deref(), Some("corner-r2"));
        assert_eq!(result.features[1].change_group_signature.as_deref(), Some("sig-1"));
        assert_eq!(result.features[1].edge_ids, vec![10, 11]);

        assert_eq!(result.features[2].status, ManufacturabilityStatus::Makeable);
        assert_eq!(result.features[2].label, "Face top");

        // Verify clean JSON serialization
        let serialized = serde_json::to_value(&result).expect("serializes cleanly");
        assert_eq!(serialized["summary"]["cannot_make_count"], 1);
        assert_eq!(serialized["features"][0]["status"], "cannot_make");
        assert_eq!(serialized["features"][1]["status"], "with_change");
        assert_eq!(serialized["features"][2]["status"], "makeable");
    }

    #[test]
    fn accepted_change_is_omitted_and_faces_stay_makeable() {
        let preview = json!({
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "pocket-1",
                        "sequence": 1,
                        "label": "Pocket",
                        "operation_type": "pocket",
                        "status": "ready",
                        "planned_face": ">Z",
                        "face_ids": [0, 1]
                    }]
                }]
            }
        });
        let change_groups = vec![json!({
            "key": "corner-r2",
            "signature": "sig-accepted",
            "kind": "milling_corner_radius",
            "count": 2,
            "made_radius_mm": 2.0,
            "face_ids": [1],
            "edge_ids": [7]
        })];

        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &sample_geometry(),
            change_groups: &change_groups,
            accepted_changes: &json!({"corner-r2": "sig-accepted"}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });

        assert_eq!(result.summary.with_change_count, 0);
        assert_eq!(result.summary.cannot_make_count, 0);
        assert_eq!(result.summary.makeable_count, 1);
        let face_1 = result.face_states.iter().find(|f| f.face_id == 1).unwrap();
        assert_eq!(face_1.status, ManufacturabilityStatus::Makeable);
    }

    #[test]
    fn workholding_blocker_tints_blocked_setup_faces_red() {
        let preview = json!({
            "coverage": {
                "setup_plan": {
                    "setups": [
                        {"rank": 1, "face": ">Z"},
                        {"rank": 2, "face": "<Z"}
                    ]
                }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [
                        {
                            "id": "op1",
                            "sequence": 1,
                            "label": "Top pocket",
                            "operation_type": "pocket",
                            "status": "ready",
                            "planned_face": ">Z",
                            "face_ids": [0, 1]
                        },
                        {
                            "id": "op2",
                            "sequence": 2,
                            "label": "Bottom face",
                            "operation_type": "face_milling",
                            "status": "ready",
                            "planned_face": "<Z",
                            "face_ids": [2, 3]
                        }
                    ]
                }]
            }
        });

        let placement_evidence = json!({
            "status": "cannot_reach",
            "placements": [
                {"rank": 1, "face": ">Z", "status": "placed"},
                {"rank": 2, "face": "<Z", "status": "no_placement", "customer_reason": "Plate wider than vise opening and clamp zone blocked."}
            ]
        });

        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &sample_geometry(),
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: Some(&placement_evidence),
            cannot_make_message: None,
        });

        assert_eq!(result.summary.cannot_make_count, 1);
        let blocker = &result.features[0];
        assert_eq!(blocker.label, "Setup 2 workholding");
        assert_eq!(blocker.setup_number, Some(2));
        assert_eq!(blocker.approach_dir, Some([0.0, 0.0, -1.0]));
        assert_eq!(blocker.face_ids, vec![2, 3]);
        assert!(blocker.reason.contains("wider than vise"));

        let by_face: HashMap<i64, ManufacturabilityStatus> = result
            .face_states
            .iter()
            .map(|f| (f.face_id, f.status))
            .collect();
        assert_eq!(by_face[&0], ManufacturabilityStatus::Makeable);
        assert_eq!(by_face[&1], ManufacturabilityStatus::Makeable);
        assert_eq!(by_face[&2], ManufacturabilityStatus::CannotMake);
        assert_eq!(by_face[&3], ManufacturabilityStatus::CannotMake);
    }

    #[test]
    fn emits_spatial_heat_zones_for_corners_and_deep_pockets() {
        let geom = json!({
            "faces": [
                {"id": "F1", "type": "plane", "area": 4000.0, "center": {"x": 0.0, "y": 0.0, "z": 50.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": -40.0, "x_max": 40.0, "y_min": -30.0, "y_max": 30.0, "z_min": 50.0, "z_max": 50.0}},
                {"id": "F2", "type": "plane", "area": 1200.0, "center": {"x": 0.0, "y": 0.0, "z": 2.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": -15.0, "y_max": 15.0, "z_min": 2.0, "z_max": 2.0}},
                {"id": "F3", "type": "plane", "area": 2400.0, "center": {"x": 0.0, "y": -15.0, "z": 26.0}, "outward_normal": {"x": 0.0, "y": 1.0, "z": 0.0}, "bbox": {"x_min": -25.0, "x_max": 25.0, "y_min": -15.0, "y_max": -15.0, "z_min": 2.0, "z_max": 50.0}},
                {"id": "F4", "type": "plane", "area": 1440.0, "center": {"x": 25.0, "y": 0.0, "z": 26.0}, "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "bbox": {"x_min": 25.0, "x_max": 25.0, "y_min": -15.0, "y_max": 15.0, "z_min": 2.0, "z_max": 50.0}}
            ]
        });
        let preview = json!({
            "coverage": {
                "setup_plan": {
                    "setups": [
                        {"rank": 1, "face": ">Z"},
                        {"rank": 2, "face": "<Z"}
                    ]
                }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [
                        {
                            "id": "op1",
                            "sequence": 1,
                            "label": "Mill 50 x 30 mm pocket",
                            "operation_type": "pocket",
                            "status": "unavailable",
                            "planned_face": ">Z",
                            "face_ids": [1],
                            "reasons": ["No end mill of Ø4.8 mm or less that we have or can buy cuts a 48 mm deep wall."]
                        }
                    ]
                }]
            }
        });
        let change_groups = vec![json!({
            "key": "corner-r2",
            "signature": "sig-c",
            "kind": "milling_corner_radius",
            "count": 4,
            "made_radius_mm": 2.5,
            "face_ids": [2, 3],
            "edge_ids": [42, 43]
        })];

        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &change_groups,
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });

        let pocket = result.features.iter().find(|f| f.status == ManufacturabilityStatus::CannotMake).unwrap();
        // Should pull adjacent pocket walls (faces 2 and 3) onto the deep pocket and attach a DepthBand
        assert!(pocket.face_ids.contains(&1));
        assert!(pocket.face_ids.contains(&2));
        assert!(pocket.face_ids.contains(&3));
        assert!(matches!(
            pocket.spatial_zones.first(),
            Some(SpatialHeatZone::DepthBand { axis, reachable_depth_mm, .. })
                if axis[2] < -0.9 && *reachable_depth_mm >= 10.0 && *reachable_depth_mm <= 24.0
        ));

        let corner = result.features.iter().find(|f| f.status == ManufacturabilityStatus::WithChange).unwrap();
        assert_eq!(corner.setup_number, Some(1));
        assert_eq!(corner.setup_face.as_deref(), Some(">Z"));
        assert!(matches!(
            corner.spatial_zones.first(),
            Some(SpatialHeatZone::EdgeProximity { edge_ids, inner_radius_mm, outer_radius_mm, .. })
                if edge_ids == &vec![42, 43] && *outer_radius_mm > *inner_radius_mm
        ));
    }

    #[test]
    fn as_supplied_faces_are_satisfied_and_never_red() {
        let preview = json!({
            "geometry_plan": {
                "coverage": {
                    "as_supplied_faces": ["F1", "F3"],
                    "setup_plan": { "setups": [{ "face": ">Z", "rank": 1 }] }
                },
                "operations": []
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        { "id": "F1", "status": "made", "by": "as_supplied" },
                        { "id": "F2", "status": "made", "by": "milling" },
                        { "id": "F3", "status": "made", "by": "as_supplied" }
                    ]
                }
            }
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &sample_geometry(),
            change_groups: &[json!({
                "kind": "milling_not_made",
                "key": "not_made:F3",
                "signature": "sig-3",
                "face_ids": [2]
            })],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(result.summary.cannot_make_count, 0);
        assert_eq!(result.summary.with_change_count, 0);
        for fid in [0, 2] {
            let state = result.face_states.iter().find(|s| s.face_id == fid).unwrap();
            assert_eq!(state.status, ManufacturabilityStatus::Makeable);
        }
        assert!(result.features.iter().any(|f| f.kind.as_deref() == Some("as_supplied")));
    }

    #[test]
    fn finish_envelope_blocker_with_empty_feature_ids_highlights_circular_outer_rim() {
        let disc_geometry = json!({
            "faces": [
                {
                    "id": "F1", "type": "plane", "area": 74000.0,
                    "center": {"x": 0.0, "y": 0.0, "z": 12.5},
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "bbox": {"x_min": -160.0, "x_max": 160.0, "y_min": -160.0, "y_max": 160.0, "z_min": 12.5, "z_max": 12.5}
                },
                {
                    "id": "F2", "type": "plane", "area": 74000.0,
                    "center": {"x": 0.0, "y": 0.0, "z": -12.5},
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0},
                    "bbox": {"x_min": -160.0, "x_max": 160.0, "y_min": -160.0, "y_max": 160.0, "z_min": -12.5, "z_max": -12.5}
                },
                {
                    "id": "F3", "type": "cylinder", "material_side": "external", "area": 25132.0,
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "center": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "bbox": {"x_min": -160.0, "x_max": 160.0, "y_min": -160.0, "y_max": 160.0, "z_min": -12.5, "z_max": 12.5}
                },
                {
                    "id": "F4", "type": "cylinder", "material_side": "internal", "area": 864.0,
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "center": {"x": 100.0, "y": 0.0, "z": 0.0},
                    "bbox": {"x_min": 94.5, "x_max": 105.5, "y_min": -5.5, "y_max": 5.5, "z_min": -12.5, "z_max": 12.5}
                },
                {
                    "id": "F5", "type": "cylinder", "material_side": "external", "area": 3000.0,
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "center": {"x": 0.0, "y": 0.0, "z": 20.0},
                    "bbox": {"x_min": -40.0, "x_max": 40.0, "y_min": -40.0, "y_max": 40.0, "z_min": 12.5, "z_max": 27.5}
                }
            ]
        });
        let preview = json!({
            "geometry_plan": {
                "coverage": { "setup_plan": { "setups": [{ "face": ">Z", "rank": 1 }] } }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op50_final_envelope",
                        "operation_type": "finish_envelope",
                        "label": "Cut the outside profile",
                        "status": "unavailable",
                        "feature_ids": [],
                        "face_ids": [],
                        "reasons": ["No end mill that we have or can buy cuts a 180 mm deep wall."]
                    }]
                }]
            }
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &disc_geometry,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        let blocker = result
            .features
            .iter()
            .find(|f| f.status == ManufacturabilityStatus::CannotMake)
            .expect("finish_envelope blocker must be present");
        // Only F3 (0-based 2) is the outer perimeter rim; flat datum faces (0, 1), internal hole (3), and inner boss (4) are excluded.
        assert_eq!(blocker.face_ids, vec![2]);
        let rim = result.face_states.iter().find(|s| s.face_id == 2).unwrap();
        assert_eq!(rim.status, ManufacturabilityStatus::CannotMake);

        // Also check _operation_face_ids picks up profile_wall_face_ids fallback when feature_ids is empty.
        let op_faces = crate::hooks::operation_face_ids(&json!({
            "operation_type": "finish_envelope",
            "feature_ids": [],
            "params": {"profile_wall_face_ids": [2]}
        }));
        assert_eq!(op_faces, vec![2]);
    }

    #[test]
    fn finish_envelope_highlights_extruded_freeform_wall_when_makeable_or_blocked() {
        let cycloid_geometry = json!({
            "faces": [
                {
                    "id": "F1", "type": "freeform", "area": 3065.37,
                    "bbox": {"x_min": -56.45, "x_max": 56.45, "y_min": -56.45, "y_max": 56.45, "z_min": 0.0, "z_max": 8.0}
                },
                {
                    "id": "F2", "type": "plane", "area": 8000.0,
                    "center": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": -1.0},
                    "bbox": {"x_min": -56.45, "x_max": 56.45, "y_min": -56.45, "y_max": 56.45, "z_min": 0.0, "z_max": 0.0}
                },
                {
                    "id": "F3", "type": "plane", "area": 8000.0,
                    "center": {"x": 0.0, "y": 0.0, "z": 8.0},
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "bbox": {"x_min": -56.45, "x_max": 56.45, "y_min": -56.45, "y_max": 56.45, "z_min": 8.0, "z_max": 8.0}
                }
            ]
        });
        // _operation_face_ids prefers profile_wall_face_ids over the datum reference face profile-F3.
        let op_faces = crate::hooks::operation_face_ids(&json!({
            "operation_type": "finish_envelope",
            "feature_ids": ["profile-F3"],
            "params": {"profile_wall_face_ids": [0]}
        }));
        assert_eq!(op_faces, vec![0]);

        // Even if an operation only carries datum face F3 (2) and plan coverage lists F1 as extruded,
        // build_feature_manufacturability highlights F1 (0) cleanly when blocked.
        let preview = json!({
            "plan": {
                "coverage": {
                    "extruded_profile_faces": {
                        "F1": {"axis": "z", "concave_radius_mm": 0.2, "surface_kind": "bspline"}
                    }
                }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op50_final_envelope",
                        "sequence": 150,
                        "label": "Cut the outside profile",
                        "operation_type": "finish_envelope",
                        "status": "unavailable",
                        "face_selector": ">Z",
                        "setup_rank": 1,
                        "face_ids": [2],
                        "reasons": ["The concave profile radius is R0.2 mm."]
                    }]
                }]
            }
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &cycloid_geometry,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        let blocker = result
            .features
            .iter()
            .find(|f| f.status == ManufacturabilityStatus::CannotMake)
            .expect("blocked finish_envelope feature");
        assert_eq!(blocker.face_ids, vec![0]);
    }

    #[test]
    fn full_envelope_disc_skips_raised_housing_while_real_housing_plans() {
        let side_bore = json!({"id": "F5", "diameter": 16.03, "center": {"x": 0.0, "y": 153.0, "z": 0.0}});
        let dims = json!({"length": 320.0, "width": 320.0, "height": 25.0, "z_min": -12.5});
        let stock = json!({"length": 324.0, "width": 324.0, "height": 30.0});

        // Full-envelope disc (upper == part envelope): no raised housing step exists.
        let bogus_profile = vec![json!({
            "id": "raised-profile-1",
            "confidence": "exact",
            "base_height": 12.5,
            "upper_width": 320.0,
            "upper_length": 320.0
        })];
        let none_plan = crate::machining_plan::_housing_profile_plan(
            &[&side_bore],
            &[],
            &[],
            &dims,
            &stock,
            Some(&bogus_profile),
        )
        .unwrap();
        assert!(none_plan.is_none(), "full-width disc must not emit raised housing profile");

        // Genuine stepped housing (upper narrower than base flange): still plans cleanly.
        let real_profile = vec![json!({
            "id": "raised-profile-1",
            "confidence": "exact",
            "base_height": 10.0,
            "upper_width": 200.0,
            "upper_length": 320.0
        })];
        let real_plan = crate::machining_plan::_housing_profile_plan(
            &[&side_bore],
            &[],
            &[],
            &dims,
            &stock,
            Some(&real_profile),
        )
        .unwrap()
        .expect("real stepped housing must still emit plan");
        let pockets = real_plan["pockets"].as_array().unwrap();
        assert_eq!(pockets.len(), 2, "only narrower side pockets should be emitted");
    }

    #[test]
    fn coaxial_stepped_radial_hole_is_accessible_through_counterbore() {
        let outer_od = json!({
            "id": "F2", "type": "cylinder", "material_side": "external",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": {"x": -2000.0, "y": 805.0, "z": -67.5},
            "diameter": 320.0,
            "bbox": {"x_min": -2160.0, "x_max": -1840.0, "y_min": 645.0, "y_max": 965.0, "z_min": -80.0, "z_max": -55.0},
            "analytic_geometry": {"radius_mm": 160.0, "axis_origin_mm": [-2000.0, 805.0, -67.5], "axial_range_mm": [-80.0, -55.0]}
        });
        let outer_cbore = json!({
            "id": "F5", "type": "cylinder", "material_side": "internal",
            "axis": {"x": 0.0, "y": -1.0, "z": 0.0},
            "center": {"x": -2000.0, "y": 953.0, "z": -67.5},
            "diameter": 16.03,
            "bbox": {"x_min": -2008.015, "x_max": -1991.985, "y_min": 941.0, "y_max": 965.0, "z_min": -75.515, "z_max": -59.485},
            "analytic_geometry": {"radius_mm": 8.015, "axis_origin_mm": [-2000.0, 968.01, -67.5], "axial_range_mm": [941.0, 965.0]}
        });
        let inner_step = json!({
            "id": "F151", "type": "cylinder", "material_side": "internal",
            "axis": {"x": 0.0, "y": 1.0, "z": 0.0},
            "center": {"x": -2000.0, "y": 931.45, "z": -67.5},
            "diameter": 14.5,
            "bbox": {"x_min": -2007.25, "x_max": -1992.75, "y_min": 921.9, "y_max": 941.0, "z_min": -74.75, "z_max": -60.25},
            "analytic_geometry": {"radius_mm": 7.25, "axis_origin_mm": [-2000.0, 921.9, -67.5], "axial_range_mm": [921.9, 941.0]}
        });
        let inner_hole = json!({
            "id": "F151", "face_id": "F151", "source_face_ids": ["F151"],
            "axis": {"x": 0.0, "y": 1.0, "z": 0.0},
            "center": {"x": -2000.0, "y": 931.45, "z": -67.5},
            "diameter": 14.5
        });

        let access = crate::milling_setup_plan::hole_access(&inner_hole, &[outer_od.clone(), outer_cbore, inner_step.clone()])
            .unwrap();
        assert_eq!(access["directions"], json!([">Y"]));

        // Without the outer counterbore F5, both +Y and -Y are still properly blocked by F2.
        let blocked = crate::milling_setup_plan::hole_access(&inner_hole, &[outer_od, inner_step]).unwrap();
        assert_eq!(blocked["directions"], json!([]));
    }

    #[test]
    fn angled_hole_floors_belong_to_hole_and_consolidate_into_two_angled_holes() {
        let f4 = json!({
            "id": "F4", "type": "cylinder", "material_side": "internal", "diameter": 16.03,
            "axis": {"x": -0.866031, "y": 0.499990, "z": 0.0},
            "center": {"x": -1858.829, "y": 723.495, "z": -67.5},
            "bbox": {"x_min": -1886.228, "x_max": -1857.602, "y_min": 718.159, "y_max": 743.941, "z_min": -75.515, "z_max": -59.485}
        });
        let f148 = json!({
            "id": "F148", "type": "plane", "area": 36.687,
            "normal": {"x": -0.866031, "y": 0.499990, "z": 0.0},
            "center": {"x": -1882.221, "y": 737.0, "z": -67.5},
            "bbox": {"x_min": -1886.228, "x_max": -1878.214, "y_min": 730.059, "y_max": 743.941, "z_min": -75.515, "z_max": -59.485}
        });
        let f158 = json!({
            "id": "F158", "type": "cylinder", "material_side": "internal", "diameter": 14.5,
            "axis": {"x": 0.866028, "y": -0.499995, "z": 0.0},
            "center": {"x": -1898.762, "y": 746.55, "z": -67.5},
            "bbox": {"x_min": -1902.387, "x_max": -1878.596, "y_min": 730.721, "y_max": 752.829, "z_min": -74.75, "z_max": -60.25}
        });
        let f159 = json!({
            "id": "F159", "type": "plane", "area": 13.475,
            "normal": {"x": 0.866028, "y": -0.499995, "z": 0.0},
            "center": {"x": -1901.894, "y": 741.125, "z": -67.5},
            "bbox": {"x_min": -1902.387, "x_max": -1901.401, "y_min": 740.271, "y_max": 741.979, "z_min": -72.471, "z_max": -62.529}
        });
        let f6 = json!({
            "id": "F6", "type": "cylinder", "material_side": "internal", "diameter": 16.03,
            "axis": {"x": 0.866031, "y": 0.499990, "z": 0.0},
            "center": {"x": -2141.171, "y": 723.495, "z": -67.5},
            "bbox": {"x_min": -2142.398, "x_max": -2113.772, "y_min": 718.159, "y_max": 743.941, "z_min": -75.515, "z_max": -59.485}
        });
        let f154 = json!({
            "id": "F154", "type": "cylinder", "material_side": "internal", "diameter": 14.5,
            "axis": {"x": -0.866028, "y": -0.499995, "z": 0.0},
            "center": {"x": -2101.238, "y": 746.55, "z": -67.5},
            "bbox": {"x_min": -2121.404, "x_max": -2097.613, "y_min": 730.721, "y_max": 752.829, "z_min": -74.75, "z_max": -60.25}
        });
        let faces = vec![f4.clone(), f148.clone(), f158.clone(), f159.clone(), f6.clone(), f154.clone()];
        let h4 = json!({"id": "F4", "face_id": "F4", "source_face_ids": ["F4"], "diameter": 16.03, "axis": f4["axis"], "center": f4["center"]});
        let h158 = json!({"id": "F158", "face_id": "F158", "source_face_ids": ["F158"], "diameter": 14.5, "axis": f158["axis"], "center": f158["center"]});

        assert_eq!(crate::hole_floors::hole_floor_faces(&faces, &h4), vec!["F148".to_string()]);
        assert_eq!(crate::hole_floors::hole_floor_faces(&faces, &h158), vec!["F159".to_string()]);

        // Verify face_check marks angled hole floors as by:"hole" (not NO_STEP gaps)
        let part = json!({
            "faces": faces,
            "holes": [h4, h158],
            "bounding_box": {"x_min": -2160.0, "x_max": -1840.0, "y_min": 645.0, "y_max": 965.0, "z_min": -80.0, "z_max": -55.0}
        });
        let plan = json!({"operations": [], "stock": {}, "coverage": {}, "finished_envelope": {}});
        let report = crate::face_check::face_check(
            &part,
            &plan,
            None::<crate::milling_hole_methods::CutterList<'_>>,
            None,
        )
        .unwrap();
        let rows = report["rows"].as_array().unwrap();
        for fid in ["F4", "F148", "F158", "F159"] {
            let row = rows.iter().find(|r| r["id"] == fid).unwrap();
            assert_eq!(row["by"], "hole", "{fid} must be classified as hole");
            assert!(row["reason"].as_str().unwrap().contains("hole axis is not parallel"));
        }

        // Verify feature_manufacturability consolidates coaxial cylinders + floors into "2 angled holes"
        // and never shows "Finish the 3D surfaces" for blocked surface_finish operations.
        let preview = json!({
            "geometry_plan": {"coverage": {"setup_plan": {"setups": [{"face": ">Z", "rank": 1}]}}},
            "preview_verification": {
                "face_check": {
                    "rows": [
                        {"id": "F4", "status": "not_made", "by": "hole", "reason": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."},
                        {"id": "F148", "status": "not_made", "by": "hole", "reason": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."},
                        {"id": "F158", "status": "not_made", "by": "hole", "reason": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."},
                        {"id": "F159", "status": "not_made", "by": "hole", "reason": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."},
                        {"id": "F6", "status": "not_made", "by": "hole", "reason": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."},
                        {"id": "F154", "status": "not_made", "by": "hole", "reason": "The hole axis is not parallel to a machine axis. A 3-axis setup cannot drill it."}
                    ]
                }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op81_surface_finish_01",
                        "operation_type": "surface_finish",
                        "label": "Finish the 3D surfaces with a ball end mill",
                        "status": "unavailable",
                        "feature_ids": ["F148"],
                        "face_ids": [147],
                        "reasons": ["Material covers part of this face on every side a tool can come from. A 3-axis setup cannot reach it."]
                    }]
                }]
            }
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &part,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        let angled = result.features.iter().find(|f| f.kind.as_deref() == Some("face_check")).unwrap();
        assert_eq!(angled.label, "2 angled holes");
        assert_eq!(angled.count, Some(2));
        let surf = result.features.iter().find(|f| f.id.starts_with("blocked-")).unwrap();
        assert_eq!(surf.label, "Unreachable angled face");
        assert!(!surf.label.to_ascii_lowercase().contains("finish the 3d surfaces"));
    }

    #[test]
    fn indexed_angle_holes_plan_extra_setups_while_compound_and_buried_stay_blocked() {
        // 1. Selector round-trip and compound 3D angle rejection
        assert_eq!(
            crate::milling_setup_frame::indexed_face_selector([0.8660254, -0.5, 0.0]).as_deref(),
            Some("@Z+120")
        );
        assert_eq!(
            crate::milling_setup_frame::indexed_face_selector([-0.8660254, -0.5, 0.0]).as_deref(),
            Some("@Z-120")
        );
        assert!(crate::milling_setup_frame::indexed_face_selector([0.0, 1.0, 0.0]).is_none());
        assert!(crate::milling_setup_frame::indexed_face_selector([0.57735, 0.57735, 0.57735]).is_none());

        // 2. Stepped ±120° radial holes on a Ø320 disc open from @Z+120 / @Z-120
        let outer_od = json!({
            "id": "F2", "type": "cylinder", "material_side": "external",
            "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
            "center": {"x": -2000.0, "y": 805.0, "z": -67.5},
            "diameter": 320.0,
            "bbox": {"x_min": -2160.0, "x_max": -1840.0, "y_min": 645.0, "y_max": 965.0, "z_min": -80.0, "z_max": -55.0},
            "analytic_geometry": {"radius_mm": 160.0, "axis_origin_mm": [-2000.0, 805.0, -67.5], "axial_range_mm": [-80.0, -55.0]}
        });
        let f4 = json!({
            "id": "F4", "type": "cylinder", "material_side": "internal", "diameter": 16.03, "area": 1203.596,
            "axis": {"x": -0.866031, "y": 0.499990, "z": 0.0},
            "center": {"x": -1858.829, "y": 723.495, "z": -67.5},
            "bbox": {"x_min": -1886.228, "x_max": -1857.602, "y_min": 718.159, "y_max": 743.941, "z_min": -75.515, "z_max": -59.485}
        });
        let f158 = json!({
            "id": "F158", "type": "cylinder", "material_side": "internal", "diameter": 14.5, "area": 867.967,
            "axis": {"x": 0.866028, "y": -0.499995, "z": 0.0},
            "center": {"x": -1898.762, "y": 746.55, "z": -67.5},
            "bbox": {"x_min": -1902.387, "x_max": -1878.596, "y_min": 730.721, "y_max": 752.829, "z_min": -74.75, "z_max": -60.25}
        });
        let h4 = json!({"id": "F4", "face_id": "F4", "source_face_ids": ["F4"], "diameter": 16.03, "axis": f4["axis"], "center": f4["center"]});
        let h158 = json!({"id": "F158", "face_id": "F158", "source_face_ids": ["F158"], "diameter": 14.5, "axis": f158["axis"], "center": f158["center"]});

        let faces = vec![outer_od.clone(), f4.clone(), f158.clone()];
        let access_f4 = crate::milling_setup_plan::hole_access(&h4, &faces).unwrap();
        assert_eq!(access_f4["directions"], json!(["@Z+120"]));
        let access_f158 = crate::milling_setup_plan::hole_access(&h158, &faces).unwrap();
        assert_eq!(access_f158["directions"], json!(["@Z+120"]));

        // Buried inner step without outer counterbore F4 stays cleanly blocked
        let buried = crate::milling_setup_plan::hole_access(&h158, &[outer_od, f158]).unwrap();
        assert_eq!(buried["directions"], json!([]));

        // Compound 3D angled hole stays cleanly blocked
        let compound = json!({"id": "F99", "face_id": "F99", "source_face_ids": ["F99"], "diameter": 10.0, "axis": {"x": 0.577, "y": 0.577, "z": 0.577}, "center": {"x": 0.0, "y": 0.0, "z": 0.0}});
        let compound_access = crate::milling_setup_plan::hole_access(&compound, &faces).unwrap();
        assert_eq!(compound_access["directions"], json!([]));

        // 3. Setup plan assigns both F4 and F158 to one single @Z+120 indexed setup
        let dims = json!({"x_min": -2160.0, "x_max": -1840.0, "y_min": 645.0, "y_max": 965.0, "z_min": -80.0, "z_max": -55.0, "length": 320.0, "width": 320.0, "height": 25.0, "x_center": -2000.0, "y_center": 805.0, "z_center": -67.5});
        let setup_plan = crate::milling_setup_plan::milling_setup_plan(
            &[("F4".into(), h4), ("F158".into(), h158)],
            &Value::Array(faces),
            &dims,
            None,
            None,
            None,
            None,
            None,
            None,
        )
        .unwrap();
        assert_eq!(setup_plan["assignments"]["F4"], json!("@Z+120"));
        assert_eq!(setup_plan["assignments"]["F158"], json!("@Z+120"));
        let indexed_setup = setup_plan["setups"]
            .as_array()
            .unwrap()
            .iter()
            .find(|s| s["face"] == "@Z+120")
            .expect("indexed @Z+120 setup must be present");
        assert_eq!(indexed_setup["indexed"], json!(true));
        assert_eq!(indexed_setup["holding"], json!("needs_fixture"));

        // 4. Amber indexed_angle change group turns amber before acceptance and clears after acceptance
        let change_group = json!({
            "key": "indexed_angle:abc",
            "signature": "sig123",
            "kind": "indexed_angle",
            "count": 2,
            "label": "2 angled setups (+120°, -120°): manual angular indexing (±1°)",
            "reason": "Machined via manual indexed setups without a CNC 4th axis. Angular position tolerance is ±1°.",
            "face_ids": [3, 5, 147, 149, 153, 157]
        });
        let empty_preview = json!({"geometry_plan": {"coverage": {"setup_plan": {"setups": [{"face": ">Z", "rank": 1}]}}}});
        let unaccepted = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &empty_preview,
            part_geometry: &json!({"faces": []}),
            change_groups: &[change_group.clone()],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(unaccepted.summary.with_change_count, 1);
        assert_eq!(unaccepted.summary.cannot_make_count, 0);
        let accepted = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &empty_preview,
            part_geometry: &json!({"faces": []}),
            change_groups: &[change_group],
            accepted_changes: &json!({"indexed_angle:abc": "sig123"}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(accepted.summary.with_change_count, 0);
        assert_eq!(accepted.summary.cannot_make_count, 0);
    }

    #[test]
    fn blocked_edge_break_with_aligned_cylinders_keeps_faces_and_emits_no_duplicate_card() {
        // Reproduces PT-008673: cylinder faces whose file-frame `axis` aligns with `>Z` `approach_dir`
        // (and with area >= 35% of max_area) must never be misclassified as flat datum planes and wiped
        // by `edge_break_blend_faces`. Also covers `parse_face_id` fallback when `face_ids` is empty
        // and non-empty guard when a planar face has no blend faces.
        let geom = json!({
            "faces": [
                {
                    "id": "F1", "type": "plane", "area": 4000.0,
                    "center": {"x": 0.0, "y": 0.0, "z": 30.0},
                    "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}
                },
                {
                    "id": "F2", "type": "cylinder", "material_side": "external", "area": 1800.0,
                    "center": {"x": 50.0, "y": 20.0, "z": 25.0},
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0}
                },
                {
                    "id": "F3", "type": "cylinder", "material_side": "external", "area": 1800.0,
                    "center": {"x": -50.0, "y": 20.0, "z": 25.0},
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0}
                }
            ]
        });
        let preview = json!({
            "coverage": {
                "setup_plan": { "setups": [{ "rank": 1, "face": ">Z" }] }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op55_edge_break_01",
                        "sequence": 55,
                        "label": "Round the top outer edges R10 mm",
                        "operation_type": "edge_break",
                        "status": "unavailable",
                        "planned_face": ">Z",
                        "face_ids": [],
                        "feature_ids": ["F2", "F3"],
                        "reasons": ["No R10 mm corner rounding mill is available."]
                    }]
                }]
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        { "id": "F1", "status": "made", "by": "milling" },
                        { "id": "F2", "status": "not_made", "by": "edge", "operation_id": "op55_edge_break_01", "reason": "No R10 mm corner rounding mill is available." },
                        { "id": "F3", "status": "not_made", "by": "edge", "operation_id": "op55_edge_break_01", "reason": "No R10 mm corner rounding mill is available." }
                    ]
                }
            }
        });

        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });

        assert_eq!(result.summary.cannot_make_count, 1);
        assert!(
            !result.features.iter().any(|f| f.kind.as_deref() == Some("face_check") && f.status == ManufacturabilityStatus::CannotMake),
            "must not emit duplicate 'N unreachable faces' card"
        );
        let blocker = result
            .features
            .iter()
            .find(|f| f.status == ManufacturabilityStatus::CannotMake)
            .expect("blocked edge_break card must exist");
        assert_eq!(blocker.id, "blocked-op55_edge_break_01");
        assert_eq!(blocker.face_ids, vec![1, 2]);
        for fid in [1, 2] {
            let state = result.face_states.iter().find(|s| s.face_id == fid).unwrap();
            assert_eq!(state.status, ManufacturabilityStatus::CannotMake);
        }

        // Also verify: even when edge_break references a planar datum face (F1) and there are
        // no slanted blend faces on the part, face_ids is NOT wiped to empty and no duplicate
        // face_check card is emitted.
        let preview_planar_no_blends = json!({
            "coverage": {
                "setup_plan": { "setups": [{ "rank": 1, "face": ">Z" }] }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op56_edge_break_02",
                        "sequence": 56,
                        "label": "Chamfer the top edges",
                        "operation_type": "edge_break",
                        "status": "unavailable",
                        "planned_face": ">Z",
                        "face_ids": [0],
                        "reasons": ["No chamfer mill fits this edge."]
                    }]
                }]
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        { "id": "F1", "status": "not_made", "by": "edge", "reason": "No chamfer mill fits this edge." }
                    ]
                }
            }
        });
        let planar_res = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview_planar_no_blends,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(planar_res.summary.cannot_make_count, 1);
        assert_eq!(planar_res.features[0].face_ids, vec![0]);
    }

    #[test]
    fn face_check_rows_merge_into_blocked_op_and_skip_handled_ops_by_operation_id() {
        // 1. Blocked op shares operation_id with face_check rows that include an additional face (F2)
        //    missing from the op's own face_ids: F2 merges into the existing blocked card (updating
        //    centroid and deduping), while an unrelated unmade face (F5) still emits its own card.
        let preview_blocked = json!({
            "coverage": {
                "setup_plan": { "setups": [{ "rank": 1, "face": ">Z" }] }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op60_pocket",
                        "sequence": 60,
                        "label": "Deep pocket",
                        "operation_type": "pocket",
                        "status": "unavailable",
                        "planned_face": ">Z",
                        "face_ids": [0],
                        "reasons": ["Exceeds tool reach."]
                    }]
                }]
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        { "id": "F1", "status": "not_made", "by": "milling", "operation_id": "op60_pocket", "reason": "Exceeds tool reach." },
                        { "id": "F2", "status": "not_made", "by": "milling", "operation_id": "op60_pocket", "reason": "Exceeds tool reach." },
                        { "id": "F5", "status": "not_made", "by": "milling", "reason": "No standard milling step reaches this face." }
                    ]
                }
            }
        });
        let blocked_res = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview_blocked,
            part_geometry: &sample_geometry(),
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(blocked_res.summary.cannot_make_count, 2);
        let op_card = blocked_res
            .features
            .iter()
            .find(|f| f.id == "blocked-op60_pocket")
            .expect("blocked op card must exist");
        assert_eq!(op_card.face_ids, vec![0, 1]);
        // F1 (area 100, center [10,20,30]) + F2 (area 50, center [15,25,10]) -> weighted centroid [11.67, 21.67, 23.33]
        assert_eq!(op_card.centroid, Some([11.67, 21.67, 23.33]));
        let fc_card = blocked_res
            .features
            .iter()
            .find(|f| f.kind.as_deref() == Some("face_check"))
            .expect("unrelated unmade face F5 must still emit a face_check card");
        assert_eq!(fc_card.face_ids, vec![4]);

        // 2. Handled ops (material_stays -> with_change, and accepted change) must NOT emit a
        //    duplicate red face_check card when face_check.rows shares their operation_id.
        let preview_handled = json!({
            "coverage": {
                "setup_plan": { "setups": [{ "rank": 1, "face": ">Z" }] }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op70_narrow_slot",
                        "sequence": 70,
                        "label": "Narrow slot",
                        "operation_type": "slot",
                        "status": "unavailable",
                        "planned_face": ">Z",
                        "face_ids": [2],
                        "reasons": ["Slot too narrow for standard end mill."]
                    }]
                }]
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        { "id": "F3", "status": "not_made", "by": "milling", "operation_id": "op70_narrow_slot", "reason": "Slot too narrow for standard end mill." },
                        { "id": "F4", "status": "not_made", "by": "milling", "operation_id": "op70_narrow_slot", "reason": "Slot too narrow for standard end mill." }
                    ]
                }
            }
        });
        let material_stays_change = vec![json!({
            "key": "not_made:op70_narrow_slot",
            "signature": "sig-70",
            "kind": "milling_not_made",
            "label": "Narrow slot",
            "material_stays": true,
            "face_ids": [2]
        })];

        // Unaccepted material_stays -> 1 WithChange card, 0 CannotMake cards
        let with_change_res = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview_handled,
            part_geometry: &sample_geometry(),
            change_groups: &material_stays_change,
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(with_change_res.summary.cannot_make_count, 0);
        assert_eq!(with_change_res.summary.with_change_count, 1);

        // Accepted material_stays -> 0 WithChange cards, 0 CannotMake cards
        let accepted_res = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview_handled,
            part_geometry: &sample_geometry(),
            change_groups: &material_stays_change,
            accepted_changes: &json!({"not_made:op70_narrow_slot": "sig-70"}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(accepted_res.summary.cannot_make_count, 0);
        assert_eq!(accepted_res.summary.with_change_count, 0);
    }

    #[test]
    fn volume_balance_unexplained_stock_prevents_false_all_makeable() {
        let preview = json!({
            "coverage": {"setup_plan": {"setups": [{"rank": 1, "face": ">Z"}]}},
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [{
                        "id": "op14_level_rough_1",
                        "sequence": 1,
                        "label": "Rough the waste above the part levels",
                        "operation_type": "level_rough",
                        "status": "ready",
                        "planned_face": ">Z",
                        "face_ids": [0, 1]
                    }]
                }]
            },
            "volume_balance": {
                "unexplained_mm3": 53550.0,
                "unexplained_share": 0.0388,
                "no_volume_rule": [],
                "sloped_faces": ["F5"]
            }
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &sample_geometry(),
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(result.summary.cannot_make_count, 1);
        assert_eq!(result.features[0].id, "volume-balance-unexplained");
        assert_eq!(result.features[0].face_ids, vec![4]);
        assert!(result.features[0].reason.contains("3.9%"));
    }

    #[test]
    fn pt008767_presentation_distinct_cannot_make_cards_actionable_suggestions_and_clean_makeable_grouping() {
        let geom = json!({
            "faces": [
                // F1..F4 (0..3): Deep internal R2 fillets
                {"id": "F1", "type": "cylinder", "material_side": "internal", "diameter": 4.0, "analytic_geometry": {"radius_mm": 2.0}, "area": 208.0, "center": {"x": 16.0, "y": 39.0, "z": 53.0}, "axis": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": 15.0, "x_max": 17.0, "y_min": 38.0, "y_max": 40.0, "z_min": 20.0, "z_max": 86.4}},
                {"id": "F2", "type": "freeform", "area": 22.0, "center": {"x": 17.0, "y": 39.0, "z": 17.0}, "bbox": {"x_min": 15.0, "x_max": 20.0, "y_min": 38.0, "y_max": 40.0, "z_min": 15.0, "z_max": 20.0}},
                {"id": "F3", "type": "freeform", "area": 22.0, "center": {"x": 17.0, "y": 81.0, "z": 17.0}, "bbox": {"x_min": 15.0, "x_max": 20.0, "y_min": 80.0, "y_max": 82.0, "z_min": 15.0, "z_max": 20.0}},
                // Outer perimeter Y=0 wall (F4) vs internal slot side wall F5 recessed 14.5 mm from Y=0
                {"id": "F4", "type": "plane", "area": 1800.0, "center": {"x": 70.0, "y": 0.0, "z": 7.5}, "outward_normal": {"x": 0.0, "y": -1.0, "z": 0.0}, "bbox": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 0.0, "z_min": 0.0, "z_max": 15.0}},
                {"id": "F5", "type": "plane", "area": 1400.0, "center": {"x": 70.0, "y": 14.5, "z": 7.5}, "outward_normal": {"x": 0.0, "y": -1.0, "z": 0.0}, "bbox": {"x_min": 20.0, "x_max": 120.0, "y_min": 14.5, "y_max": 14.5, "z_min": 0.0, "z_max": 15.0}},
                {"id": "F6", "type": "plane", "area": 1800.0, "center": {"x": 70.0, "y": 120.0, "z": 7.5}, "outward_normal": {"x": 0.0, "y": 1.0, "z": 0.0}, "bbox": {"x_min": 0.0, "x_max": 140.0, "y_min": 120.0, "y_max": 120.0, "z_min": 0.0, "z_max": 15.0}},
                {"id": "F7", "type": "plane", "area": 10000.0, "center": {"x": 70.0, "y": 60.0, "z": 15.0}, "outward_normal": {"x": 0.0, "y": 0.0, "z": 1.0}, "bbox": {"x_min": 0.0, "x_max": 140.0, "y_min": 0.0, "y_max": 120.0, "z_min": 15.0, "z_max": 15.0}},
                {"id": "F8", "type": "plane", "area": 100.0, "center": {"x": 7.5, "y": 20.0, "z": 35.0}, "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "bbox": {"x_min": 0.0, "x_max": 15.0, "y_min": 15.0, "y_max": 25.0, "z_min": 30.0, "z_max": 40.0}},
                {"id": "F9", "type": "plane", "area": 100.0, "center": {"x": 7.5, "y": 100.0, "z": 35.0}, "outward_normal": {"x": -1.0, "y": 0.0, "z": 0.0}, "bbox": {"x_min": 0.0, "x_max": 15.0, "y_min": 95.0, "y_max": 105.0, "z_min": 30.0, "z_max": 40.0}}
            ]
        });

        // 1. Verify internal slot side wall F5 (id=4, at y=14.5) is NOT swept into outer_profile_side_faces
        let meta = collect_face_meta(&geom);
        let outer = outer_profile_side_faces(&meta, [0.0, 0.0, 1.0], None);
        assert!(outer.contains(&3), "true outer perimeter Y=0 (F4) should be included: {outer:?}");
        assert!(outer.contains(&5), "true outer perimeter Y=120 (F6) should be included: {outer:?}");
        assert!(!outer.contains(&4), "recessed internal slot wall F5 (Y=14.5) must NOT be included: {outer:?}");

        let preview = json!({
            "coverage": {
                "setup_plan": {
                    "setups": [
                        {"rank": 1, "face": ">Z"},
                        {"rank": 2, "face": "<X"}
                    ]
                }
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        {
                            "id": "F1",
                            "status": "not_made",
                            "reason": "The R2 mm inside fillet is 40 mm deep along its axis. No Ø4 mm or smaller end mill that we have or can buy reaches it."
                        }
                    ]
                }
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [
                        {"id": "op14_level_rough_1", "sequence": 1, "label": "Rough the waste above the part levels with the Ø32 mm end mill", "operation_type": "level_rough", "status": "ready", "planned_face": ">Z", "face_ids": [6]},
                        {"id": "op14_level_rough_2", "sequence": 2, "label": "Rough the waste above the part levels with the Ø32 mm end mill", "operation_type": "level_rough", "status": "ready", "planned_face": "<X", "face_ids": [6]},
                        {"id": "op16_pocket_01", "sequence": 3, "label": "Mill 15 x 9 mm through pocket with the Ø6 mm end mill", "operation_type": "pocket", "status": "ready", "planned_face": "<X", "face_ids": [7]},
                        {"id": "op16_pocket_02", "sequence": 4, "label": "Mill 15 x 9 mm through pocket with the Ø6 mm end mill", "operation_type": "pocket", "status": "ready", "planned_face": "<X", "face_ids": [8]},
                        {"id": "op60_surface_1", "sequence": 5, "label": "Finish the 3D surfaces", "operation_type": "surface_finish", "status": "unavailable", "planned_face": ">Y", "face_ids": [1, 2], "reasons": ["The faces are 40 mm deep; no ball mill reaches them."]}
                    ]
                }]
            }
        });

        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });

        // 2. Two distinct CannotMake cards (no duplicate "Deep contoured surfaces") + actionable suggestions
        let cannot: Vec<&ManufacturabilityFeature> = result
            .features
            .iter()
            .filter(|f| f.status == ManufacturabilityStatus::CannotMake)
            .collect();
        assert_eq!(cannot.len(), 2, "expected 2 distinct cannot_make cards: {cannot:?}");
        let labels: Vec<&str> = cannot.iter().map(|f| f.label.as_str()).collect();
        assert!(labels.contains(&"Deep internal fillet (R2 mm)"), "got labels: {labels:?}");
        assert!(labels.contains(&"Tight corner blends"), "got labels: {labels:?}");
        assert_ne!(labels[0], labels[1]);

        let fillet_card = cannot.iter().find(|f| f.label == "Deep internal fillet (R2 mm)").unwrap();
        let sug = fillet_card.suggestion.as_deref().unwrap_or("");
        assert!(sug.contains("R5 mm") && sug.contains("Sinker EDM"), "expected concrete CAD radius suggestion, got: {sug}");

        // 3. Makeable cards consolidated cleanly: 2 level_rough -> 1 "Rough stock levels", 2 pockets -> "2 × Mill 15 x 9 mm through pocket"
        let makeable: Vec<&ManufacturabilityFeature> = result
            .features
            .iter()
            .filter(|f| f.status == ManufacturabilityStatus::Makeable)
            .collect();
        assert_eq!(makeable.len(), 2, "expected consolidated makeable cards: {makeable:?}");
        assert!(makeable.iter().any(|f| f.label == "Rough stock levels" && f.count == Some(2)));
        assert!(makeable.iter().any(|f| f.label == "2 × Mill 15 x 9 mm through pocket" && f.count == Some(2)));
    }

    #[test]
    fn pt009304_od220_h7_indexed_holes_refuse_amber_manual_indexing_and_block_for_4th_axis() {
        // PT-009304 receiver: Ø220 x 25 mm (R = 110 mm -> ±1.92 mm arc error at ±1°) with Ø8 H7 radial holes.
        let geom = json!({
            "faces": [
                {
                    "id": "F1", "type": "cylinder", "material_side": "external", "area": 17278.0,
                    "center": {"x": 0.0, "y": 0.0, "z": 12.5},
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "bbox": {"x_min": -110.0, "x_max": 110.0, "y_min": -110.0, "y_max": 110.0, "z_min": 0.0, "z_max": 25.0}
                },
                {
                    "id": "F10", "type": "cylinder", "material_side": "internal", "area": 300.0, "diameter": 8.0,
                    "center": {"x": 70.71, "y": 70.71, "z": 12.5},
                    "axis": {"x": 0.7071, "y": 0.7071, "z": 0.0},
                    "bbox": {"x_min": 60.0, "x_max": 77.78, "y_min": 60.0, "y_max": 77.78, "z_min": 8.5, "z_max": 16.5}
                }
            ]
        });
        let preview = json!({
            "coverage": {
                "setup_plan": {
                    "setups": [
                        {"rank": 1, "face": ">Z"},
                        {"rank": 2, "face": "@Z+45", "indexed": true},
                        {"rank": 3, "face": "@Z-45", "indexed": true},
                        {"rank": 4, "face": "@Z+75", "indexed": true},
                        {"rank": 5, "face": "@Z+105", "indexed": true},
                        {"rank": 6, "face": "@Z+135", "indexed": true},
                        {"rank": 7, "face": "@Z-135", "indexed": true}
                    ]
                }
            },
            "operations": [{
                "id": "op20_drill_indexed",
                "operation_type": "drill",
                "status": "ready",
                "feature_ids": ["F10"],
                "params": {
                    "face_selector": "@Z+45",
                    "setup_rank": 2,
                    "holes": [{"id": "F10", "diameter": 8.0, "fit": "H7"}]
                }
            }]
        });
        let amber_attempt = json!({
            "key": "indexed_angle:pt9304",
            "signature": "sig-9304",
            "kind": "indexed_angle",
            "count": 6,
            "label": "6 angled setups (+45°, -45°, +75°, +105°, +135°, -135°): manual angular indexing (±1°)",
            "face_ids": [9]
        });

        // Even if someone passes an amber indexed_angle group AND tries to accept it, it MUST be CannotMake!
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[amber_attempt],
            accepted_changes: &json!({"indexed_angle:pt9304": "sig-9304"}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(result.summary.with_change_count, 0, "must never auto-quote amber ±1° for Ø220 H7 receiver");
        assert_eq!(result.summary.cannot_make_count, 1);
        let blocker = &result.features[0];
        assert_eq!(blocker.status, ManufacturabilityStatus::CannotMake);
        assert_eq!(blocker.kind.as_deref(), Some(REQUIRES_4TH_AXIS_KIND));
        assert!(blocker.reason.contains("±1.92 mm"), "expected ±1.92 mm error in reason: {}", blocker.reason);
        assert!(blocker.reason.contains("H7"), "expected H7 in reason: {}", blocker.reason);
        assert!(blocker.reason.contains("4th-axis rotary table"), "reason: {}", blocker.reason);
    }

    #[test]
    fn small_radius_coarse_tolerance_indexed_hole_stays_amber_with_change() {
        // Small Ø30 mm collar (R = 15 mm -> ±0.26 mm error <= ±0.50 mm default / ±0.80 mm coarse, no H7).
        let geom = json!({
            "faces": [
                {
                    "id": "F1", "type": "cylinder", "material_side": "external", "area": 1000.0,
                    "center": {"x": 0.0, "y": 0.0, "z": 10.0},
                    "axis": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "bbox": {"x_min": -15.0, "x_max": 15.0, "y_min": -15.0, "y_max": 15.0, "z_min": 0.0, "z_max": 20.0}
                },
                {
                    "id": "F2", "type": "cylinder", "material_side": "internal", "area": 100.0, "diameter": 5.0,
                    "center": {"x": 12.0, "y": 0.0, "z": 10.0},
                    "axis": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "bbox": {"x_min": 9.0, "x_max": 15.0, "y_min": -2.5, "y_max": 2.5, "z_min": 7.5, "z_max": 12.5}
                }
            ]
        });
        let preview = json!({
            "config": {"tolerance_grade": "coarse"},
            "coverage": {
                "setup_plan": {
                    "setups": [
                        {"rank": 1, "face": ">Z"},
                        {"rank": 2, "face": "@Z+120", "indexed": true}
                    ]
                }
            }
        });
        let group = json!({
            "key": "indexed_angle:small",
            "signature": "sig-small",
            "kind": "indexed_angle",
            "count": 1,
            "face_ids": [1]
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[group],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(result.summary.cannot_make_count, 0);
        assert_eq!(result.summary.with_change_count, 1);
        assert_eq!(result.features[0].kind.as_deref(), Some("indexed_angle"));
    }

    #[test]
    fn sinker_edm_handed_faces_render_makeable_instead_of_cannot_make() {
        let geom = json!({
            "faces": [
                {"id": "F13", "type": "torus", "area": 220.0, "center": {"x": 0.0, "y": 0.0, "z": 5.0}},
                {"id": "F14", "type": "torus", "area": 200.0, "center": {"x": 5.0, "y": 0.0, "z": 5.0}}
            ]
        });
        let preview = json!({
            "coverage": {
                "setup_plan": {"setups": [{"rank": 1, "face": ">Z"}]},
                "edm_face_methods": {"F13": "sinker_edm", "F14": "sinker_edm"}
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        {"id": "F13", "status": "made", "by": "sinker_edm"},
                        {"id": "F14", "status": "made", "by": "sinker_edm"}
                    ]
                }
            }
        });
        let result = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(result.summary.cannot_make_count, 0);
        assert!(result.features.iter().any(|f| f.kind.as_deref() == Some("sinker_edm") && f.status == ManufacturabilityStatus::Makeable));
    }

    #[test]
    fn volume_balance_credits_sinker_edm_handoff_while_keeping_non_edm_stock_blocked() {
        let geom = json!({
            "faces": [
                {"id": "F63", "type": "torus", "area": 400.0, "center": {"x": 0.0, "y": 0.0, "z": 5.0}}
            ]
        });
        let preview = json!({
            "coverage": {
                "setup_plan": {"setups": [{"rank": 1, "face": ">Z"}]},
                "edm_face_methods": {"F63": "sinker_edm"},
                "sinker_edm_burn_volume_mm3": 5290.443
            },
            "volume_balance": {
                "stock_mm3": 622080.0,
                "part_mm3": 415507.4,
                "removed_mm3": 201243.8,
                "left_mm3": 602.5,
                "unexplained_mm3": 4726.3,
                "unexplained_share": 0.0229,
                "no_volume_rule": [],
                "sloped_faces": []
            },
            "preview_verification": {
                "face_check": {"rows": [{"id": "F63", "status": "made", "by": "sinker_edm"}]}
            }
        });
        let ok = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(ok.summary.cannot_make_count, 0, "handed-off Sinker EDM volume must clear volume_balance");

        // Adding 8000 mm³ of genuine non-EDM unmachined stock -> MUST remain blocked!
        let mut mixed = preview.clone();
        mixed["volume_balance"]["unexplained_mm3"] = json!(13290.443);
        mixed["volume_balance"]["unexplained_share"] = json!(0.0643);
        let blocked = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &mixed,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(blocked.summary.cannot_make_count, 1);
        assert_eq!(blocked.features[0].kind.as_deref(), Some("volume_balance"));
    }

    #[test]
    fn faceless_blocker_survives_sinker_edm_filtering_and_countersink_extracts_face_ids() {
        let geom = json!({
            "faces": [
                {"id": "F6", "type": "cone", "area": 10.0, "center": {"x": 0.0, "y": 0.0, "z": 10.0}},
                {"id": "F13", "type": "torus", "area": 220.0, "center": {"x": 5.0, "y": 0.0, "z": 5.0}}
            ]
        });
        let preview = json!({
            "coverage": {
                "setup_plan": {"setups": [{"rank": 1, "face": ">Z"}]},
                "edm_face_methods": {"F13": "sinker_edm"}
            },
            "process_review": {
                "instances": [{
                    "process": "cnc_milling",
                    "operations": [
                        {
                            "id": "op25_countersinks",
                            "operation_type": "countersink",
                            "status": "unavailable",
                            "label": "Countersink/chamfer 1 top-access feature",
                            "unavailable_reason": "No chamfer mill for these countersinks that we have or can buy.",
                            "feature_ids": ["countersink:5"],
                            "params": {
                                "face_selector": ">Z",
                                "countersinks": [{"id": "countersink:5", "face_ids": [5]}]
                            }
                        },
                        {
                            "id": "op99_setup_blocker",
                            "operation_type": "milling",
                            "status": "unavailable",
                            "label": "Fixture clearance issue",
                            "unavailable_reason": "Workholding clearance check failed.",
                            "feature_ids": [],
                            "params": {"face_selector": ">Z"}
                        }
                    ]
                }]
            },
            "preview_verification": {
                "face_check": {
                    "rows": [
                        {"id": "F6", "status": "not_made", "by": "countersink", "operation_id": "op25_countersinks"},
                        {"id": "F13", "status": "made", "by": "sinker_edm"}
                    ]
                }
            }
        });
        let res = build_feature_manufacturability(&FeatureManufacturabilityInput {
            preview: &preview,
            part_geometry: &geom,
            change_groups: &[],
            accepted_changes: &json!({}),
            sharp_corners: false,
            edm_slots: false,
            placement_evidence: None,
            cannot_make_message: None,
        });
        assert_eq!(res.summary.cannot_make_count, 2, "both countersink and face-less blockers must survive Sinker EDM filtering");
        let csk = res.features.iter().find(|f| f.id == "blocked-op25_countersinks").expect("blocked-op25_countersinks");
        assert_eq!(csk.face_ids, vec![5], "countersink:5 must resolve to 0-based face_id 5");
        let faceless = res.features.iter().find(|f| f.id == "blocked-op99_setup_blocker").expect("blocked-op99_setup_blocker");
        assert!(faceless.face_ids.is_empty());
    }
}
